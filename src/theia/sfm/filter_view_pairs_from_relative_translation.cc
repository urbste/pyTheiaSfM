// Copyright (C) 2014 The Regents of the University of California (Regents).
// All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are
// met:
//
//     * Redistributions of source code must retain the above copyright
//       notice, this list of conditions and the following disclaimer.
//
//     * Redistributions in binary form must reproduce the above
//       copyright notice, this list of conditions and the following
//       disclaimer in the documentation and/or other materials provided
//       with the distribution.
//
//     * Neither the name of The Regents or University of California nor the
//       names of its contributors may be used to endorse or promote products
//       derived from this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDERS OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.
//
// Please contact the author of this library if you have any questions.
// Author: Chris Sweeney (cmsweeney@cs.ucsb.edu)

#include "theia/sfm/filter_view_pairs_from_relative_translation.h"

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <glog/logging.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <memory>
#include <unordered_map>
#include <vector>

#include "theia/math/rotation_utils.h"
#include "theia/math/util.h"
#include "theia/sfm/twoview_info.h"
#include "theia/sfm/types.h"
#include "theia/sfm/view_graph/view_graph.h"
#include "theia/util/hash.h"
#include "theia/util/map_util.h"
#include "theia/util/random.h"
#include "theia/util/threadpool.h"

namespace theia {
using Eigen::Vector3d;

namespace {

struct EdgeData {
  int u;
  int v;
  ViewIdPair pair;
  Vector3d rotated_t;
};

struct AdjEntry {
  int neighbor;
  int edge_idx;
  // +1 if this vertex is edge.u (edge is this -> neighbor),
  // -1 if this vertex is edge.v (edge is neighbor -> this).
  int8_t sign;
};

struct DenseTranslationGraph {
  int num_views = 0;
  std::vector<EdgeData> edges;
  std::vector<int> row_ptr;
  std::vector<AdjEntry> adj;
};

// Rotate the relative translation directions into the global frame, assign
// dense integer indices to active views, and build a static undirected CSR
// adjacency list once before running the MFAS projection iterations.
DenseTranslationGraph BuildDenseTranslationGraph(
    const std::unordered_map<ViewId, Vector3d>& orientations,
    const std::unordered_map<ViewIdPair, TwoViewInfo>& view_pairs) {
  DenseTranslationGraph graph;
  const int num_edges = static_cast<int>(view_pairs.size());
  graph.edges.reserve(num_edges);

  std::unordered_map<ViewId, int> view_id_to_dense;
  view_id_to_dense.reserve(orientations.size());

  auto get_dense_id = [&view_id_to_dense, &graph](const ViewId view_id) -> int {
    auto res = view_id_to_dense.emplace(view_id, graph.num_views);
    if (res.second) {
      ++graph.num_views;
    }
    return res.first->second;
  };

  for (const auto& view_pair : view_pairs) {
    const Vector3d view_to_world_rotation =
        -1.0 * FindOrDie(orientations, view_pair.first.first);
    Vector3d rotated_translation;
    theia::AngleAxisRotatePoint(view_to_world_rotation.data(),
                                view_pair.second.position_2.data(),
                                rotated_translation.data());

    EdgeData edge;
    edge.u = get_dense_id(view_pair.first.first);
    edge.v = get_dense_id(view_pair.first.second);
    edge.pair = view_pair.first;
    edge.rotated_t = rotated_translation;
    graph.edges.push_back(edge);
  }

  graph.row_ptr.assign(graph.num_views + 1, 0);
  for (int e = 0; e < num_edges; ++e) {
    ++graph.row_ptr[graph.edges[e].u + 1];
    ++graph.row_ptr[graph.edges[e].v + 1];
  }
  for (int v = 0; v < graph.num_views; ++v) {
    graph.row_ptr[v + 1] += graph.row_ptr[v];
  }

  graph.adj.resize(2 * num_edges);
  std::vector<int> cursor(graph.row_ptr.begin(),
                          graph.row_ptr.begin() + graph.num_views);
  for (int e = 0; e < num_edges; ++e) {
    const int u = graph.edges[e].u;
    const int v = graph.edges[e].v;
    graph.adj[cursor[u]++] = {v, e, +1};
    graph.adj[cursor[v]++] = {u, e, -1};
  }

  return graph;
}

// Compute the component-wise mean and sample variance of the rotated
// translations.
void ComputeMeanVariance(const std::vector<EdgeData>& edges,
                         Vector3d* mean,
                         Vector3d* variance) {
  mean->setZero();
  variance->setZero();
  for (const auto& edge : edges) {
    *mean += edge.rotated_t;
  }
  *mean /= static_cast<double>(edges.size());

  for (const auto& edge : edges) {
    *variance += (edge.rotated_t - *mean).cwiseAbs2();
  }
  *variance /= static_cast<double>(edges.size() - 1);
}

// Runs a contiguous slice [iter_begin, iter_end) of 1DSfM MFAS projection
// iterations using thread-local scratch buffers and accumulates bad edge
// weights into local_bad_weights without any locking.
void RunFilteringSlice(const DenseTranslationGraph& graph,
                       const std::vector<Vector3d>& random_axes,
                       const int iter_begin,
                       const int iter_end,
                       std::vector<double>* local_bad_weights) {
  const int num_views = graph.num_views;
  const int num_edges = static_cast<int>(graph.edges.size());

  local_bad_weights->assign(num_edges, 0.0);
  double* const bad_weights = local_bad_weights->data();

  // Reusable per-worker scratch buffers (allocated once per worker).
  std::vector<double> proj(num_edges);
  std::vector<int> in_deg(num_views);
  std::vector<double> in_weight(num_views);
  std::vector<double> out_weight(num_views);
  std::vector<uint8_t> alive(num_views);
  std::vector<int> active(num_views);
  std::vector<int> pos_in_active(num_views);
  std::vector<int> order(num_views);
  std::vector<int> sources;
  sources.reserve(num_views);

  const EdgeData* const edges = graph.edges.data();
  const int* const row_ptr = graph.row_ptr.data();
  const AdjEntry* const adj = graph.adj.data();

  for (int iter = iter_begin; iter < iter_end; ++iter) {
    const Vector3d& axis = random_axes[iter];

    std::fill(in_deg.begin(), in_deg.end(), 0);
    std::fill(in_weight.begin(), in_weight.end(), 0.0);
    std::fill(out_weight.begin(), out_weight.end(), 0.0);
    std::fill(alive.begin(), alive.end(), static_cast<uint8_t>(1));

    // Project all edges onto the random axis and initialize directed degrees
    // and weights.
    for (int e = 0; e < num_edges; ++e) {
      const double p = edges[e].rotated_t.dot(axis);
      proj[e] = p;
      const double w = std::abs(p);
      if (p > 0.0) {
        // Directed edge u -> v.
        out_weight[edges[e].u] += w;
        in_weight[edges[e].v] += w;
        ++in_deg[edges[e].v];
      } else {
        // Directed edge v -> u.
        out_weight[edges[e].v] += w;
        in_weight[edges[e].u] += w;
        ++in_deg[edges[e].u];
      }
    }

    active.resize(num_views);
    sources.clear();
    for (int v = 0; v < num_views; ++v) {
      active[v] = v;
      pos_in_active[v] = v;
      if (in_deg[v] == 0) {
        sources.push_back(v);
      }
    }

    // Compute the 1D MFAS vertex ordering.
    for (int i = 0; i < num_views; ++i) {
      int next_view = -1;
      if (!sources.empty()) {
        // O(1) source selection whenever a zero-indegree vertex exists.
        next_view = sources.back();
        sources.pop_back();
      } else {
        // Cycle-breaking heuristic: scan only currently active vertices.
        next_view = active[0];
        double best_score = -1.0;
        for (const int v : active) {
          const double score =
              (out_weight[v] + 1.0) / (in_weight[v] + 1.0);
          if (score > best_score) {
            best_score = score;
            next_view = v;
          }
        }
      }

      order[next_view] = i;
      alive[next_view] = 0;

      // Remove next_view from the active list in O(1) via swap-and-pop.
      const int pos = pos_in_active[next_view];
      const int last = active.back();
      active[pos] = last;
      pos_in_active[last] = pos;
      active.pop_back();

      // Update incident alive neighbors via the prebuilt CSR adjacency list.
      const int begin = row_ptr[next_view];
      const int end = row_ptr[next_view + 1];
      for (int k = begin; k < end; ++k) {
        const AdjEntry& entry = adj[k];
        const int nbr = entry.neighbor;
        if (!alive[nbr]) {
          continue;
        }
        const double p = proj[entry.edge_idx];
        const double w = std::abs(p);
        const bool is_outgoing_from_node = (entry.sign > 0) == (p > 0.0);
        if (is_outgoing_from_node) {
          // Edge was next_view -> nbr (incoming to nbr).
          in_weight[nbr] -= w;
          if (--in_deg[nbr] == 0) {
            sources.push_back(nbr);
          }
        } else {
          // Edge was nbr -> next_view (outgoing from nbr).
          out_weight[nbr] -= w;
        }
      }
    }

    // Accumulate inconsistent edge weights for this iteration.
    for (int e = 0; e < num_edges; ++e) {
      const int ordering_diff = order[edges[e].v] - order[edges[e].u];
      const double p = proj[e];
      if ((ordering_diff < 0 && p > 0.0) || (ordering_diff > 0 && p < 0.0)) {
        bad_weights[e] += std::abs(p);
      }
    }
  }
}

}  // namespace

void FilterViewPairsFromRelativeTranslation(
    const FilterViewPairsFromRelativeTranslationOptions& options,
    const std::unordered_map<ViewId, Vector3d>& orientations,
    ViewGraph* view_graph) {
  const auto& view_pairs = view_graph->GetAllEdges();
  const int num_edges = static_cast<int>(view_pairs.size());
  if (num_edges <= 1 || options.num_iterations <= 0) {
    return;
  }

  // Rotate translations into the global frame and build the dense CSR graph
  // once before running the projection iterations.
  const DenseTranslationGraph graph =
      BuildDenseTranslationGraph(orientations, view_pairs);

  Vector3d translation_mean, translation_variance;
  ComputeMeanVariance(graph.edges, &translation_mean, &translation_variance);

  // Pre-generate all random projection axes on the main thread so that
  // options.rng is used deterministically and without data races.
  std::vector<Vector3d> random_axes(options.num_iterations);
  {
    std::shared_ptr<RandomNumberGenerator> rng =
        options.rng ? options.rng : std::make_shared<RandomNumberGenerator>();
    for (int i = 0; i < options.num_iterations; ++i) {
      random_axes[i] =
          Vector3d(
              rng->RandGaussian(translation_mean[0], translation_variance[0]),
              rng->RandGaussian(translation_mean[1], translation_variance[1]),
              rng->RandGaussian(translation_mean[2], translation_variance[2]))
              .normalized();
    }
  }

  std::vector<double> bad_edge_weight(num_edges, 0.0);
  const int num_workers =
      std::max(1, std::min(options.num_threads, options.num_iterations));

  if (num_workers == 1) {
    RunFilteringSlice(
        graph, random_axes, 0, options.num_iterations, &bad_edge_weight);
  } else {
    std::vector<std::vector<double>> worker_bad_weights(num_workers);
    {
      ThreadPool pool(num_workers);
      const int base_iters = options.num_iterations / num_workers;
      const int remainder = options.num_iterations % num_workers;
      int iter_begin = 0;
      for (int w = 0; w < num_workers; ++w) {
        const int count = base_iters + (w < remainder ? 1 : 0);
        const int iter_end = iter_begin + count;
        std::vector<double>* out = &worker_bad_weights[w];
        pool.Add([&graph, &random_axes, iter_begin, iter_end, out]() {
          RunFilteringSlice(graph, random_axes, iter_begin, iter_end, out);
        });
        iter_begin = iter_end;
      }
      pool.Wait();
      // ThreadPool destructor joins all worker threads.
    }

    for (int w = 0; w < num_workers; ++w) {
      const std::vector<double>& local = worker_bad_weights[w];
      for (int e = 0; e < num_edges; ++e) {
        bad_edge_weight[e] += local[e];
      }
    }
  }

  // Remove all the bad edges.
  const double max_aggregated_projection_tolerance =
      options.translation_projection_tolerance * options.num_iterations;
  int num_view_pairs_removed = 0;
  for (int e = 0; e < num_edges; ++e) {
    const ViewIdPair& pair = graph.edges[e].pair;
    VLOG(3) << "View pair (" << pair.first << ", " << pair.second
            << ") projection = " << bad_edge_weight[e];
    if (bad_edge_weight[e] > max_aggregated_projection_tolerance) {
      view_graph->RemoveEdge(pair.first, pair.second);
      ++num_view_pairs_removed;
    }
  }

  VLOG(1) << "Removed " << num_view_pairs_removed
          << " view pairs by relative translation filtering.";
}

}  // namespace theia
