// Copyright (C) 2026, pyTheia contributors. All rights reserved.
// New BSD license, see the license of pyTheia.

#include "theia/sfm/view_graph/is_view_graph_parallel_rigid.h"

#include <algorithm>
#include <array>
#include <cstdint>
#include <map>
#include <random>
#include <set>
#include <unordered_map>
#include <utility>
#include <vector>

namespace theia {
namespace {

// Arithmetic modulo the prime 2^31 - 1.
constexpr uint64_t kPrime = 2147483647;

uint64_t Add(const uint64_t a, const uint64_t b) { return (a + b) % kPrime; }
uint64_t Sub(const uint64_t a, const uint64_t b) {
  return (a + kPrime - b) % kPrime;
}
uint64_t Mul(const uint64_t a, const uint64_t b) { return (a * b) % kPrime; }
uint64_t Inverse(uint64_t a) {
  // Fermat's little theorem.
  uint64_t result = 1;
  for (uint64_t e = kPrime - 2; e > 0; e >>= 1) {
    if (e & 1) result = Mul(result, a);
    a = Mul(a, a);
  }
  return result;
}

using Block = std::array<uint64_t, 9>;

Block Product(const Block& a, const Block& b) {
  Block c;
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      c[3 * i + j] = Add(Add(Mul(a[3 * i], b[j]), Mul(a[3 * i + 1], b[3 + j])),
                         Mul(a[3 * i + 2], b[6 + j]));
    }
  }
  return c;
}

bool Invert(const Block& a, Block* inverse) {
  const auto cofactor = [&a](const int r, const int c) {
    const int r1 = (r + 1) % 3, r2 = (r + 2) % 3;
    const int c1 = (c + 1) % 3, c2 = (c + 2) % 3;
    return Sub(Mul(a[3 * r1 + c1], a[3 * r2 + c2]),
               Mul(a[3 * r1 + c2], a[3 * r2 + c1]));
  };
  const uint64_t determinant = Add(
      Add(Mul(a[0], cofactor(0, 0)), Mul(a[1], cofactor(0, 1))),
      Mul(a[2], cofactor(0, 2)));
  if (determinant == 0) {
    return false;
  }
  const uint64_t inverse_determinant = Inverse(determinant);
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      (*inverse)[3 * i + j] = Mul(cofactor(j, i), inverse_determinant);
    }
  }
  return true;
}

// The neighbors of each view, sorted, with dense view indices in the order of
// the view ids.
std::vector<std::vector<int>> NeighborLists(
    const std::unordered_map<ViewIdPair, TwoViewInfo>& view_pairs) {
  std::map<ViewId, int> index;
  for (const auto& view_pair : view_pairs) {
    index.emplace(view_pair.first.first, 0);
    index.emplace(view_pair.first.second, 0);
  }
  int num_views = 0;
  for (auto& view : index) view.second = num_views++;

  std::vector<std::vector<int>> neighbors(num_views);
  for (const auto& view_pair : view_pairs) {
    const int i = index[view_pair.first.first];
    const int j = index[view_pair.first.second];
    neighbors[i].push_back(j);
    neighbors[j].push_back(i);
  }
  for (auto& list : neighbors) std::sort(list.begin(), list.end());
  return neighbors;
}

// Two views joined by an edge are rigid, and a view with edges to two views of a
// rigid set belongs to it, because two rays determine a point. Returns the views
// reached in this way from the edge of start to its first neighbor. Sufficient
// for rigidity and linear in the number of edges.
std::vector<int> GrowRigidSet(const std::vector<std::vector<int>>& neighbors,
                              const int start) {
  std::vector<int> num_rigid_neighbors(neighbors.size(), 0);
  std::vector<bool> rigid(neighbors.size(), false);
  std::vector<int> queue;
  const auto add = [&](const int view) {
    rigid[view] = true;
    queue.push_back(view);
  };
  add(start);
  add(neighbors[start][0]);
  for (size_t head = 0; head < queue.size(); ++head) {
    for (const int neighbor : neighbors[queue[head]]) {
      if (!rigid[neighbor] && ++num_rigid_neighbors[neighbor] == 2) {
        add(neighbor);
      }
    }
  }
  return queue;
}

// The view with the most edges which is not excluded, or -1.
int BestConnectedView(const std::vector<std::vector<int>>& neighbors,
                      const std::vector<bool>& excluded) {
  int best = -1;
  for (int i = 0; i < neighbors.size(); ++i) {
    if (!excluded[i] &&
        (best < 0 || neighbors[i].size() > neighbors[best].size())) {
      best = i;
    }
  }
  return best;
}

}  // namespace

int NumViewsInLargeRigidSubgraph(
    const std::unordered_map<ViewIdPair, TwoViewInfo>& view_pairs) {
  // A set grown from an edge in a loosely attached part stays small, so a few
  // seeds are tried.
  static const int kMaxNumSeeds = 10;
  const std::vector<std::vector<int>> neighbors = NeighborLists(view_pairs);
  std::vector<bool> covered(neighbors.size(), false);
  int largest = 0;
  for (int i = 0; i < kMaxNumSeeds; ++i) {
    const int start = BestConnectedView(neighbors, covered);
    if (start < 0) {
      break;
    }
    const std::vector<int> rigid = GrowRigidSet(neighbors, start);
    for (const int view : rigid) covered[view] = true;
    largest = std::max<int>(largest, rigid.size());
  }
  return largest;
}

bool IsViewGraphParallelRigid(
    const std::unordered_map<ViewIdPair, TwoViewInfo>& view_pairs) {
  const std::vector<std::vector<int>> neighbors = NeighborLists(view_pairs);
  const int num_views = neighbors.size();
  if (num_views <= 2) {
    return true;
  }
  const int start =
      BestConnectedView(neighbors, std::vector<bool>(num_views, false));
  if (GrowRigidSet(neighbors, start).size() == num_views) {
    return true;
  }

  // The Laplacian of the constraints (|d|^2 I - d d^T) (c_j - c_i) = 0 for
  // random integer positions, as a sparse symmetric matrix of 3x3 blocks.
  std::mt19937 generator(5489u);
  std::vector<std::array<uint64_t, 3>> position(num_views);
  for (auto& p : position) {
    for (auto& value : p) value = generator() % kPrime;
  }
  std::vector<std::map<int, Block>> matrix(num_views);
  const auto block = [&matrix](const int i, const int j) -> Block& {
    return matrix[i].emplace(j, Block{}).first->second;
  };
  for (int i = 0; i < num_views; ++i) {
    for (const int j : neighbors[i]) {
      std::array<uint64_t, 3> d;
      for (int k = 0; k < 3; ++k) d[k] = Sub(position[j][k], position[i][k]);
      const uint64_t squared_norm =
          Add(Add(Mul(d[0], d[0]), Mul(d[1], d[1])), Mul(d[2], d[2]));
      for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) {
          const uint64_t value =
              Sub(r == c ? squared_norm : 0, Mul(d[r], d[c]));
          block(i, i)[3 * r + c] = Add(block(i, i)[3 * r + c], value);
          block(i, j)[3 * r + c] = Sub(block(i, j)[3 * r + c], value);
        }
      }
    }
  }

  // Remove the gauge: view 0 is fixed at the origin (its row and column are
  // dropped) and the scale is fixed along the edge to its first neighbor.
  const int anchor = 0;
  const int second = neighbors[anchor][0];
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      const uint64_t value = Mul(Sub(position[second][r], position[anchor][r]),
                                 Sub(position[second][c], position[anchor][c]));
      block(second, second)[3 * r + c] =
          Add(block(second, second)[3 * r + c], value);
    }
  }
  for (auto& row : matrix) row.erase(anchor);

  // Block Gaussian elimination, views of minimum degree first. The graph is
  // rigid if and only if every pivot block is invertible.
  std::set<std::pair<int, int>> by_degree;
  for (int i = 0; i < num_views; ++i) {
    if (i != anchor) by_degree.emplace(matrix[i].size(), i);
  }
  while (!by_degree.empty()) {
    const int pivot = by_degree.begin()->second;
    by_degree.erase(by_degree.begin());
    Block inverse;
    const auto diagonal = matrix[pivot].find(pivot);
    if (diagonal == matrix[pivot].end() ||
        !Invert(diagonal->second, &inverse)) {
      return false;
    }
    std::map<int, Block> row = std::move(matrix[pivot]);
    row.erase(pivot);
    for (const auto& left : row) {
      const int i = left.first;
      by_degree.erase({static_cast<int>(matrix[i].size()), i});
      const Block factor = Product(matrix[i].at(pivot), inverse);
      matrix[i].erase(pivot);
      for (const auto& right : row) {
        const Block update = Product(factor, right.second);
        Block& target = block(i, right.first);
        for (int k = 0; k < 9; ++k) target[k] = Sub(target[k], update[k]);
      }
      by_degree.emplace(matrix[i].size(), i);
    }
  }
  return true;
}

}  // namespace theia
