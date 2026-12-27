
#include "theia/sfm/sfm_wrapper.h"
#include "theia/matching/feature_correspondence.h"
#include "theia/sfm/reconstruction.h"
#include "theia/sfm/twoview_info.h"
#include "theia/sfm/view_graph/view_graph.h"
#include "theia/sfm/camera/camera.h"
#include "glog/logging.h"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <exception>
#include <thread>

namespace theia {

std::tuple<bool, TwoViewInfo, std::vector<int>> EstimateTwoViewInfoWrapper(
    const EstimateTwoViewInfoOptions& options,
    const CameraIntrinsicsPrior& intrinsics1,
    const CameraIntrinsicsPrior& intrinsics2,
    const std::vector<FeatureCorrespondence>& correspondences) {
  TwoViewInfo twoview_info;
  std::vector<int> inlier_indices;
  const bool success = EstimateTwoViewInfo(options,
                                           intrinsics1,
                                           intrinsics2,
                                           correspondences,
                                           &twoview_info,
                                           &inlier_indices);
  return std::make_tuple(success, twoview_info, inlier_indices);
}

std::tuple<std::vector<uint8_t>,
           std::vector<Eigen::Vector3d>,
           std::vector<Eigen::Vector3d>,
           std::vector<uint64_t>,
           std::vector<int>,
           std::vector<double>>
BulkEstimateTwoViewInfoWrapper(
    const EstimateTwoViewInfoOptions& options,
    const CameraIntrinsicsPrior& intrinsics1,
    const CameraIntrinsicsPrior& intrinsics2,
    const std::vector<uint64_t>& pair_offsets,
    const std::vector<FeatureCorrespondence>& correspondences,
    int num_threads) {
  const size_t num_pairs =
      pair_offsets.empty() ? 0 : pair_offsets.size() - 1;
  std::vector<uint8_t> success(num_pairs, 0);
  std::vector<Eigen::Vector3d> rotations(num_pairs, Eigen::Vector3d::Zero());
  std::vector<Eigen::Vector3d> positions(num_pairs, Eigen::Vector3d::Zero());
  std::vector<double> scales(num_pairs, -1.0);
  std::vector<std::vector<int>> pair_inliers(num_pairs);

  if (num_threads <= 0) {
    num_threads = static_cast<int>(std::thread::hardware_concurrency());
  }
  num_threads = std::max<int>(
      1, std::min<int>(num_threads, static_cast<int>(std::max<size_t>(num_pairs, 1))));

  std::atomic<size_t> next_pair{0};
  const auto process_pairs = [&]() {
    for (size_t p = next_pair.fetch_add(1); p < num_pairs;
         p = next_pair.fetch_add(1)) {
      const size_t begin = static_cast<size_t>(pair_offsets[p]);
      const size_t end = static_cast<size_t>(pair_offsets[p + 1]);
      if (end <= begin || end > correspondences.size()) {
        continue;
      }
      const std::vector<FeatureCorrespondence> corrs(
          correspondences.begin() + begin, correspondences.begin() + end);
      TwoViewInfo info;
      std::vector<int> inliers;
      if (EstimateTwoViewInfo(
              options, intrinsics1, intrinsics2, corrs, &info, &inliers)) {
        success[p] = 1;
        rotations[p] = info.rotation_2;
        positions[p] = info.position_2;
        scales[p] = info.scale_estimate;
        pair_inliers[p] = std::move(inliers);
      }
    }
  };

  if (num_threads == 1) {
    process_pairs();
  } else {
    std::vector<std::thread> workers;
    workers.reserve(num_threads);
    // An exception leaving a thread would terminate the process.
    std::vector<std::exception_ptr> errors(num_threads);
    for (int t = 0; t < num_threads; ++t) {
      workers.emplace_back([&process_pairs, &errors, t]() {
        try {
          process_pairs();
        } catch (...) {
          errors[t] = std::current_exception();
        }
      });
    }
    for (std::thread& worker : workers) {
      worker.join();
    }
    for (const std::exception_ptr& error : errors) {
      if (error) {
        std::rethrow_exception(error);
      }
    }
  }

  std::vector<uint64_t> inlier_offsets(num_pairs + 1, 0);
  size_t total_inliers = 0;
  for (size_t p = 0; p < num_pairs; ++p) {
    total_inliers += pair_inliers[p].size();
    inlier_offsets[p + 1] = total_inliers;
  }
  std::vector<int> inlier_indices;
  inlier_indices.reserve(total_inliers);
  for (size_t p = 0; p < num_pairs; ++p) {
    inlier_indices.insert(
        inlier_indices.end(), pair_inliers[p].begin(), pair_inliers[p].end());
  }

  return std::make_tuple(std::move(success),
                         std::move(rotations),
                         std::move(positions),
                         std::move(inlier_offsets),
                         std::move(inlier_indices),
                         std::move(scales));
}

std::tuple<bool, std::unordered_set<TrackId>>
SelectGoodTracksForBundleAdjustmentWrapper(
    const Reconstruction& reconstruction,
    const std::unordered_set<ViewId>& view_ids,
    const int long_track_length_threshold,
    const int image_grid_cell_size_pixels,
    const int min_num_optimized_tracks_per_view) {
  std::unordered_set<TrackId> tracks_to_optimize;
  const bool success =
      SelectGoodTracksForBundleAdjustment(reconstruction,
                                          view_ids,
                                          long_track_length_threshold,
                                          image_grid_cell_size_pixels,
                                          min_num_optimized_tracks_per_view,
                                          &tracks_to_optimize);
  return std::make_tuple(success, tracks_to_optimize);
}

int SetOutlierTracksToUnestimatedWrapper(
    const std::unordered_set<TrackId>& tracks,
    const double max_inlier_reprojection_error,
    const double min_triangulation_angle_degrees,
    Reconstruction& reconstruction) {
  int num_features_rm =
      SetOutlierTracksToUnestimated(tracks,
                                    max_inlier_reprojection_error,
                                    min_triangulation_angle_degrees,
                                    &reconstruction);
  return num_features_rm;
}

double ComputeMeanReprojectionErrorWrapper(
    const Reconstruction& reconstruction) {
  return ComputeMeanReprojectionError(reconstruction);
}

// Outputs the ViewId of all estimated views in the reconstruction.
std::unordered_set<ViewId> GetEstimatedViewsFromReconstructionWrapper(
    const Reconstruction& reconstruction) {
  std::unordered_set<ViewId> estimated_views;
  theia::GetEstimatedViewsFromReconstruction(reconstruction, &estimated_views);
  return estimated_views;
}

// Outputs the TrackId of all estimated tracks in the reconstruction.
std::unordered_set<TrackId> GetEstimatedTracksFromReconstructionWrapper(
    const Reconstruction& reconstruction) {
  std::unordered_set<TrackId> estimated_tracks;
  theia::GetEstimatedTracksFromReconstruction(reconstruction, &estimated_tracks);
  return estimated_tracks;
}

void AddFeatureCorrespondencesToTrackBuilderWrapper(
    const ViewId view_id1,
    const std::vector<Eigen::Vector2d>& features1,
    const ViewId view_id2,
    const std::vector<Eigen::Vector2d>& features2,
    TrackBuilder& track_builder) {
  CHECK_EQ(features1.size(), features2.size())
      << "The number of features in each view must be the same.";
  for (int i = 0; i < features1.size(); i++) {
    Feature feature1(features1[i].x(), features1[i].y());
    Feature feature2(features2[i].x(), features2[i].y());
    track_builder.AddFeatureCorrespondence(view_id1, feature1, view_id2, feature2);
  }
}

void AddFullFeatureCorrespondencesToTrackBuilderWrapper(
    const ViewId view_id1,
    const std::vector<Feature>& features1,
    const ViewId view_id2,
    const std::vector<Feature>& features2,
    TrackBuilder& track_builder) {
  CHECK_EQ(features1.size(), features2.size())
      << "The number of features in each view must be the same.";
  for (int i = 0; i < features1.size(); i++) {
    track_builder.AddFeatureCorrespondence(view_id1, features1[i], view_id2, features2[i]);
  }
}

void BulkAddViewGraphEdgesAndCorrespondencesWrapper(
    ViewGraph& view_graph,
    TrackBuilder& track_builder,
    const std::vector<ViewId>& view_ids1,
    const std::vector<ViewId>& view_ids2,
    const std::vector<TwoViewInfo>& twoview_infos,
    const std::vector<std::vector<Eigen::Vector2d>>& features1,
    const std::vector<std::vector<Eigen::Vector2d>>& features2) {
  const size_t num_edges = view_ids1.size();
  CHECK_EQ(view_ids2.size(), num_edges);
  CHECK_EQ(twoview_infos.size(), num_edges);
  CHECK_EQ(features1.size(), num_edges);
  CHECK_EQ(features2.size(), num_edges);
  for (size_t i = 0; i < num_edges; ++i) {
    view_graph.AddEdge(view_ids1[i], view_ids2[i], twoview_infos[i]);
    AddFeatureCorrespondencesToTrackBuilderWrapper(
        view_ids1[i], features1[i], view_ids2[i], features2[i], track_builder);
  }
}



void UpdateFeaturesInViewWrapper(
    const ViewId& view_id,
    const std::vector<TrackId>& track_ids,
    const std::vector<Eigen::Vector2d>& new_features,
    const std::vector<Eigen::Matrix2d>& covariances,
    Reconstruction& reconstruction) {
    
  const bool has_covariances = covariances.size() > 0;
  if (has_covariances > 0) {
    CHECK_EQ(new_features.size(), covariances.size())
        << "The number of new features must be the same as the number of covariances.";
  }

  auto view = reconstruction.MutableView(view_id);

  for (int i = 0; i < track_ids.size(); i++) {
    const TrackId track_id = track_ids[i];
    if (has_covariances) {
      view->UpdateFeature(track_id, Feature(new_features[i], covariances[i]));
    } else {
      view->UpdateFeature(track_id, Feature(new_features[i]));
    }
  }
}

std::tuple<std::vector<Eigen::Vector3d>,
           std::vector<Eigen::Vector3d>,
           std::vector<std::pair<TrackId, TrackId>>>
FindCommonTracksByFeatureInReconstructionsWrapper(
    const Reconstruction& reconstruction_ref,
    const Reconstruction& reconstruction_qry,
    const std::vector<std::pair<ViewId, ViewId>>& view_graph_matches_ref_qry) {
  std::vector<Eigen::Vector3d> points_ref;
  std::vector<Eigen::Vector3d> points_qry;
  std::vector<std::pair<TrackId, TrackId>> track_id_pairs;

  FindCommonTracksByFeatureInReconstructions(
      reconstruction_ref, reconstruction_qry, view_graph_matches_ref_qry, &points_ref, &points_qry, &track_id_pairs);
      
  return std::make_tuple(points_ref, points_qry, track_id_pairs);
}

void AddObservationsWrapper(
    const ViewId view_id,
    const std::vector<TrackId>& track_ids,
    const std::vector<Eigen::Vector2d>& features,
    Reconstruction& reconstruction) {

  CHECK_EQ(track_ids.size(), features.size())
      << "track_ids.size() must equal features.size()";

  for (int i = 0; i < track_ids.size(); i++) {
    const TrackId track_id = track_ids[i];
    const Feature feature(features[i]);
    reconstruction.AddObservation(view_id, track_id, feature);
  }
}

std::vector<TrackId> AddTracksWrapper(
    const std::vector<Eigen::Vector3d>& tracks,
    const std::vector<Eigen::Matrix<uint8_t, 3, 1>>& colors,
    Reconstruction& reconstruction) {

  CHECK_EQ(tracks.size(), colors.size())
      << "tracks.size() must equal colors.size()";

  std::vector<TrackId> track_ids(tracks.size());
  for (int i = 0; i < tracks.size(); i++) {
    track_ids[i] = reconstruction.AddTrack();
    auto mutable_track = reconstruction.MutableTrack(track_ids[i]);
    mutable_track->SetPoint(tracks[i].homogeneous());
    mutable_track->SetColor(colors[i]);
    mutable_track->SetEstimated(true);
  }

  return track_ids;
}

}  // namespace theia
