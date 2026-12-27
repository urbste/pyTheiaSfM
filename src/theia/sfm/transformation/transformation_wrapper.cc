#include <stdexcept>
#include "theia/sfm/transformation/transformation_wrapper.h"
#include "theia/sfm/similarity_transformation.h"
#include "theia/sfm/transformation/align_point_clouds.h"
#include "theia/sfm/transformation/align_reconstructions.h"
#include "theia/sfm/transformation/align_rotations.h"
#include "theia/sfm/transformation/cross_reconstruction_sim3_pose_graph_optimizer.h"
#include "theia/sfm/transformation/gdls_similarity_transform.h"
#include "theia/sfm/transformation/sim3_pose_from_view.h"
#include "theia/sfm/transformation/transform_reconstruction.h"

namespace theia {

std::tuple<Eigen::Matrix3d, Eigen::Vector3d, double>
AlignPointCloudsUmeyamaWrapper(const std::vector<Eigen::Vector3d>& left,
                               const std::vector<Eigen::Vector3d>& right) {
  Eigen::Matrix3d rotation;
  Eigen::Vector3d translation;
  double scale;
  AlignPointCloudsUmeyama(left, right, &rotation, &translation, &scale);
  return std::make_tuple(rotation, translation, scale);
}

std::tuple<Eigen::Matrix3d, Eigen::Vector3d, double>
AlignPointCloudsUmeyamaWithWeightsWrapper(
    const std::vector<Eigen::Vector3d>& left,
    const std::vector<Eigen::Vector3d>& right,
    const std::vector<double>& weights) {
  Eigen::Matrix3d rotation;
  Eigen::Vector3d translation;
  double scale;
  AlignPointCloudsUmeyamaWithWeights(
      left, right, weights, &rotation, &translation, &scale);
  return std::make_tuple(rotation, translation, scale);
}

std::tuple<std::vector<Eigen::Vector4d>,
           std::vector<Eigen::Vector3d>,
           std::vector<double>>
GdlsSimilarityTransformWrapper(
    const std::vector<Eigen::Vector3d>& ray_origin,
    const std::vector<Eigen::Vector3d>& ray_direction,
    const std::vector<Eigen::Vector3d>& world_point) {
  std::vector<Eigen::Quaterniond> solution_rotation_q;
  std::vector<Eigen::Vector3d> solution_translation;
  std::vector<double> solution_scale;
  GdlsSimilarityTransform(ray_origin,
                          ray_direction,
                          world_point,
                          &solution_rotation_q,
                          &solution_translation,
                          &solution_scale);

  std::vector<Eigen::Vector4d> solution_rotation;
  for (int i = 0; i < solution_rotation_q.size(); ++i) {
    Eigen::Vector4d tmp;
    tmp(0, 0) = solution_rotation_q[i].w();
    tmp(1, 0) = solution_rotation_q[i].x();
    tmp(2, 0) = solution_rotation_q[i].y();
    tmp(3, 0) = solution_rotation_q[i].z();
    solution_rotation.push_back(tmp);
  }

  return std::make_tuple(
      solution_rotation, solution_translation, solution_scale);
}

std::vector<Eigen::Vector3d> AlignRotationsWrapper(
    const std::vector<Eigen::Vector3d>& gt_rotation) {
  std::vector<Eigen::Vector3d> rotation;
  AlignRotations(gt_rotation, &rotation);
  return rotation;
}

std::tuple<Eigen::Matrix3d, Eigen::Vector3d, double>
AlignReconstructionsWrapper(const Reconstruction& fixed_reconstruction,
                            Reconstruction& variable_reconstruction) {
  bool success = false;
  SimilarityTransformation res = AlignReconstructions(
      fixed_reconstruction, &variable_reconstruction, &success);
  if (!success) {
    throw std::runtime_error(
        "AlignReconstructions: the positions of the common views do not "
        "determine a similarity transformation (at least 3 views which are not "
        "on a line). variable_reconstruction is unchanged.");
  }
  return std::make_tuple(res.rotation, res.translation, res.scale);
}

std::tuple<Eigen::Matrix3d, Eigen::Vector3d, double>
AlignReconstructionsRobustWrapper(const double robust_error_threshold,
                                  const Reconstruction& fixed_reconstruction,
                                  Reconstruction& variable_reconstruction) {
  bool success = false;
  SimilarityTransformation res =
      AlignReconstructionsRobust(robust_error_threshold,
                                 fixed_reconstruction,
                                 &variable_reconstruction,
                                 &success);
  if (!success) {
    throw std::runtime_error(
        "AlignReconstructionsRobust: no similarity transformation found (at "
        "least 4 common views which are not on a line are needed). "
        "variable_reconstruction is unchanged.");
  }
  return std::make_tuple(res.rotation, res.translation, res.scale);
}

void TransformReconstructionWrapper(Reconstruction& reconstruction,
                                    const Eigen::Matrix3d& rotation,
                                    const Eigen::Vector3d& translation,
                                    const double scale) {
  TransformReconstruction(rotation, translation, scale, &reconstruction);
}

void TransformReconstructionWrapper4(Reconstruction& reconstruction,
  const Eigen::Matrix4d& transformation) {
  TransformReconstruction(transformation, &reconstruction);
}

// SIM3 Point Cloud Alignment Wrapper Implementations
Sim3AlignmentSummary OptimizeAlignmentSim3Wrapper(
    const std::vector<Eigen::Vector3d>& source_points,
    const std::vector<Eigen::Vector3d>& target_points,
    const Sim3AlignmentOptions& options) {
  return OptimizeAlignmentSim3(source_points, target_points, options);
}

Sophus::Vector7d Sim3FromRotationTranslationScaleWrapper(
    const Eigen::Matrix3d& rotation,
    const Eigen::Vector3d& translation,
    double scale) {
  return Sim3FromRotationTranslationScale(rotation, translation, scale);
}

std::tuple<Eigen::Matrix3d, Eigen::Vector3d, double> Sim3ToRotationTranslationScaleWrapper(
    const Sophus::Vector7d& sim3_params) {
  Eigen::Matrix3d rotation;
  Eigen::Vector3d translation;
  double scale;
  Sim3ToRotationTranslationScale(sim3_params, &rotation, &translation, &scale);
  return std::make_tuple(rotation, translation, scale);
}

Eigen::Matrix4d Sim3ToHomogeneousMatrixWrapper(
    const Sophus::Vector7d& sim3_params) {
  // Create SIM3 object from parameters
  Sophus::Sim3d sim3 = Sophus::Sim3d::exp(sim3_params);
  
  // Get the 4x4 homogeneous transformation matrix
  return sim3.matrix();
}

std::pair<bool, CrossReconstructionPoseGraphSummary>
AlignReconstructionsWithPoseGraphWrapper(
    const Reconstruction& fixed_reconstruction,
    Reconstruction& variable_reconstruction,
    const CrossReconstructionConstraints& constraints,
    const CrossReconstructionPoseGraphOptions& options,
    const bool apply_to_variable_reconstruction) {
  CrossReconstructionPoseGraphSummary summary;
  const bool ok = AlignReconstructionsWithPoseGraph(
      fixed_reconstruction,
      &variable_reconstruction,
      constraints,
      options,
      &summary,
      apply_to_variable_reconstruction);
  return std::make_pair(ok, summary);
}

Sophus::Vector7d GetSim3LieFromViewWrapper(const View& view) {
  return GetSim3LieFromView(view);
}

Sophus::Vector7d RelativeSim3BetweenViewsWrapper(const View& view_i,
                                                 const View& view_j) {
  const Sophus::Sim3d S_i = GetSim3PoseFromView(view_i);
  const Sophus::Sim3d S_j = GetSim3PoseFromView(view_j);
  return (S_i.inverse() * S_j).log();
}

std::pair<bool, CrossReconstructionPoseGraphSummary>
CrossReconstructionSim3PoseGraphOptimizerOptimizeWrapper(
    CrossReconstructionSim3PoseGraphOptimizer& optimizer) {
  CrossReconstructionPoseGraphSummary summary;
  const bool ok = optimizer.Optimize(&summary);
  return std::make_pair(ok, summary);
}

}  // namespace theia
