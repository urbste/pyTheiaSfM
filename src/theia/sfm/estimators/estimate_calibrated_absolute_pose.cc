// Copyright (C) 2015 The Regents of the University of California (Regents).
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

#include "theia/sfm/estimators/estimate_calibrated_absolute_pose.h"

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <memory>
#include <vector>

#include "theia/sfm/create_and_initialize_ransac_variant.h"
#include "theia/sfm/estimators/feature_correspondence_2d_3d.h"
#include "theia/sfm/estimators/ransac_simd_kernels.h"
#include "theia/sfm/pose/dls_pnp.h"
#include "theia/sfm/pose/mlpnp.h"
#include "theia/sfm/pose/perspective_three_point.h"
#include "theia/sfm/pose/refine_absolute_pose.h"
#include "theia/sfm/pose/sqpnp.h"
#include "theia/solvers/estimator.h"
#include "theia/solvers/sample_consensus_estimator.h"
#include "theia/util/util.h"

namespace theia {
namespace {

using Eigen::Matrix3d;
using Eigen::Vector3d;

// An estimator for computing the absolute pose from 3 feature
// correspondences. The feature correspondences should be normalized by the
// focal length with the principal point at (0, 0).
class CalibratedAbsolutePoseEstimator
    : public Estimator<FeatureCorrespondence2D3D, CalibratedAbsolutePose> {
 public:
  CalibratedAbsolutePoseEstimator() : pnp_type_(PnPType::KNEIP) {

  }

  CalibratedAbsolutePoseEstimator(const PnPType& pnp_type) : pnp_type_(pnp_type) {}
  double SampleSize() const {
    return pnp_type_ == PnPType::MLPnP ? kMLPnPMinimumPoints : 3;
  }

  // Estimates candidate absolute poses from correspondences.
  bool EstimateModel(
      const std::vector<FeatureCorrespondence2D3D>& correspondences,
      std::vector<CalibratedAbsolutePose>* absolute_poses) const {
    const int sample_size = static_cast<int>(SampleSize());
    std::vector<Eigen::Vector2d> features(sample_size);
    std::vector<Eigen::Vector3d> world_points(sample_size);
    for (int i = 0; i < sample_size; ++i) {
        features[i] = correspondences[i].feature;
        world_points[i] = correspondences[i].world_point;
    }

    std::vector<Eigen::Matrix3d> rotations;
    std::vector<Eigen::Vector3d> translations;
    std::vector<Eigen::Quaterniond> quats;

    if (pnp_type_ == PnPType::KNEIP) {
        if (!PoseFromThreePoints(
                features, world_points, &rotations, &translations)) {
          return false;
        }
    } else if (pnp_type_ == PnPType::DLS) {
        if (!DlsPnp(features, world_points, &quats, &translations)) {
            return false;
        }
        for (const auto& q : quats) {
            rotations.push_back(q.matrix());
        }
    } else if (pnp_type_ == PnPType::SQPnP) {
      if (!SQPnP(features, world_points, &quats, &translations)) {
          return false;
      }
      for (const auto& q : quats) {
          rotations.push_back(q.matrix());
      }
    } else if (pnp_type_ == PnPType::MLPnP) {
      Eigen::Matrix3d rotation;
      Eigen::Vector3d translation;
      if (!MLPnP(features, {}, world_points, &rotation, &translation)) {
        return false;
      }
      rotations.push_back(rotation);
      translations.push_back(translation);
    }

    for (size_t i = 0; i < rotations.size(); i++) {
      CalibratedAbsolutePose pose;
      pose.rotation = rotations[i];
      pose.position = -pose.rotation.transpose() * translations[i];
      absolute_poses->emplace_back(pose);
    }

    return absolute_poses->size() > 0;
  }

  bool RefineModel(const std::vector<FeatureCorrespondence2D3D>& correspondences,
                   const double error_thresh,
                   CalibratedAbsolutePose* absolute_pose) const {
    std::vector<Eigen::Vector2d> features(correspondences.size());
    std::vector<Eigen::Vector3d> world_points(correspondences.size());
    for (size_t i = 0; i < correspondences.size(); ++i) {
      features[i] = correspondences[i].feature;
      world_points[i] = correspondences[i].world_point;
    }
    // Dense 6-DoF reprojection LM (PoseLib-style); avoids Ceres Reconstruction
    // setup per LO call.
    return RefineAbsolutePoseReprojection(features,
                                          world_points,
                                          error_thresh,
                                          &absolute_pose->rotation,
                                          &absolute_pose->position);
  }


  // The error for a correspondences given an absolute pose. This is the squared
  // reprojection error.
  double Error(const FeatureCorrespondence2D3D& correspondence,
               const CalibratedAbsolutePose& absolute_pose) const {
    // The reprojected point is computed as R * (X - c) where R is the camera
    // rotation, c is the position, and X is the 3D point.
    const Eigen::Vector2d reprojected_feature =
        (absolute_pose.rotation *
         (correspondence.world_point - absolute_pose.position))
            .hnormalized();
    return (reprojected_feature - correspondence.feature).squaredNorm();
  }

  // Vectorized reprojection residuals for all correspondences at once. Packs
  // 3D world points and 2D features in SoA layout lazily on first call and
  // computes R * X + t (with t = -R * position) in a single tight pass with
  // zero intermediate allocations.
  std::vector<double> Residuals(
      const std::vector<FeatureCorrespondence2D3D>& correspondences,
      const CalibratedAbsolutePose& absolute_pose) const override {
    EnsureCache(correspondences);
    const size_t n = cached_wx_.size();
    std::vector<double> residuals(n);
    if (n == 0) {
      return residuals;
    }

    const Matrix3d& R = absolute_pose.rotation;
    const Vector3d t = -R * absolute_pose.position;
    const double P[12] = {R(0, 0), R(0, 1), R(0, 2), t.x(),
                          R(1, 0), R(1, 1), R(1, 2), t.y(),
                          R(2, 0), R(2, 1), R(2, 2), t.z()};
    ReprojectionResidualsSimd(P,
                              cached_wx_.data(),
                              cached_wy_.data(),
                              cached_wz_.data(),
                              cached_fx_.data(),
                              cached_fy_.data(),
                              n,
                              residuals.data());
    return residuals;
  }

  bool SupportsFastScore() const override { return true; }

  double FastScore(
      const std::vector<FeatureCorrespondence2D3D>& correspondences,
      const CalibratedAbsolutePose& absolute_pose,
      const double error_thresh,
      const bool use_mle,
      const double best_cost) const override {
    EnsureCache(correspondences);
    const size_t n = cached_wx_.size();
    if (n == 0) {
      return 0.0;
    }

    const Matrix3d& R = absolute_pose.rotation;
    const Vector3d t = -R * absolute_pose.position;
    const double P[12] = {R(0, 0), R(0, 1), R(0, 2), t.x(),
                          R(1, 0), R(1, 1), R(1, 2), t.y(),
                          R(2, 0), R(2, 1), R(2, 2), t.z()};
    return ReprojectionFastScoreSimd(P,
                                     cached_wx_.data(),
                                     cached_wy_.data(),
                                     cached_wz_.data(),
                                     cached_fx_.data(),
                                     cached_fy_.data(),
                                     n,
                                     error_thresh,
                                     use_mle,
                                     best_cost);
  }

 private:
  void EnsureCache(
      const std::vector<FeatureCorrespondence2D3D>& correspondences) const {
    const size_t n = correspondences.size();
    if (cached_correspondences_ != &correspondences ||
        cached_data_ != correspondences.data() || cached_wx_.size() != n) {
      cached_wx_.resize(n);
      cached_wy_.resize(n);
      cached_wz_.resize(n);
      cached_fx_.resize(n);
      cached_fy_.resize(n);
      for (size_t i = 0; i < n; ++i) {
        cached_wx_[i] = correspondences[i].world_point.x();
        cached_wy_[i] = correspondences[i].world_point.y();
        cached_wz_[i] = correspondences[i].world_point.z();
        cached_fx_[i] = correspondences[i].feature.x();
        cached_fy_[i] = correspondences[i].feature.y();
      }
      cached_correspondences_ = &correspondences;
      cached_data_ = correspondences.data();
    }
  }

  PnPType pnp_type_;
  mutable std::vector<double> cached_wx_, cached_wy_, cached_wz_, cached_fx_,
      cached_fy_;
  mutable const std::vector<FeatureCorrespondence2D3D>*
      cached_correspondences_ = nullptr;
  mutable const FeatureCorrespondence2D3D* cached_data_ = nullptr;
  DISALLOW_COPY_AND_ASSIGN(CalibratedAbsolutePoseEstimator);
};

}  // namespace

bool EstimateCalibratedAbsolutePose(
    const RansacParameters& ransac_params,
    const RansacType& ransac_type,
    const PnPType& pnp_type,
    const std::vector<FeatureCorrespondence2D3D>& normalized_correspondences,
    CalibratedAbsolutePose* absolute_pose,
    RansacSummary* ransac_summary) {
  CalibratedAbsolutePoseEstimator absolute_pose_estimator(pnp_type);
  std::unique_ptr<SampleConsensusEstimator<CalibratedAbsolutePoseEstimator> >
      ransac = CreateAndInitializeRansacVariant(
          ransac_type, ransac_params, absolute_pose_estimator);
  // Estimate the absolute pose.
  return ransac->Estimate(
      normalized_correspondences, absolute_pose, ransac_summary);
}

}  // namespace theia
