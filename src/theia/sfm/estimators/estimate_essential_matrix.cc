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

#include "theia/sfm/estimators/estimate_essential_matrix.h"

#include <Eigen/Core>
#include <vector>

#include "theia/matching/feature_correspondence.h"
#include "theia/sfm/estimators/ransac_simd_kernels.h"
#include "theia/sfm/pose/five_point_relative_pose.h"
#include "theia/sfm/pose/five_point_relative_pose_sturm.h"
#include "theia/sfm/pose/util.h"
#include "theia/solvers/estimator.h"
#include "theia/util/util.h"

namespace theia {
namespace {

// An estimator for computing the essential matrix from 5 feature
// correspondences. The feature correspondences should be normalized
// by the focal length with the principal point at (0, 0).
class EssentialMatrixEstimator
    : public Estimator<FeatureCorrespondence, Eigen::Matrix3d> {
 public:
  explicit EssentialMatrixEstimator(const bool use_sturm_5pt = true)
      : use_sturm_5pt_(use_sturm_5pt) {}

  // 5 correspondences are needed to determine an essential matrix.
  double SampleSize() const { return 5; }

  // Estimates candidate essential matrices from correspondences. See
  // RelativePoseEstimator::EstimateModel (estimate_relative_pose.cc) for why
  // the Sturm solver is only used for exactly-5-point samples.
  bool EstimateModel(const std::vector<FeatureCorrespondence>& correspondences,
                     std::vector<Eigen::Matrix3d>* essential_matrices) const {
    if (use_sturm_5pt_ && correspondences.size() == 5) {
      Eigen::Vector3d x1h[5], x2h[5];
      for (int i = 0; i < 5; i++) {
        x1h[i] = correspondences[i].feature1.point_.homogeneous();
        x2h[i] = correspondences[i].feature2.point_.homogeneous();
      }
      Eigen::Matrix3d emats[10];
      const int n_sols = FivePointRelativePoseSturm(x1h, x2h, emats);
      if (n_sols == 0) {
        return false;
      }
      essential_matrices->assign(emats, emats + n_sols);
      return true;
    }

    std::vector<Eigen::Vector2d> image1_points, image2_points;
    image1_points.reserve(correspondences.size());
    image2_points.reserve(correspondences.size());
    for (int i = 0; i < correspondences.size(); i++) {
      image1_points.emplace_back(correspondences[i].feature1.point_);
      image2_points.emplace_back(correspondences[i].feature2.point_);
    }

    return FivePointRelativePose(
        image1_points, image2_points, essential_matrices);
  }

  // The error for a correspondences given a model. This is the squared sampson
  // error.
  double Error(const FeatureCorrespondence& correspondence,
               const Eigen::Matrix3d& essential_matrix) const {
    return SquaredSampsonDistance(essential_matrix,
                                  correspondence.feature1.point_,
                                  correspondence.feature2.point_);
  }

  // Vectorized Sampson residuals for all correspondences at once. Packs the
  // point coordinates in SoA layout lazily on first call and reuses them
  // across RANSAC iterations with zero intermediate allocations.
  std::vector<double> Residuals(
      const std::vector<FeatureCorrespondence>& correspondences,
      const Eigen::Matrix3d& essential_matrix) const override {
    EnsureCache(correspondences);
    const size_t n = cached_x1_.size();
    std::vector<double> residuals(n);
    if (n == 0) {
      return residuals;
    }

    const double F[9] = {essential_matrix(0, 0), essential_matrix(0, 1),
                         essential_matrix(0, 2), essential_matrix(1, 0),
                         essential_matrix(1, 1), essential_matrix(1, 2),
                         essential_matrix(2, 0), essential_matrix(2, 1),
                         essential_matrix(2, 2)};
    SampsonResidualsSimd(F,
                         cached_x1_.data(),
                         cached_y1_.data(),
                         cached_x2_.data(),
                         cached_y2_.data(),
                         n,
                         residuals.data());
    return residuals;
  }

  bool SupportsFastScore() const override { return true; }

  double FastScore(const std::vector<FeatureCorrespondence>& correspondences,
                   const Eigen::Matrix3d& essential_matrix,
                   const double error_thresh,
                   const bool use_mle,
                   const double best_cost) const override {
    EnsureCache(correspondences);
    const size_t n = cached_x1_.size();
    if (n == 0) {
      return 0.0;
    }

    const double F[9] = {essential_matrix(0, 0), essential_matrix(0, 1),
                         essential_matrix(0, 2), essential_matrix(1, 0),
                         essential_matrix(1, 1), essential_matrix(1, 2),
                         essential_matrix(2, 0), essential_matrix(2, 1),
                         essential_matrix(2, 2)};
    return SampsonFastScoreSimd(F,
                                cached_x1_.data(),
                                cached_y1_.data(),
                                cached_x2_.data(),
                                cached_y2_.data(),
                                n,
                                error_thresh,
                                use_mle,
                                best_cost);
  }

 private:
  void EnsureCache(
      const std::vector<FeatureCorrespondence>& correspondences) const {
    const size_t n = correspondences.size();
    if (cached_correspondences_ != &correspondences ||
        cached_data_ != correspondences.data() || cached_x1_.size() != n) {
      cached_x1_.resize(n);
      cached_y1_.resize(n);
      cached_x2_.resize(n);
      cached_y2_.resize(n);
      for (size_t i = 0; i < n; ++i) {
        cached_x1_[i] = correspondences[i].feature1.point_.x();
        cached_y1_[i] = correspondences[i].feature1.point_.y();
        cached_x2_[i] = correspondences[i].feature2.point_.x();
        cached_y2_[i] = correspondences[i].feature2.point_.y();
      }
      cached_correspondences_ = &correspondences;
      cached_data_ = correspondences.data();
    }
  }

  const bool use_sturm_5pt_;
  mutable std::vector<double> cached_x1_, cached_y1_, cached_x2_, cached_y2_;
  mutable const std::vector<FeatureCorrespondence>* cached_correspondences_ =
      nullptr;
  mutable const FeatureCorrespondence* cached_data_ = nullptr;

  DISALLOW_COPY_AND_ASSIGN(EssentialMatrixEstimator);
};

}  // namespace

bool EstimateEssentialMatrix(
    const RansacParameters& ransac_params,
    const RansacType& ransac_type,
    const std::vector<FeatureCorrespondence>& normalized_correspondences,
    Eigen::Matrix3d* essential_matrix,
    RansacSummary* ransac_summary) {
  EssentialMatrixEstimator essential_matrix_estimator(
      ransac_params.use_sturm_5pt);
  std::unique_ptr<SampleConsensusEstimator<EssentialMatrixEstimator> > ransac =
      CreateAndInitializeRansacVariant(
          ransac_type, ransac_params, essential_matrix_estimator);

  // Estimate essential matrix.
  return ransac->Estimate(
      normalized_correspondences, essential_matrix, ransac_summary);
}

}  // namespace theia
