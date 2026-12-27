// Copyright (C) 2026, Steffen Urban
// All rights reserved.
//
// BSD-style license (see LICENSE).

#ifndef THEIA_OPT_PROBLEM_H_
#define THEIA_OPT_PROBLEM_H_

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <memory>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "theia/opt/cost_function.h"
#include "theia/opt/loss_function.h"
#include "theia/opt/manifold.h"
#include "theia/opt/solver_types.h"

namespace theia {
namespace opt {

// Compressed Row Storage matrix (matches ceres::CRSMatrix layout).
struct CRSMatrix {
  int num_rows = 0;
  int num_cols = 0;
  std::vector<int> rows;
  std::vector<int> cols;
  std::vector<double> values;
};

// Ordered groups of parameter block pointers (for Schur elimination ordering).
class ParameterBlockOrdering {
 public:
  bool AddElementToGroup(const double* element, int group) {
    Remove(element);
    element_to_group_[element] = group;
    group_to_elements_[group].insert(element);
    return true;
  }

  bool Remove(const double* element) {
    auto it = element_to_group_.find(element);
    if (it == element_to_group_.end()) return false;
    auto git = group_to_elements_.find(it->second);
    if (git != group_to_elements_.end()) {
      git->second.erase(element);
      if (git->second.empty()) group_to_elements_.erase(git);
    }
    element_to_group_.erase(it);
    return true;
  }

  void Clear() {
    element_to_group_.clear();
    group_to_elements_.clear();
  }

  void Reverse() {
    if (group_to_elements_.empty()) return;
    std::vector<int> group_ids;
    group_ids.reserve(group_to_elements_.size());
    for (const auto& kv : group_to_elements_) group_ids.push_back(kv.first);
    std::map<int, std::unordered_set<const double*>> new_map;
    const size_t n = group_ids.size();
    for (size_t i = 0; i < n; ++i) {
      const int old_g = group_ids[i];
      const int new_g = group_ids[n - 1 - i];
      new_map[new_g] = std::move(group_to_elements_[old_g]);
      for (const double* elem : new_map[new_g]) {
        element_to_group_[elem] = new_g;
      }
    }
    group_to_elements_ = std::move(new_map);
  }

  int GroupId(const double* element) const {
    auto it = element_to_group_.find(element);
    return it == element_to_group_.end() ? -1 : it->second;
  }

  bool IsMember(const double* element) const {
    return element_to_group_.count(element) > 0;
  }

  int GroupSize(int group) const {
    auto it = group_to_elements_.find(group);
    return it == group_to_elements_.end()
               ? 0
               : static_cast<int>(it->second.size());
  }

  int NumGroups() const { return static_cast<int>(group_to_elements_.size()); }
  int NumElements() const { return static_cast<int>(element_to_group_.size()); }

  const std::map<int, std::unordered_set<const double*>>& group_to_elements()
      const {
    return group_to_elements_;
  }

 private:
  std::unordered_map<const double*, int> element_to_group_;
  std::map<int, std::unordered_set<const double*>> group_to_elements_;
};

struct ParameterBlockInfo {
  double* values = nullptr;
  int size = 0;
  bool is_constant = false;
  const Manifold* manifold = nullptr;
  std::vector<double> lower_bounds;
  std::vector<double> upper_bounds;
  bool has_bounds = false;

  int AmbientSize() const { return size; }
  int TangentSize() const {
    return manifold != nullptr ? manifold->TangentSize() : size;
  }
};

struct ResidualBlockInfo {
  CostFunction* cost_function = nullptr;
  LossFunction* loss_function = nullptr;
  std::vector<double*> parameter_blocks;
  bool active = true;
};

using ResidualBlockId = ResidualBlockInfo*;

// Nonlinear least-squares Problem container (drop-in replacement for
// ceres::Problem).
class Problem {
 public:
  struct Options {
    Ownership cost_function_ownership = TAKE_OWNERSHIP;
    Ownership loss_function_ownership = TAKE_OWNERSHIP;
    Ownership manifold_ownership = TAKE_OWNERSHIP;
    bool enable_fast_removal = false;
  };

  struct EvaluateOptions {
    std::vector<double*> parameter_blocks;
    std::vector<ResidualBlockId> residual_blocks;
    bool apply_loss_function = true;
    int num_threads = 1;  // Accepted but ignored.
  };

  Problem() : options_() {}
  explicit Problem(const Options& options) : options_(options) {}

  Problem(const Problem&) = delete;
  Problem& operator=(const Problem&) = delete;

  ~Problem() {
    if (options_.cost_function_ownership == TAKE_OWNERSHIP) {
      for (CostFunction* cf : owned_cost_functions_) delete cf;
    }
    if (options_.loss_function_ownership == TAKE_OWNERSHIP) {
      for (LossFunction* lf : owned_loss_functions_) delete lf;
    }
    if (options_.manifold_ownership == TAKE_OWNERSHIP) {
      for (const Manifold* m : owned_manifolds_) delete m;
    }
  }

  void AddParameterBlock(double* values,
                         int size,
                         Manifold* manifold = nullptr) {
    auto it = param_map_.find(values);
    if (it == param_map_.end()) {
      auto info = std::make_unique<ParameterBlockInfo>();
      info->values = values;
      info->size = size;
      info->manifold = manifold;
      if (manifold != nullptr &&
          options_.manifold_ownership == TAKE_OWNERSHIP) {
        owned_manifolds_.insert(manifold);
      }
      param_map_[values] = info.get();
      param_blocks_.push_back(std::move(info));
    } else if (manifold != nullptr) {
      SetManifold(values, manifold);
    }
  }

  ResidualBlockId AddResidualBlock(
      CostFunction* cost_function,
      LossFunction* loss_function,
      const std::vector<double*>& parameter_blocks) {
    const auto& sizes = cost_function->parameter_block_sizes();
    for (size_t i = 0; i < parameter_blocks.size(); ++i) {
      if (!HasParameterBlock(parameter_blocks[i])) {
        AddParameterBlock(parameter_blocks[i], sizes[i]);
      }
    }
    if (options_.cost_function_ownership == TAKE_OWNERSHIP &&
        cost_function != nullptr) {
      owned_cost_functions_.insert(cost_function);
    }
    if (options_.loss_function_ownership == TAKE_OWNERSHIP &&
        loss_function != nullptr) {
      owned_loss_functions_.insert(loss_function);
    }
    auto rb = std::make_unique<ResidualBlockInfo>();
    rb->cost_function = cost_function;
    rb->loss_function = loss_function;
    rb->parameter_blocks = parameter_blocks;
    rb->active = true;
    ResidualBlockId id = rb.get();
    residual_blocks_.push_back(std::move(rb));
    ++active_residual_blocks_;
    return id;
  }

  template <typename... Ts>
  ResidualBlockId AddResidualBlock(CostFunction* cost_function,
                                   LossFunction* loss_function,
                                   double* x0,
                                   Ts*... xs) {
    std::vector<double*> blocks = {x0, xs...};
    return AddResidualBlock(cost_function, loss_function, blocks);
  }

  void RemoveResidualBlock(ResidualBlockId residual_block) {
    if (residual_block != nullptr && residual_block->active) {
      residual_block->active = false;
      --active_residual_blocks_;
    }
  }

  void SetParameterBlockConstant(const double* values) {
    auto it = param_map_.find(values);
    if (it != param_map_.end()) it->second->is_constant = true;
  }

  void SetParameterBlockVariable(double* values) {
    auto it = param_map_.find(values);
    if (it != param_map_.end()) it->second->is_constant = false;
  }

  bool IsParameterBlockConstant(const double* values) const {
    auto it = param_map_.find(values);
    return it != param_map_.end() && it->second->is_constant;
  }

  bool HasParameterBlock(const double* values) const {
    return param_map_.count(values) > 0;
  }

  void SetManifold(double* values, Manifold* manifold) {
    auto it = param_map_.find(values);
    if (it == param_map_.end()) return;
    it->second->manifold = manifold;
    if (manifold != nullptr && options_.manifold_ownership == TAKE_OWNERSHIP) {
      owned_manifolds_.insert(manifold);
    }
  }

  const Manifold* GetManifold(const double* values) const {
    auto it = param_map_.find(values);
    return it == param_map_.end() ? nullptr : it->second->manifold;
  }

  void SetParameterLowerBound(double* values, int index, double lower_bound) {
    auto it = param_map_.find(values);
    if (it == param_map_.end()) return;
    auto* info = it->second;
    if (!info->has_bounds) {
      info->lower_bounds.assign(info->size,
                                -std::numeric_limits<double>::infinity());
      info->upper_bounds.assign(info->size,
                                std::numeric_limits<double>::infinity());
      info->has_bounds = true;
    }
    if (index >= 0 && index < info->size) {
      info->lower_bounds[index] = lower_bound;
    }
  }

  void SetParameterUpperBound(double* values, int index, double upper_bound) {
    auto it = param_map_.find(values);
    if (it == param_map_.end()) return;
    auto* info = it->second;
    if (!info->has_bounds) {
      info->lower_bounds.assign(info->size,
                                -std::numeric_limits<double>::infinity());
      info->upper_bounds.assign(info->size,
                                std::numeric_limits<double>::infinity());
      info->has_bounds = true;
    }
    if (index >= 0 && index < info->size) {
      info->upper_bounds[index] = upper_bound;
    }
  }

  int NumParameterBlocks() const {
    return static_cast<int>(param_blocks_.size());
  }
  int NumResidualBlocks() const { return active_residual_blocks_; }

  void GetParameterBlocks(std::vector<double*>* parameter_blocks) const {
    parameter_blocks->clear();
    parameter_blocks->reserve(param_blocks_.size());
    for (const auto& pb : param_blocks_) {
      parameter_blocks->push_back(pb->values);
    }
  }

  const ParameterBlockInfo* GetParameterBlockInfo(const double* values) const {
    auto it = param_map_.find(values);
    return it == param_map_.end() ? nullptr : it->second;
  }

  const std::vector<std::unique_ptr<ParameterBlockInfo>>& parameter_blocks()
      const {
    return param_blocks_;
  }
  const std::vector<std::unique_ptr<ResidualBlockInfo>>& residual_blocks()
      const {
    return residual_blocks_;
  }

  // Evaluate cost, residuals, gradient, and/or sparse Jacobian in CRS format.
  bool Evaluate(const EvaluateOptions& evaluate_options,
                double* cost,
                std::vector<double>* residuals,
                std::vector<double>* gradient,
                CRSMatrix* jacobian) const;

 private:
  Options options_;
  std::vector<std::unique_ptr<ParameterBlockInfo>> param_blocks_;
  std::unordered_map<const double*, ParameterBlockInfo*> param_map_;
  std::vector<std::unique_ptr<ResidualBlockInfo>> residual_blocks_;
  int active_residual_blocks_ = 0;

  std::unordered_set<CostFunction*> owned_cost_functions_;
  std::unordered_set<LossFunction*> owned_loss_functions_;
  std::unordered_set<const Manifold*> owned_manifolds_;
};

}  // namespace opt
}  // namespace theia

#endif  // THEIA_OPT_PROBLEM_H_
