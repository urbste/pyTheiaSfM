// Copyright (C) 2026, Steffen Urban
// All rights reserved.
//
// BSD-style license (see LICENSE).

#ifndef THEIA_OPT_COST_FUNCTION_H_
#define THEIA_OPT_COST_FUNCTION_H_

#include <array>
#include <cstdint>
#include <memory>
#include <tuple>
#include <utility>
#include <vector>

#include "theia/math/jet.h"
#include "theia/opt/solver_types.h"

namespace theia {
namespace opt {

class CostFunction {
 public:
  virtual ~CostFunction() = default;

  virtual bool Evaluate(double const* const* parameters,
                        double* residuals,
                        double** jacobians) const = 0;

  const std::vector<int32_t>& parameter_block_sizes() const {
    return parameter_block_sizes_;
  }
  int num_residuals() const { return num_residuals_; }

 protected:
  std::vector<int32_t>* mutable_parameter_block_sizes() {
    return &parameter_block_sizes_;
  }
  void set_num_residuals(int num_residuals) { num_residuals_ = num_residuals; }

 private:
  std::vector<int32_t> parameter_block_sizes_;
  int num_residuals_ = 0;
};

template <int kNumResiduals, int... Ns>
class SizedCostFunction : public CostFunction {
 public:
  SizedCostFunction() {
    set_num_residuals(kNumResiduals);
    *mutable_parameter_block_sizes() = {Ns...};
  }
  ~SizedCostFunction() override = default;
};

// Forward-mode automatic differentiation CostFunction supporting fixed or
// runtime (kDynamic) residual counts and up to arbitrary parameter blocks.
template <typename CostFunctor, int kNumResiduals, int... Ns>
class AutoDiffCostFunction final : public CostFunction {
 public:
  static constexpr int kNumBlocks = sizeof...(Ns);
  static constexpr int kTotalParams = (0 + ... + Ns);
  static constexpr std::array<int, kNumBlocks> kBlockSizes = {Ns...};

  explicit AutoDiffCostFunction(CostFunctor* functor,
                                Ownership ownership = TAKE_OWNERSHIP)
      : functor_(functor), ownership_(ownership) {
    set_num_residuals(kNumResiduals);
    *mutable_parameter_block_sizes() = {Ns...};
  }

  AutoDiffCostFunction(CostFunctor* functor,
                       int num_residuals,
                       Ownership ownership = TAKE_OWNERSHIP)
      : functor_(functor), ownership_(ownership) {
    set_num_residuals(num_residuals);
    *mutable_parameter_block_sizes() = {Ns...};
  }

  ~AutoDiffCostFunction() override {
    if (ownership_ == TAKE_OWNERSHIP) {
      delete functor_;
    }
  }

  bool Evaluate(double const* const* parameters,
                double* residuals,
                double** jacobians) const override {
    if (jacobians == nullptr) {
      return InvokeDouble(parameters, residuals,
                          std::make_index_sequence<kNumBlocks>{});
    }
    return EvaluateWithJets(parameters, residuals, jacobians,
                            std::make_index_sequence<kNumBlocks>{});
  }

 private:
  template <std::size_t... Is>
  bool InvokeDouble(double const* const* parameters,
                    double* residuals,
                    std::index_sequence<Is...>) const {
    return (*functor_)(parameters[Is]..., residuals);
  }

  template <std::size_t... Is>
  bool EvaluateWithJets(double const* const* parameters,
                        double* residuals,
                        double** jacobians,
                        std::index_sequence<Is...>) const {
    using JetT = Jet<double, kTotalParams>;
    std::array<JetT, kTotalParams> jet_params;
    std::array<const JetT*, kNumBlocks> ptrs;
    int offset = 0;
    for (int b = 0; b < kNumBlocks; ++b) {
      ptrs[b] = jet_params.data() + offset;
      const int sz = kBlockSizes[b];
      const bool need_jac = (jacobians[b] != nullptr);
      for (int i = 0; i < sz; ++i) {
        if (need_jac) {
          jet_params[offset + i] = JetT(parameters[b][i], offset + i);
        } else {
          jet_params[offset + i] = JetT(parameters[b][i]);
        }
      }
      offset += sz;
    }

    const int nres = num_residuals();
    std::array<JetT, (kNumResiduals > 0 ? kNumResiduals : 1)> stack_res;
    std::vector<JetT> heap_res;
    JetT* jet_res_ptr = nullptr;
    if constexpr (kNumResiduals > 0) {
      jet_res_ptr = stack_res.data();
    } else {
      heap_res.resize(nres);
      jet_res_ptr = heap_res.data();
    }
    if (!(*functor_)(ptrs[Is]..., jet_res_ptr)) {
      return false;
    }
    for (int r = 0; r < nres; ++r) {
      residuals[r] = jet_res_ptr[r].a;
    }
    offset = 0;
    for (int b = 0; b < kNumBlocks; ++b) {
      const int sz = kBlockSizes[b];
      if (jacobians[b] != nullptr) {
        for (int r = 0; r < nres; ++r) {
          for (int i = 0; i < sz; ++i) {
            jacobians[b][r * sz + i] = jet_res_ptr[r].v[offset + i];
          }
        }
      }
      offset += sz;
    }
    return true;
  }

  const CostFunctor* functor_;
  Ownership ownership_;
};

// Dynamic-parameter-block AutoDiffCostFunction (stride-batched forward-mode
// Jets; drop-in replacement for ceres::DynamicAutoDiffCostFunction).
template <typename CostFunctor, int Stride = 4>
class DynamicAutoDiffCostFunction final : public CostFunction {
 public:
  explicit DynamicAutoDiffCostFunction(CostFunctor* functor,
                                       Ownership ownership = TAKE_OWNERSHIP)
      : functor_(functor), ownership_(ownership) {}

  ~DynamicAutoDiffCostFunction() override {
    if (ownership_ == TAKE_OWNERSHIP) {
      delete functor_;
    }
  }

  void AddParameterBlock(int size) {
    mutable_parameter_block_sizes()->push_back(size);
  }

  void SetNumResiduals(int num_residuals) { set_num_residuals(num_residuals); }

  bool Evaluate(double const* const* parameters,
                double* residuals,
                double** jacobians) const override {
    if (jacobians == nullptr) {
      return (*functor_)(parameters, residuals);
    }

    const auto& sizes = parameter_block_sizes();
    const int num_blocks = static_cast<int>(sizes.size());
    const int nres = num_residuals();

    int total_params = 0;
    for (int b = 0; b < num_blocks; ++b) total_params += sizes[b];

    using JetT = Jet<double, Stride>;
    std::vector<JetT> jet_storage(total_params);
    std::vector<const JetT*> jet_ptrs(num_blocks);
    std::vector<int> offsets(num_blocks);
    int off = 0;
    for (int b = 0; b < num_blocks; ++b) {
      offsets[b] = off;
      jet_ptrs[b] = jet_storage.data() + off;
      for (int i = 0; i < sizes[b]; ++i) {
        jet_storage[off + i] = JetT(parameters[b][i]);
      }
      off += sizes[b];
    }

    std::vector<JetT> jet_res(nres);
    bool evaluated_primal = false;

    // Seed up to Stride active parameters per pass.
    std::vector<std::pair<int, int>> active;
    active.reserve(total_params);
    for (int b = 0; b < num_blocks; ++b) {
      if (jacobians[b] == nullptr) continue;
      for (int i = 0; i < sizes[b]; ++i) active.emplace_back(b, i);
    }

    if (active.empty()) {
      return (*functor_)(parameters, residuals);
    }

    for (size_t pass = 0; pass < active.size(); pass += Stride) {
      const size_t count = std::min<size_t>(Stride, active.size() - pass);
      for (size_t lane = 0; lane < count; ++lane) {
        const auto [b, i] = active[pass + lane];
        jet_storage[offsets[b] + i].v[lane] = 1.0;
      }
      if (!(*functor_)(jet_ptrs.data(), jet_res.data())) {
        return false;
      }
      if (!evaluated_primal) {
        for (int r = 0; r < nres; ++r) residuals[r] = jet_res[r].a;
        evaluated_primal = true;
      }
      for (size_t lane = 0; lane < count; ++lane) {
        const auto [b, i] = active[pass + lane];
        const int sz = sizes[b];
        for (int r = 0; r < nres; ++r) {
          jacobians[b][r * sz + i] = jet_res[r].v[lane];
        }
        jet_storage[offsets[b] + i].v[lane] = 0.0;
      }
    }
    return true;
  }

 private:
  const CostFunctor* functor_;
  Ownership ownership_;
};

}  // namespace opt
}  // namespace theia

#endif  // THEIA_OPT_COST_FUNCTION_H_
