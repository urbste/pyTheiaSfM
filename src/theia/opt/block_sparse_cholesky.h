// Copyright (C) 2026, Steffen Urban
// All rights reserved.
//
// BSD-style license (see LICENSE).
//
// BSD-clean left-looking Block-Sparse Cholesky (L L^T = P A P^T) with
// Block-AMD ordering and optional AVX2+FMA 6x6 microkernels.

#ifndef THEIA_OPT_BLOCK_SPARSE_CHOLESKY_H_
#define THEIA_OPT_BLOCK_SPARSE_CHOLESKY_H_

#include <Eigen/Core>
#include <Eigen/OrderingMethods>
#include <Eigen/SparseCore>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <thread>
#include <vector>

#if defined(__x86_64__) || defined(_M_X64)
#include <immintrin.h>
#define THEIA_BSC_X86_64 1
#else
#define THEIA_BSC_X86_64 0
#endif

#if defined(__aarch64__) || defined(_M_ARM64)
#include <arm_neon.h>
#define THEIA_BSC_ARM64_NEON 1
#else
#define THEIA_BSC_ARM64_NEON 0
#endif

namespace theia {
namespace opt {

namespace detail {

inline bool HasAvx2FmaBsc() {
#if THEIA_BSC_X86_64 && (defined(__GNUC__) || defined(__clang__))
  static const bool supported =
      __builtin_cpu_supports("avx2") && __builtin_cpu_supports("fma");
  return supported;
#else
  return false;
#endif
}

inline bool HasAvx512FBsc() {
#if THEIA_BSC_X86_64 && (defined(__GNUC__) || defined(__clang__))
  static const bool supported = __builtin_cpu_supports("avx512f");
  return supported;
#else
  return false;
#endif
}

// A -= B * C^T for 6x6 row-major float blocks (AVX2+FMA).
#if THEIA_BSC_X86_64 && (defined(__GNUC__) || defined(__clang__))
__attribute__((target("avx2,fma"))) inline void SubMulTrans6x6_F32_Avx2(
    float* __restrict__ A,
    const float* __restrict__ B,
    const float* __restrict__ C) {
  // Load 6 rows of C (each 6 floats padded or using 256-bit mask/unaligned
  // 4+2 loads). Since blocks are contiguous 36 floats, use scalar/SSE+AVX
  // unrolled 6x6 FMA: C^T col k is C row k.
  // Even cleaner: transpose 6x6 via broadcast B[i,k] * C[j,k] -> Wait:
  // (B * C^T)[i, j] = sum_k B[i, k] * C[j, k].
  // Better: compute 4 rows of j at once or 4 cols of k with _mm_fmadd_ps!
  for (int i = 0; i < 6; ++i) {
    const float* bi = B + i * 6;
    __m128 bi0 = _mm_loadu_ps(bi);
    float bi4 = bi[4], bi5 = bi[5];
    float* ai = A + i * 6;
    for (int j = 0; j < 6; ++j) {
      const float* cj = C + j * 6;
      __m128 prod = _mm_mul_ps(bi0, _mm_loadu_ps(cj));
      __m128 shuf = _mm_movehdup_ps(prod);
      __m128 sums = _mm_add_ps(prod, shuf);
      shuf = _mm_movehl_ps(shuf, sums);
      sums = _mm_add_ss(sums, shuf);
      float dot = _mm_cvtss_f32(sums) + bi4 * cj[4] + bi5 * cj[5];
      ai[j] -= dot;
    }
  }
}

__attribute__((target("avx2,fma"))) inline void SubMulTrans6x6_F64_Avx2(
    double* __restrict__ A,
    const double* __restrict__ B,
    const double* __restrict__ C) {
  for (int i = 0; i < 6; ++i) {
    const double* bi = B + i * 6;
    __m256d b0 = _mm256_loadu_pd(bi);
    __m128d b4 = _mm_loadu_pd(bi + 4);
    double* ai = A + i * 6;
    for (int j = 0; j < 6; ++j) {
      const double* cj = C + j * 6;
      __m256d p0 = _mm256_mul_pd(b0, _mm256_loadu_pd(cj));
      __m128d lo = _mm256_castpd256_pd128(p0);
      __m128d hi = _mm256_extractf128_pd(p0, 1);
      __m128d s = _mm_add_pd(lo, hi);
      s = _mm_fmadd_pd(b4, _mm_loadu_pd(cj + 4), s);
      __m128d h = _mm_unpackhi_pd(s, s);
      ai[j] -= _mm_cvtsd_f64(_mm_add_sd(s, h));
    }
  }
}

__attribute__((target("avx2,fma"))) inline void SubMulTrans9x9_F32_Avx2(
    float* __restrict__ A,
    const float* __restrict__ B,
    const float* __restrict__ C) {
  alignas(32) float CT[9][12];
  for (int j = 0; j < 9; ++j) {
    for (int k = 0; k < 9; ++k) CT[k][j] = C[j * 9 + k];
  }
  for (int i = 0; i < 9; ++i) {
    const float* bi = B + i * 9;
    float* ai = A + i * 9;
    __m256 a0 = _mm256_loadu_ps(ai);
    float a8 = ai[8];
    for (int k = 0; k < 9; ++k) {
      const float bik = bi[k];
      a0 = _mm256_fnmadd_ps(_mm256_set1_ps(bik), _mm256_loadu_ps(CT[k]), a0);
      a8 -= bik * CT[k][8];
    }
    _mm256_storeu_ps(ai, a0);
    ai[8] = a8;
  }
}

__attribute__((target("avx2,fma"))) inline void SubMulTrans9x9_F64_Avx2(
    double* __restrict__ A,
    const double* __restrict__ B,
    const double* __restrict__ C) {
  alignas(32) double CT[9][12];
  for (int j = 0; j < 9; ++j) {
    for (int k = 0; k < 9; ++k) CT[k][j] = C[j * 9 + k];
  }
  for (int i = 0; i < 9; ++i) {
    const double* bi = B + i * 9;
    double* ai = A + i * 9;
    __m256d a0 = _mm256_loadu_pd(ai);
    __m256d a4 = _mm256_loadu_pd(ai + 4);
    double a8 = ai[8];
    for (int k = 0; k < 9; ++k) {
      const double bik = bi[k];
      const __m256d vb = _mm256_set1_pd(bik);
      a0 = _mm256_fnmadd_pd(vb, _mm256_loadu_pd(CT[k]), a0);
      a4 = _mm256_fnmadd_pd(vb, _mm256_loadu_pd(CT[k] + 4), a4);
      a8 -= bik * CT[k][8];
    }
    _mm256_storeu_pd(ai, a0);
    _mm256_storeu_pd(ai + 4, a4);
    ai[8] = a8;
  }
}

__attribute__((target("avx512f"))) inline void SubMulTrans6x6_F32_Avx512(
    float* __restrict__ A,
    const float* __restrict__ B,
    const float* __restrict__ C) {
  alignas(64) float CT[6][16];
  for (int j = 0; j < 6; ++j)
    for (int k = 0; k < 6; ++k) CT[k][j] = C[j * 6 + k];
  const __mmask16 mask6 = 0x3Fu;
  for (int i = 0; i < 6; ++i) {
    const float* bi = B + i * 6;
    float* ai = A + i * 6;
    __m512 a = _mm512_maskz_loadu_ps(mask6, ai);
    for (int k = 0; k < 6; ++k) {
      a = _mm512_fnmadd_ps(_mm512_set1_ps(bi[k]),
                           _mm512_maskz_loadu_ps(mask6, CT[k]), a);
    }
    _mm512_mask_storeu_ps(ai, mask6, a);
  }
}

__attribute__((target("avx512f"))) inline void SubMulTrans6x6_F64_Avx512(
    double* __restrict__ A,
    const double* __restrict__ B,
    const double* __restrict__ C) {
  alignas(64) double CT[6][8];
  for (int j = 0; j < 6; ++j)
    for (int k = 0; k < 6; ++k) CT[k][j] = C[j * 6 + k];
  const __mmask8 mask6 = 0x3Fu;
  for (int i = 0; i < 6; ++i) {
    const double* bi = B + i * 6;
    double* ai = A + i * 6;
    __m512d a = _mm512_maskz_loadu_pd(mask6, ai);
    for (int k = 0; k < 6; ++k) {
      a = _mm512_fnmadd_pd(_mm512_set1_pd(bi[k]),
                           _mm512_maskz_loadu_pd(mask6, CT[k]), a);
    }
    _mm512_mask_storeu_pd(ai, mask6, a);
  }
}

__attribute__((target("avx512f"))) inline void SubMulTrans9x9_F32_Avx512(
    float* __restrict__ A,
    const float* __restrict__ B,
    const float* __restrict__ C) {
  alignas(64) float CT[9][16];
  for (int j = 0; j < 9; ++j)
    for (int k = 0; k < 9; ++k) CT[k][j] = C[j * 9 + k];
  const __mmask16 mask9 = 0x1FFu;
  for (int i = 0; i < 9; ++i) {
    const float* bi = B + i * 9;
    float* ai = A + i * 9;
    __m512 a = _mm512_maskz_loadu_ps(mask9, ai);
    for (int k = 0; k < 9; ++k) {
      a = _mm512_fnmadd_ps(_mm512_set1_ps(bi[k]),
                           _mm512_maskz_loadu_ps(mask9, CT[k]), a);
    }
    _mm512_mask_storeu_ps(ai, mask9, a);
  }
}

__attribute__((target("avx512f"))) inline void SubMulTrans9x9_F64_Avx512(
    double* __restrict__ A,
    const double* __restrict__ B,
    const double* __restrict__ C) {
  alignas(64) double CT[9][16];
  for (int j = 0; j < 9; ++j)
    for (int k = 0; k < 9; ++k) CT[k][j] = C[j * 9 + k];
  for (int i = 0; i < 9; ++i) {
    const double* bi = B + i * 9;
    double* ai = A + i * 9;
    __m512d a0 = _mm512_loadu_pd(ai);
    double a8 = ai[8];
    for (int k = 0; k < 9; ++k) {
      a0 = _mm512_fnmadd_pd(_mm512_set1_pd(bi[k]), _mm512_loadu_pd(CT[k]), a0);
      a8 -= bi[k] * CT[k][8];
    }
    _mm512_storeu_pd(ai, a0);
    ai[8] = a8;
  }
}
#endif

#if THEIA_BSC_ARM64_NEON
inline void SubMulTrans6x6_F32_Neon(float* __restrict__ A,
                                    const float* __restrict__ B,
                                    const float* __restrict__ C) {
  float CT[6][8];
  for (int j = 0; j < 6; ++j)
    for (int k = 0; k < 6; ++k) CT[k][j] = C[j * 6 + k];
  for (int i = 0; i < 6; ++i) {
    const float* bi = B + i * 6;
    float* ai = A + i * 6;
    float32x4_t a0 = vld1q_f32(ai);
    float32x2_t a4 = vld1_f32(ai + 4);
    for (int k = 0; k < 6; ++k) {
      a0 = vfmsq_n_f32(a0, vld1q_f32(CT[k]), bi[k]);
      a4 = vfms_n_f32(a4, vld1_f32(CT[k] + 4), bi[k]);
    }
    vst1q_f32(ai, a0);
    vst1_f32(ai + 4, a4);
  }
}

inline void SubMulTrans6x6_F64_Neon(double* __restrict__ A,
                                    const double* __restrict__ B,
                                    const double* __restrict__ C) {
  double CT[6][6];
  for (int j = 0; j < 6; ++j)
    for (int k = 0; k < 6; ++k) CT[k][j] = C[j * 6 + k];
  for (int i = 0; i < 6; ++i) {
    const double* bi = B + i * 6;
    double* ai = A + i * 6;
    float64x2_t a0 = vld1q_f64(ai);
    float64x2_t a2 = vld1q_f64(ai + 2);
    float64x2_t a4 = vld1q_f64(ai + 4);
    for (int k = 0; k < 6; ++k) {
      a0 = vfmsq_n_f64(a0, vld1q_f64(CT[k]), bi[k]);
      a2 = vfmsq_n_f64(a2, vld1q_f64(CT[k] + 2), bi[k]);
      a4 = vfmsq_n_f64(a4, vld1q_f64(CT[k] + 4), bi[k]);
    }
    vst1q_f64(ai, a0);
    vst1q_f64(ai + 2, a2);
    vst1q_f64(ai + 4, a4);
  }
}

inline void SubMulTrans9x9_F32_Neon(float* __restrict__ A,
                                    const float* __restrict__ B,
                                    const float* __restrict__ C) {
  float CT[9][12];
  for (int j = 0; j < 9; ++j)
    for (int k = 0; k < 9; ++k) CT[k][j] = C[j * 9 + k];
  for (int i = 0; i < 9; ++i) {
    const float* bi = B + i * 9;
    float* ai = A + i * 9;
    float32x4_t a0 = vld1q_f32(ai);
    float32x4_t a4 = vld1q_f32(ai + 4);
    float a8 = ai[8];
    for (int k = 0; k < 9; ++k) {
      a0 = vfmsq_n_f32(a0, vld1q_f32(CT[k]), bi[k]);
      a4 = vfmsq_n_f32(a4, vld1q_f32(CT[k] + 4), bi[k]);
      a8 -= bi[k] * CT[k][8];
    }
    vst1q_f32(ai, a0);
    vst1q_f32(ai + 4, a4);
    ai[8] = a8;
  }
}

inline void SubMulTrans9x9_F64_Neon(double* __restrict__ A,
                                    const double* __restrict__ B,
                                    const double* __restrict__ C) {
  double CT[9][10];
  for (int j = 0; j < 9; ++j)
    for (int k = 0; k < 9; ++k) CT[k][j] = C[j * 9 + k];
  for (int i = 0; i < 9; ++i) {
    const double* bi = B + i * 9;
    double* ai = A + i * 9;
    float64x2_t a0 = vld1q_f64(ai), a2 = vld1q_f64(ai + 2);
    float64x2_t a4 = vld1q_f64(ai + 4), a6 = vld1q_f64(ai + 6);
    double a8 = ai[8];
    for (int k = 0; k < 9; ++k) {
      a0 = vfmsq_n_f64(a0, vld1q_f64(CT[k]), bi[k]);
      a2 = vfmsq_n_f64(a2, vld1q_f64(CT[k] + 2), bi[k]);
      a4 = vfmsq_n_f64(a4, vld1q_f64(CT[k] + 4), bi[k]);
      a6 = vfmsq_n_f64(a6, vld1q_f64(CT[k] + 6), bi[k]);
      a8 -= bi[k] * CT[k][8];
    }
    vst1q_f64(ai, a0);
    vst1q_f64(ai + 2, a2);
    vst1q_f64(ai + 4, a4);
    vst1q_f64(ai + 6, a6);
    ai[8] = a8;
  }
}
#endif

template <typename Scalar, int B>
inline void SubMulTransDispatch(Scalar* __restrict__ dst,
                                const Scalar* __restrict__ L_ik,
                                const Scalar* __restrict__ L_jk,
                                const bool use_avx512,
                                const bool use_avx2) {
  (void)use_avx512;
  (void)use_avx2;
  if constexpr (B == 6 && std::is_same_v<Scalar, float>) {
#if THEIA_BSC_X86_64 && (defined(__GNUC__) || defined(__clang__))
    if (use_avx512) { SubMulTrans6x6_F32_Avx512(dst, L_ik, L_jk); return; }
    if (use_avx2) { SubMulTrans6x6_F32_Avx2(dst, L_ik, L_jk); return; }
#elif THEIA_BSC_ARM64_NEON
    SubMulTrans6x6_F32_Neon(dst, L_ik, L_jk);
    return;
#endif
  } else if constexpr (B == 6 && std::is_same_v<Scalar, double>) {
#if THEIA_BSC_X86_64 && (defined(__GNUC__) || defined(__clang__))
    if (use_avx512) { SubMulTrans6x6_F64_Avx512(dst, L_ik, L_jk); return; }
    if (use_avx2) { SubMulTrans6x6_F64_Avx2(dst, L_ik, L_jk); return; }
#elif THEIA_BSC_ARM64_NEON
    SubMulTrans6x6_F64_Neon(dst, L_ik, L_jk);
    return;
#endif
  } else if constexpr (B == 9 && std::is_same_v<Scalar, float>) {
#if THEIA_BSC_X86_64 && (defined(__GNUC__) || defined(__clang__))
    if (use_avx512) { SubMulTrans9x9_F32_Avx512(dst, L_ik, L_jk); return; }
    if (use_avx2) { SubMulTrans9x9_F32_Avx2(dst, L_ik, L_jk); return; }
#elif THEIA_BSC_ARM64_NEON
    SubMulTrans9x9_F32_Neon(dst, L_ik, L_jk);
    return;
#endif
  } else if constexpr (B == 9 && std::is_same_v<Scalar, double>) {
#if THEIA_BSC_X86_64 && (defined(__GNUC__) || defined(__clang__))
    if (use_avx512) { SubMulTrans9x9_F64_Avx512(dst, L_ik, L_jk); return; }
    if (use_avx2) { SubMulTrans9x9_F64_Avx2(dst, L_ik, L_jk); return; }
#elif THEIA_BSC_ARM64_NEON
    SubMulTrans9x9_F64_Neon(dst, L_ik, L_jk);
    return;
#endif
  }
  using BlockMat = Eigen::Matrix<Scalar, B, B, Eigen::RowMajor>;
  Eigen::Map<BlockMat>(dst).noalias() -=
      Eigen::Map<const BlockMat>(L_ik) *
      Eigen::Map<const BlockMat>(L_jk).transpose();
}

}  // namespace detail

// Left-looking Block-Sparse Cholesky solver for symmetric positive definite
// block matrices with fixed block size B (e.g., B=6 for SE(3) poses).
//
// Usage:
//   1. AnalyzePattern(num_blocks, block_edges):
//      Computes Block-AMD fill-reducing permutation, elimination tree, and
//      exact lower-triangular CSC sparsity pattern of L.
//   2. Factorize(diag_blocks, lower_off_blocks_per_orig_edge):
//      Or populate blocks directly into the permuted CSC storage via
//      ZeroValues() + AddBlock(orig_r, orig_c, block_ptr) + Factorize().
//   3. Solve(rhs, sol):
//      Permutes rhs, solves L y = P rhs and L^T z = y, unpermutes sol = P^T z.
template <typename Scalar, int B>
class BlockSparseCholesky {
 public:
  using BlockMat = Eigen::Matrix<Scalar, B, B, Eigen::RowMajor>;
  using BlockVec = Eigen::Matrix<Scalar, B, 1>;
  static constexpr int kBlockElems = B * B;

  // Analyze sparsity pattern from undirected off-diagonal block edges (u, v)
  // with 0 <= u, v < num_blocks (duplicates and diagonal edges are ignored).
  void AnalyzePattern(int num_blocks,
                      const std::vector<std::pair<int, int>>& edges) {
    n_ = num_blocks;
    if (n_ == 0) return;

    // 1. Build symmetric block adjacency graph as Eigen::SparseMatrix for AMD.
    std::vector<Eigen::Triplet<int>> triplets;
    triplets.reserve(edges.size() * 2 + n_);
    for (int i = 0; i < n_; ++i) triplets.emplace_back(i, i, 1);
    for (const auto& e : edges) {
      if (e.first != e.second && e.first >= 0 && e.first < n_ &&
          e.second >= 0 && e.second < n_) {
        triplets.emplace_back(e.first, e.second, 1);
        triplets.emplace_back(e.second, e.first, 1);
      }
    }
    Eigen::SparseMatrix<int> adj(n_, n_);
    adj.setFromTriplets(triplets.begin(), triplets.end());

    // 2. Compute Block-AMD fill-reducing ordering.
    Eigen::AMDOrdering<int> amd;
    Eigen::PermutationMatrix<Eigen::Dynamic, Eigen::Dynamic, int> perm;
    amd(adj, perm);
    // perm.indices()[new_idx] = orig_idx  (Eigen AMD: P^T A P where col j of
    // permuted matrix is orig col perm.indices()[j]).
    perm_.resize(n_);
    inv_perm_.resize(n_);
    for (int new_i = 0; new_i < n_; ++new_i) {
      int orig_i = perm.indices()[new_i];
      perm_[new_i] = orig_i;
      inv_perm_[orig_i] = new_i;
    }

    // 3. Build permuted lower-triangular adjacency lists (row > col).
    std::vector<std::vector<int>> a_upper_cols(n_);  // for row r, cols c < r
    for (const auto& e : edges) {
      if (e.first == e.second) continue;
      int p1 = inv_perm_[e.first];
      int p2 = inv_perm_[e.second];
      int r = std::max(p1, p2);
      int c = std::min(p1, p2);
      a_upper_cols[r].push_back(c);
    }
    for (int r = 0; r < n_; ++r) {
      auto& v = a_upper_cols[r];
      std::sort(v.begin(), v.end());
      v.erase(std::unique(v.begin(), v.end()), v.end());
    }

    // 4. Compute elimination tree (Liu's algorithm).
    parent_.assign(n_, -1);
    std::vector<int> ancestor(n_, -1);
    for (int r = 0; r < n_; ++r) {
      for (int c : a_upper_cols[r]) {
        int curr = c;
        while (curr != -1 && curr < r) {
          int next = ancestor[curr];
          ancestor[curr] = r;
          if (next == -1) {
            parent_[curr] = r;
          }
          curr = next;
        }
      }
    }

    // 5. Compute exact lower-triangular CSC sparsity pattern of L via etree
    //    row-reach (standard CSparse / Davis algorithm, BSD-clean).
    std::vector<std::vector<int>> l_cols(n_);
    std::vector<int> visited(n_, -1);
    for (int r = 0; r < n_; ++r) {
      visited[r] = r;
      l_cols[r].push_back(r);  // diagonal block is always first
      for (int c : a_upper_cols[r]) {
        int curr = c;
        while (curr != -1 && visited[curr] != r) {
          visited[curr] = r;
          l_cols[curr].push_back(r);
          curr = parent_[curr];
        }
      }
    }

    // Sort row indices within each column (diagonal first, strictly ascending).
    col_ptr_.assign(n_ + 1, 0);
    for (int c = 0; c < n_; ++c) {
      std::sort(l_cols[c].begin(), l_cols[c].end());
      col_ptr_[c + 1] = col_ptr_[c] + static_cast<int>(l_cols[c].size());
    }
    const int nnz_blocks = col_ptr_[n_];
    row_idx_.resize(nnz_blocks);
    for (int c = 0; c < n_; ++c) {
      std::copy(l_cols[c].begin(), l_cols[c].end(),
                row_idx_.begin() + col_ptr_[c]);
    }
    values_.assign(static_cast<size_t>(nnz_blocks) * kBlockElems, Scalar(0));
    BuildSchedule();
    analyzed_ = true;
  }

  // Zero-fill-in Incomplete Block Cholesky IC(0) symbolic pattern: keeps ONLY
  // diagonal + provided undirected off-diagonal edges (no etree fill-in),
  // guaranteeing O(edges) memory and O(deg^2 * N) factorization for PCG.
  void AnalyzePatternIC0(int num_blocks,
                         const std::vector<std::pair<int, int>>& edges) {
    n_ = num_blocks;
    if (n_ == 0) return;
    perm_.resize(n_);
    inv_perm_.resize(n_);
    for (int i = 0; i < n_; ++i) perm_[i] = inv_perm_[i] = i;

    std::vector<std::vector<int>> l_cols(n_);
    for (int c = 0; c < n_; ++c) l_cols[c].push_back(c);
    for (const auto& e : edges) {
      if (e.first == e.second || e.first < 0 || e.first >= n_ ||
          e.second < 0 || e.second >= n_) {
        continue;
      }
      const int c = std::min(e.first, e.second);
      const int r = std::max(e.first, e.second);
      l_cols[c].push_back(r);
    }
    col_ptr_.assign(n_ + 1, 0);
    for (int c = 0; c < n_; ++c) {
      std::sort(l_cols[c].begin(), l_cols[c].end());
      l_cols[c].erase(std::unique(l_cols[c].begin(), l_cols[c].end()),
                      l_cols[c].end());
      col_ptr_[c + 1] = col_ptr_[c] + static_cast<int>(l_cols[c].size());
    }
    const int nnz_blocks = col_ptr_[n_];
    row_idx_.resize(nnz_blocks);
    for (int c = 0; c < n_; ++c) {
      std::copy(l_cols[c].begin(), l_cols[c].end(),
                row_idx_.begin() + col_ptr_[c]);
    }
    values_.assign(static_cast<size_t>(nnz_blocks) * kBlockElems, Scalar(0));
    parent_.assign(n_, -1);
    col_deps_.clear();
    level_cols_.clear();
    analyzed_ = true;
  }

  int NumBlocks() const { return n_; }
  int NumNonZeroBlocks() const { return row_idx_.empty() ? 0 : col_ptr_[n_]; }
  const std::vector<int>& Perm() const { return perm_; }
  const std::vector<int>& InvPerm() const { return inv_perm_; }

  void ZeroValues() {
    std::fill(values_.begin(), values_.end(), Scalar(0));
  }

  // Find slot index in CSC L for permuted (row >= col). Returns -1 if absent.
  int FindSlotPermuted(int p_row, int p_col) const {
    const int begin = col_ptr_[p_col];
    const int end = col_ptr_[p_col + 1];
    auto it = std::lower_bound(row_idx_.begin() + begin, row_idx_.begin() + end,
                               p_row);
    if (it == row_idx_.begin() + end || *it != p_row) return -1;
    return static_cast<int>(it - row_idx_.begin());
  }

  // Add a symmetric block into original (orig_r, orig_c).
  // Automatically maps to lower triangle of P A P^T (transposing if needed).
  void AddBlock(int orig_r, int orig_c, const BlockMat& blk) {
    int pr = inv_perm_[orig_r];
    int pc = inv_perm_[orig_c];
    if (pr >= pc) {
      const int slot = FindSlotPermuted(pr, pc);
      if (slot >= 0) {
        Eigen::Map<BlockMat>(values_.data() +
                             static_cast<size_t>(slot) * kBlockElems) += blk;
      }
    } else {
      const int slot = FindSlotPermuted(pc, pr);
      if (slot >= 0) {
        Eigen::Map<BlockMat>(values_.data() +
                             static_cast<size_t>(slot) * kBlockElems) +=
            blk.transpose();
      }
    }
  }

  // Add diagonal block into original (orig_i, orig_i).
  void AddDiagonalBlock(int orig_i, const BlockMat& blk) {
    const int p = inv_perm_[orig_i];
    const int slot = col_ptr_[p];  // diagonal is always first entry in col p
    Eigen::Map<BlockMat>(values_.data() +
                         static_cast<size_t>(slot) * kBlockElems) += blk;
  }

  // In-place left-looking Block Cholesky: L L^T = P A P^T.
  // Supports multi-threaded elimination-tree wavefront + parallel contributor
  // reduction on dense top-of-tree supernodes when num_threads > 1.
  bool Factorize(int num_threads = 1) {
    if (!analyzed_ || n_ == 0) return false;

    const bool use_avx512 = (B == 6 || B == 9) && detail::HasAvx512FBsc();
    const bool use_avx2 = (B == 6 || B == 9) && detail::HasAvx2FmaBsc();

    if (num_threads <= 1 || level_cols_.empty() || n_ < 32) {
      return FactorizeSequential(use_avx512, use_avx2, /*ic0=*/false);
    }

    const int max_thr = std::max(1, num_threads);
    std::atomic<bool> ok{true};

    for (const auto& wave : level_cols_) {
      if (!ok.load(std::memory_order_relaxed)) return false;
      const int wsize = static_cast<int>(wave.size());
      if (wsize == 1) {
        const int j = wave[0];
        if (!FactorizeColumnParallel(j, max_thr, use_avx512, use_avx2)) {
          return false;
        }
      } else {
        const int n_thr = std::min(max_thr, wsize);
        auto run_slice = [&](const int tid) {
          std::vector<int> row_to_slot(n_, -1);
          const int beg = (wsize * tid) / n_thr;
          const int end = (wsize * (tid + 1)) / n_thr;
          for (int idx = beg; idx < end; ++idx) {
            if (!ok.load(std::memory_order_relaxed)) return;
            if (!FactorizeSingleColumn(wave[idx], row_to_slot, use_avx512,
                                       use_avx2)) {
              ok.store(false, std::memory_order_relaxed);
              return;
            }
          }
        };
        if (n_thr == 1) {
          run_slice(0);
        } else {
          std::vector<std::thread> workers;
          workers.reserve(n_thr - 1);
          for (int t = 1; t < n_thr; ++t) workers.emplace_back(run_slice, t);
          run_slice(0);
          for (auto& w : workers) w.join();
        }
      }
    }
    return ok.load(std::memory_order_relaxed);
  }

  // Zero-fill-in Incomplete Block Cholesky IC(0) factorization (for PCG).
  // Drops any fill-in updates outside the sparsity pattern of A.
  bool FactorizeIC0() {
    if (!analyzed_ || n_ == 0) return false;
    const bool use_avx512 = (B == 6 || B == 9) && detail::HasAvx512FBsc();
    const bool use_avx2 = (B == 6 || B == 9) && detail::HasAvx2FmaBsc();
    return FactorizeSequential(use_avx512, use_avx2, /*ic0=*/true);
  }

  // Solve A * x = b (where x and b have length n_ * B in double precision).
  void Solve(const double* b, double* x) const {
    std::vector<double> y(static_cast<size_t>(n_) * B);
    // Permute rhs: y_perm[p] = b[perm_[p]]
    for (int p = 0; p < n_; ++p) {
      const int orig = perm_[p];
      for (int k = 0; k < B; ++k) y[p * B + k] = b[orig * B + k];
    }

    // Forward substitution: L * z = y_perm
    for (int j = 0; j < n_; ++j) {
      const int j_start = col_ptr_[j];
      const int j_end = col_ptr_[j + 1];
      const Scalar* Ljj =
          values_.data() + static_cast<size_t>(j_start) * kBlockElems;
      double* yj = y.data() + j * B;
      for (int r = 0; r < B; ++r) {
        double sum = yj[r];
        for (int c = 0; c < r; ++c) {
          sum -= static_cast<double>(Ljj[r * B + c]) * yj[c];
        }
        yj[r] = sum / static_cast<double>(Ljj[r * B + r]);
      }
      for (int idx = j_start + 1; idx < j_end; ++idx) {
        const int i = row_idx_[idx];
        const Scalar* Lij =
            values_.data() + static_cast<size_t>(idx) * kBlockElems;
        double* yi = y.data() + i * B;
        for (int r = 0; r < B; ++r) {
          double acc = 0.0;
          for (int c = 0; c < B; ++c) {
            acc += static_cast<double>(Lij[r * B + c]) * yj[c];
          }
          yi[r] -= acc;
        }
      }
    }

    // Backward substitution: L^T * w = z
    for (int j = n_ - 1; j >= 0; --j) {
      const int j_start = col_ptr_[j];
      const int j_end = col_ptr_[j + 1];
      double* yj = y.data() + j * B;
      for (int idx = j_start + 1; idx < j_end; ++idx) {
        const int i = row_idx_[idx];
        const Scalar* Lij =
            values_.data() + static_cast<size_t>(idx) * kBlockElems;
        const double* yi = y.data() + i * B;
        for (int c = 0; c < B; ++c) {
          double acc = 0.0;
          for (int r = 0; r < B; ++r) {
            acc += static_cast<double>(Lij[r * B + c]) * yi[r];
          }
          yj[c] -= acc;
        }
      }
      const Scalar* Ljj =
          values_.data() + static_cast<size_t>(j_start) * kBlockElems;
      for (int r = B - 1; r >= 0; --r) {
        double sum = yj[r];
        for (int c = r + 1; c < B; ++c) {
          sum -= static_cast<double>(Ljj[c * B + r]) * yj[c];
        }
        yj[r] = sum / static_cast<double>(Ljj[r * B + r]);
      }
    }

    // Unpermute: x[perm_[p]] = w[p]
    for (int p = 0; p < n_; ++p) {
      const int orig = perm_[p];
      for (int k = 0; k < B; ++k) x[orig * B + k] = y[p * B + k];
    }
  }

 private:
  struct DepEntry {
    int col;
    int pos;
  };

  void BuildSchedule() {
    col_deps_.assign(n_, {});
    for (int k = 0; k < n_; ++k) {
      for (int idx = col_ptr_[k] + 1; idx < col_ptr_[k + 1]; ++idx) {
        col_deps_[row_idx_[idx]].push_back({k, idx});
      }
    }
    std::vector<int> level(n_, 0);
    int max_lv = 0;
    for (int c = 0; c < n_; ++c) {
      const int p = parent_[c];
      if (p >= 0) {
        level[p] = std::max(level[p], level[c] + 1);
        max_lv = std::max(max_lv, level[p]);
      }
    }
    level_cols_.assign(max_lv + 1, {});
    for (int c = 0; c < n_; ++c) level_cols_[level[c]].push_back(c);
  }

  bool FactorizeDiagAndOff(const int j) {
    const int j_start = col_ptr_[j];
    const int j_end = col_ptr_[j + 1];
    Scalar* diag_ptr =
        values_.data() + static_cast<size_t>(j_start) * kBlockElems;
    BlockMat Ljj = BlockMat::Zero();
    for (int r = 0; r < B; ++r) {
      for (int c = 0; c <= r; ++c) {
        double sum = static_cast<double>(diag_ptr[r * B + c]);
        for (int p = 0; p < c; ++p) {
          sum -= static_cast<double>(Ljj(r, p)) *
                 static_cast<double>(Ljj(c, p));
        }
        if (r == c) {
          if (!(sum > 1e-18) || !std::isfinite(sum)) return false;
          Ljj(r, r) = static_cast<Scalar>(std::sqrt(sum));
        } else {
          Ljj(r, c) = static_cast<Scalar>(sum / static_cast<double>(Ljj(c, c)));
        }
      }
    }
    Eigen::Map<BlockMat> diag_map(diag_ptr);
    diag_map = Ljj;

    for (int idx = j_start + 1; idx < j_end; ++idx) {
      Scalar* Lij_ptr =
          values_.data() + static_cast<size_t>(idx) * kBlockElems;
      for (int r = 0; r < B; ++r) {
        Scalar* row = Lij_ptr + r * B;
        for (int c = 0; c < B; ++c) {
          double sum = static_cast<double>(row[c]);
          for (int p = 0; p < c; ++p) {
            sum -= static_cast<double>(row[p]) *
                   static_cast<double>(Ljj(c, p));
          }
          row[c] = static_cast<Scalar>(sum / static_cast<double>(Ljj(c, c)));
        }
      }
    }
    return true;
  }

  bool FactorizeSingleColumn(const int j,
                             std::vector<int>& row_to_slot,
                             const bool use_avx512,
                             const bool use_avx2) {
    const int j_start = col_ptr_[j];
    const int j_end = col_ptr_[j + 1];
    for (int idx = j_start; idx < j_end; ++idx) row_to_slot[row_idx_[idx]] = idx;
    for (const auto& dep : col_deps_[j]) {
      const int k_end = col_ptr_[dep.col + 1];
      const Scalar* L_jk =
          values_.data() + static_cast<size_t>(dep.pos) * kBlockElems;
      for (int idx = dep.pos; idx < k_end; ++idx) {
        const int dst_slot = row_to_slot[row_idx_[idx]];
        detail::SubMulTransDispatch<Scalar, B>(
            values_.data() + static_cast<size_t>(dst_slot) * kBlockElems,
            values_.data() + static_cast<size_t>(idx) * kBlockElems,
            L_jk, use_avx512, use_avx2);
      }
    }
    for (int idx = j_start; idx < j_end; ++idx) row_to_slot[row_idx_[idx]] = -1;
    return FactorizeDiagAndOff(j);
  }

  bool FactorizeColumnParallel(const int j,
                               const int max_thr,
                               const bool use_avx512,
                               const bool use_avx2) {
    const auto& deps = col_deps_[j];
    const int nd = static_cast<int>(deps.size());
    const int j_start = col_ptr_[j];
    const int j_end = col_ptr_[j + 1];
    const int j_len = j_end - j_start;
    if (nd < 32 || max_thr <= 1 || j_len < 4) {
      std::vector<int> row_to_slot(n_, -1);
      return FactorizeSingleColumn(j, row_to_slot, use_avx512, use_avx2);
    }
    std::vector<int> row_to_rel(n_, -1);
    for (int r = 0; r < j_len; ++r) row_to_rel[row_idx_[j_start + r]] = r;

    const int n_thr = std::min(max_thr, nd / 16);
    std::vector<std::vector<Scalar>> partials(
        n_thr, std::vector<Scalar>(static_cast<size_t>(j_len) * kBlockElems,
                                   Scalar(0)));
    auto worker_fn = [&](const int tid) {
      const int beg = (nd * tid) / n_thr;
      const int end = (nd * (tid + 1)) / n_thr;
      Scalar* buf = partials[tid].data();
      for (int d = beg; d < end; ++d) {
        const auto& dep = deps[d];
        const int k_end = col_ptr_[dep.col + 1];
        const Scalar* L_jk =
            values_.data() + static_cast<size_t>(dep.pos) * kBlockElems;
        for (int idx = dep.pos; idx < k_end; ++idx) {
          const int rel = row_to_rel[row_idx_[idx]];
          detail::SubMulTransDispatch<Scalar, B>(
              buf + static_cast<size_t>(rel) * kBlockElems,
              values_.data() + static_cast<size_t>(idx) * kBlockElems,
              L_jk, use_avx512, use_avx2);
        }
      }
    };
    std::vector<std::thread> workers;
    workers.reserve(n_thr - 1);
    for (int t = 1; t < n_thr; ++t) workers.emplace_back(worker_fn, t);
    worker_fn(0);
    for (auto& w : workers) w.join();

    Scalar* col_dst = values_.data() + static_cast<size_t>(j_start) * kBlockElems;
    const size_t total_elems = static_cast<size_t>(j_len) * kBlockElems;
    for (int t = 0; t < n_thr; ++t) {
      const Scalar* src = partials[t].data();
      for (size_t e = 0; e < total_elems; ++e) col_dst[e] += src[e];
    }
    return FactorizeDiagAndOff(j);
  }

  bool FactorizeSequential(const bool use_avx512,
                           const bool use_avx2,
                           const bool ic0) {
    std::vector<int> list_head(n_, -1);
    std::vector<int> list_next(n_, -1);
    std::vector<int> col_pos(n_, 0);
    std::vector<int> row_to_slot(n_, -1);

    for (int j = 0; j < n_; ++j) {
      const int j_start = col_ptr_[j];
      const int j_end = col_ptr_[j + 1];
      for (int idx = j_start; idx < j_end; ++idx) {
        row_to_slot[row_idx_[idx]] = idx;
      }

      int k = list_head[j];
      while (k != -1) {
        const int next_k = list_next[k];
        const int k_pos = col_pos[k];
        const int k_end = col_ptr_[k + 1];
        const Scalar* L_jk =
            values_.data() + static_cast<size_t>(k_pos) * kBlockElems;

        for (int idx = k_pos; idx < k_end; ++idx) {
          const int dst_slot = row_to_slot[row_idx_[idx]];
          if (ic0 && dst_slot < 0) continue;
          detail::SubMulTransDispatch<Scalar, B>(
              values_.data() + static_cast<size_t>(dst_slot) * kBlockElems,
              values_.data() + static_cast<size_t>(idx) * kBlockElems,
              L_jk, use_avx512, use_avx2);
        }

        const int next_pos = k_pos + 1;
        col_pos[k] = next_pos;
        if (next_pos < k_end) {
          const int next_row = row_idx_[next_pos];
          list_next[k] = list_head[next_row];
          list_head[next_row] = k;
        }
        k = next_k;
      }

      for (int idx = j_start; idx < j_end; ++idx) {
        row_to_slot[row_idx_[idx]] = -1;
      }

      if (!FactorizeDiagAndOff(j)) return false;

      if (j_start + 1 < j_end) {
        col_pos[j] = j_start + 1;
        const int first_row = row_idx_[j_start + 1];
        list_next[j] = list_head[first_row];
        list_head[first_row] = j;
      }
    }
    return true;
  }

  int n_ = 0;
  bool analyzed_ = false;
  std::vector<int> perm_;
  std::vector<int> inv_perm_;
  std::vector<int> parent_;
  std::vector<int> col_ptr_;
  std::vector<int> row_idx_;
  std::vector<Scalar> values_;
  std::vector<std::vector<DepEntry>> col_deps_;
  std::vector<std::vector<int>> level_cols_;
};

}  // namespace opt
}  // namespace theia

#endif  // THEIA_OPT_BLOCK_SPARSE_CHOLESKY_H_
