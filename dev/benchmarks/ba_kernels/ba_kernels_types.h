// Memory layouts shared between the C++ kernels and ba_kernels_asm.S.
#ifndef DEV_BENCHMARKS_BA_KERNELS_BA_KERNELS_TYPES_H_
#define DEV_BENCHMARKS_BA_KERNELS_BA_KERNELS_TYPES_H_

#include <cstddef>

namespace ba_kernels {

// Inputs of four observations, one SIMD lane each (structure of arrays).
struct alignas(32) Lanes {
  double R[9][4];  // row-major world->camera rotation
  double c[3][4];  // camera center
  double X[3][4];  // world point
  double f[4], fy[4], skew[4], cx[4], cy[4], k1[4], k2[4];
  double u[4], v[4];  // observed pixel
};

struct alignas(32) Out3 {
  double ex[4], ey[4];
};

struct alignas(32) Out4 {
  double ex[4], ey[4];
  double jq[6][4];   // 2x3 d pixel / d q
  double jp[6][4];   // 2x3 d pixel / d X
  double jc[12][4];  // 2x6 d pixel / d (center, rotation)
};

// The offsets below are hard coded in ba_kernels_asm.S.
static_assert(offsetof(Lanes, c) == 288, "asm layout");
static_assert(offsetof(Lanes, X) == 384, "asm layout");
static_assert(offsetof(Lanes, f) == 480, "asm layout");
static_assert(offsetof(Lanes, k2) == 672, "asm layout");
static_assert(offsetof(Lanes, v) == 736, "asm layout");
static_assert(offsetof(Out4, jq) == 64, "asm layout");
static_assert(offsetof(Out4, jp) == 256, "asm layout");
static_assert(offsetof(Out4, jc) == 448, "asm layout");

}  // namespace ba_kernels

#if defined(__x86_64__) && defined(__linux__)
extern "C" {
// C = A * B, row-major 3x3. C must not alias A or B.
void ba_mat3_mul_asm(const double* A, const double* B, double* C);
void ba_pinhole_cost4_asm(const ba_kernels::Lanes* in, ba_kernels::Out3* out);
void ba_pinhole_jac4_asm(const ba_kernels::Lanes* in, ba_kernels::Out4* out);
// C -= W * Et with the 6x8 padded layout of SubMat6x3_*. 32-byte aligned.
void ba_submat6x3_f64_asm(double* C, const double* W, const double* Et);
void ba_submat6x3_f32_asm(float* C, const float* W, const float* Et);
}
#else
#error "The assembler kernels are written for x86-64 Linux only."
#endif

#endif  // DEV_BENCHMARKS_BA_KERNELS_BA_KERNELS_TYPES_H_
