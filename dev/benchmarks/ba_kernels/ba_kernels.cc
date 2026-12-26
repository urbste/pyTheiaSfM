// Correctness test and microbenchmark of the small kernels of the native bundle
// adjuster. See README.md.

// The production kernels live in an anonymous namespace. Including the source
// file measures the real functions; libTHEIA.a is linked after this object, so
// its copy of the file is not pulled in.
#include "theia/sfm/bundle_adjustment/fast_bundle_adjuster.cc"

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <string>
#include <vector>

#include "ba_kernels_checks.h"

namespace ba_kernels {
namespace {

inline void Escape(const void* p) { asm volatile("" : : "g"(p) : "memory"); }

// ----------------------------------------------------------------------------
// Harness. All benchmarks are sampled round robin and the minimum is kept, so
// that load on the machine hits every variant alike.
// ----------------------------------------------------------------------------
struct Bench {
  std::string kernel, set, variant;
  double ops;  // operations of one pass
  std::function<void()> pass;
  int reps = 1;
  double best_ns = 1e300;
};

double Sample(const Bench& b) {
  const auto t0 = std::chrono::steady_clock::now();
  for (int i = 0; i < b.reps; ++i) b.pass();
  const auto t1 = std::chrono::steady_clock::now();
  return std::chrono::duration<double, std::nano>(t1 - t0).count() /
         (b.reps * b.ops);
}

void RunAll(std::vector<Bench>& benches, const int rounds) {
  for (Bench& b : benches) {
    const double ns = std::max(Sample(b), 0.05);
    b.reps = std::max(1, static_cast<int>(1e6 / (ns * b.ops)));  // ~1 ms
  }
  for (int r = 0; r < rounds; ++r) {
    for (Bench& b : benches) b.best_ns = std::min(b.best_ns, Sample(b));
  }
}

// Speedups compare with the rows of the same kernel and set.
void PrintTable(const std::vector<Bench>& benches) {
  std::printf("\n%-16s %-12s %-36s %9s %10s %10s\n", "kernel", "set",
              "variant", "ns/op", "x vs prod", "x vs intr");
  std::string last;
  for (const Bench& b : benches) {
    if (last != b.kernel + b.set) std::printf("\n");
    last = b.kernel + b.set;
    double prod = 0.0, intr = 0.0;
    for (const Bench& o : benches) {
      if (o.kernel != b.kernel || o.set != b.set) continue;
      if (o.variant.rfind("production", 0) == 0 && prod == 0.0) {
        prod = o.best_ns;
      }
      if (o.variant.find("intrinsics") != std::string::npos) intr = o.best_ns;
    }
    std::printf("%-16s %-12s %-36s %9.3f %10.2f %10.2f\n", b.kernel.c_str(),
                b.set.c_str(), b.variant.c_str(), b.best_ns, prod / b.best_ns,
                intr / b.best_ns);
  }
}

// ----------------------------------------------------------------------------
// K1
// ----------------------------------------------------------------------------
struct RotData {
  std::vector<CamData> cams, trial;
  std::vector<double> dx;
  std::vector<RotLanes> lanes;
  std::vector<RotOut> out;

  explicit RotData(const int n)
      : cams(n), trial(n), dx(6 * n), lanes(n / 4), out(n / 4) {
    std::mt19937_64 rng(11);
    for (int i = 0; i < n; ++i) {
      RandomRotation(rng, cams[i].R);
      for (int a = 0; a < 6; ++a) dx[6 * i + a] = Uniform(rng, -0.05, 0.05);
      for (int k = 0; k < 9; ++k) lanes[i / 4].R[k][i % 4] = cams[i].R[k];
      for (int a = 0; a < 3; ++a) lanes[i / 4].d[a][i % 4] = dx[6 * i + 3 + a];
    }
  }
};

__attribute__((noinline)) void K1Production(RotData& d) {
  const int n = static_cast<int>(d.cams.size());
  for (int i = 0; i < n; ++i) {
    theia::LeftExpMulRot(&d.dx[6 * i + 3], d.cams[i].R, d.trial[i].R);
  }
  Escape(d.trial.data());
}

BA_AVX2 __attribute__((noinline)) void K1Soa(RotData& d) {
  const int n = static_cast<int>(d.lanes.size());
  for (int i = 0; i < n; ++i) LeftExpMulRot4_Avx2(d.lanes[i], &d.out[i]);
  Escape(d.out.data());
}

BA_AVX2 __attribute__((noinline)) void K1Gather(RotData& d) {
  const int n = static_cast<int>(d.cams.size());
  for (int i = 0; i + 4 <= n; i += 4) {
    LeftExpMulRot4Gather(&d.cams[i], &d.dx[6 * i], &d.trial[i]);
  }
  Escape(d.trial.data());
}

// ----------------------------------------------------------------------------
// K2
// ----------------------------------------------------------------------------
struct Mat3Data {
  std::vector<double> A, B, C;
  int n;
  explicit Mat3Data(const int num) : A(9 * num), B(9 * num), C(9 * num), n(num) {
    std::mt19937_64 rng(12);
    for (int i = 0; i < num; ++i) {
      RandomRotation(rng, &A[9 * i]);
      RandomRotation(rng, &B[9 * i]);
    }
  }
};

__attribute__((noinline)) void K2Production(Mat3Data& d) {
  for (int i = 0; i < d.n; ++i) {
    Mat3Mul(&d.A[9 * i], &d.B[9 * i], &d.C[9 * i]);
  }
  Escape(d.C.data());
}

BA_AVX2 __attribute__((noinline)) void K2ScalarAvx2(Mat3Data& d) {
  for (int i = 0; i < d.n; ++i) {
    Mat3Mul(&d.A[9 * i], &d.B[9 * i], &d.C[9 * i]);
  }
  Escape(d.C.data());
}

BA_AVX2 __attribute__((noinline)) void K2Intrinsics(Mat3Data& d) {
  for (int i = 0; i < d.n; ++i) {
    Mat3Mul_Avx2(&d.A[9 * i], &d.B[9 * i], &d.C[9 * i]);
  }
  Escape(d.C.data());
}

__attribute__((noinline)) void K2Asm(Mat3Data& d) {
  for (int i = 0; i < d.n; ++i) {
    ba_mat3_mul_asm(&d.A[9 * i], &d.B[9 * i], &d.C[9 * i]);
  }
  Escape(d.C.data());
}

// ----------------------------------------------------------------------------
// K3 / K4. Outputs go to small ring buffers in every variant, so that the
// large set is not limited by writing results to memory.
// ----------------------------------------------------------------------------
struct ProjData {
  Scene scene;
  std::vector<Lanes> lanes;  // only filled for the L1 set
  Res3 r3[64];
  Res4 r4[64];
  Out3 o3[16];
  Out4 o4[16];
};

__attribute__((noinline)) void K3Production(ProjData& d) {
  const int n = d.scene.num_obs();
  for (int o = 0; o < n; ++o) CostObs(d.scene, o, &d.r3[o & 63]);
  Escape(d.r3);
}

__attribute__((noinline)) void K3Inline(ProjData& d) {
  const int n = d.scene.num_obs();
  for (int o = 0; o < n; ++o) CostObs<true>(d.scene, o, &d.r3[o & 63]);
  Escape(d.r3);
}

BA_AVX2 __attribute__((noinline)) void K3ScalarAvx2(ProjData& d) {
  const int n = d.scene.num_obs();
  for (int o = 0; o < n; ++o) CostObs<true>(d.scene, o, &d.r3[o & 63]);
  Escape(d.r3);
}

__attribute__((noinline)) void K4Production(ProjData& d) {
  const int n = d.scene.num_obs();
  for (int o = 0; o < n; ++o) JacObs(d.scene, o, &d.r4[o & 63]);
  Escape(d.r4);
}

__attribute__((noinline)) void K4Inline(ProjData& d) {
  const int n = d.scene.num_obs();
  for (int o = 0; o < n; ++o) JacObs<true>(d.scene, o, &d.r4[o & 63]);
  Escape(d.r4);
}

BA_AVX2 __attribute__((noinline)) void K4ScalarAvx2(ProjData& d) {
  const int n = d.scene.num_obs();
  for (int o = 0; o < n; ++o) JacObs<true>(d.scene, o, &d.r4[o & 63]);
  Escape(d.r4);
}

BA_AVX2 __attribute__((noinline)) void K3Intrinsics(ProjData& d) {
  const int n = static_cast<int>(d.lanes.size());
  for (int i = 0; i < n; ++i) PinholeCost4_Avx2(d.lanes[i], &d.o3[i & 15]);
  Escape(d.o3);
}

__attribute__((noinline)) void K3Asm(ProjData& d) {
  const int n = static_cast<int>(d.lanes.size());
  for (int i = 0; i < n; ++i) ba_pinhole_cost4_asm(&d.lanes[i], &d.o3[i & 15]);
  Escape(d.o3);
}

BA_AVX2 __attribute__((noinline)) void K4Intrinsics(ProjData& d) {
  const int n = static_cast<int>(d.lanes.size());
  for (int i = 0; i < n; ++i) PinholeJac4_Avx2(d.lanes[i], &d.o4[i & 15]);
  Escape(d.o4);
}

__attribute__((noinline)) void K4Asm(ProjData& d) {
  const int n = static_cast<int>(d.lanes.size());
  for (int i = 0; i < n; ++i) ba_pinhole_jac4_asm(&d.lanes[i], &d.o4[i & 15]);
  Escape(d.o4);
}

BA_AVX2 __attribute__((noinline)) void K3IntrinsicsGather(ProjData& d) {
  const int n = d.scene.num_obs();
  Lanes l;
  for (int o = 0; o + 4 <= n; o += 4) {
    Gather(d.scene, o, &l);
    PinholeCost4_Avx2(l, &d.o3[(o >> 2) & 15]);
  }
  Escape(d.o3);
}

BA_AVX2 __attribute__((noinline)) void K3AsmGather(ProjData& d) {
  const int n = d.scene.num_obs();
  Lanes l;
  for (int o = 0; o + 4 <= n; o += 4) {
    Gather(d.scene, o, &l);
    ba_pinhole_cost4_asm(&l, &d.o3[(o >> 2) & 15]);
  }
  Escape(d.o3);
}

BA_AVX2 __attribute__((noinline)) void K4IntrinsicsGather(ProjData& d) {
  const int n = d.scene.num_obs();
  Lanes l;
  for (int o = 0; o + 4 <= n; o += 4) {
    Gather(d.scene, o, &l);
    PinholeJac4_Avx2(l, &d.o4[(o >> 2) & 15]);
  }
  Escape(d.o4);
}

BA_AVX2 __attribute__((noinline)) void K4AsmGather(ProjData& d) {
  const int n = d.scene.num_obs();
  Lanes l;
  for (int o = 0; o + 4 <= n; o += 4) {
    Gather(d.scene, o, &l);
    ba_pinhole_jac4_asm(&l, &d.o4[(o >> 2) & 15]);
  }
  Escape(d.o4);
}

// ----------------------------------------------------------------------------
// K5
// ----------------------------------------------------------------------------
constexpr int kBlocks = 32;

template <typename T>
struct SubData {
  alignas(64) T C[48 * kBlocks];
  alignas(64) T W[24 * kBlocks];
  alignas(64) T Et[24 * kBlocks];
  SubData() {
    std::mt19937_64 rng(13);
    for (T& v : C) v = static_cast<T>(Uniform(rng, -1, 1));
    for (T& v : W) v = static_cast<T>(Uniform(rng, -1e-3, 1e-3));
    for (T& v : Et) v = static_cast<T>(Uniform(rng, -1e-3, 1e-3));
  }
};

// The production intrinsics kernels are inlined into a target("avx2,fma")
// caller in the solver, and so they are here.
template <typename T>
__attribute__((noinline)) void K5Scalar(SubData<T>& d) {
  for (int i = 0; i < kBlocks; ++i) {
    theia::SubMat6x3_Scalar(d.C + 48 * i, d.W + 24 * i, d.Et + 24 * i);
  }
  Escape(d.C);
}

BA_AVX2 __attribute__((noinline)) void K5IntrinsicsF64(SubData<double>& d) {
  for (int i = 0; i < kBlocks; ++i) {
    theia::SubMat6x3_Fp64_Avx2(d.C + 48 * i, d.W + 24 * i, d.Et + 24 * i);
  }
  Escape(d.C);
}

BA_AVX2 __attribute__((noinline)) void K5IntrinsicsF32(SubData<float>& d) {
  for (int i = 0; i < kBlocks; ++i) {
    theia::SubMat6x3_Fp32_Avx2(d.C + 48 * i, d.W + 24 * i, d.Et + 24 * i);
  }
  Escape(d.C);
}

template <typename T>
__attribute__((noinline)) void K5Asm(SubData<T>& d) {
  for (int i = 0; i < kBlocks; ++i) {
    SubAsm(d.C + 48 * i, d.W + 24 * i, d.Et + 24 * i);
  }
  Escape(d.C);
}

void Benchmarks(const int rounds) {
  static RotData rot_l1(32), rot_all(248);
  static Mat3Data mat3(64);
  static ProjData small, large;
  static SubData<double> sub64;
  static SubData<float> sub32;

  MakeScene(21, 16, 16, 64, SceneOptions(), &small.scene);
  small.lanes.resize(16);
  for (int i = 0; i < 16; ++i) FillLanes(small.scene, 4 * i, &small.lanes[i]);
  MakeScene(22, 248, 50000, 200000, SceneOptions(), &large.scene);

  const char* const kProd = "production (SSE2)";
  const char* const kFlags = "scalar C++, AVX2+FMA allowed";
  const char* const kInl = "scalar C++, pinhole inlined (SSE2)";
  const char* const kIntr = "AVX2 intrinsics x4";
  const char* const kAsm = "assembler x4";
  std::vector<Bench> b;
  auto add = [&b](const char* kernel, const char* set, const std::string& name,
                  const double ops, std::function<void()> f) {
    b.push_back({kernel, set, name, ops, std::move(f)});
  };

  add("K1 exp(d)*R", "L1 (32)", kProd, 32, [] { K1Production(rot_l1); });
  add("K1 exp(d)*R", "L1 (32)", "AVX2 intrinsics x4, SoA", 32,
      [] { K1Soa(rot_l1); });
  add("K1 exp(d)*R", "cams (248)", kProd, 248, [] { K1Production(rot_all); });
  add("K1 exp(d)*R", "cams (248)", "AVX2 intrinsics x4, gather+scatter", 248,
      [] { K1Gather(rot_all); });

  add("K2 3x3*3x3", "L1 (64)", kProd, 64, [] { K2Production(mat3); });
  add("K2 3x3*3x3", "L1 (64)", kFlags, 64, [] { K2ScalarAvx2(mat3); });
  add("K2 3x3*3x3", "L1 (64)", "AVX2 intrinsics", 64,
      [] { K2Intrinsics(mat3); });
  add("K2 3x3*3x3", "L1 (64)", "assembler (call per product)", 64,
      [] { K2Asm(mat3); });

  add("K3 cost", "(a) L1 (64)", kProd, 64, [] { K3Production(small); });
  add("K3 cost", "(a) L1 (64)", kInl, 64, [] { K3Inline(small); });
  add("K3 cost", "(a) L1 (64)", kFlags, 64, [] { K3ScalarAvx2(small); });
  add("K3 cost", "(a) L1 (64)", kIntr, 64, [] { K3Intrinsics(small); });
  add("K3 cost", "(a) L1 (64)", kAsm, 64, [] { K3Asm(small); });
  add("K3 cost", "(b) 200k", kProd, 200000, [] { K3Production(large); });
  add("K3 cost", "(b) 200k", kInl, 200000, [] { K3Inline(large); });
  add("K3 cost", "(b) 200k", kFlags, 200000, [] { K3ScalarAvx2(large); });
  add("K3 cost", "(b) 200k", std::string(kIntr) + " + gather", 200000,
      [] { K3IntrinsicsGather(large); });
  add("K3 cost", "(b) 200k", std::string(kAsm) + " + gather", 200000,
      [] { K3AsmGather(large); });

  add("K4 res+Jac", "(a) L1 (64)", kProd, 64, [] { K4Production(small); });
  add("K4 res+Jac", "(a) L1 (64)", kInl, 64, [] { K4Inline(small); });
  add("K4 res+Jac", "(a) L1 (64)", kFlags, 64, [] { K4ScalarAvx2(small); });
  add("K4 res+Jac", "(a) L1 (64)", kIntr, 64, [] { K4Intrinsics(small); });
  add("K4 res+Jac", "(a) L1 (64)", kAsm, 64, [] { K4Asm(small); });
  add("K4 res+Jac", "(b) 200k", kProd, 200000, [] { K4Production(large); });
  add("K4 res+Jac", "(b) 200k", kInl, 200000, [] { K4Inline(large); });
  add("K4 res+Jac", "(b) 200k", kFlags, 200000, [] { K4ScalarAvx2(large); });
  add("K4 res+Jac", "(b) 200k", std::string(kIntr) + " + gather", 200000,
      [] { K4IntrinsicsGather(large); });
  add("K4 res+Jac", "(b) 200k", std::string(kAsm) + " + gather", 200000,
      [] { K4AsmGather(large); });

  add("K5 C-=W*Et f64", "L1 (32)", "production scalar (SSE2)", kBlocks,
      [] { K5Scalar(sub64); });
  add("K5 C-=W*Et f64", "L1 (32)", "production AVX2 intrinsics", kBlocks,
      [] { K5IntrinsicsF64(sub64); });
  add("K5 C-=W*Et f64", "L1 (32)", "assembler (call per block)", kBlocks,
      [] { K5Asm(sub64); });
  add("K5 C-=W*Et f32", "L1 (32)", "production scalar (SSE2)", kBlocks,
      [] { K5Scalar(sub32); });
  add("K5 C-=W*Et f32", "L1 (32)", "production AVX2 intrinsics", kBlocks,
      [] { K5IntrinsicsF32(sub32); });
  add("K5 C-=W*Et f32", "L1 (32)", "assembler (call per block)", kBlocks,
      [] { K5Asm(sub32); });

  RunAll(b, rounds);
  PrintTable(b);
}

}  // namespace
}  // namespace ba_kernels

// Usage: ba_kernels [rounds] (default 200). Exit code 1 if a variant disagrees
// with production, 2 if only a finite difference check of a production Jacobian
// fails.
int main(int argc, char** argv) {
  using namespace ba_kernels;
  if (!__builtin_cpu_supports("avx2") || !__builtin_cpu_supports("fma")) {
    std::printf("This benchmark needs AVX2 and FMA.\n");
    return 1;
  }
  const int rounds = argc > 1 ? std::atoi(argv[1]) : 200;

  std::printf("== Variants against production ==\n");
  bool ok = CheckRot();
  ok &= CheckMat3();
  ok &= CheckProjection();
  ok &= CheckSubMat<double>("f64", 1e-12);
  ok &= CheckSubMat<float>("f32", 1e-5);
  ok &= CheckDivision4();

  std::printf("\n== Production Jacobians against central differences ==\n");
  bool jac_ok = CheckProductionJq();
  jac_ok &= CheckPointAndCameraJacobians();
  PrintFisheyeNearAxis();

  std::printf("\nvariants: %s, production Jacobians: %s\n",
              ok ? "PASS" : "FAIL", jac_ok ? "PASS" : "FAIL");
  if (!ok) return 1;

  Benchmarks(rounds);
  return jac_ok ? 0 : 2;
}
