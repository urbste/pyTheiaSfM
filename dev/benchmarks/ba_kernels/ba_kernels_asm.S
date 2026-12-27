// Hand written AVX2+FMA kernels, System V AMD64 ABI. See ba_kernels_types.h.
//
// All functions are leaves without a stack frame. They only touch argument
// registers and ymm0-ymm15, which are all caller saved, so no callee saved
// register (rbx, rbp, r12-r15) has to be preserved.

#if defined(__x86_64__) && defined(__linux__)

        .intel_syntax noprefix
        .text

// Offsets into struct Lanes (bytes).
        .equ L_R,    0
        .equ L_C,    288
        .equ L_X,    384
        .equ L_F,    480
        .equ L_FY,   512
        .equ L_SKEW, 544
        .equ L_CX,   576
        .equ L_CY,   608
        .equ L_K1,   640
        .equ L_K2,   672
        .equ L_U,    704
        .equ L_V,    736
// Offsets into struct Out3 / Out4.
        .equ O_EX,   0
        .equ O_EY,   32
        .equ O_JQ,   64
        .equ O_JP,   256
        .equ O_JC,   448

        .macro FUNC name
        .p2align 5
        .globl \name
        .type \name, @function
\name:
        .endm

        .macro ENDFUNC name
        .size \name, . - \name
        .endm

// ---------------------------------------------------------------------------
// void ba_mat3_mul_asm(const double* A /*rdi*/, const double* B /*rsi*/,
//                      double* C /*rdx*/)
// ymm0-2 hold the rows of B in lanes 0..2 (lane 3 is garbage).
// ---------------------------------------------------------------------------
        .macro MAT3_ROW i, dst
        vbroadcastsd ymm3, qword ptr [rdi + 24*\i]
        vbroadcastsd ymm4, qword ptr [rdi + 24*\i + 8]
        vbroadcastsd ymm5, qword ptr [rdi + 24*\i + 16]
        vmulpd      \dst, ymm3, ymm0
        vfmadd231pd \dst, ymm4, ymm1
        vfmadd231pd \dst, ymm5, ymm2
        .endm

FUNC ba_mat3_mul_asm
        vmovupd ymm0, [rsi]                  // b0 b1 b2 -
        vmovupd ymm1, [rsi + 24]             // b3 b4 b5 -
        vpermpd ymm2, [rsi + 40], 0x39       // b6 b7 b8 - (no read past b8)
        MAT3_ROW 0, ymm6
        MAT3_ROW 1, ymm7
        MAT3_ROW 2, ymm8
        vmovupd [rdx], ymm6                  // lane 3 is overwritten below
        vmovupd [rdx + 24], ymm7
        vmovupd [rdx + 48], xmm8
        vextractf128 xmm8, ymm8, 1
        vmovsd  qword ptr [rdx + 64], xmm8
        vzeroupper
        ret
ENDFUNC ba_mat3_mul_asm

// ---------------------------------------------------------------------------
// Common part of the projection kernels. rdi = Lanes*. Produces
//   ymm0 = qx, ymm1 = qy, ymm2 = qz, ymm3 = 1/qz, ymm4 = u, ymm5 = v,
//   ymm6 = r2, ymm7 = d = 1 + r2 (k1 + k2 r2)
// and clobbers ymm8-ymm11.
// ---------------------------------------------------------------------------
        .macro QROW dst, r
        vmulpd      \dst, ymm9,  [rdi + L_R + 96*\r + 32]   // R[r][1] dy
        vfmadd231pd \dst, ymm10, [rdi + L_R + 96*\r + 64]   // + R[r][2] dz
        vfmadd231pd \dst, ymm8,  [rdi + L_R + 96*\r]        // + R[r][0] dx
        .endm

        .macro PROJECT_HEAD
        vmovapd ymm8,  [rdi + L_X]
        vmovapd ymm9,  [rdi + L_X + 32]
        vmovapd ymm10, [rdi + L_X + 64]
        vsubpd  ymm8,  ymm8,  [rdi + L_C]
        vsubpd  ymm9,  ymm9,  [rdi + L_C + 32]
        vsubpd  ymm10, ymm10, [rdi + L_C + 64]
        QROW ymm0, 0
        QROW ymm1, 1
        QROW ymm2, 2
        vpcmpeqd ymm11, ymm11, ymm11
        vpsllq   ymm11, ymm11, 54
        vpsrlq   ymm11, ymm11, 2             // ymm11 = 1.0
        vdivpd  ymm3, ymm11, ymm2
        vmulpd  ymm4, ymm0, ymm3
        vmulpd  ymm5, ymm1, ymm3
        vmulpd  ymm6, ymm4, ymm4
        vfmadd231pd ymm6, ymm5, ymm5
        vmovapd ymm7, [rdi + L_K2]
        vfmadd213pd ymm7, ymm6, [rdi + L_K1]  // k1 + k2 r2
        vfmadd213pd ymm7, ymm6, ymm11         // d
        .endm

// ex, ey from du = u d, dv = v d. Clobbers ymm8-ymm11.
        .macro PROJECT_RESIDUAL
        vmulpd  ymm8, ymm4, ymm7              // du
        vmulpd  ymm9, ymm5, ymm7              // dv
        vmulpd  ymm10, ymm8, [rdi + L_F]
        vfmadd231pd ymm10, ymm9, [rdi + L_SKEW]
        vaddpd  ymm10, ymm10, [rdi + L_CX]
        vsubpd  ymm10, ymm10, [rdi + L_U]
        vmulpd  ymm11, ymm9, [rdi + L_FY]
        vaddpd  ymm11, ymm11, [rdi + L_CY]
        vsubpd  ymm11, ymm11, [rdi + L_V]
        vmovapd [rsi + O_EX], ymm10
        vmovapd [rsi + O_EY], ymm11
        .endm

// void ba_pinhole_cost4_asm(const Lanes* in /*rdi*/, Out3* out /*rsi*/)
FUNC ba_pinhole_cost4_asm
        PROJECT_HEAD
        PROJECT_RESIDUAL
        vzeroupper
        ret
ENDFUNC ba_pinhole_cost4_asm

// ---------------------------------------------------------------------------
// void ba_pinhole_jac4_asm(const Lanes* in /*rdi*/, Out4* out /*rsi*/)
// ---------------------------------------------------------------------------

// Row \row (0 or 1) of Jp = Jq R and of Jc, with (j0 j1 j2) in the given
// registers. Expects qx qy qz in ymm0-2, sign mask in ymm15. Clobbers
// ymm3-ymm5.
        .macro JAC_ROW row, j0, j1, j2
        .irp col, 0, 1, 2
        vmulpd      ymm3, \j0, [rdi + L_R + 32*\col]
        vfmadd231pd ymm3, \j1, [rdi + L_R + 32*(3 + \col)]
        vfmadd231pd ymm3, \j2, [rdi + L_R + 32*(6 + \col)]
        vmovapd [rsi + O_JP + 96*\row + 32*\col], ymm3
        vxorpd  ymm4, ymm3, ymm15
        vmovapd [rsi + O_JC + 192*\row + 32*\col], ymm4
        .endr
        vmulpd      ymm3, \j2, ymm1          // j2 qy
        vfnmadd231pd ymm3, \j1, ymm2         // - j1 qz
        vmovapd [rsi + O_JC + 192*\row + 96], ymm3
        vmulpd      ymm4, \j0, ymm2          // j0 qz
        vfnmadd231pd ymm4, \j2, ymm0         // - j2 qx
        vmovapd [rsi + O_JC + 192*\row + 128], ymm4
        vmulpd      ymm5, \j1, ymm0          // j1 qx
        vfnmadd231pd ymm5, \j0, ymm1         // - j0 qy
        vmovapd [rsi + O_JC + 192*\row + 160], ymm5
        .endm

FUNC ba_pinhole_jac4_asm
        PROJECT_HEAD
        PROJECT_RESIDUAL
        // dr = k1 + 2 k2 r2
        vmovapd ymm8, [rdi + L_K2]
        vaddpd  ymm8, ymm8, ymm8
        vfmadd213pd ymm8, ymm6, [rdi + L_K1]  // ymm8 = dr
        vaddpd  ymm9, ymm4, ymm4              // 2u
        vaddpd  ymm10, ymm5, ymm5             // 2v
        vmulpd  ymm11, ymm9, ymm5             // 2uv
        vmulpd  ymm11, ymm11, ymm8            // d01
        vmulpd  ymm9, ymm9, ymm4              // 2uu
        vfmadd213pd ymm9, ymm8, ymm7          // d00
        vmulpd  ymm10, ymm10, ymm5            // 2vv
        vfmadd213pd ymm10, ymm8, ymm7         // d11
        // a00 = f d00 + skew d01, a01 = f d01 + skew d11
        vmulpd  ymm12, ymm9, [rdi + L_F]
        vfmadd231pd ymm12, ymm11, [rdi + L_SKEW]
        vmulpd  ymm13, ymm11, [rdi + L_F]
        vfmadd231pd ymm13, ymm10, [rdi + L_SKEW]
        // a10 = fy d01, a11 = fy d11
        vmulpd  ymm14, ymm11, [rdi + L_FY]
        vmulpd  ymm15, ymm10, [rdi + L_FY]
        // Jq: ymm6..ymm11 = j00 j01 j02 j10 j11 j12
        vmulpd  ymm6, ymm12, ymm3
        vmulpd  ymm7, ymm13, ymm3
        vmulpd  ymm8, ymm12, ymm4
        vfmadd231pd ymm8, ymm13, ymm5         // a00 u + a01 v
        vmulpd  ymm9, ymm14, ymm3
        vmulpd  ymm10, ymm15, ymm3
        vmulpd  ymm11, ymm14, ymm4
        vfmadd231pd ymm11, ymm15, ymm5        // a10 u + a11 v
        vpcmpeqd ymm15, ymm15, ymm15
        vpsllq   ymm15, ymm15, 63             // sign mask
        vxorpd  ymm12, ymm3, ymm15            // -1/qz
        vmulpd  ymm8, ymm8, ymm12
        vmulpd  ymm11, ymm11, ymm12
        vmovapd [rsi + O_JQ], ymm6
        vmovapd [rsi + O_JQ + 32], ymm7
        vmovapd [rsi + O_JQ + 64], ymm8
        vmovapd [rsi + O_JQ + 96], ymm9
        vmovapd [rsi + O_JQ + 128], ymm10
        vmovapd [rsi + O_JQ + 160], ymm11
        JAC_ROW 0, ymm6, ymm7, ymm8
        JAC_ROW 1, ymm9, ymm10, ymm11
        vzeroupper
        ret
ENDFUNC ba_pinhole_jac4_asm

// ---------------------------------------------------------------------------
// void ba_submat6x3_f64_asm(double* C /*rdi*/, const double* W /*rsi*/,
//                           const double* Et /*rdx*/)
// Et (3x8) stays in ymm0-5, two rows of C are updated per iteration.
// ---------------------------------------------------------------------------
FUNC ba_submat6x3_f64_asm
        vmovapd ymm0, [rdx]
        vmovapd ymm1, [rdx + 32]
        vmovapd ymm2, [rdx + 64]
        vmovapd ymm3, [rdx + 96]
        vmovapd ymm4, [rdx + 128]
        vmovapd ymm5, [rdx + 160]
        .irp r, 0, 2, 4
        vmovapd ymm6, [rdi + 64*\r]
        vmovapd ymm7, [rdi + 64*\r + 32]
        vmovapd ymm8, [rdi + 64*(\r + 1)]
        vmovapd ymm9, [rdi + 64*(\r + 1) + 32]
        vbroadcastsd ymm10, qword ptr [rsi + 32*\r]
        vbroadcastsd ymm11, qword ptr [rsi + 32*(\r + 1)]
        vfnmadd231pd ymm6, ymm10, ymm0
        vfnmadd231pd ymm7, ymm10, ymm1
        vfnmadd231pd ymm8, ymm11, ymm0
        vfnmadd231pd ymm9, ymm11, ymm1
        vbroadcastsd ymm10, qword ptr [rsi + 32*\r + 8]
        vbroadcastsd ymm11, qword ptr [rsi + 32*(\r + 1) + 8]
        vfnmadd231pd ymm6, ymm10, ymm2
        vfnmadd231pd ymm7, ymm10, ymm3
        vfnmadd231pd ymm8, ymm11, ymm2
        vfnmadd231pd ymm9, ymm11, ymm3
        vbroadcastsd ymm10, qword ptr [rsi + 32*\r + 16]
        vbroadcastsd ymm11, qword ptr [rsi + 32*(\r + 1) + 16]
        vfnmadd231pd ymm6, ymm10, ymm4
        vfnmadd231pd ymm7, ymm10, ymm5
        vfnmadd231pd ymm8, ymm11, ymm4
        vfnmadd231pd ymm9, ymm11, ymm5
        vmovapd [rdi + 64*\r], ymm6
        vmovapd [rdi + 64*\r + 32], ymm7
        vmovapd [rdi + 64*(\r + 1)], ymm8
        vmovapd [rdi + 64*(\r + 1) + 32], ymm9
        .endr
        vzeroupper
        ret
ENDFUNC ba_submat6x3_f64_asm

// ---------------------------------------------------------------------------
// void ba_submat6x3_f32_asm(float* C /*rdi*/, const float* W /*rsi*/,
//                           const float* Et /*rdx*/)
// One ymm register is one row. All six rows are in flight at once.
// ---------------------------------------------------------------------------
FUNC ba_submat6x3_f32_asm
        vmovaps ymm0, [rdx]
        vmovaps ymm1, [rdx + 32]
        vmovaps ymm2, [rdx + 64]
        .irp r, 0, 1, 2, 3, 4, 5
        vmovaps ymm3, [rdi + 32*\r]
        vbroadcastss ymm4, dword ptr [rsi + 16*\r]
        vbroadcastss ymm5, dword ptr [rsi + 16*\r + 4]
        vbroadcastss ymm6, dword ptr [rsi + 16*\r + 8]
        vfnmadd231ps ymm3, ymm4, ymm0
        vfnmadd231ps ymm3, ymm5, ymm1
        vfnmadd231ps ymm3, ymm6, ymm2
        vmovaps [rdi + 32*\r], ymm3
        .endr
        vzeroupper
        ret
ENDFUNC ba_submat6x3_f32_asm

#endif  // __x86_64__ && __linux__

        .section .note.GNU-stack, "", @progbits
