/* r5900_rt.h - runtime support for C code generated from R5900 (PS2 EE) machine code by ps2rc.
 *
 * A straightforward, correctness-first model. Semantics: the R5900 behaviour, checked instruction by instruction
 * against the PCSX2 interpreter (the oracle, tests/poc1); the deviations from PCSX2 are listed below.
 *
 * FPU model (PCSX2-interpreter equivalent with GameDB eeClampMode 2, "extra + preserve sign"):
 *   inputs with exponent 0 -> +-0, exponent 255 -> +-0x7F7FFFFF; arithmetic in IEEE single with the host FPU in
 *   round-toward-zero + flush-to-zero mode (r5900_host_fpu_init); results Inf -> +-0x7F7FFFFF, denormal -> +-0.
 *   Documented deviation from Sony hardware: exponent-255 values are ordinary numbers on the EE and Fmax is 0x7FFFFFFF.
 *   FCR31: only the C (condition) bit is modelled (no cause/sticky flags).
 * Shift-amount register: this runtime keeps it as a bit count (MTSAB stores ((rs ^ imm) & 15) * 8, QFSRV uses it as
 * is); PCSX2 keeps bytes, so MFSA reads 8x PCSX2's value - the one accepted difference of tests/poc1.
 */
#ifndef R5900_RT_H
#define R5900_RT_H

#include <stdint.h>
#include <string.h>

typedef union __attribute__((aligned(16))) {
    uint64_t d[2];
    int64_t sd[2];
    uint32_t w[4];
    int32_t sw[4];
    uint16_t h[8];
    int16_t sh[8];
    uint8_t b[16];
    int8_t sb[16];
} R5900Reg128;

/* RT_V128: the helpers below that take or return R5900Reg128 BY VALUE. Forced inline on ARM (2026-11-25, PGO crash):
   AAPCS only guarantees an 8-byte stack, and GCC places a call's return slot and its by-value argument copies for
   this 16-aligned type at 8-byte alignment, while an out-of-line copy of the helper uses NEON accesses with the
   ":128" alignment hint on them (vst2.8 {..}, [r0 :128]) -> alignment fault (data abort). Plain -O2 inlines every
   one of these, so it never showed; profile-guided builds leave the cold call sites out of line. */
#if defined(__arm__)
#define RT_V128 static inline __attribute__((always_inline))
#else
#define RT_V128 static inline
#endif

/* VU0 state for COP2 macro mode (see the "VU0 macro mode" section below) */
typedef struct R5900VU0 {
    R5900Reg128 vf[32];          /* VF00-VF31. vf[0] is never read or written: VF00 = (0, 0, 0, 1.0) is a constant */
    R5900Reg128 acc;             /* ACC */
    uint32_t vi[32];             /* CCR[2,n]: VI00-VI15 (16-bit, VI00 = 0 constant), 16 status, 17 MAC, 18 clip, 20 R,
                                    21 I, 22 Q, 23 P, 26 TPC, 27 CMSAR0, 28 FBRST, 29 VPU-STAT, 31 CMSAR1 */
} R5900VU0;

typedef struct R5900Ctx {
    R5900Reg128 r[32];
    R5900Reg128 hi, lo;          /* d[0]: pipeline 0 HI/LO, d[1]: HI1/LO1 */
    uint32_t sa;                 /* shift amount in bits */
    union { float f; uint32_t u; } fpr[32], acc;
    uint32_t fcr31;
    uint8_t *ram;                /* guest memory window */
    uint32_t ram_mask;           /* window size - 1 (power of two) */
    R5900VU0 vu0;                /* VU0 registers (COP2 macro mode), appended 2026-10-03 */
    uint32_t vu_backedges;       /* a translated VU micro program call's backward jumps (micro_gen's runaway guard) */
} R5900Ctx;

/* ------------------------------------------------------------------ memory (little-endian guest == host)
   Halfword/word/doubleword accesses are naturally aligned: on the EE a misaligned LH/LW/LD/SH/SW/SD raises an
   address error, so correct guest code never issues one (the host traps the same way). The guest window must be
   allocated 16-byte aligned. */
#define RT_PTR(c, a) ((c)->ram + ((uint32_t)(a) & (c)->ram_mask))
#define RT_AL(c, a, n) __builtin_assume_aligned(RT_PTR(c, a), n)
static inline uint8_t  rt_lb(R5900Ctx *c, uint32_t a) { return *RT_PTR(c, a); }
static inline uint16_t rt_lh(R5900Ctx *c, uint32_t a) { uint16_t v; memcpy(&v, RT_AL(c, a, 2), 2); return v; }
static inline uint32_t rt_lw(R5900Ctx *c, uint32_t a) { uint32_t v; memcpy(&v, RT_AL(c, a, 4), 4); return v; }
static inline uint64_t rt_ld(R5900Ctx *c, uint32_t a) { uint64_t v; memcpy(&v, RT_AL(c, a, 8), 8); return v; }
static inline void rt_sb(R5900Ctx *c, uint32_t a, uint8_t v) { *RT_PTR(c, a) = v; }
static inline void rt_sh(R5900Ctx *c, uint32_t a, uint16_t v) { memcpy(RT_AL(c, a, 2), &v, 2); }
static inline void rt_sw(R5900Ctx *c, uint32_t a, uint32_t v) { memcpy(RT_AL(c, a, 4), &v, 4); }
static inline void rt_sd(R5900Ctx *c, uint32_t a, uint64_t v) { memcpy(RT_AL(c, a, 8), &v, 8); }
static inline void rt_lq(R5900Ctx *c, uint32_t a, R5900Reg128 *d) { memcpy(d, RT_AL(c, a & ~15u, 16), 16); }
static inline void rt_sq(R5900Ctx *c, uint32_t a, const R5900Reg128 *s) { memcpy(RT_AL(c, a & ~15u, 16), s, 16); }

static inline int64_t rt_lwl(R5900Ctx *c, uint32_t a, uint64_t old) {
    static const uint32_t mask[4] = {0x00ffffff, 0x0000ffff, 0x000000ff, 0x00000000};
    unsigned s = a & 3; uint32_t mem = rt_lw(c, a & ~3u);
    return (int32_t)(((uint32_t)old & mask[s]) | (mem << (24 - 8 * s)));
}
static inline uint64_t rt_lwr(R5900Ctx *c, uint32_t a, uint64_t old) {
    static const uint32_t mask[4] = {0x00000000, 0xff000000, 0xffff0000, 0xffffff00};
    unsigned s = a & 3; uint32_t mem = rt_lw(c, a & ~3u);
    uint32_t v = ((uint32_t)old & mask[s]) | (mem >> (8 * s));
    if (s == 0) return (uint64_t)(int64_t)(int32_t)v;           /* whole word: sign-extend */
    return (old & 0xFFFFFFFF00000000ull) | v;                    /* partial: upper half preserved */
}
static inline uint64_t rt_ldl(R5900Ctx *c, uint32_t a, uint64_t old) {
    unsigned s = a & 7; uint64_t mem = rt_ld(c, a & ~7u);
    uint64_t keep = s == 7 ? 0 : (0x00ffffffffffffffull >> (8 * s));
    return (old & keep) | (mem << (56 - 8 * s));
}
static inline uint64_t rt_ldr(R5900Ctx *c, uint32_t a, uint64_t old) {
    unsigned s = a & 7; uint64_t mem = rt_ld(c, a & ~7u);
    uint64_t keep = s == 0 ? 0 : ~(0xffffffffffffffffull >> (8 * s));
    return (old & keep) | (mem >> (8 * s));
}
/* unaligned stores (little-endian): SWL/SDL write the register's high bytes ending at `a`, SWR/SDR its low bytes
   starting at `a`; the other bytes of the aligned word/doubleword are kept */
static inline void rt_swl(R5900Ctx *c, uint32_t a, uint64_t v) {
    unsigned s = a & 3; uint32_t mem = rt_lw(c, a & ~3u);
    uint32_t keep = s == 3 ? 0 : (0xffffff00u << (8 * s));
    rt_sw(c, a & ~3u, (mem & keep) | ((uint32_t)v >> (24 - 8 * s)));
}
static inline void rt_swr(R5900Ctx *c, uint32_t a, uint64_t v) {
    unsigned s = a & 3; uint32_t mem = rt_lw(c, a & ~3u);
    uint32_t keep = s == 0 ? 0 : (0xffffffffu >> (32 - 8 * s));
    rt_sw(c, a & ~3u, (mem & keep) | ((uint32_t)v << (8 * s)));
}
static inline void rt_sdl(R5900Ctx *c, uint32_t a, uint64_t v) {
    unsigned s = a & 7; uint64_t mem = rt_ld(c, a & ~7u);
    uint64_t keep = s == 7 ? 0 : (0xffffffffffffff00ull << (8 * s));
    rt_sd(c, a & ~7u, (mem & keep) | (v >> (56 - 8 * s)));
}
static inline void rt_sdr(R5900Ctx *c, uint32_t a, uint64_t v) {
    unsigned s = a & 7; uint64_t mem = rt_ld(c, a & ~7u);
    uint64_t keep = s == 0 ? 0 : (0xffffffffffffffffull >> (64 - 8 * s));
    rt_sd(c, a & ~7u, (mem & keep) | (v << (8 * s)));
}

/* the same accessors over a function-local copy of the window (back-end v1+): stores through the guest window cannot
   alias a local, so the compiler keeps base and mask in registers instead of reloading them from the context */
typedef struct { uint8_t *ram; uint32_t mask; } R5900Mem;
#define RM_PTR(m, a) ((m).ram + ((uint32_t)(a) & (m).mask))
#define RM_AL(m, a, n) __builtin_assume_aligned(RM_PTR(m, a), n)
static inline uint8_t  rm_lb(R5900Mem m, uint32_t a) { return *RM_PTR(m, a); }
static inline uint16_t rm_lh(R5900Mem m, uint32_t a) { uint16_t v; memcpy(&v, RM_AL(m, a, 2), 2); return v; }
static inline uint32_t rm_lw(R5900Mem m, uint32_t a) { uint32_t v; memcpy(&v, RM_AL(m, a, 4), 4); return v; }
static inline uint64_t rm_ld(R5900Mem m, uint32_t a) { uint64_t v; memcpy(&v, RM_AL(m, a, 8), 8); return v; }
static inline void rm_sb(R5900Mem m, uint32_t a, uint8_t v) { *RM_PTR(m, a) = v; }
static inline void rm_sh(R5900Mem m, uint32_t a, uint16_t v) { memcpy(RM_AL(m, a, 2), &v, 2); }
static inline void rm_sw(R5900Mem m, uint32_t a, uint32_t v) { memcpy(RM_AL(m, a, 4), &v, 4); }
static inline void rm_sd(R5900Mem m, uint32_t a, uint64_t v) { memcpy(RM_AL(m, a, 8), &v, 8); }
static inline int64_t rm_lwl(R5900Mem m, uint32_t a, uint64_t old) {
    static const uint32_t mask[4] = {0x00ffffff, 0x0000ffff, 0x000000ff, 0x00000000};
    unsigned s = a & 3; uint32_t mem = rm_lw(m, a & ~3u);
    return (int32_t)(((uint32_t)old & mask[s]) | (mem << (24 - 8 * s)));
}
static inline uint64_t rm_lwr(R5900Mem m, uint32_t a, uint64_t old) {
    static const uint32_t mask[4] = {0x00000000, 0xff000000, 0xffff0000, 0xffffff00};
    unsigned s = a & 3; uint32_t mem = rm_lw(m, a & ~3u);
    uint32_t v = ((uint32_t)old & mask[s]) | (mem >> (8 * s));
    if (s == 0) return (uint64_t)(int64_t)(int32_t)v;
    return (old & 0xFFFFFFFF00000000ull) | v;
}
static inline uint64_t rm_ldl(R5900Mem m, uint32_t a, uint64_t old) {
    unsigned s = a & 7; uint64_t mem = rm_ld(m, a & ~7u);
    uint64_t keep = s == 7 ? 0 : (0x00ffffffffffffffull >> (8 * s));
    return (old & keep) | (mem << (56 - 8 * s));
}
static inline uint64_t rm_ldr(R5900Mem m, uint32_t a, uint64_t old) {
    unsigned s = a & 7; uint64_t mem = rm_ld(m, a & ~7u);
    uint64_t keep = s == 0 ? 0 : ~(0xffffffffffffffffull >> (8 * s));
    return (old & keep) | (mem >> (8 * s));
}
static inline void rm_swl(R5900Mem m, uint32_t a, uint64_t v) {
    unsigned s = a & 3; uint32_t mem = rm_lw(m, a & ~3u);
    uint32_t keep = s == 3 ? 0 : (0xffffff00u << (8 * s));
    rm_sw(m, a & ~3u, (mem & keep) | ((uint32_t)v >> (24 - 8 * s)));
}
static inline void rm_swr(R5900Mem m, uint32_t a, uint64_t v) {
    unsigned s = a & 3; uint32_t mem = rm_lw(m, a & ~3u);
    uint32_t keep = s == 0 ? 0 : (0xffffffffu >> (32 - 8 * s));
    rm_sw(m, a & ~3u, (mem & keep) | ((uint32_t)v << (8 * s)));
}
static inline void rm_sdl(R5900Mem m, uint32_t a, uint64_t v) {
    unsigned s = a & 7; uint64_t mem = rm_ld(m, a & ~7u);
    uint64_t keep = s == 7 ? 0 : (0xffffffffffffff00ull << (8 * s));
    rm_sd(m, a & ~7u, (mem & keep) | (v >> (56 - 8 * s)));
}
static inline void rm_sdr(R5900Mem m, uint32_t a, uint64_t v) {
    unsigned s = a & 7; uint64_t mem = rm_ld(m, a & ~7u);
    uint64_t keep = s == 0 ? 0 : (0xffffffffffffffffull >> (64 - 8 * s));
    rm_sd(m, a & ~7u, (mem & keep) | (v << (8 * s)));
}
/* 128-bit accesses of LQC2/SQC2 in the back-end v1+ (v0 uses rt_lq/rt_sq): the low 4 address bits are ignored like
   LQ/SQ (an unaligned LQC2/SQC2 is an address error on the EE; PCSX2's recompiler masks the address); the VU0 register
   side is 16-byte aligned too (without the hint GCC copies into it with unaligned stores). One line each:
   ps2rc/pipeline/patch_rt_header.py replaces these definitions by name. */
static inline void rm_lq(R5900Mem m, uint32_t a, R5900Reg128 *d) { memcpy(__builtin_assume_aligned(d, 16), RM_AL(m, a & ~15u, 16), 16); }
static inline void rm_sq(R5900Mem m, uint32_t a, const R5900Reg128 *s) { memcpy(RM_AL(m, a & ~15u, 16), __builtin_assume_aligned(s, 16), 16); }

/* back-end v5 lever maskbase (step S4): the window mask applies to the base register only and the 16-bit offset is
   added after it, so the compiler shares ram + (base & mask) between the accesses through one base. The address is
   the rm_* one whenever (base & mask) + offset stays inside the window; otherwise (an end pointer such as 0x02000000
   with a negative offset, a pointer just below a mirror, an access beyond the end of RAM) it lies up to 32 KB + 16
   outside: the harness must keep RMB_GUARD bytes of host memory before and after the window [ram, ram + mask].
   RMB_CHECK (test builds): every such access calls rmb_mismatch(base, offset) (provided by the harness) first and
   then takes the rm_* address. */
#define RMB_GUARD 0x10000u
#ifdef RMB_CHECK
void rmb_mismatch(uint32_t base, int32_t off);
static inline uint8_t *rmb_ptr(R5900Mem m, uint32_t b, int32_t o) {
    uint32_t lo = b & m.mask;
    if ((int32_t)lo + o < 0 || lo + (uint32_t)o > m.mask) { rmb_mismatch(b, o); return RM_PTR(m, b + (uint32_t)o); }
    return m.ram + lo + o;
}
#define RMB_PTR(m, b, o) rmb_ptr(m, (uint32_t)(b), (int32_t)(o))
#else
#define RMB_PTR(m, b, o) ((m).ram + ((uint32_t)(b) & (m).mask) + (int32_t)(o))
#endif
#define RMB_AL(m, b, o, n) __builtin_assume_aligned(RMB_PTR(m, b, o), n)
static inline uint8_t  rmb_lb(R5900Mem m, uint32_t b, int32_t o) { return *RMB_PTR(m, b, o); }
static inline uint16_t rmb_lh(R5900Mem m, uint32_t b, int32_t o) { uint16_t v; memcpy(&v, RMB_AL(m, b, o, 2), 2); return v; }
static inline uint32_t rmb_lw(R5900Mem m, uint32_t b, int32_t o) { uint32_t v; memcpy(&v, RMB_AL(m, b, o, 4), 4); return v; }
static inline uint64_t rmb_ld(R5900Mem m, uint32_t b, int32_t o) { uint64_t v; memcpy(&v, RMB_AL(m, b, o, 8), 8); return v; }
static inline void rmb_sb(R5900Mem m, uint32_t b, int32_t o, uint8_t v) { *RMB_PTR(m, b, o) = v; }
static inline void rmb_sh(R5900Mem m, uint32_t b, int32_t o, uint16_t v) { memcpy(RMB_AL(m, b, o, 2), &v, 2); }
static inline void rmb_sw(R5900Mem m, uint32_t b, int32_t o, uint32_t v) { memcpy(RMB_AL(m, b, o, 4), &v, 4); }
static inline void rmb_sd(R5900Mem m, uint32_t b, int32_t o, uint64_t v) { memcpy(RMB_AL(m, b, o, 8), &v, 8); }
/* the unaligned and 128-bit forms: the aligned word / doubleword / quadword around base + offset */
static inline int64_t rmb_lwl(R5900Mem m, uint32_t b, int32_t o, uint64_t old) {
    static const uint32_t mask[4] = {0x00ffffff, 0x0000ffff, 0x000000ff, 0x00000000};
    unsigned s = (b + (uint32_t)o) & 3; uint32_t mem = rmb_lw(m, b, o - (int32_t)s);
    return (int32_t)(((uint32_t)old & mask[s]) | (mem << (24 - 8 * s)));
}
static inline uint64_t rmb_lwr(R5900Mem m, uint32_t b, int32_t o, uint64_t old) {
    static const uint32_t mask[4] = {0x00000000, 0xff000000, 0xffff0000, 0xffffff00};
    unsigned s = (b + (uint32_t)o) & 3; uint32_t mem = rmb_lw(m, b, o - (int32_t)s);
    uint32_t v = ((uint32_t)old & mask[s]) | (mem >> (8 * s));
    if (s == 0) return (uint64_t)(int64_t)(int32_t)v;
    return (old & 0xFFFFFFFF00000000ull) | v;
}
static inline uint64_t rmb_ldl(R5900Mem m, uint32_t b, int32_t o, uint64_t old) {
    unsigned s = (b + (uint32_t)o) & 7; uint64_t mem = rmb_ld(m, b, o - (int32_t)s);
    uint64_t keep = s == 7 ? 0 : (0x00ffffffffffffffull >> (8 * s));
    return (old & keep) | (mem << (56 - 8 * s));
}
static inline uint64_t rmb_ldr(R5900Mem m, uint32_t b, int32_t o, uint64_t old) {
    unsigned s = (b + (uint32_t)o) & 7; uint64_t mem = rmb_ld(m, b, o - (int32_t)s);
    uint64_t keep = s == 0 ? 0 : ~(0xffffffffffffffffull >> (8 * s));
    return (old & keep) | (mem >> (8 * s));
}
static inline void rmb_swl(R5900Mem m, uint32_t b, int32_t o, uint64_t v) {
    unsigned s = (b + (uint32_t)o) & 3; uint32_t mem = rmb_lw(m, b, o - (int32_t)s);
    uint32_t keep = s == 3 ? 0 : (0xffffff00u << (8 * s));
    rmb_sw(m, b, o - (int32_t)s, (mem & keep) | ((uint32_t)v >> (24 - 8 * s)));
}
static inline void rmb_swr(R5900Mem m, uint32_t b, int32_t o, uint64_t v) {
    unsigned s = (b + (uint32_t)o) & 3; uint32_t mem = rmb_lw(m, b, o - (int32_t)s);
    uint32_t keep = s == 0 ? 0 : (0xffffffffu >> (32 - 8 * s));
    rmb_sw(m, b, o - (int32_t)s, (mem & keep) | ((uint32_t)v << (8 * s)));
}
static inline void rmb_sdl(R5900Mem m, uint32_t b, int32_t o, uint64_t v) {
    unsigned s = (b + (uint32_t)o) & 7; uint64_t mem = rmb_ld(m, b, o - (int32_t)s);
    uint64_t keep = s == 7 ? 0 : (0xffffffffffffff00ull << (8 * s));
    rmb_sd(m, b, o - (int32_t)s, (mem & keep) | (v >> (56 - 8 * s)));
}
static inline void rmb_sdr(R5900Mem m, uint32_t b, int32_t o, uint64_t v) {
    unsigned s = (b + (uint32_t)o) & 7; uint64_t mem = rmb_ld(m, b, o - (int32_t)s);
    uint64_t keep = s == 0 ? 0 : (0xffffffffffffffffull >> (64 - 8 * s));
    rmb_sd(m, b, o - (int32_t)s, (mem & keep) | (v << (8 * s)));
}
static inline void rmb_lq(R5900Mem m, uint32_t b, int32_t o, R5900Reg128 *d) { memcpy(__builtin_assume_aligned(d, 16), RMB_AL(m, b, o - (int32_t)((b + (uint32_t)o) & 15), 16), 16); }
static inline void rmb_sq(R5900Mem m, uint32_t b, int32_t o, const R5900Reg128 *s) { memcpy(RMB_AL(m, b, o - (int32_t)((b + (uint32_t)o) & 15), 16), __builtin_assume_aligned(s, 16), 16); }

/* back-end v5 lever ufuse: an adjacent LDL/LDR (LWL/LWR, SDL/SDR, SWL/SWR) pair of
   one register and base covering the 8 (4) bytes at base + offset is one unaligned access (lwl/lwr, swl/swr on the
   Allegrex). Every byte has the address the two merges use; RMB_CHECK also checks the last byte. Only ABI-mode
   functions with maskbase use them (the rt_ / rm_ forms exist for the generic rewrite of the back-end). */
static inline uint64_t rt_uld(R5900Ctx *c, uint32_t a) { uint64_t v; memcpy(&v, RT_PTR(c, a), 8); return v; }
static inline uint32_t rt_ulw(R5900Ctx *c, uint32_t a) { uint32_t v; memcpy(&v, RT_PTR(c, a), 4); return v; }
static inline void rt_usd(R5900Ctx *c, uint32_t a, uint64_t v) { memcpy(RT_PTR(c, a), &v, 8); }
static inline void rt_usw(R5900Ctx *c, uint32_t a, uint64_t v) { uint32_t w = (uint32_t)v; memcpy(RT_PTR(c, a), &w, 4); }
static inline uint64_t rm_uld(R5900Mem m, uint32_t a) { uint64_t v; memcpy(&v, RM_PTR(m, a), 8); return v; }
static inline uint32_t rm_ulw(R5900Mem m, uint32_t a) { uint32_t v; memcpy(&v, RM_PTR(m, a), 4); return v; }
static inline void rm_usd(R5900Mem m, uint32_t a, uint64_t v) { memcpy(RM_PTR(m, a), &v, 8); }
static inline void rm_usw(R5900Mem m, uint32_t a, uint64_t v) { uint32_t w = (uint32_t)v; memcpy(RM_PTR(m, a), &w, 4); }
#ifdef RMB_CHECK
#define RMB_UCHK(m, b, o, n) ((void)RMB_PTR(m, b, (o) + (n) - 1))
#else
#define RMB_UCHK(m, b, o, n) ((void)0)
#endif
static inline uint64_t rmb_uld(R5900Mem m, uint32_t b, int32_t o) { uint64_t v; RMB_UCHK(m, b, o, 8); memcpy(&v, RMB_PTR(m, b, o), 8); return v; }
static inline uint32_t rmb_ulw(R5900Mem m, uint32_t b, int32_t o) { uint32_t v; RMB_UCHK(m, b, o, 4); memcpy(&v, RMB_PTR(m, b, o), 4); return v; }
static inline void rmb_usd(R5900Mem m, uint32_t b, int32_t o, uint64_t v) { RMB_UCHK(m, b, o, 8); memcpy(RMB_PTR(m, b, o), &v, 8); }
static inline void rmb_usw(R5900Mem m, uint32_t b, int32_t o, uint64_t v) { uint32_t w = (uint32_t)v; RMB_UCHK(m, b, o, 4); memcpy(RMB_PTR(m, b, o), &w, 4); }

/* ------------------------------------------------------------------ provided by the generated code / the harness */
void rc_dispatch(R5900Ctx *c, uint32_t guest_addr);        /* JALR / indirect jump: call the function at guest_addr */
typedef void (*rc_fn)(R5900Ctx *c);
typedef rc_fn (*rc_lookup_fn)(uint32_t guest_addr);
#define RC_MAX_OVERLAYS 16
/* overlays (r5900_rt.c): several translated overlays share the guest window [rc_overlay_lo, rc_overlay_hi); the
   dispatcher sends guest addresses inside it to the lookup of the overlay currently loaded (0 = none) */
extern int rc_overlay_current;
extern uint32_t rc_overlay_lo, rc_overlay_hi;
extern rc_lookup_fn rc_overlay_lookup[RC_MAX_OVERLAYS];
/* code overlays linked into the boot ELF as sections at one window (translate.py [overlays] scheme "elf"): the
   generated <unit>_ovimg.c lists them with sample words of their code; hle/core/hle_overlay.c registers them at boot
   and the dispatcher identifies the resident one by those words (quick = the first words checked at every dispatch
   into the window: they differ from every other overlay's) */
typedef struct { uint32_t addr, word; } RcOverlaySample;
typedef struct {
    int id;
    const char *name;
    uint32_t lo, hi;
    int n_samples, n_quick;
    const RcOverlaySample *samples;
    rc_lookup_fn lookup;
} RcOverlayImage;
const RcOverlayImage *rc_overlay_image_table(int *n);       /* generated (weak in the HLE: absent = no such overlays) */
/* EE kernel calls (r5900_rt.c): SYSCALL with the number in v1 (negative: the interrupt-context variant, same slot)
   runs rt_syscall_table[|number|]; an empty slot is rt_fatal("syscall") */
typedef void (*rt_syscall_fn)(R5900Ctx *c);
#define RT_NSYSCALLS 256
extern rt_syscall_fn rt_syscall_table[RT_NSYSCALLS];
void rt_syscall(R5900Ctx *c, uint32_t pc);
/* unrecoverable guest event: what = "break", "syscall", "trap", "dispatch" (unknown target), "switch" (jump-table
   index out of range), "leave" (control left a function to a non-function address), COP0 mnemonics.
   The harness decides (abort, report, longjmp); generated code returns from the current function if it comes back. */
void rt_fatal(R5900Ctx *c, const char *what, uint32_t pc, uint32_t value);
/* VU0 micro subroutines (r5900_rt.c): VCALLMS/VCALLMSR call rt_vu0_callms(c, pc of the instruction, start address in
   VU0 micro memory in bytes = imm15 * 8 resp. CMSAR0 * 8). Micro mode is not emulated: an HLE installs
   rt_vu0_callms_hook (it runs the subroutine to completion on c->vu0, so the .I interlock variants of QMFC2/CFC2 that
   follow see its results); without a hook it is rt_fatal("vcallms", pc, address). */
typedef void (*rt_vu0_callms_fn)(R5900Ctx *c, uint32_t pc, uint32_t addr);
extern rt_vu0_callms_fn rt_vu0_callms_hook;
void rt_vu0_callms(R5900Ctx *c, uint32_t pc, uint32_t addr);
/* COP0 condition CPCOND0 (BC0F/BC0T/BC0FL/BC0TL; Sony libs poll it for DMA completion: PCSX2 COP0.cpp CPCOND0 =
   ((D_STAT.CIS | ~D_PCR.CPC) & 0x3FF) == 0x3FF). DMA is HLE: rt_cpcond0_hook, default 1 = "transfers complete" so the
   polling loops terminate. */
typedef int (*rt_cpcond0_fn)(R5900Ctx *c);
extern rt_cpcond0_fn rt_cpcond0_hook;
int rt_cpcond0(R5900Ctx *c);

/* callee-saved context copies (s0-s7, fp: 128 bits; f20-f31) kept across a call by an exact function of an ABI-mode
   program (back-end abi_exempt): the ABI-mode callee keeps those registers in C locals and may leave other values in
   their context copies, while the exact caller's context must stay what the EE ABI preserves (added 2026-10-03) */
typedef struct { R5900Reg128 r[9]; uint32_t f[12]; } R5900CSave;
static inline void rt_cs_save(const R5900Ctx *c, R5900CSave *s) {
    memcpy(&s->r[0], &c->r[16], 8 * sizeof(R5900Reg128)); s->r[8] = c->r[30];
    for (int i = 0; i < 12; i++) s->f[i] = c->fpr[20 + i].u;
}
static inline void rt_cs_restore(R5900Ctx *c, const R5900CSave *s) {
    memcpy(&c->r[16], &s->r[0], 8 * sizeof(R5900Reg128)); c->r[30] = s->r[8];
    for (int i = 0; i < 12; i++) c->fpr[20 + i].u = s->f[i];
}

/* ------------------------------------------------------------------ integer helpers */
#define SX32(x) ((uint64_t)(int64_t)(int32_t)(uint32_t)(x))

static inline void rt_mult(R5900Ctx *c, int p, int64_t a, int64_t b) {         /* p = pipeline 0/1 */
    int64_t r = (int64_t)(int32_t)a * (int64_t)(int32_t)b;
    c->lo.d[p] = SX32(r); c->hi.d[p] = SX32(r >> 32);
}
static inline void rt_multu(R5900Ctx *c, int p, uint64_t a, uint64_t b) {
    uint64_t r = (uint64_t)(uint32_t)a * (uint64_t)(uint32_t)b;
    c->lo.d[p] = SX32(r); c->hi.d[p] = SX32(r >> 32);
}
static inline void rt_div(R5900Ctx *c, int p, uint64_t a, uint64_t b) {
    int32_t x = (int32_t)a, y = (int32_t)b;
    if ((uint32_t)x == 0x80000000u && y == -1) { c->lo.d[p] = SX32(0x80000000u); c->hi.d[p] = 0; }
    else if (y != 0) { c->lo.d[p] = SX32(x / y); c->hi.d[p] = SX32(x % y); }
    else { c->lo.d[p] = x < 0 ? 1 : (uint64_t)-1; c->hi.d[p] = SX32(x); }
}
static inline void rt_divu(R5900Ctx *c, int p, uint64_t a, uint64_t b) {
    uint32_t x = (uint32_t)a, y = (uint32_t)b;
    if (y != 0) { c->lo.d[p] = SX32(x / y); c->hi.d[p] = SX32(x % y); }
    else { c->lo.d[p] = (uint64_t)-1; c->hi.d[p] = SX32(x); }
}
static inline void rt_madd(R5900Ctx *c, int p, uint64_t a, uint64_t b) {
    int64_t acc = (int64_t)((uint64_t)(uint32_t)c->lo.d[p] | ((uint64_t)(uint32_t)c->hi.d[p] << 32));
    int64_t r = acc + (int64_t)(int32_t)a * (int64_t)(int32_t)b;
    c->lo.d[p] = SX32(r); c->hi.d[p] = SX32((uint64_t)r >> 32);
}
static inline void rt_maddu(R5900Ctx *c, int p, uint64_t a, uint64_t b) {
    uint64_t acc = (uint64_t)(uint32_t)c->lo.d[p] | ((uint64_t)(uint32_t)c->hi.d[p] << 32);
    uint64_t r = acc + (uint64_t)(uint32_t)a * (uint64_t)(uint32_t)b;
    c->lo.d[p] = SX32(r); c->hi.d[p] = SX32(r >> 32);
}
/* back-end v5 (lever "hilo"): the same operations on HI/LO held in C locals (lo = LO of the pipeline, hi = HI) */
static inline void rl_mult(uint64_t *lo, uint64_t *hi, int64_t a, int64_t b) {
    int64_t r = (int64_t)(int32_t)a * (int64_t)(int32_t)b;
    *lo = SX32(r); *hi = SX32(r >> 32);
}
static inline void rl_multu(uint64_t *lo, uint64_t *hi, uint64_t a, uint64_t b) {
    uint64_t r = (uint64_t)(uint32_t)a * (uint64_t)(uint32_t)b;
    *lo = SX32(r); *hi = SX32(r >> 32);
}
static inline void rl_div(uint64_t *lo, uint64_t *hi, uint64_t a, uint64_t b) {
    int32_t x = (int32_t)a, y = (int32_t)b;
    if ((uint32_t)x == 0x80000000u && y == -1) { *lo = SX32(0x80000000u); *hi = 0; }
    else if (y != 0) { *lo = SX32(x / y); *hi = SX32(x % y); }
    else { *lo = x < 0 ? 1 : (uint64_t)-1; *hi = SX32(x); }
}
static inline void rl_divu(uint64_t *lo, uint64_t *hi, uint64_t a, uint64_t b) {
    uint32_t x = (uint32_t)a, y = (uint32_t)b;
    if (y != 0) { *lo = SX32(x / y); *hi = SX32(x % y); }
    else { *lo = (uint64_t)-1; *hi = SX32(x); }
}
static inline void rl_madd(uint64_t *lo, uint64_t *hi, uint64_t a, uint64_t b) {
    int64_t acc = (int64_t)((uint64_t)(uint32_t)*lo | ((uint64_t)(uint32_t)*hi << 32));
    int64_t r = acc + (int64_t)(int32_t)a * (int64_t)(int32_t)b;
    *lo = SX32(r); *hi = SX32((uint64_t)r >> 32);
}
static inline void rl_maddu(uint64_t *lo, uint64_t *hi, uint64_t a, uint64_t b) {
    uint64_t acc = (uint64_t)(uint32_t)*lo | ((uint64_t)(uint32_t)*hi << 32);
    uint64_t r = acc + (uint64_t)(uint32_t)a * (uint64_t)(uint32_t)b;
    *lo = SX32(r); *hi = SX32(r >> 32);
}

/* ------------------------------------------------------------------ FPU */
#define F_FMAX 0x7F7FFFFFu
static inline uint32_t f_in(uint32_t x) {
    uint32_t e = x & 0x7F800000u;
    if (e == 0) return x & 0x80000000u;
    if (e == 0x7F800000u) return (x & 0x80000000u) | F_FMAX;
    return x;
}
static inline uint32_t f_out(uint32_t x) {
    uint32_t e = x & 0x7F800000u;
    if (e == 0x7F800000u) return (x & 0x80000000u) | F_FMAX;
    if (e == 0) return x & 0x80000000u;
    return x;
}
static inline float u2f(uint32_t u) { float f; memcpy(&f, &u, 4); return f; }
static inline uint32_t f2u(float f) { uint32_t u; memcpy(&u, &f, 4); return u; }
static inline float F(uint32_t raw) { return u2f(f_in(raw)); }

static inline uint32_t fpu_add(uint32_t a, uint32_t b) { return f_out(f2u(F(a) + F(b))); }
static inline uint32_t fpu_sub(uint32_t a, uint32_t b) { return f_out(f2u(F(a) - F(b))); }
static inline uint32_t fpu_mul(uint32_t a, uint32_t b) { return f_out(f2u(F(a) * F(b))); }
static inline uint32_t fpu_div(uint32_t a, uint32_t b) {
    if ((b & 0x7F800000u) == 0) return ((a ^ b) & 0x80000000u) | F_FMAX;
    return f_out(f2u(F(a) / F(b)));
}

static inline uint32_t fpu_sqrt(uint32_t t) {
    if ((t & 0x7F800000u) == 0) return t & 0x80000000u;
    return f2u(__builtin_sqrtf(u2f(f_in(t) & 0x7FFFFFFFu)));
}
static inline uint32_t fpu_sqrt_c(uint32_t t) {     /* t known clean (finite, normal or zero) */
    if ((t & 0x7F800000u) == 0) return t & 0x80000000u;
    return f2u(__builtin_sqrtf(u2f(t & 0x7FFFFFFFu)));
}
static inline uint32_t fpu_rsqrt(uint32_t s, uint32_t t) {
    if ((t & 0x7F800000u) == 0) return (t & 0x80000000u) | F_FMAX;
    float r = __builtin_sqrtf(u2f(f_in(t) & 0x7FFFFFFFu));
    return f_out(f2u(F(s) / u2f(f_in(f2u(r)))));
}
static inline uint32_t fpu_max(uint32_t a, uint32_t b) {
    return ((int32_t)a < 0 && (int32_t)b < 0) ? ((int32_t)a < (int32_t)b ? a : b) : ((int32_t)a > (int32_t)b ? a : b);
}
static inline uint32_t fpu_min(uint32_t a, uint32_t b) {
    return ((int32_t)a < 0 && (int32_t)b < 0) ? ((int32_t)a > (int32_t)b ? a : b) : ((int32_t)a < (int32_t)b ? a : b);
}
static inline uint32_t fpu_madd(uint32_t acc, uint32_t a, uint32_t b) {
    uint32_t p = f2u(F(a) * F(b));
    return f_out(f2u(F(acc) + F(p)));
}
static inline uint32_t fpu_msub(uint32_t acc, uint32_t a, uint32_t b) {
    uint32_t p = f2u(F(a) * F(b));
    return f_out(f2u(F(acc) - F(p)));
}
static inline uint32_t fpu_madda(uint32_t acc, uint32_t a, uint32_t b) {   /* ACC += product (ACC unclamped) */
    return f_out(f2u(u2f(acc) + F(a) * F(b)));
}
static inline uint32_t fpu_msuba(uint32_t acc, uint32_t a, uint32_t b) {
    return f_out(f2u(u2f(acc) - F(a) * F(b)));
}
static inline uint32_t fpu_cvt_w(uint32_t a) {
    if ((a & 0x7F800000u) <= 0x4E800000u) return (uint32_t)(int32_t)u2f(a);
    return (a & 0x80000000u) ? 0x80000000u : 0x7FFFFFFFu;
}
static inline uint32_t fpu_cvt_s(uint32_t a) { return f2u((float)(int32_t)a); }
#define FCR31_C 0x00800000u
static inline void fpu_cmp(R5900Ctx *c, int cond) { if (cond) c->fcr31 |= FCR31_C; else c->fcr31 &= ~FCR31_C; }

/* back-end v5 (lever "clampmin2"): the same input clamp as f_in (exponent 0 -> +-0,
   exponent 255 -> +-0x7F7FFFFF, else unchanged), branchless: x + (min(|x|, FMAX) - |x|), with the magnitude 0 for
   exponent 0 (psp-gcc: ext, and, min, movz, subu, addu). Equal to f_in for all 2^32 inputs (tests/test_v5_clamp.py). */
static inline uint32_t f_in5(uint32_t x) {
    int32_t a = (int32_t)(x & 0x7FFFFFFFu);
    int32_t m = a < (int32_t)F_FMAX ? a : (int32_t)F_FMAX;
    m = ((x >> 23) & 0xFFu) ? m : 0;
    return x + (uint32_t)(m - a);
}
static inline float F5(uint32_t raw) { return u2f(f_in5(raw)); }
/* RT_FZ255 (lane C2; build-time variant of the EE program's units only: Y_GEN_EE=-DRT_FZ255, mk/build.sh): the
   operand clamp reduced to the exponent-255 test, exact ONLY where the host FPU runs round-toward-zero with
   flush-to-zero of results AND of inputs (Vita VFP: FPSCR RMode 3 + FZ, hle_vita.c - FZ flushes the inputs of every VFP
   data-processing instruction to the zero of their sign; x86 host: MXCSR RZ + FTZ + DAZ, hle_host.c). A denormal
   operand then reads as the zero of its sign inside the arithmetic, which is f_in's exponent-0 rule, so only the
   exponent-255 mapping (-> +-0x7F7FFFFF) has to be done in integer code. Every operand helper below is used only
   where its value goes into arithmetic or a compare (F5: operands; f_in5: the lever-clamp1 LWC1/MTC1 definitions,
   whose value has no raw use - backend_c._clamp1_defs); raw-bit uses (stores, moves, MFC1, the DIV-by-zero and SQRT
   exponent-0 tests on the raw word) never see it. Proof and the exhaustive edge test: tests/fz255/.
   On Thumb-2 (Vita) the test is and + cmp + it + bfieq (the low 31 bits of FMAX inserted under the sign: 4
   instructions, a single-output asm GCC can CSE) instead of GCC's if-converted C form (and, and, orr, cmp, it, mov);
   RT_FZ255=2 takes the C form there too. */
#ifdef RT_FZ255
#if RT_FZ255 != 2 && defined(__arm__) && defined(__thumb2__)
static inline __attribute__((always_inline)) uint32_t f_cl255(uint32_t x)
{
    uint32_t t = x & 0x7F800000u, r;
    __asm__("cmp %1, #0x7f800000\n\tit eq\n\tbfieq %0, %2, #0, #31" : "=r"(r) : "r"(t), "r"(F_FMAX), "0"(x) : "cc");
    return r;
}
#else
static inline __attribute__((always_inline)) uint32_t f_cl255(uint32_t x)
{
    return __builtin_expect((x & 0x7F800000u) == 0x7F800000u, 0) ? (x & 0x80000000u) | F_FMAX : x;
}
#endif
#define f_in5(x) f_cl255(x)
#define F5(x) u2f(f_cl255(x))
/* (lane XV, Y_GEN_EE=-DXV_CL3) the same exponent-255 test in 3 instructions: exponent 255 <=> (x << 1) > 0xFEFFFFFF
   (unsigned), so cmp K, x, lsl #1 leaves "lo" exactly for those words - no and, no temporary */
#if defined(XV_CL3) && defined(__arm__) && defined(__thumb2__)
static inline __attribute__((always_inline)) uint32_t f_cl255v(uint32_t x)
{
    uint32_t r;
    __asm__("cmp %1, %0, lsl #1\n\tit lo\n\tbfilo %0, %2, #0, #31" : "=r"(r) : "r"(0xFEFFFFFFu), "r"(F_FMAX), "0"(x) : "cc");
    return r;
}
#else
#define f_cl255v(x) f_cl255(x)
#endif
#endif
static inline uint32_t fpu_sqrt5(uint32_t t) {
    if ((t & 0x7F800000u) == 0) return t & 0x80000000u;
    return f2u(__builtin_sqrtf(u2f(f_in5(t) & 0x7FFFFFFFu)));
}
static inline uint32_t fpu_rsqrt5(uint32_t s, uint32_t t) {
    if ((t & 0x7F800000u) == 0) return (t & 0x80000000u) | F_FMAX;
    float r = __builtin_sqrtf(u2f(f_in5(t) & 0x7FFFFFFFu));
    return f_out(f2u(F5(s) / u2f(f_in5(f2u(r)))));
}
static inline uint32_t fpu_madda5(uint32_t acc, uint32_t a, uint32_t b) { return f_out(f2u(u2f(acc) + F5(a) * F5(b))); }
static inline uint32_t fpu_msuba5(uint32_t acc, uint32_t a, uint32_t b) { return f_out(f2u(u2f(acc) - F5(a) * F5(b))); }
static inline uint64_t fpu_cfc1(R5900Ctx *c, int fs) {
    if (fs == 31) return SX32(c->fcr31);
    if (fs == 0) return 0x2E00;
    return 0;
}

/* ------------------------------------------------------------------ MMI (128-bit, lanes) */
RT_V128 R5900Reg128 R(const R5900Ctx *c, int n) { return c->r[n]; }
static inline uint32_t sat_u32(uint64_t v) { return v > 0xFFFFFFFFull ? 0xFFFFFFFFu : (uint32_t)v; }
static inline int32_t sat_s32(int64_t v) { return v > 0x7FFFFFFF ? 0x7FFFFFFF : v < -0x7FFFFFFFLL - 1 ? (int32_t)0x80000000 : (int32_t)v; }

RT_V128 R5900Reg128 mmi_paddw(R5900Reg128 a, R5900Reg128 b) { for (int i = 0; i < 4; i++) a.w[i] += b.w[i]; return a; }
RT_V128 R5900Reg128 mmi_psubw(R5900Reg128 a, R5900Reg128 b) { for (int i = 0; i < 4; i++) a.w[i] -= b.w[i]; return a; }
RT_V128 R5900Reg128 mmi_psubb(R5900Reg128 a, R5900Reg128 b) { for (int i = 0; i < 16; i++) a.b[i] -= b.b[i]; return a; }
RT_V128 R5900Reg128 mmi_paddub(R5900Reg128 a, R5900Reg128 b) {
    for (int i = 0; i < 16; i++) { unsigned v = a.b[i] + b.b[i]; a.b[i] = v > 255 ? 255 : v; } return a;
}
RT_V128 R5900Reg128 mmi_padduw(R5900Reg128 a, R5900Reg128 b) {
    for (int i = 0; i < 4; i++) a.w[i] = sat_u32((uint64_t)a.w[i] + b.w[i]);

    return a;
}
RT_V128 R5900Reg128 mmi_psubsw(R5900Reg128 a, R5900Reg128 b) {
    for (int i = 0; i < 4; i++) a.sw[i] = sat_s32((int64_t)a.sw[i] - b.sw[i]);

    return a;
}
RT_V128 R5900Reg128 mmi_pand(R5900Reg128 a, R5900Reg128 b) { a.d[0] &= b.d[0]; a.d[1] &= b.d[1]; return a; }
RT_V128 R5900Reg128 mmi_por(R5900Reg128 a, R5900Reg128 b) { a.d[0] |= b.d[0]; a.d[1] |= b.d[1]; return a; }
RT_V128 R5900Reg128 mmi_pxor(R5900Reg128 a, R5900Reg128 b) { a.d[0] ^= b.d[0]; a.d[1] ^= b.d[1]; return a; }
RT_V128 R5900Reg128 mmi_pnor(R5900Reg128 a, R5900Reg128 b) { a.d[0] = ~(a.d[0] | b.d[0]); a.d[1] = ~(a.d[1] | b.d[1]); return a; }
RT_V128 R5900Reg128 mmi_pcpyld(R5900Reg128 s, R5900Reg128 t) { R5900Reg128 r; r.d[0] = t.d[0]; r.d[1] = s.d[0]; return r; }
RT_V128 R5900Reg128 mmi_pcpyud(R5900Reg128 s, R5900Reg128 t) { R5900Reg128 r; r.d[0] = s.d[1]; r.d[1] = t.d[1]; return r; }
RT_V128 R5900Reg128 mmi_pextlw(R5900Reg128 s, R5900Reg128 t) {
    R5900Reg128 r; r.w[0] = t.w[0]; r.w[1] = s.w[0]; r.w[2] = t.w[1]; r.w[3] = s.w[1]; return r;
}
RT_V128 R5900Reg128 mmi_pextuw(R5900Reg128 s, R5900Reg128 t) {
    R5900Reg128 r; r.w[0] = t.w[2]; r.w[1] = s.w[2]; r.w[2] = t.w[3]; r.w[3] = s.w[3]; return r;
}
RT_V128 R5900Reg128 mmi_pextlh(R5900Reg128 s, R5900Reg128 t) {
    R5900Reg128 r; for (int i = 0; i < 4; i++) { r.h[2 * i] = t.h[i]; r.h[2 * i + 1] = s.h[i]; } return r;
}
RT_V128 R5900Reg128 mmi_pextlb(R5900Reg128 s, R5900Reg128 t) {
    R5900Reg128 r; for (int i = 0; i < 8; i++) { r.b[2 * i] = t.b[i]; r.b[2 * i + 1] = s.b[i]; } return r;
}
RT_V128 R5900Reg128 mmi_ppacw(R5900Reg128 s, R5900Reg128 t) {
    R5900Reg128 r; r.w[0] = t.w[0]; r.w[1] = t.w[2]; r.w[2] = s.w[0]; r.w[3] = s.w[2]; return r;
}
RT_V128 R5900Reg128 mmi_ppac5(R5900Reg128 t) {
    R5900Reg128 r;
    for (int i = 0; i < 4; i++) {
        uint32_t v = t.w[i];
        r.w[i] = ((v >> 3) & 0x1F) | (((v >> 11) & 0x1F) << 5) | (((v >> 19) & 0x1F) << 10) | ((v >> 16) & 0x8000);
    }
    return r;
}
RT_V128 R5900Reg128 mmi_pexew(R5900Reg128 t) { R5900Reg128 r = t; r.w[0] = t.w[2]; r.w[2] = t.w[0]; return r; }
RT_V128 R5900Reg128 mmi_prot3w(R5900Reg128 t) { R5900Reg128 r = t; r.w[0] = t.w[1]; r.w[1] = t.w[2]; r.w[2] = t.w[0]; return r; }
RT_V128 R5900Reg128 mmi_pcpyh(R5900Reg128 t) {
    R5900Reg128 r; for (int i = 0; i < 4; i++) { r.h[i] = t.h[0]; r.h[4 + i] = t.h[4]; } return r;
}
RT_V128 R5900Reg128 mmi_pinteh(R5900Reg128 s, R5900Reg128 t) {
    R5900Reg128 r; for (int i = 0; i < 4; i++) { r.h[2 * i] = t.h[2 * i]; r.h[2 * i + 1] = s.h[2 * i]; } return r;
}
RT_V128 R5900Reg128 mmi_psllw(R5900Reg128 t, int sa) { for (int i = 0; i < 4; i++) t.w[i] <<= sa; return t; }
RT_V128 R5900Reg128 mmi_psrlw(R5900Reg128 t, int sa) { for (int i = 0; i < 4; i++) t.w[i] >>= sa; return t; }
RT_V128 R5900Reg128 mmi_pcgtw(R5900Reg128 a, R5900Reg128 b) {
    for (int i = 0; i < 4; i++) a.w[i] = a.sw[i] > b.sw[i] ? 0xFFFFFFFFu : 0;

    return a;
}
RT_V128 R5900Reg128 mmi_pceqw(R5900Reg128 a, R5900Reg128 b) {
    for (int i = 0; i < 4; i++) a.w[i] = a.w[i] == b.w[i] ? 0xFFFFFFFFu : 0;

    return a;
}
RT_V128 R5900Reg128 mmi_pmaxw(R5900Reg128 a, R5900Reg128 b) {
    for (int i = 0; i < 4; i++) if (b.sw[i] > a.sw[i]) a.sw[i] = b.sw[i];

    return a;
}
RT_V128 R5900Reg128 mmi_pminw(R5900Reg128 a, R5900Reg128 b) {
    for (int i = 0; i < 4; i++) if (b.sw[i] < a.sw[i]) a.sw[i] = b.sw[i];

    return a;
}
static inline uint32_t plzcw1(int32_t v) {           /* leading bits equal to the sign bit, minus one */
    uint32_t x = (uint32_t)(v < 0 ? ~v : v);
    uint32_t n = 0;
    for (int i = 31; i >= 0 && !((x >> i) & 1); i--) n++;
    return n - 1;
}
RT_V128 R5900Reg128 mmi_plzcw(R5900Reg128 old, R5900Reg128 s) {
    old.w[0] = plzcw1(s.sw[0]); old.w[1] = plzcw1(s.sw[1]); return old;
}
RT_V128 R5900Reg128 mmi_qfsrv(R5900Reg128 s, R5900Reg128 t, uint32_t shift_bits) {
    /* 256-bit {s:t} >> sa, low 128 bits */
    unsigned n = shift_bits & 127;
    uint64_t q[4] = {t.d[0], t.d[1], s.d[0], s.d[1]};
    R5900Reg128 r;
    for (int i = 0; i < 2; i++) {
        unsigned bit = n + 64 * i, k = bit / 64, o = bit % 64;
        uint64_t lo = q[k], hi = k + 1 < 4 ? q[k + 1] : 0;
        r.d[i] = o ? (lo >> o) | (hi << (64 - o)) : lo;
    }
    return r;
}
/* halfword/byte MMI (as Sony's libipu uses them), PCSX2 MMI.cpp semantics: wrap-around adds, signed compares, shift
   count & 15 */
RT_V128 R5900Reg128 mmi_paddh(R5900Reg128 a, R5900Reg128 b) { for (int i = 0; i < 8; i++) a.h[i] += b.h[i]; return a; }
RT_V128 R5900Reg128 mmi_pcgth(R5900Reg128 a, R5900Reg128 b) {
    for (int i = 0; i < 8; i++) a.h[i] = a.sh[i] > b.sh[i] ? 0xFFFFu : 0;
    return a;
}
RT_V128 R5900Reg128 mmi_pmaxh(R5900Reg128 a, R5900Reg128 b) {
    for (int i = 0; i < 8; i++) if (b.sh[i] >= a.sh[i]) a.sh[i] = b.sh[i];
    return a;
}
RT_V128 R5900Reg128 mmi_pminh(R5900Reg128 a, R5900Reg128 b) {
    for (int i = 0; i < 8; i++) if (b.sh[i] <= a.sh[i]) a.sh[i] = b.sh[i];
    return a;
}
RT_V128 R5900Reg128 mmi_ppacb(R5900Reg128 s, R5900Reg128 t) {
    R5900Reg128 r; for (int i = 0; i < 8; i++) { r.b[i] = t.b[2 * i]; r.b[8 + i] = s.b[2 * i]; } return r;
}
RT_V128 R5900Reg128 mmi_pextub(R5900Reg128 s, R5900Reg128 t) {
    R5900Reg128 r; for (int i = 0; i < 8; i++) { r.b[2 * i] = t.b[8 + i]; r.b[2 * i + 1] = s.b[8 + i]; } return r;
}
RT_V128 R5900Reg128 mmi_psllh(R5900Reg128 t, int sa) { for (int i = 0; i < 8; i++) t.h[i] = (uint16_t)(t.h[i] << (sa & 15)); return t; }
RT_V128 R5900Reg128 mmi_psrlh(R5900Reg128 t, int sa) { for (int i = 0; i < 8; i++) t.h[i] = (uint16_t)(t.h[i] >> (sa & 15)); return t; }
RT_V128 R5900Reg128 mmi_psrah(R5900Reg128 t, int sa) { for (int i = 0; i < 8; i++) t.sh[i] = (int16_t)(t.sh[i] >> (sa & 15)); return t; }
RT_V128 R5900Reg128 mmi_psraw(R5900Reg128 t, int sa) { for (int i = 0; i < 4; i++) t.sw[i] = t.sw[i] >> (sa & 31); return t; }
RT_V128 R5900Reg128 mmi_paddsw(R5900Reg128 a, R5900Reg128 b) {
    for (int i = 0; i < 4; i++) a.sw[i] = sat_s32((int64_t)a.sw[i] + b.sw[i]);
    return a;
}
RT_V128 R5900Reg128 mmi_psubub(R5900Reg128 a, R5900Reg128 b) {
    for (int i = 0; i < 16; i++) a.b[i] = a.b[i] > b.b[i] ? (uint8_t)(a.b[i] - b.b[i]) : 0;
    return a;
}
/* PPACH: rd halfwords 0-3 = rt halfwords 0, 2, 4, 6; 4-7 = rs halfwords 0, 2, 4, 6 */
RT_V128 R5900Reg128 mmi_ppach(R5900Reg128 s, R5900Reg128 t) {
    R5900Reg128 r; for (int i = 0; i < 4; i++) { r.h[i] = t.h[2 * i]; r.h[4 + i] = s.h[2 * i]; } return r;
}
/* PABSW: |word|, 0x80000000 saturates to 0x7FFFFFFF */
RT_V128 R5900Reg128 mmi_pabsw(R5900Reg128 t) {
    for (int i = 0; i < 4; i++) t.w[i] = t.w[i] == 0x80000000u ? 0x7FFFFFFFu : (uint32_t)(t.sw[i] < 0 ? -t.sw[i] : t.sw[i]);
    return t;
}
RT_V128 R5900Reg128 mmi_psubh(R5900Reg128 a, R5900Reg128 b) { for (int i = 0; i < 8; i++) a.h[i] -= b.h[i]; return a; }
RT_V128 R5900Reg128 mmi_padduh(R5900Reg128 a, R5900Reg128 b) {
    for (int i = 0; i < 8; i++) { unsigned v = (unsigned)a.h[i] + b.h[i]; a.h[i] = (uint16_t)(v > 0xFFFF ? 0xFFFF : v); }
    return a;
}
/* PEXCW: words 0 2 1 3 of rt; PREVH: the halfwords of each doubleword reversed */
RT_V128 R5900Reg128 mmi_pexcw(R5900Reg128 t) { R5900Reg128 r = t; r.w[1] = t.w[2]; r.w[2] = t.w[1]; return r; }
RT_V128 R5900Reg128 mmi_prevh(R5900Reg128 t) {
    R5900Reg128 r; for (int i = 0; i < 4; i++) { r.h[i] = t.h[3 - i]; r.h[4 + i] = t.h[7 - i]; } return r;
}
/* PSLLVW: words 0 and 2 of rt shifted left by rs words 0 / 2 (5 bits), each sign-extended to its doubleword */
RT_V128 R5900Reg128 mmi_psllvw(R5900Reg128 t, R5900Reg128 s) {
    R5900Reg128 r;
    r.d[0] = (uint64_t)(int64_t)(int32_t)(t.w[0] << (s.w[0] & 31));
    r.d[1] = (uint64_t)(int64_t)(int32_t)(t.w[2] << (s.w[2] & 31));
    return r;
}
/* PMFHL.LH: halfwords LO.h0 LO.h2 HI.h0 HI.h2 LO.h4 LO.h6 HI.h4 HI.h6; PMFHL.SH: the words LO.w0 LO.w1 HI.w0 HI.w1
   LO.w2 LO.w3 HI.w2 HI.w3 saturated to signed halfwords */
RT_V128 R5900Reg128 mmi_pmfhl_lh(R5900Reg128 hi, R5900Reg128 lo) {
    R5900Reg128 r;
    r.h[0] = lo.h[0]; r.h[1] = lo.h[2]; r.h[2] = hi.h[0]; r.h[3] = hi.h[2];
    r.h[4] = lo.h[4]; r.h[5] = lo.h[6]; r.h[6] = hi.h[4]; r.h[7] = hi.h[6];
    return r;
}
static inline int16_t sat_s16(int32_t v) { return (int16_t)(v > 0x7FFF ? 0x7FFF : v < -0x8000 ? -0x8000 : v); }
RT_V128 R5900Reg128 mmi_pmfhl_sh(R5900Reg128 hi, R5900Reg128 lo) {
    R5900Reg128 r;
    r.sh[0] = sat_s16(lo.sw[0]); r.sh[1] = sat_s16(lo.sw[1]); r.sh[2] = sat_s16(hi.sw[0]); r.sh[3] = sat_s16(hi.sw[1]);
    r.sh[4] = sat_s16(lo.sw[2]); r.sh[5] = sat_s16(lo.sw[3]); r.sh[6] = sat_s16(hi.sw[2]); r.sh[7] = sat_s16(hi.sw[3]);
    return r;
}
/* PMADDH: HI/LO words += the halfword products in PMULTH's layout; rd = LO.w0 HI.w0 LO.w2 HI.w2 */
RT_V128 void mmi_pmaddh(R5900Reg128 s, R5900Reg128 t, R5900Reg128 *d, R5900Reg128 *hi, R5900Reg128 *lo) {
    uint32_t p[8];
    for (int i = 0; i < 8; i++) p[i] = (uint32_t)((int32_t)s.sh[i] * (int32_t)t.sh[i]);
    lo->w[0] += p[0]; lo->w[1] += p[1]; hi->w[0] += p[2]; hi->w[1] += p[3];
    lo->w[2] += p[4]; lo->w[3] += p[5]; hi->w[2] += p[6]; hi->w[3] += p[7];
    d->w[0] = lo->w[0]; d->w[1] = hi->w[0]; d->w[2] = lo->w[2]; d->w[3] = hi->w[2];
}
/* PMULTW: signed word products of lanes 0 and 2 (64-bit) -> rd doublewords 0 / 1; LO.d[k] / HI.d[k] = the low /
   high word of product k, sign-extended */
RT_V128 void mmi_pmultw(R5900Reg128 s, R5900Reg128 t, R5900Reg128 *d, R5900Reg128 *hi, R5900Reg128 *lo) {
    for (int k = 0; k < 2; k++) {
        int64_t p = (int64_t)s.sw[2 * k] * (int64_t)t.sw[2 * k];
        d->d[k] = (uint64_t)p;
        lo->d[k] = (uint64_t)(int64_t)(int32_t)(uint32_t)p;
        hi->d[k] = (uint64_t)(int64_t)(int32_t)(uint32_t)((uint64_t)p >> 32);
    }
}
/* PMULTH / PHMADH: halfword products p0..p7 (rs.h[i] * rt.h[i], signed). PMULTH: LO words = p0 p1 p4 p5, HI words =
   p2 p3 p6 p7, rd = p0 p2 p4 p6. PHMADH: LO words = p1+p0, p1, p5+p4, p5; HI = p3+p2, p3, p7+p6, p7; rd = LO.w0,
   HI.w0, LO.w2, HI.w2 (sums wrap). */
RT_V128 void mmi_pmulth(R5900Reg128 s, R5900Reg128 t, R5900Reg128 *d, R5900Reg128 *hi, R5900Reg128 *lo) {
    uint32_t p[8];
    for (int i = 0; i < 8; i++) p[i] = (uint32_t)((int32_t)s.sh[i] * (int32_t)t.sh[i]);
    lo->w[0] = p[0]; lo->w[1] = p[1]; hi->w[0] = p[2]; hi->w[1] = p[3];
    lo->w[2] = p[4]; lo->w[3] = p[5]; hi->w[2] = p[6]; hi->w[3] = p[7];
    d->w[0] = p[0]; d->w[1] = p[2]; d->w[2] = p[4]; d->w[3] = p[6];
}
RT_V128 void mmi_phmadh(R5900Reg128 s, R5900Reg128 t, R5900Reg128 *d, R5900Reg128 *hi, R5900Reg128 *lo) {
    uint32_t p[8];
    for (int i = 0; i < 8; i++) p[i] = (uint32_t)((int32_t)s.sh[i] * (int32_t)t.sh[i]);
    lo->w[0] = p[1] + p[0]; lo->w[1] = p[1]; hi->w[0] = p[3] + p[2]; hi->w[1] = p[3];
    lo->w[2] = p[5] + p[4]; lo->w[3] = p[5]; hi->w[2] = p[7] + p[6]; hi->w[3] = p[7];
    d->w[0] = lo->w[0]; d->w[1] = hi->w[0]; d->w[2] = lo->w[2]; d->w[3] = hi->w[2];
}

/* ------------------------------------------------------------------ MMI on C locals (lever mmil, lane XMMI)
 * The same instructions as the mmi_* helpers above, on a register's two 64-bit halves held in C locals (back-end:
 * low half r<n>, upper half h<n>; HI / LO in hi_0 hi_1 lo_0 lo_1): mq_<op>(&new_low, &new_upper, A low, A upper[,
 * B low, B upper][, sa]) with A / B in the mmi_<op> parameter order. Scalar 32-bit code on the words, no 128-bit union
 * and no context: GCC keeps everything in core registers (the union helpers went through a stack temporary with NEON
 * loads / stores and the context with ldm / stm per instruction). Bit-identical to mmi_<op> (tests/test_mmil.py
 * compares every helper on random and edge operands, every shift amount). */
#define MQ_INLINE static inline __attribute__((always_inline))
#define MQ_W0(x) ((uint32_t)(x))
#define MQ_W1(x) ((uint32_t)((uint64_t)(x) >> 32))
#define MQ_J(a, b) ((uint64_t)(uint32_t)(a) | (uint64_t)(uint32_t)(b) << 32)
MQ_INLINE void mq_set(uint64_t *nl, uint64_t *nu, uint32_t w0, uint32_t w1, uint32_t w2, uint32_t w3)
{ *nl = MQ_J(w0, w1); *nu = MQ_J(w2, w3); }
/* bitwise, doubleword / word shuffles */
MQ_INLINE void mq_pand(uint64_t *nl, uint64_t *nu, uint64_t al, uint64_t au, uint64_t bl, uint64_t bu) { *nl = al & bl; *nu = au & bu; }
MQ_INLINE void mq_por(uint64_t *nl, uint64_t *nu, uint64_t al, uint64_t au, uint64_t bl, uint64_t bu) { *nl = al | bl; *nu = au | bu; }
MQ_INLINE void mq_pxor(uint64_t *nl, uint64_t *nu, uint64_t al, uint64_t au, uint64_t bl, uint64_t bu) { *nl = al ^ bl; *nu = au ^ bu; }
MQ_INLINE void mq_pnor(uint64_t *nl, uint64_t *nu, uint64_t al, uint64_t au, uint64_t bl, uint64_t bu) { *nl = ~(al | bl); *nu = ~(au | bu); }
MQ_INLINE void mq_pcpyld(uint64_t *nl, uint64_t *nu, uint64_t sl, uint64_t su, uint64_t tl, uint64_t tu) { (void)su; (void)tu; *nl = tl; *nu = sl; }
MQ_INLINE void mq_pcpyud(uint64_t *nl, uint64_t *nu, uint64_t sl, uint64_t su, uint64_t tl, uint64_t tu) { (void)sl; (void)tl; *nl = su; *nu = tu; }
MQ_INLINE void mq_pextlw(uint64_t *nl, uint64_t *nu, uint64_t sl, uint64_t su, uint64_t tl, uint64_t tu)
{ (void)su; (void)tu; mq_set(nl, nu, MQ_W0(tl), MQ_W0(sl), MQ_W1(tl), MQ_W1(sl)); }
MQ_INLINE void mq_pextuw(uint64_t *nl, uint64_t *nu, uint64_t sl, uint64_t su, uint64_t tl, uint64_t tu)
{ (void)sl; (void)tl; mq_set(nl, nu, MQ_W0(tu), MQ_W0(su), MQ_W1(tu), MQ_W1(su)); }
MQ_INLINE void mq_ppacw(uint64_t *nl, uint64_t *nu, uint64_t sl, uint64_t su, uint64_t tl, uint64_t tu)
{ mq_set(nl, nu, MQ_W0(tl), MQ_W0(tu), MQ_W0(sl), MQ_W0(su)); }
MQ_INLINE void mq_prot3w(uint64_t *nl, uint64_t *nu, uint64_t tl, uint64_t tu) { mq_set(nl, nu, MQ_W1(tl), MQ_W0(tu), MQ_W0(tl), MQ_W1(tu)); }
MQ_INLINE void mq_pexew(uint64_t *nl, uint64_t *nu, uint64_t tl, uint64_t tu) { mq_set(nl, nu, MQ_W0(tu), MQ_W1(tl), MQ_W0(tl), MQ_W1(tu)); }
MQ_INLINE void mq_pexcw(uint64_t *nl, uint64_t *nu, uint64_t tl, uint64_t tu) { mq_set(nl, nu, MQ_W0(tl), MQ_W0(tu), MQ_W1(tl), MQ_W1(tu)); }
/* halfword / byte shuffles */
MQ_INLINE uint32_t mq_lh(uint32_t lo, uint32_t hi) { return (lo & 0xFFFFu) | hi << 16; }          /* (lo.h0, hi.h0) */
MQ_INLINE uint32_t mq_uh(uint32_t lo, uint32_t hi) { return lo >> 16 | (hi & 0xFFFF0000u); }       /* (lo.h1, hi.h1) */
MQ_INLINE void mq_pextlh(uint64_t *nl, uint64_t *nu, uint64_t sl, uint64_t su, uint64_t tl, uint64_t tu)
{
    (void)su; (void)tu;
    uint32_t t0 = MQ_W0(tl), t1 = MQ_W1(tl), s0 = MQ_W0(sl), s1 = MQ_W1(sl);
    mq_set(nl, nu, mq_lh(t0, s0), mq_uh(t0, s0), mq_lh(t1, s1), mq_uh(t1, s1));
}
MQ_INLINE void mq_pinteh(uint64_t *nl, uint64_t *nu, uint64_t sl, uint64_t su, uint64_t tl, uint64_t tu)
{
    mq_set(nl, nu, mq_lh(MQ_W0(tl), MQ_W0(sl)), mq_lh(MQ_W1(tl), MQ_W1(sl)), mq_lh(MQ_W0(tu), MQ_W0(su)),
           mq_lh(MQ_W1(tu), MQ_W1(su)));
}
MQ_INLINE void mq_ppach(uint64_t *nl, uint64_t *nu, uint64_t sl, uint64_t su, uint64_t tl, uint64_t tu)
{
    mq_set(nl, nu, mq_lh(MQ_W0(tl), MQ_W1(tl)), mq_lh(MQ_W0(tu), MQ_W1(tu)), mq_lh(MQ_W0(sl), MQ_W1(sl)),
           mq_lh(MQ_W0(su), MQ_W1(su)));
}
MQ_INLINE void mq_pcpyh(uint64_t *nl, uint64_t *nu, uint64_t tl, uint64_t tu)
{
    uint32_t a = mq_lh(MQ_W0(tl), MQ_W0(tl)), b = mq_lh(MQ_W0(tu), MQ_W0(tu));
    mq_set(nl, nu, a, a, b, b);
}
MQ_INLINE uint32_t mq_ror16(uint32_t x) { return x >> 16 | x << 16; }
MQ_INLINE void mq_prevh(uint64_t *nl, uint64_t *nu, uint64_t tl, uint64_t tu)
{ mq_set(nl, nu, mq_ror16(MQ_W1(tl)), mq_ror16(MQ_W0(tl)), mq_ror16(MQ_W1(tu)), mq_ror16(MQ_W0(tu))); }
MQ_INLINE uint32_t mq_sp8(uint32_t h) { h &= 0xFFFFu; return (h | h << 8) & 0x00FF00FFu; }      /* bytes to halfwords */
MQ_INLINE uint32_t mq_ilb(uint32_t t, uint32_t s) { return mq_sp8(t) | mq_sp8(s) << 8; }          /* (t.b0 s.b0 t.b1 s.b1) */
MQ_INLINE void mq_pextlb(uint64_t *nl, uint64_t *nu, uint64_t sl, uint64_t su, uint64_t tl, uint64_t tu)
{
    (void)su; (void)tu;
    uint32_t t0 = MQ_W0(tl), t1 = MQ_W1(tl), s0 = MQ_W0(sl), s1 = MQ_W1(sl);
    mq_set(nl, nu, mq_ilb(t0, s0), mq_ilb(t0 >> 16, s0 >> 16), mq_ilb(t1, s1), mq_ilb(t1 >> 16, s1 >> 16));
}
MQ_INLINE void mq_pextub(uint64_t *nl, uint64_t *nu, uint64_t sl, uint64_t su, uint64_t tl, uint64_t tu)
{
    (void)sl; (void)tl;
    uint32_t t0 = MQ_W0(tu), t1 = MQ_W1(tu), s0 = MQ_W0(su), s1 = MQ_W1(su);
    mq_set(nl, nu, mq_ilb(t0, s0), mq_ilb(t0 >> 16, s0 >> 16), mq_ilb(t1, s1), mq_ilb(t1 >> 16, s1 >> 16));
}
MQ_INLINE uint32_t mq_pk8(uint32_t x) { x &= 0x00FF00FFu; return (x | x >> 8) & 0xFFFFu; }       /* even bytes */
MQ_INLINE void mq_ppacb(uint64_t *nl, uint64_t *nu, uint64_t sl, uint64_t su, uint64_t tl, uint64_t tu)
{
    mq_set(nl, nu, mq_pk8(MQ_W0(tl)) | mq_pk8(MQ_W1(tl)) << 16, mq_pk8(MQ_W0(tu)) | mq_pk8(MQ_W1(tu)) << 16,
           mq_pk8(MQ_W0(sl)) | mq_pk8(MQ_W1(sl)) << 16, mq_pk8(MQ_W0(su)) | mq_pk8(MQ_W1(su)) << 16);
}
/* lane arithmetic: one function of a word (or a pair of words) applied to the four words */
#define MQ_MAP1(name, f) MQ_INLINE void name(uint64_t *nl, uint64_t *nu, uint64_t tl, uint64_t tu) \
    { mq_set(nl, nu, f(MQ_W0(tl)), f(MQ_W1(tl)), f(MQ_W0(tu)), f(MQ_W1(tu))); }
#define MQ_MAP2(name, f) MQ_INLINE void name(uint64_t *nl, uint64_t *nu, uint64_t al, uint64_t au, uint64_t bl, uint64_t bu) \
    { mq_set(nl, nu, f(MQ_W0(al), MQ_W0(bl)), f(MQ_W1(al), MQ_W1(bl)), f(MQ_W0(au), MQ_W0(bu)), f(MQ_W1(au), MQ_W1(bu))); }
#define MQ_MAPS(name, f) MQ_INLINE void name(uint64_t *nl, uint64_t *nu, uint64_t tl, uint64_t tu, int sa) \
    { mq_set(nl, nu, f(MQ_W0(tl), sa), f(MQ_W1(tl), sa), f(MQ_W0(tu), sa), f(MQ_W1(tu), sa)); }
MQ_INLINE uint32_t mq_addw(uint32_t a, uint32_t b) { return a + b; }
MQ_INLINE uint32_t mq_subw(uint32_t a, uint32_t b) { return a - b; }
MQ_INLINE uint32_t mq_addh(uint32_t a, uint32_t b) { return ((a & 0x7FFF7FFFu) + (b & 0x7FFF7FFFu)) ^ ((a ^ b) & 0x80008000u); }
MQ_INLINE uint32_t mq_subh(uint32_t a, uint32_t b) { return ((a | 0x80008000u) - (b & 0x7FFF7FFFu)) ^ ((a ^ ~b) & 0x80008000u); }
MQ_INLINE uint32_t mq_subb(uint32_t a, uint32_t b) { return ((a | 0x80808080u) - (b & 0x7F7F7F7Fu)) ^ ((a ^ ~b) & 0x80808080u); }
MQ_INLINE uint32_t mq_addsw(uint32_t a, uint32_t b)
{ uint32_t r = a + b; return ((a ^ r) & (b ^ r)) >> 31 ? 0x7FFFFFFFu + (a >> 31) : r; }
MQ_INLINE uint32_t mq_subsw(uint32_t a, uint32_t b)
{ uint32_t r = a - b; return ((a ^ b) & (a ^ r)) >> 31 ? 0x7FFFFFFFu + (a >> 31) : r; }
MQ_INLINE uint32_t mq_adduw(uint32_t a, uint32_t b) { uint32_t r = a + b; return r < a ? 0xFFFFFFFFu : r; }
MQ_INLINE uint32_t mq_minw(uint32_t a, uint32_t b) { return (int32_t)b < (int32_t)a ? b : a; }
MQ_INLINE uint32_t mq_maxw(uint32_t a, uint32_t b) { return (int32_t)b > (int32_t)a ? b : a; }
MQ_INLINE uint32_t mq_cgtw(uint32_t a, uint32_t b) { return (int32_t)a > (int32_t)b ? 0xFFFFFFFFu : 0u; }
MQ_INLINE uint32_t mq_ceqw(uint32_t a, uint32_t b) { return a == b ? 0xFFFFFFFFu : 0u; }
MQ_INLINE uint32_t mq_h2(int32_t lo, int32_t hi) { return (uint32_t)lo & 0xFFFFu | (uint32_t)hi << 16; }
MQ_INLINE uint32_t mq_minh(uint32_t a, uint32_t b)
{
    int32_t al = (int16_t)a, bl = (int16_t)b, ah = (int32_t)a >> 16, bh = (int32_t)b >> 16;
    return mq_h2(bl < al ? bl : al, bh < ah ? bh : ah);
}
MQ_INLINE uint32_t mq_maxh(uint32_t a, uint32_t b)
{
    int32_t al = (int16_t)a, bl = (int16_t)b, ah = (int32_t)a >> 16, bh = (int32_t)b >> 16;
    return mq_h2(bl > al ? bl : al, bh > ah ? bh : ah);
}
MQ_INLINE uint32_t mq_cgth(uint32_t a, uint32_t b)
{
    return ((int16_t)a > (int16_t)b ? 0xFFFFu : 0u) | ((int32_t)a >> 16 > (int32_t)b >> 16 ? 0xFFFF0000u : 0u);
}
MQ_INLINE uint32_t mq_absw(uint32_t t) { return t == 0x80000000u ? 0x7FFFFFFFu : (int32_t)t < 0 ? 0u - t : t; }
MQ_INLINE uint32_t mq_pac5(uint32_t v)
{ return ((v >> 3) & 0x1F) | (((v >> 11) & 0x1F) << 5) | (((v >> 19) & 0x1F) << 10) | ((v >> 16) & 0x8000); }
MQ_INLINE uint32_t mq_sllw(uint32_t t, int sa) { return t << sa; }
MQ_INLINE uint32_t mq_srlw(uint32_t t, int sa) { return t >> sa; }
MQ_INLINE uint32_t mq_sraw(uint32_t t, int sa) { return (uint32_t)((int32_t)t >> (sa & 31)); }
MQ_INLINE uint32_t mq_sllh(uint32_t t, int sa) { sa &= 15; return t << sa & (0xFFFFu << sa & 0xFFFFu) * 0x10001u; }
MQ_INLINE uint32_t mq_srlh(uint32_t t, int sa) { sa &= 15; return t >> sa & (0xFFFFu >> sa) * 0x10001u; }
MQ_INLINE uint32_t mq_srah(uint32_t t, int sa)
{ sa &= 15; return ((uint32_t)((int32_t)t >> sa) & 0xFFFF0000u) | ((uint32_t)((int32_t)(t << 16) >> (sa + 16)) & 0xFFFFu); }
MQ_MAP2(mq_paddw, mq_addw)
MQ_MAP2(mq_psubw, mq_subw)
MQ_MAP2(mq_paddh, mq_addh)
MQ_MAP2(mq_psubh, mq_subh)
MQ_MAP2(mq_psubb, mq_subb)
MQ_MAP2(mq_paddsw, mq_addsw)
MQ_MAP2(mq_psubsw, mq_subsw)
MQ_MAP2(mq_padduw, mq_adduw)
MQ_MAP2(mq_pminw, mq_minw)
MQ_MAP2(mq_pmaxw, mq_maxw)
MQ_MAP2(mq_pcgtw, mq_cgtw)
MQ_MAP2(mq_pceqw, mq_ceqw)
MQ_MAP2(mq_pminh, mq_minh)
MQ_MAP2(mq_pmaxh, mq_maxh)
MQ_MAP2(mq_pcgth, mq_cgth)
MQ_MAP1(mq_pabsw, mq_absw)
MQ_MAP1(mq_ppac5, mq_pac5)
MQ_MAPS(mq_psllw, mq_sllw)
MQ_MAPS(mq_psrlw, mq_srlw)
MQ_MAPS(mq_psraw, mq_sraw)
MQ_MAPS(mq_psllh, mq_sllh)
MQ_MAPS(mq_psrlh, mq_srlh)
MQ_MAPS(mq_psrah, mq_srah)
/* PSLLVW (mmi_psllvw(t, s)) */
MQ_INLINE void mq_psllvw(uint64_t *nl, uint64_t *nu, uint64_t tl, uint64_t tu, uint64_t sl, uint64_t su)
{ *nl = SX32(MQ_W0(tl) << (MQ_W0(sl) & 31)); *nu = SX32(MQ_W0(tu) << (MQ_W0(su) & 31)); }
/* PLZCW (mmi_plzcw(old, s)): the two low words; the upper half of rd stays */
MQ_INLINE uint32_t mq_lzc1(uint32_t v) { uint32_t x = (int32_t)v < 0 ? ~v : v; return (x ? (uint32_t)__builtin_clz(x) : 32u) - 1u; }
MQ_INLINE void mq_plzcw(uint64_t *nl, uint64_t *nu, uint64_t ol, uint64_t ou, uint64_t sl, uint64_t su)
{ (void)ol; (void)su; *nl = MQ_J(mq_lzc1(MQ_W0(sl)), mq_lzc1(MQ_W1(sl))); *nu = ou; }
/* QFSRV (mmi_qfsrv(s, t, sa)): the low 128 bits of {s:t} >> (sa & 127) */
MQ_INLINE uint64_t mq_shr2(uint64_t lo, uint64_t hi, unsigned o) { return o ? lo >> o | hi << (64 - o) : lo; }
MQ_INLINE void mq_qfsrv(uint64_t *nl, uint64_t *nu, uint64_t sl, uint64_t su, uint64_t tl, uint64_t tu, uint32_t shift_bits)
{
    unsigned n = shift_bits & 127, o = n & 63;
    if (n < 64) { *nl = mq_shr2(tl, tu, o); *nu = mq_shr2(tu, sl, o); }
    else { *nl = mq_shr2(tu, sl, o); *nu = mq_shr2(sl, su, o); }
}
/* HI / LO: the products of PMULTH / PMADDH / PHMADH / PMULTW and PMFHL.LH / .SH on the hi_<p> / lo_<p> locals */
MQ_INLINE uint32_t mq_mh(uint32_t a, uint32_t b, int k) { return (uint32_t)((int32_t)(int16_t)(a >> 16 * k) * (int32_t)(int16_t)(b >> 16 * k)); }
#define MQ_P8(s_l, s_u, t_l, t_u)                                                                                      \
    uint32_t p0 = mq_mh(MQ_W0(s_l), MQ_W0(t_l), 0), p1 = mq_mh(MQ_W0(s_l), MQ_W0(t_l), 1),                             \
             p2 = mq_mh(MQ_W1(s_l), MQ_W1(t_l), 0), p3 = mq_mh(MQ_W1(s_l), MQ_W1(t_l), 1),                             \
             p4 = mq_mh(MQ_W0(s_u), MQ_W0(t_u), 0), p5 = mq_mh(MQ_W0(s_u), MQ_W0(t_u), 1),                             \
             p6 = mq_mh(MQ_W1(s_u), MQ_W1(t_u), 0), p7 = mq_mh(MQ_W1(s_u), MQ_W1(t_u), 1)
MQ_INLINE void mq_pmulth(uint64_t *nl, uint64_t *nu, uint64_t sl, uint64_t su, uint64_t tl, uint64_t tu,
                         uint64_t *hi0, uint64_t *hi1, uint64_t *lo0, uint64_t *lo1)
{
    MQ_P8(sl, su, tl, tu);
    *lo0 = MQ_J(p0, p1); *hi0 = MQ_J(p2, p3); *lo1 = MQ_J(p4, p5); *hi1 = MQ_J(p6, p7);
    mq_set(nl, nu, p0, p2, p4, p6);
}
MQ_INLINE void mq_pmaddh(uint64_t *nl, uint64_t *nu, uint64_t sl, uint64_t su, uint64_t tl, uint64_t tu,
                         uint64_t *hi0, uint64_t *hi1, uint64_t *lo0, uint64_t *lo1)
{
    MQ_P8(sl, su, tl, tu);
    uint32_t l0 = MQ_W0(*lo0) + p0, l1 = MQ_W1(*lo0) + p1, h0 = MQ_W0(*hi0) + p2, h1 = MQ_W1(*hi0) + p3;
    uint32_t l2 = MQ_W0(*lo1) + p4, l3 = MQ_W1(*lo1) + p5, h2 = MQ_W0(*hi1) + p6, h3 = MQ_W1(*hi1) + p7;
    *lo0 = MQ_J(l0, l1); *hi0 = MQ_J(h0, h1); *lo1 = MQ_J(l2, l3); *hi1 = MQ_J(h2, h3);
    mq_set(nl, nu, l0, h0, l2, h2);
}
MQ_INLINE void mq_phmadh(uint64_t *nl, uint64_t *nu, uint64_t sl, uint64_t su, uint64_t tl, uint64_t tu,
                         uint64_t *hi0, uint64_t *hi1, uint64_t *lo0, uint64_t *lo1)
{
    MQ_P8(sl, su, tl, tu);
    *lo0 = MQ_J(p1 + p0, p1); *hi0 = MQ_J(p3 + p2, p3); *lo1 = MQ_J(p5 + p4, p5); *hi1 = MQ_J(p7 + p6, p7);
    mq_set(nl, nu, p1 + p0, p3 + p2, p5 + p4, p7 + p6);
}
MQ_INLINE void mq_pmultw(uint64_t *nl, uint64_t *nu, uint64_t sl, uint64_t su, uint64_t tl, uint64_t tu,
                         uint64_t *hi0, uint64_t *hi1, uint64_t *lo0, uint64_t *lo1)
{
    int64_t a = (int64_t)(int32_t)MQ_W0(sl) * (int32_t)MQ_W0(tl), b = (int64_t)(int32_t)MQ_W0(su) * (int32_t)MQ_W0(tu);
    *nl = (uint64_t)a; *nu = (uint64_t)b;
    *lo0 = SX32((uint64_t)a); *hi0 = SX32((uint64_t)a >> 32); *lo1 = SX32((uint64_t)b); *hi1 = SX32((uint64_t)b >> 32);
}
MQ_INLINE void mq_pmfhl_lh(uint64_t *nl, uint64_t *nu, uint64_t hi0, uint64_t hi1, uint64_t lo0, uint64_t lo1)
{
    mq_set(nl, nu, mq_lh(MQ_W0(lo0), MQ_W1(lo0)), mq_lh(MQ_W0(hi0), MQ_W1(hi0)), mq_lh(MQ_W0(lo1), MQ_W1(lo1)),
           mq_lh(MQ_W0(hi1), MQ_W1(hi1)));
}
MQ_INLINE uint32_t mq_s16(uint32_t v) { int32_t x = (int32_t)v; return (uint16_t)(x > 0x7FFF ? 0x7FFF : x < -0x8000 ? -0x8000 : x); }
MQ_INLINE void mq_pmfhl_sh(uint64_t *nl, uint64_t *nu, uint64_t hi0, uint64_t hi1, uint64_t lo0, uint64_t lo1)
{
    mq_set(nl, nu, mq_s16(MQ_W0(lo0)) | mq_s16(MQ_W1(lo0)) << 16, mq_s16(MQ_W0(hi0)) | mq_s16(MQ_W1(hi0)) << 16,
           mq_s16(MQ_W0(lo1)) | mq_s16(MQ_W1(lo1)) << 16, mq_s16(MQ_W0(hi1)) | mq_s16(MQ_W1(hi1)) << 16);
}

/* ------------------------------------------------------------------ VU0 macro mode (COP2)
 * Semantics: PCSX2 v2.6.3's EE-interpreter model of the VU0 macro instructions (VUops.cpp: vuDouble operands,
 * VUflags.cpp VU_MAC_UPDATE results, clamp mode "normal" = vu0Overflow), which is bit-identical to PCSX2's recompiler
 * (microVU0 macro mode) for every operand whose exponent is not 255; where the two PCSX2 paths differ on ordinary
 * values (CFC2/CTC2 of VI01-VI15 = 16 bits, FBRST, VRNEXT to VF00) the model follows the recompiler:
 *   operands: exponent 0 -> +-0, exponent 255 -> +-0x7F7FFFFF (vu0_clamp = the FPU's f_in mapping);
 *   arithmetic: IEEE single precision with the host FPU in round-toward-zero + flush-to-zero (as the FPU model);
 *   MADD/MSUB: the product is rounded, then ACC +- product is rounded (no fused multiply-add);
 *   results: exponent 255 -> +-0x7F7FFFFF, exponent 0 -> +-0 (vu0_clamp; dead under round-toward-zero + flush-to-zero);
 *   lanes outside the dest field are untouched; all lanes are computed before any is written (fd == fs/ft is fine);
 *   VF00 reads as (0, 0, 0, 1.0), writes to VF00 are dropped; VI00 reads 0.
 * Not modelled: MAC/status/clip flags (CFC2 returns what CTC2 stored), FDIV/EFU timing,
 * micro mode (VCALLMS: rt_vu0_callms hook). Generated code passes constant arguments: the always_inline helpers fold
 * to straight-line code. */
#define VU0_ACC 32                /* fmac destination: ACC */
#define VU0_IREG 32               /* fmac second operand: the I register */
#define VU0_QREG 33               /* fmac second operand: the Q register */
#define VU0_ADD 0
#define VU0_SUB 1
#define VU0_MUL 2
#define VU0_MADD 3
#define VU0_MSUB 4
#define VU0_INLINE static inline __attribute__((always_inline))

/* VU0 data memory (4 KB) for translated VU0 micro programs (LQ / SQ / ILW / ISW ...): set by the embedding (the HLE
   core: its VU memory at 0x11004000; test harnesses: their own buffer) */
extern uint8_t *rt_vu0_mem;
extern volatile uint32_t hle_vu0_micro_touch;     /* (hle_mmio.c) VU0 micro memory reached by EE / DMA */
/* VU1 for translated VU1 micro programs (micro_gen --vu 1): its 16 KB data memory, the VIF1 TOP / ITOP the program
   reads with XTOP / XITOP, and XGKICK (the GIF packet at a quadword of the data memory; c = the VU1 context) */
extern uint8_t *rt_vu1_mem;
extern uint32_t rt_vu1_top, rt_vu1_itop, rt_vu0_itop;
extern void rt_vu1_xgkick(R5900Ctx *c, uint32_t qw);
/* lane i (0 = x .. 3 = w) of VF[n] (VF00 constant), or the I/Q register */
/* (lane XV bound, measurement builds only) GTB_VU2: every VU0 register load / store of the helpers below done twice -
   a second, dead volatile access of the same word (vu0_lane reads, ACC reads of MADD / MSUB, fmac / move / fill stores);
   its device cost bounds keeping the VU0 registers in locals. Off unless Y_GEN_EE defines it. */
#ifdef GTB_VU2
#define GTB_VLD(p) ((void)*(const volatile uint32_t *)(p))
#define GTB_VST(p, v) (*(volatile uint32_t *)(p) = (v))
#else
#define GTB_VLD(p) ((void)0)
#define GTB_VST(p, v) ((void)0)
#endif
VU0_INLINE uint32_t vu0_lane(const R5900Ctx *c, int n, int i)
{
    if (n == 0) return i == 3 ? 0x3F800000u : 0u;
    if (n == VU0_IREG) { GTB_VLD(&c->vu0.vi[21]); return c->vu0.vi[21]; }
    if (n == VU0_QREG) { GTB_VLD(&c->vu0.vi[22]); return c->vu0.vi[22]; }
    GTB_VLD(&c->vu0.vf[n].w[i]);
    return c->vu0.vf[n].w[i];
}
VU0_INLINE R5900Reg128 vu0_vf(const R5900Ctx *c, int n)
{
    if (n == 0) { R5900Reg128 r; r.d[0] = 0; r.d[1] = 0x3F80000000000000ull; return r; }
    return c->vu0.vf[n];
}
/* operand / result clamp: exponent 255 -> +-0x7F7FFFFF, exponent 0 -> +-0 (= f_in = f_out), branchless on Allegrex
   (ext, min, sra, movz, ins, or): no branches for GCC to tail-duplicate */
VU0_INLINE uint32_t vu0_clamp(uint32_t x)
{
    int32_t m = (int32_t)(x & 0x7FFFFFFFu);
    m = m < (int32_t)F_FMAX ? m : (int32_t)F_FMAX;
    m = (m >> 23) == 0 ? 0 : m;
    return (x & 0x80000000u) | (uint32_t)m;
}
/* RT_FZ255 (see f_cl255): VU0_OPCL = the operand clamp of the arithmetic helpers below (exponent 255 only; a denormal
   is flushed by the FPU mode), VU0_RESCL = their result clamp (dead: from such operands round-toward-zero + flush-to-zero
   give no infinity, NaN or denormal), VU0_ZERO = "the clamped operand is +-0" tested on the raw word (exponent 0) */
#ifdef RT_FZ255
#ifdef GTB_VC0       /* (lane XV skip bound, measurement builds only: no VU0 operand clamp - wrong only for exponent-255 operands) */
#define VU0_OPCL(x) (x)
#else
#define VU0_OPCL(x) f_cl255v(x)
#endif
#define VU0_RESCL(x) (x)
#define VU0_ZERO(x) (((x) & 0x7F800000u) == 0)
#else                                             /* (the original helpers) */
#define VU0_OPCL(x) vu0_clamp(x)
#define VU0_RESCL(x) vu0_clamp(x)
#endif
/* lever vsh (lane XV; translation variant v5s4ksh): the clamped FMAC operand shadows vs<n>_<i>. With Y_GEN_EE=-DXV_VSH
   a shadow holds VU0_OPCL(lane) and its uses skip the clamp (cl bits VSH_CL's first argument); without it the shadow
   holds the raw lane and every use clamps it as v5s4ks does (same code shape: no branch differs, so one translation
   serves both sides of an A/B) */
#ifdef XV_VSH
#define VSH_SRC(x) VU0_OPCL(x)
#define VSH_CL(on, off) (on)
#else
#define VSH_SRC(x) (x)
#define VSH_CL(on, off) (off)
#endif
/* one FMAC lane: s op t (MADD/MSUB: ACC lane a +- s * t). cl: operands known clean (finite, not denormal: no input
   clamp; bit 0 s, bit 1 t, bit 2 a - back-end v3+); fast: no output clamp (v3+) */
VU0_INLINE uint32_t vu0_fmac1(int op, uint32_t a, uint32_t s, uint32_t t, unsigned cl, int fast)
{
    float x = u2f((cl & 1) ? s : VU0_OPCL(s)), y = u2f((cl & 2) ? t : VU0_OPCL(t)), r;
    if (op == VU0_ADD) r = x + y;
    else if (op == VU0_SUB) r = x - y;
    else if (op == VU0_MUL) r = x * y;
    else {
        float p = x * y, z = u2f((cl & 4) ? a : VU0_OPCL(a));
        r = op == VU0_MADD ? z + p : z - p;
    }
    return fast ? f2u(r) : VU0_RESCL(f2u(r));
}
/* FMAC instruction: d = VF index or VU0_ACC; dest = field mask (8 x, 4 y, 2 z, 1 w); s = VF[fs]; t = VF[ft],
   VU0_IREG or VU0_QREG; bc = broadcast field of t (0..3) or -1 (lane-wise) */
VU0_INLINE void vu0_fmac(R5900Ctx *c, int op, int d, unsigned dest, int s, int t, int bc, unsigned cl, int fast)
{
    uint32_t r0 = 0, r1 = 0, r2 = 0, r3 = 0;
    const uint32_t *a = c->vu0.acc.w;
#ifdef GTB_VU2
    if (op == VU0_MADD || op == VU0_MSUB) {
        if (dest & 8) GTB_VLD(&a[0]);
        if (dest & 4) GTB_VLD(&a[1]);
        if (dest & 2) GTB_VLD(&a[2]);
        if (dest & 1) GTB_VLD(&a[3]);
    }
#endif
    if (dest & 8) r0 = vu0_fmac1(op, a[0], vu0_lane(c, s, 0), vu0_lane(c, t, bc < 0 ? 0 : bc), cl, fast);
    if (dest & 4) r1 = vu0_fmac1(op, a[1], vu0_lane(c, s, 1), vu0_lane(c, t, bc < 0 ? 1 : bc), cl, fast);
    if (dest & 2) r2 = vu0_fmac1(op, a[2], vu0_lane(c, s, 2), vu0_lane(c, t, bc < 0 ? 2 : bc), cl, fast);
    if (dest & 1) r3 = vu0_fmac1(op, a[3], vu0_lane(c, s, 3), vu0_lane(c, t, bc < 0 ? 3 : bc), cl, fast);
    if (d == 0) return;
    uint32_t *w = d == VU0_ACC ? c->vu0.acc.w : c->vu0.vf[d].w;
    if (dest & 8) { w[0] = r0; GTB_VST(&w[0], r0); }
    if (dest & 4) { w[1] = r1; GTB_VST(&w[1], r1); }
    if (dest & 2) { w[2] = r2; GTB_VST(&w[2], r2); }
    if (dest & 1) { w[3] = r3; GTB_VST(&w[3], r3); }
}
/* Q-register instructions: operands clamped; DIV by +-0 -> +-FLT_MAX (sign s ^ t); SQRT of |t|; RSQRT = s / the
   rounded square root (two roundings). RSQRT by +-0 -> FLT_MAX with the sign of s (s = 0 included): PCSX2's
   recompiler; its interpreter gives +-FLT_MAX (sign s ^ t), or a signed zero when s is 0 too - where the two differ
   on ordinary values the model follows the recompiler (tests/poc_vu0 rsqrt_q, ref "rec") */
VU0_INLINE uint32_t vu0_div(uint32_t s, uint32_t t)
{
#ifdef RT_FZ255
    if (VU0_ZERO(t)) return ((s ^ t) & 0x80000000u) | F_FMAX;    /* (the clamp keeps the signs) */
    s = VU0_OPCL(s); t = VU0_OPCL(t);
#else
    s = vu0_clamp(s); t = vu0_clamp(t);
    if ((t & 0x7FFFFFFFu) == 0) return ((s ^ t) & 0x80000000u) | F_FMAX;
#endif
    return f2u(u2f(s) / u2f(t));
}
VU0_INLINE uint32_t vu0_sqrt(uint32_t t) { return f2u(__builtin_sqrtf(u2f(VU0_OPCL(t) & 0x7FFFFFFFu))); }
VU0_INLINE uint32_t vu0_rsqrt(uint32_t s, uint32_t t)
{
#ifdef RT_FZ255
    if (VU0_ZERO(t)) return (s & 0x80000000u) | F_FMAX;
    s = VU0_OPCL(s); t = VU0_OPCL(t);
#else
    s = vu0_clamp(s); t = vu0_clamp(t);
    if ((t & 0x7FFFFFFFu) == 0) return (s & 0x80000000u) | F_FMAX;
#endif
    return f2u(u2f(s) / __builtin_sqrtf(u2f(t & 0x7FFFFFFFu)));
}
/* ITOFn: the signed word as a float (rounded toward zero by the FPU mode) times 2^-n; FTOIn: the clamped float times
   2^n truncated, saturated to 0x7FFFFFFF / 0x80000000 */
VU0_INLINE uint32_t vu0_itof(uint32_t x, int n)
{
    float f = (float)(int32_t)x;
    return f2u(n ? f * (1.0f / (float)(1 << n)) : f);
}
VU0_INLINE uint32_t vu0_ftoi(uint32_t x, int n)
{
    float f = u2f(VU0_OPCL(x));
    if (n) f = f * (float)(1 << n);
#if defined(XV_FTOI) && defined(__arm__) && defined(__VFP_FP__)
    /* (lane XV, Y_GEN_EE=-DXV_FTOI) VCVT.S32.F32 rounds toward zero and saturates: >= 2^31 -> 0x7FFFFFFF, <= -2^31 ->
       0x80000000 (ARM ARM FPToFixed; NaN cannot occur: the operand is clamped) - the C form's two float compares
       (vcmpe + vmrs each) in one instruction. Same result for every input. */
    { float r; __asm__("vcvt.s32.f32 %0, %1" : "=t"(r) : "t"(f)); return f2u(r); }
#endif
    if (f >= 2147483648.0f) return 0x7FFFFFFFu;
    if (f <= -2147483648.0f) return 0x80000000u;
    return (uint32_t)(int32_t)f;
}
/* MAX / MINI on raw bits (no clamp): two negatives compare reversed as signed words */
VU0_INLINE uint32_t vu0_max(uint32_t a, uint32_t b)
{
    int32_t x = (int32_t)a, y = (int32_t)b;
    return (uint32_t)((x < 0 && y < 0) ? (x < y ? x : y) : (x > y ? x : y));
}
VU0_INLINE uint32_t vu0_mini(uint32_t a, uint32_t b)
{
    int32_t x = (int32_t)a, y = (int32_t)b;
    return (uint32_t)((x < 0 && y < 0) ? (x > y ? x : y) : (x < y ? x : y));
}
/* CLIPw: the 6 judgement bits of x, y, z against |w| (as the micro translator's clipj), shifted into the clip flag
   (VI18, 24 bits) */
VU0_INLINE uint32_t vu0_clipj(uint32_t x, uint32_t y, uint32_t z, uint32_t w)
{
    uint32_t a = (w & 0x7F800000u) ? (w & 0x7FFFFFFFu) : 0x007FFFFFu, r = 0;
    if ((x & 0x7FFFFFFFu) > a) r |= (x >> 31) ? 2u : 1u;
    if ((y & 0x7FFFFFFFu) > a) r |= (y >> 31) ? 8u : 4u;
    if ((z & 0x7FFFFFFFu) > a) r |= (z >> 31) ? 32u : 16u;
    return r;
}
VU0_INLINE void vu0_clip(R5900Ctx *c, uint32_t j) { c->vu0.vi[18] = ((c->vu0.vi[18] << 6) | j) & 0xFFFFFFu; }
/* VMOVE (rot = 0) / VMR32 (rot = 1): VF[t].i = VF[s].(i + rot) & 3, raw bits; VABS (abs = 1): sign cleared */
VU0_INLINE void vu0_move(R5900Ctx *c, unsigned dest, int t, int s, int rot, int abs)
{
    uint32_t m = abs ? 0x7FFFFFFFu : 0xFFFFFFFFu;
    uint32_t r0 = vu0_lane(c, s, rot) & m, r1 = vu0_lane(c, s, (1 + rot) & 3) & m;
    uint32_t r2 = vu0_lane(c, s, (2 + rot) & 3) & m, r3 = vu0_lane(c, s, (3 + rot) & 3) & m;
    if (t == 0) return;
    if (dest & 8) { c->vu0.vf[t].w[0] = r0; GTB_VST(&c->vu0.vf[t].w[0], r0); }
    if (dest & 4) { c->vu0.vf[t].w[1] = r1; GTB_VST(&c->vu0.vf[t].w[1], r1); }
    if (dest & 2) { c->vu0.vf[t].w[2] = r2; GTB_VST(&c->vu0.vf[t].w[2], r2); }
    if (dest & 1) { c->vu0.vf[t].w[3] = r3; GTB_VST(&c->vu0.vf[t].w[3], r3); }
}
/* VRGET/VRNEXT destination: the dest lanes of VF[t] = v */
VU0_INLINE void vu0_fill(R5900Ctx *c, unsigned dest, int t, uint32_t v)
{
    if (t == 0) return;
    if (dest & 8) { c->vu0.vf[t].w[0] = v; GTB_VST(&c->vu0.vf[t].w[0], v); }
    if (dest & 4) { c->vu0.vf[t].w[1] = v; GTB_VST(&c->vu0.vf[t].w[1], v); }
    if (dest & 2) { c->vu0.vf[t].w[2] = v; GTB_VST(&c->vu0.vf[t].w[2], v); }
    if (dest & 1) { c->vu0.vf[t].w[3] = v; GTB_VST(&c->vu0.vf[t].w[3], v); }
}
/* R register (CCR[2,20]): 23-bit LFSR, held as 1.0 + mantissa; PCSX2 VUops.cpp AdvanceLFSR / microVU mVU_RNEXT */
VU0_INLINE void vu0_rinit(R5900Ctx *c, uint32_t v) { c->vu0.vi[20] = 0x3F800000u | (v & 0x7FFFFFu); }
VU0_INLINE void vu0_rxor(R5900Ctx *c, uint32_t v) { c->vu0.vi[20] = 0x3F800000u | ((c->vu0.vi[20] ^ v) & 0x7FFFFFu); }
VU0_INLINE uint32_t vu0_rnext(R5900Ctx *c)
{
    uint32_t r = c->vu0.vi[20];
    r = (((r << 1) ^ ((r >> 4) & 1) ^ ((r >> 22) & 1)) & 0x7FFFFFu) | 0x3F800000u;
    c->vu0.vi[20] = r;
    return r;
}
/* CFC2 (PCSX2 microVU_Macro.inl recCFC2): VI01-VI15 zero-extended 16 bits, R its 23 bits, the
   other control registers sign-extended 32 bits */
VU0_INLINE uint64_t vu0_cfc2(const R5900Ctx *c, int n)
{
    if (n == 0) return 0;
    if (n < 16) return c->vu0.vi[n] & 0xFFFFu;
    if (n == 20) return c->vu0.vi[20] & 0x7FFFFFu;
    return SX32(c->vu0.vi[n]);
}
/* CTC2 (recCTC2): VI00, MAC, TPC, VPU-STAT read-only; VI01-VI15 take 16 bits; status only its sticky bits 6-11;
   R = 1.0 + 23 bits; FBRST keeps bits 0x0C0C, RS0 (bit 1) / RS1 (bit 9) stop VU0 / VU1 (VPU-STAT bits 0-7 / 8-15).
   CMSAR1 (starts a VU1 micro program) is not handled here (the back-end rejects it). */
VU0_INLINE void vu0_ctc2(R5900Ctx *c, int n, uint32_t v)
{
    if (n == 0 || n == 17 || n == 26 || n == 29) return;
    if (n < 16) c->vu0.vi[n] = v & 0xFFFFu;
    else if (n == 16) c->vu0.vi[16] = (v & 0xFC0u) | (c->vu0.vi[16] & 0x3Fu);
    else if (n == 20) c->vu0.vi[20] = 0x3F800000u | (v & 0x7FFFFFu);
    else if (n == 28) {
        if (v & 2) c->vu0.vi[29] &= ~0xFFu;
        if (v & 0x200) c->vu0.vi[29] &= ~0xFF00u;
        c->vu0.vi[28] = v & 0x0C0Cu;
    } else c->vu0.vi[n] = v;
}
#endif
