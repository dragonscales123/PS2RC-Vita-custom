/* hle_fz255.c - self-test of the RT_FZ255 operand clamps (runtime/r5900_rt.h, lane C2) in the FPU mode of the
 * thread that calls it: every helper of the variant against the original (all clamps) on an edge-value grid (every
 * sign x exponents 0, 1, 2, 3, 24 ... 253, 254, 255 x mantissas 0, 1, 2, 0x3FFFFF ... 0x7FFFFF: denormals, +-0,
 * +-FLT_MIN, +-FMAX, infinities, NaNs) - all pairs for the two-operand forms, a 64-value sub-grid for the three-operand
 * forms - plus random operands; `exhaustive` adds every one of the 2^32 words for the one-operand forms (host only:
 * minutes). Bit-exact results expected: 0 differences.
 *
 * Vita: args.txt --fz255test 1 runs it on the game thread right after its FPSCR is set (round toward zero + FZ),
 * before the game boots; the result is one log line "FZ255TEST: ...". Host: tests/fz255/run.sh (MXCSR RZ + FTZ + DAZ
 * as hle_host.c sets it).
 *
 * Why the variant is exact (the argument per operation class; the grid tests each one):
 *   input clamp f_in: exponent 0 -> +-0 (sign kept), exponent 255 -> +-FMAX, other words unchanged. f_cl255 keeps
 *   only the exponent-255 part, so the two differ exactly on the nonzero denormals, which f_cl255 passes through.
 *   - add / sub / mul / madd / msub (FPU fast forms, VU0 FMAC lanes): the FPU mode flushes denormal inputs of every
 *     arithmetic instruction to the zero of their sign (VFP FZ: FPUnpack; x86 DAZ), i.e. exactly f_in's exponent-0
 *     rule, before computing - same operands, same arithmetic, same result word. The VU0 result clamp of the !fast
 *     lanes is the identity: from operands without exponent 255, round-toward-zero turns every overflow into +-FMAX
 *     (no infinity), no NaN can arise (no infinity, 0 * finite = 0), and flush-to-zero gives a signed zero for every
 *     tiny result (RZ never rounds a tiny value up to FLT_MIN, so before/after-rounding tininess agree); the clamp of
 *     a +-0 or a normal word is the identity.
 *   - compares c.eq / c.lt / c.le: the compare flushes its inputs the same way (VFP VCMP: FPUnpack; x86 (U)COMISS
 *     under DAZ), so +-denormal compares as +-0 = as f_in's output.
 *   - div (FPU fast form): the divide-by-zero test reads the raw exponent (0 for a denormal and for +-0 alike) and the
 *     sign a ^ b (f_in keeps both signs); otherwise the quotient as for mul. VU0 DIV / RSQRT: the zero test moves
 *     from the clamped word (|t| == 0) to the raw exponent (== 0): the same set of words.
 *   - sqrt (FPU fpu_sqrt_c on a clamp1 word, VU0 SQRT): |denormal| is flushed by VSQRT / SQRTSS to +0, as f_in's +-0
 *     masked to +0. RSQRT: s as an operand of the division; t's zero test as DIV.
 *   - VU0 FTOI: f * 2^n flushes a denormal to +-0 (as the clamp), and for n = 0 the compares with +-2^31 are false for
 *     both and the conversion of a denormal or +-0 is 0.
 *   - the lever-clamp1 LWC1/MTC1 definitions (f_in5 at the load): their value is used only by the operations above
 *     (backend_c._clamp1_defs: no store, move, MFC1, conversion, MAX/MIN or context write-back of it), so a denormal
 *     kept in the register is never seen raw.
 */
#define RT_FZ255 1
#define XV_CL3 1                          /* (lane XV) the 3-instruction operand test too */
#define XV_FTOI 1                         /* (lane XV) the VCVT form of vu0_ftoi is checked against ref_ftoi too */
#pragma GCC optimize("signaling-nans")   /* as the RT_FZ255 build's Y_GEN_EE: no folding of x * 1.0f to x */
#include <stdint.h>
#include <string.h>
#include "r5900_rt.h"

typedef void (*fz_log_fn)(const char *fmt, ...);

/* ---- the original helpers (every clamp), as in r5900_rt.h without RT_FZ255 */
static inline uint32_t ref_in(uint32_t x) { return (f_in5)(x); }       /* (f_in5): the function, not the macro */
static inline float ref_F(uint32_t x) { return u2f(ref_in(x)); }
static inline uint32_t ref_fmac1(int op, uint32_t a, uint32_t s, uint32_t t, unsigned cl, int fast)
{
    float x = u2f((cl & 1) ? s : vu0_clamp(s)), y = u2f((cl & 2) ? t : vu0_clamp(t)), r;
    if (op == VU0_ADD) r = x + y;
    else if (op == VU0_SUB) r = x - y;
    else if (op == VU0_MUL) r = x * y;
    else {
        float p = x * y, z = u2f((cl & 4) ? a : vu0_clamp(a));
        r = op == VU0_MADD ? z + p : z - p;
    }
    return fast ? f2u(r) : vu0_clamp(f2u(r));
}
static inline uint32_t ref_div(uint32_t s, uint32_t t)
{
    s = vu0_clamp(s); t = vu0_clamp(t);
    if ((t & 0x7FFFFFFFu) == 0) return ((s ^ t) & 0x80000000u) | F_FMAX;
    return f2u(u2f(s) / u2f(t));
}
static inline uint32_t ref_sqrt(uint32_t t) { return f2u(__builtin_sqrtf(u2f(vu0_clamp(t) & 0x7FFFFFFFu))); }
static inline uint32_t ref_rsqrt(uint32_t s, uint32_t t)
{
    s = vu0_clamp(s); t = vu0_clamp(t);
    if ((t & 0x7FFFFFFFu) == 0) return (s & 0x80000000u) | F_FMAX;
    return f2u(u2f(s) / __builtin_sqrtf(u2f(t & 0x7FFFFFFFu)));
}
static inline uint32_t ref_ftoi(uint32_t x, int n)
{
    float f = u2f(vu0_clamp(x));
    if (n) f = f * (float)(1 << n);
    if (f >= 2147483648.0f) return 0x7FFFFFFFu;
    if (f <= -2147483648.0f) return 0x80000000u;
    return (uint32_t)(int32_t)f;
}
static inline uint32_t ref_sqrt5(uint32_t t)
{
    if ((t & 0x7F800000u) == 0) return t & 0x80000000u;
    return f2u(__builtin_sqrtf(u2f(ref_in(t) & 0x7FFFFFFFu)));
}
static inline uint32_t ref_rsqrt5(uint32_t s, uint32_t t)
{
    if ((t & 0x7F800000u) == 0) return (t & 0x80000000u) | F_FMAX;
    float r = __builtin_sqrtf(u2f(ref_in(t) & 0x7FFFFFFFu));
    return f_out(f2u(ref_F(s) / u2f(ref_in(f2u(r)))));
}
static inline uint32_t ref_madda5(uint32_t acc, uint32_t a, uint32_t b) { return f_out(f2u(u2f(acc) + ref_F(a) * ref_F(b))); }

/* the generated code's forms (backend_c._fpu_fast) */
#define DIVF(Fa, Fb, a, b) (((b) & 0x7F800000u) == 0 ? ((((a) ^ (b)) & 0x80000000u) | F_FMAX) : f2u(Fa / Fb))

static int clean(uint32_t x) { uint32_t e = x & 0x7F800000u; return e != 0x7F800000u && (e != 0 || (x & 0x7FFFFFFFu) == 0); }

typedef struct { uint64_t n, bad; int shown; fz_log_fn log; } FzSt;
static void chk(FzSt *st, const char *what, uint32_t a, uint32_t b, uint32_t c, uint32_t got, uint32_t want)
{
    st->n++;
    if (got == want) return;
    st->bad++;
    if (st->shown++ < 12 && st->log)
        st->log("FZ255TEST: DIFF %s a=%08x b=%08x c=%08x: %08x, original %08x\n", what, a, b, c, got, want);
}

/* every check of one operand pair (a, b) - and acc for the three-operand forms when `three` */
static void pair(FzSt *st, uint32_t a, uint32_t b)
{
    chk(st, "add", a, b, 0, f2u(F5(a) + F5(b)), f2u(ref_F(a) + ref_F(b)));
    chk(st, "sub", a, b, 0, f2u(F5(a) - F5(b)), f2u(ref_F(a) - ref_F(b)));
    chk(st, "mul", a, b, 0, f2u(F5(a) * F5(b)), f2u(ref_F(a) * ref_F(b)));
    chk(st, "div", a, b, 0, DIVF(F5(a), F5(b), a, b), DIVF(ref_F(a), ref_F(b), a, b));
    {   /* clamp1: both clamped at their load, then used as clean words (u2f, raw tests) */
        uint32_t na = f_in5(a), nb = f_in5(b), ra = ref_in(a), rb = ref_in(b);
        chk(st, "mul.c1", a, b, 0, f2u(u2f(na) * u2f(nb)), f2u(u2f(ra) * u2f(rb)));
        chk(st, "add.c1", a, b, 0, f2u(u2f(na) + u2f(nb)), f2u(u2f(ra) + u2f(rb)));
        chk(st, "div.c1", a, b, 0, DIVF(u2f(na), u2f(nb), na, nb), DIVF(u2f(ra), u2f(rb), ra, rb));
        chk(st, "lt.c1", a, b, 0, u2f(na) < u2f(nb), u2f(ra) < u2f(rb));
        chk(st, "eq.c1", a, b, 0, u2f(na) == u2f(nb), u2f(ra) == u2f(rb));
    }
    chk(st, "c.eq", a, b, 0, F5(a) == F5(b), ref_F(a) == ref_F(b));
    chk(st, "c.lt", a, b, 0, F5(a) < F5(b), ref_F(a) < ref_F(b));
    chk(st, "c.le", a, b, 0, F5(a) <= F5(b), ref_F(a) <= ref_F(b));
    chk(st, "rsqrt5", a, b, 0, fpu_rsqrt5(a, b), ref_rsqrt5(a, b));
    chk(st, "vdiv", a, b, 0, vu0_div(a, b), ref_div(a, b));
    chk(st, "vrsqrt", a, b, 0, vu0_rsqrt(a, b), ref_rsqrt(a, b));
    for (unsigned cl = 0; cl < 4; cl++) {
        if (((cl & 1) && !clean(a)) || ((cl & 2) && !clean(b))) continue;   /* cl promises clean operands */
        for (int fast = 0; fast < 2; fast++) {
            chk(st, "vadd", a, b, cl, vu0_fmac1(VU0_ADD, 0, a, b, cl, fast), ref_fmac1(VU0_ADD, 0, a, b, cl, fast));
            chk(st, "vsub", a, b, cl, vu0_fmac1(VU0_SUB, 0, a, b, cl, fast), ref_fmac1(VU0_SUB, 0, a, b, cl, fast));
            chk(st, "vmul", a, b, cl, vu0_fmac1(VU0_MUL, 0, a, b, cl, fast), ref_fmac1(VU0_MUL, 0, a, b, cl, fast));
        }
    }
}
static void one(FzSt *st, uint32_t x)
{
    chk(st, "sqrt.c1", x, 0, 0, fpu_sqrt_c(f_in5(x)), fpu_sqrt_c(ref_in(x)));
    chk(st, "sqrt5", x, 0, 0, fpu_sqrt5(x), ref_sqrt5(x));
    chk(st, "vsqrt", x, 0, 0, vu0_sqrt(x), ref_sqrt(x));
    chk(st, "ftoi0", x, 0, 0, vu0_ftoi(x, 0), ref_ftoi(x, 0));
    chk(st, "ftoi4", x, 0, 0, vu0_ftoi(x, 4), ref_ftoi(x, 4));
    chk(st, "ftoi12", x, 0, 0, vu0_ftoi(x, 12), ref_ftoi(x, 12));
    chk(st, "ftoi15", x, 0, 0, vu0_ftoi(x, 15), ref_ftoi(x, 15));
    chk(st, "id.mul1", x, 0, 0, f2u(F5(x) * 1.0f), f2u(ref_F(x) * 1.0f));
    chk(st, "id.add0", x, 0, 0, f2u(F5(x) + 0.0f), f2u(ref_F(x) + 0.0f));
    chk(st, "id.addm0", x, 0, 0, f2u(F5(x) + -0.0f), f2u(ref_F(x) + -0.0f));
    chk(st, "id.sub0", x, 0, 0, f2u(F5(x) - 0.0f), f2u(ref_F(x) - 0.0f));
    chk(st, "id.div1", x, 0, 0, f2u(F5(x) / 1.0f), f2u(ref_F(x) / 1.0f));
    chk(st, "id.mulm1", x, 0, 0, f2u(F5(x) * -1.0f), f2u(ref_F(x) * -1.0f));
    chk(st, "id.vf0w", x, 0, 0, vu0_fmac1(VU0_MUL, 0, x, 0x3F800000u, 2, 1), ref_fmac1(VU0_MUL, 0, x, 0x3F800000u, 2, 1));
    chk(st, "id.vf0x", x, 0, 0, vu0_fmac1(VU0_SUB, 0, x, 0, 2, 1), ref_fmac1(VU0_SUB, 0, x, 0, 2, 1));
    chk(st, "id.itof1", x, 0, 0, vu0_fmac1(VU0_MUL, 0, x, vu0_itof(1, 0), 2, 1), ref_fmac1(VU0_MUL, 0, x, vu0_itof(1, 0), 2, 1));
    chk(st, "lt0", x, 0, 0, F5(x) < 0.0f, ref_F(x) < 0.0f);
    chk(st, "eq0", x, 0, 0, F5(x) == 0.0f, ref_F(x) == 0.0f);
    chk(st, "le-min", x, 0, 0, F5(x) <= 1.17549435e-38f, ref_F(x) <= 1.17549435e-38f);
}
static void three(FzSt *st, uint32_t acc, uint32_t a, uint32_t b)
{
    chk(st, "madd", acc, a, b, f2u(F5(acc) + (F5(a) * F5(b))), f2u(ref_F(acc) + (ref_F(a) * ref_F(b))));
    chk(st, "msub", acc, a, b, f2u(F5(acc) - (F5(a) * F5(b))), f2u(ref_F(acc) - (ref_F(a) * ref_F(b))));
    if (clean(acc))   /* ACC is always a clean word (written by FPU operations only) */
        chk(st, "madda5", acc, a, b, fpu_madda5(acc, a, b), ref_madda5(acc, a, b));
    for (unsigned cl = 0; cl < 8; cl++) {
        if (((cl & 1) && !clean(a)) || ((cl & 2) && !clean(b)) || ((cl & 4) && !clean(acc))) continue;
        for (int fast = 0; fast < 2; fast++) {
            chk(st, "vmadd", acc, a, b, vu0_fmac1(VU0_MADD, acc, a, b, cl, fast), ref_fmac1(VU0_MADD, acc, a, b, cl, fast));
            chk(st, "vmsub", acc, a, b, vu0_fmac1(VU0_MSUB, acc, a, b, cl, fast), ref_fmac1(VU0_MSUB, acc, a, b, cl, fast));
        }
    }
}

static uint32_t rng(uint32_t *s) { *s ^= *s << 13; *s ^= *s >> 17; *s ^= *s << 5; return *s; }
/* a random word biased to the interesting exponents half the time */
static uint32_t rword(uint32_t *s)
{
    static const uint8_t ex[] = { 0, 0, 1, 2, 127, 128, 253, 254, 254, 255, 255, 126 };
    uint32_t r = rng(s);
    if (r & 1) return rng(s);
    return (r & 0x80000000u) | (uint32_t)ex[(r >> 1) % sizeof ex] << 23 | (rng(s) & 0x7FFFFFu);
}

/* the self-test; returns the number of differences. nrand: random pairs and triples (e.g. 1000000) */
uint64_t hle_fz255_selftest(fz_log_fn log, uint32_t nrand, int exhaustive)
{
    static const uint16_t ex[] = { 0, 1, 2, 3, 24, 63, 64, 100, 126, 127, 128, 129, 150, 190, 200, 252, 253, 254, 255 };
    static const uint32_t mt[] = { 0, 1, 2, 0x3FFFFF, 0x400000, 0x400001, 0x7FFFFE, 0x7FFFFF, 0x2AAAAB };
    static const uint16_t ex3[] = { 0, 1, 126, 127, 128, 253, 254, 255 };
    static const uint32_t mt3[] = { 0, 1, 0x400000, 0x7FFFFF };
    uint32_t v[2 * 19 * 9], v3[2 * 8 * 4];
    int nv = 0, nv3 = 0;
    for (int s = 0; s < 2; s++) {
        for (unsigned e = 0; e < sizeof ex / sizeof ex[0]; e++)
            for (unsigned m = 0; m < sizeof mt / sizeof mt[0]; m++) v[nv++] = (uint32_t)s << 31 | (uint32_t)ex[e] << 23 | mt[m];
        for (unsigned e = 0; e < sizeof ex3 / sizeof ex3[0]; e++)
            for (unsigned m = 0; m < sizeof mt3 / sizeof mt3[0]; m++) v3[nv3++] = (uint32_t)s << 31 | (uint32_t)ex3[e] << 23 | mt3[m];
    }
    FzSt st = { 0, 0, 0, log };
    for (int i = 0; i < nv; i++) {
        one(&st, v[i]);
        for (int j = 0; j < nv; j++) pair(&st, v[i], v[j]);
    }
    for (int i = 0; i < nv3; i++)
        for (int j = 0; j < nv3; j++)
            for (int k = 0; k < nv3; k++) three(&st, v3[i], v3[j], v3[k]);
    uint64_t grid = st.n;
    uint32_t seed = 0x2545F491u;
    for (uint32_t i = 0; i < nrand; i++) {
        uint32_t a = rword(&seed), b = rword(&seed), c = rword(&seed);
        one(&st, a);
        pair(&st, a, b);
        three(&st, c, a, b);
    }
    uint64_t rnd = st.n - grid;
    if (exhaustive) {
        uint32_t x = 0;
        do { one(&st, x); } while (++x != 0);
    }
    if (log)
        log("FZ255TEST: %llu checks (grid %llu, random %llu, all words %s): %llu different%s\n",
            (unsigned long long)st.n, (unsigned long long)grid, (unsigned long long)rnd, exhaustive ? "yes" : "no",
            (unsigned long long)st.bad, st.bad ? " - NOT EXACT" : " (exact)");
    return st.bad;
}

#ifdef FZ255_MAIN
/* host: cc -O1 -frounding-math -ffp-contract=off -fno-fast-math -I<rt> -DFZ255_MAIN hle_fz255.c */
#include <fenv.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <xmmintrin.h>
static void plog(const char *fmt, ...) { va_list ap; va_start(ap, fmt); vprintf(fmt, ap); va_end(ap); }
int main(int argc, char **argv)
{
    int mode = argc > 1 ? atoi(argv[1]) : 1;     /* 1: the FPU mode of the harness; 0: default mode (must fail) */
    if (mode) { fesetround(FE_TOWARDZERO); _mm_setcsr(_mm_getcsr() | 0x8040); }
    uint64_t bad = hle_fz255_selftest(plog, argc > 2 ? (uint32_t)atoi(argv[2]) : 4000000u, argc > 3 ? atoi(argv[3]) : 0);
    return bad ? 1 : 0;
}
#endif
