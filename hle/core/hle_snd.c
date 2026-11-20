/* hle_snd.c - the game's sound as heard: a native mixer beside the SPU2 voice model.
 *
 * The game's own IOP sound driver (translated) runs in lockstep with the EE over libsd's HLE, whose back end is the
 * voice model hle_spu2.c: it keeps the state the driver reads back (ENVX, NAX, ENDX, the IRQ) and, since spuev, does so
 * without decoding a sample. What is HEARD is made here, on another thread (the Vita: another core):
 *
 *   game thread (lockstep, virtual time)                    mixer thread (hle_snd_pump)
 *   libsd -> hle_spu2 (state) + hle_snd_param/addr/key  -->  a second voice set B: ADPCM decode, ADSR, volume sweeps,
 *   spu_play: core registers (hle_snd_creg), RUN n           interpolation, VMIX masks, core 0 -> core 1, master
 *   SPU RAM write: hle_snd_ram_write (bytes, in order)       volumes -> plat.out (48 kHz stereo s16)
 *
 * B gets every input of the model in the same order between the same runs, and plays the voices with the model's own
 * rules (block flags, loop points, one-shot ends, the envelope), so B's voices start, loop and end where the model's do
 * (a host check compares them: PS2RC_SND_CHECK=1). The mixer's own additions (sweeps, the mix stages) affect only what
 * is heard, never the driver.
 *
 * SPU RAM: B has its own copy. Every write of the driver's transfers is copied into a data ring and applied to B's copy
 * at the same point of the command stream (C_RAMW), so B decodes exactly the bytes the model saw at that time while
 * it runs a vblank or two behind, and the game thread never waits for it (a first design waited at each write: on the
 * device that was 704 waits in golden 5). Cost: 2 MB + the 1 MB data ring.
 *
 * The command ring: one producer, one consumer, two words per command, counters with acquire / release.
 * Not modelled yet: reverb (the effect attributes are followed), noise, pitch modulation, gaussian interpolation
 * (linear), the cores' AutoDMA input (FF12's is the movie soundtrack, which the platform's movie player plays).
 */
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include "hle.h"
#include "hle_snd.h"
#include "hle_plat.h"                                  /* hle_plat_pace_now_us: the stage timing */
#include "hle_fast.h"                                  /* x_sndsimd, x_sndcull */

int hle_snd_opt = -1;
int hle_snd_on;

static HleSndPlat plat;
void hle_snd_set_plat(const HleSndPlat *p) { plat = *p; }

/* ------------------------------------------------------------------ the command ring */
enum { C_PARAM = 1, C_ADDR, C_KEYON, C_KEYOFF, C_CREG, C_RUN, C_RAMW };
#define CMD_CAP 16384u                                 /* commands (8 bytes each: 128 KB) */
static uint32_t *cmd;
static uint32_t c_wr;                                  /* producer: commands pushed */
static uint32_t c_rd;                                  /* consumer: commands done */
static uint32_t run_wr;                                /* producer: c_wr after the last RUN */
static uint32_t smp_pushed, smp_done;                  /* 48 kHz samples in RUNs pushed / rendered (backlog) */
static uint64_t st_cmds, st_runs, st_full_waits, st_ramw, st_ramw_bytes, st_data_waits, st_wait_spins;
/* the SPU RAM writes' bytes (the mixer keeps its own copy of SPU RAM, updated in command order) */
#define DATA_CAP (1u << 20)                            /* bytes */
#define DATA_CHUNK (DATA_CAP / 4u)
static uint8_t *dring;
static uint32_t d_wr, d_rd;                            /* producer: bytes stored; consumer: bytes applied */
static const uint8_t *src_ram;                         /* the voice model's SPU RAM (the producer's) */

#define LOAD_ACQ(p) __atomic_load_n((p), __ATOMIC_ACQUIRE)
#define STORE_REL(p, v) __atomic_store_n((p), (v), __ATOMIC_RELEASE)

static void wait_consumed(uint32_t upto)
{
    if (!plat.kick) { hle_snd_pump(); return; }
    plat.kick();
    uint32_t spins = 0;
    while ((int32_t)(LOAD_ACQ(&c_rd) - upto) < 0) {
        if ((++spins & 1023u) == 0) plat.kick();
    }
    st_wait_spins += spins;
}

static void push(uint32_t w0, uint32_t w1)
{
    uint32_t wr = c_wr;
    if (wr - LOAD_ACQ(&c_rd) >= CMD_CAP) {
        st_full_waits++;
        wait_consumed(wr - CMD_CAP / 2u);
    }
    uint32_t k = (wr & (CMD_CAP - 1u)) * 2u;
    cmd[k] = w0;
    cmd[k + 1] = w1;
    STORE_REL(&c_wr, wr + 1u);
    st_cmds++;
}

void hle_snd_param(unsigned voice, unsigned param, uint16_t value) { if (voice < 48) push(C_PARAM | voice << 8 | param << 16, value); }
void hle_snd_addr(unsigned voice, unsigned which, uint32_t addr) { if (voice < 48) push(C_ADDR | voice << 8 | (which ? 1u : 0u) << 16, addr); }
void hle_snd_key(unsigned core, uint32_t mask24, int on) { if (mask24 & 0xFFFFFFu) push((on ? C_KEYON : C_KEYOFF) | (core & 1u) << 8, mask24 & 0xFFFFFFu); }
void hle_snd_creg(unsigned core, unsigned id, uint32_t value) { if (id < SND_CR_N) push(C_CREG | (core & 1u) << 8 | id << 16, value); }

void hle_snd_run(unsigned n)
{
    if (!n) return;
    push(C_RUN, n);
    STORE_REL(&smp_pushed, smp_pushed + n);
    run_wr = c_wr;
    st_runs++;
    if (!plat.kick) hle_snd_pump();
}

/* SPU RAM [addr, addr + size) was written (libsd's transfers): its bytes go to the mixer's copy in command order, so
   the mixer never waits for nor races with the driver's streaming (it may be a vblank or two behind) */
void hle_snd_ram_write(uint32_t addr, uint32_t size)
{
    while (size) {
        uint32_t n = size > DATA_CHUNK ? DATA_CHUNK : size;
        if (d_wr - LOAD_ACQ(&d_rd) + n > DATA_CAP) {   /* (a burst bigger than the ring holds: the mixer catches up) */
            st_data_waits++;
            if (!plat.kick) hle_snd_pump();
            else {
                plat.kick();
                uint32_t spins = 0;
                while (d_wr - LOAD_ACQ(&d_rd) + n > DATA_CAP)
                    if ((++spins & 1023u) == 0) plat.kick();
                st_wait_spins += spins;
            }
        }
        uint32_t o = d_wr & (DATA_CAP - 1u), k = DATA_CAP - o < n ? DATA_CAP - o : n;
        memcpy(dring + o, src_ram + addr, k);
        if (k < n) memcpy(dring, src_ram + addr + k, n - k);
        d_wr += n;                                     /* (published by the command's release) */
        push(C_RAMW | n << 8, addr);
        st_ramw++;
        st_ramw_bytes += n;
        addr += n;
        size -= n;
    }
}

/* ------------------------------------------------------------------ voice set B */
typedef struct {
    uint16_t pitch, adsr1, adsr2, volreg[2];
    int32_t vol[2];                                /* current level -0x8000..0x7FFF (fixed: the register's; sweep) */
    uint32_t volcnt[2];
    uint32_t ssa, lsa, nax;
    int lsa_set, on, phase;
    int32_t env;
    uint32_t env_cnt, frac;
    int16_t w[40];                                 /* w[1..28] the decoded block, w[0] the previous block's last sample
                                                      (w[bpos] = cur, w[bpos - 1] = prev while bpos >= 1); w[29..39] padding:
                                                      x_sndsimd's 8-sample window reads up to w[bpos + 6] */
    int bpos;
    int32_t s1, s2;
    int16_t cur, prev;
} MVoice;

static MVoice mv[48];
static uint8_t *ram;
static uint32_t ram_mask;
static uint32_t creg[2][SND_CR_N];
static int32_t mvol_lvl[2][2];
static uint64_t st_frames, st_voice_ticks, st_clip, st_blocks, st_silent, st_span, st_nomask, st_tiny, st_spans;
static int32_t st_peak;

static const int32_t f0[5] = {0, 60, 115, 98, 122}, f1[5] = {0, 0, -52, -55, -60};

/* the voice model's rules (hle_spu2.c fetch / env_step / envelope), with the decode */
static void fetch(MVoice *x)
{
    uint32_t a = x->nax & ram_mask & ~15u;
    const uint8_t *b = ram + a;
    int shift = b[0] & 15, filt = (b[0] >> 4) & 7, flags = b[1];
    if (shift > 12) shift = 9;
    if (filt > 4) filt = 4;
    if ((flags & 4) && !x->lsa_set) x->lsa = a;
    int32_t s1 = x->s1, s2 = x->s2, k0 = f0[filt], k1 = f1[filt];
    x->w[0] = x->w[28];
    for (int i = 0; i < 28; i++) {
        int nib = (b[2 + i / 2] >> ((i & 1) * 4)) & 15;
        int32_t s = (int32_t)((int16_t)(nib << 12)) >> shift;
        s += (s1 * k0 + s2 * k1 + 32) >> 6;
        if (s > 32767) s = 32767;
        if (s < -32768) s = -32768;
        s2 = s1;
        s1 = s;
        x->w[i + 1] = (int16_t)s;
    }
    x->s1 = s1;
    x->s2 = s2;
    x->bpos = 0;
    st_blocks++;
    if (flags & 1) {
        if (flags & 2) x->nax = x->lsa;
        else {
            x->nax = a + 16;
            x->phase = 3;
            x->env = 0;
            x->on = 0;
        }
    } else {
        x->nax = a + 16;
    }
}

static int32_t env_step(int rate, int decrease, int expo, int32_t env, uint32_t *cycles)
{
    int shift = rate >> 2, st = rate & 3;
    int32_t step = decrease ? -8 + st : 7 - st;
    int sh = 11 - shift;
    *cycles = 1u << (shift > 11 ? shift - 11 : 0);
    step = sh > 0 ? step << sh : step;
    if (expo && !decrease && env > 0x6000) *cycles *= 4;
    if (expo && decrease) step = (int32_t)(((int64_t)step * env) >> 15);
    return step;
}

static void envelope(MVoice *x)
{
    int rate, dec, expo;
    switch (x->phase) {
    case 0: rate = (x->adsr1 >> 8) & 0x7F; dec = 0; expo = x->adsr1 >> 15; break;
    case 1: rate = ((x->adsr1 >> 4) & 15) * 4; dec = 1; expo = 1; break;
    case 2: rate = (x->adsr2 >> 6) & 0x7F; dec = (x->adsr2 >> 14) & 1; expo = x->adsr2 >> 15; break;
    case 3: rate = (x->adsr2 & 31) * 4; dec = 1; expo = (x->adsr2 >> 5) & 1; break;
    default: return;
    }
    uint32_t cycles;
    int32_t step = env_step(rate, dec, expo, x->env, &cycles);
    if (++x->env_cnt < cycles) return;
    x->env_cnt = 0;
    x->env += step;
    if (x->env > 0x7FFF) x->env = 0x7FFF;
    if (x->env < 0) x->env = 0;
    if (x->phase == 0 && x->env >= 0x7FFF) x->phase = 1;
    else if (x->phase == 1 && x->env <= (int32_t)(((x->adsr1 & 15) + 1) * 0x800)) x->phase = 2;
    else if (x->phase == 3 && x->env == 0) { x->phase = 4; x->on = 0; }
}

static inline int32_t clampi(int32_t v, int32_t lo, int32_t hi) { return v < lo ? lo : v > hi ? hi : v; }
static inline int32_t vol_fixed(uint16_t r) { return (int16_t)(uint16_t)(r << 1); }   /* 15-bit signed, x2 */

/* one 48 kHz step of a sweep volume (psx-spx "SPU Volume and ADSR Generator"; the counter model of spu2_lite.c) */
static void sweep_tick(uint16_t r, int32_t *value, uint32_t *counter)
{
    int exp = (r >> 14) & 1, decr = (r >> 13) & 1, ph = (r >> 12) & 1, shift = (r >> 2) & 0x1F, stepf = r & 3;
    int32_t step = 7 - stepf;
    if (decr) step = ~step;
    uint32_t cinc = 0x8000u >> (shift > 11 ? shift - 11 : 0);
    int32_t linc = step * (1 << (shift < 11 ? 11 - shift : 0));
    if (exp) {
        if (!decr && *value > 0x6000) cinc >>= 2;
        if (decr) linc = (int16_t)((linc * *value) >> 15);
    }
    if (!(shift == 0x1F && stepf == 3) && cinc == 0) cinc = 1;
    *counter += cinc;
    if (!(exp && decr)) linc = ph ? -linc : linc;
    if (*counter >= 0x8000u) {
        *counter = 0;
        if (!decr) *value = clampi(*value + linc, -32768, 32767);
        else {
            int32_t lo = ph ? -32768 : 0, hi = ph ? 0 : 32767;
            if (exp) { lo = 0; hi = 32767; }
            *value = clampi(*value + linc, lo, hi);
        }
    }
}

static void set_param(unsigned vi, unsigned p, uint16_t val)
{
    MVoice *x = &mv[vi];
    switch (p) {
    case 0: case 1:
        x->volreg[p] = val;
        if (!(val & 0x8000)) x->vol[p] = vol_fixed(val);
        else x->volcnt[p] = 0;
        break;
    case 2: x->pitch = val; break;
    case 3: x->adsr1 = val; break;
    case 4: x->adsr2 = val; break;
    default: break;
    }
}

static int snd_trace = -1;                             /* host debug: PS2RC_SND_TRACE=1 logs every key on */
static void key_on(unsigned core, uint32_t mask)
{
    if (snd_trace < 0) { const char *e = getenv("PS2RC_SND_TRACE"); snd_trace = e && *e == '1'; }
    if (snd_trace)
        for (int i = 0; i < 24; i++)
            if (mask & (1u << i)) {
                MVoice *x = &mv[core * 24 + i];
                LOG("SNDKEY f%llu v%u pitch %04x ssa %06x adsr %04x/%04x vol %04x/%04x\n", (unsigned long long)hle_frame,
                    core * 24 + i, x->pitch, x->ssa, x->adsr1, x->adsr2, x->volreg[0], x->volreg[1]);
            }
    for (int i = 0; i < 24; i++)
        if (mask & (1u << i)) {
            MVoice *x = &mv[core * 24 + i];
            x->on = 1;
            x->phase = 0;
            x->env = 0;
            x->env_cnt = 0;
            x->nax = x->ssa;
            x->lsa_set = 0;
            x->frac = 0;
            x->bpos = 28;
            x->s1 = x->s2 = 0;
            x->cur = x->prev = 0;
            x->w[27] = x->w[28] = 0;
        }
}

static void key_off(unsigned core, uint32_t mask)
{
    for (int i = 0; i < 24; i++)
        if (mask & (1u << i) && mv[core * 24 + i].phase < 3) mv[core * 24 + i].phase = 3;
}

/* ------------------------------------------------------------------ rendering */
#define BLK 256u
static int32_t acc[2][2][2 * BLK + 16];                /* [core][0 dry, 1 wet][L/R interleaved] (+16: x_sndsimd's last group of 4
                                                          frames may reach 3 past the span; it adds zeros there) */
static int16_t outbuf[2 * BLK + 8];


/* x_sndsimd 1: a span of plain samples 4 at a time (GCC vector extensions: NEON on the Vita, SSE on the host - the same
   source, bit for bit the scalar span loop's arithmetic). For pitch <= 0x1000 the positions of 4 outputs lie in the 6
   samples w[b0 - 1 .. b0 + 4], so one 16-byte window load and a byte table look-up (vtbl) fetch every previous / current
   sample pair; positions, fractions and the interpolation, envelope and volume steps are 32-bit lane arithmetic. The last
   group of a span is masked (zeros added to the frames past it). */
typedef int32_t v4i __attribute__((vector_size(16)));
typedef int32_t v4iu __attribute__((vector_size(16), aligned(4)));
typedef int16_t v8h __attribute__((vector_size(16)));
typedef int16_t v8hu __attribute__((vector_size(16), aligned(2)));
typedef uint16_t v8u __attribute__((vector_size(16)));
typedef int16_t v4h __attribute__((vector_size(8)));
typedef int16_t v4hu __attribute__((vector_size(8), aligned(2)));
typedef uint8_t v16u __attribute__((vector_size(16)));
static inline void span_vec(const int16_t *w, uint32_t pos, uint32_t b0, uint32_t pitch, unsigned nn, int32_t env,
                            int32_t v0, int32_t v1, int32_t *restrict d, int32_t *restrict wt, int dm, int wm)
{
    const v8u steps = {1, 2, 3, 4, 1, 2, 3, 4};
    const v8u pit8 = steps * (uint16_t)pitch;
    const v8u base8 = {0x100, 0x100, 0x100, 0x100, 0x302, 0x302, 0x302, 0x302};
    const v4i dmv = {-(dm & 1), -(dm >> 1 & 1), -(dm & 1), -(dm >> 1 & 1)};
    const v4i wmv = {-(wm & 1), -(wm >> 1 & 1), -(wm & 1), -(wm >> 1 & 1)};
    const v4i lane = {0, 1, 2, 3};
    for (unsigned q = 0; q < nn; q += 4) {
        v8hu wv = *(const v8hu *)(const void *)(w + b0 - 1);
        v8u ps = pit8 + (uint16_t)pos;
        v8u ixx = (ps >> 12) * (uint16_t)0x202 + base8;
        v16u idxp = (v16u)ixx, idxc = (v16u)__builtin_shufflevector(ixx, ixx, 4, 5, 6, 7, 4, 5, 6, 7);
        v8h tp = (v8h)__builtin_shuffle((v16u)wv, idxp), tc = (v8h)__builtin_shuffle((v16u)wv, idxc);
        v4i pv = __builtin_convertvector(__builtin_shufflevector(tp, tp, 0, 1, 2, 3), v4i);
        v4i cv = __builtin_convertvector(__builtin_shufflevector(tc, tc, 0, 1, 2, 3), v4i);
        v4i fr = __builtin_convertvector(__builtin_shufflevector(ps, ps, 0, 1, 2, 3), v4i) & 0xFFF;
        v4i smp = pv + (((cv - pv) * fr) >> 12);
        smp = (smp * env) >> 15;
        v4i l = (smp * v0) >> 15, r = (smp * v1) >> 15;
        unsigned rem = nn - q;
        if (rem < 4) { v4i m = lane < (int32_t)rem; l &= m; r &= m; }
        v4i a = __builtin_shufflevector(l, r, 0, 4, 1, 5), b = __builtin_shufflevector(l, r, 2, 6, 3, 7);
        v4iu *dp = (v4iu *)(void *)(d + 2 * q);
        dp[0] += a & dmv;
        dp[1] += b & dmv;
        if (wm) {
            v4iu *wp = (v4iu *)(void *)(wt + 2 * q);
            wp[0] += a & wmv;
            wp[1] += b & wmv;
        }
        pos += 4 * pitch;
        b0 += pos >> 12;
        pos &= 0xFFF;
    }
}
/* x_sndsimd 2: the core mix stages (the sums' masks and clamps, core 0 -> core 1, master volume, the 16-bit output) in groups
   of 4 samples (2 frames; the last group may run 3 samples past k into the buffers' padding, which stays unused). Same
   arithmetic as the scalar loops below. */
static inline v4i vsat16(v4i x)
{
    v4i hi = x > 32767, lo = x < -32768;
    return (hi & 32767) | (lo & -32768) | (~(hi | lo) & x);
}
static inline v4i vmask(int b) { return (v4i){-(b & 1), -(b >> 1 & 1), -(b & 1), -(b >> 1 & 1)}; }
static int snd_simd = -1, snd_cull;                    /* x_sndsimd (1: the vector span), x_sndcull (1: spans that add
                                                          nothing skipped, exact; 2: + spans under 1 LSB, see below) */
static uint64_t st_vec, st_culled, st_pb[4];
static int snd_sum;                                    /* x_sndsum 1: the output's running hash in the log */
/* x_sndprof 1 (A0, counters only): the spans by what ended them (0 an envelope step, 1 a block fetch, 2 the render
   block's end) x length class (0, 1-3, 4-7, 8-15, 16-27, 28+), the spans by envelope phase x step period class (cycles
   1, 2-3, 4-7, 8-15, 16-63, 64+), the samples that take the sweep path, and the mixer's stages in the thread's CPU time
   (plat.cpu_us, the platform's run clock) besides the wall time */
static int snd_prof, snd_span;                         /* x_sndspan 1 (A1): spans run across envelope steps */
static uint64_t st_pstep, st_pspan[3][6], st_pspant[3], st_penv[5][6], st_psweep, st_cpu_voice, st_cpu_rev, st_cpu_mix;
static inline int len_class(uint32_t n) { return n == 0 ? 0 : n < 4 ? 1 : n < 8 ? 2 : n < 16 ? 3 : n < 28 ? 4 : 5; }
static uint32_t sum_hash = 2166136261u;

/* n plain samples at a constant level (no fetch, no envelope step, no sweep): the position runs from pos (a fraction
   above w[b0], may pass 0x1000) */
static inline void plain_seg(const int16_t *w, uint32_t pos, uint32_t b0, uint32_t pitch, unsigned nn, int32_t env,
                             int32_t v0, int32_t v1, int32_t *restrict d, int32_t *restrict wt, int dl, int dr, int wl,
                             int wr)
{
    int tiny = 0;
    if (snd_cull >= 2 || !(snd_simd | snd_cull))      /* (the statistic, or x_sndcull 2's test: |sample x ENVX >> 15 x
                                                         VOL >> 15| is then 0 or -1 per frame, never more) */
        tiny = env * (int64_t)(v0 < 0 ? -v0 : v0) < 32768 && env * (int64_t)(v1 < 0 ? -v1 : v1) < 32768;
    if (!(dl | dr | wl | wr)) st_nomask += nn;
    else if (tiny) st_tiny += nn;
    st_pb[pitch <= 0x1000 ? 0 : pitch <= 0x2000 ? 1 : pitch <= 0x3000 ? 2 : 3] += nn;
    /* branch-free: w[] = the samples the position can reach (w[b] = cur, w[b - 1] = prev at the start; the rest the
       block's next ones), index and fraction from one running position */
    if (!env) st_silent += nn;
    else if (snd_cull && (!(dl | dr | wl | wr) || (!v0 && !v1) || (snd_cull >= 2 && tiny))) st_culled += nn;
    else if (snd_simd && pitch <= 0x1000 && b0 + (pos >> 12) >= 1) {
        span_vec(w, pos & 0xFFF, b0 + (pos >> 12), pitch, nn, env, v0, v1, d, wt, dl | dr << 1, wl | wr << 1);
        st_vec += nn;
    } else {
#define SPAN_LOOP(BODY) \
        for (unsigned q = 0; q < nn; q++) { \
            pos += pitch; \
            uint32_t ix = b0 + (pos >> 12); \
            int32_t pv = w[ix - 1], cv = w[ix]; \
            int32_t smp = pv + (((cv - pv) * (int32_t)(pos & 0xFFF)) >> 12); \
            smp = (smp * env) >> 15; \
            int32_t l = (smp * v0) >> 15, r = (smp * v1) >> 15; \
            BODY \
        }
        if (dl & dr & wl & wr) { SPAN_LOOP(d[2 * q] += l; d[2 * q + 1] += r; wt[2 * q] += l; wt[2 * q + 1] += r;) }
        else if (dl & dr & !wl & !wr) { SPAN_LOOP(d[2 * q] += l; d[2 * q + 1] += r;) }
        else { SPAN_LOOP(if (dl) d[2 * q] += l; if (dr) d[2 * q + 1] += r; if (wl) wt[2 * q] += l; if (wr) wt[2 * q + 1] += r;) }
#undef SPAN_LOOP
    }
}

/* voice x's k samples (the model's per-sample order: position, fetch, envelope) into the core's dry / wet sums */
/* the voice's hot state in locals (the stores into the sums would otherwise force every field back to memory each
   sample); written back around the block fetch, which reads and sets them */
static void voice_render(MVoice *x, unsigned k, int32_t *restrict dry, int32_t *restrict wet, int dl, int dr, int wl,
                         int wr)
{
    const uint32_t pitch = x->pitch > 0x3FFF ? 0x3FFF : x->pitch;
    const uint32_t inv = pitch ? 0xFFFFFFFFu / pitch : 0;   /* (once per block of up to 256 samples) */
    const int sw0 = x->volreg[0] & 0x8000, sw1 = x->volreg[1] & 0x8000;
    const uint16_t adsr1 = x->adsr1, adsr2 = x->adsr2;
    const int32_t sus = (int32_t)(((adsr1 & 15) + 1) * 0x800);
    uint32_t frac = x->frac, env_cnt = x->env_cnt;
    int bpos = x->bpos, phase = x->phase;
    int32_t env = x->env, cur = x->cur, prev = x->prev, v0 = x->vol[0], v1 = x->vol[1];
    int ph = -1, rate = 0, dec = 0, expo = 0;            /* envelope() with its step and cycle count taken again only */
    int32_t lev = -1, step = 0;                         /* when the phase or the level changed (hle_spu2.c run_nomix) */
    uint32_t cycles = 0;
    unsigned s;
    int on = 1, ended = 0;
    for (s = 0; s < k; s++) {
        /* a span of plain samples first: up to (not incl.) the next block fetch and the next envelope step, with no
           sweep - the level and the volumes are constant there, the position moves inside the decoded block */
        if (!(sw0 | sw1)) {
            if (phase != ph || env != lev) {
                ph = phase;
                lev = env;
                switch (ph) {
                case 0: rate = (adsr1 >> 8) & 0x7F; dec = 0; expo = adsr1 >> 15; break;
                case 1: rate = ((adsr1 >> 4) & 15) * 4; dec = 1; expo = 1; break;
                case 2: rate = (adsr2 >> 6) & 0x7F; dec = (adsr2 >> 14) & 1; expo = adsr2 >> 15; break;
                case 3: rate = (adsr2 & 31) * 4; dec = 1; expo = (adsr2 >> 5) & 1; break;
                default: rate = -1; break;
                }
                if (rate >= 0) step = env_step(rate, dec, expo, env, &cycles);
            }
            uint32_t ke = rate < 0 ? 0xFFFFFFFFu : env_cnt + 1 >= cycles ? 1u : cycles - env_cnt;
            uint32_t kf = 0xFFFFFFFFu;
            if (pitch) {
                uint32_t j = bpos >= 28 ? 1u : 29u - (uint32_t)bpos, need = j * 0x1000u - frac;
                uint32_t nm = need + pitch - 1u;      /* kf = nm / pitch: a multiply (the A9 has no divide) */
                kf = (uint32_t)(((uint64_t)nm * inv) >> 32);
                while ((kf + 1u) * pitch <= nm) kf++;
            }
            uint32_t span = (ke < kf ? ke : kf) - 1u;
            if (span > k - s) span = k - s;
            if (snd_prof) {
                int cause = span == k - s ? 2 : ke <= kf ? 0 : 1;
                st_pspan[cause][len_class(span)]++;
                st_pspant[cause] += span;
                if (rate >= 0) st_penv[ph][cycles < 2 ? 0 : cycles < 4 ? 1 : cycles < 8 ? 2 : cycles < 16 ? 3 : cycles < 64 ? 4 : 5]++;
                else st_penv[4][0]++;
            }
            if (snd_span && rate >= 0 && ke < kf && ke <= k - s) {
                /* x_sndspan 1 (A1): the span runs on across envelope steps up to the next block fetch (or the
                   block's end). Each step sample opens a segment of constant level: env += step at it, the phase
                   test, the step and period taken again, then up to `cycles` samples at the new level - the
                   per-sample path's order (position, envelope, sample), so the same samples bit for bit. A step
                   that would end the voice (phase 3 -> 4) is left to the per-sample path. */
                uint32_t tot = kf - 1u;                 /* plain positions before the fetch's sample */
                if (tot > k - s) tot = k - s;
                const int16_t *w = x->w;
                uint32_t pos = frac, b0 = (uint32_t)bpos, done = 0, seg = ke - 1u;
                st_spans++;
                env_cnt += seg;                         /* (the samples before the first step) */
                for (;;) {
                    if (seg) plain_seg(w, pos + done * pitch, b0, pitch, seg, env, v0, v1, dry + 2 * (s + done),
                                       wet + 2 * (s + done), dl, dr, wl, wr);
                    done += seg;
                    if (done >= tot) break;
                    /* the step sample (env_cnt + 1 >= cycles here) */
                    int32_t ne = env + step;
                    if (ne > 0x7FFF) ne = 0x7FFF;
                    if (ne < 0) ne = 0;
                    int np = phase;
                    if (phase == 0 && ne >= 0x7FFF) np = 1;
                    else if (phase == 1 && ne <= sus) np = 2;
                    else if (phase == 3 && ne == 0) break;   /* (the voice ends: the per-sample path) */
                    env = ne;
                    env_cnt = 0;
                    if (np != phase || expo) {          /* (linear steps keep step and period within a phase) */
                        phase = np;
                        switch (phase) {
                        case 0: rate = (adsr1 >> 8) & 0x7F; dec = 0; expo = adsr1 >> 15; break;
                        case 1: rate = ((adsr1 >> 4) & 15) * 4; dec = 1; expo = 1; break;
                        case 2: rate = (adsr2 >> 6) & 0x7F; dec = (adsr2 >> 14) & 1; expo = adsr2 >> 15; break;
                        default: rate = (adsr2 & 31) * 4; dec = 1; expo = (adsr2 >> 5) & 1; break;
                        }
                        step = env_step(rate, dec, expo, env, &cycles);
                    }
                    ph = phase;
                    lev = env;
                    seg = tot - done < cycles ? tot - done : cycles;
                    env_cnt = seg - 1u;                 /* (the step sample counts 0) */
                    if (snd_prof) st_pstep++;
                }
                st_span += done;
                pos += done * pitch;
                bpos = (int)(b0 + (pos >> 12));
                frac = pos & 0xFFF;
                cur = w[bpos];
                prev = w[bpos - 1];
                s += done;
                if (s >= k) break;
            } else
            if (span) {
                st_span += span; st_spans++;
                if (rate >= 0) env_cnt += span;
                const int16_t *w = x->w;
                uint32_t pos = frac, b0 = (uint32_t)bpos;
                unsigned e = s + span;
                plain_seg(w, pos, b0, pitch, span, env, v0, v1, dry + 2 * s, wet + 2 * s, dl, dr, wl, wr);
                pos += span * pitch;
                bpos = (int)(b0 + (pos >> 12));
                frac = pos & 0xFFF;
                cur = w[bpos];
                prev = w[bpos - 1];
                s = e;
                if (s >= k) break;
            }
        }
        frac += pitch;
        while (frac >= 0x1000) {
            frac -= 0x1000;
            if (bpos >= 28) {
                x->phase = phase, x->env = env;
                fetch(x);                                /* sets bpos 0; a one-shot end: phase 3, env 0, off */
                phase = x->phase, env = x->env, bpos = 0;
                ended = !x->on;
            }
            prev = cur;
            cur = x->w[++bpos];
            if (ended) break;                            /* (the model's loop stops at the end; this sample's */
        }                                                /* envelope still runs: phase 3 at env 0 -> 4) */
        if (phase != ph || env != lev) {
            ph = phase;
            lev = env;
            switch (ph) {
            case 0: rate = (adsr1 >> 8) & 0x7F; dec = 0; expo = adsr1 >> 15; break;
            case 1: rate = ((adsr1 >> 4) & 15) * 4; dec = 1; expo = 1; break;
            case 2: rate = (adsr2 >> 6) & 0x7F; dec = (adsr2 >> 14) & 1; expo = adsr2 >> 15; break;
            case 3: rate = (adsr2 & 31) * 4; dec = 1; expo = (adsr2 >> 5) & 1; break;
            default: rate = -1; break;
            }
            if (rate >= 0) step = env_step(rate, dec, expo, env, &cycles);
        }
        if (rate >= 0 && ++env_cnt >= cycles) {
            env_cnt = 0;
            env += step;
            if (env > 0x7FFF) env = 0x7FFF;
            if (env < 0) env = 0;
            if (phase == 0 && env >= 0x7FFF) phase = 1;
            else if (phase == 1 && env <= sus) phase = 2;
            else if (phase == 3 && env == 0) { phase = 4; on = 0; s++; break; }
        }
        if (ended) { on = 0; s++; break; }
        if (snd_prof && (sw0 | sw1)) st_psweep++;
        if (sw0) sweep_tick(x->volreg[0], &v0, &x->volcnt[0]);
        if (sw1) sweep_tick(x->volreg[1], &v1, &x->volcnt[1]);
        if (!env) { st_silent++; continue; }            /* silent (the state moved on above) */
        int32_t smp = prev + (((cur - prev) * (int32_t)(frac & 0xFFF)) >> 12);
        smp = (smp * env) >> 15;
        int32_t l = (smp * v0) >> 15, r = (smp * v1) >> 15;
        if (dl) dry[2 * s] += l;
        if (dr) dry[2 * s + 1] += r;
        if (wl) wet[2 * s] += l;
        if (wr) wet[2 * s + 1] += r;
    }
    x->frac = frac, x->env_cnt = env_cnt, x->bpos = bpos, x->phase = phase, x->env = env;
    x->cur = (int16_t)cur, x->prev = (int16_t)prev, x->vol[0] = v0, x->vol[1] = v1;
    if (!on) x->on = 0;
    st_voice_ticks += s;
}

static inline int32_t sat16(int32_t v) { return v > 32767 ? 32767 : v < -32768 ? -32768 : v; }

/* the core registers as the producer pushed them (the values libsd's init leaves where the game wrote none) */
static inline uint32_t cr(unsigned c, unsigned id) { return creg[c][id]; }

/* ------------------------------------------------------------------ reverb
 * The SPU's reverb (psx-spx "SPU Reverb Formula"): same-side and cross reflections into a ring of 16-bit samples,
 * four comb taps, two all-pass filters, at half the output rate (24 kHz: two 48 kHz frames are averaged in, the output
 * is interpolated back). libsd's sceSdSetEffectAttr picks a preset by mode and writes its 32 registers; the presets
 * here are the PS1 library's (psx-spx "SPU Reverb Examples"; PS2 libsd modes 1-9 = Room, Studio small / medium / large,
 * Hall, Space echo, Echo, Delay, Pipe), timed at 24 kHz instead of 22.05 kHz. An approximation of the PS2's
 * presets: the user's ears decide. Each core has its own ring (not in SPU RAM: the driver's samples stay untouched).
 * Register order: dAPF1 dAPF2 vIIR vCOMB1 vCOMB2 vCOMB3 vCOMB4 vWALL vAPF1 vAPF2 mLSAME mRSAME mLCOMB1 mRCOMB1 mLCOMB2
 * mRCOMB2 dLSAME dRSAME mLDIFF mRDIFF mLCOMB3 mRCOMB3 mLCOMB4 mRCOMB4 dLDIFF dRDIFF mLAPF1 mRAPF1 mLAPF2 mRAPF2 vLIN vRIN
 * (addresses in 8-byte units = 4 samples). */
static const uint16_t rev_presets[10][32] = {
    {0},
    {0x007D,0x005B,0x6D80,0x54B8,0xBED0,0x0000,0x0000,0xBA80,0x5800,0x5300,0x04D6,0x0333,0x03F0,0x0227,0x0374,0x01EF,
     0x0334,0x01B5,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x01B4,0x0136,0x00B8,0x005C,0x8000,0x8000},
    {0x0033,0x0025,0x70F0,0x4FA8,0xBCE0,0x4410,0xC0F0,0x9C00,0x5280,0x4EC0,0x03E4,0x031B,0x03A4,0x02AF,0x0372,0x0266,
     0x031C,0x025D,0x025C,0x018E,0x022F,0x0135,0x01D2,0x00B7,0x018F,0x00B5,0x00B4,0x0080,0x004C,0x0026,0x8000,0x8000},
    {0x00B1,0x007F,0x70F0,0x4FA8,0xBCE0,0x4510,0xBEF0,0xB4C0,0x5280,0x4EC0,0x0904,0x076B,0x0824,0x065F,0x07A2,0x0616,
     0x076C,0x05ED,0x05EC,0x042E,0x050F,0x0305,0x0462,0x02B7,0x042F,0x0265,0x0264,0x01B2,0x0100,0x0080,0x8000,0x8000},
    {0x00E3,0x00A9,0x6F60,0x4FA8,0xBCE0,0x4510,0xBEF0,0xA680,0x5680,0x52C0,0x0DFB,0x0B58,0x0D09,0x0A3C,0x0BD9,0x0973,
     0x0B59,0x08DA,0x08D9,0x05E9,0x07EC,0x04B0,0x06EF,0x03D2,0x05EA,0x031D,0x031C,0x0238,0x0154,0x00AA,0x8000,0x8000},
    {0x01A5,0x0139,0x6000,0x5000,0x4C00,0xB800,0xBC00,0xC000,0x6000,0x5C00,0x15BA,0x11BB,0x14C2,0x10BD,0x11BC,0x0DC1,
     0x11C0,0x0DC3,0x0DC0,0x09C1,0x0BC4,0x07C1,0x0A00,0x06CD,0x09C2,0x05C1,0x05C0,0x041A,0x0274,0x013A,0x8000,0x8000},
    {0x033D,0x0231,0x7E00,0x5000,0xB400,0xB000,0x4C00,0xB000,0x6000,0x5400,0x1ED6,0x1A31,0x1D14,0x183B,0x1BC2,0x16B2,
     0x1A32,0x15EF,0x15EE,0x1055,0x1334,0x0F2D,0x11F6,0x0C5D,0x1056,0x0AE1,0x0AE0,0x07A2,0x0464,0x0232,0x8000,0x8000},
    {0x0001,0x0001,0x7FFF,0x7FFF,0x0000,0x0000,0x0000,0x8100,0x0000,0x0000,0x1FFF,0x0FFF,0x1005,0x0005,0x0000,0x0000,
     0x1005,0x0005,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x1004,0x1002,0x0004,0x0002,0x8000,0x8000},
    {0x0001,0x0001,0x7FFF,0x7FFF,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x1FFF,0x0FFF,0x1005,0x0005,0x0000,0x0000,
     0x1005,0x0005,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x1004,0x1002,0x0004,0x0002,0x8000,0x8000},
    {0x0017,0x0013,0x70F0,0x4FA8,0xBCE0,0x4510,0xBEF0,0x8500,0x5F80,0x54C0,0x0371,0x02AF,0x02E5,0x01DF,0x02B0,0x01D7,
     0x0358,0x026A,0x01D6,0x011E,0x012D,0x00B1,0x011F,0x0059,0x01A0,0x00E3,0x0058,0x0040,0x0028,0x0014,0x8000,0x8000},
};
enum { R_dAPF1, R_dAPF2, R_vIIR, R_vCOMB1, R_vCOMB2, R_vCOMB3, R_vCOMB4, R_vWALL, R_vAPF1, R_vAPF2, R_mLSAME, R_mRSAME,
       R_mLCOMB1, R_mRCOMB1, R_mLCOMB2, R_mRCOMB2, R_dLSAME, R_dRSAME, R_mLDIFF, R_mRDIFF, R_mLCOMB3, R_mRCOMB3,
       R_mLCOMB4, R_mRCOMB4, R_dLDIFF, R_dRDIFF, R_mLAPF1, R_mRAPF1, R_mLAPF2, R_mRAPF2, R_vLIN, R_vRIN };
#define REV_SIZE 65536u                                /* samples per core (128 KB): the largest preset needs 49184 */
typedef struct {
    int16_t *buf;
    uint32_t pos;
    int mode;                                          /* the preset in use (0 = none) */
    int32_t a[32];                                     /* the preset: addresses in samples, volumes as s16 */
    int32_t inl, inr, half;                            /* the 48 kHz frame waiting for its pair */
    int32_t outl, outr, prevl, prevr;                  /* the last two 24 kHz outputs (interpolated back to 48) */
} Rev;
static Rev rev[2];
static uint64_t st_rev_steps, st_us_voice, st_us_rev, st_us_mix;
int hle_snd_reverb = 1;                                /* 0: no reverb (A/B) */

static void rev_mode(Rev *r, int mode)
{
    if (mode < 0 || mode > 9) mode = 0;
    r->mode = mode;
    for (int i = 0; i < 32; i++) {
        uint16_t v = rev_presets[mode][i];
        int addr = !(i == R_vIIR || (i >= R_vCOMB1 && i <= R_vAPF2) || i >= R_vLIN);
        r->a[i] = addr ? (int32_t)v * 4 : (int16_t)v;
    }
    if (r->buf) memset(r->buf, 0, REV_SIZE * 2u);
    r->pos = 0;
    r->inl = r->inr = r->half = r->outl = r->outr = r->prevl = r->prevr = 0;
}

/* one 24 kHz step: input (Lin, Rin) -> output (before EVOL). Locals throughout: the build has -fno-strict-aliasing,
   so through r-> every 16-bit store would reload the ring pointer, the position and the registers. */
#define RB(x) (buf[(pos + (uint32_t)(x)) & (REV_SIZE - 1u)])
#define MUL(a, b) (((a) * (b)) >> 15)
static inline void rev_core(int16_t *const buf, const uint32_t pos, const int32_t *a, int32_t inl, int32_t inr,
                            int32_t *ol, int32_t *orr)
{
    const int32_t vLIN = a[R_vLIN], vRIN = a[R_vRIN], wall = a[R_vWALL], iir = a[R_vIIR];
    const int32_t mLS = a[R_mLSAME], mRS = a[R_mRSAME], mLD = a[R_mLDIFF], mRD = a[R_mRDIFF];
    const int32_t c1 = a[R_vCOMB1], c2 = a[R_vCOMB2], c3 = a[R_vCOMB3], c4 = a[R_vCOMB4];
    const int32_t ap1 = a[R_vAPF1], ap2 = a[R_vAPF2], d1 = a[R_dAPF1], d2 = a[R_dAPF2];
    const int32_t mLA1 = a[R_mLAPF1], mRA1 = a[R_mRAPF1], mLA2 = a[R_mLAPF2], mRA2 = a[R_mRAPF2];
    int32_t lin = MUL(vLIN, inl), rin = MUL(vRIN, inr);
    int32_t lsp = RB(mLS - 1), rsp = RB(mRS - 1), ldp = RB(mLD - 1), rdp = RB(mRD - 1);
    int32_t dls = RB(a[R_dLSAME]), drs = RB(a[R_dRSAME]), dld = RB(a[R_dLDIFF]), drd = RB(a[R_dRDIFF]);
    int32_t lo = MUL(c1, RB(a[R_mLCOMB1])) + MUL(c2, RB(a[R_mLCOMB2])) + MUL(c3, RB(a[R_mLCOMB3])) + MUL(c4, RB(a[R_mLCOMB4]));
    int32_t ro = MUL(c1, RB(a[R_mRCOMB1])) + MUL(c2, RB(a[R_mRCOMB2])) + MUL(c3, RB(a[R_mRCOMB3])) + MUL(c4, RB(a[R_mRCOMB4]));
    int32_t tl1 = RB(mLA1 - d1), tr1 = RB(mRA1 - d1), tl2 = RB(mLA2 - d2), tr2 = RB(mRA2 - d2);
    /* (the reads above come before every write, as in the step-by-step formula: no address written here is read
       later in the same step except through these values - the presets keep the write and read taps apart) */
    int32_t ls = MUL(lin + MUL(dls, wall) - lsp, iir) + lsp;
    int32_t rs = MUL(rin + MUL(drs, wall) - rsp, iir) + rsp;
    int32_t ld = MUL(lin + MUL(drd, wall) - ldp, iir) + ldp;
    int32_t rd = MUL(rin + MUL(dld, wall) - rdp, iir) + rdp;
    RB(mLS) = (int16_t)sat16(ls);
    RB(mRS) = (int16_t)sat16(rs);
    RB(mLD) = (int16_t)sat16(ld);
    RB(mRD) = (int16_t)sat16(rd);
    lo = sat16(lo - MUL(ap1, tl1)); RB(mLA1) = (int16_t)lo; lo = MUL(lo, ap1) + tl1;
    ro = sat16(ro - MUL(ap1, tr1)); RB(mRA1) = (int16_t)ro; ro = MUL(ro, ap1) + tr1;
    lo = sat16(lo - MUL(ap2, tl2)); RB(mLA2) = (int16_t)lo; lo = MUL(lo, ap2) + tl2;
    ro = sat16(ro - MUL(ap2, tr2)); RB(mRA2) = (int16_t)ro; ro = MUL(ro, ap2) + tr2;
    *ol = sat16(lo);
    *orr = sat16(ro);
}
static void rev_step(Rev *r, int32_t inl, int32_t inr, int32_t *ol, int32_t *orr)
{
    rev_core(r->buf, r->pos, r->a, inl, inr, ol, orr);
    r->pos = (r->pos + 1u) & (REV_SIZE - 1u);
    st_rev_steps++;
}
#undef RB

/* k frames of the core's wet sum (interleaved) -> its reverb output x EVOL, added into out (interleaved) */
static void rev_run(Rev *r, const int32_t *wet, int32_t *out, unsigned k, int32_t evl, int32_t evr)
{
    for (unsigned s = 0; s < k; s++) {
        int32_t wl = sat16(wet[2 * s]), wr = sat16(wet[2 * s + 1]);
        if (r->half) {
            r->prevl = r->outl, r->prevr = r->outr;
            rev_step(r, (r->inl + wl) >> 1, (r->inr + wr) >> 1, &r->outl, &r->outr);
            out[2 * s] += MUL(r->outl, evl);           /* the step's own output */
            out[2 * s + 1] += MUL(r->outr, evr);
        } else {
            r->inl = wl, r->inr = wr;                  /* between the last two outputs */
            out[2 * s] += MUL((r->prevl + r->outl) >> 1, evl);
            out[2 * s + 1] += MUL((r->prevr + r->outr) >> 1, evr);
        }
        r->half ^= 1;
    }
}

/* x_sndrevq 1 (A2): rev_run with the ring position and the 24 kHz state in locals (through r-> each output store
   reloads them: -fno-strict-aliasing), and the next lines of the 24 taps prefetched once per 16 steps (a tap moves one
   sample a step: a new 32-byte line every 16; the rings are 128 KB each, beyond L1). The same arithmetic (rev_core). */
static int snd_revq;
static const uint8_t rev_taps[24] = {R_mLSAME, R_mRSAME, R_mLDIFF, R_mRDIFF, R_dLSAME, R_dRSAME, R_dLDIFF, R_dRDIFF,
                                     R_mLCOMB1, R_mLCOMB2, R_mLCOMB3, R_mLCOMB4, R_mRCOMB1, R_mRCOMB2, R_mRCOMB3,
                                     R_mRCOMB4, R_mLAPF1, R_mRAPF1, R_mLAPF2, R_mRAPF2, R_mLAPF1, R_mRAPF1, R_mLAPF2,
                                     R_mRAPF2};
static void rev_run_q(Rev *r, const int32_t *wet, int32_t *out, unsigned k, int32_t evl, int32_t evr)
{
    int16_t *const buf = r->buf;
    const int32_t *a = r->a;
    uint32_t pos = r->pos, steps = 0;
    int32_t inl = r->inl, inr = r->inr, outl = r->outl, outr = r->outr, prevl = r->prevl, prevr = r->prevr;
    int half = r->half;
    for (unsigned s = 0; s < k; s++) {
        int32_t wl = sat16(wet[2 * s]), wr = sat16(wet[2 * s + 1]);
        if (half) {
            prevl = outl, prevr = outr;
            if (!(pos & 15u))                           /* (the lines the taps reach 16..31 steps ahead) */
                for (int t = 0; t < 24; t++) {
                    int32_t o = a[rev_taps[t]] - (t >= 20 ? a[t < 22 ? R_dAPF1 : R_dAPF2] : 0) - (t < 4 ? 1 : 0);
                    __builtin_prefetch(&buf[(pos + 16u + (uint32_t)o) & (REV_SIZE - 1u)]);
                }
            rev_core(buf, pos, a, (inl + wl) >> 1, (inr + wr) >> 1, &outl, &outr);
            pos = (pos + 1u) & (REV_SIZE - 1u);
            steps++;
            out[2 * s] += MUL(outl, evl);
            out[2 * s + 1] += MUL(outr, evr);
        } else {
            inl = wl, inr = wr;
            out[2 * s] += MUL((prevl + outl) >> 1, evl);
            out[2 * s + 1] += MUL((prevr + outr) >> 1, evr);
        }
        half ^= 1;
    }
    r->pos = pos, r->half = half, r->inl = inl, r->inr = inr, r->outl = outl, r->outr = outr, r->prevl = prevl,
    r->prevr = prevr;
    st_rev_steps += steps;
}

static void render(unsigned k)
{
    uint64_t t0 = hle_plat_pace_now_us(), t_rev = 0, c0 = 0, c1 = 0, c_rev = 0;
    if (snd_prof && plat.cpu_us) c0 = plat.cpu_us();
    memset(acc, 0, sizeof acc);
    for (unsigned c = 0; c < 2; c++) {
        uint32_t ml = cr(c, SND_CR_VMIXL), mr = cr(c, SND_CR_VMIXR), el = cr(c, SND_CR_VMIXEL), er = cr(c, SND_CR_VMIXER);
        for (unsigned n = 0; n < 24; n++) {
            MVoice *x = &mv[c * 24 + n];
            if (!x->on) continue;
            voice_render(x, k, acc[c][0], acc[c][1], ml >> n & 1, mr >> n & 1, el >> n & 1, er >> n & 1);
        }
    }
    /* each core (PCSX2's V_Core::Mix order): dry = voices x MMIX SndDry (+ core 1: core 0's output x ExtDry x AVOL);
       wet = voices x MMIX SndWet (+ core 1: core 0's output x ExtWet x AVOL) -> reverb x EVOL (core attribute effect
       enable, a preset chosen); out = (dry + reverb) x MVOL. Core 0's output feeds core 1, core 1's is heard. */
    uint64_t t1 = hle_plat_pace_now_us();
    st_us_voice += t1 - t0;
    if (c0) { c1 = plat.cpu_us(); st_cpu_voice += c1 - c0; }
    int32_t *o0 = acc[0][0], *o1 = acc[1][0];          /* (the dry sums become the cores' outputs in place) */
    for (unsigned c = 0; c < 2; c++) {
        uint32_t mm = cr(c, SND_CR_MMIX);
        int sdl = mm >> 11 & 1, sdr = mm >> 10 & 1, swl = mm >> 9 & 1, swr = mm >> 8 & 1;
        int exdl = mm >> 3 & 1, exdr = mm >> 2 & 1, exwl = mm >> 1 & 1, exwr = mm & 1;
        int32_t *dry = acc[c][0], *wet = acc[c][1];
        int32_t xvl = (int16_t)cr(c, SND_CR_AVOLL), xvr = (int16_t)cr(c, SND_CR_AVOLR);   /* (AVOL: Ext, BVOL: input) */
        if (snd_simd & 2) {
            const v4i dm = vmask(sdl | sdr << 1), wm = vmask(swl | swr << 1), edm = vmask(exdl | exdr << 1),
                      ewm = vmask(exwl | exwr << 1), xv = {xvl, xvr, xvl, xvr};
            for (unsigned i = 0; i < 2 * k; i += 4) {
                v4iu *dp = (v4iu *)(void *)(dry + i), *wp = (v4iu *)(void *)(wet + i);
                v4i dv = vsat16(*dp) & dm, wv = vsat16(*wp) & wm;
                if (c == 1) {
                    v4i e = (*(const v4iu *)(const void *)(o0 + i) * xv) >> 15;
                    dv += e & edm;
                    wv += e & ewm;
                }
                *dp = dv;
                *wp = wv;
            }
        } else
        for (unsigned s = 0; s < k; s++) {
            int32_t dl = sdl ? sat16(dry[2 * s]) : 0, dr = sdr ? sat16(dry[2 * s + 1]) : 0;
            int32_t wl = swl ? sat16(wet[2 * s]) : 0, wr = swr ? sat16(wet[2 * s + 1]) : 0;
            if (c == 1) {                              /* Ext: core 0's output */
                int32_t el = MUL(o0[2 * s], xvl), er = MUL(o0[2 * s + 1], xvr);
                if (exdl) dl += el;
                if (exdr) dr += er;
                if (exwl) wl += el;
                if (exwr) wr += er;
            }
            dry[2 * s] = dl, dry[2 * s + 1] = dr;
            wet[2 * s] = wl, wet[2 * s + 1] = wr;
        }
        Rev *r = &rev[c];
        int mode = (int)cr(c, SND_CR_FXMODE) & 0xFF;
        if (mode != r->mode) rev_mode(r, mode);
        int32_t evl = (int16_t)cr(c, SND_CR_EVOLL), evr = (int16_t)cr(c, SND_CR_EVOLR);
        if (hle_snd_reverb && r->buf && r->mode && cr(c, SND_CR_FXON) && (evl || evr)) {
            uint64_t r0 = hle_plat_pace_now_us(), cr0 = c0 ? plat.cpu_us() : 0;
            if (snd_revq) rev_run_q(r, wet, dry, k, evl, evr);
            else rev_run(r, wet, dry, k, evl, evr);
            t_rev += hle_plat_pace_now_us() - r0;
            if (c0) c_rev += plat.cpu_us() - cr0;
        }
        uint16_t mrl = (uint16_t)cr(c, SND_CR_MVOLL), mrr = (uint16_t)cr(c, SND_CR_MVOLR);
        if (!(mrl & 0x8000)) mvol_lvl[c][0] = vol_fixed(mrl);
        if (!(mrr & 0x8000)) mvol_lvl[c][1] = vol_fixed(mrr);
        int32_t ml = mvol_lvl[c][0], mr = mvol_lvl[c][1];
        if (snd_simd & 2) {
            const v4i mv4 = {ml, mr, ml, mr};
            for (unsigned i = 0; i < 2 * k; i += 4) {
                v4iu *dp = (v4iu *)(void *)(dry + i);
                *dp = (vsat16(*dp) * mv4) >> 15;
            }
        } else
        for (unsigned s = 0; s < k; s++) {
            dry[2 * s] = MUL(sat16(dry[2 * s]), ml);
            dry[2 * s + 1] = MUL(sat16(dry[2 * s + 1]), mr);
        }
    }
    if (snd_simd & 2) {
        v4i clipn = {0, 0, 0, 0}, peak = {0, 0, 0, 0};
        const v4i lane = {0, 1, 2, 3};
        for (unsigned i = 0; i < 2 * k; i += 4) {
            v4i x = *(const v4iu *)(const void *)(o1 + i);
            if (2 * k - i < 4) x &= lane < (int32_t)(2 * k - i);      /* (the padding past the last frame counts nothing) */
            v4i bad = (x > 32767) | (x < -32768);
            clipn += (bad | __builtin_shufflevector(bad, bad, 1, 0, 3, 2)) & 1;   /* a frame once, in its left lane */
            v4i sx = vsat16(x), neg = sx < 0, ax = (neg & -sx) | (~neg & sx), gt = ax > peak;
            peak = (gt & ax) | (~gt & peak);
            *(v4hu *)(void *)(outbuf + i) = __builtin_convertvector(sx, v4h);
        }
        st_clip += (uint64_t)(clipn[0] + clipn[2]);
        for (int q = 0; q < 4; q++) if (peak[q] > st_peak) st_peak = peak[q];
    } else
    for (unsigned s = 0; s < k; s++) {
        int32_t l = o1[2 * s], r = o1[2 * s + 1];
        if (l > 32767 || l < -32768 || r > 32767 || r < -32768) st_clip++;
        l = sat16(l);
        r = sat16(r);
        int32_t al = l < 0 ? -l : l, ar = r < 0 ? -r : r;
        if (al > st_peak) st_peak = al;
        if (ar > st_peak) st_peak = ar;
        outbuf[2 * s] = (int16_t)l;
        outbuf[2 * s + 1] = (int16_t)r;
    }
    if (snd_sum) {                                     /* x_sndsum: the output's FNV-1a over its 32-bit frames, logged every
                                                          10 s of sound (equal runs print equal lines) */
        const uint32_t *o = (const uint32_t *)(const void *)outbuf;
        uint32_t h = sum_hash;
        for (unsigned s = 0; s < k; s++) h = (h ^ o[s]) * 16777619u;
        sum_hash = h;
        if ((st_frames + k) / 480000u != st_frames / 480000u)
            LOG("SND sum: %llu frames %08x\n", (unsigned long long)(st_frames + k), (unsigned)h);
    }
    st_frames += k;
    st_us_rev += t_rev;
    st_us_mix += hle_plat_pace_now_us() - t1 - t_rev;
    if (c0) { st_cpu_rev += c_rev; st_cpu_mix += plat.cpu_us() - c1 - c_rev; }
    if (plat.out) plat.out(outbuf, k);
}
#undef MUL

unsigned hle_snd_pump(void)
{
    if (!LOAD_ACQ(&hle_snd_on)) return 0;            /* (the platform's thread may start before the IOP) */
    unsigned frames = 0;
    uint32_t rd = c_rd, wr = LOAD_ACQ(&c_wr);
    while (rd != wr) {
        uint32_t k = (rd & (CMD_CAP - 1u)) * 2u, w0 = cmd[k], w1 = cmd[k + 1];
        uint32_t op = w0 & 0xFFu, a = (w0 >> 8) & 0xFFu, b = w0 >> 16;
        switch (op) {
        case C_PARAM: set_param(a, b, (uint16_t)w1); break;
        case C_ADDR:
            if (b == 0) mv[a].ssa = w1 & ~15u;
            else { mv[a].lsa = w1 & ~15u; mv[a].lsa_set = 1; }
            break;
        case C_KEYON: key_on(a, w1); break;
        case C_KEYOFF: key_off(a, w1); break;
        case C_CREG: creg[a][b] = w1; break;
        case C_RAMW: {
            uint32_t n = w0 >> 8, o = d_rd & (DATA_CAP - 1u), m = DATA_CAP - o < n ? DATA_CAP - o : n;
            if (w1 <= ram_mask && n <= ram_mask + 1u - w1) {
                memcpy(ram + w1, dring + o, m);
                if (m < n) memcpy(ram + w1 + m, dring, n - m);
            }
            STORE_REL(&d_rd, d_rd + n);
            break;
        }
        case C_RUN:
            for (uint32_t n = w1; n;) {
                unsigned m = n > BLK ? BLK : n;
                render(m);
                n -= m;
                frames += m;
                STORE_REL(&smp_done, smp_done + m);
            }
            break;
        default: break;
        }
        rd++;
        STORE_REL(&c_rd, rd);
        if (rd == wr) wr = LOAD_ACQ(&c_wr);
    }
    return frames;
}

/* host: PS2RC_SND_WAV=<file> - the mix as a 48 kHz stereo WAV (header rewritten every 10 s and at the end) */
#include <stdio.h>
static FILE *wav;
static uint64_t wav_frames, wav_hdr_at;
static void wav_header(void)
{
    uint32_t data = (uint32_t)(wav_frames * 4u), riff = data + 36u, rate = 48000u, brate = 48000u * 4u, fmt = 16u;
    uint16_t pcm = 1, ch = 2, align = 4, bits = 16;
    long here = ftell(wav);
    fseek(wav, 0, SEEK_SET);
    fwrite("RIFF", 1, 4, wav); fwrite(&riff, 4, 1, wav); fwrite("WAVEfmt ", 1, 8, wav); fwrite(&fmt, 4, 1, wav);
    fwrite(&pcm, 2, 1, wav); fwrite(&ch, 2, 1, wav); fwrite(&rate, 4, 1, wav); fwrite(&brate, 4, 1, wav);
    fwrite(&align, 2, 1, wav); fwrite(&bits, 2, 1, wav); fwrite("data", 1, 4, wav); fwrite(&data, 4, 1, wav);
    if (here > 44) fseek(wav, here, SEEK_SET);
    fflush(wav);
}
static void wav_out(const int16_t *s, unsigned n)
{
    fwrite(s, 4, n, wav);
    wav_frames += n;
    if (wav_frames - wav_hdr_at >= 480000u) { wav_hdr_at = wav_frames; wav_header(); }
}

int hle_snd_init(uint8_t *spu_ram, uint32_t ram_size)
{
    const char *wf = getenv("PS2RC_SND_WAV");
    if (hle_snd_opt < 0) {
        const char *e = getenv("PS2RC_SND");
        hle_snd_opt = e ? atoi(e) : wf && *wf ? 1 : 0;
    }
    if (hle_snd_opt <= 0) return 0;
    if (!plat.out && wf && *wf) {
        wav = fopen(wf, "wb");
        if (wav) { wav_header(); plat.out = wav_out; }
        LOG("SND: the mix to %s (%s)\n", wf, wav ? "open" : "FAILED");
    }
    cmd = malloc(CMD_CAP * 8u);
    dring = malloc(DATA_CAP);
    ram = calloc(1, ram_size);                          /* the mixer's SPU RAM (the model's starts zeroed too) */
    if (!cmd || !dring || !ram) {
        LOG("SND: no memory for the mixer (%u KB): off\n", (CMD_CAP * 8u + DATA_CAP + ram_size) >> 10);
        free(cmd); free(dring); free(ram);
        cmd = NULL, dring = NULL, ram = NULL;
        return 0;
    }
    snd_simd = hle_x_opt("sndsimd", 0);                 /* read once: a run's switches do not change */
#ifdef HLE_VITA
    snd_cull = hle_x_opt("sndcull", 1);                 /* (Vita default 1 since 2026-11-17, batch 2: exact - host WAVs byte-identical; core mix -12 %) */
#else
    snd_cull = hle_x_opt("sndcull", 0);
#endif
    snd_sum = hle_x_opt("sndsum", 0);
    snd_prof = hle_x_opt("sndprof", 0);
#ifdef HLE_VITA                                         /* (Vita defaults 1 since 2026-11-20, batch 6 A1 / A2: exact - host SND sums,
                                                           RAMHASH / vtime identical; device g9 mixer CPU -13 %; batch rounds g13 +0.5 pt) */
    snd_span = hle_x_opt("sndspan", 1);
    snd_revq = hle_x_opt("sndrevq", 1);
#else
    snd_span = hle_x_opt("sndspan", 0);
    snd_revq = hle_x_opt("sndrevq", 0);
#endif
    src_ram = spu_ram;
    memcpy(ram, spu_ram, ram_size);
    ram_mask = ram_size - 1u;
    {
        const char *e = getenv("PS2RC_SND_REVERB");
        if (e) hle_snd_reverb = atoi(e);
    }
    for (int c = 0; c < 2 && hle_snd_reverb; c++) {
        rev[c].buf = calloc(REV_SIZE, 2);
        if (!rev[c].buf) LOG("SND: no memory for core %d's reverb: dry\n", c);
    }
    memset(mv, 0, sizeof mv);
    for (int i = 0; i < 48; i++) { mv[i].phase = 4; mv[i].bpos = 28; }
    for (int c = 0; c < 2; c++) mvol_lvl[c][0] = mvol_lvl[c][1] = vol_fixed(0x3FFF);
    STORE_REL(&hle_snd_on, 1);
    LOG("SND: mixer on (%s), command ring %u KB\n", plat.kick ? "mixer thread" : "synchronous", CMD_CAP * 8u >> 10);
    return 1;
}

uint32_t hle_snd_backlog(void) { return LOAD_ACQ(&smp_pushed) - LOAD_ACQ(&smp_done); }

void hle_snd_voice_state(unsigned i, int *on, int *phase, int32_t *env, uint32_t *nax)
{
    MVoice *x = &mv[i % 48];
    *on = x->on, *phase = x->phase, *env = x->env, *nax = x->nax;
}

void hle_snd_report(void)
{
    if (!hle_snd_on) return;
    if (wav) { wav_header(); fclose(wav); wav = NULL; plat.out = NULL; }
    LOG("SND: %llu frames (%.1f s) mixed, %.2f voices sounding on average, %llu blocks decoded, peak %d, %llu clipped "
        "frames; %llu commands, %llu runs, ring-full waits %llu, SPU RAM writes %llu (%llu KB, data-ring waits %llu), "
        "spins %llu\n",
        (unsigned long long)st_frames, st_frames / 48000.0, st_frames ? (double)st_voice_ticks / (double)st_frames : 0.0,
        (unsigned long long)st_blocks, (int)st_peak, (unsigned long long)st_clip, (unsigned long long)st_cmds,
        (unsigned long long)st_runs, (unsigned long long)st_full_waits, (unsigned long long)st_ramw,
        (unsigned long long)(st_ramw_bytes >> 10), (unsigned long long)st_data_waits, (unsigned long long)st_wait_spins);
    if (snd_sum) LOG("SND sum: final, %llu frames %08x\n", (unsigned long long)st_frames, (unsigned)sum_hash);
    LOG("SND: mixer time (wall, us per 1000 frames): voices %.0f, reverb %.0f, core mix %.0f\n",
        st_frames ? st_us_voice * 1000.0 / st_frames : 0.0, st_frames ? st_us_rev * 1000.0 / st_frames : 0.0,
        st_frames ? st_us_mix * 1000.0 / st_frames : 0.0);
    LOG("SND: span ticks %llu in %llu spans, no mix mask %llu, inaudible (ENVX x VOL < 1 LSB) %llu\n",
        (unsigned long long)st_span, (unsigned long long)st_spans, (unsigned long long)st_nomask, (unsigned long long)st_tiny);
    LOG("SND: x_sndsimd %d, x_sndcull %d: %llu span ticks in the vector loop, %llu culled; span ticks by pitch <= 0x1000 / "
        "0x2000 / 0x3000 / above: %llu / %llu / %llu / %llu\n", snd_simd, snd_cull, (unsigned long long)st_vec,
        (unsigned long long)st_culled, (unsigned long long)st_pb[0], (unsigned long long)st_pb[1],
        (unsigned long long)st_pb[2], (unsigned long long)st_pb[3]);
    if (snd_prof) {
        static const char *cn[3] = {"envelope step", "block fetch", "block end"};
        for (int c = 0; c < 3; c++)
            LOG("SND prof: spans ended by %s: %llu span ticks; by length 0 / 1-3 / 4-7 / 8-15 / 16-27 / 28+: %llu / %llu / "
                "%llu / %llu / %llu / %llu\n", cn[c], (unsigned long long)st_pspant[c], (unsigned long long)st_pspan[c][0],
                (unsigned long long)st_pspan[c][1], (unsigned long long)st_pspan[c][2], (unsigned long long)st_pspan[c][3],
                (unsigned long long)st_pspan[c][4], (unsigned long long)st_pspan[c][5]);
        for (int p = 0; p < 5; p++)
            LOG("SND prof: spans in phase %d (4 = off) by step period 1 / 2-3 / 4-7 / 8-15 / 16-63 / 64+: %llu / %llu / %llu / "
                "%llu / %llu / %llu\n", p, (unsigned long long)st_penv[p][0], (unsigned long long)st_penv[p][1],
                (unsigned long long)st_penv[p][2], (unsigned long long)st_penv[p][3], (unsigned long long)st_penv[p][4],
                (unsigned long long)st_penv[p][5]);
        LOG("SND prof: x_sndspan %d: %llu envelope steps taken inside spans\n", snd_span, (unsigned long long)st_pstep);
        LOG("SND prof: sweep-path samples %llu; mixer CPU (run clock, us per 1000 frames): voices %.0f, reverb %.0f, core mix "
            "%.0f%s\n", (unsigned long long)st_psweep, st_frames ? st_cpu_voice * 1000.0 / st_frames : 0.0,
            st_frames ? st_cpu_rev * 1000.0 / st_frames : 0.0, st_frames ? st_cpu_mix * 1000.0 / st_frames : 0.0,
            plat.cpu_us ? "" : " (no run clock on this platform)");
    }
    LOG("SND: voice ticks %llu, silent (ENVX 0) %llu; reverb %s, %llu steps (24 kHz), presets c0 %d c1 %d\n",
        (unsigned long long)st_voice_ticks, (unsigned long long)st_silent, hle_snd_reverb ? "on" : "off",
        (unsigned long long)st_rev_steps, rev[0].mode, rev[1].mode);
    LOG("SND: core registers c0 MMIX %x MVOL %x/%x EVOL %x/%x VMIX %06x/%06x E %06x/%06x FX %u mode %u | c1 MMIX %x "
        "MVOL %x/%x EVOL %x/%x AVOL %x/%x BVOL %x/%x VMIX %06x/%06x E %06x/%06x FX %u mode %u; PMON %x/%x NON %x/%x\n",
        creg[0][SND_CR_MMIX], creg[0][SND_CR_MVOLL], creg[0][SND_CR_MVOLR], creg[0][SND_CR_EVOLL], creg[0][SND_CR_EVOLR],
        creg[0][SND_CR_VMIXL], creg[0][SND_CR_VMIXR], creg[0][SND_CR_VMIXEL], creg[0][SND_CR_VMIXER],
        creg[0][SND_CR_FXON], creg[0][SND_CR_FXMODE], creg[1][SND_CR_MMIX], creg[1][SND_CR_MVOLL],
        creg[1][SND_CR_MVOLR], creg[1][SND_CR_EVOLL], creg[1][SND_CR_EVOLR], creg[1][SND_CR_AVOLL],
        creg[1][SND_CR_AVOLR], creg[1][SND_CR_BVOLL], creg[1][SND_CR_BVOLR], creg[1][SND_CR_VMIXL],
        creg[1][SND_CR_VMIXR], creg[1][SND_CR_VMIXEL], creg[1][SND_CR_VMIXER], creg[1][SND_CR_FXON],
        creg[1][SND_CR_FXMODE], creg[0][SND_CR_PMON], creg[1][SND_CR_PMON], creg[0][SND_CR_NON], creg[1][SND_CR_NON]);
}
