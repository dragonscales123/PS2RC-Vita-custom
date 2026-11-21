/* hle_spu2.c - an SPU2 voice model for the IOP runtime's libsd back-end (IopSdOps): 48 voices (2 cores x 24) play
 * PS-ADPCM from SPU RAM at their pitch, with the loop flags of the blocks, ADSR envelopes, ENVX and NAX that report
 * the playback state, the IRQ address checked on voice fetches and DMA writes, and a stereo mix (48 kHz) for the
 * platform. Time is the embedding's: hle_spu2_run(n) plays n samples (called with the IOP clock).
 * Not modelled: reverb, noise, pitch modulation, the cores' input (AutoDMA) streams, gaussian interpolation (linear
 * here), volume sweeps (a sweep register plays at its start level). */
#include <stdint.h>
#ifdef HLE_VITA                                         /* batch 9 lane S: Vita default 1 since 2026-11-21 (exact; device IOP step -0.22..-0.27 ms/vb) */
#define HLE_X_VDEF 1
#else
#define HLE_X_VDEF 0
#endif
#include <string.h>
#include "hle_spu2.h"
#include "hle_snd.h"                                 /* the mixer: every input of the model, in order */
#include "hle_fast.h"                                /* x_spuskip */

typedef struct {
    uint16_t voll, volr, pitch, adsr1, adsr2;
    uint32_t ssa, lsa, nax;                        /* byte addresses in SPU RAM */
    int lsa_set;                                   /* LSAX written by software since the key on */
    int on;                                        /* playing */
    int phase;                                     /* envelope: 0 attack, 1 decay, 2 sustain, 3 release, 4 off */
    int32_t env;                                   /* 0..0x7FFF */
    uint32_t env_cnt;
    uint32_t frac;                                 /* 12-bit position fraction */
    int16_t buf[28];                               /* the decoded block */
    int bpos;                                      /* next sample of buf; 28 = fetch the block at nax */
    int32_t s1, s2;                                /* ADPCM history */
    int16_t cur, prev;                             /* for the linear interpolation */
} Voice;

static Voice v[48];
static void catch_up(unsigned i);                  /* x_spulazy (below) */
void hle_spu2_sync(void);
static uint8_t *ram;
static uint32_t ram_size;
static uint32_t irq_addr;
static int irq_on, irq_hit;
static uint32_t endx[2];
uint64_t hle_spu2_stats[4];                        /* samples played, blocks fetched, IRQs, key ons */

static const int32_t f0[5] = {0, 60, 115, 98, 122}, f1[5] = {0, 0, -52, -55, -60};

static void check_irq(uint32_t a, uint32_t n)
{
    if (irq_on && !irq_hit && irq_addr >= a && irq_addr < a + n) irq_hit = 1;
}

/* x_spuskip 1 (default 0): run_event's windows run over plain blocks. A block whose flag byte has neither the loop end
   (bit 0) nor the loop start (bit 2) changes nothing at its fetch but nax (+16), bpos (0) and the fetch count; a bitmap
   of the other ("marked") blocks, kept by every SPU RAM write (hle_spu2_dma_done, libsd's only writer), lets a window
   end at the next marked block (or at the IRQ address's block while an IRQ is armed) instead of at every fetch */
#define SKIP_MAXRAM (2u << 20)
static int skip_on;
static uint32_t skip_map[SKIP_MAXRAM / 16 / 32];   /* bit = the block's flags have bit 0 or 2 */
uint64_t hle_spu2_skipstats[2];                    /* windows extended, plain blocks skipped inside them */

static void skip_mark(uint32_t addr, uint32_t size)
{
    if (!skip_on || !size) return;
    uint32_t b0 = (addr & (ram_size - 1)) >> 4, nb = ((addr & 15u) + size + 15u) >> 4, tot = ram_size >> 4;
    if (nb > tot) nb = tot;
    for (uint32_t k = 0, b = b0; k < nb; k++, b = b + 1 == tot ? 0 : b + 1) {
        uint32_t bit = 1u << (b & 31);
        if (ram[b * 16 + 1] & 5) skip_map[b >> 5] |= bit;
        else skip_map[b >> 5] &= ~bit;
    }
}

/* plain blocks from byte address a (masked, 16-aligned) on, at most `max` (wrapping at the end of SPU RAM) */
static uint32_t skip_plain(uint32_t a, uint32_t max)
{
    uint32_t tot = ram_size >> 4, b = a >> 4, n = 0;
    uint32_t irqb = irq_on && !irq_hit ? (irq_addr & (ram_size - 1)) >> 4 : 0xFFFFFFFFu;
    while (n < max) {
        uint32_t w = skip_map[b >> 5] >> (b & 31);  /* the marked bits from b to the end of its word */
        uint32_t left = 32 - (b & 31);
        uint32_t run = w ? (uint32_t)__builtin_ctz(w) : left;
        if (run > left) run = left;
        if (irqb != 0xFFFFFFFFu && irqb >= b && irqb < b + run) run = irqb - b;
        if (run > max - n) run = max - n;
        n += run;
        if (run < left || n >= max) break;
        b += run;
        if (b >= tot) b = 0;
    }
    return n;
}

static void fetch(Voice *x, int idx)
{
    uint32_t a = x->nax & (ram_size - 1) & ~15u;
    const uint8_t *b = ram + a;
    check_irq(a, 16);
    int shift = b[0] & 15, filt = (b[0] >> 4) & 7, flags = b[1];
    if (shift > 12) shift = 9;
    if (filt > 4) filt = 4;
    if ((flags & 4) && !x->lsa_set) x->lsa = a;                      /* loop start */
    for (int i = 0; i < 28; i++) {
        int nib = (b[2 + i / 2] >> ((i & 1) * 4)) & 15;
        int32_t s = (int32_t)((int16_t)(nib << 12)) >> shift;
        s += (x->s1 * f0[filt] + x->s2 * f1[filt] + 32) >> 6;
        if (s > 32767) s = 32767;
        if (s < -32768) s = -32768;
        x->s2 = x->s1;
        x->s1 = s;
        x->buf[i] = (int16_t)s;
    }
    x->bpos = 0;
    hle_spu2_stats[1]++;
    if (flags & 1) {                                                 /* loop end */
        endx[idx / 24] |= 1u << (idx % 24);
        if (flags & 2) x->nax = x->lsa;                              /* repeat */
        else {
            x->nax = a + 16;
            x->phase = 3;                                            /* one-shot end: released at once */
            x->env = 0;
            x->on = 0;
        }
    } else {
        x->nax = a + 16;
    }
}

/* fetch() without the decode, for a run with no mix (hle_spu2_run(n, NULL)): the block's flags, the loop points, ENDX,
   the IRQ check and the stats as fetch(); buf, the ADPCM history and cur / prev are left as they were (only a mix reads
   them) */
static void fetch_nodecode(Voice *x, int idx)
{
    uint32_t a = x->nax & (ram_size - 1) & ~15u;
    const uint8_t *b = ram + a;
    check_irq(a, 16);
    int flags = b[1];
    if ((flags & 4) && !x->lsa_set) x->lsa = a;
    x->bpos = 0;
    hle_spu2_stats[1]++;
    if (flags & 1) {
        endx[idx / 24] |= 1u << (idx % 24);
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

/* the PS1 / PS2 envelope step for rate r (0..127): returns the step, sets the cycle count */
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

static void envelope(Voice *x)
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

static int32_t vol(uint16_t r)
{
    if (r & 0x8000) return 0x3FFF;                                   /* sweep: its start level (approximation) */
    return (int32_t)((int16_t)(r << 1)) >> 1 << 1;                   /* fixed: 15-bit signed, x2 */
}

void hle_spu2_init(uint8_t *spu_ram, uint32_t size)
{
    ram = spu_ram;
    ram_size = size;
    memset(v, 0, sizeof v);
    for (int i = 0; i < 48; i++) { v[i].phase = 4; v[i].bpos = 28; }
    skip_on = hle_x_opt("spuskip", HLE_X_VDEF) > 0 && size >= 512 && size <= SKIP_MAXRAM && !(size & (size - 1));
    if (skip_on) skip_mark(0, size);
}

void hle_spu2_set_param(void *u, unsigned voice, unsigned param, uint16_t value)
{
    (void)u;
    if (voice >= 48) return;
    if (hle_snd_on) hle_snd_param(voice, param, value);
    if (param >= 2) catch_up(voice);               /* (the volumes are read by a mix only) */
    Voice *x = &v[voice];
    switch (param) {
    case 0: x->voll = value; break;
    case 1: x->volr = value; break;
    case 2: x->pitch = value; break;
    case 3: x->adsr1 = value; break;
    case 4: x->adsr2 = value; break;
    default: break;
    }
}

void hle_spu2_set_addr(void *u, unsigned voice, unsigned which, uint32_t addr)
{
    (void)u;
    if (voice >= 48) return;
    if (hle_snd_on) hle_snd_addr(voice, which, addr);
    catch_up(voice);
    if (which == 0) v[voice].ssa = addr & ~15u;
    else { v[voice].lsa = addr & ~15u; v[voice].lsa_set = 1; }
}

uint16_t hle_spu2_get_envx(void *u, unsigned voice)
{
    (void)u;
    if (voice >= 48) return 0;
    catch_up(voice);
    return (uint16_t)v[voice].env;
}
uint32_t hle_spu2_get_nax(void *u, unsigned voice)
{
    (void)u;
    if (voice >= 48) return 0;
    catch_up(voice);
    return v[voice].nax;
}

void hle_spu2_key_on(void *u, unsigned core, uint32_t mask)
{
    (void)u;
    if (hle_snd_on) hle_snd_key(core, mask, 1);
    for (int i = 0; i < 24; i++)
        if (mask & (1u << i)) {
            catch_up(core * 24 + i);
            Voice *x = &v[core * 24 + i];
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
            endx[core] &= ~(1u << i);
            hle_spu2_stats[3]++;
        }
}

void hle_spu2_key_off(void *u, unsigned core, uint32_t mask)
{
    (void)u;
    if (hle_snd_on) hle_snd_key(core, mask, 0);
    for (int i = 0; i < 24; i++) {
        if (mask & (1u << i)) catch_up(core * 24 + i);
        if (mask & (1u << i) && v[core * 24 + i].phase < 3) v[core * 24 + i].phase = 3;
    }
}

uint64_t hle_spu2_irq_sets;
uint32_t hle_spu2_irq_log[16][2];
void hle_spu2_set_irq(void *u, uint32_t addr, int enable)
{
    (void)u;
    if (hle_spu2_irq_sets < 16) { hle_spu2_irq_log[hle_spu2_irq_sets][0] = addr; hle_spu2_irq_log[hle_spu2_irq_sets][1] = (uint32_t)enable; }
    hle_spu2_irq_sets++;
    hle_spu2_sync();
    irq_addr = addr;
    irq_on = enable;
    if (!enable) irq_hit = 0;
}

/* SPU RAM is about to be written: the voices play what they fetch before it */
void hle_spu2_dma_begin(void *u, uint32_t addr, uint32_t size)
{
    (void)u; (void)addr; (void)size;
    hle_spu2_sync();
}

void hle_spu2_dma_done(void *u, uint32_t addr, uint32_t size)
{
    (void)u;
    check_irq(addr, size);
    skip_mark(addr, size);
}

uint32_t hle_spu2_endx(unsigned core)
{
    hle_spu2_sync();
    return endx[core & 1];
}

/* hle_spu2_run(n, NULL) (no mix) voice by voice: the voices do not interact within a run (the IRQ is one flag, ENDX
   one bit per voice), so each one's n samples in a row leave the same state as the sample-major loop; per sample the
   position step, the block fetches (fetch_nodecode) and the envelope as envelope() - its step and cycle count taken
   again only when the phase or the level changed (env_step reads nothing else that changes within a run) */
static void run_nomix(unsigned n)
{
    for (int i = 0; i < 48; i++) {
        Voice *x = &v[i];
        if (!x->on) continue;
        uint32_t pitch = x->pitch > 0x3FFF ? 0x3FFF : x->pitch;
        int ph = -1, rate = 0, dec = 0, expo = 0;
        int32_t lev = -1, step = 0;
        uint32_t cycles = 0;
        for (unsigned k = 0; k < n && x->on; k++) {
            x->frac += pitch;
            while (x->frac >= 0x1000 && x->on) {
                x->frac -= 0x1000;
                if (x->bpos >= 28) fetch_nodecode(x, i);
                x->bpos++;
            }
            if (x->phase != ph || x->env != lev) {
                ph = x->phase;
                lev = x->env;
                switch (ph) {
                case 0: rate = (x->adsr1 >> 8) & 0x7F; dec = 0; expo = x->adsr1 >> 15; break;
                case 1: rate = ((x->adsr1 >> 4) & 15) * 4; dec = 1; expo = 1; break;
                case 2: rate = (x->adsr2 >> 6) & 0x7F; dec = (x->adsr2 >> 14) & 1; expo = x->adsr2 >> 15; break;
                case 3: rate = (x->adsr2 & 31) * 4; dec = 1; expo = (x->adsr2 >> 5) & 1; break;
                default: rate = -1; break;
                }
                if (rate >= 0) step = env_step(rate, dec, expo, x->env, &cycles);
            }
            if (rate < 0) continue;
            if (++x->env_cnt < cycles) continue;
            x->env_cnt = 0;
            x->env += step;
            if (x->env > 0x7FFF) x->env = 0x7FFF;
            if (x->env < 0) x->env = 0;
            if (x->phase == 0 && x->env >= 0x7FFF) x->phase = 1;
            else if (x->phase == 1 && x->env <= (int32_t)(((x->adsr1 & 15) + 1) * 0x800)) x->phase = 2;
            else if (x->phase == 3 && x->env == 0) { x->phase = 4; x->on = 0; }
        }
    }
}

/* hle_spu2_run(n, NULL) event by event (x_spufast 3): the per-sample run's state after n samples without stepping
   every sample. Between two events a voice's state moves in closed form: the position (frac, bpos) by k * pitch with no
   block fetch, and env_cnt by k with no envelope step. The events are the samples with a block fetch (the voice's
   advance onto bpos 28; one per 28 positions) and those with an envelope step (env_cnt reaching the cycle count). A
   fetch sample is played exactly as in run_nomix (sample_exact: the fetch can end the voice and set phase / env, which
   that sample's envelope then reads). Envelope steps between fetches are taken in env_run: runs of plain steps of a
   constant step (linear; exponential increase within one side of 0x6000; exponential decrease while floor(base * level
   / 2^15) stays the same) - no clamp, no phase change - at once, every other step (clamps, phase changes, a changing
   exponential step) exactly as envelope(); a step that changes
   neither the level nor the phase repeats until the next fetch, so the rest of the window only moves env_cnt. */
uint64_t hle_spu2_evstats[4];                     /* run calls, voice-samples, event iterations, (spare) */

static int env_params(const Voice *x, int *dec, int *expo)
{
    switch (x->phase) {
    case 0: *dec = 0; *expo = x->adsr1 >> 15; return (x->adsr1 >> 8) & 0x7F;
    case 1: *dec = 1; *expo = 1; return ((x->adsr1 >> 4) & 15) * 4;
    case 2: *dec = (x->adsr2 >> 14) & 1; *expo = x->adsr2 >> 15; return (x->adsr2 >> 6) & 0x7F;
    case 3: *dec = 1; *expo = (x->adsr2 >> 5) & 1; return (x->adsr2 & 31) * 4;
    default: return -1;
    }
}

/* the envelope over w samples with no block fetch among them; returns the samples played: w, or fewer when the
   voice ended (release reached 0) at that sample. The cycle count is a power of two (a shift); a run of plain steps
   is first tried at its window's length (the bounds are monotonic in the level), divided out only when that fails. */
static uint32_t env_run(Voice *x, uint32_t w)
{
    uint32_t t = 0;
    while (t < w) {
        int dec, expo, rate = env_params(x, &dec, &expo);
        if (rate < 0) return w;
        uint32_t c;
        int32_t st = env_step(rate, dec, expo, x->env, &c);
        uint32_t d = x->env_cnt + 1 >= c ? 1 : c - x->env_cnt;   /* samples to the next step */
        if (d > w - t) { x->env_cnt += w - t; return w; }
        t += d;
        hle_spu2_evstats[2]++;
        int cs = __builtin_ctz(c);
        int32_t e = x->env;
        uint32_t kw = ((w - t) >> cs) + 1;             /* steps in the window, this one included */
        uint32_t k = 0;                                /* plain steps from here (no clamp, no phase change, same step) */
        if (kw > 1 && st) {
            if (!(expo && dec)) {
                if (st > 0) {                          /* phase 0 (below 0x7FFF) or 2 (no clamp); exponential: the */
                    int32_t u = x->phase == 0 ? 0x7FFE : 0x7FFF;   /* cycle count of each next step on the low side */
                    if (expo && e <= 0x6000 && 0x6000 + st < u) u = 0x6000 + st;
                    if (e + (int64_t)kw * st <= u) k = kw;
                    else k = e > u ? 0 : (uint32_t)((u - e) / st);
                } else {                               /* phase 2 (no clamp: >= 0) or 3 (no end: >= 1) */
                    int32_t lo = x->phase == 3 ? 1 : 0;
                    if (e + (int64_t)kw * st >= lo) k = kw;
                    else k = e < lo ? 0 : (uint32_t)((e - lo) / -st);
                }
            } else if (st < 0) {                       /* exponential decrease: step = floor(base * level / 2^15), */
                uint32_t c2;                           /* base < 0 */
                int32_t base = env_step(rate, 1, 0, e, &c2);
                int32_t lo = x->phase == 1 ? (int32_t)(((x->adsr1 & 15) + 1) * 0x800) + 1 : x->phase == 3 ? 1 : 0;
                int32_t elast = (int32_t)(e + (int64_t)(kw - 1) * st);     /* the level before the window's last step */
                if (e + (int64_t)kw * st >= lo && elast >= 0 && (int32_t)(((int64_t)base * elast) >> 15) == st) k = kw;
                else if (e >= lo) {                    /* phase 1: above the sustain level; 2: no clamp; 3: no end */
                    int32_t s = -st;                   /* the same step while the level stays >= lo_same */
                    int32_t lo_same = (int32_t)(((uint32_t)(s - 1) << 15) / (uint32_t)-base) + 1;
                    k = (uint32_t)((e - lo) / s);
                    uint32_t ks = (uint32_t)((e - lo_same) / s) + 1;
                    if (ks < k) k = ks;
                }
            }
            if (k > kw) k = kw;
        }
        if (k > 1) {
            x->env = e + (int32_t)k * st;
            x->env_cnt = 0;
            t += (k - 1) << cs;
            continue;
        }
        int ph = x->phase;
        x->env_cnt = 0;
        x->env += st;
        if (x->env > 0x7FFF) x->env = 0x7FFF;
        if (x->env < 0) x->env = 0;
        if (x->phase == 0 && x->env >= 0x7FFF) x->phase = 1;
        else if (x->phase == 1 && x->env <= (int32_t)(((x->adsr1 & 15) + 1) * 0x800)) x->phase = 2;
        else if (x->phase == 3 && x->env == 0) { x->phase = 4; x->on = 0; return t; }
        if (x->env == e && x->phase == ph) {           /* steady: every next step leaves the state as it is */
            x->env_cnt = (w - t) & (c - 1);
            return w;
        }
    }
    return w;
}

/* one sample exactly as run_nomix */
static void sample_exact(Voice *x, int i, uint32_t pitch)
{
    x->frac += pitch;
    while (x->frac >= 0x1000 && x->on) {
        x->frac -= 0x1000;
        if (x->bpos >= 28) fetch_nodecode(x, i);
        x->bpos++;
    }
    envelope(x);
}

static void run_voice(int i, unsigned n)
{
    {
        Voice *x = &v[i];
        if (!x->on) return;
        uint32_t pitch = x->pitch > 0x3FFF ? 0x3FFF : x->pitch;
        uint32_t inv = pitch ? 0xFFFFFFFFu / pitch : 0;   /* need / pitch as a multiply (+ one correction) */
        uint32_t rem = n;
        while (rem && x->on) {
            hle_spu2_evstats[2]++;
            uint32_t kf;                               /* samples up to the one with the next fetch, that one included */
            if (!pitch) kf = 0xFFFFFFFFu;
            else if (x->frac >= 0x1000) kf = 1;
            else {
                uint32_t j = x->bpos >= 28 ? 1 : 29 - (uint32_t)x->bpos;
                if (skip_on) {                         /* the fetches of plain blocks need no event sample */
                    uint32_t maxb = (uint32_t)(((uint64_t)rem * pitch >> 12) / 28) + 1;
                    if (maxb > 0x8000) maxb = 0x8000;  /* j * 0x1000 stays inside 32 bits */
                    uint32_t p = skip_plain(x->nax & (ram_size - 1) & ~15u, maxb);
                    if (p) { j += 28 * p; hle_spu2_skipstats[0]++; }
                }
                uint32_t need = j * 0x1000 - x->frac + pitch - 1;  /* kf = need / pitch */
                kf = (uint32_t)(((uint64_t)need * inv) >> 32);
                if ((kf + 1) * pitch <= need) kf++;
            }
            uint32_t w = kf - 1 < rem ? kf - 1 : rem;
            uint32_t s = env_run(x, w);
            if (s && pitch) {
                uint32_t tot;
                if (!skip_on) {
                    tot = x->frac + s * pitch;
                    x->bpos += (int)(tot >> 12);
                } else {                               /* m positions; the fetches among them are of plain blocks */
                    uint64_t t64 = x->frac + (uint64_t)s * pitch;
                    tot = (uint32_t)t64;
                    uint32_t m = (uint32_t)(t64 >> 12), b = (uint32_t)x->bpos;
                    uint32_t first = b >= 28 ? 1 : 29 - b;             /* the position of the first fetch */
                    if (m < first) x->bpos = (int)(b + m);
                    else {
                        uint32_t f = (m - first) / 28 + 1;           /* fetches */
                        uint32_t a = x->nax & (ram_size - 1) & ~15u;
                        x->nax = ((a + 16u * (f - 1)) & (ram_size - 1)) + 16u;
                        x->bpos = (int)((m - first) % 28 + 1);
                        hle_spu2_stats[1] += f;
                        hle_spu2_skipstats[1] += f;
                    }
                }
                x->frac = tot & 0xFFF;
            }
            hle_spu2_evstats[1] += s;
            rem -= s;
            if (!rem || !x->on) break;
            sample_exact(x, i, pitch);                 /* the fetch sample */
            hle_spu2_evstats[1]++;
            rem--;
        }
    }
}

static void run_event(unsigned n)
{
    hle_spu2_evstats[0]++;
    for (int i = 0; i < 48; i++) run_voice(i, n);
}

/* x_spulazy 1 (default 0; with x_spufast 3 and no IRQ armed): hle_spu2_run(n, NULL) only counts the samples; voice i
   plays its share (run_voice) when something reads or changes its state: ENVX / NAX reads, pitch / ADSR / address
   writes, key on / off of it; every voice before an SPU RAM write (hle_spu2_dma_begin), an IRQ setting, an ENDX read,
   a mixed run and the report (hle_spu2_sync). A voice's state is its own (the IRQ is one flag, ENDX a bit per voice,
   the block count a sum): run(a) then run(b) leaves what run(a + b) leaves, so the catch-up is exact */
static int lazy_on;
static uint64_t lazy_t, lazy_done[48];               /* samples counted; samples voice i has played */
uint64_t hle_spu2_lazystats[2];                      /* catch-ups that ran a voice, samples counted lazily */

static void catch_up(unsigned i)
{
    if (!lazy_on) return;
    uint64_t d = lazy_t - lazy_done[i];
    if (!d) return;
    lazy_done[i] = lazy_t;
    if (!v[i].on) return;
    hle_spu2_lazystats[0]++;
    while (d) {
        unsigned k = d > 0x40000000u ? 0x40000000u : (unsigned)d;
        run_voice((int)i, k);
        d -= k;
    }
}

void hle_spu2_sync(void)
{
    if (!lazy_on) return;
    for (unsigned i = 0; i < 48; i++) catch_up(i);
}

#include "hle_fast.h"
#include "hle.h"
static int run_ref(unsigned n, int16_t *out);
/* the voice fields a run with no mix must leave as the reference does (not buf, the history, cur / prev) */
static int same_state(const Voice *a, const Voice *b)
{
    return a->on == b->on && a->phase == b->phase && a->env == b->env && a->env_cnt == b->env_cnt &&
           a->frac == b->frac && a->bpos == b->bpos && a->nax == b->nax && a->lsa == b->lsa && a->lsa_set == b->lsa_set;
}
int hle_spu2_run(unsigned n, int16_t *out)
{
    static int mode = -1;                          /* x_spufast: 1 (default) the no-mix run voice by voice, 0 off,
                                                      2 check it against the reference on every run, 3 the no-mix run
                                                      event by event (run_event), 4 check run_event on every run */
    if (mode < 0) {
        mode = hle_x_opt("spufast", 3);
        lazy_on = mode == 3 && hle_x_opt("spulazy", HLE_X_VDEF) > 0;
    }
    if (lazy_on) {
        if (!out && !irq_on) {                     /* counted only (no IRQ armed: nothing can come of the run now) */
            lazy_t += n;
            hle_spu2_lazystats[1] += n;
            hle_spu2_stats[0] += n;
            return 0;
        }
        hle_spu2_sync();                           /* eager from here: every voice where the counted samples left it */
        lazy_t += n;
        for (unsigned i = 0; i < 48; i++) lazy_done[i] = lazy_t;
    }
    if (out || !mode) return run_ref(n, out);
    void (*nomix)(unsigned) = mode >= 3 ? run_event : run_nomix;
    if (mode == 2 || mode == 4) {
        static Voice ref[48];
        static uint64_t checks, bad;
        uint32_t e0 = endx[0], e1 = endx[1];
        int hit = irq_hit, on = irq_on;
        uint64_t st[4];
        memcpy(st, hle_spu2_stats, sizeof st);
        memcpy(ref, v, sizeof v);
        nomix(n);
        Voice got[48];
        memcpy(got, v, sizeof v);
        uint32_t g0 = endx[0], g1 = endx[1];
        int ghit = irq_hit;
        uint64_t gst[4];
        memcpy(gst, hle_spu2_stats, sizeof gst);
        memcpy(v, ref, sizeof v);
        endx[0] = e0; endx[1] = e1; irq_hit = hit; irq_on = on;
        memcpy(hle_spu2_stats, st, sizeof st);
        int r = run_ref(n, NULL);                  /* the reference's state goes on */
        /* (the reference also did the run's end: the IRQ flag -> its return value, the samples counter) */
        int ok = g0 == endx[0] && g1 == endx[1] && (ghit != 0) == (r != 0) && gst[1] == hle_spu2_stats[1];
        for (int i = 0; i < 48 && ok; i++) ok = same_state(&got[i], &v[i]);
        checks++;
        if (!ok && bad++ < 10) LOG("SPU2 spufast check: run of %u samples differs (check %llu)\n", n, (unsigned long long)checks);
        if (checks % 2000 == 0)
            LOG("SPU2 spufast check (mode %d): %llu runs, %llu differ; events: %llu calls, %llu voice-samples, %llu iterations\n",
                mode, (unsigned long long)checks, (unsigned long long)bad, (unsigned long long)hle_spu2_evstats[0],
                (unsigned long long)hle_spu2_evstats[1], (unsigned long long)hle_spu2_evstats[2]);
        if (checks % 2000 == 0 && skip_on)
            LOG("SPU2 spuskip: %llu windows extended over %llu plain blocks\n", (unsigned long long)hle_spu2_skipstats[0],
                (unsigned long long)hle_spu2_skipstats[1]);
        return r;
    }
    nomix(n);
    hle_spu2_stats[0] += n;
    if (irq_hit) {
        irq_hit = 0;
        irq_on = 0;
        hle_spu2_stats[2]++;
        return 1;
    }
    return 0;
}

static int run_ref(unsigned n, int16_t *out)
{
    for (unsigned s = 0; s < n; s++) {
        int32_t l = 0, r = 0;
        for (int i = 0; i < 48; i++) {
            Voice *x = &v[i];
            if (!x->on) continue;
            x->frac += x->pitch > 0x3FFF ? 0x3FFF : x->pitch;
            while (x->frac >= 0x1000 && x->on) {
                x->frac -= 0x1000;
                if (x->bpos >= 28) fetch(x, i);
                x->prev = x->cur;
                x->cur = x->buf[x->bpos++];
            }
            envelope(x);
            if (out) {
                int32_t smp = x->prev + (((x->cur - x->prev) * (int32_t)(x->frac & 0xFFF)) >> 12);
                smp = (smp * x->env) >> 15;
                l += (smp * vol(x->voll)) >> 15;
                r += (smp * vol(x->volr)) >> 15;
            }
        }
        if (out) {
            out[2 * s] = (int16_t)(l > 32767 ? 32767 : l < -32768 ? -32768 : l);
            out[2 * s + 1] = (int16_t)(r > 32767 ? 32767 : r < -32768 ? -32768 : r);
        }
    }
    hle_spu2_stats[0] += n;
    if (irq_hit) {
        irq_hit = 0;
        irq_on = 0;
        hle_spu2_stats[2]++;
        return 1;
    }
    return 0;
}

/* the mixer's check (hle_iop_rt.c, PS2RC_SND_CHECK) */
void hle_spu2_voice_state(unsigned i, int *on, int *phase, int32_t *env, uint32_t *nax)
{
    catch_up(i % 48);
    Voice *x = &v[i % 48];
    *on = x->on, *phase = x->phase, *env = x->env, *nax = x->nax;
}

#include <stdio.h>
/* debug: a voice's state as text */
uint32_t hle_spu2_debug_voice(unsigned i, char *out, int n)
{
    if (i >= 48 || n <= 0) return 0;
    catch_up(i);
    Voice *x = &v[i];
    int k = snprintf(out, (size_t)n, "on %d ph %d pitch %x adsr %04x/%04x ssa %x lsa %x nax %x", x->on, x->phase,
                     x->pitch, x->adsr1, x->adsr2, x->ssa, x->lsa, x->nax);
    return k < 0 ? 0 : (uint32_t)(k < n ? k : n - 1);
}
