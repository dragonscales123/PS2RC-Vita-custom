/* hle_spu2.c - an SPU2 voice model for the IOP runtime's libsd back-end (IopSdOps): 48 voices (2 cores x 24) play
 * PS-ADPCM from SPU RAM at their pitch, with the loop flags of the blocks, ADSR envelopes, ENVX and NAX that report
 * the playback state, the IRQ address checked on voice fetches and DMA writes, and a stereo mix (48 kHz) for the
 * platform. Time is the embedding's: hle_spu2_run(n) plays n samples (called with the IOP clock).
 * Not modelled: reverb, noise, pitch modulation, the cores' input (AutoDMA) streams, gaussian interpolation (linear
 * here), volume sweeps (a sweep register plays at its start level). */
#include <stdint.h>
#include <string.h>
#include "hle_spu2.h"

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
}

void hle_spu2_set_param(void *u, unsigned voice, unsigned param, uint16_t value)
{
    (void)u;
    if (voice >= 48) return;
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
    if (which == 0) v[voice].ssa = addr & ~15u;
    else { v[voice].lsa = addr & ~15u; v[voice].lsa_set = 1; }
}

uint16_t hle_spu2_get_envx(void *u, unsigned voice) { (void)u; return voice < 48 ? (uint16_t)v[voice].env : 0; }
uint32_t hle_spu2_get_nax(void *u, unsigned voice) { (void)u; return voice < 48 ? v[voice].nax : 0; }

void hle_spu2_key_on(void *u, unsigned core, uint32_t mask)
{
    (void)u;
    for (int i = 0; i < 24; i++)
        if (mask & (1u << i)) {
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
    for (int i = 0; i < 24; i++)
        if (mask & (1u << i) && v[core * 24 + i].phase < 3) v[core * 24 + i].phase = 3;
}

uint64_t hle_spu2_irq_sets;
uint32_t hle_spu2_irq_log[16][2];
void hle_spu2_set_irq(void *u, uint32_t addr, int enable)
{
    (void)u;
    if (hle_spu2_irq_sets < 16) { hle_spu2_irq_log[hle_spu2_irq_sets][0] = addr; hle_spu2_irq_log[hle_spu2_irq_sets][1] = (uint32_t)enable; }
    hle_spu2_irq_sets++;
    irq_addr = addr;
    irq_on = enable;
    if (!enable) irq_hit = 0;
}

void hle_spu2_dma_done(void *u, uint32_t addr, uint32_t size)
{
    (void)u;
    check_irq(addr, size);
}

uint32_t hle_spu2_endx(unsigned core) { return endx[core & 1]; }

int hle_spu2_run(unsigned n, int16_t *out)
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

#include <stdio.h>
/* debug: a voice's state as text */
uint32_t hle_spu2_debug_voice(unsigned i, char *out, int n)
{
    if (i >= 48 || n <= 0) return 0;
    Voice *x = &v[i];
    int k = snprintf(out, (size_t)n, "on %d ph %d pitch %x adsr %04x/%04x ssa %x lsa %x nax %x", x->on, x->phase,
                     x->pitch, x->adsr1, x->adsr2, x->ssa, x->lsa, x->nax);
    return k < 0 ? 0 : (uint32_t)(k < n ? k : n - 1);
}
