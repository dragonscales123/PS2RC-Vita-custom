/* hle_iop_rt.c - hosts the game's own IOP modules, translated to C by the IOP static recompiler (ps2rc/iop), inside
 * the HLE run: the IOP runtime (ps2rc/iop/rt) runs them in lockstep with the EE's virtual time.
 *
 *   - loading: the game's sceSifLoadModule of a module the pack lists ([build] iop_modules, the table hle_iop_modules
 *     written by mk/build.sh) starts the translated module with the game's own arguments, in the game's own order;
 *     modules the pack does not list keep the EE-side HLE answer;
 *   - SIF RPC: a call to a server no pack handler claims goes to iop_rt_sif_call (the send buffer is copied in, the
 *     IOP runs until the server has answered, the reply is copied back);
 *   - time: before every RPC and at every EE vblank the IOP clock moves to the EE's virtual time; the runtime
 *     delivers the IOP's vblanks from its own clock (cfg.vblank_hz); at an EE vblank each started hardware timer
 *     expires as often as its period fits into the elapsed time (granularity: one frame - an approximation, the
 *     report counts the expiries). While the EE waits for an RPC answer the IOP clock runs on to its next events,
 *     and the EE is charged that time (it was blocked in the call);
 *   - IOP threads are coroutines of the platform layer (hle_plat_ctx_*): the same code on every platform;
 *   - disc: cdvdman / ioman of the modules read through hle_disc (the EE side's map and sector reads);
 *   - sound: libsd's back-end is the SPU2 voice model (hle_spu2.c: ADPCM voices, envelopes, NAX / ENVX, the IRQ
 *     address), played with the IOP clock at each vblank, state only; what is heard is the mixer's (hle_snd.c: every
 *     input of the model, the core registers and a RUN per play go to it as commands; SPU RAM writes wait for it);
 *   - EE memory: the modules' SIF DMA to the EE (sceSifSetDma) and reads of EE memory (sceSifGetOtherData) copy
 *     to / from guest RAM;
 *   - controllers: the runtime answers sio2man's transfers with a DualShock 2 on port 0, fed by the platform's
 *     input (hle_plat_pad_read), nothing on port 1 - so the game's own pad modules (e.g. a dbc / ds2 driver stack)
 *     run translated on top of it;
 *   - a module the game loads a second time while it is resident is not started again (the translated code exists
 *     once, at one address): the load answers NO_RESIDENT_END (1), what a module that finds its registration
 *     taken returns - an assumption until a reference run confirms it;
 *   - every reply is fingerprinted (FNV-1a 64 over the reply bytes, chained), logged every 1024 calls and at the end,
 *     so runs on different platforms can be compared.
 * Without HLE_HAVE_IOP_RT (the pack lists no module) every entry point is a no-op.
 */
#include <ctype.h>
#ifdef HLE_VITA                                         /* batch 9 lane S: Vita default 1 since 2026-11-21 (exact; device IOP step -0.22..-0.27 ms/vb) */
#define HLE_X_VDEF 1
#else
#define HLE_X_VDEF 0
#endif
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "hle.h"
#include "hle_prof.h"
#include "hle_iop_rt.h"
#include "hle_fast.h"                                /* x_ioptick */
#include "hle_bootpace.h"                            /* hle_rtclock_on (x_iopcore1 default) */

#ifdef HLE_HAVE_IOP_RT

#ifdef HLE_PSP
#define IOP_THREAD_STACK (32u * 1024u)
#else
/* (Vita: --iopstack KB, lane MEM 2026-11-27; FF12's 21 IOP threads touch under 8 KB each - painted stacks, device g5) */
#ifdef HLE_VITA
unsigned hle_iop_stack_kb = 64;    /* (lane MEM 2026-11-28: fullest IOP host stack 8 % of 64 KB) */
#else
unsigned hle_iop_stack_kb = 256;
#endif
#define IOP_THREAD_STACK ((size_t)hle_iop_stack_kb * 1024u)
#endif
#define IOP_START_PRIO 8                          /* priority of the loader thread that runs a module's start */
#define IOP_MAX_TIMERS 16
#define IOP_MAX_EXPIRE 4096                       /* expiries of one timer per vblank before the backlog is dropped */
#define SPU_RAM_SIZE (2u << 20)

static IopRt *rt;
static hle_hostctx iop_main_ctx;
static uint64_t iop_us;                           /* IOP clock already given to the runtime */
static uint64_t timer_acc_ns[IOP_MAX_TIMERS], timer_expiries, timer_dropped;
static uint32_t n_calls, n_loaded;
static uint64_t reply_fp = 1469598103934665603ull;
static uint8_t loaded[32];                        /* hle_iop_modules[i] is resident */
static uint32_t dup_loads;
static uint64_t rpc_wait_us;                      /* EE time spent waiting for IOP answers */
static uint64_t dma_to_iop_bytes;                 /* EE -> IOP SIF DMA (sceSifSetDma) */

/* ------------------------------------------------------------------ coroutines: the platform layer's contexts */
static void *coro_create(void *user, size_t bytes, void (*entry)(void))
{
    (void)user;
    hle_hostctx *k = calloc(1, sizeof *k);
    void *stack = hle_plat_stack_alloc(bytes);
    if (!k || !stack) {
        LOG("IOP: no memory for a thread context (%u bytes of stack)\n", (unsigned)bytes);
        hle_exit(3);
    }
    hle_plat_ctx_make(k, stack, bytes, entry);
    return k;
}

static void coro_swap(void *user, void *from, void *to)
{
    (void)user;
    hle_plat_ctx_swap((hle_hostctx *)from, (hle_hostctx *)to);
}

static void *coro_main(void *user)
{
    (void)user;
    return &iop_main_ctx;
}

/* ------------------------------------------------------------------ disc: the EE side's map */
static int disc_lookup(void *user, const char *path, uint32_t *lsn, uint32_t *size)
{
    (void)user;
    return hle_disc_lookup(path, lsn, size) ? 0 : -1;
}

static int c1_in_job, c1_sync_on;
static int disc_read(void *user, uint32_t lsn, uint32_t nsect, void *dst)
{
    (void)user;
    return (c1_in_job || c1_sync_on) ? hle_disc_read_lsn_quiet(lsn, nsect, dst) : hle_disc_read_lsn(lsn, nsect, dst);
}

/* ------------------------------------------------------------------ sound: the SPU2 voice model (hle_spu2.c) */
static uint64_t sdtrace_clock(void) { return hle_vtime * 1000000ull / EE_HZ; }
#include "hle_spu2.h"
static uint64_t spu_us, spu_frac;                     /* IOP time the SPU has played up to; sample fraction (us * 48000) */

/* the mixer (hle_snd.c): libsd's core registers as it should follow them, pushed when they change (the values libsd's
   init leaves where the game wrote none: MMIX voices + input to dry and wet, core 1 also core 0's output (Ext) to dry;
   AVOL (PCSX2's ExtVol; BVOL is the AutoDMA input's): core 0's output into core 1 at full level; MVOL 0x3FFF; every
   voice to dry, none to wet) */
#include "hle_snd.h"
static uint32_t snd_last[2][SND_CR_N];
static uint64_t snd_check_runs, snd_check_bad;
static int cregs_gen_on, ioptimer_on;              /* x_cregsgen, x_ioptimer (default 0; read at init) */
static void snd_cregs(void)
{
    static int first = 1;
    static uint32_t gen;
    if (cregs_gen_on) {                               /* nothing libsd keeps for the cores was written since the last */
        uint32_t g = iop_rt_sd_core_gen(rt);
        if (!first && g == gen) return;
        gen = g;
    }
    for (unsigned c = 0; c < 2; c++) {
        uint32_t pw = iop_rt_sd_written(rt, c, 0), sw = iop_rt_sd_written(rt, c, 1);
#define P(id, def) ((pw >> (id) & 1u) ? (uint32_t)iop_rt_sd_core_param(rt, c, id) : (uint32_t)(def))
#define S(id, def) ((sw >> (id) & 1u) ? iop_rt_sd_core_switch(rt, c, id) : (uint32_t)(def))
        uint32_t fx2 = iop_rt_sd_effect(rt, c, 2);
        uint32_t v[SND_CR_N] = {
            [SND_CR_MMIX] = P(0x01, c ? 0xFFCu : 0xFF0u), [SND_CR_MVOLL] = P(0x09, 0x3FFF), [SND_CR_MVOLR] = P(0x0A, 0x3FFF),
            [SND_CR_EVOLL] = P(0x0B, 0), [SND_CR_EVOLR] = P(0x0C, 0), [SND_CR_AVOLL] = P(0x0D, c ? 0x7FFF : 0),
            [SND_CR_AVOLR] = P(0x0E, c ? 0x7FFF : 0), [SND_CR_BVOLL] = P(0x0F, 0), [SND_CR_BVOLR] = P(0x10, 0),
            [SND_CR_VMIXL] = S(0x18, 0xFFFFFF), [SND_CR_VMIXR] = S(0x1A, 0xFFFFFF), [SND_CR_VMIXEL] = S(0x19, 0),
            [SND_CR_VMIXER] = S(0x1B, 0), [SND_CR_PMON] = S(0x13, 0), [SND_CR_NON] = S(0x14, 0),
            [SND_CR_FXON] = iop_rt_sd_core_attr(rt, c, 1), [SND_CR_FXMODE] = iop_rt_sd_effect(rt, c, 1),
            [SND_CR_FXDEPL] = fx2 & 0xFFFFu, [SND_CR_FXDEPR] = fx2 >> 16, [SND_CR_FXDELAY] = iop_rt_sd_effect(rt, c, 3),
            [SND_CR_FXFEED] = iop_rt_sd_effect(rt, c, 4)};
#undef P
#undef S
        for (unsigned id = 0; id < SND_CR_N; id++)
            if (first || v[id] != snd_last[c][id]) { snd_last[c][id] = v[id]; hle_snd_creg(c, id, v[id]); }
    }
    first = 0;
}

/* SPU RAM was written (libsd's transfers): the model's IRQ check, then the bytes to the mixer's copy */
static void snd_dma_done(void *u, uint32_t addr, uint32_t size)
{
    hle_spu2_dma_done(u, addr, size);
    hle_snd_ram_write(addr, size);
}

/* PS2RC_SND_CHECK=1 (host, synchronous mixer): after every run the mixer's voices must be where the model's are */
static void snd_check(void)
{
    extern void hle_spu2_voice_state(unsigned i, int *on, int *phase, int32_t *env, uint32_t *nax);
    snd_check_runs++;
    for (unsigned i = 0; i < 48; i++) {
        int on, ph, on2, ph2;
        int32_t e, e2;
        uint32_t nax, nax2;
        hle_spu2_voice_state(i, &on, &ph, &e, &nax);
        hle_snd_voice_state(i, &on2, &ph2, &e2, &nax2);
        if (on != on2 || ph != ph2 || e != e2 || (on && nax != nax2)) {
            if (snd_check_bad++ < 10)
                LOG("SND check: run %llu voice %u model on %d ph %d env %x nax %x, mixer on %d ph %d env %x nax %x\n",
                    (unsigned long long)snd_check_runs, i, on, ph, (unsigned)e, nax, on2, ph2, (unsigned)e2, nax2);
            break;
        }
    }
}

/* x_ioprof 1: where the IOP runtime's time goes (clock reads: a research switch, a little slower itself) */
static int ioprof;
static uint64_t pf_vbl, pf_vbl_n, pf_adv, pf_run, pf_spu, pf_cregs, pf_sndrun, pf_spu2, pf_tick, pf_expire, pf_spu_n;
#define PT(var, stmt) do { if (ioprof) { uint64_t t_ = hle_plat_pace_now_us(); stmt; var += hle_plat_pace_now_us() - t_; } else { stmt; } } while (0)
static void spu_play(void)
{
    if (iop_us <= spu_us) return;
    spu_frac += (iop_us - spu_us) * 48000ull;
    spu_us = iop_us;
    unsigned n;
    if (ioptimer_on && spu_frac <= 0xFFFFFFFFull) {  /* a 32-bit division by a constant: a multiply */
        n = (uint32_t)spu_frac / 1000000u;
        spu_frac = (uint32_t)spu_frac - n * 1000000u;
    } else {
        n = (unsigned)(spu_frac / 1000000ull);
        spu_frac -= (uint64_t)n * 1000000ull;
    }
    if (!n) return;
    pf_spu_n++;
    if (hle_snd_on) {                                 /* the mixer plays the same n samples (its own thread) */
        PT(pf_cregs, snd_cregs());
        PT(pf_sndrun, hle_snd_run(n));
    }
    int irq_ = 0;
    PT(pf_spu2, irq_ = hle_spu2_run(n, NULL));
    if (irq_) iop_rt_spu_irq(rt, 1);
    if (hle_snd_on) {
        static int chk = -1;
        if (chk < 0) { const char *e = getenv("PS2RC_SND_CHECK"); chk = e && *e == '1'; }
        if (chk) snd_check();
    }
    PT(pf_tick, iop_rt_sd_tick(rt, n));
}

/* ------------------------------------------------------------------ x_iopcore1: the vblank step as a job
 * x_iopcore1 N (Vita --iopc1 N, default 0 = the vblank step in lockstep on the game thread, as before):
 *   1 = on a worker thread (the Vita: core 1, below VIF1's priority: VIF1's idle time; --iopc1prio / --iopc1mask);
 *   2 = the same guest semantics in line (no thread: the job runs at its join on the game thread; the host's reference
 *       for 1, and the fallback of a platform without worker threads).
 * At EE vblank N the game thread joins job N-1 (waits for it if it is late) and queues job N: the IOP clock to vblank
 * N's time, its timers, the SPU, the threads they woke. Everything a job does that the EE can see or that reads EE-side
 * state is fixed to game time, never to when the worker finishes:
 *   - the IOP's writes to EE memory (sifman sceSifSetDma) are buffered and applied in order at the join: the next
 *     vblank, or earlier when the EE talks to the IOP first - every SIF RPC, EE -> IOP SIF DMA, module load, IOP heap
 *     call and the report joins before it touches the IOP;
 *   - its reads of EE memory (sceSifGetOtherData) happen at the join too (the worker stops and the game thread copies
 *     at the join, after the buffered writes), so 1 and 2 read the same bytes;
 *   - the controller: one pad sample taken when the job is queued (= the time the lockstep step read it);
 *   - its log lines are kept and written at the join; disc reads use the quiet (thread-safe) path.
 * So the job's result is "the vblank step, run at the join point", whatever the threads' timing: replays stay in step run
 * to run. What changes against lockstep: the EE sees the IOP's vblank writes (sound status, the pad's DMA) up to a
 * frame later - existing input recordings drift. The IOP's own state and the sound commands are the same as long as the
 * EE behaves the same. */
static int c1_mode;                                   /* 0 off, 1 worker thread, 2 in line at the join */
static int c1_pending;                                /* a job is queued / running (game thread's view) */
                                                      /* c1_in_job (above disc_read): the running vblank step is a job: pad snapshot, quiet disc */
static int c1_on_worker;                              /* ... and it runs on the worker: EE access through services */
enum { J_IDLE, J_RUN, J_SVC, J_DONE, J_CALL };
static int c1_state;                                  /* worker handshake (acquire / release) */
enum { SVC_FLUSH = 1, SVC_READ, SVC_WRITE };
static int c1_svc_kind;
static uint32_t c1_svc_a, c1_svc_n;
static void *c1_svc_p;
static uint64_t c1_target;                            /* the job's IOP time (us) */
static int c1_hz;
static uint16_t c1_pad_b;
static uint8_t c1_pad_st[4];
#define C1_WBUF (256u << 10)                          /* buffered EE writes: [addr][n][bytes, padded to 4] records */
static uint8_t *c1_wbuf;
static uint32_t c1_wlen;
#define C1_LBUF (32u << 10)                           /* the job's log lines */
static char *c1_lbuf;
static uint32_t c1_llen, c1_lost_log;
static int c1_sem_work = -1, c1_sem_done = -1;
static uint64_t c1_jobs, c1_join_vbl, c1_join_ee, c1_waits, c1_wait_us, c1_wait_max, c1_busy_us, c1_busy_max;
static uint64_t c1_wr_n, c1_wr_bytes, c1_svc_n_[4], c1_ee_gap[8], c1_pad_samples;
static uint64_t c1_submit_vt;                         /* hle_vtime when the job was queued */
static int c1_due;                                    /* step queued at the vblank, not started yet */
static uint32_t c1_delay_us;                          /* x_iopc1delay: game us from the vblank to the start */
static uint64_t c1_touch_before, c1_late_start, c1_sync_n, c1_sync_us;
#define C1_LD(p) __atomic_load_n((p), __ATOMIC_ACQUIRE)
#define C1_ST(p, v) __atomic_store_n((p), (v), __ATOMIC_RELEASE)
#if defined(__arm__) || defined(__aarch64__)
#define C1_PAUSE() __asm__ volatile("yield")
#elif defined(__x86_64__) || defined(__i386__)
#define C1_PAUSE() __asm__ volatile("pause")
#else
#define C1_PAUSE() do { } while (0)
#endif
static uint64_t c1_now(void) { return (uint64_t)(hle_host_seconds() * 1e6); }   /* (raw: the pacing clock moves) */
static uint32_t c1_spin_us;                           /* x_iopc1spin: the game thread spins this long for a call's answer */
static uint32_t c1_wspin_us;                          /* x_iopc1wspin (default 0): the worker spins for the next request (it
                                                         would hold a core above VIF1 / GS: idle there is bursty, S1) */
static void c1_join(int why);
static void c1_sync(void (*fn)(void *), void *arg);
static void c1_init(void);   /* x_iopcore1 1: run fn on the worker, wait (the IOP's stacks are its) */
/* (lane GTHREAD) the pack's load hint, asked at each vblank under x_iopcore1 1: 0 no opinion, 1 the worker as is, 2 the
   step at its join (on the worker, the game waiting: the lockstep's timing without its concurrency - for windows where
   the VIF1 / GS threads, not the game thread, are the wall). Same game semantics either way. */
int hle_pack_iopc1_mode(void) __attribute__((weak));
static int c1_defer;
static uint64_t c1_defer_n;
                                                      /* c1_sync_on (above disc_read): the worker runs a synchronous call, the game thread is blocked */
static void (*c1_call_fn)(void *);
static void *c1_call_arg;
static uint32_t c1_why_sid = 0xFFFF, c1_why_fno;   /* (debug: who joins early) */
static struct { uint32_t sid, fno; uint64_t n, gap; } c1_who[16];

/* ------------------------------------------------------------------ EE memory and controllers */
static void ee_write_now(uint32_t a, const void *src, uint32_t n)
{
    a &= HLE_RAM_SIZE - 1;
    if (a < hle_ram_end && n <= hle_ram_end - a) { hle_ram_writing(hle_ram + a, n); memcpy(hle_ram + a, src, n); hle_ram_wrote(hle_ram + a, n); }
    else LOG("IOP: SIF DMA to EE %08x (%u bytes) outside RAM ignored\n", a, n);
}

static void ee_read_now(uint32_t a, void *dst, uint32_t n)
{
    a &= HLE_RAM_SIZE - 1;
    if (a < hle_ram_end && n <= hle_ram_end - a) memcpy(dst, hle_ram + a, n);
    else memset(dst, 0, n);
}

/* the buffered writes, in order (game thread, at the join) */
static void c1_apply(void)
{
    for (uint32_t o = 0; o < c1_wlen;) {
        uint32_t a, n;
        memcpy(&a, c1_wbuf + o, 4);
        memcpy(&n, c1_wbuf + o + 4, 4);
        ee_write_now(a, c1_wbuf + o + 8, n);
        o += 8u + ((n + 3u) & ~3u);
    }
    c1_wlen = 0;
}

/* the worker needs the game thread (EE memory): it stops until the join serves the request */
static void c1_service(int kind, uint32_t a, void *p, uint32_t n)
{
    c1_svc_kind = kind;
    c1_svc_a = a;
    c1_svc_p = p;
    c1_svc_n = n;
    C1_ST(&c1_state, J_SVC);
    hle_plat_sema_signal(c1_sem_done);
    do hle_plat_sema_wait(c1_sem_work);               /* (until the game thread served it: the semaphore may hold spare */
    while (C1_LD(&c1_state) != J_RUN);                /* counts of requests the worker took while spinning) */
}

static void ee_write(void *user, uint32_t a, const void *src, uint32_t n)
{
    (void)user;
    if (!c1_on_worker) { ee_write_now(a, src, n); return; }
    uint32_t need = 8u + ((n + 3u) & ~3u);
    c1_wr_n++;
    c1_wr_bytes += n;
    if (c1_wlen + need > C1_WBUF) c1_service(SVC_FLUSH, 0, NULL, 0);
    if (need > C1_WBUF) { c1_service(SVC_WRITE, a, (void *)(uintptr_t)src, n); return; }
    memcpy(c1_wbuf + c1_wlen, &a, 4);
    memcpy(c1_wbuf + c1_wlen + 4, &n, 4);
    memcpy(c1_wbuf + c1_wlen + 8, src, n);
    c1_wlen += need;
}

static void ee_read(void *user, uint32_t a, void *dst, uint32_t n)
{
    (void)user;
    if (!c1_on_worker) { ee_read_now(a, dst, n); return; }
    c1_service(SVC_READ, a, dst, n);                  /* (the join applies the buffered writes first) */
}

static int pad_read(void *user, unsigned port, uint16_t *buttons, uint8_t sticks[4])
{
    (void)user;
    if (port != 0) return -1;
    if (c1_in_job) { *buttons = c1_pad_b; memcpy(sticks, c1_pad_st, 4); return 0; }
    *buttons = hle_pad_read(sticks);
    return 0;
}

/* ------------------------------------------------------------------ log */
static void rt_log(void *user, int level, const char *fmt, ...)
{
    (void)user;
    if (level >= 2 && hle_verbose < level - 1) return;    /* 2: verbose 1, 3: verbose 2 */
    char b[512];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(b, sizeof b, fmt, ap);
    va_end(ap);
    size_t n = strlen(b);
    if (c1_on_worker) {                               /* kept for the join (the log belongs to the game thread) */
        char l[600];
        int k = snprintf(l, sizeof l, "IOP%s: %s%s", level == 0 ? " ERROR" : "", b, n && b[n - 1] == '\n' ? "" : "\n");
        if (k > 0 && c1_llen + (uint32_t)k < C1_LBUF) { memcpy(c1_lbuf + c1_llen, l, (size_t)k); c1_llen += (uint32_t)k; }
        else c1_lost_log++;
        return;
    }
    LOG("IOP%s: %s%s", level == 0 ? " ERROR" : "", b, n && b[n - 1] == '\n' ? "" : "\n");
}

/* ------------------------------------------------------------------ time */
static void sync_time(void)
{
    iop_rt_set_vblank_hz(rt, hle_vblank_hz);
    uint64_t us = hle_vtime * 1000000ull / EE_HZ;
    if (us > iop_us) {
        iop_rt_advance_us(rt, us - iop_us);
        iop_us = us;
    }
}

void hle_iop_rt_init(void)
{
    int n = 0;
    while (hle_iop_modules[n].file) n++;
    if (!n) return;
    static uint8_t *spu_ram;
    spu_ram = hle_plat_big_alloc(SPU_RAM_SIZE);
    IopRtConfig cfg;
    memset(&cfg, 0, sizeof cfg);
    cfg.host_stack = IOP_THREAD_STACK;
    cfg.coro.create = coro_create;
    cfg.coro.swap = coro_swap;
    cfg.coro.main_ctx = coro_main;
    cfg.disc.lookup = disc_lookup;
    cfg.disc.read = disc_read;
    cfg.sd.ram = spu_ram;
    cfg.sd.ram_size = SPU_RAM_SIZE;
    hle_spu2_init(spu_ram, SPU_RAM_SIZE);
    {
        extern uint64_t (*iop_sd_trace_clock)(void);
        if (getenv("PS2RC_SDTRACE")) iop_sd_trace_clock = sdtrace_clock;
    }
    cfg.sd.set_param = hle_spu2_set_param;
    cfg.sd.set_addr = hle_spu2_set_addr;
    cfg.sd.get_envx = hle_spu2_get_envx;
    cfg.sd.get_nax = hle_spu2_get_nax;
    cfg.sd.key_on = hle_spu2_key_on;
    cfg.sd.key_off = hle_spu2_key_off;
    cfg.sd.set_irq = hle_spu2_set_irq;
    cfg.sd.dma_done = hle_spu2_dma_done;
    cfg.sd.dma_begin = hle_spu2_dma_begin;            /* (x_spulazy: a no-op without it) */
    if (hle_snd_init(spu_ram, SPU_RAM_SIZE)) cfg.sd.dma_done = snd_dma_done;     /* the mixer (off by default) */
    cfg.sd_dma_round64 = 1;
    cfg.log = rt_log;
    cfg.ee_write = ee_write;
    cfg.ee_read = ee_read;
    cfg.pad_read = pad_read;
    cfg.vblank_hz = hle_vblank_hz;                    /* the runtime delivers the IOP's vblanks from its clock */
    cfg.fn_cache = hle_x_opt("iopfncache", HLE_X_VDEF) > 0;    /* x_iopfncache (default 0): iop_rt_fn's address cache */
    cfg.timer_memo = ioptimer_on = hle_x_opt("ioptimer", HLE_X_VDEF) > 0;   /* x_ioptimer: timer periods kept, 32-bit divisions */
    cregs_gen_on = hle_x_opt("cregsgen", HLE_X_VDEF) > 0;      /* x_cregsgen: snd_cregs only after a core register write */
    rt = iop_rt_create(&cfg);
    if (!rt) {
        LOG("IOP: runtime not created\n");
        return;
    }
    c1_init();                                        /* (before any load: under x_iopcore1 1 the worker runs them) */
    LOG("IOP runtime: %d translated module(s) available:", n);
    for (int i = 0; i < n; i++) LOG(" %s (%s)", hle_iop_modules[i].file, hle_iop_modules[i].mod->name);
    LOG("\n");
}

/* "cdrom0:\DIR\IOPSOUND.IRX;1" -> "IOPSOUND.IRX" compared case-insensitively */
static const HleIopModuleEntry *find_module(const char *path)
{
    const char *b = path;
    for (const char *p = path; *p; p++)
        if (*p == '\\' || *p == '/' || *p == ':') b = p + 1;
    char name[64];
    size_t k = 0;
    for (; b[k] && b[k] != ';' && k + 1 < sizeof name; k++) name[k] = (char)toupper((unsigned char)b[k]);
    name[k] = 0;
    for (const HleIopModuleEntry *e = hle_iop_modules; e->file; e++) {
        char f[64];
        size_t j = 0;
        for (; e->file[j] && j + 1 < sizeof f; j++) f[j] = (char)toupper((unsigned char)e->file[j]);
        f[j] = 0;
        if (strcmp(f, name) == 0) return e;
    }
    return NULL;
}

/* the bodies of a module load and an RPC (on the worker under x_iopcore1 1, else here) */
static void c1_load_body(void *a)
{
    struct { const IopModule *m; int argc; const char **argv; int r; } *la = a;
    la->r = iop_rt_load(rt, la->m, la->argc, la->argv, IOP_START_PRIO);
    iop_rt_run(rt);
}
static void c1_call_body(void *a)
{
    struct { uint32_t sid, fno; const void *send; uint32_t ssize; void *recv; uint32_t rsize; int r; } *ca = a;
    ca->r = iop_rt_sif_call(rt, ca->sid, ca->fno, ca->send, ca->ssize, ca->recv, ca->rsize);
}

int hle_iop_rt_load(const char *path, uint32_t arglen, const char *args, int *result)
{
    const HleIopModuleEntry *e = rt ? find_module(path) : NULL;
    if (!e) return 0;
    int idx = (int)(e - hle_iop_modules);
    if (idx < 32 && loaded[idx]) {
        dup_loads++;
        LOG("IOP: %s is already resident: not started again (answer NO_RESIDENT_END)\n", e->file);
        if (result) *result = 1;
        return 1;
    }
    /* argv[0] = the module's file name, then the NUL-separated strings of the argument block */
    const char *argv[16];
    int argc = 0;
    argv[argc++] = e->file;
    for (uint32_t i = 0; args && i < arglen && argc < 16;) {
        argv[argc++] = args + i;
        while (i < arglen && args[i]) i++;
        i++;
    }
    c1_join(1);
    if (!c1_mode) sync_time();
    struct { const IopModule *m; int argc; const char **argv; int r; } la = {e->mod, argc, argv, 0};
    c1_sync(c1_load_body, &la);
    int r = la.r;
    n_loaded++;
    if (idx < 32 && r == 0) loaded[idx] = 1;          /* RESIDENT_END */
    LOG("IOP: loaded %s (%s, md5 %s) argc %d -> start result %d\n", e->file, e->mod->name, e->mod->md5, argc, r);
    if (result) *result = r;
    return 1;
}

int hle_iop_rt_call(uint32_t sid, uint32_t fno, const void *send, uint32_t ssize, void *recv, uint32_t rsize)
{
    if (!rt) return -1;
    c1_why_sid = sid; c1_why_fno = fno;
    c1_join(1);
    if (!c1_mode) sync_time();                        /* (x_iopcore1: the clock moves in the steps only) */
    struct { uint32_t sid, fno; const void *send; uint32_t ssize; void *recv; uint32_t rsize; int r; } ca =
        {sid, fno, send, ssize, recv, rsize, 0};
    c1_sync(c1_call_body, &ca);
    int r = ca.r;
    /* the IOP clock moved while the EE waited for the answer: the EE spent that time blocked in the call */
    uint64_t now = iop_rt_now_us(rt);
    if (now > iop_us) {
        uint64_t dus = now - iop_us;
        iop_us = now;
        rpc_wait_us += dus;
        hle_time_charge(dus * EE_HZ / 1000000ull);
    }
    if (r != 0) return r;
    const uint8_t *p = recv;
    for (uint32_t i = 0; p && i < rsize; i++) reply_fp = (reply_fp ^ p[i]) * 1099511628211ull;
    reply_fp = (reply_fp ^ sid ^ ((uint64_t)fno << 32)) * 1099511628211ull;
    if (++n_calls % 1024 == 0)
        LOG("IOP RPC %u: fingerprint %016llx (vtime %.3f s)\n", n_calls, (unsigned long long)reply_fp,
            (double)hle_vtime / EE_HZ);
    return 0;
}

int hle_iop_rt_dma_to_iop(uint32_t iop_addr, uint32_t ee_addr, uint32_t n)
{
    if (!rt) return 0;
    c1_why_sid = 0xD3A; c1_why_fno = n;
    c1_join(1);
    uint32_t size = iop_rt_mem_size(rt), ia = iop_addr & 0x1FFFFFu, ea = ee_addr & (HLE_RAM_SIZE - 1);
    if (n > size || ia > size - n || ea >= hle_ram_end || n > hle_ram_end - ea) {
        LOG("IOP: SIF DMA EE %08x -> IOP %08x (%u bytes) outside memory ignored\n", ee_addr, iop_addr, n);
        return 0;
    }
    memcpy(iop_rt_mem(rt) + ia, hle_ram + ea, n);
    dma_to_iop_bytes += n;
    return 1;
}

uint32_t hle_iop_rt_heap_alloc(uint32_t size) { if (!rt) return 0; c1_join(1); return iop_rt_heap_alloc(rt, size); }
int hle_iop_rt_heap_free(uint32_t addr) { if (!rt) return -1; c1_join(1); return iop_rt_heap_free(rt, addr); }

/* x_ioptick (default 1): the IOP's hardware timers expire at their own times within the frame - the clock and the
   sound are advanced to each expiry, the handler runs, then the threads it woke run (at that time); 0 = the old batch:
   the frame's sound first, then every expiry of the frame back to back at the frame's end. The sound driver's
   sequencer runs from its 240 Hz timer; batched, its ticks bunched at the vblank (music ~half speed on the device:
   the user's report, 2026-11-03; SFX / voice, not sequenced, were right) */
static void iop_advance(uint64_t to_us)
{
    if (to_us <= iop_us) return;
    iop_rt_advance_us(rt, to_us - iop_us);
    iop_us = to_us;
}

static void iop_rt_vblank_(uint64_t target, int hz);
static void c1_worker(void);

/* x_iopcore1: start (first vblank, game thread) */
static void c1_init(void)
{
    /* default (x_iopcore1 not given): the worker under --rtclock 1 (play), where the run follows the real clock anyway
       and the game thread is the wall in battles next to an idle core (lane GTHREAD 2026-12-11); off otherwise, so
       deterministic replays and goldens keep the lockstep step */
    c1_mode = hle_x_opt("iopcore1", -1);
    if (c1_mode < 0) c1_mode = hle_rtclock_on == 1 && hle_plat_worker_start ? 1 : 0;
    if (c1_mode <= 0) { c1_mode = 0; return; }
    c1_delay_us = (uint32_t)hle_x_opt("iopc1delay", 500);
    c1_spin_us = (uint32_t)hle_x_opt("iopc1spin", 200);
    c1_wspin_us = (uint32_t)hle_x_opt("iopc1wspin", 0);
    c1_wbuf = malloc(C1_WBUF);
    c1_lbuf = malloc(C1_LBUF);
    if (!c1_wbuf || !c1_lbuf) { LOG("IOP core1: no memory: off\n"); c1_mode = 0; return; }
    (void)hle_x_opt("ioptick", 1);                    /* (read once here, not first on the worker) */
    if (c1_mode == 1) {
        if (!hle_plat_worker_start || !hle_plat_sema_new || !hle_plat_sema_signal || !hle_plat_sema_wait ||
            (c1_sem_work = hle_plat_sema_new()) < 0 || (c1_sem_done = hle_plat_sema_new()) < 0 ||
            hle_plat_worker_start(1, c1_worker) != 0) {
            LOG("IOP core1: no worker thread on this platform: in line at the join (x_iopcore1 2)\n");
            c1_mode = 2;
        }
    }
    LOG("IOP core1: x_iopcore1 %d: vblank N's IOP step starts %u us of game time after the vblank, %s; its EE writes / "
        "reads at its join (vblank N+1, or an earlier RPC / SIF DMA / load / heap call); the IOP clock moves only in the "
        "steps (an RPC no longer advances it)\n", c1_mode, c1_delay_us,
        c1_mode == 1 ? "on the worker thread" : "in line at the join");
}

static void c1_run(void)
{
    uint64_t t0 = c1_now();
    iop_rt_vblank_(c1_target, c1_hz);
    uint64_t d = c1_now() - t0;
    c1_busy_us += d;
    if (d > c1_busy_max) c1_busy_max = d;
}

static void c1_worker(void)
{
    for (;;) {
        hle_plat_sema_wait(c1_sem_work);
        for (;;) {                                    /* (a request seen while spinning leaves a spare count: harmless) */
            int st = C1_LD(&c1_state);
            if (st == J_CALL) {
                c1_sync_on = 1;
                c1_call_fn(c1_call_arg);
                c1_sync_on = 0;
            } else if (st == J_RUN) {
                c1_on_worker = 1;
                c1_run();
                c1_on_worker = 0;
            } else break;
            C1_ST(&c1_state, J_DONE);
            hle_plat_sema_signal(c1_sem_done);
            /* the next request often follows at once (the RPC burst after a vblank); x_iopc1wspin: spin before sleeping */
            if (!c1_wspin_us) break;
            uint64_t t0 = c1_now();
            unsigned k = 0;
            for (;;) {
                C1_PAUSE();
                int s2 = C1_LD(&c1_state);
                if (s2 == J_CALL || s2 == J_RUN) break;
                if ((++k & 63u) == 0 && c1_now() - t0 >= c1_wspin_us) { s2 = -1; break; }
            }
            if (C1_LD(&c1_state) != J_CALL && C1_LD(&c1_state) != J_RUN) break;
        }
    }
}

static uint64_t c1_last_vbl_vt;
static void c1_touch_dbg(const char *what, uint32_t a, uint32_t b)   /* (debug, host env S10_TOUCH=<frame>) */
{
    static int on = -1;
    if (on < 0) { const char *e = getenv("S10_TOUCH"); on = e ? atoi(e) : 0; }
    if (on && hle_frame >= (uint64_t)on && hle_frame < (uint64_t)on + 12)
        LOG("S10T f%llu %s %08x %08x age %.1f us%s\n", (unsigned long long)hle_frame, what, a, b,
            (double)(hle_vtime - c1_last_vbl_vt) * 1e6 / EE_HZ, c1_due ? "" : " (step started)");
}

static void c1_sync(void (*fn)(void *), void *arg)
{
    if (c1_mode != 1) { fn(arg); return; }
    uint64_t t0 = c1_now();
    c1_call_fn = fn;
    c1_call_arg = arg;
    C1_ST(&c1_state, J_CALL);
    hle_plat_sema_signal(c1_sem_work);
    for (unsigned k = 0; C1_LD(&c1_state) != J_DONE;) {   /* (spin first: a sleep costs a cross-core wake-up) */
        C1_PAUSE();
        if ((++k & 63u) == 0 && c1_now() - t0 >= c1_spin_us) break;
    }
    hle_plat_sema_wait(c1_sem_done);
    c1_sync_n++;
    c1_sync_us += c1_now() - t0;
}

/* the queued step starts (its fixed game time, or earlier: the next vblank came first) */
static void c1_start(void)
{
    if (!c1_due) return;
    c1_due = 0;
    c1_pending = 1;
    c1_in_job = 1;
    if (c1_mode == 2 || c1_defer) return;             /* (runs at the join; c1_defer: on the worker, at the join) */
    C1_ST(&c1_state, J_RUN);
    hle_plat_sema_signal(c1_sem_work);
}

void hle_iop_rt_due(void) { if (c1_mode) c1_start(); }

/* the game thread: the started step's results become guest-visible now (why: 0 vblank, 1 the EE touches the IOP) */
static void c1_join(int why)
{
    uint32_t wsid = c1_why_sid, wfno = c1_why_fno;
    if (why) {
        c1_touch_dbg("touch", wsid, wfno);
        c1_why_sid = 0xFFFF; c1_why_fno = 0;
        if (c1_due) c1_touch_before++;                /* (before the step: against the last step's state) */
    }
    if (!c1_pending) return;
    if (why)
        for (int k = 0; k < 16; k++)
            if (!c1_who[k].n || (c1_who[k].sid == wsid && c1_who[k].fno == wfno)) {
                c1_who[k].sid = wsid; c1_who[k].fno = wfno; c1_who[k].n++; c1_who[k].gap += hle_vtime - c1_submit_vt;
                break;
            }
    c1_pending = 0;
    if (why) {
        c1_join_ee++;
        uint64_t fr = EE_HZ / (uint64_t)(hle_vblank_hz > 0 ? hle_vblank_hz : 60);
        uint64_t g = (hle_vtime - c1_submit_vt) * 8u / (fr ? fr : 1);
        c1_ee_gap[g > 7 ? 7 : g]++;
    } else c1_join_vbl++;
    if (c1_mode == 2) {
        c1_run();
        c1_in_job = 0;
        return;
    }
    if (c1_defer) {                                   /* (the pack's load hint: the step at the join, on the worker -
                                                         its coroutine stacks are the worker's - while the game waits) */
        c1_defer_n++;
        C1_ST(&c1_state, J_RUN);
        hle_plat_sema_signal(c1_sem_work);
    }
    uint64_t t0 = c1_now();
    int late = C1_LD(&c1_state) != J_DONE;
    for (;;) {
        hle_plat_sema_wait(c1_sem_done);
        if (C1_LD(&c1_state) != J_SVC) break;
        c1_svc_n_[c1_svc_kind & 3]++;
        switch (c1_svc_kind) {                        /* in order: the buffered writes, then the request */
        case SVC_FLUSH: c1_apply(); break;
        case SVC_READ: c1_apply(); ee_read_now(c1_svc_a, c1_svc_p, c1_svc_n); break;
        case SVC_WRITE: c1_apply(); ee_write_now(c1_svc_a, c1_svc_p, c1_svc_n); break;
        }
        late = 1;
        C1_ST(&c1_state, J_RUN);
        hle_plat_sema_signal(c1_sem_work);
    }
    c1_in_job = 0;
    if (late) {
        uint64_t d = c1_now() - t0;
        c1_waits++;
        c1_wait_us += d;
        if (d > c1_wait_max) c1_wait_max = d;
    }
    c1_apply();
    if (c1_llen) { hle_plat_log_write(c1_lbuf, c1_llen); c1_llen = 0; }
}

/* the game thread, at EE vblank N: step N-1 joins (started now if its time never came), step N is queued */
static void c1_vblank(void)
{
    if (c1_due) { c1_start(); c1_late_start++; }
    c1_join(0);
    if (c1_mode == 1 && hle_pack_iopc1_mode) {        /* (no step pending here: the mode may change) */
        const int h = hle_pack_iopc1_mode();
        if (h) c1_defer = h == 2;
    }
    c1_last_vbl_vt = hle_vtime;
    c1_target = hle_vtime * 1000000ull / EE_HZ;
    c1_hz = hle_vblank_hz;
    c1_submit_vt = hle_vtime;
    c1_pad_b = hle_pad_read(c1_pad_st);               /* the controller as the lockstep step reads it (this time) */
    c1_pad_samples++;
    c1_jobs++;
    c1_due = 1;
    hle_sched_iop_due(hle_vtime + (uint64_t)c1_delay_us * EE_HZ / 1000000ull);
}

void hle_iop_rt_vblank(void)
{
    if (!rt) return;
    static int pinit;
    if (!pinit) {
        pinit = 1;
        ioprof = hle_x_opt("ioprof", 0) > 0;
        if (ioprof) iop_rt_prof_clock = hle_plat_pace_now_us;
    }
    if (c1_mode) { c1_vblank(); return; }
    uint64_t target = hle_vtime * 1000000ull / EE_HZ;
    if (!ioprof) { iop_rt_vblank_(target, hle_vblank_hz); return; }
    uint64_t t0 = hle_plat_pace_now_us();
    iop_rt_vblank_(target, hle_vblank_hz);
    pf_vbl += hle_plat_pace_now_us() - t0;
    pf_vbl_n++;
}
#define SPU_PLAY(stmt) do { if (c1_on_worker) { stmt; } else { PZ_SCOPE_G(iopspu); stmt; } } while (0)
static void iop_rt_vblank_(uint64_t target, int hz)
{
    static int tick_mode = -1;
    if (tick_mode < 0) tick_mode = hle_x_opt("ioptick", 1);
    uint64_t before = iop_us;
    if (!tick_mode) {
        iop_rt_set_vblank_hz(rt, hz);                 /* (sync_time with the job's time) */
        if (target > iop_us) {
            iop_rt_advance_us(rt, target - iop_us);
            iop_us = target;
        }
        SPU_PLAY(spu_play());
        uint64_t dns = (iop_us - before) * 1000ull;
        int nt = iop_rt_timer_count(rt);
        for (int k = 0; k < nt && k < IOP_MAX_TIMERS; k++) {
            uint64_t period = iop_rt_timer_active(rt, k) ? iop_rt_timer_period_ns(rt, k) : 0;
            if (!period) { timer_acc_ns[k] = 0; continue; }
            timer_acc_ns[k] += dns;
            int n = 0;
            while (timer_acc_ns[k] >= period && n < IOP_MAX_EXPIRE) {
                iop_rt_timer_expire(rt, k);
                timer_acc_ns[k] -= period;
                n++;
            }
            timer_expiries += (uint64_t)n;
            if (n == IOP_MAX_EXPIRE) { timer_dropped += timer_acc_ns[k] / period; timer_acc_ns[k] = 0; }
        }
        PT(pf_run, iop_rt_run(rt));                   /* (the runtime delivered the vblanks on its clock) */
        return;
    }
    iop_rt_set_vblank_hz(rt, hz);
    int n = 0;
    while (n < IOP_MAX_EXPIRE) {
        /* the next expiry: the timer with the least time left (in us, rounded up) */
        int nt = iop_rt_timer_count(rt), kk = -1;
        uint64_t due = 0;
        for (int k = 0; k < nt && k < IOP_MAX_TIMERS; k++) {
            uint64_t period = iop_rt_timer_active(rt, k) ? iop_rt_timer_period_ns(rt, k) : 0;
            if (!period) { timer_acc_ns[k] = 0; continue; }
            uint64_t left = timer_acc_ns[k] >= period ? 0 : period - timer_acc_ns[k];
            uint64_t d = iop_us + (ioptimer_on && left < 0xFFFFF000u ? (uint32_t)(left + 999u) / 1000u : (left + 999u) / 1000u);
            if (kk < 0 || d < due) kk = k, due = d;
        }
        if (kk < 0 || due > target) break;
        uint64_t from = iop_us;
        PT(pf_adv, iop_advance(due));
        SPU_PLAY(PT(pf_spu, spu_play()));
        uint64_t dns = (iop_us - from) * 1000ull;
        for (int k = 0; k < nt && k < IOP_MAX_TIMERS; k++) timer_acc_ns[k] += dns;
        uint64_t period = iop_rt_timer_period_ns(rt, kk);
        PT(pf_expire, iop_rt_timer_expire(rt, kk));
        timer_acc_ns[kk] = timer_acc_ns[kk] >= period ? timer_acc_ns[kk] - period : 0;
        timer_expiries++;
        n++;
        PT(pf_run, iop_rt_run(rt));                   /* the threads the handler woke, at the expiry's time */
    }
    if (n == IOP_MAX_EXPIRE) timer_dropped++;
    uint64_t from = iop_us;
    PT(pf_adv, iop_advance(target));
    SPU_PLAY(PT(pf_spu, spu_play()));
    uint64_t dns = (iop_us - from) * 1000ull;
    for (int k = 0; k < IOP_MAX_TIMERS; k++) timer_acc_ns[k] += dns;
    PT(pf_run, iop_rt_run(rt));
}

void hle_iop_rt_report(void)
{
    if (!rt) return;
    c1_join(1);
    if (c1_mode) {
        double nj = c1_jobs ? (double)c1_jobs : 1.0;
        LOG("IOP core1: x_iopcore1 %d: %llu jobs, joined at the next vblank %llu / earlier by the EE (RPC, SIF DMA, load, "
            "heap) %llu; the game thread waited at %llu joins, %.3f s (%.1f us a job, max %llu us); job time %.1f us a job "
            "(max %llu us); EE writes buffered %llu (%llu bytes), services: flush %llu read %llu write %llu; log lines "
            "lost %u; pad samples %llu; EE calls before the step started %llu; steps started by the next vblank %llu; calls run on the worker %llu (%.1f us each, hand-over included)\n", c1_mode, (unsigned long long)c1_jobs, (unsigned long long)c1_join_vbl,
            (unsigned long long)c1_join_ee, (unsigned long long)c1_waits, (double)c1_wait_us / 1e6, c1_wait_us / nj,
            (unsigned long long)c1_wait_max, c1_busy_us / nj, (unsigned long long)c1_busy_max,
            (unsigned long long)c1_wr_n, (unsigned long long)c1_wr_bytes, (unsigned long long)c1_svc_n_[SVC_FLUSH],
            (unsigned long long)c1_svc_n_[SVC_READ], (unsigned long long)c1_svc_n_[SVC_WRITE], c1_lost_log,
            (unsigned long long)c1_pad_samples, (unsigned long long)c1_touch_before, (unsigned long long)c1_late_start,
            (unsigned long long)c1_sync_n, c1_sync_n ? (double)c1_sync_us / c1_sync_n : 0.0);
        if (c1_defer_n) LOG("IOP core1: steps run at the join on the worker (the pack's load hint) %llu\n", (unsigned long long)c1_defer_n);
        LOG("IOP core1: early joins by the job's age in eighths of a frame: %llu %llu %llu %llu %llu %llu %llu %llu\n",
            (unsigned long long)c1_ee_gap[0], (unsigned long long)c1_ee_gap[1], (unsigned long long)c1_ee_gap[2],
            (unsigned long long)c1_ee_gap[3], (unsigned long long)c1_ee_gap[4], (unsigned long long)c1_ee_gap[5],
            (unsigned long long)c1_ee_gap[6], (unsigned long long)c1_ee_gap[7]);
        for (int k = 0; k < 16 && c1_who[k].n; k++)
            LOG("IOP core1: early join by %08x/%u: %llu, mean age %.1f us\n", c1_who[k].sid, c1_who[k].fno,
                (unsigned long long)c1_who[k].n, (double)c1_who[k].gap / c1_who[k].n * 1e6 / EE_HZ);
    }
    const IopRtStats *s = iop_rt_stats(rt);
    hle_spu2_sync();                                  /* (x_spulazy: the block count below) */
    LOG("IOP runtime: %u module(s) loaded (%u repeated loads not started), %u RPC calls answered, reply fingerprint "
        "%016llx\n", n_loaded, dup_loads, n_calls, (unsigned long long)reply_fp);
    LOG("IOP runtime: threads %u, switches %u, semas %u, evflags %u, unresolved imports %u, unimplemented calls %u, "
        "interrupt calls %u, heap %u (peak %u) bytes, clock %.3f s\n", s->threads, s->switches, s->semas, s->evflags,
        s->imports_unresolved, s->unimpl_calls, s->intr_calls, s->mem_used, s->mem_peak, (double)iop_us / 1e6);
    {
        char line[1024];
        int o = snprintf(line, sizeof line, "IOP libsd calls:");
        for (int k = 0; k < iop_sd_call_count && o < 960; k++)
            if (iop_sd_calls[k]) o += snprintf(line + o, sizeof line - o, " %s %llu", iop_sd_call_names[k],
                                               (unsigned long long)iop_sd_calls[k]);
        LOG("%s\n", line);
    }
    {
        extern uint64_t hle_spu2_irq_sets;
        extern uint32_t hle_spu2_irq_log[16][2];
        char line[512];
        int o = snprintf(line, sizeof line, "SPU2 IRQ settings: %llu; first:", (unsigned long long)hle_spu2_irq_sets);
        for (unsigned k = 0; k < 16 && k < hle_spu2_irq_sets; k++)
            o += snprintf(line + o, sizeof line - o, " %x/%u", hle_spu2_irq_log[k][0], hle_spu2_irq_log[k][1]);
        LOG("%s\n", line);
    }
    {
        extern uint64_t iop_sd_envx_polls[48], iop_sd_param_polls[8];
        extern uint16_t iop_sd_envx_last[48];
        extern uint32_t hle_spu2_debug_voice(unsigned v, char *out, int n);
        char line[1400];
        int o = snprintf(line, sizeof line, "libsd GetParam: other params %llu %llu %llu %llu %llu; ENVX polls by voice:",
                         (unsigned long long)iop_sd_param_polls[0], (unsigned long long)iop_sd_param_polls[1],
                         (unsigned long long)iop_sd_param_polls[2], (unsigned long long)iop_sd_param_polls[3],
                         (unsigned long long)iop_sd_param_polls[4]);
        for (unsigned k = 0; k < 48 && o < 1200; k++)
            if (iop_sd_envx_polls[k]) {
                o += snprintf(line + o, sizeof line - o, " v%u:%llu(env %x ", k, (unsigned long long)iop_sd_envx_polls[k],
                              iop_sd_envx_last[k]);
                o += (int)hle_spu2_debug_voice(k, line + o, (int)(sizeof line - o));
                o += snprintf(line + o, sizeof line - o, ")");
            }
        LOG("%s\n", line);
    }
    LOG("IOP runtime: timer expiries %llu (dropped %llu), SPU key on %llu, %llu blocks, %llu IRQs, SPU DMA %u (%u bytes) ["
        "SPU2 model], EE time blocked in RPC waits %.3f s, EE -> IOP SIF DMA %llu bytes\n",
        (unsigned long long)timer_expiries, (unsigned long long)timer_dropped,
        (unsigned long long)hle_spu2_stats[3], (unsigned long long)hle_spu2_stats[1],
        (unsigned long long)hle_spu2_stats[2], s->sd_dmas,
        s->sd_dma_bytes, (double)rpc_wait_us / 1e6, (unsigned long long)dma_to_iop_bytes);
    {
        extern uint64_t iop_sema_overflows;
        LOG("IOP runtime: semaphore signals refused at the maximum (lost): %llu; timer mode x_ioptick %d\n",
            (unsigned long long)iop_sema_overflows, hle_x_opt("ioptick", 1));
    }
    if (ioprof && pf_vbl_n) {
        double nv = (double)pf_vbl_n;
        LOG("IOP prof: %llu vblanks, runtime %.1f us a vblank = timer advance (thread-less) %.1f + spu_play %.1f (cregs %.1f, "
            "mixer push %.1f, model run %.1f, sd tick %.1f; %.2f plays a vblank) + timer handlers %.1f + threads %.1f "
            "(clock reads included: ~2 per measured item)\n", (unsigned long long)pf_vbl_n, pf_vbl / nv, pf_adv / nv, pf_spu / nv,
            pf_cregs / nv, pf_sndrun / nv, pf_spu2 / nv, pf_tick / nv, pf_spu_n / nv, pf_expire / nv, pf_run / nv);
        for (int k = 0; k < IOP_PROF_HANDLERS; k++)
            if (iop_rt_hprof[k].n)
                LOG("IOP prof: handler 0x%08x: %llu calls, %.2f us a call, %.1f us a vblank\n", iop_rt_hprof[k].fn,
                    (unsigned long long)iop_rt_hprof[k].n, (double)iop_rt_hprof[k].us / iop_rt_hprof[k].n,
                    iop_rt_hprof[k].us / nv);
    }
    hle_snd_report();
    if (snd_check_runs) LOG("SND check: %llu runs compared, %llu with a voice differing\n",
                            (unsigned long long)snd_check_runs, (unsigned long long)snd_check_bad);
    iop_rt_report_threads(rt);
}

#else /* no translated IOP module in this build */

void hle_iop_rt_init(void) {}
int hle_iop_rt_load(const char *path, uint32_t arglen, const char *args, int *result)
{
    (void)path; (void)arglen; (void)args; (void)result;
    return 0;
}
int hle_iop_rt_call(uint32_t sid, uint32_t fno, const void *send, uint32_t ssize, void *recv, uint32_t rsize)
{
    (void)sid; (void)fno; (void)send; (void)ssize; (void)recv; (void)rsize;
    return -1;
}
int hle_iop_rt_dma_to_iop(uint32_t iop_addr, uint32_t ee_addr, uint32_t n)
{
    (void)iop_addr; (void)ee_addr; (void)n;
    return 0;
}
uint32_t hle_iop_rt_heap_alloc(uint32_t size) { (void)size; return 0; }
int hle_iop_rt_heap_free(uint32_t addr) { (void)addr; return -1; }
void hle_iop_rt_vblank(void) {}
void hle_iop_rt_due(void) {}
void hle_iop_rt_report(void) {}

#endif
