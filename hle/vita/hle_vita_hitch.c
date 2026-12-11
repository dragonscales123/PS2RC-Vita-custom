/* hle_vita_hitch.c - the freeze detector: on by default, logging only (args.txt --hitch MS, default 500; --hitch 0 off).
 *
 * One thread, "ps2rc_hitch" (low priority, cores 1-2, never the EE thread's core 0), wakes every 50 ms and reads the
 * guest's VBlank counter (hle_frame). Nothing moved for MS ms: ONE block of lines starting "HITCH" goes into run.log
 * (and the --netlog stream, which is a copy of it) - what the game thread is doing (the guest loop address, the thread's
 * scheduler state and CPU use), the worker threads (the pack's hle_pack_hitch_info: ring fill, GPU, VIF1, GS thread
 * states), the HACT gauges (hle_hact.h: a shader compile, shader patcher, texture eviction, GPU finish, disc read,
 * memory card, log write, FMV in progress), memory and the shader patcher's occupancy. One more line at 2 s into a long
 * stall, and an end line with the total when the frames come back. At most one block per 5 s (a freeze that follows
 * sooner is counted in "suppressed=" of the next block). Cost without a stall: this thread's wake-up every 50 ms
 * (a clock read and a counter read) and the game thread's one compare per VBlank for --hitchtest.
 *
 * --hitchtest N (default off): at the first VBlank >= N the game thread sleeps
 * 2 s, to see the block (the flag DISC is raised during it).
 * Integers only in this thread (no float formatting: newlib may take the heap's lock). The log is written with
 * hle_vita_log_try (a lock that waits at most 200 ms: if the game thread hangs holding it, the block waits for the next
 * wake-up instead of this thread hanging too). */
#include <psp2/kernel/processmgr.h>
#include <psp2/kernel/threadmgr.h>
#include <psp2/rtc.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "hle.h"
#include "hle_hact.h"
#include "hle_vita_gxm.h"
#include "hle_vita_netlog.h"

volatile uint32_t hle_hact_gauge[HA_N], hle_hact_n[HA_N], hle_hact_us[HA_N], hle_hact_since[HA_N];
volatile uint64_t hle_vita_present_n;                       /* presents done (hle_vita.c) */
uint64_t hle_vita_real_us(void);                            /* hle_vita.c: process time since the run began */
int hle_vita_log_try(const char *s, size_t n, int *net_done);
extern SceUID hle_vita_thr_id[16];
extern const char *hle_vita_thr_name[16];
extern int hle_vita_thr_n;
extern int hle_pack_hitch_info(char *buf, unsigned n) __attribute__((weak));   /* the pack's worker states */
void hle_vita_thr_note(const char *name, SceUID th);

static int opt_ms = 500;                                    /* --hitch MS; 0: off */
static int opt_test_at = -1;                                /* --hitchtest N */
static volatile int started;

int hle_vita_hitch_arg(int argc, char **argv, int *i)
{
    const char *a = argv[*i];
    if (!strcmp(a, "--hitch") && *i + 1 < argc) { opt_ms = atoi(argv[++*i]); return 1; }
    if (!strcmp(a, "--hitchtest") && *i + 1 < argc) { opt_test_at = atoi(argv[++*i]); return 1; }
    return 0;
}

/* the game thread, once per VBlank (hle_plat_frame): the test stall, and the thread's id for the watchdog */
static SceUID game_th = -1;
void hle_vita_hitch_frame(void)
{
    if (game_th < 0) game_th = sceKernelGetThreadId();
    if (__builtin_expect(opt_test_at >= 0, 0) && hle_frame >= (uint64_t)opt_test_at) {
        opt_test_at = -1;
        LOG("HITCH test: sleeping the game thread 2000 ms at frame %llu (--hitchtest)\n", (unsigned long long)hle_frame);
        HACT_ENTER(HA_DISC);
        sceKernelDelayThread(2000000);
        HACT_LEAVE(HA_DISC);
    }
}

static uint64_t read64(const volatile uint64_t *p)
{
    uint64_t a = *p, b;
    for (int k = 0; k < 4 && a != (b = *p); k++) a = b;
    return a;
}

static const char *const hname[HA_N] = {"shader", "patcher", "texevict", "gxmfinish", "disc", "memcard", "logwrite", "fmv", "other"};

typedef struct { uint32_t n[HA_N], us[HA_N]; } Snap;
static void snap(Snap *s)
{
    for (int k = 0; k < HA_N; k++) s->n[k] = hle_hact_n[k], s->us[k] = hle_hact_us[k];
}

static char blk[2048];
static unsigned blen;
static int blk_net;                                         /* the block's text already went to the netlog */
static void put(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void put(const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    if (blen < sizeof blk - 1) {
        int o = vsnprintf(blk + blen, sizeof blk - blen, fmt, ap);
        if (o > 0) blen = blen + (unsigned)o < sizeof blk ? blen + (unsigned)o : (unsigned)sizeof blk - 1;
    }
    va_end(ap);
}
static void flush_blk(void)
{
    if (!blen) return;
    if (hle_vita_log_try(blk, blen, &blk_net)) { blen = 0; blk_net = 0; }
}

static uint64_t game_run(void)
{
    SceKernelThreadInfo ti;
    memset(&ti, 0, sizeof ti);
    ti.size = sizeof ti;
    return game_th >= 0 && sceKernelGetThreadInfo(game_th, &ti) >= 0 ? ti.runClocks : 0;
}
static void who(uint32_t gms, uint64_t game_run0)
{
    SceKernelThreadInfo ti;
    memset(&ti, 0, sizeof ti);
    ti.size = sizeof ti;
    if (game_th >= 0 && sceKernelGetThreadInfo(game_th, &ti) >= 0)
        put("HITCH game thread: state %u (1 run, 2 ready, 8+ wait) waitType %08x waitId %08x cpu %d, ran %u ms of the last %u ms\n",
            (unsigned)ti.status, (unsigned)ti.waitType, (unsigned)ti.waitId, (int)ti.currentCpuId,
            (unsigned)((ti.runClocks - game_run0) / 1000u), (unsigned)gms);
    else put("HITCH game thread: no info\n");
    put("HITCH threads:");
    for (int k = 0; k < hle_vita_thr_n && k < 16; k++) {
        memset(&ti, 0, sizeof ti);
        ti.size = sizeof ti;
        if (sceKernelGetThreadInfo(hle_vita_thr_id[k], &ti) >= 0) put(" %s=%u/%u", hle_vita_thr_name[k], (unsigned)ti.status, (unsigned)ti.waitType);
    }
    put("\n");
}

static void acts(const Snap *s0)
{
    uint32_t now = (uint32_t)sceKernelGetProcessTimeLow();
    put("HITCH activity:");
    int any = 0;
    for (int k = 0; k < HA_N; k++) {
        uint32_t g = hle_hact_gauge[k], n = hle_hact_n[k] - s0->n[k], us = hle_hact_us[k] - s0->us[k];
        if (g) put(" %s=INSIDE(%u thr, %u ms)", hname[k], (unsigned)g, (unsigned)((now - hle_hact_since[k]) / 1000u)), any = 1;
        if (n || us) put(" %s:%u calls %u ms", hname[k], (unsigned)n, (unsigned)(us / 1000u)), any = 1;
    }
    if (!any) put(" none (no flagged call is running or ran in the window)");
    put("\n");
}

static void state_lines(uint32_t where, uint32_t where_ms)
{
    char u[200];
    u[0] = 0;
    hle_gxm_patcher_usage(u, sizeof u);
    put("HITCH loop %08x (unchanged for %u ms) presents %llu mem: heap %uK mainfree %uK; %s\n", (unsigned)where, (unsigned)where_ms,
        (unsigned long long)hle_vita_present_n, hle_vita_heap_kb, hle_vita_free_main_kb(), u);
    if (hle_pack_hitch_info) {
        char b[400];
        b[0] = 0;
        int o = hle_pack_hitch_info(b, sizeof b);
        if (o > 0) put("HITCH workers: %s\n", b);
    }
}

static int hitch_main(SceSize args, void *argp)
{
    (void)args; (void)argp;
    uint64_t last_fr = ~0ull, prog_us = 0, last_block_us = 0;
    uint32_t last_where = 0, where_us = 0, suppressed = 0;
    int stall = 0, emitted = 0, mid = 0;
    Snap s0;
    uint64_t run0 = 0;
    snap(&s0);
    for (;;) {
        sceKernelDelayThread(50000);
        flush_blk();                                         /* a block the log lock held back */
        uint64_t us = sceKernelGetProcessTimeWide(), fr = read64(&hle_frame);
        uint32_t where = hle_where;
        if (where != last_where) last_where = where, where_us = (uint32_t)us;
        if (fr != last_fr) {
            if (stall && emitted) {
                put("HITCH end: frames resumed after %u ms (frame %llu, game loop %08x)\n", (unsigned)((us - prog_us) / 1000u),
                    (unsigned long long)fr, (unsigned)where);
                acts(&s0);
                flush_blk();
            }
            stall = emitted = mid = 0;
            last_fr = fr;
            prog_us = us;
            run0 = game_run();                               /* (one thread-info call per wake-up: the CPU the game thread uses in a stall) */
            snap(&s0);
            continue;
        }
        if (!opt_ms) continue;
        uint32_t dt_ms = (uint32_t)((us - prog_us) / 1000u);
        if (!stall && dt_ms >= (uint32_t)opt_ms) {
            stall = 1;
            if (us - last_block_us < 5000000u && last_block_us) { suppressed++; continue; }
            emitted = 1;
            last_block_us = us;
            SceDateTime clk;
            memset(&clk, 0, sizeof clk);
            sceRtcGetCurrentClockLocalTime(&clk);
            uint64_t vt = read64(&hle_vtime) / (EE_HZ / 1000u);
            put("HITCH start: no frame for %u ms (threshold %d) at %02u:%02u:%02u, run %u.%03u s, frame %llu, game time %llu.%03u s, "
                "suppressed before: %u\n", (unsigned)dt_ms, opt_ms, clk.hour, clk.minute, clk.second,
                (unsigned)(hle_vita_real_us() / 1000000u), (unsigned)(hle_vita_real_us() / 1000u % 1000u), (unsigned long long)fr,
                (unsigned long long)(vt / 1000u), (unsigned)(vt % 1000u), (unsigned)suppressed);
            suppressed = 0;
            state_lines(where, (uint32_t)((us - where_us) / 1000u));
            who(dt_ms, run0);
            acts(&s0);
            flush_blk();
        } else if (stall && emitted && !mid && (us - prog_us) >= 2000000u) {
            mid = 1;
            put("HITCH still stalled at %u ms\n", (unsigned)((us - prog_us) / 1000u));
            state_lines(where, (uint32_t)((us - where_us) / 1000u));
            who((uint32_t)((us - prog_us) / 1000u), run0);
            acts(&s0);
            flush_blk();
        }
    }
    return 0;
}

/* once, from the game thread, after the log and the threads exist */
void hle_vita_hitch_start(void)
{
    if (started || !opt_ms) { if (!started) LOG("HITCH: freeze detector off (--hitch 0)\n"); started = 1; return; }
    started = 1;
    SceUID th = sceKernelCreateThread("ps2rc_hitch", hitch_main, 0x10000118, 0x4000, 0,
                                      SCE_KERNEL_CPU_MASK_USER_1 | SCE_KERNEL_CPU_MASK_USER_2, NULL);
    if (th < 0 || sceKernelStartThread(th, 0, NULL) < 0) { LOG("HITCH: no thread (%08x)\n", (unsigned)th); return; }
    hle_vita_thr_note("hitch", th);
    LOG("HITCH: freeze detector on (--hitch %d ms; 0 = off), one block per 5 s at most%s\n", opt_ms, opt_test_at >= 0 ? " (--hitchtest)" : "");
}
