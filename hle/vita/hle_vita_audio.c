/* hle_vita_audio.c - the game's sound on the Vita: the mixer (hle_snd.c) on a core of its own, sceAudioOut's MAIN port.
 *
 *   game thread (core 0)                 mixer thread "ps2rc_sndmix"            output thread "ps2rc_sndout"
 *   voice model + command ring  ------>  hle_snd_pump every ~4 ms (or at  -->   as_hop (AudioStretch: real time) ->
 *   (lockstep, virtual time)             once for an SPU RAM barrier):          sceAudioOutOutput, MAIN port, 48 kHz,
 *                                        48 kHz mix -> AsRing                   512 frames (10.7 ms) per block
 *
 * The mix is made at 48 kHz (the SPU2's rate) and played at 48 kHz (the MAIN port's only rate): no resampling. Both
 * threads sit on one core (--sndcore, default 1: the VIF1 thread's, which has room since the native renderers), at a
 * priority above the game's threads (0x40 output, 0x41 mixer: 0x40 is the highest a user thread may take); the output thread sleeps in sceAudioOutOutput, the mixer in a semaphore wait.
 * The movie player (pack ff12_fmv.c) has its own BGM port: both can play at once.
 * args.txt: --snd 0|1|2 (0 off: the voice model runs state-only, nothing is heard; 1 on, time-stretch while the game
 * runs slower than real time; 2 on, no stretch: what is produced plays at 1x, gaps otherwise), --sndcore 0|1|2,
 * --sndlat MS (the fill kept ahead, default 100), --sndvol 0..32768 (the port volume).
 */
#include <psp2/audioout.h>
#include <psp2/kernel/processmgr.h>
#include <psp2/kernel/threadmgr.h>
#include <psp2/kernel/cpu.h>
#include <stdlib.h>
#include <string.h>
#include "hle.h"
#include "hle_snd.h"
#include "audio_stretch.h"

int hle_vita_snd_log = 0;                     /* --sndlog 1: SNDSEC lines (stretch, production, fill, backlog) each second */
/* --sndmask: the sound threads' CPU affinity (0: --sndcore's one core). Default cores 0-2 (0x70000): pinned to core 1
   the mixer took VIF1's time in VIF1-bound scenes (g5 dissolve 81.4 -> 71.2 %); floating, 81.2 % (placement A/B 2026-11-03) */
int hle_vita_snd_mask = -1;                     /* default -1 (adaptive) since 2026-11-21: starts on cores 0-2; a pack without the placement rule never moves it */
/* --sndmask -1 (batch 9 MX1): adaptive - starts on cores 0-2; the pack's per-vblank rule (hle_vita_snd_place) moves the mixer
   (and the output thread unless --sndoutmask) between 0x30000 (off the GS thread's core 2) and 0x70000 */
static int snd_adapt, snd_cur_mask;
static uint64_t snd_adapt_t, snd_adapt_n;
int hle_vita_snd_opt = 0, hle_vita_snd_core = 1, hle_vita_snd_lat_ms = 100, hle_vita_snd_vol = 32768;
/* the mixer's priority: --sndprio (default below the game's threads: it takes core 1's idle time, VIF1 first) and
   --sndboost, taken while the output's fill is under half the target (0 = never; 0x40 is the highest a user thread
   may take). The golden 5 runs: above VIF1 always -1.8 points; below it always: 10 s dropped, 74 underruns. */
int hle_vita_snd_prio = 0x10000110, hle_vita_snd_boost = 0x41;
uint32_t hle_vita_snd_back = 1600;            /* --sndback: the mixer's backlog (samples) that boosts it; 33 ms */

#define RATE 48000u
#define RING_FRAMES 32768u                                     /* 683 ms at 48 kHz (128 KB) */
#define MIX_POLL_US 4000u
#define EV_MAX 96u

static struct {
    AsRing ring;
    AudioStretch st;
    int16_t out[2][AS_HOP * 2];
    int port;
    SceUID th_mix, th_out, sema;
    volatile int stop;
    uint64_t pushed, lost, mix_us, mix_calls, mix_frames, out_blocks, out_wait_us, out_busy_us, t_start;
    uint64_t boosts, boost_hops, out_hop_cpu;            /* out_hop_cpu: --sndprof, as_hop's CPU time (us) */
    int boosted;
    volatile int paused, resync;                           /* hle_vita_audio_pause / _resync (the lifecycle) */
    uint32_t last_drops, last_under, nev, ev[96][4];       /* frame, 1 drop / 0 underrun, backlog, fill */
} A = {.port = -1, .th_mix = -1, .th_out = -1, .sema = -1};

/* the mixer thread's output */
static void snd_out(const int16_t *s, unsigned n)
{
    uint32_t w = as_ring_write(&A.ring, s, n);
    A.pushed += w;
    A.lost += n - w;
}

/* the game thread: wake the mixer now (a barrier, or the ring full) */
static void snd_kick(void)
{
    if (A.sema >= 0) sceKernelSignalSema(A.sema, 1);
}

static int snd_prof_out;                                       /* --sndprof: the output thread's as_hop CPU time too */
/* the calling thread's CPU time (run clocks, us): x_sndprof's stage split in the mixer */
static uint64_t snd_cpu_us(void)
{
    SceKernelThreadInfo ti;
    ti.size = sizeof ti;
    if (sceKernelGetThreadInfo(sceKernelGetThreadId(), &ti) < 0) return 1;
    return (uint64_t)ti.runClocks + 1u;
}

static int mix_main(SceSize args, void *argp)
{
    (void)args; (void)argp;
    while (!A.stop) {
        SceUInt to = A.paused ? 100000u : MIX_POLL_US;       /* (paused: the game makes nothing; a slow poll) */
        sceKernelWaitSema(A.sema, 1, &to);
        uint64_t t0 = sceKernelGetProcessTimeWide();
        unsigned f = hle_snd_pump();
        if (f) {
            A.mix_us += sceKernelGetProcessTimeWide() - t0;
            A.mix_calls++;
            A.mix_frames += f;
        }
    }
    return 0;
}

static int out_main(SceSize args, void *argp)
{
    (void)args; (void)argp;
    uint64_t last = sceKernelGetProcessTimeWide(), carry = 0;
    int cur = 0;
    while (!A.stop) {
        if (A.paused) {                                        /* the lifecycle's pause: no output, the port idle */
            sceKernelDelayThread(20000);
            continue;
        }
        if (A.resync) { A.resync = 0; last = sceKernelGetProcessTimeWide(); carry = 0; }   /* (a pause / sleep is not
                                                                                             elapsed playing time) */
        uint64_t t = sceKernelGetProcessTimeWide();
        uint64_t f = (t - last) * RATE + carry;                /* real time since the last hop, in output frames */
        last = t;
        uint32_t elapsed = (uint32_t)(f / 1000000u);
        carry = f % 1000000u;
        int16_t *o = A.out[cur];
        uint64_t c0 = snd_prof_out ? snd_cpu_us() : 0;
        as_hop(&A.st, o, elapsed);                             /* (silence while prebuffering: the port keeps time) */
        if (c0) A.out_hop_cpu += snd_cpu_us() - c0;
        if (hle_vita_snd_boost) {                              /* the mixer's priority follows its backlog and the fill */
            uint32_t fill = as_fill(&A.st), back = hle_snd_backlog();
            /* (the backlog first: a starved mixer looks to AudioStretch like slow production - the fill holds while
               the stretch grows - and its catch-up later arrives as one burst that is cut: G's drops) */
            if (!A.boosted && (back > hle_vita_snd_back || fill < A.st.target / 2u)) {
                sceKernelChangeThreadPriority(A.th_mix, hle_vita_snd_boost);
                A.boosted = 1;
                A.boosts++;
            } else if (A.boosted && back < hle_vita_snd_back / 2u && fill >= A.st.target) {
                sceKernelChangeThreadPriority(A.th_mix, hle_vita_snd_prio);
                A.boosted = 0;
            }
            A.boost_hops += A.boosted;
        }
        if (hle_vita_snd_log && A.out_blocks % 94u == 0) {     /* --sndlog 1: once a second (94 x 10.7 ms) */
            LOG("SNDSEC f%u stretch %.2f prod %.2f fill %u back %u boost %d under %u drop %u\n", (unsigned)hle_frame,
                A.st.s / 65536.0, A.st.p / 65536.0, as_fill(&A.st), hle_snd_backlog(), A.boosted, A.st.st.underruns,
                A.st.st.drops);
        }
        if (A.st.st.drops != A.last_drops || A.st.st.underruns != A.last_under) {   /* where they happen */
            if (A.nev < EV_MAX) {
                A.ev[A.nev][0] = (uint32_t)hle_frame;
                A.ev[A.nev][1] = A.st.st.drops != A.last_drops ? 1u : 0u;
                A.ev[A.nev][2] = hle_snd_backlog();
                A.ev[A.nev][3] = as_fill(&A.st);
                A.nev++;
            }
            A.last_drops = A.st.st.drops, A.last_under = A.st.st.underruns;
        }
        uint64_t t1 = sceKernelGetProcessTimeWide();
        A.out_busy_us += t1 - t;
        sceAudioOutOutput(A.port, o);                          /* blocks until the previous block has played */
        A.out_wait_us += sceKernelGetProcessTimeWide() - t1;
        A.out_blocks++;
        cur ^= 1;
    }
    sceAudioOutOutput(A.port, NULL);
    return 0;
}

static void idle_mark(void);

/* --sndoutmask M: the output thread's cores (priority 0x40, above every emulator thread) apart from the mixer's; 0 = the
   mixer's mask (as before) */
static int snd_out_mask, snd_seek_first = 1;              /* (--sndseek: Vita default 1 since 2026-11-20, batch 6 A4: the same grains) */
int hle_vita_snd_arg(int argc, char **argv, int *i)
{
    const char *a = argv[*i];
    if (*i + 1 >= argc) return 0;
    if (!strcmp(a, "--snd")) hle_vita_snd_opt = atoi(argv[++*i]);
    else if (!strcmp(a, "--sndcore")) hle_vita_snd_core = atoi(argv[++*i]);
    else if (!strcmp(a, "--sndlat")) hle_vita_snd_lat_ms = atoi(argv[++*i]);
    else if (!strcmp(a, "--sndvol")) hle_vita_snd_vol = atoi(argv[++*i]);
    else if (!strcmp(a, "--sndprio")) hle_vita_snd_prio = (int)strtol(argv[++*i], NULL, 0);
    else if (!strcmp(a, "--ioptick")) {                       /* core hle_iop_rt.c x_ioptick: 0 = the old batched IOP timers
                                                                  (goldens recorded before 2026-11-03 replay in step) */
        extern int hle_x_set(const char *, int);
        hle_x_set("ioptick", atoi(argv[++*i]));
    }
    else if (!strcmp(a, "--sndsimd") || !strcmp(a, "--sndcull") || !strcmp(a, "--sndsum") || !strcmp(a, "--ioprof") ||
             !strcmp(a, "--sndprof") || !strcmp(a, "--sndspan") || !strcmp(a, "--sndrevq") ||
             !strcmp(a, "--spuskip") || !strcmp(a, "--spulazy") || !strcmp(a, "--iopfncache") ||
             !strcmp(a, "--cregsgen") || !strcmp(a, "--ioptimer")) {   /* core hle_snd.c x_sndsimd / x_sndcull / x_sndprof; hle_spu2.c x_spuskip / x_spulazy,
                                                                     hle_iop_rt.c x_iopfncache / x_cregsgen / x_ioptimer (default 0) */
        extern int hle_x_set(const char *, int);
        hle_x_set(a + 2, atoi(argv[++*i]));
        if (!strcmp(a, "--sndprof")) snd_prof_out = atoi(argv[*i]);
    }
    else if (!strcmp(a, "--sndlog")) hle_vita_snd_log = atoi(argv[++*i]);
    else if (!strcmp(a, "--sndmask")) hle_vita_snd_mask = (int)strtol(argv[++*i], NULL, 0);
    else if (!strcmp(a, "--sndback")) hle_vita_snd_back = (uint32_t)atoi(argv[++*i]);
    else if (!strcmp(a, "--sndboost")) hle_vita_snd_boost = (int)strtol(argv[++*i], NULL, 0);
    else if (!strcmp(a, "--sndseek")) snd_seek_first = atoi(argv[++*i]);   /* A4: audio_stretch seek_first */
    else if (!strcmp(a, "--sndoutmask")) snd_out_mask = (int)strtol(argv[++*i], NULL, 0);
    else return 0;
    return 1;
}

void hle_vita_audio_init(void)
{
    idle_mark();
    hle_snd_opt = 0;
    if (!hle_vita_snd_opt) { LOG("VITA snd: off (--snd 1 to hear the game; the voice model runs state-only)\n"); return; }
    int16_t *buf = malloc(RING_FRAMES * 4u);
    if (!buf) { LOG("VITA snd: no memory for the ring: off\n"); return; }
    as_ring_init(&A.ring, buf, RING_FRAMES);
    as_init(&A.st, &A.ring, hle_vita_snd_opt == 2 ? AS_GAP : AS_STRETCH, (uint32_t)hle_vita_snd_lat_ms * RATE / 1000u,
            4u * AS_ONE);
    A.st.seek_first = snd_seek_first;
    A.port = sceAudioOutOpenPort(SCE_AUDIO_OUT_PORT_TYPE_MAIN, AS_HOP, RATE, SCE_AUDIO_OUT_MODE_STEREO);
    if (A.port < 0) {
        LOG("VITA snd: sceAudioOutOpenPort(MAIN, %u, %u Hz) failed %08x: off\n", AS_HOP, RATE, (unsigned)A.port);
        free(buf);
        A.port = -1;
        return;
    }
    int vol[2] = {hle_vita_snd_vol, hle_vita_snd_vol};
    sceAudioOutSetVolume(A.port, SCE_AUDIO_VOLUME_FLAG_L_CH | SCE_AUDIO_VOLUME_FLAG_R_CH, vol);
    /* --sndcore 3: the system-reserved core (SCE_KERNEL_CPU_MASK_SYSTEM; ~79 % idle in golden 5 while cores 0-2 were
       ~23 % idle each); if the kernel refuses it, core 1 */
    static const int masks[4] = {SCE_KERNEL_CPU_MASK_USER_0, SCE_KERNEL_CPU_MASK_USER_1, SCE_KERNEL_CPU_MASK_USER_2,
                                 SCE_KERNEL_CPU_MASK_SYSTEM};
    int mask = masks[(unsigned)hle_vita_snd_core & 3u];
    /* --sndmask (e.g. 0x50000 = cores 0 and 2): the threads float over those cores - in VIF1-bound scenes core 1 has
       no idle time, and a mixer pinned there took it from VIF1 (g5 dissolve: 82.0 -> 71.3 %) */
    if (hle_vita_snd_mask == -1) { snd_adapt = 1; mask = SCE_KERNEL_CPU_MASK_USER_0 | SCE_KERNEL_CPU_MASK_USER_1 | SCE_KERNEL_CPU_MASK_USER_2; }
    else if (hle_vita_snd_mask) mask = hle_vita_snd_mask;
    snd_cur_mask = mask;
    A.sema = sceKernelCreateSema("ps2rc_snd", 0, 0, 1, NULL);
    A.th_mix = sceKernelCreateThread("ps2rc_sndmix", mix_main, hle_vita_snd_prio, 0x8000, 0, mask, NULL);
    if (A.th_mix < 0 && mask == SCE_KERNEL_CPU_MASK_SYSTEM) {
        LOG("VITA snd: the system core refused (%08x): core 1\n", (unsigned)A.th_mix);
        mask = SCE_KERNEL_CPU_MASK_USER_1;
        hle_vita_snd_core = 1;
        A.th_mix = sceKernelCreateThread("ps2rc_sndmix", mix_main, hle_vita_snd_prio, 0x8000, 0, mask, NULL);
    }
    A.th_out = sceKernelCreateThread("ps2rc_sndout", out_main, 0x40, 0x4000, 0, snd_out_mask ? snd_out_mask : mask, NULL);
    if (snd_out_mask) LOG("VITA snd: --sndoutmask %#x: the output thread's cores\n", (unsigned)snd_out_mask);
    { void hle_vita_thr_note(const char *, SceUID); hle_vita_thr_note("sndmix", A.th_mix); hle_vita_thr_note("sndout", A.th_out); }
    if (A.sema < 0 || A.th_mix < 0 || A.th_out < 0) {
        LOG("VITA snd: threads not created (sema %08x, mixer %08x, output %08x): off\n", (unsigned)A.sema,
            (unsigned)A.th_mix, (unsigned)A.th_out);
        if (A.th_mix >= 0) sceKernelDeleteThread(A.th_mix);
        if (A.th_out >= 0) sceKernelDeleteThread(A.th_out);
        if (A.sema >= 0) sceKernelDeleteSema(A.sema);
        A.th_mix = A.th_out = A.sema = -1;
        sceAudioOutReleasePort(A.port);
        A.port = -1;
        return;
    }
    static const HleSndPlat p = {snd_kick, snd_out, snd_cpu_us};
    hle_snd_set_plat(&p);
    hle_snd_opt = 1;
    A.t_start = sceKernelGetProcessTimeWide();
    int r1 = sceKernelStartThread(A.th_mix, 0, NULL), r2 = sceKernelStartThread(A.th_out, 0, NULL);
    if (r1 < 0 || r2 < 0) LOG("VITA snd: thread start %08x / %08x\n", (unsigned)r1, (unsigned)r2);
    LOG("VITA snd: on (%s), MAIN port %d, %u Hz, %u frames per block, latency %d ms, volume %d, threads on core %d, mask %#x\n",
        hle_vita_snd_opt == 2 ? "gap" : "time-stretch", A.port, RATE, AS_HOP, hle_vita_snd_lat_ms, hle_vita_snd_vol,
        hle_vita_snd_core, mask);
}

/* the lifecycle (hle_vita_life.c): on = the output stops after its block in flight (what is in the ring plays after the
   pause), the mixer polls slowly; off = it goes on, re-timed. resync: a system sleep is over (no elapsed time from it) */
void hle_vita_audio_pause(int on)
{
    if (on) A.paused = 1;
    else { A.resync = 1; A.paused = 0; }
}
void hle_vita_audio_resync(void) { A.resync = 1; }

/* --sndmask -1: the pack's rule asks for a mask (0x30000 / 0x70000); applied on a change, at most once a second (timing only:
   the mixer's work is the same wherever it runs). Returns the mask in force (0: not adaptive) */
int hle_vita_snd_place(int mask)
{
    if (!snd_adapt || A.th_mix < 0) return 0;
    if (mask != snd_cur_mask) {
        const uint64_t t = sceKernelGetProcessTimeWide();
        if (snd_adapt_t && t - snd_adapt_t < 1000000u) return snd_cur_mask;
        snd_adapt_t = t;
        if (sceKernelChangeThreadCpuAffinityMask(A.th_mix, mask) >= 0) {
            if (!snd_out_mask) sceKernelChangeThreadCpuAffinityMask(A.th_out, mask);
            snd_cur_mask = mask;
            snd_adapt_n++;
            LOG("VITA snd: mixer mask %#x (change %llu)\n", (unsigned)mask, (unsigned long long)snd_adapt_n);
        }
    }
    return snd_cur_mask;
}
uint64_t hle_vita_snd_place_changes(void) { return snd_adapt_n; }

/* the exit path: the threads ended and the port closed before the process goes */
/* a thread's CPU time (the kernel's run clock), us */
static uint64_t run_us(SceUID th)
{
    SceKernelThreadInfo ti;
    memset(&ti, 0, sizeof ti);
    ti.size = sizeof ti;
    if (sceKernelGetThreadInfo(th, &ti) < 0) return 0;
    return (uint64_t)ti.runClocks;
}

/* each CPU's idle time (the kernel's): which core has room */
static uint64_t idle0[4], idle_t0;
static void idle_mark(void)
{
    SceKernelSystemInfo si;
    memset(&si, 0, sizeof si);
    si.size = sizeof si;
    if (sceKernelGetSystemInfo(&si) < 0) return;
    for (int c = 0; c < 4; c++) idle0[c] = si.cpuInfo[c].idleClock;
    idle_t0 = sceKernelGetProcessTimeWide();
}
static void idle_log(void)
{
    SceKernelSystemInfo si;
    memset(&si, 0, sizeof si);
    si.size = sizeof si;
    if (!idle_t0 || sceKernelGetSystemInfo(&si) < 0) return;
    double t = (double)(sceKernelGetProcessTimeWide() - idle_t0);
    LOG("VITA snd: CPU idle over the run: core 0 %.1f %%, core 1 %.1f %%, core 2 %.1f %%, core 3 %.1f %% (active mask %x)\n",
        100.0 * (si.cpuInfo[0].idleClock - idle0[0]) / t, 100.0 * (si.cpuInfo[1].idleClock - idle0[1]) / t,
        100.0 * (si.cpuInfo[2].idleClock - idle0[2]) / t, 100.0 * (si.cpuInfo[3].idleClock - idle0[3]) / t,
        (unsigned)si.activeCpuMask);
}

void hle_vita_audio_stop(void)
{
    idle_log();
    if (A.th_out < 0) return;
    uint64_t cpu_mix = run_us(A.th_mix), cpu_out = run_us(A.th_out);
    LOG("VITA snd: thread CPU time (run clocks): mixer %.1f s, output %.1f s; mixer priority %#x, boost %#x: %llu "
        "boosts (backlog %u), %llu of %llu hops boosted\n", cpu_mix / 1e6, cpu_out / 1e6, hle_vita_snd_prio, hle_vita_snd_boost,
        (unsigned long long)A.boosts, hle_vita_snd_back, (unsigned long long)A.boost_hops, (unsigned long long)A.out_blocks);
    A.stop = 1;
    snd_kick();
    SceUInt to = 500000;
    sceKernelWaitThreadEnd(A.th_mix, NULL, &to);
    to = 500000;
    sceKernelWaitThreadEnd(A.th_out, NULL, &to);
    sceKernelDeleteThread(A.th_mix);
    sceKernelDeleteThread(A.th_out);
    A.th_mix = A.th_out = -1;
    if (A.port >= 0) sceAudioOutReleasePort(A.port);
    A.port = -1;
    double secs = (sceKernelGetProcessTimeWide() - A.t_start) / 1e6;
    const AsStats *s = &A.st.st;
    LOG("VITA snd: mixer %llu frames (%.1f s of sound) in %llu pumps, %.1f ms busy (%.2f %% of core %d over %.1f s, "
        "%.1f us per 1000 frames); ring %llu frames (lost %llu)\n",
        (unsigned long long)A.mix_frames, A.mix_frames / 48000.0, (unsigned long long)A.mix_calls, A.mix_us / 1000.0,
        secs > 0 ? A.mix_us / 1e4 / secs : 0.0, hle_vita_snd_core, secs,
        A.mix_frames ? A.mix_us * 1000.0 / (double)A.mix_frames : 0.0, (unsigned long long)A.pushed,
        (unsigned long long)A.lost);
    {
        static char line[4096];
        int o = snprintf(line, sizeof line, "VITA snd: drops (D) / underruns (U) at frame [backlog, fill]:");
        for (uint32_t k = 0; k < A.nev && o < (int)sizeof line - 48; k++)
            o += snprintf(line + o, sizeof line - o, " %c%u[%u,%u]", A.ev[k][1] ? 'D' : 'U', A.ev[k][0], A.ev[k][2], A.ev[k][3]);
        LOG("%s\n", line);
    }
    LOG("VITA snd: output %llu blocks, hops %u (sound %u, silent %u, unity %u), underruns %u, drops %u (%llu frames), "
        "stretch %.2f..%.2f (mean %.2f), fill mean %.0f frames; output thread busy %.1f ms, waited %.1f s in sceAudioOut\n",
        (unsigned long long)A.out_blocks, s->hops, s->hops_sound, s->hops_silent, s->hops_unity, s->underruns, s->drops,
        (unsigned long long)s->frames_dropped, s->s_min / 65536.0, s->s_max / 65536.0,
        s->hops_sound ? (double)s->s_sum / s->hops_sound / 65536.0 : 0.0,
        s->hops_sound ? (double)s->fill_sum / s->hops_sound : 0.0, A.out_busy_us / 1000.0, A.out_wait_us / 1e6);
    LOG("VITA snd: stretch search: %llu seeks, %llu coarse + %llu fine points compared (%.0f + %.0f per seek)%s\n",
        (unsigned long long)s->seeks, (unsigned long long)s->seek_coarse, (unsigned long long)s->seek_fine,
        s->seeks ? (double)s->seek_coarse / s->seeks : 0.0, s->seeks ? (double)s->seek_fine / s->seeks : 0.0, "");
    if (snd_prof_out)
        LOG("VITA snd prof: output thread CPU %.2f s, of it as_hop %.2f s (%.1f us per hop); the rest is sceAudioOut, "
            "the priority changes and the loop\n", cpu_out / 1e6, A.out_hop_cpu / 1e6,
            A.out_blocks ? (double)A.out_hop_cpu / A.out_blocks : 0.0);
}
