/* hle_bootpace.c - the boot / loading screens paced to the real clock.
 * See hle_bootpace.h for the keys. The real clock is the platform's pacing clock (hle_plat_pace_now_us: PSP = system time -
 * boot - movie time), the one hle_plat_pace waits for; forgiving lag = moving that clock back (hle_plat_pace_adjust),
 * the same mechanism as the x_pace (hle_bl.c), here only before the first main-loop iteration.
 * With x_bootpace=0 (default) and no host simulation variables, hle_bootpace_on drops to 0 at the first time charge and
 * nothing here runs again (no log line either).
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "hle.h"
#include "hle_plat.h"
#include "hle_fast.h"
#include "hle_bootpace.h"
#ifndef HLE_BUILD_ID
#define HLE_BUILD_ID "DEV"
#endif
#ifndef HLE_PSP
#include <time.h>
#endif

int hle_bootpace_on = 1;
static int mode, o_lag_ms = 100, o_max_ms = 250, done;
static uint32_t ctr, per = 64;
static uint64_t st_forgiven_us, st_forgive_n, st_jumps, st_jump_cyc, st_syncs;

static uint64_t us_to_cyc(uint64_t us) { return us / 1000000u * EE_HZ + us % 1000000u * EE_HZ / 1000000u; }
static uint64_t cyc_to_us(uint64_t c) { return c / EE_HZ * 1000000u + c % EE_HZ * 1000000u / EE_HZ; }

#ifndef HLE_PSP
static double sim_k, sim_idle, sim_t0 = -1, sim_work, tl_last = -1;
static FILE *tl;
static void sim_init(void)
{
    const char *k = getenv("HLE_BN_SIMK"), *t = getenv("HLE_BN_TIMELINE"), *id = getenv("HLE_BN_SIMIDLE");
    if (k && *k) sim_k = atof(k);
    if (id && *id) sim_idle = atof(id) / 1e6;
    if (t && *t) tl = fopen(t, "w");
    if (sim_k > 0 || sim_idle > 0 || tl)
        LOG("boot pacing: host simulation - guest work x%.2f of its virtual time, %.0f us per idle jump before "
            "the main loop%s%s\n", sim_k, sim_idle * 1e6, tl ? ", timeline to " : "", tl ? t : "");
}
static void sim_charge(uint64_t cycles)
{
    double now = hle_host_seconds();
    if (tl && now - tl_last >= 0.005) {
        tl_last = now;
        fprintf(tl, "%.6f %.6f %llu\n", now, (double)hle_vtime / EE_HZ, (unsigned long long)hle_mainloop_iters);
    }
    if (sim_k <= 0 || hle_mainloop_iters) return;
    if (sim_t0 < 0) sim_t0 = now;
    sim_work += sim_k * (double)cycles / EE_HZ;
    double due = sim_t0 + sim_work;
    if (due > now + 0.002) {                            /* sleep in >= 2 ms pieces (cheap) */
        double d = due - now;
        struct timespec ts = {(time_t)d, (long)((d - (time_t)d) * 1e9)};
        nanosleep(&ts, NULL);
    }
}
#endif

static void init(void)
{
    mode = hle_x_opt("bootpace", 0);
    if (mode < 0 || mode > 2) mode = 0;
    o_lag_ms = hle_x_opt("bootlag", 100);
    o_max_ms = hle_x_opt("pacemax", 250);
    int p = hle_x_opt("paceper", 64);
    per = p > 0 ? (uint32_t)p : 64u;
    if (o_lag_ms < 0) o_lag_ms = 0;
    if (o_max_ms < 0) o_max_ms = 0;
    hle_bootpace_on = mode != 0;
#ifndef HLE_PSP
    sim_init();
    if (sim_k > 0 || sim_idle > 0 || tl) hle_bootpace_on = 1;
#endif
    if (mode)
        LOG("config: x_bootpace=%d (%s) x_bootlag=%d x_pacemax=%d x_paceper=%u - until the first main-loop "
            "iteration\n", mode, mode == 2 ? "real time" : "no debt", o_lag_ms, o_max_ms, (unsigned)per);
}

static void end_boot(void)
{
    done = 1;
    int64_t lag = (int64_t)hle_plat_pace_now_us() - (int64_t)cyc_to_us(hle_vtime);
    if (mode)
        LOG("boot pacing: x_bootpace=%d: at the first main-loop iteration (vtime %.3f s, real %.1f s) the real "
            "clock was %lld ms %s virtual time; lag forgiven %.2f s (%llu times at idle points), catch-up %.2f s in %llu "
            "jumps (%llu real-clock checks)\n", mode, (double)hle_vtime / EE_HZ, hle_host_seconds(),
            (long long)((lag < 0 ? -lag : lag) / 1000), lag < 0 ? "behind" : "ahead of",
            (double)st_forgiven_us / 1e6, (unsigned long long)st_forgive_n, (double)st_jump_cyc / EE_HZ,
            (unsigned long long)st_jumps, (unsigned long long)st_syncs);
}

static void forgive(uint64_t keep_us, uint64_t due_us)
{
    uint64_t now = hle_plat_pace_now_us();
    if (now <= due_us || now - due_us <= keep_us) return;
    uint64_t f = now - due_us - keep_us;
    hle_plat_pace_adjust((int64_t)f);
    st_forgiven_us += f;
    st_forgive_n++;
}

static void rt_sync(void)                               /* mode 2: virtual time follows the real clock (cf. hle_bl.c) */
{
    st_syncs++;
    uint64_t now = hle_plat_pace_now_us(), v = cyc_to_us(hle_vtime);
    if (now <= v) return;
    uint64_t lag = now - v, max = (uint64_t)o_max_ms * 1000u;
    if (lag > max) {
        hle_plat_pace_adjust((int64_t)(lag - max));
        st_forgiven_us += lag - max;
        lag = max;
    }
    uint64_t c = us_to_cyc(lag);
    hle_vtime += c;                                     /* the caller (hle_time_charge) processes the due events */
    st_jump_cyc += c;
    st_jumps++;
}

/* --rtclock (hle_bootpace.h): the whole run's real-time clock */
int hle_rtclock_on, hle_rtclock_max_ms = 250;
static uint64_t rc_forgiven_us, rc_forgive_n, rc_jumps, rc_jump_cyc, rc_syncs;
/* --rtrec / --rtplay (hle_bootpace.h): the --rtclock jumps recorded and replayed.
 * File: text header lines ending with "#end\n", then records. A record = varint tag (bits 0-1 type, the rest the
 * number of checks since the previous record), then its fields as varints:
 *   0 JUMP  lag_us          (this check jumped by min(us_to_cyc(lag_us), half a VBlank) cycles)
 *   1 CHECK frame vtime     (hle_frame and hle_vtime at the check, before its jump)
 *   2 MARK  n frame         (the user's n-th mark; the check is the one before the mark)
 *   3 END                   (a clean end) */
#define RTLOG_CHECK_EVERY 1024u
int hle_rtlog_mode;
const char *hle_rtlog_dir;
void (*hle_rtlog_on_mark)(unsigned n, uint64_t frame);
static char rl_name[256];
static int rl_want, rl_opened;                          /* 1 rec, 2 play (from the options); the file opened */
static FILE *rl_f;
static uint64_t rl_last_key, rl_n_jump, rl_n_check, rl_n_mark, rl_bad, rl_flush_frame;
static uint64_t rl_next_key, rl_next_type, rl_next_a, rl_next_b;   /* playing: the next record */
static int rl_eof;
int hle_rtlog_arg(int argc, char **argv, int *i)
{
    if (*i + 1 >= argc) return 0;
    const char *a = argv[*i];
    if (!strcmp(a, "--rtrec")) rl_want = 1;
    else if (!strcmp(a, "--rtplay")) rl_want = 2;
    else return 0;
    snprintf(rl_name, sizeof rl_name, "%s", argv[++*i]);
    return 1;
}
void hle_rtlog_set_rec(const char *name) { snprintf(rl_name, sizeof rl_name, "%s", name); rl_want = 1; }
const char *hle_rtlog_name(void) { return rl_want ? rl_name : NULL; }
static void put_v(uint64_t v)
{
    uint8_t b[10];
    int n = 0;
    do { b[n] = (uint8_t)(v & 0x7F); v >>= 7; if (v) b[n] |= 0x80; n++; } while (v);
    fwrite(b, 1, (size_t)n, rl_f);
}
static int get_v(uint64_t *v)
{
    uint64_t r = 0;
    for (int sh = 0; sh < 64; sh += 7) {
        int c = getc(rl_f);
        if (c == EOF) return 0;
        r |= (uint64_t)(c & 0x7F) << sh;
        if (!(c & 0x80)) { *v = r; return 1; }
    }
    return 0;
}
static void put_tag(unsigned type)
{
    put_v((rc_syncs - rl_last_key) << 2 | type);
    rl_last_key = rc_syncs;
}
static void rl_read_next(void)
{
    uint64_t t;
    rl_next_a = rl_next_b = 0;
    if (rl_eof || !get_v(&t)) { rl_eof = 1; return; }
    rl_next_type = t & 3;
    rl_next_key = rl_last_key + (t >> 2);
    rl_last_key = rl_next_key;
    int ok = 1;
    if (rl_next_type == 0) ok = get_v(&rl_next_a);
    else if (rl_next_type == 1 || rl_next_type == 2) ok = get_v(&rl_next_a) && get_v(&rl_next_b);
    else rl_eof = 1;                                    /* END */
    if (!ok) rl_eof = 1;
}
static void rtlog_open(void)
{
    rl_opened = 1;
    if (!rl_want) return;
    char path[400];
    snprintf(path, sizeof path, "%s%s", hle_rtlog_dir && !strchr(rl_name, ':') && rl_name[0] != '/' ? hle_rtlog_dir : "",
             rl_name);
    if (rl_want == 1) {
        if (!(rl_f = fopen(path, "wb"))) { LOG("rtlog: --rtrec: cannot create %s: not recorded\n", path); return; }
        setvbuf(rl_f, NULL, _IOFBF, 64 * 1024);
        fprintf(rl_f, "# ps2rc rtclock recording (--rtrec): the --rtclock jumps of a run, for --rtplay\n"
                      "# build: %s\n# rtclockmax: %d\n# per: %u\n#end\n", HLE_BUILD_ID, hle_rtclock_max_ms,
                (unsigned)hle_rtpace_per);
        hle_rtlog_mode = 1;
        LOG("rtlog: --rtrec: recording the --rtclock jumps to %s\n", path);
    } else {
        if (!(rl_f = fopen(path, "rb"))) { LOG("rtlog: --rtplay: cannot open %s: the run follows the real clock\n", path); return; }
        char line[256];
        int maxms = -1;
        unsigned per = 0;
        while (fgets(line, sizeof line, rl_f) && strcmp(line, "#end\n")) {
            if (!strncmp(line, "# rtclockmax: ", 14)) maxms = atoi(line + 14);
            else if (!strncmp(line, "# per: ", 7)) per = (unsigned)atoi(line + 7);
            else if (!strncmp(line, "# build: ", 9)) LOG("rtlog: --rtplay: %s recorded on %s", rl_name, line + 9);
        }
        if (per && per != hle_rtpace_per)
            LOG("rtlog: --rtplay: WARNING: recorded with %u time charges per check, this run %u: will not follow\n", per,
                (unsigned)hle_rtpace_per);
        if (maxms >= 0) hle_rtclock_max_ms = maxms;
        setvbuf(rl_f, NULL, _IOFBF, 64 * 1024);
        hle_rtlog_mode = 2;
        rl_read_next();
        LOG("rtlog: --rtplay: the --rtclock jumps come from %s (no clock read)\n", path);
    }
}
static void rtlog_rec_check(void)
{
    if (rc_syncs % RTLOG_CHECK_EVERY) return;
    put_tag(1);
    put_v(hle_frame);
    put_v(hle_vtime);
    rl_n_check++;
    if (hle_frame - rl_flush_frame >= 300) { rl_flush_frame = hle_frame; fflush(rl_f); }   /* (~5 s: a crash loses little) */
}
static void rtlog_rec_jump(uint64_t lag)
{
    put_tag(0);
    put_v(lag);
    rl_n_jump++;
}
void hle_rtlog_mark(unsigned n)
{
    LOG("MARK %u: frame %llu, vtime %llu (%.3f s), rtclock check %llu\n", n, (unsigned long long)hle_frame,
        (unsigned long long)hle_vtime, (double)hle_vtime / EE_HZ, (unsigned long long)rc_syncs);
    if (hle_rtlog_mode != 1) return;
    put_tag(2);
    put_v(n);
    put_v(hle_frame);
    rl_n_mark++;
    fflush(rl_f);
}
static uint64_t rtlog_play(void)                        /* this check's lag (us; 0 = no jump) */
{
    uint64_t lag = 0;
    while (!rl_eof && rl_next_key <= rc_syncs) {
        if (rl_next_key < rc_syncs) {                   /* (cannot happen when in step: checks are counted alike) */
            if (rl_bad++ < 10) LOG("RTPLAY OUT OF STEP: a record for check %llu met at check %llu\n",
                                   (unsigned long long)rl_next_key, (unsigned long long)rc_syncs);
        } else if (rl_next_type == 0) {
            lag = rl_next_a;
            rl_n_jump++;
        } else if (rl_next_type == 1) {
            rl_n_check++;
            if ((rl_next_a != hle_frame || rl_next_b != hle_vtime) && rl_bad++ < 10)
                LOG("RTPLAY OUT OF STEP at check %llu: recorded frame %llu vtime %llu, this run frame %llu vtime %llu\n",
                    (unsigned long long)rc_syncs, (unsigned long long)rl_next_a, (unsigned long long)rl_next_b,
                    (unsigned long long)hle_frame, (unsigned long long)hle_vtime);
        } else if (rl_next_type == 2) {
            rl_n_mark++;
            LOG("RTPLAY MARK %llu reached: frame %llu (recorded frame %llu), vtime %llu (%.3f s)\n",
                (unsigned long long)rl_next_a, (unsigned long long)hle_frame, (unsigned long long)rl_next_b,
                (unsigned long long)hle_vtime, (double)hle_vtime / EE_HZ);
            if (hle_rtlog_on_mark) hle_rtlog_on_mark((unsigned)rl_next_a, hle_frame);
        }
        rl_read_next();
        if (rl_eof)
            LOG("rtlog: --rtplay: the recording ends at check %llu (frame %llu, vtime %.3f s): %llu jumps, %llu checks "
                "(%llu out of step), %llu marks; no jumps from here on\n", (unsigned long long)rc_syncs,
                (unsigned long long)hle_frame, (double)hle_vtime / EE_HZ, (unsigned long long)rl_n_jump,
                (unsigned long long)rl_n_check, (unsigned long long)rl_bad, (unsigned long long)rl_n_mark);
    }
    return lag;
}
void hle_rtlog_close(void)
{
    if (!rl_f) return;
    if (hle_rtlog_mode == 1) {
        put_tag(3);
        LOG("rtlog: --rtrec: %llu jumps, %llu checks, %llu marks recorded (%llu rtclock checks; %ld bytes)\n",
            (unsigned long long)rl_n_jump, (unsigned long long)rl_n_check, (unsigned long long)rl_n_mark,
            (unsigned long long)rc_syncs, ftell(rl_f));
    } else if (!rl_eof)
        LOG("rtlog: --rtplay: run ended before the recording (check %llu): %llu jumps, %llu checks (%llu out of step), "
            "%llu marks\n", (unsigned long long)rc_syncs, (unsigned long long)rl_n_jump, (unsigned long long)rl_n_check,
            (unsigned long long)rl_bad, (unsigned long long)rl_n_mark);
    fclose(rl_f);
    rl_f = NULL;
    hle_rtlog_mode = 0;
}

void hle_rtclock_start(void)
{
    if (!hle_rtclock_on) return;
    if (hle_rtclock_max_ms < 0) hle_rtclock_max_ms = 0;
    hle_rtpace_mode = 2;
    LOG("config: --rtclock 1 --rtclockmax %d: virtual time follows the real clock (checks every %u time charges)\n",
        hle_rtclock_max_ms, (unsigned)hle_rtpace_per);
}
static uint64_t rtlog_play(void);
static void rtlog_open(void);
static void rtlog_rec_check(void);
static void rtlog_rec_jump(uint64_t lag);
void hle_rtclock_sync(void)
{
    rc_syncs++;
    uint64_t lag;
    if (__builtin_expect(rl_want && !rl_opened, 0)) rtlog_open();   /* (at the first check: the platform has named it) */
    if (hle_rtlog_mode == 2) {                          /* --rtplay: the recorded jump, no clock */
        if (!(lag = rtlog_play())) return;
    } else {
        if (hle_rtlog_mode == 1) rtlog_rec_check();
        uint64_t now = hle_plat_pace_now_us(), v = cyc_to_us(hle_vtime);
        if (now <= v) return;
        lag = now - v;
        uint64_t max = (uint64_t)hle_rtclock_max_ms * 1000u;
        if (lag > max) {
            hle_plat_pace_adjust((int64_t)(lag - max));
            rc_forgiven_us += lag - max;
            rc_forgive_n++;
            lag = max;
        }
        if (hle_rtlog_mode == 1) rtlog_rec_jump(lag);
    }
    uint64_t c = us_to_cyc(lag);
    /* at most half a VBlank per check: several VBlanks due at once would raise the VBlank interrupt several times
       before it is delivered (the INTC bit coalesces them: the game would count one); the rest of the lag is taken
       by the next checks (~50 per game frame) */
    uint64_t step = EE_HZ / (uint64_t)(hle_vblank_hz > 0 ? hle_vblank_hz : 60) / 2;
    if (c > step) c = step;
    hle_vtime += c;                                     /* the caller (hle_time_charge) processes the due events */
    rc_jump_cyc += c;
    rc_jumps++;
}
void hle_rtclock_report(void)
{
    if (!hle_rtclock_on) return;
    hle_rtlog_close();
    LOG("rtclock: real %.1f s, virtual %.3f s; catch-up %.2f s of virtual time in %llu jumps (%llu checks), lag forgiven "
        "%.2f s (%llu times, --rtclockmax %d ms)\n", hle_host_seconds(), (double)hle_vtime / EE_HZ,
        (double)rc_jump_cyc / EE_HZ, (unsigned long long)rc_jumps, (unsigned long long)rc_syncs,
        (double)rc_forgiven_us / 1e6, (unsigned long long)rc_forgive_n, hle_rtclock_max_ms);
}

void hle_bootpace_charge(uint64_t cycles)
{
    static int read;
    if (!read) { read = 1; init(); if (!hle_bootpace_on) return; }   /* first call: read the keys */
#ifndef HLE_PSP
    sim_charge(cycles);
#else
    (void)cycles;
#endif
    if (done) return;
    if (hle_mainloop_iters) {
        end_boot();
#ifndef HLE_PSP
        if (tl) return;                                 /* the timeline keeps sampling the main loop */
#endif
        hle_bootpace_on = 0;
        return;
    }
    if (mode == 2 && ++ctr >= per) { ctr = 0; rt_sync(); }
}

void hle_bootpace_pace(uint64_t vtime)
{
#ifndef HLE_PSP
    if (sim_idle > 0 && !hle_mainloop_iters) {         /* host simulation: the PSP's real cost of an idle wake-up */
        struct timespec ts = {0, (long)(sim_idle * 1e9)};
        nanosleep(&ts, NULL);
    }
#endif
    if (!mode || done || hle_mainloop_iters) return;
    forgive((uint64_t)(mode == 1 ? o_lag_ms : o_max_ms) * 1000u, cyc_to_us(vtime));
}

/* --ffwd (hle_bootpace.h): hold-to-fast-forward, the core's part (when; the pack does the how) */
int hle_ffwd_rate;
volatile int hle_ffwd_held;
#define FFWD_MAX_AT 32
static struct { uint64_t f0, f1; } ffwd_at[FFWD_MAX_AT];
static int n_ffwd_at;
int hle_ffwd_arg(int argc, char **argv, int *i)
{
    if (*i + 1 >= argc) return 0;
    const char *a = argv[*i], *v = argv[*i + 1];
    if (!strcmp(a, "--ffwd")) {
        hle_ffwd_rate = atoi(v);
        if (hle_ffwd_rate < 0) hle_ffwd_rate = 0;
        if (hle_ffwd_rate > 8) hle_ffwd_rate = 8;
    } else if (!strcmp(a, "--ffwd-at")) {
        for (const char *s = v; *s && n_ffwd_at < FFWD_MAX_AT;) {
            unsigned long long f0, f1;
            int n = 0;
            if (sscanf(s, "%llu-%llu%n", &f0, &f1, &n) != 2) break;
            ffwd_at[n_ffwd_at].f0 = f0, ffwd_at[n_ffwd_at].f1 = f1, n_ffwd_at++;
            s += n;
            if (*s == ',') s++;
        }
    } else return 0;
    (*i)++;
    return 1;
}
int hle_ffwd_opt(void) { return hle_ffwd_rate; }
int hle_ffwd_now(void)
{
    if (hle_ffwd_rate <= 0) return 0;
    if (hle_ffwd_held) return hle_ffwd_rate;
    uint64_t f = hle_frame;
    for (int k = 0; k < n_ffwd_at; k++)
        if (f >= ffwd_at[k].f0 && f < ffwd_at[k].f1) return hle_ffwd_rate;
    return 0;
}
