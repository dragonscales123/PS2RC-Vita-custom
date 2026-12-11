/* hle_bootpace.h - the boot / loading screens paced to the real clock.
 *
 * Why: the game's boot ends its guest work near virtual 5-10 s and its loading screens (with the loading music, an
 * sound-driver stream) then run until virtual ~40 s. On the PSP the CPU-bound init leaves virtual time 15-25 s BEHIND the
 * real clock, and pacing only ever waits (hle_plat_pace), so the loading screens ran unpaced at 4-6x real time (b52 HW:
 * vtime 10 -> 40 s in 5.2 s real). The IOP audio model renders virtual time, the output stage plays real time and
 * never faster than 1x (audio_stretch_min=100): the excess was cut (60-85 drops per 30 s) = the music jumping
 * forward = "the sound on the loading screen is sped up". the x_pace starts at the first main-loop iteration,
 * so it does not cover this phase.
 *
 * ps2rc.cfg keys (host: environment HLE_X_<KEY>), read at the first time charge; default = as before:
 *   x_bootpace=0|1|2  0 (default): as before. Only before the first main-loop iteration:
 *                     1 = no debt: at idle points lag above x_bootlag ms is forgiven - the loading screens run at 1x
 *                         real time after the slow init (the CPU-bound init itself is unchanged);
 *                     2 = real time (the x_pace=2 for the boot): additionally virtual time follows the real
 *                         clock while the guest works (every x_paceper time charges, jumps of at most x_pacemax ms),
 *                         so the loading screens' clock and the music advance with real time during the slow init too.
 *   x_bootlag=100     mode 1: lag kept at idle points (ms).
 *   (x_pacemax=250, x_paceper=64: shared with the x_pace=2.)
 * At the first main-loop iteration it logs 'boot pacing: ...' and switches itself off (the x_pace
 * takes over from there). Not meant with pace_boot=0 (the boot is not paced at all).
 * Host only (pacing simulation, with --paced): HLE_BN_SIMK=k - before the first main-loop iteration every time charge
 * of c EE cycles also takes k x c of real time (the PSP's slow init); HLE_BN_SIMIDLE=us - every idle jump before the
 * main loop costs that much real time (the PSP's speed limit on the loading screens); HLE_BN_TIMELINE=file - 'real_s vtime_s' samples
 * every 5 ms of real time (tests/phase6psp/bn_outsim.c replays the PSP output stage on it).
 */
#ifndef HLE_BOOTPACE_H
#define HLE_BOOTPACE_H
#include <stdint.h>

extern int hle_bootpace_on;                   /* hle_time_charge calls hle_bootpace_charge while non-zero (1 until the cfg is read) */
void hle_bootpace_charge(uint64_t cycles);    /* hle_time_charge, after virtual time advanced */
void hle_bootpace_pace(uint64_t vtime);       /* hle_sched.c idle points, before hle_plat_pace(vtime) */

/* --rtclock (core, host and Vita; default 0 = as before): virtual time follows the real clock in the whole run, not
 * only the boot. While the guest works, every hle_rtpace_per time charges (hle_sched.c hle_time_charge), virtual time
 * jumps forward to the real clock (the platform's pacing clock, hle_plat_pace_now_us); the VBlanks, alarms and timers
 * due meanwhile fire, so a slow frame is seen by the game as a frame that took more VBlanks - the PS2's behaviour when
 * it drops frames (a game that steps its logic by the VBlanks elapsed then keeps real-time speed; one that does not
 * runs in slow motion as before, but its VBlank-driven timers and the sound model run at real time). Lag above
 * --rtclockmax ms (default 250: a hitch, a movie, a load, the HOME menu) is forgiven (the clock moves back): the game
 * pauses instead of jumping. With --paced (never ahead) it is a two-sided lock. Not with a pack's own
 * hle_pack_rt_sync (that one is used instead). */
extern int hle_rtclock_on;                    /* --rtclock 1 (the platform sets hle_rtpace_mode = 2 with it); 2 = below */
/* --rtclock 2 (lane SNAP; default off): no jumps while the guest works; at an idle point (a known wait loop, the
 * scheduler's idle), when the real clock is ahead, virtual time advances event by event (each VBlank delivered) to
 * min(real clock, vtime + --rtclockmax). A slow frame still ends with the VBlanks it took (the pacer's count), but the
 * catch-up points are guest-deterministic, so --rtrec / --rtplay (format 3: per catch-up the frame and the absolute
 * target) replay a device session on the device or the host; mode 1's mid-work jumps land where the device's
 * run-to-run charge noise puts them. */
uint64_t hle_rtidle_target(uint64_t next_event);   /* hle_sched.c idle points: target vtime, 0 = none */
extern int hle_rtclock_max_ms;                /* --rtclockmax MS */
void hle_rtclock_sync(void);                  /* hle_time_charge (hle_rtpace_mode 2, no pack sync) */
void hle_rtclock_start(void);                 /* the platform, after its options: logs, sets hle_rtpace_mode */
void hle_rtclock_report(void);                /* end of run */

/* --rtrec FILE / --rtplay FILE (core, host and Vita; default off; lane SNAP 2026-12-10): a --rtclock run made replayable.
 * Under --rtclock the only real-clock input to guest state is the jump hle_rtclock_sync makes at its checks. --rtrec
 * writes each jump (the vtime it was made at, its cycles), a CHECK record every 256 frames (frame, vtime) and MARK
 * records (hle_rtlog_mark: the user's mark) into FILE (binary varints after a text header; 4-5 KB/s). --rtplay FILE
 * (with --rtclock 1) reads no clock: each check takes the next recorded jump once virtual time has reached its vtime.
 * Keyed by virtual time, not by check number: the number of time charges varies between device runs (polls of the
 * asynchronous GS / VIF1 threads) and between host and device, virtual time does not. On the host a replay of a host
 * recording is exact; across runs / platforms it follows to within a check (CHECK lines: RTPLAY drift). After the
 * file's end the run goes on without jumps. The platform resolves relative names (Vita: the data folder). */
extern int hle_rtlog_mode;                    /* 0 off, 1 recording, 2 playing */
int hle_rtlog_arg(int argc, char **argv, int *i);   /* --rtrec FILE, --rtplay FILE (1 when argv[*i] was one) */
extern const char *hle_rtlog_dir;             /* the platform: prefix for relative names (Vita: the data folder + '/') */
void hle_rtlog_set_rec(const char *name);     /* the platform: record to this name (e.g. beside the input recording) */
const char *hle_rtlog_name(void);             /* the file's name as given (NULL when off) */
void hle_rtlog_mark(unsigned n);              /* recording: a MARK record now (game thread; flushes the file) */
extern void (*hle_rtlog_on_mark)(unsigned n, uint64_t frame);   /* playing: called when a recorded MARK is reached */
void hle_rtlog_close(void);
/* the platform, at the end of every pad read (game thread): the fast-forward key's state. --ffwd-key-at F0-F1,...
 * (test) holds the key at the reads inside those VBlank ranges (a scripted key, unlike --ffwd-at, which acts in the
 * pack's step choice); --rtrec writes each change of hle_ffwd_held (FFWD record: the pad read's number, the state);
 * --rtplay sets hle_ffwd_held from those records at the same reads (the key is not read). */
void hle_ffwd_pad(void);                   /* end of run (hle_rtclock_report) */

/* --ffwd N (core, host and Vita; default 0 = off): hold-to-fast-forward. The core only says WHEN: while the platform's
 * fast-forward key is held (Vita: --ffwdkey SRC, hle_vita_pad.c; the key is then no longer a game button) or inside a
 * scripted range (--ffwd-at F0-F1,...: VBlank numbers, for replays and tests; the replay files carry game buttons only),
 * hle_ffwd_now() returns N, else 0. The game pack decides HOW (FF12: N logic steps per rendered frame, pack_main.c);
 * without pack support nothing happens. Off: no key reserved, nothing read, hle_ffwd_now() = 0. */
extern int hle_ffwd_rate;                     /* --ffwd N */
extern volatile int hle_ffwd_held;            /* the platform: the fast-forward key is held now */
int hle_ffwd_arg(int argc, char **argv, int *i);   /* --ffwd, --ffwd-at: 1 when argv[*i] was one (*i at its last word) */
int hle_ffwd_now(void);                       /* N while held / in a scripted range, else 0 (any thread) */
int hle_ffwd_opt(void);                       /* N (the option; 0 = off) */

#endif
