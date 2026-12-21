/* hle_vita_life.c - the app's lifecycle on the Vita: pause on the PS button, system sleep / resume, the screen's power
 * tick, the clocks after a resume, and the memory card's saves folder (policy in hle/core/hle_life.c). Ideas from
 * SandstoneDev/PS2RC-Vita (tree/vita/hle/life_core.c, svc_life.c; PS2RC License 1.2), written anew for this core.
 *
 * args.txt:
 *   --life N        1 (default with the Vita's controls, --input live / mix): while the system has the controls (the
 *                   PS button: LiveArea, the quick menu; ctrl's INTERCEPTED bit, seen on two checks in a row) the game
 *                   thread waits at its next vblank: game time stops (the pacing clock is moved back by the pause:
 *                   --rtclock / --catchup see no lag, nothing runs fast after it), the sound output stops (the mixer's
 *                   poll slows), a pack's movie pauses (hle_pack_life), the memory card's open file is closed (its data
 *                   on the card) and the log written. The VIF1 / GS / IOP threads sleep on their queues.
 *                   0 (default with scripted input / replays): no pause (the old behaviour).
 *                   In both, a system sleep is detected after the resume (the power callback's resume flags, an AppMgr
 *                   ON_RESUME event, or the real clock against the process clock): logged, the clocks set again, the
 *                   process time that passed (if the process clock ran through the sleep) taken off the pacing clock,
 *                   the sound output re-timed. An app gets no notice BEFORE a sleep (the power callback's suspend flags
 *                   are system-only: SCE_POWER_CB_VALID_MASK_NON_SYSTEM): a save in progress just continues after the
 *                   resume (the card layer's staged writes keep the old file until the new one is complete).
 *   --powertick N   0: never tell the system the user is here (its dim / auto-standby timers as for any app);
 *                   1 (default with the Vita's controls): only while a movie plays (hle_pack_keep_awake) or the controls
 *                   were used in the last --powergrace seconds (default 300), never while paused: a Vita left alone
 *                   (in game or at the LiveArea) dims and sleeps by the system setting; 2 (default otherwise, as before):
 *                   always while running (no dimming or auto-standby: device benchmark replays).
 *   --cards saves|data  where slot 1's card folder (--memcard NAME, default "memcard") lives: data = the data
 *                   folder ux0:data/ps2rc/<pack>/NAME; saves = ux0:data/ps2rc-saves/<pack>/NAME,
 *                   outside the data folder (deleting / replacing the data folder never touches it). On the first start
 *                   with saves, a card found only in the data folder is COPIED there and verified (never moved or
 *                   deleted; hle_card_resolve). Default (user 2026-12-21): saves with the Vita's controls (a game to play),
 *                   data otherwise (scripted replays / devq runs keep their cards in the data folder, refreshed there).
 */
#include <psp2/appmgr.h>
#include <psp2/ctrl.h>
#include <psp2/io/dirent.h>
#include <psp2/io/fcntl.h>
#include <psp2/io/stat.h>
#include <psp2/kernel/processmgr.h>
#include <psp2/kernel/threadmgr.h>
#include <psp2/power.h>
#include <psp2/rtc.h>
#include <stdlib.h>
#include <string.h>
#include "hle.h"
#include "hle_life.h"
#include "hle_memcard.h"

#ifndef VITA_DATA_DIR
#define VITA_DATA_DIR "ux0:data/ps2rc/" HLE_PACK_NAME
#endif
#define VITA_SAVES_DIR "ux0:data/ps2rc-saves/" HLE_PACK_NAME

void hle_plat_pace_adjust(int64_t us);
void hle_plat_log_flush(void);
void hle_vita_clocks_apply(const char *why, int only_if_low);
void hle_vita_audio_pause(int on);
void hle_vita_audio_resync(void);
/* the pack: ev 0 = the pause begins, 1 = it ends (us: its length), 2 = a system sleep is over (us: the process time it
   took, 0 when the process clock stopped) - FF12 pauses / re-times its movie player */
extern void hle_pack_life(int ev, uint64_t us) __attribute__((weak));
extern int hle_pack_keep_awake(void) __attribute__((weak));   /* 1 while a movie plays (no dimming then) */

static int opt_life = -1, opt_tick = -1, opt_grace = 300, opt_cards = -1;   /* opt_cards: 1 = saves, 0 = data, -1 = by the input */
volatile uint64_t hle_vita_input_us;                     /* the controls last used (process time; hle_vita_pad.c) */
volatile int hle_vita_life_paused;
static int live;

int hle_vita_life_arg(int argc, char **argv, int *i)
{
    const char *a = argv[*i], *v = *i + 1 < argc ? argv[*i + 1] : NULL;
    if (!v) return 0;
    if (!strcmp(a, "--life")) opt_life = atoi(v);
    else if (!strcmp(a, "--powertick")) opt_tick = atoi(v);
    else if (!strcmp(a, "--powergrace")) opt_grace = atoi(v) > 0 ? atoi(v) : 1;
    else if (!strcmp(a, "--cards")) {
        if (!strcmp(v, "saves")) opt_cards = 1;
        else if (!strcmp(v, "data")) opt_cards = 0;
        else LOG("args.txt: --cards %s: not saves or data (data, as before)\n", v);
    } else return 0;
    (*i)++;
    return 1;
}

/* ------------------------------------------------------------------ the card folder (sceIo file layer) */
static int f_kind(void *u, const char *p)
{
    (void)u;
    SceIoStat st;
    memset(&st, 0, sizeof st);
    if (sceIoGetstat(p, &st) < 0) return 0;
    return SCE_S_ISDIR(st.st_mode) ? 2 : 1;
}
static int f_mkdir(void *u, const char *p) { return sceIoMkdir(p, 0777) >= 0 || f_kind(u, p) == 2 ? 0 : -1; }
static int f_list(void *u, const char *dir, HleCmListFn fn, void *ctx)
{
    (void)u;
    SceUID d = sceIoDopen(dir);
    if (d < 0) return -1;
    SceIoDirent e;
    memset(&e, 0, sizeof e);
    int r;
    while ((r = sceIoDread(d, &e)) > 0) {
        if (strcmp(e.d_name, ".") && strcmp(e.d_name, "..")) fn(ctx, e.d_name, SCE_S_ISDIR(e.d_stat.st_mode));
        memset(&e, 0, sizeof e);
    }
    sceIoDclose(d);
    return r < 0 ? -1 : 0;
}
static int f_open(void *u, const char *p, int w)
{
    (void)u;
    SceUID fd = sceIoOpen(p, w ? SCE_O_WRONLY | SCE_O_CREAT | SCE_O_TRUNC : SCE_O_RDONLY, 0777);
    return fd < 0 ? -1 : (int)fd;
}
static int f_read(void *u, int h, void *b, uint32_t n) { (void)u; int r = sceIoRead(h, b, n); return r < 0 ? -1 : r; }
static int f_write(void *u, int h, const void *b, uint32_t n) { (void)u; int r = sceIoWrite(h, b, n); return r < 0 ? -1 : r; }
static int f_close(void *u, int h) { (void)u; return sceIoClose(h) < 0 ? -1 : 0; }
static int f_rename(void *u, const char *a, const char *b) { (void)u; return sceIoRename(a, b) < 0 ? -1 : 0; }
static int f_remove(void *u, const char *p) { (void)u; return sceIoRemove(p) < 0 ? -1 : 0; }
static int f_rmdir(void *u, const char *p) { (void)u; return sceIoRmdir(p) < 0 ? -1 : 0; }
static const HleCmFs vita_fs = {NULL, f_kind, f_mkdir, f_list, f_open, f_read, f_write, f_close, f_rename, f_remove, f_rmdir};

/* the card folder for slot 1 (name: --memcard's, or "memcard"): hle_mc_host_dir. --cards data: the data folder's, as
   before (made if missing) */
void hle_vita_cards_setup(const char *name, int live_input)
{
    static char path[512];
    if (opt_cards < 0) opt_cards = live_input ? 1 : 0;      /* (default by the input: play = saves, replays = data) */
    if (!opt_cards) {
        snprintf(path, sizeof path, VITA_DATA_DIR "/%s", name);
        sceIoMkdir(path, 0777);
        hle_mc_host_dir = path;
        LOG("cards: slot 1 = %s (the data folder; --cards saves keeps cards outside it)\n", path);
        return;
    }
    uint64_t t0 = sceKernelGetProcessTimeWide();
    int r = hle_card_resolve(&vita_fs, VITA_SAVES_DIR, VITA_DATA_DIR, name, path, sizeof path, hle_logf);
    hle_mc_host_dir = path;
    LOG("cards: --cards saves: slot 1 = %s (%s, %llu ms)\n", path,
        r == HLE_CARD_SAVES ? "the saves folder" : r == HLE_CARD_NEW ? "new" : r == HLE_CARD_MIGRATED ? "copied from the data folder" :
        "THE DATA FOLDER'S: see the lines above", (unsigned long long)((sceKernelGetProcessTimeWide() - t0) / 1000));
    hle_plat_log_flush();
}

/* ------------------------------------------------------------------ the power callback (a thread of its own) */
static volatile uint32_t cb_flags, cb_count;
static volatile int cb_reg = 1;                          /* scePowerRegisterCallback's result (logged by the game thread) */
static int power_cb(int id, int count, int info, void *common)
{
    (void)id; (void)count; (void)common;
    __atomic_fetch_or(&cb_flags, (uint32_t)info, __ATOMIC_ACQ_REL);
    __atomic_fetch_add(&cb_count, 1u, __ATOMIC_ACQ_REL);
    return 0;
}
static int life_thread(SceSize args, void *argp)
{
    (void)args; (void)argp;
    SceUID cb = sceKernelCreateCallback("ps2rc_power", 0, power_cb, NULL);
    cb_reg = cb < 0 ? (int)cb : scePowerRegisterCallback(cb);
    for (;;) sceKernelDelayThreadCB(60u * 1000000u);         /* (callbacks run here; nothing else wakes it) */
    return 0;
}

#define RESUME_FLAGS (SCE_POWER_CB_AFTER_SYSTEM_RESUME | SCE_POWER_CB_SYSTEM_RESUMING | SCE_POWER_CB_SYSTEM_RESUME | \
                      SCE_POWER_CB_APP_RESUME)
static uint64_t rtc_us(void)
{
    SceRtcTick t;
    return sceRtcGetCurrentTick(&t) >= 0 ? (uint64_t)t.tick : 0;
}

void hle_vita_life_start(int live_input)
{
    live = live_input;
    if (opt_life < 0) opt_life = live ? 1 : 0;
    if (opt_tick < 0) opt_tick = live ? 1 : 2;
    hle_vita_input_us = sceKernelGetProcessTimeWide();       /* (the launch counts as a use of the controls) */
    SceUID th = sceKernelCreateThread("ps2rc_life", life_thread, 0x10000118, 0x4000, 0,
                                      SCE_KERNEL_CPU_MASK_USER_1 | SCE_KERNEL_CPU_MASK_USER_2, NULL);
    int r = th >= 0 ? sceKernelStartThread(th, 0, NULL) : (int)th;
    LOG("LIFE: --life %d (pause while the system has the controls), --powertick %d (--powergrace %d s), power callback "
        "thread %08x\n", opt_life, opt_tick, opt_grace, (unsigned)r);
}

/* ------------------------------------------------------------------ the game thread: once per vblank */
static uint64_t lp_proc, lp_rtc, last_resume_proc;
static unsigned n_resume, n_pause, icpt_seen;
static void life_resumed(uint32_t flags, uint64_t d_rtc, uint64_t d_proc, int gap)
{
    uint64_t now = sceKernelGetProcessTimeWide();
    if (!gap && now - last_resume_proc < 5000000u) {         /* (the callback after the gap was seen: once) */
        LOG("LIFE: power flags %08x (after the resume)\n", (unsigned)flags);
        return;
    }
    last_resume_proc = now;
    n_resume++;
    LOG("LIFE: system resume %u at frame %llu (power flags %08x, %s): the real clock moved %.1f s, the process clock "
        "%.1f s since the last check\n", n_resume, (unsigned long long)hle_frame, (unsigned)flags,
        gap ? "the clocks show a gap" : "no gap seen", d_rtc / 1e6, d_proc / 1e6);
    hle_vita_clocks_apply("system resume", 0);
    uint64_t skip = gap && d_proc > 1000000u ? d_proc : 0;   /* (the process clock ran through the sleep) */
    if (skip) hle_plat_pace_adjust((int64_t)skip);           /* no catch-up of the sleep (--rtclock, --catchup) */
    hle_vita_audio_resync();
    if (hle_pack_life) hle_pack_life(2, skip);
    hle_plat_log_flush();
}
static void life_pause(void)
{
    uint64_t t0 = sceKernelGetProcessTimeWide();
    n_pause++;
    LOG("LIFE: pause %u at frame %llu: the system has the controls (PS button / quick menu)\n", n_pause,
        (unsigned long long)hle_frame);
    hle_vita_life_paused = 1;
    hle_plat_mc_release();                                   /* (the card's open file closed: its data on the card) */
    hle_vita_audio_pause(1);
    if (hle_pack_life) hle_pack_life(0, 0);
    hle_plat_log_flush();
    unsigned free_n = 0;
    uint32_t fl = 0;
    for (;;) {
        sceKernelDelayThread(50000);
        fl |= __atomic_exchange_n(&cb_flags, 0u, __ATOMIC_ACQ_REL);
        SceCtrlData d;
        memset(&d, 0, sizeof d);
        if (sceCtrlPeekBufferPositive(0, &d, 1) > 0 && !(d.buttons & SCE_CTRL_INTERCEPTED)) {
            if (++free_n >= 2) break;                        /* (two checks in a row: 100 ms) */
        } else free_n = 0;
    }
    uint64_t dt = sceKernelGetProcessTimeWide() - t0;
    hle_plat_pace_adjust((int64_t)dt);                       /* game time stood still: no lag from the pause */
    hle_vita_clocks_apply("pause end", 0);
    hle_vita_audio_pause(0);
    if (hle_pack_life) hle_pack_life(1, dt);
    hle_vita_life_paused = 0;
    hle_vita_input_us = sceKernelGetProcessTimeWide();
    lp_proc = sceKernelGetProcessTimeWide(), lp_rtc = rtc_us();   /* (the pause is not a sleep gap) */
    LOG("LIFE: pause %u over after %.1f s (power flags meanwhile %08x)\n", n_pause, dt / 1e6, (unsigned)fl);
}
void hle_vita_life_frame(void)
{
    static unsigned n;
    if ((++n & 3) != 0) return;                              /* (every 4th vblank: ~15 checks a second) */
    static int said;
    if (!said && cb_reg != 1) { said = 1; LOG("LIFE: power callback registered: %08x\n", (unsigned)cb_reg); }
    uint64_t p = sceKernelGetProcessTimeWide(), r = rtc_us();
    uint64_t dp = lp_proc ? p - lp_proc : 0, dr = lp_rtc && r > lp_rtc ? r - lp_rtc : 0;
    lp_proc = p, lp_rtc = r;
    uint32_t fl = __atomic_exchange_n(&cb_flags, 0u, __ATOMIC_ACQ_REL);
    int gap = dp && hle_life_gap(dr, dp);
    int appres = 0;
    if (n % 64 == 0) {                                       /* (AppMgr's events: ~1 a second) */
        SceAppMgrSystemEvent ev;
        while (sceAppMgrReceiveSystemEvent(&ev) >= 0)
            if (ev.systemEvent == SCE_APPMGR_SYSTEMEVENT_ON_RESUME) appres = 1;
    }
    if (gap || (fl & RESUME_FLAGS) || appres) life_resumed(fl | (appres ? 0x80000000u : 0), dr, dp, gap);
    else if (fl) LOG("LIFE: power flags %08x\n", (unsigned)fl);
    if (opt_life > 0) {
        SceCtrlData d;
        memset(&d, 0, sizeof d);
        if (sceCtrlPeekBufferPositive(0, &d, 1) > 0 && (d.buttons & SCE_CTRL_INTERCEPTED)) {
            if (++icpt_seen >= 2) { icpt_seen = 0; life_pause(); }
        } else icpt_seen = 0;
    }
}

/* ------------------------------------------------------------------ the status thread: once a second */
void hle_vita_life_tick(void)
{
    static int was = -1;
    static unsigned n, changes;
    uint64_t now = sceKernelGetProcessTimeWide();
    int movie = hle_pack_keep_awake ? hle_pack_keep_awake() : 0;
    int due = hle_life_tick_due(opt_tick < 0 ? 2 : opt_tick, now, hle_vita_input_us, movie, hle_vita_life_paused,
                                (uint32_t)opt_grace);
    if (due) sceKernelPowerTick(SCE_KERNEL_POWER_TICK_DEFAULT);
    if (due != was && changes < 200) {
        changes++;
        LOG("LIFE: power tick %s (%s)\n", due ? "on: no dimming / auto-standby" : "off: the system's timers run",
            hle_vita_life_paused ? "paused" : movie ? "movie" : due ? "controls used" : "no input lately");
    }
    was = due;
    if (++n % 30 == 0) hle_vita_clocks_apply("30 s check", 1);   /* (a clock the system lowered: set again, logged) */
}
