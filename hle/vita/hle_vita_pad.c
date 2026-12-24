/* hle_vita_pad.c - the Vita's controls as the game's DualShock 2 (port 0), for every pad path of the core
 * (hle_plat_pad_read: libpad HLE in hle_sce.c, the SIO2 DualShock 2 model of the IOP runtime).
 *
 * Input modes (args.txt):
 *   --input script   the --pad script only (virtual time; deterministic benchmark runs). The default when --pad is
 *                    given. --no-live-pad is the same.
 *   --input live     the Vita's buttons, sticks and touch only (--pad ignored). The default without --pad; the run
 *                    time limit is then off unless --max-seconds is given (hle_vita.c).
 *   --input mix      the script until its last press ends (virtual time), then the Vita's controls.
 *
 * Default mapping (PS2 bits, active high: low byte SELECT L3 R3 START UP RIGHT DOWN LEFT, high byte L2 R2 L1 R1
 * TRIANGLE CIRCLE CROSS SQUARE; sticks[] = right X, right Y, left X, left Y, 0x80 = centre, 0x00 = up / left):
 *   Vita Cross/Circle/Square/Triangle, D-pad, START, SELECT -> the same PS2 buttons
 *   Vita L / R (shoulders; SCE_CTRL_LTRIGGER / RTRIGGER on the handheld) -> L1 / R1
 *   left / right stick -> left / right stick (radial dead zone, rescaled to the full range)
 *   front touch, the black bars beside the 4:3 picture: left upper L2, left lower L3, right upper R2, right lower R3
 *   rear touch quadrants (RTL RTR RBL RBR): nothing by default (hands rest there), --pad-map RTL=L2,... enables them
 *   a tap on the picture itself (front panel, between the bars) shows / hides the status text; --overlay 0 starts hidden
 * --pad-map SRC=PS2,... changes any of it: SRC = CROSS CIRCLE SQUARE TRIANGLE UP DOWN LEFT RIGHT START SELECT L R
 * FTL FBL FTR FBR RTL RTR RBL RBR; PS2 = a button name above (L1 R1 L2 R2 L3 R3 ...), a hex mask, or NONE; several
 * PS2 buttons with '+' (e.g. FTL=L1+R1).
 * --record-input FILE: every change of what the game reads (buttons, sticks) as a text line "read vtime buttons
 * rx ry lx ly" (read = the pad read's number, vtime in EE cycles) into FILE in the data folder; the host replays it with
 * --replay-input FILE, read for read (a host repro of a device session).
 * --invert-rs N (default 0): the right stick inverted (the camera in most games): 1 vertical, 2 horizontal, 3 both.
 * --camx N, --camy N (default 100): the right stick's horizontal / vertical speed in per cent, 20-200.
 * --sharp N (default 0): the picture's sharpening, 0 off to 3 high (hle_vita_gxm.c).
 * --cammenu N (default 1): the ones above as a menu on the game's PAUSE screen (START), worked with the D-pad
 * (hle_vita_cam.h) and kept in camera.cfg in the data folder; editing them in args.txt takes over again. It needs a pack
 * that knows the game's pause (hle_pack_paused). 0 = no menu, args.txt only.
 * --cheats N (default 1): the pack's cheats (hle_pack_cheats) as rows of that menu; 0 = without them.
 * --rear-lr 1 (default 0): the four front-touch bar buttons move to the rear panel's corners (RTL RTR RBL RBR, each
 * the outer 30 % of the width by 40 % of the height, so hands resting on the middle of the panel press nothing); the
 * front bars then do nothing. --pad-map after it still changes any zone.
 * --deadzone N (stick dead zone, 0-100 of 128, default 24), --stick-mode wide|analog (sceCtrl sampling mode, default
 * wide = SCE_CTRL_MODE_ANALOG_WIDE).
 * --ffwdkey SRC (with the core's --ffwd N > 0 and live input; default L: the L shoulder = PS2 L1, as the International
 * version's speed button; --ffwdtoggle 1 (default) makes a press switch it on / off, 0 = hold). Other choices, e.g. FTR:
 * which does nothing with --rear-lr 1, held by the right thumb while the left one walks): that source becomes the
 * hold-to-fast-forward key (hle_bootpace.h hle_ffwd_held) and is no longer a game button (without --rear-lr, FTR
 * was R2: pick another key, e.g. --ffwdkey FTL / RBR / SELECT). With --ffwd 0 nothing is reserved.
 * Pressure-sensitive buttons: the IOP runtime's DualShock 2 model reports 0xFF for a pressed button in pressure mode
 * (0x79) - the Vita's buttons are digital.
 */
#include <psp2/ctrl.h>
#include <psp2/touch.h>
#include <psp2/rtc.h>
#include <psp2/kernel/processmgr.h>
#include <psp2/io/fcntl.h>
#include <psp2/io/dirent.h>
#include <psp2/io/stat.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "hle.h"
#include "hle_memcard.h"                                     /* hle_mc_host_dir */
#include "hle_vita_pad.h"
#include "hle_vita_cam.h"
#include "hle_bootpace.h"                                     /* --ffwd: hle_ffwd_rate, hle_ffwd_held */

#define PS2_SELECT   0x0001u
#define PS2_L3       0x0002u
#define PS2_R3       0x0004u
#define PS2_START    0x0008u
#define PS2_UP       0x0010u
#define PS2_RIGHT    0x0020u
#define PS2_DOWN     0x0040u
#define PS2_LEFT     0x0080u
#define PS2_L2       0x0100u
#define PS2_R2       0x0200u
#define PS2_L1       0x0400u
#define PS2_R1       0x0800u
#define PS2_TRIANGLE 0x1000u
#define PS2_CIRCLE   0x2000u
#define PS2_CROSS    0x4000u
#define PS2_SQUARE   0x8000u

enum { IN_DEFAULT, IN_SCRIPT, IN_LIVE, IN_MIX };
static int in_mode = IN_DEFAULT, dead = 24, wide = 1, live_on, rear_lr;
static CamOpt cam = {0, 100, 100, 0}, cam_args;                  /* the camera options now; as args.txt gave them */
static int cam_menu_on = 1;                                   /* --cammenu */
static int ffwd_key = -1;                                     /* --ffwdkey: the source (S_*), -1 = none */
static char ffwd_key_name[16] = "L";               /* the L shoulder (PS2 L1), as the International version (user 2026-11-20) */
static int ffwd_toggle = 1;                                   /* --ffwdtoggle N: 1 (default) a press switches it on/off, 0 hold */

/* ------------------------------------------------------------------ the --pad script (as the host's) */
#define MAX_PAD_EV 256
static struct { double t0, t1; uint16_t m; int16_t lx, ly; } pad_ev[MAX_PAD_EV];
static int n_pad_ev;
static double script_end;                                     /* the end of the last press (s): mix hands over there */
static void pad_script(const char *s)
{
    while (*s && n_pad_ev < MAX_PAD_EV) {
        double a, b;
        unsigned m, x, y;
        int n = 0;
        if (sscanf(s, "%lf-%lf:%x%n", &a, &b, &m, &n) != 3) break;
        pad_ev[n_pad_ev].t0 = a;
        pad_ev[n_pad_ev].t1 = b;
        pad_ev[n_pad_ev].m = (uint16_t)m;
        pad_ev[n_pad_ev].lx = pad_ev[n_pad_ev].ly = -1;
        s += n;
        if (*s == '@' && sscanf(s, "@%x,%x%n", &x, &y, &n) == 2) {   /* the left stick held for the interval */
            pad_ev[n_pad_ev].lx = (int16_t)(x & 0xFF);
            pad_ev[n_pad_ev].ly = (int16_t)(y & 0xFF);
            s += n;
        }
        if (b > script_end) script_end = b;
        n_pad_ev++;
        if (*s == ',') s++;
    }
}
static uint16_t script_read(double t, uint8_t sticks[4])
{
    uint16_t m = 0;
    for (int i = 0; i < n_pad_ev; i++)
        if (t >= pad_ev[i].t0 && t < pad_ev[i].t1) {
            m |= pad_ev[i].m;
            if (pad_ev[i].lx >= 0) { sticks[2] = (uint8_t)pad_ev[i].lx; sticks[3] = (uint8_t)pad_ev[i].ly; }
        }
    return m;
}

/* ------------------------------------------------------------------ the mapping */
enum { S_CROSS, S_CIRCLE, S_SQUARE, S_TRIANGLE, S_UP, S_DOWN, S_LEFT, S_RIGHT, S_START, S_SELECT, S_L, S_R,
       S_FTL, S_FBL, S_FTR, S_FBR, S_RTL, S_RTR, S_RBL, S_RBR, N_SRC };
static const char *const src_name[N_SRC] = {"CROSS", "CIRCLE", "SQUARE", "TRIANGLE", "UP", "DOWN", "LEFT", "RIGHT",
                                            "START", "SELECT", "L", "R", "FTL", "FBL", "FTR", "FBR", "RTL", "RTR",
                                            "RBL", "RBR"};
static const uint32_t src_vita[S_FTL] = {SCE_CTRL_CROSS, SCE_CTRL_CIRCLE, SCE_CTRL_SQUARE, SCE_CTRL_TRIANGLE,
                                         SCE_CTRL_UP, SCE_CTRL_DOWN, SCE_CTRL_LEFT, SCE_CTRL_RIGHT, SCE_CTRL_START,
                                         SCE_CTRL_SELECT, SCE_CTRL_LTRIGGER, SCE_CTRL_RTRIGGER};
static uint16_t src_map[N_SRC] = {PS2_CROSS, PS2_CIRCLE, PS2_SQUARE, PS2_TRIANGLE, PS2_UP, PS2_DOWN, PS2_LEFT,
                                  PS2_RIGHT, PS2_START, PS2_SELECT, PS2_L1, PS2_R1,
                                  PS2_L2, PS2_L3, PS2_R2, PS2_R3, 0, 0, 0, 0};
static const struct { const char *n; uint16_t m; } ps2_name[] = {
    {"SELECT", PS2_SELECT}, {"L3", PS2_L3}, {"R3", PS2_R3}, {"START", PS2_START}, {"UP", PS2_UP},
    {"RIGHT", PS2_RIGHT}, {"DOWN", PS2_DOWN}, {"LEFT", PS2_LEFT}, {"L2", PS2_L2}, {"R2", PS2_R2}, {"L1", PS2_L1},
    {"R1", PS2_R1}, {"TRIANGLE", PS2_TRIANGLE}, {"CIRCLE", PS2_CIRCLE}, {"CROSS", PS2_CROSS},
    {"SQUARE", PS2_SQUARE}, {"NONE", 0}, {"-", 0},
};
static int word_eq(const char *a, size_t n, const char *b)
{
    if (strlen(b) != n) return 0;
    for (size_t i = 0; i < n; i++) {
        char c = a[i];
        if (c >= 'a' && c <= 'z') c = (char)(c - 32);
        if (c != b[i]) return 0;
    }
    return 1;
}
/* "SRC=PS2[+PS2...],..." */
static void pad_map(const char *s)
{
    while (*s) {
        const char *eq = strchr(s, '='), *end = strchr(s, ',');
        if (!end) end = s + strlen(s);
        if (!eq || eq > end) { LOG("pad: --pad-map: no '=' in \"%.*s\"\n", (int)(end - s), s); break; }
        int src = -1;
        for (int k = 0; k < N_SRC; k++)
            if (word_eq(s, (size_t)(eq - s), src_name[k])) src = k;
        uint16_t m = 0;
        int ok = src >= 0;
        for (const char *p = eq + 1; ok && p < end;) {
            const char *q = p;
            while (q < end && *q != '+') q++;
            int found = 0;
            for (unsigned k = 0; k < sizeof ps2_name / sizeof ps2_name[0]; k++)
                if (word_eq(p, (size_t)(q - p), ps2_name[k].n)) { m |= ps2_name[k].m; found = 1; }
            if (!found) {
                char *e;
                unsigned long v = strtoul(p, &e, 16);
                if (e == q && q > p) m |= (uint16_t)v; else ok = 0;
            }
            p = q < end ? q + 1 : q;
        }
        if (ok) src_map[src] = m;
        else LOG("pad: --pad-map: cannot read \"%.*s\" (ignored)\n", (int)(end - s), s);
        s = *end ? end + 1 : end;
    }
}

/* ------------------------------------------------------------------ the sticks and the touch panels */
static uint8_t clamp8(float v) { return (uint8_t)(v < 0.0f ? 0 : v > 255.0f ? 255 : (int)(v + 0.5f)); }
/* one stick: a radial dead zone, the rest rescaled so the edge of the dead zone is the centre and the gate is full
   deflection (each axis then clamped to 0-255) */
static void stick(unsigned x, unsigned y, uint8_t *ox, uint8_t *oy)
{
    float dx = (float)x - 128.0f, dy = (float)y - 128.0f, mag = sqrtf(dx * dx + dy * dy);
    if (mag <= (float)dead) { *ox = *oy = 0x80; return; }
    float k = (mag - (float)dead) / (128.0f - (float)dead) * 128.0f / mag;
    *ox = clamp8(128.0f + dx * k);
    *oy = clamp8(128.0f + dy * k);
}

static int touch_rear;                                        /* a rear zone is mapped: the rear panel is sampled */
static struct { float x0, y0, w, h; } panel[2];
static void touch_init(void)
{
    static const float dflt[2][4] = {{0, 0, 1920, 1088}, {0, 108, 1920, 782}};   /* if the panel info fails */
    for (int p = 0; p < 2; p++) {
        SceTouchPanelInfo pi;
        memset(&pi, 0, sizeof pi);
        if (sceTouchGetPanelInfo((SceUInt32)p, &pi) >= 0 && pi.maxAaX > pi.minAaX && pi.maxAaY > pi.minAaY) {
            panel[p].x0 = pi.minAaX; panel[p].y0 = pi.minAaY;
            panel[p].w = (float)(pi.maxAaX - pi.minAaX); panel[p].h = (float)(pi.maxAaY - pi.minAaY);
        } else {
            panel[p].x0 = dflt[p][0]; panel[p].y0 = dflt[p][1]; panel[p].w = dflt[p][2]; panel[p].h = dflt[p][3];
        }
        LOG("pad: touch panel %s: x %.0f+%.0f, y %.0f+%.0f\n", p ? "rear" : "front", panel[p].x0, panel[p].w,
            panel[p].y0, panel[p].h);
    }
    for (int k = S_RTL; k <= S_RBR; k++)
        if (src_map[k] || ffwd_key == k) touch_rear = 1;
    int front = src_map[S_FTL] | src_map[S_FBL] | src_map[S_FTR] | src_map[S_FBR];
    (void)front;                                              /* the front panel always: a tap on the picture */
    sceTouchSetSamplingState(SCE_TOUCH_PORT_FRONT, SCE_TOUCH_SAMPLING_STATE_START);
    if (touch_rear) sceTouchSetSamplingState(SCE_TOUCH_PORT_BACK, SCE_TOUCH_SAMPLING_STATE_START);
}
extern int hle_vita_overlay_on;                               /* the status text shown (hle_vita.c) */
/* the touch zones held now: bit k = source S_FTL + k */
static unsigned touch_zones(void)
{
    unsigned z = 0;
    for (int p = 0; p < 2; p++) {
        if (p == 0 ? panel[0].w <= 0 : !touch_rear) continue;
        SceTouchData td;
        if (sceTouchPeek((SceUInt32)p, &td, 1) < 0) continue;
        for (unsigned r = 0; r < td.reportNum && r < SCE_TOUCH_MAX_REPORT; r++) {
            float x = (td.report[r].x - panel[p].x0) / panel[p].w, y = (td.report[r].y - panel[p].y0) / panel[p].h;
            int lower = y >= 0.5f;
            if (p == 0) {
                /* the picture is 4:3 at the screen height: 725 of 960 pixels, the bars 117 pixels each side */
                if (x < 0.122f) z |= 1u << (lower ? 1 : 0);              /* FTL / FBL */
                else if (x > 0.878f) z |= 1u << (lower ? 3 : 2);         /* FTR / FBR */
            } else if (rear_lr) {                                         /* --rear-lr: the corners only */
                if ((x < 0.3f || x > 0.7f) && (y < 0.4f || y > 0.6f))
                    z |= 1u << (4 + (lower ? 2 : 0) + (x > 0.5f ? 1 : 0));
            } else {
                int right = x >= 0.5f;
                z |= 1u << (4 + (lower ? 2 : 0) + (right ? 1 : 0));     /* RTL RTR RBL RBR */
            }
        }
    }
    return z;
}

/* every vblank (hle_vita.c), also while the game does not read the pad: a new touch on the picture (front panel,
   between the bars) shows / hides the status text */
/* --mark N (default 0 = off; lane SNAP; meant with --record-input): two fingers on the picture at once = a MARK - "here is
   the glitch": the game thread logs "MARK n: frame ...", writes "# MARK" into the input recording and a MARK record into
   the --rtrec file (flushing both), and the pack takes a shot (shot_mark<n>_<frame>.ppm). With marks on, the status
   text toggles when a one-finger touch of the picture is lifted (under 1 s), so a mark does not toggle it. */
static int mark_opt = -1;
volatile unsigned hle_vita_mark_req;                          /* marks asked (the poll); the game thread takes them */
void hle_vita_overlay_poll(void)
{
    static int was, maxf;
    static uint64_t t_down;
    if (!live_on || panel[0].w <= 0) return;
    SceTouchData td;
    if (sceTouchPeek(SCE_TOUCH_PORT_FRONT, &td, 1) < 0) return;
    int on = 0;
    for (unsigned r = 0; r < td.reportNum && r < SCE_TOUCH_MAX_REPORT; r++) {
        float x = (td.report[r].x - panel[0].x0) / panel[0].w;
        if (x >= 0.122f && x <= 0.878f) on++;
    }
    if (mark_opt <= 0) {
        if (on && !was) hle_vita_overlay_on = !hle_vita_overlay_on;
        was = on;
        return;
    }
    if (on && !was) { t_down = sceKernelGetProcessTimeWide(); maxf = 0; }
    if (on >= 2 && maxf < 2) hle_vita_mark_req++;              /* (once per touch) */
    if (on > maxf) maxf = on;
    if (!on && was && maxf == 1 && sceKernelGetProcessTimeWide() - t_down < 1000000u)
        hle_vita_overlay_on = !hle_vita_overlay_on;
    was = on;
}

/* ------------------------------------------------------------------ the camera options (hle_vita_cam.h) */
#ifndef VITA_DATA_DIR
#define VITA_DATA_DIR "ux0:data/ps2rc/" HLE_PACK_NAME
#endif
#define CAM_FILE VITA_DATA_DIR "/camera.cfg"
void hle_vita_panel(const char *const *line, int n, int sel);  /* hle_vita.c */
/* camera.cfg: the options, then the args.txt values they were changed from; other values in args.txt now = the player
   edited it since: args.txt counts */
static void cam_load(void)
{
    cam_args = cam;
    FILE *f = fopen(CAM_FILE, "r");
    if (!f) return;
    CamOpt o, a;
    int n = fscanf(f, "invert %d x %d y %d args %d %d %d sharp %d args %d", &o.invert, &o.sx, &o.sy, &a.invert, &a.sx,
                   &a.sy, &o.sharp, &a.sharp);
    fclose(f);
    if (n == 8 && a.sharp == cam.sharp && o.sharp >= 0 && o.sharp <= SHARP_MAX) cam.sharp = o.sharp;
    if (n != 6 && n != 8) { LOG("pad: camera.cfg not readable: args.txt's camera options\n"); return; }
    if (a.invert != cam.invert || a.sx != cam.sx || a.sy != cam.sy) {
        LOG("pad: camera.cfg is older than args.txt's camera options: args.txt counts\n");
        return;
    }
    cam.invert = o.invert & 3;
    cam.sx = cam_speed(o.sx);
    cam.sy = cam_speed(o.sy);
}
static void cam_save(void)
{
    FILE *f = fopen(CAM_FILE, "w");
    int ok = f && fprintf(f, "invert %d x %d y %d args %d %d %d sharp %d args %d\n", cam.invert, cam.sx, cam.sy,
                          cam_args.invert, cam_args.sx, cam_args.sy, cam.sharp, cam_args.sharp) > 0;
    if (f && fclose(f)) ok = 0;
    LOG("pad: camera: invert %d, speed x %d%% y %d%%, sharpness %d%s\n", cam.invert, cam.sx, cam.sy, cam.sharp, ok ? "" : " (camera.cfg NOT saved)");
}
/* a PGO training build (hle_vita_pgo.c): the counts so far saved each time the game is paused - a player's session has no
   end of its own - and the menu's title says so. Other builds: 0 units, nothing written */
int hle_vita_pgo_dump(void);
extern int hle_vita_sharp;                                    /* hle_vita_gxm.c */
static int pgo_saved;
#define CHEATS_MAX 4
static int ncheats, cheats_on = 1, cheat_net[CHEATS_MAX];     /* --cheats; net: added since the pause began */
static void cam_show(int row)
{
    char t[CAM_ROWS][40], u[CHEATS_MAX][40];
    snprintf(t[CAM_ROW_INV_V], sizeof t[0], "UP/DOWN              %s", cam.invert & 1 ? "INVERTED" : "NORMAL");
    snprintf(t[CAM_ROW_INV_H], sizeof t[0], "LEFT/RIGHT           %s", cam.invert & 2 ? "INVERTED" : "NORMAL");
    snprintf(t[CAM_ROW_SPEED_V], sizeof t[0], "UP/DOWN SPEED        %d%%", cam.sy);
    snprintf(t[CAM_ROW_SPEED_H], sizeof t[0], "LEFT/RIGHT SPEED     %d%%", cam.sx);
    static const char *const sn[SHARP_MAX + 1] = {"OFF", "LOW", "MEDIUM", "HIGH"};
    snprintf(t[CAM_ROW_SHARP], sizeof t[0], "SHARPNESS            %s", sn[cam.sharp]);
    const char *l[CAM_ROWS + CHEATS_MAX + 4] = {pgo_saved > 0 ? "TRAINING BUILD: PROFILE SAVED" : pgo_saved < 0 ? "TRAINING BUILD: SAVE FAILED" : "CAMERA OPTIONS", t[0], t[1], t[2], t[3], "\1PICTURE", t[4]};
    int n = 2 + CAM_ROWS;
    if (ncheats) l[n++] = "\1CHEATS";
    for (int k = 0; k < ncheats; k++) {
        const HlePackCheat *q = &hle_pack_cheats[k];
        int v = q->value();
        if (v < 0) snprintf(u[k], sizeof u[k], "%-12s NOT AVAILABLE YET", q->name);
        else if (cheat_net[k]) snprintf(u[k], sizeof u[k], "%-12s %-9d ADDED %d", q->name, v, cheat_net[k]);
        else snprintf(u[k], sizeof u[k], "%-12s %-9d STEP %d", q->name, v, q->step);
        l[n++] = u[k];
    }
    l[n++] = "D-PAD: CHOOSE AND CHANGE";
    hle_vita_panel(l, n, row < CAM_ROW_SHARP ? 1 + row : row == CAM_ROW_SHARP ? 2 + row : 3 + row);   /* (the title lines) */
}
/* the held buttons as the game gets them: without the D-pad while the menu is up */
static unsigned cam_poll(unsigned held)
{
    static const struct { uint32_t vita; unsigned ck; } b[4] = {
        {SCE_CTRL_UP, CK_UP}, {SCE_CTRL_DOWN, CK_DOWN}, {SCE_CTRL_LEFT, CK_LEFT}, {SCE_CTRL_RIGHT, CK_RIGHT}};
    static CamMenu menu;
    menu.cheats = ncheats;
    unsigned down = 0, pass;
    for (int k = 0; k < 4; k++) if (held & b[k].vita) down |= b[k].ck;
    int r = cam_menu(&menu, &cam, hle_pack_paused() != 0, down, &pass);
    for (int k = 0; k < 4; k++) if (!(pass & b[k].ck)) held &= ~b[k].vita;
    if (r & CAM_OPEN) { pgo_saved = hle_vita_pgo_dump(); memset(cheat_net, 0, sizeof cheat_net); }
    if (r & CAM_CHEAT) {
        const int k = menu.row - CAM_ROWS;
        const HlePackCheat *q = &hle_pack_cheats[k];
        int d = menu.steps * q->step;
        if (d < -cheat_net[k]) d = -cheat_net[k];             /* (Left: only what this pause added) */
        if (d && q->value() >= 0) {
            if (q->add(d)) cheat_net[k] += d;
            else if ((d == q->step * 10) && q->add(q->step)) cheat_net[k] += q->step;   /* (near the limit) */
        }
    }
    if (r & CAM_CLOSE)
        for (int k = 0; k < ncheats; k++)
            if (cheat_net[k]) LOG("cheats: %s: %d added (now %d)\n", hle_pack_cheats[k].name, cheat_net[k], hle_pack_cheats[k].value());
    if (r & CAM_DRAW) cam_show(menu.row);
    if (r & CAM_CLOSE) hle_vita_panel(NULL, 0, 0);
    if (r & CAM_SAVE) { hle_vita_sharp = cam.sharp; cam_save(); }
    return held;
}

/* ------------------------------------------------------------------ the read */
unsigned hle_vita_pad_reads;                                  /* the game's pad reads (the 10 s log line) */
static uint16_t live_read(uint8_t sticks[4])
{
    static uint64_t frame = ~0ull;                            /* one sample per game frame (several reads per frame) */
    static uint16_t m;
    static uint8_t st[4] = {0x80, 0x80, 0x80, 0x80};
    if (frame != hle_frame) {
        frame = hle_frame;
        /* the controller's buffer (its last 64 samples, one per real 1/60 s): every button pressed in a sample since
           the previous game frame counts, so a tap shorter than a game frame (~140 ms at 12 % speed) is not lost;
           the sticks from the newest sample */
        static SceCtrlData buf[64];
        static uint64_t last_ts;
        SceCtrlData d;
        memset(&d, 0, sizeof d);
        m = 0;
        unsigned held_all = 0;
        int n = sceCtrlPeekBufferPositive(0, buf, 64);
        if (n > 0) {
            uint64_t newest = 0;
            unsigned held = 0;
            for (int j = 0; j < n; j++) {
                if (buf[j].timeStamp > last_ts) held |= buf[j].buttons;
                if (buf[j].timeStamp >= newest) { newest = buf[j].timeStamp; d = buf[j]; }
            }
            held |= d.buttons;                                /* (the newest sample at least) */
            held_all = held;
            last_ts = newest;
            if (cam_menu_on) held = cam_poll(held);
            for (int k = 0; k < S_FTL; k++)
                if (held & src_vita[k]) m |= src_map[k];
            stick(d.rx, d.ry, &st[0], &st[1]);
            cam_apply(&cam, &st[0], &st[1]);
            stick(d.lx, d.ly, &st[2], &st[3]);
        }
        unsigned z = touch_zones();
        for (int k = 0; k < 8; k++)
            if (z >> k & 1) m |= src_map[S_FTL + k];
        if (ffwd_key >= 0) {                                  /* --ffwdkey (the key is not a game button) */
            int ff = ffwd_key < S_FTL ? (n > 0 && (held_all & src_vita[ffwd_key]) != 0) : (int)(z >> (ffwd_key - S_FTL) & 1);
            if (ffwd_toggle) {                                /* a press (up -> down) flips it */
                static int ff_was, ff_on;
                if (ff && !ff_was) ff_on = !ff_on;
                ff_was = ff;
                ff = ff_on;
            }
            static unsigned ff_logged;
            if (ff != hle_ffwd_held && ff_logged < 200) {
                ff_logged++;
                LOG("pad: fast-forward %s (frame %llu)\n", ff ? "held" : "released", (unsigned long long)hle_frame);
            }
            if (hle_rtlog_mode != 2) hle_ffwd_held = ff;   /* (--rtplay: the recording's state, hle_ffwd_pad) */
        }
        {   /* --powertick 1 (hle_vita_life.c): the controls in use (a button, a touch zone, a stick off its centre) */
            extern volatile uint64_t hle_vita_input_us;
            int sx = 0;
            for (int k = 0; k < 4; k++) sx |= st[k] < 0x60 || st[k] > 0xA0;
            if ((held_all & ~(unsigned)SCE_CTRL_INTERCEPTED) || z || sx) hle_vita_input_us = sceKernelGetProcessTimeWide();
        }
        static uint16_t last;
        static unsigned logged;
        if (m != last && m && logged < 400) {
            logged++;
            LOG("pad (live): buttons %04x sticks R %02x,%02x L %02x,%02x (frame %llu)\n", m, st[0], st[1], st[2],
                st[3], (unsigned long long)hle_frame);
        }
        last = m;
    }
    memcpy(sticks, st, 4);
    return m;
}

static FILE *rec_f;                                           /* --record-input */
static char rec_name[200];
static int rec_session = -1;                                  /* --record-session: -1 default (on with --record-input) */
static char rec_args[8192], rec_card[128];                    /* header: the args line, the card folder's name */
/* the recording is written by the game thread (rec_put, the MARK / FFWD comments); the once-a-second flush comes from
   the status update, which runs on its own thread under --statthread (the default): an fflush there raced the game
   thread's fprintf on the same FILE (newlib's FILE is not locked here) and wrote buffer contents twice / at the wrong
   offset (lane MARK1: 14 damaged places in a 75-minute session, one of them read as every button held). So the status
   thread only asks; the game thread flushes at its next pad read. final (hle_plat_exit, on the game thread): now. */
static volatile int rec_flush_req;
void hle_vita_input_flush(int final)
{
    if (!rec_f) return;
    if (final) { fflush(rec_f); rec_flush_req = 0; }
    else rec_flush_req = 1;
}
const char *hle_vita_input_file(void) { return rec_f ? rec_name : NULL; }   /* the recording (--netlog sends it) */
void hle_vita_pad_set_args(const char *line) { snprintf(rec_args, sizeof rec_args, "%s", line); }

/* --record-session: every boot makes its own recording <base>_<YYYYMMDD-HHMMSS>.txt and a copy of the --memcard folder
   (cards_sessions/<card>_<same stamp>/), so a recording can be replayed from the card state it started from and a
   boot never overwrites an earlier recording. Never blocks play: a failed copy is only a log line. */
static char sess_log[3072];                                   /* the messages again at the recording's open: the log may not
                                                                 be ready (or be cut) when the setup runs */
#define SLOG(...) do { LOG(__VA_ARGS__); size_t o_ = strlen(sess_log); \
    if (o_ < sizeof sess_log - 300) snprintf(sess_log + o_, sizeof sess_log - o_, __VA_ARGS__); } while (0)
#define SESS_DIR VITA_DATA_DIR "/cards_sessions"
#define SESS_KEEP 50
static int cp_file(const char *src, const char *dst)
{
    FILE *a = fopen(src, "rb"), *b = a ? fopen(dst, "wb") : NULL;
    int ok = a && b;
    static char buf[32768];
    size_t n;
    while (ok && (n = fread(buf, 1, sizeof buf, a)) > 0) ok = fwrite(buf, 1, n, b) == n;
    if (a) fclose(a);
    if (b && fclose(b)) ok = 0;
    return ok;
}
static int cp_tree(const char *src, const char *dst, unsigned *files, unsigned long *bytes)
{
    SceUID d = sceIoDopen(src);
    if (d < 0) return 0;
    sceIoMkdir(dst, 0777);
    int ok = 1;
    SceIoDirent e;
    memset(&e, 0, sizeof e);
    while (sceIoDread(d, &e) > 0) {
        if (!strcmp(e.d_name, ".") || !strcmp(e.d_name, "..")) continue;
        char s[400], t[400];
        snprintf(s, sizeof s, "%s/%s", src, e.d_name);
        snprintf(t, sizeof t, "%s/%s", dst, e.d_name);
        if (SCE_S_ISDIR(e.d_stat.st_mode)) ok &= cp_tree(s, t, files, bytes);
        else if (cp_file(s, t)) { (*files)++; *bytes += (unsigned long)e.d_stat.st_size; }
        else { ok = 0; SLOG("pad: session: cannot copy %s\n", s); }
    }
    sceIoDclose(d);
    return ok;
}
static void rm_tree(const char *path)
{
    SceUID d = sceIoDopen(path);
    if (d >= 0) {
        SceIoDirent e;
        memset(&e, 0, sizeof e);
        while (sceIoDread(d, &e) > 0) {
            if (!strcmp(e.d_name, ".") || !strcmp(e.d_name, "..")) continue;
            char s[400];
            snprintf(s, sizeof s, "%s/%s", path, e.d_name);
            if (SCE_S_ISDIR(e.d_stat.st_mode)) rm_tree(s);
            else sceIoRemove(s);
        }
        sceIoDclose(d);
    }
    sceIoRmdir(path);
}
/* "<card>_YYYYMMDD-HHMMSS" exactly (the folders this code made) */
static int sess_match(const char *n, const char *card)
{
    size_t k = strlen(card);
    if (strncmp(n, card, k) || n[k] != '_' || strlen(n) != k + 16) return 0;
    for (int i = 0; i < 15; i++) {
        char c = n[k + 1 + i];
        if (i == 8 ? c != '-' : (c < '0' || c > '9')) return 0;
    }
    return 1;
}
static void sess_prune(const char *card)
{
    static char names[SESS_KEEP + 64][160];
    int n = 0;
    SceUID d = sceIoDopen(SESS_DIR);
    if (d < 0) return;
    SceIoDirent e;
    memset(&e, 0, sizeof e);
    while (sceIoDread(d, &e) > 0)
        if (SCE_S_ISDIR(e.d_stat.st_mode) && sess_match(e.d_name, card) && n < (int)(sizeof names / sizeof *names))
            snprintf(names[n++], sizeof names[0], "%s", e.d_name);
    sceIoDclose(d);
    for (int i = 1; i < n; i++)                               /* the stamp sorts as time (same card prefix) */
        for (int j = i; j > 0 && strcmp(names[j - 1], names[j]) > 0; j--) {
            char t[160];
            memcpy(t, names[j], sizeof t); memcpy(names[j], names[j - 1], sizeof t); memcpy(names[j - 1], t, sizeof t);
        }
    for (int i = 0; i < n - SESS_KEEP; i++) {
        char p[400];
        snprintf(p, sizeof p, SESS_DIR "/%s", names[i]);
        rm_tree(p);
        SLOG("pad: session: removed old snapshot %s (keeping the newest %d)\n", p, SESS_KEEP);
    }
}
static void session_start(void)
{
    SceDateTime t;
    memset(&t, 0, sizeof t);
    sceRtcGetCurrentClockLocalTime(&t);
    char stamp[24];
    snprintf(stamp, sizeof stamp, "%04u%02u%02u-%02u%02u%02u", t.year, t.month, t.day, t.hour, t.minute, t.second);
    char base[200];
    snprintf(base, sizeof base, "%s", rec_name);
    size_t bl = strlen(base);
    if (bl > 4 && !strcmp(base + bl - 4, ".txt")) base[bl - 4] = 0;
    snprintf(rec_name, sizeof rec_name, "%.150s_%s.txt", base, stamp);
    SLOG("pad: session: recording will go to %s/%s\n", VITA_DATA_DIR, rec_name);
    const char *mc = hle_mc_host_dir ? hle_mc_host_dir : "";
    const char *sl = strrchr(mc, '/');
    snprintf(rec_card, sizeof rec_card, "%s", sl ? sl + 1 : mc);
    if (!rec_card[0]) { SLOG("pad: session: no card folder: no snapshot\n"); return; }
    char dst[400];
    snprintf(dst, sizeof dst, SESS_DIR "/%s_%s", rec_card, stamp);
    sceIoMkdir(VITA_DATA_DIR, 0777);
    sceIoMkdir(SESS_DIR, 0777);
    unsigned files = 0;
    unsigned long bytes = 0;
    unsigned t0 = sceKernelGetProcessTimeLow();
    if (cp_tree(mc, dst, &files, &bytes))
        SLOG("pad: session: card snapshot %s -> %s (%u files, %lu KB, %u ms)\n", mc, dst, files, bytes >> 10,
            (sceKernelGetProcessTimeLow() - t0) / 1000);
    else
        SLOG("pad: session: CARD SNAPSHOT FAILED (%s -> %s, %u files copied): play continues without a full snapshot\n",
            mc, dst, files);
    sess_prune(rec_card);
}

static void rec_put(uint16_t m, const uint8_t st[4])
{
    static uint16_t lm;
    static uint8_t ls[4];
    static int any, failed;
    if (!rec_name[0] || failed) return;
    if (!rec_f) {
        char path[300];
        snprintf(path, sizeof path, VITA_DATA_DIR "/%s", rec_name);
        if (!(rec_f = fopen(path, "w"))) { failed = 1; LOG("pad: --record-input: cannot create %s\n", path); return; }
        LOG("pad: recording the input to %s\n", path);
        if (sess_log[0]) LOG("pad: session (at boot):\n%s", sess_log);
        fprintf(rec_f, "# ps2rc input recording: read vtime buttons rx ry lx ly (hex), a line per change\n");
        if (rec_session > 0) {                                /* (short lines: the replay reader's buffer is 160) */
            fprintf(rec_f, "# build: %s (%d)\n# card: %s (snapshot cards_sessions/%s_<this file's stamp>)\n", HLE_BUILD_ID,
                    HLE_BUILD_NUM, rec_card, rec_card);
            const char *ra = rec_args + strspn(rec_args, " ");
            for (size_t o = 0; o < strlen(ra); o += 100) fprintf(rec_f, "# args: %.100s\n", ra + o);
        }
    }
    if (rec_flush_req) { rec_flush_req = 0; fflush(rec_f); }   /* (the status update's request: on this thread) */
    if (any && m == lm && !memcmp(st, ls, 4)) return;
    any = 1; lm = m; memcpy(ls, st, 4);
    fprintf(rec_f, "%u %llu %04x %02x %02x %02x %02x\n", hle_vita_pad_reads, (unsigned long long)hle_vtime, m, st[0],
            st[1], st[2], st[3]);
}

/* --replay-input FILE (in the data folder): a --record-input recording played back read for read, as the host's
   --replay-input does: the n-th pad read returns what the n-th read of the recorded session returned (the Vita's
   controls off). The recording's vtime at a change is checked against this run's: the first difference is logged
   (the run has left the recorded path from there on: a benchmark replay is then no longer the same run) */
typedef struct { uint32_t read; uint64_t vt; uint16_t m; uint8_t st[4]; } RepEv;
static RepEv *rep;
static size_t n_rep, rep_i;
static char rep_name[200];
static int rep_timed;                                         /* --replay-timed (below) */
static void replay_load(void)
{
    char path[300];
    snprintf(path, sizeof path, VITA_DATA_DIR "/%s", rep_name);
    FILE *f = fopen(path, "r");
    if (!f) { LOG("pad: --replay-input: cannot open %s\n", path); return; }
    char line[160];
    size_t cap = 0;
    while (fgets(line, sizeof line, f)) {
        unsigned r, m, a, b, c, d;
        unsigned long long vt;
        if (line[0] == '#' || sscanf(line, "%u %llu %x %x %x %x %x", &r, &vt, &m, &a, &b, &c, &d) != 7) continue;
        if (n_rep == cap) {
            RepEv *n = realloc(rep, (cap ? cap * 2 : 4096) * sizeof *rep);
            if (!n) break;
            rep = n;
            cap = cap ? cap * 2 : 4096;
        }
        rep[n_rep++] = (RepEv){r, vt, (uint16_t)m, {(uint8_t)a, (uint8_t)b, (uint8_t)c, (uint8_t)d}};
    }
    fclose(f);
    LOG("pad: --replay-%s: %u changes from %s (to read %u, vtime %.3f s)\n", rep_timed ? "timed" : "input",
        (unsigned)n_rep, path, n_rep ? rep[n_rep - 1].read : 0, n_rep ? (double)rep[n_rep - 1].vt / EE_HZ : 0.0);
}
/* --replay-timed FILE: the same recording applied by game time instead of read for read (as a --pad script: each
   change at the vtime it was made, whatever the read count; a run that drifts a few frames keeps the same inputs at
   the same game time - for a benchmark that compares builds) */
static uint16_t replay_timed_read(uint8_t sticks[4])
{
    static uint16_t m;
    static uint8_t st[4] = {0x80, 0x80, 0x80, 0x80};
    static int ended;
    while (rep_i < n_rep && rep[rep_i].vt <= hle_vtime) {
        m = rep[rep_i].m;
        memcpy(st, rep[rep_i].st, 4);
        rep_i++;
    }
    if (rep_i == n_rep && !ended) {
        ended = 1;
        LOG("pad: --replay-timed: the recording ends at vtime %.3f s (frame %llu, read %u; recorded: read %u)\n",
            (double)hle_vtime / EE_HZ, (unsigned long long)hle_frame, hle_vita_pad_reads, rep[n_rep - 1].read);
    }
    memcpy(sticks, st, 4);
    return m;
}
static uint16_t replay_read(uint8_t sticks[4])
{
    static uint16_t m;
    static uint8_t st[4] = {0x80, 0x80, 0x80, 0x80};
    static int warned, ended;
    while (rep_i < n_rep && rep[rep_i].read <= hle_vita_pad_reads) {
        if (rep[rep_i].read == hle_vita_pad_reads && rep[rep_i].vt != hle_vtime && !warned) {
            warned = 1;
            LOG("pad: --replay-input: OUT OF STEP at read %u: recorded vtime %llu, this run %llu (frame %llu)\n",
                hle_vita_pad_reads, (unsigned long long)rep[rep_i].vt, (unsigned long long)hle_vtime,
                (unsigned long long)hle_frame);
        }
        m = rep[rep_i].m;
        memcpy(st, rep[rep_i].st, 4);
        rep_i++;
    }
    if (rep_i == n_rep && !ended) {
        ended = 1;
        LOG("pad: --replay-input: the recording ends at read %u (frame %llu)%s\n", hle_vita_pad_reads,
            (unsigned long long)hle_frame, warned ? "" : ", in step all the way");
    }
    memcpy(sticks, st, 4);
    return m;
}

static void mark_take(void)                                   /* (game thread) */
{
    static unsigned seen, n;
    if (seen == hle_vita_mark_req) return;
    seen = hle_vita_mark_req;
    n++;
    hle_rtlog_mark(n);                                        /* (the log line; the --rtrec record) */
    if (rec_f) {
        fprintf(rec_f, "# MARK %u frame %llu vtime %llu read %u\n", n, (unsigned long long)hle_frame,
                (unsigned long long)hle_vtime, hle_vita_pad_reads);
        fflush(rec_f);
    }
    extern void hle_pack_mark(unsigned n) __attribute__((weak));   /* (the pack: a shot of the next present) */
    if (hle_pack_mark) hle_pack_mark(n);
}
uint16_t hle_plat_pad_read(uint8_t sticks[4])
{
    hle_vita_pad_reads++;
    if (mark_opt > 0) mark_take();
    double t = (double)hle_vtime / EE_HZ;
    uint16_t m;
    if (rep) m = rep_timed ? replay_timed_read(sticks) : replay_read(sticks);
    else if (in_mode == IN_SCRIPT || (in_mode == IN_MIX && t < script_end)) m = script_read(t, sticks);
    else m = live_read(sticks);
    rec_put(m, sticks);
    hle_ffwd_pad();                                           /* (--ffwd: --rtrec records / --rtplay forces the key) */
    {   /* the fast-forward state changes as comments in the input recording (old readers skip them) */
        static int ff_last;
        if (rec_f && hle_ffwd_held != ff_last)
            fprintf(rec_f, "# FFWD %s read %u frame %llu vtime %llu\n", hle_ffwd_held ? "on" : "off", hle_vita_pad_reads,
                    (unsigned long long)hle_frame, (unsigned long long)hle_vtime);
        ff_last = hle_ffwd_held;
    }
    return m;
}

/* ------------------------------------------------------------------ options */
int hle_vita_pad_arg(int argc, char **argv, int *i)
{
    const char *a = argv[*i], *v = *i + 1 < argc ? argv[*i + 1] : NULL;
    if (!strcmp(a, "--no-live-pad")) { in_mode = IN_SCRIPT; return 1; }
    if (!v) return 0;
    if (!strcmp(a, "--rear-lr")) {
        if ((rear_lr = atoi(v) != 0)) {                 /* the front bars' buttons to the rear corners */
            for (int k = 0; k < 4; k++) { src_map[S_RTL + k] = src_map[S_FTL + (k == 0 ? 0 : k == 1 ? 2 : k == 2 ? 1 : 3)]; }
            src_map[S_FTL] = src_map[S_FBL] = src_map[S_FTR] = src_map[S_FBR] = 0;
        }
        (*i)++;
        return 1;
    }
    if (!strcmp(a, "--mark")) { mark_opt = atoi(v); (*i)++; return 1; }
    if (!strcmp(a, "--ffwdtoggle")) { ffwd_toggle = atoi(v) != 0; (*i)++; return 1; }
    if (!strcmp(a, "--ffwdkey")) { snprintf(ffwd_key_name, sizeof ffwd_key_name, "%s", v); (*i)++; return 1; }
    if (!strcmp(a, "--invert-rs")) { cam.invert = atoi(v) & 3; (*i)++; return 1; }
    if (!strcmp(a, "--camx")) { cam.sx = cam_speed(atoi(v)); (*i)++; return 1; }
    if (!strcmp(a, "--camy")) { cam.sy = cam_speed(atoi(v)); (*i)++; return 1; }
    if (!strcmp(a, "--cheats")) { cheats_on = atoi(v) != 0; (*i)++; return 1; }
    if (!strcmp(a, "--sharp")) { int s = atoi(v); cam.sharp = s < 0 ? 0 : s > SHARP_MAX ? SHARP_MAX : s; (*i)++; return 1; }
    if (!strcmp(a, "--cammenu")) { cam_menu_on = atoi(v) != 0; (*i)++; return 1; }
    if (!strcmp(a, "--pad")) pad_script(v);
    else if (!strcmp(a, "--input")) {
        if (!strcmp(v, "script")) in_mode = IN_SCRIPT;
        else if (!strcmp(v, "live")) in_mode = IN_LIVE;
        else if (!strcmp(v, "mix")) in_mode = IN_MIX;
        else LOG("args.txt: --input %s: not script, live or mix (ignored)\n", v);
    } else if (!strcmp(a, "--pad-map")) pad_map(v);
    else if (!strcmp(a, "--deadzone")) { dead = atoi(v); if (dead < 0) dead = 0; if (dead > 100) dead = 100; }
    else if (!strcmp(a, "--stick-mode")) wide = strcmp(v, "analog") != 0;
    else if (!strcmp(a, "--overlay")) hle_vita_overlay_on = atoi(v) != 0;
    else if (!strcmp(a, "--record-session")) rec_session = atoi(v) != 0;
    else if (!strcmp(a, "--record-input")) snprintf(rec_name, sizeof rec_name, "%s", v);
    else if (!strcmp(a, "--replay-input")) snprintf(rep_name, sizeof rep_name, "%s", v);
    else if (!strcmp(a, "--replay-timed")) { snprintf(rep_name, sizeof rep_name, "%s", v); rep_timed = 1; }
    else return 0;
    (*i)++;
    return 1;
}

int hle_vita_pad_setup(void)
{
    if (rec_name[0] && rec_session != 0) { rec_session = 1; session_start(); }
    if (mark_opt < 0) mark_opt = 0;                       /* (debug switch: off unless asked; --mark 1 in play args) */
    {   /* --rtrec 1 (or auto): the --rtclock jumps beside the input recording: <recording without .txt>.rt */
        const char *rn = hle_rtlog_name();
        if (rn && (!strcmp(rn, "1") || !strcmp(rn, "auto"))) {
            char b[220];
            snprintf(b, sizeof b, "%s", rec_name[0] ? rec_name : "rtrec.txt");
            size_t l = strlen(b);
            if (l > 4 && !strcmp(b + l - 4, ".txt")) b[l - 4] = 0;
            strcat(b, ".rt");
            hle_rtlog_set_rec(b);
        }
    }
    if (mark_opt > 0) LOG("pad: --mark %d: two fingers on the picture = a MARK (log, input recording, --rtrec, shot)\n", mark_opt);
    if (rep_name[0]) {
        replay_load();
        if (rep) in_mode = IN_SCRIPT;                 /* (the Vita's controls off; no --pad presses either) */
        n_pad_ev = rep ? 0 : n_pad_ev;
    }
    if (in_mode == IN_DEFAULT) in_mode = n_pad_ev ? IN_SCRIPT : IN_LIVE;
    if (in_mode == IN_LIVE && n_pad_ev) LOG("pad: --input live: the --pad script (%d presses) is ignored\n", n_pad_ev);
    live_on = in_mode != IN_SCRIPT;
    static const char *const mn[] = {"?", "script", "live", "mix"};
    if (!hle_pack_paused) cam_menu_on = 0;
    if (cam_menu_on && live_on) cam_load();
    hle_vita_sharp = cam.sharp;
    if (cam_menu_on && cheats_on && hle_pack_cheats)
        while (ncheats < CHEATS_MAX && hle_pack_cheats[ncheats].name) ncheats++;
    if (cam.invert || rear_lr) LOG("pad: --invert-rs %d, --rear-lr %d\n", cam.invert, rear_lr);
    LOG("pad: camera: invert %d, speed x %d%% y %d%%, menu on the pause screen %s\n", cam.invert, cam.sx, cam.sy,
        cam_menu_on ? "on" : "off");
    LOG("pad: input %s (%d scripted presses%s)\n", mn[in_mode], n_pad_ev,
        in_mode == IN_MIX ? ", then the Vita's controls" : "");
    if (in_mode == IN_MIX) LOG("pad: mix: the script until %.3f s of game time, then the Vita's controls\n", script_end);
    if (!live_on) return 0;
    if (hle_ffwd_rate > 0) {                          /* --ffwd: reserve the key (after --rear-lr / --pad-map) */
        for (int k = 0; k < N_SRC; k++)
            if (word_eq(ffwd_key_name, strlen(ffwd_key_name), src_name[k])) ffwd_key = k;
        if (ffwd_key < 0) LOG("pad: --ffwdkey %s: not a source name (fast-forward key off)\n", ffwd_key_name);
        else {
            LOG("pad: fast-forward x%d while %s is held (was a game button: %04x; now none)\n", hle_ffwd_rate,
                src_name[ffwd_key], src_map[ffwd_key]);
            src_map[ffwd_key] = 0;
        }
    }
    int r = sceCtrlSetSamplingMode(wide ? SCE_CTRL_MODE_ANALOG_WIDE : SCE_CTRL_MODE_ANALOG);
    touch_init();
    char line[512];
    int o = snprintf(line, sizeof line, "pad: Vita -> DualShock 2 port 0 (sticks %s, sampling mode %d, dead zone %d):",
                     wide ? "analog wide" : "analog", r, dead);
    for (int k = 0; k < N_SRC && o < (int)sizeof line - 32; k++) {
        if (!src_map[k]) continue;
        o += snprintf(line + o, sizeof line - o, " %s=", src_name[k]);
        int first = 1;
        for (unsigned j = 0; j < sizeof ps2_name / sizeof ps2_name[0] && o < (int)sizeof line - 16; j++)
            if (ps2_name[j].m && (src_map[k] & ps2_name[j].m)) {
                o += snprintf(line + o, sizeof line - o, "%s%s", first ? "" : "+", ps2_name[j].n);
                first = 0;
            }
    }
    LOG("%s\n", line);
    return 1;
}
