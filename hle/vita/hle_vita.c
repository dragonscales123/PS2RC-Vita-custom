/* hle_vita.c - Vita platform layer (ARMv7, VitaSDK) of the HLE runtime + the entry point of the Vita build.
 *
 * The host harness's choices (hle/host/hle_host.c) on the Vita: newlib files and logs, sceIo positioned reads for the
 * disc, guest threads as coroutines (vita/hle_ctx_vita.S), the scripted pad or the Vita's own controls
 * (hle_vita_pad.c), the PSP memory layout. Everything the run needs is in the data directory VITA_DATA_DIR
 * (ux0:data/ps2rc/<pack>/, made from the user's own disc on their PC):
 *     disc/            the extracted boot files + DISC.ISO (the user's disc image)   discmap.txt, iso_meta.bin
 *     memcard/         slot 1 (optional)        args.txt   host-harness options (optional, one line)
 *                      (--memcard <folder>: another folder in the data folder as slot 1; --cards saves: the card folder
 *                      in ux0:data/ps2rc-saves/<pack>/ instead, outside the data folder: hle_vita_life.c)
 * Outputs there: run.log (the core's log) and results.txt (the timing summary). The screen shows a status block:
 * real time, game (virtual) time, their ratio over the last 10 s and the whole run, vblanks per second.
 * Options in args.txt: --max-seconds N, --max-frames N, --verbose N, --pad T0-T1:MASK[@XX,YY],..., --paced [1|0], --pacelag MS, --rtclock 0|1, --rtclockmax MS,
 *   --ffwd N / --ffwd-at F0-F1,... / --ffwdkey SRC (hold-to-fast-forward: hle_bootpace.h, hle_vita_pad.c),
 * --no-idle-skip, --mainloop-limit N, --clock MHZ (CPU, default 444); the input (hle_vita_pad.c): --input
 * script|live|mix (default: script with --pad, else live), --no-live-pad (= --input script), --pad-map SRC=PS2,...,
 * --deadzone N, --stick-mode wide|analog. Without a --pad script the Vita's controls play and there is no run time
 * limit unless --max-seconds is given (600 s otherwise). --netlog IP:PORT: run.log, a heartbeat and the files the run
 * writes, live to a PC over Wi-Fi (hle_vita_netlog.c; off without it). --osdshift 1 (OLED burn-in): the status text
 * moved by a few pixels each run and its steady lines dimmed (default off: sceKernelGetModel cannot tell an OLED model).
 * A pack's alert lines (hle_pack_alert_lines, e.g. FF12's --loudfb fallback banner) are drawn in magenta under line 6.
 */
#include <psp2/ctrl.h>
#include <psp2/display.h>
#include <psp2/appmgr.h>
#include <psp2/io/fcntl.h>
#include <psp2/io/stat.h>
#include <psp2/kernel/processmgr.h>
#include <psp2/kernel/sysmem.h>
#include <psp2/kernel/threadmgr.h>
#include <psp2/power.h>
#include <psp2/rtc.h>
#include <malloc.h>
#include <stdarg.h>
#include <stdlib.h>
#include <string.h>
#include "hle.h"
#include "hle_prof.h"
#include "hle_memcard.h"
#include "hle_bootpace.h"                      /* --rtclock */
#include "hle_cheats.h"                        /* cheats.pnach, --cheats, --pnach */
#include "hle_vita_gxm.h"
#include "hle_vita_pad.h"
#include "hle_vita_netlog.h"
#include "hle_hact.h"
#include "hle_vita_heap.h"                       /* --heapacct, the low-heap guard */
#include "hle_fast.h"                            /* x_statthread */

#ifndef HLE_BUILD_ID
#define HLE_BUILD_ID "DEV"                                    /* mk/build.sh vita sets it */
#endif
#ifndef VITA_DATA_DIR
#define VITA_DATA_DIR "ux0:data/ps2rc/" HLE_PACK_NAME
#endif

/* guest RAM (32 MB), GS / SPU / IOP memory, stacks, the log buffer and a pack's caches: a GPU-heavy pack ran at ~90 MB
   (96 MB failed there, fragmented); the rest of the game partition is left to GPU memory blocks (hle_vita_gxm.c, a
   pack's GPU back-end). 108 MB (was 112): FF12's heap peaks at 94.6 MB in use (device runs 1023-1839 .. 1024-0904),
   13 MB spare; the 4 MB go to the system's main memory (GPU blocks, thread stacks, sceGxm render targets), which
   started at 52-54 MB free and has no fallback when a block fails. -DHLE_VITA_HEAP_MB=N to change it */
#ifndef HLE_VITA_HEAP_MB
#define HLE_VITA_HEAP_MB 108
#endif
int _newlib_heap_size_user = HLE_VITA_HEAP_MB * 1024 * 1024;
unsigned int sceUserMainThreadStackSize = 1024 * 1024;

static FILE *logf_;
static uint64_t t0_us;
static int paced, max_seconds_set, psp_layout = 1, clock_mhz = 444, gpu_mhz = 222, xbar_mhz = 166;
/* the lifecycle (hle_vita_life.c): --life, --powertick, --cards; the card folder's name (--memcard, default "memcard") */
int hle_vita_life_arg(int argc, char **argv, int *i);
void hle_vita_cards_setup(const char *name, int live_input);
void hle_vita_life_start(int live_input);
void hle_vita_life_frame(void);
void hle_vita_life_tick(void);
static const char *card_name = "memcard";
/* the clocks this run asked for (--clock, --gpuclock, --xbarclock; bus 222), set at the start and again after a system
   resume / pause (hle_vita_life.c): only_if_low - only when the system lowered one (the 30 s check); a change is logged */
void hle_vita_clocks_apply(const char *why, int only_if_low)
{
    int a0 = scePowerGetArmClockFrequency(), b0 = scePowerGetBusClockFrequency(), g0 = scePowerGetGpuClockFrequency(),
        x0 = scePowerGetGpuXbarClockFrequency();
    int low = a0 < clock_mhz || b0 < 222 || (gpu_mhz > 0 && g0 < gpu_mhz) || (xbar_mhz > 0 && x0 < xbar_mhz);
    if (only_if_low && !low) return;
    scePowerSetArmClockFrequency(clock_mhz);
    scePowerSetBusClockFrequency(222);
    if (gpu_mhz > 0) scePowerSetGpuClockFrequency(gpu_mhz);
    if (xbar_mhz > 0) scePowerSetGpuXbarClockFrequency(xbar_mhz);
    if (low || !only_if_low)
        LOG("VITA clocks (%s): ARM %d -> %d, bus %d -> %d, GPU %d -> %d, crossbar %d -> %d MHz%s\n", why, a0,
            scePowerGetArmClockFrequency(), b0, scePowerGetBusClockFrequency(), g0, scePowerGetGpuClockFrequency(), x0,
            scePowerGetGpuXbarClockFrequency(), low ? " (one was LOW)" : "");
}

/* ------------------------------------------------------------------ time */
static uint64_t now_us(void) { return sceKernelGetProcessTimeWide() - t0_us; }
double hle_host_seconds(void) { return (double)now_us() / 1e6; }
uint64_t hle_vita_real_us(void) { return now_us(); }
static int64_t pace_shift_us;
uint64_t hle_plat_pace_now_us(void)
{
    int64_t n = (int64_t)now_us() - pace_shift_us;
    return n > 0 ? (uint64_t)n : 0u;
}
void hle_plat_pace_adjust(int64_t us) { pace_shift_us += us; }
/* --paced: never ahead of real time. Lag beyond --pacelag ms (default 50) is forgiven (the pacing clock moved back), so
   a stretch that runs faster than real time after a slow one is held to 100 % instead of catching up; 0 = the old
   behaviour (the whole run's lag kept, no cap until virtual time catches up with the real clock) */
static int pace_lag_ms = 50, pacelag_set;
/* --pacelead MS (default 33 with --rtclock 1, else 0 = as before): an idle point waits only while virtual time is more
   than MS ahead of the pacing clock. Under --rtclock virtual time sits on the real clock, so every guest wait for a scheduled
   event (a VBlank edge, an alarm) became a real sleep of up to a VBlank at the idle points (device, CATCHUP2: the game
   thread asleep 10-14 % of a slow scene); with a lead the wait is borrowed and paid back while the frames run longer than
   their virtual cost (the catch-up stops while virtual time is ahead); a fast stretch is still held at the clock + MS */
static int pace_lead_ms = -1;                                 /* -1: 33 with --rtclock 1 (device A/B, CATCHUP2), else 0 */
static uint64_t pace_forgiven_us;
void hle_plat_pace(uint64_t vtime)
{
    if (!paced) return;
    uint64_t due = vtime * 1000000ull / EE_HZ, now = hle_plat_pace_now_us();
    const uint64_t lead = pace_lead_ms > 0 ? (uint64_t)pace_lead_ms * 1000u : 0;
    if (due > now + lead) sceKernelDelayThread((SceUInt)(due - now - lead));
    else if (due > now) ;                                     /* (inside the lead: borrowed) */
    else if (pace_lag_ms > 0 && now - due > (uint64_t)pace_lag_ms * 1000u) {
        uint64_t f = now - due - (uint64_t)pace_lag_ms * 1000u;
        pace_shift_us += (int64_t)f;
        pace_forgiven_us += f;
    }
}

/* ------------------------------------------------------------------ status screen: a 960x544 framebuffer, a 3x5 font */
#define FB_W 960
#define FB_H 544
static uint32_t *fb;
static int fb_dirty = 1;                                      /* the overlay changed since the last upload */
static const char font_chars[] = "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ.%:/-()+=,_";
static const uint8_t font_rows[][5] = {
    {7,5,5,5,7},{2,6,2,2,7},{7,1,7,4,7},{7,1,7,1,7},{5,5,7,1,1},{7,4,7,1,7},{7,4,7,5,7},{7,1,1,1,1},{7,5,7,5,7},
    {7,5,7,1,7},{2,5,7,5,5},{6,5,6,5,6},{3,4,4,4,3},{6,5,5,5,6},{7,4,6,4,7},{7,4,6,4,4},{3,4,5,5,3},{5,5,7,5,5},
    {7,2,2,2,7},{1,1,1,5,2},{5,5,6,5,5},{4,4,4,4,7},{5,7,7,5,5},{6,5,5,5,5},{2,5,5,5,2},{6,5,6,4,4},{2,5,5,6,3},
    {6,5,6,5,5},{3,4,2,1,6},{7,2,2,2,2},{5,5,5,5,7},{5,5,5,5,2},{5,5,7,7,5},{5,5,2,5,5},{5,5,2,2,2},{7,1,2,4,7},
    {0,0,0,0,2},{5,1,2,4,5},{0,2,0,2,0},{1,1,2,4,4},{0,0,7,0,0},{1,2,2,2,1},{4,2,2,2,4},{0,2,7,2,0},{0,7,0,7,0},
    {0,0,0,2,4},{0,0,0,0,7},
};
#define SC 3                                                  /* pixels per font pixel */
#define CW (4 * SC)                                           /* a character's advance */
#define LH (5 * SC + 4)                                       /* a line's height */
#define MX 4                                                  /* the margin from the screen's top left corner */
/* --osdshift 1 (OLED burn-in): the whole text block moved by osd_dx / osd_dy pixels, a new offset each run (from the
   clock), and its steady lines (white, green, grey, yellow) dimmed; red errors and the magenta alerts stay bright */
static int osd_shift = -1, osd_dx, osd_dy;
#define OSD_X0 (MX + osd_dx)
static void fb_fill(int y0, int h, int w, uint32_t abgr)
{
    for (int y = y0; y < y0 + h && y < FB_H; y++)
        for (int x = 0; x < FB_W; x++) fb[y * FB_W + x] = x >= osd_dx && x < osd_dx + w ? abgr : 0;
}
/* x_statlite (--statlite N, default 0), the once-a-second status update made cheaper without changing what the screen
   shows: 1 = a line drawn again only when its text or colour changed, only the changed rows copied into the overlay
   textures (non-cached memory: a full copy of the text block was ~2.5 ms), the heap figure (mallinfo walks the heap) taken
   only while the overlay is shown, and every 10th update while it is hidden; 2 = also the heap figure every 5th update
   and the log flushed every 5th update (a crash loses up to 5 s of run.log; --netlog has them) */
static int args_done;
static int statlite(void)
{
    static int m = -1;
    if (m < 0 && args_done) m = hle_x_opt("statlite", 1);   /* (default 1 since 2026-11-17, batch 2: lines redrawn when changed; 2 not default: it delays the log flush) */
    return m > 0 ? m : 0;
}
static int dirty_lo[2] = {FB_H, FB_H}, dirty_hi[2];          /* per overlay texture: the rows it lacks (copied when it is next) */
static char fbl_s[25][136];
static uint32_t fbl_c[25];
static unsigned char fbl_ok[25];
static void fb_mark(int y0, int y1)
{
    if (y1 > FB_H) y1 = FB_H;
    for (int k = 0; k < 2; k++) {
        if (y0 < dirty_lo[k]) dirty_lo[k] = y0;
        if (y1 > dirty_hi[k]) dirty_hi[k] = y1;
    }
}
int hle_vita_overlay_on = 1;                                  /* the status text drawn (a tap on the picture toggles) */
int hle_vita_overlay_h;                                       /* the rows the text reaches (the overlay drawn) */
#define RED 0xFF4040FFu
#define MAGENTA 0xFFFF30FFu                                   /* the pack's alerts (--loudfb: a fallback ran) */
/* a line of text in the top left corner on a translucent band as wide as the text; "" clears the line */
static void fb_text(int line, uint32_t abgr, const char *s)
{
    if (!fb || line < 0 || line > 24) return;
    if (statlite()) {
        if (fbl_ok[line] && fbl_c[line] == abgr && !strncmp(fbl_s[line], s, sizeof fbl_s[0] - 1) && strlen(s) < sizeof fbl_s[0]) return;
        snprintf(fbl_s[line], sizeof fbl_s[0], "%s", s);
        fbl_c[line] = abgr;
        fbl_ok[line] = 1;
    }
    int y0 = MX + osd_dy + line * LH, n = (int)strlen(s), maxc = (FB_W - 2 * MX - osd_dx) / CW;
    if (n > maxc) n = maxc;
    fb_mark(y0, y0 + LH);
    if (y0 + LH > hle_vita_overlay_h) hle_vita_overlay_h = y0 + LH;
    fb_fill(y0, LH, n ? 2 * MX + n * CW - SC : 0, 0xA0000000u);
    fb_dirty = 1;
    y0 += 2;
    if (osd_shift > 0 && abgr != RED && abgr != MAGENTA)          /* (dimmed: each colour channel at 5/8) */
        abgr = 0xFF000000u | ((abgr >> 3 & 0x1F1F1Fu) * 5);
    for (int col = 0; *s && col < maxc; s++, col++) {
        char ch = (*s >= 'a' && *s <= 'z') ? (char)(*s - 32) : *s;
        const char *p = strchr(font_chars, ch);
        if (!p || !ch) continue;
        const uint8_t *g = font_rows[p - font_chars];
        for (int r = 0; r < 5; r++)
            for (int b = 0; b < 3; b++)
                if (g[r] & (4 >> b))
                    for (int yy = 0; yy < SC; yy++)
                        for (int xx = 0; xx < SC; xx++)
                            fb[(y0 + r * SC + yy) * FB_W + OSD_X0 + col * CW + b * SC + xx] = abgr;
    }
}
static void fb_textf(int line, uint32_t abgr, const char *fmt, ...) __attribute__((format(printf, 3, 4)));
static void fb_textf(int line, uint32_t abgr, const char *fmt, ...)
{
    char buf[128];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    fb_text(line, abgr, buf);
}
#define WHITE 0xFFFFFFFFu
#define GREY 0xFF909090u
#define GREEN 0xFF60FF60u
#define YELLOW 0xFF40FFFFu
/* The screen (sceGxm, hle_vita_gxm.c): the game picture (a texture of the pack's GPU back-end, or the pack's GS output
   as RGB) scaled to the screen height, under the status text (fb: a 960x544 RGBA overlay, transparent where empty).
   fb is plain memory, drawn on the emulator's thread; with the GPU up, text_publish copies its rows into whichever of
   two overlay textures the screen does not use and switches to it (a pack may present from a thread of its own, at
   any moment: it never sees a line half drawn). */
extern int hle_pack_display(const uint8_t **rgb, int *w, int *h) __attribute__((weak));   /* the GS picture, RGB */
extern int hle_pack_display_tex(uintptr_t *tex, float uv[4]) __attribute__((weak));       /* ... or a SceGxmTexture */
static int gpu_ok;
static SceGxmTexture tex_text[2], tex_game;
static uint32_t *text_mem[2];
static int aspect_wide;                                       /* --aspect 16:9: the picture stretched to the full width */
static volatile int text_cur;                                 /* the overlay texture the screen uses */
static void text_publish(void)
{
    if (!gpu_ok || !fb_dirty) return;
    int n = text_cur ^ 1, rows = hle_vita_overlay_h > 0 && hle_vita_overlay_h < FB_H ? hle_vita_overlay_h : FB_H;
    if (statlite()) {
        if (dirty_hi[n] > dirty_lo[n]) memcpy(text_mem[n] + (size_t)dirty_lo[n] * FB_W, fb + (size_t)dirty_lo[n] * FB_W,
                                              (size_t)(dirty_hi[n] - dirty_lo[n]) * FB_W * 4);
        dirty_lo[n] = FB_H, dirty_hi[n] = 0;
    } else
        memcpy(text_mem[n], fb, (size_t)rows * FB_W * 4);
    __sync_synchronize();
    text_cur = n;
    fb_dirty = 0;
}
/* the status text as the screen has it now (the published overlay): <name>.ppm (RGB) and <name>a.pgm (its alpha), 960 x
   544, through hle_plat_write_file (--netlog sends them to the PC); for a pack's screenshot (FF12 --shot), to lay over
   its game picture on the PC. Any thread; a test switch's (the buffer is allocated for the call) */
int hle_plat_write_file(const char *name, const void *data, size_t n);
int hle_vita_osd_save(const char *name)
{
    const uint32_t *src = gpu_ok ? text_mem[text_cur] : fb;
    if (!src || !name) return -1;
    char hdr[32], fn[96];
    int hl = snprintf(hdr, sizeof hdr, "P6\n%d %d\n255\n", FB_W, FB_H);
    uint8_t *b = malloc((size_t)hl + (size_t)FB_W * FB_H * 3);
    if (!b) return -1;
    memcpy(b, hdr, (size_t)hl);
    for (int i = 0; i < FB_W * FB_H; i++) {
        uint32_t c = src[i];
        b[hl + 3 * i] = (uint8_t)c, b[hl + 3 * i + 1] = (uint8_t)(c >> 8), b[hl + 3 * i + 2] = (uint8_t)(c >> 16);
    }
    snprintf(fn, sizeof fn, "%s.ppm", name);
    int r = hle_plat_write_file(fn, b, (size_t)hl + (size_t)FB_W * FB_H * 3);
    hl = snprintf(hdr, sizeof hdr, "P5\n%d %d\n255\n", FB_W, FB_H);
    memcpy(b, hdr, (size_t)hl);
    for (int i = 0; i < FB_W * FB_H; i++) b[hl + i] = (uint8_t)(src[i] >> 24);
    snprintf(fn, sizeof fn, "%sa.pgm", name);
    if (hle_plat_write_file(fn, b, (size_t)hl + (size_t)FB_W * FB_H) < 0) r = -1;
    free(b);
    LOG("VITA: overlay saved as %s.ppm / %sa.pgm (offset +%d,+%d, aspect %s)\n", name, name, osd_dx, osd_dy,
        aspect_wide ? "16:9" : "4:3");
    return r;
}
/* a panel of a few lines over the picture (the camera menu), also with the status text hidden: line 0 the title (and any
   line that starts with \1), line sel highlighted; n = 0 takes it away. Two small textures of its own, the one the screen does not use drawn, then
   switched to. Made at the first call. One caller at a time (the pad read) */
#define PANEL_W 480
#define PANEL_LINES 12
#define PANEL_H (PANEL_LINES * LH + 8)
static uint32_t *panel_mem[2];
static SceGxmTexture tex_panel[2];
static volatile int panel_cur, panel_up;
void hle_vita_panel(const char *const *line, int n, int sel)
{
    static int failed;
    if (n <= 0) { panel_up = 0; return; }
    if (!gpu_ok || failed) return;
    if (!panel_mem[1]) {
        SceUID uid;
        for (int k = 0; k < 2; k++) {
            panel_mem[k] = hle_gxm_mem_alloc(SCE_KERNEL_MEMBLOCK_TYPE_USER_MAIN_NC_RW, PANEL_W * PANEL_H * 4, &uid);
            if (!panel_mem[k]) { failed = 1; LOG("VITA: no memory for the panel\n"); return; }
            sceGxmTextureInitLinear(&tex_panel[k], panel_mem[k], SCE_GXM_TEXTURE_FORMAT_U8U8U8U8_ABGR, PANEL_W, PANEL_H, 0);
        }
    }
    int c = panel_cur ^ 1;
    uint32_t *d = panel_mem[c];
    if (n > PANEL_LINES) n = PANEL_LINES;
    for (int i = 0; i < PANEL_W * PANEL_H; i++) {
        int y = i / PANEL_W;
        d[i] = y >= n * LH + 8 ? 0 : sel > 0 && y >= 4 + sel * LH && y < 4 + (sel + 1) * LH ? 0xE0804020u : 0xD0000000u;
    }
    for (int l = 0; l < n; l++) {
        const char *txt = line[l][0] == 1 ? line[l] + 1 : line[l];
        const uint32_t col_ = l == 0 || txt != line[l] ? YELLOW : l == sel ? WHITE : 0xFFC0C0C0u;
        for (int col = 0; txt[col] && col < (PANEL_W - 24) / CW; col++) {
            const char *p = strchr(font_chars, txt[col]);
            if (!p) continue;
            const uint8_t *g = font_rows[p - font_chars];
            for (int y = 0; y < 5 * SC; y++)
                for (int x = 0; x < 3 * SC; x++)
                    if (g[y / SC] & (4 >> (x / SC))) d[(6 + l * LH + y) * PANEL_W + 12 + col * CW + x] = col_;
        }
    }
    __sync_synchronize();
    panel_cur = c;
    panel_up = 1;
}
/* what the present lays over the picture: the panel while it is up, else the status text */
static const SceGxmTexture *overlay_tex(void) { return panel_up ? &tex_panel[panel_cur] : &tex_text[text_cur]; }
static uint32_t *game_px;                                     /* 640 x 512 RGBA: the software picture */
#define GAME_W 640
#define GAME_H 512
static void fb_init(void)
{
    fb = memalign(16, FB_W * FB_H * 4);
    if (fb) memset(fb, 0, FB_W * FB_H * 4);
}
/* no GPU: the status text straight to the screen (fb becomes a frame buffer in CDRAM; no game picture) */
static void direct_screen(void)
{
    SceUID uid = sceKernelAllocMemBlock("ps2rc_fb", SCE_KERNEL_MEMBLOCK_TYPE_USER_CDRAM_RW, 0x240000, NULL);
    void *mem = NULL;
    if (uid < 0 || sceKernelGetMemBlockBase(uid, &mem) < 0 || !mem) return;
    if (fb) { memcpy(mem, fb, FB_W * FB_H * 4); free(fb); }
    else memset(mem, 0, FB_W * FB_H * 4);
    fb = mem;
    SceDisplayFrameBuf d;
    memset(&d, 0, sizeof d);
    d.size = sizeof d;
    d.base = fb;
    d.pitch = FB_W;
    d.pixelformat = SCE_DISPLAY_PIXELFORMAT_A8B8G8R8;
    d.width = FB_W;
    d.height = FB_H;
    sceDisplaySetFrameBuf(&d, SCE_DISPLAY_SETBUF_NEXTFRAME);
    fb_text(1, RED, "GPU NOT STARTED - SEE RUN.LOG");
}
/* the GPU and the screen; again after a failure does nothing (the log has the reason) */
static void gpu_init(void)
{
    static int tried;
    if (tried) return;
    tried = 1;
    if (!hle_gxm_init()) { direct_screen(); return; }
    if (hle_x_opt("gpuprobe", 1) & 1) { hle_gxm_probe("boot"); hle_gxm_probe_done(); }   /* (lane GPUMODE) */
    {   /* ux0 free space on every launch (user-mode call; devctl 0x3001 is refused for apps) */
        uint64_t mx = 0, fr = 0;
        int r = sceAppMgrGetDevInfo("ux0:", &mx, &fr);
        if (r < 0) LOG("VITA storage: ux0 GetDevInfo failed %08x\n", (unsigned)r);
        else LOG("VITA storage: ux0 free %llu MB of %llu MB\n", (unsigned long long)(fr >> 20), (unsigned long long)(mx >> 20));
    }
    SceUID uid;
    for (int k = 0; k < 2; k++)
        text_mem[k] = hle_gxm_mem_alloc(SCE_KERNEL_MEMBLOCK_TYPE_USER_MAIN_NC_RW, FB_W * FB_H * 4, &uid);
    game_px = hle_gxm_mem_alloc(SCE_KERNEL_MEMBLOCK_TYPE_USER_MAIN_NC_RW, GAME_W * GAME_H * 4, &uid);
    if (!text_mem[0] || !text_mem[1] || !game_px) { LOG("VITA: no memory for the screen's textures\n"); return; }
    if (!fb) { fb = memalign(16, FB_W * FB_H * 4); if (fb) memset(fb, 0, FB_W * FB_H * 4); }
    if (!fb) { LOG("VITA: no memory for the status text\n"); return; }
    for (int k = 0; k < 2; k++) {
        memcpy(text_mem[k], fb, FB_W * FB_H * 4);
        sceGxmTextureInitLinear(&tex_text[k], text_mem[k], SCE_GXM_TEXTURE_FORMAT_U8U8U8U8_ABGR, FB_W, FB_H, 0);
    }
    fb_dirty = 0;
    sceGxmTextureInitLinear(&tex_game, game_px, SCE_GXM_TEXTURE_FORMAT_U8U8U8U8_ABGR, GAME_W, GAME_H, 0);
    gpu_ok = 1;
}
/* one screen: the current game picture (when `game`), then the text */
int hle_vita_hitch_arg(int argc, char **argv, int *i);
void hle_vita_hitch_start(void);
void hle_vita_hitch_frame(void);
extern volatile uint64_t hle_vita_present_n;
static void present(int game)
{
    if (!gpu_ok) return;
    if (game) hle_vita_present_n++;
    static int gw, gh;
    static uintptr_t gpu_tex;
    static float gpu_uv[4];
    if (game && hle_pack_display_tex && hle_pack_display_tex(&gpu_tex, gpu_uv)) gw = -1;   /* the GPU drew it */
    else if (game && hle_pack_display) {
        const uint8_t *rgb;
        int w, h;
        if (hle_pack_display(&rgb, &w, &h) && w > 0 && h > 0) {
            if (w > GAME_W) w = GAME_W;
            if (h > GAME_H) h = GAME_H;
            for (int y = 0; y < h; y++)
                for (int x = 0; x < w; x++) {
                    const uint8_t *c = rgb + 3 * (y * w + x);
                    game_px[y * GAME_W + x] = 0xFF000000u | c[0] | (uint32_t)c[1] << 8 | (uint32_t)c[2] << 16;
                }
            gw = w, gh = h;
        }
    }
    float w = aspect_wide ? FB_W : FB_H * 4.0f / 3.0f, x0 = (FB_W - w) / 2;   /* 4:3 at the screen height, or
                                                                                 the whole screen (--aspect 16:9) */
    if (gw < 0) hle_gxm_present((const SceGxmTexture *)gpu_tex, x0, 0, x0 + w, FB_H, gpu_uv, overlay_tex());
    else if (gw > 0) {
        float uv[4] = {0, 0, (float)gw / GAME_W, (float)gh / GAME_H};
        hle_gxm_present(&tex_game, x0, 0, x0 + w, FB_H, uv, overlay_tex());
    } else hle_gxm_present(NULL, 0, 0, 0, 0, NULL, overlay_tex());
}

/* (recipe: a pack's first-start shader warm-up, before the game runs) two lines of the status text, presented now */
int hle_vita_boot_text(const char *line1, const char *line2)
{
    if (line1) fb_text(2, YELLOW, line1);
    if (line2) fb_text(3, WHITE, line2);
    text_publish();
    present(0);
    SceCtrlData d;
    return sceCtrlPeekBufferPositive(0, &d, 1) > 0 && (d.buttons & SCE_CTRL_START);
}

#define ALERT_LINE 7                                          /* the pack's alert lines: 7 .. 7 + ALERT_MAX - 1 */
#define ALERT_MAX 14
/* once per real second (from the vblank hook): the status block, and every 10 s a timeline line in the log */
static int milestone_line __attribute__((unused)) = 9;
/* the threads this process made, for a pack's per-window CPU accounting (FF12 --eeprof's cpu line) */
SceUID hle_vita_thr_id[16];
const char *hle_vita_thr_name[16];
int hle_vita_thr_n;
void hle_vita_thr_note(const char *name, SceUID th)
{
    if (th >= 0 && hle_vita_thr_n < 16) { hle_vita_thr_id[hle_vita_thr_n] = th; hle_vita_thr_name[hle_vita_thr_n] = name; hle_vita_thr_n++; }
}
/* the core's worker thread (x_iopcore1 1, hle_iop_rt.c): any of cores 0-2, one step above the graphics threads (the
   pack's VIF1 / GS at 0x10000108) and below the game thread (0x10000100): it takes an idle core (core 0 while the game
   thread waits) or preempts VIF1 / GS for its ~0.5-1.5 ms a vblank. Pinned to core 1 below VIF1 it starved (g5d: the
   game thread waited 4.6 ms a step, 75.4 -> 68.3 %); core 1 above VIF1: 72.9 %; cores 0-2 above: 75.1 %.
   --iopc1prio / --iopc1mask change it */
static int iopc1_prio = 0x10000107, iopc1_mask = SCE_KERNEL_CPU_MASK_USER_0 | SCE_KERNEL_CPU_MASK_USER_1 | SCE_KERNEL_CPU_MASK_USER_2;
static void (*worker_fn)(void);
/* the worker's coroutine stacks (the IOP threads) are carved from ITS stack, like the game thread's: system calls from
   a stack outside the calling thread's own crash or hang (the first x_iopcore1 device runs hung at the first step) */
static SceUID worker_th = -1;
static uint8_t *wcarve_lo, *wcarve_hi;
#define WORKER_STACK_RESERVE (512u << 10)
static int worker_main(SceSize args, void *argp)
{
    (void)args; (void)argp;
    SceKernelThreadInfo ti;
    memset(&ti, 0, sizeof ti);
    ti.size = sizeof ti;
    if (sceKernelGetThreadInfo(sceKernelGetThreadId(), &ti) >= 0 && ti.stackSize > (int)WORKER_STACK_RESERVE) {
        wcarve_lo = (uint8_t *)ti.stack;
        wcarve_hi = wcarve_lo + ti.stackSize - WORKER_STACK_RESERVE;
    }
    LOG("VITA: worker thread: %u KB of its stack for coroutine stacks\n", wcarve_lo ? (unsigned)((wcarve_hi - wcarve_lo) >> 10) : 0u);
    worker_fn();
    return 0;
}
int hle_plat_worker_start(int kind, void (*fn)(void))
{
    (void)kind;
    worker_fn = fn;
    SceUID th = -1;
    unsigned mb;
    /* its stack holds the IOP threads' coroutine stacks (~1.6 MB for FF12's 25) + a 512 KB reserve: x_iopc1stack MB
       (default 4; was 12, which cost 12 MB of main memory - lowest main 20 -> 8 MB on the Mimic Queen) */
    int want = (int)hle_x_opt("iopc1stack", 4);
    if (want < 2) want = 2;
    for (mb = (unsigned)want; th < 0 && mb >= 2; mb -= 1)
        th = sceKernelCreateThread("ps2rc_iopc1", worker_main, iopc1_prio, mb << 20, 0, iopc1_mask, NULL);
    if (th < 0) { LOG("VITA: worker thread not created (%08x)\n", (unsigned)th); return -1; }
    worker_th = th;
    hle_vita_thr_note("iopc1", th);
    int r = sceKernelStartThread(th, 0, NULL);
    LOG("VITA: worker thread iopc1 priority %#x mask %#x stack %u MB start %08x\n", (unsigned)iopc1_prio,
        (unsigned)iopc1_mask, mb + 1, (unsigned)r);
    return r < 0 ? -1 : 0;
}
int hle_plat_sema_new(void) { SceUID s = sceKernelCreateSema("ps2rc_wk", 0, 0, 0x7FFFFFFF, NULL); return s < 0 ? -1 : (int)s; }
void hle_plat_sema_signal(int h) { sceKernelSignalSema((SceUID)h, 1); }
void hle_plat_sema_wait(int h) { sceKernelWaitSema((SceUID)h, 1, NULL); }
static volatile int log_bon;                                  /* (the log buffered: set by --statthread) */
static uint64_t su_t[6], su_n;                             /* (the once-a-second update's parts, us: text + heap, the
                                                              10 s log, netlog poll, text publish, log flush, the rest) */
static void status_update(int final)
{
    static uint64_t last_us, win_us, win_vt, win_fr;
    static uint32_t win_ff, win_iv, win_kk;                   /* the pack's frameskip counters at the window's start */
    static int next_log = 10;
    uint64_t us = now_us();
    if (!final && us - last_us < 1000000u) return;
    last_us = us;
    uint64_t q0 = sceKernelGetProcessTimeWide(), q1 = q0;
    double real = us / 1e6, game = (double)hle_vtime / EE_HZ;
    double wr = (us - win_us) / 1e6, wg = (double)(hle_vtime - win_vt) / EE_HZ;
    uint64_t wf = hle_frame - win_fr;
    /* frameskip (the pack's --catchup): drawn frames per real second over the same window as the speed, against what the
       game asks for (59.94 x frames / asked VBlanks) = the speed it would have without frameskip, and the mean skip k */
    extern int hle_pack_fsk_counters(uint32_t *frames, uint32_t *iv100, uint32_t *k100) __attribute__((weak));
    uint32_t c_ff = 0, c_iv = 0, c_kk = 0;
    int fsk = hle_pack_fsk_counters && hle_pack_fsk_counters(&c_ff, &c_iv, &c_kk);
    uint32_t d_ff = c_ff - win_ff, d_iv = c_iv - win_iv, d_kk = c_kk - win_kk;
    if (wr >= 10.0) { win_us = us; win_vt = hle_vtime; win_fr = hle_frame; win_ff = c_ff; win_iv = c_iv; win_kk = c_kk; }
    /* RUN: real s / the run limit; GAME: virtual s; SPEED: the last 10 s / the whole run / vblanks per real s (60 = full
       speed); HEAP: of the newlib heap. The renderer only when it is not the GPU (a fallback or an error) */
    if (hle_max_seconds >= (1 << 30))
        fb_textf(1, WHITE, "RUN: %.0fs  GAME: %.1fs  FRAME: %llu", real, game, (unsigned long long)hle_frame);
    else
        fb_textf(1, WHITE, "RUN: %.0fs / %ds  GAME: %.1fs  FRAME: %llu", real, hle_max_seconds, game,
                 (unsigned long long)hle_frame);
    static unsigned heap_kb_last;
    static unsigned upd_n;
    unsigned heap_kb;
    int lite = statlite();
    upd_n++;
    if (!lite || final || real >= next_log || (hle_vita_overlay_on ? upd_n % (lite >= 2 ? 5u : 1u) == 0 : upd_n % 10u == 0)) {
        struct mallinfo mi = mallinfo();                      /* (walks the heap: x_statlite takes it less often) */
        heap_kb = (unsigned)(mi.uordblks >> 10);
        heap_kb_last = heap_kb;
    } else heap_kb = heap_kb_last;
    unsigned heap_max_kb = (unsigned)(_newlib_heap_size_user >> 10);
    hle_vita_heap_kb = heap_kb;                               /* (the --netlog heartbeat) */
    fb_textf(2, heap_kb > heap_max_kb - heap_max_kb / 16 ? RED : GREEN, "SPEED: %.1f%% / %.1f%% / %.1f  HEAP: %.1f%%",
             wr > 0 ? 100.0 * wg / wr : 0.0, real > 0 ? 100.0 * game / real : 0.0, wr > 0 ? wf / wr : 0.0,
             heap_max_kb ? 100.0 * heap_kb / heap_max_kb : 0.0);
    {
        static int shown;
        if (fsk && wr > 0 && d_ff > 0) {
            double tgt = 5994.0 * d_ff / d_iv;               /* fps the game asks for */
            fb_textf(4, GREEN, "DRAWN %.1f/%.1f FPS (%.0f%%)  SKIP %.2fX", d_ff / wr, tgt, 100.0 * (d_ff / wr) / tgt,
                     d_kk / 100.0 / d_ff);
            shown = 1;
        } else if (shown && !fsk) fb_text(4, WHITE, ""), shown = 0;
    }
    extern const char *hle_pack_renderer(void) __attribute__((weak));   /* which renderer draws: no silent fallback */
    if (hle_pack_renderer) {
        const char *rn = hle_pack_renderer();
        static int shown;
        if (!strncmp(rn, "GPU", 3) && strncmp(rn, "GPU STARTING", 12)) { if (shown) fb_text(3, WHITE, ""), shown = 0; }
        else fb_textf(3, !strncmp(rn, "GPU STARTING", 12) ? GREY : RED, "RENDERER: %s", rn), shown = 1;
    }
    extern const char *hle_pack_status(int *active) __attribute__((weak));   /* the pack's note: a profiler's window
                                                                                  (yellow while it is open) */
    if (hle_pack_status) {
        int act = 0;
        const char *ps = hle_pack_status(&act);
        static int shown;
        if (ps && *ps) fb_text(5, act ? YELLOW : GREY, ps), shown = 1;
        else if (shown) fb_text(5, WHITE, ""), shown = 0;
    }
    /* the pack's alerts under the job label, magenta (FF12 --loudfb: a fallback counter that moved in the last seconds;
       the pack logs each with its frame); lines no longer given are cleared */
    extern int hle_pack_alert_lines(const char **lines, int max) __attribute__((weak));
    if (hle_pack_alert_lines && !final) {
        static int shown;
        const char *al[ALERT_MAX];
        int n = hle_pack_alert_lines(al, ALERT_MAX);
        if (n < 0) n = 0;
        if (n > ALERT_MAX) n = ALERT_MAX;
        for (int k = 0; k < n; k++) fb_text(ALERT_LINE + k, MAGENTA, al[k]);
        for (int k = n; k < shown; k++) fb_text(ALERT_LINE + k, WHITE, "");
        shown = n;
    }
    q1 = sceKernelGetProcessTimeWide();
    if (real >= next_log || final) {
        extern unsigned hle_vita_pad_reads;                   /* where the game is: a hang shows as one loop, no reads */
        static unsigned reads0;
        LOG("VITA: real %.1f s, game %.3f s, frame %llu, speed last %.0f s %.1f%%, whole run %.1f%%, heap %u KB; "
            "loop %08x, pad reads %u\n", real, game, (unsigned long long)hle_frame, wr, wr > 0 ? 100.0 * wg / wr : 0.0,
            real > 0 ? 100.0 * game / real : 0.0, heap_kb, (unsigned)hle_where, hle_vita_pad_reads - reads0);
        reads0 = hle_vita_pad_reads;
        next_log = (int)real + 10;
        static unsigned nlog;
        if (final || ++nlog % 6 == 0) hle_gxm_shader_stats();   /* (once a minute) */
        if (final || nlog % 3 == 0) hle_vita_mem_log("30 s");     /* (every 30 s; the netlog heartbeat: mainfree=) */
        if (paced && (final || nlog % 6 == 0)) LOG("VITA: --paced, lag forgiven %.1f s (--pacelag %d ms)\n",
                                                   pace_forgiven_us / 1e6, pace_lag_ms);
    }
    uint64_t q2 = sceKernelGetProcessTimeWide();
    hle_vita_netlog_poll();                                   /* --netlog: the sender's news */
    uint64_t q3 = sceKernelGetProcessTimeWide();
    text_publish();
    uint64_t q4 = sceKernelGetProcessTimeWide();
    if (lite < 2 || final || upd_n % 5 == 0) hle_plat_log_flush();   /* a crash loses at most a second of log (x_statlite 2: 5 s) */
    uint64_t q5 = sceKernelGetProcessTimeWide();
    { extern void hle_vita_input_flush(int final); hle_vita_input_flush(final); }   /* --record-input: asks the game thread (final: now) */
    hle_vita_life_tick();                                     /* --powertick: no dimming / auto-standby while it says so */
    uint64_t q6 = sceKernelGetProcessTimeWide();
    su_t[0] += q1 - q0; su_t[1] += q2 - q1; su_t[2] += q3 - q2; su_t[3] += q4 - q3; su_t[4] += q5 - q4; su_t[5] += q6 - q5;
    if (++su_n % 30 == 0 || final) {
        LOG("VITA status (%llu updates): text + heap %.0f us, 10 s log %.0f, netlog poll %.0f, text publish %.0f, log flush %.0f, "
            "rest %.0f us an update\n", (unsigned long long)su_n, su_t[0] / 30.0, su_t[1] / 30.0, su_t[2] / 30.0, su_t[3] / 30.0,
            su_t[4] / 30.0, su_t[5] / 30.0);
        memset(su_t, 0, sizeof su_t);
    }
}
/* x_statthread 1 (--statthread 1): the once-a-second status update (text, heap figures, log flush) on a thread of its own
   (cores 1-2, below every emulator thread) instead of the emulator thread's vblank: display / log only, no guest state */
#define ST_PRIO 0x10000118
static volatile int st_lock_, st_stop;
static SceUID st_th = -1;
static void st_lock(void) { while (__atomic_test_and_set(&st_lock_, __ATOMIC_ACQUIRE)) sceKernelDelayThread(100); }
static void st_unlock(void) { __atomic_clear(&st_lock_, __ATOMIC_RELEASE); }
static size_t log_bn;                                     /* (the log buffer's fill: below) */
#define LOGBUF (128u << 10)
static int st_main(SceSize args, void *argp)
{
    (void)args; (void)argp;
    while (!st_stop) {
        sceKernelDelayThread(100000);
        if (st_stop) break;
        st_lock();
        status_update(0);
        st_unlock();
        if (log_bn > LOGBUF / 2) hle_plat_log_flush();       /* (a busy log: written here before a writer finds the
                                                              buffer full and writes it out on its own thread) */
    }
    return 0;
}
static int st_thread(void)                                /* 1: the thread does the updates */
{
    static int mode = -1;
    if (mode < 0) {
        mode = hle_x_opt("statthread", 1) > 0;
        if (mode) {
            /* priority: user threads take 64 (high) .. 191 (low); 0x10000100 is the default, 160, so the offset may be at
               most +0x1F (0x10000120 = 192 was refused with 80028023, ILLEGAL_PRIORITY: the thread never ran). 0x10000118
               = 184: below the emulator (default), the pack's graphics threads (0x10000108) and the sound mixer
               (0x10000110) */
            st_th = sceKernelCreateThread("ps2rc_status", st_main, ST_PRIO, 0x10000, 0,
                                          SCE_KERNEL_CPU_MASK_USER_1 | SCE_KERNEL_CPU_MASK_USER_2, NULL);
            hle_vita_thr_note("status", st_th);
            if (st_th < 0 || sceKernelStartThread(st_th, 0, NULL) < 0) { LOG("VITA: --statthread: no thread (%08x)\n", (unsigned)st_th); mode = 0; }
            else { LOG("VITA: --statthread 1: the status update on its own thread (cores 1-2, priority %08x), the log buffered\n", ST_PRIO); log_bon = 1; }
        }
    }
    return mode;
}

/* ------------------------------------------------------------------ logging */
static volatile int log_busy;
/* spins briefly, then sleeps: a holder on a lower priority (e.g. an sceAvPlayer callback thread that logs) must get to run
   again, or a higher-priority spinner on its core starves it and every thread that logs hangs (fmv2, 2026-11-05) */
static void log_lock(void)
{
    for (int n = 0; __atomic_test_and_set(&log_busy, __ATOMIC_ACQUIRE); n++) {
        if (n < 64) __asm__ volatile("yield");
        else sceKernelDelayThread(50);
    }
}
static void log_unlock(void) { __atomic_clear(&log_busy, __ATOMIC_RELEASE); }
/* x_statthread: the writers fill one of two memory buffers (a copy under the log lock); the flush swaps them under that
   lock and writes the full one out under a file lock of its own, so the once-a-second write never holds a writer up.
   Lock order: the file lock, then the log lock (a writer whose buffer is full lets go of the log lock and flushes) */
static char log_b[2][LOGBUF];
static int log_bk;
static volatile int file_busy;
static void file_lock(void) { while (__atomic_test_and_set(&file_busy, __ATOMIC_ACQUIRE)) sceKernelDelayThread(100); }
static void file_unlock(void) { __atomic_clear(&file_busy, __ATOMIC_RELEASE); }
/* the freeze detector's writer: waits at most ~200 ms for the log lock (the game thread may hang holding it), and never
   flushes; 0 = not written (try again). *net_done: the netlog got the text already (never set here: the ring has one writer
   under the log lock) */
int hle_vita_log_try(const char *s, size_t n, int *net_done)
{
    (void)net_done;
    if (n > LOGBUF) n = LOGBUF;
    int got = 0;
    for (int k = 0; k < 200 && !got; k++) {
        if (!__atomic_test_and_set(&log_busy, __ATOMIC_ACQUIRE)) got = 1;
        else sceKernelDelayThread(1000);
    }
    if (!got) return 0;
    if (log_bon && log_bn + n > LOGBUF) { log_unlock(); return 0; }
    if (log_bon) { memcpy(log_b[log_bk] + log_bn, s, n); log_bn += n; }
    else if (logf_) fwrite(s, 1, n, logf_);
    if (hle_vita_netlog_on) hle_vita_netlog_put(s, n);
    log_unlock();
    return 1;
}
void hle_plat_log_flush(void);
void hle_plat_log_write(const char *s, size_t n)
{
    if (n > LOGBUF) n = LOGBUF;
    for (;;) {
        log_lock();
        if (!log_bon || log_bn + n <= LOGBUF) break;
        log_unlock();
        hle_plat_log_flush();                                 /* (the buffer full: written out here) */
    }
    if (log_bon) { memcpy(log_b[log_bk] + log_bn, s, n); log_bn += n; }
    else if (logf_) fwrite(s, 1, n, logf_);
    if (hle_vita_netlog_on) hle_vita_netlog_put(s, n);       /* --netlog: a copy for the PC */
    log_unlock();
}
void hle_plat_log_flush(void)
{
    if (!log_bon) { log_lock(); if (logf_) fflush(logf_); log_unlock(); return; }
    file_lock();
    log_lock();
    int k = log_bk;
    size_t m = log_bn;
    log_bk ^= 1;
    log_bn = 0;
    log_unlock();
    HACT_ENTER(HA_LOG);
    if (logf_ && m) fwrite(log_b[k], 1, m, logf_);
    if (logf_) fflush(logf_);
    HACT_LEAVE(HA_LOG);
    file_unlock();
}

/* newlib's assert (it aborts, and the crash screen hides everything): no printf here, the heap may be gone */
void __assert_func(const char *file, int line, const char *func, const char *expr)
{
    char num[12], *q = num + sizeof num - 1;
    *q = 0;
    do { *--q = (char)('0' + line % 10); line /= 10; } while (line && q > num);
    const char *parts[] = { "ASSERT FAILED: ", expr, " IN ", func ? func : "?", " (", file, ":", q, ")\n" };
    hle_plat_log_flush();                                     /* (--statthread: the buffered lines first) */
    log_bon = 0;
    if (logf_) {
        for (unsigned i = 0; i < sizeof parts / sizeof parts[0]; i++) fputs(parts[i], logf_);
        fflush(logf_);
    }
    if (hle_vita_netlog_on) {                                 /* --netlog: the PC sees it too (no lock: the end) */
        for (unsigned i = 0; i < sizeof parts / sizeof parts[0]; i++) hle_vita_netlog_put(parts[i], strlen(parts[i]));
        hle_vita_netlog_finish(NULL, 3000);
    }
    hle_vita_overlay_on = 1;
    fb_text(6, RED, "ASSERT FAILED (SEE RUN.LOG):");
    fb_text(7, RED, expr);
    fb_text(8, RED, func ? func : "?");
    fb_text(9, WHITE, "PRESS START TO QUIT");
    gpu_init();
    for (;;) {                                                /* not hle_plat_exit: it formats, and may assert again */
        SceCtrlData d;
        present(0);
        if (sceCtrlPeekBufferPositive(0, &d, 1) > 0 && (d.buttons & SCE_CTRL_START)) break;
        sceKernelDelayThread(50000);
    }
    sceKernelExitProcess(0);
    for (;;) sceKernelDelayThread(1000000);
}

static void stacks_log(const char *why);                     /* (the coroutine stacks: below) */
/* ------------------------------------------------------------------ system memory (outside the newlib heap) */
static volatile unsigned min_main_kb = ~0u;
static void free_kb(unsigned *main_kb, unsigned *cdram_kb, unsigned *phy_kb)
{
    SceKernelFreeMemorySizeInfo fm;
    memset(&fm, 0, sizeof fm);
    fm.size = sizeof fm;
    sceKernelGetFreeMemorySize(&fm);
    *main_kb = (unsigned)(fm.size_user >> 10), *cdram_kb = (unsigned)(fm.size_cdram >> 10);
    *phy_kb = (unsigned)(fm.size_phycont >> 10);
    if (*main_kb < min_main_kb) min_main_kb = *main_kb;      /* (two threads: a lost update only delays the lowest) */
}
unsigned hle_vita_free_main_kb(void)
{
    unsigned m, c, p;
    free_kb(&m, &c, &p);
    return m;
}
void hle_vita_mem_log(const char *why)
{
    unsigned m, c, p;
    free_kb(&m, &c, &p);
    struct mallinfo mi = mallinfo();
    LOG("VITA mem: %s: free KB main %u, CDRAM %u, phycont %u; lowest main %u; newlib heap %u KB in use, %u KB free "
        "inside, of %u KB (%u KB never used)\n", why, m, c, p, min_main_kb, (unsigned)(mi.uordblks >> 10),
        (unsigned)(mi.fordblks >> 10), (unsigned)(_newlib_heap_size_user >> 10),
        (unsigned)(((size_t)_newlib_heap_size_user > mi.arena ? (size_t)_newlib_heap_size_user - mi.arena : 0) >> 10));
    LOG("VITA power: %s: battery %d %% (%d of %d mAh), %s, charging %d, %d mV, battery temp %d (0.01 C), ARM %d MHz, "
        "GPU %d MHz\n", why, scePowerGetBatteryLifePercent(), scePowerGetBatteryRemainCapacity(),
        scePowerGetBatteryFullCapacity(), scePowerIsPowerOnline() ? "on AC" : "on battery", scePowerIsBatteryCharging(),
        scePowerGetBatteryVolt(), scePowerGetBatteryTemp(), scePowerGetArmClockFrequency(), scePowerGetGpuClockFrequency());
    hle_heap_acct_report(why);                                /* --heapacct: the callers holding it */
    stacks_log(why);
    hle_vita_memmap(why);                                     /* --memmap: the whole block map */
}
void hle_vita_mem_fatal(const char *what, size_t bytes, int err)
{
    static char line[160];                                    /* (no heap: it may be what ran out) */
    unsigned m, c, p;
    free_kb(&m, &c, &p);
    snprintf(line, sizeof line, "OUT OF MEMORY: %s, %u KB (error %08x); free KB main %u, CDRAM %u, phycont %u",
             what ? what : "?", (unsigned)(bytes >> 10), (unsigned)err, m, c, p);
    LOG("VITA mem: FATAL %s\n", line);
    hle_plat_log_flush();
    if (hle_vita_netlog_on) hle_vita_netlog_finish(NULL, 3000);
    hle_vita_overlay_on = 1;
    fb_text(6, RED, "OUT OF MEMORY (SEE RUN.LOG):");
    fb_text(7, RED, what ? what : "?");
    fb_textf(8, RED, "%u KB ASKED, MAIN %u KB FREE", (unsigned)(bytes >> 10), m);
    fb_text(9, WHITE, "PRESS START TO QUIT");
    gpu_init();
    for (;;) {
        SceCtrlData d;
        present(0);
        if (sceCtrlPeekBufferPositive(0, &d, 1) > 0 && (d.buttons & SCE_CTRL_START)) break;
        sceKernelDelayThread(50000);
    }
    sceKernelExitProcess(0);
    for (;;) sceKernelDelayThread(1000000);
}

void hle_plat_milestone(const char *line)
{
    (void)line;                                            /* the milestones are in run.log; not on the screen (the user's choice) */
}
void hle_plat_result_line(const char *line)
{
    FILE *f = fopen(VITA_DATA_DIR "/results.txt", "a");
    if (f) { fprintf(f, "%s\n", line); fclose(f); }
}
int hle_plat_shot(const char *tag, char *why, unsigned why_n)
{
    (void)tag;
    if (why && why_n) snprintf(why, why_n, "vita: no screenshots yet");
    return -1;
}
int hle_plat_hw_totals(uint64_t tot[20], uint64_t *us) { (void)tot; (void)us; return 0; }
int hle_plat_hw_door(uint32_t raw[20]) { (void)raw; return 0; }
void *hle_plat_prof_alloc(size_t n) { return malloc(n); }
int hle_plat_write_file(const char *name, const void *data, size_t n)
{
    char path[400];
    snprintf(path, sizeof path, "%s/%s", VITA_DATA_DIR, name);
    FILE *f = fopen(path, "wb");
    if (!f) return -1;
    size_t w = fwrite(data, 1, n, f);
    int ok = fclose(f) == 0 && w == n;
    if (ok && hle_vita_netlog_on) hle_vita_netlog_file(name);   /* --netlog: sent to the PC as well */
    return ok ? 0 : -1;
}

/* ------------------------------------------------------------------ input: hle_vita_pad.c (hle_plat_pad_read) */

/* ------------------------------------------------------------------ stacks / coroutines */
/* The kernel kills a thread whose sp is outside its own stack when it makes a system call (sceIoWrite from a
   heap-allocated coroutine stack crashed in the svc), so every coroutine stack is carved from the bottom of one
   big thread stack: the emulator runs in that thread (main) and keeps its own frames at the top. */
#define APP_STACK_BYTES   (8u << 20)    /* (lane MEM 2026-11-28: was 24; 45-52 KB of the app stack is ever touched, coroutine stacks carve ~7.9 MB) */
#define APP_STACK_RESERVE (2u << 20)                          /* the app thread's own frames, at the top */
/* --appstack MB (lane MEM, default 24): the app thread's stack, read from args.txt before the thread is made. The
   kernel takes the whole stack from main memory at once: the carve region beyond what the coroutine stacks use
   (EE 1 MB + 256 KB a thread, IOP 256 KB a thread: ~7 MB in FF12) is main memory nobody uses */
static unsigned app_stack_mb = APP_STACK_BYTES >> 20;
static uint8_t *carve_lo, *carve_hi, *carve_base;
#define STK_N 128
static struct { uint8_t *p; uint32_t n; } stk[STK_N];        /* (the carved stacks: --memmap's high-water marks) */
static unsigned nstk, stk_out;                                /* (stk_out: stacks outside the carve region) */
static void stacks_log(const char *why)
{
    unsigned used = 0, worst = 0, worst_n = 0;
    if (hle_vita_memmap_on)                                   /* (a scan of every painted stack: ~10 ms a MB) */
        for (unsigned i = 0; i < nstk && i < STK_N; i++) {
            size_t u = hle_plat_stack_used(stk[i].p, stk[i].n);
            used += (unsigned)u;
            if (u * 100 / stk[i].n > worst) worst = (unsigned)(u * 100 / stk[i].n), worst_n = stk[i].n;
        }
    LOG("VITA stacks: %s: app thread %u KB (--appstack %u), coroutine stacks %u (%u outside), carved %u KB of %u KB%s",
        why, app_stack_mb << 10, app_stack_mb, nstk, stk_out,
        carve_base ? (unsigned)((carve_lo - carve_base) >> 10) : 0u,
        carve_base ? (unsigned)((carve_hi - carve_base) >> 10) : 0u, hle_vita_memmap_on ? "" : "\n");
    if (hle_vita_memmap_on) LOG("; touched %u KB in all, the fullest %u %% of its %u KB\n", used >> 10, worst, worst_n >> 10);
}
void *hle_plat_stack_alloc(size_t size)
{
    size = (size + 15) & ~(size_t)15;
    void *p;
    if (worker_th >= 0 && sceKernelGetThreadId() == worker_th) {   /* (the worker's coroutines: its own stack) */
        if (wcarve_lo && wcarve_lo + size <= wcarve_hi) { p = wcarve_lo; wcarve_lo += size; }
        else { LOG("VITA: worker coroutine stack of %u bytes: the worker's stack is full\n", (unsigned)size); p = NULL; }
        if (p) memset(p, 0x5A, size);
        return p;
    }
    if (carve_lo && carve_lo + size <= carve_hi) {
        p = carve_lo; carve_lo += size;
        if (nstk < STK_N) stk[nstk].p = p, stk[nstk].n = (uint32_t)size;
        nstk++;
    }
    else {
        LOG("VITA: coroutine stack of %u bytes outside the thread stack (carve region full); system calls from it "
            "will crash\n", (unsigned)size);
        p = memalign(16, size);
        stk_out++;
    }
    if (p) memset(p, 0x5A, size);                             /* painted: hle_plat_stack_used */
    return p;
}
size_t hle_plat_stack_used(void *stack, size_t size)
{
    const uint8_t *p = stack;
    size_t i = 0;
    while (i < size && p[i] == 0x5A) i++;
    return size - i;
}
void hle_plat_ctx_make(hle_hostctx *ctx, void *stack, size_t size, void (*fn)(void))
{
    memset(ctx, 0, sizeof *ctx);
    ctx->r[8] = (uint32_t)(((uintptr_t)stack + size) & ~(uintptr_t)15);   /* sp */
    ctx->r[9] = (uint32_t)(uintptr_t)fn;                                    /* lr: the first swap "returns" into fn */
}
void *hle_plat_big_alloc(size_t size)
{
    void *p = calloc(1, size);
    if (!p) { LOG("FATAL: out of memory (%u bytes)\n", (unsigned)size); hle_exit(4); }
    return p;
}

/* ------------------------------------------------------------------ files: sceIo, positioned reads */
#define MAX_FILES 256
static SceUID fds[MAX_FILES];
static char *fd_path[MAX_FILES];                              /* (a read that fails is tried once more on a new handle) */
static int nfds;
int hle_plat_open(const char *path)
{
    SceUID fd = sceIoOpen(path, SCE_O_RDONLY, 0);
    if (fd < 0 || nfds >= MAX_FILES) return -1;
    fds[nfds] = fd;
    fd_path[nfds] = strdup(path);
    return nfds++;
}
int64_t hle_plat_pread(int h, uint64_t off, void *dst, uint32_t n)
{
    if (h < 0 || h >= nfds) return -1;
    HACT_ENTER(HA_DISC);
    int64_t r = sceIoPread(fds[h], dst, n, (SceOff)off);
    if (__builtin_expect(r < 0, 0) && fd_path[h]) {         /* (e.g. a handle the system dropped over a sleep) */
        static unsigned said;
        SceUID fd = sceIoOpen(fd_path[h], SCE_O_RDONLY, 0);
        int64_t r2 = fd >= 0 ? sceIoPread(fd, dst, n, (SceOff)off) : -1;
        if (said++ < 20)
            LOG("VITA: disc read of %s failed (%08x): reopened (%08x), read again: %lld\n", fd_path[h], (unsigned)r,
                (unsigned)fd, (long long)r2);
        if (fd >= 0) {
            if (r2 >= 0) { sceIoClose(fds[h]); fds[h] = fd; r = r2; }
            else sceIoClose(fd);
        }
    }
    HACT_LEAVE(HA_DISC);
    return r;
}
int64_t hle_plat_size(int h)
{
    if (h < 0 || h >= nfds) return -1;
    SceOff cur = sceIoLseek(fds[h], 0, SCE_SEEK_CUR), end = sceIoLseek(fds[h], 0, SCE_SEEK_END);
    sceIoLseek(fds[h], cur, SCE_SEEK_SET);
    return end;
}
const char *hle_plat_disc_root(void) { return ""; }

/* ------------------------------------------------------------------ diagnostics, end of run */
const char *hle_plat_fn_name(void *pc) { (void)pc; return NULL; }
void hle_plat_backtrace(void) { LOG("vita: no host backtrace\n"); }
void hle_plat_note_mmio(void *ra, uint32_t a) { (void)ra; (void)a; }
/* a pack that draws on a thread of its own queues the present there (1) and calls present_game from that thread */
extern int hle_pack_present_async(void (*fn)(void)) __attribute__((weak));
extern void hle_pack_gfx_quiesce(void) __attribute__((weak));
static void present_game(void) { present(1); }
static void guard_check(const char *when);
void hle_plat_frame(void)
{
    static unsigned n;
    static uint64_t tp[4], tmax[4];                           /* (the parts' us: overlay, status, heap guard, present) */
    uint64_t t0 = sceKernelGetProcessTimeWide(), t1, t2, t3, t4;
    static uint64_t g_last, g_max;                            /* the emulator thread's vblank to vblank time: hitches */
    static unsigned g_50, g_100;
    if (g_last) {
        uint64_t g = t0 - g_last;
        if (g > g_max) g_max = g;
        g_50 += g > 50000, g_100 += g > 100000;
    }
    g_last = t0;
    extern void hle_vita_overlay_poll(void);
    static int hitch_up;
    if (__builtin_expect(!hitch_up, 0)) hitch_up = 1, hle_vita_hitch_start();   /* the freeze detector (hle_vita_hitch.c) */
    hle_vita_hitch_frame();
    hle_vita_life_frame();                                    /* the PS button's pause, a system resume (hle_vita_life.c) */
    hle_vita_overlay_poll();
    t1 = sceKernelGetProcessTimeWide();
    if (!st_thread()) status_update(0);
    t2 = sceKernelGetProcessTimeWide();
    hle_heap_check();                                         /* the low-heap guard (the pack's droppers) */
    t3 = sceKernelGetProcessTimeWide();
    if (n % 3000 == 2999) guard_check("periodic");
    if (++n & 1) {                                            /* the game picture every second vblank */
        if (!(hle_pack_present_async && hle_pack_present_async(present_game))) present(1);
    }
    t4 = sceKernelGetProcessTimeWide();
    uint64_t d[4] = {t1 - t0, t2 - t1, t3 - t2, t4 - t3};
    for (int k = 0; k < 4; k++) { tp[k] += d[k]; if (d[k] > tmax[k]) tmax[k] = d[k]; }
    if (n % 1800 == 0) {
        LOG("VITA plat frame (1800 vblanks): overlay %.1f us, status %.1f us, heap guard %.1f us, present %.1f us a vblank; "
            "max %llu / %llu / %llu / %llu us\n", tp[0] / 1800.0, tp[1] / 1800.0, tp[2] / 1800.0, tp[3] / 1800.0,
            (unsigned long long)tmax[0], (unsigned long long)tmax[1], (unsigned long long)tmax[2], (unsigned long long)tmax[3]);
        memset(tp, 0, sizeof tp); memset(tmax, 0, sizeof tmax);
        LOG("VITA vblank gaps (1800 vblanks): max %llu us, over 50 ms %u, over 100 ms %u\n", (unsigned long long)g_max,
            g_50, g_100);
        g_max = 0, g_50 = g_100 = 0;
    }
}

#ifndef RMB_GUARD
#define RMB_GUARD 0x10000u
#endif
static uint8_t *guard_lo;                                   /* start of the guard below the guest RAM window */
static void guard_check(const char *when)
{
    static uint32_t reported;
    if (!guard_lo) return;
    uint32_t bad = 0;
    const uint8_t *hi = guard_lo + RMB_GUARD + HLE_RAM_SIZE;
    for (uint32_t i = 0; i < RMB_GUARD; i++) bad += (guard_lo[i] != 0xEE) + (hi[i] != 0xEE);
    if (bad != reported || when[0] == 'e')
        LOG("VITA: guest RAM guard check (%s): %u bytes changed\n", when, bad);
    reported = bad;
}

static void hole_check(void)
{
    if (!psp_layout || !hle_ram) return;                      /* (an exit before the guest RAM exists) */
    uint32_t bad = 0;
    for (uint32_t a = HLE_CODE_LO; a < HLE_CODE_HI; a += 4)
        if (gw(a) != 0xA5A5A5A5u) bad++;
    LOG("code-region hole check: %u words changed\n", bad);
}

/* the game's sound (hle_vita_audio.c) */
int hle_vita_snd_arg(int argc, char **argv, int *i);
void hle_vita_audio_init(void);
void hle_vita_audio_stop(void);

void hle_plat_exit(int code)
{
    if (hle_pack_gfx_quiesce) hle_pack_gfx_quiesce();       /* the pack's graphics thread done (the GPU is ours) */
    hle_vita_audio_stop();                                    /* --snd: the mixer / output threads, the port */
    st_stop = 1;
    if (st_th >= 0) st_lock();                                /* (--statthread: its update done) */
    status_update(1);
    hle_heap_acct_final();                                    /* --heapacct: every caller's high-water mark */
    hole_check();
    guard_check("exit");
    if (hle_x_opt("gpuprobe", 1) & 2) { hle_gxm_probe("exit"); hle_gxm_probe_done(); }   /* (lane GPUMODE) */
    { extern int hle_vita_pgo_dump(void); hle_vita_pgo_dump(); }   /* a PGO training build: its counts (pgo.bin) */
    LOG("VITA: exit code %d after %.1f s\n", code, hle_host_seconds());
    hle_plat_log_flush();
    if (logf_) fclose(logf_);
    logf_ = NULL;
    if (hle_vita_netlog_on) {                                 /* --netlog: the rest of the log and the input file */
        extern const char *hle_vita_input_file(void);
        hle_vita_netlog_finish(hle_vita_input_file(), 15000);
    }
    hle_vita_overlay_on = 1;                                  /* the end screen whatever the toggle */
    fb_textf(7, code == 0 ? GREEN : RED, "FINISHED (CODE %d). RESULTS IN UX0:DATA/PS2RC", code);
    fb_text(8, WHITE, "PRESS START TO QUIT");
    gpu_init();
    for (;;) {
        SceCtrlData d;
        text_publish();
        present(0);
        if (sceCtrlPeekBufferPositive(0, &d, 1) > 0 && (d.buttons & SCE_CTRL_START)) break;
        sceKernelDelayThread(50000);
    }
    sceKernelExitProcess(0);
    for (;;) sceKernelDelayThread(1000000);
}

/* ------------------------------------------------------------------ ELF loading (as the host harness) */
static int load_elf(const char *path, uint32_t *entry)
{
    FILE *f = fopen(path, "rb");
    if (!f) return 0;
    uint8_t eh[52];
    if (fread(eh, 1, 52, f) != 52 || memcmp(eh, "\x7f" "ELF", 4) != 0) { fclose(f); return 0; }
    uint32_t phoff, e;
    uint16_t phentsize, phnum;
    memcpy(&e, eh + 24, 4);
    memcpy(&phoff, eh + 28, 4);
    memcpy(&phentsize, eh + 42, 2);
    memcpy(&phnum, eh + 44, 2);
    for (int i = 0; i < phnum; i++) {
        uint32_t ph[8];
        fseek(f, phoff + i * phentsize, SEEK_SET);
        if (fread(ph, 4, 8, f) != 8) { fclose(f); return 0; }
        if (ph[0] != 1 || ph[4] == 0) continue;
        if (ph[2] + ph[5] > hle_ram_end) { fclose(f); return 0; }
        uint32_t skip = 0;
        if (psp_layout && ph[2] <= HLE_CODE_LO && ph[2] + ph[4] > HLE_CODE_HI) skip = HLE_CODE_HI - ph[2];
        fseek(f, ph[1] + skip, SEEK_SET);
        if (fread(hle_ram + ph[2] + skip, 1, ph[4] - skip, f) != ph[4] - skip) { fclose(f); return 0; }
        LOG("loaded segment %08x filesz %x memsz %x%s\n", ph[2], ph[4], ph[5], skip ? " (code region skipped)" : "");
    }
    fclose(f);
    *entry = e;
    return 1;
}

/* args.txt: one line of options, split on blanks; the pack's default options (hle_pack_default_args) before them, so
   args.txt overrides them */
static void read_args(void)
{
    static char buf[16384], dbuf[1024];
    static char *argv[512];
    int argc = 0, dropped = 0;
    if (hle_pack_default_args && hle_pack_default_args()) {
        snprintf(dbuf, sizeof dbuf, "%s", hle_pack_default_args());
        LOG("pack default options: %s\n", dbuf);
        for (char *p = strtok(dbuf, " \t\r\n"); p && argc < 512; p = strtok(NULL, " \t\r\n")) argv[argc++] = p;
    }
    int nd = argc;                                    /* (args.txt's words from here) */
    FILE *f = fopen(VITA_DATA_DIR "/args.txt", "r");
    if (f) {
        size_t n = fread(buf, 1, sizeof buf - 1, f);
        fclose(f);
        buf[n] = 0;
        for (char *p = strtok(buf, " \t\r\n"); p; p = strtok(NULL, " \t\r\n")) {
            if (argc < 512) argv[argc++] = p;
            else dropped++;
        }
    }
    if (dropped) {                                    /* never silently: an option cut off looks like one not given */
        LOG("args.txt: %d words past the first 512 ignored\n", dropped);
        fb_textf(4, RED, "ARGS.TXT: %d WORDS IGNORED (OVER 512)", dropped);
    }
    {   /* the options in the log (a --pad script by its length) */
        static char line[8192];
        int o = snprintf(line, sizeof line, "args.txt:");
        for (int i = nd; i < argc && o < (int)sizeof line - 40; i++) {
            if (i > 0 && !strcmp(argv[i - 1], "--pad")) o += snprintf(line + o, sizeof line - o, " (%u chars)", (unsigned)strlen(argv[i]));
            else o += snprintf(line + o, sizeof line - o, " %s", argv[i]);
        }
        LOG("%s\n", line);
        hle_vita_pad_set_args(line + 9);
    }
    for (int i = 0; i < argc; i++) {
        const char *a = argv[i], *v = i + 1 < argc ? argv[i + 1] : NULL;
        if (!strcmp(a, "--max-seconds") && v) { hle_max_seconds = atoi(argv[++i]); max_seconds_set = 1; }
        else if (!strcmp(a, "--max-frames") && v) hle_max_frames = strtoull(argv[++i], 0, 10);
        else if (!strcmp(a, "--mainloop-limit") && v) hle_opt_mainloop_limit = strtoull(argv[++i], 0, 10);
        else if (!strcmp(a, "--verbose") && v) hle_verbose = atoi(argv[++i]);
        else if (hle_vita_pad_arg(argc, argv, &i)) ;              /* --pad, --input, --pad-map, ... */
        else if (hle_vita_netlog_arg(argc, argv, &i)) ;           /* --netlog IP:PORT */
        else if (hle_vita_hitch_arg(argc, argv, &i)) ;            /* --hitch MS, --hitchtest N (hle_vita_hitch.c) */
        else if (hle_vita_snd_arg(argc, argv, &i)) ;              /* --snd, --sndcore, --sndlat, --sndvol */
        else if (!strcmp(a, "--statlite") && v) hle_x_set("statlite", atoi(argv[++i]));   /* x_statlite: see statlite() */
        else if (!strcmp(a, "--paced"))                   /* --paced, --paced 1: on; --paced 0: off */
            paced = v && (!strcmp(v, "0") || !strcmp(v, "1")) ? atoi(argv[++i]) : 1;
        else if (!strcmp(a, "--pacelag") && v) pace_lag_ms = atoi(argv[++i]), pacelag_set = 1;
        else if (!strcmp(a, "--pacelead") && v) pace_lead_ms = atoi(argv[++i]);
        else if (!strcmp(a, "--rtclock") && v) hle_rtclock_on = atoi(argv[++i]);          /* hle_bootpace.h */
        else if (!strcmp(a, "--discslim") && v) hle_x_set("discslim", atoi(argv[++i]));   /* hle_disc.c: disc/DISC.SLIM */
        else if (!strcmp(a, "--fz255test") && v) hle_x_set("fz255test", atoi(argv[++i]));   /* hle_fz255.c self-test */
        else if (!strcmp(a, "--rtclockmax") && v) hle_rtclock_max_ms = atoi(argv[++i]);
        else if (hle_ffwd_arg(argc, argv, &i)) ;                   /* --ffwd N, --ffwd-at (hle_bootpace.h) */
        else if (hle_cheats_arg(argc, argv, &i)) ;                 /* --cheats 0, --pnach NAME (hle_cheats.h) */
        else if (hle_rtlog_arg(argc, argv, &i)) ;                  /* --rtrec FILE, --rtplay FILE (hle_bootpace.h) */
        else if (!strcmp(a, "--gpuprobe") && v) hle_x_set("gpuprobe", atoi(argv[++i]));   /* hle_vita_gxm.c: GPUPROBE lines */
        else if (!strcmp(a, "--presentstate") && v) hle_x_set("presentstate", atoi(argv[++i]));   /* x_presentstate: hle_vita_gxm.c */
        else if (!strcmp(a, "--iopc1") && v) hle_x_set("iopcore1", atoi(argv[++i]));   /* x_iopcore1: core hle_iop_rt.c */
        else if ((!strcmp(a, "--iopc1delay") || !strcmp(a, "--iopc1spin") || !strcmp(a, "--iopc1wspin") || !strcmp(a, "--iopc1stack")) && v) hle_x_set(a + 2, atoi(argv[++i]));   /* x_iopc1delay / x_iopc1spin */
        else if (!strcmp(a, "--iopc1prio") && v) iopc1_prio = (int)strtol(argv[++i], NULL, 0);   /* its thread's priority */
        else if (!strcmp(a, "--iopc1mask") && v) iopc1_mask = (int)strtol(argv[++i], NULL, 0);   /* its CPU affinity */
        else if (!strcmp(a, "--aspect") && v) aspect_wide = !strcmp(argv[++i], "16:9");   /* a game's widescreen mode */
        else if (!strcmp(a, "--osdshift") && v) osd_shift = atoi(argv[++i]);              /* OLED: text moved, dimmed */
        else if (!strcmp(a, "--memcard") && v) card_name = argv[++i];   /* another card folder (benchmark runs on an
                                                                 empty card, the player's saves untouched): in the data
                                                                 folder, or with --cards saves in the saves folder */
        else if (hle_vita_life_arg(argc, argv, &i)) ;             /* --life, --powertick, --powergrace, --cards */
        else if (!strcmp(a, "--no-idle-skip")) hle_opt_idle_skip = 0;
        else if (!strcmp(a, "--full-layout")) psp_layout = 0;
        else if (!strcmp(a, "--clock") && v) clock_mhz = atoi(argv[++i]);
        else if (!strcmp(a, "--gpuclock") && v) gpu_mhz = atoi(argv[++i]);    /* 0: leave the GPU clocks as they are */
        else if (!strcmp(a, "--xbarclock") && v) xbar_mhz = atoi(argv[++i]);
        else if (!strcmp(a, "--prof")) hle_pz_opt_on = 1;
        else if (!strcmp(a, "--memmap") && v) hle_vita_memmap_on = atoi(argv[++i]);
        else if (!strcmp(a, "--appstack") && v) ++i;           /* (read in main, before the app thread) */
        else if (!strcmp(a, "--iopstack") && v) {              /* KB per IOP thread's host stack (16-256; default 256) */
            extern unsigned hle_iop_stack_kb __attribute__((weak));   /* (builds without the IOP runtime: none) */
            int k = atoi(argv[++i]);
            if (&hle_iop_stack_kb && k >= 16 && k <= 256) hle_iop_stack_kb = (unsigned)k;
        }
        else if (!strcmp(a, "--heapacct")) { extern void hle_heap_acct_begin(void); hle_heap_acct_begin(); }
        else if (!strcmp(a, "--heaplow") && v) hle_heap_low_kb = (unsigned)atoi(argv[++i]);
        else if (!strcmp(a, "--heaphigh") && v) hle_heap_high_kb = (unsigned)atoi(argv[++i]);
        else if (!strcmp(a, "--prof-summary") && v) hle_pz_opt_summary_s = atoi(argv[++i]);
        else if (hle_pack_host_arg && hle_pack_host_arg(argc, argv, &i)) ;
        else LOG("args.txt: unknown option %s\n", a);
    }
    args_done = 1;
    hle_cheats_init(VITA_DATA_DIR);                           /* the data folder's cheats.pnach, if any */
    memset(fbl_ok, 0, sizeof fbl_ok);                         /* (x_statlite: every line drawn again once) */
    /* --rtclock: the idle points forgive no lag the catch-up still takes (--pacelag at least --rtclockmax) */
    if (hle_rtclock_on && !pacelag_set && pace_lag_ms < hle_rtclock_max_ms) pace_lag_ms = hle_rtclock_max_ms;
    if (pace_lead_ms < 0) pace_lead_ms = hle_rtclock_on ? 33 : 0;
    LOG("CONFIG core: verbose=%d paced=%d aspect=%s rtclock=%d rtclockmax=%d pacelag=%d pacelead=%d\n", hle_verbose, paced,
        aspect_wide ? "16:9" : "4:3", hle_rtclock_on, hle_rtclock_max_ms, pace_lag_ms, pace_lead_ms);
    hle_rtlog_dir = VITA_DATA_DIR "/";                       /* (--rtrec / --rtplay names: the data folder) */
    hle_rtclock_start();
}

static int app_main(void);
static int app_thread(SceSize args, void *argp)
{
    (void)args; (void)argp;
    SceKernelThreadInfo ti;
    memset(&ti, 0, sizeof ti);
    ti.size = sizeof ti;
    if (sceKernelGetThreadInfo(sceKernelGetThreadId(), &ti) >= 0 && ti.stackSize > (int)APP_STACK_RESERVE) {
        carve_lo = carve_base = (uint8_t *)ti.stack;
        carve_hi = carve_lo + ti.stackSize - APP_STACK_RESERVE;
    }
    sceKernelExitThread(app_main());
    return 0;
}

int main(void)
{
    /* the emulator runs in its own thread, with the coroutine stacks inside that thread's stack (see above) */
    SceUID th = -1;
    {   /* --appstack MB: args.txt before the thread exists (read_args comes later, inside it) */
        static char ab[16384];
        SceUID fd = sceIoOpen(VITA_DATA_DIR "/args.txt", SCE_O_RDONLY, 0);
        if (fd >= 0) {
            int n = sceIoRead(fd, ab, sizeof ab - 1);
            sceIoClose(fd);
            ab[n > 0 ? n : 0] = 0;
            const char *q = strstr(ab, "--appstack ");
            if (q) { int v = atoi(q + 11); if (v >= 8 && v <= 64) app_stack_mb = (unsigned)v; }
        }
    }
    for (unsigned mb = app_stack_mb; th < 0 && mb >= 8; mb -= 4) {
        th = sceKernelCreateThread("ps2rc", app_thread, 0x10000100, mb << 20, 0, SCE_KERNEL_CPU_MASK_USER_0, NULL);
        if (th >= 0) app_stack_mb = mb;
    }
        { void hle_vita_thr_note(const char *, SceUID); hle_vita_thr_note("emu", th); }
    if (th < 0) return app_main();                            /* no big stack: the old way (crashes on syscalls) */
    sceKernelStartThread(th, 0, NULL);
    sceKernelWaitThreadEnd(th, NULL, NULL);
    sceKernelExitProcess(0);
    return 0;
}

/* the build id (line 0) and job.txt (line 6: what a test run is for, devq) */
static char job[96];
static void osd_static(void)
{
    fb_text(0, WHITE, "PS2RC " HLE_BUILD_ID);                /* the build id: time, core and pack commits */
    if (job[0]) fb_text(6, YELLOW, job);
}
/* --osdshift (default -1: on for a model known to have an OLED screen; sceKernelGetModel tells a Vita from a PS TV only,
   so off unless asked): a per-run offset of the whole text block, its steady lines dimmed */
static void osd_setup(void)
{
    int model = sceKernelGetModel();
    if (osd_shift < 0) osd_shift = 0;                         /* (no OLED / LCD test without kernel help) */
    if (osd_shift) {
        SceRtcTick tk;
        uint32_t s = sceRtcGetCurrentTick(&tk) >= 0 ? (uint32_t)(tk.tick / 1000000u) : (uint32_t)t0_us;
        s *= 2654435761u;                                     /* (a new offset each run: from the clock's seconds) */
        osd_dx = (int)(s >> 24) % 13, osd_dy = (int)(s >> 16 & 0xFF) % 8;
        memset(fb, 0, FB_W * FB_H * 4);                       /* (the boot lines again, moved) */
        memset(fbl_ok, 0, sizeof fbl_ok);
        hle_vita_overlay_h = 0;
        osd_static();
    }
    LOG("VITA: model %08x; --osdshift %d (text block at +%d,+%d, steady lines dimmed)\n", (unsigned)model, osd_shift,
        osd_dx, osd_dy);
}
static int app_main(void)
{
    t0_us = sceKernelGetProcessTimeWide();
    fb_init();
    {                                                         /* job.txt: what a test run is for (devq), shown */
        FILE *jf = fopen(VITA_DATA_DIR "/job.txt", "r");
        if (jf) {
            if (!fgets(job, sizeof job, jf)) job[0] = 0;
            fclose(jf);
        }
        job[strcspn(job, "\r\n")] = 0;
    }
    osd_static();
    sceCtrlSetSamplingMode(SCE_CTRL_MODE_ANALOG);
    sceIoMkdir("ux0:data/ps2rc", 0777);                       /* the data folder and its card, if missing */
    sceIoMkdir(VITA_DATA_DIR, 0777);
    {   /* the log: first a plain sceIo write (its error code on screen), then the newlib stream. The last run's log is
           kept as run_prev.log (a tester who restarts after a problem has not lost its log yet) */
        sceIoRemove(VITA_DATA_DIR "/run_prev.log");
        sceIoRename(VITA_DATA_DIR "/run.log", VITA_DATA_DIR "/run_prev.log");
        SceUID t = sceIoOpen(VITA_DATA_DIR "/run.log", SCE_O_WRONLY | SCE_O_CREAT | SCE_O_TRUNC, 0777);
        if (t < 0) {
            fb_textf(2, RED, "CANNOT CREATE %s/RUN.LOG", VITA_DATA_DIR);
            fb_textf(3, RED, "SCEIO ERROR %08X", (unsigned)t);
            hle_plat_exit(4);
        }
        sceIoClose(t);
    }
    logf_ = fopen(VITA_DATA_DIR "/run.log", "w");
    if (!logf_) {
        void *probe = malloc(1 << 20);
        fb_textf(2, RED, "RUN.LOG: FOPEN FAILED, HEAP %s", probe ? "OK" : "NOT AVAILABLE");
        free(probe);
        hle_plat_exit(4);
    }
    setvbuf(logf_, NULL, _IOFBF, 1 << 20);
    remove(VITA_DATA_DIR "/results.txt");
    hle_max_seconds = 600;
    read_args();
    if (fb) osd_setup();
    /* live input (the default without --pad): a game to play, so no run time limit unless --max-seconds asks one */
    {
        int live = hle_vita_pad_setup();
        hle_vita_cards_setup(card_name, live);                /* slot 1's folder: hle_mc_host_dir (--cards; default by the input) */
        if (live && !max_seconds_set) hle_max_seconds = 1 << 30;
        hle_vita_life_start(live);                            /* --life, --powertick (defaults by the input) */
    }
    scePowerSetArmClockFrequency(clock_mhz);
    scePowerSetBusClockFrequency(222);
    if (gpu_mhz > 0) scePowerSetGpuClockFrequency(gpu_mhz);          /* the GPU and its crossbar (as the system left */
    if (xbar_mhz > 0) scePowerSetGpuXbarClockFrequency(xbar_mhz);    /* them with --gpuclock 0 / --xbarclock 0) */
    LOG("PS2RC Vita build %d (%s), pack %s, data %s, ARM clock %d MHz (asked %d)\n", HLE_BUILD_NUM, HLE_BUILD_ID, HLE_PACK_NAME,
        VITA_DATA_DIR, scePowerGetArmClockFrequency(), clock_mhz);
    hle_vita_netlog_start(HLE_BUILD_ID);                      /* --netlog only */
    LOG("VITA: bus %d MHz, GPU %d MHz (asked %d), GPU crossbar %d MHz (asked %d)\n", scePowerGetBusClockFrequency(),
        scePowerGetGpuClockFrequency(), gpu_mhz, scePowerGetGpuXbarClockFrequency(), xbar_mhz);
    LOG("VITA: coroutine stacks carved from the thread stack: %u KB%s\n",
        carve_lo ? (unsigned)((carve_hi - carve_lo) >> 10) : 0u, carve_lo ? "" : " (NONE: system calls will crash)");
    gpu_init();
    {
        SceKernelFreeMemorySizeInfo fm;
        memset(&fm, 0, sizeof fm);
        fm.size = sizeof fm;
        sceKernelGetFreeMemorySize(&fm);
        LOG("VITA: GPU %s; free KB: main %u, CDRAM %u, phycont %u\n", gpu_ok ? "ready" : "NOT STARTED (see above)",
            (unsigned)(fm.size_user >> 10), (unsigned)(fm.size_cdram >> 10), (unsigned)(fm.size_phycont >> 10));
        hle_vita_mem_log("boot (GPU ready)");
    }
    hle_vita_audio_init();                                    /* --snd (before the IOP: the mixer's platform) */
    /* R5900 FPU model: VFP round toward zero (FPSCR.RMode = 3) + flush-to-zero (FZ); NEON always flushes */
    uint32_t fpscr;
    __asm__ volatile("vmrs %0, fpscr" : "=r"(fpscr));
    fpscr |= (3u << 22) | (1u << 24);
    __asm__ volatile("vmsr fpscr, %0" : : "r"(fpscr));
    if (hle_x_opt("fz255test", 0) > 0) {           /* --fz255test N: the RT_FZ255 clamps checked in this FPU mode, N x 100000
                                                       random operand sets on top of the edge grid (one log line) */
        extern uint64_t hle_fz255_selftest(void (*)(const char *, ...), uint32_t, int);
        uint64_t t0 = sceKernelGetProcessTimeWide();
        hle_fz255_selftest(hle_logf, (uint32_t)hle_x_opt("fz255test", 0) * 100000u, 0);
        LOG("FZ255TEST: fpscr %08x, %llu ms\n", (unsigned)fpscr, (unsigned long long)((sceKernelGetProcessTimeWide() - t0) / 1000));
    }
    /* the guest RAM window with RMB_GUARD (64 KB) of host memory on both sides, filled with 0xEE (as the PSP harness):
       back-end v5s4 (lever maskbase) addresses ram + (base & mask) + offset, which lies up to 32 KB outside the window
       when (base & mask) + offset crosses 0 or the end (runtime/r5900_rt.h; the host check build counts such accesses,
       0 expected). Without the guard such an access would hit the neighbouring heap block; with it a store lands in
       the guard and guard_check() reports it (every 3000 vblanks and at exit). */
    uint8_t *ram_blk = memalign(4096, HLE_RAM_SIZE + 2 * RMB_GUARD);
    if (!ram_blk) { LOG("cannot allocate guest RAM\n"); hle_plat_exit(4); }
    memset(ram_blk, 0xEE, RMB_GUARD);
    memset(ram_blk + RMB_GUARD + HLE_RAM_SIZE, 0xEE, RMB_GUARD);
    void *ram = ram_blk + RMB_GUARD;
    guard_lo = ram_blk;
    hle_ram = ram;
    LOG("VITA: guest RAM %p + 2 x %u KB guard\n", ram, (unsigned)(RMB_GUARD >> 10));
    memset(hle_ram, 0, HLE_RAM_SIZE);
    if (psp_layout) { hle_ram_end = HLE_PACK_RAM_END_PSP; memset(hle_ram + HLE_CODE_LO, 0xA5, HLE_CODE_HI - HLE_CODE_LO); }
#ifdef RT_Y_RAM_END                                          /* runtime-header lever "rend": constant end of RAM */
    if (hle_ram_end != RT_Y_RAM_END) {
        LOG("VITA: lever rend needs hle_ram_end 0x%08x, the run has 0x%08x\n", (unsigned)RT_Y_RAM_END, (unsigned)hle_ram_end);
        hle_plat_exit(4);
    }
#endif
    hle_elf_path = VITA_DATA_DIR "/disc/" HLE_PACK_BOOT_ELF;
    uint32_t entry = 0;
    if (!load_elf(hle_elf_path, &entry)) {
        LOG("cannot load ELF %s\n", hle_elf_path);
        fb_textf(2, RED, "MISSING %s", hle_elf_path);
        hle_plat_exit(4);
    }
    if (!hle_disc_init(VITA_DATA_DIR "/disc", VITA_DATA_DIR "/discmap.txt", VITA_DATA_DIR "/iso_meta.bin")) {
        LOG("cannot initialise the disc map\n");
        fb_textf(2, RED, "MISSING %s/DISCMAP.TXT", VITA_DATA_DIR);
        fb_textf(3, RED, "OR %s/DISC/DISC.ISO", VITA_DATA_DIR);
        hle_plat_exit(4);
    }
    LOG("disc map ready (%.1f s)\n", hle_host_seconds());
    hle_set_vcallms_mode(hle_opt_vcallms);
    hle_pz_init();
    hle_boot_init(entry);
    hle_plat_log_flush();
    hle_sched_run();
    LOG("scheduler returned\n");
    hle_exit(0);
    return 0;
}
