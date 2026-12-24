/* hle_vita_gxm.c - the Vita's GPU (sceGxm) for the platform layer and a pack's GPU back-end: see hle_vita_gxm.h.
 *
 * The screen: three 960x544 display buffers in CDRAM, flipped through the display queue; each present is one scene
 * (black, the game picture, the status overlay) drawn with a textured-quad shader. Shaders are Cg compiled at start-up
 * by vitaShaRK, which loads the system's shader compiler (ur0:data/libshacccg.suprx). */
#include <psp2/display.h>
#include <psp2/gxm.h>
#include <psp2/kernel/sysmem.h>
#include <psp2/kernel/processmgr.h>
#include <psp2/kernel/threadmgr.h>
#include <psp2/io/fcntl.h>
#include <psp2/io/stat.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <vitashark.h>
#include "hle.h"
#include "hle_vita_gxm.h"
#include "hle_prof.h"
#include "hle_hact.h"
#include "hle_fast.h"                      /* hle_x_opt (x_presentstate) */

#define DISP_W 960
#define DISP_H 544
#define DISP_N 3
#define ALIGN(x, a) (((x) + ((a) - 1)) & ~((a) - 1))

SceGxmContext *hle_gxm_ctx;
SceGxmShaderPatcher *hle_gxm_patcher;
uint32_t hle_gxm_epoch = 1;
static void (*scene_closer)(void);

/* ------------------------------------------------------------------ memory */
static const char *type_name(unsigned type)
{
    return type == SCE_KERNEL_MEMBLOCK_TYPE_USER_CDRAM_RW ? "CDRAM" : type == SCE_KERNEL_MEMBLOCK_TYPE_USER_MAIN_NC_RW
           ? "main (uncached)" : type == SCE_KERNEL_MEMBLOCK_TYPE_USER_RW ? "main" : "other";
}
void *hle_gxm_mem_alloc_named(unsigned type, size_t size, SceUID *uid, const char *name)
{
    size = type == SCE_KERNEL_MEMBLOCK_TYPE_USER_CDRAM_RW ? ALIGN(size, 256 * 1024) : ALIGN(size, 4096);
    *uid = sceKernelAllocMemBlock(name, type, size, NULL);
    int e = *uid;
    const char *step = "sceKernelAllocMemBlock";
    void *mem = NULL;
    if (e >= 0) {
        if ((e = sceKernelGetMemBlockBase(*uid, &mem)) < 0 || !mem) step = "sceKernelGetMemBlockBase";
        else if ((e = sceGxmMapMemory(mem, size, SCE_GXM_MEMORY_ATTRIB_RW)) < 0) step = "sceGxmMapMemory";
        else return mem;
        sceKernelFreeMemBlock(*uid);
        *uid = -1;
    }
    LOG("VITA mem: ALLOCATION FAILED: %s, %u KB of %s (%s %08x)\n", name, (unsigned)(size >> 10), type_name(type),
        step, (unsigned)e);
    hle_vita_mem_log("after the failure");
    return NULL;
}
void *hle_gxm_mem_alloc(unsigned type, size_t size, SceUID *uid)
{
    return hle_gxm_mem_alloc_named(type, size, uid, "ps2rc_gpu");
}

void hle_gxm_mem_free(SceUID uid)
{
    void *mem = NULL;
    if (uid < 0) return;
    if (sceKernelGetMemBlockBase(uid, &mem) >= 0) sceGxmUnmapMemory(mem);
    sceKernelFreeMemBlock(uid);
}

static void *usse_alloc(size_t size, int fragment, unsigned *offset)
{
    SceUID uid;
    size = ALIGN(size, 4096);
    uid = sceKernelAllocMemBlock("ps2rc_usse", SCE_KERNEL_MEMBLOCK_TYPE_USER_MAIN_NC_RW, size, NULL);
    void *mem = NULL;
    int e = uid;
    if (e >= 0 && (e = sceKernelGetMemBlockBase(uid, &mem)) >= 0 && mem &&
        (e = fragment ? sceGxmMapFragmentUsseMemory(mem, size, offset) : sceGxmMapVertexUsseMemory(mem, size, offset)) >= 0)
        return mem;
    if (uid >= 0) sceKernelFreeMemBlock(uid);
    LOG("VITA mem: ALLOCATION FAILED: ps2rc_usse (%s), %u KB of main (uncached) (%08x)\n", fragment ? "fragment" : "vertex",
        (unsigned)(size >> 10), (unsigned)e);
    return NULL;
}

/* ------------------------------------------------------------------ scenes, sync */
void hle_gxm_scene_owner(void (*close)(void)) { scene_closer = close; }

void hle_gxm_close_scene(void)
{
    void (*c)(void) = scene_closer;
    scene_closer = NULL;
    if (c) c();
}

void hle_gxm_finish(void)
{
    hle_gxm_close_scene();
    HACT_ENTER(HA_GXMFIN);
    sceGxmFinish(hle_gxm_ctx);
    HACT_LEAVE(HA_GXMFIN);
    hle_gxm_epoch++;
}

/* ------------------------------------------------------------------ shaders */
static void shark_log(const char *msg, shark_log_level level, int line)
{
    LOG("GXM: shader compiler %s, line %d: %s\n", level == SHARK_LOG_ERROR ? "error" : level == SHARK_LOG_WARNING ?
        "warning" : "info", line, msg);
}

/* The compiled programs are kept on the memory card (VITA_DATA_DIR/shaders/<hash of the source>.gxp): a shader
   compiled once, in any session, loads from there afterwards (no compile pause, and the compiler is not needed for
   it). A file that is not a whole program (its own size field, sceGxmProgramCheck) is compiled again.
   Shipped cache (fix1118b, 2026-11-18): the app's own folder is looked in first (app0:shaders/<hash>.gxp: programs
   compiled by the Vita's compiler on a test device, packed into the VPK by the build scripts), so a fresh install
   compiles nothing it ships. The name is the hash of the whole source as compiled (and SHC_TAG, vertex / fragment),
   so a changed source (a switch that edits it, e.g. --seamcen) has another name and a stale file can never load.
   Every program NOT found in app0: is logged once ("GXM shc <hash> ux0|compiled"): the list to harvest.
   Shipped pack (lane SHADERS 2026-12-11): app0:shaders.pak, when present, is looked in before app0:shaders/ - one file,
   opened once, its index (sorted hashes) read at the first lookup, each program one read at its offset: no file open
   per program (in-game opens of app0: files measured 114-229 ms each, against 4 ms at boot). Format (little-endian):
   "SHCP", version 1, count, then count x {hash u64, offset u32, size u32} sorted by hash, then the programs.
   Background compiles (hle_gxm_compile_async): a program found nowhere is compiled on a low-priority thread while the
   caller draws without it; the next call with the same source takes it. One compiler, one lock: every compile (this
   thread's or the worker's) holds shc_lock. */
#ifndef VITA_DATA_DIR
#define VITA_DATA_DIR "ux0:data/ps2rc/" HLE_PACK_NAME
#endif
#define SHC_DIR VITA_DATA_DIR "/shaders"
#define SHC_APP "app0:shaders"                      /* (the shipped cache, read-only) */
#define SHC_PAK "app0:shaders.pak"                  /* (the shipped cache as one file; looked in first) */
#define SHC_TAG "shc1"                              /* (in the hash: a new tag disowns the old files) */
static unsigned shc_loaded, shc_saved, shc_bad, shc_compiled, shc_failed, shc_app, shc_pak, shc_bg, shc_bgfail;
static unsigned shc_slow, shc_load_max_us, shc_bg_max_ms;
static int shc_dir_made;
static SceUID shc_lock = -1;                       /* (the compiler: one caller at a time) */
static uint64_t shc_hash(const char *src, int fragment)
{
    uint64_t h = 0xcbf29ce484222325ull;
    for (const char *t = SHC_TAG; *t; t++) h = (h ^ (uint8_t)*t) * 0x100000001b3ull;
    h = (h ^ (uint8_t)(fragment ? 'f' : 'v')) * 0x100000001b3ull;
    for (const char *t = src; *t; t++) h = (h ^ (uint8_t)*t) * 0x100000001b3ull;
    return h;
}
static void shc_path_in(char *path, size_t n, const char *dir, uint64_t h)
{
    snprintf(path, n, "%s/%016llx.gxp", dir, (unsigned long long)h);
}
static void shc_path(char *path, size_t n, uint64_t h) { shc_path_in(path, n, SHC_DIR, h); }
/* a program's bytes (n of them, malloc'd) checked as a whole program; NULL (freed) when not */
static SceGxmProgram *shc_check(SceGxmProgram *p, long n, size_t got, const char *where)
{
    uint32_t psz = 0;
    int chk = 0;
    if (p && got == (size_t)n) {                     /* (the compiler's output can be longer than the program) */
        psz = sceGxmProgramGetSize(p);
        if (psz >= 32 && psz <= (uint32_t)n && (chk = sceGxmProgramCheck(p)) >= 0) return p;
    }
    free(p);
    if (shc_bad++ < 4) LOG("GXM: shader cache file %s is not a whole program (file %ld bytes, read %u, program size %u, "
                           "check %08x): compiled again\n", where, n, (unsigned)got, (unsigned)psz, (unsigned)chk);
    return NULL;
}
static SceGxmProgram *shc_load_in(const char *dir, uint64_t h)
{
    char path[256];
    shc_path_in(path, sizeof path, dir, h);
    FILE *f = fopen(path, "rb");
    if (!f) return NULL;
    SceGxmProgram *p = NULL;
    long n = (fseek(f, 0, SEEK_END) == 0) ? ftell(f) : -1;
    size_t got = 0;
    if (n >= 32 && n <= (1 << 20) && fseek(f, 0, SEEK_SET) == 0 && (p = malloc((size_t)n)))
        got = fread(p, 1, (size_t)n, f);
    fclose(f);
    return shc_check(p, n, got, path);
}
/* the shipped pack: -1 not looked at yet, 0 none, 1 open */
static int pak_st = -1;
static SceUID pak_fd = -1;
static uint32_t pak_n;
static uint64_t *pak_ix;                           /* (pak_n x {hash, offset | size << 32}) */
static void pak_open(void)
{
    pak_st = 0;
    SceInt64 t0 = sceKernelGetProcessTimeWide();
    SceUID fd = sceIoOpen(SHC_PAK, SCE_O_RDONLY, 0);
    if (fd < 0) return;
    uint32_t hd[3];
    if (sceIoRead(fd, hd, sizeof hd) != (int)sizeof hd || memcmp(hd, "SHCP", 4) || hd[1] != 1 || hd[2] > (1u << 20) ||
        !(pak_ix = malloc((size_t)hd[2] * 16u)) || sceIoRead(fd, pak_ix, hd[2] * 16u) != (int)(hd[2] * 16u)) {
        LOG("GXM: %s is not a shader pack (version 1): not used\n", SHC_PAK);
        free(pak_ix); pak_ix = NULL; sceIoClose(fd);
        return;
    }
    pak_fd = fd; pak_n = hd[2]; pak_st = 1;
    LOG("GXM shader pack: %u programs in %s (index %u KB, read in %llu ms)\n", pak_n, SHC_PAK, (pak_n * 16u) >> 10,
        (unsigned long long)((sceKernelGetProcessTimeWide() - t0) / 1000));
}
static SceGxmProgram *pak_load(uint64_t h)
{
    if (pak_st < 0) pak_open();
    if (pak_st <= 0) return NULL;
    uint32_t lo = 0, hi = pak_n;
    while (lo < hi) {
        uint32_t m = (lo + hi) / 2;
        if (pak_ix[2 * m] < h) lo = m + 1; else hi = m;
    }
    if (lo >= pak_n || pak_ix[2 * lo] != h) return NULL;
    uint32_t off = (uint32_t)pak_ix[2 * lo + 1], n = (uint32_t)(pak_ix[2 * lo + 1] >> 32);
    if (n < 32 || n > (1u << 20)) return NULL;
    SceGxmProgram *p = malloc(n);
    if (!p) return NULL;
    int got = sceIoPread(pak_fd, p, n, (SceOff)off);
    char where[64];
    snprintf(where, sizeof where, "%s@%u", SHC_PAK, off);
    return shc_check(p, n, got > 0 ? (size_t)got : 0, where);
}
static SceGxmProgram *shc_load(uint64_t h)
{
    SceInt64 t0 = sceKernelGetProcessTimeWide();
    const char *src = "pak";
    SceGxmProgram *p = pak_load(h);
    if (p) shc_pak++;
    else if ((p = shc_load_in(SHC_APP, h))) src = "app0";
    else if ((p = shc_load_in(SHC_DIR, h))) src = "ux0";
    unsigned us = (unsigned)(sceKernelGetProcessTimeWide() - t0);
    if (us > shc_load_max_us) shc_load_max_us = us;
    if (!p) return NULL;
    if (src[0] != 'u') shc_app++;
    shc_loaded++;
    if (src[0] == 'u') LOG("GXM shc %016llx ux0\n", (unsigned long long)h);
    if (us >= 20000 && shc_slow++ < 32) LOG("GXM shc %016llx: slow load from %s, %u ms\n", (unsigned long long)h, src, us / 1000);
    return p;
}
int hle_gxm_bg_save = 1;                            /* (background saves: 0 via a temp file and a rename, 1 straight to the
                                                      name - a torn file fails shc_check and is compiled again - 2 none).
                                                      1 by default: the remove + rename on ux0 held the game's disc reads
                                                      0.5-1 s (17 HITCHes in a stress run, device 1211-215159; 0 with 1,
                                                      1211-225051) */
static void shc_save_direct(uint64_t h, const SceGxmProgram *p, uint32_t size)
{
    if (!shc_dir_made) { sceIoMkdir(SHC_DIR, 0777); shc_dir_made = 1; }
    char path[256];
    shc_path(path, sizeof path, h);
    SceUID fd = sceIoOpen(path, SCE_O_WRONLY | SCE_O_CREAT | SCE_O_TRUNC, 0777);
    if (fd < 0) return;
    if (sceIoWrite(fd, p, size) == (int)size) shc_saved++;
    sceIoClose(fd);
}
static void shc_save(uint64_t h, const SceGxmProgram *p, uint32_t size)
{
    if (!shc_dir_made) { sceIoMkdir(SHC_DIR, 0777); shc_dir_made = 1; }
    char path[256], tmp[260];
    shc_path(path, sizeof path, h);
    snprintf(tmp, sizeof tmp, "%s~", path);
    FILE *f = fopen(tmp, "wb");
    if (!f) return;
    size_t w = fwrite(p, 1, size, f);
    if (fclose(f) == 0 && w == size) {
        sceIoRemove(path);
        if (sceIoRename(tmp, path) >= 0) { shc_saved++; return; }
    }
    sceIoRemove(tmp);
}
/* After a failed compile the compiler fails every later one at once ("fatal internal error" in a few ms, even for
   programs it compiled before: device log 1019-2258). Restarting it (shark_end / shark_init) crashed inside the
   reloaded compiler with the game memory partition full (core dump 1020-0758), so it is not restarted: a failure is
   logged, and the packs keep their sources away from what failed (see the shader cache above: a program compiled once
   is not compiled again). */
static SceGxmProgram *compile_now(const char *src, int fragment, uint32_t *out_size)
{
    if (shc_lock >= 0) sceKernelLockMutex(shc_lock, 1, NULL);
    uint32_t size = (uint32_t)strlen(src);           /* in: the source length; out: the program size */
    SceGxmProgram *p = shark_compile_shader_extended(src, &size, fragment ? SHARK_FRAGMENT_SHADER : SHARK_VERTEX_SHADER,
                                                     SHARK_OPT_DEFAULT, 0, 0, 0);
    SceGxmProgram *copy = p && size ? malloc(size) : NULL;
    if (copy) memcpy(copy, p, size);
    shark_clear_output();
    if (shc_lock >= 0) sceKernelUnlockMutex(shc_lock, 1);
    *out_size = size;
    return copy;
}
/* compiled now and saved to the card (the caller's thread); NULL: failed (logged) */
static SceGxmProgram *compile_save(uint64_t h, const char *src, int fragment, const char *what, const char *how)
{
    uint32_t size = 0;
    SceGxmProgram *copy = compile_now(src, fragment, &size);
    if (copy) {
        shc_compiled++;
        uint32_t psz = sceGxmProgramGetSize(copy);
        shc_save(h, copy, psz >= 32 && psz <= size ? psz : size);
        LOG("GXM shc %016llx compiled%s\n", (unsigned long long)h, how);
    }
    else { shc_failed++; LOG("GXM: the %s shader (%s) did not compile\n", what, fragment ? "fragment" : "vertex"); }
    return copy;
}

static SceGxmProgram *gxm_compile_(const char *src, int fragment, const char *what)
{
    uint64_t h = shc_hash(src, fragment);
    SceGxmProgram *copy = shc_load(h);
    if (copy) return copy;
    copy = compile_save(h, src, fragment, what, "");
    hle_plat_log_flush();
    return copy;
}
/* (the whole of it is the freeze detector's SHADER flag: the cache file read, the compile, the cache file write) */
SceGxmProgram *hle_gxm_compile(const char *src, int fragment, const char *what)
{
    HACT_ENTER(HA_SHADER);
    SceGxmProgram *r = gxm_compile_(src, fragment, what);
    HACT_LEAVE(HA_SHADER);
    return r;
}

/* ---- background compiles: a small table of jobs, one worker thread (made at the first job) */
#define BG_N 64
typedef struct {
    volatile int st;                               /* 0 free, 1 queued, 2 compiling, 3 done, 4 failed */
    int fragment;
    uint64_t h;
    char *src;
    SceGxmProgram *prog;
    uint32_t size, ms;
    const char *what;
} BgJob;
static BgJob bg[BG_N];
static SceUID bg_sema = -1, bg_th = -1;
int hle_gxm_bg_prio = 0x1000011C;                  /* (below every pipeline thread and the status thread 0x10000118; a relative priority past 0x1000011F is refused: 80028023, device 1211-211947) */
int hle_gxm_bg_mask = SCE_KERNEL_CPU_MASK_USER_ALL;
int hle_gxm_bg_stack_kb = 1024;
int hle_gxm_bg_nocache;                            /* (debug: the background path ignores the caches - every program it is
                                                      asked for compiles there; a test of that path) */
static int bg_main(SceSize args, void *argp)
{
    (void)args; (void)argp;
    for (;;) {
        sceKernelWaitSema(bg_sema, 1, NULL);
        for (int i = 0; i < BG_N; i++) {
            if (bg[i].st != 1) continue;
            bg[i].st = 2;
            SceInt64 t0 = sceKernelGetProcessTimeWide();
            uint32_t size = 0;
            SceGxmProgram *p = compile_now(bg[i].src, bg[i].fragment, &size);
            if (p) {
                uint32_t psz = sceGxmProgramGetSize(p);
                bg[i].size = psz >= 32 && psz <= size ? psz : size;
                if (hle_gxm_bg_save == 1) shc_save_direct(bg[i].h, p, bg[i].size);   /* (the card write here too: off the caller's thread) */
                else if (!hle_gxm_bg_save) shc_save(bg[i].h, p, bg[i].size);
            }
            bg[i].prog = p;
            bg[i].ms = (uint32_t)((sceKernelGetProcessTimeWide() - t0) / 1000);
            __sync_synchronize();
            bg[i].st = p ? 3 : 4;
        }
    }
    return 0;
}
static int bg_start(void)
{
    if (bg_th >= 0) return 1;
    if (bg_th == -2) return 0;
    bg_sema = sceKernelCreateSema("ps2rc_shcbg", 0, 0, 1 << 20, NULL);
    bg_th = bg_sema >= 0 ? sceKernelCreateThread("ps2rc_shcbg", bg_main, hle_gxm_bg_prio, hle_gxm_bg_stack_kb << 10, 0,
                                                 hle_gxm_bg_mask, NULL) : -1;
    if (bg_th < 0 || sceKernelStartThread(bg_th, 0, NULL) < 0) {
        LOG("GXM: the background shader compile thread did not start (%08x): compiles stay on the caller's thread\n",
            (unsigned)bg_th);
        bg_th = -2;
        return 0;
    }
    { extern void hle_vita_thr_note(const char *, SceUID) __attribute__((weak)); if (hle_vita_thr_note) hle_vita_thr_note("shcbg", bg_th); }
    LOG("GXM: background shader compiles on (priority %08x, mask %05x, stack %d KB)\n", (unsigned)hle_gxm_bg_prio,
        (unsigned)hle_gxm_bg_mask, hle_gxm_bg_stack_kb);
    return 1;
}
SceGxmProgram *hle_gxm_compile_async(const char *src, int fragment, const char *what, int *pending)
{
    *pending = 0;
    uint64_t h = shc_hash(src, fragment);
    for (int i = 0; i < BG_N; i++) {
        if (!bg[i].st || bg[i].h != h || bg[i].fragment != fragment) continue;
        int st = bg[i].st;
        if (st < 3) { *pending = 1; return NULL; }
        __sync_synchronize();
        SceGxmProgram *p = bg[i].prog;
        if (st == 3) { shc_compiled++; shc_bg++; if (bg[i].ms > shc_bg_max_ms) shc_bg_max_ms = bg[i].ms;
                       LOG("GXM shc %016llx compiled (background, %u ms)\n", (unsigned long long)h, bg[i].ms); }
        else { shc_failed++; shc_bgfail++; LOG("GXM: the %s shader (%s) did not compile (background)\n", what,
                                               fragment ? "fragment" : "vertex"); }
        free(bg[i].src); bg[i].src = NULL; bg[i].prog = NULL;
        bg[i].st = 0;
        return p;
    }
    HACT_ENTER(HA_SHADER);                         /* (the cache read only, unless the compile stays here) */
    SceGxmProgram *p = hle_gxm_bg_nocache ? NULL : shc_load(h);
    if (!p) {
        int k = -1;
        if (bg_start()) for (int i = 0; i < BG_N && k < 0; i++) if (!bg[i].st) k = i;
        for (int i = 0; i < BG_N && k < 0 && bg_th >= 0; i++)   /* (full: a finished job nobody came back for gives its slot;
                                                      its program is on the card, a later call loads it) */
            if (bg[i].st >= 3) { free(bg[i].prog); free(bg[i].src); bg[i].prog = NULL; bg[i].src = NULL; bg[i].st = 0; k = i; }
        char *s = k >= 0 ? strdup(src) : NULL;
        if (s) {
            bg[k].h = h; bg[k].fragment = fragment; bg[k].src = s; bg[k].what = what; bg[k].prog = NULL;
            __sync_synchronize();
            bg[k].st = 1;
            sceKernelSignalSema(bg_sema, 1);
            *pending = 1;
        } else {
            p = compile_save(h, src, fragment, what, "");
            hle_plat_log_flush();
        }
    }
    HACT_LEAVE(HA_SHADER);
    return p;
}
int hle_gxm_compile_busy(void)
{
    int n = 0;
    for (int i = 0; i < BG_N; i++) n += bg[i].st == 1 || bg[i].st == 2;
    return n;
}

/* --shcwarm (a pack's tool run): src compiled into the card's cache when no cache holds it; not registered, not kept.
   1 compiled now, 0 already cached, -1 failed */
int hle_gxm_warm(const char *src, int fragment, const char *what)
{
    uint64_t h = shc_hash(src, fragment);
    SceGxmProgram *p = shc_load(h);
    if (p) { free(p); return 0; }
    HACT_ENTER(HA_SHADER);
    p = compile_save(h, src, fragment, what, " (warm)");
    HACT_LEAVE(HA_SHADER);
    hle_plat_log_flush();
    if (!p) return -1;
    free(p);
    return 1;
}

/* (recipe: the first-start warm-up's check) */
int hle_gxm_have(const char *src, int fragment)
{
    uint64_t h = shc_hash(src, fragment);
    if (pak_st < 0) pak_open();
    if (pak_st > 0) {
        uint32_t lo = 0, hi = pak_n;
        while (lo < hi) {
            uint32_t m = (lo + hi) / 2;
            if (pak_ix[2 * m] < h) lo = m + 1; else hi = m;
        }
        if (lo < pak_n && pak_ix[2 * lo] == h) return 1;
    }
    const char *dirs[2] = {SHC_APP, SHC_DIR};
    for (int k = 0; k < 2; k++) {
        char path[256];
        SceIoStat st;
        shc_path_in(path, sizeof path, dirs[k], h);
        if (sceIoGetstat(path, &st) >= 0 && st.st_size >= 32) return 1;   /* (a torn file: shc_check compiles it again) */
    }
    return 0;
}
unsigned hle_gxm_compiled_n(void) { return shc_compiled; }

void hle_gxm_shader_stats(void)
{
    LOG("GXM shader cache: loaded %u (shipped %u, pack %u), compiled %u (saved %u; background %u, failed there %u, longest "
        "%u ms), failed %u, bad files %u; slowest load %u ms (%u loads >= 20 ms)\n", shc_loaded, shc_app, shc_pak,
        shc_compiled, shc_saved, shc_bg, shc_bgfail, shc_bg_max_ms, shc_failed, shc_bad, shc_load_max_us / 1000, shc_slow);
}

SceGxmShaderPatcherId hle_gxm_register(const SceGxmProgram *p)
{
    SceGxmShaderPatcherId id = NULL;
    int e = sceGxmShaderPatcherRegisterProgram(hle_gxm_patcher, p, &id);
    if (e < 0) { LOG("GXM: sceGxmShaderPatcherRegisterProgram: %08x\n", (unsigned)e); return NULL; }
    return id;
}

int hle_gxm_patcher_usage(char *buf, size_t n)
{
    if (!hle_gxm_patcher) { if (n) buf[0] = 0; return 0; }
    unsigned b = sceGxmShaderPatcherGetBufferMemAllocated(hle_gxm_patcher);
    unsigned v = sceGxmShaderPatcherGetVertexUsseMemAllocated(hle_gxm_patcher);
    unsigned f = sceGxmShaderPatcherGetFragmentUsseMemAllocated(hle_gxm_patcher);
    unsigned h = sceGxmShaderPatcherGetHostMemAllocated(hle_gxm_patcher);
    snprintf(buf, n, "shader patcher KB used: buffer %u / %u, vertex USSE %u / %u, fragment USSE %u / %u, host %u",
             b >> 10, HLE_GXM_PATCHER_BUF_KB, v >> 10, HLE_GXM_PATCHER_VUSSE_KB, f >> 10, HLE_GXM_PATCHER_FUSSE_KB, h >> 10);
    unsigned pb = b * 100u / (HLE_GXM_PATCHER_BUF_KB * 1024u), pv = v * 100u / (HLE_GXM_PATCHER_VUSSE_KB * 1024u),
             pf = f * 100u / (HLE_GXM_PATCHER_FUSSE_KB * 1024u);
    return (int)(pb > pv ? (pb > pf ? pb : pf) : (pv > pf ? pv : pf));
}

static void *patcher_host_alloc(void *user, SceSize size) { (void)user; return malloc(size); }
static void patcher_host_free(void *user, void *mem) { (void)user; free(mem); }

/* ------------------------------------------------------------------ the screen */
typedef struct { void *address; } DispData;
static void *disp_mem[DISP_N];
static SceGxmColorSurface disp_surf[DISP_N];
static SceGxmSyncObject *disp_sync[DISP_N];
static SceGxmDepthStencilSurface disp_ds;
static SceGxmRenderTarget *disp_rt;
static int disp_front, disp_back = 1;

static SceGxmVertexProgram *blit_vp;
static SceGxmFragmentProgram *blit_fp, *blit_fp_alpha;
static const SceGxmProgramParameter *blit_u_scr, *blit_u_tex;
typedef struct { float x, y, u, v; } QuadV;
static QuadV *quad_mem;                            /* per display buffer: QUADS quads of 4 vertices */
#define QUADS 4
static uint16_t *quad_idx;
static SceGxmTexture black_tex;

static void display_cb(const void *data)
{
    const DispData *d = data;
    SceDisplayFrameBuf fb;
    memset(&fb, 0, sizeof fb);
    fb.size = sizeof fb;
    fb.base = d->address;
    fb.pitch = DISP_W;
    fb.pixelformat = SCE_DISPLAY_PIXELFORMAT_A8B8G8R8;
    fb.width = DISP_W;
    fb.height = DISP_H;
    sceDisplaySetFrameBuf(&fb, SCE_DISPLAY_SETBUF_NEXTFRAME);
    sceDisplayWaitVblankStart();
}

static const char *blit_vs =
    "void main(float2 a_pos, float2 a_uv, uniform float2 u_scr, float4 out o_pos : POSITION,\n"
    "          float2 out o_uv : TEXCOORD0) {\n"
    "  o_pos = float4(a_pos * u_scr - 1.0, 0.5, 1.0);\n"
    "  o_uv = a_uv;\n"
    "}\n";
static const char *blit_fs =
    "float4 main(float2 o_uv : TEXCOORD0, uniform sampler2D u_tex) : COLOR { return tex2D(u_tex, o_uv); }\n";

#define FAIL(what, e) do { LOG("GXM: %s failed: %08x\n", what, (unsigned)(e)); hle_plat_log_flush(); return 0; } while (0)

int hle_gxm_init(void)
{
    static int state;                              /* 0 not tried, 1 up, -1 failed */
    if (state) return state > 0;
    state = -1;
    int e;
    SceGxmInitializeParams ip;
    memset(&ip, 0, sizeof ip);
    ip.displayQueueMaxPendingCount = DISP_N - 1;
    ip.displayQueueCallback = display_cb;
    ip.displayQueueCallbackDataSize = sizeof(DispData);
    ip.parameterBufferSize = SCE_GXM_DEFAULT_PARAMETER_BUFFER_SIZE;
    if ((e = sceGxmInitialize(&ip)) < 0) FAIL("sceGxmInitialize", e);

    /* the context */
    SceUID uid;
    SceGxmContextParams cp;
    memset(&cp, 0, sizeof cp);
    cp.hostMem = malloc(SCE_GXM_MINIMUM_CONTEXT_HOST_MEM_SIZE);
    cp.hostMemSize = SCE_GXM_MINIMUM_CONTEXT_HOST_MEM_SIZE;
    cp.vdmRingBufferMem = hle_gxm_mem_alloc(SCE_KERNEL_MEMBLOCK_TYPE_USER_MAIN_NC_RW, SCE_GXM_DEFAULT_VDM_RING_BUFFER_SIZE, &uid);
    cp.vdmRingBufferMemSize = SCE_GXM_DEFAULT_VDM_RING_BUFFER_SIZE;
    cp.vertexRingBufferMem = hle_gxm_mem_alloc(SCE_KERNEL_MEMBLOCK_TYPE_USER_MAIN_NC_RW, SCE_GXM_DEFAULT_VERTEX_RING_BUFFER_SIZE, &uid);
    cp.vertexRingBufferMemSize = SCE_GXM_DEFAULT_VERTEX_RING_BUFFER_SIZE;
    cp.fragmentRingBufferMem = hle_gxm_mem_alloc(SCE_KERNEL_MEMBLOCK_TYPE_USER_MAIN_NC_RW, SCE_GXM_DEFAULT_FRAGMENT_RING_BUFFER_SIZE, &uid);
    cp.fragmentRingBufferMemSize = SCE_GXM_DEFAULT_FRAGMENT_RING_BUFFER_SIZE;
    cp.fragmentUsseRingBufferMem = usse_alloc(SCE_GXM_DEFAULT_FRAGMENT_USSE_RING_BUFFER_SIZE, 1, &cp.fragmentUsseRingBufferOffset);
    cp.fragmentUsseRingBufferMemSize = SCE_GXM_DEFAULT_FRAGMENT_USSE_RING_BUFFER_SIZE;
    if (!cp.hostMem || !cp.vdmRingBufferMem || !cp.vertexRingBufferMem || !cp.fragmentRingBufferMem ||
        !cp.fragmentUsseRingBufferMem)
        FAIL("context memory", 0);
    if ((e = sceGxmCreateContext(&cp, &hle_gxm_ctx)) < 0) FAIL("sceGxmCreateContext", e);

    /* the shader patcher */
    /* (2026-11-13: were 64 KB each. Programs are made as draws first need them and never released, so a long play
       session ran the fragment USSE heap out: sceGxmShaderPatcherCreateFragmentProgram failed with 805b0024 from
       ~142 fragment programs on, and those draws were dropped - ground, stairs, NPCs gone until a restart.
       hle_gxm_patcher_usage gives the occupancy for the pack's stats line) */
    enum { PB = HLE_GXM_PATCHER_BUF_KB * 1024, PUV = HLE_GXM_PATCHER_VUSSE_KB * 1024, PU = HLE_GXM_PATCHER_FUSSE_KB * 1024 };
    SceGxmShaderPatcherParams pp;
    memset(&pp, 0, sizeof pp);
    pp.hostAllocCallback = patcher_host_alloc;
    pp.hostFreeCallback = patcher_host_free;
    pp.bufferMem = hle_gxm_mem_alloc(SCE_KERNEL_MEMBLOCK_TYPE_USER_MAIN_NC_RW, PB, &uid);
    pp.bufferMemSize = PB;
    pp.vertexUsseMem = usse_alloc(PUV, 0, &pp.vertexUsseOffset);
    pp.vertexUsseMemSize = PUV;
    pp.fragmentUsseMem = usse_alloc(PU, 1, &pp.fragmentUsseOffset);
    pp.fragmentUsseMemSize = PU;
    if (!pp.bufferMem || !pp.vertexUsseMem || !pp.fragmentUsseMem) FAIL("shader patcher memory", 0);
    if ((e = sceGxmShaderPatcherCreate(&pp, &hle_gxm_patcher)) < 0) FAIL("sceGxmShaderPatcherCreate", e);

    /* the display buffers */
    SceGxmRenderTargetParams rp;
    memset(&rp, 0, sizeof rp);
    rp.width = DISP_W;
    rp.height = DISP_H;
    rp.scenesPerFrame = 1;
    rp.multisampleMode = SCE_GXM_MULTISAMPLE_NONE;
    rp.driverMemBlock = -1;
    if ((e = sceGxmCreateRenderTarget(&rp, &disp_rt)) < 0) FAIL("sceGxmCreateRenderTarget (screen)", e);
    for (int i = 0; i < DISP_N; i++) {
        disp_mem[i] = hle_gxm_mem_alloc(SCE_KERNEL_MEMBLOCK_TYPE_USER_CDRAM_RW, DISP_W * DISP_H * 4, &uid);
        if (!disp_mem[i]) FAIL("display buffer memory", 0);
        memset(disp_mem[i], 0, DISP_W * DISP_H * 4);
        sceGxmColorSurfaceInit(&disp_surf[i], SCE_GXM_COLOR_FORMAT_A8B8G8R8, SCE_GXM_COLOR_SURFACE_LINEAR,
                               SCE_GXM_COLOR_SURFACE_SCALE_NONE, SCE_GXM_OUTPUT_REGISTER_SIZE_32BIT, DISP_W, DISP_H, DISP_W,
                               disp_mem[i]);
        if ((e = sceGxmSyncObjectCreate(&disp_sync[i])) < 0) FAIL("sceGxmSyncObjectCreate", e);
    }
    void *dmem = hle_gxm_mem_alloc(SCE_KERNEL_MEMBLOCK_TYPE_USER_MAIN_NC_RW, ALIGN(DISP_W, 32) * ALIGN(DISP_H, 32) * 4, &uid);
    if (!dmem) FAIL("screen depth memory", 0);
    sceGxmDepthStencilSurfaceInit(&disp_ds, SCE_GXM_DEPTH_STENCIL_FORMAT_S8D24, SCE_GXM_DEPTH_STENCIL_SURFACE_TILED,
                                  ALIGN(DISP_W, 32), dmem, NULL);

    /* the shader compiler and the quad shaders */
    if ((e = shark_init(NULL)) < 0) {
        LOG("GXM: the runtime shader compiler did not start (%d): ur0:data/libshacccg.suprx is needed\n", e);
        hle_plat_log_flush();
        return 0;
    }
    shark_install_log_cb(shark_log);
    shc_lock = sceKernelCreateMutex("ps2rc_shark", 0, 0, NULL);   /* (the foreground and background compiles) */
    SceGxmProgram *vs = hle_gxm_compile(blit_vs, 0, "screen"), *fs = hle_gxm_compile(blit_fs, 1, "screen");
    if (!vs || !fs) return 0;
    SceGxmShaderPatcherId vid = hle_gxm_register(vs), fid = hle_gxm_register(fs);
    if (!vid || !fid) return 0;
    SceGxmVertexAttribute at[2];
    SceGxmVertexStream st = {sizeof(QuadV), SCE_GXM_INDEX_SOURCE_INDEX_16BIT};
    memset(at, 0, sizeof at);
    at[0].offset = 0; at[0].format = SCE_GXM_ATTRIBUTE_FORMAT_F32; at[0].componentCount = 2;
    at[0].regIndex = (uint16_t)sceGxmProgramParameterGetResourceIndex(sceGxmProgramFindParameterByName(vs, "a_pos"));
    at[1].offset = 8; at[1].format = SCE_GXM_ATTRIBUTE_FORMAT_F32; at[1].componentCount = 2;
    at[1].regIndex = (uint16_t)sceGxmProgramParameterGetResourceIndex(sceGxmProgramFindParameterByName(vs, "a_uv"));
    if ((e = sceGxmShaderPatcherCreateVertexProgram(hle_gxm_patcher, vid, at, 2, &st, 1, &blit_vp)) < 0)
        FAIL("screen vertex program", e);
    SceGxmBlendInfo bl;
    memset(&bl, 0, sizeof bl);
    bl.colorMask = SCE_GXM_COLOR_MASK_ALL;
    bl.colorFunc = SCE_GXM_BLEND_FUNC_ADD; bl.alphaFunc = SCE_GXM_BLEND_FUNC_ADD;
    bl.colorSrc = SCE_GXM_BLEND_FACTOR_SRC_ALPHA; bl.colorDst = SCE_GXM_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
    bl.alphaSrc = SCE_GXM_BLEND_FACTOR_ONE; bl.alphaDst = SCE_GXM_BLEND_FACTOR_ZERO;
    if ((e = sceGxmShaderPatcherCreateFragmentProgram(hle_gxm_patcher, fid, SCE_GXM_OUTPUT_REGISTER_FORMAT_UCHAR4,
                                                      SCE_GXM_MULTISAMPLE_NONE, NULL, vs, &blit_fp)) < 0)
        FAIL("screen fragment program", e);
    if ((e = sceGxmShaderPatcherCreateFragmentProgram(hle_gxm_patcher, fid, SCE_GXM_OUTPUT_REGISTER_FORMAT_UCHAR4,
                                                      SCE_GXM_MULTISAMPLE_NONE, &bl, vs, &blit_fp_alpha)) < 0)
        FAIL("screen fragment program (blended)", e);
    blit_u_scr = sceGxmProgramFindParameterByName(vs, "u_scr");
    blit_u_tex = sceGxmProgramFindParameterByName(fs, "u_tex");
    quad_mem = hle_gxm_mem_alloc(SCE_KERNEL_MEMBLOCK_TYPE_USER_MAIN_NC_RW, DISP_N * QUADS * 4 * sizeof(QuadV) + 4096, &uid);
    if (!quad_mem) FAIL("quad memory", 0);
    quad_idx = (uint16_t *)(quad_mem + DISP_N * QUADS * 4);
    for (int i = 0; i < 4; i++) quad_idx[i] = (uint16_t)i;
    uint32_t *black = (uint32_t *)(quad_idx + 8);  /* 8 x 8, zero: opaque black needs alpha 255 */
    for (int i = 0; i < 64; i++) black[i] = 0xFF000000u;
    sceGxmTextureInitLinear(&black_tex, black, SCE_GXM_TEXTURE_FORMAT_U8U8U8U8_ABGR, 8, 8, 0);
    state = 1;
    LOG("GXM: ready (screen %dx%d, %d display buffers)\n", DISP_W, DISP_H, DISP_N);
    return 1;
}

static void quad(QuadV *q, const SceGxmTexture *t, const SceGxmFragmentProgram *fp, float x0, float y0, float x1,
                 float y1, const float uv[4])
{
    q[0] = (QuadV){x0, y0, uv[0], uv[1]};
    q[1] = (QuadV){x1, y0, uv[2], uv[1]};
    q[2] = (QuadV){x0, y1, uv[0], uv[3]};
    q[3] = (QuadV){x1, y1, uv[2], uv[3]};
    sceGxmSetFragmentProgram(hle_gxm_ctx, fp);
    void *ub;
    sceGxmReserveVertexDefaultUniformBuffer(hle_gxm_ctx, &ub);
    float scr[2] = {2.0f / DISP_W, 2.0f / DISP_H};
    sceGxmSetUniformDataF(ub, blit_u_scr, 0, 2, scr);
    sceGxmSetFragmentTexture(hle_gxm_ctx, sceGxmProgramParameterGetResourceIndex(blit_u_tex), t);
    sceGxmSetVertexStream(hle_gxm_ctx, 0, q);
    sceGxmDraw(hle_gxm_ctx, SCE_GXM_PRIMITIVE_TRIANGLE_STRIP, SCE_GXM_INDEX_FORMAT_U16, quad_idx, 4);
}

/* --sharp N (0 off, 1 low, 2 medium, 3 high; also the pause menu's SHARPNESS, hle_vita_pad.c): the game's picture,
   stretched to the screen by a plain filtered copy, is sharpened in the same step: each pixel moves away from the mean
   of its four neighbours one texel of the picture away, but never past the darkest / brightest of the five, so edges get
   steeper without halos. Five texture reads a pixel, their places worked out per vertex (no dependent reads). 0: the
   plain copy as ever, nothing of this is made. The two programs are compiled in the background at the first use (kept in
   the shader cache); until then the plain copy. */
int hle_vita_sharp;
static const char *sharp_vs =
    "void main(float2 a_pos, float2 a_uv, uniform float2 u_scr, uniform float2 u_tx, float4 out o_pos : POSITION,\n"
    "          float2 out o_c : TEXCOORD0, float2 out o_l : TEXCOORD1, float2 out o_r : TEXCOORD2,\n"
    "          float2 out o_u : TEXCOORD3, float2 out o_d : TEXCOORD4) {\n"
    "  o_pos = float4(a_pos * u_scr - 1.0, 0.5, 1.0);\n"
    "  o_c = a_uv;\n"
    "  o_l = a_uv - float2(u_tx.x, 0.0);\n"
    "  o_r = a_uv + float2(u_tx.x, 0.0);\n"
    "  o_u = a_uv - float2(0.0, u_tx.y);\n"
    "  o_d = a_uv + float2(0.0, u_tx.y);\n"
    "}\n";
static const char *sharp_fs =
    "float4 main(float2 o_c : TEXCOORD0, float2 o_l : TEXCOORD1, float2 o_r : TEXCOORD2, float2 o_u : TEXCOORD3,\n"
    "            float2 o_d : TEXCOORD4, uniform sampler2D u_tex, uniform float u_k) : COLOR {\n"
    "  half3 c = tex2D(u_tex, o_c).rgb, l = tex2D(u_tex, o_l).rgb, r = tex2D(u_tex, o_r).rgb;\n"
    "  half3 u = tex2D(u_tex, o_u).rgb, d = tex2D(u_tex, o_d).rgb;\n"
    "  half3 mn = min(c, min(min(l, r), min(u, d))), mx = max(c, max(max(l, r), max(u, d)));\n"
    "  half3 s = c + (c * 4.0 - l - r - u - d) * (half)u_k;\n"
    "  return float4(clamp(s, mn, mx), 1.0);\n"
    "}\n";
static SceGxmVertexProgram *sharp_vp;
static SceGxmFragmentProgram *sharp_fp;
static const SceGxmProgramParameter *sharp_u_scr, *sharp_u_tx, *sharp_u_tex, *sharp_u_k;
static int sharp_ready(void)
{
    static int st;                                 /* 0 not yet, 1 up, -1 failed: the plain copy */
    static SceGxmProgram *vs, *fs;
    if (st) return st > 0;
    int pv = 0, pf = 0;
    if (!vs) vs = hle_gxm_compile_async(sharp_vs, 0, "sharp", &pv);
    if (vs && !fs) fs = hle_gxm_compile_async(sharp_fs, 1, "sharp", &pf);
    if (pv || pf) return 0;
    st = -1;
    if (!vs || !fs) { LOG("GXM: --sharp: no shader: off\n"); return 0; }
    SceGxmShaderPatcherId vid = hle_gxm_register(vs), fid = hle_gxm_register(fs);
    if (!vid || !fid) { LOG("GXM: --sharp: shader not registered: off\n"); return 0; }
    SceGxmVertexAttribute at[2];
    SceGxmVertexStream sm = {sizeof(QuadV), SCE_GXM_INDEX_SOURCE_INDEX_16BIT};
    memset(at, 0, sizeof at);
    at[0].offset = 0; at[0].format = SCE_GXM_ATTRIBUTE_FORMAT_F32; at[0].componentCount = 2;
    at[0].regIndex = (uint16_t)sceGxmProgramParameterGetResourceIndex(sceGxmProgramFindParameterByName(vs, "a_pos"));
    at[1].offset = 8; at[1].format = SCE_GXM_ATTRIBUTE_FORMAT_F32; at[1].componentCount = 2;
    at[1].regIndex = (uint16_t)sceGxmProgramParameterGetResourceIndex(sceGxmProgramFindParameterByName(vs, "a_uv"));
    sharp_u_scr = sceGxmProgramFindParameterByName(vs, "u_scr");
    sharp_u_tx = sceGxmProgramFindParameterByName(vs, "u_tx");
    sharp_u_tex = sceGxmProgramFindParameterByName(fs, "u_tex");
    sharp_u_k = sceGxmProgramFindParameterByName(fs, "u_k");
    int e = sceGxmShaderPatcherCreateVertexProgram(hle_gxm_patcher, vid, at, 2, &sm, 1, &sharp_vp);
    if (e >= 0) e = sceGxmShaderPatcherCreateFragmentProgram(hle_gxm_patcher, fid, SCE_GXM_OUTPUT_REGISTER_FORMAT_UCHAR4,
                                                             SCE_GXM_MULTISAMPLE_NONE, NULL, vs, &sharp_fp);
    if (e < 0 || !sharp_u_scr || !sharp_u_tx || !sharp_u_tex || !sharp_u_k) {
        LOG("GXM: --sharp: programs %08x: off\n", (unsigned)e);
        return 0;
    }
    LOG("GXM: --sharp %d: ready\n", hle_vita_sharp);
    st = 1;
    return 1;
}
/* over the plain copy, SHARP_IN pixels in from its sides: at the very border a neighbour would lie outside the picture */
#define SHARP_IN 3.0f
static void sharp_quad(QuadV *q, const SceGxmTexture *t, float x0, float y0, float x1, float y1, const float uv[4])
{
    static const float ks[4] = {0, 0.12f, 0.25f, 0.5f};
    if (x1 - x0 < 16 || y1 - y0 < 16) return;
    const float ux = (uv[2] - uv[0]) / (x1 - x0) * SHARP_IN, uy = (uv[3] - uv[1]) / (y1 - y0) * SHARP_IN;
    x0 += SHARP_IN; x1 -= SHARP_IN; y0 += SHARP_IN; y1 -= SHARP_IN;
    q[0] = (QuadV){x0, y0, uv[0] + ux, uv[1] + uy};
    q[1] = (QuadV){x1, y0, uv[2] - ux, uv[1] + uy};
    q[2] = (QuadV){x0, y1, uv[0] + ux, uv[3] - uy};
    q[3] = (QuadV){x1, y1, uv[2] - ux, uv[3] - uy};
    sceGxmSetVertexProgram(hle_gxm_ctx, sharp_vp);
    sceGxmSetFragmentProgram(hle_gxm_ctx, sharp_fp);
    void *ub, *fb;
    const float scr[2] = {2.0f / DISP_W, 2.0f / DISP_H};
    const float tx[2] = {1.0f / (float)sceGxmTextureGetWidth(t), 1.0f / (float)sceGxmTextureGetHeight(t)};
    if (sceGxmReserveVertexDefaultUniformBuffer(hle_gxm_ctx, &ub) >= 0 &&
        sceGxmReserveFragmentDefaultUniformBuffer(hle_gxm_ctx, &fb) >= 0) {
        sceGxmSetUniformDataF(ub, sharp_u_scr, 0, 2, scr);
        sceGxmSetUniformDataF(ub, sharp_u_tx, 0, 2, tx);
        sceGxmSetUniformDataF(fb, sharp_u_k, 0, 1, &ks[hle_vita_sharp & 3]);
        sceGxmSetFragmentTexture(hle_gxm_ctx, sceGxmProgramParameterGetResourceIndex(sharp_u_tex), t);
        sceGxmSetVertexStream(hle_gxm_ctx, 0, q);
        sceGxmDraw(hle_gxm_ctx, SCE_GXM_PRIMITIVE_TRIANGLE_STRIP, SCE_GXM_INDEX_FORMAT_U16, quad_idx, 4);
    }
    sceGxmSetVertexProgram(hle_gxm_ctx, blit_vp);   /* (the overlay's quad) */
}

void hle_gxm_present(const SceGxmTexture *game, float x0, float y0, float x1, float y1, const float uv[4],
                     const SceGxmTexture *overlay)
{
    PZ_SCOPE(present);
    static const float all[4] = {0, 0, 1, 1};
    if (!hle_gxm_ctx || !blit_vp) return;
    /* the time in each part that can block (us, logged every 300 presents) */
    static uint64_t pt[4], pn;
    SceInt64 t0 = sceKernelGetProcessTimeWide();
    hle_gxm_close_scene();
    SceInt64 t1 = sceKernelGetProcessTimeWide();
    int e = sceGxmBeginScene(hle_gxm_ctx, 0, disp_rt, NULL, NULL, disp_sync[disp_back], &disp_surf[disp_back], &disp_ds);
    SceInt64 t2 = sceKernelGetProcessTimeWide();
    pt[0] += (uint64_t)(t1 - t0);
    pt[1] += (uint64_t)(t2 - t1);
    if (e < 0) {
        static int warned;
        if (warned++ < 4) LOG("GXM: sceGxmBeginScene (screen): %08x\n", (unsigned)e);
        return;
    }
    sceGxmSetDefaultRegionClipAndViewport(hle_gxm_ctx, DISP_W, DISP_H);
    sceGxmSetViewport(hle_gxm_ctx, DISP_W / 2.0f, DISP_W / 2.0f, DISP_H / 2.0f, DISP_H / 2.0f, 0.5f, 0.5f);   /* y down */
    sceGxmSetCullMode(hle_gxm_ctx, SCE_GXM_CULL_NONE);
    sceGxmSetFrontDepthFunc(hle_gxm_ctx, SCE_GXM_DEPTH_FUNC_ALWAYS);
    sceGxmSetFrontDepthWriteEnable(hle_gxm_ctx, SCE_GXM_DEPTH_WRITE_DISABLED);
    /* x_presentstate (--presentstate N, default 1): the screen's scene sets the stencil state itself. The context's
       state is the pack's last draw's: a stencil test left on (a pack draw with func EQUAL ref 1: FF12's --dstencil /
       --e4rec, on since --msaa 4 implies --dstencil 2) against this scene's depth-stencil surface (stencil 0 at each
       scene start) rejects every quad, and the display buffer keeps the picture it held 3 presents before: an old
       frame shown between new ones whenever a present lands right after such a draw (2026-11-18 "temporal jumps",
       most often at low frame rates, where presents land inside the next frame's drawing). 0: as before. A pack that
       caches the stencil state re-sets it after a scene change (FF12: gc_reset) */
    static int pst = -1;
    if (pst < 0) pst = hle_x_opt("presentstate", 1);
    if (pst) {
        sceGxmSetTwoSidedEnable(hle_gxm_ctx, SCE_GXM_TWO_SIDED_DISABLED);
        sceGxmSetFrontStencilFunc(hle_gxm_ctx, SCE_GXM_STENCIL_FUNC_ALWAYS, SCE_GXM_STENCIL_OP_KEEP, SCE_GXM_STENCIL_OP_KEEP,
                                  SCE_GXM_STENCIL_OP_KEEP, 0xFF, 0xFF);
        sceGxmSetBackStencilFunc(hle_gxm_ctx, SCE_GXM_STENCIL_FUNC_ALWAYS, SCE_GXM_STENCIL_OP_KEEP, SCE_GXM_STENCIL_OP_KEEP,
                                 SCE_GXM_STENCIL_OP_KEEP, 0xFF, 0xFF);
    }
    sceGxmSetVertexProgram(hle_gxm_ctx, blit_vp);
    QuadV *q = quad_mem + disp_back * QUADS * 4;
    quad(q, &black_tex, blit_fp, 0, 0, DISP_W, DISP_H, all);
    if (game) {
        SceGxmTexture g = *game;                   /* scaled to the screen: filtered */
        sceGxmTextureSetMinFilter(&g, SCE_GXM_TEXTURE_FILTER_LINEAR);
        sceGxmTextureSetMagFilter(&g, SCE_GXM_TEXTURE_FILTER_LINEAR);
        quad(q + 4, &g, blit_fp, x0, y0, x1, y1, uv);
        if (hle_vita_sharp > 0 && sharp_ready()) sharp_quad(q + 12, &g, x0, y0, x1, y1, uv);
    }
    extern int hle_vita_overlay_on;
    if (overlay && sceGxmTextureGetHeight(overlay) != DISP_H) {   /* a panel (hle_vita_panel): whole, whatever the toggle */
        float tw = (float)sceGxmTextureGetWidth(overlay), th = (float)sceGxmTextureGetHeight(overlay);
        float px = (float)(int)((DISP_W - tw) / 2);
        quad(q + 8, overlay, blit_fp_alpha, px, 24, px + tw, 24 + th, all);
    } else if (overlay && hle_vita_overlay_on) {   /* the text's rows only (a full-screen blend costs the GPU) */
        extern int hle_vita_overlay_h;
        int oh = hle_vita_overlay_h > 0 && hle_vita_overlay_h < DISP_H ? hle_vita_overlay_h : DISP_H;
        float ouv[4] = {0, 0, 1, (float)oh / DISP_H};
        quad(q + 8, overlay, blit_fp_alpha, 0, 0, DISP_W, (float)oh, ouv);
    }
    SceInt64 t3 = sceKernelGetProcessTimeWide();
    sceGxmEndScene(hle_gxm_ctx, NULL, NULL);
    sceGxmPadHeartbeat(&disp_surf[disp_back], disp_sync[disp_back]);
    DispData d = {disp_mem[disp_back]};
    SceInt64 t4 = sceKernelGetProcessTimeWide();
    sceGxmDisplayQueueAddEntry(disp_sync[disp_front], disp_sync[disp_back], &d);
    SceInt64 t5 = sceKernelGetProcessTimeWide();
    pt[2] += (uint64_t)(t4 - t3);
    pt[3] += (uint64_t)(t5 - t4);
    if (++pn % 300 == 0) {
        LOG("GXM present: %llu presents; per present (us): the game scene's end %llu, screen scene begin %llu, end %llu, "
            "display queue %llu\n", (unsigned long long)pn, (unsigned long long)(pt[0] / 300),
            (unsigned long long)(pt[1] / 300), (unsigned long long)(pt[2] / 300), (unsigned long long)(pt[3] / 300));
        pt[0] = pt[1] = pt[2] = pt[3] = 0;
    }
    disp_front = disp_back;
    disp_back = (disp_back + 1) % DISP_N;
}

/* ------------------------------------------------------------------ GPU mode probe (--gpuprobe N, diagnostics)
   Lane GPUMODE (2026-12-10): the Vita runs some app launches in a "slow GPU mode" (the same GPU work ~27 % slower,
   alternating per launch). This probe times small synthetic GPU and CPU workloads right after the GPU is up, each
   with its buffers in main uncached, phycont uncached and CDRAM memory, so one log line per launch says which mode the
   launch is in and which memory / unit is slow:
     fillS   16 full-screen blended layers, 8 x 8 texture (fragment rate + tile stores, no texture traffic)
     fillT*  16 full-screen blended layers sampling a 1024 x 512 RGBA8 texture ~1:1 (texture fetch from that memory)
     vtx*    one draw of 20 000 tiny triangles, vertices + indices in that memory (vertex fetch + tiling)
     scn     20 scenes of one tiny draw each (per-scene cost)
     cpyW*   CPU memcpy of 1 MB (cached source) into that memory; rd* CPU read of 1 MB of it
   Each test: median of 5 rounds (us; GPU times are sceGxmFinish deltas from an idle GPU). */
static int probe_ready;
static SceUID probe_uid[3][2];
static void *probe_tex_mem[3], *probe_vtx_mem[3];
static SceGxmTexture probe_tex[3];
static const char *probe_mem_name[3] = {"M", "P", "C"};   /* main NC, phycont NC, CDRAM */
static const unsigned probe_mem_type[3] = {SCE_KERNEL_MEMBLOCK_TYPE_USER_MAIN_NC_RW, SCE_KERNEL_MEMBLOCK_TYPE_USER_MAIN_PHYCONT_NC_RW,
                                           SCE_KERNEL_MEMBLOCK_TYPE_USER_CDRAM_RW};
#define PROBE_TEX 1024
#define PROBE_TEXH 512
#define PROBE_TRIS 20000
#define PROBE_VTX_BYTES (1u << 20)                   /* 60 000 QuadV (960 000 B) + 2 B indices from 960 000: 1 MB + */
#define PROBE_VTX_ALLOC (2u << 20)
static int probe_alloc(void)
{
    for (int m = 0; m < 3; m++) {
        probe_tex_mem[m] = hle_gxm_mem_alloc_named(probe_mem_type[m], PROBE_TEX * PROBE_TEXH * 4, &probe_uid[m][0], "ps2rc_probe_tex");
        probe_vtx_mem[m] = hle_gxm_mem_alloc_named(probe_mem_type[m], PROBE_VTX_ALLOC, &probe_uid[m][1], "ps2rc_probe_vtx");
        if (!probe_tex_mem[m] || !probe_vtx_mem[m]) return 0;
        uint32_t *t = probe_tex_mem[m];
        for (unsigned i = 0; i < PROBE_TEX * PROBE_TEXH; i++) t[i] = 0x80000000u | (i * 2654435761u >> 8);
        sceGxmTextureInitLinear(&probe_tex[m], t, SCE_GXM_TEXTURE_FORMAT_U8U8U8U8_ABGR, PROBE_TEX, PROBE_TEXH, 0);
        QuadV *v = probe_vtx_mem[m];
        for (int i = 0; i < PROBE_TRIS; i++) {
            float x = (float)((i * 37) % 940) + 4, y = (float)((i * 53) % 530) + 4;
            v[3 * i + 0] = (QuadV){x, y, 0, 0};
            v[3 * i + 1] = (QuadV){x + 3, y, 0.01f, 0};
            v[3 * i + 2] = (QuadV){x, y + 3, 0, 0.01f};
        }
        uint16_t *ix = (uint16_t *)((uint8_t *)probe_vtx_mem[m] + 960000);
        for (int i = 0; i < 3 * PROBE_TRIS; i++) ix[i] = (uint16_t)i;
    }
    return 1;
}
static void probe_free(void)
{
    for (int m = 0; m < 3; m++) for (int k = 0; k < 2; k++) if (probe_uid[m][k] > 0) hle_gxm_mem_free(probe_uid[m][k]), probe_uid[m][k] = -1;
    probe_ready = 0;
}
static void probe_state(void)
{
    sceGxmSetDefaultRegionClipAndViewport(hle_gxm_ctx, DISP_W, DISP_H);
    sceGxmSetViewport(hle_gxm_ctx, DISP_W / 2.0f, DISP_W / 2.0f, DISP_H / 2.0f, DISP_H / 2.0f, 0.5f, 0.5f);
    sceGxmSetCullMode(hle_gxm_ctx, SCE_GXM_CULL_NONE);
    sceGxmSetFrontDepthFunc(hle_gxm_ctx, SCE_GXM_DEPTH_FUNC_ALWAYS);
    sceGxmSetFrontDepthWriteEnable(hle_gxm_ctx, SCE_GXM_DEPTH_WRITE_DISABLED);
    sceGxmSetTwoSidedEnable(hle_gxm_ctx, SCE_GXM_TWO_SIDED_DISABLED);
    sceGxmSetFrontStencilFunc(hle_gxm_ctx, SCE_GXM_STENCIL_FUNC_ALWAYS, SCE_GXM_STENCIL_OP_KEEP, SCE_GXM_STENCIL_OP_KEEP,
                              SCE_GXM_STENCIL_OP_KEEP, 0xFF, 0xFF);
    sceGxmSetVertexProgram(hle_gxm_ctx, blit_vp);
}
static void probe_draw(const SceGxmTexture *t, const SceGxmFragmentProgram *fp, const void *vtx, const uint16_t *ix, unsigned n,
                       SceGxmPrimitiveType prim)
{
    sceGxmSetFragmentProgram(hle_gxm_ctx, fp);
    void *ub;
    sceGxmReserveVertexDefaultUniformBuffer(hle_gxm_ctx, &ub);
    float scr[2] = {2.0f / DISP_W, 2.0f / DISP_H};
    sceGxmSetUniformDataF(ub, blit_u_scr, 0, 2, scr);
    sceGxmSetFragmentTexture(hle_gxm_ctx, sceGxmProgramParameterGetResourceIndex(blit_u_tex), t);
    sceGxmSetVertexStream(hle_gxm_ctx, 0, vtx);
    sceGxmDraw(hle_gxm_ctx, prim, SCE_GXM_INDEX_FORMAT_U16, ix, n);
}
/* one GPU test, us from an idle GPU to idle again. kind: 0 fillS, 1 fillT (mem m), 2 vtx (mem m), 3 scenes */
static unsigned probe_gpu(int kind, int m)
{
    static QuadV *lay;                              /* 16 layer quads (main NC, the screen's quad memory is too small) */
    static SceUID lay_uid = -1;
    if (!lay) {
        lay = hle_gxm_mem_alloc_named(SCE_KERNEL_MEMBLOCK_TYPE_USER_MAIN_NC_RW, 4096, &lay_uid, "ps2rc_probe_q");
        if (!lay) return 0;
    }
    sceGxmFinish(hle_gxm_ctx);
    SceInt64 t0 = sceKernelGetProcessTimeWide();
    int scenes = kind == 3 ? 20 : 1;
    for (int s = 0; s < scenes; s++) {
        if (sceGxmBeginScene(hle_gxm_ctx, 0, disp_rt, NULL, NULL, NULL, &disp_surf[2], &disp_ds) < 0) return 0;
        probe_state();
        if (kind == 2) probe_draw(&black_tex, blit_fp, probe_vtx_mem[m], (const uint16_t *)((uint8_t *)probe_vtx_mem[m] + 960000),
                                  3 * PROBE_TRIS, SCE_GXM_PRIMITIVE_TRIANGLES);
        else if (kind == 3) {
            QuadV *q = lay + 4 * 16;
            q[0] = (QuadV){0, 0, 0, 0}; q[1] = (QuadV){8, 0, 1, 0}; q[2] = (QuadV){0, 8, 0, 1}; q[3] = (QuadV){8, 8, 1, 1};
            probe_draw(&black_tex, blit_fp, q, quad_idx, 4, SCE_GXM_PRIMITIVE_TRIANGLE_STRIP);
        } else
            for (int l = 0; l < 16; l++) {
                QuadV *q = lay + 4 * l;
                float u0 = (float)((l * 7) % 8) * (1.0f / 128), v0 = (float)((l * 3) % 8) * (1.0f / 16);   /* (no reuse between layers) */
                float u1 = u0 + (float)DISP_W / PROBE_TEX, v1 = v0 + 1.0f;
                q[0] = (QuadV){0, 0, u0, v0}; q[1] = (QuadV){DISP_W, 0, u1, v0};
                q[2] = (QuadV){0, DISP_H, u0, v1}; q[3] = (QuadV){DISP_W, DISP_H, u1, v1};
                probe_draw(kind == 0 ? &black_tex : &probe_tex[m], blit_fp_alpha, q, quad_idx, 4, SCE_GXM_PRIMITIVE_TRIANGLE_STRIP);
            }
        sceGxmEndScene(hle_gxm_ctx, NULL, NULL);
    }
    sceGxmFinish(hle_gxm_ctx);
    return (unsigned)(sceKernelGetProcessTimeWide() - t0);
}
static unsigned probe_cpu(int kind, int m)
{
    static uint8_t *src;
    if (!src && !(src = malloc(1u << 20))) return 0;
    void *dst = probe_tex_mem[m];
    memset(src, 0x5a, 1u << 20);                     /* (hot in L2 as far as it fits, as vitabench's "hot") */
    SceInt64 t0 = sceKernelGetProcessTimeWide();
    volatile uint32_t acc = 0;
    if (kind == 0) memcpy(dst, src, 1u << 20);   /* (the texture block: 2 MB) */
    else { const uint32_t *p = dst; uint32_t a = 0; for (unsigned i = 0; i < (1u << 18); i += 8) a += p[i] + p[i + 4]; acc = a; }
    (void)acc;
    return (unsigned)(sceKernelGetProcessTimeWide() - t0);
}
static int probe_cmp(const void *a, const void *b) { unsigned x = *(const unsigned *)a, y = *(const unsigned *)b; return x < y ? -1 : x > y; }
void hle_gxm_probe(const char *why)
{
    if (!hle_gxm_ctx || !blit_vp) return;
    hle_gxm_close_scene();
    if (!probe_ready) {
        if (!probe_alloc()) { LOG("GPUPROBE %s: no memory for the probe\n", why); probe_free(); return; }
        probe_ready = 1;
        LOG("GPUPROBE blocks: tex M %08x P %08x C %08x, vtx M %08x P %08x C %08x\n", (unsigned)(uintptr_t)probe_tex_mem[0],
            (unsigned)(uintptr_t)probe_tex_mem[1], (unsigned)(uintptr_t)probe_tex_mem[2], (unsigned)(uintptr_t)probe_vtx_mem[0],
            (unsigned)(uintptr_t)probe_vtx_mem[1], (unsigned)(uintptr_t)probe_vtx_mem[2]);
    }
    enum { NT = 15, NR = 5 };
    static const char *nm[NT] = {"fillS", "fillTM", "fillTP", "fillTC", "vtxM", "vtxP", "vtxC", "scn",
                                 "cpyWM", "cpyWP", "cpyWC", "rdM", "rdP", "rdC", "fillS2"};
    unsigned r[NT][NR];
    for (int k = 0; k < NR; k++) {
        r[0][k] = probe_gpu(0, 0);
        for (int m = 0; m < 3; m++) r[1 + m][k] = probe_gpu(1, m);
        for (int m = 0; m < 3; m++) r[4 + m][k] = probe_gpu(2, m);
        r[7][k] = probe_gpu(3, 0);
        for (int m = 0; m < 3; m++) r[8 + m][k] = probe_cpu(0, m);
        for (int m = 0; m < 3; m++) r[11 + m][k] = probe_cpu(1, m);
        r[14][k] = probe_gpu(0, 0);
    }
    char line[512];
    int o = snprintf(line, sizeof line, "GPUPROBE %s (us, median of %d):", why, NR);
    for (int t = 0; t < NT; t++) {
        qsort(r[t], NR, sizeof r[t][0], probe_cmp);
        o += snprintf(line + o, sizeof line - o, " %s %u", nm[t], r[t][NR / 2]);
    }
    LOG("%s\n", line);
    (void)probe_mem_name;
}
void hle_gxm_probe_done(void) { if (probe_ready) probe_free(); }
