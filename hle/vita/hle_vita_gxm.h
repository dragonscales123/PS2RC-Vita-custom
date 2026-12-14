/* hle_vita_gxm.h - the Vita's GPU (sceGxm) as the platform layer sets it up: one context, the shader patcher, the
 * runtime Cg compiler (vitaShaRK + the system's libshacccg.suprx), GPU memory, and the screen (hle_gxm_present). A pack's
 * GPU back-end draws with the same context between two presents.
 *
 * Scenes: one at a time on the context. Whoever begins one registers its closer (hle_gxm_scene_owner); anyone about to
 * begin another scene, or to wait for the GPU, calls hle_gxm_close_scene first.
 * Sync: hle_gxm_finish closes the open scene and waits until the GPU is idle; hle_gxm_epoch counts those waits, so
 * memory last used by the GPU in an earlier epoch is free for the CPU to write or reuse. */
#ifndef HLE_VITA_GXM_H
#define HLE_VITA_GXM_H

#include <stddef.h>
#include <stdint.h>
#include <psp2/gxm.h>
#include <psp2/kernel/sysmem.h>

extern SceGxmContext *hle_gxm_ctx;
extern SceGxmShaderPatcher *hle_gxm_patcher;
extern uint32_t hle_gxm_epoch;

int hle_gxm_init(void);                            /* 0: no GPU (the log says why) */

/* GPU memory: a memory block of that type (SCE_KERNEL_MEMBLOCK_TYPE_USER_CDRAM_RW, ..._USER_MAIN_NC_RW), mapped for
   the GPU (read + write); NULL when there is none. Every failure is logged ("VITA mem: ALLOCATION FAILED", with the
   name, the size and what is free); _named gives the block its name in that line */
void *hle_gxm_mem_alloc(unsigned type, size_t size, SceUID *uid);
void *hle_gxm_mem_alloc_named(unsigned type, size_t size, SceUID *uid, const char *name);
void hle_gxm_mem_free(SceUID uid);

/* the system's memory outside the newlib heap (main = USER_RW / USER_MAIN_NC blocks, thread stacks, sceGxm's own
   render-target memory; CDRAM; phycont), hle_vita.c:
   hle_vita_mem_log: one "VITA mem: <why>: free KB main .., CDRAM .., phycont ..; lowest main ..; newlib heap .." line;
   hle_vita_mem_fatal: an allocation the caller cannot do without failed: the log line, the netlog flushed, a red
   screen and the end (any thread; no heap needed). err: the system's error code (0: none) */
void hle_vita_mem_log(const char *why);
void hle_vita_mem_fatal(const char *what, size_t bytes, int err) __attribute__((noreturn));
unsigned hle_vita_free_main_kb(void);             /* now (a system call); also keeps the lowest seen */

/* a Cg program compiled now (fragment: 1); a copy the caller keeps. NULL: the log has the compiler's messages */
SceGxmProgram *hle_gxm_compile(const char *src, int fragment, const char *what);
void hle_gxm_shader_stats(void);                  /* the shader cache's line in the log */
/* the same program without waiting for the compiler: from a cache when one holds it, else compiled on a low-priority
   background thread (hle_gxm_bg_prio / _mask / _stack_kb, read when the thread starts) - NULL with *pending = 1 until
   a later call with the same source takes the result (a failure: NULL, *pending 0). The caller draws without it meanwhile.
   hle_gxm_compile_busy: background compiles queued or running */
SceGxmProgram *hle_gxm_compile_async(const char *src, int fragment, const char *what, int *pending);
int hle_gxm_compile_busy(void);
extern int hle_gxm_bg_prio, hle_gxm_bg_mask, hle_gxm_bg_stack_kb, hle_gxm_bg_nocache, hle_gxm_bg_save;
/* a pack's warm-up tool run (--shcwarm): src compiled into the card's cache unless a cache holds it; the program is
   not registered nor kept. 1 compiled, 0 already cached, -1 failed */
int hle_gxm_warm(const char *src, int fragment, const char *what);
/* a pack's first-start warm-up (recipe): 1 when a cache (app0:shaders.pak, app0:shaders/, the card's cache) holds the
   program of src, 0 when not - no program read, no compile (the pack's index, else a stat of the file); the programs
   compiled so far in this run (any path: in place, background, warm-up) */
int hle_gxm_have(const char *src, int fragment);
unsigned hle_gxm_compiled_n(void);
/* the first-start screen (hle_vita.c): line1 / line2 shown in the status text (NULL leaves a line, "" clears it) and the
   screen presented now, without a game picture (before the game runs: nothing else presents). 1 when START is held */
int hle_vita_boot_text(const char *line1, const char *line2);
/* a program registered with the patcher (NULL on failure) */
SceGxmShaderPatcherId hle_gxm_register(const SceGxmProgram *p);
/* the shader patcher's fixed heaps (KB). Every program made with the patcher lives there until released; full heaps make
   sceGxmShaderPatcherCreate*Program fail. hle_gxm_patcher_usage: their occupancy as one line of text (no newline);
   returns the fullest heap's percentage */
#define HLE_GXM_PATCHER_BUF_KB 256
#define HLE_GXM_PATCHER_VUSSE_KB 256
#define HLE_GXM_PATCHER_FUSSE_KB 512
int hle_gxm_patcher_usage(char *buf, size_t n);

void hle_gxm_scene_owner(void (*close)(void));
void hle_gxm_close_scene(void);
void hle_gxm_finish(void);

/* the screen: black, then `game` (when not NULL) in the rectangle x0 y0 x1 y1 (screen pixels) with texture
   coordinates uv (u0 v0 u1 v1), then `overlay` (960x544, alpha-blended); flipped at the next vblank */
void hle_gxm_present(const SceGxmTexture *game, float x0, float y0, float x1, float y1, const float uv[4],
                     const SceGxmTexture *overlay);

/* --gpuprobe N (lane GPUMODE, diagnostics): synthetic GPU / CPU memory timings in one "GPUPROBE <why>" log line
   (bit 0: at boot, bit 1: at the exit). hle_gxm_probe_done frees the probe's buffers */
void hle_gxm_probe(const char *why);
void hle_gxm_probe_done(void);

#endif
