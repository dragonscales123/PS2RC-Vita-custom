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
   the GPU (read + write); NULL when there is none */
void *hle_gxm_mem_alloc(unsigned type, size_t size, SceUID *uid);
void hle_gxm_mem_free(SceUID uid);

/* a Cg program compiled now (fragment: 1); a copy the caller keeps. NULL: the log has the compiler's messages */
SceGxmProgram *hle_gxm_compile(const char *src, int fragment, const char *what);
void hle_gxm_shader_stats(void);                  /* the shader cache's line in the log */
/* a program registered with the patcher (NULL on failure) */
SceGxmShaderPatcherId hle_gxm_register(const SceGxmProgram *p);

void hle_gxm_scene_owner(void (*close)(void));
void hle_gxm_close_scene(void);
void hle_gxm_finish(void);

/* the screen: black, then `game` (when not NULL) in the rectangle x0 y0 x1 y1 (screen pixels) with texture
   coordinates uv (u0 v0 u1 v1), then `overlay` (960x544, alpha-blended); flipped at the next vblank */
void hle_gxm_present(const SceGxmTexture *game, float x0, float y0, float x1, float y1, const float uv[4],
                     const SceGxmTexture *overlay);

#endif
