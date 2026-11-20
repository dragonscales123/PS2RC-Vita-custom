/* hle_iop_rt.h - the game's own IOP modules (translated by ps2rc/iop) hosted in the HLE run: see hle_iop_rt.c */
#ifndef HLE_IOP_RT_H
#define HLE_IOP_RT_H

#include <stdint.h>

#ifdef HLE_HAVE_IOP_RT
#include "iop_rt.h"
/* written by mk/build.sh from the pack's [build] iop_modules ("FILE.IRX={work}/iop/<sym>.c"): the disc file name of
   each translated module and its descriptor; ends with { 0, 0 } */
typedef struct { const char *file; const IopModule *mod; } HleIopModuleEntry;
extern const HleIopModuleEntry hle_iop_modules[];
#endif

void hle_iop_rt_init(void);
/* the game loads an IOP module (sceSifLoadModule): 1 = it is one of the pack's translated modules and was started
   (*result = its start routine's v0), 0 = not ours (the caller keeps its HLE answer) */
int hle_iop_rt_load(const char *path, uint32_t arglen, const char *args, int *result);
/* EE -> IOP SIF RPC to a translated module's server: 0 = answered (recv filled), -1 = no such server */
int hle_iop_rt_call(uint32_t sid, uint32_t fno, const void *send, uint32_t ssize, void *recv, uint32_t rsize);
/* EE -> IOP SIF DMA (sceSifSetDma): EE bytes [ee, ee + n) to IOP memory; 1 = copied, 0 = no IOP runtime / outside */
int hle_iop_rt_dma_to_iop(uint32_t iop_addr, uint32_t ee_addr, uint32_t n);
/* EE-side IOP heap (sceSifAllocIopHeap / sceSifFreeIopHeap) in the IOP runtime's memory: 0 / -1 = no runtime */
uint32_t hle_iop_rt_heap_alloc(uint32_t size);
int hle_iop_rt_heap_free(uint32_t addr);
void hle_iop_rt_due(void);               /* x_iopcore1: the scheduler event hle_sched_iop_due set */
void hle_sched_iop_due(uint64_t vt);     /* (hle_sched.c) the IOP runtime's event at game time vt (~0 = none) */
void hle_iop_rt_vblank(void);            /* EE vertical blank: IOP time, timers, vblank waiters, run */
void hle_iop_rt_report(void);

#endif
