/* hle_hact.h - "what is the process inside of right now", for the freeze watchdog (hle/vita/hle_vita_hitch.c).
 * HACT_ENTER(k) / HACT_LEAVE(k, t0) around a call that may block or take long (a shader compile, a file read or write, a
 * GPU wait, an eviction loop): a gauge (threads inside now), the latest entry's start, a count and the total us. A watchdog
 * that sees no frame for 500 ms prints the gauges that are up and what moved during the stall. Cost: one clock read and
 * three atomic adds per call, so only around calls that are system calls or far more costly anyway. Vita only; nothing
 * (no code) on other targets. */
#ifndef HLE_HACT_H
#define HLE_HACT_H
#include <stdint.h>

enum { HA_SHADER, HA_PATCHER, HA_TEXEVICT, HA_GXMFIN, HA_DISC, HA_MC, HA_LOG, HA_FMV, HA_OTHER, HA_N };

#ifdef __vita__
#include <psp2/kernel/processmgr.h>
extern volatile uint32_t hle_hact_gauge[HA_N];   /* threads inside now */
extern volatile uint32_t hle_hact_n[HA_N];       /* entries, ever */
extern volatile uint32_t hle_hact_us[HA_N];      /* total time inside, us (wraps at 71 minutes: only differences are read) */
extern volatile uint32_t hle_hact_since[HA_N];   /* the latest entry's start (process time us, low 32 bits) */
static inline uint32_t hle_hact_enter(int k)
{
    uint32_t t = (uint32_t)sceKernelGetProcessTimeLow();
    hle_hact_since[k] = t;
    __atomic_fetch_add(&hle_hact_gauge[k], 1, __ATOMIC_RELAXED);
    return t;
}
static inline void hle_hact_leave(int k, uint32_t t0)
{
    __atomic_fetch_add(&hle_hact_gauge[k], (uint32_t)-1, __ATOMIC_RELAXED);
    __atomic_fetch_add(&hle_hact_n[k], 1, __ATOMIC_RELAXED);
    __atomic_fetch_add(&hle_hact_us[k], (uint32_t)sceKernelGetProcessTimeLow() - t0, __ATOMIC_RELAXED);
}
#define HACT_ENTER(k) uint32_t hact_t0_##k = hle_hact_enter(k)
#define HACT_LEAVE(k) hle_hact_leave(k, hact_t0_##k)
#else
#define HACT_ENTER(k) ((void)0)
#define HACT_LEAVE(k) ((void)0)
#endif
#endif
