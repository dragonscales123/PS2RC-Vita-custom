/* hle_vita_heap.h - the newlib heap on the Vita: who holds it, and what to do when it runs low (hle_vita_heap.c).

   Every malloc / calloc / realloc / memalign / free of the program goes through the wrappers (Makefile.vita links
   with -Wl,--wrap=...). Always: a failed allocation is logged with its size and caller ("VITA heap: FAILED ..."), and
   abort() after one shows the out-of-memory screen with that caller instead of a crash dump.
   --heapacct: each live block is also charged to its caller (the return address) - "VITA heap sites:" lines at every
   VITA mem line (map loads, every 30 s) and at the end: live KB, blocks, the high-water mark per caller; plus a walk of
   the heap (free blocks, the largest one). Callers are code addresses: work/heap/heapsites.py names them from the
   ELF. Off: one well-predicted branch per call.

   Low-heap guard (any build): a pack registers droppers (caches it can rebuild) with hle_heap_dropper_add; the core
   calls hle_heap_check at safe points (every vblank, from the emulator thread) and when the heap's free bytes fall
   under the low mark, the droppers run, largest first, until the high mark is free again. */
#ifndef HLE_VITA_HEAP_H
#define HLE_VITA_HEAP_H
#include <stddef.h>
#include <stdint.h>

extern int hle_heap_acct_on;                       /* --heapacct */
void hle_heap_acct_report(const char *why);        /* the sites lines (with --heapacct; nothing otherwise) */
void hle_heap_acct_final(void);                    /* every site's high-water mark (the end of a run) */

/* the heap's free bytes now (the newlib heap's own count: fragments included) and the largest free block (a walk of
   the heap: ~10 ms; the malloc lock is held) */
size_t hle_heap_free_bytes(void);
size_t hle_heap_largest_free(unsigned *nfree);

/* droppers: fn frees what it can and returns the bytes it freed (0: nothing to give). name: for the log */
typedef size_t (*hle_heap_dropper)(void);
void hle_heap_dropper_add(const char *name, hle_heap_dropper fn);
void hle_heap_check(void);                         /* (the core: safe points, the emulator thread) */
/* 1 from the moment the heap's free bytes fall under the low mark until they are over the high mark again: caches with a
   budget (any thread) keep a smaller one meanwhile */
extern volatile int hle_heap_low;
extern volatile uint32_t hle_heap_low_events;      /* checks that found the heap low (a pack's --loudfb shows them) */
extern volatile uint32_t hle_heap_fail_count;      /* allocations that failed (malloc / calloc / memalign / realloc) */
extern unsigned hle_heap_low_kb, hle_heap_high_kb; /* --heaplow KB / --heaphigh KB (defaults 6144 / 12288) */

/* memory blocks (hle_vita_heap.c): the program's sceKernelAllocMemBlock / FreeMemBlock wrapped (names kept);
   --memmap 1: hle_vita_memmap logs the process's whole block map ("MEMMAP" lines; every "VITA mem" line calls it) */
extern int hle_vita_memmap_on;
void hle_vita_memmap(const char *why);
#endif
