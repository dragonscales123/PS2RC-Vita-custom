/* hle_vita_heap.c - the newlib heap on the Vita: the allocation wrappers, --heapacct (live bytes per caller), the
   heap walk and the low-heap guard. See hle_vita_heap.h. */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <malloc.h>
#include <reent.h>
#include <psp2/kernel/sysmem.h>
#include <psp2/kernel/processmgr.h>
#include "hle.h"
#include "hle_vita_heap.h"
#include "hle_fast.h"
#include "hle_vita_gxm.h"

void *__real_malloc(size_t n);
void *__real_calloc(size_t k, size_t n);
void *__real_realloc(void *p, size_t n);
void *__real_memalign(size_t a, size_t n);
void __real_free(void *p);
void __real_abort(void) __attribute__((noreturn));
extern int _newlib_heap_size_user;

int hle_heap_acct_on;
unsigned hle_heap_low_kb = 6144, hle_heap_high_kb = 12288;
volatile int hle_heap_low;
volatile uint32_t hle_heap_low_events;             /* the guard's checks below --heaplow (every 8th vblank while low) */

/* ------------------------------------------------------------------ failures (always) */
static volatile uint32_t fail_site, fail_bytes;
volatile uint32_t hle_heap_fail_count;             /* (a pack's --loudfb banner shows it moving) */
static void failed(uint32_t site, size_t n, const char *what)
{
    fail_site = site, fail_bytes = (uint32_t)n, hle_heap_fail_count++;
    if (hle_heap_fail_count <= 20) {                        /* (LOG formats into a static buffer: no heap) */
        struct mallinfo mi = mallinfo();
        LOG("VITA heap: FAILED %s of %u bytes, caller %08x; heap %u KB in use, %u KB free inside\n", what, (unsigned)n,
            (unsigned)site, (unsigned)(mi.uordblks >> 10), (unsigned)(mi.fordblks >> 10));
    }
}
void __wrap_abort(void)
{
    if (hle_heap_fail_count) {                              /* (abort after a failed allocation: say so, not a crash dump) */
        static char what[64];
        snprintf(what, sizeof what, "heap, caller %08x", (unsigned)fail_site);
        hle_vita_mem_fatal(what, fail_bytes, 0);
    }
    __real_abort();
}

/* ------------------------------------------------------------------ --heapacct */
#define SITE_N 4096                                /* callers (power of 2) */
#define TAB_BITS 19                                /* live blocks: 512 K slots of 8 bytes = 4 MB, its own block */
#define TAB_N (1u << TAB_BITS)
typedef struct { uint32_t addr; uint32_t n, peak_n; uint64_t live, peak; } Site;
static Site sites[SITE_N];
static unsigned nsites, site_full;
typedef struct { uint32_t p; uint32_t site; } Slot;  /* p 0: empty */
static Slot *tab;
static unsigned tab_used, tab_full_drops;
static uint64_t acct_live, acct_peak;
static volatile int acct_busy;
static void lk(void) { while (__atomic_test_and_set(&acct_busy, __ATOMIC_ACQUIRE)) __asm__ volatile("yield"); }
static void ulk(void) { __atomic_clear(&acct_busy, __ATOMIC_RELEASE); }
static inline uint32_t hp(uint32_t p) { return (p >> 3) * 2654435761u; }

static unsigned site_of(uint32_t addr)            /* (locked) */
{
    unsigned h = (addr * 2654435761u) >> 20 & (SITE_N - 1);
    for (unsigned k = 0; k < SITE_N; k++, h = (h + 1) & (SITE_N - 1)) {
        if (sites[h].addr == addr) return h;
        if (!sites[h].addr) {
            if (nsites >= SITE_N * 3 / 4) { site_full++; return 0; }   /* (slot 0: "the rest") */
            sites[h].addr = addr; nsites++;
            return h;
        }
    }
    return 0;
}
static void acct_add(void *ptr, uint32_t addr)
{
    if (!ptr || !tab) return;
    uint32_t p = (uint32_t)(uintptr_t)ptr;
    size_t n = malloc_usable_size(ptr);
    lk();
    if (tab_used >= TAB_N * 7 / 8) { tab_full_drops++; ulk(); return; }
    unsigned s = site_of(addr);
    uint32_t h = hp(p) >> (32 - TAB_BITS);
    while (tab[h].p) h = (h + 1) & (TAB_N - 1);
    tab[h].p = p, tab[h].site = s;
    tab_used++;
    Site *S = &sites[s];
    S->live += n, S->n++;
    if (S->live > S->peak) S->peak = S->live;
    if (S->n > S->peak_n) S->peak_n = S->n;
    acct_live += n;
    if (acct_live > acct_peak) acct_peak = acct_live;
    ulk();
}
static void acct_del(void *ptr)
{
    if (!ptr || !tab) return;
    uint32_t p = (uint32_t)(uintptr_t)ptr;
    size_t n = malloc_usable_size(ptr);
    lk();
    uint32_t i = hp(p) >> (32 - TAB_BITS);
    while (tab[i].p && tab[i].p != p) i = (i + 1) & (TAB_N - 1);
    if (tab[i].p == p) {
        Site *S = &sites[tab[i].site];
        S->live -= n, S->n--;
        acct_live -= n;
        tab_used--;
        tab[i].p = 0;                              /* (linear probing, backward-shift delete: no tombstones) */
        for (uint32_t j = (i + 1) & (TAB_N - 1); tab[j].p; j = (j + 1) & (TAB_N - 1)) {
            uint32_t k = hp(tab[j].p) >> (32 - TAB_BITS);
            if (((j - k) & (TAB_N - 1)) >= ((j - i) & (TAB_N - 1))) {   /* (j's home is at or before the hole) */
                tab[i] = tab[j], tab[j].p = 0, i = j;
            }
        }
    }
    ulk();
}
void hle_heap_acct_begin(void)
{
    if (tab) return;
    SceUID id = sceKernelAllocMemBlock("ps2rc_heapacct", SCE_KERNEL_MEMBLOCK_TYPE_USER_RW, TAB_N * sizeof(Slot), NULL);
    void *b = NULL;
    if (id < 0 || sceKernelGetMemBlockBase(id, &b) < 0 || !b) {
        LOG("VITA heap: --heapacct: no %u KB block for the table (%08x): off\n", (unsigned)(TAB_N * sizeof(Slot) >> 10),
            (unsigned)id);
        return;
    }
    memset(b, 0, TAB_N * sizeof(Slot));
    tab = b;
    hle_heap_acct_on = 1;
    LOG("VITA heap: --heapacct: live blocks charged to their callers (table %u KB of main memory, outside the heap; "
        "hle_heap_acct_begin at %p: the load offset for heapsites.py)\n", (unsigned)(TAB_N * sizeof(Slot) >> 10),
        (void *)hle_heap_acct_begin);
}

#define RA() ((uint32_t)(uintptr_t)__builtin_return_address(0))
void *__wrap_malloc(size_t n)
{
    void *p = __real_malloc(n);
    if (__builtin_expect(!p, 0) && n) failed(RA(), n, "malloc");
    if (__builtin_expect(hle_heap_acct_on, 0)) acct_add(p, RA());
    return p;
}
void *__wrap_calloc(size_t k, size_t n)
{
    void *p = __real_calloc(k, n);
    if (__builtin_expect(!p, 0) && k && n) failed(RA(), k * n, "calloc");
    if (__builtin_expect(hle_heap_acct_on, 0)) acct_add(p, RA());
    return p;
}
void *__wrap_memalign(size_t a, size_t n)
{
    void *p = __real_memalign(a, n);
    if (__builtin_expect(!p, 0) && n) failed(RA(), n, "memalign");
    if (__builtin_expect(hle_heap_acct_on, 0)) acct_add(p, RA());
    return p;
}
void *__wrap_realloc(void *o, size_t n)
{
    if (__builtin_expect(hle_heap_acct_on, 0) && o) acct_del(o);
    void *p = __real_realloc(o, n);
    if (__builtin_expect(!p, 0) && n) {
        failed(RA(), n, "realloc");
        if (hle_heap_acct_on && o) acct_add(o, RA());   /* (the old block stays) */
        return p;
    }
    if (__builtin_expect(hle_heap_acct_on, 0)) acct_add(p, RA());
    return p;
}
void __wrap_free(void *p)
{
    if (__builtin_expect(hle_heap_acct_on, 0) && p) acct_del(p);
    __real_free(p);
}

/* ------------------------------------------------------------------ the heap walk (newlib's mallocr, contiguous) */
extern char *__malloc_sbrk_base;
extern void *__malloc_av_[];                       /* bins: [2] = the top chunk */
void __malloc_lock(struct _reent *);
void __malloc_unlock(struct _reent *);
size_t hle_heap_free_bytes(void)                   /* free inside the arena + the part never taken from the block */
{
    struct mallinfo mi = mallinfo();
    size_t rest = (size_t)_newlib_heap_size_user > mi.arena ? (size_t)_newlib_heap_size_user - mi.arena : 0;
    return mi.fordblks + rest;
}
size_t hle_heap_largest_free(unsigned *nfree)
{
    size_t big = 0;
    unsigned nf = 0;
    __malloc_lock(_REENT);
    uint8_t *base = (uint8_t *)__malloc_sbrk_base, *top = (uint8_t *)__malloc_av_[2];
    if (base && base != (uint8_t *)-1 && top > base) {
        uint8_t *c = (uint8_t *)(((uintptr_t)base + 7) & ~(uintptr_t)7);
        uint8_t *end = base + _newlib_heap_size_user;
        while (c < top && c >= base) {
            size_t sz = ((uint32_t *)c)[1] & ~(size_t)3;
            if (sz < 16 || c + sz > end) break;    /* (not a chunk: the walk stops) */
            uint8_t *nx = c + sz;
            int inuse = nx <= top ? (((uint32_t *)nx)[1] & 1) : 1;
            if (!inuse) { nf++; if (sz > big) big = sz; }
            c = nx;
        }
        size_t tsz = ((uint32_t *)top)[1] & ~(size_t)3;
        uint8_t *brk_end = (uint8_t *)top + tsz;   /* (the top chunk grows into the block's unused rest) */
        if (end > brk_end) tsz += (size_t)(end - brk_end);
        if (tsz > big) big = tsz;
        nf++;
    }
    __malloc_unlock(_REENT);
    if (nfree) *nfree = nf;
    return big;
}

/* ------------------------------------------------------------------ reports */
static int cmp_live(const void *a, const void *b)
{
    const Site *x = &sites[*(const uint16_t *)a], *y = &sites[*(const uint16_t *)b];
    return x->live < y->live ? 1 : x->live > y->live ? -1 : 0;
}
static int cmp_peak(const void *a, const void *b)
{
    const Site *x = &sites[*(const uint16_t *)a], *y = &sites[*(const uint16_t *)b];
    return x->peak < y->peak ? 1 : x->peak > y->peak ? -1 : 0;
}
static uint16_t order[SITE_N];
static void report(const char *why, int peak)
{
    unsigned nf = 0;
    size_t big = hle_heap_largest_free(&nf);
    lk();
    unsigned n = 0;
    for (unsigned i = 0; i < SITE_N; i++) if (sites[i].addr || i == 0) order[n++] = (uint16_t)i;
    qsort(order, n, sizeof order[0], peak ? cmp_peak : cmp_live);
    static char line[1024];
    unsigned o = (unsigned)snprintf(line, sizeof line, "VITA heap sites: %s: tracked %u KB live (peak %u KB) in %u "
        "blocks, %u callers%s%s; free blocks %u, largest %u KB:", why, (unsigned)(acct_live >> 10),
        (unsigned)(acct_peak >> 10), tab_used, nsites, tab_full_drops ? " (TABLE FULL: some blocks not tracked)" : "",
        site_full ? " (SITE TABLE FULL)" : "", nf, (unsigned)(big >> 10));
    unsigned shown = 0;
    for (unsigned i = 0; i < n; i++) {
        Site *S = &sites[order[i]];
        uint64_t v = peak ? S->peak : S->live;
        if (v < (peak ? 16u << 10 : 64u << 10)) break;
        if (o > sizeof line - 64) { line[o++] = '\n'; line[o] = 0; LOG("%s", line); o = (unsigned)snprintf(line, sizeof line, "VITA heap sites: ..."); }
        o += (unsigned)snprintf(line + o, sizeof line - o, " %08x=%u/%u", (unsigned)S->addr,
                                (unsigned)(S->live >> 10), (unsigned)(S->peak >> 10));
        if (S->n > 1 || S->peak_n > 1) o += (unsigned)snprintf(line + o, sizeof line - o, "x%u", (unsigned)S->peak_n);
        shown++;
    }
    ulk();
    LOG("%s (caller=live KB/peak KB[xmost blocks])\n", line);
}
void hle_heap_acct_report(const char *why) { if (hle_heap_acct_on && tab) report(why, 0); }
void hle_heap_acct_final(void) { if (hle_heap_acct_on && tab) report("end, by peak", 1); }

/* ------------------------------------------------------------------ the low-heap guard */
#define MAXD 16
static struct { const char *name; hle_heap_dropper fn; } drops[MAXD];
static int ndrops;
void hle_heap_dropper_add(const char *name, hle_heap_dropper fn)
{
    if (ndrops < MAXD) drops[ndrops].name = name, drops[ndrops].fn = fn, ndrops++;
}
void hle_heap_check(void)
{
    static unsigned tick, mask;
    if (!mask) {                                   /* (x_heapchk N, a power of 2: every Nth vblank; default 8) */
        int p = hle_x_opt("heapchk", 8);
        mask = p >= 1 && p <= 4096 && !(p & (p - 1)) ? (unsigned)p - 1u : 7u;
        if (mask != 7u) LOG("VITA heap: low-heap guard every %u vblanks (x_heapchk)\n", mask + 1u);
        mask |= 0x80000000u;                       /* (set) */
    }
    if (++tick & mask & 0x7FFFFFFFu) return;       /* (every 8th vblank: mallinfo walks the bins) */
    size_t fr = hle_heap_free_bytes();
    if (hle_heap_low && fr >= (size_t)hle_heap_high_kb << 10) {
        hle_heap_low = 0;
        LOG("VITA heap: low-heap guard: %u KB free again: caches may grow\n", (unsigned)(fr >> 10));
    }
    if (fr >= (size_t)hle_heap_low_kb << 10) return;
    if (!hle_heap_low) hle_heap_low = 1;
    size_t got = 0;
    for (int i = 0; i < ndrops && fr + got < (size_t)hle_heap_high_kb << 10; i++) {
        size_t g = drops[i].fn();
        if (g && hle_heap_low_events < 50) LOG("VITA heap: low (%u KB free): %s dropped %u KB\n", (unsigned)(fr >> 10), drops[i].name,
                                  (unsigned)(g >> 10));
        got += g;
    }
    if (hle_heap_low_events++ < 50) {
        unsigned nf = 0;
        size_t big = hle_heap_largest_free(&nf);
        LOG("VITA heap: low-heap guard: %u KB free before, %u KB after (%u KB dropped); largest free block %u KB\n",
            (unsigned)(fr >> 10), (unsigned)(hle_heap_free_bytes() >> 10), (unsigned)(got >> 10), (unsigned)(big >> 10));
    }
}

/* ------------------------------------------------------------------ memory blocks: names (always) and --memmap */
/* Every sceKernelAllocMemBlock / sceKernelFreeMemBlock of the program goes through these wrappers (Makefile.vita:
   -Wl,--wrap): the live blocks' names, sizes and types are kept in a small table (a few hundred blocks; a spin lock,
   blocks are rare). --memmap 1: every "VITA mem" line is followed by the process's whole block map - a walk of the user
   address space with sceKernelGetMemBlockInfoByAddr, which also finds the blocks of the system's libraries (the GPU
   driver's, sceAvPlayer's, thread stacks, the ELF's segments) - each block of 64 KB or more named from the table where
   it is ours, the rest summed per type, and the totals per type. Diagnostic: the walk takes tens of ms. */
SceUID __real_sceKernelAllocMemBlock(const char *name, SceKernelMemBlockType type, SceSize size,
                                     SceKernelAllocMemBlockOpt *opt);
int __real_sceKernelFreeMemBlock(SceUID uid);
#define MB_N 512
typedef struct { SceUID uid; uint32_t base, size, type; char name[24]; } MbRec;
static MbRec mb_tab[MB_N];
static unsigned mb_lost;                           /* (table full: not named) */
static volatile int mb_spin;
int hle_vita_memmap_on;                            /* --memmap */
static void mb_lock(void) { while (__atomic_test_and_set(&mb_spin, __ATOMIC_ACQUIRE)) ; }
static void mb_unlock(void) { __atomic_clear(&mb_spin, __ATOMIC_RELEASE); }
SceUID __wrap_sceKernelAllocMemBlock(const char *name, SceKernelMemBlockType type, SceSize size,
                                     SceKernelAllocMemBlockOpt *opt)
{
    SceUID u = __real_sceKernelAllocMemBlock(name, type, size, opt);
    if (u < 0) return u;
    void *base = NULL;
    sceKernelGetMemBlockBase(u, &base);
    mb_lock();
    int k = -1;
    for (int i = 0; i < MB_N && k < 0; i++) if (!mb_tab[i].uid) k = i;
    if (k >= 0) {
        mb_tab[k].uid = u, mb_tab[k].base = (uint32_t)(uintptr_t)base, mb_tab[k].size = size, mb_tab[k].type = type;
        unsigned j = 0;                            /* (no stdio: newlib's heap block comes through here before main) */
        for (const char *q = name ? name : "?"; *q && j < sizeof mb_tab[k].name - 1; q++) mb_tab[k].name[j++] = *q;
        mb_tab[k].name[j] = 0;
    } else mb_lost++;
    mb_unlock();
    return u;
}
int __wrap_sceKernelFreeMemBlock(SceUID uid)
{
    mb_lock();
    for (int i = 0; i < MB_N; i++) if (mb_tab[i].uid == uid) { mb_tab[i].uid = 0; break; }
    mb_unlock();
    return __real_sceKernelFreeMemBlock(uid);
}
static const char *mb_name(uint32_t base, uint32_t size)
{
    for (int i = 0; i < MB_N; i++)
        if (mb_tab[i].uid && mb_tab[i].base < base + size && base < mb_tab[i].base + mb_tab[i].size) return mb_tab[i].name;
    return NULL;
}
static const char *mb_type(uint32_t t)
{
    switch (t) {
    case SCE_KERNEL_MEMBLOCK_TYPE_USER_RW: return "main";
    case SCE_KERNEL_MEMBLOCK_TYPE_USER_MAIN_NC_RW: return "main-nc";
    case SCE_KERNEL_MEMBLOCK_TYPE_USER_CDRAM_RW: return "cdram";
    case SCE_KERNEL_MEMBLOCK_TYPE_USER_MAIN_PHYCONT_RW: return "phycont";
    case SCE_KERNEL_MEMBLOCK_TYPE_USER_MAIN_PHYCONT_NC_RW: return "phycont-nc";
    default: return "other";
    }
}
void hle_vita_memmap(const char *why)
{
    if (!hle_vita_memmap_on) return;
    static uint32_t sum_t[8], sum_n[8], small_sz[8], small_n[8], tcode[8];
    int nt = 0;
    memset(sum_t, 0, sizeof sum_t); memset(sum_n, 0, sizeof sum_n);
    memset(small_sz, 0, sizeof small_sz); memset(small_n, 0, sizeof small_n);
    uint64_t t0 = sceKernelGetProcessTimeWide();
    unsigned probes = 0, shown = 0;
    LOG("MEMMAP %s: blocks of 64 KB and more (base, KB, type, name; ? = not ours):\n", why);
    mb_lock();
    for (uint64_t a = 0x40000000u; a < 0xE0000000u; ) {
        SceKernelMemBlockInfo bi;
        memset(&bi, 0, sizeof bi);
        bi.size = sizeof bi;
        probes++;
        if (sceKernelGetMemBlockInfoByAddr((void *)(uintptr_t)a, &bi) < 0 || !bi.mappedSize) {
            a = (a + 0x10000u) & ~(uint64_t)0xFFFFu;
            continue;
        }
        uint32_t b = (uint32_t)(uintptr_t)bi.mappedBase, s = (uint32_t)bi.mappedSize, ty = (uint32_t)bi.type;
        int k;
        for (k = 0; k < nt && tcode[k] != ty; k++) ;
        if (k == nt && nt < 8) tcode[nt++] = ty;
        if (k < 8) {
            sum_t[k] += s, sum_n[k]++;
            if (s < 0x10000u) small_sz[k] += s, small_n[k]++;
        }
        if (s >= 0x10000u) {
            const char *nm = mb_name(b, s);
            LOG("MEMMAP  %08x %7u KB %-10s %08x %s\n", (unsigned)b, (unsigned)(s >> 10), mb_type(ty), (unsigned)ty,
                nm ? nm : "?");
            shown++;
        }
        uint64_t nx = (uint64_t)b + s;
        a = nx > a ? (nx + 0xFFFu) & ~(uint64_t)0xFFFu : a + 0x1000u;
    }
    mb_unlock();
    for (int k = 0; k < nt; k++)
        LOG("MEMMAP %s: type %-10s %08x: %u blocks, %u KB (under 64 KB: %u blocks, %u KB)\n", why, mb_type(tcode[k]),
            (unsigned)tcode[k], (unsigned)sum_n[k], (unsigned)(sum_t[k] >> 10), (unsigned)small_n[k],
            (unsigned)(small_sz[k] >> 10));
    LOG("MEMMAP %s: %u blocks shown, %u probes, %llu ms; unnamed (table full) %u\n", why, shown, probes,
        (unsigned long long)((sceKernelGetProcessTimeWide() - t0) / 1000), mb_lost);
}
