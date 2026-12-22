/* hle_vita_pgo.c - GCC profile-guided compilation of the Vita build: the training run's edge counts, sent to the PC.
 *
 * Only a training build does anything here: its units are compiled with
 *   -fprofile-generate -fprofile-update=single -fprofile-info-section=gcov_info -fno-profile-values
 *   -fno-profile-reorder-functions
 * (VitaSDK's libgcov has no file I/O: no constructors, no exit dump; value / time profilers are empty stubs, hence
 * -fno-profile-values / -fno-profile-reorder-functions). GCC then puts a pointer to each unit's gcov_info in the
 * section "gcov_info"; the linker gives its bounds as __start_gcov_info / __stop_gcov_info (weak here: in every other
 * build the section is absent and the bounds are 0).
 *
 * Also each time the game is paused (hle_vita_pad.c: a player's session is closed from the LiveArea, without an end), the
 * counts so far over the last file.
 * At the run's end (hle_plat_exit, before the netlog drains) hle_vita_pgo_dump serialises every unit with libgcov's
 * __gcov_info_to_gcda into one file, VITA_DATA_DIR/pgo.bin, which --netlog sends to the PC (FILE block):
 *   "PGO1" then per unit: u32 name length, the .gcda path as compiled (the build dir's obj/gen/<unit>.gcda), u32 data
 *   length, the .gcda bytes. work/pgo/pgounpack.py writes the .gcda files; a -fprofile-use build of the same sources
 *   in the same build dir reads them.
 * Counters are plain (not atomic) increments: units run by one thread (the EE program) count exactly.
 */
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include "hle.h"

#ifndef VITA_DATA_DIR
#define VITA_DATA_DIR "ux0:data/ps2rc/" HLE_PACK_NAME
#endif

struct gcov_info;
extern const struct gcov_info *const __start_gcov_info[] __attribute__((weak));
extern const struct gcov_info *const __stop_gcov_info[] __attribute__((weak));
void __gcov_info_to_gcda(const struct gcov_info *info, void (*filename_fn)(const char *, void *),
                         void (*dump_fn)(const void *, unsigned, void *), void *(*allocate_fn)(unsigned, void *),
                         void *arg);
void hle_vita_netlog_file(const char *name);
extern int hle_vita_netlog_on;

struct pgo_out { FILE *f; long len_at; uint32_t len; int err; };

static void put32(struct pgo_out *o, uint32_t v)
{
    if (fwrite(&v, 4, 1, o->f) != 1) o->err = 1;
}
static void pgo_name(const char *name, void *arg)
{
    struct pgo_out *o = arg;
    uint32_t n = (uint32_t)strlen(name);
    put32(o, n);
    if (fwrite(name, 1, n, o->f) != n) o->err = 1;
    o->len_at = ftell(o->f);                     /* the data length, patched when the unit is done */
    o->len = 0;
    put32(o, 0);
}
static void pgo_data(const void *d, unsigned n, void *arg)
{
    struct pgo_out *o = arg;
    if (n && fwrite(d, 1, n, o->f) != n) o->err = 1;
    o->len += n;
}
static void *pgo_alloc(unsigned n, void *arg)  /* only for top-N value counters (not built: -fno-profile-values) */
{
    (void)arg;
    static uint8_t pool[1 << 16];
    static unsigned used;
    n = (n + 7u) & ~7u;
    if (used + n > sizeof pool) return NULL;
    used += n;
    return pool + used - n;
}

/* the training build's dump; 0 units = not a training build (nothing written) */
int hle_vita_pgo_dump(void)
{
    if (!__start_gcov_info || !__stop_gcov_info || &__stop_gcov_info[0] <= &__start_gcov_info[0]) return 0;
    char path[200];
    snprintf(path, sizeof path, "%s/pgo.bin", VITA_DATA_DIR);
    struct pgo_out o = { fopen(path, "wb"), 0, 0, 0 };
    if (!o.f) { LOG("PGO: cannot write %s\n", path); return -1; }
    if (fwrite("PGO1", 1, 4, o.f) != 4) o.err = 1;
    unsigned units = 0;
    uint64_t bytes = 0;
    for (const struct gcov_info *const *p = __start_gcov_info; p < __stop_gcov_info; p++) {
        if (!*p) continue;
        o.len_at = -1;
        __gcov_info_to_gcda(*p, pgo_name, pgo_data, pgo_alloc, &o);
        if (o.len_at < 0) continue;
        long end = ftell(o.f);
        fseek(o.f, o.len_at, SEEK_SET);
        put32(&o, o.len);
        fseek(o.f, end, SEEK_SET);
        units++;
        bytes += o.len;
    }
    int bad = fclose(o.f) != 0 || o.err;
    LOG("PGO: %u units, %llu bytes of .gcda data -> %s%s\n", units, (unsigned long long)bytes, path,
        bad ? " (WRITE ERROR)" : "");
    if (!bad && hle_vita_netlog_on) hle_vita_netlog_file("pgo.bin");
    return bad ? -1 : (int)units;
}
