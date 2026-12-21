/* life_unit.c - host tests of hle/core/hle_life.c: the saves-folder migration (on a temp dir, POSIX file layer with
 * failure injection) and the power-tick / resume policy. Run: tests/life/life_unit.sh */
#define _GNU_SOURCE
#include <dirent.h>
#include <fcntl.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>
#include "hle_life.h"

static int fail_write_at = -1, n_writes, fail_rename, fail_read_old, corrupt_write;   /* injection */
static const char *old_tag;
static int p_kind(void *u, const char *p) { (void)u; struct stat st; if (stat(p, &st)) return 0; return S_ISDIR(st.st_mode) ? 2 : 1; }
static int p_mkdir(void *u, const char *p) { (void)u; return mkdir(p, 0755) == 0 || p_kind(u, p) == 2 ? 0 : -1; }
static int p_list(void *u, const char *d, HleCmListFn fn, void *ctx)
{
    (void)u;
    DIR *dd = opendir(d);
    if (!dd) return -1;
    struct dirent *e;
    while ((e = readdir(dd))) {
        if (!strcmp(e->d_name, ".") || !strcmp(e->d_name, "..")) continue;
        char p[1024];
        snprintf(p, sizeof p, "%s/%s", d, e->d_name);
        fn(ctx, e->d_name, p_kind(u, p) == 2);
    }
    closedir(dd);
    return 0;
}
static int rd_old[64];
static int p_open(void *u, const char *p, int w)
{
    (void)u;
    int fd = w ? open(p, O_WRONLY | O_CREAT | O_TRUNC, 0644) : open(p, O_RDONLY);
    if (fd >= 0 && fd < 64) rd_old[fd] = !w && old_tag && strstr(p, old_tag) != NULL;
    return fd;
}
static int p_read(void *u, int h, void *b, uint32_t n)
{
    (void)u;
    if (fail_read_old && h < 64 && rd_old[h]) return -1;
    return (int)read(h, b, n);
}
static int p_write(void *u, int h, const void *b, uint32_t n)
{
    (void)u;
    if (fail_write_at >= 0 && n_writes++ >= fail_write_at) return -1;
    if (corrupt_write && n) {                              /* (a silent bad write: the read-back must catch it) */
        unsigned char t[32768];
        memcpy(t, b, n < sizeof t ? n : sizeof t);
        t[0] ^= 0x40;
        corrupt_write = 0;
        return (int)write(h, t, n < sizeof t ? n : sizeof t);
    }
    return (int)write(h, b, n);
}
static int p_close(void *u, int h) { (void)u; return close(h); }
static int p_rename(void *u, const char *a, const char *b) { (void)u; if (fail_rename) return -1; return rename(a, b); }
static int p_remove(void *u, const char *p) { (void)u; return unlink(p); }
static int p_rmdir(void *u, const char *p) { (void)u; return rmdir(p); }
static const HleCmFs FS = {NULL, p_kind, p_mkdir, p_list, p_open, p_read, p_write, p_close, p_rename, p_remove, p_rmdir};

static int verbose;
static void lg(const char *fmt, ...) { if (!verbose) return; va_list ap; va_start(ap, fmt); vprintf(fmt, ap); va_end(ap); }
static int fails;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

static char root[512];
static void put(const char *rel, const char *data, size_t n)
{
    char p[1024];
    snprintf(p, sizeof p, "%s/%s", root, rel);
    FILE *f = fopen(p, "wb");
    fwrite(data, 1, n, f);
    fclose(f);
}
static void md(const char *rel) { char p[1024]; snprintf(p, sizeof p, "%s/%s", root, rel); mkdir(p, 0755); }
static int ex(const char *rel) { char p[1024]; snprintf(p, sizeof p, "%s/%s", root, rel); return p_kind(NULL, p); }
static void fresh(void)
{
    char c[1100];
    snprintf(c, sizeof c, "rm -rf '%s' && mkdir -p '%s/ux0/data/ps2rc/PACK'", root, root);
    if (system(c)) exit(2);
    fail_write_at = -1, n_writes = 0, fail_rename = 0, fail_read_old = 0, corrupt_write = 0, old_tag = NULL;
}
static void old_card(void)                               /* a card with a save (two levels, a large file, an empty file) */
{
    md("ux0/data/ps2rc/PACK/memcard_play");
    md("ux0/data/ps2rc/PACK/memcard_play/BASLUS-20963FF12");
    static char big[300000];
    for (size_t i = 0; i < sizeof big; i++) big[i] = (char)(i * 7 + 3);
    put("ux0/data/ps2rc/PACK/memcard_play/BASLUS-20963FF12/BASLUS-20963FF12", big, sizeof big);
    put("ux0/data/ps2rc/PACK/memcard_play/BASLUS-20963FF12/icon.sys", "icon", 4);
    put("ux0/data/ps2rc/PACK/memcard_play/BASLUS-20963FF12/empty", "", 0);
    put("ux0/data/ps2rc/PACK/memcard_play/_ps2rc_formatted", "", 0);
}
static int resolve(char *out, size_t n)
{
    char s[600], d[600];
    snprintf(s, sizeof s, "%s/ux0/data/ps2rc-saves/PACK", root);
    snprintf(d, sizeof d, "%s/ux0/data/ps2rc/PACK", root);
    return hle_card_resolve(&FS, s, d, "memcard_play", out, n, lg);
}
static int old_intact(void)
{
    char a[600], b[600];
    snprintf(a, sizeof a, "%s/ux0/data/ps2rc/PACK/memcard_play", root);
    snprintf(b, sizeof b, "%s/ref", root);
    return hle_card_compare_tree(&FS, a, b, lg) == 0;
}
static void ref_copy(void)
{
    char c[1300];
    snprintf(c, sizeof c, "rm -rf '%s/ref' && cp -a '%s/ux0/data/ps2rc/PACK/memcard_play' '%s/ref'", root, root, root);
    if (system(c)) exit(2);
}

int main(int argc, char **argv)
{
    verbose = argc > 2;
    snprintf(root, sizeof root, "%s", argc > 1 ? argv[1] : "/tmp/life_unit");
    char out[600];
    /* 1. no card anywhere: a new empty card in the saves folder */
    fresh();
    CHECK(resolve(out, sizeof out) == HLE_CARD_NEW, "new: result");
    CHECK(ex("ux0/data/ps2rc-saves/PACK/memcard_play") == 2, "new: folder made");
    CHECK(strstr(out, "ps2rc-saves/PACK/memcard_play") != NULL, "new: out %s", out);
    /* 2. the old card only: copied, verified, old intact; then the second start uses the saves folder */
    fresh(); old_card(); ref_copy();
    CHECK(resolve(out, sizeof out) == HLE_CARD_MIGRATED, "migrate: result");
    CHECK(strstr(out, "ps2rc-saves/PACK/memcard_play") != NULL, "migrate: out %s", out);
    CHECK(old_intact(), "migrate: old card changed");
    { char b[600]; snprintf(b, sizeof b, "%s/ref", root); CHECK(hle_card_compare_tree(&FS, out, b, lg) == 0, "migrate: copy differs"); }
    CHECK(!ex("ux0/data/ps2rc-saves/PACK/.memcard_play._ps2rc_mig"), "migrate: temp left");
    CHECK(resolve(out, sizeof out) == HLE_CARD_SAVES, "second start: result");
    CHECK(old_intact(), "second start: old card changed");
    /* 3. both: the saves folder's wins, even when the data folder's differs; the old one untouched */
    put("ux0/data/ps2rc-saves/PACK/memcard_play/BASLUS-20963FF12/icon.sys", "NEWER", 5);
    CHECK(resolve(out, sizeof out) == HLE_CARD_SAVES, "both: result");
    CHECK(old_intact(), "both: old card changed");
    /* 4. an interrupted copy left behind: removed, the copy made again */
    fresh(); old_card(); ref_copy();
    md("ux0/data/ps2rc-saves"); md("ux0/data/ps2rc-saves/PACK"); md("ux0/data/ps2rc-saves/PACK/.memcard_play._ps2rc_mig");
    put("ux0/data/ps2rc-saves/PACK/.memcard_play._ps2rc_mig/junk", "x", 1);
    CHECK(resolve(out, sizeof out) == HLE_CARD_MIGRATED, "leftover: result");
    CHECK(!ex("ux0/data/ps2rc-saves/PACK/.memcard_play._ps2rc_mig"), "leftover: temp left");
    CHECK(!ex("ux0/data/ps2rc-saves/PACK/memcard_play/junk"), "leftover: junk copied");
    CHECK(old_intact(), "leftover: old card changed");
    /* 5. a write fails mid-copy (card full): the run uses the old card, nothing left in the saves folder */
    for (int at = 0; at < 12; at++) {
        fresh(); old_card(); ref_copy();
        fail_write_at = at;
        int r = resolve(out, sizeof out);
        fail_write_at = -1;
        if (r == HLE_CARD_MIGRATED) continue;              /* (fewer writes than at: the copy finished) */
        CHECK(r == HLE_CARD_DATA_FALLBACK, "write fail %d: result %d", at, r);
        CHECK(strstr(out, "ps2rc/PACK/memcard_play") != NULL, "write fail %d: out %s", at, out);
        CHECK(!ex("ux0/data/ps2rc-saves/PACK/memcard_play"), "write fail %d: a card left in saves", at);
        CHECK(!ex("ux0/data/ps2rc-saves/PACK/.memcard_play._ps2rc_mig"), "write fail %d: temp left", at);
        CHECK(old_intact(), "write fail %d: old card changed", at);
        /* the next start (the card has room again) migrates */
        CHECK(resolve(out, sizeof out) == HLE_CARD_MIGRATED, "write fail %d: retry", at);
    }
    /* 6. the rename fails: fallback, temp removed */
    fresh(); old_card(); ref_copy();
    fail_rename = 1;
    CHECK(resolve(out, sizeof out) == HLE_CARD_DATA_FALLBACK, "rename fail: result");
    CHECK(!ex("ux0/data/ps2rc-saves/PACK/.memcard_play._ps2rc_mig") && !ex("ux0/data/ps2rc-saves/PACK/memcard_play"), "rename fail: left");
    CHECK(old_intact(), "rename fail: old changed");
    /* 7. the old card cannot be read: fallback (the game then reports what it reports today) */
    fresh(); old_card(); ref_copy();
    old_tag = "/ps2rc/PACK/"; fail_read_old = 1;
    CHECK(resolve(out, sizeof out) == HLE_CARD_DATA_FALLBACK, "read fail: result");
    fail_read_old = 0;
    CHECK(old_intact(), "read fail: old changed");
    /* 7b. a write that reports success but stored other bytes: the verification refuses the copy */
    fresh(); old_card(); ref_copy();
    corrupt_write = 1;
    CHECK(resolve(out, sizeof out) == HLE_CARD_DATA_FALLBACK, "corrupt write: result");
    CHECK(!ex("ux0/data/ps2rc-saves/PACK/memcard_play") && !ex("ux0/data/ps2rc-saves/PACK/.memcard_play._ps2rc_mig"), "corrupt write: left");
    CHECK(old_intact(), "corrupt write: old changed");
    /* 8. names that are not plain folder names: the data folder's, as before */
    {
        char s[600], d[600];
        snprintf(s, sizeof s, "%s/ux0/data/ps2rc-saves/PACK", root);
        snprintf(d, sizeof d, "%s/ux0/data/ps2rc/PACK", root);
        const char *bad[] = {"", "..", "a/b", "ux0:x"};
        for (int k = 0; k < 4; k++) CHECK(hle_card_resolve(&FS, s, d, bad[k], out, sizeof out, lg) == HLE_CARD_DATA_FALLBACK, "bad name %s", bad[k]);
    }
    /* 9. a file where the card folder should be: fallback, the file untouched */
    fresh(); old_card(); md("ux0/data/ps2rc-saves"); md("ux0/data/ps2rc-saves/PACK");
    put("ux0/data/ps2rc-saves/PACK/memcard_play", "f", 1);
    CHECK(resolve(out, sizeof out) == HLE_CARD_DATA_FALLBACK && ex("ux0/data/ps2rc-saves/PACK/memcard_play") == 1, "file in the way");
    /* 10. power tick policy */
    const uint64_t S = 1000000;
    CHECK(hle_life_tick_due(2, 100 * S, 0, 0, 0, 300) == 1, "tick 2");
    CHECK(hle_life_tick_due(2, 100 * S, 0, 0, 1, 300) == 0, "tick 2 paused");
    CHECK(hle_life_tick_due(0, 100 * S, 99 * S, 1, 0, 300) == 0, "tick 0");
    CHECK(hle_life_tick_due(1, 100 * S, 0, 0, 0, 300) == 0, "tick 1 no input yet");
    CHECK(hle_life_tick_due(1, 100 * S, 0, 1, 0, 300) == 1, "tick 1 movie");
    CHECK(hle_life_tick_due(1, 400 * S, 101 * S, 0, 0, 300) == 1, "tick 1 inside grace");
    CHECK(hle_life_tick_due(1, 401 * S, 101 * S, 0, 0, 300) == 0, "tick 1 grace over");
    CHECK(hle_life_tick_due(1, 401 * S, 101 * S, 1, 1, 300) == 0, "tick 1 movie paused");
    /* 11. resume detection */
    CHECK(hle_life_gap(66000, 66000) == 0, "gap: a normal step");
    CHECK(hle_life_gap(3000000, 2900000) == 0, "gap: a 3 s hitch");
    CHECK(hle_life_gap(600 * S, 70000) == 1, "gap: sleep, process clock stopped");
    CHECK(hle_life_gap(600 * S, 600 * S) == 1, "gap: sleep, process clock ran");
    printf("life_unit: %s (%d failures)\n", fails ? "FAILED" : "ok", fails);
    return fails != 0;
}
