/* hle_life.c - see hle_life.h. Plain C: compiled into every target, used by the Vita platform (hle_vita_life.c) and
 * the host tests (tests/life). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "hle_life.h"

/* ------------------------------------------------------------------ a directory's entries, collected */
typedef struct {
    char (*name)[256];
    unsigned char *dir;
    unsigned n, cap;
    int overflow;
} Ents;
static void ents_add(void *ctx, const char *name, int is_dir)
{
    Ents *e = ctx;
    if (e->n == e->cap) {
        unsigned c = e->cap ? e->cap * 2 : 16;
        void *a = realloc(e->name, c * sizeof *e->name), *b = a ? realloc(e->dir, c) : NULL;
        if (a) e->name = a;
        if (!a || !b) { e->overflow = 1; return; }
        e->dir = b;
        e->cap = c;
    }
    if (strlen(name) >= sizeof e->name[0]) { e->overflow = 1; return; }
    strcpy(e->name[e->n], name);
    e->dir[e->n] = (unsigned char)(is_dir != 0);
    e->n++;
}
static void ents_free(Ents *e) { free(e->name); free(e->dir); memset(e, 0, sizeof *e); }
static int ents_get(const HleCmFs *fs, const char *dir, Ents *e)
{
    memset(e, 0, sizeof *e);
    if (fs->list(fs->u, dir, ents_add, e) != 0 || e->overflow) { ents_free(e); return -1; }
    return 0;
}

static int join(char *out, size_t n, const char *a, const char *b)
{
    int r = snprintf(out, n, "%s/%s", a, b);
    return r > 0 && (size_t)r < n ? 0 : -1;
}

/* ------------------------------------------------------------------ copy, compare, remove */
static unsigned char cbuf_a[32768], cbuf_b[32768];
static int copy_file(const HleCmFs *fs, const char *src, const char *dst, uint64_t *bytes)
{
    int a = fs->open(fs->u, src, 0);
    if (a < 0) return -1;
    int b = fs->open(fs->u, dst, 1);
    if (b < 0) { fs->close(fs->u, a); return -1; }
    int ok = 1, r;
    while ((r = fs->read(fs->u, a, cbuf_a, sizeof cbuf_a)) > 0) {
        if (fs->write(fs->u, b, cbuf_a, (uint32_t)r) != r) { ok = 0; break; }
        *bytes += (uint64_t)r;
    }
    if (r < 0) ok = 0;
    fs->close(fs->u, a);
    if (fs->close(fs->u, b) != 0) ok = 0;
    return ok ? 0 : -1;
}
int hle_card_copy_tree(const HleCmFs *fs, const char *src, const char *dst, unsigned *files, uint64_t *bytes, HleLifeLog log)
{
    Ents e;
    if (ents_get(fs, src, &e) != 0) { if (log) log("cards: cannot list %s\n", src); return -1; }
    if (fs->mkdir(fs->u, dst) != 0) { if (log) log("cards: cannot make %s\n", dst); ents_free(&e); return -1; }
    int rc = 0;
    for (unsigned i = 0; i < e.n && rc == 0; i++) {
        char s[512], t[512];
        if (join(s, sizeof s, src, e.name[i]) || join(t, sizeof t, dst, e.name[i])) { rc = -1; break; }
        if (e.dir[i]) rc = hle_card_copy_tree(fs, s, t, files, bytes, log);
        else if (copy_file(fs, s, t, bytes) == 0) (*files)++;
        else { if (log) log("cards: cannot copy %s -> %s\n", s, t); rc = -1; }
    }
    ents_free(&e);
    return rc;
}
static int same_file(const HleCmFs *fs, const char *p, const char *q)
{
    int a = fs->open(fs->u, p, 0), b = a >= 0 ? fs->open(fs->u, q, 0) : -1;
    int same = a >= 0 && b >= 0;
    while (same) {
        int ra = fs->read(fs->u, a, cbuf_a, sizeof cbuf_a), rb = ra >= 0 ? fs->read(fs->u, b, cbuf_b, (uint32_t)(ra ? ra : 1)) : -1;
        if (ra < 0 || rb < 0 || ra != rb) { same = 0; break; }
        if (!ra) break;
        if (memcmp(cbuf_a, cbuf_b, (size_t)ra)) same = 0;
    }
    if (a >= 0) fs->close(fs->u, a);
    if (b >= 0) fs->close(fs->u, b);
    return same;
}
static int find_ent(const Ents *e, const char *name)
{
    for (unsigned i = 0; i < e->n; i++)
        if (!strcmp(e->name[i], name)) return (int)i;
    return -1;
}
int hle_card_compare_tree(const HleCmFs *fs, const char *a, const char *b, HleLifeLog log)
{
    Ents ea, eb;
    if (ents_get(fs, a, &ea) != 0) return -1;
    if (ents_get(fs, b, &eb) != 0) { ents_free(&ea); return -1; }
    int rc = ea.n == eb.n ? 0 : -1;
    if (rc && log) log("cards: %s has %u entries, %s %u\n", a, ea.n, b, eb.n);
    for (unsigned i = 0; i < ea.n && rc == 0; i++) {
        int j = find_ent(&eb, ea.name[i]);
        char s[512], t[512];
        if (j < 0 || eb.dir[j] != ea.dir[i] || join(s, sizeof s, a, ea.name[i]) || join(t, sizeof t, b, ea.name[i])) {
            if (log) log("cards: %s/%s missing or of another kind in %s\n", a, ea.name[i], b);
            rc = -1;
        } else if (ea.dir[i]) rc = hle_card_compare_tree(fs, s, t, log);
        else if (!same_file(fs, s, t)) { if (log) log("cards: %s and %s differ\n", s, t); rc = -1; }
    }
    ents_free(&ea);
    ents_free(&eb);
    return rc;
}
void hle_card_remove_tree(const HleCmFs *fs, const char *path)
{
    Ents e;
    if (ents_get(fs, path, &e) == 0) {
        for (unsigned i = 0; i < e.n; i++) {
            char s[512];
            if (join(s, sizeof s, path, e.name[i])) continue;
            if (e.dir[i]) hle_card_remove_tree(fs, s);
            else fs->remove(fs->u, s);
        }
        ents_free(&e);
    }
    fs->rmdir(fs->u, path);
}

/* ------------------------------------------------------------------ the card folder */
static int mkdirs(const HleCmFs *fs, const char *path)
{
    char p[512];
    if (snprintf(p, sizeof p, "%s", path) >= (int)sizeof p) return -1;
    char *s = strchr(p, ':');
    s = s ? s + 1 : p;
    if (*s == '/') s++;
    for (;; s++) {
        if (*s == '/' || !*s) {
            char c = *s;
            *s = 0;
            if (fs->kind(fs->u, p) != 2 && fs->mkdir(fs->u, p) != 0 && fs->kind(fs->u, p) != 2) return -1;
            if (!c) break;
            *s = c;
        }
    }
    return 0;
}
int hle_card_resolve(const HleCmFs *fs, const char *saves_root, const char *data_root, const char *name, char *out,
                     size_t n, HleLifeLog log)
{
    char nw[512], old[512], tmp[512], tn[300];
    snprintf(out, n, "%s/%s", data_root, name);             /* (the fallback: as before) */
    if (!name[0] || strchr(name, '/') || strchr(name, '\\') || strchr(name, ':') || !strcmp(name, ".") || !strcmp(name, "..")) {
        if (log) log("cards: card name '%s' is not a plain folder name: the data folder's, as before\n", name);
        return HLE_CARD_DATA_FALLBACK;
    }
    snprintf(tn, sizeof tn, ".%s._ps2rc_mig", name);
    if (join(nw, sizeof nw, saves_root, name) || join(old, sizeof old, data_root, name) || join(tmp, sizeof tmp, saves_root, tn)) {
        if (log) log("cards: path too long: the data folder's card\n");
        return HLE_CARD_DATA_FALLBACK;
    }
    if (mkdirs(fs, saves_root) != 0) {
        if (log) log("cards: cannot make the saves folder %s: the data folder's card %s, as before\n", saves_root, old);
        return HLE_CARD_DATA_FALLBACK;
    }
    if (fs->kind(fs->u, tmp)) {                              /* an interrupted copy (ours): gone, the copy starts again */
        if (log) log("cards: removing an unfinished copy %s\n", tmp);
        hle_card_remove_tree(fs, tmp);
    }
    int kn = fs->kind(fs->u, nw), ko = fs->kind(fs->u, old);
    if (kn == 2) {
        if (ko == 2 && log)
            log("cards: slot 1 = %s (the saves folder); %s is not used (an older copy: left as it is)\n", nw, old);
        snprintf(out, n, "%s", nw);
        return HLE_CARD_SAVES;
    }
    if (kn != 0) {
        if (log) log("cards: %s is a file, not a folder: the data folder's card %s, as before\n", nw, old);
        return HLE_CARD_DATA_FALLBACK;
    }
    if (ko == 2) {
        unsigned files = 0;
        uint64_t bytes = 0;
        if (log) log("cards: first start with the saves folder: copying %s -> %s (the old card stays)\n", old, nw);
        int rc = hle_card_copy_tree(fs, old, tmp, &files, &bytes, log);
        if (rc == 0) rc = hle_card_compare_tree(fs, old, tmp, log);
        if (rc == 0 && fs->rename(fs->u, tmp, nw) != 0) {
            if (log) log("cards: cannot rename %s -> %s\n", tmp, nw);
            rc = -1;
        }
        if (rc == 0 && hle_card_compare_tree(fs, old, nw, log) != 0) rc = -2;
        if (rc != 0) {
            if (rc == -2) hle_card_remove_tree(fs, nw);      /* (our copy, renamed but not the same: never used) */
            if (fs->kind(fs->u, tmp)) hle_card_remove_tree(fs, tmp);
            if (log) log("cards: COPY FAILED (%u files done): this run uses %s as before; nothing was changed there\n",
                         files, old);
            return HLE_CARD_DATA_FALLBACK;
        }
        if (log) log("cards: copied and verified %u files, %llu bytes: slot 1 = %s; %s left as it is (a backup)\n", files,
                     (unsigned long long)bytes, nw, old);
        snprintf(out, n, "%s", nw);
        return HLE_CARD_MIGRATED;
    }
    if (fs->mkdir(fs->u, nw) != 0 && fs->kind(fs->u, nw) != 2) {
        if (log) log("cards: cannot make %s: the data folder's card %s\n", nw, old);
        return HLE_CARD_DATA_FALLBACK;
    }
    if (log) log("cards: slot 1 = %s (new, empty card)\n", nw);
    snprintf(out, n, "%s", nw);
    return HLE_CARD_NEW;
}

/* ------------------------------------------------------------------ power tick, resume */
int hle_life_tick_due(int mode, uint64_t now_us, uint64_t last_input_us, int movie, int paused, uint32_t grace_s)
{
    if (paused || mode <= 0) return 0;
    if (mode >= 2) return 1;
    if (movie) return 1;
    return last_input_us && now_us >= last_input_us && now_us - last_input_us < (uint64_t)grace_s * 1000000u;
}

int hle_life_gap(uint64_t d_rtc_us, uint64_t d_proc_us)
{
    if (d_proc_us > 10000000u) return 1;
    return d_rtc_us > d_proc_us + 1500000u;
}
