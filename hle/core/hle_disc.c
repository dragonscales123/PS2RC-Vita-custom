/* hle_disc.c - the game disc as seen by the HLE runtime: the extracted disc files (host: the read-only extracted
 * directory; PSP: a copy on the memory stick) plus the ISO sector map (discmap.txt: "lsn size ISO_PATH rel/path").
 * Serves path-based opens (fileio "cdrom0:\X;1", sceCdSearchFile) and LSN-based sector reads (a streaming RPC
 * server of the pack, a game's own CD file system). Sectors 0..N-1 are the synthetic ISO9660 metadata (iso_meta.bin), read on demand.
 * Every file the run touches is recorded (hle_disc_usage_dump: the list of disc files a platform needs). */
#include <ctype.h>
#include <stdlib.h>
#include <string.h>
#include "hle.h"
#include "hle_prof.h"                          /* build 22: PZ_SCOPE zones */
#include "hle_fast.h"                          /* hle_x_opt (--discslim) */
#include <stdio.h>

typedef struct { uint32_t lsn, size; char iso[96], rel[96]; int h; uint32_t reads; uint64_t bytes; } DiscFile;
static DiscFile *files;
static int nfiles;
/* the disc lock (psp/hle_psp.c; a no-op until an asynchronous reader thread of the pack exists, absent on
   the host): the reader thread and the game thread never use the file table / the platform's open files at once */
void hle_plat_disc_lock(void) __attribute__((weak));
void hle_plat_disc_unlock(void) __attribute__((weak));
#define DLOCK() do { if (hle_plat_disc_lock) hle_plat_disc_lock(); } while (0)
#define DUNLOCK() do { if (hle_plat_disc_unlock) hle_plat_disc_unlock(); } while (0)
const char *hle_disc_dir;
static uint64_t bytes_read, sector_reads;
/* replacement files (host --disc-override ISO=PATH; the PSP stage simply holds the replacement in disc/): e.g. a
   settings file with a smaller heap size for the PSP's memory; same size, so the ISO metadata stays */
static struct { char iso[96]; char path[400]; } overrides[8];
static int noverrides;

void hle_disc_add_override(const char *iso, const char *path)
{
    if (noverrides < 8) {
        snprintf(overrides[noverrides].iso, sizeof overrides[0].iso, "%s", iso);
        snprintf(overrides[noverrides].path, sizeof overrides[0].path, "%s", path);
        noverrides++;
    }
}

static int open_entry(DiscFile *f)
{
    if (f->h >= 0) return f->h;
    char path[512];
    snprintf(path, sizeof path, "%s/%s", hle_disc_dir, f->rel);
    for (int i = 0; i < noverrides; i++)
        if (strcmp(overrides[i].iso, f->iso) == 0) {
            snprintf(path, sizeof path, "%s", overrides[i].path);
            LOG("disc: %s served from %s\n", f->iso, path);
        }
    f->h = hle_plat_open(path);
    if (f->h < 0) LOG("disc: cannot open %s\n", path);
    return f->h;
}

/* sectors 0..meta_sectors-1: synthetic ISO9660 volume descriptors / path tables / directories (iso_meta.bin) - for
   a game that parses the file system itself through sector reads */
static int meta_h = -1;
static uint32_t meta_sectors;

/* whole small text file into a malloc'ed, NUL-terminated buffer */
static char *slurp(const char *path, size_t *len)
{
    int h = hle_plat_open(path);
    if (h < 0) return NULL;
    int64_t n = hle_plat_size(h);
    if (n < 0 || n > (1 << 22)) return NULL;
    char *b = malloc((size_t)n + 1);
    if (!b || hle_plat_pread(h, 0, b, (uint32_t)n) != n) { free(b); return NULL; }
    b[n] = 0;
    if (len) *len = (size_t)n;
    return b;
}

static int whole = -1;                               /* index of the whole-image entry, -1 = none */

/* ---- slim disc image (--discslim N, x_discslim; default 0 = the plain image) -------------------------------------
   With N >= 1 the whole-image entry (discmap line "0 <size> DISC.ISO DISC.ISO") is served from DISC.SLIM beside it:
   a block image made locally from the user's own ISO (a pack tool, e.g. ff12_slim.py). Layout (little-endian):
     header 64 bytes: "PS2SLIM1", u32 header bytes, u32 block bytes, u64 image bytes, u32 blocks, u32 flags,
                      u64 index offset, u64 crc offset (0 = none)
     index: u64 per block: bits 0-39 file offset, 40-59 stored bytes, 60-63 kind
     crc (optional): u32 per block, CRC-32 of the block's image bytes (N = 2 checks every block it decodes)
   kinds: 0 ABSENT (left out: a read is a loud error, never silent zeros), 1 RAW, 2 LZ4 (block format), 3 ZERO.
   A failed part is zero filled and the read returns an error; with x_discstrict 1 (default) a failed read on the game
   thread also ends the run (hle_exit 4) after its FATAL line: a missing sector is never silently served. */
enum { SK_ABSENT, SK_RAW, SK_LZ4, SK_ZERO };
static struct {
    int on, verify, strict, h;
    uint32_t bsize, nblk;
    uint64_t isize, *idx;
    uint32_t *crc;
    uint8_t *cbuf;                                   /* one stored (compressed) block */
    uint8_t *cache[2]; uint32_t cblk[2]; int clru;   /* the last two decoded blocks */
    uint64_t absent, bad, decoded, dec_bytes, raw_bytes, hits;
    uint32_t first_absent;
} slim = { .h = -1, .cblk = { 0xFFFFFFFFu, 0xFFFFFFFFu }, .first_absent = 0xFFFFFFFFu };

static uint32_t crc32_sw(const uint8_t *p, size_t n)
{
    static uint32_t t[256];
    if (!t[1]) for (uint32_t i = 0; i < 256; i++) { uint32_t c = i; for (int k = 0; k < 8; k++) c = c & 1 ? 0xEDB88320u ^ (c >> 1) : c >> 1; t[i] = c; }
    uint32_t c = 0xFFFFFFFFu;
    while (n--) c = t[(c ^ *p++) & 255] ^ (c >> 8);
    return c ^ 0xFFFFFFFFu;
}

/* LZ4 block format decoder (bounds-checked): bytes written, -1 on a malformed block */
static int lz4_dec(const uint8_t *ip, int sn, uint8_t *dst, int dn)
{
    const uint8_t *ie = ip + sn;
    uint8_t *op = dst, *oe = dst + dn;
    for (;;) {
        if (ip >= ie) return -1;
        unsigned tok = *ip++;
        size_t lit = tok >> 4, ml;
        if (lit == 15) { unsigned b; do { if (ip >= ie) return -1; b = *ip++; lit += b; } while (b == 255); }
        if ((size_t)(ie - ip) < lit || (size_t)(oe - op) < lit) return -1;
        memcpy(op, ip, lit); op += lit; ip += lit;
        if (ip == ie) break;                                   /* the last sequence has literals only */
        if (ie - ip < 2) return -1;
        size_t off = (size_t)ip[0] | (size_t)ip[1] << 8;
        ip += 2;
        if (!off || off > (size_t)(op - dst)) return -1;
        ml = tok & 15;
        if (ml == 15) { unsigned b; do { if (ip >= ie) return -1; b = *ip++; ml += b; } while (b == 255); }
        ml += 4;
        if ((size_t)(oe - op) < ml) return -1;
        if (off == 1) { memset(op, op[-1], ml); op += ml; }
        else while (ml) { size_t c = ml < off ? ml : off; memcpy(op, op - off, c); op += c; ml -= c; }
    }
    return (int)(op - dst);
}

static int slim_open(const char *path, int verify)
{
    int h = hle_plat_open(path);
    uint8_t hd[64];
    if (h < 0) { LOG("disc: FATAL --discslim: cannot open %s\n", path); return 0; }
    if (hle_plat_pread(h, 0, hd, 64) != 64 || memcmp(hd, "PS2SLIM1", 8) != 0) { LOG("disc: FATAL --discslim: %s is not a slim image\n", path); return 0; }
    uint32_t bs, nb; uint64_t isz, io, co;
    memcpy(&bs, hd + 12, 4); memcpy(&isz, hd + 16, 8); memcpy(&nb, hd + 24, 4); memcpy(&io, hd + 32, 8); memcpy(&co, hd + 40, 8);
    if (bs < 2048 || bs > (1u << 20) || bs % 2048 || (uint64_t)nb * bs < isz) { LOG("disc: FATAL --discslim: bad header in %s\n", path); return 0; }
    slim.idx = malloc((size_t)nb * 8);
    slim.cbuf = malloc(bs + 1024);
    slim.cache[0] = malloc(bs); slim.cache[1] = malloc(bs);
    if (!slim.idx || !slim.cbuf || !slim.cache[0] || !slim.cache[1] ||
        hle_plat_pread(h, io, slim.idx, nb * 8u) != (int64_t)nb * 8) { LOG("disc: FATAL --discslim: cannot read the index of %s\n", path); return 0; }
    if (verify && co) {
        slim.crc = malloc((size_t)nb * 4);
        if (!slim.crc || hle_plat_pread(h, co, slim.crc, nb * 4u) != (int64_t)nb * 4) { free(slim.crc); slim.crc = NULL; }
    }
    uint64_t kinds[4] = { 0 }, stored = 0;
    for (uint32_t i = 0; i < nb; i++) { kinds[slim.idx[i] >> 60 & 3]++; stored += slim.idx[i] >> 40 & 0xFFFFF; }
    slim.strict = hle_x_opt("discstrict", 1); slim.h = h; slim.bsize = bs; slim.nblk = nb; slim.isize = isz; slim.on = 1; slim.verify = verify && slim.crc;
    LOG("disc: slim image %s: %llu image bytes in %u blocks of %u (raw %llu, lz4 %llu, zero %llu, ABSENT %llu), %.1f MB stored, "
        "index %u KB%s\n", path, (unsigned long long)isz, nb, bs, (unsigned long long)kinds[SK_RAW], (unsigned long long)kinds[SK_LZ4],
        (unsigned long long)kinds[SK_ZERO], (unsigned long long)kinds[SK_ABSENT], stored / 1e6, nb * 8u / 1024,
        slim.verify ? ", CRC check on" : "");
    return 1;
}

/* the decoded block b (cache), NULL on a failure (counted; the caller zero fills) */
static const uint8_t *slim_block(uint32_t b, int quiet)
{
    for (int k = 0; k < 2; k++) if (slim.cblk[k] == b) { slim.hits++; return slim.cache[k]; }
    uint64_t e = slim.idx[b];
    uint32_t n = (uint32_t)(e >> 40 & 0xFFFFF);
    int k = slim.clru; slim.clru ^= 1;
    uint8_t *out = slim.cache[k];
    slim.cblk[k] = 0xFFFFFFFFu;
    uint32_t want = slim.bsize;
    if ((uint64_t)b * slim.bsize + want > slim.isize) want = (uint32_t)(slim.isize - (uint64_t)b * slim.bsize);
    int r = -1;
    if (n <= slim.bsize + 1024 && hle_plat_pread(slim.h, e & 0xFFFFFFFFFFull, slim.cbuf, n) == (int64_t)n)
        r = lz4_dec(slim.cbuf, (int)n, out, (int)want);
    if (r == (int)want && want < slim.bsize) memset(out + want, 0, slim.bsize - want);
    if (r == (int)want && slim.verify && crc32_sw(out, want) != slim.crc[b]) r = -2;
    if (r != (int)want) {
        slim.bad++;
        if (!quiet) LOG("disc: FATAL --discslim: block %u (sectors %u-%u) does not decode (%d): the slim image is damaged\n",
                        b, b * (slim.bsize / 2048), (b + 1) * (slim.bsize / 2048) - 1, r);
        if (!quiet && slim.strict) hle_exit(4);
        return NULL;
    }
    slim.decoded++; slim.dec_bytes += want;
    slim.cblk[k] = b;
    return out;
}

/* positioned read of the image through the slim file: bytes delivered (= n unless past the image end), -1 when any
   part failed (that part zero filled) */
static int64_t slim_pread(uint64_t off, void *dst, uint32_t n, int quiet)
{
    uint8_t *o = dst;
    if (off >= slim.isize) return 0;
    if (off + n > slim.isize) n = (uint32_t)(slim.isize - off);
    int fail = 0;
    for (uint32_t done = 0; done < n;) {
        uint64_t p = off + done;
        uint32_t b = (uint32_t)(p / slim.bsize), in = (uint32_t)(p % slim.bsize), c = slim.bsize - in;
        if (c > n - done) c = n - done;
        uint64_t e = slim.idx[b];
        switch ((int)(e >> 60)) {
        case SK_RAW:
            if (hle_plat_pread(slim.h, (e & 0xFFFFFFFFFFull) + in, o + done, c) != (int64_t)c) { memset(o + done, 0, c); fail = 1; }
            else slim.raw_bytes += c;
            break;
        case SK_ZERO: memset(o + done, 0, c); break;
        case SK_LZ4: {
            const uint8_t *src = slim_block(b, quiet);
            if (src) memcpy(o + done, src + in, c); else { memset(o + done, 0, c); fail = 1; }
            break;
        }
        default:                                             /* ABSENT (or an unknown kind): never silent */
            memset(o + done, 0, c);
            fail = 1;
            if (slim.absent++ < 16 && !quiet)
                LOG("disc: FATAL --discslim: sectors %u-%u (%s) are not in the slim image (left out) - read as an error\n",
                    (uint32_t)(p / 2048), (uint32_t)((p + c - 1) / 2048), hle_disc_name_of_lsn((uint32_t)(p / 2048)));
            if (slim.first_absent == 0xFFFFFFFFu) slim.first_absent = (uint32_t)(p / 2048);
            if (!quiet && slim.strict) hle_exit(4);
            break;
        }
        done += c;
    }
    return fail ? -1 : (int64_t)n;
}

/* disc trace (host analysis: PS2RC_DISC_TRACE=<file>): one line per request "kind lsn sectors frame" (r sector read,
   q quiet sector read, f file read: the file's LSN + offset) - the read pattern a disc layout must serve */
static FILE *trace_f;
static void trace(char k, uint32_t lsn, uint32_t n) { if (trace_f) fprintf(trace_f, "%c %u %u %llu\n", k, lsn, n, (unsigned long long)hle_frame); }


static int cmp_lsn(const void *a, const void *b)
{
    const DiscFile *x = a, *y = b;
    return x->lsn < y->lsn ? -1 : x->lsn > y->lsn;
}

int hle_disc_init(const char *dir, const char *mapfile, const char *metafile)
{
    hle_disc_dir = dir;
    meta_h = hle_plat_open(metafile);
    int64_t msz = meta_h >= 0 ? hle_plat_size(meta_h) : -1;
    if (msz > 0) {
        meta_sectors = (uint32_t)(msz / 2048);
        LOG("disc: ISO9660 metadata sectors 0-%u from %s\n", meta_sectors - 1, metafile);
    } else {
        meta_h = -1;
        LOG("disc: no %s - file-system sectors will read as zeros\n", metafile);
    }
    char *text = slurp(mapfile, NULL);
    if (!text) { LOG("disc: cannot read the disc map %s\n", mapfile); return 0; }
    int cap = 512;
    files = calloc(cap, sizeof *files);
    for (char *line = text; line && *line;) {
        char *nl = strchr(line, '\n');
        if (nl) *nl = 0;
        DiscFile f;
        memset(&f, 0, sizeof f);
        f.h = -1;
        if (sscanf(line, "%u %u %95s %95s", &f.lsn, &f.size, f.iso, f.rel) == 4) {
            if (nfiles == cap) files = realloc(files, (cap *= 2) * sizeof *files);
            files[nfiles++] = f;
        }
        line = nl ? nl + 1 : NULL;
    }
    free(text);
    /* sorted by LSN for file_of_lsn; an entry at LSN 0 maps the whole image (no file starts in the system area):
       it serves every sector no file covers - a game whose data lies outside the file system */
    qsort(files, (size_t)nfiles, sizeof *files, cmp_lsn);
    whole = -1;
    for (int i = 0; i < nfiles; i++)
        if (files[i].lsn == 0) whole = i;
    LOG("disc: %d files mapped from %s, files in %s%s\n", nfiles, mapfile, dir,
        whole >= 0 ? " (with a whole-image entry)" : "");
    {
        const char *tp = getenv("PS2RC_DISC_TRACE");
        if (tp && *tp && (trace_f = fopen(tp, "w")) != NULL) setvbuf(trace_f, NULL, _IOFBF, 1 << 16);
    }
    int sl = hle_x_opt("discslim", 0);
    if (sl == 0 && whole >= 0) {                     /* auto: no whole image but a DISC.SLIM beside it -> read the slim one */
        char ip[512], sp[512], *dot;
        snprintf(ip, sizeof ip, "%s/%s", dir, files[whole].rel);
        snprintf(sp, sizeof sp, "%s", ip);
        dot = strrchr(sp, '.');
        if (dot && !strchr(dot, '/')) snprintf(dot, sizeof sp - (size_t)(dot - sp), ".SLIM");
        else snprintf(sp + strlen(sp), sizeof sp - strlen(sp), ".SLIM");
        FILE *fi = fopen(ip, "rb");                  /* (stdio: the plat layer has no close; a probe only) */
        if (fi) fclose(fi);
        else {
            FILE *fs = fopen(sp, "rb");
            if (fs) { fclose(fs); sl = 1; LOG("disc: %s missing, %s present: using the slim image (--discslim 1)\n", ip, sp); }
        }
    }
    if (sl > 0) {
        if (whole < 0) { LOG("disc: FATAL --discslim %d: the disc map has no whole-image entry\n", sl); return 0; }
        char path[512], *dot;
        snprintf(path, sizeof path, "%s/%s", dir, files[whole].rel);
        dot = strrchr(path, '.');
        if (dot && !strchr(dot, '/')) snprintf(dot, sizeof path - (size_t)(dot - path), ".SLIM");
        else snprintf(path + strlen(path), sizeof path - strlen(path), ".SLIM");
        const char *ep = getenv("PS2RC_DISC_SLIM");          /* (host tests: a slim image kept elsewhere) */
        if (ep && *ep) snprintf(path, sizeof path, "%s", ep);
        if (!slim_open(path, sl >= 2)) return 0;
        if (slim.isize != files[whole].size)
            LOG("disc: NOTE slim image size %llu, disc map says %u\n", (unsigned long long)slim.isize, files[whole].size);
        files[whole].h = slim.h;                     /* (open_entry: nothing else to open) */
    }
    return nfiles > 0;
}

/* "cdrom0:\DATA\FILE.DAT;1" -> "DATA/FILE.DAT" */
static void normalise(const char *in, char *out, size_t n)
{
    const char *p = in;
    const char *colon = strchr(p, ':');
    if (colon && colon - p < 8) p = colon + 1;
    while (*p == '\\' || *p == '/') p++;
    size_t k = 0;
    for (; *p && k + 1 < n; p++) {
        if (*p == ';') break;
        out[k++] = *p == '\\' ? '/' : (char)toupper((unsigned char)*p);
    }
    out[k] = 0;
}

static DiscFile *find_path(const char *guest_path)
{
    char key[256];
    normalise(guest_path, key, sizeof key);
    for (int i = 0; i < nfiles; i++) {
        char iso[96];
        snprintf(iso, sizeof iso, "%s", files[i].iso);
        size_t l = strlen(iso);
        if (l && iso[l - 1] == '.') iso[l - 1] = 0;
        if (strcmp(iso, key) == 0) return &files[i];
    }
    return NULL;
}

int hle_disc_lookup(const char *guest_path, uint32_t *lsn, uint32_t *size)
{
    DiscFile *f = find_path(guest_path);
    if (!f) return 0;
    *lsn = f->lsn;
    *size = f->size;
    return 1;
}

/* path-based handles: index into files[] */
static int hle_disc_open_unlocked(const char *guest_path, uint32_t *size_out)
{
    DiscFile *f = find_path(guest_path);
    if (!f || open_entry(f) < 0) return -1;
    if (size_out) *size_out = f->size;
    return (int)(f - files);
}

int hle_disc_open(const char *guest_path, uint32_t *size_out)
{
    DLOCK();
    int r = hle_disc_open_unlocked(guest_path, size_out);
    DUNLOCK();
    return r;
}

static int64_t hle_disc_read_fd_unlocked(int idx, uint64_t off, void *dst, uint32_t n)
{
    PZ_SCOPE_G(disc);
    if (idx < 0 || idx >= nfiles) return -1;
    DiscFile *f = &files[idx];
    if (open_entry(f) < 0) return -1;
    if (off >= f->size) return 0;
    if (off + n > f->size) n = (uint32_t)(f->size - off);
    int64_t r = slim.on && idx == whole ? slim_pread(off, dst, n, 0) : hle_plat_pread(f->h, off, dst, n);
    if (r > 0) {
        bytes_read += (uint64_t)r;
        f->bytes += (uint64_t)r;
    }
    f->reads++;
    return r;
}

int64_t hle_disc_read_fd(int idx, uint64_t off, void *dst, uint32_t n)
{
    DLOCK();
    if (idx >= 0 && idx < nfiles) trace('f', files[idx].lsn + (uint32_t)(off / 2048), (n + 2047) / 2048);
    int64_t r = hle_disc_read_fd_unlocked(idx, off, dst, n);
    DUNLOCK();
    return r;
}

void hle_disc_close(int idx) { (void)idx; }

static DiscFile *file_of_lsn(uint32_t lsn)
{
    int lo = 0, hi = nfiles - 1, best = -1;
    while (lo <= hi) {
        int mid = (lo + hi) / 2;
        if (files[mid].lsn <= lsn) { best = mid; lo = mid + 1; } else hi = mid - 1;
    }
    DiscFile *f = best >= 0 ? &files[best] : NULL;
    if (f) {
        uint32_t nsect = (f->size + 2047) / 2048;
        if (lsn >= f->lsn + (nsect ? nsect : 1)) f = NULL;
    }
    if (!f && whole >= 0 && lsn < (files[whole].size + 2047u) / 2048u) f = &files[whole];
    return f;
}

const char *hle_disc_name_of_lsn(uint32_t lsn)
{
    if (lsn < meta_sectors) return "<ISO9660 metadata>";
    DiscFile *f = file_of_lsn(lsn);
    return f ? f->iso : "<no file>";
}

int hle_disc_read_lsn(uint32_t lsn, uint32_t nsect, void *dst)
{
    DLOCK();
    trace('r', lsn, nsect);
    uint8_t *out = dst;
    int ok = 0;
    sector_reads++;
    for (uint32_t s = 0; s < nsect;) {
        if (lsn + s < meta_sectors) {
            uint32_t cnt = meta_sectors - (lsn + s);
            if (cnt > nsect - s) cnt = nsect - s;
            if (hle_plat_pread(meta_h, (uint64_t)(lsn + s) * 2048, out + (size_t)s * 2048, cnt * 2048) != (int64_t)cnt * 2048) {
                memset(out + (size_t)s * 2048, 0, (size_t)cnt * 2048);
                ok = -1;
            }
            s += cnt;
            continue;
        }
        DiscFile *f = file_of_lsn(lsn + s);
        if (!f) {
            memset(out + (size_t)s * 2048, 0, 2048);
            ok = -1;
            s++;
            continue;
        }
        uint32_t fsect = (f->size + 2047) / 2048;
        uint32_t first = lsn + s - f->lsn, cnt = fsect - first;
        if (cnt > nsect - s) cnt = nsect - s;
        /* bytes past the file end (the last sector's tail) or past a short read are zero-filled */
        uint64_t foff = (uint64_t)first * 2048, want = (uint64_t)cnt * 2048;
        int64_t r = hle_disc_read_fd_unlocked((int)(f - files), foff, out + (size_t)s * 2048, cnt * 2048);
        if (r < 0) { ok = -1; r = 0; }
        if ((uint64_t)r < want) memset(out + (size_t)s * 2048 + r, 0, (size_t)(want - (uint64_t)r));
        s += cnt;
    }
    DUNLOCK();
    return ok;
}

/* hle_disc_read_lsn for an asynchronous reader thread of the pack - no profiler zone and
   no log line (the profiler and the log buffer belong to the game thread), the same files, zero fill and result */
int hle_disc_read_lsn_quiet(uint32_t lsn, uint32_t nsect, void *dst)
{
    DLOCK();
    trace('q', lsn, nsect);
    uint8_t *out = dst;
    int ok = 0;
    sector_reads++;
    for (uint32_t s = 0; s < nsect;) {
        if (lsn + s < meta_sectors) {
            uint32_t cnt = meta_sectors - (lsn + s);
            if (cnt > nsect - s) cnt = nsect - s;
            if (hle_plat_pread(meta_h, (uint64_t)(lsn + s) * 2048, out + (size_t)s * 2048, cnt * 2048) != (int64_t)cnt * 2048) {
                memset(out + (size_t)s * 2048, 0, (size_t)cnt * 2048);
                ok = -1;
            }
            s += cnt;
            continue;
        }
        DiscFile *f = file_of_lsn(lsn + s);
        if (!f) {
            memset(out + (size_t)s * 2048, 0, 2048);
            ok = -1;
            s++;
            continue;
        }
        uint32_t fsect = (f->size + 2047) / 2048;
        uint32_t first = lsn + s - f->lsn, cnt = fsect - first;
        if (cnt > nsect - s) cnt = nsect - s;
        uint64_t foff = (uint64_t)first * 2048, want = (uint64_t)cnt * 2048;
        int64_t r = -1;
        if (f->h < 0) {                                    /* open_entry without its log lines */
            char path[512];
            snprintf(path, sizeof path, "%s/%s", hle_disc_dir, f->rel);
            for (int i = 0; i < noverrides; i++)
                if (strcmp(overrides[i].iso, f->iso) == 0) snprintf(path, sizeof path, "%s", overrides[i].path);
            f->h = hle_plat_open(path);
        }
        if (f->h >= 0 && foff < f->size) {
            uint32_t n = cnt * 2048;
            if (foff + n > f->size) n = (uint32_t)(f->size - foff);
            r = slim.on && f == &files[whole] ? slim_pread(foff, out + (size_t)s * 2048, n, 1)
                                              : hle_plat_pread(f->h, foff, out + (size_t)s * 2048, n);
            if (r > 0) { f->bytes += (uint64_t)r; bytes_read += (uint64_t)r; }
            f->reads++;
        } else if (f->h >= 0) r = 0;
        if (r < 0) { ok = -1; r = 0; }
        if ((uint64_t)r < want) memset(out + (size_t)s * 2048 + r, 0, (size_t)(want - (uint64_t)r));
        s += cnt;
    }
    DUNLOCK();
    return ok;
}

void hle_disc_report(void)
{
    int used = 0;
    uint64_t used_size = 0;
    for (int i = 0; i < nfiles; i++)
        if (files[i].reads) { used++; used_size += files[i].size; }
    LOG("disc: %llu bytes read, %llu sector-read requests, %d files touched (%llu bytes of files)\n",
        (unsigned long long)bytes_read, (unsigned long long)sector_reads, used, (unsigned long long)used_size);
    if (slim.on)
        LOG("disc: slim image: %llu blocks decoded (%.1f MB), %llu cache hits, %.1f MB raw, %llu ABSENT reads%s, %llu damaged blocks\n",
            (unsigned long long)slim.decoded, slim.dec_bytes / 1e6, (unsigned long long)slim.hits, slim.raw_bytes / 1e6,
            (unsigned long long)slim.absent, slim.absent ? " (FATAL: the image lacks data the game read)" : "", (unsigned long long)slim.bad);
    if (trace_f) fflush(trace_f);
}

/* "ISO_PATH size bytes_read reads" for every file the run read: the disc files a platform must have */
void hle_disc_usage_dump(const char *path)
{
    if (!path) return;
    FILE *f = fopen(path, "w");
    if (!f) return;
    for (int i = 0; i < nfiles; i++)
        if (files[i].reads)
            fprintf(f, "%s %u %llu %u\n", files[i].iso, files[i].size, (unsigned long long)files[i].bytes,
                    files[i].reads);
    fclose(f);
}
