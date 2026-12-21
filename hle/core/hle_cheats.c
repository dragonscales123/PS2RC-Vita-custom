/* hle_cheats.c - the cheat engine (see hle_cheats.h): a PCSX2 .pnach applied to guest RAM once per vblank.

   The extended-code interpreter follows PCSX2's pcsx2/Patch.cpp (handle_extended_t, writeCheat, ApplyPatch) line for
   line: the same code types, the same state machine (skip count, serial / copy / pointer continuations), the state
   reset at every [group], the same address masks. Differences: guest addresses map to this runtime's RAM / scratchpad
   only (anything else reads 0 and is not written, logged once), and writes into the translated code range are
   refused unless they turn on a program-patch cheat the translation built in. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include "hle.h"
#include "hle_cheats.h"

int hle_cheats_active;
uint32_t rc_cheat_bits;

/* the translation's built-in program-patch cheats (<unit>_cheats.c; absent: none) */
const uint32_t *rc_cheat_prog(int *nwords, int *ncheats, const char *const **names) __attribute__((weak));
/* the pack's native cheats (hle_cheats.h; absent: none) */
const HleCheatNative *hle_pack_cheat_natives(int *n) __attribute__((weak));

enum { T_EXT, T_BYTE, T_SHORT, T_WORD, T_DOUBLE, T_BESHORT, T_BEWORD, T_BEDOUBLE, T_GROUP };

typedef struct {
    uint32_t addr;
    uint64_t data;
    uint8_t place, type;
    uint16_t group;
    uint8_t native;                      /* the group runs as a pack native cheat: not applied */
} Line;

static int opt_off = 0;                  /* --cheats 0 */
static const char *opt_path;             /* --pnach */
static Line *lines;
static int nlines;
static char **gnames;                    /* group names ([name]; "" for lines before the first group) */
static uint8_t *gfired;
static int ngroups;
static int first_done;
static int cur_group;                    /* the group apply() is in (first-write log) */

static const uint32_t *pw;               /* built-in program patches: 4 words each (address, value, original, cheat) */
static int npw, npc;
static const char *const *pcn;
static uint8_t *pw_seen;

int hle_cheats_arg(int argc, char **argv, int *i)
{
    const char *a = argv[*i];
    if (*i + 1 >= argc) return 0;
    if (!strcmp(a, "--cheats")) { opt_off = !atoi(argv[++*i]); return 1; }
    if (!strcmp(a, "--pnach")) { opt_path = argv[++*i]; return 1; }
    return 0;
}

/* ------------------------------------------------------------------ logging once per address */
#define NLOGGED 64
static uint32_t logged[NLOGGED];
static int nlogged;
static int once(uint32_t key)
{
    for (int k = 0; k < nlogged; k++)
        if (logged[k] == key) return 0;
    if (nlogged < NLOGGED) logged[nlogged++] = key;
    return 1;
}

/* ------------------------------------------------------------------ guest memory */
static int in_code(uint32_t pa, uint32_t n)
{
    return pa < (uint32_t)HLE_CODE_HI && pa + n > (uint32_t)HLE_CODE_LO;
}

/* host pointer of n bytes at guest address a (RAM through the kseg / uncached mirrors, or the scratchpad); NULL if
   unmapped. *code: the range is in the translated code. */
static uint8_t *gmap(uint32_t a, uint32_t n, int *code)
{
    uint32_t top = a >> 28;
    *code = 0;
    if (top == 7) {
        uint32_t o = a & 0x0FFFFFFFu;
        return o + n <= HLE_SPR_SIZE ? hle_spr + o : NULL;
    }
    uint32_t pa;
    if (top == 0 || top == 2 || top == 3) pa = a & 0x0FFFFFFFu;
    else if (top >= 8 && top <= 11) pa = a & 0x1FFFFFFFu;
    else return NULL;
    if (pa + n > hle_ram_end || pa + n < pa) return NULL;
    if (in_code(pa, n)) { *code = 1; return NULL; }
    return hle_ram + pa;
}

static uint64_t rd(uint32_t a, int n)
{
    int code;
    uint8_t *p = gmap(a, (uint32_t)n, &code);
    uint64_t v = 0;
    if (p) memcpy(&v, p, (size_t)n);
    else if (once(a | 1u)) LOG("cheats: read of %08x (%d bytes): %s, reads 0\n", a, n,
                               code ? "the translated code range" : "not guest RAM");
    return v;
}

static void prog_write(uint32_t a, int n, uint64_t v);

static void wr(uint32_t a, int n, uint64_t v)
{
    int code;
    uint8_t *p = gmap(a, (uint32_t)n, &code);
    if (!p) {
        if (code) prog_write(a, n, v);
        else if (once(a | 2u)) LOG("cheats: write of %08x (%d bytes): not guest RAM, ignored\n", a, n);
        return;
    }
    if (memcmp(p, &v, (size_t)n)) {      /* PCSX2's idempotent writes: unchanged memory is not written */
        if (cur_group < ngroups && !gfired[cur_group]) {
            gfired[cur_group] = 1;
            LOG("cheats: [%s] first change at frame %llu: %08x = %0*llx\n", gnames[cur_group],
                (unsigned long long)hle_frame, a, 2 * n, (unsigned long long)v);
        }
        hle_ram_writing(p, (uint32_t)n);
        memcpy(p, &v, (size_t)n);
        hle_ram_wrote(p, (uint32_t)n);
    }
}

#define Read8(a)  ((uint8_t)rd((a), 1))
#define Read16(a) ((uint16_t)rd((a), 2))
#define Read32(a) ((uint32_t)rd((a), 4))
#define Write8(a, v)  wr((a), 1, (uint8_t)(v))
#define Write16(a, v) wr((a), 2, (uint16_t)(v))
#define Write32(a, v) wr((a), 4, (uint32_t)(v))
#define Write64(a, v) wr((a), 8, (uint64_t)(v))

/* a write into the translated code: a built-in program patch counts towards its cheat, anything else is refused */
static void prog_write(uint32_t a, int n, uint64_t v)
{
    uint32_t pa = (a >> 28) >= 8 ? a & 0x1FFFFFFFu : a & 0x0FFFFFFFu;
    if (n == 4 && !(pa & 3)) {
        for (int i = 0; i < npw; i++) {
            const uint32_t *w = pw + 4 * i;
            if (w[0] != pa) continue;
            if ((uint32_t)v == w[2]) return;             /* the original word: nothing to do */
            if ((uint32_t)v != w[1]) continue;
            if (pw_seen[i]) return;
            pw_seen[i] = 1;
            uint32_t k = w[3];
            int all = 1, cnt = 0, tot = 0;
            for (int j = 0; j < npw; j++)
                if (pw[4 * j + 3] == k) { tot++; if (pw_seen[j]) cnt++; else all = 0; }
            LOG("cheats: program patch %08x = %08x: built-in cheat \"%s\" (word %d of %d)\n", pa, (uint32_t)v,
                k < (uint32_t)npc ? pcn[k] : "?", cnt, tot);
            if (all && k < 32) {
                rc_cheat_bits |= 1u << k;
                LOG("cheats: \"%s\" ON (its translated version runs from now on; frame %llu)\n",
                    k < (uint32_t)npc ? pcn[k] : "?", (unsigned long long)hle_frame);
            }
            return;
        }
    }
    if (once(pa | 3u))
        LOG("cheats: program patch %08x = %0*llx (%d bytes) refused: not supported (not built into this "
            "translation; the code range holds runtime buffers)\n", pa, 2 * n, (unsigned long long)v, n);
}

/* ------------------------------------------------------------------ PCSX2's extended codes */
typedef struct {
    uint32_t skip_count, iteration_count, iteration_increment, prev_cheat_type, prev_cheat_addr, last_type;
    int null_pointer_encountered;
} ExtState;

static void write_cheat(ExtState *s)
{
    switch (s->last_type) {
    case 0: Write8(s->prev_cheat_addr, s->iteration_increment & 0xFF); break;
    case 1: Write16(s->prev_cheat_addr, s->iteration_increment & 0xFFFF); break;
    case 2: Write32(s->prev_cheat_addr, s->iteration_increment); break;
    default: break;
    }
}

/* the D-code test: 1 when the following lines are to be skipped */
static int d_skip(uint32_t addr, uint32_t data)
{
    uint32_t type = (data >> 16) & 15, cond = (data >> 20) & 15, mem, v;
    if (type == 0) { mem = Read16(addr & 0x0FFFFFFFu); v = data & 0xFFFF; }
    else if (type == 1) { mem = Read8(addr & 0x0FFFFFFFu); v = data & 0xFF; }
    else return 0;
    switch (cond) {
    case 0: return mem != v;
    case 1: return mem == v;
    case 2: return mem >= v;
    case 3: return mem <= v;
    case 4: return (mem & v) != 0;
    case 5: return !(mem & v);
    case 6: return (mem | v) != 0;
    case 7: return !(mem | v);
    default: return 0;
    }
}

static void handle_extended(const Line *p, ExtState *s)
{
    uint32_t paddr = p->addr, pdata = (uint32_t)p->data, hi4 = paddr >> 28, hi16 = paddr >> 16;
    if (s->skip_count > 0) {
        s->skip_count--;
        return;
    }
    switch (s->prev_cheat_type) {
    case 0x3040: {                                   /* vvvvvvvv 00000000 Inc */
        uint32_t mem = Read32(s->prev_cheat_addr);
        Write32(s->prev_cheat_addr, mem + paddr);
        s->prev_cheat_type = 0;
        break;
    }
    case 0x3050: {                                   /* vvvvvvvv 00000000 Dec */
        uint32_t mem = Read32(s->prev_cheat_addr);
        Write32(s->prev_cheat_addr, mem - paddr);
        s->prev_cheat_type = 0;
        break;
    }
    case 0x4000:                                     /* vvvvvvvv iiiiiiii */
        for (uint32_t i = 0; i < s->iteration_count; i++)
            Write32(s->prev_cheat_addr + i * s->iteration_increment, paddr + pdata * i);
        s->prev_cheat_type = 0;
        break;
    case 0x5000:                                     /* bbbbbbbb 00000000 */
        for (uint32_t i = 0; i < s->iteration_count; i++) {
            uint8_t mem = Read8(s->prev_cheat_addr + i);
            Write8((paddr + i) & 0x0FFFFFFFu, mem);
        }
        s->prev_cheat_type = 0;
        break;
    case 0x6000: {                                   /* 000Xnnnn iiiiiiii */
        s->null_pointer_encountered = 0;
        s->iteration_count = (paddr & 0xFFFF) ? (paddr & 0xFFFF) : 1;
        s->last_type = (paddr >> 16) & 15;
        uint32_t mem = Read32(s->prev_cheat_addr);
        if (((mem & 0x0FFFFFFFu) & 0x3FFFFFFCu) == 0) s->null_pointer_encountered = 1;
        s->prev_cheat_addr = mem + pdata;
        s->iteration_count--;
        if (s->iteration_count == 0) {
            s->prev_cheat_type = 0;
            if (!s->null_pointer_encountered) write_cheat(s);
        } else {
            s->prev_cheat_type = 0x6001;
        }
        break;
    }
    case 0x6001: {                                   /* 000Xnnnn iiiiiiii (more pointers) */
        uint32_t mem = 0;
        if (!s->null_pointer_encountered) {
            mem = Read32(s->prev_cheat_addr & 0x0FFFFFFFu);
            if (((mem & 0x0FFFFFFFu) & 0x3FFFFFFCu) == 0) s->null_pointer_encountered = 1;
        }
        s->prev_cheat_addr = mem + paddr;
        s->iteration_count--;
        if (s->iteration_count == 0) {
            s->prev_cheat_type = 0;
            if (!s->null_pointer_encountered) write_cheat(s);
        } else {
            if (!s->null_pointer_encountered) {
                mem = Read32(s->prev_cheat_addr);
                if (((mem & 0x0FFFFFFFu) & 0x3FFFFFFCu) == 0) s->null_pointer_encountered = 1;
            } else {
                mem = 0;
            }
            s->prev_cheat_addr = mem + pdata;
            s->iteration_count--;
            if (s->iteration_count == 0) {
                s->prev_cheat_type = 0;
                if (!s->null_pointer_encountered) write_cheat(s);
            }
        }
        break;
    }
    default:
        if (hi4 == 0) {                              /* 0aaaaaaa 000000vv */
            Write8(paddr & 0x0FFFFFFFu, pdata & 0xFF);
            s->prev_cheat_type = 0;
        } else if (hi4 == 1) {                       /* 1aaaaaaa 0000vvvv */
            Write16(paddr & 0x0FFFFFFFu, pdata & 0xFFFF);
            s->prev_cheat_type = 0;
        } else if (hi4 == 2) {                       /* 2aaaaaaa vvvvvvvv */
            Write32(paddr & 0x0FFFFFFFu, pdata);
            s->prev_cheat_type = 0;
        } else if (hi16 == 0x3000) {                 /* 300000vv 0aaaaaaa Inc */
            uint8_t mem = Read8(pdata);
            Write8(pdata, mem + (paddr & 0xFF));
            s->prev_cheat_type = 0;
        } else if (hi16 == 0x3010) {                 /* 301000vv 0aaaaaaa Dec */
            uint8_t mem = Read8(pdata);
            Write8(pdata, mem - (paddr & 0xFF));
            s->prev_cheat_type = 0;
        } else if (hi16 == 0x3020) {                 /* 3020vvvv 0aaaaaaa Inc */
            uint16_t mem = Read16(pdata);
            Write16(pdata, mem + (paddr & 0xFFFF));
            s->prev_cheat_type = 0;
        } else if (hi16 == 0x3030) {                 /* 3030vvvv 0aaaaaaa Dec */
            uint16_t mem = Read16(pdata);
            Write16(pdata, mem - (paddr & 0xFFFF));
            s->prev_cheat_type = 0;
        } else if (hi16 == 0x3040) {                 /* 30400000 0aaaaaaa Inc + another line */
            s->prev_cheat_type = 0x3040;
            s->prev_cheat_addr = pdata;
        } else if (hi16 == 0x3050) {                 /* 30500000 0aaaaaaa Dec + another line */
            s->prev_cheat_type = 0x3050;
            s->prev_cheat_addr = pdata;
        } else if (hi4 == 4) {                       /* 4aaaaaaa nnnnssss + another line */
            s->iteration_count = pdata >> 16;
            s->iteration_increment = (pdata & 0xFFFF) * 4;
            s->prev_cheat_addr = paddr & 0x0FFFFFFFu;
            s->prev_cheat_type = 0x4000;
        } else if (hi4 == 5) {                       /* 5sssssss nnnnnnnn + another line */
            s->prev_cheat_addr = paddr & 0x0FFFFFFFu;
            s->iteration_count = pdata;
            s->prev_cheat_type = 0x5000;
        } else if (hi4 == 6) {                       /* 6aaaaaaa 000000vv + another line(s) */
            s->prev_cheat_addr = paddr & 0x0FFFFFFFu;
            s->iteration_increment = pdata;
            s->iteration_count = 0;
            s->prev_cheat_type = 0x6000;
        } else if (hi4 == 7) {                       /* 7aaaaaaa 00z0vvvv: or / and / xor, 8 or 16 bits */
            uint32_t a = paddr & 0x0FFFFFFFu, op = (pdata >> 20) & 15;
            switch (op) {
            case 0: Write8(a, (uint8_t)(Read8(a) | (pdata & 0xFF))); break;
            case 1: Write16(a, (uint16_t)(Read16(a) | (pdata & 0xFFFF))); break;
            case 2: Write8(a, (uint8_t)(Read8(a) & (pdata & 0xFF))); break;
            case 3: Write16(a, (uint16_t)(Read16(a) & (pdata & 0xFFFF))); break;
            case 4: Write8(a, (uint8_t)(Read8(a) ^ (pdata & 0xFF))); break;
            case 5: Write16(a, (uint16_t)(Read16(a) ^ (pdata & 0xFFFF))); break;
            default: break;
            }
        } else if (hi4 == 0xD || hi4 == 0xE) {
            uint32_t addr = paddr, data = pdata;
            if (hi4 == 0xE) {                        /* Ezyyvvvv taaaaaaa -> Daaaaaaa yytzvvvv */
                addr = (0xDu << 28) | (pdata & 0x0FFFFFFFu);
                data = paddr & 0xFFFF;
                data |= (paddr & 0x00FF0000u) << 8;
                data |= (paddr & 0x0F000000u) >> 8;
                data |= (pdata & 0xF0000000u) >> 8;
            }
            uint32_t type = (data >> 16) & 15, cond = (data >> 20) & 15;
            if (cond <= 7 && type <= 1) {
                if (d_skip(addr, data)) {
                    s->skip_count = data >> 24;
                    if (!s->skip_count) s->skip_count = 1;
                }
                s->prev_cheat_type = 0;
            }
        }
        break;
    }
}

static void apply(int place)
{
    ExtState s;
    memset(&s, 0, sizeof s);
    int g = -1;
    for (int i = 0; i < nlines; i++) {
        const Line *p = &lines[i];
        if (p->group != g) { g = p->group; cur_group = g; memset(&s, 0, sizeof s); }
        if (p->place != place || p->native) continue;
        switch (p->type) {
        case T_EXT: handle_extended(p, &s); break;
        case T_BYTE: Write8(p->addr, (uint8_t)p->data); break;
        case T_SHORT: Write16(p->addr, (uint16_t)p->data); break;
        case T_WORD: Write32(p->addr, (uint32_t)p->data); break;
        case T_DOUBLE: Write64(p->addr, p->data); break;
        case T_BESHORT: Write16(p->addr, __builtin_bswap16((uint16_t)p->data)); break;
        case T_BEWORD: Write32(p->addr, __builtin_bswap32((uint32_t)p->data)); break;
        case T_BEDOUBLE: Write64(p->addr, __builtin_bswap64(p->data)); break;
        default: break;
        }
    }
}

/* ------------------------------------------------------------------ the .pnach */
static char *trim(char *s)
{
    while (*s == ' ' || *s == '\t') s++;
    char *e = s + strlen(s);
    while (e > s && (e[-1] == ' ' || e[-1] == '\t' || e[-1] == '\r' || e[-1] == '\n')) *--e = 0;
    return s;
}

static int parse_hex(const char *s, uint64_t *v)
{
    char *e;
    if (!*s) return 0;
    *v = strtoull(s, &e, 16);
    return *trim(e) == 0;
}

static int add_group(const char *name)
{
    if (ngroups >= 65535) return ngroups - 1;
    gnames = realloc(gnames, sizeof *gnames * (size_t)(ngroups + 1));
    gfired = realloc(gfired, (size_t)(ngroups + 1));
    gnames[ngroups] = strdup(name);
    gfired[ngroups] = 0;
    return ngroups++;
}

static void parse(char *text, const char *path)
{
    int g = add_group(""), cap = 0, bad = 0, other = 0, nfiles_lines = 0;
    for (char *ln = strtok(text, "\n"); ln; ln = strtok(NULL, "\n")) {
        char *c = strstr(ln, "//");
        if (c) *c = 0;
        char *s = trim(ln);
        if (!*s) continue;
        nfiles_lines++;
        if (*s == '[') {
            char *e = strchr(s, ']');
            if (e) *e = 0;
            g = add_group(trim(s + 1));
            continue;
        }
        char *eq = strchr(s, '=');
        if (!eq) continue;
        *eq = 0;
        if (strcmp(trim(s), "patch")) { if (strcmp(trim(s), "author") && strcmp(trim(s), "description") &&
                                            strcmp(trim(s), "comment") && strcmp(trim(s), "gametitle")) other++;
                                        continue; }
        char *f[6];
        int nf = 0;
        for (char *q = eq + 1; nf < 6; ) {
            f[nf++] = q;
            char *k = strchr(q, ',');
            if (!k) break;
            *k = 0;
            q = k + 1;
        }
        uint64_t place, addr, data;
        if (nf != 5 || !parse_hex(trim(f[0]), &place) || place > 3 || !parse_hex(trim(f[2]), &addr) ||
            !parse_hex(trim(f[4]), &data)) {
            bad++;
            continue;
        }
        const char *cpu = trim(f[1]), *ty = trim(f[3]);
        int t = !strcmp(ty, "extended") ? T_EXT : !strcmp(ty, "byte") ? T_BYTE : !strcmp(ty, "short") ? T_SHORT :
                !strcmp(ty, "word") ? T_WORD : !strcmp(ty, "double") ? T_DOUBLE : !strcmp(ty, "beshort") ? T_BESHORT :
                !strcmp(ty, "beword") ? T_BEWORD : !strcmp(ty, "bedouble") ? T_BEDOUBLE : -1;
        if (strcmp(cpu, "EE") || t < 0) {
            LOG("cheats: %s: [%s] patch=%s,%s,%s: not supported (EE byte / short / word / double / extended only)\n",
                path, gnames[g], cpu, ty, trim(f[2]));
            continue;
        }
        if (nlines >= cap) {
            cap = cap ? 2 * cap : 256;
            lines = realloc(lines, sizeof *lines * (size_t)cap);
        }
        lines[nlines].addr = (uint32_t)addr;
        lines[nlines].data = data;
        lines[nlines].place = (uint8_t)place;
        lines[nlines].type = (uint8_t)t;
        lines[nlines].group = (uint16_t)g;
        lines[nlines].native = 0;
        nlines++;
    }
    if (bad) LOG("cheats: %s: %d malformed patch= lines ignored\n", path, bad);
    (void)other;
    (void)nfiles_lines;
}

/* the pack's native cheats: a group named like one, or writing one of its patch words, turns it on instead */
static void natives(void)
{
    int n = 0;
    const HleCheatNative *t = hle_pack_cheat_natives ? hle_pack_cheat_natives(&n) : NULL;
    for (int k = 0; t && k < n; k++) {
        for (int g = 0; g < ngroups; g++) {
            int hit = gnames[g][0] && !strcasecmp(gnames[g], t[k].name), any = 0;
            for (int i = 0; i < nlines; i++) {
                const Line *p = &lines[i];
                if (p->group != g) continue;
                any = 1;
                if (!t[k].addr) continue;
                uint32_t a = p->type == T_EXT && (p->addr >> 28) == 2 ? p->addr & 0x0FFFFFFFu :
                             p->type == T_WORD ? p->addr & 0x1FFFFFFFu : 0xFFFFFFFFu;
                if (a == t[k].addr && (uint32_t)p->data == t[k].value) hit = 1;
            }
            if (!hit || !any) continue;
            for (int i = 0; i < nlines; i++)
                if (lines[i].group == g) lines[i].native = 1;
            if (t[k].on) *t[k].on = 1;
            LOG("cheats: [%s] runs as the pack's native cheat \"%s\" (its lines are not applied)\n", gnames[g], t[k].name);
        }
    }
}

/* a summary of the program patches the file asks for (direct 32-bit writes into the code range, unconditional or
   not): built in or not supported */
static void summary(const char *path)
{
    int groups = 0, last = -1, prog = 0, known = 0, refused = 0;
    uint32_t more = 0, six = 0;                  /* data lines still to come of a multi-line extended code */
    for (int i = 0; i < nlines; i++) {
        const Line *p = &lines[i];
        if (p->group != last) { last = p->group; groups++; more = six = 0; }
        if (p->native) continue;
        if (p->type == T_EXT) {
            uint32_t t = p->addr >> 28, h = p->addr >> 16;
            if (six) {                           /* 000Xnnnn iiiiiiii: two more offsets a line after it */
                uint32_t np = (p->addr & 0xFFFF) ? (p->addr & 0xFFFF) : 1;
                more = np / 2;
                six = 0;
                continue;
            }
            if (more) { more--; continue; }      /* a value / offset line, not a code */
            if (t == 4 || t == 5 || h == 0x3040 || h == 0x3050) more = 1;
            else if (t == 6) six = 1;
        }
        uint32_t a, n = 0;
        if (p->type == T_EXT && (p->addr >> 28) <= 2) { a = p->addr & 0x0FFFFFFFu; n = 1u << (p->addr >> 28); }
        else if (p->type == T_WORD || p->type == T_BEWORD) { a = p->addr; n = 4; }
        else if (p->type == T_SHORT || p->type == T_BESHORT) { a = p->addr; n = 2; }
        else if (p->type == T_BYTE) { a = p->addr; n = 1; }
        else continue;
        a = (a >> 28) >= 8 ? a & 0x1FFFFFFFu : a & 0x0FFFFFFFu;
        if (!in_code(a, n)) continue;
        prog++;
        int hit = 0;
        for (int k = 0; k < npw && n == 4; k++)
            if (pw[4 * k] == a && pw[4 * k + 1] == (uint32_t)p->data) hit = 1;
        if (hit) known++;
        else {
            refused++;
            LOG("cheats: [%s] program patch %08x = %08llx: not supported (not built in; never written)\n",
                gnames[p->group], a, (unsigned long long)p->data);
        }
    }
    LOG("cheats: %s: %d active lines in %d groups (data codes applied every vblank); program patches: %d lines, "
        "%d built in, %d not supported; this translation has %d built-in program-patch cheats\n",
        path, nlines, groups, prog, known, refused, npc);
}

void hle_cheats_init(const char *data_dir)
{
    static char path[512];
    if (opt_off) { LOG("cheats: off (--cheats 0)\n"); return; }
    if (opt_path) {
        if (opt_path[0] == '/' || strchr(opt_path, ':') || !data_dir) snprintf(path, sizeof path, "%s", opt_path);
        else snprintf(path, sizeof path, "%s/%s", data_dir, opt_path);
    } else if (data_dir) {
        snprintf(path, sizeof path, "%s/cheats.pnach", data_dir);
    } else {
        return;
    }
    FILE *f = fopen(path, "rb");
    if (!f) {
        if (opt_path) LOG("cheats: --pnach %s: cannot open %s: no cheats\n", opt_path, path);
        return;
    }
    size_t cap = 1 << 20;
    char *text = malloc(cap + 1);
    size_t n = text ? fread(text, 1, cap, f) : 0;
    fclose(f);
    if (!text) return;
    text[n] = 0;
    if (n == cap) LOG("cheats: %s: only the first %u bytes read\n", path, (unsigned)cap);
    if (rc_cheat_prog) {
        pw = rc_cheat_prog(&npw, &npc, &pcn);
        pw_seen = calloc((size_t)(npw ? npw : 1), 1);
    }
    parse(text, path);
    free(text);
    natives();
    summary(path);
    hle_cheats_active = nlines > 0;
}

void hle_cheats_vblank(void)
{
    if (!hle_cheats_active) return;
    if (!first_done) {                       /* PCSX2's on-load patches (place 0, 3) once, before the first vblank's */
        first_done = 1;
        apply(0);
        apply(3);
    }
    apply(1);                                /* every vblank: place 1 (continuously), then place 2 (both) */
    apply(2);
}
