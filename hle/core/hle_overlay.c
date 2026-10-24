/* hle_overlay.c - code overlays.
 *
 * 1. Overlays linked into the boot ELF as sections that share one window (translate.py [overlays] scheme "elf"; e.g. a
 * game whose own loader reads one of several images into a fixed buffer): no header names the loaded image, so the
 * window's contents do. The generated <unit>_ovimg.c lists every translated overlay with sample words of its code;
 * at every dispatch into the window the resident overlay's quick words are compared (a few loads), and when they no
 * longer match, all samples of every overlay are (once per change). The dispatcher's cache is tagged with the
 * overlay id, so a swap never reuses a stale target. A window holding no translated overlay is logged with its first
 * words; a call into it then stops with a line that names the window (an overlay not in [overlays] sections - from
 * the disc data, say - or a call while the window holds other data).
 *
 * 2. Code overlays in the Metrowerks MWo3 format: when an overlay image has been loaded into the overlay
 * window, its header (magic "MWo3", id, load address, text / data / bss sizes, name) selects the translated overlay
 * unit the dispatcher uses from then on. The game pack registers the units (rc_overlay_lookup[id]) and the window
 * (rc_overlay_lo / rc_overlay_hi) at boot and calls hle_overlay_loaded from its loader hook. */
#include <string.h>
#include "hle.h"

__attribute__((weak)) const RcOverlayImage *rc_overlay_image_table(int *n);

int hle_overlay_by_content;
static const RcOverlayImage *ovi;
static int ovi_n;
static const RcOverlayImage *ovi_by_id[RC_MAX_OVERLAYS];
static uint32_t ovi_unknown_sig;                 /* first words of the last unidentified window contents (logged once) */
static char ovi_note[160];

void hle_overlay_init(void)
{
    if (!rc_overlay_image_table) return;
    ovi = rc_overlay_image_table(&ovi_n);
    if (!ovi || ovi_n <= 0) return;
    uint32_t lo = 0xFFFFFFFFu, hi = 0;
    for (int i = 0; i < ovi_n; i++) {
        const RcOverlayImage *o = &ovi[i];
        if (o->id <= 0 || o->id >= RC_MAX_OVERLAYS) continue;
        ovi_by_id[o->id] = o;
        rc_overlay_lookup[o->id] = o->lookup;
        if (o->lo < lo) lo = o->lo;
        if (o->hi > hi) hi = o->hi;
        LOG("overlay %d: %s %08x-%08x (identified by %d code words)\n", o->id, o->name, o->lo, o->hi, o->n_samples);
    }
    rc_overlay_lo = lo;
    rc_overlay_hi = hi;
    rc_overlay_current = 0;
    hle_overlay_by_content = 1;
    snprintf(ovi_note, sizeof ovi_note, "no overlay identified yet");
}

static int ovi_match(const RcOverlayImage *o, int n)
{
    for (int k = 0; k < n; k++)
        if (gw(o->samples[k].addr) != o->samples[k].word) return 0;
    return 1;
}

int hle_overlay_resident(void)
{
    int cur = rc_overlay_current;
    if (cur > 0 && ovi_match(ovi_by_id[cur], ovi_by_id[cur]->n_quick)) return cur;
    int id = 0;
    for (int i = 0; i < ovi_n && !id; i++)
        if (ovi_match(&ovi[i], ovi[i].n_samples)) id = ovi[i].id;
    if (id != cur) {
        rc_overlay_current = id;
        if (id) {
            const RcOverlayImage *o = ovi_by_id[id];
            LOG("overlay window %08x-%08x: %s (overlay %d) resident (frame %llu)\n", rc_overlay_lo, rc_overlay_hi,
                o->name, id, (unsigned long long)hle_frame);
            char ms[96];
            snprintf(ms, sizeof ms, "overlay %s resident", o->name);
            hle_milestone(ms);
            ovi_unknown_sig = 0;
        }
    }
    if (!id) {
        uint32_t w0 = gw(rc_overlay_lo), w1 = gw(rc_overlay_lo + 8), w2 = gw(rc_overlay_lo + 0x100);
        uint32_t sig = w0 ^ (w1 * 31u) ^ (w2 * 977u) ^ 1u;
        snprintf(ovi_note, sizeof ovi_note, "no translated overlay is resident (window words %08x %08x .. +100: %08x; "
                 "an overlay not in [overlays] sections?)", w0, w1, w2);
        if (sig != ovi_unknown_sig) {
            ovi_unknown_sig = sig;
            LOG("overlay window %08x-%08x: %s (frame %llu)\n", rc_overlay_lo, rc_overlay_hi, ovi_note,
                (unsigned long long)hle_frame);
        }
    }
    return id;
}

const char *hle_overlay_window_note(void)
{
    return hle_overlay_by_content ? ovi_note : "";
}

void hle_overlay_loaded(uint32_t addr)
{
    if (memcmp(gptr(addr, 4), "MWo3", 4) != 0) {
        LOG("overlay load at %08x: no MWo3 header - dispatcher unchanged\n", addr);
        return;
    }
    uint32_t id = gw(addr + 4), load = gw(addr + 8), text = gw(addr + 12), data = gw(addr + 16), bss = gw(addr + 20);
    char name[33];
    memcpy(name, gptr(addr + 0x20, 32), 32);
    name[32] = 0;
    if (id == 0 || id >= RC_MAX_OVERLAYS || !rc_overlay_lookup[id]) {
        LOG("overlay %s has unknown id %u\n", name, id);
        return;
    }
    rc_overlay_current = (int)id;
    rc_overlay_lo = load;
    rc_overlay_hi = load + 0x40 + text + data + bss;
    char ms[96];
    snprintf(ms, sizeof ms, "overlay %s loaded (id %u, %08x-%08x)", name, id, rc_overlay_lo, rc_overlay_hi);
    hle_milestone(ms);
}
