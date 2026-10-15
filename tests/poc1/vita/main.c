/* PoC-1 Vita harness: runs the recompiled R5900 test functions on the PS Vita (Cortex-A9) over the PS2 input vectors
 * and compares every output block with a reference. Files in the VPK (app0:): vectors.bin, expected.bin (the host
 * build's host_results.bin, or PCSX2's pcsx2_interp.bin). Writes ux0:data/ps2rc/poc1_vita_results.bin and
 * poc1_vita_report.txt; shows a summary on screen.
 * With PCSX2's reference the documented shift-amount deviation (MFSA = 8 x PCSX2) is accepted, like the PSP harness. */
#include <psp2/ctrl.h>
#include <psp2/io/stat.h>
#include <psp2/kernel/processmgr.h>
#include <psp2/rtc.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <vita2d.h>
#include "r5900_rt.h"
#include "poc1_table.h"

#define BUILD_NUM 1
#ifndef POC1_VARIANT
#define POC1_VARIANT "?"
#endif
#define OUT_DIR "ux0:data/ps2rc/"

static void *load(const char *path, size_t want, char *err, size_t errlen)
{
    FILE *f = fopen(path, "rb");
    if (!f) { snprintf(err, errlen, "cannot open %s\n", path); return NULL; }
    void *p = malloc(want);
    if (!p) { snprintf(err, errlen, "out of memory for %s (%u)\n", path, (unsigned)want); fclose(f); return NULL; }
    size_t got = fread(p, 1, want, f);
    fclose(f);
    if (got != want) { snprintf(err, errlen, "%s: short read %u/%u\n", path, (unsigned)got, (unsigned)want); return NULL; }
    return p;
}

static int qfsrv_rule(const uint8_t *x, const uint8_t *y)
{
    uint64_t a0, a1, b0, b1;
    if (memcmp(x, y, 16)) return 0;
    memcpy(&a0, x + 16, 8); memcpy(&a1, x + 24, 8); memcpy(&b0, y + 16, 8); memcpy(&b1, y + 24, 8);
    return a0 == a1 && b0 == b1 && a0 == b0 * 8;
}

/* EE FPU model: round toward zero (FPSCR RMode = 0b11, bits 23:22), flush denormals to zero (FZ, bit 24).
   VFP scalar arithmetic honours FPSCR; NEON always rounds to nearest, so -ffast-math must stay off. */
static void ee_fpu_mode(void)
{
    uint32_t fpscr;
    __asm__ volatile("vmrs %0, fpscr" : "=r"(fpscr));
    fpscr = (fpscr & ~(3u << 22)) | (3u << 22) | (1u << 24);
    __asm__ volatile("vmsr fpscr, %0" :: "r"(fpscr));
}

static void show(vita2d_pgf *font, const char *text)
{
    vita2d_start_drawing();
    vita2d_clear_screen();
    int y = 30;
    for (const char *p = text; *p;) {
        const char *nl = strchr(p, '\n');
        int n = nl ? (int)(nl - p) : (int)strlen(p);
        char line[160];
        snprintf(line, sizeof line, "%.*s", n, p);
        vita2d_pgf_draw_text(font, 20, y, RGBA8(255, 255, 255, 255), 0.8f, line);
        y += 17;
        p += n + (nl ? 1 : 0);
    }
    vita2d_end_drawing();
    vita2d_swap_buffers();
}

int main(void)
{
    static char report[8192];
    int rlen = snprintf(report, sizeof report, "ps2rc PoC-1 Vita (build %d, back-end %s, gcc %s)\n\n", BUILD_NUM,
                        POC1_VARIANT, __VERSION__);
    vita2d_init();
    vita2d_set_clear_color(RGBA8(0, 0, 0, 255));
    vita2d_pgf *font = vita2d_load_default_pgf();
    show(font, report);
    sceIoMkdir("ux0:data", 0777);
    sceIoMkdir(OUT_DIR, 0777);
    ee_fpu_mode();

    size_t nvec = (size_t)POC1_NTESTS * POC1_NVEC;
    char err[256] = "";
    uint8_t *in = load("app0:vectors.bin", nvec * 64, err, sizeof err);
    uint8_t *exp = in ? load("app0:expected.bin", nvec * 32, err, sizeof err) : NULL;
    uint8_t *out = malloc(POC1_NVEC * 32);
    if (!in || !exp || !out) { rlen += snprintf(report + rlen, sizeof report - rlen, "%s", err); goto done; }

    static uint8_t ram_buf[RMB_GUARD + 0x10000 + RMB_GUARD] __attribute__((aligned(64)));
    uint8_t *ram = ram_buf + RMB_GUARD;
    static R5900Ctx ctx;
    ctx.ram = ram;
    ctx.ram_mask = 0x10000 - 1;
    FILE *rf = fopen(OUT_DIR "poc1_vita_results.bin", "wb");
    int total_bad = 0, failed_tests = 0;
    SceRtcTick t0, t1;
    sceRtcGetCurrentTick(&t0);
    for (int k = 0; k < POC1_NTESTS; k++) {
        int bad = 0;
        for (int v = 0; v < POC1_NVEC; v++) {
            size_t i = (size_t)k * POC1_NVEC + v;
            memcpy(ram + 0x1000, in + i * 64, 64);
            memset(ram + 0x2000, 0, 32);
            ctx.r[4].d[0] = 0x1000;
            ctx.r[5].d[0] = 0x2000;
            poc1_tests[k].fn(&ctx);
            memcpy(out + (size_t)v * 32, ram + 0x2000, 32);
            const uint8_t *x = ram + 0x2000, *y = exp + i * 32;
            if (memcmp(x, y, 32) && !(strcmp(poc1_tests[k].name, "mmi_qfsrv") == 0 && qfsrv_rule(x, y)))
                bad++;
        }
        if (rf) fwrite(out, 32, POC1_NVEC, rf);
        total_bad += bad;
        if (bad) {
            failed_tests++;
            rlen += snprintf(report + rlen, sizeof report - rlen, "%-14s FAIL %d\n", poc1_tests[k].name, bad);
        }
    }
    sceRtcGetCurrentTick(&t1);
    if (rf) fclose(rf);
    rlen += snprintf(report + rlen, sizeof report - rlen,
                     "%d tests ok, %d failed\nRESULT %s: %d mismatching vectors of %u; %.1f ms\n",
                     POC1_NTESTS - failed_tests, failed_tests, total_bad ? "FAIL" : "PASS", total_bad, (unsigned)nvec,
                     (double)(t1.tick - t0.tick) / 1000.0);
done:;
    FILE *f = fopen(OUT_DIR "poc1_vita_report.txt", "w");
    if (f) { fwrite(report, 1, rlen, f); fclose(f); }
    rlen += snprintf(report + rlen, sizeof report - rlen, "\nReport: " OUT_DIR "poc1_vita_report.txt\nPress X to exit.\n");
    SceCtrlData pad;
    do {
        show(font, report);
        sceCtrlPeekBufferPositive(0, &pad, 1);
    } while (!(pad.buttons & SCE_CTRL_CROSS));
    vita2d_fini();
    vita2d_free_pgf(font);
    sceKernelExitProcess(0);
    return 0;
}
