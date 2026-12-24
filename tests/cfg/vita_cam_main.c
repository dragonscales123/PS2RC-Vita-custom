/* vita_cam_main.c - host harness for hle/vita/hle_vita_cam.h (tests/cfg/test_vita_cam.py).
 *   vita_cam_t axis        every stick value: 100 % is the plain / the earlier --invert-rs arithmetic; centre stays
 *                          centre, order and direction kept at every speed
 *   vita_cam_t seq         argv[2] = cheat rows; stdin: "paused dpad(CK_*, hex)" of each frame ->
 *                          "pass(hex) result row invert sx sy steps sharp" */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "hle_vita_cam.h"
int main(int argc, char **argv)
{
    if (argc > 1 && !strcmp(argv[1], "axis")) {
        for (int v = 0; v < 256; v++) {
            int old = 256 - v > 255 ? 255 : 256 - v;
            if (cam_axis((uint8_t)v, 0, 100) != v || cam_axis((uint8_t)v, 1, 100) != old) { printf("bad 100 %d\n", v); return 1; }
        }
        for (int p = CAM_MIN; p <= CAM_MAX; p += CAM_STEP)
            for (int inv = 0; inv < 2; inv++) {
                if (cam_axis(128, inv, p) != 128) { printf("bad centre %d\n", p); return 1; }
                for (int v = 1; v < 256; v++) {
                    int a = cam_axis((uint8_t)(v - 1), inv, p), b = cam_axis((uint8_t)v, inv, p);
                    if (inv ? b > a : b < a) { printf("bad order %d %d\n", p, v); return 1; }
                }
            }
        puts("axis ok");
        return 0;
    }
    CamMenu m = {0};
    m.cheats = argc > 2 ? atoi(argv[2]) : 0;
    CamOpt o = {0, 100, 100, 0};
    unsigned d, pass;
    int p;
    while (scanf("%d %x", &p, &d) == 2) {
        int r = cam_menu(&m, &o, p, d, &pass);
        printf("%x %d %d %d %d %d %d %d\n", pass, r, m.row, o.invert, o.sx, o.sy, m.steps, o.sharp);
    }
    return 0;
}
