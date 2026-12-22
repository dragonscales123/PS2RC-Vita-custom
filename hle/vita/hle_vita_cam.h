/* hle_vita_cam.h - the right stick's camera options (hle_vita_pad.c): each axis inverted and scaled, and the menu that
 * changes them on the game's PAUSE screen. No Vita calls in here: tests/cfg/test_vita_cam.py runs it on the PC.
 *
 * While the pack says the game is paused (hle_pack_paused), the menu is on the screen and has the D-pad: Up / Down
 * choose a row, Left / Right change it. The game sees every other button as usual (START ends the pause). */
#ifndef HLE_VITA_CAM_H
#define HLE_VITA_CAM_H
#include <stdint.h>

typedef struct { int invert, sx, sy; } CamOpt;                /* invert: 1 vertical, 2 horizontal; speeds in per cent */
#define CAM_MIN 20
#define CAM_MAX 200
#define CAM_STEP 10

static inline int cam_speed(int v) { return v < CAM_MIN ? CAM_MIN : v > CAM_MAX ? CAM_MAX : v; }
/* one axis, 0x80 = centre: over 100 % full speed comes earlier on the stick (the game's own top speed stays) */
static inline uint8_t cam_axis(uint8_t v, int inv, int pct)
{
    int d = ((int)v - 128) * pct;
    d = d >= 0 ? (d + 50) / 100 : -((-d + 50) / 100);
    if (inv) d = -d;
    d += 128;
    return (uint8_t)(d < 0 ? 0 : d > 255 ? 255 : d);
}
static inline void cam_apply(const CamOpt *o, uint8_t *rx, uint8_t *ry)
{
    *rx = cam_axis(*rx, o->invert & 2, o->sx);
    *ry = cam_axis(*ry, o->invert & 1, o->sy);
}

enum { CK_UP = 1, CK_DOWN = 2, CK_LEFT = 4, CK_RIGHT = 8 };
enum { CAM_ROW_INV_V, CAM_ROW_INV_H, CAM_ROW_SPEED_V, CAM_ROW_SPEED_H, CAM_ROWS };
typedef struct { unsigned prev, eat; int open, row; } CamMenu;
enum { CAM_DRAW = 1, CAM_SAVE = 2, CAM_CLOSE = 4, CAM_OPEN = 8 };

/* one game frame: paused = the game's PAUSE screen is up; down = the D-pad held (CK_*); *pass = what the game gets of
   it. Returns CAM_DRAW (the menu opened or changed), CAM_SAVE (an option changed), CAM_CLOSE (the pause ended),
   CAM_OPEN (it began) */
static inline int cam_menu(CamMenu *m, CamOpt *o, int paused, unsigned down, unsigned *pass)
{
    unsigned hit = down & ~m->prev;
    int r = 0;
    m->prev = down;
    if (paused && !m->open) r |= CAM_DRAW | CAM_OPEN;
    if (!paused && m->open) r |= CAM_CLOSE;
    if (paused && hit) {
        if (hit & CK_UP) m->row = (m->row + CAM_ROWS - 1) % CAM_ROWS;
        if (hit & CK_DOWN) m->row = (m->row + 1) % CAM_ROWS;
        int step = (hit & CK_RIGHT ? CAM_STEP : 0) - (hit & CK_LEFT ? CAM_STEP : 0);
        if (step) {
            CamOpt was = *o;
            switch (m->row) {
            case CAM_ROW_INV_V: o->invert ^= 1; break;
            case CAM_ROW_INV_H: o->invert ^= 2; break;
            case CAM_ROW_SPEED_V: o->sy = cam_speed(o->sy + step); break;
            case CAM_ROW_SPEED_H: o->sx = cam_speed(o->sx + step); break;
            }
            if (was.invert != o->invert || was.sx != o->sx || was.sy != o->sy) r |= CAM_SAVE;
        }
        r |= CAM_DRAW;
    }
    m->open = paused;
    m->eat = paused ? down : m->eat & down;                   /* held past the pause's end: hidden until let go */
    *pass = down & ~m->eat;
    return r;
}
#endif
