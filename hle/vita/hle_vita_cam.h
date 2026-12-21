/* hle_vita_cam.h - the right stick's camera options (hle_vita_pad.c): each axis inverted and scaled, and the keys that
 * change them while the game runs (--camkeys 1). No Vita calls in here: tests/cfg/test_vita_cam.py runs it on the PC.
 *
 * With --camkeys 1, SELECT held turns the D-pad and the face buttons into camera keys; the game does not see them:
 *   Up or Down: vertical inverted on / off           Left or Right: horizontal inverted on / off
 *   Triangle / Cross: vertical speed + / - 10 %      Circle / Square: horizontal speed + / - 10 %
 * SELECT alone still works, but the game gets it when it is let go (CAM_TAP frames long), as only then is it known not
 * to start a camera key. SELECT pressed with L, R or START held goes to the game at once (its own combinations). */
#ifndef HLE_VITA_CAM_H
#define HLE_VITA_CAM_H
#include <stdint.h>

typedef struct { int invert, sx, sy; } CamOpt;                /* invert: 1 vertical, 2 horizontal; speeds in per cent */
#define CAM_MIN 20
#define CAM_MAX 200
#define CAM_STEP 10
#define CAM_TAP 6                                             /* ~0.1 s: the game sees the tap at any frame rate */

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

enum { CK_SELECT = 1, CK_UP = 2, CK_DOWN = 4, CK_LEFT = 8, CK_RIGHT = 16, CK_TRIANGLE = 32, CK_CROSS = 64,
       CK_CIRCLE = 128, CK_SQUARE = 256, CK_OTHER = 512 };    /* OTHER: L, R or START */
#define CK_KEYS (CK_UP | CK_DOWN | CK_LEFT | CK_RIGHT | CK_TRIANGLE | CK_CROSS | CK_CIRCLE | CK_SQUARE)
typedef struct { unsigned prev, eat; int mode, used, dirty, tap; } CamKeys;   /* mode: 1 SELECT held back, 2 passed on */
enum { CAM_CHANGED = 1, CAM_SAVE = 2 };

/* one game frame: `down` = the buttons held (CK_*); *pass = those the game gets. Returns CAM_CHANGED (an option changed)
   and CAM_SAVE (SELECT let go after a change) */
static inline int cam_keys(CamKeys *k, CamOpt *o, unsigned down, unsigned *pass)
{
    unsigned hit = down & ~k->prev;
    int r = 0;
    if (hit & CK_SELECT) { k->mode = down & CK_OTHER ? 2 : 1; k->used = 0; k->tap = 0; }
    if (k->mode == 1 && down & CK_SELECT) {
        unsigned h = hit & CK_KEYS;
        if (h) {
            CamOpt was = *o;
            if (h & (CK_UP | CK_DOWN)) o->invert ^= 1;
            if (h & (CK_LEFT | CK_RIGHT)) o->invert ^= 2;
            if (h & CK_TRIANGLE) o->sy = cam_speed(o->sy + CAM_STEP);
            if (h & CK_CROSS) o->sy = cam_speed(o->sy - CAM_STEP);
            if (h & CK_CIRCLE) o->sx = cam_speed(o->sx + CAM_STEP);
            if (h & CK_SQUARE) o->sx = cam_speed(o->sx - CAM_STEP);
            k->eat |= h;
            k->used = 1;
            if (was.invert != o->invert || was.sx != o->sx || was.sy != o->sy) k->dirty = 1;
            r |= CAM_CHANGED;                                 /* (at a limit too: the panel shows it) */
        }
    }
    if (!(down & CK_SELECT)) {
        if (k->mode == 1) {
            if (!k->used) k->tap = CAM_TAP;
            if (k->dirty) r |= CAM_SAVE;
            k->dirty = 0;
        }
        k->mode = 0;
    }
    k->eat &= down;                                           /* a camera key stays hidden until it is let go */
    *pass = down & ~k->eat;
    if (k->mode == 1) *pass &= ~(unsigned)CK_SELECT;
    if (k->tap > 0) { k->tap--; *pass |= CK_SELECT; }
    k->prev = down;
    return r;
}
#endif
