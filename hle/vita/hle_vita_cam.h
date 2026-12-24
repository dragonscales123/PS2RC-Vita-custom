/* hle_vita_cam.h - the right stick's camera options (hle_vita_pad.c): each axis inverted and scaled, and the menu that
 * changes them on the game's PAUSE screen. No Vita calls in here: tests/cfg/test_vita_cam.py runs it on the PC.
 *
 * While the pack says the game is paused (hle_pack_paused), the menu is on the screen and has the D-pad: Up / Down
 * choose a row, Left / Right change it. The game sees every other button as usual (START ends the pause).
 * The last of the camera rows is the picture's sharpness. Below the camera rows: one row per cheat of the pack (hle_pack_cheats). Right adds its step, Left takes back what was
 * added in this pause; held, both repeat, ten times the step after a while. */
#ifndef HLE_VITA_CAM_H
#define HLE_VITA_CAM_H
#include <stdint.h>

typedef struct { int invert, sx, sy, sharp; } CamOpt;         /* invert: 1 vertical, 2 horizontal; speeds in per cent;
                                                                 sharp: the picture (--sharp), 0-3 */
#define SHARP_MAX 3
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
enum { CAM_ROW_INV_V, CAM_ROW_INV_H, CAM_ROW_SPEED_V, CAM_ROW_SPEED_H, CAM_ROW_SHARP, CAM_ROWS };
#define CHEAT_WAIT 24                                         /* samples held before a cheat row repeats, */
#define CHEAT_EVERY 4                                         /* then one step each so many, */
#define CHEAT_FAST 96                                         /* from here on tenfold */
typedef struct { unsigned prev, eat; int open, row, held, cheats, steps; } CamMenu;   /* cheats: how many rows (set by
                                                                 the caller); steps: CAM_CHEAT's steps, + or - */
enum { CAM_DRAW = 1, CAM_SAVE = 2, CAM_CLOSE = 4, CAM_OPEN = 8, CAM_CHEAT = 16 };

/* one game frame: paused = the game's PAUSE screen is up; down = the D-pad held (CK_*); *pass = what the game gets of
   it. Returns CAM_DRAW (the menu opened or changed), CAM_SAVE (an option changed), CAM_CLOSE (the pause ended),
   CAM_OPEN (it began), CAM_CHEAT (cheat row - CAM_ROWS: m->steps steps) */
static inline int cam_menu(CamMenu *m, CamOpt *o, int paused, unsigned down, unsigned *pass)
{
    unsigned hit = down & ~m->prev;
    const int rows = CAM_ROWS + m->cheats;
    int r = 0;
    m->prev = down;
    m->steps = 0;
    if (paused && !m->open) r |= CAM_DRAW | CAM_OPEN;
    if (!paused && m->open) r |= CAM_CLOSE;
    if (paused && hit) {
        if (hit & CK_UP) m->row = (m->row + rows - 1) % rows;
        if (hit & CK_DOWN) m->row = (m->row + 1) % rows;
        int step = (hit & CK_RIGHT ? CAM_STEP : 0) - (hit & CK_LEFT ? CAM_STEP : 0);
        if (step && m->row < CAM_ROWS) {
            CamOpt was = *o;
            switch (m->row) {
            case CAM_ROW_INV_V: o->invert ^= 1; break;
            case CAM_ROW_INV_H: o->invert ^= 2; break;
            case CAM_ROW_SPEED_V: o->sy = cam_speed(o->sy + step); break;
            case CAM_ROW_SPEED_H: o->sx = cam_speed(o->sx + step); break;
            case CAM_ROW_SHARP:
                o->sharp += step > 0 ? 1 : -1;
                o->sharp = o->sharp < 0 ? 0 : o->sharp > SHARP_MAX ? SHARP_MAX : o->sharp;
                break;
            }
            if (was.invert != o->invert || was.sx != o->sx || was.sy != o->sy || was.sharp != o->sharp) r |= CAM_SAVE;
        }
        r |= CAM_DRAW;
    }
    {   /* a cheat row: the press, then repeats while the same direction stays held */
        unsigned lr = down & (CK_LEFT | CK_RIGHT);
        if (!paused || m->row < CAM_ROWS || (lr != CK_LEFT && lr != CK_RIGHT) || hit & (CK_UP | CK_DOWN)) m->held = 0;
        else if (hit & lr) m->held = 1;
        else if (m->held) m->held++;
        if (m->held == 1 || (m->held > CHEAT_WAIT && m->held % CHEAT_EVERY == 0)) {
            m->steps = (m->held >= CHEAT_FAST ? 10 : 1) * (lr == CK_RIGHT ? 1 : -1);
            r |= CAM_CHEAT | CAM_DRAW;
        }
    }
    m->open = paused;
    m->eat = paused ? down : m->eat & down;                   /* held past the pause's end: hidden until let go */
    *pass = down & ~m->eat;
    return r;
}
#endif
