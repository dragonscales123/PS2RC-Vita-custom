/* hle_life.h - the app's lifecycle policy and the memory cards' save folder, as plain C (no OS calls): the platform
 * (hle/vita/hle_vita_life.c) supplies the clocks, the file operations and the actions; tests/life/ checks the policy
 * and the migration on the host with a POSIX file layer. Ideas from SandstoneDev/PS2RC-Vita (life_core / svc_life,
 * README "Saved games"; PS2RC License 1.2), written anew for this core's clock model.
 *
 * 1. Saves outside the data folder (--cards saves): slot 1's card folder NAME (--memcard NAME, default "memcard") is
 *    <saves root>/NAME instead of <data folder>/NAME, so deleting or replacing the data folder never touches a save.
 *    hle_card_resolve, once at start:
 *      - <saves>/NAME exists: it is the card (a NAME in the data folder too is only logged: never read, never changed);
 *      - else <data>/NAME exists: COPIED (never moved, never deleted) to <saves>/.NAME._ps2rc_mig, every file read back
 *        and compared byte for byte, then the copy renamed to <saves>/NAME; any failure: the copy removed, the run uses
 *        <data>/NAME as before (nothing lost, logged);
 *      - neither: <saves>/NAME made empty (a new card);
 *      - a ".NAME._ps2rc_mig" left by an interrupted start is removed first (only that folder: ours).
 * 2. Power tick (--powertick): whether the platform tells the system "the user is here" now (no dimming / auto-standby).
 * 3. Resume detection: a system sleep stops the process; the platform's clocks tell how.
 */
#ifndef HLE_LIFE_H
#define HLE_LIFE_H

#include <stddef.h>
#include <stdint.h>

/* ------------------------------------------------------------------ file operations (paths absolute) */
typedef void (*HleCmListFn)(void *ctx, const char *name, int is_dir);
typedef struct {
    void *u;                                               /* the platform's context */
    int (*kind)(void *u, const char *path);                /* 0 none, 1 file, 2 directory */
    int (*mkdir)(void *u, const char *path);               /* 0 ok (also: it exists) */
    int (*list)(void *u, const char *dir, HleCmListFn fn, void *ctx);   /* 0 ok; "." / ".." never passed */
    int (*open)(void *u, const char *path, int write);     /* a handle >= 0, < 0 error (write: create / truncate) */
    int (*read)(void *u, int h, void *buf, uint32_t n);    /* bytes, 0 at the end, < 0 error */
    int (*write)(void *u, int h, const void *buf, uint32_t n);
    int (*close)(void *u, int h);                          /* 0 ok (a write is on the card after it) */
    int (*rename)(void *u, const char *from, const char *to);
    int (*remove)(void *u, const char *path);
    int (*rmdir)(void *u, const char *path);
} HleCmFs;

typedef void (*HleLifeLog)(const char *fmt, ...) __attribute__((format(printf, 1, 2)));

enum { HLE_CARD_SAVES = 0, HLE_CARD_NEW = 1, HLE_CARD_MIGRATED = 2, HLE_CARD_DATA_FALLBACK = 3 };
/* writes the card folder to use into out (no trailing '/'); returns HLE_CARD_*. saves_root / data_root: no trailing '/'.
   saves_root's parents are made as needed (each '/'-separated prefix after the device's ':'). */
int hle_card_resolve(const HleCmFs *fs, const char *saves_root, const char *data_root, const char *name, char *out,
                     size_t n, HleLifeLog log);
/* the tree copy + verification (also used by the tests): 0 ok; files / bytes counted */
int hle_card_copy_tree(const HleCmFs *fs, const char *src, const char *dst, unsigned *files, uint64_t *bytes, HleLifeLog log);
int hle_card_compare_tree(const HleCmFs *fs, const char *a, const char *b, HleLifeLog log);   /* 0 same */
void hle_card_remove_tree(const HleCmFs *fs, const char *path);

/* ------------------------------------------------------------------ power tick */
/* --powertick MODE: 0 never (the system's dim / auto-standby timers run as for any app), 1 while a movie plays or the
   controls were used in the last grace_s seconds, never while paused (the old behaviour minus the idle time),
   2 always while running (the old behaviour: no dimming or auto-standby at all). paused: the lifecycle pause. */
int hle_life_tick_due(int mode, uint64_t now_us, uint64_t last_input_us, int movie, int paused, uint32_t grace_s);

/* ------------------------------------------------------------------ resume detection */
/* between two polls of the same thread: d_rtc = the real-time clock's step (runs through a system sleep), d_proc = the
   process clock's step (may stop during it). 1 = the process was asleep / frozen: the clocks disagree by more than
   1.5 s, or the process clock itself stepped more than 10 s (no game-thread work takes that long between two vblanks) */
int hle_life_gap(uint64_t d_rtc_us, uint64_t d_proc_us);

#endif
