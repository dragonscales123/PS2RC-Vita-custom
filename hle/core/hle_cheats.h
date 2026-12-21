/* hle_cheats.h - the cheat engine: a PCSX2 .pnach applied to guest RAM once per vblank (hle_cheats.c).

   The player's file is the only control: every uncommented `patch=` line of an EE patch is on (PCSX2's format; raw /
   decrypted codes, e.g. a GameHacking.org export). No file: nothing changes. Where the file is looked for:
     Vita   ux0:data/ps2rc/<pack>/cheats.pnach (the data folder)          --pnach NAME: another file in the data folder
     host   none                                                         --pnach FILE
   --cheats 0 switches every cheat off (the file is not even read; for bug triage).

   Data codes (the CodeBreaker / raw types PCSX2 handles in "extended" lines: 0/1/2 writes, 3 increment / decrement,
   4 serial write, 5 copy, 6 pointer write, 7 bitwise, D / E conditions incl. the skip counts; plus the byte / short /
   word / double (and big-endian) patch types) are applied at the start of every vblank on the game thread, with
   PCSX2's semantics (Patch.cpp handle_extended_t: one state per [group], the group's lines in file order).

   Program-patch codes (writes into the translated code range, the pack's [memory] code): the code is C, and on the
   PSP / Vita that range of guest RAM holds runtime buffers, so such writes are refused and logged once - unless the
   translation built the code in (ps2rc/pipeline/cheats.py, the pack's [translate] cheats list): then the write turns
   on the cheat's translated version (rc_cheat_bits) once every word of that cheat has been written.

   Native cheats (the game pack's own C version of a cheat, e.g. a hook with the intended effect where the public code
   is wrong for this disc): the pack lists them in hle_pack_cheat_natives(); a [group] of the file whose name matches
   (case-insensitive) or that writes one of the native's patch words turns the native's flag on at init, and that
   group's lines are then not applied (the native replaces them). No matching group: the flag stays 0. */
#ifndef HLE_CHEATS_H
#define HLE_CHEATS_H
#include <stdint.h>

extern int hle_cheats_active;            /* a file with active lines was read and cheats are not switched off */
extern uint32_t rc_cheat_bits;           /* bit k: built-in program-patch cheat k on (read by the translated code) */

typedef struct {
    const char *name;                    /* the cheat's [group] name in the public file */
    uint32_t addr, value;                /* one of its patch words (address, value; 0, 0: match by name only) */
    int *on;                             /* set to 1 when the file asks for it */
} HleCheatNative;
const HleCheatNative *hle_pack_cheat_natives(int *n);   /* weak: the pack's native cheats (none if absent) */

int hle_cheats_arg(int argc, char **argv, int *i);   /* --cheats 0|1, --pnach FILE: 1 if it took the option */
void hle_cheats_init(const char *data_dir);          /* after the options; data_dir: the platform's data folder or
                                                         NULL (no default file) */
void hle_cheats_vblank(void);                        /* the start of every vblank (core hle_sched.c), game thread */

#endif
