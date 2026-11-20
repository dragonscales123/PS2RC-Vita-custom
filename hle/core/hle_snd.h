/* hle_snd.h - the game's sound as heard: a native mixer fed by the SPU2 voice model's inputs (see hle_snd.c) */
#ifndef HLE_SND_H
#define HLE_SND_H

#include <stdint.h>

/* 0 = off (the voice model runs state-only, nothing is heard), 1 = on. The platform sets it before the IOP starts
   (Vita --snd; host env PS2RC_SND=1 or PS2RC_SND_WAV=<file>); -1 = not decided (off) */
extern int hle_snd_opt;
extern int hle_snd_on;                         /* the mixer is recording (hle_snd_init succeeded) */

/* core registers the mixer follows (libsd's core parameters, switches, attributes), pushed when they change */
enum {
    SND_CR_MMIX, SND_CR_MVOLL, SND_CR_MVOLR, SND_CR_EVOLL, SND_CR_EVOLR, SND_CR_AVOLL, SND_CR_AVOLR, SND_CR_BVOLL,
    SND_CR_BVOLR, SND_CR_VMIXL, SND_CR_VMIXR, SND_CR_VMIXEL, SND_CR_VMIXER, SND_CR_PMON, SND_CR_NON, SND_CR_FXON,
    SND_CR_FXMODE, SND_CR_FXDEPL, SND_CR_FXDEPR, SND_CR_FXDELAY, SND_CR_FXFEED, SND_CR_N
};

/* the platform: kick = commands wait for the mixer thread (also: wake it now for a barrier); NULL = no thread, the
   producer runs the mixer itself at every RUN (host). out = the mixer's 48 kHz stereo output, on the mixer's thread. */
typedef struct HleSndPlat {
    void (*kick)(void);
    void (*out)(const int16_t *stereo48, unsigned frames);
    uint64_t (*cpu_us)(void);                  /* optional: the calling thread's CPU time, us (x_sndprof's stage split) */
} HleSndPlat;
void hle_snd_set_plat(const HleSndPlat *p);

int hle_snd_init(uint8_t *spu_ram, uint32_t ram_size);   /* hle_iop_rt_init: 1 = on (allocations made) */

/* producer: the game thread, in the order the voice model sees them */
void hle_snd_param(unsigned voice, unsigned param, uint16_t value);
void hle_snd_addr(unsigned voice, unsigned which, uint32_t addr);
void hle_snd_key(unsigned core, uint32_t mask24, int on);
void hle_snd_creg(unsigned core, unsigned id, uint32_t value);   /* only when it changed (the caller compares) */
void hle_snd_ram_write(uint32_t addr, uint32_t size);            /* SPU RAM was written: the bytes to the mixer's copy */
void hle_snd_run(unsigned n);                                   /* the model plays n samples now */

/* consumer: the mixer thread (or the producer with no kick); returns the frames rendered */
unsigned hle_snd_pump(void);
/* samples the game has played that the mixer has not rendered yet (any thread) */
uint32_t hle_snd_backlog(void);
/* the mixer's view of a voice for a check against the voice model (host): on, phase, env, nax */
void hle_snd_voice_state(unsigned i, int *on, int *phase, int32_t *env, uint32_t *nax);
void hle_snd_report(void);

#endif
