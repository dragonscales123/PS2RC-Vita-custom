/* hle_spu2.h - the SPU2 voice model behind the IOP runtime's libsd (see hle_spu2.c) */
#ifndef HLE_SPU2_H
#define HLE_SPU2_H

#include <stdint.h>

void hle_spu2_init(uint8_t *spu_ram, uint32_t size);
/* IopSdOps callbacks (voice = core * 24 + n; addresses in bytes of SPU RAM) */
void hle_spu2_set_param(void *u, unsigned voice, unsigned param, uint16_t value);
void hle_spu2_set_addr(void *u, unsigned voice, unsigned which, uint32_t addr);
uint16_t hle_spu2_get_envx(void *u, unsigned voice);
uint32_t hle_spu2_get_nax(void *u, unsigned voice);
void hle_spu2_key_on(void *u, unsigned core, uint32_t mask24);
void hle_spu2_key_off(void *u, unsigned core, uint32_t mask24);
void hle_spu2_set_irq(void *u, uint32_t addr, int enable);
void hle_spu2_dma_done(void *u, uint32_t addr, uint32_t size);
void hle_spu2_dma_begin(void *u, uint32_t addr, uint32_t size);   /* x_spulazy: catch every voice up first */
void hle_spu2_sync(void);                                          /* x_spulazy: every voice played to now */
uint32_t hle_spu2_endx(unsigned core);
/* play n samples (48 kHz); out = n stereo frames or NULL; returns 1 when the IRQ address was reached */
int hle_spu2_run(unsigned n, int16_t *out);
extern uint64_t hle_spu2_stats[4];     /* samples, ADPCM blocks, IRQs, key ons */

#endif
