/* hle_ctx_vita.S - guest-thread context switch of the Vita platform layer (hle_vita.c).
 *
 *   void hle_plat_ctx_swap(hle_hostctx *save, hle_hostctx *load)
 *
 * Saves the AAPCS callee-saved state (r4-r11, sp, lr, d8-d15) into *save and resumes *load. A context made by
 * hle_plat_ctx_make starts with sp = the top of its stack and lr = its entry function (bx: ARM or Thumb). FPSCR is
 * not switched: every coroutine runs with the same R5900 FPU mode (round toward zero, flush-to-zero), set once. */
    .syntax unified
    .arm
    .text
    .align 2
    .global hle_plat_ctx_swap
    .type hle_plat_ctx_swap, %function
hle_plat_ctx_swap:
    mov     r12, sp
    stmia   r0!, {r4-r11, r12, lr}
    vstmia  r0, {d8-d15}
    ldmia   r1!, {r4-r11, r12, lr}
    vldmia  r1, {d8-d15}
    mov     sp, r12
    bx      lr
    .size hle_plat_ctx_swap, . - hle_plat_ctx_swap
