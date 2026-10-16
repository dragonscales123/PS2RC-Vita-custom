# PS Vita target: rules confirmed on hardware

Things learned the hard way, with the evidence. Hardware: PS Vita 2000 (henkaku/enso), VitaSDK gcc 15.2.0.

## System calls need sp inside the calling thread's stack

- Symptom: crash at the `svc` of `sceIoWrite` (fflush of the log), coroutine stack allocated with `memalign` from
  the newlib heap. An earlier build died with newlib's `assertion "Balloc succeeded"` from the same setup.
- Evidence: core dump, PC = `sceIoWrite+0x8`, stack `hle_milestone -> __sflush_r -> _write_r`, sp in the heap.
- Fix: the emulator runs in a thread created with a 24 MB stack; every coroutine stack is carved from the
  bottom of that stack (`hle/vita/hle_vita.c`, `hle_plat_stack_alloc`).
- Exact kernel rule: Unknown (not found documented); bounds check against the thread stack is the working
  assumption.

## Reading a core dump without vita-parse-core

- `.psp2dmp` is a gzip'd ELF core. PT_NOTE entries: `THREAD_REG_INFO` (per thread: id, r0-r15, cpsr),
  `MODULE_INFO` (the app is listed as `ps2rc.elf` with its text and data load addresses), `TTY_INFO2` (the
  console, including newlib assert text and kernel memory errors).
- The app is relocated: text was loaded at 0x8103C000 (ELF says 0x81000000), data at 0x83A00000 (ELF
  0x83950000). Subtract the shift before looking up `arm-vita-eabi-nm -n` symbols.

## Memory

- newlib's heap is one fixed block of `_newlib_heap_size_user` allocated at start-up; it does not grow.
- 160 MB heap + 50 MB eboot left about 15 MB free in ScePhyMemPartGame (kernel message on a 16 MB request).
- The host build of FF12 uses about 38 MB of heap (32 MB is guest RAM), flat over a 15-minute run.

## Executable size

- An eboot of 50 MB (43 MB of text) loads and runs as a normal app.
