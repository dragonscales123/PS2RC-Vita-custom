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
- `vita-elf-create` appends its SCE data to the text segment; when the text ends within ~3 KB of the next 64 KB
  boundary (where the linker script starts the data segment) it fails with "Cannot allocate N bytes for SCE data
  at end of segment 0; segment 1 overlaps". `mk/Makefile.vita` relinks with an 8 KB pad when the gap is < 8 KB.

## vitaGL (r1488, the VitaSDK package) - found by disassembling the library

- `vglInitExtended` / `vglInitWithCustomSizes` return value is NOT a success flag: 1 means the requested size was
  larger than the display's maximum framebuffer (and was adjusted), 0 otherwise. Treating 0 as failure leaves the
  boot splash spinning forever (it is cleared by the first scene, `scene_reset`).
- The splash screen runs on its own thread from init until the app's first frame.
- `glTexSubImage2D` is copy-on-write: new storage, a CPU copy of the whole old texture, the update, the old storage
  freed later. Costs a full-texture copy per call however small the update, and a framebuffer object attached to the
  texture keeps the old storage (two double-buffered frame buffers drifted apart: flickering text). Re-attaching the
  texture after the update, with `glFinish` before it (pending GPU draws into the old storage), keeps them coherent.
- No `glBlendColor` / constant blend factors.
- The GLSL to Cg translator crashed (in SceGxm, from `glLinkProgram`) on a fragment shader Mesa accepts; shaders given
  directly as Cg (`GL_CG_VERTEX_SHADER_EXT` / `GL_CG_FRAGMENT_SHADER_EXT`) work. Cg reserves `pass` (and the other
  CgFX words) as keywords; a failed compile gives an empty info log.
- The runtime shader compiler needs `ur0:data/libshacccg.suprx` (vitaShaRK also tries `ur0:data/external/`).
- Link needs `-lstdc++` (its GLSL preprocessor) and `-lSceAppMgr_stub` (budget info, shared framebuffer).

## GPU back-end measurements (FF12, PS Vita 2000, 444 MHz, one core)

- Software GS drawing: 2.6 % of real speed at the title; nothing drawn (front end only): ~12 %.
- vitaGL back-end, first working build: title ~20 %, storybook 18-31 %, 3D scene 1.5-3 %. vitaGL's draw calls and
  state were ~3 % of the run; GS-memory traffic (uploads, texture decode, read-backs, render-target syncs) > 50 %,
  VU1 + VIF1 ~ 23 %.

## sceGxm + vitaShaRK (found by disassembling libvitashark.a)

- `shark_compile_shader_extended(src, &size, ...)` reads `*size` as the source length on input and writes the program
  size on output. `*size = 0` compiles an empty source: the compiler reports only "fatal internal error" (line -1).
- `shark_init(NULL)` loads `ur0:data/libshacccg.suprx`; vitaGL also tries `ur0:data/external/libshacccg.suprx`.

## sceGxm back-end, first hardware runs (2026-10-16)

- Render targets keep their contents between scenes (GXM loads the colour surface): no flicker, menus correct.
- First GXM build vs vitaGL at the same point (~650 s): same overall pace. Read-backs 77 s -> 17 s (memcpy from
  CDRAM after sceGxmFinish), texture decode 93 -> 77 s, render-target uploads 94 -> 178 s (a GPU wait per upload).
  Since build 1016-1748 uploads are drawn in by the GPU from a staging copy (no wait); `--rtsync 2` = CPU write.
