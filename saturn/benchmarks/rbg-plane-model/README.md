# rbg-plane instruction model

Executes the compiled big-endian SH-2 object code of the VDP2 perspective plane
([`rbg_plane_experimental.h`](../../include/sh2zam/rbg_plane_experimental.h), contract tag `rbg-plane-1`) in the same
unmodified Yabause SH-2 interpreter as [`sh2-model`](../sh2-model/README.md) (pinned commit
`7e38821dbac265490f115e163c523a939acda759`, flat RAM, no caches, no wait states, no bus contention; the divider model of
`sh2-model/divider_model.h`). **Cycle numbers are MODELLED. They are not Saturn measurements, not whole-frame timings,
and not emulator-system timings.** The VDP2 itself is not modelled here.

- [`bridge.c`](bridge.c) links the library calls and `window_plain`, a control that crosses every line with every edge.
- [`rbg_plane_harness.c`](../sh2-model/rbg_plane_harness.c) reuses the loader and call wrapper of
  `sh2-model/harness.c`, which checks the stack, callee-saved registers and SR.S after every call. Planes and polygons
  come from a seeded generator.
- **Verification before timing.** `RBG_PLANE_VERIFY` (default 400) sets the random planes and polygons. Tables, entry
  ranges, windows, line counts, refusals and every seventh coefficient must equal the host build's bit for bit; any
  mismatch exits non-zero. `tests/test_rbg_plane.c` checks the host build against independent references.
- **Cost.** Each row is the mean, lowest and highest of 64 random cases.

CI builds and runs the suite (`.github/workflows/sh2-cross.yml`). Locally, with the library objects in `build/sh2/`:

```sh
SH2Z_CC=sh2eb-elf-gcc SH2Z_OBJDUMP=sh2eb-elf-objdump SH2Z_NM=sh2eb-elf-nm \
  bash saturn/benchmarks/rbg-plane-model/ci.sh build
bash saturn/benchmarks/rbg-plane-model/ci.sh model
```

`results.json` is the committed capture: it records the source commit, the ELF SHA-256, the toolchain and the
Yabause commit, from the `sh2-compile-evidence` artifact of the CI run named in the "Record the rbg-plane-1 capture"
commit.
