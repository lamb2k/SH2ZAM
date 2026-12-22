# cell4z-fast instruction model

Executes the compiled big-endian SH-2 object code of the faster cell4z decoder
([`cell4z_fast_experimental.h`](../../include/sh2zam/cell4z_fast_experimental.h), contract tag
`cell4z-fast-1`) in the same unmodified Yabause SH-2 interpreter as
[`sh2-model`](../sh2-model/README.md) (pinned commit
`7e38821dbac265490f115e163c523a939acda759`, flat RAM, no caches, no wait states, no bus
contention). **Cycle numbers are MODELLED. They are not Saturn measurements, not
whole-frame timings, and not emulator-system timings.**

## What runs

- [`bridge.c`](bridge.c) links the library's `sh2z_cell4z_fast_decode` and, as the control,
  `sh2z_cell4z_decode` on the same stream. Both table builders run on the SH-2 too.
- [`cell4z_fast_harness.c`](../sh2-model/cell4z_fast_harness.c) reuses the loader and call wrapper
  of `sh2-model/harness.c`, which checks the stack, callee-saved registers and SR.S after every
  call. Cells and codes come from the seeded generator in
  [`tests/cell4z_fixture.h`](../../tests/cell4z_fixture.h); no game data is used.
- **Verification before timing.** `CELL4Z_FAST_VERIFY` (default 200) sets the cells per kind. Every
  output word, `bits_used` and the return value of both SH-2 decoders must equal the encoded pixels
  and the host build. Each cell is then cut short, damaged and replaced by noise: the three decoders
  must end alike, and the highest stream address the SH-2 read must stay below `readable`. Any
  mismatch exits non-zero before a timing is printed.
- **Cost.** Each row is 32 cells of 64 x 48 pixels of one kind, with codes fitted to that kind;
  `speedup` is the control's cycles per pixel over the library's.

## Reproduce

CI builds the ELF with the Yaul project's pinned toolchain image (`.github/workflows/sh2-cross.yml`)
and runs the model on the Linux runner. Locally, with the library objects in `build/sh2/`:

```sh
SH2Z_CC=sh2eb-elf-gcc SH2Z_OBJDUMP=sh2eb-elf-objdump SH2Z_NM=sh2eb-elf-nm \
  bash saturn/benchmarks/cell4z-fast-model/ci.sh build
bash saturn/benchmarks/cell4z-fast-model/ci.sh model
```

`results.json` is the committed capture: it records the source commit, the ELF
SHA-256, the toolchain and the Yabause commit, from the `sh2-compile-evidence` artifact of the CI
run named in the "Record the cell4z-fast-1 capture" commit.
