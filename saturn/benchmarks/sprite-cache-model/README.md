# sprite-cache instruction model

Executes the compiled big-endian SH-2 object code of the slot cache requests
([`sprite_cache_experimental.h`](../../include/sh2zam/sprite_cache_experimental.h), contract tags
`sprite-cache-1` and `sprite-cache-2`) in the same unmodified Yabause SH-2 interpreter as
[`sh2-model`](../sh2-model/README.md) (pinned commit
`7e38821dbac265490f115e163c523a939acda759`, flat RAM, no caches, no wait states, no bus
contention). **Cycle numbers are MODELLED. They are not Saturn measurements, not
whole-frame timings, and not emulator-system timings.**

- [`bridge.c`](bridge.c) links `sh2z_scache_get` (the control), `sh2z_scache_get_at`,
  `sh2z_scache_get_indexed` and `sh2z_scache_find`.
- [`sprite_cache_harness.c`](../sh2-model/sprite_cache_harness.c) reuses the loader and call wrapper of
  `sh2-model/harness.c`, which checks the stack, callee-saved registers and SR.S after every call.
- **Verification before timing.** `SPRITE_CACHE_VERIFY` (default 4000) sets the frames of random requests
  per request form. After every call the result, slot, remembered word, every slot record and all four
  counters must equal the host build's; any mismatch exits non-zero.
- **Cost.** Each row is one call on a full pool of one size class. In a hit row the middle slot holds the
  key; in a miss row the middle slot is the one replaced.

The cell4z decoder in the same source is not measured here; its figures are in the
[guide](../../SPRITE_CACHE.md#measurements).

CI builds and runs the suite (`.github/workflows/sh2-cross.yml`). Locally, with the library objects in
`build/sh2/`:

```sh
SH2Z_CC=sh2eb-elf-gcc SH2Z_OBJDUMP=sh2eb-elf-objdump SH2Z_NM=sh2eb-elf-nm \
  bash saturn/benchmarks/sprite-cache-model/ci.sh build
bash saturn/benchmarks/sprite-cache-model/ci.sh model
```

`results.json` is the committed capture: it records the source commit, the ELF SHA-256, the
toolchain and the Yabause commit, from the `sh2-compile-evidence` artifact of the CI run named in the
"Record the sprite-cache-2 capture" commit.
