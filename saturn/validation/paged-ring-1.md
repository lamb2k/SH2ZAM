# Validation record — 2026-12-22 (ring cache for paged read-only data, paged-ring-1)

`sh2zam/paged_ring_experimental.h` ([guide](../PAGED_RING.md)) serves reads of a paged image from preloaded units and
an on-demand ring through one index. **No console run was done in this repository.** Evidence by tier:

- **HOST:** `paged_ring_exact` makes 47,903,638 checks under GCC 13 and Clang 18 with strict warnings and under Clang
  ASan/UBSan:
  - 1,600,000 generated reads in 400 configurations (1 to 1,024 pages, 4 to 43 slots, blocks of 1, 2 and 4 runs, too few
    tables, failing device reads, resets) equal an independent reference in every pointer, device read and counter;
  - every byte handed out equals the generated image, and so do sampled bytes of every entry;
  - a scripted case for each of the two rules that keep preloaded units and held runs, and the refused settings.

  Controls: the reference with one rule broken must differ from the library, and does for each of the ten (a fill
  that replaces every entry, held runs read again, entries that stay after an eviction, one of two held runs checked,
  an extension over slots in use, no extension, one of two units replaced, a wrong wrap, a second entry ignored, runs
  kept after a failed read).
- **SH-2 build:** compiles with `-m2 -mb -O2 -ffreestanding -Wall -Wextra -Werror` and per-symbol sections (GCC 9.3).
- **Consumer (not this repository, modelled emulator timing):** a Saturn port runs the same two rules in its own loader.
  With them it made about 40 % fewer disc reads than the same program without them. No speed claim is made. That code is
  not the code here; this is a rewrite with settings in place of the port's constants.
- **Not done:** an instruction-model capture and a console execution.
