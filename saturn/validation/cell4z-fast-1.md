# Validation record — 2026-12-22 (faster cell4z decoder, cell4z-fast-1)

`sh2zam/cell4z_fast_experimental.h` ([guide](../CELL4Z_FAST.md)) decodes `sprite-cache-1` cell4z streams with a table of
pixel pairs. No existing contract or object changed. **No console run was done.** Evidence by tier:

- **HOST:** `cell4z_fast_exact` passes under GCC and Clang Release with `SH2Z_STRICT=ON` and under ASan/UBSan (39,628
  checks). The host runs the portable form; the SH-2 assembly is checked in the model below.
  - 2,400 generated cells of four kinds (banded shapes, flat areas, noise, sparse pixels), with codes fitted to one kind
    and with 60 sets of random complete codes: every pixel equals the pixel that was encoded, `bits_used` equals the encoded
    length and the word after the cell is untouched;
  - 28,800 cut, damaged and random streams in exact-size heap allocations end as `sh2z_cell4z_decode` ends them (2,330
    decode, the rest are refused), with the same words and bits, and no read outside the buffer;
  - contexts with a single one-bit code, bad sizes, and eight refused table builds that write nothing.
- **Controls (4 of 4 caught):** a fast table with every pixel pair, every next context, every single's bit count or every
  run length changed fails the same cell test.
- **MODELLED:** the SH-2 instruction model ([README](../benchmarks/cell4z-fast-model/README.md)) runs both SH-2 decoders on
  800 generated cells (693,360 pixels) and 2,400 hostile streams. Every word, bit count and return value equals the encoded
  pixels, the base decoder and the host build, and no stream read passes the readable bytes. 13.5 to 23.8 cycles a pixel
  against 20.7 to 33.7 for the base decoder on the three sprite-like kinds (1.08 to 1.93 times faster), and 46.6 against
  40.8 on uniform noise, where it is **slower**. The numbers are the
  committed [results](../benchmarks/cell4z-fast-model/results.json), captured by
  [CI run 51175966640](https://github.com/lamb2k/SH2ZAM/actions/runs/51175966640) (push run on bc7d1af), equal value for
  value to the local run (same ELF SHA-256).
- **SH-2 build:** hand-written row loop in its own section; 1,700 bytes of text with the C around it; no libc call.
- **Not done:** console execution, cache, wait-state or VRAM contention costs, and any frame measurement.
