# Validation record — 2026-12-22 (VDP2 perspective plane, coefficient table and line window, rbg-plane-1)

`sh2zam/rbg_plane_experimental.h` ([guide](../RBG_PLANE.md)) makes the rotation parameter table of a textured plane in
perspective, the reciprocal coefficient table it reads and the line window that cuts it to a polygon. New files only.
**No console or emulator run was done.** Evidence by tier:

- **HOST:** `rbg_plane_exact` passes under GCC and Clang Release with `SH2Z_STRICT=ON` and under ASan/UBSan (237,520
  checks). `tests/rbg_plane_oracle.h` holds the references:
  - 3,997 random cameras and planes: a dot-by-dot model of the VDP2's rotation read-out, written from its documented
    equations with fields cut to the hardware's bits, against the ray's hit on the plane in binary64. All 59,059,575 texel
    coordinates compared are inside the bound in the guide (worst 0.911 of it); dots whose bound exceeds half a period are
    skipped, since any texel would pass there;
  - the field offsets of the 96-byte table, and all 32,768 coefficients within half a unit of 1 / (4 depth);
  - 40,000 polygons, 7,051,758 lines: exact rational crossings per line. 436 lines differ, all by one dot and all
    within the documented distance of a dot's centre. The `_divu` form is bit-identical;
  - refusals leave the outputs untouched: bad periods, sizes, focal lengths and centres, points on a line, a plane through
    the eye, coordinates and clips out of range.
- **Controls (9 of 9 caught):** a matrix element, the depth step and the depth start slightly off, a flipped axis and an
  offset by a wrong period; a polygon moved by 1/100 dot, lines sampled at their top, a vertex left out, a line one dot
  too wide.
- **MODELLED:** the SH-2 instruction model ([README](../benchmarks/rbg-plane-model/README.md)) agrees with the host build bit
  for bit on 400 planes (16 refused), 800 windows and every seventh coefficient. The plane costs about 19,200 cycles; a
  window 7,900 to 19,600 against 48,700 to 152,100 for crossing every line with every edge. The numbers are the committed
  [results](../benchmarks/rbg-plane-model/results.json), captured by
  [CI run 51179160903](https://github.com/lamb2k/SH2ZAM/actions/runs/51179160903) (push run on ebfe034), equal value for
  value to the local run (same ELF SHA-256).
- **SH-2 build:** compiled C; needs libgcc's 64-bit divide and shift helpers, no libc.
- **Not done:** console or emulator execution of the table, the coefficient mode or the window; VRAM cycle patterns.
