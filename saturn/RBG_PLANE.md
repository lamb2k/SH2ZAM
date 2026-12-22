# VDP2 perspective plane (experimental, contract tag `rbg-plane-1`)

[`rbg_plane_experimental.h`](include/sh2zam/rbg_plane_experimental.h) sets up a VDP2 rotation background as a
textured plane in perspective: a floor, a ceiling or a cloud layer, seen by a camera that may pitch, yaw and roll. The
VDP2 then draws the layer without any VDP1 commands or CPU fill.

| Call | Makes | When |
| --- | --- | --- |
| `sh2z_rbg_plane` | the 96-byte rotation parameter table | once a frame |
| `sh2z_rbg_window`, `sh2z_rbg_window_divu` | a line window that cuts the layer to a convex polygon | once a frame, if the plane is finite or shows its horizon |
| `sh2z_rbg_coefficient` | one entry of the reciprocal table (32,768 long words, 128 KB) | offline or at load; one table serves every camera |

Nothing selects it by default. Nothing here touches a VDP2 register or VRAM. Integer only, reentrant, no libc.

## Use

```c
/* three corners of the floor in view space (x right, y up, z forward), and their texels in 1/32 */
const sh2z_rbg_view_t view = {{fx, fy}, {cx, cy}, 320, 224};
const uint16_t period[2] = {512, 512};
sh2z_rbg_table_t table;
uint16_t window[224][2];

show = sh2z_rbg_plane(&table, &view, corner, texel, period, 0);
/* the floor's outline, clipped to the near plane and projected (view_experimental.h) */
show = show && sh2z_rbg_window(window, 224, clip, outline, n, &lines) && lines;
/* in vertical blank: copy both to VRAM, or turn the layer off */
```

- Coefficient mode 0, two-word data, table at coefficient address 0. For another place add its first entry `<< 16` to
  `coefficient_start`.
- **Cut the horizon.** Past it the plane behind the eye shows, mirrored. The 32 table entries around it are transparent.
- `index` returns the entries the screen reads. A camera that never crosses the horizon reads one half of the table.
- `period` is the texture's repeat. The texel offset is reduced by whole periods, which keeps the matrix inside the
  hardware's -8 to 8 and has no visible effect.

## Accuracy

With `k` the coefficient of a dot (0.25 at the farthest corner of the depth range, rising towards the horizon) and `u`
its texel coordinate, a texel is off by at most

    1.1 |u| |k| (0.5 + (w + h) / 2048) / 2048  +  |k| ((w + h) / 2 + 1024) / 2048

The first term is the depth: half a table entry, and two steps rounded to 1/1024 entry. The second is the matrix,
rounded to 1/1024. Both are the hardware's resolution; the largest error seen in the tests is 0.91 of this bound. Near the horizon `k`
is large and textures shimmer, so fade or cover the last lines.

The window's ends equal the exact crossings, except where a crossing lies within `(height + 1) / 65536` dot of a dot's
centre: 436 of 7,051,758 lines in the test, each by one dot.

## Cost

MODELLED cycles (executed SH-2 instructions, flat RAM, no caches or wait states; not Saturn timing), means over 64 random
cases, 224 lines:

| | Library | `_divu` | Every line against every edge |
| --- | ---: | ---: | ---: |
| `sh2z_rbg_plane` | 19,170 | | |
| window, 4 vertices, most of the screen | 19,565 | 18,615 | 152,129 |
| window, 4 vertices, 10 to 40 lines radius | 9,302 | 7,868 | 48,681 |
| window, 6 vertices, 60 to 200 lines radius | 17,870 | 16,031 | 127,534 |

19,170 cycles are 0.67 ms at 28.6 MHz, mostly 64-bit divisions in software. See the
[instruction model](benchmarks/rbg-plane-model/README.md) and the [validation record](validation/rbg-plane-1.md).

**No console or emulator run of this library code was done.** The VDP2's read-out is modelled in the tests from its
documented equations. The table layout, coefficient mode 0 and the window units (including that a start right of the end
is an empty line) are assumptions until confirmed on hardware.
