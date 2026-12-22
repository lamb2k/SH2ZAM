# Faster cell4z decoding (experimental, contract tag `cell4z-fast-1`)

[`cell4z_fast_experimental.h`](include/sh2zam/cell4z_fast_experimental.h) decodes the
[cell4z](SPRITE_CACHE.md#cell4z) streams of `sprite-cache-1` with fewer SH-2 cycles. The stream
format, the code lengths and the results are unchanged: a pack made for `sh2z_cell4z_decode` needs
no rebuild, and the two decoders can be swapped call by call.

Nothing selects it by default. It is integer-only, reentrant and allocation-free, and calls no libc.

## Use

```c
static uint8_t arena[ARENA_BYTES];
static uint8_t fast[SH2Z_CELL4Z_FAST_BYTES] __attribute__((aligned(4)));     /* 3,456 bytes, kept */
uint8_t scratch[SH2Z_CELL4Z_FAST_SCRATCH];                                   /* 1,024 bytes, load time only */
sh2z_cell4z_tables_t t;

if (!sh2z_cell4z_build(arena, sizeof arena, lengths, &t)) refuse();
if (!sh2z_cell4z_fast_build(fast, scratch, lengths, arena, &t)) refuse();

ok = sh2z_cell4z_fast_decode(slot, w, h, stream, readable, arena, &t, fast, &bits);
```

- The vlc-2 tables in `arena` stay in use. On SH-2 the fast table holds addresses inside `arena`, so
  build it where it is used and leave `arena` in place.
- Keep `fast` and `arena` in work RAM. Tables in the cartridge cost wait states on every step.
- The bounds rule is `sh2z_cell4z_decode`'s: a row is started only if it cannot read past
  `readable`, whatever the stream holds. The last stream of a buffer needs `SH2Z_CELL4Z_SLACK`.

## How it works

The base decoder takes one table step per symbol. The fast table is indexed by the context (the
previous pixel) and the next six stream bits, and gives:

| Entry | When | Step |
| --- | --- | --- |
| pair | two pixels, both codes within the six bits | both pixels, one shift, one refill test |
| single | one pixel, then a run or a code that does not fit | one pixel |
| run | a transparent run with a code of at most six bits | its length |
| none | a code longer than six bits | the vlc-2 step |

A pair entry already holds both pixels as one byte, so a word of output takes two pair steps. The
last pixel of a row always takes the vlc-2 step, since a pair would cross the row end.

## Cost

MODELLED cycles per pixel (executed SH-2 instructions, flat RAM, no caches or wait states; not
Saturn timing), 32 generated 64 x 48 cells of each kind, with codes fitted to the kind:

| Cells | `sh2z_cell4z_decode` | `sh2z_cell4z_fast_decode` | Ratio |
| --- | ---: | ---: | ---: |
| banded shape on a transparent ground | 20.65 | 13.50 | 1.53 |
| long flat areas | 33.65 | 17.46 | 1.93 |
| single pixels between short gaps | 25.80 | 23.79 | 1.08 |
| uniform random pixels | 40.76 | 46.56 | **0.88** |

**It is slower on noise.** When most codes are longer than about three bits the pair test is wasted
work. Art with flat areas and outlines gains; measure dithered art before choosing. Building the
fast table costs about 0.38 million cycles (13 ms at 28.6 MHz), once per set of code lengths.

See the [instruction model](benchmarks/cell4z-fast-model/README.md) and the
[validation record](validation/cell4z-fast-1.md). No console run was done.
