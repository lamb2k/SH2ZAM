/* SH-2 bridge for the executed-instruction model of cell4z-fast-1
 * (cell4z_fast_experimental.h). MIT; Copyright (c) 2026 SH2ZAM Contributors.
 * Every entry point is called directly by the model harness with the SH-2
 * calling convention and works on the arrays below, which the harness writes
 * before each call; nothing here uses libc.
 *
 *   build_base    sh2z_cell4z_build
 *   build_fast    sh2z_cell4z_fast_build
 *   fast_decode   sh2z_cell4z_fast_decode
 *   base_decode   sh2z_cell4z_decode (the control: same stream, same words) */
#include "sh2zam/cell4z_fast_experimental.h"

#define NOINLINE __attribute__((noinline))

uint8_t len[SH2Z_CELL4Z_CONTEXTS * SH2Z_CELL4Z_SYMBOLS];
uint8_t arena[16384] __attribute__((aligned(4)));
uint8_t fast[SH2Z_CELL4Z_FAST_BYTES] __attribute__((aligned(4)));
uint8_t scratch[SH2Z_CELL4Z_FAST_SCRATCH];
uint8_t stream[8192] __attribute__((aligned(4)));
uint16_t out[1024] __attribute__((aligned(4)));
sh2z_cell4z_tables_t tables;
size_t bits;

NOINLINE uint32_t build_base(void) { return (uint32_t)sh2z_cell4z_build(arena, sizeof arena, len, &tables); }
NOINLINE uint32_t build_fast(void) { return sh2z_cell4z_fast_build(fast, scratch, len, arena, &tables); }
NOINLINE uint32_t fast_decode(uint32_t w, uint32_t h, uint32_t readable) {
    return sh2z_cell4z_fast_decode(out, w, h, stream, readable, arena, &tables, fast, &bits);
}
NOINLINE uint32_t base_decode(uint32_t w, uint32_t h, uint32_t readable) {
    return sh2z_cell4z_decode(out, w, h, stream, readable, arena, &tables, &bits);
}
