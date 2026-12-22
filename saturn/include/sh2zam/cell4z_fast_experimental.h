/* Experimental faster decoder for cell4z streams (sprite_cache_experimental.h).
 * Not selected by any default dispatch.
 *
 * Contract tag: cell4z-fast-1. The stream format is sprite-cache-1's, unchanged,
 * and so is every result: for the same stream and code lengths
 * sh2z_cell4z_fast_decode returns what sh2z_cell4z_decode returns, and on
 * success writes the same words and reports the same bits_used. (After a
 * failure both leave some output behind; how much is not part of the contract.)
 *
 * The base decoder takes one table step per symbol. This one looks up the next
 * six stream bits once and usually gets two pixels out of it: for each context
 * a second table holds, per six-bit value, the pixel pair those bits spell, the
 * context that follows and the bits both codes took. One lone pixel (the next
 * symbol is a run, or its code does not fit in the window) and a short run code
 * have entries too. Everything else, codes longer than six bits and the last
 * pixel of an odd remainder, takes the base decoder's own vlc-2 step, so the
 * vlc-2 tables of sh2z_cell4z_build are still needed.
 *
 * On SH-2 the decoder is hand-written assembly. SH2Z_FORCE_PORTABLE, and every
 * other target, selects a C form with the same tables and the same results.
 *
 * No function uses floating point, the hardware divider, global state, libc or
 * allocation. The SH-2 form clobbers MACH and MACL: an interrupt handler that
 * multiplies must save them, as for any SH-2 code. Cache coherency (decode to a
 * cache-through address or purge) and VRAM access timing belong to the caller.
 *
 * Copyright (c) 2026 SH2ZAM Contributors. MIT License.
 * Inspired by SH4ZAM by Falco Girgis and SH4ZAM Contributors.
 */
#ifndef SH2ZAM_CELL4Z_FAST_EXPERIMENTAL_H
#define SH2ZAM_CELL4Z_FAST_EXPERIMENTAL_H

#include "sh2zam/sprite_cache_experimental.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ---- Contract tag cell4z-fast-1 ------------------------------------------ */

/** Bytes of the fast table (4-byte aligned; its layout is private). */
#define SH2Z_CELL4Z_FAST_BYTES   3456u
/** Bytes of scratch sh2z_cell4z_fast_build needs, any alignment, free afterwards. */
#define SH2Z_CELL4Z_FAST_SCRATCH 1024u

/** Build the fast table for the code lengths len, the ones given to
 *  sh2z_cell4z_build, which must have filled arena and *t before. Returns false
 *  and writes nothing when a pointer is null, fast is not 4-byte aligned, or the
 *  vlc-2 table size of a row of len differs from the one in *t (a guard against
 *  mixed-up inputs, not a proof that they match). On SH-2 the table holds
 *  addresses inside arena: build it where it is used, and leave arena in
 *  place while it is used. */
bool sh2z_cell4z_fast_build(uint8_t *fast, uint8_t *scratch, const uint8_t *len,
                            const uint8_t *arena, const sh2z_cell4z_tables_t *t);

/** sh2z_cell4z_decode with the fast table: same arguments, same bounds rule
 *  (before each row the decoder checks that the row cannot read past
 *  readable, so a malformed stream never reads outside its buffer), same
 *  results. stream and dst must be 2-byte aligned and fast 4-byte aligned.
 *  arena and t must be the ones the fast table was built with. */
bool sh2z_cell4z_fast_decode(volatile uint16_t *dst, uint32_t w, uint32_t h,
                             const uint8_t *stream, size_t readable,
                             const uint8_t *arena, const sh2z_cell4z_tables_t *t,
                             const uint8_t *fast, size_t *bits_used);

#ifdef __cplusplus
}
#endif

#endif
