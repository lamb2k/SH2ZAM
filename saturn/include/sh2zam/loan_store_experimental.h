/* Experimental loan store: keeps copies of blocks that were slow to get in
 * memory pages that belong to somebody else and are free just now. Not selected
 * by any default dispatch.
 *
 * Contract tag: loan-store-1. The pages belong to an allocator that knows
 * nothing of this store: it may take any page at any time and write to it,
 * without a call. The store never marks a page and never keeps one from being
 * used. A copy is served only when
 *   - its page is free now (the owner's byte for it is 0), and
 *   - the checksum of the bytes copied back equals the one taken when they were
 *     stored, so a page that was used and freed again in between is noticed.
 * Anything else is a miss, and the caller gets the block the slow way.
 *
 * Rules (frozen at the tag):
 *   - A block has a caller's tag, nonzero, and block_bytes bytes. One copy a tag.
 *   - load: a hit moves the copy to the front; a copy that fails either test is
 *     forgotten. After a miss the destination may hold other bytes.
 *   - store: the entry used is the tag's own, else an empty one, else the one
 *     used longest ago. It keeps its place when that page is free, else it takes
 *     the last free place (from the highest page down) that no other entry has.
 *     With no such place nothing is stored and the entry is empty.
 *
 * The checksum is two 32-bit words. For each word w of the block, in order:
 *     sum = swap_halves(sum ^ w) * 0x9E3779B1; check = check + sum;   (both start at 0)
 * A change within one word or two neighbouring words is always noticed. Any other
 * change passes only by chance; the sum is not made against an adversary. It is no
 * substitute for the ownership byte: the owner must set the byte before it writes
 * to the page.
 *
 * Concurrency. Call all functions from the CPU and level that also allocates the
 * pages, so that no page is taken in the middle of a call. If another CPU writes
 * the pages, give `pages` as a cache-through address.
 *
 * Integer only, no libc, no allocation, no global state, no hardware access.
 *
 * Copyright (c) 2026 SH2ZAM Contributors. MIT License.
 * Inspired by SH4ZAM by Falco Girgis and SH4ZAM Contributors.
 */
#ifndef SH2ZAM_LOAN_STORE_EXPERIMENTAL_H
#define SH2ZAM_LOAN_STORE_EXPERIMENTAL_H

#include "sh2zam.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ---- Contract tag loan-store-1 ------------------------------------------- */

typedef struct {
    uint32_t tag;   /**< 0: empty */
    uint32_t sum;
    uint32_t check;
    uint32_t place; /**< page * blocks_per_page + block */
} sh2z_loan_entry_t;

typedef struct {
    /* Set by the caller before sh2z_loan_init. */
    volatile uint32_t *pages;      /**< the first page */
    const volatile uint8_t *taken; /**< [page_count] the owner's bytes: 0 free */
    sh2z_loan_entry_t *entries;    /**< [entry_count] newest first */
    uint32_t page_count;           /**< 1..65535 */
    uint32_t blocks_per_page;      /**< 1..32; a page is this many blocks, back to back */
    uint32_t block_bytes;          /**< a multiple of 4 */
    uint32_t entry_count;          /**< 1 or more */
    /* Kept by the library. */
    uint32_t hits;
    uint32_t misses;               /**< no copy of the tag */
    uint32_t lost_page;            /**< a copy whose page was taken */
    uint32_t lost_sum;             /**< a copy whose bytes had changed */
    uint32_t stores;
    uint32_t no_place;             /**< stores given up for want of a free place */
} sh2z_loan_t;

/** Check the caller's fields, empty the store and zero the counters. False when
 * a field is out of range; nothing is written then. */
bool sh2z_loan_init(sh2z_loan_t *s);
/** Forget every copy, for example when the blocks' source changes. */
void sh2z_loan_clear(sh2z_loan_t *s);
/** Copy block `tag` to `dst` (4-byte aligned, block_bytes). False: not there. */
bool sh2z_loan_load(sh2z_loan_t *s, uint32_t tag, uint32_t *dst);
/** Keep a copy of block `tag` from `src` (4-byte aligned). False: no free place. */
bool sh2z_loan_store(sh2z_loan_t *s, uint32_t tag, const uint32_t *src);

#ifdef __cplusplus
}
#endif

#endif
