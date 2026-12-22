/* Experimental ring cache for paged read-only data: a large image on a slow
 * device, a small store in RAM, and pointers handed out in place. Not selected
 * by any default dispatch.
 *
 * Contract tag: paged-ring-1. The image is split into pages of 4 KB, units of
 * 64 bytes and runs of 16 units (1 KB). The store holds two kinds of data:
 *   - preloaded units, which the caller put there in any order (for example the
 *     units one scene is known to need, packed back to back), and
 *   - a ring of slots of one run each, filled on demand, first in first out.
 * One index serves both: a page has at most one table of 64 entries, and an
 * entry names the store unit that holds that image unit.
 *
 * Rules (frozen at the tag):
 *   - find: a read is a hit when its unit has an entry and, for a read across
 *     two units, the next unit's entry names the next store unit.
 *   - hold: a slot with an owner always holds that owner's whole run, until the
 *     slot is taken again. A miss whose run (or two runs, in two neighbouring
 *     slots) is still held is pointed at it: no device read, nothing evicted.
 *   - fill: a miss reads its run, or its two runs, into the next slots. Only the
 *     entries of the units asked for are replaced; the run's other entries are
 *     written only where they are empty. So a slot never takes over the entry of
 *     a preloaded unit that nobody missed, and evicting it cannot lose one.
 *   - evict: taking a slot clears exactly the entries that still name it.
 *   - extension: with block_runs = 2 or 4, a miss reads the whole device blocks
 *     around its runs when enough free slots follow; the extra runs evict
 *     nothing. Once no free slots follow, only the runs asked for are read.
 *   - refusals: a read across a page end, beyond the image, of 0 or more than 64
 *     bytes, or of a page that can get no table, returns NULL and changes
 *     nothing. The caller needs another path for these.
 *   - a failed device read returns NULL. Its slots are free afterwards, and the
 *     runs that were in them are gone.
 *
 * Pointers. A returned pointer stays good until the next sh2z_pring_get that
 * fills (at the earliest), sh2z_pring_reset, or a caller's write to the store.
 * Use the bytes before the next read.
 *
 * Interrupts. An interrupt handler that calls sh2z_pring_get can evict a slot
 * whose pointer the interrupted code has just been given. Give the handler its
 * own ring, or its own buffer. The functions take no lock.
 *
 * Caches. If another CPU or DMA writes the store, `read` must return only when
 * the data is there and this CPU's cache no longer holds the old bytes. For
 * sh2z_pring_add the same holds before the call: data first, then the purge,
 * then the entries.
 *
 * Integer only, no libc, no allocation, no global state, no hardware access.
 *
 * Copyright (c) 2026 SH2ZAM Contributors. MIT License.
 * Inspired by SH4ZAM by Falco Girgis and SH4ZAM Contributors.
 */
#ifndef SH2ZAM_PAGED_RING_EXPERIMENTAL_H
#define SH2ZAM_PAGED_RING_EXPERIMENTAL_H

#include "sh2zam.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ---- Contract tag paged-ring-1 ------------------------------------------- */

#define SH2Z_PRING_UNIT_BYTES 64u
#define SH2Z_PRING_PAGE_UNITS 64u
#define SH2Z_PRING_PAGE_BYTES 4096u
#define SH2Z_PRING_RUN_UNITS 16u
#define SH2Z_PRING_RUN_BYTES 1024u
/** Most pages (4 MB): a unit number then fits 16 bits. */
#define SH2Z_PRING_MAX_PAGES 1024u
/** Owner of a free slot. The last run of page 1023 has another number. */
#define SH2Z_PRING_FREE 0xffffu

/** Read `bytes` (a multiple of 1 KB) at image offset `src` to `dst`; return
 * when they are visible to the caller of sh2z_pring_get. False: failed. */
typedef bool (*sh2z_pring_read_t)(void *context, uint32_t src, uint8_t *dst, uint32_t bytes);

typedef struct {
    /* Set by the caller before sh2z_pring_init. */
    uint8_t *store;        /**< ring_unit units for preloading, then the slots; 4-byte aligned */
    uint16_t *index;       /**< [pages] 0, or 1 + the page's table */
    uint16_t *tables;      /**< [table_count * 64] 0, or 1 + the store unit */
    uint16_t *owner;       /**< [slots] first unit of the run held, or SH2Z_PRING_FREE */
    uint32_t pages;        /**< 1..1024 */
    uint32_t table_count;  /**< 1..1024 */
    uint32_t slots;        /**< 4 or more; ring_unit + 16 * slots <= 65535 */
    uint32_t ring_unit;    /**< first store unit of the ring */
    uint32_t block_runs;   /**< 1 (no extension), 2 or 4 runs in a device block */
    sh2z_pring_read_t read;
    void *context;
    /* Kept by the library. */
    uint32_t tables_used;
    uint32_t next;         /**< the slot taken next */
    uint32_t reads;        /**< device reads */
    uint32_t held;         /**< misses served from a held run */
    uint32_t extra;        /**< runs read by the extension */
    uint32_t evictions;    /**< runs evicted */
} sh2z_pring_t;

/** Check the caller's fields, zero the counters and reset. False when a field
 * is out of range; nothing is written then. */
bool sh2z_pring_init(sh2z_pring_t *r);

/** Forget every entry, table and run. Counters stay. O(pages + slots). */
void sh2z_pring_reset(sh2z_pring_t *r);

/** Enter `count` preloaded units: store unit first + i holds image unit
 * units[i]. The bytes must be in the store before the call. An entry that is
 * already there is replaced. Returns how many were entered; a unit is left out
 * when its page can get no table or it is beyond the image. Returns 0 when the
 * units would not fit below the ring. */
uint32_t sh2z_pring_add(sh2z_pring_t *r, const uint16_t *units, uint32_t count, uint32_t first);

/** The address of image bytes [offset, offset + bytes), 1 to 64 of them, or NULL. */
const uint8_t *sh2z_pring_get(sh2z_pring_t *r, uint32_t offset, uint32_t bytes);

/** The hit path alone: never reads the device and changes nothing. `offset` must
 * be inside the image and `bytes` 1 to 64; no check is made. */
static inline const uint8_t *sh2z_pring_find(const sh2z_pring_t *r, uint32_t offset, uint32_t bytes) {
    const uint32_t table = r->index[offset >> 12];
    if (table != 0u) {
        const uint32_t unit = (offset >> 6) & 63u, at = offset & 63u;
        const uint16_t *const t = r->tables + (table - 1u) * SH2Z_PRING_PAGE_UNITS;
        const uint32_t e = t[unit];
        if (e != 0u && (at + bytes <= 64u || (unit < 63u && t[unit + 1u] == e + 1u)))
            return r->store + ((e - 1u) << 6) + at;
    }
    return 0;
}

#ifdef __cplusplus
}
#endif

#endif
