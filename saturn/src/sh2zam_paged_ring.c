/* Ring cache for paged read-only data (paged_ring_experimental.h, contract tag
 * paged-ring-1). Portable C, no libc, no hardware access.
 *
 * Copyright (c) 2026 SH2ZAM Contributors. MIT License.
 * Inspired by SH4ZAM by Falco Girgis and SH4ZAM Contributors.
 */
#include "sh2zam/paged_ring_experimental.h"

bool sh2z_pring_init(sh2z_pring_t *r) {
    if (r->store == 0 || r->index == 0 || r->tables == 0 || r->owner == 0 || r->read == 0) return false;
    if (r->pages == 0u || r->pages > SH2Z_PRING_MAX_PAGES) return false;
    if (r->table_count == 0u || r->table_count > SH2Z_PRING_MAX_PAGES) return false;
    if (r->slots < 4u || r->slots > 4095u) return false;
    if (r->ring_unit > 65535u - r->slots * SH2Z_PRING_RUN_UNITS) return false;
    if (r->block_runs != 1u && r->block_runs != 2u && r->block_runs != 4u) return false;
    r->reads = 0u; r->held = 0u; r->extra = 0u; r->evictions = 0u;
    sh2z_pring_reset(r);
    return true;
}

void sh2z_pring_reset(sh2z_pring_t *r) {
    for (uint32_t i = 0u; i < r->pages; ++i) r->index[i] = 0u;
    for (uint32_t i = 0u; i < r->slots; ++i) r->owner[i] = SH2Z_PRING_FREE;
    r->tables_used = 0u;
    r->next = 0u;
}

/* The page's table, a new one when it has none; NULL when none is left. The
 * table is cleared before the index names it. */
static uint16_t *page_table(sh2z_pring_t *r, uint32_t page) {
    uint32_t table = r->index[page];
    if (table == 0u) {
        if (r->tables_used >= r->table_count) return 0;
        uint16_t *t = r->tables + r->tables_used * SH2Z_PRING_PAGE_UNITS;
        for (uint32_t i = 0u; i < SH2Z_PRING_PAGE_UNITS; ++i) t[i] = 0u;
        table = ++r->tables_used;
        r->index[page] = (uint16_t)table;
        return t;
    }
    return r->tables + (table - 1u) * SH2Z_PRING_PAGE_UNITS;
}

uint32_t sh2z_pring_add(sh2z_pring_t *r, const uint16_t *units, uint32_t count, uint32_t first) {
    uint32_t entered = 0u;
    if (first > r->ring_unit || count > r->ring_unit - first) return 0u;
    for (uint32_t i = 0u; i < count; ++i) {
        const uint32_t unit = units[i], page = unit >> 6;
        uint16_t *t;
        if (page >= r->pages) continue;
        t = page_table(r, page);
        if (t == 0) continue;
        t[unit & 63u] = (uint16_t)(first + i + 1u);
        ++entered;
    }
    return entered;
}

/* 1 + the first of `runs` neighbouring slots that hold run `key` and those after it, or 0. */
static uint32_t held_slot(const sh2z_pring_t *r, uint32_t key, uint32_t runs) {
    for (uint32_t s = 0u; s + runs <= r->slots; ++s)
        if (r->owner[s] == key && (runs == 1u || r->owner[s + 1u] == key + SH2Z_PRING_RUN_UNITS)) return s + 1u;
    return 0u;
}

/* Take the next `runs` slots and clear the entries that still name them. */
static uint32_t take_slots(sh2z_pring_t *r, uint32_t runs) {
    uint32_t s = r->next;
    if (s + runs > r->slots) s = 0u;
    r->next = s + runs >= r->slots ? 0u : s + runs;
    for (uint32_t i = s; i < s + runs; ++i) {
        const uint32_t key = r->owner[i];
        if (key == SH2Z_PRING_FREE) continue;
        const uint32_t table = r->index[key >> 6], base = r->ring_unit + i * SH2Z_PRING_RUN_UNITS + 1u;
        if (table != 0u) {
            uint16_t *t = r->tables + (table - 1u) * SH2Z_PRING_PAGE_UNITS + (key & 63u);
            for (uint32_t j = 0u; j < SH2Z_PRING_RUN_UNITS; ++j)
                if (t[j] == base + j) t[j] = 0u;
        }
        r->owner[i] = SH2Z_PRING_FREE;
        ++r->evictions;
    }
    return s;
}

/* Name slot s in the empty entries of run `key`. */
static void enter_run(sh2z_pring_t *r, uint16_t *t, uint32_t key, uint32_t s) {
    const uint32_t base = r->ring_unit + s * SH2Z_PRING_RUN_UNITS + 1u;
    uint16_t *e = t + (key & 63u);
    for (uint32_t j = 0u; j < SH2Z_PRING_RUN_UNITS; ++j)
        if (e[j] == 0u) e[j] = (uint16_t)(base + j);
    r->owner[s] = (uint16_t)key;
}

const uint8_t *sh2z_pring_get(sh2z_pring_t *r, uint32_t offset, uint32_t bytes) {
    const uint32_t page = offset >> 12, unit = (offset >> 6) & 63u;
    uint32_t last, key, first_run, runs, s, wanted;
    const uint8_t *p;
    uint16_t *t;
    if (bytes == 0u || bytes > 64u || page >= r->pages || (offset & 4095u) + bytes > SH2Z_PRING_PAGE_BYTES) return 0;
    p = sh2z_pring_find(r, offset, bytes);
    if (p != 0) return p;
    t = page_table(r, page);
    if (t == 0) return 0;
    last = ((offset & 4095u) + bytes - 1u) >> 6;
    first_run = unit >> 4;
    runs = wanted = (last >> 4) - first_run + 1u;
    key = page << 6 | first_run << 4;
    s = held_slot(r, key, runs);
    if (s != 0u) {
        --s;
        ++r->held;
    } else {
        /* The whole device blocks, when that many free slots follow. */
        const uint32_t from = first_run & ~(r->block_runs - 1u);
        const uint32_t all = ((first_run + runs - 1u) | (r->block_runs - 1u)) + 1u - from;
        bool ahead = r->next + all <= r->slots;
        for (uint32_t i = 0u; ahead && i < all; ++i) ahead = r->owner[r->next + i] == SH2Z_PRING_FREE;
        if (ahead) {
            key = page << 6 | from << 4;
            runs = all;
        }
        s = take_slots(r, runs);
        ++r->reads;
        if (!r->read(r->context, key << 6, r->store + ((r->ring_unit + s * SH2Z_PRING_RUN_UNITS) << 6),
                     runs * SH2Z_PRING_RUN_BYTES)) return 0;
        r->extra += runs - wanted;
    }
    /* The units asked for go to the slots, side by side; the others only where nothing is. */
    t[unit] = 0u;
    t[last] = 0u;
    for (uint32_t i = 0u; i < runs; ++i) enter_run(r, t, key + i * SH2Z_PRING_RUN_UNITS, s + i);
    return r->store + ((uint32_t)(t[unit] - 1u) << 6) + (offset & 63u);
}
