/* Paged ring cache (paged-ring-1) against an independent reference: every
 * answer, every device read, every counter and every byte handed out, on
 * generated images and access patterns. The reference keeps one plain location
 * per image unit and no tables. Controls: the reference with one rule broken
 * must disagree with the library.
 *
 * Copyright (c) 2026 SH2ZAM Contributors. MIT License.
 * Inspired by SH4ZAM by Falco Girgis and SH4ZAM Contributors.
 */
#include "sh2zam/paged_ring_experimental.h"
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static uint64_t checks;
#define CHECK(e) do { ++checks; if(!(e)) { fprintf(stderr,"FAIL %s:%d: %s\n",__FILE__,__LINE__,#e); exit(EXIT_FAILURE); } } while(0)

static uint32_t seed = 1u;
static uint32_t rnd(void) { seed ^= seed << 13; seed ^= seed >> 17; seed ^= seed << 5; return seed; }
static uint32_t below(uint32_t n) { return rnd() % n; }

/* The generated image: a byte is a function of its offset. */
static uint8_t image(uint32_t x) {
    uint32_t h = (x + 1u) * UINT32_C(2654435761);
    h ^= h >> 15;
    return (uint8_t)(h * 197u >> 11);
}

/* ---- Reference ---- */

enum {
    RULES, NO_KEEP, NO_HOLD, NO_CLEAR, HOLD_FIRST_ONLY, EXTEND_OVER, NO_EXTEND, SECOND_ONLY,
    NO_WRAP_TEST, ANY_NEIGHBOUR, FAIL_KEEPS, BUGS
};
static const char *const bug_name[BUGS] = {
    "none", "fill replaces every entry of its run", "held runs are read again", "evicted entries stay",
    "only the first of two held runs is checked", "extension takes slots in use", "no extension",
    "only the second unit asked for is replaced", "the ring wraps to the wrong slot", "a read across units ignores the second entry",
    "a failed read keeps the old runs"
};
typedef struct { uint32_t src, slot, runs; } ref_read_t;
typedef struct {
    int bug;
    uint32_t pages, tables, slots, ring, block;
    int32_t where[SH2Z_PRING_MAX_PAGES * 64u]; /* store unit of an image unit, or -1 */
    uint8_t has_table[SH2Z_PRING_MAX_PAGES];
    int32_t run_of[256]; /* image run in a slot, or -1 */
    uint32_t used, cursor;
    uint32_t reads, held, extra, evictions;
    ref_read_t log;
    int logged;
} ref_t;

static void ref_reset(ref_t *m) {
    for (uint32_t i = 0u; i < m->pages * 64u; ++i) m->where[i] = -1;
    memset(m->has_table, 0, sizeof m->has_table);
    for (uint32_t i = 0u; i < m->slots; ++i) m->run_of[i] = -1;
    m->used = 0u; m->cursor = 0u;
}
static bool ref_table(ref_t *m, uint32_t page) {
    if (m->has_table[page]) return true;
    if (m->used == m->tables) return false;
    m->has_table[page] = 1u; ++m->used;
    return true;
}
static uint32_t ref_add(ref_t *m, const uint16_t *units, uint32_t count, uint32_t first) {
    uint32_t n = 0u;
    for (uint32_t i = 0u; i < count; ++i) {
        if (units[i] / 64u >= m->pages || !ref_table(m, units[i] / 64u)) continue;
        m->where[units[i]] = (int32_t)(first + i); ++n;
    }
    return n;
}
/* The store address of the first byte, or -1. `fail`: the device fails. */
static int64_t ref_get(ref_t *m, uint32_t offset, uint32_t bytes, bool fail) {
    m->logged = 0;
    if (bytes < 1u || bytes > 64u || offset / 4096u >= m->pages || offset / 4096u != (offset + bytes - 1u) / 4096u) return -1;
    const uint32_t a = offset / 64u, b = (offset + bytes - 1u) / 64u;
    if (m->where[a] >= 0 && (a == b || m->bug == ANY_NEIGHBOUR || m->where[b] == m->where[a] + 1))
        return (int64_t)m->where[a] * 64 + offset % 64u;
    if (!ref_table(m, a / 64u)) return -1;
    uint32_t ra = a / 16u, rb = b / 16u, slot = m->slots;
    if (m->bug != NO_HOLD)
        for (uint32_t s = 0u; s < m->slots && slot == m->slots; ++s) {
            if (m->run_of[s] != (int32_t)ra) continue;
            if (ra == rb) slot = s;
            else if (s + 1u < m->slots && (m->run_of[s + 1u] == (int32_t)rb || m->bug == HOLD_FIRST_ONLY)) slot = s;
        }
    if (slot < m->slots) ++m->held;
    else {
        const uint32_t xa = ra / m->block * m->block, xb = rb / m->block * m->block + m->block - 1u;
        uint32_t room = 0u;
        while (m->cursor + room < m->slots && (m->run_of[m->cursor + room] < 0 || m->bug == EXTEND_OVER)) ++room;
        if (xb - xa + 1u <= room && m->bug != NO_EXTEND) {
            if (!fail) m->extra += (xb - xa) - (rb - ra);
            ra = xa; rb = xb;
        }
        slot = m->cursor;
        if (slot + (rb - ra) >= m->slots) slot = m->bug == NO_WRAP_TEST && slot > 0u ? slot - 1u : 0u;
        m->cursor = (slot + (rb - ra) + 1u) % m->slots;
        ++m->reads;
        m->logged = 1;
        m->log.src = ra * 1024u; m->log.slot = slot; m->log.runs = rb - ra + 1u;
        for (uint32_t s = slot; s <= slot + (rb - ra); ++s) {
            if (m->run_of[s] < 0) continue;
            ++m->evictions;
            if (m->bug != NO_CLEAR)
                for (uint32_t u = 0u; u < 16u; ++u) {
                    int32_t *w = &m->where[(uint32_t)m->run_of[s] * 16u + u];
                    if (*w == (int32_t)(m->ring + s * 16u + u)) *w = -1;
                }
            if (!(fail && m->bug == FAIL_KEEPS)) m->run_of[s] = -1;
        }
        if (fail) return -1;
    }
    for (uint32_t run = ra; run <= rb; ++run) {
        const uint32_t s = slot + (run - ra);
        m->run_of[s] = (int32_t)run;
        for (uint32_t u = run * 16u; u < run * 16u + 16u; ++u) {
            const bool asked = u == b || (u == a && m->bug != SECOND_ONLY);
            if (asked || m->where[u] < 0 || m->bug == NO_KEEP) m->where[u] = (int32_t)(m->ring + s * 16u + u % 16u);
        }
    }
    return (int64_t)m->where[a] * 64 + offset % 64u;
}

/* ---- The library under test, with a device that logs ---- */

typedef struct { uint8_t *store; uint32_t store_bytes, ring; bool fail; int logged; ref_read_t log; } device_t;
static bool device_read(void *context, uint32_t src, uint8_t *dst, uint32_t bytes) {
    device_t *d = context;
    const uint32_t at = (uint32_t)(dst - d->store);
    CHECK(d->logged == 0 && bytes % 1024u == 0u && at >= d->ring * 64u && at + bytes <= d->store_bytes);
    d->logged = 1; d->log.src = src; d->log.slot = (at - d->ring * 64u) / 1024u; d->log.runs = bytes / 1024u;
    if (d->fail) { memset(dst, 0xee, bytes); return false; } /* a partial read leaves anything */
    for (uint32_t i = 0u; i < bytes; ++i) dst[i] = image(src + i);
    return true;
}

typedef struct { uint32_t pages, tables, slots, ring, block, preload, reads, fail_in, reset_in, hot; } config_t;

/* One run of a configuration. Returns the number of answers, device reads or
 * counters that differ from the reference; with the rules intact it stops at the
 * first one. */
static uint64_t run(const config_t *g, int bug, uint32_t start, uint64_t *asked, uint64_t *device_reads) {
    static ref_t m;
    sh2z_pring_t r;
    device_t d;
    uint64_t differ = 0u;
    const uint32_t store_bytes = (g->ring + g->slots * 16u) * 64u;
    uint8_t *store = malloc(store_bytes);
    uint16_t *index = malloc(g->pages * 2u), *tables = malloc((size_t)g->tables * 128u);
    uint16_t *owner = malloc(g->slots * 2u), *units = malloc((g->preload + 1u) * 2u);
    uint32_t hot[64];
    CHECK(store && index && tables && owner && units);
    seed = start;
    memset(&r, 0xa5, sizeof r);
    memset(tables, 0xa5, (size_t)g->tables * 128u);
    r.store = store; r.index = index; r.tables = tables; r.owner = owner;
    r.pages = g->pages; r.table_count = g->tables; r.slots = g->slots; r.ring_unit = g->ring;
    r.block_runs = g->block; r.read = device_read; r.context = &d;
    d.store = store; d.store_bytes = store_bytes; d.ring = g->ring; d.fail = false; d.logged = 0;
    CHECK(sh2z_pring_init(&r));
    memset(&m, 0, sizeof m);
    m.bug = bug; m.pages = g->pages; m.tables = g->tables; m.slots = g->slots; m.ring = g->ring; m.block = g->block;
    ref_reset(&m);
    for (uint32_t i = 0u; i < 64u; ++i) hot[i] = below(g->pages * 4096u);
    for (uint32_t i = 0u; i < g->reads; ++i) {
        if (i == 0u || (g->reset_in && below(g->reset_in) == 0u)) {
            sh2z_pring_reset(&r); ref_reset(&m);
            for (uint32_t k = 0u; k < g->preload; ++k) {
                /* near the hot places, so that runs are partly loaded */
                const uint32_t u = (hot[below(64u)] / 64u + below(24u)) % (g->pages * 64u);
                units[k] = (uint16_t)u;
                for (uint32_t x = 0u; x < 64u; ++x) store[k * 64u + x] = image(u * 64u + x);
            }
            CHECK(sh2z_pring_add(&r, units, g->preload, 0u) == ref_add(&m, units, g->preload, 0u));
        }
        uint32_t offset = below(100u) < g->hot ? (hot[below(64u)] + below(1500u)) % (g->pages * 4096u) : below(g->pages * 4096u);
        uint32_t bytes = below(4u) ? 1u + below(4u) : 1u + below(64u);
        if (below(500u) == 0u) bytes = below(2u) ? 0u : 65u + below(1000u);
        if (below(500u) == 0u) offset = g->pages * 4096u + below(9000u);
        d.logged = 0; d.fail = g->fail_in != 0u && below(g->fail_in) == 0u;
        const uint8_t *p = sh2z_pring_get(&r, offset, bytes);
        const int64_t q = ref_get(&m, offset, bytes, d.fail);
        ++*asked;
        const bool same = (p == 0 ? -1 : (int64_t)(p - store)) == q && d.logged == m.logged &&
            (!d.logged || (d.log.src == m.log.src && d.log.slot == m.log.slot && d.log.runs == m.log.runs)) &&
            r.reads == m.reads && r.held == m.held && r.extra == m.extra && r.evictions == m.evictions;
        if (bug == RULES) CHECK(same);
        if (!same) { ++differ; break; }
        if (p != 0 && bug == RULES) {
            for (uint32_t x = 0u; x < bytes; ++x) CHECK(p[x] == image(offset + x));
            CHECK(sh2z_pring_find(&r, offset, bytes) == p);
        }
        /* every entry against the image, now and then */
        if (bug == RULES && below(400u) == 0u)
            for (uint32_t page = 0u; page < g->pages; ++page)
                for (uint32_t u = 0u; index[page] != 0u && u < 64u; ++u) {
                    const uint32_t e = tables[(index[page] - 1u) * 64u + u];
                    CHECK((e == 0u ? -1 : (int32_t)e - 1) == m.where[page * 64u + u]);
                    if (e != 0u) for (uint32_t x = 0u; x < 64u; x += 9u)
                        CHECK(store[(e - 1u) * 64u + x] == image((page * 64u + u) * 64u + x));
                }
    }
    *device_reads += r.reads;
    free(store); free(index); free(tables); free(owner); free(units);
    return differ;
}

static config_t random_config(uint32_t i) {
    static const uint32_t blocks[3] = { 1u, 2u, 4u };
    config_t g;
    g.pages = i % 7u == 0u ? 1024u : 1u + below(64u);
    g.tables = 1u + below(g.pages);
    if (below(3u)) g.tables = g.pages;
    g.slots = 4u + below(40u);
    g.preload = below(300u);
    g.ring = g.preload + below(20u);
    g.block = blocks[below(3u)];
    g.reads = 4000u;
    g.fail_in = below(3u) ? 0u : 20u;
    g.reset_in = below(2u) ? 0u : 1000u;
    g.hot = 50u + below(51u);
    return g;
}

static void test_reference(void) {
    uint64_t asked = 0u, reads = 0u;
    for (uint32_t i = 0u; i < 400u; ++i) {
        seed = 77u + i * 13u;
        const config_t g = random_config(i);
        (void)run(&g, RULES, 1000u + i, &asked, &reads);
    }
    printf("paged-ring-1: %" PRIu64 " reads, %" PRIu64 " device reads, all as the reference\n", asked, reads);
}

static void test_controls(void) {
    for (int bug = RULES + 1; bug < BUGS; ++bug) {
        uint64_t asked = 0u, reads = 0u;
        uint32_t caught = 0u;
        for (uint32_t i = 0u; i < 60u; ++i) {
            seed = 77u + i * 13u;
            const config_t g = random_config(i);
            caught += run(&g, bug, 1000u + i, &asked, &reads) != 0u;
        }
        printf("  control: %s: differs in %u of 60 runs\n", bug_name[bug], (unsigned)caught);
        CHECK(caught > 0u);
    }
}

/* What HOLD and KEEP are for: a preloaded unit survives the eviction of a slot
 * that holds its run, and a held run costs no device read. */
static void test_rules_by_hand(void) {
    static uint8_t store[(4u + 4u * 16u) * 64u];
    static uint16_t index[2], tables[2u * 64u], owner[4];
    const uint16_t units[4] = { 0u, 1u, 2u, 3u };
    device_t d = { store, sizeof store, 4u, false, 0, { 0u, 0u, 0u } };
    sh2z_pring_t r = { store, index, tables, owner, 2u, 2u, 4u, 4u, 1u, device_read, &d, 0u, 0u, 0u, 0u, 0u, 0u };
    CHECK(sh2z_pring_init(&r));
    for (uint32_t x = 0u; x < 256u; ++x) store[x] = image(x);
    CHECK(sh2z_pring_add(&r, units, 4u, 0u) == 4u);
    CHECK(sh2z_pring_get(&r, 10u, 4u) == store + 10u && r.reads == 0u);
    d.logged = 0;
    CHECK(sh2z_pring_get(&r, 5u * 64u, 4u) == store + 4u * 64u + 5u * 64u && r.reads == 1u); /* run 0 to slot 0 */
    CHECK(sh2z_pring_get(&r, 10u, 4u) == store + 10u); /* unit 0 still leads to the preloaded copy */
    CHECK(sh2z_pring_get(&r, 3u * 64u + 60u, 8u) == store + 4u * 64u + 3u * 64u + 60u); /* across: held, side by side */
    CHECK(r.reads == 1u && r.held == 1u);
    for (uint32_t run_no = 1u; run_no < 5u; ++run_no) { d.logged = 0; CHECK(sh2z_pring_get(&r, run_no * 1024u, 1u) != 0); }
    CHECK(r.reads == 5u && r.evictions == 1u); /* slot 0 was taken again */
    CHECK(sh2z_pring_get(&r, 10u, 4u) == store + 10u && r.reads == 5u);
    CHECK(sh2z_pring_find(&r, 5u * 64u, 4u) == 0);
    /* limits */
    sh2z_pring_t bad = r;
    bad.slots = 3u; CHECK(!sh2z_pring_init(&bad)); bad = r;
    bad.pages = 1025u; CHECK(!sh2z_pring_init(&bad)); bad = r;
    bad.block_runs = 3u; CHECK(!sh2z_pring_init(&bad)); bad = r;
    bad.ring_unit = 65536u - 64u; CHECK(!sh2z_pring_init(&bad)); bad = r;
    bad.read = 0; CHECK(!sh2z_pring_init(&bad));
    CHECK(sh2z_pring_add(&r, units, 4u, 1u) == 0u && sh2z_pring_add(&r, units, 1u, UINT32_MAX) == 0u);
}

/* The effect of the two rules on one generated pattern (a count, not a time). */
static void show_effect(void) {
    config_t g = { 256u, 256u, 24u, 1500u, 1u, 1500u, 200000u, 0u, 0u, 97u };
    static const int rule[3] = { RULES, NO_KEEP, NO_HOLD };
    static ref_t m;
    uint32_t n[3];
    for (int k = 0; k < 3; ++k) {
        uint32_t hot[64];
        uint16_t units[1500];
        seed = 5u;
        memset(&m, 0, sizeof m);
        m.bug = rule[k]; m.pages = g.pages; m.tables = g.tables; m.slots = g.slots; m.ring = g.ring; m.block = g.block;
        ref_reset(&m);
        for (uint32_t i = 0u; i < 64u; ++i) hot[i] = below(g.pages * 4096u);
        for (uint32_t i = 0u; i < 1500u; ++i) units[i] = (uint16_t)((hot[below(64u)] / 64u + below(24u)) % (g.pages * 64u));
        (void)ref_add(&m, units, 1500u, 0u);
        for (uint32_t i = 0u; i < g.reads; ++i) {
            const uint32_t offset = below(100u) < g.hot ? (hot[below(64u)] + below(1500u)) % (g.pages * 4096u) : below(g.pages * 4096u);
            (void)ref_get(&m, offset, 1u + below(4u), false);
        }
        n[k] = m.reads;
    }
    printf("  generated pattern, 200,000 reads: %u device reads; %u when a fill replaces every entry of its run; %u without held runs\n",
           (unsigned)n[0], (unsigned)n[1], (unsigned)n[2]);
    CHECK(n[0] < n[1] && n[0] <= n[2]);
}

int main(void) {
    test_rules_by_hand();
    test_reference();
    test_controls();
    show_effect();
    printf("paged-ring-1: %" PRIu64 " checks passed\n", checks);
    return EXIT_SUCCESS;
}
