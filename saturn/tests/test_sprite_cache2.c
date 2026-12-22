/* Remembered slots of the sprite slot cache (sprite-cache-2): the remembered
 * and the indexed request against sh2z_scache_get on a twin pool, call by call,
 * and the lookup that never claims.
 *
 * Every comparison has a control that must fail: a request that trusts the
 * remembered slot without checking its key, one that forgets to stamp it, a key
 * that goes round its index word, and a key whose size grows (the documented
 * limit of the contract).
 *
 * Copyright (c) 2026 SH2ZAM Contributors. MIT License.
 * Inspired by SH4ZAM by Falco Girgis and SH4ZAM Contributors.
 */
#include "sh2zam/sprite_cache_experimental.h"
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static uint64_t checks;
#define CHECK(e) do { ++checks; if (!(e)) { fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #e); exit(EXIT_FAILURE); } } while (0)
static uint32_t rng = 1u;
static uint32_t rnd(void) { rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5; return rng; }

enum { SLOTS = 40, OBJECTS = 30, CELLS = 48, KEYS = OBJECTS * CELLS };
enum { AT, INDEXED, NO_KEY_CHECK, NO_STAMP, ROUND_THE_INDEX, GROWING_SIZE, MODES };
static const char *const mode_name[MODES] = {
    "remembered", "indexed", "no key check", "no stamp", "a key round its index word", "a key whose size grows"
};

typedef struct { sh2z_scache_slot_t slot[SLOTS]; sh2z_scache_t c; } pool_t;
static void pool_init(pool_t *p, uint32_t live) {
    const uint32_t sizes[3] = {512u, 1024u, 2048u}, counts[3] = {20u, 12u, 8u};
    CHECK(sh2z_scache_layout(p->slot, SLOTS, 0u, 0x20000u, sizes, counts, 3u, 0) == SLOTS);
    CHECK(sh2z_scache_init(&p->c, p->slot, SLOTS, live));
}
static bool pool_same(const pool_t *a, const pool_t *b) {
    for (uint32_t i = 0; i < SLOTS; ++i) {
        const sh2z_scache_slot_t *x = &a->slot[i], *y = &b->slot[i];
        if (x->key != y->key || x->last_use != y->last_use || x->state != y->state) return false;
    }
    return a->c.hits == b->c.hits && a->c.misses == b->c.misses && a->c.evictions == b->c.evictions && a->c.refused == b->c.refused;
}

/* Two requests with one step left out, for the controls. */
static int broken_get(sh2z_scache_t *c, uint32_t key, uint32_t bytes, bool pre, uint32_t *slot, uint16_t *where, int mode) {
    const uint32_t at = (uint32_t)*where - 1u;
    if (at < c->count && c->slots[at].state == SH2Z_SCACHE_READY && (mode == NO_KEY_CHECK || c->slots[at].key == key)) {
        const uint32_t stamp = c->frame + (pre ? 1u : 0u);
        if (mode != NO_STAMP && c->slots[at].last_use < stamp) c->slots[at].last_use = stamp;
        ++c->hits;
        *slot = at;
        return SH2Z_SCACHE_HIT;
    }
    return sh2z_scache_get_at(c, key, bytes, pre, slot, where);
}

static uint64_t requests, seen[4], found;
/* Objects whose cell drifts, drawn from two pools: a by sh2z_scache_get, b by the
 * mode under test. False at the first difference. */
static bool scene(uint32_t seed, int mode, uint32_t live, uint32_t frames) {
    static pool_t a, b;
    static uint16_t index[KEYS], own[OBJECTS];
    uint32_t cell[OBJECTS], drawn[OBJECTS];
    rng = seed;
    pool_init(&a, live);
    pool_init(&b, live);
    memset(index, 0, sizeof index);
    for (uint32_t o = 0; o < OBJECTS; ++o) { own[o] = (uint16_t)rnd(); cell[o] = drawn[o] = rnd() % CELLS; }  /* any start word will do */
    for (uint32_t f = 0; f < frames; ++f) {
        sh2z_scache_frame(&a.c);
        sh2z_scache_frame(&b.c);
        for (uint32_t i = 0; i < SLOTS; ++i)
            if (a.slot[i].state == SH2Z_SCACHE_FILLING && rnd() % 3u) {
                const bool drop = rnd() % 16u == 0u;
                CHECK(drop ? sh2z_scache_abandon(&a.c, i) : sh2z_scache_ready(&a.c, i));
                if ((drop ? sh2z_scache_abandon(&b.c, i) : sh2z_scache_ready(&b.c, i)) == false) return false;
            }
        if (rnd() % 200u == 0u) { sh2z_scache_clear(&a.c); sh2z_scache_clear(&b.c); }
        for (uint32_t o = 0; o < OBJECTS; ++o) {
            if (rnd() % 6u == 0u) cell[o] = (cell[o] + 1u + rnd() % 3u) % CELLS;
            if (rnd() % 5u == 0u) continue;                     /* not in view */
            const bool pre = rnd() % 5u == 0u;
            const uint32_t key = o * CELLS + cell[o];
            uint32_t bytes = 200u + key * 97u % 1700u;
            if (mode == GROWING_SIZE) bytes = 300u + rnd() % 1700u;
            uint32_t sa = 99u, sb = 99u;
            const int ra = sh2z_scache_get(&a.c, key, bytes, pre, &sa);
            int rb;
            switch (mode) {
            case INDEXED: rb = sh2z_scache_get_indexed(&b.c, key, bytes, pre, &sb, &index[key]); break;
            case ROUND_THE_INDEX:
                rb = rnd() % 8u ? sh2z_scache_get_indexed(&b.c, key, bytes, pre, &sb, &index[key])
                                : sh2z_scache_get(&b.c, key, bytes, pre, &sb);
                break;
            case NO_KEY_CHECK: case NO_STAMP: rb = broken_get(&b.c, key, bytes, pre, &sb, &own[o], mode); break;
            default: rb = sh2z_scache_get_at(&b.c, key, bytes, pre, &sb, &own[o]); break;
            }
            if (ra != rb || sa != sb || !pool_same(&a, &b)) return false;
            ++requests;
            ++seen[ra];
            if (ra == SH2Z_SCACHE_HIT) { drawn[o] = key; continue; }
            if (mode > INDEXED) continue;
            /* The wanted cell is not there: is the last drawn one? Same slot from a plain scan, or nothing changed. */
            uint32_t want = SLOTS, got = 99u;
            for (uint32_t i = SLOTS; i-- > 0u;) if (a.slot[i].state == SH2Z_SCACHE_READY && a.slot[i].key == drawn[o]) want = i;
            uint16_t word = mode == INDEXED ? index[drawn[o]] : own[o];
            const uint16_t before = word;
            const bool hit = sh2z_scache_find(&b.c, drawn[o], &got, rnd() % 4u ? &word : 0);
            CHECK(hit == (want < SLOTS));
            if (hit) {
                CHECK(got == want);
                if (a.slot[want].last_use < a.c.frame) a.slot[want].last_use = a.c.frame;
                ++a.c.hits;
                ++found;
            } else {
                CHECK(got == 99u && word == before);
            }
            CHECK(pool_same(&a, &b));
        }
    }
    return true;
}

int main(void) {
    for (int mode = AT; mode <= INDEXED; ++mode)
        for (uint32_t live = 1u; live <= 3u; ++live)
            for (uint32_t seed = 1u; seed <= 30u; ++seed) CHECK(scene(seed * 7919u, mode, live, 400u));
    CHECK(seen[SH2Z_SCACHE_HIT] && seen[SH2Z_SCACHE_PENDING] && seen[SH2Z_SCACHE_MISS] && seen[SH2Z_SCACHE_REFUSED] && found);
    const uint64_t total = requests;
    for (int mode = NO_KEY_CHECK; mode < MODES; ++mode) {
        bool caught = false;
        for (uint32_t seed = 1u; seed <= 30u && !caught; ++seed) caught = !scene(seed * 7919u, mode, 2u, 400u);
        if (!caught) fprintf(stderr, "control not caught: %s\n", mode_name[mode]);
        CHECK(caught);
        printf("control caught: %s\n", mode_name[mode]);
    }

    /* Why find exists: asking for a previous cell with get takes a slot out of the pool. */
    static pool_t p;
    uint32_t s = 99u;
    pool_init(&p, 1u);
    CHECK(!sh2z_scache_find(&p.c, 7u, &s, 0) && s == 99u && p.c.misses == 0u && p.slot[0].state == SH2Z_SCACHE_FREE);
    CHECK(sh2z_scache_get(&p.c, 7u, 100u, false, &s) == SH2Z_SCACHE_MISS);
    CHECK(!sh2z_scache_find(&p.c, 7u, &s, 0));                 /* FILLING is not drawable */
    for (uint32_t f = 0; f < 100u; ++f) sh2z_scache_frame(&p.c);
    CHECK(p.slot[s].state == SH2Z_SCACHE_FILLING);             /* still out of the pool */
    CHECK(sh2z_scache_ready(&p.c, s));
    uint16_t where = 0xFFFFu;
    uint32_t t = 99u;
    CHECK(sh2z_scache_find(&p.c, 7u, &t, &where) && t == s && where == s + 1u && p.slot[s].last_use == p.c.frame && p.c.hits == 1u);

    printf("sprite-cache-2: %" PRIu64 " checks, %" PRIu64 " requests compared (%" PRIu64 " hit, %" PRIu64 " pending, %" PRIu64
           " claimed, %" PRIu64 " refused), %" PRIu64 " found\n", checks, total, seen[SH2Z_SCACHE_HIT], seen[SH2Z_SCACHE_PENDING],
           seen[SH2Z_SCACHE_MISS], seen[SH2Z_SCACHE_REFUSED], found);
    return 0;
}
