/* Loan store (loan-store-1) against an independent reference, with an owner that
 * takes, overwrites and frees the pages as it likes. The reference remembers the
 * whole block and compares bytes where the library compares a checksum.
 * Controls: the reference with one rule broken must disagree with the library.
 *
 * Copyright (c) 2026 SH2ZAM Contributors. MIT License.
 * Inspired by SH4ZAM by Falco Girgis and SH4ZAM Contributors.
 */
#include "sh2zam/loan_store_experimental.h"
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static uint64_t checks;
#define CHECK(e) do { ++checks; if(!(e)) { fprintf(stderr,"FAIL %s:%d: %s\n",__FILE__,__LINE__,#e); exit(EXIT_FAILURE); } } while(0)

static uint32_t seed = 1u;
static uint32_t rnd(void) { seed ^= seed << 13; seed ^= seed >> 17; seed ^= seed << 5; return seed; }
static uint32_t below(uint32_t n) { return rnd() % n; }

enum { MAX_WORDS = 16, MAX_ENTRIES = 24, MAX_PAGES = 20, MAX_BLOCKS = 4, TAGS = 60 };

/* The generated block of a tag: a function of the tag and the word. */
static uint32_t block_word(uint32_t tag, uint32_t i) {
    uint32_t h = (tag * 64u + i + 1u) * UINT32_C(2654435761);
    return h ^ h >> 13;
}

enum { RULES, IGNORE_TAKEN, IGNORE_BYTES, NO_FRONT, LOWEST_PAGE, KEEP_LOST, SHARED_PLACE, NEW_PLACE, BUGS };
static const char *const bug_name[BUGS] = {
    "none", "copies on taken pages are served", "changed bytes are served", "a hit does not move to the front",
    "places from the lowest page up", "a lost copy is not forgotten", "a place in use is given again",
    "a replaced copy's place is not kept"
};
typedef struct { uint32_t tag, page, block, words[MAX_WORDS]; } ref_copy_t;
typedef struct {
    int bug;
    uint32_t n, cap, pages, per_page, words;
    ref_copy_t list[MAX_ENTRIES]; /* newest first, no holes: holes[] counts them */
    const uint32_t *mem; const uint8_t *taken;
} ref_t;

/* The library keeps an emptied entry where it was, and that decides which entry
 * a later store uses; the reference keeps the same list with tag 0 for empty. */
static void ref_front(ref_t *m, uint32_t i) {
    const ref_copy_t c = m->list[i];
    memmove(&m->list[1], &m->list[0], i * sizeof c);
    m->list[0] = c;
}
/* 1: served, 0: no copy, -1: the page is taken, -2: the bytes changed. */
static int ref_load(ref_t *m, uint32_t tag) {
    for (uint32_t i = 0u; tag != 0u && i < m->cap; ++i) {
        ref_copy_t *c = &m->list[i];
        if (c->tag != tag) continue;
        const bool gone = m->taken[c->page] != 0u && m->bug != IGNORE_TAKEN;
        const bool other = memcmp(m->mem + (c->page * m->per_page + c->block) * m->words, c->words, m->words * 4u) != 0 &&
            m->bug != IGNORE_BYTES;
        if (!gone && !other) { if (m->bug != NO_FRONT) ref_front(m, i); return 1; }
        if (m->bug != KEEP_LOST) c->tag = 0u;
        return gone ? -1 : -2;
    }
    return 0;
}
static bool ref_store(ref_t *m, uint32_t tag, const uint32_t *src) {
    uint32_t i, best = m->cap;
    if (tag == 0u) return false;
    for (i = 0u; i < m->cap; ++i) if (m->list[i].tag == tag) best = i;
    for (i = m->cap; best == m->cap && i > 0u; --i) if (m->list[i - 1u].tag == 0u) { /* the newest hole */
        best = i - 1u;
        while (i > 1u) { --i; if (m->list[i - 1u].tag == 0u) best = i - 1u; }
    }
    if (best == m->cap) best = m->cap - 1u;
    ref_copy_t *c = &m->list[best];
    bool placed = c->tag != 0u && m->taken[c->page] == 0u && m->bug != NEW_PLACE;
    c->tag = 0u;
    for (uint32_t k = 0u; k < m->pages && !placed; ++k) {
        const uint32_t page = m->bug == LOWEST_PAGE ? k : m->pages - 1u - k;
        for (uint32_t b = 0u; b < m->per_page && !placed && m->taken[page] == 0u; ++b) {
            bool used = false;
            for (uint32_t e = 0u; e < m->cap; ++e)
                used = used || (m->list[e].tag != 0u && m->list[e].page == page && m->list[e].block == b && m->bug != SHARED_PLACE);
            if (!used) { c->page = page; c->block = b; placed = true; }
        }
    }
    if (!placed) return false;
    c->tag = tag;
    memcpy(c->words, src, m->words * 4u);
    ref_front(m, best);
    return true;
}

/* Returns 1 when the library and the reference disagree. */
static uint32_t run(int bug, uint32_t start, uint32_t steps, uint64_t counts[4]) {
    static uint32_t mem[MAX_PAGES * MAX_BLOCKS * MAX_WORDS];
    static ref_t m;
    static uint8_t taken[MAX_PAGES];
    sh2z_loan_entry_t entries[MAX_ENTRIES + 1];
    uint32_t src[MAX_WORDS], dst[MAX_WORDS + 1], lost_page = 0u, lost_sum = 0u, hits = 0u, misses = 0u, stores = 0u, none = 0u;
    sh2z_loan_t s;
    seed = start;
    memset(&s, 0xa5, sizeof s);
    memset(entries, 0xa5, sizeof entries);
    memset(&m, 0, sizeof m);
    memset(taken, 0, sizeof taken);
    s.pages = mem; s.taken = taken; s.entries = entries;
    s.page_count = 1u + below(MAX_PAGES); s.blocks_per_page = 1u + below(MAX_BLOCKS);
    s.block_bytes = 4u * (1u + below(MAX_WORDS)); s.entry_count = 1u + below(MAX_ENTRIES);
    CHECK(sh2z_loan_init(&s));
    m.bug = bug; m.cap = s.entry_count; m.pages = s.page_count; m.per_page = s.blocks_per_page; m.words = s.block_bytes / 4u;
    m.mem = mem; m.taken = taken;
    const uint32_t page_words = s.blocks_per_page * m.words, busy = below(8u);
    for (uint32_t step = 0u; step < steps; ++step) {
        const uint32_t page = below(s.page_count), tag = below(20u) ? 1u + below(TAGS) : 0u;
        if (below(10u) < busy) { /* the owner */
            if (taken[page]) {
                if (below(2u)) mem[page * page_words + below(page_words)] ^= UINT32_C(1) << below(32u); /* one bit */
                if (below(3u) == 0u) taken[page] = 0u;
            } else if (below(3u) == 0u) taken[page] = (uint8_t)(1u + below(255u));
        }
        if (below(3000u) == 0u) { sh2z_loan_clear(&s); for (uint32_t i = 0u; i < m.cap; ++i) m.list[i].tag = 0u; }
        dst[m.words] = UINT32_C(0x5ca1ab1e);
        const bool got = sh2z_loan_load(&s, tag, dst);
        const int want = ref_load(&m, tag);
        hits += want == 1; misses += want == 0; lost_page += want == -1; lost_sum += want == -2;
        CHECK(dst[m.words] == UINT32_C(0x5ca1ab1e));
        bool same = got == (want == 1);
        if (got && bug == RULES) for (uint32_t i = 0u; i < m.words; ++i) CHECK(dst[i] == block_word(tag, i));
        if (!got) {
            for (uint32_t i = 0u; i < m.words; ++i) src[i] = block_word(tag, i);
            const bool kept = sh2z_loan_store(&s, tag, src), ref_kept = ref_store(&m, tag, src);
            same = same && kept == ref_kept;
            stores += ref_kept; none += !ref_kept && tag != 0u;
        }
        same = same && s.hits == hits && s.misses == misses && s.lost_page == lost_page && s.lost_sum == lost_sum &&
            s.stores == stores && s.no_place == none;
        for (uint32_t i = 0u; i < m.cap; ++i)
            same = same && entries[i].tag == m.list[i].tag &&
                (entries[i].tag == 0u || entries[i].place == m.list[i].page * m.per_page + m.list[i].block);
        if (bug == RULES) CHECK(same);
        if (!same) return 1u;
    }
    CHECK(entries[m.cap].tag == UINT32_C(0xa5a5a5a5)); /* nothing past the entries */
    counts[0] += hits; counts[1] += lost_page; counts[2] += lost_sum; counts[3] += none;
    return 0u;
}

/* A sum that only rotates and adds, as the control: two changes can cancel. */
static uint32_t rotate_add(const uint32_t *p, uint32_t n) {
    uint32_t sum = 1u;
    while (n-- != 0u) sum = (sum << 1 | sum >> 31) + *p++;
    return sum;
}

/* Every changed bit and every pair of changed bits of a block is noticed. */
static void test_every_bit(void) {
    static uint32_t mem[16];
    uint8_t taken[1] = { 0u };
    sh2z_loan_entry_t e[1];
    uint32_t src[16], dst[16];
    sh2z_loan_t s = { mem, taken, e, 1u, 1u, 64u, 1u, 0u, 0u, 0u, 0u, 0u, 0u };
    CHECK(sh2z_loan_init(&s));
    for (uint32_t i = 0u; i < 16u; ++i) src[i] = block_word(9u, i);
    for (uint32_t bit = 0u; bit < 512u; ++bit) {
        CHECK(sh2z_loan_store(&s, 9u, src));
        CHECK(sh2z_loan_load(&s, 9u, dst) && memcmp(src, dst, sizeof src) == 0);
        mem[bit / 32u] ^= UINT32_C(1) << bit % 32u;
        CHECK(!sh2z_loan_load(&s, 9u, dst) && s.lost_sum == bit + 1u);
    }
    uint32_t weak = 0u;
    for (uint32_t a = 0u; a < 512u; ++a)
        for (uint32_t b = 0u; b < a; ++b) {
            CHECK(sh2z_loan_store(&s, 9u, src));
            mem[a / 32u] ^= UINT32_C(1) << a % 32u;
            mem[b / 32u] ^= UINT32_C(1) << b % 32u;
            weak += rotate_add(mem, 16u) == rotate_add(src, 16u);
            CHECK(!sh2z_loan_load(&s, 9u, dst));
        }
    printf("loan-store-1: all 130,816 pairs of changed bits noticed; a rotate-and-add sum misses %u\n", (unsigned)weak);
    CHECK(weak > 0u);
    sh2z_loan_t bad = s;
    bad.block_bytes = 6u; CHECK(!sh2z_loan_init(&bad)); bad = s;
    bad.blocks_per_page = 33u; CHECK(!sh2z_loan_init(&bad)); bad = s;
    bad.page_count = 0u; CHECK(!sh2z_loan_init(&bad)); bad = s;
    bad.entry_count = 0u; CHECK(!sh2z_loan_init(&bad));
}

int main(void) {
    uint64_t counts[4] = { 0u, 0u, 0u, 0u };
    test_every_bit();
    for (uint32_t i = 0u; i < 400u; ++i) (void)run(RULES, 500u + i * 7u, 3000u, counts);
    printf("loan-store-1: 1,200,000 steps as the reference: %" PRIu64 " hits, %" PRIu64 " pages taken, %" PRIu64
           " changed copies refused, %" PRIu64 " stores without a place\n", counts[0], counts[1], counts[2], counts[3]);
    CHECK(counts[0] > 0u && counts[1] > 0u && counts[2] > 0u && counts[3] > 0u);
    for (int bug = RULES + 1; bug < BUGS; ++bug) {
        uint32_t caught = 0u;
        for (uint32_t i = 0u; i < 60u; ++i) caught += run(bug, 500u + i * 7u, 3000u, counts);
        printf("  control: %s: differs in %u of 60 runs\n", bug_name[bug], (unsigned)caught);
        CHECK(caught > 0u);
    }
    printf("loan-store-1: %" PRIu64 " checks passed\n", checks);
    return EXIT_SUCCESS;
}
