/* Faster cell4z decoder (cell4z-fast-1): checked against the pixels that were
 * encoded and against sh2z_cell4z_decode, on valid, cut and random streams.
 * Buffers are exact-size allocations, so a read past the end is caught by the
 * sanitizers. Controls: a fast table with one wrong field must be noticed.
 *
 * Copyright (c) 2026 SH2ZAM Contributors. MIT License.
 * Inspired by SH4ZAM by Falco Girgis and SH4ZAM Contributors.
 */
#include "sh2zam/cell4z_fast_experimental.h"
#include "cell4z_fixture.h"
#include <inttypes.h>
#include <stdio.h>

static uint64_t checks;
#define CHECK(e) do { ++checks; if (!(e)) { fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #e); exit(EXIT_FAILURE); } } while (0)

enum { WORDS = C4_WMAX * C4_HMAX / 4 };
static uint8_t arena[16384], scratch[SH2Z_CELL4Z_FAST_SCRATCH];
static uint32_t fast_words[SH2Z_CELL4Z_FAST_BYTES / 4u];
static uint8_t *const fast = (uint8_t *)fast_words;
static sh2z_cell4z_tables_t tables;
static c4_codes_t codes;
static uint8_t px[C4_WMAX * C4_HMAX];

typedef struct { bool ok; size_t bits; uint16_t out[WORDS + 1]; } result_t;
static result_t run(bool quick, uint32_t w, uint32_t h, const uint8_t *s, size_t n) {
    result_t r;
    r.bits = 0;
    for (unsigned i = 0; i <= WORDS; ++i) r.out[i] = 0xBEEFu;
    r.ok = quick ? sh2z_cell4z_fast_decode(r.out, w, h, s, n, arena, &tables, fast, &r.bits)
                 : sh2z_cell4z_decode(r.out, w, h, s, n, arena, &tables, &r.bits);
    return r;
}
static bool matches_pixels(const result_t *r, uint32_t w, uint32_t h) {
    for (uint32_t p = 0; p < w * h; ++p)
        if (((r->out[p >> 2] >> (12u - 4u * (p & 3u))) & 15u) != px[p]) return false;
    return r->out[w * h / 4u] == 0xBEEFu;
}
static bool same(const result_t *a, const result_t *b) {
    if (a->ok != b->ok) return false;
    return !a->ok || (a->bits == b->bits && !memcmp(a->out, b->out, sizeof a->out));
}

static uint64_t good, bad_streams, bad_ok;
/* One synthetic cell. Returns false as soon as the fast decoder is wrong. */
static bool cell(unsigned kind, bool hostile) {
    const uint32_t w = 8u * (1u + c4_rnd() % 8u), h = 1u + c4_rnd() % 48u;
    static uint8_t stream[C4_WMAX * C4_HMAX * 2];
    c4_pixels(px, w, h, kind);
    const size_t bits = c4_encode(stream, sizeof stream, &codes, px, w, h);
    CHECK(bits != 0u);
    const size_t own = (bits + 15u) / 16u * 2u, n = own + SH2Z_CELL4Z_SLACK(w, tables.lmax);
    uint8_t *buf = (uint8_t *)malloc(n);
    CHECK(buf != 0);
    memcpy(buf, stream, own);
    for (size_t i = own; i < n; ++i) buf[i] = (uint8_t)c4_rnd();
    result_t f = run(true, w, h, buf, n);
    bool ok = f.ok && f.bits == bits && matches_pixels(&f, w, h);
    if (ok) ++good;
    for (unsigned g = 0; ok && hostile && g < 12u; ++g) {
        size_t m = n;
        if (g < 4u) m = 2u + 2u * (c4_rnd() % (uint32_t)(n / 2u));              /* cut short */
        else if (g < 8u) buf[c4_rnd() % (uint32_t)own] ^= (uint8_t)(1u << (c4_rnd() & 7u));    /* damaged */
        else for (size_t i = 0; i < n; ++i) buf[i] = (uint8_t)c4_rnd();          /* noise */
        uint8_t *tight = (uint8_t *)malloc(m);
        CHECK(tight != 0);
        memcpy(tight, buf, m);
        const result_t a = run(true, w, h, tight, m), b = run(false, w, h, tight, m);
        ok = same(&a, &b);
        ++bad_streams;
        bad_ok += a.ok;
        free(tight);
    }
    free(buf);
    return ok;
}

/* Tables whose codes are not fitted to anything: random complete codes. */
static void random_code(uint8_t *len) {
    unsigned n = 1;
    uint8_t leaf[SH2Z_CELL4Z_SYMBOLS] = {0};
    while (n < SH2Z_CELL4Z_SYMBOLS) {      /* split a random leaf */
        const unsigned k = c4_rnd() % n;
        if (leaf[k] >= 15u) continue;
        ++leaf[k];
        leaf[n++] = leaf[k];
    }
    for (unsigned s = 0; s < n; ++s) len[s] = leaf[s];
    for (unsigned s = n; s-- > 1u;) {
        const unsigned j = c4_rnd() % (s + 1u);
        const uint8_t v = len[s];
        len[s] = len[j]; len[j] = v;
    }
}

static void build(void) {
    CHECK(sh2z_cell4z_build(arena, sizeof arena, &codes.len[0][0], &tables) != 0u);
    CHECK(sh2z_cell4z_fast_build(fast, scratch, &codes.len[0][0], arena, &tables));
}

/* Breaks one kind of table field everywhere; the cells must show it. */
static bool control(unsigned what) {
    static const char *const name[4] = {"pixel pair", "next context", "bits taken", "run length"};
    unsigned hit = 0;
    for (unsigned k = 0; k < 16u; ++k)
        for (unsigned i = 0; i < 64u; ++i) {
            uint8_t *e = fast + 196u * k + i;
            const unsigned n = e[128];
            if (what == 0u && n < 64u) { e[0] ^= 1u; ++hit; }
            if (what == 1u && n < 64u) { e[64] ^= 4u; ++hit; }
            if (what == 2u && n > 64u && n < 96u) { e[128] = (uint8_t)(n == 68u ? 72u : n - 4u); ++hit; }
            if (what == 3u && n > 96u) { --e[64]; ++hit; }
        }
    CHECK(hit > 0u);
    for (unsigned i = 0; i < 40u; ++i)
        if (!cell(i % C4_KINDS, false)) { printf("control caught: %s (%u entries)\n", name[what], hit); return true; }
    fprintf(stderr, "control not caught: %s\n", name[what]);
    return false;
}

int main(void) {
    _Static_assert(sizeof fast_words == SH2Z_CELL4Z_FAST_BYTES, "size");
    for (unsigned kind = 0; kind < C4_KINDS; ++kind) {
        CHECK(c4_codes(&codes, kind, 60u));
        build();
        for (unsigned i = 0; i < 300u; ++i) CHECK(cell(i % 3u ? kind : i / 3u % C4_KINDS, true));
    }
    for (unsigned round = 0; round < 60u; ++round) {
        for (unsigned k = 0; k < SH2Z_CELL4Z_CONTEXTS; ++k) {
            static uint8_t table[2048];
            /* a very deep code can exceed the vlc-2 table format: draw again */
            do random_code(codes.len[k]);
            while (sh2z_vlc2_build(table, sizeof table, codes.len[k], SH2Z_CELL4Z_SYMBOLS, SH2Z_CELL4Z_W, codes.code[k]) == 0u);
        }
        build();
        for (unsigned i = 0; i < 20u; ++i) CHECK(cell(i % C4_KINDS, true));
    }
    CHECK(bad_ok > 0u && bad_ok < bad_streams);     /* both outcomes were compared */

    /* Contexts with a single one-bit code: half the windows are not a code. */
    memset(codes.len, 0, sizeof codes.len);
    for (unsigned k = 0; k < SH2Z_CELL4Z_CONTEXTS; ++k) codes.len[k][k] = 1u;
    build();
    {
        const uint8_t zero[64] = {0};
        const result_t a = run(true, 8u, 4u, zero, sizeof zero), b = run(false, 8u, 4u, zero, sizeof zero);
        CHECK(a.ok && same(&a, &b));
    }

    /* Refusals */
    CHECK(c4_codes(&codes, 0u, 60u));
    build();
    memset(fast, 0x5A, SH2Z_CELL4Z_FAST_BYTES);
    const uint8_t *const len = &codes.len[0][0];
    CHECK(!sh2z_cell4z_fast_build(0, scratch, len, arena, &tables) && !sh2z_cell4z_fast_build(fast, 0, len, arena, &tables));
    CHECK(!sh2z_cell4z_fast_build(fast, scratch, 0, arena, &tables) && !sh2z_cell4z_fast_build(fast, scratch, len, 0, &tables));
    CHECK(!sh2z_cell4z_fast_build(fast, scratch, len, arena, 0) && !sh2z_cell4z_fast_build(fast + 2, scratch, len, arena, &tables));
    sh2z_cell4z_tables_t other = tables;
    other.size[7] = (uint16_t)(other.size[7] + 2u);
    CHECK(!sh2z_cell4z_fast_build(fast, scratch, len, arena, &other));
    const uint8_t keep = codes.len[3][5];
    codes.len[3][5] = 0u;                           /* no longer a complete code */
    CHECK(!sh2z_cell4z_fast_build(fast, scratch, len, arena, &tables));
    codes.len[3][5] = keep;
    for (unsigned i = 0; i < SH2Z_CELL4Z_FAST_BYTES; ++i) CHECK(fast[i] == 0x5Au);
    build();
    const uint8_t z[4] = {0, 0, 0, 0};
    CHECK(!run(true, 12u, 1u, z, 4u).ok && !run(true, 0u, 1u, z, 4u).ok && !run(true, 512u, 1u, z, 4u).ok);
    CHECK(!run(true, 8u, 0u, z, 4u).ok && !run(true, 8u, 256u, z, 4u).ok && !run(true, 8u, 1u, z, 1u).ok);

    for (unsigned what = 0; what < 4u; ++what) { build(); CHECK(control(what)); }
    printf("cell4z-fast-1: %" PRIu64 " checks, %" PRIu64 " cells, %" PRIu64 " hostile streams (%" PRIu64 " decoded)\n", checks, good, bad_streams, bad_ok);
    return 0;
}
