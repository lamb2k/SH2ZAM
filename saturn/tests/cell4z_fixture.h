/* Synthetic cell4z cells, an encoder and code tables, shared by the cell4z-fast-1
 * host tests and its SH-2 model harness. Nothing here is derived from any
 * game's data: pixels come from a seeded generator.
 *
 * Copyright (c) 2026 SH2ZAM Contributors. MIT License.
 * Inspired by SH4ZAM by Falco Girgis and SH4ZAM Contributors.
 */
#ifndef CELL4Z_FIXTURE_H
#define CELL4Z_FIXTURE_H
#include "sh2zam/sprite_cache_experimental.h"
#include "sh2zam/vlc_experimental.h"
#include <stdlib.h>
#include <string.h>

enum { C4_WMAX = 64, C4_HMAX = 48, C4_KINDS = 4 };
static uint32_t c4_rng = UINT32_C(0x2545f491);
static uint32_t c4_rnd(void) { c4_rng ^= c4_rng << 13; c4_rng ^= c4_rng >> 17; c4_rng ^= c4_rng << 5; return c4_rng; }

/* kind 0: an opaque banded blob on a transparent ground; 1: long flat areas
 * (short codes, mostly pairs); 2: noise (long codes, mostly the slow step);
 * 3: sparse single pixels between short transparent gaps (singles and runs). */
static void c4_pixels(uint8_t *px, uint32_t w, uint32_t h, unsigned kind) {
    const int32_t cx = (int32_t)(w / 2u), cy = (int32_t)(h / 2u);
    const int32_t rx = cx - (int32_t)(c4_rnd() % (w / 4u + 1u)), ry = cy + 1 - (int32_t)(c4_rnd() % (h / 3u + 1u));
    uint32_t flat = c4_rnd() & 15u;
    for (uint32_t y = 0; y < h; ++y)
        for (uint32_t x = 0; x < w; ++x) {
            uint32_t v = 0u;
            if (kind == 0u) {
                const int32_t dx = (int32_t)x - cx, dy = (int32_t)y - cy;
                if (dx * dx * ry * ry + dy * dy * rx * rx <= rx * rx * ry * ry) v = 1u + (x / 3u + y / 2u + (c4_rnd() % 5u == 0u)) % 15u;
            } else if (kind == 1u) {
                if (c4_rnd() % 11u == 0u) flat = c4_rnd() % 5u;
                v = flat;
            } else if (kind == 2u) {
                v = c4_rnd() & 15u;
            } else if (c4_rnd() % 4u == 0u) {
                v = 1u + c4_rnd() % 3u;
            }
            px[y * w + x] = (uint8_t)v;
        }
}

typedef struct { uint8_t ctx, sym; } c4_tok_t;
static uint32_t c4_tokens(const uint8_t *px, uint32_t w, uint32_t h, c4_tok_t *out) {
    uint32_t n = 0;
    for (uint32_t y = 0; y < h; ++y, px += w) {
        uint8_t prev = 0;
        for (uint32_t x = 0; x < w; ++n) {
            uint32_t z = 0;
            while (x + z < w && px[x + z] == 0u) ++z;
            out[n].ctx = prev;
            if (z >= 2u) {
                unsigned r = 13;
                while (sh2z_cell4z_runs[r] > z) --r;
                out[n].sym = (uint8_t)(16u + r);
                x += sh2z_cell4z_runs[r];
                prev = 0;
            } else {
                out[n].sym = prev = px[x++];
            }
        }
    }
    return n;
}

typedef struct {
    uint8_t len[SH2Z_CELL4Z_CONTEXTS][SH2Z_CELL4Z_SYMBOLS];
    uint16_t code[SH2Z_CELL4Z_CONTEXTS][SH2Z_CELL4Z_SYMBOLS];
} c4_codes_t;

/* Length-limited codes from the symbol counts of `cells` cells of one kind. */
static bool c4_codes(c4_codes_t *c, unsigned kind, unsigned cells) {
    static uint32_t freq[SH2Z_CELL4Z_CONTEXTS][256];
    static uint8_t px[C4_WMAX * C4_HMAX];
    static c4_tok_t tok[C4_WMAX * C4_HMAX];
    static uint8_t table[2048];
    memset(freq, 0, sizeof freq);
    for (unsigned i = 0; i < cells; ++i) {
        const uint32_t w = 8u * (1u + c4_rnd() % 8u), h = 1u + c4_rnd() % 48u;
        c4_pixels(px, w, h, kind);
        const uint32_t n = c4_tokens(px, w, h, tok);
        for (uint32_t k = 0; k < n; ++k) ++freq[tok[k].ctx][tok[k].sym];
    }
    for (unsigned k = 0; k < SH2Z_CELL4Z_CONTEXTS; ++k) {
        sh2z_vlc8_t t8;
        uint8_t l8[256];
        uint16_t c8[256];
        for (unsigned s = 0; s < SH2Z_CELL4Z_SYMBOLS; ++s) ++freq[k][s];   /* every symbol codable */
        if (!sh2z_vlc8_build(&t8, freq[k], 8u, 15u, l8, c8)) return false;
        memcpy(c->len[k], l8, SH2Z_CELL4Z_SYMBOLS);
        if (!sh2z_vlc2_build(table, sizeof table, c->len[k], SH2Z_CELL4Z_SYMBOLS, SH2Z_CELL4Z_W, c->code[k])) return false;
    }
    return true;
}

/* Encodes a cell into out (zero-filled here, capacity cap). Returns its bits, or 0 if it does not fit. */
static size_t c4_encode(uint8_t *out, size_t cap, const c4_codes_t *c, const uint8_t *px, uint32_t w, uint32_t h) {
    static c4_tok_t tok[C4_WMAX * C4_HMAX];
    const uint32_t n = c4_tokens(px, w, h, tok);
    size_t bits = 0;
    memset(out, 0, cap);
    for (uint32_t k = 0; k < n; ++k) {
        const unsigned len = c->len[tok[k].ctx][tok[k].sym], code = c->code[tok[k].ctx][tok[k].sym];
        if ((bits + len + 7u) / 8u > cap) return 0;
        for (unsigned b = 0; b < len; ++b, ++bits)
            out[bits >> 3] = (uint8_t)(out[bits >> 3] | ((code >> b) & 1u) << (bits & 7u));
    }
    return bits;
}
#endif
