/* Experimental VDP2 rotation background as a perspective plane (rbg-plane-1).
 *
 * Copyright (c) 2026 SH2ZAM Contributors. MIT License.
 * Inspired by SH4ZAM by Falco Girgis and SH4ZAM Contributors.
 */
#include "sh2zam/rbg_plane_experimental.h"
#include "sh2zam/divu_experimental.h"

_Static_assert(sizeof(sh2z_rbg_table_t) == 96u, "VDP2 rotation parameter table");

/* ---- The plane ----
 * With P the matrix whose rows are the three points, a view ray r meets the plane
 * where r = P^T b; its texel is (sum b_i uv_i) / (sum b_i). The adjugate of P^T
 * replaces its inverse, so texel and depth are linear forms of the ray and
 * hence of the dot: u = (H0 . d) / (H2 . d), v = (H1 . d) / (H2 . d), d = (x, y, 1).
 * H2 is scaled to 1 at the screen corner where it is largest; the table entry is
 * 16384 + 8192 H2 . d, its value 1 / (4 H2 . d), and the matrix holds 4 H0 and 4 H1. */

static int64_t mag(int64_t n) { return n < 0 ? -n : n; }
/* Truncating and rounding (half away from zero) division by 2^k. */
static int64_t div_p2(int64_t n, unsigned k) {
    return n < 0 ? -(int64_t)((uint64_t)-n >> k) : (int64_t)((uint64_t)n >> k);
}
static int64_t round_p2(int64_t n, unsigned k) {
    const int64_t half = (int64_t)1 << (k - 1u);
    return n < 0 ? -(int64_t)((uint64_t)(half - n) >> k) : (int64_t)((uint64_t)(n + half) >> k);
}
static int64_t round_div(int64_t n, int64_t d) { return n < 0 ? -((d / 2 - n) / d) : (n + d / 2) / d; }
/* n * 2^24 / d without passing 64 bits. */
static int64_t q24(int64_t n, int64_t d) {
    const int64_t q = n / d;
    return q * 16777216 + (n - q * d) * 16777216 / d;
}
static bool period_ok(uint32_t p) { return p >= 8u && p <= 1024u && (p & (p - 1u)) == 0u; }

bool sh2z_rbg_plane(sh2z_rbg_table_t *out, const sh2z_rbg_view_t *view, const int32_t (*at)[3],
                    const int32_t (*uv)[2], const uint16_t *period, uint32_t *index) {
    if (!out || !view || !at || !uv || !period || !period_ok(period[0]) || !period_ok(period[1])) return false;
    if (view->focal[0] < 16 * 65536 || view->focal[1] < 16 * 65536) return false;
    if (view->width < 2u || view->width > 352u || view->height < 2u || view->height > 256u) return false;
    const int32_t right = view->width - 1, bottom = view->height - 1;
    const int32_t half_w = view->width / 2, half_h = view->height / 2;
    int64_t adj[3][3], largest = 0;
    int32_t p[3][3];
    uint32_t span = 0u;

    for (unsigned i = 0u; i < 3u; ++i) {
        for (unsigned j = 0u; j < 3u; ++j) span |= at[i][j] < 0 ? 0u - (uint32_t)at[i][j] : (uint32_t)at[i][j];
        if (uv[i][0] < -32768 || uv[i][0] > 32767 || uv[i][1] < -32768 || uv[i][1] > 32767) return false;
    }
    unsigned shift = 0u;                    /* coordinates to 23 bits: the scale cancels */
    while ((span >> shift) >= (1u << 23)) ++shift;
    for (unsigned i = 0u; i < 3u; ++i)
        for (unsigned j = 0u; j < 3u; ++j) p[i][j] = (int32_t)div_p2(at[i][j], shift);
    for (unsigned i = 0u; i < 3u; ++i) {
        const int32_t *a = p[(i + 1u) % 3u], *b = p[(i + 2u) % 3u];
        for (unsigned j = 0u; j < 3u; ++j) {
            const unsigned k = (j + 1u) % 3u, l = (j + 2u) % 3u;
            adj[i][j] = (int64_t)a[k] * b[l] - (int64_t)a[l] * b[k];
            if (mag(adj[i][j]) > largest) largest = mag(adj[i][j]);
        }
    }
    /* The sum of the rows is the plane's normal: 0 for three points on a line. */
    if (adj[0][0] + adj[1][0] + adj[2][0] == 0 && adj[0][1] + adj[1][1] + adj[2][1] == 0 &&
        adj[0][2] + adj[1][2] + adj[2][2] == 0) return false;
    shift = 0u;
    while ((largest >> shift) > (1 << 22)) ++shift;
    /* The determinant is 0 for a plane through the eye; the cut to 22 bits leaves less than 2^25. */
    int64_t det = 0;
    for (unsigned j = 0u; j < 3u; ++j) det += p[0][j] * div_p2(adj[0][j], shift);
    if (mag(det) < (shift ? 1 << 25 : 1)) return false;

    /* The linear forms on rays, |rows| < 2^39. */
    int64_t rows[3][3] = {{0, 0, 0}, {0, 0, 0}, {0, 0, 0}}, raw[3][3];
    for (unsigned i = 0u; i < 3u; ++i)
        for (unsigned j = 0u; j < 3u; ++j) {
            const int64_t c = div_p2(adj[i][j], shift);
            rows[0][j] += uv[i][0] * c;
            rows[1][j] += uv[i][1] * c;
            rows[2][j] += c;
        }
    /* On dots: the ray of dot (x, y) is (x rx + x0, y ry + y0, 1), Q20, with
     * rx and ry in Q28: they are multiplied by up to 352. uv leaves its 1/32 unit here. */
    const int64_t rx = (INT64_C(1) << 44) / view->focal[0], ry = -((INT64_C(1) << 44) / view->focal[1]);
    const int64_t x0 = -(int64_t)view->center[0] * 1048576 / view->focal[0];
    const int64_t y0 = (int64_t)view->center[1] * 1048576 / view->focal[1];
    if (mag(x0) > (1 << 22) || mag(y0) > (1 << 22)) return false;
    for (unsigned i = 0u; i < 3u; ++i) {
        raw[i][0] = div_p2(rows[i][0] * rx, 8u);
        raw[i][1] = div_p2(rows[i][1] * ry, 8u);
        raw[i][2] = rows[i][0] * x0 + rows[i][1] * y0 + rows[i][2] * 1048576;
        if (i < 2u) for (unsigned j = 0u; j < 3u; ++j) raw[i][j] = div_p2(raw[i][j], 5u);
    }
    /* The largest corner depth becomes the unit, 2^36 < extent <= 2^37. */
    int64_t extent = 0;
    for (unsigned k = 0u; k < 4u; ++k) {
        const int64_t d = mag(raw[2][0] * (k & 1u ? right : 0) + raw[2][1] * (k & 2u ? bottom : 0) + raw[2][2]);
        if (d > extent) extent = d;
    }
    if (extent < 1024) return false;
    shift = 0u;
    while ((extent >> shift) > (INT64_C(1) << 37)) ++shift;
    extent >>= shift;
    for (unsigned i = 0u; i < 3u; ++i)
        for (unsigned j = 0u; j < 3u; ++j) raw[i][j] = div_p2(raw[i][j], shift);
    unsigned coarse = 0u;                   /* corner sums to 17 bits for a depth */
    while ((extent >> coarse) > (1 << 16)) ++coarse;

    int32_t matrix[6];
    for (unsigned axis = 0u; axis < 2u; ++axis) {
        /* Whole periods that bring the texels of the four corners nearest to 0, weighted
         * by depth: adding a multiple of H2 to H0 shifts every texel by a constant. This is
         * done before the division by extent, so a far offset costs no precision. */
        int64_t num = 0, den = 0;
        for (unsigned k = 0u; k < 4u; ++k) {
            const int32_t x = k & 1u ? right : 0, y = k & 2u ? bottom : 0;
            const int64_t d = div_p2(raw[2][0] * x + raw[2][1] * y + raw[2][2], coarse);
            const int64_t n = div_p2(raw[axis][0] * x + raw[axis][1] * y + raw[axis][2], coarse);
            if (mag(n) > (1 << 28)) return false;
            num += n * d;
            den += d * d;
        }
        const int64_t offset = round_div(num, den * period[axis]) * period[axis];
        int64_t n[3];
        for (unsigned j = 0u; j < 3u; ++j) n[j] = raw[axis][j] - offset * raw[2][j];
        /* start is (-width / 2, -height / 2, 1024): the constant term moves to the third column. */
        n[2] = n[2] + half_w * n[0] + half_h * n[1];
        for (unsigned j = 0u; j < 3u; ++j) {
            const unsigned down = j == 2u ? 22u : 12u;              /* 4 H in ten fraction bits; column 3 over 1024 */
            if (mag(n[j]) >= extent * (j == 2u ? 2049 : 3)) return false;
            const int64_t word = round_p2(q24(n[j], extent), down) * 64;
            if (word < -524288 || word >= 524288) return false;     /* -8 .. 8 */
            matrix[3u * axis + j] = (int32_t)word;
        }
    }
    int64_t depth[3];
    for (unsigned j = 0u; j < 3u; ++j) depth[j] = q24(raw[2][j], extent);
    const int64_t k0 = round_p2(depth[2], 1u) * 64 + (INT64_C(16384) << 16);
    const int64_t ky = round_p2(depth[1], 1u) * 64, kx = round_p2(depth[0], 1u) * 64;
    uint32_t lo = SH2Z_RBG_COEFFICIENTS - 1u, hi = 0u;
    if (mag(kx) >= (INT64_C(1) << 25) || mag(ky) >= (INT64_C(1) << 25)) return false;   /* -512 .. 512 */
    for (unsigned k = 0u; k < 4u; ++k) {
        const int64_t e = k0 + kx * (k & 1u ? right : 0) + ky * (k & 2u ? bottom : 0);
        if (e < 0 || e >= ((int64_t)SH2Z_RBG_COEFFICIENTS << 16)) return false;
        const uint32_t entry = (uint32_t)(e >> 16);
        if (entry < lo) lo = entry;
        if (entry > hi) hi = entry;
    }
    for (unsigned j = 0u; j < 6u; ++j) out->matrix[j] = matrix[j];
    out->start[0] = -half_w * 65536; out->start[1] = -half_h * 65536; out->start[2] = 1024 * 65536;
    out->line[0] = 0; out->line[1] = 65536;
    out->dot[0] = 65536; out->dot[1] = 0;
    for (unsigned j = 0u; j < 3u; ++j) { out->viewpoint[j] = 0; out->center[j] = 0; }
    out->pad0 = out->pad1 = 0;
    out->move[0] = out->move[1] = 0;
    out->scale[0] = out->scale[1] = 65536;
    out->coefficient_start = (uint32_t)k0;
    out->coefficient_line = (int32_t)ky;
    out->coefficient_dot = (int32_t)kx;
    if (index) { index[0] = lo; index[1] = hi; }
    return true;
}

uint32_t sh2z_rbg_coefficient(uint32_t index) {
    if (index >= SH2Z_RBG_COEFFICIENTS) return SH2Z_RBG_TRANSPARENT;
    /* Twice the distance of the entry's middle from the horizon entry; always odd. */
    const int32_t twice = 2 * (int32_t)index - 32768 + 1, a = twice < 0 ? -twice : twice;
    if (a <= 32) return SH2Z_RBG_TRANSPARENT;       /* 2^28 / 33 is the largest that fits 24 bits signed */
    const int32_t value = (268435456 + a / 2) / a;
    return (uint32_t)(twice < 0 ? -value : value) & 0x00FFFFFFu;
}

/* ---- The line window ---- */

/* The first line whose centre (l + 1/2) is at or below y. */
static inline int32_t first_line(int32_t y) { return (y + 32767) >> 16; }

static inline int32_t quotient(int64_t n, int32_t d, bool divu) {
    if (divu) {
        sh2z_divu_t t;
        sh2z_divu_start64(&t, (int32_t)(uint32_t)((uint64_t)n >> 32), (uint32_t)(uint64_t)n, d);
        return sh2z_divu_finish(&t, 0);
    }
    return (int32_t)(n / d);
}

#if defined(__GNUC__)
__attribute__((always_inline))
#endif
static inline bool window_core(uint16_t (*window)[2], uint32_t height, const int32_t clip[4],
                               const int32_t (*xy)[2], uint32_t count, uint32_t *visible, bool divu) {
    const int32_t limit = 16384 * 65536 - 1;       /* differences fit 32 bits */
    if (!window || !clip || (!xy && count) || height == 0u || height > 256u) return false;
    if (clip[0] < 0 || clip[2] > 512 || clip[1] < 0 || clip[3] > (int32_t)height) return false;
    for (uint32_t i = 0u; i < count; ++i)
        if (xy[i][0] < -limit || xy[i][0] > limit || xy[i][1] < -limit || xy[i][1] > limit) return false;

    /* While edges are walked a line holds its leftmost first dot and rightmost last dot as
     * signed 16-bit numbers; only the lines the polygon reaches are set up. */
    int32_t top = clip[3], bottom = clip[1];
    for (uint32_t i = 0u; i < count; ++i) {
        const int32_t l = first_line(xy[i][1]);
        if (l < top) top = l;
        if (l > bottom) bottom = l;
    }
    if (top < clip[1]) top = clip[1];
    if (bottom > clip[3]) bottom = clip[3];
    for (int32_t y = 0; y < (int32_t)height; ++y) {
        const bool reached = y >= top && y < bottom;
        window[y][0] = reached ? 0x7FFFu : SH2Z_RBG_WINDOW_EMPTY0;
        window[y][1] = reached ? 0x8000u : SH2Z_RBG_WINDOW_EMPTY1;
    }
    for (uint32_t i = 0u; i < count; ++i) {
        const int32_t *a = xy[i], *b = xy[i + 1u < count ? i + 1u : 0u];
        if (a[1] > b[1]) { const int32_t *t = a; a = b; b = t; }
        int32_t y = first_line(a[1]), end = first_line(b[1]);
        if (y < top) y = top;
        if (end > bottom) end = bottom;
        if (y >= end) continue;
        const int32_t dy = b[1] - a[1];             /* > 0: a line centre lies between */
        const int64_t dx = (int64_t)b[0] - a[0];
        /* Unsigned, so the step past the last line may wrap. */
        uint32_t x = (uint32_t)(a[0] + quotient(dx * (y * 65536 + 32768 - a[1]), dy, divu));
        const uint32_t step = end - y > 1 ? (uint32_t)quotient(dx * 65536, dy, divu) : 0u;
        for (; y < end; ++y, x += step) {
            const int32_t first = ((int32_t)x + 32767) >> 16, last = ((int32_t)x - 32768) >> 16;
            if (first < (int16_t)window[y][0]) window[y][0] = (uint16_t)first;
            if (last > (int16_t)window[y][1]) window[y][1] = (uint16_t)last;
        }
    }
    uint32_t lines = 0u;
    for (int32_t y = top; y < bottom; ++y) {
        int32_t first = (int16_t)window[y][0], last = (int16_t)window[y][1];
        if (first < clip[0]) first = clip[0];
        if (last >= clip[2]) last = clip[2] - 1;
        if (first <= last) {
            window[y][0] = (uint16_t)(2 * first);
            window[y][1] = (uint16_t)(2 * last);
            ++lines;
        } else {
            window[y][0] = SH2Z_RBG_WINDOW_EMPTY0;
            window[y][1] = SH2Z_RBG_WINDOW_EMPTY1;
        }
    }
    if (visible) *visible = lines;
    return true;
}

bool sh2z_rbg_window(uint16_t (*window)[2], uint32_t height, const int32_t clip[4],
                     const int32_t (*xy)[2], uint32_t count, uint32_t *visible) {
    return window_core(window, height, clip, xy, count, visible, false);
}
bool sh2z_rbg_window_divu(uint16_t (*window)[2], uint32_t height, const int32_t clip[4],
                          const int32_t (*xy)[2], uint32_t count, uint32_t *visible) {
    return window_core(window, height, clip, xy, count, visible, true);
}
