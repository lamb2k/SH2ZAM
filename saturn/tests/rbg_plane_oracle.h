/* Independent references for rbg-plane-1: a dot-by-dot model of the VDP2's
 * rotation read-out (from its documented equations, coefficient mode 0), the
 * same dot found by intersecting its ray with the plane in binary64, and the
 * window from exact edge crossings, one line at a time.
 *
 * Copyright (c) 2026 SH2ZAM Contributors. MIT License.
 * Inspired by SH4ZAM by Falco Girgis and SH4ZAM Contributors.
 */
#ifndef RBG_PLANE_ORACLE_H
#define RBG_PLANE_ORACLE_H
#include "sh2zam/rbg_plane_experimental.h"

/* Texel coordinates the VDP2 reads at dot (x, y). Fields are cut to the bits the
 * hardware has. False where the coefficient is transparent. *k: the coefficient. */
static bool rbo_vdp2(const sh2z_rbg_table_t *t, int x, int y, double texel[2], double *k) {
    const uint32_t entry = (uint32_t)((int64_t)(t->coefficient_start & ~UINT32_C(63)) + (int64_t)(t->coefficient_line & ~63) * y +
                                      (int64_t)(t->coefficient_dot & ~63) * x) >> 16;
    const uint32_t c = sh2z_rbg_coefficient(entry);
    if (c & SH2Z_RBG_TRANSPARENT) return false;
    *k = (c & 0x800000u ? (double)c - 16777216.0 : (double)c) / 65536.0;
#define F(v) ((double)((v) & ~63) / 65536.0)
    const double xs = F(t->start[0]) + F(t->line[0]) * y - t->viewpoint[0], ys = F(t->start[1]) + F(t->line[1]) * y - t->viewpoint[1];
    const double zs = F(t->start[2]) - t->viewpoint[2];
    for (int a = 0; a < 2; ++a) {
        const int32_t *m = t->matrix + 3 * a;
        const double base = F(m[0]) * xs + F(m[1]) * ys + F(m[2]) * zs;
        const double step = F(m[0]) * F(t->dot[0]) + F(m[1]) * F(t->dot[1]);
        const double pivot = F(m[0]) * (t->viewpoint[0] - t->center[0]) + F(m[1]) * (t->viewpoint[1] - t->center[1]) +
                             F(m[2]) * (t->viewpoint[2] - t->center[2]) + t->center[a] + F(t->move[a]);
        texel[a] = *k * (base + step * x) + pivot;
    }
#undef F
    return true;
}

/* The texel of the plane under dot (x, y): z is the depth of the hit over the
 * scale of at. False if the ray runs along the plane. */
static bool rbo_ray(const sh2z_rbg_view_t *v, const int32_t at[3][3], const int32_t uv[3][2], int x, int y, double texel[2], double *z) {
    const double d[3] = {(x - v->center[0] / 65536.0) * 65536.0 / v->focal[0], -(y - v->center[1] / 65536.0) * 65536.0 / v->focal[1], 1.0};
    double e1[3], e2[3], n[3], hit[3];
    for (int i = 0; i < 3; ++i) { e1[i] = (double)at[1][i] - at[0][i]; e2[i] = (double)at[2][i] - at[0][i]; }
    for (int i = 0; i < 3; ++i) n[i] = e1[(i + 1) % 3] * e2[(i + 2) % 3] - e1[(i + 2) % 3] * e2[(i + 1) % 3];
    const double nd = n[0] * d[0] + n[1] * d[1] + n[2] * d[2], np = n[0] * at[0][0] + n[1] * at[0][1] + n[2] * at[0][2];
    if (nd == 0.0) return false;
    *z = np / nd;
    for (int i = 0; i < 3; ++i) hit[i] = *z * d[i] - at[0][i];
    /* hit = s e1 + t e2, from the normal equations */
    double a = 0, b = 0, c = 0, p = 0, q = 0;
    for (int i = 0; i < 3; ++i) { a += e1[i] * e1[i]; b += e1[i] * e2[i]; c += e2[i] * e2[i]; p += hit[i] * e1[i]; q += hit[i] * e2[i]; }
    const double det = a * c - b * b, s = (p * c - q * b) / det, t = (q * a - p * b) / det;
    for (int i = 0; i < 2; ++i) texel[i] = (uv[0][i] + s * (uv[1][i] - uv[0][i]) + t * (uv[2][i] - uv[0][i])) / 32.0;
    return true;
}

static int64_t rbo_floor(int64_t n, int64_t d) { return n / d - (n % d < 0); }     /* d > 0 */
/* The span of line y before clipping, and the lowest distance (in 1/65536 dot) of a crossing from
 * the point where it would change a dot. False if no edge crosses the line. */
static bool rbo_line(const int32_t (*xy)[2], uint32_t count, int32_t y, int32_t *first, int32_t *last, int64_t *slack) {
    const int64_t line = (int64_t)y * 65536 + 32768;
    bool any = false;
    *slack = 65536;
    for (uint32_t i = 0; i < count; ++i) {
        const int32_t *a = xy[i], *b = xy[(i + 1u) % count];
        if ((a[1] <= line) == (b[1] <= line)) continue;
        if (a[1] > b[1]) { const int32_t *t = a; a = b; b = t; }
        /* x = a + dx (line - ay) / dy, floored and with one more bit to round up */
        const int64_t n = ((int64_t)b[0] - a[0]) * (line - a[1]), d = (int64_t)b[1] - a[1];
        const int64_t lo = a[0] + rbo_floor(n, d), up = lo + (rbo_floor(n, d) * d != n);
        const int32_t f = (int32_t)rbo_floor(up - 32768 + 65535, 65536), l = (int32_t)rbo_floor(lo - 32768, 65536);
        const int64_t part = lo - 32768 - 65536 * rbo_floor(lo - 32768, 65536);
        const int64_t s = part < 65536 - part ? part : 65536 - part;
        if (s < *slack) *slack = s;
        if (!any || f < *first) *first = f;
        if (!any || l > *last) *last = l;
        any = true;
    }
    return any;
}
#endif
