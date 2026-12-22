/* VDP2 perspective plane (rbg-plane-1): the table through a model of the VDP2's
 * read-out against a ray caster, the coefficient table, and the window against
 * exact crossings. Each comparison has controls that must fail.
 *
 * Copyright (c) 2026 SH2ZAM Contributors. MIT License.
 * Inspired by SH4ZAM by Falco Girgis and SH4ZAM Contributors.
 */
#include "sh2zam/rbg_plane_experimental.h"
#include "rbg_plane_oracle.h"
#include <inttypes.h>
#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static uint64_t checks;
#define CHECK(e) do { ++checks; if (!(e)) { fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #e); exit(EXIT_FAILURE); } } while (0)
static uint32_t rng = UINT32_C(0x2545f491);
static uint32_t rnd(void) { rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5; return rng; }
static double unit(void) { return rnd() / 4294967296.0; }
static double range(double a, double b) { return a + (b - a) * unit(); }

/* ---- The plane ---- */
typedef struct { sh2z_rbg_view_t view; int32_t at[3][3], uv[3][2]; uint16_t period[2]; } plane_t;

/* A camera above (or below) a level plane, looking some way down (up) and rolled. */
static plane_t make_plane(void) {
    plane_t p;
    const bool wide = rnd() & 1u;
    p.view.width = wide ? 352u : 320u;
    p.view.height = (uint16_t)(rnd() % 3u ? 224u : rnd() & 1u ? 240u : 256u);
    p.view.focal[0] = (int32_t)(range(120, 500) * 65536); p.view.focal[1] = (int32_t)(p.view.focal[0] * range(0.8, 1.2));
    p.view.center[0] = (int32_t)(range(0.3, 0.7) * p.view.width * 65536); p.view.center[1] = (int32_t)(range(0.2, 0.8) * p.view.height * 65536);
    p.period[0] = (uint16_t)(8u << rnd() % 8u); p.period[1] = (uint16_t)(8u << rnd() % 8u);
    const double height = range(20, 400) * (rnd() & 1u ? 1 : -1), yaw = range(0, 6.2831853), roll = range(-0.6, 0.6);
    const double pitch = height > 0 ? range(-0.1, 1.2) : range(-1.2, 0.1), size = range(150, 600), scale = pow(2.0, range(2, 12));
    for (int i = 0; i < 3; ++i) {
        const double wx = size * (i == 1), wz = size * (i == 2) + size * 0.3, wy = -height;
        const double x1 = wx * cos(yaw) - wz * sin(yaw), z1 = wx * sin(yaw) + wz * cos(yaw);
        const double y2 = wy * cos(pitch) + z1 * sin(pitch), z2 = z1 * cos(pitch) - wy * sin(pitch);
        const double v[3] = {x1 * cos(roll) - y2 * sin(roll), x1 * sin(roll) + y2 * cos(roll), z2};
        for (int j = 0; j < 3; ++j) p.at[i][j] = (int32_t)lrint(v[j] * scale);
        p.uv[i][0] = (int32_t)(size * range(0.9, 1.1) * 8 * (i == 1)) + (int32_t)(rnd() % 4096u);
        p.uv[i][1] = (int32_t)(size * range(0.9, 1.1) * 8 * (i == 2)) + (int32_t)(rnd() % 4096u);
    }
    return p;
}

static bool make_table(sh2z_rbg_table_t *t, const plane_t *p, uint32_t *index) {
    return sh2z_rbg_plane(t, &p->view, p->at, p->uv, p->period, index);
}

static uint64_t dots;
static double worst;        /* largest error over its bound */
/* Every dot's texel, less a whole number of periods, against the ray caster. With k the
 * coefficient, one table entry is |k| / 2048 of the depth. The depth is off by half an entry (the
 * table samples entry middles) and by the rounding of its two steps to 1/1024 entry, which adds
 * up over the screen; three matrix elements are off by half of 1/1024 each. */
static bool plane_right(const plane_t *p, const sh2z_rbg_table_t *t) {
    for (int y = 0; y < p->view.height; y += 3)
        for (int x = (int)(rnd() % 5u); x < p->view.width; x += 7) {
            double got[2], want[2], k, z;
            if (!rbo_vdp2(t, x, y, got, &k)) continue;
            if (!rbo_ray(&p->view, p->at, p->uv, x, y, want, &z)) continue;
            for (int a = 0; a < 2; ++a) {
                double e = got[a] - want[a];
                e -= p->period[a] * rint(e / p->period[a]);
                const double size = p->view.width + p->view.height;
                const double depth = fabs(k) / 2048.0 * (0.5 + size / 2048.0);
                const double bound = 1.1 * fabs(got[a]) * depth + fabs(k) * (size / 2.0 + 1024.0) / 2048.0 + 0.02;
                if (bound > p->period[a] / 2.0) continue;                       /* near the horizon any texel would pass */
                ++dots;
                if (fabs(e) / bound > worst) worst = fabs(e) / bound;
                if (fabs(e) > bound) return false;
            }
        }
    return true;
}

static void plane_tests(void) {
    unsigned made = 0, refused = 0;
    for (unsigned i = 0; i < 4000u; ++i) {
        const plane_t p = make_plane();
        sh2z_rbg_table_t t, u;
        uint32_t range_[2] = {77u, 77u};
        memset(&t, 0xA5, sizeof t); u = t;
        if (!make_table(&t, &p, range_)) {
            ++refused;
            CHECK(!memcmp(&t, &u, sizeof t) && range_[0] == 77u);
            continue;
        }
        ++made;
        CHECK(plane_right(&p, &t));
        for (unsigned k = 0; k < 4u; ++k) {
            const uint32_t e = (t.coefficient_start + (uint32_t)t.coefficient_line * (k & 2u ? p.view.height - 1u : 0u) +
                                (uint32_t)t.coefficient_dot * (k & 1u ? p.view.width - 1u : 0u)) >> 16;
            CHECK(e >= range_[0] && e <= range_[1] && e < SH2Z_RBG_COEFFICIENTS);
        }
        CHECK(range_[1] >= 16384u + 8190u || range_[0] <= 16384u - 8190u);      /* the scale is used to the full */
        for (unsigned j = 0; j < 6u; ++j) CHECK((t.matrix[j] & 63) == 0);
        /* the common scale of the points does not matter */
        plane_t q = p;
        for (int a = 0; a < 3; ++a) for (int b = 0; b < 3; ++b) q.at[a][b] *= 4;
        CHECK(make_table(&u, &q, 0) && plane_right(&q, &u));
    }
    printf("planes: %u made, %u refused, %" PRIu64 " texel coordinates, worst %.3f of the bound\n", made, refused, dots, worst);
    CHECK(made > 2000u && refused > 0u);

    /* Controls: one field a little wrong. */
    static const char *const name[5] = {"matrix element", "coefficient per line", "coefficient start", "v upside down", "offset by a wrong period"};
    for (unsigned what = 0; what < 5u; ++what) {
        unsigned caught = 0, tried = 0;
        rng = 99u;
        while (tried < 60u) {
            plane_t p = make_plane();
            sh2z_rbg_table_t t;
            p.period[0] = 256u; p.period[1] = 128u;
            if (what == 4u) { p.period[0] = 8u; p.period[1] = 512u; }
            if (!make_table(&t, &p, 0)) continue;
            ++tried;
            if (what == 0u) t.matrix[2] += 16 * 64;
            if (what == 1u) t.coefficient_line += t.coefficient_line / 16 + 64;
            if (what == 2u) t.coefficient_start += UINT32_C(200) << 16;
            if (what == 3u) for (unsigned j = 3; j < 6u; ++j) t.matrix[j] = -t.matrix[j];
            if (what == 4u) p.period[0] = 512u;                         /* judged by a period the offset does not respect */
            caught += !plane_right(&p, &t);
        }
        if (caught < 20u) fprintf(stderr, "control not caught: %s (%u of 60)\n", name[what], caught);
        CHECK(caught >= 20u);
        printf("control caught: %s (%u of 60 planes)\n", name[what], caught);
    }

    /* Refusals */
    rng = 5u;
    plane_t p = make_plane();
    sh2z_rbg_table_t t;
    while (!make_table(&t, &p, 0)) p = make_plane();
    plane_t q;
#define REFUSE(change) do { q = p; change; CHECK(!make_table(&t, &q, 0)); } while (0)
    REFUSE(q.period[0] = 24u); REFUSE(q.period[1] = 4u); REFUSE(q.period[1] = 2048u); REFUSE(q.uv[1][0] = 32768); REFUSE(q.uv[2][1] = -32769);
    REFUSE(q.view.focal[0] = 65536 * 16 - 1); REFUSE(q.view.focal[1] = 0); REFUSE(q.view.width = 353u); REFUSE(q.view.height = 1u);
    REFUSE(q.view.center[0] = INT32_MAX; q.view.focal[0] = 65536 * 20);
    REFUSE(for (int j = 0; j < 3; ++j) q.at[2][j] = q.at[1][j]);                 /* on one line */
    REFUSE(memset(q.at, 0, sizeof q.at));
    /* a plane through the eye covers no area */
    REFUSE(q.at[0][0] = 1000; q.at[0][1] = 0; q.at[0][2] = 1000; q.at[1][0] = -1000; q.at[1][1] = 0; q.at[1][2] = 1000;
           q.at[2][0] = 0; q.at[2][1] = 0; q.at[2][2] = 3000);
    q = p;
    for (int a = 0; a < 3; ++a) for (int b = 0; b < 3; ++b) q.at[a][b] = rnd() & 1u ? INT32_MIN : INT32_MAX;
    (void)make_table(&t, &q, 0);                   /* any answer, no overflow */
    const plane_t *const g = &p;
    CHECK(!make_table(0, g, 0) && !sh2z_rbg_plane(&t, 0, g->at, g->uv, g->period, 0));
}

static void layout_and_coefficients(void) {
    /* The VDP2 manual's byte offsets. */
    CHECK(offsetof(sh2z_rbg_table_t, line) == 0x0Cu && offsetof(sh2z_rbg_table_t, dot) == 0x14u && offsetof(sh2z_rbg_table_t, matrix) == 0x1Cu);
    CHECK(offsetof(sh2z_rbg_table_t, viewpoint) == 0x34u && offsetof(sh2z_rbg_table_t, center) == 0x3Cu && offsetof(sh2z_rbg_table_t, move) == 0x44u);
    CHECK(offsetof(sh2z_rbg_table_t, scale) == 0x4Cu && offsetof(sh2z_rbg_table_t, coefficient_start) == 0x54u && offsetof(sh2z_rbg_table_t, coefficient_dot) == 0x5Cu);
    unsigned clear = 0;
    for (uint32_t i = 0; i < SH2Z_RBG_COEFFICIENTS; ++i) {
        const uint32_t c = sh2z_rbg_coefficient(i);
        const double depth = ((double)i + 0.5 - 16384.0) / 8192.0;
        if (c & SH2Z_RBG_TRANSPARENT) { ++clear; CHECK(c == SH2Z_RBG_TRANSPARENT && fabs(depth) < 0.002); continue; }
        CHECK(c < 0x01000000u);
        const double v = c & 0x800000u ? (double)c - 16777216.0 : (double)c;
        CHECK(fabs(v - 65536.0 / (4.0 * depth)) <= 0.5000001);
    }
    CHECK(clear == 32u);
    CHECK(sh2z_rbg_coefficient(SH2Z_RBG_COEFFICIENTS) == SH2Z_RBG_TRANSPARENT && sh2z_rbg_coefficient(UINT32_MAX) == SH2Z_RBG_TRANSPARENT);
}

/* ---- The window ---- */
typedef bool (*window_fn)(uint16_t (*)[2], uint32_t, const int32_t *, const int32_t (*)[2], uint32_t, uint32_t *);
static uint64_t lines_seen, lines_moved;

/* Points on an ellipse, in order: convex, except for the rounding to Q16. */
static uint32_t make_polygon(int32_t xy[10][2], int32_t clip[4], uint32_t *height) {
    const uint32_t n = 3u + rnd() % 8u;
    const double size = pow(2.0, range(0, 13.5)), rx = size * unit(), ry = size * unit(), turn = range(0, 3.2), way = rnd() & 1u ? 1 : -1;
    const double cx = range(-100, 420), cy = range(-60, 300);
    double a[10], sum = 0;
    for (uint32_t i = 0; i < n; ++i) sum += a[i] = 0.05 + unit();
    double g = range(0, 6.3);
    for (uint32_t i = 0; i < n; ++i) {
        g += way * a[i] / sum * 6.2831853;
        const double x = rx * cos(g), y = ry * sin(g);
        double px = cx + x * cos(turn) - y * sin(turn), py = cy + x * sin(turn) + y * cos(turn);
        if (rnd() % 8u == 0u) py = floor(py) + 0.5;             /* exactly on a line centre */
        if (rnd() % 8u == 0u) px = floor(px) + 0.5;
        xy[i][0] = (int32_t)lrint(fmax(-16383, fmin(16383, px)) * 65536); xy[i][1] = (int32_t)lrint(fmax(-16383, fmin(16383, py)) * 65536);
    }
    *height = rnd() & 1u ? 224u : 1u + rnd() % 256u;
    clip[0] = (int32_t)(rnd() % 40u); clip[2] = 320 - (int32_t)(rnd() % 40u);
    clip[1] = (int32_t)(rnd() % (*height / 4u + 1u)); clip[3] = (int32_t)(*height - rnd() % (*height / 4u + 1u));
    return n;
}
static bool window_right(window_fn f, const int32_t (*xy)[2], uint32_t n, const int32_t clip[4], uint32_t height) {
    uint16_t w[257][2];
    uint32_t visible = 9999u, count = 0;
    w[height][0] = w[height][1] = 0xBEEFu;
    if (!f(w, height, clip, xy, n, &visible) || w[height][0] != 0xBEEFu || w[height][1] != 0xBEEFu) return false;
    for (int32_t y = 0; y < (int32_t)height; ++y) {
        int32_t first = 0, last = -1;
        int64_t slack = 65536;
        const bool any = y >= clip[1] && y < clip[3] && rbo_line(xy, n, y, &first, &last, &slack);
        if (first < clip[0]) first = clip[0];
        if (last >= clip[2]) last = clip[2] - 1;
        const bool empty = !any || first > last, got_empty = w[y][0] > w[y][1];
        ++lines_seen;
        count += !got_empty;
        if (got_empty && (w[y][0] != SH2Z_RBG_WINDOW_EMPTY0 || w[y][1] != SH2Z_RBG_WINDOW_EMPTY1)) return false;
        if (!got_empty && ((w[y][0] | w[y][1]) & 1u)) return false;
        if (empty == got_empty && (empty || (w[y][0] == 2 * first && w[y][1] == 2 * last))) continue;
        if (slack > (int64_t)height + 1) return false;          /* only a crossing this close to a dot's centre may move it */
        ++lines_moved;
        if (!empty && !got_empty && (abs(w[y][0] / 2 - first) > 1 || abs(w[y][1] / 2 - last) > 1)) return false;
        if (empty != got_empty && ((got_empty ? last - first : w[y][1] / 2 - w[y][0] / 2) > 1)) return false;
    }
    return count == visible;
}
static int broken;
static bool window_broken(uint16_t (*w)[2], uint32_t height, const int32_t *clip, const int32_t (*xy)[2], uint32_t n, uint32_t *visible) {
    int32_t moved[10][2];
    for (uint32_t i = 0; i < n; ++i) {
        moved[i][0] = xy[i][0]; moved[i][1] = xy[i][1];
        if (broken == 0) moved[i][0] += 600;                    /* about 1/100 dot to the right */
        if (broken == 1) moved[i][1] += 32768;                  /* lines sampled at their top, not their centre */
    }
    const bool ok = sh2z_rbg_window(w, height, clip, (const int32_t (*)[2])moved, broken == 2 ? n - 1u : n, visible);
    if (broken == 3) for (uint32_t y = 0; y < height; ++y) if (w[y][0] < w[y][1]) w[y][1] = (uint16_t)(w[y][1] + 2u);
    return ok;
}
static void window_tests(void) {
    int32_t xy[10][2], clip[4];
    uint32_t height;
    rng = 4242u;
    for (unsigned i = 0; i < 40000u; ++i) {
        const uint32_t n = make_polygon(xy, clip, &height);
        CHECK(window_right(sh2z_rbg_window, (const int32_t (*)[2])xy, n, clip, height));
        uint16_t a[256][2], b[256][2];
        uint32_t va = 0, vb = 1;
        CHECK(sh2z_rbg_window(a, height, clip, (const int32_t (*)[2])xy, n, &va) && sh2z_rbg_window_divu(b, height, clip, (const int32_t (*)[2])xy, n, &vb));
        CHECK(va == vb && !memcmp(a, b, height * sizeof a[0]));
    }
    printf("window: %" PRIu64 " lines, %" PRIu64 " within the documented rounding of a dot's centre\n", lines_seen, lines_moved);
    CHECK(lines_moved < lines_seen / 100u);
    static const char *const name[4] = {"1/100 dot to the right", "lines sampled at their top", "a vertex left out", "one dot too wide"};
    for (broken = 0; broken < 4; ++broken) {
        bool caught = false;
        rng = 4242u;
        for (unsigned i = 0; i < 2000u && !caught; ++i) {
            const uint32_t n = make_polygon(xy, clip, &height);
            caught = n > 3u && !window_right(window_broken, (const int32_t (*)[2])xy, n, clip, height);
        }
        if (!caught) fprintf(stderr, "control not caught: %s\n", name[broken]);
        CHECK(caught);
        printf("control caught: %s\n", name[broken]);
    }
    /* a square, by hand: dots 10..19, lines 5..6 */
    const int32_t square[4][2] = {{10 * 65536, 5 * 65536}, {20 * 65536, 5 * 65536}, {20 * 65536, 7 * 65536}, {10 * 65536, 7 * 65536}};
    const int32_t all[4] = {0, 0, 320, 8};
    uint16_t w[8][2];
    uint32_t v = 0;
    CHECK(sh2z_rbg_window(w, 8u, all, square, 4u, &v) && v == 2u);
    for (int y = 0; y < 8; ++y) CHECK(y == 5 || y == 6 ? w[y][0] == 20u && w[y][1] == 38u : w[y][0] == 640u && w[y][1] == 0u);
    /* no polygon, limits, refusals */
    CHECK(sh2z_rbg_window(w, 8u, all, 0, 0u, &v) && v == 0u && w[5][0] == 640u);
    enum { FAR = 16384 * 65536 - 1 };
    const int32_t huge[4][2] = {{-FAR, -FAR}, {FAR, -FAR}, {FAR, FAR}, {-FAR, FAR}};
    CHECK(sh2z_rbg_window(w, 8u, all, huge, 4u, &v) && v == 8u && w[0][0] == 0u && w[7][1] == 638u);
    memset(w, 0x5A, sizeof w);
    int32_t bad[4][2];
    memcpy(bad, square, sizeof bad);
    bad[2][0] = FAR + 1;
    const int32_t clip_h[4] = {0, 0, 320, 9}, clip_w[4] = {0, 0, 513, 8}, clip_n[4] = {-1, 0, 320, 8};
    CHECK(!sh2z_rbg_window(w, 8u, all, (const int32_t (*)[2])bad, 4u, &v) && !sh2z_rbg_window(w, 8u, clip_h, square, 4u, &v));
    CHECK(!sh2z_rbg_window(w, 8u, clip_w, square, 4u, &v) && !sh2z_rbg_window(w, 8u, clip_n, square, 4u, &v));
    CHECK(!sh2z_rbg_window(w, 0u, all, square, 4u, &v) && !sh2z_rbg_window(w, 257u, all, square, 4u, &v) && !sh2z_rbg_window(0, 8u, all, square, 4u, &v));
    for (int y = 0; y < 8; ++y) CHECK(w[y][0] == 0x5A5Au && w[y][1] == 0x5A5Au);
}

int main(void) {
    layout_and_coefficients();
    plane_tests();
    window_tests();
    printf("rbg-plane-1: %" PRIu64 " checks\n", checks);
    return 0;
}
