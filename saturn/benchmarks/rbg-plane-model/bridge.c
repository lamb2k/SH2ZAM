/* SH-2 bridge for the executed-instruction model of rbg-plane-1
 * (rbg_plane_experimental.h). MIT; Copyright (c) 2026 SH2ZAM Contributors.
 * The harness writes the inputs and calls these entry points with the SH-2
 * calling convention; nothing here uses libc.
 *
 *   plane          sh2z_rbg_plane
 *   coefficient    sh2z_rbg_coefficient
 *   window         sh2z_rbg_window
 *   window_divu    sh2z_rbg_window_divu
 *   window_plain   a straightforward control: every line crosses every edge */
#include "sh2zam/rbg_plane_experimental.h"

#define NOINLINE __attribute__((noinline))

sh2z_rbg_view_t view;
int32_t at[3][3], uv[3][2];
uint16_t period[2];
sh2z_rbg_table_t table;
uint32_t index_range[2];
int32_t xy[10][2], clip[4];
uint16_t out[256][2];
uint32_t visible;

NOINLINE uint32_t plane(void) { return sh2z_rbg_plane(&table, &view, (const int32_t (*)[3])at, (const int32_t (*)[2])uv, period, index_range); }
NOINLINE uint32_t coefficient(uint32_t i) { return sh2z_rbg_coefficient(i); }
NOINLINE uint32_t window(uint32_t n, uint32_t height) { return sh2z_rbg_window(out, height, clip, (const int32_t (*)[2])xy, n, &visible); }
NOINLINE uint32_t window_divu(uint32_t n, uint32_t height) { return sh2z_rbg_window_divu(out, height, clip, (const int32_t (*)[2])xy, n, &visible); }

NOINLINE uint32_t window_plain(uint32_t n, uint32_t height) {
    visible = 0;
    for (int32_t y = 0; y < (int32_t)height; ++y) {
        const int32_t line = y * 65536 + 32768;
        int32_t left = INT32_MAX, right = INT32_MIN;
        out[y][0] = SH2Z_RBG_WINDOW_EMPTY0; out[y][1] = SH2Z_RBG_WINDOW_EMPTY1;
        if (y < clip[1] || y >= clip[3]) continue;
        for (uint32_t i = 0; i < n; ++i) {
            const int32_t *a = xy[i], *b = xy[i + 1u < n ? i + 1u : 0u];
            if ((a[1] <= line) == (b[1] <= line)) continue;
            const int32_t x = a[0] + (int32_t)(((int64_t)b[0] - a[0]) * (line - a[1]) / (b[1] - a[1]));
            if (x < left) left = x;
            if (x > right) right = x;
        }
        if (left > right) continue;
        int32_t first = (left + 32767) >> 16, last = (right - 32768) >> 16;
        if (first < clip[0]) first = clip[0];
        if (last >= clip[2]) last = clip[2] - 1;
        if (first <= last) { out[y][0] = (uint16_t)(2 * first); out[y][1] = (uint16_t)(2 * last); ++visible; }
    }
    return 1u;
}
