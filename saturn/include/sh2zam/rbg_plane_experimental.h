/* Experimental VDP2 rotation background as a textured plane seen in
 * perspective: the rotation parameter table for a camera and a plane, the
 * reciprocal coefficient table it reads, and the line window that cuts the
 * layer to a polygon. Not selected by any default dispatch.
 *
 * Contract tag: rbg-plane-1.
 *
 * The VDP2 draws a floor, a ceiling or a cloud layer by itself once it has a
 * rotation parameter table and a per-dot coefficient. Per frame the CPU
 * makes 96 bytes of table (sh2z_rbg_plane) and, to limit the layer to a finite
 * polygon, two words per line (sh2z_rbg_window); per disc, one coefficient
 * table that fits every camera (sh2z_rbg_coefficient).
 *
 * Nothing here writes a VDP2 register or VRAM. Uploading in vertical blank, the
 * VRAM cycle pattern, the coefficient control and the window control belong
 * to the caller. The register-level rules this file relies on (table layout,
 * coefficient mode 0 with two-word data, window units) are taken from the VDP2
 * manual and have not been confirmed on a console by this library.
 *
 * Integer only; no libc, allocation or global state. Only
 * sh2z_rbg_window_divu uses the hardware divider.
 *
 * Copyright (c) 2026 SH2ZAM Contributors. MIT License.
 * Inspired by SH4ZAM by Falco Girgis and SH4ZAM Contributors.
 */
#ifndef SH2ZAM_RBG_PLANE_EXPERIMENTAL_H
#define SH2ZAM_RBG_PLANE_EXPERIMENTAL_H

#include "sh2zam.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ---- Contract tag rbg-plane-1 --------------------------------------------- */

/** A rotation parameter table in the VDP2's own order, 96 bytes (big-endian on
 *  the Saturn, so it can be copied to VRAM as it is). Q16 fields; the hardware
 *  uses ten fraction bits of the coordinates, matrix and coefficient address
 *  and ignores the six below. */
typedef struct {
    int32_t start[3];           /**< Xst Yst Zst */
    int32_t line[2];            /**< dXst dYst, per line */
    int32_t dot[2];             /**< dX dY, per dot */
    int32_t matrix[6];          /**< A B C D E F */
    int16_t viewpoint[3], pad0; /**< Px Py Pz */
    int16_t center[3], pad1;    /**< Cx Cy Cz */
    int32_t move[2];            /**< Mx My */
    int32_t scale[2];           /**< kx ky, replaced by the coefficient in mode 0 */
    uint32_t coefficient_start; /**< KAst: coefficient entry of the top left dot, Q16 */
    int32_t coefficient_line;   /**< dKAst, per line */
    int32_t coefficient_dot;    /**< dKAx, per dot */
} sh2z_rbg_table_t;

/** The projection: a view-space point (x right, y up, z forward) is drawn at
 *  center[0] + focal[0] * x / z, center[1] - focal[1] * y / z, in dots from the top left. */
typedef struct {
    int32_t focal[2];           /**< Q16 dots, 16 or more */
    int32_t center[2];          /**< Q16 dots, at most 4 focal lengths from 0 */
    uint16_t width, height;     /**< screen: 2..352 by 2..256 dots */
} sh2z_rbg_view_t;

#define SH2Z_RBG_COEFFICIENTS 32768u            /**< entries of the table: 128 KB, one VRAM bank */
#define SH2Z_RBG_TRANSPARENT  UINT32_C(0x80000000)

/** The rotation parameters that show a texture on a plane.
 *
 *  at[0..2] are three points of the plane in view space (any common scale; not
 *  all on one line) and uv[0..2] their texture coordinates in 1/32 texel,
 *  -32768..32767. The texture repeats every period[0] by period[1] texels
 *  (a power of two each, 8..1024; the rotation screen's own repeat, or a finer
 *  one if the map repeats inside it): offsets are reduced by whole periods to
 *  keep the matrix in the hardware's range.
 *
 *  The result uses coefficient mode 0 (kx and ky from the table, two-word
 *  data) with the table of sh2z_rbg_coefficient at coefficient address 0; for a
 *  table elsewhere add its first entry << 16 to coefficient_start. The screen
 *  also shows the plane behind the eye, across the horizon: cut it with a window.
 *  index[0..1], if not null, receives the lowest and highest table entry the
 *  screen reads, so that a program can keep part of the table.
 *
 *  Accuracy: each matrix element is rounded to 1/1024 and the depth to 8,192
 *  steps, so texels are close where the plane is near and drift by several texels
 *  next to the horizon. That is the hardware's own resolution; the guide has the bound.
 *
 *  Returns false, with *out and index unchanged, for arguments out of range,
 *  three points on a line, a plane through the eye, or a mapping the hardware's
 *  fields cannot hold. */
bool sh2z_rbg_plane(sh2z_rbg_table_t *out, const sh2z_rbg_view_t *view, const int32_t (*at)[3],
                    const int32_t (*uv)[2], const uint16_t *period, uint32_t *index);

/** Entry index (0..SH2Z_RBG_COEFFICIENTS - 1) of the reciprocal coefficient
 *  table: a signed Q16 number in the low 24 bits, or SH2Z_RBG_TRANSPARENT for the
 *  32 entries around the horizon and for an index past the end. The same table
 *  serves every camera and plane; build it offline or at load. */
uint32_t sh2z_rbg_coefficient(uint32_t index);

/** An empty line of a window: the start lies right of the end. */
#define SH2Z_RBG_WINDOW_EMPTY0 640u
#define SH2Z_RBG_WINDOW_EMPTY1 0u

/** The line window of a convex polygon: for each line y < height, the first and
 *  last dot whose centre lies inside, doubled (the VDP2's unit in 320 and 352
 *  dot modes), or the empty pair.
 *
 *  xy[0..count) are the vertices in Q16 dots, in order, either way round, each
 *  coordinate less than 16384 dots from 0. clip is {left, top, right, bottom},
 *  right and bottom exclusive: left >= 0, right <= 512, top >= 0, bottom <=
 *  height. *visible, if not null, receives the number of lines that are not empty.
 *  For a polygon that is not convex a line gets the span from its leftmost to
 *  its rightmost crossing.
 *
 *  Each edge is walked once with a Q16 step (one or two divisions per edge)
 *  instead of crossing every edge with every line. The step's rounding can move
 *  an end by one dot only where the exact crossing lies within
 *  (height + 1) / 65536 of a dot of a dot's centre.
 *
 *  Returns false, with nothing written, for coordinates or a clip out of range or
 *  height 0 or above 256. */
bool sh2z_rbg_window(uint16_t (*window)[2], uint32_t height, const int32_t clip[4],
                     const int32_t (*xy)[2], uint32_t count, uint32_t *visible);

/** sh2z_rbg_window with the SH-2 hardware divider (divu_experimental.h and its
 *  caller promise apply). The same results. */
bool sh2z_rbg_window_divu(uint16_t (*window)[2], uint32_t height, const int32_t clip[4],
                          const int32_t (*xy)[2], uint32_t count, uint32_t *visible);

#ifdef __cplusplus
}
#endif

#endif
