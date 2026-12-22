/* Experimental faster cell4z decoder (cell4z-fast-1).
 *
 * Copyright (c) 2026 SH2ZAM Contributors. MIT License.
 * Inspired by SH4ZAM by Falco Girgis and SH4ZAM Contributors.
 */
#include "sh2zam/cell4z_fast_experimental.h"

/* Layout of the fast table: 16 blocks of BLK bytes, one per context (the
 * previous pixel). A block holds three 64-byte fields indexed by the next six
 * stream bits, then a word:
 *   A[i]  two pixels, first in the high nibble; or the one pixel of a single
 *   F[i]  4 * the context after this step; for a run, its length
 *   N[i]  4 * bits taken for a pair (8..24); 64 + 4 * bits for a single;
 *         96 + 4 * bits for a run; 64 when the vlc-2 step is needed
 *   the address of the context's vlc-2 table (SH-2 form only, else 0)
 * After the blocks come the 16 block addresses (SH-2 form only, else 0) and the
 * constant block of the SH-2 step. */
#define BLK 196u
#define NT  (16u * BLK)
#define KB  (NT + 64u)
_Static_assert(KB + 256u == SH2Z_CELL4Z_FAST_BYTES, "fast table size");
_Static_assert(SH2Z_CELL4Z_W == 6u && SH2Z_CELL4Z_CONTEXTS == 16u, "cell4z shape");

static void put32(uint8_t *q, uint32_t v) {
    q[0] = (uint8_t)(v >> 24); q[1] = (uint8_t)(v >> 16); q[2] = (uint8_t)(v >> 8); q[3] = (uint8_t)v;
}

/* First-level view of the 16 codes: tmp[ctx * 64 + six bits] = sym << 3 | len for a
 * code of at most six bits, else 0. Codes are canonical (shorter first, then by
 * symbol), and the first stream bit is bit 0 of the index, as in vlc-2. */
static void first_level(uint8_t *tmp, const uint8_t *len) {
    for (uint32_t k = 0u; k < SH2Z_CELL4Z_CONTEXTS; ++k) {
        const uint8_t *l = len + SH2Z_CELL4Z_SYMBOLS * k;
        uint8_t *row = tmp + 64u * k;
        uint32_t next = 0u, step = 64u;
        for (uint32_t i = 0u; i < 64u; ++i) row[i] = 0u;
        for (uint32_t n = 1u; n <= SH2Z_CELL4Z_W; ++n) {
            step >>= 1;             /* 2^(6 - n): how many windows start with one n-bit code */
            for (uint32_t s = 0u; s < SH2Z_CELL4Z_SYMBOLS; ++s) {
                if (l[s] != n) continue;
                /* next is the code left-aligned in six bits; its windows run to next + step */
                for (uint32_t i = 0u; i < step && next < 64u; ++i, ++next) {
                    uint32_t rev = 0u, v = next;
                    for (uint32_t b = 0u; b < SH2Z_CELL4Z_W; ++b) { rev = rev << 1 | (v & 1u); v >>= 1; }
                    row[rev] = (uint8_t)(s << 3 | n);
                }
            }
        }
    }
}

bool sh2z_cell4z_fast_build(uint8_t *fast, uint8_t *scratch, const uint8_t *len,
                            const uint8_t *arena, const sh2z_cell4z_tables_t *t) {
    if (!fast || !scratch || !len || !arena || !t || ((uintptr_t)fast & 3u)) return false;
    for (uint32_t k = 0u; k < SH2Z_CELL4Z_CONTEXTS; ++k) {
        const size_t size = sh2z_vlc2_table_size(len + SH2Z_CELL4Z_SYMBOLS * k, SH2Z_CELL4Z_SYMBOLS, SH2Z_CELL4Z_W);
        if (size == 0u || size != t->size[k]) return false;
    }
    first_level(scratch, len);
    /* The step's constants are the vlc-2 block with its sixteen 1s (words 16..31, the
     * escapes) replaced by the shifts of the single (N = 64 + 4 * bits) and run
     * (N = 96 + 4 * bits) entries: 2^(32 - bits). Word 16 stays 1: N = 64 shifts by 32. */
    for (uint32_t i = 0u; i < 64u; ++i) put32(fast + KB + 4u * i, sh2z_vlc2_consts[i]);
    for (uint32_t b = 1u; b <= SH2Z_CELL4Z_W; ++b) {
        put32(fast + KB + 4u * (16u + b), sh2z_vlc2_consts[b]);
        put32(fast + KB + 4u * (24u + b), sh2z_vlc2_consts[b]);
    }
    for (uint32_t k = 0u; k < SH2Z_CELL4Z_CONTEXTS; ++k) {
        uint8_t *blk = fast + k * BLK;
#if SH2ZI_VLC2_NATIVE
        put32(fast + NT + 4u * k, (uint32_t)(uintptr_t)blk);
        put32(blk + 192u, (uint32_t)(uintptr_t)(arena + t->offset[k]));
#else
        put32(fast + NT + 4u * k, 0u);
        put32(blk + 192u, 0u);
#endif
        for (uint32_t i = 0u; i < 64u; ++i) {
            const uint32_t e1 = scratch[64u * k + i], s1 = e1 >> 3, l1 = e1 & 7u;
            uint32_t a = 0u, f = 0u, n = 64u;
            if (e1 != 0u && s1 >= 16u) {
                f = sh2z_cell4z_runs[s1 - 16u];
                n = 96u + 4u * l1;
            } else if (e1 != 0u) {
                uint32_t rest = i;
                for (uint32_t b = 0u; b < l1; ++b) rest >>= 1;
                const uint32_t e2 = scratch[64u * s1 + rest], s2 = e2 >> 3, l2 = e2 & 7u;
                if (e2 != 0u && s2 < 16u && l1 + l2 <= SH2Z_CELL4Z_W) {
                    a = s1 << 4 | s2; f = 4u * s2; n = 4u * (l1 + l2);
                } else {
                    a = s1; f = 4u * s1; n = 64u + 4u * l1;
                }
            }
            blk[i] = (uint8_t)a; blk[64u + i] = (uint8_t)f; blk[128u + i] = (uint8_t)n;
        }
    }
    return true;
}

static bool cell_ok(uint32_t w, uint32_t h, size_t readable, const sh2z_cell4z_tables_t *t) {
    if (w == 0u || (w & 7u) || w > SH2Z_CELL4Z_WMAX || h == 0u || h > SH2Z_CELL4Z_HMAX) return false;
    return t->lmax != 0u && t->lmax <= SH2Z_VLC2_LMAX && readable >= 2u;
}

#if SH2ZI_VLC2_NATIVE
/* The state block of the row loop; the assembly uses the offsets. */
typedef struct {
    uint32_t bits, cnt;         /*  +0  +4  vlc-2 reader */
    const uint8_t *p;           /*  +8 */
    volatile uint16_t *dst;     /* +12 */
    uint32_t w;                 /* +16 */
    const uint8_t *k;           /* +20  the fast table's constants */
    const uint8_t *nt;          /* +24  the block addresses */
    const uint8_t *runs;        /* +28 */
    const uint32_t *k0;         /* +32  the vlc-2 constants */
    const uint8_t *stream;      /* +36 */
    uint32_t row_bits;          /* +40  most bits a row can take */
    uint32_t readable;          /* +44 */
    uint32_t rows;              /* +48  rows left */
    uint32_t bias;              /* +52  cnt for no unread bits */
} sh2zi_c4f_t;
_Static_assert(sizeof(sh2zi_c4f_t) == 56u, "row loop state");
extern int sh2zi_cell4z_fast_rows(sh2zi_c4f_t *s);

/* Decodes s->rows rows of s->w pixels. Returns 1 with the reader and dst written
 * back, or 0 for a bad stream.
 *   r1 pending pixels under a marker bit (1 when empty; a full word is > 0xFFFF)
 *   r2 dst   r3 symbol or A   r4 bits   r5 cnt   r6 p   r7 pixels left - 1
 *   r8 block of the context   r9 constants   r10 block addresses   r11 0xFFFF
 *   r13 F or scratch   r14 scratch   @r15 s
 * The step at .Lc4f_f1 is the vlc-2 step (shift by a DMULU.L high word, SUBV to
 * test for a refill) on the pair entries. Single and run entries always
 * underflow the SUBV (their N is at least 64) and come out at .Lc4f_miss with the
 * bits already shifted and cnt 64 (single) or 96 (run) too low. */
__asm__(
    "    .pushsection .text.sh2zi_cell4z_fast_rows,\"ax\",@progbits\n"
    "    .align 2\n"
    "    .global _sh2zi_cell4z_fast_rows\n"
    "    .type _sh2zi_cell4z_fast_rows,@function\n"
    "_sh2zi_cell4z_fast_rows:\n"
    "    mov.l   r8,@-r15\n"
    "    mov.l   r9,@-r15\n"
    "    mov.l   r10,@-r15\n"
    "    mov.l   r11,@-r15\n"
    "    mov.l   r13,@-r15\n"
    "    mov.l   r14,@-r15\n"
    "    mov.l   r4,@-r15\n"
    "    mov.l   @(4,r4),r5\n"
    "    mov.l   @(8,r4),r6\n"
    "    mov.l   @(12,r4),r2\n"
    "    mov.l   @(20,r4),r9\n"
    "    mov.l   @(24,r4),r10\n"
    "    mov.l   @r4,r4\n"
    "    mov     #-1,r11\n"
    "    extu.w  r11,r11\n"
    ".Lc4f_row:\n"
    "    mov.l   @r15,r3\n"
    "    mov     r6,r0\n"
    "    mov.l   @(36,r3),r14\n"
    "    sub     r14,r0\n"
    "    shll2   r0\n"
    "    shll    r0\n"
    "    mov     r5,r14\n"
    "    mov.l   @(52,r3),r13\n"
    "    sub     r13,r14\n"
    "    shlr2   r14\n"
    "    sub     r14,r0\n"
    "    mov.l   @(40,r3),r14\n"
    "    add     r14,r0\n"
    "    add     #31,r0\n"
    "    shlr2   r0\n"
    "    shlr2   r0\n"
    "    shll    r0\n"
    "    mov.l   @(44,r3),r14\n"
    "    cmp/hi  r14,r0\n"
    "    bt      .Lc4f_err\n"
    "    mov.l   @(16,r3),r7\n"
    "    add     #-1,r7\n"
    "    mov     #1,r1\n"
    "    mov.l   @r10,r8\n"
    ".Lc4f_top:\n"
    "    cmp/pl  r7\n"
    "    bf      .Lc4f_slow\n"
    "    mov     r4,r0\n"
    ".Lc4f_f1:\n"
    "    and     #63,r0\n"
    "    mov.b   @(r0,r8),r3\n"
    "    add     #64,r0\n"
    "    mov.b   @(r0,r8),r13\n"
    "    add     #64,r0\n"
    "    mov.b   @(r0,r8),r0\n"
    "    shll8   r1\n"
    "    mov.l   @(r0,r9),r14\n"
    "    extu.b  r3,r3\n"
    "    dmulu.l r14,r4\n"
    "    or      r3,r1\n"
    "    sts     mach,r4\n"
    "    subv    r0,r5\n"
    "    bf      .Lc4f_f3\n"
    "    tst     #64,r0\n"
    "    bf      .Lc4f_miss\n"
    "    extu.b  r5,r0\n"
    "    mov.l   @(r0,r9),r14\n"
    "    mov.w   @r6+,r0\n"
    "    swap.b  r0,r0\n"
    "    mulu.w  r14,r0\n"
    "    add     #64,r5\n"
    "    sts     macl,r0\n"
    "    or      r0,r4\n"
    ".Lc4f_f3:\n"
    "    mov     r13,r0\n"
    "    mov.l   @(r0,r10),r8\n"
    "    cmp/hi  r11,r1\n"
    "    bt/s    .Lc4f_fl\n"
    "    mov     r1,r0\n"
    ".Lc4f_f5:\n"
    "    add     #-2,r7\n"
    "    cmp/pl  r7\n"
    "    bt/s    .Lc4f_f1\n"
    "    mov     r4,r0\n"
    "    cmp/pz  r7\n"
    "    bt      .Lc4f_slow\n"
    "    bra     .Lc4f_done\n"
    "    nop\n"
    ".Lc4f_fl:\n"
    "    shlr16  r0\n"
    "    tst     #240,r0\n"
    "    bt      .Lc4f_fl4\n"
    "    mov     r1,r0\n"
    "    shlr2   r0\n"
    "    shlr2   r0\n"
    "    mov.w   r0,@r2\n"
    "    add     #2,r2\n"
    "    mov     r1,r0\n"
    "    and     #15,r0\n"
    "    or      #16,r0\n"
    "    bra     .Lc4f_f5\n"
    "    mov     r0,r1\n"
    ".Lc4f_fl4:\n"
    "    mov.w   r1,@r2\n"
    "    add     #2,r2\n"
    "    bra     .Lc4f_f5\n"
    "    mov     #1,r1\n"
    ".Lc4f_miss:\n"
    "    shlr8   r1\n"
    "    cmp/eq  #64,r0\n"
    "    bt      .Lc4f_gen\n"
    "    mov     #92,r14\n"
    "    cmp/hi  r14,r0\n"
    "    bt      .Lc4f_rk\n"
    "    add     #64,r5\n"
    "    cmp/pz  r5\n"
    "    bf      .Lc4f_sa\n"
    "    extu.b  r5,r0\n"
    "    mov.l   @(r0,r9),r14\n"
    "    mov.w   @r6+,r0\n"
    "    swap.b  r0,r0\n"
    "    mulu.w  r14,r0\n"
    "    add     #64,r5\n"
    "    sts     macl,r0\n"
    "    or      r0,r4\n"
    ".Lc4f_sa:\n"
    "    shll2   r1\n"
    "    shll2   r1\n"
    "    or      r3,r1\n"
    "    mov     r13,r0\n"
    "    mov.l   @(r0,r10),r8\n"
    "    add     #-1,r7\n"
    "    cmp/hi  r11,r1\n"
    "    bf      .Lc4f_sb\n"
    "    mov.w   r1,@r2\n"
    "    add     #2,r2\n"
    "    mov     #1,r1\n"
    ".Lc4f_sb:\n"
    "    cmp/pl  r7\n"
    "    bt/s    .Lc4f_f1\n"
    "    mov     r4,r0\n"
    "    bra     .Lc4f_chk\n"
    "    nop\n"
    ".Lc4f_rk:\n"
    "    add     #96,r5\n"
    "    cmp/pz  r5\n"
    "    bf      .Lc4f_rk2\n"
    "    extu.b  r5,r0\n"
    "    mov.l   @(r0,r9),r14\n"
    "    mov.w   @r6+,r0\n"
    "    swap.b  r0,r0\n"
    "    mulu.w  r14,r0\n"
    "    add     #64,r5\n"
    "    sts     macl,r0\n"
    "    or      r0,r4\n"
    ".Lc4f_rk2:\n"
    "    mov     r7,r0\n"
    "    add     #1,r0\n"
    "    cmp/hi  r0,r13\n"
    "    bt      .Lc4f_err\n"
    "    sub     r13,r7\n"
    "    mov.l   @r10,r8\n"
    "    bra     .Lc4f_r1\n"
    "    nop\n"
    ".Lc4f_gen:\n"
    "    sts     macl,r4\n"
    "    add     r0,r5\n"
    ".Lc4f_slow:\n"
    "    mov.l   @r15,r14\n"
    "    mov.l   @(32,r14),r9\n"
    "    mov     #96,r0\n"
    "    add     r0,r0\n"
    "    mov.l   @(r0,r8),r13\n"
    "    mov     r4,r0\n"
    "    and     #63,r0\n"
    "    mov.b   @(r0,r13),r3\n"
    "    or      #64,r0\n"
    "    mov.b   @(r0,r13),r0\n"
    ".Lc4f_s1:\n"
    "    mov.l   @(r0,r9),r14\n"
    "    dmulu.l r14,r4\n"
    "    sts     mach,r4\n"
    "    subv    r0,r5\n"
    "    bf/s    .Lc4f_s3\n"
    "    extu.b  r3,r3\n"
    "    tst     #64,r0\n"
    "    bf      .Lc4f_s2\n"
    "    extu.b  r5,r0\n"
    "    mov.l   @(r0,r9),r14\n"
    "    mov.w   @r6+,r0\n"
    "    swap.b  r0,r0\n"
    "    mulu.w  r14,r0\n"
    "    add     #64,r5\n"
    "    sts     macl,r0\n"
    "    bra     .Lc4f_s3\n"
    "    or      r0,r4\n"
    ".Lc4f_s2:\n"
    "    sts     macl,r4\n"
    "    add     r0,r5\n"
    "    add     #64,r0\n"
    "    mov.l   @(r0,r9),r14\n"
    "    mov.l   @(24,r9),r0\n"
    "    dmulu.l r0,r4\n"
    "    mov     r3,r0\n"
    "    shll2   r0\n"
    "    sts     mach,r3\n"
    "    and     r14,r3\n"
    "    add     r3,r0\n"
    "    add     r3,r0\n"
    "    mov.b   @(r0,r13),r3\n"
    "    add     #1,r0\n"
    "    bra     .Lc4f_s1\n"
    "    mov.b   @(r0,r13),r0\n"
    ".Lc4f_s3:\n"
    "    mov.l   @r15,r14\n"
    "    mov.l   @(20,r14),r9\n"
    "    mov     #15,r0\n"
    "    cmp/hi  r0,r3\n"
    "    bt      .Lc4f_run\n"
    "    shll2   r1\n"
    "    shll2   r1\n"
    "    or      r3,r1\n"
    "    mov     r3,r0\n"
    "    shll2   r0\n"
    "    mov.l   @(r0,r10),r8\n"
    "    add     #-1,r7\n"
    "    cmp/hi  r11,r1\n"
    "    bf      .Lc4f_chk\n"
    "    mov.w   r1,@r2\n"
    "    add     #2,r2\n"
    "    mov     #1,r1\n"
    ".Lc4f_chk:\n"
    "    cmp/pz  r7\n"
    "    bt      .Lc4f_top\n"
    "    bra     .Lc4f_done\n"
    "    nop\n"
    ".Lc4f_run:\n"
    "    mov     #29,r0\n"
    "    cmp/hi  r0,r3\n"
    "    bt      .Lc4f_err\n"
    "    mov.l   @r15,r13\n"
    "    mov.l   @(28,r13),r13\n"
    "    add     r3,r13\n"
    "    add     #-16,r13\n"
    "    mov.b   @r13,r13\n"
    "    extu.b  r13,r13\n"
    "    mov     r7,r0\n"
    "    add     #1,r0\n"
    "    cmp/hi  r0,r13\n"
    "    bt      .Lc4f_err\n"
    "    sub     r13,r7\n"
    "    mov.l   @r10,r8\n"
    ".Lc4f_r1:\n"
    "    mov     r1,r0\n"
    "    cmp/eq  #1,r0\n"
    "    bt      .Lc4f_z\n"
    "    shlr8   r0\n"
    "    tst     r0,r0\n"
    "    bt      .Lc4f_n3\n"
    "    cmp/eq  #1,r0\n"
    "    bt      .Lc4f_n2\n"
    "    bra     .Lc4f_nn\n"
    "    mov     #1,r14\n"
    ".Lc4f_n3:\n"
    "    bra     .Lc4f_nn\n"
    "    mov     #3,r14\n"
    ".Lc4f_n2:\n"
    "    mov     #2,r14\n"
    ".Lc4f_nn:\n"
    "    cmp/hs  r14,r13\n"
    "    bf      .Lc4f_short\n"
    "    sub     r14,r13\n"
    ".Lc4f_sh:\n"
    "    shll2   r1\n"
    "    shll2   r1\n"
    "    dt      r14\n"
    "    bf      .Lc4f_sh\n"
    "    mov.w   r1,@r2\n"
    "    add     #2,r2\n"
    "    mov     #1,r1\n"
    ".Lc4f_z:\n"
    "    mov     #7,r14\n"
    "    cmp/hi  r14,r13\n"
    "    bf      .Lc4f_z2\n"
    "    mov     r2,r0\n"
    "    tst     #2,r0\n"
    "    bt      .Lc4f_z1\n"
    "    mov     #0,r0\n"
    "    mov.w   r0,@r2\n"
    "    add     #2,r2\n"
    "    add     #-4,r13\n"
    ".Lc4f_z1:\n"
    "    cmp/hi  r14,r13\n"
    "    bf      .Lc4f_z2\n"
    "    mov     #0,r0\n"
    "    mov.l   r0,@r2\n"
    "    add     #4,r2\n"
    "    bra     .Lc4f_z1\n"
    "    add     #-8,r13\n"
    ".Lc4f_z2:\n"
    "    mov     #3,r14\n"
    "    cmp/hi  r14,r13\n"
    "    bf      .Lc4f_z3\n"
    "    mov     #0,r0\n"
    "    mov.w   r0,@r2\n"
    "    add     #2,r2\n"
    "    add     #-4,r13\n"
    ".Lc4f_z3:\n"
    "    tst     r13,r13\n"
    "    bt      .Lc4f_chk\n"
    ".Lc4f_z4:\n"
    "    shll2   r1\n"
    "    shll2   r1\n"
    "    dt      r13\n"
    "    bf      .Lc4f_z4\n"
    "    bra     .Lc4f_chk\n"
    "    nop\n"
    ".Lc4f_short:\n"
    "    shll2   r1\n"
    "    shll2   r1\n"
    "    dt      r13\n"
    "    bf      .Lc4f_short\n"
    "    bra     .Lc4f_chk\n"
    "    nop\n"
    ".Lc4f_done:\n"
    "    mov.l   @r15,r3\n"
    "    mov.l   @(48,r3),r0\n"
    "    add     #-1,r0\n"
    "    mov.l   r0,@(48,r3)\n"
    "    tst     r0,r0\n"
    "    bf      .Lc4f_row\n"
    "    mov.l   r4,@r3\n"
    "    mov.l   r5,@(4,r3)\n"
    "    mov.l   r6,@(8,r3)\n"
    "    mov.l   r2,@(12,r3)\n"
    "    bra     .Lc4f_ret\n"
    "    mov     #1,r0\n"
    ".Lc4f_err:\n"
    "    mov     #0,r0\n"
    ".Lc4f_ret:\n"
    "    add     #4,r15\n"
    "    mov.l   @r15+,r14\n"
    "    mov.l   @r15+,r13\n"
    "    mov.l   @r15+,r11\n"
    "    mov.l   @r15+,r10\n"
    "    mov.l   @r15+,r9\n"
    "    rts\n"
    "    mov.l   @r15+,r8\n"
    "    .size _sh2zi_cell4z_fast_rows,.-_sh2zi_cell4z_fast_rows\n"
    "    .popsection\n"
);

bool sh2z_cell4z_fast_decode(volatile uint16_t *dst, uint32_t w, uint32_t h,
                             const uint8_t *stream, size_t readable,
                             const uint8_t *arena, const sh2z_cell4z_tables_t *t,
                             const uint8_t *fast, size_t *bits_used) {
    (void)arena;                /* the table holds the addresses */
    if (!cell_ok(w, h, readable, t)) return false;
    sh2z_vlc2_reader_t r;
    sh2z_vlc2_begin(&r, stream, 0u);
    sh2zi_c4f_t s;
    s.bits = r.bits; s.cnt = r.cnt; s.p = r.p;
    s.dst = dst; s.w = w;
    s.k = fast + KB; s.nt = fast + NT;
    s.runs = sh2z_cell4z_runs; s.k0 = sh2z_vlc2_consts;
    s.stream = stream; s.row_bits = w * t->lmax; s.readable = (uint32_t)readable;
    s.rows = h; s.bias = UINT32_C(0x7FFFFFC0);
    if (!sh2zi_cell4z_fast_rows(&s)) return false;
    r.bits = s.bits; r.cnt = s.cnt; r.p = s.p;
    if (bits_used) *bits_used = sh2z_vlc2_bitpos(&r, stream);
    return true;
}

#else /* portable form: the same tables, the same steps */

bool sh2z_cell4z_fast_decode(volatile uint16_t *dst, uint32_t w, uint32_t h,
                             const uint8_t *stream, size_t readable,
                             const uint8_t *arena, const sh2z_cell4z_tables_t *t,
                             const uint8_t *fast, size_t *bits_used) {
    if (!cell_ok(w, h, readable, t)) return false;
    const size_t row_bits = (size_t)w * t->lmax;
    sh2z_vlc2_reader_t r;
    sh2z_vlc2_begin(&r, stream, 0u);
    for (uint32_t y = 0u; y < h; ++y) {
        /* Every symbol covers at least one pixel, so a row takes at most w * lmax bits. */
        if (sh2z_vlc2_reach(0u, sh2z_vlc2_bitpos(&r, stream) + row_bits) > readable) return false;
        uint32_t left = w, ctx = 0u;
        uint32_t acc = 1u;      /* up to four pending pixels under a marker bit */
        do {
            uint32_t run;
            const uint8_t *e = fast + ctx * BLK + (r.bits & 63u);
            const uint32_t n = e[128];
            if (left >= 2u && n != 64u) {
                /* Pair, single or run: take the bits. */
                const uint32_t four = n & 31u;
                uint32_t c4 = r.cnt - UINT32_C(0x7FFFFFC0) - four;
                r.bits >>= four >> 2;
                if (c4 < 64u) {
                    r.bits |= ((uint32_t)r.p[0] | (uint32_t)r.p[1] << 8) << (c4 >> 2);
                    r.p += 2;
                    c4 += 64u;
                }
                r.cnt = c4 + UINT32_C(0x7FFFFFC0);
                if (n < 96u) {
                    if (n < 64u) {
                        acc = acc << 8 | e[0];
                        left -= 2u;
                    } else {
                        acc = acc << 4 | e[0];
                        left -= 1u;
                    }
                    ctx = (uint32_t)e[64] >> 2;
                    if (acc > 0xFFFFFu) { *dst++ = (uint16_t)(acc >> 4); acc = 0x10u | (acc & 15u); }
                    else if (acc > 0xFFFFu) { *dst++ = (uint16_t)acc; acc = 1u; }
                    continue;
                }
                run = e[64];
            } else {
                const uint32_t s = sh2z_vlc2_decode(&r, arena + t->offset[ctx], SH2Z_CELL4Z_W);
                if (s < 16u) {
                    acc = acc << 4 | s;
                    ctx = s;
                    --left;
                    if (acc > 0xFFFFu) { *dst++ = (uint16_t)acc; acc = 1u; }
                    continue;
                }
                if (s >= SH2Z_CELL4Z_SYMBOLS) return false;
                run = sh2z_cell4z_runs[s - 16u];
            }
            if (run > left) return false;
            left -= run;
            ctx = 0u;
            while (acc != 1u && run) {
                acc <<= 4;
                --run;
                if (acc > 0xFFFFu) { *dst++ = (uint16_t)acc; acc = 1u; }
            }
            for (; run >= 4u; run -= 4u) *dst++ = 0u;
            while (run--) acc <<= 4;
        } while (left);
    }
    if (bits_used) *bits_used = sh2z_vlc2_bitpos(&r, stream);
    return true;
}
#endif
