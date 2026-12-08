#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "src/disp_cursor.h"

static void test_single_lm_clipping(void)
{
    A740_CURSOR_SLICE l, r;

    /* Centered on 1920x1080 */
    a740_cursor_compute_slices(100, 200, 32, 32, 1920, 1080, 0, &l, &r);
    assert(l.visible == 1 && r.visible == 0);
    assert(l.src_x == 0 && l.src_y == 0 && l.dst_x == 100 && l.dst_y == 200 && l.w == 32 && l.h == 32);

    /* Top-left negative position (partially off-screen) */
    a740_cursor_compute_slices(-10, -5, 32, 32, 1920, 1080, 0, &l, &r);
    assert(l.visible == 1 && r.visible == 0);
    assert(l.src_x == 10 && l.src_y == 5 && l.dst_x == 0 && l.dst_y == 0 && l.w == 22 && l.h == 27);

    /* Bottom-right clipped */
    a740_cursor_compute_slices(1905, 1070, 32, 32, 1920, 1080, 0, &l, &r);
    assert(l.visible == 1 && r.visible == 0);
    assert(l.src_x == 0 && l.src_y == 0 && l.dst_x == 1905 && l.dst_y == 1070 && l.w == 15 && l.h == 10);

    /* Completely off-screen left/top/right/bottom */
    a740_cursor_compute_slices(-32, 100, 32, 32, 1920, 1080, 0, &l, &r);
    assert(l.visible == 0 && r.visible == 0);
    a740_cursor_compute_slices(1920, 100, 32, 32, 1920, 1080, 0, &l, &r);
    assert(l.visible == 0 && r.visible == 0);
    a740_cursor_compute_slices(100, -32, 32, 32, 1920, 1080, 0, &l, &r);
    assert(l.visible == 0 && r.visible == 0);
    a740_cursor_compute_slices(100, 1080, 32, 32, 1920, 1080, 0, &l, &r);
    assert(l.visible == 0 && r.visible == 0);
}

static void test_dual_lm_split(void)
{
    A740_CURSOR_SLICE l, r;

    /* Internal 3048x2032 Dual-DSI split at x=1524: cursor straddling seam */
    a740_cursor_compute_slices(1510, 500, 32, 48, 3048, 2032, 1, &l, &r);
    assert(l.visible == 1 && r.visible == 1);
    assert(l.src_x == 0 && l.src_y == 0 && l.dst_x == 1510 && l.dst_y == 500 && l.w == 14 && l.h == 48);
    assert(r.src_x == 14 && r.src_y == 0 && r.dst_x == 0 && r.dst_y == 500 && r.w == 18 && r.h == 48);

    /* Entirely on left LM */
    a740_cursor_compute_slices(100, 100, 32, 32, 3048, 2032, 1, &l, &r);
    assert(l.visible == 1 && r.visible == 0);

    /* Entirely on right LM (4K DP split at x=1920) */
    a740_cursor_compute_slices(1920, 100, 64, 64, 3840, 2160, 1, &l, &r);
    assert(l.visible == 0 && r.visible == 1);
    assert(r.src_x == 0 && r.dst_x == 0 && r.w == 64 && r.h == 64);

    /* Seam + top-edge negative Y */
    a740_cursor_compute_slices(1900, -12, 64, 64, 3840, 2160, 1, &l, &r);
    assert(l.visible == 1 && r.visible == 1);
    assert(l.src_x == 0 && l.src_y == 12 && l.dst_x == 1900 && l.dst_y == 0 && l.w == 20 && l.h == 52);
    assert(r.src_x == 20 && r.src_y == 12 && r.dst_x == 0 && r.dst_y == 0 && r.w == 44 && r.h == 52);
}

static void test_color_and_mono_conversion(void)
{
    uint32_t dst[A740_CURSOR_MAX_W * A740_CURSOR_MAX_H];
    uint32_t src_color[4 * 4];
    for (uint32_t i = 0; i < 16; i++) {
        src_color[i] = 0x80112233U + i;
    }
    assert(a740_cursor_convert_color(dst, (const uint8_t *)src_color, 4, 4, 16) == 1);
    assert(dst[0] == 0x80112233U);
    assert(dst[3 * A740_CURSOR_MAX_W + 3] == 0x80112233U + 15U);
    assert(dst[4] == 0U);
    assert(dst[4 * A740_CURSOR_MAX_W] == 0U);

    /* Invalid dimensions rejected */
    assert(a740_cursor_convert_color(dst, (const uint8_t *)src_color, 0, 4, 16) == 0);
    assert(a740_cursor_convert_color(dst, (const uint8_t *)src_color, 129, 4, 516) == 0);
    assert(a740_cursor_convert_color(dst, (const uint8_t *)src_color, 4, 4, 12) == 0);

    /* Monochrome 8x3 with AND=1,XOR=1 I-beam pixel at (3,1) */
    uint8_t mono[6];
    /* AND plane (all 1 except (0,0)=0 black, (1,0)=0 white) */
    mono[0] = 0x3FU; /* row 0: bits 7=0, 6=0, 5..0=1 */
    mono[1] = 0xFFU; /* row 1: all 1 */
    mono[2] = 0xFFU; /* row 2: all 1 */
    /* XOR plane */
    mono[3] = 0x40U; /* row 0: bit 6=1 -> (1,0)=white, (0,0)=black */
    mono[4] = 0x10U; /* row 1: bit 4 (x=3) = 1 -> (3,1)=XOR invert */
    mono[5] = 0x00U; /* row 2: all 0 */
    assert(a740_cursor_convert_mono(dst, mono, 8, 3, 1) == 1);
    assert(dst[0] == 0xFF000000U);                       /* (0,0) opaque black */
    assert(dst[1] == 0xFFFFFFFFU);                       /* (1,0) opaque white */
    assert(dst[1 * A740_CURSOR_MAX_W + 3] == 0xFF000000U); /* (3,1) XOR invert core -> opaque black */
    assert(dst[1 * A740_CURSOR_MAX_W + 2] == 0xFFFFFFFFU); /* (2,1) white outline neighbor */
    assert(dst[1 * A740_CURSOR_MAX_W + 4] == 0xFFFFFFFFU); /* (4,1) white outline neighbor */
    assert(dst[2 * A740_CURSOR_MAX_W + 3] == 0xFFFFFFFFU); /* (3,2) white outline neighbor */
    assert(dst[2 * A740_CURSOR_MAX_W + 7] == 0x00000000U); /* (7,2) stays transparent */
}

static void test_stage_math(void)
{
    assert(a740_cursor_stage_mix_above(0) == 2);
    assert(a740_cursor_stage_mix_above(1) == 2); /* BASE -> STAGE_0 */
    assert(a740_cursor_stage_mix_above(2) == 3); /* STAGE_0 -> STAGE_1 */
    assert(DPU9_LM_BLEND_STAGE_OFF(0) == 0x20U);
    assert(DPU9_LM_BLEND_STAGE_OFF(1) == 0x38U);
}

int main(void)
{
    test_single_lm_clipping();
    test_dual_lm_split();
    test_color_and_mono_conversion();
    test_stage_math();
    printf("ALL test_disp_cursor_host PASSED!\n");
    return 0;
}
