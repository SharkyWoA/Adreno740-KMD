/*
 * disp_cursor.h - Freestanding SM8550 DPU 9.0 Hardware Cursor Engine
 *
 * Uses unused SM8550 DPU 9.0 DMA SSPP pipes to composite WDDM hardware cursors
 * directly in the Layer Mixers on top of VIG0/VIG1 (Target 0 Dual-DSI) and
 * VIG2[/VIG3] (Target 1 External DP), eliminating DWM software-cursor fallback
 * and DirectFlip/Independent Flip cursor blinking across all fullscreen apps:
 *   - Target 0 (CTL0, LM0/LM1): DMA0 (0x24000) + DMA1 (0x26000)
 *   - Target 1 (CTL2, LM2/LM3): DMA2 (0x28000) + DMA3 (0x2A000)
 *
 * 100% freestanding pure C: compiles identically under Windows ARM64 KMD and
 * host ASan+UBSan unit tests.
 */
#pragma once

#include <stdint.h>
#include <stddef.h>

#define A740_CURSOR_MAX_W           128U
#define A740_CURSOR_MAX_H           128U
#define A740_CURSOR_STRIDE          (A740_CURSOR_MAX_W * 4U) /* 512 bytes */
#define A740_CURSOR_BUF_BYTES       (A740_CURSOR_STRIDE * A740_CURSOR_MAX_H) /* 64 KiB */

/* Verified SM8550 DPU 9.0 register offsets (mainline dpu_9_0_sm8550.h / dpu_hw_ctl.c / dpu_hw_lm.c) */
#define DPU9_SSPP_DMA0_OFFSET       0x24000U
#define DPU9_SSPP_DMA1_OFFSET       0x26000U
#define DPU9_SSPP_DMA2_OFFSET       0x28000U
#define DPU9_SSPP_DMA3_OFFSET       0x2A000U

#define DPU9_LM0_OFFSET             0x44000U
#define DPU9_LM1_OFFSET             0x45000U

#define DPU9_CTL_LAYER_LM0          0x000U
#define DPU9_CTL_LAYER_LM1          0x004U
#define DPU9_CTL_LAYER_EXT_LM0      0x040U
#define DPU9_CTL_LAYER_EXT_LM1      0x044U

/* Linear ARGB8888 (SRCC3_EN = BIT(8) over DPU9_FMT_XRGB8888 0x000236FF) */
#define DPU9_FMT_ARGB8888           0x000237FFU
#define DPU9_UNPACK_BGRA            0x03020001U

/* DPU9 LM blend stage offsets relative to LM base (sdm845_lm_sblk.blendstage_base) */
#define DPU9_LM_BLEND_STAGE_OFF(stage_idx) (0x20U + ((stage_idx) * 0x18U))
/* Straight (non-premultiplied) ARGB8888 coverage blend:
 * out = fg * fg_a + bg * (1 - fg_a)
 * DPU_BLEND_FG_ALPHA_FG_PIXEL (2<<0) | DPU_BLEND_BG_ALPHA_FG_PIXEL (2<<8) | DPU_BLEND_BG_INV_ALPHA (1<<10) */
#define DPU9_LM_BLEND_OP_COVERAGE   0x00000602U
#define DPU9_LM_CONST_ALPHA_OPAQUE  0x00FF0000U

/* CTL_FETCH_PIPE_ACTIVE bits (dpu_hw_ctl.c fetch_tbl[]) */
#define DPU9_FETCH_DMA0_BIT         (1U << 0)
#define DPU9_FETCH_DMA1_BIT         (1U << 1)
#define DPU9_FETCH_DMA2_BIT         (1U << 2)
#define DPU9_FETCH_DMA3_BIT         (1U << 3)

/* CTL_FLUSH bits (dpu_hw_ctl.c) */
#define DPU9_FLUSH_LM0_BIT          (1U << 6)
#define DPU9_FLUSH_LM1_BIT          (1U << 7)
#define DPU9_FLUSH_LM2_BIT          (1U << 8)
#define DPU9_FLUSH_LM3_BIT          (1U << 9)
#define DPU9_FLUSH_DMA0_BIT         (1U << 11)
#define DPU9_FLUSH_DMA1_BIT         (1U << 12)
#define DPU9_FLUSH_CTL_BIT          (1U << 17)
#define DPU9_FLUSH_DMA2_BIT         (1U << 24)
#define DPU9_FLUSH_DMA3_BIT         (1U << 25)

typedef struct _A740_CURSOR_SLICE {
    uint8_t  visible;
    uint32_t src_x;
    uint32_t src_y;
    uint32_t dst_x;
    uint32_t dst_y;
    uint32_t w;
    uint32_t h;
} A740_CURSOR_SLICE;

/* Clip cursor rect [pos_x, pos_x+cur_w) x [pos_y, pos_y+cur_h) against one LM's
 * horizontal span [lm_x0, lm_x1) and display height [0, disp_h). */
static inline void a740_cursor_clip_slice(int32_t pos_x, int32_t pos_y,
                                          uint32_t cur_w, uint32_t cur_h,
                                          uint32_t lm_x0, uint32_t lm_x1,
                                          uint32_t disp_h,
                                          A740_CURSOR_SLICE *out)
{
    int64_t x0, y0, x1, y1;

    out->visible = 0U;
    out->src_x = 0U;
    out->src_y = 0U;
    out->dst_x = 0U;
    out->dst_y = 0U;
    out->w = 0U;
    out->h = 0U;

    if (cur_w == 0U || cur_h == 0U || lm_x1 <= lm_x0 || disp_h == 0U) {
        return;
    }

    x0 = (int64_t)pos_x;
    y0 = (int64_t)pos_y;
    x1 = x0 + (int64_t)cur_w;
    y1 = y0 + (int64_t)cur_h;

    if (x0 < (int64_t)lm_x0) x0 = (int64_t)lm_x0;
    if (x1 > (int64_t)lm_x1) x1 = (int64_t)lm_x1;
    if (y0 < 0LL)            y0 = 0LL;
    if (y1 > (int64_t)disp_h) y1 = (int64_t)disp_h;

    if (x0 >= x1 || y0 >= y1) {
        return;
    }

    out->visible = 1U;
    out->src_x = (uint32_t)(x0 - (int64_t)pos_x);
    out->src_y = (uint32_t)(y0 - (int64_t)pos_y);
    out->dst_x = (uint32_t)(x0 - (int64_t)lm_x0);
    out->dst_y = (uint32_t)y0;
    out->w     = (uint32_t)(x1 - x0);
    out->h     = (uint32_t)(y1 - y0);
}

/* Split cursor across Single-LM or Dual-LM display geometry. */
static inline void a740_cursor_compute_slices(int32_t pos_x, int32_t pos_y,
                                              uint32_t cur_w, uint32_t cur_h,
                                              uint32_t disp_w, uint32_t disp_h,
                                              int dual_lm,
                                              A740_CURSOR_SLICE *left_out,
                                              A740_CURSOR_SLICE *right_out)
{
    if (dual_lm && disp_w >= 2U) {
        uint32_t split_x = disp_w / 2U;
        a740_cursor_clip_slice(pos_x, pos_y, cur_w, cur_h, 0U, split_x, disp_h, left_out);
        a740_cursor_clip_slice(pos_x, pos_y, cur_w, cur_h, split_x, disp_w, disp_h, right_out);
    } else {
        a740_cursor_clip_slice(pos_x, pos_y, cur_w, cur_h, 0U, disp_w, disp_h, left_out);
        right_out->visible = 0U;
        right_out->src_x = 0U;
        right_out->src_y = 0U;
        right_out->dst_x = 0U;
        right_out->dst_y = 0U;
        right_out->w = 0U;
        right_out->h = 0U;
    }
}

/* Convert WDDM 32-bpp A8R8G8B8 Color cursor into fixed 128x128 ARGB8888 buffer (stride 512).
 * Returns 1 on success, 0 on invalid arguments. */
static inline int a740_cursor_convert_color(uint32_t *dst_buf,
                                            const uint8_t *src_pixels,
                                            uint32_t w, uint32_t h,
                                            uint32_t src_pitch)
{
    if (dst_buf == NULL || src_pixels == NULL ||
        w == 0U || h == 0U || w > A740_CURSOR_MAX_W || h > A740_CURSOR_MAX_H ||
        src_pitch < (w * 4U)) {
        return 0;
    }
    for (uint32_t y = 0U; y < h; y++) {
        const uint32_t *srow = (const uint32_t *)(src_pixels + (size_t)y * src_pitch);
        uint32_t *drow = dst_buf + (size_t)y * A740_CURSOR_MAX_W;
        for (uint32_t x = 0U; x < w; x++) {
            drow[x] = srow[x];
        }
        for (uint32_t x = w; x < A740_CURSOR_MAX_W; x++) {
            drow[x] = 0U;
        }
    }
    for (uint32_t y = h; y < A740_CURSOR_MAX_H; y++) {
        uint32_t *drow = dst_buf + (size_t)y * A740_CURSOR_MAX_W;
        for (uint32_t x = 0U; x < A740_CURSOR_MAX_W; x++) {
            drow[x] = 0U;
        }
    }
    return 1;
}

/* Convert WDDM 1-bpp Monochrome cursor (AND mask followed by XOR mask, each h*src_pitch bytes)
 * into fixed 128x128 ARGB8888 buffer.
 * Standard pixels: (0,0)->black, (0,1)->white, (1,0)->transparent.
 * XOR-invert pixels (1,1, e.g. I-beam text cursor): opaque black core with a 1px white outline
 * on adjacent transparent pixels so it stays crisp and readable on both dark and light backgrounds. */
static inline int a740_cursor_convert_mono(uint32_t *dst_buf,
                                           const uint8_t *src_pixels,
                                           uint32_t w, uint32_t h,
                                           uint32_t src_pitch)
{
    const uint8_t *and_plane;
    const uint8_t *xor_plane;
    int has_invert = 0;

    if (dst_buf == NULL || src_pixels == NULL ||
        w == 0U || h == 0U || w > A740_CURSOR_MAX_W || h > A740_CURSOR_MAX_H ||
        src_pitch < ((w + 7U) / 8U)) {
        return 0;
    }

    and_plane = src_pixels;
    xor_plane = src_pixels + (size_t)h * src_pitch;

    for (uint32_t y = 0U; y < A740_CURSOR_MAX_H; y++) {
        uint32_t *drow = dst_buf + (size_t)y * A740_CURSOR_MAX_W;
        for (uint32_t x = 0U; x < A740_CURSOR_MAX_W; x++) {
            drow[x] = 0U;
        }
    }

    for (uint32_t y = 0U; y < h; y++) {
        const uint8_t *arow = and_plane + (size_t)y * src_pitch;
        const uint8_t *xrow = xor_plane + (size_t)y * src_pitch;
        uint32_t *drow = dst_buf + (size_t)y * A740_CURSOR_MAX_W;
        for (uint32_t x = 0U; x < w; x++) {
            uint8_t bit = (uint8_t)(0x80U >> (x & 7U));
            uint8_t a = (arow[x >> 3] & bit) ? 1U : 0U;
            uint8_t b = (xrow[x >> 3] & bit) ? 1U : 0U;
            if (a == 0U && b == 0U) {
                drow[x] = 0xFF000000U; /* Opaque black */
            } else if (a == 0U && b == 1U) {
                drow[x] = 0xFFFFFFFFU; /* Opaque white */
            } else if (a == 1U && b == 1U) {
                drow[x] = 0xFF000001U; /* Sentinel for XOR-invert core (black + white halo pass) */
                has_invert = 1;
            } else {
                drow[x] = 0x00000000U; /* Transparent */
            }
        }
    }

    if (has_invert) {
        for (uint32_t y = 0U; y < h; y++) {
            for (uint32_t x = 0U; x < w; x++) {
                uint32_t px = dst_buf[(size_t)y * A740_CURSOR_MAX_W + x];
                if (px == 0x00000000U) {
                    int near_inv = 0;
                    for (int dy = -1; dy <= 1 && !near_inv; dy++) {
                        int ny = (int)y + dy;
                        if (ny < 0 || ny >= (int)h) continue;
                        for (int dx = -1; dx <= 1; dx++) {
                            int nx = (int)x + dx;
                            if (nx < 0 || nx >= (int)w) continue;
                            if (dst_buf[(size_t)ny * A740_CURSOR_MAX_W + (uint32_t)nx] == 0xFF000001U) {
                                near_inv = 1;
                                break;
                            }
                        }
                    }
                    if (near_inv) {
                        dst_buf[(size_t)y * A740_CURSOR_MAX_W + x] = 0xFFFFFFFFU;
                    }
                }
            }
        }
        /* Clear sentinel bit back to pure opaque black */
        for (uint32_t y = 0U; y < h; y++) {
            uint32_t *drow = dst_buf + (size_t)y * A740_CURSOR_MAX_W;
            for (uint32_t x = 0U; x < w; x++) {
                if (drow[x] == 0xFF000001U) {
                    drow[x] = 0xFF000000U;
                }
            }
        }
    }

    return 1;
}

/* Compute next free mix stage above an existing VIG primary stage (1=BASE -> 2=STAGE_0, 2=STAGE_0 -> 3=STAGE_1). */
static inline uint32_t a740_cursor_stage_mix_above(uint32_t vig_mix_field)
{
    uint32_t mix = vig_mix_field & 0x7U;
    if (mix == 0U || mix == 1U) {
        return 2U; /* DPU_STAGE_0 (LM_BLEND0 @ +0x20) */
    }
    if (mix < 6U) {
        return mix + 1U;
    }
    return 6U;
}
