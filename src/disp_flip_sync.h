/*
 * disp_flip_sync.h - Pure portable C logic for DPU9 MPO3 flip latch confirmation
 * and honest single-plane MPO3 validation on Xiaomi Pad 6S Pro (SM8550, DPU 9.0).
 *
 * Shared between disp.c (WDDM 2.7 ARM64 KMD) and tests/test_disp_flip_sync_host.c
 * (macOS/Linux ASan+UBSan host unit tests).
 */
#ifndef A740_DISP_FLIP_SYNC_H
#define A740_DISP_FLIP_SYNC_H

#include <stdint.h>

/*
 * Determine whether a DPU9 flip programmed via DPU_CTL_FLUSH has been latched
 * by hardware onto the active panel scanout (so the previous front buffer is
 * guaranteed no longer read by MDP9 DMA and can safely be released to DWM).
 *
 * Returns 1 if latched:
 *   - Hardware cleared the active CTL_FLUSH bits at VBlank, OR
 *   - INTF_1 hardware frame counter advanced past the frame when CTL_FLUSH was written, OR
 *   - Safety fallback: >= 2 VSync periods have elapsed (prevents DWM stall when blanked).
 */
static inline int a740_dpu_is_flip_latched(
    uint32_t ctl_flush_reg,
    uint32_t active_flush_mask,
    uint32_t cur_frame_cnt,
    uint32_t flip_frame_cnt,
    int32_t  pending_ticks
) {
    if (pending_ticks >= 2) {
        return 1;
    }
    if (active_flush_mask != 0u) {
        /* Hardware CTL_FLUSH clears the pipe's flush bit(s) atomically at VBlank
         * when the new SRC0_ADDR latches onto scanout. NEVER treat cur_frame_cnt !=
         * flip_frame_cnt as latched while the pipe's CTL_FLUSH bit is still set: if
         * VBlank ticked near the flip, the flip has NOT latched yet and releasing
         * the actively scanning front buffer causes mid-scanout flash/tearing! */
        return ((ctl_flush_reg & active_flush_mask) == 0u) ? 1 : 0;
    }
    if (cur_frame_cnt != flip_frame_cnt) {
        return 1;
    }
    return 0;
}

/*
 * Honest single-plane MPO3 support check matching the DPU9 single-layer zero-copy
 * scanout pipeline (VIG0+VIG1 full-screen 1:1 scanout, no QSEED4/rotation/alpha).
 * Multi-plane, scaled, cropped, alpha-blended, or flipped configurations return 0
 * so DWM cleanly composites them on Adreno 740 instead of dropping overlay planes.
 */
static inline int a740_mpo3_validate_single_plane(
    uint32_t plane_count,
    uint32_t post_comp_count,
    int32_t  src_l,
    int32_t  src_t,
    int32_t  src_r,
    int32_t  src_b,
    int32_t  dst_l,
    int32_t  dst_t,
    int32_t  dst_r,
    int32_t  dst_b,
    uint32_t rotation,
    uint32_t alpha_blend,
    uint32_t flip_flags,
    uint32_t panel_w,
    uint32_t panel_h
) {
    int32_t src_w, src_h, dst_w, dst_h;
    if (plane_count != 1u || post_comp_count != 0u) {
        return 0;
    }
    if (rotation != 1u) { /* D3DDDI_ROTATION_IDENTITY == 1 */
        return 0;
    }
    if (alpha_blend != 0u) {
        return 0;
    }
    if ((flip_flags & 3u) != 0u) { /* VerticalFlip (0x1) | HorizontalFlip (0x2) */
        return 0;
    }
    if (src_l != 0 || src_t != 0 || dst_l != 0 || dst_t != 0) {
        return 0;
    }
    src_w = src_r - src_l;
    src_h = src_b - src_t;
    dst_w = dst_r - dst_l;
    dst_h = dst_b - dst_t;
    if (src_w <= 0 || src_h <= 0 || dst_w <= 0 || dst_h <= 0) {
        return 0;
    }
    if (src_w != dst_w || src_h != dst_h) {
        return 0;
    }
    if (panel_w > 0u && (uint32_t)dst_w != panel_w) {
        return 0;
    }
    if (panel_h > 0u && (uint32_t)dst_h != panel_h) {
        return 0;
    }
    return 1;
}

/* Target-aware abort predicate for DispWaitFlipFence():
 * Target 0 (internal DSI) checks tgt0_blank; Target 1 (external DP) checks dp_active/dp_visible
 * and MUST NEVER abort when Target 0 is blanked in Second-screen-only mode! */
static inline int a740_disp_flip_wait_aborted(
    int disp_started,
    int is_dp_target,
    int tgt0_blank,
    int dp_active,
    int dp_visible
) {
    if (!disp_started) {
        return 1;
    }
    if (is_dp_target) {
        return (!dp_active || !dp_visible) ? 1 : 0;
    }
    return tgt0_blank ? 1 : 0;
}

#endif /* A740_DISP_FLIP_SYNC_H */
