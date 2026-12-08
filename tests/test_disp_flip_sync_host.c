#include <assert.h>
#include <stdio.h>
#include <stdint.h>
#include "../src/disp_flip_sync.h"

static void test_dpu_latch_confirmation(void) {
    const uint32_t mask = 0x3u; /* VIG0 + VIG1 */

    /* Early software VSync before real VBlank: CTL_FLUSH still armed AND frame counter unchanged -> NOT latched */
    assert(a740_dpu_is_flip_latched(mask, mask, 100u, 100u, 1) == 0);

    /* Real VBlank occurred: CTL_FLUSH self-cleared by hardware -> LATCHED */
    assert(a740_dpu_is_flip_latched(0u, mask, 100u, 100u, 1) == 1);

    /* Unrelated CTL_FLUSH bit (e.g., cursor DMA2 bit) does NOT block primary pipe latch */
    assert(a740_dpu_is_flip_latched(0x400u, mask, 101u, 100u, 1) == 1);

    /* VBlank race regression: frame counter incremented BUT pipe's CTL_FLUSH bit is STILL set -> NOT latched! */
    assert(a740_dpu_is_flip_latched(mask, mask, 101u, 100u, 1) == 0);

    /* Fallback when active_flush_mask == 0: frame counter advance & 32-bit wraparound -> LATCHED */
    assert(a740_dpu_is_flip_latched(0u, 0u, 101u, 100u, 1) == 1);
    assert(a740_dpu_is_flip_latched(0u, 0u, 0u, 0xFFFFFFFFu, 1) == 1);

    /* Safety timeout after 2 VSync ticks (e.g., blanked display) -> LATCHED */
    assert(a740_dpu_is_flip_latched(mask, mask, 100u, 100u, 2) == 1);

    printf("[PASS] test_dpu_latch_confirmation\n");
}

static void test_mpo3_single_plane_validation(void) {
    /* Valid full-screen 3048x2032 1:1 single-plane DWM flip */
    assert(a740_mpo3_validate_single_plane(1, 0, 0, 0, 3048, 2032, 0, 0, 3048, 2032, 1, 0, 0, 3048, 2032) == 1);

    /* Reject 2 planes (prevents dropping overlay plane 1!) */
    assert(a740_mpo3_validate_single_plane(2, 0, 0, 0, 3048, 2032, 0, 0, 3048, 2032, 1, 0, 0, 3048, 2032) == 0);

    /* Reject post-composition */
    assert(a740_mpo3_validate_single_plane(1, 1, 0, 0, 3048, 2032, 0, 0, 3048, 2032, 1, 0, 0, 3048, 2032) == 0);

    /* Reject scaling (src != dst) */
    assert(a740_mpo3_validate_single_plane(1, 0, 0, 0, 1920, 1080, 0, 0, 3048, 2032, 1, 0, 0, 3048, 2032) == 0);

    /* Reject partial-screen / sub-rect (e.g. Task View card rect) */
    assert(a740_mpo3_validate_single_plane(1, 0, 0, 0, 1524, 1016, 0, 0, 1524, 1016, 1, 0, 0, 3048, 2032) == 0);
    assert(a740_mpo3_validate_single_plane(1, 0, 10, 0, 3048, 2032, 10, 0, 3048, 2032, 1, 0, 0, 3048, 2032) == 0);

    /* Reject rotation, alpha blend, H/V flip */
    assert(a740_mpo3_validate_single_plane(1, 0, 0, 0, 3048, 2032, 0, 0, 3048, 2032, 2, 0, 0, 3048, 2032) == 0);
    assert(a740_mpo3_validate_single_plane(1, 0, 0, 0, 3048, 2032, 0, 0, 3048, 2032, 1, 1, 0, 3048, 2032) == 0);
    assert(a740_mpo3_validate_single_plane(1, 0, 0, 0, 3048, 2032, 0, 0, 3048, 2032, 1, 0, 1, 3048, 2032) == 0);
    assert(a740_mpo3_validate_single_plane(1, 0, 0, 0, 3048, 2032, 0, 0, 3048, 2032, 1, 0, 2, 3048, 2032) == 0);

    /* Allow StaticCheck bit (0x4) with no H/V flip */
    assert(a740_mpo3_validate_single_plane(1, 0, 0, 0, 3048, 2032, 0, 0, 3048, 2032, 1, 0, 4, 3048, 2032) == 1);

    printf("[PASS] test_mpo3_single_plane_validation\n");
}

/* Simulate the 3-stage Pending -> Committed -> Latched lock-free protocol */
typedef struct {
    int64_t  pending_id;
    int64_t  committed_id;
    int64_t  latched_id;
    int32_t  seq_gen;
    int32_t  flush_pending_seq;
    int32_t  pending_ticks;
    uint32_t flush_frame_cnt;
    int      hw_check;
} SimMpoState;

static void sim_commit(SimMpoState *s, int64_t id, uint32_t frame_cnt, int hw_changed) {
    s->committed_id = id;
    if (hw_changed) {
        int32_t seq = ++s->seq_gen;
        if (seq == 0) seq = ++s->seq_gen;
        s->flush_frame_cnt = frame_cnt;
        s->hw_check = 1;
        s->pending_ticks = 0;
        s->flush_pending_seq = seq;
    } else if (s->flush_pending_seq == 0) {
        s->latched_id = id;
    }
}

static int64_t sim_vsync(SimMpoState *s, uint32_t ctl_flush, uint32_t mask, uint32_t cur_frame) {
    int32_t seq = s->flush_pending_seq;
    if (seq != 0) {
        int32_t ticks = ++s->pending_ticks;
        int latched = s->hw_check
            ? a740_dpu_is_flip_latched(ctl_flush, mask, cur_frame, s->flush_frame_cnt, ticks)
            : 1;
        if (latched && s->flush_pending_seq == seq) {
            s->latched_id = s->committed_id;
            s->flush_pending_seq = 0;
            s->pending_ticks = 0;
        }
    }
    return s->latched_id;
}

static void test_three_stage_flip_protocol(void) {
    SimMpoState s = {0};
    const uint32_t mask = 0x3u;

    /* Frame 1: immediate flip at frame 10 -> VBlank advances to frame 11 */
    s.pending_id = 1;
    sim_commit(&s, 1, 10u, 1);
    /* Early software VSync before real VBlank: MUST still report 0 (not 1!) */
    assert(sim_vsync(&s, mask, mask, 10u) == 0);
    /* Real VBlank: frame advances to 11 -> now reports 1 */
    assert(sim_vsync(&s, 0u, mask, 11u) == 1);

    /* Frame 2: GPU NOT done yet at DIRQL -> only pending_id updated, NOT committed! */
    s.pending_id = 2;
    /* VSync arrives while DispScanThread is still waiting on GPU fence: MUST keep reporting 1! */
    assert(sim_vsync(&s, 0u, mask, 12u) == 1);
    assert(sim_vsync(&s, 0u, mask, 13u) == 1);

    /* DispScanThread finishes waiting on GPU fence and writes DPU9 at frame 13 */
    sim_commit(&s, 2, 13u, 1);
    /* Early VSync before frame 14 -> MUST still report 1 so DWM doesn't overwrite frame 1! */
    assert(sim_vsync(&s, mask, mask, 13u) == 1);
    /* Frame 14 VBlank -> now safely reports 2! */
    assert(sim_vsync(&s, 0u, mask, 14u) == 2);

    /* Frame 3: same physical buffer (no DPU flush) -> immediate latch */
    s.pending_id = 3;
    sim_commit(&s, 3, 14u, 0);
    assert(sim_vsync(&s, 0u, mask, 15u) == 3);

    printf("[PASS] test_three_stage_flip_protocol\n");
}

static void test_target_aware_flip_wait_abort(void) {
    /* 1. Second-screen-only (Target 0 blanked, DP active & visible):
     *    Target 1 (DP) MUST NOT abort; Target 0 (internal panel) MUST abort! */
    assert(a740_disp_flip_wait_aborted(1, 1, 1, 1, 1) == 0);
    assert(a740_disp_flip_wait_aborted(1, 0, 1, 1, 1) == 1);

    /* 2. Extended / Clone (both active): neither aborts */
    assert(a740_disp_flip_wait_aborted(1, 0, 0, 1, 1) == 0);
    assert(a740_disp_flip_wait_aborted(1, 1, 0, 1, 1) == 0);

    /* 3. DP inactive or blanked -> DP target aborts; Target 0 still runs */
    assert(a740_disp_flip_wait_aborted(1, 1, 0, 0, 1) == 1);
    assert(a740_disp_flip_wait_aborted(1, 1, 0, 1, 0) == 1);
    assert(a740_disp_flip_wait_aborted(1, 0, 0, 0, 0) == 0);

    /* 4. Display stopped -> both abort */
    assert(a740_disp_flip_wait_aborted(0, 0, 0, 1, 1) == 1);
    assert(a740_disp_flip_wait_aborted(0, 1, 0, 1, 1) == 1);

    printf("[PASS] test_target_aware_flip_wait_abort\n");
}

int main(void) {
    test_dpu_latch_confirmation();
    test_mpo3_single_plane_validation();
    test_three_stage_flip_protocol();
    test_target_aware_flip_wait_abort();
    printf("ALL 4 disp_flip_sync HOST SUITES PASSED!\n");
    return 0;
}
