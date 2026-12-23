/*
 * test_dp_linux1to1_host.c - Exhaustive Host ASan+UBSan Verification Suite
 * for SM8550 1:1 Linux-Mainline DisplayPort Video Output (Adreno740-KMD).
 *
 * Compiled directly with src/dp.c (which pulls in src/dp_hw_core.c).
 *
 * Tests:
 *   1. Alt-Mode IPC 32-bit packed encode/decode round-trip & pin mapping
 *   2. Parade PS5169 Retimer I2C write sequences (USB/DP4/DP2 x Norm/Flip x HPD)
 *   3. QMP Combo DP PHY v6 init, orientation, RBR/HBR/HBR2/HBR3 PLLs, swing/pre-emph
 *   4. DISP_CC DP0 clocks (AUX=0x8058, LINK=0x8040, PIXEL0=0x8050 M/N/D math)
 *   5. Mock DP 1.4 Sink AUX engine: DEFER retry, DPCD, 256B EDID+CTA-861,
 *      TPS1 CR (with swing/pre-emph step-up), TPS2/3/4 EQ, HBR3->HBR2 fallback,
 *      MSA MVID/NVID, TU parameters, and clean disconnect teardown
 *   6. DPU 9.0 INTF_0 pipeline (VIG2->LM2->PP2->INTF_0->CTL_2) + Target 0 isolation
 */
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "dp.h"
#include "dp_hw_core.h"

/* ============================================================================
 * Mock Hardware Harness (MMIO + I2C + Stateful DP 1.4 Sink)
 * ========================================================================== */

#define MOCK_DISPCC_SIZE   0x10000U
#define MOCK_QMP_SIZE      0x4000U
#define MOCK_DP_SIZE       0x2000U
#define MOCK_MDP_SIZE      0x80000U

typedef struct MOCK_I2C_OP {
    uint8_t  addr;
    uint8_t  reg;
    uint8_t  val;
    uint8_t  is_write;
} MOCK_I2C_OP;

typedef struct MOCK_DP_SINK {
    uint8_t  dpcd[0x700];
    uint8_t  dpcd_ext[16]; /* DP 1.3/1.4 Extended Receiver Caps @ 0x02200..0x0220F */
    uint8_t  edid[256];
    uint32_t edid_len;
    uint8_t  eddc_seg;
    uint8_t  i2c_edid_off;

    /* Link training behavior controls */
    uint32_t defer_budget;         /* inject DEFER this many times */
    uint32_t cr_polls_before_lock; /* step up swing before asserting CR */
    uint32_t cr_poll_count;
    uint8_t  fail_eq_rate_code;    /* reject EQ at >= this link rate to test fallback */
    uint32_t eq_polls_before_lock;
    uint32_t eq_poll_count;
    uint8_t  last_training_pat;
    uint8_t  seen_tps4;
    uint8_t  seen_tps3;

    /* AUX FIFO emulation */
    uint8_t  tx_fifo[32];
    uint32_t tx_len;
    uint8_t  rx_fifo[32];
    uint32_t rx_len;
    uint32_t rx_pos;
    int      rx_dummy_consumed;
} MOCK_DP_SINK;

typedef struct MOCK_HW {
    uint32_t dispcc[MOCK_DISPCC_SIZE / 4U];
    uint32_t qmp[MOCK_QMP_SIZE / 4U];
    uint32_t dp[MOCK_DP_SIZE / 4U];
    uint32_t mdp[MOCK_MDP_SIZE / 4U];

    /* Track Target 0 MDP region touches to guarantee ZERO regression */
    uint32_t mdp_target0_writes;
    uint32_t mdp_intf0_busy_polls;
    uint32_t mdp_ctl2_sw_resets;

    /* QMP status control */
    int      qmp_fail_c_ready;
    int      qmp_fail_phy_ready;
    uint32_t qmp_phy_cfg_seq[16];
    uint32_t qmp_phy_cfg_cnt;

    /* I2C log */
    MOCK_I2C_OP i2c_ops[64];
    uint32_t    i2c_op_cnt;
    uint8_t     ps5169_regs[256];
    int         i2c_fail;

    /* Stateful DP Sink */
    MOCK_DP_SINK sink;

    uint32_t udelay_calls;
} MOCK_HW;

static void mock_build_edid_256(uint8_t edid[256], uint32_t h_act, uint32_t v_act,
                                uint32_t h_blank, uint32_t v_blank,
                                uint32_t h_fp, uint32_t h_sync,
                                uint32_t v_fp, uint32_t v_sync,
                                uint32_t pclk_khz, int with_audio)
{
    uint32_t i, sum = 0;
    uint32_t pclk_10k = pclk_khz / 10U;

    memset(edid, 0, 256);
    edid[0] = 0x00; edid[1] = 0xFF; edid[2] = 0xFF; edid[3] = 0xFF;
    edid[4] = 0xFF; edid[5] = 0xFF; edid[6] = 0xFF; edid[7] = 0x00;
    edid[8] = 0x10; edid[9] = 0xAC; /* DEL */
    edid[18] = 1; edid[19] = 4;     /* EDID 1.4 */
    edid[20] = 0xA5;                /* Digital 8-bit DP */

    /* DTD 1 at byte 54 */
    edid[54] = (uint8_t)(pclk_10k & 0xFFU);
    edid[55] = (uint8_t)((pclk_10k >> 8) & 0xFFU);
    edid[56] = (uint8_t)(h_act & 0xFFU);
    edid[57] = (uint8_t)(h_blank & 0xFFU);
    edid[58] = (uint8_t)((((h_act >> 8) & 0x0FU) << 4) | ((h_blank >> 8) & 0x0FU));
    edid[59] = (uint8_t)(v_act & 0xFFU);
    edid[60] = (uint8_t)(v_blank & 0xFFU);
    edid[61] = (uint8_t)((((v_act >> 8) & 0x0FU) << 4) | ((v_blank >> 8) & 0x0FU));
    edid[62] = (uint8_t)(h_fp & 0xFFU);
    edid[63] = (uint8_t)(h_sync & 0xFFU);
    edid[64] = (uint8_t)(((v_fp & 0x0FU) << 4) | (v_sync & 0x0FU));
    edid[65] = (uint8_t)((((h_fp >> 8) & 3U) << 6) | (((h_sync >> 8) & 3U) << 4) |
                         (((v_fp >> 4) & 3U) << 2) | ((v_sync >> 4) & 3U));
    edid[71] = 0x1EU; /* Digital separate, +H/+V */

    edid[126] = 1U;
    for (i = 0; i < 127U; i++) sum += edid[i];
    edid[127] = (uint8_t)((256U - (sum & 0xFFU)) & 0xFFU);

    /* Block 1: CTA-861 rev 3 */
    edid[128] = 0x02U;
    edid[129] = 0x03U;
    edid[130] = with_audio ? 8U : 4U;
    edid[131] = with_audio ? 0x40U : 0x00U;
    if (with_audio) {
        /* Audio Data Block (tag=1, len=3): LPCM 2ch, 48kHz, 16-bit */
        edid[132] = (1U << 5) | 3U;
        edid[133] = (1U << 3) | 1U;
        edid[134] = 0x04U;
        edid[135] = 0x01U;
    }
    sum = 0;
    for (i = 128U; i < 255U; i++) sum += edid[i];
    edid[255] = (uint8_t)((256U - (sum & 0xFFU)) & 0xFFU);
}

static void mock_sink_init(MOCK_DP_SINK *s, uint8_t max_rate_code, uint8_t max_lanes,
                           int tps3, int tps4)
{
    memset(s, 0, sizeof(*s));
    s->dpcd[0x000] = 0x14U; /* DP 1.4 */
    s->dpcd[0x001] = max_rate_code;
    s->dpcd[0x002] = (uint8_t)(max_lanes | 0x80U | (tps3 ? 0x40U : 0x00U));
    s->dpcd[0x003] = (uint8_t)(0x01U | (tps4 ? 0x80U : 0x00U));
    s->dpcd[0x00E] = 0x01U; /* training_aux_rd_interval = 4ms */
    s->dpcd[0x200] = 0x01U; /* sink count = 1 */
    s->edid_len = 256U;
    mock_build_edid_256(s->edid, 2560, 1440, 160, 41, 48, 32, 3, 5, 241500, 1);
}

static void mock_sink_update_status(MOCK_DP_SINK *s)
{
    uint8_t pat = s->dpcd[0x102] & 0x0FU;
    uint32_t lanes = s->dpcd[0x101] & 0x1FU;
    uint8_t bw = s->dpcd[0x100];

    if (pat == DP_TRAINING_PATTERN_1) {
        s->cr_poll_count++;
        if (s->cr_poll_count <= s->cr_polls_before_lock) {
            /* Request progressive voltage swing step-up (0->1->2) and pre-emph */
            uint8_t req_v = (uint8_t)(s->cr_poll_count < 3U ? s->cr_poll_count : 2U);
            uint8_t req_p = (uint8_t)(s->cr_poll_count >= 2U ? 1U : 0U);
            uint8_t lane_adj = (uint8_t)(req_v | (req_p << 2));
            uint8_t pair = (uint8_t)(lane_adj | (lane_adj << 4));
            s->dpcd[0x202] = 0x00U;
            s->dpcd[0x203] = 0x00U;
            s->dpcd[0x204] = 0x00U;
            s->dpcd[0x206] = pair;
            s->dpcd[0x207] = pair;
        } else {
            s->dpcd[0x202] = (lanes >= 2U) ? 0x11U : 0x01U;
            s->dpcd[0x203] = (lanes >= 4U) ? 0x11U : 0x00U;
            s->dpcd[0x204] = 0x00U;
        }
    } else if (pat == DP_TRAINING_PATTERN_2 || pat == DP_TRAINING_PATTERN_3 ||
               pat == DP_TRAINING_PATTERN_4) {
        if (pat == DP_TRAINING_PATTERN_4) s->seen_tps4 = 1U;
        if (pat == DP_TRAINING_PATTERN_3) s->seen_tps3 = 1U;
        s->eq_poll_count++;
        if (s->fail_eq_rate_code != 0U && bw >= s->fail_eq_rate_code) {
            /* Force EQ failure at this rate so rate fallback triggers */
            s->dpcd[0x202] = (lanes >= 2U) ? 0x11U : 0x01U;
            s->dpcd[0x203] = (lanes >= 4U) ? 0x11U : 0x00U;
            s->dpcd[0x204] = 0x00U;
        } else if (s->eq_poll_count >= s->eq_polls_before_lock) {
            s->dpcd[0x202] = (lanes >= 2U) ? 0x77U : 0x07U;
            s->dpcd[0x203] = (lanes >= 4U) ? 0x77U : 0x00U;
            s->dpcd[0x204] = 0x01U; /* INTERLANE_ALIGN_DONE */
        }
    }
}

static void mock_sink_exec_aux(MOCK_HW *hw, uint32_t trans_ctrl)
{
    MOCK_DP_SINK *s = &hw->sink;
    int is_i2c = (trans_ctrl & DP_AUX_TRANS_CTRL_I2C) != 0U;
    uint32_t b0 = (s->tx_len >= 1U) ? s->tx_fifo[0] : 0U;
    int is_read = ((b0 & 0x10U) != 0U);
    uint32_t addr = ((b0 & 0x0FU) << 16) |
                    ((s->tx_len >= 2U ? (uint32_t)s->tx_fifo[1] : 0U) << 8) |
                    (s->tx_len >= 3U ? (uint32_t)s->tx_fifo[2] : 0U);
    uint32_t len_field = (s->tx_len >= 4U) ? ((uint32_t)s->tx_fifo[3] + 1U) : 0U;
    uint32_t i;

    s->rx_len = 0;
    s->rx_pos = 0;
    s->rx_dummy_consumed = 0;

    /* Test DEFER retry handling */
    if (s->defer_budget > 0U) {
        s->defer_budget--;
        hw->dp[(SM8550_DP_AHB_OFFSET + DP_REG_INTR_STATUS) / 4U] |=
            is_i2c ? DP_INTR_I2C_DEFER : DP_INTR_NACK_DEFER;
        s->tx_len = 0;
        return;
    }

    if (!is_i2c) {
        if (is_read) {
            if (addr == DPCD_LANE0_1_STATUS) {
                mock_sink_update_status(s);
            }
            for (i = 0; i < len_field && i < 16U; i++) {
                uint32_t a = addr + i;
                if (a >= DPCD_EXT_REV && a < DPCD_EXT_REV + 16U) {
                    s->rx_fifo[i] = s->dpcd_ext[a - DPCD_EXT_REV];
                } else {
                    s->rx_fifo[i] = (a < sizeof(s->dpcd)) ? s->dpcd[a] : 0U;
                }
            }
            s->rx_len = len_field;
        } else {
            for (i = 0; i < len_field && (4U + i) < s->tx_len; i++) {
                if (addr + i < sizeof(s->dpcd)) {
                    s->dpcd[addr + i] = s->tx_fifo[4U + i];
                }
            }
            if (addr == DPCD_TRAINING_PATTERN_SET && s->tx_len >= 5U) {
                uint8_t pat = s->tx_fifo[4] & 0x0FU;
                s->last_training_pat = pat;
                if (pat == DP_TRAINING_PATTERN_1) {
                    s->cr_poll_count = 0;
                    s->eq_poll_count = 0;
                } else if (pat == DP_TRAINING_PATTERN_2 || pat == DP_TRAINING_PATTERN_3 ||
                           pat == DP_TRAINING_PATTERN_4) {
                    s->eq_poll_count = 0;
                }
            }
        }
        hw->dp[(SM8550_DP_AHB_OFFSET + DP_REG_INTR_STATUS) / 4U] |= DP_INTR_AUX_XFER_DONE;
    } else {
        if (!is_read) {
            if (addr == 0x30U && s->tx_len >= 5U) {
                s->eddc_seg = s->tx_fifo[4];
            } else if (addr == 0x50U && s->tx_len >= 5U) {
                s->i2c_edid_off = s->tx_fifo[4];
            }
        } else {
            if (addr == 0x50U && s->tx_len >= 4U) {
                uint32_t base = (uint32_t)s->eddc_seg * 256U + (uint32_t)s->i2c_edid_off;
                for (i = 0; i < len_field && i < 16U; i++) {
                    s->rx_fifo[i] = (base + i < s->edid_len) ? s->edid[base + i] : 0U;
                }
                s->i2c_edid_off = (uint8_t)(s->i2c_edid_off + len_field);
                s->rx_len = len_field;
            }
        }
        hw->dp[(SM8550_DP_AHB_OFFSET + DP_REG_INTR_STATUS) / 4U] |= DP_INTR_AUX_XFER_DONE;
    }
    s->tx_len = 0;
}

static uint32_t mock_rd32(void *ctx, A740_DP_MMIO_REGION reg, uint32_t off)
{
    MOCK_HW *hw = (MOCK_HW *)ctx;
    switch (reg) {
    case A740_DP_MMIO_DISPCC:
        assert(off < MOCK_DISPCC_SIZE && (off & 3U) == 0U);
        return hw->dispcc[off / 4U];

    case A740_DP_MMIO_QMP:
        assert(off < MOCK_QMP_SIZE && (off & 3U) == 0U);
        if (off == QMP_V3_DP_SERDES_BASE + QSERDES_V6_COM_C_READY_STATUS) {
            return hw->qmp_fail_c_ready ? 0U : 0x01U;
        }
        if (off == QMP_V3_DP_SERDES_BASE + QSERDES_V6_COM_CMN_STATUS) {
            return hw->qmp_fail_c_ready ? 0U : 0x03U;
        }
        if (off == QMP_V3_DP_PHY_BASE + QSERDES_V6_DP_PHY_STATUS) {
            return hw->qmp_fail_phy_ready ? 0U : 0x03U; /* C_READY | PHY_READY */
        }
        return hw->qmp[off / 4U];

    case A740_DP_MMIO_DP:
        assert(off < MOCK_DP_SIZE && (off & 3U) == 0U);
        if (off == SM8550_DP_AUX_OFFSET + DP_AUX_DATA) {
            if (!hw->sink.rx_dummy_consumed) {
                hw->sink.rx_dummy_consumed = 1;
                return 0U; /* Hardware dummy prime read */
            }
            uint8_t b = 0;
            if (hw->sink.rx_pos < hw->sink.rx_len) {
                b = hw->sink.rx_fifo[hw->sink.rx_pos++];
            }
            return ((uint32_t)b) << DP_AUX_DATA_OFFSET;
        }
        if (off == SM8550_DP_LINK_OFFSET + DP_LINK_MAINLINK_READY) {
            return DP_MAINLINK_READY_FOR_VIDEO | (0x1FU << DP_MAINLINK_READY_LT_SHIFT);
        }
        return hw->dp[off / 4U];

    case A740_DP_MMIO_MDP:
        assert(off < MOCK_MDP_SIZE && (off & 3U) == 0U);
        if (off == DPU9_INTF0_OFFSET + DPU9_INTF_STATUS && hw->mdp_intf0_busy_polls > 0U &&
            hw->mdp[(DPU9_INTF0_OFFSET + DPU9_INTF_TIMING_ENGINE_EN) / 4U] == 0U) {
            hw->mdp_intf0_busy_polls--;
            if (hw->mdp_intf0_busy_polls == 0U) {
                hw->mdp[off / 4U] = 0U;
            }
        }
        return hw->mdp[off / 4U];
    }
    return 0U;
}

static void mock_wr32(void *ctx, A740_DP_MMIO_REGION reg, uint32_t off, uint32_t val)
{
    MOCK_HW *hw = (MOCK_HW *)ctx;
    switch (reg) {
    case A740_DP_MMIO_DISPCC:
        assert(off < MOCK_DISPCC_SIZE && (off & 3U) == 0U);
        if (off >= DISP_CC_MDSS_DPTX0_PIXEL0_RCGR && off <= DISP_CC_MDSS_DPTX0_PIXEL0_RCGR + 0x10U) {
            /* Hardware invariant: PIXEL0_CBCR must be CLK_OFF before updating PIXEL0_RCGR! */
            assert((hw->dispcc[DISP_CC_MDSS_DPTX0_PIXEL0_CBCR / 4U] & 0x80000000U) != 0U);
        }
        if (off >= DISP_CC_MDSS_DPTX0_LINK_RCGR && off <= DISP_CC_MDSS_DPTX0_LINK_RCGR + 0x04U) {
            /* Hardware invariant: LINK_CBCR must be CLK_OFF before updating LINK_RCGR! */
            assert((hw->dispcc[DISP_CC_MDSS_DPTX0_LINK_CBCR / 4U] & 0x80000000U) != 0U);
        }
        if (off == DISP_CC_MDSS_DPTX0_AUX_RCGR || off == DISP_CC_MDSS_DPTX0_LINK_RCGR ||
            off == DISP_CC_MDSS_DPTX0_PIXEL0_RCGR) {
            hw->dispcc[off / 4U] = val & ~0x00000001U; /* CMD_UPDATE self-clears */
        } else if (off == DISP_CC_MDSS_DPTX0_AUX_CBCR || off == DISP_CC_MDSS_DPTX0_LINK_CBCR ||
                   off == DISP_CC_MDSS_DPTX0_LINK_INTF_CBCR || off == DISP_CC_MDSS_DPTX0_CRYPTO_CBCR ||
                   off == DISP_CC_MDSS_DPTX0_PIXEL0_CBCR) {
            hw->dispcc[off / 4U] = (val & 1U) ? (val & ~0x80000000U) : ((val & ~1U) | 0x80000000U);
        } else {
            hw->dispcc[off / 4U] = val;
        }
        break;

    case A740_DP_MMIO_QMP:
        assert(off < MOCK_QMP_SIZE && (off & 3U) == 0U);
        hw->qmp[off / 4U] = val;
        if (off == QMP_V3_DP_PHY_BASE + QSERDES_DP_PHY_CFG && hw->qmp_phy_cfg_cnt < 16U) {
            hw->qmp_phy_cfg_seq[hw->qmp_phy_cfg_cnt++] = val;
        }
        break;

    case A740_DP_MMIO_DP:
        assert(off < MOCK_DP_SIZE && (off & 3U) == 0U);
        if (off == SM8550_DP_AUX_OFFSET + DP_AUX_DATA) {
            if (val & DP_AUX_DATA_INDEX_WRITE) {
                if (val & DP_AUX_DATA_READ) {
                    hw->sink.rx_pos = 0;
                    hw->sink.rx_dummy_consumed = 0;
                } else {
                    hw->sink.tx_len = 0;
                }
            }
            if ((val & DP_AUX_DATA_READ) == 0U && hw->sink.tx_len < sizeof(hw->sink.tx_fifo)) {
                hw->sink.tx_fifo[hw->sink.tx_len++] = (uint8_t)((val >> DP_AUX_DATA_OFFSET) & 0xFFU);
            }
            hw->dp[off / 4U] = val;
        } else if (off == SM8550_DP_AUX_OFFSET + DP_AUX_TRANS_CTRL) {
            hw->dp[off / 4U] = val;
            if (val & DP_AUX_TRANS_CTRL_GO) {
                mock_sink_exec_aux(hw, val);
            }
        } else if (off == SM8550_DP_AHB_OFFSET + DP_REG_INTR_STATUS) {
            /* ACK bits are (status_bit << 1) */
            uint32_t cleared = (val >> 1) & DP_INTR_AUX_ALL;
            hw->dp[off / 4U] &= ~cleared;
        } else {
            hw->dp[off / 4U] = val;
        }
        break;

    case A740_DP_MMIO_MDP:
        assert(off < MOCK_MDP_SIZE && (off & 3U) == 0U);
        /* Detect ANY accidental write to Target 0's exclusive DPU blocks:
         * VIG0 (0x4000..0x5FFF), VIG1 (0x6000..0x7FFF), CTL0 (0x15000..0x15FFF),
         * INTF1 (0x35000..0x35FFF), INTF2 (0x36000..0x36FFF),
         * LM0 (0x44000..0x44FFF), LM1 (0x45000..0x45FFF) */
        if ((off >= 0x04000U && off < 0x08000U) ||
            (off >= 0x15000U && off < 0x16000U) ||
            (off >= 0x35000U && off < 0x37000U) ||
            (off >= 0x44000U && off < 0x46000U)) {
            hw->mdp_target0_writes++;
        }
        if (off == DPU9_INTF0_OFFSET + DPU9_INTF_TIMING_ENGINE_EN) {
            hw->mdp[off / 4U] = val;
            if ((val & 1U) != 0U) {
                hw->mdp[(DPU9_INTF0_OFFSET + DPU9_INTF_STATUS) / 4U] = 1U;
                hw->mdp_intf0_busy_polls = 3U; /* simulate double-buffered VSync stop delay */
            }
        } else if (off == DPU9_CTL2_OFFSET + DPU9_CTL_SW_RESET && (val & 1U) != 0U) {
            /* Hardware invariant: INTF_STATUS bit 0 must be 0 BEFORE CTL_2 SW_RESET! */
            assert((hw->mdp[(DPU9_INTF0_OFFSET + DPU9_INTF_STATUS) / 4U] & 1U) == 0U);
            hw->mdp_ctl2_sw_resets++;
            hw->mdp[off / 4U] = 0U; /* self-clears */
        } else {
            if ((off == DPU9_CTL2_OFFSET + DPU9_CTL_INTF_ACTIVE ||
                 off == DPU9_CTL2_OFFSET + DPU9_CTL_LAYER_LM2) && val == 0U) {
                assert((hw->mdp[(DPU9_INTF0_OFFSET + DPU9_INTF_STATUS) / 4U] & 1U) == 0U);
            }
            hw->mdp[off / 4U] = val;
        }
        break;
    }
}

static int mock_i2c_read(void *ctx, uint8_t addr, uint8_t reg, uint8_t *out_val)
{
    MOCK_HW *hw = (MOCK_HW *)ctx;
    if (hw->i2c_fail) return -1;
    if (hw->i2c_op_cnt < 64U) {
        hw->i2c_ops[hw->i2c_op_cnt++] = (MOCK_I2C_OP){ addr, reg, hw->ps5169_regs[reg], 0U };
    }
    *out_val = hw->ps5169_regs[reg];
    return 0;
}

static int mock_i2c_write(void *ctx, uint8_t addr, uint8_t reg, uint8_t val)
{
    MOCK_HW *hw = (MOCK_HW *)ctx;
    if (hw->i2c_fail) return -1;
    hw->ps5169_regs[reg] = val;
    if (hw->i2c_op_cnt < 64U) {
        hw->i2c_ops[hw->i2c_op_cnt++] = (MOCK_I2C_OP){ addr, reg, val, 1U };
    }
    return 0;
}

static void mock_udelay(void *ctx, uint32_t us)
{
    MOCK_HW *hw = (MOCK_HW *)ctx;
    (void)us;
    hw->udelay_calls++;
}

static void mock_hw_init(MOCK_HW *hw, A740_DP_HW_IO *io)
{
    memset(hw, 0, sizeof(*hw));
    /* MDSS core GDSCR PWR_ON=1, AHB CLK_OFF=0 */
    hw->dispcc[DISP_CC_MDSS_CORE_GDSCR / 4U] = 0x80000000U;
    hw->dispcc[DISP_CC_MDSS_AHB_CBCR / 4U] = 0x00000001U;
    /* All DP0 clocks initially CLK_OFF=1 */
    hw->dispcc[DISP_CC_MDSS_DPTX0_AUX_CBCR / 4U] = 0x80000000U;
    hw->dispcc[DISP_CC_MDSS_DPTX0_LINK_CBCR / 4U] = 0x80000000U;
    hw->dispcc[DISP_CC_MDSS_DPTX0_LINK_INTF_CBCR / 4U] = 0x80000000U;
    hw->dispcc[DISP_CC_MDSS_DPTX0_CRYPTO_CBCR / 4U] = 0x80000000U;
    hw->dispcc[DISP_CC_MDSS_DPTX0_PIXEL0_CBCR / 4U] = 0x80000000U;
    /* Pre-populate Target 0 DSI INTF_1 & INTF_2 bits in DISP_INTF_SEL */
    hw->mdp[DPU9_MDP_DISP_INTF_SEL / 4U] = (0x01U << 8) | (0x01U << 16);

    io->ctx = hw;
    io->rd32 = mock_rd32;
    io->wr32 = mock_wr32;
    io->i2c_read = mock_i2c_read;
    io->i2c_write = mock_i2c_write;
    io->udelay = mock_udelay;
}

/* ============================================================================
 * Test 1: Alt-Mode IPC 32-bit Packed Encode/Decode Contract
 * ========================================================================== */
static void test_altmode_ipc_contract(void)
{
    A740_DP_ALTMODE_EVENT ev, out;
    uint32_t packed;

    memset(&ev, 0, sizeof(ev));
    ev.port_idx = 0U;
    ev.orientation = A740_DP_ORIENT_REVERSE;
    ev.mux_ctrl = A740_DP_MUX_DP_4LN;
    ev.dp_pin_assignment = A740_DP_IPC_PIN_C_4LANE;
    ev.hpd_state = 1U;
    ev.hpd_irq = 1U;
    ev.magic = A740_DP_ALTMODE_MAGIC;

    packed = a740_dp_altmode_pack(&ev);
    assert((packed >> 24) == A740_DP_ALTMODE_MAGIC);
    assert((packed & 0xFU) == 0U);
    assert(((packed >> 4) & 3U) == A740_DP_ORIENT_REVERSE);
    assert(((packed >> 6) & 0xFU) == A740_DP_MUX_DP_4LN);
    assert(((packed >> 10) & 0x3FU) == A740_DP_IPC_PIN_C_4LANE);
    assert(((packed >> 16) & 1U) == 1U);
    assert(((packed >> 17) & 1U) == 1U);

    assert(a740_dp_altmode_unpack(packed, &out) == 0);
    assert(out.port_idx == ev.port_idx);
    assert(out.orientation == ev.orientation);
    assert(out.mux_ctrl == ev.mux_ctrl);
    assert(out.dp_pin_assignment == ev.dp_pin_assignment);
    assert(out.hpd_state == 1U);
    assert(out.hpd_irq == 1U);
    assert(a740_dp_altmode_to_pin(&out) == A740_DP_PIN_C_4LANE);

    /* Pin D -> 2-lane */
    ev.mux_ctrl = A740_DP_MUX_USB3_DP_2LN;
    ev.dp_pin_assignment = A740_DP_IPC_PIN_D_2LANE;
    ev.hpd_irq = 0U;
    packed = a740_dp_altmode_pack(&ev);
    assert(a740_dp_altmode_unpack(packed, &out) == 0);
    assert(a740_dp_altmode_to_pin(&out) == A740_DP_PIN_D_2LANE);

    /* USB-only -> A740_DP_PIN_NONE */
    ev.mux_ctrl = A740_DP_MUX_USB3_ONLY;
    ev.dp_pin_assignment = A740_DP_IPC_PIN_NONE;
    ev.hpd_state = 0U;
    packed = a740_dp_altmode_pack(&ev);
    assert(a740_dp_altmode_unpack(packed, &out) == 0);
    assert(a740_dp_altmode_to_pin(&out) == A740_DP_PIN_NONE);

    /* Invalid magic rejected */
    assert(a740_dp_altmode_unpack(0x00010080U, &out) != 0);
    assert(a740_dp_altmode_unpack(0xA5010080U, &out) != 0);
    assert(a740_dp_altmode_unpack(0xFF000000U, &out) != 0);

    printf("[PASS] Test 1: Alt-Mode IPC 32-bit packed contract\n");
}

/* ============================================================================
 * Test 2: Parade PS5169 Retimer I2C Sequences
 * ========================================================================== */
static void test_ps5169_retimer(void)
{
    MOCK_HW hw;
    A740_DP_HW_IO io;
    struct {
        A740_DP_ORIENTATION orient;
        A740_DP_PIN_ASSIGN  pin;
        uint8_t hpd;
        uint8_t exp_mode;
        uint8_t exp_aux;
        uint8_t exp_hpd;
    } cases[] = {
        { A740_DP_ORIENT_NORMAL,  A740_DP_PIN_NONE,    0U, PS5169_MODE_USB_ONLY_NORM, PS5169_AUX_DISABLE_NON_DP, PS5169_HPD_PLUG_LOW  },
        { A740_DP_ORIENT_REVERSE, A740_DP_PIN_NONE,    0U, PS5169_MODE_USB_ONLY_FLIP, PS5169_AUX_DISABLE_NON_DP, PS5169_HPD_PLUG_LOW  },
        { A740_DP_ORIENT_NORMAL,  A740_DP_PIN_C_4LANE, 1U, PS5169_MODE_DP_4LANE_NORM, PS5169_AUX_ENABLE_DP,      PS5169_HPD_PLUG_HIGH },
        { A740_DP_ORIENT_REVERSE, A740_DP_PIN_C_4LANE, 1U, PS5169_MODE_DP_4LANE_FLIP, PS5169_AUX_ENABLE_DP,      PS5169_HPD_PLUG_HIGH },
        { A740_DP_ORIENT_NORMAL,  A740_DP_PIN_D_2LANE, 1U, PS5169_MODE_DP_2LANE_NORM, PS5169_AUX_ENABLE_DP,      PS5169_HPD_PLUG_HIGH },
        { A740_DP_ORIENT_REVERSE, A740_DP_PIN_D_2LANE, 0U, PS5169_MODE_DP_2LANE_FLIP, PS5169_AUX_ENABLE_DP,      PS5169_HPD_PLUG_LOW  },
    };
    size_t i;

    for (i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
        mock_hw_init(&hw, &io);
        assert(a740_ps5169_configure(&io, cases[i].orient, cases[i].pin, cases[i].hpd) == 0);
        assert(hw.i2c_op_cnt == 3U);
        assert(hw.i2c_ops[0].addr == SHENG_PS5169_I2C_ADDR && hw.i2c_ops[0].reg == PS5169_REG_USB_MODE &&
               hw.i2c_ops[0].val == cases[i].exp_mode && hw.i2c_ops[0].is_write == 1U);
        assert(hw.i2c_ops[1].addr == SHENG_PS5169_I2C_ADDR && hw.i2c_ops[1].reg == PS5169_REG_AUX_ENABLE &&
               hw.i2c_ops[1].val == cases[i].exp_aux && hw.i2c_ops[1].is_write == 1U);
        assert(hw.i2c_ops[2].addr == SHENG_PS5169_I2C_ADDR && hw.i2c_ops[2].reg == PS5169_REG_HPD_PLUG &&
               hw.i2c_ops[2].val == cases[i].exp_hpd && hw.i2c_ops[2].is_write == 1U);
    }

    mock_hw_init(&hw, &io);
    hw.i2c_fail = 1;
    assert(a740_ps5169_configure(&io, A740_DP_ORIENT_NORMAL, A740_DP_PIN_C_4LANE, 1U) != 0);

    printf("[PASS] Test 2: Parade PS5169 Retimer I2C write sequences (6 modes + error path)\n");
}

/* ============================================================================
 * Test 3: QMP Combo DP PHY v6 Init, Orientation, All 4 Rates, Swing/Pre-Emph
 * ========================================================================== */
static void test_qmp_combo_dp_phy_v6(void)
{
    MOCK_HW hw;
    A740_DP_HW_IO io;
    static const struct {
        uint8_t  rate_code;
        uint32_t exp_vco_div;
        uint32_t exp_dec_start;
        uint32_t exp_hsclk_sel;
    } rates[4] = {
        { DP_LINK_RATE_RBR,  1U, 0x34U, 0x05U },
        { DP_LINK_RATE_HBR,  1U, 0x34U, 0x03U },
        { DP_LINK_RATE_HBR2, 2U, 0x46U, 0x01U },
        { DP_LINK_RATE_HBR3, 0U, 0x34U, 0x00U },
    };
    uint32_t i;

    for (i = 0; i < 4U; i++) {
        mock_hw_init(&hw, &io);
        assert(a740_qmp_dp_com_init(&io, A740_DP_ORIENT_NORMAL, A740_DP_PIN_C_4LANE) == 0);
        assert(hw.qmp[QPHY_V3_DP_COM_PHY_MODE_CTRL / 4U] == QMP_DP_COM_DP_MODE);
        assert(hw.qmp[QPHY_V3_DP_COM_SW_RESET / 4U] == 0x00U);

        a740_qmp_v4_dp_aux_init(&io);
        assert(hw.qmp[(QMP_V3_DP_PHY_BASE + QSERDES_DP_PHY_PD_CTL) / 4U] == 0x67U);
        assert(hw.qmp[(QMP_V3_DP_SERDES_BASE + QSERDES_V6_COM_PLL_BIAS_EN_CLK_BUFLR_EN) / 4U] == 0x17U);
        assert(hw.qmp[(QMP_V3_DP_PHY_BASE + QSERDES_V4_DP_PHY_AUX_INT_MASK) / 4U] == 0x1FU);

        assert(a740_qmp_v6_dp_power_on(&io, A740_DP_ORIENT_NORMAL, 4U, rates[i].rate_code, 1U, 2U) == 0);
        assert(hw.qmp[(QMP_V3_DP_PHY_BASE + QSERDES_DP_PHY_PD_CTL) / 4U] == 0x7DU);
        assert(hw.qmp[(QMP_V3_DP_PHY_BASE + QSERDES_V6_DP_PHY_VCO_DIV) / 4U] == rates[i].exp_vco_div);
        assert(hw.qmp[(QMP_V3_DP_SERDES_BASE + QSERDES_V6_COM_DEC_START_MODE0) / 4U] == rates[i].exp_dec_start);
        assert(hw.qmp[(QMP_V3_DP_SERDES_BASE + QSERDES_V6_COM_HSCLK_SEL_1) / 4U] == rates[i].exp_hsclk_sel);

        /* Normal orientation -> 0x5C, 4 lanes -> TXA & TXB both active (0x3F / 0x10) */
        assert(hw.qmp[(QMP_V3_DP_PHY_BASE + QSERDES_DP_PHY_MODE) / 4U] == 0x5CU);
        assert(hw.qmp[(QMP_V3_DP_TXA_BASE + QSERDES_V6_TX_TRANSCEIVER_BIAS_EN) / 4U] == 0x3FU);
        assert(hw.qmp[(QMP_V3_DP_TXB_BASE + QSERDES_V6_TX_TRANSCEIVER_BIAS_EN) / 4U] == 0x3FU);
        assert(hw.qmp[(QMP_V3_DP_TXA_BASE + QSERDES_V6_TX_HIGHZ_DRVR_EN) / 4U] == 0x10U);
        assert(hw.qmp[(QMP_V3_DP_TXB_BASE + QSERDES_V6_TX_HIGHZ_DRVR_EN) / 4U] == 0x10U);

        /* Exact QMP v4/v6 DP_PHY_CFG sequence: 0x01, 0x05, 0x01, 0x09, 0x19, 0x18, 0x19 */
        assert(hw.qmp_phy_cfg_cnt == 7U);
        assert(hw.qmp_phy_cfg_seq[0] == 0x01U);
        assert(hw.qmp_phy_cfg_seq[1] == 0x05U);
        assert(hw.qmp_phy_cfg_seq[2] == 0x01U);
        assert(hw.qmp_phy_cfg_seq[3] == 0x09U);
        assert(hw.qmp_phy_cfg_seq[4] == 0x19U);
        assert(hw.qmp_phy_cfg_seq[5] == 0x18U);
        assert(hw.qmp_phy_cfg_seq[6] == 0x19U);

        /* Swing=1, Pre-emph=2 table lookup (OR'd with DP_PHY_TXn_MUX_EN 0x20) */
        if (rates[i].rate_code <= DP_LINK_RATE_HBR) {
            assert(hw.qmp[(QMP_V3_DP_TXA_BASE + QSERDES_V6_TX_TX_DRV_LVL) / 4U] == 0x3FU);
            assert(hw.qmp[(QMP_V3_DP_TXA_BASE + QSERDES_V6_TX_TX_EMP_POST1_LVL) / 4U] == 0x35U);
        } else {
            assert(hw.qmp[(QMP_V3_DP_TXA_BASE + QSERDES_V6_TX_TX_DRV_LVL) / 4U] == 0x3FU);
            assert(hw.qmp[(QMP_V3_DP_TXA_BASE + QSERDES_V6_TX_TX_EMP_POST1_LVL) / 4U] == 0x36U);
        }
    }

    /* Reverse orientation, 2 lanes -> DP_PHY_MODE=0x4C, TXA enabled (0x3F), TXB disabled (0x15) */
    mock_hw_init(&hw, &io);
    assert(a740_qmp_v6_dp_power_on(&io, A740_DP_ORIENT_REVERSE, 2U, DP_LINK_RATE_HBR2, 0U, 0U) == 0);
    assert(hw.qmp[(QMP_V3_DP_PHY_BASE + QSERDES_DP_PHY_MODE) / 4U] == 0x4CU);
    assert(hw.qmp[(QMP_V3_DP_TXA_BASE + QSERDES_V6_TX_TRANSCEIVER_BIAS_EN) / 4U] == 0x3FU);
    assert(hw.qmp[(QMP_V3_DP_TXB_BASE + QSERDES_V6_TX_TRANSCEIVER_BIAS_EN) / 4U] == 0x15U);

    /* Normal orientation, 2 lanes -> DP_PHY_MODE=0x5C, TXA disabled (0x15), TXB enabled (0x3F) */
    mock_hw_init(&hw, &io);
    assert(a740_qmp_v6_dp_power_on(&io, A740_DP_ORIENT_NORMAL, 2U, DP_LINK_RATE_HBR2, 0U, 0U) == 0);
    assert(hw.qmp[(QMP_V3_DP_PHY_BASE + QSERDES_DP_PHY_MODE) / 4U] == 0x5CU);
    assert(hw.qmp[(QMP_V3_DP_TXA_BASE + QSERDES_V6_TX_TRANSCEIVER_BIAS_EN) / 4U] == 0x15U);
    assert(hw.qmp[(QMP_V3_DP_TXB_BASE + QSERDES_V6_TX_TRANSCEIVER_BIAS_EN) / 4U] == 0x3FU);

    /* Timeout errors when C_READY / PHY_READY stuck at 0 */
    mock_hw_init(&hw, &io);
    hw.qmp_fail_c_ready = 1;
    assert(a740_qmp_v6_dp_power_on(&io, A740_DP_ORIENT_NORMAL, 4U, DP_LINK_RATE_HBR2, 0U, 0U) != 0);

    mock_hw_init(&hw, &io);
    hw.qmp_fail_phy_ready = 1;
    assert(a740_qmp_v6_dp_power_on(&io, A740_DP_ORIENT_NORMAL, 4U, DP_LINK_RATE_HBR2, 0U, 0U) != 0);

    /* Power off */
    mock_hw_init(&hw, &io);
    a740_qmp_dp_power_off(&io);
    assert(hw.qmp[(QMP_V3_DP_PHY_BASE + QSERDES_DP_PHY_PD_CTL) / 4U] == DP_PHY_PD_CTL_PSR_PWRDN);

    printf("[PASS] Test 3: QMP Combo DP PHY v6 (4 rates, orientation, lanes, swing/pre-emph, polls)\n");
}

/* ============================================================================
 * Test 4: DISP_CC DP0 Clocks & Exact 16-bit M/N/D Pixel Clock Math
 * ========================================================================== */
static void test_dispcc_dp0_clocks(void)
{
    MOCK_HW hw;
    A740_DP_HW_IO io;
    A740_DP_MND_RESULT mnd;

    /* Verify MDSS safety gate rejects when GDSCR PWR_ON == 0 or AHB CLK_OFF == 1 */
    mock_hw_init(&hw, &io);
    hw.dispcc[DISP_CC_MDSS_CORE_GDSCR / 4U] = 0U;
    assert(!a740_dispcc_mdss_ready(&io));
    assert(a740_dispcc_enable_aux_clk(&io) != 0);

    mock_hw_init(&hw, &io);
    hw.dispcc[DISP_CC_MDSS_AHB_CBCR / 4U] = 0x80000000U;
    assert(!a740_dispcc_mdss_ready(&io));
    assert(a740_dispcc_enable_aux_clk(&io) != 0);

    /* Verify AUX_CBCR is 0x8058 (NOT old typo 0x805C!) */
    assert(DISP_CC_MDSS_DPTX0_AUX_CBCR == 0x8058U);
    mock_hw_init(&hw, &io);
    assert(a740_dispcc_enable_aux_clk(&io) == 0);
    assert((hw.dispcc[0x8058U / 4U] & 0x80000000U) == 0U);
    assert((hw.dispcc[0x8058U / 4U] & 1U) == 1U);
    assert(hw.dispcc[0x805CU / 4U] == 0U);

    /* Link clocks: LINK_RCGR=0x8170 src_sel=1, LINK_CBCR=0x8040, LINK_INTF_CBCR=0x8048 */
    assert(a740_dispcc_enable_link_clks(&io) == 0);
    assert(((hw.dispcc[(DISP_CC_MDSS_DPTX0_LINK_RCGR + 4U) / 4U] >> 8) & 7U) == 1U);
    assert((hw.dispcc[DISP_CC_MDSS_DPTX0_LINK_CBCR / 4U] & 0x80000000U) == 0U);
    assert((hw.dispcc[DISP_CC_MDSS_DPTX0_LINK_INTF_CBCR / 4U] & 0x80000000U) == 0U);

    /* Exact M/N/D verification for 1080p60 (148.5 MHz), 1440p60 (241.5 MHz), 4K60 (594.0 MHz) */
    struct {
        const char *name;
        uint8_t  rate_code;
        uint32_t pixel_clk_khz;
    } modes[3] = {
        { "1080p60", DP_LINK_RATE_HBR2, 148500U },
        { "1440p60", DP_LINK_RATE_HBR2, 241500U },
        { "4K60",    DP_LINK_RATE_HBR3, 594000U },
    };
    uint32_t i;
    for (i = 0; i < 3U; i++) {
        uint32_t vco_div = a740_dp_vco_div_clk_khz(modes[i].rate_code);
        assert(a740_dp_calc_pixel_mnd(vco_div, modes[i].pixel_clk_khz, &mnd) == 0);
        assert(mnd.n > 0U && mnd.m <= mnd.n);
        uint32_t hid = mnd.cfg & 0x1FU;
        /* Qualcomm RCG2: hid=0 -> div 1, hid>=1 -> div (hid+1)/2 */
        uint64_t recon_khz = (hid == 0U)
            ? (((uint64_t)vco_div * (uint64_t)mnd.m) / (uint64_t)mnd.n)
            : (((uint64_t)vco_div * 2ULL * (uint64_t)mnd.m) / ((uint64_t)(hid + 1U) * (uint64_t)mnd.n));
        uint64_t diff = (recon_khz > modes[i].pixel_clk_khz)
                      ? (recon_khz - modes[i].pixel_clk_khz)
                      : (modes[i].pixel_clk_khz - recon_khz);
        assert(diff <= 5U);

        assert(a740_dispcc_enable_pixel0_clk(&io, modes[i].rate_code, modes[i].pixel_clk_khz) == 0);
        assert((hw.dispcc[DISP_CC_MDSS_DPTX0_PIXEL0_CBCR / 4U] & 0x80000000U) == 0U);
        assert(((hw.dispcc[(DISP_CC_MDSS_DPTX0_PIXEL0_RCGR + 4U) / 4U] >> 8) & 7U) == 2U); /* src_sel=2 */
        assert(hw.dispcc[(DISP_CC_MDSS_DPTX0_PIXEL0_RCGR + 8U) / 4U] == mnd.m);
        assert(hw.dispcc[(DISP_CC_MDSS_DPTX0_PIXEL0_RCGR + 12U) / 4U] == mnd.n_reg);
        assert(hw.dispcc[(DISP_CC_MDSS_DPTX0_PIXEL0_RCGR + 16U) / 4U] == mnd.d_reg);
        printf("  [OK] %s: vco_div=%u kHz -> M=%u N=%u hid=%u -> recon=%llu kHz (target=%u kHz)\n",
               modes[i].name, vco_div, mnd.m, mnd.n, hid,
               (unsigned long long)recon_khz, modes[i].pixel_clk_khz);
    }

    a740_dispcc_disable_dp_clks(&io, 1U);
    assert((hw.dispcc[DISP_CC_MDSS_DPTX0_PIXEL0_CBCR / 4U] & 0x80000000U) != 0U);
    assert((hw.dispcc[DISP_CC_MDSS_DPTX0_LINK_CBCR / 4U] & 0x80000000U) != 0U);
    assert((hw.dispcc[DISP_CC_MDSS_DPTX0_AUX_CBCR / 4U] & 0x80000000U) != 0U);

    printf("[PASS] Test 4: DISP_CC DP0 clocks (AUX=0x8058, LINK, PIXEL0 M/N/D)\n");
}

/* ============================================================================
 * Test 5: Full Mock DP 1.4 Sink AUX, EDID, Link Training, Fallback, MSA/TU, Teardown
 * ========================================================================== */
static void test_dp_sink_training_and_video(void)
{
    MOCK_HW hw;
    A740_DP_HW_IO io;
    A740_DP_STATE st;
    A740_DP_TU_RESULT tu;
    uint32_t edid_len = 0;

    /* Scenario A: Full HBR3 + TPS4 link training with DEFER retry & CR swing step-up */
    mock_hw_init(&hw, &io);
    mock_sink_init(&hw.sink, DP_LINK_RATE_HBR3, 4U, 1, 1);
    hw.sink.defer_budget = 2U;        /* First 2 AUX ops return DEFER */
    hw.sink.cr_polls_before_lock = 2U;/* Sink requests swing=1 then swing=2/pre=1 before CR locks */
    hw.sink.eq_polls_before_lock = 1U;

    memset(&st, 0, sizeof(st));
    st.orientation = A740_DP_ORIENT_NORMAL;
    st.pin_assign  = A740_DP_PIN_C_4LANE;

    assert(a740_ps5169_configure(&io, st.orientation, st.pin_assign, 1U) == 0);
    assert(a740_dispcc_enable_aux_clk(&io) == 0);
    assert(a740_qmp_dp_com_init(&io, st.orientation, st.pin_assign) == 0);
    a740_qmp_v4_dp_aux_init(&io);
    a740_dp_aux_init_hw(&io);

    /* DPCD read (with DEFER retries) */
    assert(a740_dp_dpcd_read(&io, DPCD_REV, st.dpcd_raw, 16U) == 0);
    assert(hw.sink.defer_budget == 0U);
    assert(a740_dp_parse_dpcd_caps(st.dpcd_raw, &st.caps) == 0);
    assert(st.caps.dpcd_rev == 0x14U);
    assert(st.caps.max_link_rate == DP_LINK_RATE_HBR3);
    assert(st.caps.max_lane_count == 4U);
    assert(st.caps.tps3_supported == 1U);
    assert(st.caps.tps4_supported == 1U);

    /* SET_POWER = D0 */
    {
        uint8_t d0 = DP_SET_POWER_D0;
        assert(a740_dp_dpcd_write(&io, DPCD_SET_POWER, &d0, 1U) == 0);
        assert(hw.sink.dpcd[DPCD_SET_POWER] == DP_SET_POWER_D0);
    }

    /* 256-byte EDID + CTA-861 audio read over I2C-over-AUX */
    assert(a740_dp_edid_read(&io, st.edid, sizeof(st.edid), &edid_len) == 0);
    assert(edid_len == 256U);
    assert(memcmp(st.edid, hw.sink.edid, 256U) == 0);
    assert(a740_dp_parse_edid_preferred(st.edid, edid_len, &st.active_timing) == 0);
    assert(st.active_timing.h_active == 2560U && st.active_timing.v_active == 1440U);
    assert(st.active_timing.pixel_clk_khz == 241500U);
    assert(a740_dp_parse_edid_audio(st.edid, edid_len, &st.audio_caps) == 0);
    assert(st.audio_caps.basic_audio == 1U && st.audio_caps.sad_count == 1U);

    /* Train Link (expects HBR3, 4 lanes, TPS4, swing stepped up to 2, pre=1!) */
    assert(a740_dp_ctrl_train_link(&io, &st, 4U) == 0);
    assert(st.link_trained == 1U);
    assert(st.active_link_rate == DP_LINK_RATE_HBR3);
    assert(st.active_lanes == 4U);
    assert(st.v_level == 2U);
    assert(st.p_level == 1U);
    assert(hw.sink.seen_tps4 == 1U);
    assert(hw.sink.dpcd[DPCD_TRAINING_PATTERN_SET] == DP_TRAINING_PATTERN_DISABLE);
    assert(hw.dp[(SM8550_DP_LINK_OFFSET + DP_LINK_STATE_CTRL) / 4U] == 0U);

    /* Start video stream (MSA + TU + PIXEL0 clock + Mainlink enable) */
    assert(a740_dp_ctrl_on_stream(&io, &st, &st.active_timing) == 0);
    assert(st.stream_active == 1U);
    assert(hw.dp[(SM8550_DP_LINK_OFFSET + DP_LINK_ACTIVE_HOR_VER) / 4U] == ((1440U << 16) | 2560U));
    assert(hw.dp[(SM8550_DP_LINK_OFFSET + DP_LINK_TOTAL_HOR_VER) / 4U] == ((1481U << 16) | 2720U));
    assert(hw.dp[(SM8550_DP_LINK_OFFSET + DP_LINK_START_HOR_VER_SYNC) / 4U] == ((38U << 16) | 112U));
    assert((hw.dp[(SM8550_DP_LINK_OFFSET + DP_LINK_MAINLINK_CTRL) / 4U] & DP_MAINLINK_CTRL_ENABLE) != 0U);
    {
        uint32_t mvid = hw.dp[(SM8550_DP_LINK_OFFSET + DP_LINK_SOFTWARE_MVID) / 4U];
        uint32_t nvid = hw.dp[(SM8550_DP_LINK_OFFSET + DP_LINK_SOFTWARE_NVID) / 4U];
        assert(mvid > 0U && nvid > 0U);
        /* Exact DP 1.4 MSA ratio: MVID / NVID == pixel_clk / link_sym_clk */
        assert((uint64_t)mvid * 810000ULL == (uint64_t)nvid * 241500ULL);
    }
    {
        uint32_t tu_m1 = hw.dp[(SM8550_DP_LINK_OFFSET + DP_LINK_TU) / 4U] & 0x7FU;
        uint32_t vb = hw.dp[(SM8550_DP_LINK_OFFSET + DP_LINK_VALID_BOUNDARY) / 4U] & 0xFFFFU;
        assert(tu_m1 >= 31U && tu_m1 <= 63U);
        assert(vb > 0U && vb <= (tu_m1 + 1U));
    }
    printf("  [OK] 1440p60 HBR3/4ln: MVID=0x%x NVID=0x%x TU=0x%x VB=0x%x\n",
           hw.dp[(SM8550_DP_LINK_OFFSET + DP_LINK_SOFTWARE_MVID) / 4U],
           hw.dp[(SM8550_DP_LINK_OFFSET + DP_LINK_SOFTWARE_NVID) / 4U],
           hw.dp[(SM8550_DP_LINK_OFFSET + DP_LINK_TU) / 4U],
           hw.dp[(SM8550_DP_LINK_OFFSET + DP_LINK_VALID_BOUNDARY) / 4U]);

    /* Verify TU math for 1080p60/HBR2/4ln, 1440p60/HBR2/4ln, 4K60/HBR3/4ln */
    a740_dp_calc_tu_parameters(540000U, 148500U, 1920U, 280U, 4U, 24U, &tu);
    assert(tu.valid_boundary_link > 0U && tu.valid_boundary_link <= 64U);
    printf("  [OK] 1080p60 HBR2/4ln TU: valid=%u/64 delay=%u\n", tu.valid_boundary_link, tu.delay_start_link);

    a740_dp_calc_tu_parameters(540000U, 241500U, 2560U, 160U, 4U, 24U, &tu);
    assert(tu.valid_boundary_link > 0U && tu.valid_boundary_link <= 64U);
    printf("  [OK] 1440p60 HBR2/4ln TU: valid=%u/64 delay=%u\n", tu.valid_boundary_link, tu.delay_start_link);

    a740_dp_calc_tu_parameters(810000U, 594000U, 3840U, 560U, 4U, 24U, &tu);
    assert(tu.valid_boundary_link > 0U && tu.valid_boundary_link <= 64U);
    printf("  [OK] 4K60    HBR3/4ln TU: valid=%u/64 delay=%u\n", tu.valid_boundary_link, tu.delay_start_link);

    /* Scenario B: Automatic Rate Fallback (HBR3 EQ fails -> falls back to HBR2 + TPS3) */
    mock_hw_init(&hw, &io);
    mock_sink_init(&hw.sink, DP_LINK_RATE_HBR3, 4U, 1 /* TPS3 */, 0 /* no TPS4 */);
    hw.sink.fail_eq_rate_code = DP_LINK_RATE_HBR3;
    hw.sink.cr_polls_before_lock = 1U;
    hw.sink.eq_polls_before_lock = 1U;

    memset(&st, 0, sizeof(st));
    st.orientation = A740_DP_ORIENT_REVERSE;
    st.pin_assign  = A740_DP_PIN_C_4LANE;
    assert(a740_dispcc_enable_aux_clk(&io) == 0);
    assert(a740_qmp_dp_com_init(&io, st.orientation, st.pin_assign) == 0);
    a740_qmp_v4_dp_aux_init(&io);
    a740_dp_aux_init_hw(&io);
    assert(a740_dp_dpcd_read(&io, DPCD_REV, st.dpcd_raw, 16U) == 0);
    assert(a740_dp_parse_dpcd_caps(st.dpcd_raw, &st.caps) == 0);

    assert(a740_dp_ctrl_train_link(&io, &st, 4U) == 0);
    assert(st.link_trained == 1U);
    assert(st.active_link_rate == DP_LINK_RATE_HBR2); /* Fell back from HBR3 -> HBR2! */
    assert(st.active_lanes == 4U);
    assert(hw.sink.seen_tps3 == 1U);
    assert(hw.qmp[(QMP_V3_DP_PHY_BASE + QSERDES_DP_PHY_MODE) / 4U] == 0x4CU); /* Reverse */

    /* Scenario C: Clean Disconnect Teardown */
    a740_dp_ctrl_teardown(&io, &st);
    assert(a740_ps5169_configure(&io, A740_DP_ORIENT_NORMAL, A740_DP_PIN_NONE, 0U) == 0);
    assert(st.link_trained == 0U && st.stream_active == 0U);
    assert((hw.dp[(SM8550_DP_LINK_OFFSET + DP_LINK_MAINLINK_CTRL) / 4U] & DP_MAINLINK_CTRL_ENABLE) == 0U);
    assert((hw.dispcc[DISP_CC_MDSS_DPTX0_PIXEL0_CBCR / 4U] & 0x80000000U) != 0U);
    assert(hw.ps5169_regs[PS5169_REG_USB_MODE] == PS5169_MODE_USB_ONLY_NORM);
    assert(hw.ps5169_regs[PS5169_REG_HPD_PLUG] == PS5169_HPD_PLUG_LOW);

    printf("[PASS] Test 5: DP 1.4 AUX + EDID + CR/EQ Training + HBR3->HBR2 Fallback + MSA/TU + Teardown\n");
}

/* ============================================================================
 * Test 6: DPU 9.0 INTF_0 Pipeline & Target 0 Strict Isolation
 * ========================================================================== */
static void test_dpu9_intf0_pipeline(void)
{
    MOCK_HW hw;
    A740_DP_HW_IO io;
    A740_DP_TIMING t = {
        1920U, 280U, 88U, 44U,
        1080U, 45U,  4U,  5U,
        148500U, 60U, 1U, 1U
    };

    mock_hw_init(&hw, &io);
    assert(a740_dpu9_dp_setup_pipeline(&io, &t, 0xA0000000U, 1920U * 4U) == 0);

    /* ZERO writes to Target 0's exclusive DPU blocks (VIG0/1, LM0/1, INTF1/2, CTL0) */
    assert(hw.mdp_target0_writes == 0U);

    /* Target 0's INTF_1 & INTF_2 bits in DISP_INTF_SEL preserved, INTF_0 set to INTF_DP (0x0A) */
    assert(hw.mdp[DPU9_MDP_DISP_INTF_SEL / 4U] == ((0x01U << 16) | (0x01U << 8) | 0x0AU));
    assert(hw.mdp[DPU9_MDP_DP_PHY_INTF_SEL / 4U] == 0x41U);

    /* Verify VIG2 (0x8000), LM2 (0x46000), INTF_0 (0x34000), CTL_2 (0x17000) registers */
    assert(hw.mdp[(DPU9_SSPP_VIG2_OFFSET + DPU9_SSPP_SRC0_ADDR) / 4U] == 0xA0000000U);
    assert(hw.mdp[(DPU9_SSPP_VIG2_OFFSET + DPU9_SSPP_SRC_YSTRIDE0) / 4U] == 7680U);
    assert(hw.mdp[(DPU9_SSPP_VIG2_OFFSET + DPU9_SSPP_OUT_SIZE) / 4U] == ((1080U << 16) | 1920U));
    assert(hw.mdp[(DPU9_LM2_OFFSET + DPU9_LM_OUT_SIZE) / 4U] == ((1080U << 16) | 1920U));
    assert(hw.mdp[(DPU9_INTF0_OFFSET + DPU9_INTF_HSYNC_CTL) / 4U] == ((2200U << 16) | 44U));
    assert(hw.mdp[(DPU9_INTF0_OFFSET + DPU9_INTF_VSYNC_PERIOD_F0) / 4U] == (1125U * 2200U));
    assert(hw.mdp[(DPU9_INTF0_OFFSET + DPU9_INTF_DISPLAY_HCTL) / 4U] == (((192U + 1920U - 1U) << 16) | 192U));
    assert(hw.mdp[(DPU9_INTF0_OFFSET + DPU9_INTF_TIMING_ENGINE_EN) / 4U] == 1U);
    assert(hw.mdp[(DPU9_CTL2_OFFSET + DPU9_CTL_INTF_ACTIVE) / 4U] == 1U);
    assert(hw.mdp[(DPU9_CTL2_OFFSET + DPU9_CTL_START) / 4U] == 1U);

    /* Verify SW_PIX_EXT (non-zero REQ_PIXELS!) & SM8550 QoS LUT on VIG2 */
    assert(hw.mdp[(DPU9_SSPP_VIG2_OFFSET + DPU9_SSPP_SW_PIX_EXT_C0_REQ_PIXELS) / 4U] == ((1080U << 16) | 1920U));
    assert(hw.mdp[(DPU9_SSPP_VIG2_OFFSET + DPU9_SSPP_SW_PIX_EXT_C1C2_REQ_PIXELS) / 4U] == ((1080U << 16) | 1920U));
    assert(hw.mdp[(DPU9_SSPP_VIG2_OFFSET + DPU9_SSPP_SW_PIX_EXT_C3_REQ_PIXELS) / 4U] == ((1080U << 16) | 1920U));
    assert(hw.mdp[(DPU9_SSPP_VIG2_OFFSET + DPU9_SSPP_DANGER_LUT) / 4U] == 0x0003FFFFU);
    assert(hw.mdp[(DPU9_SSPP_VIG2_OFFSET + DPU9_SSPP_QOS_CTRL) / 4U] == 0x00000001U);
    assert(hw.mdp[(DPU9_MERGE_3D_1_OFFSET + DPU9_MERGE_3D_MODE) / 4U] == 0U); /* single LM */

    /* Flip VIG2 */
    a740_dpu9_dp_flip(&io, 0xA1000000U, 7680U);
    assert(hw.mdp[(DPU9_SSPP_VIG2_OFFSET + DPU9_SSPP_SRC0_ADDR) / 4U] == 0xA1000000U);
    assert(hw.mdp[(DPU9_CTL2_OFFSET + DPU9_CTL_FLUSH) / 4U] == (1U << 2));
    assert(hw.mdp_target0_writes == 0U);

    /* Peripheral flush for post-audio / VBlank SDP updates */
    hw.mdp[(DPU9_CTL2_OFFSET + DPU9_CTL_PERIPH_FLUSH) / 4U] = 0U;
    hw.mdp[(DPU9_CTL2_OFFSET + DPU9_CTL_FLUSH) / 4U] = 0U;
    a740_dpu9_dp_flush_periph(&io);
    assert(hw.mdp[(DPU9_CTL2_OFFSET + DPU9_CTL_PERIPH_FLUSH) / 4U] == 1U);
    assert(hw.mdp[(DPU9_CTL2_OFFSET + DPU9_CTL_FLUSH) / 4U] == (1U << 30));
    assert(hw.mdp_target0_writes == 0U);

    /* Clean disable (verifies INTF_STATUS==0 poll + CTL_SW_RESET BEFORE clearing CTL_2!) */
    a740_dpu9_dp_disable(&io);
    assert(hw.mdp[(DPU9_INTF0_OFFSET + DPU9_INTF_TIMING_ENGINE_EN) / 4U] == 0U);
    assert(hw.mdp[(DPU9_INTF0_OFFSET + DPU9_INTF_STATUS) / 4U] == 0U);
    assert(hw.mdp_ctl2_sw_resets == 1U);
    assert(hw.mdp[(DPU9_INTF0_OFFSET + DPU9_INTF_MUX) / 4U] == 0x0FU);
    assert(hw.mdp[(DPU9_CTL2_OFFSET + DPU9_CTL_INTF_ACTIVE) / 4U] == 0U);
    assert(hw.mdp_target0_writes == 0U);

    /* 4K60 Dual-LM 3DMux split (w=3840 > DPU9_MAX_MIXER_WIDTH=2560):
     * VIG2(1920x2160) -> LM2 -> PP2 + VIG3(1920x2160) -> LM3 -> PP3 -> MERGE_3D_1 -> INTF_0 -> CTL_2 */
    {
        A740_DP_TIMING t4k = {
            3840U, 560U, 176U, 88U,
            2160U, 90U,  8U,   10U,
            594000U, 60U, 1U, 1U
        };
        mock_hw_init(&hw, &io);
        assert(a740_dpu9_dp_setup_pipeline(&io, &t4k, 0xB0000000U, 3840U * 4U) == 0);
        assert(hw.mdp_target0_writes == 0U);

        /* Left half VIG2 + LM2 */
        assert(hw.mdp[(DPU9_SSPP_VIG2_OFFSET + DPU9_SSPP_SRC0_ADDR) / 4U] == 0xB0000000U);
        assert(hw.mdp[(DPU9_SSPP_VIG2_OFFSET + DPU9_SSPP_OUT_SIZE) / 4U] == ((2160U << 16) | 1920U));
        assert(hw.mdp[(DPU9_SSPP_VIG2_OFFSET + DPU9_SSPP_SW_PIX_EXT_C0_REQ_PIXELS) / 4U] == ((2160U << 16) | 1920U));
        assert(hw.mdp[(DPU9_LM2_OFFSET + DPU9_LM_OUT_SIZE) / 4U] == ((2160U << 16) | 1920U));
        assert(hw.mdp[(DPU9_LM2_OFFSET + DPU9_LM_OP_MODE) / 4U] == 0U);

        /* Right half VIG3 + LM3 (PA offset = 1920 * 4 = 7680) */
        assert(hw.mdp[(DPU9_SSPP_VIG3_OFFSET + DPU9_SSPP_SRC0_ADDR) / 4U] == (0xB0000000U + 1920U * 4U));
        assert(hw.mdp[(DPU9_SSPP_VIG3_OFFSET + DPU9_SSPP_OUT_SIZE) / 4U] == ((2160U << 16) | 1920U));
        assert(hw.mdp[(DPU9_SSPP_VIG3_OFFSET + DPU9_SSPP_SW_PIX_EXT_C0_REQ_PIXELS) / 4U] == ((2160U << 16) | 1920U));
        assert(hw.mdp[(DPU9_LM3_OFFSET + DPU9_LM_OUT_SIZE) / 4U] == ((2160U << 16) | 1920U));
        assert(hw.mdp[(DPU9_LM3_OFFSET + DPU9_LM_OP_MODE) / 4U] == (1U << 31)); /* SPLIT_LEFT_RIGHT */

        /* MERGE_3D_1 + CTL_2 dual-LM routing */
        assert(hw.mdp[(DPU9_MERGE_3D_1_OFFSET + DPU9_MERGE_3D_MODE) / 4U] == 0x3U); /* BLEND_3D_H_ROW_INT */
        assert(hw.mdp[(DPU9_CTL2_OFFSET + DPU9_CTL_MERGE_3D_ACTIVE) / 4U] == (1U << 1));
        assert(hw.mdp[(DPU9_CTL2_OFFSET + DPU9_CTL_FETCH_PIPE_ACTIVE) / 4U] == ((1U << 18) | (1U << 19)));
        assert(hw.mdp[(DPU9_CTL2_OFFSET + DPU9_CTL_LAYER_LM2) / 4U] == ((1U << 24) | (1U << 6)));
        assert(hw.mdp[(DPU9_CTL2_OFFSET + DPU9_CTL_LAYER_LM3) / 4U] == ((1U << 24) | (1U << 26)));

        /* Flip 4K dual-LM (updates BOTH VIG2 and VIG3 + flushes bits 2 & 18) */
        a740_dpu9_dp_flip_ex(&io, 0xC0000000U, 3840U * 4U, 3840U);
        assert(hw.mdp[(DPU9_SSPP_VIG2_OFFSET + DPU9_SSPP_SRC0_ADDR) / 4U] == 0xC0000000U);
        assert(hw.mdp[(DPU9_SSPP_VIG3_OFFSET + DPU9_SSPP_SRC0_ADDR) / 4U] == (0xC0000000U + 1920U * 4U));
        assert(hw.mdp[(DPU9_CTL2_OFFSET + DPU9_CTL_FLUSH) / 4U] == ((1U << 2) | (1U << 18)));
        assert(hw.mdp_target0_writes == 0U);

        /* Clean disable tears down MERGE_3D_1 + LM3 + VIG3 + INTF_0 */
        a740_dpu9_dp_disable(&io);
        assert(hw.mdp[(DPU9_INTF0_OFFSET + DPU9_INTF_STATUS) / 4U] == 0U);
        assert(hw.mdp_ctl2_sw_resets == 1U);
        assert(hw.mdp[(DPU9_MERGE_3D_1_OFFSET + DPU9_MERGE_3D_MODE) / 4U] == 0U);
        assert(hw.mdp[(DPU9_CTL2_OFFSET + DPU9_CTL_MERGE_3D_ACTIVE) / 4U] == 0U);
        assert(hw.mdp[(DPU9_CTL2_OFFSET + DPU9_CTL_LAYER_LM3) / 4U] == 0U);
        assert(hw.mdp[(DPU9_LM3_OFFSET + DPU9_LM_OP_MODE) / 4U] == 0U);
        assert(hw.mdp_target0_writes == 0U);
    }

    /* 1080p@240Hz (594 MHz > 360 MHz single-pipe MDP_CLK) MUST split into Dual-LM (960+960) */
    {
        A740_DP_TIMING t240 = { 1920U, 280U, 88U, 44U, 1080U, 45U, 4U, 5U, 594000U, 240U, 1U, 1U };
        assert(a740_dpu9_dp_needs_dual_lm(&t240) == 1);
        assert(a740_dpu9_dp_setup_pipeline(&io, &t240, 0xD0000000U, 1920U * 4U) == 0);
        assert(hw.mdp[(DPU9_SSPP_VIG2_OFFSET + DPU9_SSPP_OUT_SIZE) / 4U] == ((1080U << 16) | 960U));
        assert(hw.mdp[(DPU9_SSPP_VIG3_OFFSET + DPU9_SSPP_OUT_SIZE) / 4U] == ((1080U << 16) | 960U));
        assert(hw.mdp[(DPU9_SSPP_VIG3_OFFSET + DPU9_SSPP_SRC0_ADDR) / 4U] == (0xD0000000U + 960U * 4U));
        assert(hw.mdp[(DPU9_MERGE_3D_1_OFFSET + DPU9_MERGE_3D_MODE) / 4U] == 0x3U);
        a740_dpu9_dp_flip_dual(&io, 0xD1000000U, 1920U * 4U, 1920U, 1);
        assert(hw.mdp[(DPU9_SSPP_VIG2_OFFSET + DPU9_SSPP_SRC0_ADDR) / 4U] == 0xD1000000U);
        assert(hw.mdp[(DPU9_SSPP_VIG3_OFFSET + DPU9_SSPP_SRC0_ADDR) / 4U] == (0xD1000000U + 960U * 4U));
        assert(hw.mdp[(DPU9_CTL2_OFFSET + DPU9_CTL_FLUSH) / 4U] == ((1U << 2) | (1U << 18)));
        a740_dpu9_dp_disable(&io);
        assert(hw.mdp_target0_writes == 0U);
    }

    /* Verify DISP_CC disable parks PIXEL0_RCGR & LINK_RCGR on BI_TCXO (0) and QMP restores USB3 mode */
    {
        a740_dispcc_disable_dp_clks(&io, 0U);
        assert(hw.dispcc[(DISP_CC_MDSS_DPTX0_PIXEL0_RCGR + 0x04U) / 4U] == 0U);
        assert(hw.dispcc[(DISP_CC_MDSS_DPTX0_LINK_RCGR + 0x04U) / 4U] == 0U);
        a740_qmp_dp_power_off(&io);
        assert(hw.qmp[(QMP_V3_COM_BASE + QPHY_V3_DP_COM_PHY_MODE_CTRL) / 4U] == QMP_DP_COM_USB3_MODE);
    }

    printf("[PASS] Test 6: DPU 9.0 INTF_0 (1080p single-LM + 4K60/1080p240 dual-LM + RCG park) + Target 0 isolation\n");
}

static void test_dp_high_hz_edid_cap(void)
{
    uint8_t edid[256];
    A740_DP_TIMING modes[A740_DP_MAX_MODES];
    uint32_t cnt, i, sum = 0U;

    /* Simulate HKC G27H7Pro 1080p320 Dual-Mode EDID:
     * Block 0 DTD1 = 1920x1080@240Hz (594 MHz) OR Range Limit max V-rate = 320 Hz (+255 flag),
     * plus verify 1080p@320Hz (~792 MHz) is strictly rejected by a740_dp_timing_fits_hw(). */
    mock_build_edid_256(edid, 1920U, 1080U, 280U, 45U, 88U, 44U, 4U, 5U, 594000U, 1);
    /* Put Range Limits descriptor at byte 72: 48..320 Hz (byte 4 bit 1 = +255 -> 65+255=320) */
    memset(edid + 72, 0, 18);
    edid[72 + 3] = 0xFDU;
    edid[72 + 4] = 0x02U; /* max V-rate +255 */
    edid[72 + 5] = 48U;
    edid[72 + 6] = 65U;   /* 65 + 255 = 320 Hz */
    for (i = 0U; i < 127U; i++) sum += edid[i];
    edid[127] = (uint8_t)((256U - (sum & 0xFFU)) & 0xFFU);

    /* 1080p320 (792 MHz) MUST be rejected (> 675 MHz SM8550 single-pixel limit) */
    {
        A740_DP_TIMING t320 = { 1920U, 280U, 88U, 44U, 1080U, 45U, 4U, 5U, 792000U, 320U, 1U, 1U };
        assert(a740_dp_timing_fits_hw(&t320, DP_LINK_RATE_HBR3, 4U) == 0);
    }

    cnt = a740_dp_build_supported_modes(edid, sizeof(edid), DP_LINK_RATE_HBR3, 4U, modes, A740_DP_MAX_MODES);
    assert(cnt >= 3U);
    assert(modes[0].h_active == 1920U && modes[0].v_active == 1080U && modes[0].refresh_hz == 240U);
    for (i = 0U; i < cnt; i++) {
        assert(modes[i].pixel_clk_khz <= A740_DP_MAX_PIXEL_CLK_KHZ);
        assert(a740_dp_timing_fits_hw(&modes[i], DP_LINK_RATE_HBR3, 4U) == 1);
    }

    /* Simulate 4K160 EDID: Block 0 DTD1 = 3840x2160@60Hz + Range Limit 160 Hz */
    mock_build_edid_256(edid, 3840U, 2160U, 560U, 90U, 176U, 88U, 8U, 10U, 594000U, 1);
    memset(edid + 72, 0, 18);
    edid[72 + 3] = 0xFDU;
    edid[72 + 5] = 48U;
    edid[72 + 6] = 160U;
    sum = 0U;
    for (i = 0U; i < 127U; i++) sum += edid[i];
    edid[127] = (uint8_t)((256U - (sum & 0xFFU)) & 0xFFU);

    cnt = a740_dp_build_supported_modes(edid, sizeof(edid), DP_LINK_RATE_HBR3, 4U, modes, A740_DP_MAX_MODES);
    assert(cnt >= 5U);
    assert(modes[0].h_active == 3840U && modes[0].v_active == 2160U && modes[0].refresh_hz == 60U);
    {
        int has1440p144 = 0, has1080p144 = 0;
        for (i = 0U; i < cnt; i++) {
            assert(modes[i].pixel_clk_khz <= A740_DP_MAX_PIXEL_CLK_KHZ);
            if (modes[i].h_active == 2560U && modes[i].v_active == 1440U && modes[i].refresh_hz == 144U) has1440p144 = 1;
            if (modes[i].h_active == 1920U && modes[i].v_active == 1080U && modes[i].refresh_hz == 144U) has1080p144 = 1;
        }
        assert(has1440p144 && has1080p144);
    }

    /* Verify real HKC G27H7Pro 4K EDID keeps 3840x2160 in supported_modes[0] even after
     * streaming 1920x1080 (regression test for active_timing overwriting preferred resolution!) */
    {
        static const uint8_t kHkc4kEdid[256] = {
            0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x21, 0x63, 0x23, 0x27, 0x01, 0x00, 0x00, 0x00,
            0x1E, 0x22, 0x01, 0x04, 0xB5, 0x3B, 0x22, 0x78, 0x3B, 0x38, 0x65, 0xB0, 0x4E, 0x3E, 0xB3, 0x26,
            0x0E, 0x50, 0x54, 0xA5, 0x4B, 0x00, 0x81, 0x80, 0x95, 0x00, 0xB3, 0x00, 0x01, 0x01, 0x01, 0x01,
            0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x08, 0xE8, 0x00, 0x30, 0xF2, 0x70, 0x5A, 0x80, 0xB0, 0x58,
            0x8A, 0x00, 0x58, 0x4A, 0x21, 0x00, 0x00, 0x1E, 0x00, 0x00, 0x00, 0xFF, 0x00, 0x30, 0x30, 0x30,
            0x30, 0x30, 0x30, 0x30, 0x30, 0x30, 0x30, 0x30, 0x30, 0x31, 0x00, 0x00, 0x00, 0xFD, 0x0C, 0x30,
            0xA0, 0xFF, 0xFF, 0x9B, 0x01, 0x0A, 0x20, 0x20, 0x20, 0x20, 0x20, 0x20, 0x00, 0x00, 0x00, 0xFC,
            0x00, 0x47, 0x32, 0x37, 0x48, 0x37, 0x50, 0x72, 0x6F, 0x0A, 0x20, 0x20, 0x20, 0x20, 0x02, 0x22,
            0x02, 0x03, 0x33, 0xF1, 0x4A, 0x10, 0x04, 0x03, 0x01, 0x12, 0x5F, 0x1F, 0x13, 0x60, 0x61, 0x23,
            0x09, 0x07, 0x07, 0x83, 0x01, 0x00, 0x00, 0xE6, 0x06, 0x07, 0x01, 0x62, 0x5F, 0x00, 0xE2, 0x00,
            0x7F, 0xE3, 0x05, 0xE3, 0x01, 0x6D, 0x1A, 0x00, 0x00, 0x02, 0x01, 0x30, 0xA0, 0x00, 0x00, 0x00,
            0x00, 0x00, 0x00, 0xF9, 0xBD, 0x00, 0xA0, 0xA0, 0xA0, 0x32, 0x50, 0x20, 0x40, 0x35, 0x00, 0x58,
            0x4A, 0x21, 0x00, 0x00, 0x1E, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x89
        };
        MOCK_HW hw;
        A740_DP_HW_IO io;
        A740_DP_STATE st;
        int has4k = 0, has1440 = 0, has1080 = 0;

        mock_hw_init(&hw, &io);
        memset(&st, 0, sizeof(st));
        st.connected = 1U;
        st.link_trained = 1U;
        st.active_link_rate = DP_LINK_RATE_HBR3;
        st.active_lanes = 4U;
        st.dp_hw_version = DP_HW_VERSION_1_2;
        st.supported_mode_count = a740_dp_build_supported_modes(
            kHkc4kEdid, sizeof(kHkc4kEdid), st.active_link_rate, st.active_lanes,
            st.supported_modes, A740_DP_MAX_MODES);
        assert(st.supported_mode_count >= 6U);
        assert(st.supported_modes[0].h_active == 3840U && st.supported_modes[0].v_active == 2160U);

        /* Stream 1080p first, then verify supported_modes[0] is STILL 3840x2160 and switching back to 4K succeeds! */
        {
            const A740_DP_TIMING *t1080 = NULL;
            for (i = 0U; i < st.supported_mode_count; i++) {
                if (st.supported_modes[i].h_active == 3840U && st.supported_modes[i].v_active == 2160U) has4k = 1;
                if (st.supported_modes[i].h_active == 2560U && st.supported_modes[i].v_active == 1440U) has1440 = 1;
                if (st.supported_modes[i].h_active == 1920U && st.supported_modes[i].v_active == 1080U) {
                    has1080 = 1;
                    t1080 = &st.supported_modes[i];
                }
            }
            assert(has4k && has1440 && has1080 && t1080 != NULL);
            assert(a740_dp_ctrl_on_stream(&io, &st, t1080) == 0);
            assert(st.active_timing.h_active == 1920U && st.active_timing.v_active == 1080U);
            /* Preferred EDID mode in supported_modes[0] MUST remain 3840x2160! */
            assert(st.supported_modes[0].h_active == 3840U && st.supported_modes[0].v_active == 2160U);
            /* Switching stream back to 3840x2160@60 MUST succeed cleanly */
            assert(a740_dp_ctrl_on_stream(&io, &st, &st.supported_modes[0]) == 0);
            assert(st.active_timing.h_active == 3840U && st.active_timing.v_active == 2160U);
        }
    }

    printf("[PASS] Test 7: Dual-Mode 1080p320 / 4K160 EDID 675 MHz cap & multi-Hz mode enumeration\n");
}

static void test_hdmi_2lane_modes_and_fallback_phy(void)
{
    /* Real 256-byte HDMI EDID (_98) from HKC G27H7Pro over USB-C HDMI hub:
     * B0 DTD[0]=3840x2160@60 (537.3MHz CVT-RB), Range=48..160Hz, B1 DTD=2560x1440@120 (497.75MHz) */
    static const uint8_t kHkcHdmi4kEdid[256] = {
        0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x21, 0x63, 0x23, 0x27, 0x22, 0xA8, 0x94, 0x90,
        0x1E, 0x22, 0x01, 0x03, 0x80, 0x3B, 0x22, 0x78, 0x2A, 0x38, 0x65, 0xB0, 0x4E, 0x3E, 0xB3, 0x26,
        0x0E, 0x50, 0x54, 0xA5, 0x4B, 0x00, 0x81, 0x80, 0x95, 0x00, 0xB3, 0x00, 0x01, 0x01, 0x01, 0x01,
        0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0xE2, 0xD1, 0x00, 0x8C, 0xF0, 0x70, 0x5A, 0x80, 0x68, 0x08,
        0x8A, 0x00, 0x58, 0x4A, 0x21, 0x00, 0x00, 0x1E, 0x00, 0x00, 0x00, 0xFC, 0x00, 0x47, 0x32, 0x37,
        0x48, 0x37, 0x50, 0x72, 0x6F, 0x0A, 0x20, 0x20, 0x20, 0x20, 0x00, 0x00, 0x00, 0xFD, 0x00, 0x30,
        0xA0, 0x6C, 0xFF, 0x9B, 0x00, 0x0A, 0x20, 0x20, 0x20, 0x20, 0x20, 0x20, 0x00, 0x00, 0x00, 0xFF,
        0x00, 0x30, 0x30, 0x30, 0x30, 0x30, 0x30, 0x30, 0x30, 0x30, 0x30, 0x30, 0x30, 0x31, 0x01, 0x98,
        0x02, 0x03, 0x3C, 0xF1, 0x4B, 0x01, 0x03, 0x12, 0x13, 0x04, 0x1F, 0x10, 0x61, 0x5F, 0x00, 0x00,
        0x23, 0x09, 0x07, 0x07, 0x83, 0x01, 0x00, 0x00, 0x67, 0x03, 0x0C, 0x00, 0x20, 0x00, 0x18, 0x78,
        0x6D, 0xD8, 0x5D, 0xC4, 0x01, 0x78, 0x80, 0x63, 0x0A, 0x00, 0x00, 0xC3, 0x67, 0x3F, 0xE6, 0x06,
        0x07, 0x01, 0x62, 0x5F, 0x00, 0xE3, 0x05, 0xE3, 0x01, 0xE2, 0x00, 0x7F, 0x6F, 0xC2, 0x00, 0xA0,
        0xA0, 0xA0, 0x55, 0x50, 0x30, 0x20, 0x35, 0x00, 0x58, 0x4A, 0x21, 0x00, 0x00, 0x1E, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x50
    };
    A740_DP_TIMING modes[A740_DP_MAX_MODES];
    uint32_t cnt, i;

    /* 1. 2-lane HBR3 (540 MHz) unlocks 4K60 (537.3MHz), 1440p120 (497.75MHz), 1080p144, 900p, 720p */
    cnt = a740_dp_build_supported_modes(kHkcHdmi4kEdid, sizeof(kHkcHdmi4kEdid),
                                        DP_LINK_RATE_HBR3, 2U, modes, A740_DP_MAX_MODES);
    {
        int has4k60 = 0, has1440p120 = 0, has1080p144 = 0, has900p = 0, has720p = 0;
        for (i = 0U; i < cnt; i++) {
            assert(a740_dp_timing_fits_hw(&modes[i], DP_LINK_RATE_HBR3, 2U) == 1);
            if (modes[i].h_active == 3840U && modes[i].v_active == 2160U && modes[i].refresh_hz == 60U) has4k60 = 1;
            if (modes[i].h_active == 2560U && modes[i].v_active == 1440U && modes[i].refresh_hz == 120U) has1440p120 = 1;
            if (modes[i].h_active == 1920U && modes[i].v_active == 1080U && modes[i].refresh_hz == 144U) has1080p144 = 1;
            if (modes[i].h_active == 1600U && modes[i].v_active == 900U) has900p = 1;
            if (modes[i].h_active == 1280U && modes[i].v_active == 720U) has720p = 1;
        }
        assert(has4k60 && has1440p120 && has1080p144 && has900p && has720p);
    }

    /* 2. 2-lane HBR2 (360 MHz) exposes 4K30 + 1440p60 + 1080p144/120/60 + 900p + 720p */
    cnt = a740_dp_build_supported_modes(kHkcHdmi4kEdid, sizeof(kHkcHdmi4kEdid),
                                        DP_LINK_RATE_HBR2, 2U, modes, A740_DP_MAX_MODES);
    {
        int has4k30 = 0, has1440p60 = 0, has1080p144 = 0, has900p = 0, has720p = 0;
        for (i = 0U; i < cnt; i++) {
            assert(a740_dp_timing_fits_hw(&modes[i], DP_LINK_RATE_HBR2, 2U) == 1);
            if (modes[i].h_active == 3840U && modes[i].v_active == 2160U && modes[i].refresh_hz == 30U) has4k30 = 1;
            if (modes[i].h_active == 2560U && modes[i].v_active == 1440U && modes[i].refresh_hz == 60U) has1440p60 = 1;
            if (modes[i].h_active == 1920U && modes[i].v_active == 1080U && modes[i].refresh_hz == 144U) has1080p144 = 1;
            if (modes[i].h_active == 1600U && modes[i].v_active == 900U) has900p = 1;
            if (modes[i].h_active == 1280U && modes[i].v_active == 720U) has720p = 1;
        }
        assert(has4k30 && has1440p60 && has1080p144 && has900p && has720p);
    }

    /* 3. Verify HBR3 -> HBR2 fallback preserves DP_COM_PHY_MODE_CTRL (never clobbered to USB3-only!) */
    {
        MOCK_HW hw;
        A740_DP_HW_IO io;
        A740_DP_STATE st;

        mock_hw_init(&hw, &io);
        memset(&st, 0, sizeof(st));
        st.orientation = A740_DP_ORIENT_NORMAL;
        st.pin_assign = A740_DP_PIN_D_2LANE;
        hw.sink.dpcd[DPCD_REV] = 0x14U;
        hw.sink.dpcd[DPCD_MAX_LINK_RATE] = DP_LINK_RATE_HBR3;
        hw.sink.dpcd[DPCD_MAX_LANE_COUNT] = 0xC2U; /* 2 lanes + enhanced + TPS3 */
        hw.sink.dpcd[DPCD_MAX_DOWNSPREAD] = 0x81U; /* TPS4 + downspread */
        hw.sink.fail_eq_rate_code = DP_LINK_RATE_HBR3; /* Force HBR3 -> HBR2 fallback on 2-lane Pin D */

        assert(a740_dispcc_enable_aux_clk(&io) == 0);
        assert(a740_qmp_dp_com_init(&io, A740_DP_ORIENT_NORMAL, A740_DP_PIN_D_2LANE) == 0);
        a740_qmp_v4_dp_aux_init(&io);
        a740_dp_aux_init_hw(&io);
        assert(a740_dp_ctrl_train_link(&io, &st, 2U) == 0);
        assert(st.active_link_rate == DP_LINK_RATE_HBR2);
        assert(st.active_lanes == 2U);
        /* HBR3 used TPS4, HBR2 fallback switched to TPS3 (not TPS4), and DP_COM stayed in DP mode! */
        assert(hw.sink.seen_tps4 == 1U && hw.sink.seen_tps3 == 1U);
        assert((hw.qmp[(QMP_V3_COM_BASE + QPHY_V3_DP_COM_PHY_MODE_CTRL) / 4U] & QMP_DP_COM_DP_MODE) != 0U);
    }

    /* 4. Verify DP 1.4 Extended Receiver Caps @ 0x02200 upgrades legacy 12.14.C2.81 -> 14.1E.C2.81 (2-lane HBR3!) */
    {
        MOCK_HW hw;
        A740_DP_HW_IO io;
        A740_DP_STATE st;

        mock_hw_init(&hw, &io);
        memset(&st, 0, sizeof(st));
        st.orientation = A740_DP_ORIENT_REVERSE;
        st.pin_assign = A740_DP_PIN_D_2LANE;
        hw.sink.dpcd[DPCD_REV] = 0x12U;
        hw.sink.dpcd[DPCD_MAX_LINK_RATE] = DP_LINK_RATE_HBR2;
        hw.sink.dpcd[DPCD_MAX_LANE_COUNT] = 0xC2U;
        hw.sink.dpcd[DPCD_MAX_DOWNSPREAD] = 0x81U;
        hw.sink.dpcd[DPCD_TRAINING_AUX_RD_INT] = 0x81U; /* EXT_CAP_PRESENT */
        hw.sink.dpcd_ext[DPCD_REV] = 0x14U;
        hw.sink.dpcd_ext[DPCD_MAX_LINK_RATE] = DP_LINK_RATE_HBR3;
        hw.sink.dpcd_ext[DPCD_MAX_LANE_COUNT] = 0xC2U;
        hw.sink.dpcd_ext[DPCD_MAX_DOWNSPREAD] = 0x81U;
        hw.sink.dpcd_ext[DPCD_TRAINING_AUX_RD_INT] = 0x81U;

        assert(a740_dispcc_enable_aux_clk(&io) == 0);
        assert(a740_qmp_dp_com_init(&io, A740_DP_ORIENT_REVERSE, A740_DP_PIN_D_2LANE) == 0);
        a740_qmp_v4_dp_aux_init(&io);
        a740_dp_aux_init_hw(&io);
        assert(a740_dp_ctrl_train_link(&io, &st, 2U) == 0);
        assert(st.caps.dpcd_rev == 0x14U);
        assert(st.active_link_rate == DP_LINK_RATE_HBR3);
        assert(st.active_lanes == 2U);
        assert(hw.sink.seen_tps4 == 1U);
    }

    printf("[PASS] Test 8: HDMI 2-lane HBR2/HBR3 modes, DP 1.4 Ext DPCD 0x2200 & fallback QMP preservation\n");
}

static void test_displayid_block2_dual_mode_edid(void)
{
    /* Real 384-byte Dual-Mode EDID from HKC G27H7Pro (Block 0 + CTA-861 Block 1 + DisplayID 1.2 Block 2) */
    static const uint8_t kHkcDualEdid[384] = {
        0x00,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0x00,0x21,0x63,0x23,0x27,0x01,0x00,0x00,0x00,
        0x1E,0x22,0x01,0x03,0x80,0x3B,0x22,0x78,0x2E,0x38,0x65,0xB0,0x4E,0x3E,0xB3,0x26,
        0x0E,0x50,0x54,0xA5,0x4B,0x00,0x81,0x80,0x95,0x00,0xB3,0x00,0x01,0x01,0x01,0x01,
        0x01,0x01,0x01,0x01,0x01,0x01,0x02,0x3A,0x80,0x18,0x71,0x38,0x2D,0x40,0x58,0x2C,
        0x45,0x00,0x58,0x4A,0x21,0x00,0x00,0x1E,0x00,0x00,0x00,0xFF,0x00,0x30,0x30,0x30,
        0x30,0x30,0x30,0x30,0x30,0x30,0x30,0x30,0x30,0x31,0x00,0x00,0x00,0xFD,0x02,0x30,
        0x41,0x1E,0xFA,0x4D,0x00,0x0A,0x20,0x20,0x20,0x20,0x20,0x20,0x00,0x00,0x00,0xFC,
        0x00,0x47,0x32,0x37,0x48,0x37,0x50,0x72,0x6F,0x0A,0x20,0x20,0x20,0x20,0x02,0x3E,
        0x02,0x03,0x39,0xF1,0x48,0x90,0x04,0x03,0x01,0x12,0x3F,0x13,0x1F,0x23,0x09,0x07,
        0x07,0x83,0x01,0x00,0x00,0x67,0x03,0x0C,0x00,0x20,0x00,0x38,0x78,0x6D,0xD8,0x5D,
        0xC4,0x01,0x78,0x80,0x51,0x0A,0x00,0x00,0x00,0x00,0x00,0xE6,0x06,0x07,0x01,0x62,
        0x5F,0x00,0xE3,0x05,0xE3,0x01,0xE2,0x00,0x7F,0x8A,0x6F,0x80,0xA0,0x70,0x38,0x40,
        0x40,0x30,0x20,0x35,0x00,0x58,0x4A,0x21,0x00,0x00,0x1E,0x28,0x83,0x80,0xA0,0x70,
        0x38,0x29,0x40,0x30,0x20,0x35,0x00,0x58,0x4A,0x21,0x00,0x00,0x1E,0x00,0x00,0x00,
        0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
        0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0xE5,
        0x70,0x12,0x2B,0x00,0x00,0x03,0x01,0x28,0x42,0x19,0x01,0x84,0x7F,0x07,0x77,0x00,
        0x2F,0x80,0x1F,0x00,0x37,0x04,0x16,0x00,0x02,0x00,0x04,0x00,0x07,0xE8,0x00,0x04,
        0x7F,0x07,0x17,0x01,0x2F,0x80,0x3F,0x00,0x37,0x04,0x2C,0x00,0x02,0x00,0x04,0x00,
        0xA9,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
        0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
        0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
        0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
        0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x90
    };
    A740_DP_TIMING modes[A740_DP_MAX_MODES];
    uint32_t cnt;

    /* 1. 4-lane HBR3 (DP cable): DisplayID Block 2 parses real 1080p@240Hz (594MHz, hfp=48 hsw=64),
     * while 1080p@320Hz (720.03MHz > 675MHz) is cleanly capped out. */
    cnt = a740_dp_build_supported_modes(kHkcDualEdid, sizeof(kHkcDualEdid),
                                        DP_LINK_RATE_HBR3, 4U, modes, A740_DP_MAX_MODES);
    {
        int has240_did = 0, has320 = 0, has144 = 0;
        for (uint32_t i = 0; i < cnt; i++) {
            if (modes[i].h_active == 1920U && modes[i].v_active == 1080U && modes[i].refresh_hz == 240U) {
                /* Verify native DisplayID Block 2 timing (h_front_porch=48, h_sync_width=64, vsync_pos=0) */
                if (modes[i].pixel_clk_khz == 594000U && modes[i].h_front_porch == 48U &&
                    modes[i].h_sync_width == 64U && modes[i].vsync_pos == 0U) {
                    has240_did = 1;
                }
            }
            if (modes[i].refresh_hz == 320U) has320 = 1;
            if (modes[i].h_active == 1920U && modes[i].v_active == 1080U && modes[i].refresh_hz == 144U) has144 = 1;
        }
        assert(has240_did == 1);
        assert(has320 == 0);
        assert(has144 == 1);
    }

    /* 2. 2-lane HBR3 (HDMI hub, 540MHz max): exposes EDID 144/120/60Hz ONLY — never unverified
     * synthetic 165/180/200Hz timings that strobe Dual-Mode monitors! */
    cnt = a740_dp_build_supported_modes(kHkcDualEdid, sizeof(kHkcDualEdid),
                                        DP_LINK_RATE_HBR3, 2U, modes, A740_DP_MAX_MODES);
    {
        int has144 = 0, has165 = 0, has180 = 0, has200 = 0, has240 = 0;
        for (uint32_t i = 0; i < cnt; i++) {
            if (modes[i].h_active == 1920U && modes[i].v_active == 1080U) {
                if (modes[i].refresh_hz == 144U) has144 = 1;
                if (modes[i].refresh_hz == 165U) has165 = 1;
                if (modes[i].refresh_hz == 180U) has180 = 1;
                if (modes[i].refresh_hz == 200U) has200 = 1;
                if (modes[i].refresh_hz == 240U) has240 = 1;
            }
        }
        assert(has144 == 1);
        assert(has165 == 0 && has180 == 0 && has200 == 0 && has240 == 0);
    }

    printf("[PASS] Test 9: 384B DisplayID Block 2 (real 1080p240 on 4-lane, clean 1080p144 cap on 2-lane HDMI)\n");
}

static void test_dp_hdr10_sdp_and_bandwidth(void)
{
    /* Real LHC9116 (P245MS PRO) 384-byte EDID captured over USB-C -> HDMI 2.0 dock */
    static const uint8_t kLhc9116Edid[384] = {
        0x00,0xff,0xff,0xff,0xff,0xff,0xff,0x00,0x31,0x03,0x16,0x91,0x00,0x00,0x00,0x00,
        0x12,0x23,0x01,0x03,0x80,0x36,0x1f,0x78,0x2b,0x7c,0xe1,0xb1,0x4c,0x33,0xbb,0x26,
        0x10,0x50,0x54,0x25,0x6b,0x80,0xd1,0xc0,0x71,0x4f,0x81,0x40,0x81,0x80,0x81,0xc0,
        0xb3,0x00,0xa9,0xc0,0x01,0x01,0x6a,0x5e,0x00,0xa0,0xa0,0xa0,0x29,0x50,0x30,0x20,
        0x35,0x00,0x1e,0x2f,0x21,0x00,0x00,0x1a,0x00,0x00,0x00,0xfd,0x02,0x30,0x69,0x1e,
        0xff,0xa0,0x00,0x0a,0x20,0x20,0x20,0x20,0x20,0x20,0x00,0x00,0x00,0xfc,0x00,0x50,
        0x32,0x34,0x35,0x4d,0x53,0x20,0x50,0x52,0x4f,0x0a,0x20,0x20,0x00,0x00,0x00,0xff,
        0x00,0x30,0x30,0x30,0x30,0x30,0x30,0x30,0x30,0x30,0x30,0x30,0x30,0x30,0x02,0x36,
        0x02,0x03,0x38,0xf1,0x4a,0x01,0x02,0x03,0x04,0x90,0x3f,0x1f,0x11,0x12,0x13,0x23,
        0x09,0x07,0x07,0x83,0x01,0x00,0x00,0x67,0x03,0x0c,0x00,0x20,0x00,0x18,0x42,0x6d,
        0xd8,0x5d,0xc4,0x01,0x78,0x80,0x61,0x00,0x00,0x00,0xc1,0x64,0x21,0xe3,0x05,0xe3,
        0x01,0xe6,0x06,0x07,0x01,0x8f,0x8a,0x00,0x70,0xc2,0x00,0xa0,0xa0,0xa0,0x55,0x50,
        0x30,0x20,0x35,0x00,0x1e,0x2f,0x21,0x00,0x00,0x1a,0x02,0x3a,0x80,0x18,0x71,0x38,
        0x2d,0x40,0x58,0x2c,0x45,0x00,0x1e,0x2f,0x21,0x00,0x00,0x1a,0x34,0xe3,0x00,0xa0,
        0xa0,0xa0,0x2d,0x50,0x30,0x20,0x35,0x00,0x1e,0x2f,0x21,0x00,0x00,0x1a,0x00,0x00,
        0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x4d,
        0x5e,0xde,0xfe,0x00,0x20,0x90,0x88,0xef,0xff,0xff,0x4e,0xf4,0x40,0x00,0x00,0xff,
        0xff,0xff,0xbd,0x00,0x00,0x1e,0x08,0xcb,0xf7,0xff,0xff,0x43,0x10,0x00,0xa8,0xcf,
        0x6f,0x7d,0xdf,0x00,0x00,0x10,0x80,0xef,0xb7,0xff,0x7f,0xb8,0x80,0x60,0x03,0xdf,
        0xfb,0xdf,0x6d,0x00,0x40,0x02,0x08,0xbb,0xbd,0xcf,0xff,0x0b,0x02,0x00,0x88,0xff,
        0x47,0xee,0xff,0x1c,0x20,0x52,0xc1,0x2f,0xef,0xff,0xfb,0x82,0x0b,0x82,0x40,0xdf,
        0xff,0xff,0xfb,0x00,0x40,0x04,0x00,0xe9,0xf4,0xff,0xff,0x48,0x00,0x00,0x88,0xdb,
        0x55,0xdf,0x77,0x00,0x00,0x12,0x00,0xff,0x9e,0xfe,0x3f,0x88,0x00,0x02,0x03,0xef,
        0xdf,0xcf,0xef,0x24,0x01,0x75,0x00,0xed,0xf6,0xef,0x1f,0x02,0x00,0x10,0x8a,0xee,
    };
    A740_DP_HDR_CAPS hdr;
    A740_DP_TIMING qhd120 = { 2560U, 160U, 48U, 32U, 1440U, 85U, 3U, 5U, 497760U, 120U, 1U, 0U };
    A740_DP_TIMING qhd60  = { 2560U, 160U, 48U, 32U, 1440U, 41U, 3U, 5U, 241700U,  60U, 1U, 0U };
    A740_DP_TIMING fhd120 = { 1920U, 280U, 88U, 44U, 1080U, 45U, 4U, 5U, 297000U, 120U, 1U, 1U };
    uint32_t vsc[10], drm[10];
    A740_DP_HDR_METADATA meta;
    MOCK_HW env;
    A740_DP_HW_IO io;
    A740_DP_STATE st;

    assert(a740_dp_parse_edid_hdr(kLhc9116Edid, sizeof(kLhc9116Edid), &hdr) == 0);
    assert(hdr.bt2020_rgb == 1U);
    assert(hdr.eotf_mask == 0x07U);
    assert(hdr.static_meta_type1 == 1U);
    assert(hdr.supports_10bpc_rgb == 1U);
    assert(hdr.supports_hdr10 == 1U);
    assert(hdr.hdmi_max_tmds_mhz == 600U);
    assert(hdr.max_lum_raw == 143U);
    assert(hdr.max_fall_raw == 138U);
    {
        uint16_t lum = a740_dp_edid_lum_raw_to_nits(143U);
        assert(lum >= 1100U && lum <= 1115U);
    }

    /* Bandwidth gating: 2-lane HBR3 + HDMI 2.0 600 MHz */
    assert(a740_dp_timing_fits_bpp(&qhd120, DP_LINK_RATE_HBR3, 2U, 24U, hdr.hdmi_max_tmds_mhz) == 1);
    assert(a740_dp_timing_fits_bpp(&qhd120, DP_LINK_RATE_HBR3, 2U, 30U, hdr.hdmi_max_tmds_mhz) == 0);
    assert(a740_dp_timing_fits_bpp(&qhd60,  DP_LINK_RATE_HBR3, 2U, 30U, hdr.hdmi_max_tmds_mhz) == 1);
    assert(a740_dp_timing_fits_bpp(&fhd120, DP_LINK_RATE_HBR3, 2U, 30U, hdr.hdmi_max_tmds_mhz) == 1);

    /* VSC SDP: HB1=0x07 HB2=0x05 HB3=0x13, DB16=0x06 (BT.2020 RGB), DB17=0x02 (10bpc full) */
    assert(a740_dp_build_vsc_sdp(10U, 1U, vsc) == 0);
    assert(((vsc[0] >> 16) & 0xFFU) == 0x07U);
    assert(((vsc[1] >> 0)  & 0xFFU) == 0x05U);
    assert(((vsc[1] >> 16) & 0xFFU) == 0x13U);
    assert(((vsc[6] >> 0)  & 0xFFU) == 0x06U); /* DB16 */
    assert(((vsc[6] >> 8)  & 0xFFU) == 0x02U); /* DB17 */

    /* DRM InfoFrame SDP: HB1=0x87 HB2=0x1D HB3=(0x13<<2), G/B/R/W primary order */
    memset(&meta, 0, sizeof(meta));
    meta.valid = 1U;
    meta.eotf = DP_HDR_EOTF_PQ_ST2084;
    meta.red[0] = 35400U;   meta.red[1] = 14600U;
    meta.green[0] = 8500U;  meta.green[1] = 39850U;
    meta.blue[0] = 6550U;   meta.blue[1] = 2300U;
    meta.white[0] = 15635U; meta.white[1] = 16450U;
    meta.max_mastering_lum = 1107U;
    meta.min_mastering_lum = 50U;
    meta.max_cll = 1000U;
    meta.max_fall = 400U;
    assert(a740_dp_build_drm_infoframe_sdp(&meta, drm) == 0);
    assert(((drm[0] >> 16) & 0xFFU) == 0x87U);
    assert(((drm[1] >> 0)  & 0xFFU) == 0x1DU);
    assert(((drm[1] >> 16) & 0xFFU) == (0x13U << 2));
    assert((drm[2] & 0xFFU) == 0x01U);           /* DB0: version 1 */
    assert(((drm[2] >> 8) & 0xFFU) == 0x1AU);    /* DB1: length 26 */
    assert(((drm[2] >> 16) & 0xFFU) == 0x02U);   /* DB2: EOTF PQ ST 2084 */
    assert((drm[3] & 0xFFFFU) == 8500U);         /* DB4..5: Green X */
    assert(((drm[3] >> 16) & 0xFFFFU) == 39850U);/* DB6..7: Green Y */
    assert((drm[4] & 0xFFFFU) == 6550U);         /* DB8..9: Blue X */
    assert((drm[5] & 0xFFFFU) == 35400U);        /* DB12..13: Red X */
    assert((drm[6] & 0xFFFFU) == 15635U);        /* DB16..17: White X */
    assert((drm[7] & 0xFFFFU) == 1107U);         /* DB20..21: Max mastering nits */
    assert(((drm[7] >> 16) & 0xFFFFU) == 50U);   /* DB22..23: Min mastering 0.0001 nits */
    assert((drm[8] & 0xFFFFU) == 1000U);         /* DB24..25: MaxCLL */
    assert(((drm[8] >> 16) & 0xFFFFU) == 400U);  /* DB26..27: MaxFALL */

    /* Stream on_stream programs 10bpc + MISC1[6] + GEN0 + GEN1 (keeping bit 7 clear), then clears for SDR */
    mock_hw_init(&env, &io);
    memset(&st, 0, sizeof(st));
    env.dp[DP_REG_HW_VERSION >> 2] = 0x10050001U;
    st.link_trained = 1U;
    st.active_link_rate = DP_LINK_RATE_HBR3;
    st.active_lanes = 2U;
    st.dp_hw_version = 0x10050001U;
    st.hdr_caps = hdr;
    st.vsc_sdp_colorimetry_supported = 0U;
    st.color_cfg.bpc = 10U;
    st.color_cfg.bt2020_rgb = 1U;
    st.color_cfg.hdr10_active = 1U;
    st.color_cfg.hdr_meta = meta;

    /* DP 1.4 compliance: refuse BT.2020/HDR10 VSC signaling when DPCD 0x02210[3] is 0 */
    assert(a740_dp_ctrl_on_stream(&io, &st, &qhd60) == -6);
    assert((env.dp[(SM8550_DP_LINK_OFFSET + DP_LINK_CONFIGURATION_CTRL) >> 2] & DP_CONFIG_CTRL_SEND_VSC) == 0U);
    assert((env.dp[(SM8550_DP_LINK_OFFSET + DP_LINK_MISC1_MISC0) >> 2] & DP_MISC1_VSC_SDP_COLORIMETRY) == 0U);

    /* With DPCD 0x02210[3] advertised, bandwidth gate and VSC/DRM InfoFrame SDPs activate.
     * Pre-seed DP_CONFIG_CTRL_SEND_VSC (bit 7) to verify on_stream always clears it. */
    st.vsc_sdp_colorimetry_supported = 1U;
    env.dp[(SM8550_DP_LINK_OFFSET + DP_LINK_CONFIGURATION_CTRL) >> 2] |= DP_CONFIG_CTRL_SEND_VSC;
    assert(a740_dp_ctrl_on_stream(&io, &st, &qhd120) == -4); /* rejected over 2-lane HBR3 / HDMI 2.0 */
    assert(a740_dp_ctrl_on_stream(&io, &st, &qhd60) == 0);
    {
        uint32_t cfg = env.dp[(SM8550_DP_LINK_OFFSET + DP_LINK_CONFIGURATION_CTRL) >> 2];
        uint32_t misc = env.dp[(SM8550_DP_LINK_OFFSET + DP_LINK_MISC1_MISC0) >> 2];
        uint32_t sdp_cfg = env.dp[(SM8550_DP_LINK_OFFSET + REG_DP_SDP_CFG) >> 2];
        uint32_t sdp_cfg2 = env.dp[(SM8550_DP_LINK_OFFSET + REG_DP_SDP_CFG2) >> 2];
        assert((cfg & DP_CONFIG_CTRL_SEND_VSC) == 0U);
        assert(((cfg & DP_CONFIG_CTRL_BPC_MASK) >> DP_CONFIG_CTRL_BPC_SHIFT) == DP_BIT_DEPTH_10BPC);
        assert((misc & DP_MISC1_VSC_SDP_COLORIMETRY) != 0U);
        assert(((misc >> DP_MISC0_TEST_BITS_DEPTH_SHIFT) & 0x7U) == DP_BIT_DEPTH_10BPC);
        assert((sdp_cfg & (DP_SDP_CFG_GEN0_SDP_EN | DP_SDP_CFG_GEN1_SDP_EN)) ==
               (DP_SDP_CFG_GEN0_SDP_EN | DP_SDP_CFG_GEN1_SDP_EN));
        assert((sdp_cfg2 & (DP_SDP_CFG2_GEN0_SDPSIZE_VALID | DP_SDP_CFG2_GEN1_SDPSIZE_VALID)) ==
               (DP_SDP_CFG2_GEN0_SDPSIZE_VALID | DP_SDP_CFG2_GEN1_SDPSIZE_VALID));
        assert(env.dp[(SM8550_DP_LINK_OFFSET + REG_DP_GENERIC0_0) >> 2] == vsc[0]);
        assert(env.dp[(SM8550_DP_LINK_OFFSET + REG_DP_GENERIC1_0) >> 2] == drm[0]);
    }
    /* Return to SDR 8bpc cleanly disables VSC + DRM InfoFrame SDPs */
    memset(&st.color_cfg, 0, sizeof(st.color_cfg));
    st.color_cfg.bpc = 8U;
    assert(a740_dp_ctrl_on_stream(&io, &st, &qhd60) == 0);
    {
        uint32_t cfg = env.dp[(SM8550_DP_LINK_OFFSET + DP_LINK_CONFIGURATION_CTRL) >> 2];
        uint32_t misc = env.dp[(SM8550_DP_LINK_OFFSET + DP_LINK_MISC1_MISC0) >> 2];
        uint32_t sdp_cfg = env.dp[(SM8550_DP_LINK_OFFSET + REG_DP_SDP_CFG) >> 2];
        uint32_t sdp_cfg2 = env.dp[(SM8550_DP_LINK_OFFSET + REG_DP_SDP_CFG2) >> 2];
        assert((cfg & DP_CONFIG_CTRL_SEND_VSC) == 0U);
        assert(((cfg & DP_CONFIG_CTRL_BPC_MASK) >> DP_CONFIG_CTRL_BPC_SHIFT) == DP_BIT_DEPTH_8BPC);
        assert((misc & DP_MISC1_VSC_SDP_COLORIMETRY) == 0U);
        assert(((misc >> DP_MISC0_TEST_BITS_DEPTH_SHIFT) & 0x7U) == DP_BIT_DEPTH_8BPC);
        assert((sdp_cfg & (DP_SDP_CFG_GEN0_SDP_EN | DP_SDP_CFG_GEN1_SDP_EN)) == 0U);
        assert((sdp_cfg2 & (DP_SDP_CFG2_GEN0_SDPSIZE_VALID | DP_SDP_CFG2_GEN1_SDPSIZE_VALID)) == 0U);
    }

    printf("[PASS] Test 10: HDR10 EDID (LHC9116), 10bpc bandwidth gating, VSC SDP & DRM InfoFrame SDP\n");
}

int main(void)
{
    printf("=== SM8550 Adreno740-KMD 1:1 Linux DisplayPort Host Verification ===\n");
    test_altmode_ipc_contract();
    test_ps5169_retimer();
    test_qmp_combo_dp_phy_v6();
    test_dispcc_dp0_clocks();
    test_dp_sink_training_and_video();
    test_dpu9_intf0_pipeline();
    test_dp_high_hz_edid_cap();
    test_hdmi_2lane_modes_and_fallback_phy();
    test_displayid_block2_dual_mode_edid();
    test_dp_hdr10_sdp_and_bandwidth();
    printf("=== ALL 10 TEST SUITES PASSED (0 ERRORS) ===\n");
    return 0;
}
