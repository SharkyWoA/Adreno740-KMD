/*
 * dp_hw_core.h - Freestanding 1:1 Linux-mainline SM8550 DisplayPort Hardware Core
 *
 * Implements injected-IO (MMIO + I2C + udelay) register engines for:
 *   1. Parade PS5169 Type-C DP Alt-Mode Retimer (I2C 0x28 on QUP1 SE0)
 *   2. Qualcomm QMP Combo DP PHY v6 (0x088E8000, sm8550_usb3dpphy_cfg, qmp_combo_offsets_v3)
 *   3. SM8550 DISP_CC DP0 Clocks (0x0AF00000, dispcc-sm8550.c)
 *   4. SM8550 DisplayPort Controller (0x0AE90000, dp_aux.c / dp_ctrl.c / dp_link.c / dp_panel.c)
 *   5. SM8550 DPU 9.0 INTF_0 Display Pipeline (VIG2 -> LM2 -> PINGPONG_2 -> INTF_0 -> CTL_2)
 *
 * 100% freestanding pure C: compiles identically under Windows ARM64 KMD and host ASan+UBSan tests.
 */
#pragma once

#include <stdint.h>
#include <stddef.h>
#include "dp.h"
#include "disp_ubwc.h"

/* QMP Combo v6 Sub-block Offsets (qmp_combo_offsets_v3 @ 0x088E8000) */
#define QMP_V3_COM_BASE             0x0000U
#define QMP_V3_DP_SERDES_BASE       0x2000U
#define QMP_V3_DP_TXA_BASE          0x2200U
#define QMP_V3_DP_TXB_BASE          0x2600U
#define QMP_V3_DP_PHY_BASE          0x2A00U

/* QPHY_V3_DP_COM registers (relative to QMP_V3_COM_BASE = 0x0000) */
#define QPHY_V3_DP_COM_PHY_MODE_CTRL        0x000U
#define QPHY_V3_DP_COM_SW_RESET             0x004U
#define QPHY_V3_DP_COM_POWER_DOWN_CTRL      0x008U
#define QPHY_V3_DP_COM_SWI_CTRL             0x00CU
#define QPHY_V3_DP_COM_TYPEC_CTRL           0x010U
#define QPHY_V3_DP_COM_TYPEC_PWRDN_CTRL     0x014U
#define QPHY_V3_DP_COM_RESET_OVRD_CTRL      0x01CU

#define QMP_DP_COM_USB3_MODE                (1U << 0)
#define QMP_DP_COM_DP_MODE                  (1U << 1)
#define QMP_DP_COM_SW_PORTSELECT_VAL        (1U << 0)
#define QMP_DP_COM_SW_PORTSELECT_MUX        (1U << 1)
#define QMP_DP_COM_SW_DPPHY_RESET           (1U << 0)
#define QMP_DP_COM_SW_DPPHY_RESET_MUX       (1U << 1)
#define QMP_DP_COM_SW_USB3PHY_RESET         (1U << 2)
#define QMP_DP_COM_SW_USB3PHY_RESET_MUX     (1U << 3)

/* QSERDES_DP_PHY registers (relative to QMP_V3_DP_PHY_BASE = 0x2A00) */
#define QSERDES_DP_PHY_CFG                  0x010U
#define QSERDES_DP_PHY_CFG_1                0x014U
#define QSERDES_DP_PHY_PD_CTL               0x018U
#define QSERDES_DP_PHY_MODE                 0x01CU
#define QSERDES_DP_PHY_AUX_CFG0             0x020U
#define QSERDES_DP_PHY_AUX_CFG1             0x024U
#define QSERDES_DP_PHY_AUX_CFG2             0x028U
#define QSERDES_DP_PHY_AUX_CFG3             0x02CU
#define QSERDES_DP_PHY_AUX_CFG4             0x030U
#define QSERDES_DP_PHY_AUX_CFG5             0x034U
#define QSERDES_DP_PHY_AUX_CFG6             0x038U
#define QSERDES_DP_PHY_AUX_CFG7             0x03CU
#define QSERDES_DP_PHY_AUX_CFG8             0x040U
#define QSERDES_DP_PHY_AUX_CFG9             0x044U
#define QSERDES_V4_DP_PHY_AUX_INT_MASK      0x054U
#define QSERDES_V6_DP_PHY_VCO_DIV           0x070U
#define QSERDES_V4_DP_PHY_TX0_TX1_LANE_CTL  0x078U
#define QSERDES_V4_DP_PHY_TX2_TX3_LANE_CTL  0x09CU
#define QSERDES_V6_DP_PHY_AUX_INT_STATUS    0x0E0U
#define QSERDES_V6_DP_PHY_STATUS            0x0E4U

#define DP_PHY_PD_CTL_PWRDN                 0x001U
#define DP_PHY_PD_CTL_PSR_PWRDN             0x002U
#define DP_PHY_PD_CTL_AUX_PWRDN             0x004U
#define DP_PHY_PD_CTL_LANE_0_1_PWRDN        0x008U
#define DP_PHY_PD_CTL_LANE_2_3_PWRDN        0x010U
#define DP_PHY_PD_CTL_PLL_PWRDN             0x020U
#define DP_PHY_PD_CTL_DP_CLAMP_EN           0x040U

/* QSERDES_V6_COM registers (relative to QMP_V3_DP_SERDES_BASE = 0x2000) */
#define QSERDES_V6_COM_HSCLK_SEL_1              0x03CU
#define QSERDES_V6_COM_BIN_VCOCAL_CMP_CODE1_M0  0x058U
#define QSERDES_V6_COM_BIN_VCOCAL_CMP_CODE2_M0  0x05CU
#define QSERDES_V6_COM_CP_CTRL_MODE0            0x070U
#define QSERDES_V6_COM_PLL_RCTRL_MODE0          0x074U
#define QSERDES_V6_COM_PLL_CCTRL_MODE0          0x078U
#define QSERDES_V6_COM_PLL_CORE_CLK_DIV_MODE0   0x07CU
#define QSERDES_V6_COM_LOCK_CMP1_MODE0          0x080U
#define QSERDES_V6_COM_LOCK_CMP2_MODE0          0x084U
#define QSERDES_V6_COM_DEC_START_MODE0          0x088U
#define QSERDES_V6_COM_DIV_FRAC_START1_MODE0    0x090U
#define QSERDES_V6_COM_DIV_FRAC_START2_MODE0    0x094U
#define QSERDES_V6_COM_DIV_FRAC_START3_MODE0    0x098U
#define QSERDES_V6_COM_INTEGLOOP_GAIN0_MODE0    0x0A0U
#define QSERDES_V6_COM_INTEGLOOP_GAIN1_MODE0    0x0A4U
#define QSERDES_V6_COM_BG_TIMER                 0x0BCU
#define QSERDES_V6_COM_PLL_BIAS_EN_CLK_BUFLR_EN 0x0DCU
#define QSERDES_V6_COM_CLK_ENABLE1              0x0E0U
#define QSERDES_V6_COM_SYS_CLK_CTRL             0x0E4U
#define QSERDES_V6_COM_SYSCLK_BUF_ENABLE        0x0E8U
#define QSERDES_V6_COM_PLL_IVCO                 0x0F4U
#define QSERDES_V6_COM_SYSCLK_EN_SEL            0x110U
#define QSERDES_V6_COM_RESETSM_CNTRL            0x118U
#define QSERDES_V6_COM_LOCK_CMP_EN              0x120U
#define QSERDES_V6_COM_VCO_TUNE_CTRL            0x13CU
#define QSERDES_V6_COM_VCO_TUNE_MAP             0x140U
#define QSERDES_V6_COM_CLK_SELECT               0x164U
#define QSERDES_V6_COM_CORE_CLK_EN              0x170U
#define QSERDES_V6_COM_CMN_CONFIG_1             0x174U
#define QSERDES_V6_COM_SVS_MODE_CLK_SEL         0x17CU
#define QSERDES_V6_COM_CMN_STATUS               0x1D0U
#define QSERDES_V6_COM_C_READY_STATUS           0x1F8U

/* QSERDES_V6_TX registers (relative to QMP_V3_DP_TXA_BASE=0x2200 / TXB=0x2600) */
#define QSERDES_V6_TX_CLKBUF_ENABLE             0x008U
#define QSERDES_V6_TX_TX_EMP_POST1_LVL          0x00CU
#define QSERDES_V6_TX_TX_DRV_LVL                0x014U
#define QSERDES_V6_TX_RESET_TSYNC_EN            0x01CU
#define QSERDES_V6_TX_PRE_STALL_LDO_BOOST_EN    0x020U
#define QSERDES_V6_TX_TX_BAND                   0x024U
#define QSERDES_V6_TX_INTERFACE_SELECT          0x02CU
#define QSERDES_V6_TX_RES_CODE_LANE_OFFSET_TX   0x03CU
#define QSERDES_V6_TX_RES_CODE_LANE_OFFSET_RX   0x040U
#define QSERDES_V6_TX_TRANSCEIVER_BIAS_EN       0x054U
#define QSERDES_V6_TX_HIGHZ_DRVR_EN             0x058U
#define QSERDES_V6_TX_TX_POL_INV                0x05CU
#define QSERDES_V6_TX_PARRATE_REC_DET_IDLE_EN   0x060U
#define QSERDES_V6_TX_TRAN_DRVR_EMP_EN          0x0C0U
#define QSERDES_V6_TX_TX_INTERFACE_MODE         0x0C4U
#define QSERDES_V6_TX_VMODE_CTRL1               0x0C8U

#define DP_PHY_TXn_MUX_EN                       0x020U

/* SM8550 DPU 9.0 DP Pipeline Offsets (relative to MDP_BASE_PA = 0x0AE01000, dpu_9_0_sm8550.h) */
#define DPU9_MAX_MIXER_WIDTH                    2560U
#define DPU9_MDP_DISP_INTF_SEL                  0x00004U
#define DPU9_MDP_DP_PHY_INTF_SEL                0x00460U
#define DPU9_SSPP_VIG2_OFFSET                   0x08000U
#define DPU9_SSPP_VIG3_OFFSET                   0x0A000U
#define DPU9_CTL2_OFFSET                        0x17000U
#define DPU9_INTF0_OFFSET                       0x34000U
#define DPU9_LM2_OFFSET                         0x46000U
#define DPU9_LM3_OFFSET                         0x47000U
#define DPU9_MERGE_3D_1_OFFSET                  0x4F000U
#define DPU9_PP2_OFFSET                         0x6B000U
#define DPU9_PP3_OFFSET                         0x6C000U

/* DPU 9.0 MERGE_3D register offsets (dpu_hw_merge3d.c) */
#define DPU9_MERGE_3D_MUX                       0x000U
#define DPU9_MERGE_3D_MODE                      0x004U
#define DPU9_MERGE_3D_MODE_H_ROW_INT            0x00000003U /* BIT(0) | ((BLEND_3D_H_ROW_INT - 1) << 1) */

/* DPU 9.0 INTF register offsets (dpu_hw_intf.c) */
#define DPU9_INTF_TIMING_ENGINE_EN              0x000U
#define DPU9_INTF_CONFIG                        0x004U
#define DPU9_INTF_HSYNC_CTL                     0x008U
#define DPU9_INTF_VSYNC_PERIOD_F0               0x00CU
#define DPU9_INTF_VSYNC_PULSE_WIDTH_F0          0x014U
#define DPU9_INTF_DISPLAY_V_START_F0            0x01CU
#define DPU9_INTF_DISPLAY_V_END_F0              0x024U
#define DPU9_INTF_ACTIVE_V_START_F0             0x02CU
#define DPU9_INTF_ACTIVE_V_END_F0               0x034U
#define DPU9_INTF_DISPLAY_HCTL                  0x03CU
#define DPU9_INTF_ACTIVE_HCTL                   0x040U
#define DPU9_INTF_BORDER_COLOR                  0x044U
#define DPU9_INTF_UNDERFLOW_COLOR               0x048U
#define DPU9_INTF_HSYNC_SKEW                    0x04CU
#define DPU9_INTF_POLARITY_CTL                  0x050U
#define DPU9_INTF_CONFIG2                       0x060U
#define DPU9_INTF_DISPLAY_DATA_HCTL             0x064U
#define DPU9_INTF_ACTIVE_DATA_HCTL              0x068U
#define DPU9_INTF_PANEL_FORMAT                  0x090U
#define DPU9_INTF_FRAME_LINE_COUNT_EN           0x0A8U
#define DPU9_INTF_FRAME_COUNT                   0x0ACU
#define DPU9_INTF_LINE_COUNT                    0x0B0U
#define DPU9_INTF_PROG_FETCH_START              0x170U
#define DPU9_INTF_MUX                           0x25CU
#define DPU9_INTF_STATUS                        0x26CU

/* DPU 9.0 CTL register offsets (dpu_hw_ctl.c) */
#define DPU9_CTL_LAYER_LM2                      0x008U
#define DPU9_CTL_LAYER_LM3                      0x00CU
#define DPU9_CTL_LAYER_EXT_LM2                  0x048U
#define DPU9_CTL_LAYER_EXT_LM3                  0x04CU
#define DPU9_CTL_LAYER_EXT2_LM2                 0x078U
#define DPU9_CTL_LAYER_EXT2_LM3                 0x07CU
#define DPU9_CTL_LAYER_EXT3_LM2                 0x0A8U
#define DPU9_CTL_LAYER_EXT3_LM3                 0x0ACU
#define DPU9_CTL_LAYER_EXT4_LM2                 0x0C0U
#define DPU9_CTL_LAYER_EXT4_LM3                 0x0C4U
#define DPU9_CTL_TOP                            0x014U
#define DPU9_CTL_FLUSH                          0x018U
#define DPU9_CTL_START                          0x01CU
#define DPU9_CTL_SW_RESET                       0x030U
#define DPU9_CTL_MERGE_3D_ACTIVE                0x0E4U
#define DPU9_CTL_INTF_ACTIVE                    0x0F4U
#define DPU9_CTL_FETCH_PIPE_ACTIVE              0x0FCU
#define DPU9_CTL_MERGE_3D_FLUSH                 0x100U
#define DPU9_CTL_INTF_FLUSH                     0x110U
#define DPU9_CTL_PERIPH_FLUSH                   0x128U
#define DPU9_CTL_INTF_MASTER                    0x134U

/* DPU 9.0 LM register offsets (dpu_hw_lm.c) */
#define DPU9_LM_OP_MODE                         0x000U
#define DPU9_LM_OUT_SIZE                        0x004U
#define DPU9_LM_BORDER_COLOR_0                  0x008U
#define DPU9_LM_BORDER_COLOR_1                  0x010U
#define DPU9_LM_BLEND0_OP                       0x020U
#define DPU9_LM_BLEND0_CONST_ALPHA              0x024U

/* DPU 9.0 SSPP register offsets (dpu_hw_sspp.c) */
#define DPU9_SSPP_SRC_SIZE                      0x000U
#define DPU9_SSPP_SRC_IMG_SIZE                  0x004U
#define DPU9_SSPP_SRC_XY                        0x008U
#define DPU9_SSPP_OUT_SIZE                      0x00CU
#define DPU9_SSPP_OUT_XY                        0x010U
#define DPU9_SSPP_SRC0_ADDR                     0x014U
#define DPU9_SSPP_SRC1_ADDR                     0x018U
#define DPU9_SSPP_SRC2_ADDR                     0x01CU
#define DPU9_SSPP_SRC3_ADDR                     0x020U
#define DPU9_SSPP_SRC_YSTRIDE0                  0x024U
#define DPU9_SSPP_SRC_YSTRIDE1                  0x028U
#define DPU9_SSPP_SRC_FORMAT                    0x030U
#define DPU9_SSPP_SRC_UNPACK_PATTERN            0x034U
#define DPU9_SSPP_SRC_OP_MODE                   0x038U
#define DPU9_SSPP_DANGER_LUT                    0x060U
#define DPU9_SSPP_SAFE_LUT                      0x064U
#define DPU9_SSPP_QOS_CTRL                      0x06CU
#define DPU9_SSPP_CREQ_LUT_0                    0x074U
#define DPU9_SSPP_CREQ_LUT_1                    0x078U
#define DPU9_SSPP_DECIMATION_CONFIG             0x0B4U
#define DPU9_SSPP_SW_PIX_EXT_C0_LR              0x100U
#define DPU9_SSPP_SW_PIX_EXT_C0_TB              0x104U
#define DPU9_SSPP_SW_PIX_EXT_C0_REQ_PIXELS      0x108U
#define DPU9_SSPP_SW_PIX_EXT_C1C2_LR            0x110U
#define DPU9_SSPP_SW_PIX_EXT_C1C2_TB            0x114U
#define DPU9_SSPP_SW_PIX_EXT_C1C2_REQ_PIXELS    0x118U
#define DPU9_SSPP_SW_PIX_EXT_C3_LR              0x120U
#define DPU9_SSPP_SW_PIX_EXT_C3_TB              0x124U
#define DPU9_SSPP_SW_PIX_EXT_C3_REQ_PIXELS      0x128U
#define DPU9_SSPP_CDP_CNTL                      0x134U
#define DPU9_SSPP_MULTIRECT_OPMODE              0x170U
#define DPU9_SSPP_VIG_QSEED_OP_MODE             0xA00U
#define DPU9_SSPP_VIG_CSC10_OP_MODE             0x1A00U

/* Linear XRGB8888 (Windows D3DDDIFMT_X8R8G8B8 -> B,G,R,X) SSPP format constants */
#define DPU9_FMT_XRGB8888                       0x000236FFU
#define DPU9_UNPACK_BGRX                        0x03020001U

typedef enum _A740_DP_MMIO_REGION {
    A740_DP_MMIO_DP     = 0,
    A740_DP_MMIO_QMP    = 1,
    A740_DP_MMIO_DISPCC = 2,
    A740_DP_MMIO_MDP    = 3
} A740_DP_MMIO_REGION;

typedef struct _A740_DP_HW_IO {
    void     *ctx;
    uint32_t (*rd32)(void *ctx, A740_DP_MMIO_REGION region, uint32_t off);
    void     (*wr32)(void *ctx, A740_DP_MMIO_REGION region, uint32_t off, uint32_t val);
    int      (*i2c_read)(void *ctx, uint8_t addr, uint8_t reg, uint8_t *val);
    int      (*i2c_write)(void *ctx, uint8_t addr, uint8_t reg, uint8_t val);
    void     (*udelay)(void *ctx, uint32_t us);
} A740_DP_HW_IO;

typedef struct _A740_DP_TU_RESULT {
    uint8_t  valid_boundary_link;
    uint16_t delay_start_link;
    uint8_t  boundary_moderation_en;
    uint8_t  valid_lower_boundary_link;
    uint8_t  upper_boundary_count;
    uint8_t  lower_boundary_count;
    uint8_t  tu_size_minus1;
} A740_DP_TU_RESULT;

typedef struct _A740_DP_MND_RESULT {
    uint16_t m;
    uint16_t n;
    uint16_t n_reg; /* ~(n - m) & 0xFFFF */
    uint16_t d_reg; /* ~clamp(n, m, 2*(n-m)) & 0xFFFF */
    uint32_t cfg;   /* CFG_RCGR value */
} A740_DP_MND_RESULT;

/* Pure math helpers */
void a740_dp_rational_best_approx(uint64_t given_num, uint64_t given_den,
                                  uint32_t max_num, uint32_t max_den,
                                  uint32_t *best_num, uint32_t *best_den);
uint32_t a740_dp_rate_code_to_khz(uint8_t rate_code);
uint32_t a740_dp_vco_div_clk_khz(uint8_t rate_code);
int a740_dp_calc_pixel_mnd(uint32_t vco_div_clk_khz, uint32_t pixel_clk_khz,
                           A740_DP_MND_RESULT *out);
void a740_dp_calc_tu_parameters(uint32_t link_rate_khz, uint32_t pixel_clk_khz,
                                uint32_t h_active, uint32_t h_blank,
                                uint8_t lanes, uint8_t bpp,
                                A740_DP_TU_RESULT *out);
void a740_dp_calc_msa_mvid_nvid(uint32_t pixel_clk_khz, uint8_t link_rate_code,
                                uint32_t *out_mvid, uint32_t *out_nvid);
void a740_dp_link_adjust_levels(const uint8_t link_status[6], uint8_t lanes,
                                uint8_t *out_v_level, uint8_t *out_p_level);

/* 1. Parade PS5169 Retimer */
int a740_ps5169_configure(const A740_DP_HW_IO *io, A740_DP_ORIENTATION orient,
                          A740_DP_PIN_ASSIGN pin, uint8_t hpd_high);

/* 2. QMP Combo DP PHY v6 (sm8550_usb3dpphy_cfg, qmp_combo_offsets_v3) */
int a740_qmp_dp_com_init(const A740_DP_HW_IO *io, A740_DP_ORIENTATION orient,
                         A740_DP_PIN_ASSIGN pin);
void a740_qmp_v4_dp_aux_init(const A740_DP_HW_IO *io);
void a740_qmp_combo_configure_dp_mode(const A740_DP_HW_IO *io,
                                      A740_DP_ORIENTATION orient, uint8_t lanes);
int a740_qmp_v4_configure_dp_tx(const A740_DP_HW_IO *io, uint8_t link_rate_code,
                                uint8_t v_level, uint8_t p_level);
int a740_qmp_v6_dp_power_on(const A740_DP_HW_IO *io, A740_DP_ORIENTATION orient,
                            uint8_t lanes, uint8_t link_rate_code,
                            uint8_t v_level, uint8_t p_level);
void a740_qmp_dp_power_off(const A740_DP_HW_IO *io);
void a740_qmp_dp_aux_calibrate(const A740_DP_HW_IO *io, uint32_t step);

/* 3. DISP_CC DP0 Clocks (dispcc-sm8550.c) */
int a740_dispcc_mdss_ready(const A740_DP_HW_IO *io);
int a740_dispcc_enable_aux_clk(const A740_DP_HW_IO *io);
int a740_dispcc_enable_link_clks(const A740_DP_HW_IO *io);
int a740_dispcc_enable_pixel0_clk(const A740_DP_HW_IO *io, uint8_t link_rate_code,
                                  uint32_t pixel_clk_khz);
void a740_dispcc_disable_dp_clks(const A740_DP_HW_IO *io, uint8_t disable_aux);

/* 4. SM8550 DP Controller (AUX, DPCD, EDID, Link Training, Stream On/Off) */
void a740_dp_ctrl_reset(const A740_DP_HW_IO *io);
void a740_dp_ctrl_phy_reset(const A740_DP_HW_IO *io);
void a740_dp_aux_init_hw(const A740_DP_HW_IO *io);
void a740_dp_aux_deinit_hw(const A740_DP_HW_IO *io);
int a740_dp_aux_xfer(const A740_DP_HW_IO *io, uint8_t request, uint32_t addr,
                     uint8_t *buf, uint32_t len);
int a740_dp_dpcd_read(const A740_DP_HW_IO *io, uint32_t addr, uint8_t *buf, uint32_t len);
int a740_dp_dpcd_write(const A740_DP_HW_IO *io, uint32_t addr, const uint8_t *buf, uint32_t len);
int a740_dp_edid_read(const A740_DP_HW_IO *io, uint8_t *edid_buf, uint32_t max_len,
                      uint32_t *out_len);
int a740_dp_ctrl_train_link(const A740_DP_HW_IO *io, A740_DP_STATE *st, uint8_t max_pin_lanes);
int a740_dp_ctrl_on_stream(const A740_DP_HW_IO *io, A740_DP_STATE *st,
                           const A740_DP_TIMING *timing);
void a740_dp_ctrl_teardown(const A740_DP_HW_IO *io, A740_DP_STATE *st);

/* 5. SM8550 DPU 9.0 INTF_0 Pipeline (VIG2[+VIG3] -> LM2[+LM3] -> PP2[+PP3] -> [MERGE_3D_1] -> INTF_0 -> CTL_2)
 * Split into dual-LM whenever width > max_mixer_width (2560) OR pixel clock > 360 MHz
 * (e.g. 1920x1080@240Hz = 594 MHz or 2560x1440@144Hz = 583 MHz exceeds single-pipe MDP_CLK!). */
static inline int a740_dpu9_dp_needs_dual_lm(const A740_DP_TIMING *timing)
{
    if (!timing || timing->h_active == 0U || (timing->h_active & 1U) != 0U) {
        return 0;
    }
    return (timing->h_active > DPU9_MAX_MIXER_WIDTH || timing->pixel_clk_khz > 360000U) ? 1 : 0;
}

int a740_dpu9_dp_setup_pipeline(const A740_DP_HW_IO *io, const A740_DP_TIMING *timing,
                                uint32_t fb_pa_32, uint32_t stride_bytes);
void a740_dpu9_dp_flip(const A740_DP_HW_IO *io, uint32_t fb_pa_32, uint32_t stride_bytes);
void a740_dpu9_dp_flip_ex(const A740_DP_HW_IO *io, uint32_t fb_pa_32, uint32_t stride_bytes,
                          uint32_t active_width);
void a740_dpu9_dp_flip_dual(const A740_DP_HW_IO *io, uint32_t fb_pa_32, uint32_t stride_bytes,
                            uint32_t active_width, int dual_lm);
void a740_dpu9_dp_flip_dual_linear(const A740_DP_HW_IO *io, uint32_t fb_pa_32, uint32_t stride_bytes,
                                   uint32_t active_width, uint32_t active_height,
                                   uint32_t src_format, uint32_t src_unpack,
                                   int dual_lm, int full_teardown);
void a740_dpu9_dp_flip_dual_ubwc(const A740_DP_HW_IO *io, uint32_t base_iova,
                                 uint32_t pixel_offset, uint32_t pixel_pitch, uint32_t flag_pitch,
                                 uint32_t active_width, uint32_t active_height,
                                 uint32_t src_format, uint32_t hbb,
                                 int dual_lm, int full_setup);
uint32_t a740_dpu9_dp_observe_ubwc_errors(const A740_DP_HW_IO *io, int dual_lm,
                                          A740_UBWC_ERR_STATE *err_state);
void a740_dpu9_dp_flush_periph(const A740_DP_HW_IO *io);
void a740_dpu9_dp_disable(const A740_DP_HW_IO *io);
