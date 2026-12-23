/*
 * dp.h - Mainline-based SM8550 DisplayPort Alt-Mode controller + QMP Combo PHY + PS5169 Retimer
 *
 * Strictly follows Linux mainline drivers:
 *   - drivers/gpu/drm/msm/dp/dp_reg.h & dp_ctrl.c & dp_aux.c & dp_link.c & dp_panel.c (qcom,sm8550-dp @ 0x0AE90000)
 *   - drivers/phy/qualcomm/phy-qcom-qmp-combo.c (qcom,sm8550-qmp-usb3-dp-phy @ 0x088E8000, qmp_combo_offsets_v3)
 *   - drivers/clk/qcom/dispcc-sm8550.c (qcom,sm8550-dispcc @ 0x0AF00000)
 *   - drivers/usb/typec/mux/ps5169.c (parade,ps5169 @ QUP1 SE0 0x00A80000 I2C 0x28, RST GPIO 7)
 *
 * Host-testable pure C core (usable in both Windows ARM64 KMD and ASan/UBSan host tests).
 */
#pragma once

#include <stdint.h>
#include <stddef.h>

/* SM8550 Hardware Base Addresses (verified from live sheng DT & sm8550.dtsi) */
#define SM8550_PA_DP_AHB            0x0AE90000ULL  /* 0x200 */
#define SM8550_PA_DP_AUX            0x0AE90200ULL  /* 0x200 */
#define SM8550_PA_DP_LINK           0x0AE90400ULL  /* 0xC00 */
#define SM8550_PA_DP_P0             0x0AE91000ULL  /* 0x400 */
#define SM8550_PA_DP_P1             0x0AE91400ULL  /* 0x400 */
#define SM8550_SZ_DP_ALL            0x00002000U

#define SM8550_DP_AHB_OFFSET        0x00000000U
#define SM8550_DP_AUX_OFFSET        0x00000200U
#define SM8550_DP_LINK_OFFSET       0x00000400U
#define SM8550_DP_P0_OFFSET         0x00001000U
#define SM8550_DP_P1_OFFSET         0x00001400U

#define SM8550_PA_QMP_COMBO_PHY     0x088E8000ULL
#define SM8550_SZ_QMP_COMBO_PHY     0x00003000U

#define SM8550_PA_DISP_CC           0x0AF00000ULL
#define SM8550_SZ_DISP_CC           0x00020000U

#define SM8550_PA_QUP1_SE0_I2C      0x00A80000ULL  /* PS5169 retimer bus */
#define SM8550_SZ_QUP1_SE0_I2C      0x00004000U
#define SHENG_PS5169_I2C_ADDR       0x28U
#define SHENG_PS5169_RST_GPIO       7U             /* Active-low TLMM GPIO 7 */

/* SM8550 DISP_CC DP0 Clock Registers (verified verbatim from Linux dispcc-sm8550.c) */
#define DISP_CC_MDSS_CORE_GDSCR             0x9000U
#define DISP_CC_MDSS_AHB_CBCR               0x80A4U
#define DISP_CC_MDSS_DPTX0_LINK_CBCR        0x8040U
#define DISP_CC_MDSS_DPTX0_USB_ROUTER_CBCR  0x8044U
#define DISP_CC_MDSS_DPTX0_LINK_INTF_CBCR   0x8048U
#define DISP_CC_MDSS_DPTX0_CRYPTO_CBCR      0x804CU
#define DISP_CC_MDSS_DPTX0_PIXEL0_CBCR      0x8050U
#define DISP_CC_MDSS_DPTX0_PIXEL1_CBCR      0x8054U
#define DISP_CC_MDSS_DPTX0_AUX_CBCR         0x8058U  /* FIXED: exact dispcc-sm8550.c offset */
#define DISP_CC_MDSS_DPTX0_LINK_RCGR        0x8170U  /* parent_map_7: 0=BI_TCXO, 1=DP0_PHY_PLL_LINK_CLK */
#define DISP_CC_MDSS_DPTX0_LINK_DIV         0x8188U  /* RO HW divider */
#define DISP_CC_MDSS_DPTX0_PIXEL0_RCGR      0x818CU  /* parent_map_4: 0=BI_TCXO, 1=LINK, 2=DP0_PHY_PLL_VCO_DIV_CLK */
#define DISP_CC_MDSS_DPTX0_AUX_RCGR         0x81BCU  /* parent_map_0: 0=BI_TCXO */

/* SM8550 DP Controller AHB registers (0x0AE90000, verified verbatim from Linux dp_reg.h) */
#define DP_REG_HW_VERSION           0x0000U
#define DP_REG_SW_RESET             0x0010U
#define DP_REG_PHY_CTRL             0x0014U
#define DP_REG_CLK_CTRL             0x0018U
#define DP_REG_CLK_ACTIVE           0x001CU
#define DP_REG_INTR_STATUS          0x0020U
#define DP_REG_INTR_STATUS2         0x0024U
#define DP_REG_INTR_STATUS3         0x0028U
#define DP_REG_INTR_STATUS4         0x002CU
#define DP_REG_INTR_MASK4           0x0030U

#define DP_SW_RESET_BIT             0x00000001U
#define DP_PHY_CTRL_SW_RESET_PLL    0x00000001U
#define DP_PHY_CTRL_SW_RESET        0x00000004U

#define DP_HW_VERSION_1_0           0x10000000U
#define DP_HW_VERSION_1_2           0x10020000U

/* REG_DP_INTR_STATUS bits (ACK = bit << 1, MASK = bit << 2) */
#define DP_INTR_HPD                 (1U << 0)
#define DP_INTR_AUX_XFER_DONE       (1U << 3)
#define DP_INTR_WRONG_ADDR          (1U << 6)
#define DP_INTR_TIMEOUT             (1U << 9)
#define DP_INTR_NACK_DEFER          (1U << 12)
#define DP_INTR_WRONG_DATA_CNT      (1U << 15)
#define DP_INTR_I2C_NACK            (1U << 18)
#define DP_INTR_I2C_DEFER           (1U << 21)
#define DP_INTR_PLL_UNLOCKED        (1U << 24)
#define DP_INTR_AUX_ERROR           (1U << 27)
#define DP_INTR_AUX_ALL             (DP_INTR_AUX_XFER_DONE | DP_INTR_WRONG_ADDR | \
                                     DP_INTR_TIMEOUT | DP_INTR_NACK_DEFER | \
                                     DP_INTR_WRONG_DATA_CNT | DP_INTR_I2C_NACK | \
                                     DP_INTR_I2C_DEFER | DP_INTR_AUX_ERROR)

/* REG_DP_INTR_STATUS2 bits */
#define DP_INTR2_READY_FOR_VIDEO    (1U << 0)
#define DP_INTR2_IDLE_PATTERN_SENT  (1U << 3)
#define DP_INTR2_FRAME_END          (1U << 6)
#define DP_INTR2_CRC_UPDATED        (1U << 9)

/* DP AUX block (0x0AE90200) */
#define DP_AUX_HPD_CTRL             0x0000U
#define DP_AUX_HPD_INT_STATUS       0x0004U
#define DP_AUX_HPD_INT_ACK          0x0008U
#define DP_AUX_HPD_INT_MASK         0x000CU
#define DP_AUX_HPD_REFTIMER         0x0018U
#define DP_AUX_HPD_EVENT_TIME_0     0x001CU
#define DP_AUX_HPD_EVENT_TIME_1     0x0020U
#define DP_AUX_CTRL                 0x0030U
#define DP_AUX_DATA                 0x0034U
#define DP_AUX_TRANS_CTRL           0x0038U
#define DP_AUX_TIMEOUT_COUNT        0x003CU
#define DP_AUX_LIMITS               0x0040U
#define DP_AUX_STATUS               0x0044U
#define DP_AUX_PHY_INT_CLEAR        0x004CU
#define DP_AUX_PHY_INT_STATUS       0x00BCU

#define DP_AUX_CTRL_ENABLE          0x00000001U
#define DP_AUX_CTRL_RESET           0x00000002U
#define DP_AUX_DATA_READ            0x00000001U
#define DP_AUX_DATA_WRITE           0x00000000U
#define DP_AUX_DATA_OFFSET          8U
#define DP_AUX_DATA_INDEX_OFFSET    16U
#define DP_AUX_DATA_MASK            0x0000FF00U
#define DP_AUX_DATA_INDEX_WRITE     0x80000000U
#define DP_AUX_TRANS_CTRL_I2C       0x00000100U
#define DP_AUX_TRANS_CTRL_GO        0x00000200U
#define DP_AUX_TRANS_CTRL_NO_ADDR   0x00000400U
#define DP_AUX_TRANS_CTRL_NO_STOP   0x00000800U

/* DP LINK block (0x0AE90400, verified verbatim from Linux dp_reg.h) */
#define DP_LINK_MAINLINK_CTRL       0x0000U
#define DP_LINK_STATE_CTRL          0x0004U
#define DP_LINK_CONFIGURATION_CTRL  0x0008U
#define DP_LINK_SOFTWARE_MVID       0x0010U
#define DP_LINK_SOFTWARE_NVID       0x0018U
#define DP_LINK_TOTAL_HOR_VER       0x001CU
#define DP_LINK_START_HOR_VER_SYNC  0x0020U
#define DP_LINK_HSYNC_VSYNC_WIDTH   0x0024U
#define DP_LINK_ACTIVE_HOR_VER      0x0028U
#define DP_LINK_MISC1_MISC0         0x002CU
#define DP_LINK_VALID_BOUNDARY      0x0030U
#define DP_LINK_VALID_BOUNDARY_2    0x0034U
#define DP_LINK_LANE_MAPPING        0x0038U
#define DP_LINK_MAINLINK_READY      0x0040U
#define DP_LINK_MAINLINK_LEVELS     0x0044U
#define DP_LINK_TU                  0x004CU

/* DP P0 pixel stream block (0x0AE91000) */
#define DP_P0_BIST_ENABLE           0x0000U
#define DP_P0_TIMING_ENGINE_EN      0x0010U
#define DP_P0_INTF_CONFIG           0x0014U
#define DP_P0_DSC_DTO               0x007CU
#define DP_P0_INTF_CONFIG_WIDE_BUS  (1U << 4)

/* DP MAINLINK / STATE / CONFIG bits (dp_reg.h) */
#define DP_MAINLINK_CTRL_ENABLE             0x00000001U
#define DP_MAINLINK_CTRL_RESET              0x00000002U
#define DP_MAINLINK_CTRL_SW_BYPASS_SCRAMBLER 0x00000010U
#define DP_MAINLINK_FLUSH_MODE_UPDATE_SDP   (1U << 23)
#define DP_MAINLINK_FLUSH_MODE_SDE_PERIPH   (3U << 23)
#define DP_MAINLINK_FB_BOUNDARY_SEL         0x02000000U

#define DP_STATE_CTRL_TPS1                  0x00000001U
#define DP_STATE_CTRL_TPS2                  0x00000002U
#define DP_STATE_CTRL_TPS3                  0x00000004U
#define DP_STATE_CTRL_TPS4                  0x00000008U
#define DP_STATE_CTRL_SEND_VIDEO            0x00000080U
#define DP_STATE_CTRL_PUSH_IDLE             0x00000100U

#define DP_CONFIG_CTRL_SYNC_ASYNC_CLK       0x00000001U
#define DP_CONFIG_CTRL_STATIC_DYNAMIC_CN    0x00000002U
#define DP_CONFIG_CTRL_P_INTERLACED         0x00000004U
#define DP_CONFIG_CTRL_NUM_LANES_SHIFT      4U
#define DP_CONFIG_CTRL_ENHANCED_FRAMING     0x00000040U
/* Bit 7 in DP_LINK_CONFIGURATION_CTRL must remain clear for BT.2020 RGB + VSC SDP
 * on SM7675 DPTX (0x10050001): setting it produces vertical green/magenta stripes at
 * 1080p120 and black/no-signal at 1440p60; VSC SDP is enabled via GEN0 + SDP_CFG/CFG2/CFG3
 * and MISC1[6]. Retained solely to clear any stale boot/sink bit defensively. */
#define DP_CONFIG_CTRL_SEND_VSC             0x00000080U
#define DP_CONFIG_CTRL_BPC_SHIFT            8U
#define DP_CONFIG_CTRL_BPC_MASK             (0x3U << 8)
#define DP_CONFIG_CTRL_ASSR                 0x00000400U
#define DP_CONFIG_CTRL_RGB_YUV_MASK         (0x3U << 11)
#define DP_CONFIG_CTRL_LSCLK_DIV_SHIFT      13U

#define DP_MAINLINK_READY_FOR_VIDEO         0x00000001U
#define DP_MAINLINK_READY_LT_SHIFT          3U

#define DP_MISC0_SYNCHRONOUS_CLK            0x00000001U
#define DP_MISC0_COLORIMETRY_SHIFT          1U
#define DP_MISC0_TEST_BITS_DEPTH_SHIFT      5U
#define DP_MISC1_VSC_SDP_COLORIMETRY        (1U << 14) /* MISC1[6]: VSC SDP defines pixel enc/colorimetry */

#define DP_BIT_DEPTH_6BPC                   0U
#define DP_BIT_DEPTH_8BPC                   1U
#define DP_BIT_DEPTH_10BPC                  2U
#define DP_BIT_DEPTH_12BPC                  3U

/*
 * SM8550 DP0 Audio / SDP / ACR Registers (relative to SM8550_PA_DP_LINK = 0x0AE90400)
 * Verified verbatim against mainline Linux drivers/gpu/drm/msm/dp/dp_reg.h & dp_audio.c
 */
#define REG_DP_MAINLINK_LEVELS          0x0044U
#define REG_DP_AUDIO_TIMING_GEN         0x0080U
#define REG_DP_AUDIO_TIMING_RBR_32      0x0084U
#define REG_DP_AUDIO_TIMING_HBR_32      0x0088U
#define REG_DP_AUDIO_TIMING_RBR_44      0x008CU
#define REG_DP_AUDIO_TIMING_HBR_44      0x0090U
#define REG_DP_AUDIO_TIMING_RBR_48      0x0094U
#define REG_DP_AUDIO_TIMING_HBR_48      0x0098U

#define REG_DP_AUDIO_CFG                0x0200U
#define DP_AUDIO_CFG_ENABLE             0x00000001U
#define REG_DP_AUDIO_STATUS             0x0204U
#define REG_DP_AUDIO_PKT_CTRL           0x0208U
#define REG_DP_AUDIO_PKT_CTRL2          0x020CU
#define REG_DP_AUDIO_ACR_CTRL           0x0210U
#define DP_AUDIO_ACR_CTRL_LINK_SHIFT    4U
#define DP_AUDIO_ACR_CTRL_GTC_EN        (1U << 8)
#define DP_AUDIO_ACR_CTRL_N_MULT_EN     (1U << 14)
#define DP_AUDIO_ACR_CTRL_ENABLE        (1U << 31)
#define REG_DP_AUDIO_CTRL_RESET         0x0214U

#define REG_DP_SDP_CFG                  0x0228U
#define DP_SDP_CFG_AUDIO_TIMESTAMP_EN   (1U << 1)
#define DP_SDP_CFG_AUDIO_STREAM_EN      (1U << 2)
#define DP_SDP_CFG_AUDIO_COPYMGMT_EN    (1U << 5)
#define DP_SDP_CFG_AUDIO_ISRC_EN        (1U << 6)
#define DP_SDP_CFG_GEN0_SDP_EN          0x00020000U
#define DP_SDP_CFG_GEN1_SDP_EN          0x00040000U
#define DP_SDP_CFG_AUDIO_INFOFRAME_EN   (1U << 20)

#define REG_DP_SDP_CFG2                 0x022CU
#define DP_SDP_CFG2_IFRM_REGSRC         (1U << 0)
#define DP_SDP_CFG2_STREAM_HB3_REGSRC   (1U << 1)
#define DP_SDP_CFG2_GEN0_SDPSIZE_VALID  0x00010000U
#define DP_SDP_CFG2_GEN1_SDPSIZE_VALID  0x00020000U

#define REG_DP_AUDIO_TIMESTAMP_0        0x0230U
#define REG_DP_AUDIO_TIMESTAMP_1        0x0234U
#define REG_DP_AUDIO_STREAM_0           0x0240U
#define REG_DP_AUDIO_STREAM_1           0x0244U
#define REG_DP_SDP_CFG3                 0x024CU
#define DP_SDP_CFG3_UPDATE_SDP          0x00000001U

#define REG_DP_AUDIO_COPYMANAGEMENT_0   0x0278U
#define REG_DP_AUDIO_COPYMANAGEMENT_1   0x027CU
#define REG_DP_AUDIO_ISRC_0             0x0290U
#define REG_DP_AUDIO_ISRC_1             0x0294U
#define REG_DP_AUDIO_INFOFRAME_0        0x02A8U
#define REG_DP_AUDIO_INFOFRAME_1        0x02ACU
#define REG_DP_AUDIO_INFOFRAME_2        0x02B0U

#define REG_DP_GENERIC0_0               0x0300U
#define REG_DP_GENERIC0_1               0x0304U
#define REG_DP_GENERIC0_2               0x0308U
#define REG_DP_GENERIC0_3               0x030CU
#define REG_DP_GENERIC0_4               0x0310U
#define REG_DP_GENERIC0_5               0x0314U
#define REG_DP_GENERIC0_6               0x0318U
#define REG_DP_GENERIC0_7               0x031CU
#define REG_DP_GENERIC0_8               0x0320U
#define REG_DP_GENERIC0_9               0x0324U
#define REG_DP_GENERIC1_0               0x0328U
#define REG_DP_GENERIC1_1               0x032CU
#define REG_DP_GENERIC1_2               0x0330U
#define REG_DP_GENERIC1_3               0x0334U
#define REG_DP_GENERIC1_4               0x0338U
#define REG_DP_GENERIC1_5               0x033CU
#define REG_DP_GENERIC1_6               0x0340U
#define REG_DP_GENERIC1_7               0x0344U
#define REG_DP_GENERIC1_8               0x0348U
#define REG_DP_GENERIC1_9               0x034CU

/* DisplayPort Audio Clock Regeneration standard Naud (DP 1.4 Table 2-104) */
#define DP_AUDIO_ACR_NAUD_DEFAULT       32768U

/* DisplayPort SDP Header Type IDs (DP 1.4 / CTA-861) */
#define DP_SDP_TYPE_AUDIO_TIMESTAMP     0x01U
#define DP_SDP_TYPE_AUDIO_STREAM        0x02U
#define DP_SDP_TYPE_AUDIO_COPYMGMT      0x05U
#define DP_SDP_TYPE_AUDIO_ISRC          0x06U
#define DP_SDP_TYPE_VSC                 0x07U
#define DP_SDP_TYPE_AUDIO_INFOFRAME     0x84U
#define DP_SDP_TYPE_DRM_INFOFRAME       0x87U

/* DP 1.4 Table 2-117 VSC SDP Pixel Encoding / Colorimetry Format constants */
#define DP_VSC_SDP_REV_COLORIMETRY      0x05U
#define DP_VSC_SDP_LEN_COLORIMETRY      0x13U
#define DP_VSC_COLORIMETRY_SRGB         0x00U
#define DP_VSC_COLORIMETRY_BT2020_RGB   0x06U
#define DP_VSC_BPC_8                    0x01U
#define DP_VSC_BPC_10                   0x02U

/* CTA-861 HDR Static Metadata / InfoFrame constants */
#define DP_CTA_TAG_VSDB                 0x03U
#define DP_CTA_TAG_EXTENDED             0x07U
#define DP_CTA_EXT_COLORIMETRY          0x05U
#define DP_CTA_EXT_HDR_STATIC_META      0x06U
#define DP_HDR_EOTF_SDR                 0x00U
#define DP_HDR_EOTF_PQ_ST2084           0x02U
#define DP_HDR_EOTF_HLG                 0x03U
#define DP_HDR_EOTF_CAP_PQ              (1U << 2)
#define DP_DRM_INFOFRAME_VERSION        0x01U
#define DP_DRM_INFOFRAME_LENGTH         0x1AU

/* CTA-861 EDID Audio Capability Constants */
#define A740_DP_SAD_MAX                 8U
#define A740_DP_EDID_EXT_CTA            0x02U
#define A740_DP_EDID_EXT_DISPLAYID      0x70U
#define A740_DP_CTA_BASIC_AUDIO_BIT     0x40U
#define A740_DP_CTA_TAG_AUDIO           0x01U
#define A740_DP_CTA_TAG_SPEAKER         0x04U

#define A740_DP_AUD_FMT_LPCM            1U
#define A740_DP_AUD_FMT_AC3             2U
#define A740_DP_AUD_FMT_MPEG1           3U
#define A740_DP_AUD_FMT_MP3             4U
#define A740_DP_AUD_FMT_MPEG2           5U
#define A740_DP_AUD_FMT_AAC             6U
#define A740_DP_AUD_FMT_DTS             7U
#define A740_DP_AUD_FMT_EAC3            10U
#define A740_DP_AUD_FMT_TRUEHD          12U

#define A740_DP_AUD_RATE_32K            (1U << 0)
#define A740_DP_AUD_RATE_44K1           (1U << 1)
#define A740_DP_AUD_RATE_48K            (1U << 2)
#define A740_DP_AUD_RATE_88K2           (1U << 3)
#define A740_DP_AUD_RATE_96K            (1U << 4)
#define A740_DP_AUD_RATE_176K4          (1U << 5)
#define A740_DP_AUD_RATE_192K           (1U << 6)

#define A740_DP_AUD_BITS_16             (1U << 0)
#define A740_DP_AUD_BITS_20             (1U << 1)
#define A740_DP_AUD_BITS_24             (1U << 2)

/* Parade PS5169 Type-C USB3+DP Alt-Mode Retimer Registers (Linux mainline ps5169.c) */
#define PS5169_REG_USB_MODE         0x40U
#define PS5169_REG_AUX_ENABLE       0xA0U
#define PS5169_REG_HPD_PLUG         0xA1U
#define PS5169_REG_CHIP_ID_L        0xACU
#define PS5169_REG_CHIP_ID_H        0xADU
#define PS5169_REG_CHIP_REV_L       0xAEU
#define PS5169_REG_CHIP_REV_H       0xAFU

#define PS5169_MODE_USB_ONLY_NORM   0xC0U
#define PS5169_MODE_USB_ONLY_FLIP   0xD0U
#define PS5169_MODE_DP_4LANE_NORM   0xA0U
#define PS5169_MODE_DP_4LANE_FLIP   0xB0U
#define PS5169_MODE_DP_2LANE_NORM   0xE0U
#define PS5169_MODE_DP_2LANE_FLIP   0xF0U
#define PS5169_AUX_ENABLE_DP        0x00U
#define PS5169_AUX_DISABLE_NON_DP   0x02U
#define PS5169_HPD_PLUG_HIGH        0x04U
#define PS5169_HPD_PLUG_LOW         0x00U

/* ON Semi / Fairchild FSA4480 Type-C SBU (DP AUX) Switch on i2c_hub_2 (0x00988000) @ 0x42 */
#define SHENG_FSA4480_I2C_ADDR      0x42U
#define FSA4480_REG_DEVICE_ID       0x00U
#define FSA4480_REG_SWITCH_ENABLE   0x04U
#define FSA4480_REG_SWITCH_SELECT   0x05U
#define FSA4480_REG_SWITCH_STATUS1  0x07U
#define FSA4480_ENABLE_DEVICE       0x80U
#define FSA4480_ENABLE_SBU          0x60U
#define FSA4480_ENABLE_USB          0x18U
#define FSA4480_SEL_SBU_REVERSE     0x60U
#define FSA4480_SEL_USB             0x18U

/* DPCD standard addresses */
#define DPCD_REV                    0x00000U
#define DPCD_MAX_LINK_RATE          0x00001U
#define DPCD_MAX_LANE_COUNT         0x00002U
#define DPCD_MAX_DOWNSPREAD         0x00003U
#define DPCD_DOWNSTREAM_PORT_PRESENT 0x00005U
#define DPCD_EDP_CONFIG_CAP         0x0000DU
#define DPCD_TRAINING_AUX_RD_INT    0x0000EU
#define DPCD_EXT_CAP_PRESENT_BIT    0x80U
#define DPCD_DOWNSTREAM_PORT_0      0x00080U
#define DPCD_EXT_REV                0x02200U /* DP 1.3/1.4 Extended Receiver Capability Field */
#define DPCD_DPRX_FEATURE_ENUM      0x02210U /* DP 1.3/1.4 DPRX_FEATURE_ENUMERATION_LIST */
#define DPCD_VSC_SDP_EXT_COLORIMETRY_SUPPORTED (1U << 3)
#define DPCD_LINK_BW_SET            0x00100U
#define DPCD_LANE_COUNT_SET         0x00101U
#define DPCD_TRAINING_PATTERN_SET   0x00102U
#define DPCD_TRAINING_LANE0_SET     0x00103U
#define DPCD_DOWNSPREAD_CTRL        0x00107U
#define DPCD_MAIN_LINK_CODING_SET   0x00108U
#define DPCD_EDP_CONFIG_SET         0x0010AU
#define DPCD_SINK_COUNT             0x00200U
#define DPCD_LANE0_1_STATUS         0x00202U
#define DPCD_LANE2_3_STATUS         0x00203U
#define DPCD_LANE_ALIGN_STATUS      0x00204U
#define DPCD_SINK_STATUS            0x00205U
#define DPCD_ADJUST_REQUEST_LANE0_1 0x00206U
#define DPCD_ADJUST_REQUEST_LANE2_3 0x00207U
#define DPCD_SET_POWER              0x00600U

#define DP_SET_POWER_D0             0x01U
#define DP_SET_POWER_D3             0x02U
#define DP_SET_POWER_MASK           0x03U

#define DP_LANE_COUNT_ENHANCED_EN   0x80U
#define DP_TRAINING_PATTERN_DISABLE 0x00U
#define DP_TRAINING_PATTERN_1       0x01U
#define DP_TRAINING_PATTERN_2       0x02U
#define DP_TRAINING_PATTERN_3       0x03U
#define DP_TRAINING_PATTERN_4       0x07U
#define DP_LINK_SCRAMBLING_DISABLE  0x20U

#define DP_TRAIN_MAX_SWING_REACHED       (1U << 2)
#define DP_TRAIN_PRE_EMPHASIS_SHIFT      3U
#define DP_TRAIN_MAX_PRE_EMPHASIS_REACHED (1U << 5)
#define DP_TRAIN_LEVEL_MAX               3U

#define DP_AUX_NATIVE_WRITE         0x08U
#define DP_AUX_NATIVE_READ          0x09U
#define DP_AUX_I2C_WRITE            0x00U
#define DP_AUX_I2C_READ             0x01U
#define DP_AUX_I2C_MOT              0x04U

#define DP_LINK_RATE_RBR            0x06U  /* 1.62 Gbps */
#define DP_LINK_RATE_HBR            0x0AU  /* 2.70 Gbps */
#define DP_LINK_RATE_HBR2           0x14U  /* 5.40 Gbps */
#define DP_LINK_RATE_HBR3           0x1EU  /* 8.10 Gbps */

/* Alt-Mode IPC Shared 32-bit Packed Contract (\Callback\WinShengDpAltMode) */
#define A740_DP_ALTMODE_MAGIC           0x5AU
#define A740_DP_ALTMODE_REQ_RESYNC      0x5A000001U

#define A740_DP_MUX_NO_CONN             0U
#define A740_DP_MUX_USB3_ONLY           1U
#define A740_DP_MUX_DP_4LN              2U
#define A740_DP_MUX_USB3_DP_2LN         3U
#define A740_DP_MUX_TUNNEL              4U

#define A740_DP_IPC_PIN_NONE            0U
#define A740_DP_IPC_PIN_A               1U
#define A740_DP_IPC_PIN_B               2U
#define A740_DP_IPC_PIN_C_4LANE         3U
#define A740_DP_IPC_PIN_D_2LANE         4U
#define A740_DP_IPC_PIN_E               5U
#define A740_DP_IPC_PIN_F               6U

typedef enum _A740_DP_ORIENTATION {
    A740_DP_ORIENT_NONE = 0,
    A740_DP_ORIENT_NORMAL = 1,
    A740_DP_ORIENT_REVERSE = 2
} A740_DP_ORIENTATION;

typedef enum _A740_DP_PIN_ASSIGN {
    A740_DP_PIN_NONE = 0,
    A740_DP_PIN_C_4LANE = 1,
    A740_DP_PIN_D_2LANE = 2
} A740_DP_PIN_ASSIGN;

typedef struct _A740_DP_ALTMODE_EVENT {
    uint8_t port_idx;          /* bits [3:0] */
    uint8_t orientation;       /* bits [5:4]: 0=none, 1=normal, 2=reverse */
    uint8_t mux_ctrl;          /* bits [9:6]: 0=no_conn, 1=usb3, 2=dp4ln, 3=usb3_dp2ln, 4=tunnel */
    uint8_t dp_pin_assignment; /* bits [15:10]: 0=none, 1=A, 2=B, 3=C_4lane, 4=D_2lane, 5=E, 6=F */
    uint8_t hpd_state;         /* bit  [16]: 0=unplugged, 1=connected */
    uint8_t hpd_irq;           /* bit  [17]: 1=short HPD attention IRQ */
    uint8_t magic;             /* bits [31:24]: 0x5A */
} A740_DP_ALTMODE_EVENT;

/* SM8550 single-pixel DP interface max pixel clock (1350 MHz VCO / 2 = 675 MHz):
 * safely supports 4K@60Hz (594 MHz), 1440p@144Hz (580 MHz), and 1080p@240Hz (594 MHz). */
#define A740_DP_MAX_PIXEL_CLK_KHZ   675000U
#define A740_DP_MAX_MODES           24U

typedef struct _A740_DP_TIMING {
    uint32_t h_active;
    uint32_t h_blank;
    uint32_t h_front_porch;
    uint32_t h_sync_width;
    uint32_t v_active;
    uint32_t v_blank;
    uint32_t v_front_porch;
    uint32_t v_sync_width;
    uint32_t pixel_clk_khz;
    uint32_t refresh_hz;
    uint8_t  hsync_pos;
    uint8_t  vsync_pos;
} A740_DP_TIMING;

typedef struct _A740_DP_LINK_CAPS {
    uint8_t  dpcd_rev;
    uint8_t  max_link_rate;   /* 0x06, 0x0A, 0x14, 0x1E */
    uint8_t  max_lane_count;  /* 1, 2, or 4 */
    uint8_t  enhanced_framing;
    uint8_t  tps3_supported;
    uint8_t  tps4_supported;
    uint8_t  downspread;
    uint8_t  assr_capable;
    uint8_t  aux_rd_interval;
} A740_DP_LINK_CAPS;

typedef struct _A740_DP_AUDIO_SAD {
    uint8_t format_code;
    uint8_t max_channels;
    uint8_t rate_mask;
    uint8_t bit_depth_mask;
} A740_DP_AUDIO_SAD;

typedef struct _A740_DP_AUDIO_CAPS {
    uint8_t has_cta_ext;
    uint8_t basic_audio;
    uint8_t sad_count;
    uint8_t max_lpcm_channels;
    uint8_t lpcm_rate_mask;
    uint8_t lpcm_bits_mask;
    uint8_t speaker_alloc;
    A740_DP_AUDIO_SAD sads[A740_DP_SAD_MAX];
} A740_DP_AUDIO_CAPS;

typedef struct _A740_DP_HDR_CAPS {
    uint8_t  has_cta_colorimetry;
    uint8_t  bt2020_rgb;
    uint8_t  bt2020_ycc;
    uint8_t  has_hdr_static_meta;
    uint8_t  eotf_mask;
    uint8_t  static_meta_type1;
    uint8_t  max_lum_raw;
    uint8_t  max_fall_raw;
    uint8_t  min_lum_raw;
    uint8_t  supports_10bpc_rgb;
    uint8_t  supports_hdr10;
    uint32_t hdmi_max_tmds_mhz;
} A740_DP_HDR_CAPS;

typedef struct _A740_DP_HDR_METADATA {
    uint8_t  valid;
    uint8_t  eotf;               /* 0=SDR, 2=PQ ST 2084, 3=HLG */
    uint16_t red[2];             /* 0.00002 chromaticity units */
    uint16_t green[2];
    uint16_t blue[2];
    uint16_t white[2];
    uint16_t max_mastering_lum;  /* cd/m^2 (nits) */
    uint16_t min_mastering_lum;  /* 0.0001 cd/m^2 */
    uint16_t max_cll;            /* cd/m^2 */
    uint16_t max_fall;           /* cd/m^2 */
} A740_DP_HDR_METADATA;

typedef struct _A740_DP_COLOR_CONFIG {
    uint8_t bpc;                 /* 8 or 10 (0 treated as 8) */
    uint8_t bt2020_rgb;          /* 1 = signal BT.2020 RGB via VSC SDP */
    uint8_t hdr10_active;        /* 1 = send DRM InfoFrame SDP (0x87) */
    A740_DP_HDR_METADATA hdr_meta;
} A740_DP_COLOR_CONFIG;

typedef struct _A740_DP_STATE {
    uint8_t  hw_present;
    uint8_t  clocks_active;
    uint8_t  ps5169_present;
    uint16_t ps5169_chip_id;
    uint16_t ps5169_chip_rev;
    uint32_t dp_hw_version;
    uint8_t  connected;
    uint8_t  link_trained;
    uint8_t  stream_active;
    uint8_t  dpcd_raw[16];
    uint8_t  ds_port_present;
    uint8_t  ds_port_caps[4];
    uint8_t  dprx_feature_enum;
    uint8_t  vsc_sdp_colorimetry_supported;
    A740_DP_ORIENTATION orientation;
    A740_DP_PIN_ASSIGN  pin_assign;
    A740_DP_LINK_CAPS   caps;
    uint8_t  edid[512];
    uint32_t edid_len;
    A740_DP_TIMING active_timing;
    A740_DP_TIMING supported_modes[A740_DP_MAX_MODES];
    uint32_t supported_mode_count;
    A740_DP_AUDIO_CAPS audio_caps;
    A740_DP_HDR_CAPS   hdr_caps;
    A740_DP_COLOR_CONFIG color_cfg;
    uint8_t  active_link_rate;
    uint8_t  active_lanes;
    uint8_t  v_level;
    uint8_t  p_level;
    uint8_t  audio_enabled;
    uint32_t audio_sample_rate_hz;
    uint32_t audio_channels;
    uint32_t audio_bits;
    uint32_t audio_maud;
    uint32_t audio_naud;
    uint8_t  last_train_stage;   /* 1=phy_on, 2=link_clk, 3=cr, 4=eq */
    int8_t   last_train_sub_rc;
    uint8_t  last_lstat[6];
} A740_DP_STATE;

/* Alt-Mode IPC 32-bit packed encode/decode helpers */
uint32_t a740_dp_altmode_pack(const A740_DP_ALTMODE_EVENT *ev);
int a740_dp_altmode_unpack(uint32_t packed, A740_DP_ALTMODE_EVENT *out);
A740_DP_PIN_ASSIGN a740_dp_altmode_to_pin(const A740_DP_ALTMODE_EVENT *ev);

/* Pure mainline protocol/calculation helpers (ASan/UBSan host-testable) */
uint8_t a740_ps5169_mode_byte(A740_DP_ORIENTATION orient, A740_DP_PIN_ASSIGN pin);
uint32_t a740_dp_pack_aux_header(uint8_t cmd, uint32_t addr, uint8_t len);
int a740_dp_parse_dpcd_caps(const uint8_t dpcd[16], A740_DP_LINK_CAPS *out);
int a740_dp_select_link_config(const A740_DP_LINK_CAPS *caps, const A740_DP_TIMING *t,
                               uint8_t *out_rate, uint8_t *out_lanes);
void a740_dp_compute_mvid_nvid(uint32_t pixel_clk_khz, uint8_t link_rate_code,
                               uint32_t *out_mvid, uint32_t *out_nvid);
int a740_dp_parse_edid_preferred(const uint8_t *edid, size_t len, A740_DP_TIMING *out);
int a740_dp_timing_fits_bpp(const A740_DP_TIMING *t, uint8_t link_rate_code, uint8_t lanes,
                            uint8_t bpp, uint32_t hdmi_max_tmds_mhz);
int a740_dp_timing_fits_hw(const A740_DP_TIMING *t, uint8_t link_rate_code, uint8_t lanes);
uint32_t a740_dp_build_supported_modes(const uint8_t *edid, size_t len,
                                       uint8_t link_rate_code, uint8_t lanes,
                                       A740_DP_TIMING *out_modes, uint32_t max_modes);
int a740_dp_check_cr_done(const uint8_t link_status[6], uint8_t lanes);
int a740_dp_check_eq_done(const uint8_t link_status[6], uint8_t lanes);

/* DisplayPort HDR10 / 10-bit Colorimetry (CTA-861 EDID, VSC SDP & DRM InfoFrame SDP) */
int a740_dp_parse_edid_hdr(const uint8_t *edid, size_t len, A740_DP_HDR_CAPS *out);
uint16_t a740_dp_edid_lum_raw_to_nits(uint8_t raw);
int a740_dp_build_vsc_sdp(uint8_t bpc, uint8_t bt2020_rgb, uint32_t out_sdp[10]);
int a740_dp_build_drm_infoframe_sdp(const A740_DP_HDR_METADATA *meta, uint32_t out_sdp[10]);

/* DisplayPort Audio (CTA-861 EDID SAD, ACR M/N, SDP parity & Audio InfoFrame) */
int a740_dp_parse_edid_audio(const uint8_t *edid, size_t len, A740_DP_AUDIO_CAPS *out);
int a740_dp_calc_audio_acr(uint8_t link_rate_code, uint32_t sample_rate_hz,
                           uint32_t *out_m, uint32_t *out_n);
uint32_t a740_dp_audio_acr_ctrl_reg(uint8_t link_rate_code);
uint8_t a740_dp_sdp_parity(uint32_t data);
void a740_dp_pack_sdp_header(uint8_t hb0, uint8_t hb1, uint8_t hb2, uint8_t hb3,
                             uint32_t out_hdr[2]);
int a740_dp_build_audio_infoframe(uint32_t channels, uint32_t sample_rate_hz,
                                  uint32_t bits, uint32_t out_sdp[4]);
uint32_t a740_dp_audio_safe_to_exit_level(uint8_t lanes);

#ifdef _KERNEL_MODE
/* Kernel hardware probe, Alt-Mode IPC & lifecycle hooks called by disp.c */
VOID DpInitAndProbe(VOID);
VOID DpStop(VOID);
BOOLEAN DpIsConnected(VOID);
BOOLEAN DpGetEdid(PUCHAR OutBuf, ULONG BufLen, PULONG OutLen);
BOOLEAN DpGetHdrCaps(A740_DP_HDR_CAPS *OutCaps);
BOOLEAN DpGetPreferredTiming(A740_DP_TIMING *OutTiming);
ULONG DpGetSupportedTimings(A740_DP_TIMING *OutModes, ULONG MaxModes);
const A740_DP_STATE *DpGetState(VOID);
NTSTATUS DpSetColorConfig(uint8_t bpc, uint8_t bt2020_rgb, uint8_t hdr10_active,
                          const A740_DP_HDR_METADATA *meta);
NTSTATUS DpUpdateHdrMetadata(const A740_DP_HDR_METADATA *meta);
VOID DpQueueHdrMetadataUpdate(const A740_DP_HDR_METADATA *meta);
VOID DpQueueHdrSdpRefresh(VOID);
NTSTATUS DpStartVideoStream(const A740_DP_TIMING *Timing);
VOID DpStopVideoStream(VOID);
NTSTATUS DpAudioConfigure(uint32_t sample_rate_hz, uint32_t channels,
                          uint32_t bits, BOOLEAN enable);

/* Hotplug & safe pre-clock-gate INTF_0 quiesce callbacks exposed by disp.c for dp.c */
VOID DispNotifyDpHotplug(BOOLEAN Connected);
VOID DispDpQuiescePipelineBeforeClockGate(VOID);
BOOLEAN DispDpFlushPeriph(VOID);
#endif
