/*
 * dp.c - Mainline-based SM8550 DisplayPort Alt-Mode Controller + QMP Combo PHY + PS5169 Retimer
 *
 * Implements:
 *   1. Alt-Mode IPC Receiver (\Callback\WinShengDpAltMode + \Callback\WinShengDpAltModeReq)
 *      with dedicated PASSIVE_LEVEL system worker thread
 *   2. Parade PS5169 Type-C retimer mux configuration & chip ID probe (I2C 0x28 on QUP1 SE0 0x00A80000)
 *   3. Freestanding 1:1 Linux-mainline HW core (dp_hw_core.c): QMP v6 PHY, DISP_CC DP0 clocks,
 *      DP AUX / DPCD / EDID / DP 1.4 Link Training / MSA & TU / DPU 9.0 INTF_0
 *   4. DisplayPort Audio (CTA-861 EDID SAD, ACR M/N, SDP parity, Audio InfoFrame, auto-enable)
 *   5. Strictly clock-gated kernel MMIO & GENI I2C access (NEVER faults on gated clocks)
 */
#ifdef _KERNEL_MODE
#include "adreno740.h"
#endif
#include "dp.h"
#include "dp_hw_core.h"

/* ============================================================================
 * Alt-Mode IPC Shared 32-bit Packed Contract
 * ========================================================================== */

uint32_t a740_dp_altmode_pack(const A740_DP_ALTMODE_EVENT *ev)
{
    uint32_t v = 0U;
    if (!ev) return 0U;
    v |= ((uint32_t)ev->port_idx & 0x0FU) << 0;
    v |= ((uint32_t)ev->orientation & 0x03U) << 4;
    v |= ((uint32_t)ev->mux_ctrl & 0x0FU) << 6;
    v |= ((uint32_t)ev->dp_pin_assignment & 0x3FU) << 10;
    v |= ((uint32_t)(ev->hpd_state ? 1U : 0U)) << 16;
    v |= ((uint32_t)(ev->hpd_irq ? 1U : 0U)) << 17;
    v |= ((uint32_t)(ev->magic ? ev->magic : A740_DP_ALTMODE_MAGIC) & 0xFFU) << 24;
    return v;
}

int a740_dp_altmode_unpack(uint32_t packed, A740_DP_ALTMODE_EVENT *out)
{
    uint8_t magic;
    if (!out) return -1;
    magic = (uint8_t)((packed >> 24) & 0xFFU);
    if (magic != A740_DP_ALTMODE_MAGIC) {
        return -2;
    }
    out->port_idx          = (uint8_t)((packed >> 0) & 0x0FU);
    out->orientation       = (uint8_t)((packed >> 4) & 0x03U);
    out->mux_ctrl          = (uint8_t)((packed >> 6) & 0x0FU);
    out->dp_pin_assignment = (uint8_t)((packed >> 10) & 0x3FU);
    out->hpd_state         = (uint8_t)((packed >> 16) & 0x01U);
    out->hpd_irq           = (uint8_t)((packed >> 17) & 0x01U);
    out->magic             = magic;
    return 0;
}

A740_DP_PIN_ASSIGN a740_dp_altmode_to_pin(const A740_DP_ALTMODE_EVENT *ev)
{
    if (!ev) return A740_DP_PIN_NONE;
    if (ev->dp_pin_assignment == A740_DP_IPC_PIN_C_4LANE ||
        ev->dp_pin_assignment == A740_DP_IPC_PIN_E) {
        return A740_DP_PIN_C_4LANE;
    }
    if (ev->dp_pin_assignment == A740_DP_IPC_PIN_D_2LANE ||
        ev->dp_pin_assignment == A740_DP_IPC_PIN_F) {
        return A740_DP_PIN_D_2LANE;
    }
    if (ev->mux_ctrl == A740_DP_MUX_DP_4LN) {
        return A740_DP_PIN_C_4LANE;
    }
    if (ev->mux_ctrl == A740_DP_MUX_USB3_DP_2LN) {
        return A740_DP_PIN_D_2LANE;
    }
    return A740_DP_PIN_NONE;
}

/* ============================================================================
 * Pure Mainline Protocol & Calculation Helpers (ASan/UBSan Host-Testable)
 * ========================================================================== */

uint8_t a740_ps5169_mode_byte(A740_DP_ORIENTATION orient, A740_DP_PIN_ASSIGN pin)
{
    if (orient == A740_DP_ORIENT_REVERSE) {
        if (pin == A740_DP_PIN_C_4LANE) return PS5169_MODE_DP_4LANE_FLIP;
        if (pin == A740_DP_PIN_D_2LANE) return PS5169_MODE_DP_2LANE_FLIP;
        return PS5169_MODE_USB_ONLY_FLIP;
    }
    if (pin == A740_DP_PIN_C_4LANE) return PS5169_MODE_DP_4LANE_NORM;
    if (pin == A740_DP_PIN_D_2LANE) return PS5169_MODE_DP_2LANE_NORM;
    return PS5169_MODE_USB_ONLY_NORM;
}

uint32_t a740_dp_pack_aux_header(uint8_t cmd, uint32_t addr, uint8_t len)
{
    uint32_t b0 = (((uint32_t)cmd & 0x0FU) << 4) | ((addr >> 16) & 0x0FU);
    uint32_t b1 = (addr >> 8) & 0xFFU;
    uint32_t b2 = addr & 0xFFU;
    uint32_t b3 = (len > 0U && len <= 16U) ? (uint32_t)(len - 1U) : 0U;
    return (b0 << 24) | (b1 << 16) | (b2 << 8) | b3;
}

int a740_dp_parse_dpcd_caps(const uint8_t dpcd[16], A740_DP_LINK_CAPS *out)
{
    if (!dpcd || !out) return -1;
    uint8_t rev = dpcd[DPCD_REV];
    uint8_t rate = dpcd[DPCD_MAX_LINK_RATE];
    uint8_t lanes = dpcd[DPCD_MAX_LANE_COUNT] & 0x1FU;
    if (rev < 0x10U) return -2;
    if (rate > DP_LINK_RATE_HBR3) {
        rate = DP_LINK_RATE_HBR3; /* Clamp DP 2.0 UHBR docks to SM8550 QMP v6 max HBR3 (8.1 Gbps) */
    }
    if (rate != DP_LINK_RATE_RBR && rate != DP_LINK_RATE_HBR &&
        rate != DP_LINK_RATE_HBR2 && rate != DP_LINK_RATE_HBR3) {
        return -3;
    }
    if (lanes != 1U && lanes != 2U && lanes != 4U) return -4;
    out->dpcd_rev = rev;
    out->max_link_rate = rate;
    out->max_lane_count = lanes;
    out->enhanced_framing = (dpcd[DPCD_MAX_LANE_COUNT] & 0x80U) ? 1U : 0U;
    out->tps3_supported   = (rev >= 0x12U && (dpcd[DPCD_MAX_LANE_COUNT] & 0x40U)) ? 1U : 0U;
    out->tps4_supported   = (rev >= 0x14U && (dpcd[DPCD_MAX_DOWNSPREAD] & 0x80U)) ? 1U : 0U;
    out->downspread       = (dpcd[DPCD_MAX_DOWNSPREAD] & 0x01U) ? 1U : 0U;
    out->assr_capable     = (dpcd[DPCD_EDP_CONFIG_CAP] & 0x01U) ? 1U : 0U;
    out->aux_rd_interval  = (uint8_t)(dpcd[DPCD_TRAINING_AUX_RD_INT] & 0x7FU);
    return 0;
}

static uint32_t dp_link_rate_khz(uint8_t rate_code)
{
    switch (rate_code) {
    case DP_LINK_RATE_RBR:  return 162000U;
    case DP_LINK_RATE_HBR:  return 270000U;
    case DP_LINK_RATE_HBR2: return 540000U;
    case DP_LINK_RATE_HBR3: return 810000U;
    default:                return 0U;
    }
}

int a740_dp_select_link_config(const A740_DP_LINK_CAPS *caps, const A740_DP_TIMING *t,
                               uint8_t *out_rate, uint8_t *out_lanes)
{
    static const uint8_t kRates[4] = {
        DP_LINK_RATE_RBR, DP_LINK_RATE_HBR, DP_LINK_RATE_HBR2, DP_LINK_RATE_HBR3
    };
    static const uint8_t kLanes[3] = { 1U, 2U, 4U };

    if (!caps || !t || !out_rate || !out_lanes || t->pixel_clk_khz == 0U) return -1;

    uint64_t need_kbps = (uint64_t)t->pixel_clk_khz * 24ULL;
    for (unsigned li = 0; li < 3U; li++) {
        uint8_t lanes = kLanes[li];
        if (lanes > caps->max_lane_count) continue;
        for (unsigned ri = 0; ri < 4U; ri++) {
            uint8_t rate = kRates[ri];
            if (rate > caps->max_link_rate) continue;
            uint64_t avail_kbps = (uint64_t)dp_link_rate_khz(rate) * 8ULL * (uint64_t)lanes;
            if (avail_kbps >= need_kbps) {
                *out_rate = rate;
                *out_lanes = lanes;
                return 0;
            }
        }
    }
    return -2;
}

void a740_dp_compute_mvid_nvid(uint32_t pixel_clk_khz, uint8_t link_rate_code,
                               uint32_t *out_mvid, uint32_t *out_nvid)
{
    uint32_t lclk = dp_link_rate_khz(link_rate_code);
    uint32_t nvid = 0x8000U;
    uint32_t mvid = 0U;
    if (lclk > 0U && pixel_clk_khz > 0U) {
        mvid = (uint32_t)(((uint64_t)pixel_clk_khz * (uint64_t)nvid) / (uint64_t)lclk);
    }
    if (out_mvid) *out_mvid = mvid;
    if (out_nvid) *out_nvid = nvid;
}

static int dp_parse_dtd_18(const uint8_t d[18], A740_DP_TIMING *out)
{
    uint32_t pclk_10khz = (uint32_t)d[0] | ((uint32_t)d[1] << 8);
    if (pclk_10khz == 0U || !out) return -1;

    uint32_t h_act = (uint32_t)d[2] | (((uint32_t)(d[4] >> 4) & 0x0FU) << 8);
    uint32_t h_blk = (uint32_t)d[3] | (((uint32_t)(d[4] & 0x0FU)) << 8);
    uint32_t v_act = (uint32_t)d[5] | (((uint32_t)(d[7] >> 4) & 0x0FU) << 8);
    uint32_t v_blk = (uint32_t)d[6] | (((uint32_t)(d[7] & 0x0FU)) << 8);
    uint32_t h_fp  = (uint32_t)d[8] | (((uint32_t)(d[11] >> 6) & 0x03U) << 8);
    uint32_t h_sw  = (uint32_t)d[9] | (((uint32_t)(d[11] >> 4) & 0x03U) << 8);
    uint32_t v_fp  = ((uint32_t)(d[10] >> 4) & 0x0FU) | (((uint32_t)(d[11] >> 2) & 0x03U) << 4);
    uint32_t v_sw  = ((uint32_t)(d[10] & 0x0FU)) | (((uint32_t)(d[11] & 0x03U)) << 4);

    if (h_act < 640U || v_act < 480U || h_act > 5120U || v_act > 2880U ||
        h_blk < 32U || v_blk < 8U || (d[17] & 0x80U) != 0U /* skip interlaced */) {
        return -2;
    }
    uint64_t total_px = (uint64_t)(h_act + h_blk) * (uint64_t)(v_act + v_blk);
    uint32_t pclk_khz = pclk_10khz * 10U;
    uint32_t hz = (total_px > 0ULL) ? (uint32_t)(((uint64_t)pclk_khz * 1000ULL + total_px / 2ULL) / total_px) : 60U;
    if (hz < 24U || hz > 480U) return -3;

    out->h_active = h_act;
    out->h_blank = h_blk;
    out->h_front_porch = h_fp;
    out->h_sync_width = h_sw;
    out->v_active = v_act;
    out->v_blank = v_blk;
    out->v_front_porch = v_fp;
    out->v_sync_width = v_sw;
    out->pixel_clk_khz = pclk_khz;
    out->refresh_hz = hz;
    out->hsync_pos = (d[17] & 0x02U) ? 1U : 0U;
    out->vsync_pos = (d[17] & 0x04U) ? 1U : 0U;
    return 0;
}

int a740_dp_parse_edid_preferred(const uint8_t *edid, size_t len, A740_DP_TIMING *out)
{
    if (!edid || len < 128U || !out) return -1;
    static const uint8_t hdr[8] = { 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00 };
    for (unsigned i = 0; i < 8U; i++) {
        if (edid[i] != hdr[i]) return -2;
    }
    uint8_t sum = 0;
    for (unsigned i = 0; i < 128U; i++) sum = (uint8_t)(sum + edid[i]);
    if (sum != 0U) return -3;

    if (dp_parse_dtd_18(edid + 54, out) != 0) {
        return -4;
    }
    return 0;
}

int a740_dp_timing_fits_bpp(const A740_DP_TIMING *t, uint8_t link_rate_code, uint8_t lanes,
                            uint8_t bpp, uint32_t hdmi_max_tmds_mhz)
{
    uint32_t lclk_khz;
    if (!t || t->h_active == 0U || t->v_active == 0U || t->pixel_clk_khz == 0U ||
        (bpp != 24U && bpp != 30U)) {
        return 0;
    }
    if (t->h_active > 4096U || t->v_active > 2160U) {
        return 0;
    }
    if (t->pixel_clk_khz > A740_DP_MAX_PIXEL_CLK_KHZ) {
        return 0;
    }
    lclk_khz = dp_link_rate_khz(link_rate_code);
    if (lclk_khz == 0U || lanes == 0U || lanes > 4U) {
        return 0;
    }
    /* Uncompressed RGB (24 or 30 bpp) vs available 8b/10b link symbol bandwidth */
    if ((uint64_t)t->pixel_clk_khz * (uint64_t)bpp > (uint64_t)lclk_khz * 8ULL * (uint64_t)lanes) {
        return 0;
    }
    /* DP->HDMI protocol converter TMDS clock ceiling (e.g. 600 MHz for HDMI 2.0):
     * 8 bpc uses 1.0x pixel clock; 10 bpc uses 1.25x pixel clock. */
    if (hdmi_max_tmds_mhz > 0U) {
        uint64_t tmds_khz = (bpp == 30U)
                          ? (((uint64_t)t->pixel_clk_khz * 5ULL + 3ULL) / 4ULL)
                          : (uint64_t)t->pixel_clk_khz;
        if (tmds_khz > (uint64_t)hdmi_max_tmds_mhz * 1000ULL) {
            return 0;
        }
    }
    return 1;
}

int a740_dp_timing_fits_hw(const A740_DP_TIMING *t, uint8_t link_rate_code, uint8_t lanes)
{
    return a740_dp_timing_fits_bpp(t, link_rate_code, lanes, 24U, 0U);
}

static void dp_append_mode_unique(A740_DP_TIMING *modes, uint32_t *count, uint32_t max_modes,
                                  const A740_DP_TIMING *cand, uint8_t link_rate_code, uint8_t lanes)
{
    if (!modes || !count || !cand || *count >= max_modes) return;
    if (!a740_dp_timing_fits_hw(cand, link_rate_code, lanes)) return;
    for (uint32_t i = 0U; i < *count; i++) {
        if (modes[i].h_active == cand->h_active &&
            modes[i].v_active == cand->v_active &&
            modes[i].refresh_hz == cand->refresh_hz) {
            return;
        }
    }
    modes[(*count)++] = *cand;
}

/*
 * Parse all valid EDID DTDs (Block 0 + CTA-861 Block 1) plus safe standard/high-Hz modes
 * within the monitor's EDID max resolution & max vertical refresh rate and strictly
 * within SM8550's 675 MHz single-pixel DP clock + trained link bandwidth.
 */
uint32_t a740_dp_build_supported_modes(const uint8_t *edid, size_t len,
                                       uint8_t link_rate_code, uint8_t lanes,
                                       A740_DP_TIMING *out_modes, uint32_t max_modes)
{
    static const A740_DP_TIMING kStdModes[] = {
        /* 4K60 CVT-RB (533.250 MHz -> fits 2-lane HBR3 540 MHz & 4-lane HBR2+) */
        { 3840U, 160U,  48U, 32U, 2160U, 62U, 3U,  5U, 533250U,  60U, 1U, 0U },
        /* 4K30 CTA-861 VIC 95 (297.000 MHz -> fits 2-lane HBR2 360 MHz HDMI hubs) */
        { 3840U, 560U, 176U, 88U, 2160U, 90U, 8U, 10U, 297000U,  30U, 1U, 1U },
        /* 1440p144 CVT-RB (580.080 MHz) */
        { 2560U, 160U,  48U, 32U, 1440U, 41U, 3U,  5U, 580080U, 144U, 1U, 0U },
        /* 1440p120 CVT-RB (483.400 MHz -> fits 2-lane HBR3 540 MHz) */
        { 2560U, 160U,  48U, 32U, 1440U, 41U, 3U,  5U, 483400U, 120U, 1U, 0U },
        /* 1440p60 CVT-RB (241.500 MHz -> fits 2-lane HBR2 360 MHz) */
        { 2560U, 160U,  48U, 32U, 1440U, 41U, 3U,  5U, 241500U,  60U, 1U, 0U },
        /* 1080p240 CTA-861 (594.000 MHz -> fits 4-lane HBR2/HBR3) */
        { 1920U, 280U,  88U, 44U, 1080U, 45U, 4U,  5U, 594000U, 240U, 1U, 1U },
        /* 1080p144 CVT-RB (332.770 MHz -> fits 2-lane HBR2 360 MHz) */
        { 1920U, 160U,  48U, 32U, 1080U, 31U, 3U,  5U, 332770U, 144U, 1U, 0U },
        /* 1080p120 CTA-861 VIC 63 (297.000 MHz) */
        { 1920U, 280U,  88U, 44U, 1080U, 45U, 4U,  5U, 297000U, 120U, 1U, 1U },
        /* 1080p60 CTA-861 VIC 16 (148.500 MHz) */
        { 1920U, 280U,  88U, 44U, 1080U, 45U, 4U,  5U, 148500U,  60U, 1U, 1U },
        /* 1600x900@60 VESA DMT (108.000 MHz -> ensures selectable resolutions on 1080p monitors) */
        { 1600U, 200U,  24U, 80U,  900U, 100U, 1U, 3U, 108000U,  60U, 1U, 1U },
        /* 1280x720@60 CTA-861 VIC 4 (74.250 MHz) */
        { 1280U, 370U, 110U, 40U,  720U,  30U, 5U, 5U,  74250U,  60U, 1U, 1U },
    };
    uint32_t count = 0U;
    uint32_t max_w = 0U, max_h = 0U, max_vrate = 60U;
    uint32_t pref_w = 0U, pref_h = 0U;

    if (!out_modes || max_modes == 0U) return 0U;

    if (edid && len >= 128U) {
        static const uint8_t hdr[8] = { 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00 };
        int hdr_ok = 1;
        uint8_t sum = 0U;
        for (unsigned i = 0U; i < 8U; i++) {
            if (edid[i] != hdr[i]) hdr_ok = 0;
        }
        for (unsigned i = 0U; i < 128U; i++) sum = (uint8_t)(sum + edid[i]);

        if (hdr_ok && sum == 0U) {
            /* Scan Block 0 descriptors (4 x 18B at 54, 72, 90, 108) */
            for (unsigned off = 54U; off <= 108U; off += 18U) {
                const uint8_t *d = edid + off;
                if (d[0] == 0U && d[1] == 0U && d[2] == 0U && d[3] == 0xFDU) {
                    /* Monitor Range Limits: byte 6 = max vertical rate (Hz) */
                    uint32_t vr = (uint32_t)d[6];
                    if ((d[4] & 0x02U) != 0U) vr += 255U; /* EDID 1.4 +255 Hz offset */
                    if (vr > max_vrate && vr <= 480U) max_vrate = vr;
                } else {
                    A740_DP_TIMING t;
                    if (dp_parse_dtd_18(d, &t) == 0) {
                        if (pref_w == 0U) { pref_w = t.h_active; pref_h = t.v_active; }
                        if (t.h_active > max_w) max_w = t.h_active;
                        if (t.v_active > max_h) max_h = t.v_active;
                        if (t.refresh_hz > max_vrate) max_vrate = t.refresh_hz;
                        dp_append_mode_unique(out_modes, &count, max_modes, &t, link_rate_code, lanes);
                    }
                }
            }
            /* Scan extension blocks 1..N (CTA-861 + DisplayID 1.3/2.0 Detailed Timings) */
            for (unsigned blk_off = 128U; blk_off + 128U <= len; blk_off += 128U) {
                const uint8_t *blk = edid + blk_off;
                uint8_t csum = 0U;
                for (unsigned i = 0U; i < 128U; i++) csum = (uint8_t)(csum + blk[i]);
                if (csum != 0U) {
                    continue;
                }
                if (blk[0] == A740_DP_EDID_EXT_CTA) {
                    uint8_t dtd_off = blk[2];
                    if (dtd_off >= 4U && dtd_off <= 127U) {
                        /* Scan CTA-861 Video Data Block (tag 2) so VIC-only HDMI caps raise max_w/h/vrate */
                        unsigned pos = 4U;
                        unsigned end = (unsigned)dtd_off;
                        while (pos < end) {
                            uint8_t hdr = blk[pos++];
                            uint8_t tag = (uint8_t)((hdr >> 5) & 0x07U);
                            uint8_t db_len = (uint8_t)(hdr & 0x1FU);
                            if (pos + (unsigned)db_len > end) break;
                            if (tag == 2U) {
                                for (unsigned j = 0U; j < (unsigned)db_len; j++) {
                                    uint8_t svd = blk[pos + j];
                                    uint8_t vic = (svd >= 129U && svd <= 192U) ? (uint8_t)(svd & 0x7FU) : svd;
                                    if (vic == 95U || vic == 96U || vic == 97U || vic == 117U || vic == 118U) {
                                        if (3840U > max_w) max_w = 3840U;
                                        if (2160U > max_h) max_h = 2160U;
                                        if ((vic == 117U || vic == 118U) && 120U > max_vrate) max_vrate = 120U;
                                    } else if (vic == 63U || vic == 64U) {
                                        if (1920U > max_w) max_w = 1920U;
                                        if (1080U > max_h) max_h = 1080U;
                                        if (120U > max_vrate) max_vrate = 120U;
                                    } else if (vic == 16U || vic == 31U) {
                                        if (1920U > max_w) max_w = 1920U;
                                        if (1080U > max_h) max_h = 1080U;
                                    }
                                }
                            }
                            pos += (unsigned)db_len;
                        }
                        if (dtd_off <= 108U) {
                            for (unsigned off = (unsigned)dtd_off; off + 18U <= 127U; off += 18U) {
                                A740_DP_TIMING t;
                                if (dp_parse_dtd_18(blk + off, &t) == 0) {
                                    if (t.h_active > max_w) max_w = t.h_active;
                                    if (t.v_active > max_h) max_h = t.v_active;
                                    if (t.refresh_hz > max_vrate) max_vrate = t.refresh_hz;
                                    dp_append_mode_unique(out_modes, &count, max_modes, &t, link_rate_code, lanes);
                                }
                            }
                        }
                    }
                } else if (blk[0] == A740_DP_EDID_EXT_DISPLAYID) {
                    /* DisplayID 1.3 (Type I, tag 0x03, 10 kHz pclk) & 2.0 (Type VII, tag 0x22, 1 kHz pclk) */
                    uint8_t did_ver = blk[1];
                    uint8_t did_bytes = blk[2];
                    if (did_bytes <= 121U) {
                        uint8_t dsum = 0U;
                        for (unsigned i = 1U; i < 6U + (unsigned)did_bytes; i++) {
                            dsum = (uint8_t)(dsum + blk[i]);
                        }
                        if (dsum == 0U) {
                            unsigned pos = 5U;
                            unsigned end = 5U + (unsigned)did_bytes;
                            while (pos + 3U <= end) {
                                uint8_t tag = blk[pos];
                                uint8_t dlen = blk[pos + 2U];
                                pos += 3U;
                                if (pos + (unsigned)dlen > end) break;
                                if (tag == 0x03U || tag == 0x22U) {
                                    for (unsigned toff = 0U; toff + 20U <= (unsigned)dlen; toff += 20U) {
                                        const uint8_t *td = blk + pos + toff;
                                        uint32_t raw_pclk = (uint32_t)td[0] | ((uint32_t)td[1] << 8) | ((uint32_t)td[2] << 16);
                                        uint8_t flags = td[3];
                                        if ((flags & 0x10U) != 0U) continue; /* skip interlaced */
                                        uint32_t pclk_khz = (tag == 0x22U || did_ver >= 0x20U)
                                                          ? (raw_pclk + 1U)
                                                          : ((raw_pclk + 1U) * 10U);
                                        uint32_t h_act = ((uint32_t)td[4] | ((uint32_t)td[5] << 8)) + 1U;
                                        uint32_t h_blk = ((uint32_t)td[6] | ((uint32_t)td[7] << 8)) + 1U;
                                        uint32_t h_fp  = ((uint32_t)td[8] | (((uint32_t)(td[9] & 0x7FU)) << 8)) + 1U;
                                        uint32_t h_sw  = ((uint32_t)td[10] | ((uint32_t)td[11] << 8)) + 1U;
                                        uint32_t v_act = ((uint32_t)td[12] | ((uint32_t)td[13] << 8)) + 1U;
                                        uint32_t v_blk = ((uint32_t)td[14] | ((uint32_t)td[15] << 8)) + 1U;
                                        uint32_t v_fp  = ((uint32_t)td[16] | (((uint32_t)(td[17] & 0x7FU)) << 8)) + 1U;
                                        uint32_t v_sw  = ((uint32_t)td[18] | ((uint32_t)td[19] << 8)) + 1U;
                                        if (h_act >= 640U && v_act >= 480U && h_blk > 0U && v_blk > 0U && pclk_khz > 0U) {
                                            uint64_t tot = (uint64_t)(h_act + h_blk) * (uint64_t)(v_act + v_blk);
                                            uint32_t hz = (tot > 0ULL) ? (uint32_t)(((uint64_t)pclk_khz * 1000ULL + (tot / 2ULL)) / tot) : 60U;
                                            if (hz >= 24U && hz <= 480U) {
                                                A740_DP_TIMING t;
                                                t.h_active = h_act;
                                                t.h_blank = h_blk;
                                                t.h_front_porch = h_fp;
                                                t.h_sync_width = h_sw;
                                                t.v_active = v_act;
                                                t.v_blank = v_blk;
                                                t.v_front_porch = v_fp;
                                                t.v_sync_width = v_sw;
                                                t.pixel_clk_khz = pclk_khz;
                                                t.refresh_hz = hz;
                                                t.hsync_pos = (td[9] & 0x80U) ? 1U : 0U;
                                                t.vsync_pos = (td[17] & 0x80U) ? 1U : 0U;
                                                if (t.h_active > max_w) max_w = t.h_active;
                                                if (t.v_active > max_h) max_h = t.v_active;
                                                if (t.refresh_hz > max_vrate) max_vrate = t.refresh_hz;
                                                dp_append_mode_unique(out_modes, &count, max_modes, &t, link_rate_code, lanes);
                                            }
                                        }
                                    }
                                }
                                pos += (unsigned)dlen;
                            }
                        }
                    }
                }
            }
        }
    }

    if (max_w == 0U || max_h == 0U) {
        max_w = 1920U;
        max_h = 1080U;
    }
    /* First, if preferred EDID resolution had pclk > 675 MHz (e.g. 1080p@320Hz or 4K@160Hz),
     * prefer the highest standard mode at that exact resolution! */
    if (count == 0U && pref_w > 0U && pref_h > 0U) {
        for (size_t i = 0; i < sizeof(kStdModes) / sizeof(kStdModes[0]); i++) {
            if (kStdModes[i].h_active == pref_w && kStdModes[i].v_active == pref_h &&
                kStdModes[i].refresh_hz <= max_vrate) {
                dp_append_mode_unique(out_modes, &count, max_modes, &kStdModes[i], link_rate_code, lanes);
            }
        }
    }
    /* Append remaining standard modes <= monitor max resolution & max vertical refresh rate */
    for (size_t i = 0; i < sizeof(kStdModes) / sizeof(kStdModes[0]); i++) {
        if (kStdModes[i].h_active <= max_w && kStdModes[i].v_active <= max_h &&
            kStdModes[i].refresh_hz <= max_vrate) {
            dp_append_mode_unique(out_modes, &count, max_modes, &kStdModes[i], link_rate_code, lanes);
        }
    }
    if (count == 0U) {
        /* Absolute fallback 1080p60 */
        out_modes[count++] = kStdModes[sizeof(kStdModes) / sizeof(kStdModes[0]) - 1U];
    }
    return count;
}

static uint8_t dp_lane_status(const uint8_t link_status[6], uint8_t lane)
{
    uint8_t byte = link_status[lane >> 1];
    return (lane & 1U) ? (uint8_t)((byte >> 4) & 0x0FU) : (uint8_t)(byte & 0x0FU);
}

int a740_dp_check_cr_done(const uint8_t link_status[6], uint8_t lanes)
{
    if (!link_status || lanes == 0U || lanes > 4U) return 0;
    for (uint8_t i = 0; i < lanes; i++) {
        if ((dp_lane_status(link_status, i) & 0x01U) == 0U) return 0;
    }
    return 1;
}

int a740_dp_check_eq_done(const uint8_t link_status[6], uint8_t lanes)
{
    if (!link_status || lanes == 0U || lanes > 4U) return 0;
    if ((link_status[2] & 0x01U) == 0U) return 0; /* INTERLANE_ALIGN_DONE */
    for (uint8_t i = 0; i < lanes; i++) {
        if ((dp_lane_status(link_status, i) & 0x07U) != 0x07U) return 0; /* CR + EQ + SYM_LOCK */
    }
    return 1;
}

/* ============================================================================
 * DisplayPort Audio Core (Pure Host-Testable, Mainline dp_audio.c / dp_utils.c)
 * ========================================================================== */

static uint8_t dp_edid_checksum(const uint8_t block[128])
{
    uint8_t sum = 0U;
    for (unsigned i = 0; i < 128U; i++) {
        sum = (uint8_t)(sum + block[i]);
    }
    return sum;
}

int a740_dp_parse_edid_audio(const uint8_t *edid, size_t len, A740_DP_AUDIO_CAPS *out)
{
    static const uint8_t kEdidHdr[8] = { 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00 };

    if (!edid || len < 128U || !out) return -1;

    {
        uint8_t *p = (uint8_t *)out;
        for (size_t i = 0; i < sizeof(*out); i++) p[i] = 0U;
    }

    for (unsigned i = 0; i < 8U; i++) {
        if (edid[i] != kEdidHdr[i]) return -2;
    }
    if (dp_edid_checksum(edid) != 0U) return -3;

    uint8_t ext_count = edid[126];
    size_t max_ext = (len / 128U) - 1U;
    size_t scan_ext = (ext_count < max_ext) ? (size_t)ext_count : max_ext;

    for (size_t blk = 1U; blk <= scan_ext; blk++) {
        const uint8_t *ext = edid + blk * 128U;
        if (ext[0] != A740_DP_EDID_EXT_CTA) {
            continue;
        }
        if (dp_edid_checksum(ext) != 0U) {
            return -4;
        }
        out->has_cta_ext = 1U;
        if ((ext[3] & A740_DP_CTA_BASIC_AUDIO_BIT) != 0U) {
            out->basic_audio = 1U;
        }

        uint8_t rev = ext[1];
        uint8_t dtd_off = ext[2];
        if (rev >= 3U && dtd_off > 4U && dtd_off <= 127U) {
            size_t pos = 4U;
            while (pos < (size_t)dtd_off) {
                uint8_t hdr = ext[pos++];
                uint8_t tag = (uint8_t)((hdr >> 5) & 0x07U);
                uint8_t db_len = (uint8_t)(hdr & 0x1FU);
                if (pos + (size_t)db_len > (size_t)dtd_off) {
                    break;
                }
                if (tag == A740_DP_CTA_TAG_AUDIO) {
                    for (size_t j = 0; j + 3U <= (size_t)db_len; j += 3U) {
                        uint8_t b0 = ext[pos + j];
                        uint8_t b1 = ext[pos + j + 1U];
                        uint8_t b2 = ext[pos + j + 2U];
                        uint8_t fmt = (uint8_t)((b0 >> 3) & 0x0FU);
                        uint8_t ch  = (uint8_t)((b0 & 0x07U) + 1U);
                        uint8_t rates = (uint8_t)(b1 & 0x7FU);
                        uint8_t bits = (fmt == A740_DP_AUD_FMT_LPCM) ? (uint8_t)(b2 & 0x07U) : b2;

                        if (fmt == 0U) {
                            continue;
                        }
                        if (out->sad_count < A740_DP_SAD_MAX) {
                            A740_DP_AUDIO_SAD *sad = &out->sads[out->sad_count++];
                            sad->format_code = fmt;
                            sad->max_channels = ch;
                            sad->rate_mask = rates;
                            sad->bit_depth_mask = bits;
                        }
                        if (fmt == A740_DP_AUD_FMT_LPCM) {
                            if (ch > out->max_lpcm_channels) {
                                out->max_lpcm_channels = ch;
                            }
                            out->lpcm_rate_mask = (uint8_t)(out->lpcm_rate_mask | rates);
                            out->lpcm_bits_mask = (uint8_t)(out->lpcm_bits_mask | bits);
                        }
                    }
                } else if (tag == A740_DP_CTA_TAG_SPEAKER && db_len >= 1U) {
                    out->speaker_alloc = ext[pos];
                }
                pos += (size_t)db_len;
            }
        }
    }

    if (out->basic_audio && out->max_lpcm_channels == 0U) {
        out->max_lpcm_channels = 2U;
        out->lpcm_rate_mask = (uint8_t)(A740_DP_AUD_RATE_32K |
                                        A740_DP_AUD_RATE_44K1 |
                                        A740_DP_AUD_RATE_48K);
        out->lpcm_bits_mask = A740_DP_AUD_BITS_16;
    }

    return 0;
}

int a740_dp_calc_audio_acr(uint8_t link_rate_code, uint32_t sample_rate_hz,
                           uint32_t *out_m, uint32_t *out_n)
{
    typedef struct {
        uint32_t fs_hz;
        uint32_t m_rbr;
        uint32_t m_hbr;
        uint32_t m_hbr2;
        uint32_t m_hbr3;
    } DP_ACR_ENTRY;

    static const DP_ACR_ENTRY kAcrTable[] = {
        {  32000U,    3314U,     1988U,      994U,       663U },
        {  44100U,    4567U,     2740U,     1370U,       913U },
        {  48000U,    4971U,     2983U,     1491U,       994U },
        {  88200U,    9134U,     5481U,     2740U,      1827U },
        {  96000U,    9942U,     5965U,     2983U,      1988U },
        { 176400U,   18269U,    10961U,     5481U,      3654U },
        { 192000U,   19884U,    11930U,     5965U,      3977U },
    };

    if (!out_m || !out_n) return -1;

    for (size_t i = 0; i < sizeof(kAcrTable) / sizeof(kAcrTable[0]); i++) {
        if (kAcrTable[i].fs_hz != sample_rate_hz) {
            continue;
        }
        uint32_t m = 0U;
        switch (link_rate_code) {
        case DP_LINK_RATE_RBR:  m = kAcrTable[i].m_rbr;  break;
        case DP_LINK_RATE_HBR:  m = kAcrTable[i].m_hbr;  break;
        case DP_LINK_RATE_HBR2: m = kAcrTable[i].m_hbr2; break;
        case DP_LINK_RATE_HBR3: m = kAcrTable[i].m_hbr3; break;
        default:                return -2;
        }
        *out_m = m;
        *out_n = DP_AUDIO_ACR_NAUD_DEFAULT;
        return 0;
    }

    return -3;
}

uint32_t a740_dp_audio_acr_ctrl_reg(uint8_t link_rate_code)
{
    uint32_t select = 0U;
    switch (link_rate_code) {
    case DP_LINK_RATE_RBR:  select = 0U; break;
    case DP_LINK_RATE_HBR:  select = 1U; break;
    case DP_LINK_RATE_HBR2: select = 2U; break;
    case DP_LINK_RATE_HBR3: select = 3U; break;
    default:                select = 0U; break;
    }
    return (select << DP_AUDIO_ACR_CTRL_LINK_SHIFT) |
           DP_AUDIO_ACR_CTRL_ENABLE |
           DP_AUDIO_ACR_CTRL_GTC_EN |
           DP_AUDIO_ACR_CTRL_N_MULT_EN;
}

static uint8_t dp_sdp_get_g0(uint8_t data)
{
    uint8_t c0 = (uint8_t)((data >> 0) & 1U);
    uint8_t c1 = (uint8_t)((data >> 1) & 1U);
    uint8_t c2 = (uint8_t)((data >> 2) & 1U);
    uint8_t c3 = (uint8_t)((data >> 3) & 1U);
    uint8_t g0 = c3;
    uint8_t g1 = (uint8_t)(c0 ^ c3);
    uint8_t g2 = c1;
    uint8_t g3 = c2;
    return (uint8_t)(g0 | (g1 << 1) | (g2 << 2) | (g3 << 3));
}

static uint8_t dp_sdp_get_g1(uint8_t data)
{
    uint8_t c0 = (uint8_t)((data >> 0) & 1U);
    uint8_t c1 = (uint8_t)((data >> 1) & 1U);
    uint8_t c2 = (uint8_t)((data >> 2) & 1U);
    uint8_t c3 = (uint8_t)((data >> 3) & 1U);
    uint8_t g0 = (uint8_t)(c0 ^ c3);
    uint8_t g1 = (uint8_t)(c0 ^ c1 ^ c3);
    uint8_t g2 = (uint8_t)(c1 ^ c2);
    uint8_t g3 = (uint8_t)(c2 ^ c3);
    return (uint8_t)(g0 | (g1 << 1) | (g2 << 2) | (g3 << 3));
}

uint8_t a740_dp_sdp_parity(uint32_t data)
{
    uint8_t x0 = 0U;
    uint8_t x1 = 0U;
    uint8_t num_nibbles = ((data & 0xFF00U) != 0U) ? 8U : 2U;

    for (uint8_t i = 0U; i < num_nibbles; i++) {
        uint8_t idata = (uint8_t)((data >> (i * 4U)) & 0x0FU);
        uint8_t ci = (uint8_t)(idata ^ x1);
        x1 = (uint8_t)(x0 ^ dp_sdp_get_g1(ci));
        x0 = dp_sdp_get_g0(ci);
    }

    return (uint8_t)(x1 | (x0 << 4));
}

void a740_dp_pack_sdp_header(uint8_t hb0, uint8_t hb1, uint8_t hb2, uint8_t hb3,
                             uint32_t out_hdr[2])
{
    if (!out_hdr) return;
    out_hdr[0] = ((uint32_t)hb0) |
                 ((uint32_t)a740_dp_sdp_parity(hb0) << 8) |
                 ((uint32_t)hb1 << 16) |
                 ((uint32_t)a740_dp_sdp_parity(hb1) << 24);
    out_hdr[1] = ((uint32_t)hb2) |
                 ((uint32_t)a740_dp_sdp_parity(hb2) << 8) |
                 ((uint32_t)hb3 << 16) |
                 ((uint32_t)a740_dp_sdp_parity(hb3) << 24);
}

int a740_dp_build_audio_infoframe(uint32_t channels, uint32_t sample_rate_hz,
                                  uint32_t bits, uint32_t out_sdp[4])
{
    if (!out_sdp || channels < 2U || channels > 8U) return -1;

    uint8_t sf = 0U;
    switch (sample_rate_hz) {
    case  32000U: sf = 1U; break;
    case  44100U: sf = 2U; break;
    case  48000U: sf = 3U; break;
    case  88200U: sf = 4U; break;
    case  96000U: sf = 5U; break;
    case 176400U: sf = 6U; break;
    case 192000U: sf = 7U; break;
    default:      return -2;
    }

    uint8_t ss = 0U;
    switch (bits) {
    case 16U: ss = 1U; break;
    case 20U: ss = 2U; break;
    case 24U: ss = 3U; break;
    default:  return -3;
    }

    uint8_t ca = 0x00U;
    switch (channels) {
    case 2U: ca = 0x00U; break;
    case 3U: ca = 0x02U; break;
    case 4U: ca = 0x08U; break;
    case 5U: ca = 0x0AU; break;
    case 6U: ca = 0x0BU; break;
    case 7U: ca = 0x12U; break;
    case 8U: ca = 0x13U; break;
    default: return -1;
    }

    a740_dp_pack_sdp_header(0x00U, DP_SDP_TYPE_AUDIO_INFOFRAME, 0x1BU, (uint8_t)(0x11U << 2),
                            &out_sdp[0]);

    uint8_t db0 = (uint8_t)((A740_DP_AUD_FMT_LPCM << 4) | ((channels - 1U) & 0x07U));
    uint8_t db1 = (uint8_t)((sf << 2) | ss);
    uint8_t db2 = 0x00U;
    uint8_t db3 = ca;
    uint8_t db4 = 0x00U;

    out_sdp[2] = (uint32_t)db0 |
                 ((uint32_t)db1 << 8) |
                 ((uint32_t)db2 << 16) |
                 ((uint32_t)db3 << 24);
    out_sdp[3] = (uint32_t)db4;
    return 0;
}

uint32_t a740_dp_audio_safe_to_exit_level(uint8_t lanes)
{
    switch (lanes) {
    case 1U: return 14U;
    case 2U: return 8U;
    case 4U: return 5U;
    default: return 14U;
    }
}

uint16_t a740_dp_edid_lum_raw_to_nits(uint8_t raw)
{
    /* CTA-861-G: L = 50 * 2^(raw / 32), encoded without floating point. */
    static const uint16_t kPow2Q10[32] = {
        1024U, 1046U, 1069U, 1093U, 1117U, 1141U, 1166U, 1192U,
        1218U, 1244U, 1272U, 1299U, 1328U, 1357U, 1387U, 1417U,
        1448U, 1480U, 1512U, 1545U, 1579U, 1614U, 1649U, 1685U,
        1722U, 1760U, 1798U, 1838U, 1878U, 1919U, 1961U, 2004U
    };
    uint32_t int_exp = (uint32_t)raw >> 5;
    uint32_t frac = (uint32_t)raw & 31U;
    uint32_t nits;
    if (raw == 0U) return 0U;
    nits = (50U * (uint32_t)kPow2Q10[frac] + 512U) >> 10;
    if (int_exp >= 10U) return 10000U;
    nits <<= int_exp;
    return (nits > 10000U) ? 10000U : (uint16_t)nits;
}

int a740_dp_parse_edid_hdr(const uint8_t *edid, size_t len, A740_DP_HDR_CAPS *out)
{
    static const uint8_t kEdidHdr[8] = { 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00 };
    uint8_t edid14_10bpc = 0U;
    uint8_t hdmi_dc_30bit = 0U;
    uint32_t hdmi14_tmds = 0U;
    uint32_t hdmi20_tmds = 0U;

    if (!edid || len < 128U || !out) return -1;
    {
        uint8_t *p = (uint8_t *)out;
        for (size_t i = 0; i < sizeof(*out); i++) p[i] = 0U;
    }
    for (unsigned i = 0U; i < 8U; i++) {
        if (edid[i] != kEdidHdr[i]) return -2;
    }
    if (dp_edid_checksum(edid) != 0U) return -3;

    /* EDID 1.4+ digital input byte 20 bits[6:4]: 3=10bpc, 4=12bpc, 5=14bpc, 6=16bpc */
    if (edid[18] == 1U && edid[19] >= 4U && (edid[20] & 0x80U) != 0U) {
        uint8_t depth = (uint8_t)((edid[20] >> 4) & 0x07U);
        if (depth >= 3U && depth <= 6U) {
            edid14_10bpc = 1U;
        }
    }

    uint8_t ext_count = edid[126];
    size_t max_ext = (len / 128U) - 1U;
    size_t scan_ext = (ext_count < max_ext) ? (size_t)ext_count : max_ext;

    for (size_t blk = 1U; blk <= scan_ext; blk++) {
        const uint8_t *ext = edid + blk * 128U;
        if (ext[0] != A740_DP_EDID_EXT_CTA || dp_edid_checksum(ext) != 0U) {
            continue;
        }
        uint8_t rev = ext[1];
        uint8_t dtd_off = ext[2];
        if (rev >= 3U && dtd_off > 4U && dtd_off <= 127U) {
            size_t pos = 4U;
            while (pos < (size_t)dtd_off) {
                uint8_t hdr = ext[pos++];
                uint8_t tag = (uint8_t)((hdr >> 5) & 0x07U);
                uint8_t db_len = (uint8_t)(hdr & 0x1FU);
                if (pos + (size_t)db_len > (size_t)dtd_off) {
                    break;
                }
                if (tag == DP_CTA_TAG_VSDB && db_len >= 3U) {
                    if (ext[pos] == 0x03U && ext[pos + 1U] == 0x0CU && ext[pos + 2U] == 0x00U) {
                        if (db_len >= 6U && (ext[pos + 5U] & 0x10U) != 0U) {
                            hdmi_dc_30bit = 1U;
                        }
                        if (db_len >= 7U && ext[pos + 6U] > 0U) {
                            hdmi14_tmds = (uint32_t)ext[pos + 6U] * 5U;
                        }
                    } else if (ext[pos] == 0xD8U && ext[pos + 1U] == 0x5DU && ext[pos + 2U] == 0xC4U) {
                        if (db_len >= 5U && ext[pos + 4U] > 0U) {
                            hdmi20_tmds = (uint32_t)ext[pos + 4U] * 5U;
                        }
                    }
                } else if (tag == DP_CTA_TAG_EXTENDED && db_len >= 1U) {
                    uint8_t ext_tag = ext[pos];
                    if (ext_tag == DP_CTA_EXT_COLORIMETRY && db_len >= 3U) {
                        out->has_cta_colorimetry = 1U;
                        out->bt2020_rgb = (ext[pos + 1U] & 0x80U) ? 1U : 0U;
                        out->bt2020_ycc = (ext[pos + 1U] & 0x60U) ? 1U : 0U;
                    } else if (ext_tag == DP_CTA_EXT_HDR_STATIC_META && db_len >= 3U) {
                        out->has_hdr_static_meta = 1U;
                        out->eotf_mask = ext[pos + 1U];
                        out->static_meta_type1 = (ext[pos + 2U] & 0x01U) ? 1U : 0U;
                        out->max_lum_raw = (db_len >= 4U) ? ext[pos + 3U] : 0U;
                        out->max_fall_raw = (db_len >= 5U) ? ext[pos + 4U] : 0U;
                        out->min_lum_raw = (db_len >= 6U) ? ext[pos + 5U] : 0U;
                    }
                }
                pos += (size_t)db_len;
            }
        }
    }

    out->hdmi_max_tmds_mhz = (hdmi20_tmds != 0U) ? hdmi20_tmds : hdmi14_tmds;
    out->supports_10bpc_rgb = (edid14_10bpc || hdmi_dc_30bit) ? 1U : 0U;
    out->supports_hdr10 = (out->bt2020_rgb &&
                           (out->eotf_mask & DP_HDR_EOTF_CAP_PQ) != 0U &&
                           out->static_meta_type1 &&
                           out->supports_10bpc_rgb) ? 1U : 0U;
    return 0;
}

static void dp_pack_sdp_payload_32(const uint8_t db[32], uint32_t out_words[8])
{
    for (unsigned i = 0U; i < 8U; i++) {
        out_words[i] = ((uint32_t)db[i * 4U + 0U]) |
                       ((uint32_t)db[i * 4U + 1U] << 8) |
                       ((uint32_t)db[i * 4U + 2U] << 16) |
                       ((uint32_t)db[i * 4U + 3U] << 24);
    }
}

int a740_dp_build_vsc_sdp(uint8_t bpc, uint8_t bt2020_rgb, uint32_t out_sdp[10])
{
    uint8_t db[32];
    if (!out_sdp || (bpc != 8U && bpc != 10U)) return -1;
    for (unsigned i = 0U; i < sizeof(db); i++) db[i] = 0U;

    a740_dp_pack_sdp_header(0x00U, DP_SDP_TYPE_VSC, DP_VSC_SDP_REV_COLORIMETRY,
                            DP_VSC_SDP_LEN_COLORIMETRY, &out_sdp[0]);
    /* DP 1.4 Table 2-117: DB16 = (pixel_encoding << 4) | colorimetry; DB17 = (range << 7) | bpc */
    db[16] = bt2020_rgb ? DP_VSC_COLORIMETRY_BT2020_RGB : DP_VSC_COLORIMETRY_SRGB;
    db[17] = (bpc == 10U) ? DP_VSC_BPC_10 : DP_VSC_BPC_8;
    dp_pack_sdp_payload_32(db, &out_sdp[2]);
    return 0;
}

static void dp_put_le16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8) & 0xFFU);
}

int a740_dp_build_drm_infoframe_sdp(const A740_DP_HDR_METADATA *meta, uint32_t out_sdp[10])
{
    uint8_t db[32];
    if (!meta || !out_sdp) return -1;
    for (unsigned i = 0U; i < sizeof(db); i++) db[i] = 0U;

    /* DP 1.4 InfoFrame SDP header for CTA-861 Dynamic Range and Mastering (0x87) */
    a740_dp_pack_sdp_header(0x00U, DP_SDP_TYPE_DRM_INFOFRAME, 0x1DU, (uint8_t)(0x13U << 2),
                            &out_sdp[0]);
    db[0] = DP_DRM_INFOFRAME_VERSION;
    db[1] = DP_DRM_INFOFRAME_LENGTH;
    db[2] = meta->eotf;
    db[3] = 0x00U; /* Static Metadata Descriptor ID = Type 1 */
    /* CTA-861-G Table 30 primary order is G, B, R, W (D3DDDI is R, G, B, W!) */
    dp_put_le16(&db[4],  meta->green[0]);
    dp_put_le16(&db[6],  meta->green[1]);
    dp_put_le16(&db[8],  meta->blue[0]);
    dp_put_le16(&db[10], meta->blue[1]);
    dp_put_le16(&db[12], meta->red[0]);
    dp_put_le16(&db[14], meta->red[1]);
    dp_put_le16(&db[16], meta->white[0]);
    dp_put_le16(&db[18], meta->white[1]);
    dp_put_le16(&db[20], meta->max_mastering_lum);
    dp_put_le16(&db[22], meta->min_mastering_lum);
    dp_put_le16(&db[24], meta->max_cll);
    dp_put_le16(&db[26], meta->max_fall);
    dp_pack_sdp_payload_32(db, &out_sdp[2]);
    return 0;
}

/* Pull in freestanding 1:1 Linux-mainline hardware core (compiles in both KMD & host tests) */
#include "dp_hw_core.c"

/* ============================================================================
 * Windows ARM64 Kernel-Mode DisplayPort Driver + Alt-Mode IPC Receiver
 * ========================================================================== */
#ifdef _KERNEL_MODE

static A740_DP_STATE    g_DpState;
static KMUTEX           g_DpLock;
static BOOLEAN          g_DpLockInit = FALSE;
static KSPIN_LOCK       g_DpIpcLock;
static BOOLEAN          g_DpIpcInit = FALSE;
static volatile ULONG   g_DpPendingPacked = 0u;
static volatile BOOLEAN g_DpHasPending = FALSE;
static BOOLEAN          g_DpHasPendingHdr = FALSE;
static BOOLEAN          g_DpHasPendingHdrRefresh = FALSE;
static A740_DP_HDR_METADATA g_DpPendingHdrMeta;
static volatile LONG    g_DpHpdBounceHidden = 0;
static KEVENT           g_DpWorkEvent;
static KEVENT           g_DpStopEvent;
static PKTHREAD         g_DpWorkerThread = NULL;
static PCALLBACK_OBJECT g_DpAltModeCbObj = NULL;
static PVOID            g_DpAltModeReg = NULL;

static __inline ULONG DpRd32(volatile UCHAR *Base, ULONG Off)
{
    ULONG v;
    __dmb(_ARM64_BARRIER_SY);
    v = *(volatile ULONG *)(Base + Off);
    __dmb(_ARM64_BARRIER_SY);
    return v;
}

static __inline VOID DpWr32(volatile UCHAR *Base, ULONG Off, ULONG Val)
{
    __dmb(_ARM64_BARRIER_SY);
    *(volatile ULONG *)(Base + Off) = Val;
    __dmb(_ARM64_BARRIER_SY);
}

/* Safe clock-gated GENI I2C 1-byte register read on QUP1 SE0 (0x00A80000) for PS5169 @ 0x28 */
static BOOLEAN DpGeniI2cReadReg(volatile UCHAR *Se, UCHAR Addr, UCHAR Reg, UCHAR *OutVal)
{
    ULONG proto = (DpRd32(Se, 0x0068u) >> 8) & 0xFFu;
    ULONG ifDis = DpRd32(Se, 0x0064u);
    ULONG st = 0;

    if (proto != 3u || (ifDis & 1u) != 0u || OutVal == NULL) {
        return FALSE;
    }
    if ((DpRd32(Se, 0x0048u) & 1u) == 0u) {
        DpWr32(Se, 0x0048u, (2u << 4) | 1u);
    }
    if (DpRd32(Se, 0x0278u) == 0u) {
        DpWr32(Se, 0x0278u, (5u << 20) | (12u << 10) | 24u);
    }
    DpWr32(Se, 0x0258u, 0u);
    DpWr32(Se, 0x0260u, 0x0007F8FEu);
    DpWr32(Se, 0x0264u, 0x000FFEFEu);
    DpWr32(Se, 0x0284u, 0x0007F8FEu);
    DpWr32(Se, 0x0288u, 0x000FFEFEu);
    DpWr32(Se, 0x0254u, 0u);
    DpWr32(Se, 0x080Cu, 0u);
    DpWr32(Se, 0x0618u, 0xFFFFFFFFu);
    DpWr32(Se, 0x026Cu, 1u);
    DpWr32(Se, 0x0600u, (1u << 27) | ((ULONG)Addr << 9) | (1u << 2));
    DpWr32(Se, 0x0700u, (ULONG)Reg);
    for (ULONG p = 0; p < 400u; p++) {
        st = DpRd32(Se, 0x0610u);
        if ((st & 0x7E0Fu) != 0u) {
            DpWr32(Se, 0x0618u, st);
            break;
        }
        KeStallExecutionProcessor(10u);
    }
    if ((st & 1u) == 0u || (st & 0x7E0Eu) != 0u) {
        DpWr32(Se, 0x0604u, (1u << 2));
        KeStallExecutionProcessor(50u);
        DpWr32(Se, 0x0618u, 0xFFFFFFFFu);
        return FALSE;
    }

    DpWr32(Se, 0x0618u, 0xFFFFFFFFu);
    DpWr32(Se, 0x0270u, 1u);
    DpWr32(Se, 0x0600u, (2u << 27) | ((ULONG)Addr << 9));
    st = 0;
    for (ULONG p = 0; p < 400u; p++) {
        st = DpRd32(Se, 0x0610u);
        if ((st & 0x7E0Fu) != 0u) {
            DpWr32(Se, 0x0618u, st);
            break;
        }
        KeStallExecutionProcessor(10u);
    }
    if ((st & 1u) == 0u || (st & 0x7E0Eu) != 0u) {
        DpWr32(Se, 0x0604u, (1u << 2));
        KeStallExecutionProcessor(50u);
        DpWr32(Se, 0x0618u, 0xFFFFFFFFu);
        return FALSE;
    }
    if ((DpRd32(Se, 0x0804u) & 0x01FFFFFFu) == 0u) {
        return FALSE;
    }
    *OutVal = (UCHAR)(DpRd32(Se, 0x0780u) & 0xFFu);
    return TRUE;
}

/* Safe clock-gated GENI I2C single-byte register write {Reg, Val} on QUP1 SE0 (0x00A80000) */
static BOOLEAN DpGeniI2cWriteReg(volatile UCHAR *Se, UCHAR Addr, UCHAR Reg, UCHAR Val)
{
    ULONG proto = (DpRd32(Se, 0x0068u) >> 8) & 0xFFu;
    ULONG ifDis = DpRd32(Se, 0x0064u);
    ULONG st = 0;

    if (proto != 3u || (ifDis & 1u) != 0u) {
        return FALSE;
    }
    if ((DpRd32(Se, 0x0048u) & 1u) == 0u) {
        DpWr32(Se, 0x0048u, (2u << 4) | 1u);
    }
    if (DpRd32(Se, 0x0278u) == 0u) {
        DpWr32(Se, 0x0278u, (5u << 20) | (12u << 10) | 24u);
    }
    DpWr32(Se, 0x0258u, 0u);
    DpWr32(Se, 0x0260u, 0x0007F8FEu);
    DpWr32(Se, 0x0264u, 0x000FFEFEu);
    DpWr32(Se, 0x0254u, 0u);
    DpWr32(Se, 0x080Cu, 0u);
    DpWr32(Se, 0x0618u, 0xFFFFFFFFu);
    DpWr32(Se, 0x026Cu, 2u);
    DpWr32(Se, 0x0600u, (1u << 27) | ((ULONG)Addr << 9));
    DpWr32(Se, 0x0700u, (ULONG)Reg | ((ULONG)Val << 8));
    for (ULONG p = 0; p < 500u; p++) {
        st = DpRd32(Se, 0x0610u);
        if ((st & 0x7E0Fu) != 0u) {
            DpWr32(Se, 0x0618u, st);
            break;
        }
        KeStallExecutionProcessor(10u);
    }
    if ((st & 0x7E0Fu) == 0u) {
        DpWr32(Se, 0x0604u, (1u << 2));
        KeStallExecutionProcessor(50u);
        DpWr32(Se, 0x0618u, 0xFFFFFFFFu);
        return FALSE;
    }
    return ((st & 1u) != 0u && (st & 0x7E0Eu) == 0u) ? TRUE : FALSE;
}

typedef struct _DP_KERNEL_IO_CTX {
    volatile UCHAR *DpVa;
    volatile UCHAR *QmpVa;
    volatile UCHAR *DispCcVa;
    volatile UCHAR *GccVa;
    volatile UCHAR *Se0Va;
    BOOLEAN         Se0ClockLive;
    BOOLEAN         QmpClockLive;
} DP_KERNEL_IO_CTX;

static BOOLEAN DpEnsureQmpGccClocks(DP_KERNEL_IO_CTX *k);

static BOOLEAN DpKernelEnsureQup1Se0(DP_KERNEL_IO_CTX *k)
{
    PHYSICAL_ADDRESS pa;
    ULONG se0Cbcr = 0x80000000u;
    const ULONG kQup1Se0Votes = (1u << 18) | (1u << 19) | (1u << 20) | (1u << 21) | (1u << 22);

    if (k->Se0ClockLive && k->Se0Va != NULL) {
        return TRUE;
    }
    if (k->GccVa == NULL) {
        pa.QuadPart = 0x00100000LL;
        k->GccVa = (volatile UCHAR *)MmMapIoSpaceEx(pa, 0x60000u, PAGE_READWRITE | PAGE_NOCACHE);
        if (k->GccVa == NULL) {
            return FALSE;
        }
    }
    DpWr32(k->GccVa, 0x52008u, DpRd32(k->GccVa, 0x52008u) | kQup1Se0Votes);
    for (ULONG t = 0; t < 200u; t++) {
        se0Cbcr = DpRd32(k->GccVa, 0x18004u); /* GCC_QUPV3_WRAP1_S0_CLK_CBCR */
        if ((se0Cbcr & 0x80000000u) == 0u) break;
        KeStallExecutionProcessor(10u);
    }
    /* STRICT clock gate: NEVER touch QUP1 SE0 MMIO if CLK_OFF (bit 31) is still 1! */
    if ((se0Cbcr & 0x80000000u) != 0u) {
        return FALSE;
    }
    if (k->Se0Va == NULL) {
        pa.QuadPart = (LONGLONG)SM8550_PA_QUP1_SE0_I2C;
        k->Se0Va = (volatile UCHAR *)MmMapIoSpaceEx(pa, SM8550_SZ_QUP1_SE0_I2C, PAGE_READWRITE | PAGE_NOCACHE);
        if (k->Se0Va == NULL) {
            return FALSE;
        }
    }
    k->Se0ClockLive = TRUE;
    return TRUE;
}

static uint32_t DpKernelRd32(void *ctx, A740_DP_MMIO_REGION reg, uint32_t off)
{
    DP_KERNEL_IO_CTX *k = (DP_KERNEL_IO_CTX *)ctx;
    switch (reg) {
    case A740_DP_MMIO_DISPCC:
        return (k->DispCcVa != NULL && off < SM8550_SZ_DISP_CC) ? DpRd32(k->DispCcVa, off) : 0U;
    case A740_DP_MMIO_QMP:
        /* STRICT clock/GDSC gate: NEVER touch QMP Combo PHY (0x088E8000) unless USB3 PHY GDSC & AUX clocks are live! */
        if (k->QmpVa == NULL || off >= SM8550_SZ_QMP_COMBO_PHY || !DpEnsureQmpGccClocks(k)) return 0U;
        return DpRd32(k->QmpVa, off);
    case A740_DP_MMIO_DP:
        /* STRICT clock gate: NEVER read 0x0AE90000 unless AUX_CBCR (0x8058) CLK_OFF == 0! */
        if (k->DpVa == NULL || k->DispCcVa == NULL || off >= SM8550_SZ_DP_ALL) return 0U;
        if ((DpRd32(k->DispCcVa, DISP_CC_MDSS_DPTX0_AUX_CBCR) & 0x80000001u) != 1u) return 0U;
        return DpRd32(k->DpVa, off);
    default:
        return 0U;
    }
}

static void DpKernelWr32(void *ctx, A740_DP_MMIO_REGION reg, uint32_t off, uint32_t val)
{
    DP_KERNEL_IO_CTX *k = (DP_KERNEL_IO_CTX *)ctx;
    switch (reg) {
    case A740_DP_MMIO_DISPCC:
        if (k->DispCcVa != NULL && off < SM8550_SZ_DISP_CC) DpWr32(k->DispCcVa, off, val);
        break;
    case A740_DP_MMIO_QMP:
        if (k->QmpVa == NULL || off >= SM8550_SZ_QMP_COMBO_PHY || !DpEnsureQmpGccClocks(k)) return;
        DpWr32(k->QmpVa, off, val);
        break;
    case A740_DP_MMIO_DP:
        if (k->DpVa == NULL || k->DispCcVa == NULL || off >= SM8550_SZ_DP_ALL) return;
        if ((DpRd32(k->DispCcVa, DISP_CC_MDSS_DPTX0_AUX_CBCR) & 0x80000001u) != 1u) return;
        DpWr32(k->DpVa, off, val);
        break;
    default:
        break;
    }
}

static int DpKernelI2cRead(void *ctx, uint8_t addr, uint8_t reg, uint8_t *val)
{
    DP_KERNEL_IO_CTX *k = (DP_KERNEL_IO_CTX *)ctx;
    UCHAR v = 0;
    if (!DpKernelEnsureQup1Se0(k)) return -1;
    if (!DpGeniI2cReadReg(k->Se0Va, addr, reg, &v)) return -2;
    if (val) *val = v;
    return 0;
}

static int DpKernelI2cWrite(void *ctx, uint8_t addr, uint8_t reg, uint8_t val)
{
    DP_KERNEL_IO_CTX *k = (DP_KERNEL_IO_CTX *)ctx;
    if (!DpKernelEnsureQup1Se0(k)) return -1;
    return DpGeniI2cWriteReg(k->Se0Va, addr, reg, val) ? 0 : -2;
}

static void DpKernelUdelay(void *ctx, uint32_t us)
{
    UNREFERENCED_PARAMETER(ctx);
    if (us == 0U) return;
    if (us <= 500U || KeGetCurrentIrql() != PASSIVE_LEVEL) {
        KeStallExecutionProcessor(us);
    } else {
        LARGE_INTEGER dt;
        dt.QuadPart = -(LONGLONG)us * 10LL;
        KeDelayExecutionThread(KernelMode, FALSE, &dt);
    }
}

static VOID DpKernelIoOpen(DP_KERNEL_IO_CTX *k, A740_DP_HW_IO *io)
{
    PHYSICAL_ADDRESS pa;
    RtlZeroMemory(k, sizeof(*k));
    RtlZeroMemory(io, sizeof(*io));

    pa.QuadPart = (LONGLONG)SM8550_PA_DISP_CC;
    k->DispCcVa = (volatile UCHAR *)MmMapIoSpaceEx(pa, SM8550_SZ_DISP_CC, PAGE_READWRITE | PAGE_NOCACHE);
    pa.QuadPart = (LONGLONG)SM8550_PA_QMP_COMBO_PHY;
    k->QmpVa = (volatile UCHAR *)MmMapIoSpaceEx(pa, SM8550_SZ_QMP_COMBO_PHY, PAGE_READWRITE | PAGE_NOCACHE);
    pa.QuadPart = (LONGLONG)SM8550_PA_DP_AHB;
    k->DpVa = (volatile UCHAR *)MmMapIoSpaceEx(pa, SM8550_SZ_DP_ALL, PAGE_READWRITE | PAGE_NOCACHE);

    io->ctx = k;
    io->rd32 = DpKernelRd32;
    io->wr32 = DpKernelWr32;
    io->i2c_read = DpKernelI2cRead;
    io->i2c_write = DpKernelI2cWrite;
    io->udelay = DpKernelUdelay;
}

static VOID DpKernelIoClose(DP_KERNEL_IO_CTX *k)
{
    if (k->Se0Va != NULL) {
        MmUnmapIoSpace((PVOID)k->Se0Va, SM8550_SZ_QUP1_SE0_I2C);
        k->Se0Va = NULL;
    }
    if (k->GccVa != NULL) {
        MmUnmapIoSpace((PVOID)k->GccVa, 0x60000u);
        k->GccVa = NULL;
    }
    if (k->DpVa != NULL) {
        MmUnmapIoSpace((PVOID)k->DpVa, SM8550_SZ_DP_ALL);
        k->DpVa = NULL;
    }
    if (k->QmpVa != NULL) {
        MmUnmapIoSpace((PVOID)k->QmpVa, SM8550_SZ_QMP_COMBO_PHY);
        k->QmpVa = NULL;
    }
    if (k->DispCcVa != NULL) {
        MmUnmapIoSpace((PVOID)k->DispCcVa, SM8550_SZ_DISP_CC);
        k->DispCcVa = NULL;
    }
    k->Se0ClockLive = FALSE;
    k->QmpClockLive = FALSE;
}

static BOOLEAN DpConfigureFsa4480(A740_DP_ORIENTATION orient, A740_DP_PIN_ASSIGN pin)
{
    UCHAR curEn = 0, en = FSA4480_ENABLE_DEVICE | FSA4480_ENABLE_USB;
    UCHAR sel = FSA4480_SEL_USB;
    UCHAR rbEn = 0, rbSel = 0, rbSt = 0;

    if (pin != A740_DP_PIN_NONE) {
        en |= FSA4480_ENABLE_SBU;
        if (orient == A740_DP_ORIENT_REVERSE) {
            sel |= FSA4480_SEL_SBU_REVERSE;
        }
    }

    /* Exact 1:1 Linux drivers/usb/typec/mux/fsa4480.c fsa4480_set() */
    if (DispI2cHub2ReadReg(SHENG_FSA4480_I2C_ADDR, FSA4480_REG_SWITCH_ENABLE, &curEn) &&
        (curEn & FSA4480_ENABLE_SBU) != 0U) {
        (VOID)DispI2cHub2WriteReg(SHENG_FSA4480_I2C_ADDR, FSA4480_REG_SWITCH_ENABLE,
                                  (UCHAR)(curEn & ~FSA4480_ENABLE_SBU));
        KeStallExecutionProcessor(50u);
    }

    if (!DispI2cHub2WriteReg(SHENG_FSA4480_I2C_ADDR, FSA4480_REG_SWITCH_SELECT, sel) ||
        !DispI2cHub2WriteReg(SHENG_FSA4480_I2C_ADDR, FSA4480_REG_SWITCH_ENABLE, en)) {
        LogPrint("dp: WARNING FSA4480 @0x42 I2C write failed (orient=%u pin=%u)\n",
                 (ULONG)orient, (ULONG)pin);
        return FALSE;
    }

    if ((en & FSA4480_ENABLE_SBU) != 0U) {
        KeStallExecutionProcessor(50u);
    }

    (VOID)DispI2cHub2ReadReg(SHENG_FSA4480_I2C_ADDR, FSA4480_REG_SWITCH_ENABLE, &rbEn);
    (VOID)DispI2cHub2ReadReg(SHENG_FSA4480_I2C_ADDR, FSA4480_REG_SWITCH_SELECT, &rbSel);
    (VOID)DispI2cHub2ReadReg(SHENG_FSA4480_I2C_ADDR, FSA4480_REG_SWITCH_STATUS1, &rbSt);
    LogPrint("dp: FSA4480 orient=%u pin=%u -> en=0x%02x(rb=0x%02x) sel=0x%02x(rb=0x%02x) st1=0x%02x\n",
             (ULONG)orient, (ULONG)pin, (ULONG)en, (ULONG)rbEn, (ULONG)sel, (ULONG)rbSel, (ULONG)rbSt);
    return TRUE;
}

static VOID DpEnsurePs5169Init(const A740_DP_HW_IO *io)
{
    static const struct { uint8_t reg; uint8_t val; } kInitTbl[] = {
        { 0x8DU, 0x01U }, { 0x90U, 0x01U },
        { 0x51U, 0x87U }, { 0x50U, 0x20U }, { 0x54U, 0x11U }, { 0x5DU, 0x66U },
        { 0x52U, 0x50U }, { 0x55U, 0x00U }, { 0x56U, 0x00U }, { 0x57U, 0x00U },
        { 0x58U, 0x00U }, { 0x59U, 0x00U }, { 0x5AU, 0x00U }, { 0x5BU, 0x00U },
        { 0x5EU, 0x06U }, { 0x5FU, 0x00U }, { 0x60U, 0x00U }, { 0x61U, 0x03U },
        { 0x65U, 0x40U }, { 0x66U, 0x00U }, { 0x67U, 0x03U }, { 0x75U, 0x0CU },
        { 0x77U, 0x00U }, { 0x78U, 0x7CU },
    };
    uint8_t r40 = 0xFFU, r8d = 0xFFU, r90 = 0xFFU, ra0 = 0xFFU, ra1 = 0xFFU;

    if (!io || !io->i2c_read || !io->i2c_write) return;
    (VOID)io->i2c_read(io->ctx, SHENG_PS5169_I2C_ADDR, 0x40U, &r40);
    (VOID)io->i2c_read(io->ctx, SHENG_PS5169_I2C_ADDR, 0x8DU, &r8d);
    (VOID)io->i2c_read(io->ctx, SHENG_PS5169_I2C_ADDR, 0x90U, &r90);
    (VOID)io->i2c_read(io->ctx, SHENG_PS5169_I2C_ADDR, 0xA0U, &ra0);
    (VOID)io->i2c_read(io->ctx, SHENG_PS5169_I2C_ADDR, 0xA1U, &ra1);

    if (r8d != 0x01U || r90 != 0x01U) {
        for (size_t i = 0; i < sizeof(kInitTbl) / sizeof(kInitTbl[0]); i++) {
            (VOID)io->i2c_write(io->ctx, SHENG_PS5169_I2C_ADDR, kInitTbl[i].reg, kInitTbl[i].val);
        }
        LogPrint("dp: PS5169 init applied (was 40=%02x 8d=%02x 90=%02x a0=%02x a1=%02x)\n",
                 r40, r8d, r90, ra0, ra1);
    }
}

static BOOLEAN DpEnsureQmpGccClocks(DP_KERNEL_IO_CTX *k)
{
    PHYSICAL_ADDRESS pa;
    if (k->QmpClockLive && k->GccVa != NULL) {
        return TRUE;
    }
    if (k->GccVa == NULL) {
        pa.QuadPart = 0x00100000LL;
        k->GccVa = (volatile UCHAR *)MmMapIoSpaceEx(pa, 0x60000u, PAGE_READWRITE | PAGE_NOCACHE);
        if (k->GccVa == NULL) return FALSE;
    }

    ULONG gdscr  = DpRd32(k->GccVa, 0x50018u); /* GCC USB3_PHY_GDSC */
    ULONG aux    = DpRd32(k->GccVa, 0x39060u); /* GCC_USB3_PRIM_PHY_AUX_CBCR */
    ULONG comAux = DpRd32(k->GccVa, 0x39064u); /* GCC_USB3_PRIM_PHY_COM_AUX_CBCR */
    ULONG pipe   = DpRd32(k->GccVa, 0x39068u); /* GCC_USB3_PRIM_PHY_PIPE_CBCR */

    if ((gdscr & 0x80000000u) == 0u) {
        DpWr32(k->GccVa, 0x50018u, gdscr & ~1u);
        for (ULONG t = 0; t < 500u; t++) {
            gdscr = DpRd32(k->GccVa, 0x50018u);
            if ((gdscr & 0x80000000u) != 0u) break;
            KeStallExecutionProcessor(10u);
        }
    }
    if ((aux & 0x80000000u) != 0u) {
        DpWr32(k->GccVa, 0x39060u, aux | 1u);
        for (ULONG t = 0; t < 200u; t++) {
            aux = DpRd32(k->GccVa, 0x39060u);
            if ((aux & 0x80000000u) == 0u) break;
            KeStallExecutionProcessor(10u);
        }
    }
    if ((comAux & 0x80000000u) != 0u) {
        DpWr32(k->GccVa, 0x39064u, comAux | 1u);
        for (ULONG t = 0; t < 200u; t++) {
            comAux = DpRd32(k->GccVa, 0x39064u);
            if ((comAux & 0x80000000u) == 0u) break;
            KeStallExecutionProcessor(10u);
        }
    }
    BOOLEAN ok = (BOOLEAN)((gdscr & 0x80000000u) != 0u &&
                           (aux & 0x80000000u) == 0u &&
                           (comAux & 0x80000000u) == 0u);
    k->QmpClockLive = ok;
    LogPrint("dp: GCC QMP gdscr=%08x aux=%08x comAux=%08x pipe=%08x ok=%u\n",
             gdscr, aux, comAux, pipe, ok ? 1u : 0u);
    return ok;
}

/*
 * Check whether SM8550 DWC3 USB30 host controller (0x0A600000) is active with
 * an attached/training USB 2.0 (PORTSC0) or USB 3.0 (PORTSC1) hub/device.
 *
 * CRITICAL SM8550 COEXISTENCE INVARIANT:
 * Under Windows inbox usbxhci.sys, clearing QMP_DP_COM_USB3_MODE (Pin C 4-lane
 * DP-only) stops QMP's 125 MHz usb3_phy_pipe_clk. If a USB hub/device is
 * attached or training (e.g. a USB-C monitor's built-in TI TUSB8041 hub
 * carrying keyboard/mouse or a USB-C dock), usbxhci.sys issues USBCMD.HCRST
 * when the USB3 link drops, which times out without pipe_clk (Event 14 / Code
 * 43) and powers down DWC3, killing BOTH USB 3.0 and USB 2.0 permanently until
 * reboot. Using Pin D (QMP USB3_MODE|DP_MODE, 2-lane DP on TX2/RX2 + live USB3
 * PHY on TX1/RX1) keeps the native 125 MHz pipe_clk running continuously while
 * driving 1080p60/1440p60/4K30 (HBR2) or 4K60 (HBR3).
 */
static BOOLEAN DpDetectUsbDeviceAttached(DP_KERNEL_IO_CTX *k)
{
    PHYSICAL_ADDRESS pa;
    volatile UCHAR *dwc3;
    ULONG mstr, snps, cmd, p0, p1, p1Pls;
    BOOLEAN attached = FALSE;

    if (!k || k->GccVa == NULL) {
        return FALSE;
    }

    mstr = DpRd32(k->GccVa, 0x39018u); /* GCC_USB30_PRIM_MASTER_CBCR */
    if ((mstr & 0x80000001u) != 0x00000001u) {
        LogPrint("dp: DWC3 USB check mstr=%08x (clock off -> pure DP ok)\n", mstr);
        return FALSE;
    }

    pa.QuadPart = 0x0A600000LL;
    dwc3 = (volatile UCHAR *)MmMapIoSpaceEx(pa, 0x10000u, PAGE_READWRITE | PAGE_NOCACHE);
    if (dwc3 == NULL) {
        return FALSE;
    }

    snps = DpRd32(dwc3, 0xC120u); /* DWC3_GSNPSID */
    cmd  = DpRd32(dwc3, 0x0020u); /* xHCI USBCMD */
    p0   = DpRd32(dwc3, 0x0420u); /* xHCI PORTSC0 (USB 2.0) */
    p1   = DpRd32(dwc3, 0x0430u); /* xHCI PORTSC1 (USB 3.0) */
    MmUnmapIoSpace((PVOID)dwc3, 0x10000u);

    p1Pls = (p1 >> 5) & 0xFu;
    /* Treat real USB2/USB3 connection (CCS=1) or active USB3 link (U0..U3) as attached.
     * Do NOT treat empty port Polling (PLS=7) or Inactive (PLS=6) with CCS=0 as attached,
     * otherwise pure Pin C 4K60 DP cables falsely downgrade to 2-lane 4K30! */
    if (snps != 0u && snps != 0xFFFFFFFFu &&
        ((p0 & 1u) != 0u || (p1 & 1u) != 0u || p1Pls <= 3u)) {
        attached = TRUE;
    }
    LogPrint("dp: DWC3 USB check mstr=%08x snps=%08x cmd=%08x p0=%08x p1=%08x(pls=%u) attached=%u\n",
             mstr, snps, cmd, p0, p1, p1Pls, attached ? 1u : 0u);
    return attached;
}

static VOID DpProcessAltModeEvent(const A740_DP_ALTMODE_EVENT *ev)
{
    DP_KERNEL_IO_CTX kctx;
    A740_DP_HW_IO io;
    A740_DP_ORIENTATION orient = A740_DP_ORIENT_NONE;
    A740_DP_PIN_ASSIGN pin;
    BOOLEAN wasConnected;
    BOOLEAN notifyHpd = FALSE;
    BOOLEAN notifyState = FALSE;

    if (ev->orientation == 1U) orient = A740_DP_ORIENT_NORMAL;
    else if (ev->orientation == 2U) orient = A740_DP_ORIENT_REVERSE;
    pin = a740_dp_altmode_to_pin(ev);

    LogPrint("dp: altmode event port=%u orient=%u mux=%u pin=%u(mapped=%u) hpd=%u irq=%u\n",
             ev->port_idx, ev->orientation, ev->mux_ctrl, ev->dp_pin_assignment,
             (ULONG)pin, ev->hpd_state, ev->hpd_irq);

    /* CRITICAL SM8550 HARDWARE ORDERING:
     * MUST stop DPU9 INTF_0 and wait 1 full frame BEFORE gating DISP_CC DPTX0 clocks,
     * resetting DP controller/PHY, or re-training QMP PHY! Gating PIXEL0/LINK clocks
     * while INTF_0_TIMING_ENGINE_EN==1 hard-hangs the MDSS bus!
     * Also done OUTSIDE g_DpLock to preserve lock order (g_ScanLock never nested under g_DpLock).
     * Never quiesce or tear down an already-locked link on a redundant hpd=1 re-assert with the
     * same orientation/pin (e.g. USB-C PD power/VDM status resync from QcomUsb); verify DPCD link
     * status + EDID non-destructively first so live fullscreen apps don't black-flash or resize! */
    BOOLEAN pinMatchesActive = (pin == g_DpState.pin_assign) ||
                               (pin == A740_DP_PIN_C_4LANE && g_DpState.pin_assign == A740_DP_PIN_D_2LANE);
    BOOLEAN isShortIrq = (ev->hpd_state != 0U && pin != A740_DP_PIN_NONE &&
                          ev->hpd_irq != 0U && g_DpState.connected != 0U && g_DpState.link_trained != 0U);
    BOOLEAN isSameActiveLink = (ev->hpd_state != 0U && pin != A740_DP_PIN_NONE &&
                                g_DpState.connected != 0U && g_DpState.link_trained != 0U &&
                                orient == g_DpState.orientation && pinMatchesActive);
    if (!isShortIrq && !isSameActiveLink) {
        DispDpQuiescePipelineBeforeClockGate();
    }

    KeWaitForSingleObject(&g_DpLock, Executive, KernelMode, FALSE, NULL);
    wasConnected = g_DpState.connected ? TRUE : FALSE;
    DpKernelIoOpen(&kctx, &io);

    if (ev->hpd_state == 0U || pin == A740_DP_PIN_NONE) {
        /* Unplug / switch back to USB-only (INTF_0 already quiesced above!) */
        g_DpState.orientation = orient;
        g_DpState.pin_assign = A740_DP_PIN_NONE;
        g_DpState.supported_mode_count = 0U;
        if (wasConnected || g_DpState.link_trained || g_DpState.stream_active) {
            a740_dp_ctrl_teardown(&io, &g_DpState);
            notifyHpd = TRUE;
            notifyState = FALSE;
        } else {
            (void)a740_ps5169_configure(&io, orient, A740_DP_PIN_NONE, 0U);
        }
        (VOID)DpConfigureFsa4480(orient, A740_DP_PIN_NONE);
        LogPrint("dp: unplugged -> PS5169+FSA4480 USB-only, DP PHY & clocks torn down\n");
    } else if ((ev->hpd_irq != 0U || (orient == g_DpState.orientation && pinMatchesActive)) &&
               wasConnected && g_DpState.link_trained) {
        /* Short HPD IRQ or redundant hpd=1 re-assert on an already-trained link:
         * Verify DPCD link status non-destructively first; only quiesce INTF_0 & retrain if link
         * actually dropped, and only bounce HPD if EDID actually changed! */
        uint8_t lstat[6] = { 0 };
        int dpcdRc = a740_dp_dpcd_read(&io, DPCD_LANE0_1_STATUS, lstat, 6U);
        if (dpcdRc != 0 || !a740_dp_check_eq_done(lstat, g_DpState.active_lanes)) {
            uint8_t maxPinLanes = (g_DpState.pin_assign == A740_DP_PIN_C_4LANE) ? 4U : 2U;
            LogPrint("dp: %s -> link lost (rc=%d lstat=%02x.%02x.%02x.%02x.%02x.%02x lanes=%u), quiescing INTF_0 & retraining...\n",
                     ev->hpd_irq ? "short HPD IRQ" : "re-assert hpd=1", dpcdRc,
                     lstat[0], lstat[1], lstat[2], lstat[3], lstat[4], lstat[5],
                     g_DpState.active_lanes);
            DpKernelIoClose(&kctx);
            KeReleaseMutex(&g_DpLock, FALSE);

            DispDpQuiescePipelineBeforeClockGate();

            KeWaitForSingleObject(&g_DpLock, Executive, KernelMode, FALSE, NULL);
            DpKernelIoOpen(&kctx, &io);
            /* Stop DISP_CC link/pixel clocks and reset DP controller+PHY before
             * reprogramming QMP DP PLL so short-HPD retrain succeeds reliably. */
            a740_dispcc_disable_dp_clks(&io, 0U);
            g_DpState.stream_active = 0U;
            g_DpState.audio_enabled = 0U;
            a740_dp_ctrl_reset(&io);
            a740_dp_ctrl_phy_reset(&io);
            DpEnsureQmpGccClocks(&kctx);
            (void)a740_qmp_dp_com_init(&io, g_DpState.orientation, g_DpState.pin_assign);
            a740_qmp_v4_dp_aux_init(&io);
            a740_dp_aux_init_hw(&io);
            int rtRc = a740_dp_ctrl_train_link(&io, &g_DpState, maxPinLanes);
            LogPrint("dp: retrain result rc=%d rate=0x%02x lanes=%u\n",
                     rtRc, g_DpState.active_link_rate, g_DpState.active_lanes);
            if (rtRc == 0) {
                uint32_t edidLen = 0U;
                if (a740_dp_edid_read(&io, g_DpState.edid, sizeof(g_DpState.edid), &edidLen) == 0 &&
                    edidLen >= 128U) {
                    g_DpState.edid_len = edidLen;
                    (void)a740_dp_parse_edid_audio(g_DpState.edid, edidLen, &g_DpState.audio_caps);
                    (void)a740_dp_parse_edid_hdr(g_DpState.edid, edidLen, &g_DpState.hdr_caps);
                }
                g_DpState.supported_mode_count = a740_dp_build_supported_modes(
                    g_DpState.edid, g_DpState.edid_len,
                    g_DpState.active_link_rate, g_DpState.active_lanes,
                    g_DpState.supported_modes, A740_DP_MAX_MODES);
                g_DpState.active_timing = g_DpState.supported_modes[0];
                notifyHpd = TRUE;
                notifyState = TRUE;
            } else {
                a740_dp_ctrl_teardown(&io, &g_DpState);
                notifyHpd = TRUE;
                notifyState = FALSE;
            }
        } else {
            /* Link stayed trained, but Dual-Mode monitors (e.g. 4K160 <-> 1080p320) can change EDID
             * across an HPD event: re-read EDID and bounce HPD ONLY if the EDID changed! */
            uint8_t newEdid[512];
            uint32_t newLen = 0U;
            BOOLEAN edidChanged = FALSE;
            RtlZeroMemory(newEdid, sizeof(newEdid));
            if (a740_dp_edid_read(&io, newEdid, sizeof(newEdid), &newLen) == 0 && newLen >= 128U) {
                if (newLen != g_DpState.edid_len ||
                    RtlCompareMemory(newEdid, g_DpState.edid, newLen) != newLen) {
                    RtlCopyMemory(g_DpState.edid, newEdid, newLen);
                    g_DpState.edid_len = newLen;
                    (void)a740_dp_parse_edid_audio(g_DpState.edid, newLen, &g_DpState.audio_caps);
                    (void)a740_dp_parse_edid_hdr(g_DpState.edid, newLen, &g_DpState.hdr_caps);
                    g_DpState.supported_mode_count = a740_dp_build_supported_modes(
                        g_DpState.edid, g_DpState.edid_len,
                        g_DpState.active_link_rate, g_DpState.active_lanes,
                        g_DpState.supported_modes, A740_DP_MAX_MODES);
                    g_DpState.active_timing = g_DpState.supported_modes[0];
                    notifyHpd = TRUE;
                    notifyState = TRUE;
                    edidChanged = TRUE;
                    LogPrint("dp: %s -> EDID changed (%uB modes=%u pref=%ux%u@%uHz), bouncing HPD\n",
                             ev->hpd_irq ? "short HPD IRQ" : "re-assert hpd=1",
                             newLen, g_DpState.supported_mode_count,
                             g_DpState.active_timing.h_active, g_DpState.active_timing.v_active,
                             g_DpState.active_timing.refresh_hz);
                }
            }
            if (!edidChanged && ev->hpd_irq == 0U) {
                LogPrint("dp: redundant hpd=1 (orient=%u pin=%u eff=%u) while link locked & EDID unchanged -> ignored\n",
                         (ULONG)orient, (ULONG)pin, (ULONG)g_DpState.pin_assign);
            }
        }
    } else {
        /* Connected DP Alt-Mode bring-up (INTF_0 already quiesced above!) */
        A740_DP_PIN_ASSIGN effPin = pin;
        uint8_t maxPinLanes = (pin == A740_DP_PIN_C_4LANE) ? 4U : 2U;
        BOOLEAN triedCoex2Lane = FALSE;

        if (wasConnected || g_DpState.stream_active) {
            /* Cleanly tear down previous stream/clocks on rapid dual-mode HPD re-assert */
            a740_dp_ctrl_teardown(&io, &g_DpState);
        }
        g_DpState.orientation = orient;
        g_DpState.pin_assign = effPin;

        if (a740_dispcc_enable_aux_clk(&io) == 0) {
            g_DpState.clocks_active = 1U;
            g_DpState.dp_hw_version = DpKernelRd32(&kctx, A740_DP_MMIO_DP, DP_REG_HW_VERSION);
            g_DpState.hw_present = (g_DpState.dp_hw_version != 0U && g_DpState.dp_hw_version != 0xFFFFFFFFU) ? 1U : 0U;

            if (g_DpState.hw_present) {
                /* 1. Reset DP controller and DP PHY BEFORE configuring QMP DP PHY! */
                a740_dp_ctrl_reset(&io);
                a740_dp_ctrl_phy_reset(&io);

                /* 2. Enable QMP GCC clocks/GDSC and check if a USB hub/device is active on DWC3 */
                DpEnsureQmpGccClocks(&kctx);
                if (effPin == A740_DP_PIN_C_4LANE && DpDetectUsbDeviceAttached(&kctx)) {
                    effPin = A740_DP_PIN_D_2LANE;
                    maxPinLanes = 2U;
                    triedCoex2Lane = TRUE;
                    g_DpState.pin_assign = effPin;
                    LogPrint("dp: USB device active on DWC3 -> using QMP Pin D (2-lane DP + 125MHz pipe_clk) with PS5169 Pin %u\n",
                             (ULONG)pin);
                }

                /* Route SBU AUX (FSA4480) & SS lanes (PS5169):
                 * Program PS5169 with the PD-negotiated `pin` (e.g. Pin C -> 0xA0/0xB0) rather than
                 * forcing 0xE0/0xF0 when the sink negotiated Pin C (4-lane DP), so QMP USB3 RX is
                 * isolated from the sink's DP Lane 2/3 termination (which otherwise traps PORTSC1
                 * in SS.Inactive -> Warm Port Reset storms -> VID_0000&PID_0007 -> USB hub hang).
                 * DP Lane 0/1 routing on TX2/RX2 is identical in 0xA0/0xB0 and 0xE0/0xF0. */
                (VOID)DpConfigureFsa4480(orient, effPin);
                DpEnsurePs5169Init(&io);
                if (a740_ps5169_configure(&io, orient, pin, 1U) != 0) {
                    LogPrint("dp: WARNING PS5169 I2C write failed (continuing)\n");
                }

                /* 3. Configure QMP DP_COM + QMP v4/v6 DP AUX PHY (AFTER dp_ctrl_phy_reset!) */
                (void)a740_qmp_dp_com_init(&io, orient, effPin);
                a740_qmp_v4_dp_aux_init(&io);

                /* 4. Enable DP AUX controller */
                a740_dp_aux_init_hw(&io);

                int rc = a740_dp_ctrl_train_link(&io, &g_DpState, maxPinLanes);
                if (rc != 0 && triedCoex2Lane) {
                    /* When a USB hub/device is active on DWC3, NEVER switch QMP to Pin C DP-only
                     * (0x02 kills the 125 MHz USB3 pipe_clk and freezes DWC3 keyboard/mouse!).
                     * Retry Pin D 2-lane once after clean DP controller+PHY reset instead. */
                    LogPrint("dp: Pin D 2-lane coexistence training failed (rc=%d stage=%u sub=%d lstat=%02x.%02x.%02x) -> retrying Pin D (preserving USB pipe_clk)\n",
                             rc, (ULONG)g_DpState.last_train_stage, (LONG)g_DpState.last_train_sub_rc,
                             g_DpState.last_lstat[0], g_DpState.last_lstat[1], g_DpState.last_lstat[2]);
                    a740_dispcc_disable_dp_clks(&io, 0U);
                    a740_dp_ctrl_reset(&io);
                    a740_dp_ctrl_phy_reset(&io);
                    (void)a740_ps5169_configure(&io, orient, pin, 1U);
                    (void)a740_qmp_dp_com_init(&io, orient, effPin);
                    a740_qmp_v4_dp_aux_init(&io);
                    a740_dp_aux_init_hw(&io);
                    rc = a740_dp_ctrl_train_link(&io, &g_DpState, maxPinLanes);
                }
                if (rc == 0) {
                    uint32_t edidLen = 0U;
                    if (a740_dp_edid_read(&io, g_DpState.edid, sizeof(g_DpState.edid), &edidLen) == 0 &&
                        edidLen >= 128U) {
                        g_DpState.edid_len = edidLen;
                        (void)a740_dp_parse_edid_audio(g_DpState.edid, edidLen, &g_DpState.audio_caps);
                        (void)a740_dp_parse_edid_hdr(g_DpState.edid, edidLen, &g_DpState.hdr_caps);
                    } else {
                        g_DpState.edid_len = 0U;
                        RtlZeroMemory(&g_DpState.hdr_caps, sizeof(g_DpState.hdr_caps));
                    }
                    RtlZeroMemory(&g_DpState.color_cfg, sizeof(g_DpState.color_cfg));
                    LogPrint("dp: HDR caps bt2020=%u eotf=0x%02x sm1=%u bpc10=%u hdr10=%u vscSup=%u feat2210=0x%02x ds=%u(%02x.%02x.%02x.%02x) maxLum=%u maxFall=%u hdmiMaxTmds=%uMHz\n",
                             g_DpState.hdr_caps.bt2020_rgb, g_DpState.hdr_caps.eotf_mask,
                             g_DpState.hdr_caps.static_meta_type1, g_DpState.hdr_caps.supports_10bpc_rgb,
                             g_DpState.hdr_caps.supports_hdr10,
                             g_DpState.vsc_sdp_colorimetry_supported, g_DpState.dprx_feature_enum,
                             g_DpState.ds_port_present,
                             g_DpState.ds_port_caps[0], g_DpState.ds_port_caps[1],
                             g_DpState.ds_port_caps[2], g_DpState.ds_port_caps[3],
                             (ULONG)a740_dp_edid_lum_raw_to_nits(g_DpState.hdr_caps.max_lum_raw),
                             (ULONG)a740_dp_edid_lum_raw_to_nits(g_DpState.hdr_caps.max_fall_raw),
                             g_DpState.hdr_caps.hdmi_max_tmds_mhz);
                    g_DpState.supported_mode_count = a740_dp_build_supported_modes(
                        g_DpState.edid, g_DpState.edid_len,
                        g_DpState.active_link_rate, g_DpState.active_lanes,
                        g_DpState.supported_modes, A740_DP_MAX_MODES);
                    g_DpState.active_timing = g_DpState.supported_modes[0];
                    g_DpState.connected = 1U;
                    notifyHpd = TRUE;
                    notifyState = TRUE;
                    LogPrint("dp: LINK TRAINED ver=0x%08x rate=0x%02x lanes=%u(pinMax=%u) dpcd=%02x.%02x.%02x.%02x.e=%02x(tps3=%u,tps4=%u) edid=%uB modes=%u pref=%ux%u@%uHz(pclk=%ukHz) audio=%u\n",
                             g_DpState.dp_hw_version,
                             g_DpState.active_link_rate, g_DpState.active_lanes, maxPinLanes,
                             g_DpState.dpcd_raw[0], g_DpState.dpcd_raw[1],
                             g_DpState.dpcd_raw[2], g_DpState.dpcd_raw[3],
                             g_DpState.dpcd_raw[DPCD_TRAINING_AUX_RD_INT],
                             g_DpState.caps.tps3_supported, g_DpState.caps.tps4_supported,
                             g_DpState.edid_len,
                             g_DpState.supported_mode_count,
                             g_DpState.active_timing.h_active, g_DpState.active_timing.v_active,
                             g_DpState.active_timing.refresh_hz, g_DpState.active_timing.pixel_clk_khz,
                             (g_DpState.audio_caps.basic_audio || g_DpState.audio_caps.max_lpcm_channels > 0U) ? 1U : 0U);
                    for (uint32_t mi = 0U; mi < g_DpState.supported_mode_count; mi++) {
                        const A740_DP_TIMING *mt = &g_DpState.supported_modes[mi];
                        LogPrint("dp: mode[%u] %ux%u@%uHz pclk=%u hb=%u/%u/%u vb=%u/%u/%u pol=%u/%u\n",
                                 mi, mt->h_active, mt->v_active, mt->refresh_hz, mt->pixel_clk_khz,
                                 mt->h_blank, mt->h_front_porch, mt->h_sync_width,
                                 mt->v_blank, mt->v_front_porch, mt->v_sync_width,
                                 mt->hsync_pos, mt->vsync_pos);
                    }
                } else {
                    uint8_t p40 = 0xFFU, pa0 = 0xFFU, pa1 = 0xFFU;
                    (VOID)DpKernelI2cRead(&kctx, SHENG_PS5169_I2C_ADDR, 0x40U, &p40);
                    (VOID)DpKernelI2cRead(&kctx, SHENG_PS5169_I2C_ADDR, 0xA0U, &pa0);
                    (VOID)DpKernelI2cRead(&kctx, SHENG_PS5169_I2C_ADDR, 0xA1U, &pa1);
                    LogPrint("dp: link training failed rc=%d stage=%u sub=%d lstat=%02x.%02x.%02x.%02x.%02x.%02x ver=%08x intr=%08x auxCtrl=%08x auxSt=%08x auxPhyInt=%08x\n",
                             rc, (ULONG)g_DpState.last_train_stage, (LONG)g_DpState.last_train_sub_rc,
                             g_DpState.last_lstat[0], g_DpState.last_lstat[1], g_DpState.last_lstat[2],
                             g_DpState.last_lstat[3], g_DpState.last_lstat[4], g_DpState.last_lstat[5],
                             g_DpState.dp_hw_version,
                             DpKernelRd32(&kctx, A740_DP_MMIO_DP, DP_REG_INTR_STATUS),
                             DpKernelRd32(&kctx, A740_DP_MMIO_DP, SM8550_DP_AUX_OFFSET + DP_AUX_CTRL),
                             DpKernelRd32(&kctx, A740_DP_MMIO_DP, SM8550_DP_AUX_OFFSET + DP_AUX_STATUS),
                             DpKernelRd32(&kctx, A740_DP_MMIO_DP, SM8550_DP_AUX_OFFSET + DP_AUX_PHY_INT_STATUS));
                    LogPrint("dp: diag QMP comMode=%02x typec=%02x rstOvrd=%02x pdCtl=%02x phyMode=%02x phySt=%02x PS5169=%02x/%02x/%02x dpcd=%02x.%02x.%02x\n",
                             DpKernelRd32(&kctx, A740_DP_MMIO_QMP, QMP_V3_COM_BASE + QPHY_V3_DP_COM_PHY_MODE_CTRL),
                             DpKernelRd32(&kctx, A740_DP_MMIO_QMP, QMP_V3_COM_BASE + QPHY_V3_DP_COM_TYPEC_CTRL),
                             DpKernelRd32(&kctx, A740_DP_MMIO_QMP, QMP_V3_COM_BASE + QPHY_V3_DP_COM_RESET_OVRD_CTRL),
                             DpKernelRd32(&kctx, A740_DP_MMIO_QMP, QMP_V3_DP_PHY_BASE + QSERDES_DP_PHY_PD_CTL),
                             DpKernelRd32(&kctx, A740_DP_MMIO_QMP, QMP_V3_DP_PHY_BASE + QSERDES_DP_PHY_MODE),
                             DpKernelRd32(&kctx, A740_DP_MMIO_QMP, QMP_V3_DP_PHY_BASE + QSERDES_V6_DP_PHY_STATUS),
                             p40, pa0, pa1,
                             g_DpState.dpcd_raw[0], g_DpState.dpcd_raw[1], g_DpState.dpcd_raw[2]);
                    /* Always restore QMP USB3_MODE (125MHz pipe_clk) + PS5169/FSA4480 USB-only on failure
                     * so a failed DP link never leaves DWC3 USB hub/keyboard/mouse frozen! */
                    a740_dp_ctrl_teardown(&io, &g_DpState);
                    (VOID)DpConfigureFsa4480(orient, A740_DP_PIN_NONE);
                    LogPrint("dp: training failed -> restored PS5169+FSA4480+QMP to USB-only\n");
                    if (wasConnected) {
                        notifyHpd = TRUE;
                        notifyState = FALSE;
                    }
                }
            }
        } else {
            LogPrint("dp: DISP_CC MDSS/AUX clock gate closed -> skipped DP0 access\n");
        }
    }

    DpKernelIoClose(&kctx);
    KeReleaseMutex(&g_DpLock, FALSE);

    /* Notify WDDM outside g_DpLock; if monitor reconnected without a separate disconnect
     * (e.g. rapid Dual-Mode switch or Short-HPD EDID change), hide connection via
     * g_DpHpdBounceHidden while bouncing disconnected->connected so QueryChildStatus
     * reports FALSE and Windows tears down stale EDID/mode caches cleanly! */
    if (notifyHpd) {
        if (notifyState && wasConnected) {
            InterlockedExchange(&g_DpHpdBounceHidden, 1);
            DispNotifyDpHotplug(FALSE);
            {
                LARGE_INTEGER dt;
                dt.QuadPart = -1500000LL; /* 150 ms so Windows sees clean unplug->replug */
                KeDelayExecutionThread(KernelMode, FALSE, &dt);
            }
            InterlockedExchange(&g_DpHpdBounceHidden, 0);
        }
        DispNotifyDpHotplug(notifyState);
    }
}

static NTSTATUS DpRefreshColorSdps(const char *Tag, PBOOLEAN OutUpdatedHw);

static KSTART_ROUTINE DpWorkerThread;
static VOID DpWorkerThread(PVOID Ctx)
{
    PVOID objs[2] = { &g_DpWorkEvent, &g_DpStopEvent };
    UNREFERENCED_PARAMETER(Ctx);

    for (;;) {
        NTSTATUS st = KeWaitForMultipleObjects(2u, objs, WaitAny, Executive, KernelMode, FALSE, NULL, NULL);
        if (st == STATUS_WAIT_1) {
            break;
        }
        for (;;) {
            KIRQL irql;
            ULONG packed = 0u;
            BOOLEAN have = FALSE;
            BOOLEAN haveHdr = FALSE;
            BOOLEAN haveHdrRefresh = FALSE;
            A740_DP_HDR_METADATA pendingHdr;
            A740_DP_ALTMODE_EVENT ev;

            RtlZeroMemory(&pendingHdr, sizeof(pendingHdr));
            KeAcquireSpinLock(&g_DpIpcLock, &irql);
            if (g_DpHasPending) {
                packed = g_DpPendingPacked;
                g_DpHasPending = FALSE;
                have = TRUE;
            }
            if (g_DpHasPendingHdr) {
                pendingHdr = g_DpPendingHdrMeta;
                g_DpHasPendingHdr = FALSE;
                haveHdr = TRUE;
            }
            if (g_DpHasPendingHdrRefresh) {
                g_DpHasPendingHdrRefresh = FALSE;
                haveHdrRefresh = TRUE;
            }
            KeReleaseSpinLock(&g_DpIpcLock, irql);

            if (!have && !haveHdr && !haveHdrRefresh) break;
            if (have && a740_dp_altmode_unpack((uint32_t)packed, &ev) == 0) {
                DpProcessAltModeEvent(&ev);
            }
            if (haveHdr) {
                (void)DpUpdateHdrMetadata(&pendingHdr);
            }
            if (haveHdrRefresh) {
                BOOLEAN updatedHw = FALSE;
                (void)DpRefreshColorSdps("vblank", &updatedHw);
                if (updatedHw) {
                    BOOLEAN flushed = DispDpFlushPeriph();
                    LogPrint("dp: HDR SDP periphFlush [vblank] -> %u\n", flushed ? 1U : 0U);
                }
            }
        }
    }
    PsTerminateSystemThread(STATUS_SUCCESS);
}

/* Non-blocking, IRQL-safe (\Callback\WinShengDpAltMode) receiver */
static VOID DpAltModeCallback(PVOID CallbackContext, PVOID Argument1, PVOID Argument2)
{
    ULONG packed = (ULONG)(ULONG_PTR)Argument1;
    A740_DP_ALTMODE_EVENT ev;
    KIRQL irql;

    UNREFERENCED_PARAMETER(CallbackContext);
    UNREFERENCED_PARAMETER(Argument2);

    if (!g_DpIpcInit || a740_dp_altmode_unpack((uint32_t)packed, &ev) != 0) {
        return;
    }
    KeAcquireSpinLock(&g_DpIpcLock, &irql);
    g_DpPendingPacked = packed;
    g_DpHasPending = TRUE;
    KeReleaseSpinLock(&g_DpIpcLock, irql);
    KeSetEvent(&g_DpWorkEvent, IO_NO_INCREMENT, FALSE);
}

VOID DpInitAndProbe(VOID)
{
    PHYSICAL_ADDRESS pa;
    volatile UCHAR *gcc = NULL;
    volatile UCHAR *se0 = NULL;
    volatile UCHAR *cc  = NULL;
    volatile UCHAR *dp  = NULL;

    RtlZeroMemory(&g_DpState, sizeof(g_DpState));
    InterlockedExchange(&g_DpHpdBounceHidden, 0);
    if (KeGetCurrentIrql() != PASSIVE_LEVEL) {
        return;
    }

    if (!g_DpLockInit) {
        KeInitializeMutex(&g_DpLock, 0);
        g_DpLockInit = TRUE;
    }
    if (!g_DpIpcInit) {
        KeInitializeSpinLock(&g_DpIpcLock);
        KeInitializeEvent(&g_DpWorkEvent, SynchronizationEvent, FALSE);
        KeInitializeEvent(&g_DpStopEvent, NotificationEvent, FALSE);
        g_DpHasPending = FALSE;
        g_DpPendingPacked = 0u;
        g_DpHasPendingHdr = FALSE;
        g_DpHasPendingHdrRefresh = FALSE;
        RtlZeroMemory(&g_DpPendingHdrMeta, sizeof(g_DpPendingHdrMeta));
        g_DpIpcInit = TRUE;
    } else {
        KeClearEvent(&g_DpStopEvent);
    }

    /* 1. Probe Parade PS5169 Type-C DP Alt-Mode Retimer on QUP1 SE0 (0x00A80000) @ 0x28 */
    pa.QuadPart = 0x00100000LL;
    gcc = (volatile UCHAR *)MmMapIoSpaceEx(pa, 0x60000u, PAGE_READWRITE | PAGE_NOCACHE);
    if (gcc != NULL) {
        const ULONG kQup1Se0Votes = (1u << 18) | (1u << 19) | (1u << 20) | (1u << 21) | (1u << 22);
        DpWr32(gcc, 0x52008u, DpRd32(gcc, 0x52008u) | kQup1Se0Votes);
        ULONG se0Cbcr = 0x80000000u;
        for (ULONG t = 0; t < 200u; t++) {
            se0Cbcr = DpRd32(gcc, 0x18004u);
            if ((se0Cbcr & 0x80000000u) == 0u) break;
            KeStallExecutionProcessor(10u);
        }
        if ((se0Cbcr & 0x80000000u) == 0u) {
            pa.QuadPart = (LONGLONG)SM8550_PA_QUP1_SE0_I2C;
            se0 = (volatile UCHAR *)MmMapIoSpaceEx(pa, SM8550_SZ_QUP1_SE0_I2C, PAGE_READWRITE | PAGE_NOCACHE);
            if (se0 != NULL) {
                UCHAR idL = 0, idH = 0, revL = 0, revH = 0;
                if (DpGeniI2cReadReg(se0, SHENG_PS5169_I2C_ADDR, PS5169_REG_CHIP_ID_L, &idL) &&
                    DpGeniI2cReadReg(se0, SHENG_PS5169_I2C_ADDR, PS5169_REG_CHIP_ID_H, &idH)) {
                    (VOID)DpGeniI2cReadReg(se0, SHENG_PS5169_I2C_ADDR, PS5169_REG_CHIP_REV_L, &revL);
                    (VOID)DpGeniI2cReadReg(se0, SHENG_PS5169_I2C_ADDR, PS5169_REG_CHIP_REV_H, &revH);
                    g_DpState.ps5169_present = 1U;
                    g_DpState.ps5169_chip_id = (uint16_t)((uint16_t)idL | ((uint16_t)idH << 8));
                    g_DpState.ps5169_chip_rev = (uint16_t)((uint16_t)revL | ((uint16_t)revH << 8));
                }
                MmUnmapIoSpace((PVOID)se0, SM8550_SZ_QUP1_SE0_I2C);
            }
        }
        MmUnmapIoSpace((PVOID)gcc, 0x60000u);
    }

    /* 1b. Probe ON Semi FSA4480 Type-C SBU (DP AUX) Switch on i2c_hub_2 (0x00988000) @ 0x42 */
    {
        UCHAR fid = 0xFFu, fen = 0xFFu, fsel = 0xFFu, fst = 0xFFu;
        BOOLEAN fOk = DispI2cHub2ReadReg(SHENG_FSA4480_I2C_ADDR, FSA4480_REG_DEVICE_ID, &fid);
        if (fOk) {
            (VOID)DispI2cHub2ReadReg(SHENG_FSA4480_I2C_ADDR, FSA4480_REG_SWITCH_ENABLE, &fen);
            (VOID)DispI2cHub2ReadReg(SHENG_FSA4480_I2C_ADDR, FSA4480_REG_SWITCH_SELECT, &fsel);
            (VOID)DispI2cHub2ReadReg(SHENG_FSA4480_I2C_ADDR, FSA4480_REG_SWITCH_STATUS1, &fst);
        }
        LogPrint("dp: probe fsa4480=%u(id=0x%02x en=0x%02x sel=0x%02x st1=0x%02x)\n",
                 fOk ? 1u : 0u, (ULONG)fid, (ULONG)fen, (ULONG)fsel, (ULONG)fst);
    }

    /* 2. Strictly clock-gated read-only probe of DISP_CC (0x0AF00000) using exact AUX_CBCR=0x8058 */
    pa.QuadPart = (LONGLONG)SM8550_PA_DISP_CC;
    cc = (volatile UCHAR *)MmMapIoSpaceEx(pa, 0x10000u, PAGE_READWRITE | PAGE_NOCACHE);
    if (cc != NULL) {
        ULONG gdscr  = DpRd32(cc, DISP_CC_MDSS_CORE_GDSCR);
        ULONG ahb    = DpRd32(cc, DISP_CC_MDSS_AHB_CBCR);
        ULONG dpAux  = DpRd32(cc, DISP_CC_MDSS_DPTX0_AUX_CBCR); /* 0x8058 */
        ULONG dpLink = DpRd32(cc, DISP_CC_MDSS_DPTX0_LINK_CBCR);
        if ((gdscr & 0x80000007u) == 0x80000000u &&
            (ahb & 0x80000001u) == 1u &&
            (dpAux & 0x80000001u) == 1u &&
            (dpLink & 0x80000000u) == 0u) {
            g_DpState.clocks_active = 1U;
            pa.QuadPart = (LONGLONG)SM8550_PA_DP_AHB;
            dp = (volatile UCHAR *)MmMapIoSpaceEx(pa, SM8550_SZ_DP_ALL, PAGE_READWRITE | PAGE_NOCACHE);
            if (dp != NULL) {
                g_DpState.dp_hw_version = DpRd32(dp, DP_REG_HW_VERSION);
                g_DpState.hw_present = (g_DpState.dp_hw_version != 0u && g_DpState.dp_hw_version != 0xFFFFFFFFu) ? 1U : 0U;
                ULONG hpdSt = DpRd32(dp + SM8550_DP_AUX_OFFSET, DP_AUX_HPD_INT_STATUS);
                ULONG hpdState = (hpdSt >> 29) & 0x07u;
                g_DpState.connected = (hpdState == 3u) ? 1U : 0U;
                MmUnmapIoSpace((PVOID)dp, SM8550_SZ_DP_ALL);
            }
        }
        LogPrint("dp: dispcc gdscr=%08x ahb=%08x dpAux(8058)=%08x dpLink=%08x\n", gdscr, ahb, dpAux, dpLink);
        MmUnmapIoSpace((PVOID)cc, 0x10000u);
    }

    /* 3. Start dedicated PASSIVE_LEVEL Alt-Mode worker thread */
    if (g_DpWorkerThread == NULL) {
        HANDLE th = NULL;
        if (NT_SUCCESS(PsCreateSystemThread(&th, THREAD_ALL_ACCESS, NULL, NULL, NULL, DpWorkerThread, NULL))) {
            if (!NT_SUCCESS(ObReferenceObjectByHandle(th, SYNCHRONIZE, *PsThreadType, KernelMode,
                                                      (PVOID *)&g_DpWorkerThread, NULL))) {
                g_DpWorkerThread = NULL;
                KeSetEvent(&g_DpStopEvent, IO_NO_INCREMENT, FALSE);
            }
            ZwClose(th);
        }
    }

    /* 4. Register \Callback\WinShengDpAltMode receiver & ping \Callback\WinShengDpAltModeReq for immediate resync */
    if (g_DpAltModeCbObj == NULL) {
        UNICODE_STRING cbName;
        OBJECT_ATTRIBUTES oa;
        RtlInitUnicodeString(&cbName, L"\\Callback\\WinShengDpAltMode");
        InitializeObjectAttributes(&oa, &cbName, OBJ_CASE_INSENSITIVE, NULL, NULL);
        if (NT_SUCCESS(ExCreateCallback(&g_DpAltModeCbObj, &oa, TRUE, TRUE)) && g_DpAltModeCbObj != NULL) {
            g_DpAltModeReg = ExRegisterCallback(g_DpAltModeCbObj, DpAltModeCallback, NULL);
            LogPrint("dp: registered \\Callback\\WinShengDpAltMode reg=%p\n", g_DpAltModeReg);
        }
    }
    {
        UNICODE_STRING reqName;
        OBJECT_ATTRIBUTES oa;
        PCALLBACK_OBJECT reqObj = NULL;
        RtlInitUnicodeString(&reqName, L"\\Callback\\WinShengDpAltModeReq");
        InitializeObjectAttributes(&oa, &reqName, OBJ_CASE_INSENSITIVE, NULL, NULL);
        if (NT_SUCCESS(ExCreateCallback(&reqObj, &oa, TRUE, TRUE)) && reqObj != NULL) {
            ExNotifyCallback(reqObj, (PVOID)(ULONG_PTR)A740_DP_ALTMODE_REQ_RESYNC, NULL);
            ObDereferenceObject(reqObj);
            LogPrint("dp: signaled \\Callback\\WinShengDpAltModeReq for resync\n");
        }
    }

    LogPrint("dp: probe ps5169=%u(id=0x%04x rev=0x%04x) dp_hw=%u(ver=0x%08x clk=%u hpd=%u)\n",
             g_DpState.ps5169_present, g_DpState.ps5169_chip_id, g_DpState.ps5169_chip_rev,
             g_DpState.hw_present, g_DpState.dp_hw_version, g_DpState.clocks_active, g_DpState.connected);
}

static BOOLEAN DpVerifyDispCcClocksLive(BOOLEAN RequireLinkBranch)
{
    PHYSICAL_ADDRESS pa;
    volatile UCHAR *cc = NULL;
    BOOLEAN live = FALSE;

    pa.QuadPart = (LONGLONG)SM8550_PA_DISP_CC;
    cc = (volatile UCHAR *)MmMapIoSpaceEx(pa, 0x10000u, PAGE_READWRITE | PAGE_NOCACHE);
    if (cc != NULL) {
        ULONG gdscr  = DpRd32(cc, DISP_CC_MDSS_CORE_GDSCR);
        ULONG ahb    = DpRd32(cc, DISP_CC_MDSS_AHB_CBCR);
        ULONG dpAux  = DpRd32(cc, DISP_CC_MDSS_DPTX0_AUX_CBCR); /* 0x8058 */
        ULONG dpLink = DpRd32(cc, DISP_CC_MDSS_DPTX0_LINK_CBCR);
        BOOLEAN linkOk = RequireLinkBranch
            ? ((dpLink & 0x80000001u) == 1u)
            : TRUE;
        if ((gdscr & 0x80000007u) == 0x80000000u &&
            (ahb & 0x80000001u) == 1u &&
            (dpAux & 0x80000001u) == 1u &&
            linkOk) {
            live = TRUE;
        }
        MmUnmapIoSpace((PVOID)cc, 0x10000u);
    }
    return live;
}

BOOLEAN DpGetHdrCaps(A740_DP_HDR_CAPS *OutCaps)
{
    if (OutCaps == NULL) return FALSE;
    RtlZeroMemory(OutCaps, sizeof(*OutCaps));
    if (!g_DpLockInit || KeGetCurrentIrql() != PASSIVE_LEVEL) {
        return FALSE;
    }
    KeWaitForSingleObject(&g_DpLock, Executive, KernelMode, FALSE, NULL);
    if (!g_DpState.connected) {
        KeReleaseMutex(&g_DpLock, FALSE);
        return FALSE;
    }
    *OutCaps = g_DpState.hdr_caps;
    if (!g_DpState.vsc_sdp_colorimetry_supported) {
        OutCaps->supports_hdr10 = 0U;
    }
    KeReleaseMutex(&g_DpLock, FALSE);
    return TRUE;
}

NTSTATUS DpSetColorConfig(uint8_t bpc, uint8_t bt2020_rgb, uint8_t hdr10_active,
                          const A740_DP_HDR_METADATA *meta)
{
    uint8_t normBpc = (bpc == 10U) ? 10U : 8U;
    uint8_t normBt2020 = bt2020_rgb ? 1U : 0U;
    uint8_t normHdr = (hdr10_active && normBt2020) ? 1U : 0U;

    if (KeGetCurrentIrql() != PASSIVE_LEVEL || !g_DpLockInit) {
        return STATUS_INVALID_DEVICE_STATE;
    }
    KeWaitForSingleObject(&g_DpLock, Executive, KernelMode, FALSE, NULL);
    g_DpState.color_cfg.bpc = normBpc;
    g_DpState.color_cfg.bt2020_rgb = normBt2020;
    g_DpState.color_cfg.hdr10_active = normHdr;
    if (normHdr && meta != NULL && meta->valid) {
        g_DpState.color_cfg.hdr_meta = *meta;
    } else if (!normHdr) {
        RtlZeroMemory(&g_DpState.color_cfg.hdr_meta, sizeof(g_DpState.color_cfg.hdr_meta));
    }
    KeReleaseMutex(&g_DpLock, FALSE);

    LogPrint("dp: color cfg bpc=%u bt2020=%u hdr10=%u meta=%u eotf=%u maxLum=%u maxCll=%u maxFall=%u\n",
             normBpc, normBt2020, normHdr,
             (meta != NULL && meta->valid) ? 1U : 0U,
             (meta != NULL) ? meta->eotf : 0U,
             (meta != NULL) ? meta->max_mastering_lum : 0U,
             (meta != NULL) ? meta->max_cll : 0U,
             (meta != NULL) ? meta->max_fall : 0U);
    return STATUS_SUCCESS;
}

NTSTATUS DpUpdateHdrMetadata(const A740_DP_HDR_METADATA *meta)
{
    DP_KERNEL_IO_CTX kctx;
    A740_DP_HW_IO io;
    A740_DP_HDR_METADATA nextMeta;
    BOOLEAN updatedHw = FALSE;
    BOOLEAN metaChanged = FALSE;
    uint8_t bpc = 8U;
    int useVsc = 0;
    int sendDrmIf = 0;

    if (KeGetCurrentIrql() != PASSIVE_LEVEL || !g_DpLockInit) {
        return STATUS_INVALID_DEVICE_STATE;
    }
    RtlZeroMemory(&nextMeta, sizeof(nextMeta));
    if (meta != NULL && meta->valid) {
        nextMeta = *meta;
    }
    KeWaitForSingleObject(&g_DpLock, Executive, KernelMode, FALSE, NULL);
    metaChanged = (RtlCompareMemory(&g_DpState.color_cfg.hdr_meta, &nextMeta,
                                    sizeof(nextMeta)) != sizeof(nextMeta))
                      ? TRUE : FALSE;
    g_DpState.color_cfg.hdr_meta = nextMeta;
    bpc = (g_DpState.color_cfg.bpc == 10U) ? 10U : 8U;
    useVsc = ((g_DpState.color_cfg.bt2020_rgb || g_DpState.color_cfg.hdr10_active) &&
              g_DpState.vsc_sdp_colorimetry_supported) ? 1 : 0;
    sendDrmIf = (useVsc && g_DpState.color_cfg.hdr10_active && g_DpState.color_cfg.hdr_meta.valid) ? 1 : 0;
    if (metaChanged && g_DpState.hw_present && g_DpState.connected &&
        g_DpState.link_trained && g_DpState.stream_active && DpVerifyDispCcClocksLive(TRUE)) {
        DpKernelIoOpen(&kctx, &io);
        dp_ctrl_program_color_sdps(&io, &g_DpState, bpc, useVsc, sendDrmIf);
        DpKernelIoClose(&kctx);
        updatedHw = TRUE;
    }
    KeReleaseMutex(&g_DpLock, FALSE);

    if (updatedHw) {
        BOOLEAN flushed = DispDpFlushPeriph();
        LogPrint("dp: HDR SDP updated (vsc=%d drmIf=%d bpc=%u eotf=%u maxLum=%u maxCll=%u maxFall=%u periphFlush=%u)\n",
                 useVsc, sendDrmIf, bpc,
                 nextMeta.eotf,
                 nextMeta.max_mastering_lum,
                 nextMeta.max_cll,
                 nextMeta.max_fall,
                 flushed ? 1U : 0U);
    }
    return STATUS_SUCCESS;
}

static NTSTATUS DpRefreshColorSdps(const char *Tag, PBOOLEAN OutUpdatedHw)
{
    DP_KERNEL_IO_CTX kctx;
    A740_DP_HW_IO io;
    BOOLEAN updatedHw = FALSE;
    uint8_t bpc = 8U;
    int useVsc = 0;
    int sendDrmIf = 0;
    uint32_t cfgCtrl = 0U, misc = 0U, mlCtrl = 0U, sdp1 = 0U, sdp2 = 0U;
    uint32_t g0_0 = 0U, g0_1 = 0U, g0_6 = 0U, g1_0 = 0U, g1_1 = 0U, g1_2 = 0U;

    if (OutUpdatedHw != NULL) {
        *OutUpdatedHw = FALSE;
    }
    if (KeGetCurrentIrql() != PASSIVE_LEVEL || !g_DpLockInit) {
        return STATUS_INVALID_DEVICE_STATE;
    }

    KeWaitForSingleObject(&g_DpLock, Executive, KernelMode, FALSE, NULL);
    bpc = (g_DpState.color_cfg.bpc == 10U) ? 10U : 8U;
    useVsc = ((g_DpState.color_cfg.bt2020_rgb || g_DpState.color_cfg.hdr10_active) &&
              g_DpState.vsc_sdp_colorimetry_supported) ? 1 : 0;
    sendDrmIf = (useVsc && g_DpState.color_cfg.hdr10_active && g_DpState.color_cfg.hdr_meta.valid) ? 1 : 0;
    if ((useVsc || sendDrmIf) && g_DpState.hw_present && g_DpState.connected &&
        g_DpState.link_trained && g_DpState.stream_active && DpVerifyDispCcClocksLive(TRUE)) {
        DpKernelIoOpen(&kctx, &io);
        dp_ctrl_program_color_sdps(&io, &g_DpState, bpc, useVsc, sendDrmIf);
        cfgCtrl = dp_link_rd(&io, DP_LINK_CONFIGURATION_CTRL);
        misc = dp_link_rd(&io, DP_LINK_MISC1_MISC0);
        mlCtrl = dp_link_rd(&io, DP_LINK_MAINLINK_CTRL);
        sdp1 = dp_link_rd(&io, REG_DP_SDP_CFG);
        sdp2 = dp_link_rd(&io, REG_DP_SDP_CFG2);
        g0_0 = dp_link_rd(&io, REG_DP_GENERIC0_0);
        g0_1 = dp_link_rd(&io, REG_DP_GENERIC0_1);
        g0_6 = dp_link_rd(&io, REG_DP_GENERIC0_6);
        g1_0 = dp_link_rd(&io, REG_DP_GENERIC1_0);
        g1_1 = dp_link_rd(&io, REG_DP_GENERIC1_1);
        g1_2 = dp_link_rd(&io, REG_DP_GENERIC1_2);
        DpKernelIoClose(&kctx);
        updatedHw = TRUE;
    }
    KeReleaseMutex(&g_DpLock, FALSE);

    if (OutUpdatedHw != NULL) {
        *OutUpdatedHw = updatedHw;
    }
    if (updatedHw) {
        LogPrint("dp: HDR SDP refreshed [%s] (vsc=%d drmIf=%d bpc=%u cfgCtrl=0x%x misc=0x%x mlCtrl=0x%x sdp=0x%x/0x%x g0=%08x.%08x.db16=%08x g1=%08x.%08x.%08x)\n",
                 (Tag != NULL) ? Tag : "?", useVsc, sendDrmIf, bpc,
                 cfgCtrl, misc, mlCtrl, sdp1, sdp2,
                 g0_0, g0_1, g0_6, g1_0, g1_1, g1_2);
    }
    return STATUS_SUCCESS;
}

VOID DpQueueHdrSdpRefresh(VOID)
{
    KIRQL irql;
    if (!g_DpIpcInit) return;
    KeAcquireSpinLock(&g_DpIpcLock, &irql);
    g_DpHasPendingHdrRefresh = TRUE;
    KeReleaseSpinLock(&g_DpIpcLock, irql);
    KeSetEvent(&g_DpWorkEvent, IO_NO_INCREMENT, FALSE);
}

VOID DpQueueHdrMetadataUpdate(const A740_DP_HDR_METADATA *meta)
{
    KIRQL irql;
    if (!g_DpIpcInit) return;
    KeAcquireSpinLock(&g_DpIpcLock, &irql);
    if (meta != NULL && meta->valid) {
        g_DpPendingHdrMeta = *meta;
    } else {
        RtlZeroMemory(&g_DpPendingHdrMeta, sizeof(g_DpPendingHdrMeta));
    }
    g_DpHasPendingHdr = TRUE;
    KeReleaseSpinLock(&g_DpIpcLock, irql);
    KeSetEvent(&g_DpWorkEvent, IO_NO_INCREMENT, FALSE);
}

NTSTATUS DpStartVideoStream(const A740_DP_TIMING *Timing)
{
    DP_KERNEL_IO_CTX kctx;
    A740_DP_HW_IO io;
    int rc;
    BOOLEAN enableAudio = FALSE;
    BOOLEAN needHdrSdpRefresh = FALSE;

    if (Timing == NULL || KeGetCurrentIrql() != PASSIVE_LEVEL || !g_DpLockInit) {
        return STATUS_INVALID_DEVICE_STATE;
    }

    KeWaitForSingleObject(&g_DpLock, Executive, KernelMode, FALSE, NULL);
    if (!g_DpState.connected || !g_DpState.link_trained) {
        KeReleaseMutex(&g_DpLock, FALSE);
        return STATUS_DEVICE_NOT_CONNECTED;
    }

    DpKernelIoOpen(&kctx, &io);
    rc = a740_dp_ctrl_on_stream(&io, &g_DpState, Timing);
    enableAudio = (rc == 0 && (g_DpState.audio_caps.basic_audio || g_DpState.audio_caps.max_lpcm_channels > 0U))
                      ? TRUE : FALSE;
    needHdrSdpRefresh = (rc == 0 && (g_DpState.color_cfg.bt2020_rgb || g_DpState.color_cfg.hdr10_active))
                            ? TRUE : FALSE;
    DpKernelIoClose(&kctx);
    KeReleaseMutex(&g_DpLock, FALSE);

    if (rc != 0) {
        LogPrint("dp: DpStartVideoStream %ux%u@%uHz failed rc=%d\n",
                 Timing->h_active, Timing->v_active, Timing->refresh_hz, rc);
        return STATUS_UNSUCCESSFUL;
    }

    LogPrint("dp: video stream ACTIVE %ux%u@%uHz pclk=%ukHz link=0x%02x lanes=%u\n",
             Timing->h_active, Timing->v_active, Timing->refresh_hz,
             Timing->pixel_clk_khz, g_DpState.active_link_rate, g_DpState.active_lanes);

    if (enableAudio) {
        (VOID)DpAudioConfigure(48000U, 2U, 16U, TRUE);
    }
    if (needHdrSdpRefresh) {
        /* Re-assert GEN0/GEN1 color SDPs and SDP_CFG3 on top of finalized audio SDP_CFG;
         * caller (DispDpPipelineEnable) immediately invokes a740_dpu9_dp_setup_pipeline(),
         * which asserts CTL_2 PERIPH_FLUSH. */
        (VOID)DpRefreshColorSdps("post-audio", NULL);
    }
    return STATUS_SUCCESS;
}

VOID DpStopVideoStream(VOID)
{
    DP_KERNEL_IO_CTX kctx;
    A740_DP_HW_IO io;

    if (KeGetCurrentIrql() != PASSIVE_LEVEL || !g_DpLockInit) {
        return;
    }
    if (g_DpState.audio_enabled) {
        (VOID)DpAudioConfigure(0U, 0U, 0U, FALSE);
    }
    KeWaitForSingleObject(&g_DpLock, Executive, KernelMode, FALSE, NULL);
    if (g_DpState.stream_active && g_DpState.clocks_active) {
        DpKernelIoOpen(&kctx, &io);
        if (a740_dispcc_mdss_ready(&io)) {
            if ((DpKernelRd32(&kctx, A740_DP_MMIO_DISPCC, DISP_CC_MDSS_DPTX0_LINK_CBCR) & 0x80000001u) == 1u) {
                dp_link_wr(&io, DP_LINK_STATE_CTRL, DP_STATE_CTRL_PUSH_IDLE);
                DpKernelUdelay(&kctx, 1000U);
                dp_link_wr(&io, DP_LINK_STATE_CTRL, 0U);
            }
            /* Only gate PIXEL0 clock here; keep LINK + LINK_INTF clocks live while link stays trained! */
            dispcc_cbcr_disable_wait(&io, DISP_CC_MDSS_DPTX0_PIXEL0_CBCR);
        }
        DpKernelIoClose(&kctx);
        g_DpState.stream_active = 0U;
    }
    KeReleaseMutex(&g_DpLock, FALSE);
}

NTSTATUS DpAudioConfigure(uint32_t sample_rate_hz, uint32_t channels,
                          uint32_t bits, BOOLEAN enable)
{
    PHYSICAL_ADDRESS pa;
    volatile UCHAR *dp = NULL;
    volatile UCHAR *link = NULL;
    uint32_t info_sdp[4] = { 0U, 0U, 0U, 0U };
    uint32_t hdr[2] = { 0U, 0U };
    uint32_t maud = 0U, naud = 0U;
    uint8_t link_rate = (g_DpState.active_link_rate != 0U) ? g_DpState.active_link_rate : DP_LINK_RATE_HBR;
    uint8_t lanes = (g_DpState.active_lanes != 0U) ? g_DpState.active_lanes : 2U;

    if (KeGetCurrentIrql() != PASSIVE_LEVEL) {
        return STATUS_INVALID_DEVICE_STATE;
    }

    if (enable) {
        if (a740_dp_build_audio_infoframe(channels, sample_rate_hz, bits, info_sdp) != 0 ||
            a740_dp_calc_audio_acr(link_rate, sample_rate_hz, &maud, &naud) != 0) {
            return STATUS_INVALID_PARAMETER;
        }
    }

    if (!g_DpState.hw_present || !g_DpState.connected || !DpVerifyDispCcClocksLive(TRUE)) {
        if (!enable) {
            g_DpState.audio_enabled = 0U;
            return STATUS_SUCCESS;
        }
        LogPrint("dp: audio configure skipped (hw=%u conn=%u clocks gated)\n",
                 g_DpState.hw_present, g_DpState.connected);
        return STATUS_DEVICE_NOT_CONNECTED;
    }

    pa.QuadPart = (LONGLONG)SM8550_PA_DP_AHB;
    dp = (volatile UCHAR *)MmMapIoSpaceEx(pa, SM8550_SZ_DP_ALL, PAGE_READWRITE | PAGE_NOCACHE);
    if (dp == NULL) {
        return STATUS_INSUFFICIENT_RESOURCES;
    }
    link = dp + SM8550_DP_LINK_OFFSET;

    if (!enable) {
        ULONG audio_ctrl = DpRd32(link, REG_DP_AUDIO_CFG);
        audio_ctrl &= ~DP_AUDIO_CFG_ENABLE;
        DpWr32(link, REG_DP_AUDIO_CFG, audio_ctrl);
        g_DpState.audio_enabled = 0U;
        MmUnmapIoSpace((PVOID)dp, SM8550_SZ_DP_ALL);
        LogPrint("dp: audio disabled on DP0\n");
        return STATUS_SUCCESS;
    }

    {
        ULONG sdp_cfg = DpRd32(link, REG_DP_SDP_CFG);
        sdp_cfg |= DP_SDP_CFG_AUDIO_TIMESTAMP_EN |
                   DP_SDP_CFG_AUDIO_STREAM_EN |
                   DP_SDP_CFG_AUDIO_COPYMGMT_EN |
                   DP_SDP_CFG_AUDIO_ISRC_EN |
                   DP_SDP_CFG_AUDIO_INFOFRAME_EN;
        DpWr32(link, REG_DP_SDP_CFG, sdp_cfg);

        ULONG sdp_cfg2 = DpRd32(link, REG_DP_SDP_CFG2);
        sdp_cfg2 &= ~(DP_SDP_CFG2_IFRM_REGSRC | DP_SDP_CFG2_STREAM_HB3_REGSRC);
        DpWr32(link, REG_DP_SDP_CFG2, sdp_cfg2);
    }

    a740_dp_pack_sdp_header(0x00U, DP_SDP_TYPE_AUDIO_STREAM, 0x00U, (uint8_t)(channels - 1U), hdr);
    DpWr32(link, REG_DP_AUDIO_STREAM_0, hdr[0]);
    DpWr32(link, REG_DP_AUDIO_STREAM_1, hdr[1]);

    a740_dp_pack_sdp_header(0x00U, DP_SDP_TYPE_AUDIO_TIMESTAMP, 0x17U, (uint8_t)(0x11U << 2), hdr);
    DpWr32(link, REG_DP_AUDIO_TIMESTAMP_0, hdr[0]);
    DpWr32(link, REG_DP_AUDIO_TIMESTAMP_1, hdr[1]);

    DpWr32(link, REG_DP_AUDIO_INFOFRAME_0, info_sdp[0]);
    DpWr32(link, REG_DP_AUDIO_INFOFRAME_1, info_sdp[1]);

    a740_dp_pack_sdp_header(0x00U, DP_SDP_TYPE_AUDIO_COPYMGMT, 0x0FU, 0x00U, hdr);
    DpWr32(link, REG_DP_AUDIO_COPYMANAGEMENT_0, hdr[0]);
    DpWr32(link, REG_DP_AUDIO_COPYMANAGEMENT_1, hdr[1]);

    {
        ULONG isrc1 = DpRd32(link, REG_DP_AUDIO_ISRC_1);
        uint8_t hb3 = (uint8_t)((isrc1 >> 16) & 0xFFU);
        a740_dp_pack_sdp_header(0x00U, DP_SDP_TYPE_AUDIO_ISRC, 0x0FU, hb3, hdr);
        DpWr32(link, REG_DP_AUDIO_ISRC_0, hdr[0]);
        DpWr32(link, REG_DP_AUDIO_ISRC_1, hdr[1]);
    }

    DpWr32(link, REG_DP_AUDIO_ACR_CTRL, a740_dp_audio_acr_ctrl_reg(link_rate));

    {
        ULONG levels = DpRd32(link, REG_DP_MAINLINK_LEVELS);
        levels &= 0xFE0U;
        levels |= a740_dp_audio_safe_to_exit_level(lanes);
        DpWr32(link, REG_DP_MAINLINK_LEVELS, levels);
    }

    {
        ULONG audio_ctrl = DpRd32(link, REG_DP_AUDIO_CFG);
        audio_ctrl |= DP_AUDIO_CFG_ENABLE;
        DpWr32(link, REG_DP_AUDIO_CFG, audio_ctrl);
        DpWr32(link, REG_DP_SDP_CFG3, DP_SDP_CFG3_UPDATE_SDP);
        DpWr32(link, REG_DP_SDP_CFG3, 0U);
    }

    g_DpState.audio_enabled = 1U;
    g_DpState.audio_sample_rate_hz = sample_rate_hz;
    g_DpState.audio_channels = channels;
    g_DpState.audio_bits = bits;
    g_DpState.audio_maud = maud;
    g_DpState.audio_naud = naud;

    MmUnmapIoSpace((PVOID)dp, SM8550_SZ_DP_ALL);
    LogPrint("dp: audio enabled rate=%u ch=%u bits=%u link=0x%02x lanes=%u maud=%u naud=%u\n",
             sample_rate_hz, channels, bits, link_rate, lanes, maud, naud);
    return STATUS_SUCCESS;
}

VOID DpStop(VOID)
{
    if (g_DpAltModeReg != NULL) {
        ExUnregisterCallback(g_DpAltModeReg);
        g_DpAltModeReg = NULL;
    }
    if (g_DpAltModeCbObj != NULL) {
        ObDereferenceObject(g_DpAltModeCbObj);
        g_DpAltModeCbObj = NULL;
    }
    if (g_DpWorkerThread != NULL) {
        KeSetEvent(&g_DpStopEvent, IO_NO_INCREMENT, FALSE);
        KeWaitForSingleObject(g_DpWorkerThread, Executive, KernelMode, FALSE, NULL);
        ObDereferenceObject(g_DpWorkerThread);
        g_DpWorkerThread = NULL;
    }

    if (KeGetCurrentIrql() == PASSIVE_LEVEL && g_DpLockInit) {
        DispDpQuiescePipelineBeforeClockGate();
        if (g_DpState.audio_enabled) {
            (VOID)DpAudioConfigure(0U, 0U, 0U, FALSE);
        }
        KeWaitForSingleObject(&g_DpLock, Executive, KernelMode, FALSE, NULL);
        if (g_DpState.connected || g_DpState.link_trained || g_DpState.stream_active) {
            DP_KERNEL_IO_CTX kctx;
            A740_DP_HW_IO io;
            DpKernelIoOpen(&kctx, &io);
            a740_dp_ctrl_teardown(&io, &g_DpState);
            DpKernelIoClose(&kctx);
        }
        KeReleaseMutex(&g_DpLock, FALSE);
    }

    g_DpState.audio_enabled = 0U;
    g_DpState.stream_active = 0U;
    g_DpState.connected = 0U;
    g_DpState.link_trained = 0U;
    InterlockedExchange(&g_DpHpdBounceHidden, 0);
}

BOOLEAN DpIsConnected(VOID)
{
    return (g_DpState.connected && InterlockedCompareExchange(&g_DpHpdBounceHidden, 0, 0) == 0)
         ? TRUE : FALSE;
}

BOOLEAN DpGetEdid(PUCHAR OutBuf, ULONG BufLen, PULONG OutLen)
{
    if (!DpIsConnected() || g_DpState.edid_len < 128U || OutBuf == NULL || BufLen < g_DpState.edid_len) {
        return FALSE;
    }
    RtlCopyMemory(OutBuf, g_DpState.edid, g_DpState.edid_len);
    if (OutLen) *OutLen = g_DpState.edid_len;
    return TRUE;
}

BOOLEAN DpGetPreferredTiming(A740_DP_TIMING *OutTiming)
{
    if (!DpIsConnected() || OutTiming == NULL) {
        return FALSE;
    }
    /* Always return the monitor's immutable EDID preferred mode (supported_modes[0]) rather than
     * active_timing, which tracks the currently streaming resolution (e.g. 1080p) and would
     * otherwise erase higher resolutions (4K / 1440p) from Windows's Source Mode Set! */
    if (g_DpState.supported_mode_count > 0U && g_DpState.supported_modes[0].h_active > 0U) {
        *OutTiming = g_DpState.supported_modes[0];
        return TRUE;
    }
    if (g_DpState.active_timing.h_active == 0U) {
        return FALSE;
    }
    *OutTiming = g_DpState.active_timing;
    return TRUE;
}

ULONG DpGetSupportedTimings(A740_DP_TIMING *OutModes, ULONG MaxModes)
{
    ULONG cnt, i;
    if (!DpIsConnected() || OutModes == NULL || MaxModes == 0u) {
        return 0u;
    }
    cnt = g_DpState.supported_mode_count;
    if (cnt == 0u && g_DpState.active_timing.h_active > 0u) {
        OutModes[0] = g_DpState.active_timing;
        return 1u;
    }
    if (cnt > MaxModes) cnt = MaxModes;
    if (cnt > A740_DP_MAX_MODES) cnt = A740_DP_MAX_MODES;
    for (i = 0u; i < cnt; i++) {
        OutModes[i] = g_DpState.supported_modes[i];
    }
    return cnt;
}

const A740_DP_STATE *DpGetState(VOID)
{
    return &g_DpState;
}

#endif /* _KERNEL_MODE */
