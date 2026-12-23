/*
 * dp_hw_core.c - Freestanding 1:1 Linux-mainline SM8550 DisplayPort Hardware Core
 *
 * Implements:
 *   - Parade PS5169 Retimer configuration
 *   - Qualcomm QMP Combo DP PHY v6 (sm8550_usb3dpphy_cfg, qmp_combo_offsets_v3)
 *   - SM8550 DISP_CC DP0 Clocks (AUX=0x8058, LINK=0x8040, LINK_INTF=0x8048, PIXEL0=0x8050 + 16-bit M/N/D)
 *   - SM8550 DP Controller AUX, DPCD, EDID (I2C-over-AUX + E-DDC), DP 1.4 Link Training
 *     (TPS1 CR + TPS2/3/4 EQ + swing/pre-emphasis + rate/lane fallback), MSA & TU calculation
 *   - SM8550 DPU 9.0 INTF_0 Display Pipeline (VIG2 -> LM2 -> PINGPONG_2 -> INTF_0 -> CTL_2)
 *
 * Zero CRT / zero OS dependencies / zero __int128 (compiles cleanly under MSVC ARM64,
 * clang-cl ARM64, and host clang -Wall -Wextra -Werror -fsanitize=address,undefined).
 */
#ifndef A740_DP_HW_CORE_IMPL_GUARD
#define A740_DP_HW_CORE_IMPL_GUARD

#include "dp_hw_core.h"

/* ============================================================================
 * Portable Freestanding Helpers & 32.32 Fixed-Point Math (matching drm_fixed.h)
 * ========================================================================== */

static void dp_zero_mem(void *ptr, size_t n)
{
    uint8_t *p = (uint8_t *)ptr;
    for (size_t i = 0; i < n; i++) {
        p[i] = 0U;
    }
}

static uint32_t hw_rd32(const A740_DP_HW_IO *io, A740_DP_MMIO_REGION reg, uint32_t off)
{
    if (!io || !io->rd32) return 0U;
    return io->rd32(io->ctx, reg, off);
}

static void hw_wr32(const A740_DP_HW_IO *io, A740_DP_MMIO_REGION reg, uint32_t off, uint32_t val)
{
    if (!io || !io->wr32) return;
    io->wr32(io->ctx, reg, off, val);
}

static void hw_udelay(const A740_DP_HW_IO *io, uint32_t us)
{
    if (io && io->udelay && us > 0U) {
        io->udelay(io->ctx, us);
    }
}

static int hw_poll_mask(const A740_DP_HW_IO *io, A740_DP_MMIO_REGION reg, uint32_t off,
                        uint32_t mask, uint32_t expect, uint32_t step_us, uint32_t timeout_us)
{
    uint32_t elapsed = 0U;
    for (;;) {
        uint32_t v = hw_rd32(io, reg, off);
        if ((v & mask) == expect) {
            return 0;
        }
        if (elapsed >= timeout_us) {
            return -1;
        }
        uint32_t dt = (step_us > 0U) ? step_us : 10U;
        hw_udelay(io, dt);
        elapsed += dt;
    }
}

static uint64_t dp_abs_i64(int64_t v)
{
    if (v >= 0) return (uint64_t)v;
    return (uint64_t)(-(v + 1)) + 1ULL;
}

static int64_t dp_fixp_from_fraction(int64_t a, int64_t b)
{
    if (b == 0) return 0;
    int neg = ((a < 0) ^ (b < 0)) ? 1 : 0;
    uint64_t ua = dp_abs_i64(a);
    uint64_t ub = dp_abs_i64(b);
    /* Compute (ua << 32) / ub without 128-bit compiler intrinsics */
    uint64_t q = 0ULL;
    uint64_t rem = 0ULL;
    /* Bit-by-bit division of 96-bit dividend (ua << 32) by ub:
     * First divide upper 64 bits (ua) by ub -> q_hi, rem = ua % ub,
     * then shift in 32 zero bits. */
    uint64_t q_hi = ua / ub;
    rem = ua % ub;
    q = q_hi << 32;
    for (int bit = 31; bit >= 0; bit--) {
        uint64_t carry = (rem >> 63) & 1ULL;
        rem <<= 1;
        if (carry || rem >= ub) {
            rem -= ub;
            q |= (1ULL << (unsigned)bit);
        }
    }
    if (neg) {
        return -(int64_t)q;
    }
    return (int64_t)q;
}

static int64_t dp_fixp_mul(int64_t a, int64_t b)
{
    int neg = ((a < 0) ^ (b < 0)) ? 1 : 0;
    uint64_t ua = dp_abs_i64(a);
    uint64_t ub = dp_abs_i64(b);

    uint64_t ah = ua >> 32;
    uint64_t al = ua & 0xFFFFFFFFULL;
    uint64_t bh = ub >> 32;
    uint64_t bl = ub & 0xFFFFFFFFULL;

    uint64_t p0 = al * bl;
    uint64_t p1 = al * bh;
    uint64_t p2 = ah * bl;
    uint64_t p3 = ah * bh;

    uint64_t mid = (p0 >> 32) + (p1 & 0xFFFFFFFFULL) + (p2 & 0xFFFFFFFFULL);
    uint64_t hi = p3 + (p1 >> 32) + (p2 >> 32) + (mid >> 32);
    /* Result is bits [95:32] of 128-bit product = (hi << 32) | (mid & 0xFFFFFFFF) */
    uint64_t res = (hi << 32) | (mid & 0xFFFFFFFFULL);
    if (neg) {
        return -(int64_t)res;
    }
    return (int64_t)res;
}

static int64_t dp_fixp_div(int64_t a, int64_t b)
{
    if (b == 0) return 0;
    return dp_fixp_from_fraction(a, b);
}

static int32_t dp_fixp2int(int64_t a)
{
    if (a >= 0) {
        return (int32_t)((uint64_t)a >> 32);
    }
    uint64_t ua = dp_abs_i64(a);
    return -(int32_t)(ua >> 32);
}

static int32_t dp_fixp2int_ceil(int64_t a)
{
    if (a > 0) {
        uint64_t ua = (uint64_t)a;
        uint64_t whole = ua >> 32;
        if ((ua & 0xFFFFFFFFULL) != 0ULL) {
            whole += 1ULL;
        }
        return (int32_t)whole;
    }
    return dp_fixp2int(a);
}

/*
 * Exact 1:1 port of Linux lib/math/rational.c rational_best_approximation().
 * Finds best_num / best_den approximating given_num / given_den with
 * best_num <= max_num and best_den <= max_den.
 */
void a740_dp_rational_best_approx(uint64_t given_num, uint64_t given_den,
                                  uint32_t max_num, uint32_t max_den,
                                  uint32_t *best_num, uint32_t *best_den)
{
    uint64_t n = given_num;
    uint64_t d = given_den;
    uint64_t n0 = 0ULL, d1 = 0ULL;
    uint64_t n1 = 1ULL, d0 = 1ULL;

    if (!best_num || !best_den) return;
    if (given_num == 0ULL || given_den == 0ULL || max_num == 0U || max_den == 0U) {
        *best_num = 0U;
        *best_den = 0U;
        return;
    }

    for (;;) {
        uint64_t a, n2, d2;
        if (d == 0ULL) {
            break;
        }
        a = n / d;
        n2 = n0 + a * n1;
        d2 = d0 + a * d1;
        if (n2 > (uint64_t)max_num || d2 > (uint64_t)max_den) {
            uint64_t t1 = (n1 != 0ULL) ? ((uint64_t)max_num - n0) / n1 : 0ULL;
            uint64_t t2 = (d1 != 0ULL) ? ((uint64_t)max_den - d0) / d1 : 0ULL;
            uint64_t t = (t1 < t2) ? t1 : t2;
            uint64_t n_cand = n0 + t * n1;
            uint64_t d_cand = d0 + t * d1;
            /* Check if semiconvergent improves approximation */
            if (2ULL * t > a || (2ULL * t == a && d0 * given_num > n0 * given_den)) {
                n1 = n_cand;
                d1 = d_cand;
            }
            break;
        }
        n0 = n1;
        n1 = n2;
        d0 = d1;
        d1 = d2;
        {
            uint64_t rem = n - a * d;
            n = d;
            d = rem;
        }
    }

    *best_num = (uint32_t)n1;
    *best_den = (uint32_t)d1;
}

uint32_t a740_dp_rate_code_to_khz(uint8_t rate_code)
{
    switch (rate_code) {
    case DP_LINK_RATE_RBR:  return 162000U;
    case DP_LINK_RATE_HBR:  return 270000U;
    case DP_LINK_RATE_HBR2: return 540000U;
    case DP_LINK_RATE_HBR3: return 810000U;
    default:                return 0U;
    }
}

uint32_t a740_dp_vco_div_clk_khz(uint8_t rate_code)
{
    /* Exact Linux qmp_v3_configure_dp_clocks() pixel_freq = (rate * 10) / pixel_div */
    switch (rate_code) {
    case DP_LINK_RATE_RBR:  return 810000U;   /* 1620 MHz / 2 */
    case DP_LINK_RATE_HBR:  return 1350000U;  /* 2700 MHz / 2 */
    case DP_LINK_RATE_HBR2: return 1350000U;  /* 5400 MHz / 4 */
    case DP_LINK_RATE_HBR3: return 1350000U;  /* 8100 MHz / 6 */
    default:                return 0U;
    }
}

/*
 * Exact 1:1 port of Linux clk_rcg2_dp_set_rate() + __clk_rcg2_configure_mnd()
 * for disp_cc_mdss_dptx0_pixel0_clk_src (mnd_width=16, parent_map_4 src=2 VCO_DIV_CLK).
 */
int a740_dp_calc_pixel_mnd(uint32_t vco_div_clk_khz, uint32_t pixel_clk_khz,
                           A740_DP_MND_RESULT *out)
{
    uint32_t den = 0U, num = 0U;
    if (!out || vco_div_clk_khz == 0U || pixel_clk_khz == 0U) {
        return -1;
    }
    if (pixel_clk_khz > vco_div_clk_khz) {
        return -2;
    }

    a740_dp_rational_best_approx((uint64_t)vco_div_clk_khz, (uint64_t)pixel_clk_khz,
                                 0xFFFFU, 0xFFFFU, &den, &num);
    if (num == 0U || den == 0U || num > den) {
        return -3;
    }

    dp_zero_mem(out, sizeof(*out));
    /* disp_cc_parent_map_4: P_DP0_PHY_PLL_VCO_DIV_CLK -> cfg = 2 (bits [10:8]) */
    out->cfg = (2U << 8);
    if (num != den) {
        uint32_t n_minus_m = den - num;
        uint32_t d_val = den;
        uint32_t max_d = n_minus_m * 2U;
        if (d_val < num) d_val = num;
        if (d_val > max_d) d_val = max_d;

        out->m = (uint16_t)(num & 0xFFFFU);
        out->n = (uint16_t)(den & 0xFFFFU);
        out->n_reg = (uint16_t)((~n_minus_m) & 0xFFFFU);
        out->d_reg = (uint16_t)((~d_val) & 0xFFFFU);
        out->cfg |= (2U << 12); /* CFG_MODE_DUAL_EDGE */
    } else {
        out->m = 0U;
        out->n = 0U;
        out->n_reg = 0U;
        out->d_reg = 0U;
    }
    return 0;
}

/*
 * Exact 1:1 port of Linux msm_dp_ctrl_config_msa() (dp_ctrl.c lines 2516-2582).
 */
void a740_dp_calc_msa_mvid_nvid(uint32_t pixel_clk_khz, uint8_t link_rate_code,
                                uint32_t *out_mvid, uint32_t *out_nvid)
{
    uint32_t rate_khz = a740_dp_rate_code_to_khz(link_rate_code);
    uint32_t vco_div_khz = a740_dp_vco_div_clk_khz(link_rate_code);
    uint32_t den = 0U, num = 0U;
    uint32_t pixel_m, pixel_n, mvid, nvid;
    const uint32_t nvid_fixed = 0x8000U;

    if (rate_khz == 0U || vco_div_khz == 0U || pixel_clk_khz == 0U) {
        if (out_mvid) *out_mvid = 0U;
        if (out_nvid) *out_nvid = nvid_fixed;
        return;
    }

    a740_dp_rational_best_approx((uint64_t)vco_div_khz, (uint64_t)pixel_clk_khz,
                                 0xFFFFU, 0xFFFFU, &den, &num);
    if (den == 0U || num == 0U) {
        if (out_mvid) *out_mvid = 0U;
        if (out_nvid) *out_nvid = nvid_fixed;
        return;
    }

    pixel_m = num & 0xFFFFU;
    pixel_n = (~(den - num)) & 0xFFFFU;

    mvid = pixel_m * 5U;
    nvid = ((~pixel_n) & 0xFFFFU) + pixel_m;

    if (nvid > 0U && nvid < nvid_fixed) {
        uint32_t mult = nvid_fixed / nvid;
        mvid *= mult;
        nvid *= mult;
    }

    if (link_rate_code == DP_LINK_RATE_HBR2) {
        nvid *= 2U;
    } else if (link_rate_code == DP_LINK_RATE_HBR3) {
        nvid *= 3U;
    }

    if (out_mvid) *out_mvid = mvid;
    if (out_nvid) *out_nvid = nvid;
}

/* ============================================================================
 * Exact 1:1 Linux msm_dp_ctrl_calc_tu_parameters() (_dp_ctrl_calc_tu)
 * ========================================================================== */

typedef struct _A740_TU_ALGO_DATA {
    int64_t lclk_fp;
    int64_t pclk_fp;
    int64_t lwidth;
    int64_t lwidth_fp;
    int64_t hbp_relative_to_pclk;
    int64_t hbp_relative_to_pclk_fp;
    int32_t nlanes;
    int32_t bpp;
    int32_t bpc;

    uint32_t delay_start_link_extra_pixclk;
    int32_t extra_buffer_margin;
    int64_t ratio_fp;
    int64_t original_ratio_fp;

    int64_t err_fp;
    int64_t n_err_fp;
    int64_t n_n_err_fp;
    int32_t tu_size;
    int32_t tu_size_desired;
    int32_t tu_size_minus1;

    int32_t valid_boundary_link;
    int64_t resulting_valid_fp;
    int64_t total_valid_fp;
    int64_t effective_valid_fp;
    int64_t effective_valid_recorded_fp;
    int32_t n_tus;
    int32_t n_tus_per_lane;
    int32_t paired_tus;
    int32_t remainder_tus;
    int32_t remainder_tus_upper;
    int32_t remainder_tus_lower;
    int32_t extra_bytes;
    int32_t filler_size;
    int32_t delay_start_link;

    int32_t extra_pclk_cycles;
    int32_t extra_pclk_cycles_in_link_clk;
    int64_t ratio_by_tu_fp;
    int64_t average_valid2_fp;
    int32_t new_valid_boundary_link;
    int32_t remainder_symbols_exist;
    int32_t n_symbols;
    int64_t n_remainder_symbols_per_lane_fp;
    int64_t last_partial_tu_fp;
    int64_t tu_ratio_err_fp;

    int32_t n_tus_incl_last_incomplete_tu;
    int32_t extra_pclk_cycles_tmp;
    int32_t extra_pclk_cycles_in_link_clk_tmp;
    int32_t extra_required_bytes_new_tmp;
    int32_t filler_size_tmp;
    int32_t lower_filler_size_tmp;
    int32_t delay_start_link_tmp;

    uint8_t boundary_moderation_en;
    int32_t boundary_mod_lower_err;
    int32_t upper_boundary_count;
    int32_t lower_boundary_count;
    int32_t i_upper_boundary_count;
    int32_t i_lower_boundary_count;
    int32_t valid_lower_boundary_link;
    int32_t even_distribution_BF;
    int32_t even_distribution_legacy;
    int32_t even_distribution;
    int32_t min_hblank_violated;
    int64_t delay_start_time_fp;
    int64_t hbp_time_fp;
    int64_t hactive_time_fp;
    int64_t diff_abs_fp;

    int64_t ratio;
} A740_TU_ALGO_DATA;

static int tu_param_compare(int64_t a, int64_t b)
{
    if (a == b) return 0;
    return (a > b) ? 1 : 2;
}

static void tu_valid_boundary_calc(A740_TU_ALGO_DATA *tu)
{
    int64_t temp1_fp, temp2_fp, temp, temp1, temp2;
    int c1, c2, c3;

    temp1_fp = dp_fixp_from_fraction(tu->tu_size, 1);
    temp2_fp = dp_fixp_mul(tu->ratio_fp, temp1_fp);
    tu->new_valid_boundary_link = dp_fixp2int_ceil(temp2_fp);
    if (tu->new_valid_boundary_link <= 1) {
        return;
    }

    temp = (int64_t)tu->i_upper_boundary_count * (int64_t)tu->new_valid_boundary_link +
           (int64_t)tu->i_lower_boundary_count * (int64_t)(tu->new_valid_boundary_link - 1);
    tu->average_valid2_fp = dp_fixp_from_fraction(
        temp, (int64_t)(tu->i_upper_boundary_count + tu->i_lower_boundary_count));
    if (tu->average_valid2_fp <= 0) {
        return;
    }

    temp1_fp = dp_fixp_from_fraction(tu->bpp, 8);
    temp1_fp = dp_fixp_mul(tu->lwidth_fp, temp1_fp);
    temp2_fp = dp_fixp_div(temp1_fp, tu->average_valid2_fp);
    tu->n_tus = dp_fixp2int(temp2_fp);
    if (((uint64_t)temp2_fp & 0xFFFFFFFFULL) > 0xFFFFF000ULL) {
        tu->n_tus += 1;
    }

    temp1_fp = dp_fixp_from_fraction(tu->n_tus, 1);
    temp2_fp = dp_fixp_mul(temp1_fp, tu->average_valid2_fp);
    temp1_fp = dp_fixp_from_fraction(tu->n_symbols, 1);
    temp2_fp = temp1_fp - temp2_fp;
    temp1_fp = dp_fixp_from_fraction(tu->nlanes, 1);
    tu->n_remainder_symbols_per_lane_fp = dp_fixp_div(temp2_fp, temp1_fp);

    temp1_fp = dp_fixp_from_fraction(tu->tu_size, 1);
    tu->last_partial_tu_fp = dp_fixp_div(tu->n_remainder_symbols_per_lane_fp, temp1_fp);
    tu->remainder_symbols_exist = (tu->n_remainder_symbols_per_lane_fp != 0) ? 1 : 0;

    temp1_fp = dp_fixp_from_fraction(tu->n_tus, tu->nlanes);
    tu->n_tus_per_lane = dp_fixp2int(temp1_fp);
    if (tu->n_tus_per_lane <= 0) {
        return;
    }

    tu->paired_tus = tu->n_tus_per_lane /
                     (tu->i_upper_boundary_count + tu->i_lower_boundary_count);
    tu->remainder_tus = tu->n_tus_per_lane -
                        tu->paired_tus * (tu->i_upper_boundary_count + tu->i_lower_boundary_count);
    if (tu->remainder_tus > tu->i_upper_boundary_count) {
        tu->remainder_tus_upper = tu->i_upper_boundary_count;
        tu->remainder_tus_lower = tu->remainder_tus - tu->i_upper_boundary_count;
    } else {
        tu->remainder_tus_upper = tu->remainder_tus;
        tu->remainder_tus_lower = 0;
    }

    temp = (int64_t)tu->paired_tus *
               ((int64_t)tu->i_upper_boundary_count * tu->new_valid_boundary_link +
                (int64_t)tu->i_lower_boundary_count * (tu->new_valid_boundary_link - 1)) +
           (int64_t)tu->remainder_tus_upper * tu->new_valid_boundary_link +
           (int64_t)tu->remainder_tus_lower * (tu->new_valid_boundary_link - 1);
    tu->total_valid_fp = dp_fixp_from_fraction(temp, 1);

    if (tu->remainder_symbols_exist) {
        temp1_fp = tu->total_valid_fp + tu->n_remainder_symbols_per_lane_fp;
        temp2_fp = dp_fixp_from_fraction(tu->n_tus_per_lane, 1) + tu->last_partial_tu_fp;
        tu->effective_valid_fp = dp_fixp_div(temp1_fp, temp2_fp);
    } else {
        temp2_fp = dp_fixp_from_fraction(tu->n_tus_per_lane, 1);
        tu->effective_valid_fp = dp_fixp_div(tu->total_valid_fp, temp2_fp);
    }

    temp1_fp = dp_fixp_from_fraction(tu->tu_size, 1);
    temp2_fp = dp_fixp_mul(tu->ratio_fp, temp1_fp);
    tu->n_n_err_fp = tu->effective_valid_fp - temp2_fp;
    tu->n_err_fp = tu->average_valid2_fp - temp2_fp;
    tu->even_distribution = (tu->n_tus % tu->nlanes == 0) ? 1 : 0;

    temp1_fp = dp_fixp_from_fraction(tu->bpp, 8);
    temp1_fp = dp_fixp_mul(tu->lwidth_fp, temp1_fp);
    temp2_fp = dp_fixp_div(temp1_fp, tu->average_valid2_fp);
    tu->n_tus_incl_last_incomplete_tu = temp2_fp ? dp_fixp2int_ceil(temp2_fp) : 0;

    temp1 = 0;
    temp1_fp = dp_fixp_from_fraction(tu->tu_size, 1);
    temp2_fp = dp_fixp_mul(tu->original_ratio_fp, temp1_fp);
    temp1_fp = tu->average_valid2_fp - temp2_fp;
    temp2_fp = dp_fixp_from_fraction(tu->n_tus_incl_last_incomplete_tu, 1);
    temp1_fp = dp_fixp_mul(temp2_fp, temp1_fp);
    if (temp1_fp) temp1 = dp_fixp2int_ceil(temp1_fp);

    temp = (int64_t)tu->i_upper_boundary_count * (int64_t)tu->nlanes;
    temp1_fp = dp_fixp_from_fraction(tu->tu_size, 1);
    temp2_fp = dp_fixp_mul(tu->original_ratio_fp, temp1_fp);
    temp1_fp = dp_fixp_from_fraction(tu->new_valid_boundary_link, 1);
    temp2_fp = temp1_fp - temp2_fp;
    temp1_fp = dp_fixp_from_fraction(temp, 1);
    temp2_fp = dp_fixp_mul(temp1_fp, temp2_fp);
    temp2 = temp2_fp ? dp_fixp2int_ceil(temp2_fp) : 0;
    tu->extra_required_bytes_new_tmp = (int32_t)(temp1 + temp2);

    temp1_fp = dp_fixp_from_fraction(8, tu->bpp);
    temp2_fp = dp_fixp_from_fraction(tu->extra_required_bytes_new_tmp, 1);
    temp1_fp = dp_fixp_mul(temp2_fp, temp1_fp);
    tu->extra_pclk_cycles_tmp = temp1_fp ? dp_fixp2int_ceil(temp1_fp) : 0;

    temp1_fp = dp_fixp_from_fraction(tu->extra_pclk_cycles_tmp, 1);
    temp2_fp = dp_fixp_div(tu->lclk_fp, tu->pclk_fp);
    temp1_fp = dp_fixp_mul(temp1_fp, temp2_fp);
    tu->extra_pclk_cycles_in_link_clk_tmp = temp1_fp ? dp_fixp2int_ceil(temp1_fp) : 0;

    tu->filler_size_tmp = tu->tu_size - tu->new_valid_boundary_link;
    tu->lower_filler_size_tmp = tu->filler_size_tmp + 1;
    tu->delay_start_link_tmp = tu->extra_pclk_cycles_in_link_clk_tmp +
                               tu->lower_filler_size_tmp +
                               tu->extra_buffer_margin;

    temp1_fp = dp_fixp_from_fraction(tu->delay_start_link_tmp, 1);
    tu->delay_start_time_fp = dp_fixp_div(temp1_fp, tu->lclk_fp);

    c1 = (tu_param_compare(tu->n_n_err_fp, tu->diff_abs_fp) == 2) ? 1 : 0;
    c2 = (tu_param_compare(tu->n_n_err_fp, tu->err_fp) == 2) ? 1 : 0;
    c3 = (tu_param_compare(tu->hbp_time_fp, tu->delay_start_time_fp) == 2) ? 0 : 1;

    if (((tu->even_distribution == 1) ||
         ((tu->even_distribution_BF == 0) && (tu->even_distribution_legacy == 0))) &&
        tu->n_err_fp >= 0 && tu->n_n_err_fp >= 0 &&
        c2 &&
        (c1 || (tu->min_hblank_violated == 1)) &&
        (tu->new_valid_boundary_link - 1) > 0 &&
        c3 &&
        (tu->delay_start_link_tmp <= 1023)) {
        tu->upper_boundary_count = tu->i_upper_boundary_count;
        tu->lower_boundary_count = tu->i_lower_boundary_count;
        tu->err_fp = tu->n_n_err_fp;
        tu->boundary_moderation_en = 1U;
        tu->tu_size_desired = tu->tu_size;
        tu->valid_boundary_link = tu->new_valid_boundary_link;
        tu->effective_valid_recorded_fp = tu->effective_valid_fp;
        tu->even_distribution_BF = 1;
        tu->delay_start_link = tu->delay_start_link_tmp;
    } else if (tu->boundary_mod_lower_err == 0) {
        if (tu_param_compare(tu->n_n_err_fp, tu->diff_abs_fp) == 2) {
            tu->boundary_mod_lower_err = 1;
        }
    }
}

void a740_dp_calc_tu_parameters(uint32_t link_rate_khz, uint32_t pixel_clk_khz,
                                uint32_t h_active, uint32_t h_blank,
                                uint8_t lanes, uint8_t bpp,
                                A740_DP_TU_RESULT *out)
{
    A740_TU_ALGO_DATA tu;
    int64_t temp_fp, temp1_fp, temp2_fp;
    int64_t ratio_scale_fp = dp_fixp_from_fraction(1001, 1000);
    int64_t brute_force_thresh_fp = dp_fixp_from_fraction(1, 10);
    int32_t temp;

    if (!out) return;
    dp_zero_mem(out, sizeof(*out));
    if (link_rate_khz == 0U || pixel_clk_khz == 0U || h_active == 0U ||
        lanes == 0U || lanes > 4U || bpp == 0U) {
        return;
    }

    dp_zero_mem(&tu, sizeof(tu));
    tu.lclk_fp = dp_fixp_from_fraction((int64_t)(link_rate_khz / 1000U), 1);
    tu.pclk_fp = dp_fixp_from_fraction((int64_t)pixel_clk_khz, 1000);
    tu.lwidth = (int64_t)h_active;
    tu.hbp_relative_to_pclk = (int64_t)h_blank;
    tu.nlanes = (int32_t)lanes;
    tu.bpp = (int32_t)bpp;
    tu.bpc = tu.bpp / 3;
    tu.lwidth_fp = dp_fixp_from_fraction((int64_t)h_active, 1);
    tu.hbp_relative_to_pclk_fp = dp_fixp_from_fraction((int64_t)h_blank, 1);
    tu.err_fp = dp_fixp_from_fraction(1000, 1);

    temp1_fp = dp_fixp_from_fraction(4, 1);
    temp2_fp = dp_fixp_mul(temp1_fp, tu.lclk_fp);
    temp_fp = dp_fixp_div(temp2_fp, tu.pclk_fp);
    tu.extra_buffer_margin = dp_fixp2int_ceil(temp_fp);

    temp1_fp = dp_fixp_from_fraction(tu.bpp, 8);
    temp2_fp = dp_fixp_mul(tu.pclk_fp, temp1_fp);
    temp1_fp = dp_fixp_from_fraction(tu.nlanes, 1);
    temp2_fp = dp_fixp_div(temp2_fp, temp1_fp);
    tu.ratio_fp = dp_fixp_div(temp2_fp, tu.lclk_fp);
    tu.original_ratio_fp = tu.ratio_fp;

    tu.ratio = dp_fixp2int(tu.ratio_fp);
    if ((h_active % (uint32_t)lanes) != 0U && tu.ratio == 0) {
        tu.ratio_fp = dp_fixp_mul(tu.ratio_fp, ratio_scale_fp);
        tu.ratio = dp_fixp2int(tu.ratio_fp);
        if (tu.ratio != 0) {
            tu.ratio_fp = dp_fixp_from_fraction(1, 1);
        }
    }
    if (tu.ratio > 1) tu.ratio = 1;

    tu.tu_size_desired = 64;
    for (tu.tu_size = 32; tu.tu_size <= 64; tu.tu_size++) {
        temp1_fp = dp_fixp_from_fraction(tu.tu_size, 1);
        temp2_fp = dp_fixp_mul(tu.ratio_fp, temp1_fp);
        temp = dp_fixp2int_ceil(temp2_fp);
        temp1_fp = dp_fixp_from_fraction(temp, 1);
        tu.n_err_fp = temp1_fp - temp2_fp;
        if (tu.n_err_fp < tu.err_fp) {
            tu.err_fp = tu.n_err_fp;
            tu.tu_size_desired = tu.tu_size;
        }
    }

    tu.tu_size_minus1 = tu.tu_size_desired - 1;
    temp1_fp = dp_fixp_from_fraction(tu.tu_size_desired, 1);
    temp2_fp = dp_fixp_mul(tu.ratio_fp, temp1_fp);
    tu.valid_boundary_link = dp_fixp2int_ceil(temp2_fp);
    if (tu.valid_boundary_link <= 0) tu.valid_boundary_link = 1;

    temp1_fp = dp_fixp_from_fraction(tu.bpp, 8);
    temp2_fp = dp_fixp_mul(tu.lwidth_fp, temp1_fp);
    temp1_fp = dp_fixp_from_fraction(tu.valid_boundary_link, 1);
    temp2_fp = dp_fixp_div(temp2_fp, temp1_fp);
    tu.n_tus = dp_fixp2int(temp2_fp);
    if (((uint64_t)temp2_fp & 0xFFFFFFFFULL) > 0xFFFFF000ULL) {
        tu.n_tus += 1;
    }
    tu.even_distribution_legacy = (tu.n_tus % tu.nlanes == 0) ? 1 : 0;

    temp1_fp = dp_fixp_from_fraction(tu.tu_size_desired, 1);
    temp2_fp = dp_fixp_mul(tu.original_ratio_fp, temp1_fp);
    temp1_fp = dp_fixp_from_fraction(tu.valid_boundary_link, 1);
    temp2_fp = temp1_fp - temp2_fp;
    temp1_fp = dp_fixp_from_fraction(tu.n_tus + 1, 1);
    temp2_fp = dp_fixp_mul(temp1_fp, temp2_fp);
    temp = dp_fixp2int(temp2_fp);
    tu.extra_bytes = (temp && temp2_fp) ? dp_fixp2int_ceil(temp2_fp) : 0;

    temp1_fp = dp_fixp_from_fraction(tu.extra_bytes, 1);
    temp2_fp = dp_fixp_from_fraction(8, tu.bpp);
    temp1_fp = dp_fixp_mul(temp1_fp, temp2_fp);
    tu.extra_pclk_cycles = (temp && temp1_fp) ? dp_fixp2int_ceil(temp1_fp) : dp_fixp2int(temp1_fp);

    temp1_fp = dp_fixp_div(tu.lclk_fp, tu.pclk_fp);
    temp2_fp = dp_fixp_from_fraction(tu.extra_pclk_cycles, 1);
    temp1_fp = dp_fixp_mul(temp2_fp, temp1_fp);
    tu.extra_pclk_cycles_in_link_clk = temp1_fp ? dp_fixp2int_ceil(temp1_fp) : dp_fixp2int(temp1_fp);

    tu.filler_size = tu.tu_size_desired - tu.valid_boundary_link;
    temp1_fp = dp_fixp_from_fraction(tu.tu_size_desired, 1);
    tu.ratio_by_tu_fp = dp_fixp_mul(tu.ratio_fp, temp1_fp);
    tu.delay_start_link = tu.extra_pclk_cycles_in_link_clk +
                          tu.filler_size + tu.extra_buffer_margin;
    tu.resulting_valid_fp = dp_fixp_from_fraction(tu.valid_boundary_link, 1);

    temp1_fp = dp_fixp_from_fraction(4, 1); /* HBLANK_MARGIN */
    temp1_fp = tu.hbp_relative_to_pclk_fp - temp1_fp;
    tu.hbp_time_fp = dp_fixp_div(temp1_fp, tu.pclk_fp);
    temp1_fp = dp_fixp_from_fraction(tu.delay_start_link, 1);
    tu.delay_start_time_fp = dp_fixp_div(temp1_fp, tu.lclk_fp);
    if (tu_param_compare(tu.hbp_time_fp, tu.delay_start_time_fp) == 2) {
        tu.min_hblank_violated = 1;
    }
    tu.hactive_time_fp = dp_fixp_div(tu.lwidth_fp, tu.pclk_fp);
    if (tu_param_compare(tu.hactive_time_fp, tu.delay_start_time_fp) == 2) {
        tu.min_hblank_violated = 1;
    }

    tu.delay_start_link_extra_pixclk = 4U;
    tu.diff_abs_fp = tu.resulting_valid_fp - tu.ratio_by_tu_fp;
    if (dp_fixp2int(tu.diff_abs_fp) == 0 && tu.diff_abs_fp >= 0 && tu.diff_abs_fp <= 0xFFFFLL) {
        tu.diff_abs_fp = 0;
    }
    if (tu.diff_abs_fp < 0) {
        tu.diff_abs_fp = -tu.diff_abs_fp;
    }

    if (tu.diff_abs_fp != 0 || tu.min_hblank_violated == 1) {
        /* DP_BRUTE_FORCE == 1 in Linux dp_ctrl.c */
        (void)brute_force_thresh_fp;
        do {
            tu.err_fp = dp_fixp_from_fraction(1000, 1);
            temp1_fp = dp_fixp_div(tu.lclk_fp, tu.pclk_fp);
            temp2_fp = dp_fixp_from_fraction((int64_t)tu.delay_start_link_extra_pixclk, 1);
            temp1_fp = dp_fixp_mul(temp2_fp, temp1_fp);
            tu.extra_buffer_margin = temp1_fp ? dp_fixp2int_ceil(temp1_fp) : 0;

            temp1_fp = dp_fixp_from_fraction(tu.bpp, 8);
            temp1_fp = dp_fixp_mul(tu.lwidth_fp, temp1_fp);
            tu.n_symbols = temp1_fp ? dp_fixp2int_ceil(temp1_fp) : 0;

            for (tu.tu_size = 32; tu.tu_size <= 64; tu.tu_size++) {
                for (tu.i_upper_boundary_count = 1; tu.i_upper_boundary_count <= 15; tu.i_upper_boundary_count++) {
                    for (tu.i_lower_boundary_count = 1; tu.i_lower_boundary_count <= 15; tu.i_lower_boundary_count++) {
                        tu_valid_boundary_calc(&tu);
                    }
                }
            }
            tu.delay_start_link_extra_pixclk--;
        } while (!tu.boundary_moderation_en &&
                 tu.boundary_mod_lower_err == 1 &&
                 tu.delay_start_link_extra_pixclk != 0U);

        if (tu.boundary_moderation_en) {
            tu.valid_lower_boundary_link = tu.valid_boundary_link - 1;
            tu.tu_size_minus1 = tu.tu_size_desired - 1;
        }
    }

    out->valid_boundary_link       = (uint8_t)tu.valid_boundary_link;
    out->delay_start_link          = (uint16_t)tu.delay_start_link;
    out->boundary_moderation_en    = tu.boundary_moderation_en;
    out->valid_lower_boundary_link = (uint8_t)tu.valid_lower_boundary_link;
    out->upper_boundary_count      = (uint8_t)tu.upper_boundary_count;
    out->lower_boundary_count      = (uint8_t)tu.lower_boundary_count;
    out->tu_size_minus1            = (uint8_t)tu.tu_size_minus1;
}

/*
 * Exact 1:1 Linux msm_dp_link_adjust_levels() (dp_link.c lines 1109-1173).
 */
void a740_dp_link_adjust_levels(const uint8_t link_status[6], uint8_t lanes,
                                uint8_t *out_v_level, uint8_t *out_p_level)
{
    uint8_t v_max = 0U, p_max = 0U;
    if (!link_status || lanes == 0U || lanes > 4U) {
        if (out_v_level) *out_v_level = 0U;
        if (out_p_level) *out_p_level = 0U;
        return;
    }

    for (uint8_t i = 0U; i < lanes; i++) {
        /* link_status[4] = DPCD 0x206 (lane 0/1 adjust), link_status[5] = DPCD 0x207 (lane 2/3) */
        uint8_t reg = link_status[4U + (i >> 1)];
        uint8_t shift = (i & 1U) ? 4U : 0U;
        uint8_t req_v = (uint8_t)((reg >> shift) & 0x03U);
        uint8_t req_p = (uint8_t)((reg >> (shift + 2U)) & 0x03U);
        if (req_v > v_max) v_max = req_v;
        if (req_p > p_max) p_max = req_p;
    }

    if (v_max > DP_TRAIN_LEVEL_MAX) v_max = DP_TRAIN_LEVEL_MAX;
    if (p_max > DP_TRAIN_LEVEL_MAX) p_max = DP_TRAIN_LEVEL_MAX;
    if (p_max > (uint8_t)(DP_TRAIN_LEVEL_MAX - v_max)) {
        p_max = (uint8_t)(DP_TRAIN_LEVEL_MAX - v_max);
    }

    if (out_v_level) *out_v_level = v_max;
    if (out_p_level) *out_p_level = p_max;
}

/* ============================================================================
 * 1. Parade PS5169 Retimer (I2C 0x28 on QUP1 SE0)
 * ========================================================================== */

int a740_ps5169_configure(const A740_DP_HW_IO *io, A740_DP_ORIENTATION orient,
                          A740_DP_PIN_ASSIGN pin, uint8_t hpd_high)
{
    uint8_t mode;
    uint8_t aux_val;
    uint8_t hpd_val;

    if (!io || !io->i2c_write) {
        return -1;
    }

    mode = a740_ps5169_mode_byte(orient, pin);
    aux_val = (pin != A740_DP_PIN_NONE) ? PS5169_AUX_ENABLE_DP : PS5169_AUX_DISABLE_NON_DP;
    hpd_val = (pin != A740_DP_PIN_NONE && hpd_high != 0U) ? PS5169_HPD_PLUG_HIGH : PS5169_HPD_PLUG_LOW;

    if (io->i2c_write(io->ctx, SHENG_PS5169_I2C_ADDR, PS5169_REG_USB_MODE, mode) != 0) {
        return -2;
    }
    if (io->i2c_write(io->ctx, SHENG_PS5169_I2C_ADDR, PS5169_REG_AUX_ENABLE, aux_val) != 0) {
        return -3;
    }
    if (io->i2c_write(io->ctx, SHENG_PS5169_I2C_ADDR, PS5169_REG_HPD_PLUG, hpd_val) != 0) {
        return -4;
    }
    return 0;
}

/* ============================================================================
 * 2. QMP Combo DP PHY v6 (0x088E8000, sm8550_usb3dpphy_cfg, qmp_combo_offsets_v3)
 * ========================================================================== */

typedef struct _QMP_REG_VAL {
    uint16_t off;
    uint8_t  val;
} QMP_REG_VAL;

/* Exact verbatim from Linux phy-qcom-qmp-combo.c qmp_v6_dp_serdes_tbl[] */
static const QMP_REG_VAL kQmpV6DpSerdesTbl[] = {
    { QSERDES_V6_COM_SVS_MODE_CLK_SEL,         0x15U },
    { QSERDES_V6_COM_SYSCLK_EN_SEL,            0x3BU },
    { QSERDES_V6_COM_SYS_CLK_CTRL,             0x02U },
    { QSERDES_V6_COM_CLK_ENABLE1,              0x0CU },
    { QSERDES_V6_COM_SYSCLK_BUF_ENABLE,        0x06U },
    { QSERDES_V6_COM_CLK_SELECT,               0x30U },
    { QSERDES_V6_COM_PLL_IVCO,                 0x0FU },
    { QSERDES_V6_COM_PLL_CCTRL_MODE0,          0x36U },
    { QSERDES_V6_COM_PLL_RCTRL_MODE0,          0x16U },
    { QSERDES_V6_COM_CP_CTRL_MODE0,            0x06U },
    { QSERDES_V6_COM_DIV_FRAC_START1_MODE0,    0x00U },
    { QSERDES_V6_COM_CMN_CONFIG_1,             0x12U },
    { QSERDES_V6_COM_INTEGLOOP_GAIN0_MODE0,    0x3FU },
    { QSERDES_V6_COM_INTEGLOOP_GAIN1_MODE0,    0x00U },
    { QSERDES_V6_COM_VCO_TUNE_MAP,             0x00U },
    { QSERDES_V6_COM_BG_TIMER,                 0x0AU },
    { QSERDES_V6_COM_PLL_CORE_CLK_DIV_MODE0,   0x14U },
    { QSERDES_V6_COM_VCO_TUNE_CTRL,            0x00U },
    { QSERDES_V6_COM_PLL_BIAS_EN_CLK_BUFLR_EN, 0x17U },
    { QSERDES_V6_COM_CORE_CLK_EN,              0x0FU },
};

/* Exact verbatim from Linux phy-qcom-qmp-combo.c qmp_v6_dp_tx_tbl[] */
static const QMP_REG_VAL kQmpV6DpTxTbl[] = {
    { QSERDES_V6_TX_VMODE_CTRL1,               0x40U },
    { QSERDES_V6_TX_PRE_STALL_LDO_BOOST_EN,    0x30U },
    { QSERDES_V6_TX_INTERFACE_SELECT,          0x3BU },
    { QSERDES_V6_TX_CLKBUF_ENABLE,             0x0FU },
    { QSERDES_V6_TX_RESET_TSYNC_EN,            0x03U },
    { QSERDES_V6_TX_TRAN_DRVR_EMP_EN,          0x0FU },
    { QSERDES_V6_TX_PARRATE_REC_DET_IDLE_EN,   0x00U },
    { QSERDES_V6_TX_TX_INTERFACE_MODE,         0x00U },
    { QSERDES_V6_TX_RES_CODE_LANE_OFFSET_TX,   0x0CU },
    { QSERDES_V6_TX_RES_CODE_LANE_OFFSET_RX,   0x0CU },
    { QSERDES_V6_TX_TX_BAND,                   0x04U },
};

/* Exact verbatim from Linux phy-qcom-qmp-combo.c qmp_v6_dp_serdes_tbl_{rbr,hbr,hbr2,hbr3}[] */
static const QMP_REG_VAL kQmpV6DpSerdesRbr[] = {
    { QSERDES_V6_COM_HSCLK_SEL_1,              0x05U },
    { QSERDES_V6_COM_DEC_START_MODE0,          0x34U },
    { QSERDES_V6_COM_DIV_FRAC_START2_MODE0,    0xC0U },
    { QSERDES_V6_COM_DIV_FRAC_START3_MODE0,    0x0BU },
    { QSERDES_V6_COM_LOCK_CMP1_MODE0,          0x37U },
    { QSERDES_V6_COM_LOCK_CMP2_MODE0,          0x04U },
    { QSERDES_V6_COM_LOCK_CMP_EN,              0x04U },
    { QSERDES_V6_COM_BIN_VCOCAL_CMP_CODE1_M0,  0x71U },
    { QSERDES_V6_COM_BIN_VCOCAL_CMP_CODE2_M0,  0x0CU },
};

static const QMP_REG_VAL kQmpV6DpSerdesHbr[] = {
    { QSERDES_V6_COM_HSCLK_SEL_1,              0x03U },
    { QSERDES_V6_COM_DEC_START_MODE0,          0x34U },
    { QSERDES_V6_COM_DIV_FRAC_START2_MODE0,    0xC0U },
    { QSERDES_V6_COM_DIV_FRAC_START3_MODE0,    0x0BU },
    { QSERDES_V6_COM_LOCK_CMP1_MODE0,          0x07U },
    { QSERDES_V6_COM_LOCK_CMP2_MODE0,          0x07U },
    { QSERDES_V6_COM_LOCK_CMP_EN,              0x08U },
    { QSERDES_V6_COM_BIN_VCOCAL_CMP_CODE1_M0,  0x71U },
    { QSERDES_V6_COM_BIN_VCOCAL_CMP_CODE2_M0,  0x0CU },
};

static const QMP_REG_VAL kQmpV6DpSerdesHbr2[] = {
    { QSERDES_V6_COM_HSCLK_SEL_1,              0x01U },
    { QSERDES_V6_COM_DEC_START_MODE0,          0x46U },
    { QSERDES_V6_COM_DIV_FRAC_START2_MODE0,    0x00U },
    { QSERDES_V6_COM_DIV_FRAC_START3_MODE0,    0x05U },
    { QSERDES_V6_COM_LOCK_CMP1_MODE0,          0x0FU },
    { QSERDES_V6_COM_LOCK_CMP2_MODE0,          0x0EU },
    { QSERDES_V6_COM_LOCK_CMP_EN,              0x08U },
    { QSERDES_V6_COM_BIN_VCOCAL_CMP_CODE1_M0,  0x97U },
    { QSERDES_V6_COM_BIN_VCOCAL_CMP_CODE2_M0,  0x10U },
};

static const QMP_REG_VAL kQmpV6DpSerdesHbr3[] = {
    { QSERDES_V6_COM_HSCLK_SEL_1,              0x00U },
    { QSERDES_V6_COM_DEC_START_MODE0,          0x34U },
    { QSERDES_V6_COM_DIV_FRAC_START2_MODE0,    0xC0U },
    { QSERDES_V6_COM_DIV_FRAC_START3_MODE0,    0x0BU },
    { QSERDES_V6_COM_LOCK_CMP1_MODE0,          0x17U },
    { QSERDES_V6_COM_LOCK_CMP2_MODE0,          0x15U },
    { QSERDES_V6_COM_LOCK_CMP_EN,              0x08U },
    { QSERDES_V6_COM_BIN_VCOCAL_CMP_CODE1_M0,  0x71U },
    { QSERDES_V6_COM_BIN_VCOCAL_CMP_CODE2_M0,  0x0CU },
};

/* Exact verbatim from Linux sm8550_usb3dpphy_cfg swing/pre-emphasis tables */
static const uint8_t kQmpDpV5SwingHbrRbr[4][4] = {
    { 0x28U, 0x2FU, 0x36U, 0x3FU },
    { 0x31U, 0x3EU, 0x3FU, 0xFFU },
    { 0x36U, 0x3FU, 0xFFU, 0xFFU },
    { 0x3FU, 0xFFU, 0xFFU, 0xFFU }
};

static const uint8_t kQmpDpV6PreEmphHbrRbr[4][4] = {
    { 0x20U, 0x2DU, 0x34U, 0x3AU },
    { 0x20U, 0x2EU, 0x35U, 0xFFU },
    { 0x20U, 0x2EU, 0xFFU, 0xFFU },
    { 0x22U, 0xFFU, 0xFFU, 0xFFU }
};

static const uint8_t kQmpDpV5SwingHbr3Hbr2[4][4] = {
    { 0x22U, 0x32U, 0x36U, 0x3AU },
    { 0x29U, 0x39U, 0x3FU, 0xFFU },
    { 0x30U, 0x3FU, 0xFFU, 0xFFU },
    { 0x3FU, 0xFFU, 0xFFU, 0xFFU }
};

static const uint8_t kQmpDpV5PreEmphHbr3Hbr2[4][4] = {
    { 0x20U, 0x2CU, 0x35U, 0x3BU },
    { 0x22U, 0x2EU, 0x36U, 0xFFU },
    { 0x22U, 0x31U, 0xFFU, 0xFFU },
    { 0x24U, 0xFFU, 0xFFU, 0xFFU }
};

static void qmp_write_tbl(const A740_DP_HW_IO *io, uint32_t base,
                          const QMP_REG_VAL *tbl, size_t count)
{
    for (size_t i = 0; i < count; i++) {
        hw_wr32(io, A740_DP_MMIO_QMP, base + tbl[i].off, tbl[i].val);
    }
}

int a740_qmp_dp_com_init(const A740_DP_HW_IO *io, A740_DP_ORIENTATION orient,
                         A740_DP_PIN_ASSIGN pin)
{
    uint32_t val;
    if (!io) return -1;

    /* Power up DP_COM (SW_PWRDN = 1 -> exit power down) */
    val = hw_rd32(io, A740_DP_MMIO_QMP, QMP_V3_COM_BASE + QPHY_V3_DP_COM_POWER_DOWN_CTRL);
    hw_wr32(io, A740_DP_MMIO_QMP, QMP_V3_COM_BASE + QPHY_V3_DP_COM_POWER_DOWN_CTRL, val | 0x01U);

    /* Assert software override reset for DP PHY before mode/orientation switch */
    val = hw_rd32(io, A740_DP_MMIO_QMP, QMP_V3_COM_BASE + QPHY_V3_DP_COM_RESET_OVRD_CTRL);
    val |= QMP_DP_COM_SW_DPPHY_RESET_MUX | QMP_DP_COM_SW_DPPHY_RESET;
    hw_wr32(io, A740_DP_MMIO_QMP, QMP_V3_COM_BASE + QPHY_V3_DP_COM_RESET_OVRD_CTRL, val);

    /* Software Type-C orientation control */
    val = QMP_DP_COM_SW_PORTSELECT_MUX;
    if (orient == A740_DP_ORIENT_REVERSE) {
        val |= QMP_DP_COM_SW_PORTSELECT_VAL;
    }
    hw_wr32(io, A740_DP_MMIO_QMP, QMP_V3_COM_BASE + QPHY_V3_DP_COM_TYPEC_CTRL, val);

    if (pin == A740_DP_PIN_C_4LANE) {
        hw_wr32(io, A740_DP_MMIO_QMP, QMP_V3_COM_BASE + QPHY_V3_DP_COM_PHY_MODE_CTRL,
                QMP_DP_COM_DP_MODE);
        val = hw_rd32(io, A740_DP_MMIO_QMP, QMP_V3_COM_BASE + QPHY_V3_DP_COM_RESET_OVRD_CTRL);
        val &= ~(QMP_DP_COM_SW_DPPHY_RESET_MUX | QMP_DP_COM_SW_DPPHY_RESET);
        hw_wr32(io, A740_DP_MMIO_QMP, QMP_V3_COM_BASE + QPHY_V3_DP_COM_RESET_OVRD_CTRL, val);
    } else if (pin == A740_DP_PIN_D_2LANE) {
        hw_wr32(io, A740_DP_MMIO_QMP, QMP_V3_COM_BASE + QPHY_V3_DP_COM_PHY_MODE_CTRL,
                QMP_DP_COM_USB3_MODE | QMP_DP_COM_DP_MODE);
        val = hw_rd32(io, A740_DP_MMIO_QMP, QMP_V3_COM_BASE + QPHY_V3_DP_COM_RESET_OVRD_CTRL);
        val &= ~(QMP_DP_COM_SW_DPPHY_RESET_MUX | QMP_DP_COM_SW_DPPHY_RESET |
                 QMP_DP_COM_SW_USB3PHY_RESET_MUX | QMP_DP_COM_SW_USB3PHY_RESET);
        hw_wr32(io, A740_DP_MMIO_QMP, QMP_V3_COM_BASE + QPHY_V3_DP_COM_RESET_OVRD_CTRL, val);
    } else {
        hw_wr32(io, A740_DP_MMIO_QMP, QMP_V3_COM_BASE + QPHY_V3_DP_COM_PHY_MODE_CTRL,
                QMP_DP_COM_USB3_MODE);
        val = hw_rd32(io, A740_DP_MMIO_QMP, QMP_V3_COM_BASE + QPHY_V3_DP_COM_RESET_OVRD_CTRL);
        val &= ~(QMP_DP_COM_SW_USB3PHY_RESET_MUX | QMP_DP_COM_SW_USB3PHY_RESET);
        hw_wr32(io, A740_DP_MMIO_QMP, QMP_V3_COM_BASE + QPHY_V3_DP_COM_RESET_OVRD_CTRL, val);
    }

    val = hw_rd32(io, A740_DP_MMIO_QMP, QMP_V3_COM_BASE + QPHY_V3_DP_COM_SWI_CTRL);
    hw_wr32(io, A740_DP_MMIO_QMP, QMP_V3_COM_BASE + QPHY_V3_DP_COM_SWI_CTRL, val & ~0x03U);
    val = hw_rd32(io, A740_DP_MMIO_QMP, QMP_V3_COM_BASE + QPHY_V3_DP_COM_SW_RESET);
    hw_wr32(io, A740_DP_MMIO_QMP, QMP_V3_COM_BASE + QPHY_V3_DP_COM_SW_RESET, val & ~0x01U);
    return 0;
}

/* Exact 1:1 Linux qmp_v4_dp_aux_init() */
void a740_qmp_v4_dp_aux_init(const A740_DP_HW_IO *io)
{
    if (!io) return;

    hw_wr32(io, A740_DP_MMIO_QMP, QMP_V3_DP_PHY_BASE + QSERDES_DP_PHY_PD_CTL,
            DP_PHY_PD_CTL_PWRDN | DP_PHY_PD_CTL_PSR_PWRDN | DP_PHY_PD_CTL_AUX_PWRDN |
            DP_PHY_PD_CTL_PLL_PWRDN | DP_PHY_PD_CTL_DP_CLAMP_EN);

    /* Turn on BIAS current for PHY/PLL */
    hw_wr32(io, A740_DP_MMIO_QMP, QMP_V3_DP_SERDES_BASE + QSERDES_V6_COM_PLL_BIAS_EN_CLK_BUFLR_EN, 0x17U);

    hw_wr32(io, A740_DP_MMIO_QMP, QMP_V3_DP_PHY_BASE + QSERDES_DP_PHY_AUX_CFG0, 0x00U);
    hw_wr32(io, A740_DP_MMIO_QMP, QMP_V3_DP_PHY_BASE + QSERDES_DP_PHY_AUX_CFG1, 0x13U);
    hw_wr32(io, A740_DP_MMIO_QMP, QMP_V3_DP_PHY_BASE + QSERDES_DP_PHY_AUX_CFG2, 0xA4U);
    hw_wr32(io, A740_DP_MMIO_QMP, QMP_V3_DP_PHY_BASE + QSERDES_DP_PHY_AUX_CFG3, 0x00U);
    hw_wr32(io, A740_DP_MMIO_QMP, QMP_V3_DP_PHY_BASE + QSERDES_DP_PHY_AUX_CFG4, 0x0AU);
    hw_wr32(io, A740_DP_MMIO_QMP, QMP_V3_DP_PHY_BASE + QSERDES_DP_PHY_AUX_CFG5, 0x26U);
    hw_wr32(io, A740_DP_MMIO_QMP, QMP_V3_DP_PHY_BASE + QSERDES_DP_PHY_AUX_CFG6, 0x0AU);
    hw_wr32(io, A740_DP_MMIO_QMP, QMP_V3_DP_PHY_BASE + QSERDES_DP_PHY_AUX_CFG7, 0x03U);
    hw_wr32(io, A740_DP_MMIO_QMP, QMP_V3_DP_PHY_BASE + QSERDES_DP_PHY_AUX_CFG8, 0xB7U);
    hw_wr32(io, A740_DP_MMIO_QMP, QMP_V3_DP_PHY_BASE + QSERDES_DP_PHY_AUX_CFG9, 0x03U);

    hw_wr32(io, A740_DP_MMIO_QMP, QMP_V3_DP_PHY_BASE + QSERDES_V4_DP_PHY_AUX_INT_MASK, 0x1FU);
}

/* Exact 1:1 Linux qmp_combo_configure_dp_mode() */
void a740_qmp_combo_configure_dp_mode(const A740_DP_HW_IO *io,
                                      A740_DP_ORIENTATION orient, uint8_t lanes)
{
    uint8_t reverse = (orient == A740_DP_ORIENT_REVERSE) ? 1U : 0U;
    uint32_t val;

    if (!io) return;

    val = DP_PHY_PD_CTL_PWRDN | DP_PHY_PD_CTL_AUX_PWRDN |
          DP_PHY_PD_CTL_PLL_PWRDN | DP_PHY_PD_CTL_DP_CLAMP_EN;

    if (lanes == 4U || reverse) {
        val |= DP_PHY_PD_CTL_LANE_0_1_PWRDN;
    }
    if (lanes == 4U || !reverse) {
        val |= DP_PHY_PD_CTL_LANE_2_3_PWRDN;
    }

    hw_wr32(io, A740_DP_MMIO_QMP, QMP_V3_DP_PHY_BASE + QSERDES_DP_PHY_PD_CTL, val);
    hw_wr32(io, A740_DP_MMIO_QMP, QMP_V3_DP_PHY_BASE + QSERDES_DP_PHY_MODE,
            reverse ? 0x4CU : 0x5CU);
}

/* Exact 1:1 Linux qmp_v4_configure_dp_tx() + qmp_combo_configure_dp_swing() */
int a740_qmp_v4_configure_dp_tx(const A740_DP_HW_IO *io, uint8_t link_rate_code,
                                uint8_t v_level, uint8_t p_level)
{
    uint8_t swing_cfg, pre_cfg;

    if (!io || v_level > 3U || p_level > 3U) return -1;

    /* Program default values before writing proper values (qmp_v4_configure_dp_tx) */
    hw_wr32(io, A740_DP_MMIO_QMP, QMP_V3_DP_TXA_BASE + QSERDES_V6_TX_TX_DRV_LVL, 0x27U);
    hw_wr32(io, A740_DP_MMIO_QMP, QMP_V3_DP_TXB_BASE + QSERDES_V6_TX_TX_DRV_LVL, 0x27U);
    hw_wr32(io, A740_DP_MMIO_QMP, QMP_V3_DP_TXA_BASE + QSERDES_V6_TX_TX_EMP_POST1_LVL, 0x20U);
    hw_wr32(io, A740_DP_MMIO_QMP, QMP_V3_DP_TXB_BASE + QSERDES_V6_TX_TX_EMP_POST1_LVL, 0x20U);

    if (link_rate_code <= DP_LINK_RATE_HBR) {
        swing_cfg = kQmpDpV5SwingHbrRbr[v_level][p_level];
        pre_cfg   = kQmpDpV6PreEmphHbrRbr[v_level][p_level];
    } else {
        swing_cfg = kQmpDpV5SwingHbr3Hbr2[v_level][p_level];
        pre_cfg   = kQmpDpV5PreEmphHbr3Hbr2[v_level][p_level];
    }

    if (swing_cfg == 0xFFU && pre_cfg == 0xFFU) {
        return -2;
    }

    swing_cfg = (uint8_t)(swing_cfg | DP_PHY_TXn_MUX_EN);
    pre_cfg   = (uint8_t)(pre_cfg | DP_PHY_TXn_MUX_EN);

    hw_wr32(io, A740_DP_MMIO_QMP, QMP_V3_DP_TXA_BASE + QSERDES_V6_TX_TX_DRV_LVL, swing_cfg);
    hw_wr32(io, A740_DP_MMIO_QMP, QMP_V3_DP_TXA_BASE + QSERDES_V6_TX_TX_EMP_POST1_LVL, pre_cfg);
    hw_wr32(io, A740_DP_MMIO_QMP, QMP_V3_DP_TXB_BASE + QSERDES_V6_TX_TX_DRV_LVL, swing_cfg);
    hw_wr32(io, A740_DP_MMIO_QMP, QMP_V3_DP_TXB_BASE + QSERDES_V6_TX_TX_EMP_POST1_LVL, pre_cfg);
    return 0;
}

/* Exact 1:1 Linux qmp_combo_dp_power_on() + qmp_v4_configure_dp_phy() for SM8550 */
int a740_qmp_v6_dp_power_on(const A740_DP_HW_IO *io, A740_DP_ORIENTATION orient,
                            uint8_t lanes, uint8_t link_rate_code,
                            uint8_t v_level, uint8_t p_level)
{
    uint32_t vco_div;
    uint32_t bias0_en, drvr0_en, bias1_en, drvr1_en;
    uint8_t reverse = (orient == A740_DP_ORIENT_REVERSE) ? 1U : 0U;

    if (!io || (lanes != 1U && lanes != 2U && lanes != 4U)) {
        return -1;
    }

    /* 1. SerDes common init table */
    qmp_write_tbl(io, QMP_V3_DP_SERDES_BASE, kQmpV6DpSerdesTbl,
                  sizeof(kQmpV6DpSerdesTbl) / sizeof(kQmpV6DpSerdesTbl[0]));

    /* 2. Rate-specific SerDes PLL table + VCO_DIV */
    switch (link_rate_code) {
    case DP_LINK_RATE_RBR:
        qmp_write_tbl(io, QMP_V3_DP_SERDES_BASE, kQmpV6DpSerdesRbr,
                      sizeof(kQmpV6DpSerdesRbr) / sizeof(kQmpV6DpSerdesRbr[0]));
        vco_div = 0x1U;
        break;
    case DP_LINK_RATE_HBR:
        qmp_write_tbl(io, QMP_V3_DP_SERDES_BASE, kQmpV6DpSerdesHbr,
                      sizeof(kQmpV6DpSerdesHbr) / sizeof(kQmpV6DpSerdesHbr[0]));
        vco_div = 0x1U;
        break;
    case DP_LINK_RATE_HBR2:
        qmp_write_tbl(io, QMP_V3_DP_SERDES_BASE, kQmpV6DpSerdesHbr2,
                      sizeof(kQmpV6DpSerdesHbr2) / sizeof(kQmpV6DpSerdesHbr2[0]));
        vco_div = 0x2U;
        break;
    case DP_LINK_RATE_HBR3:
        qmp_write_tbl(io, QMP_V3_DP_SERDES_BASE, kQmpV6DpSerdesHbr3,
                      sizeof(kQmpV6DpSerdesHbr3) / sizeof(kQmpV6DpSerdesHbr3[0]));
        vco_div = 0x0U;
        break;
    default:
        return -2;
    }

    /* 3. TXA and TXB init tables */
    qmp_write_tbl(io, QMP_V3_DP_TXA_BASE, kQmpV6DpTxTbl,
                  sizeof(kQmpV6DpTxTbl) / sizeof(kQmpV6DpTxTbl[0]));
    qmp_write_tbl(io, QMP_V3_DP_TXB_BASE, kQmpV6DpTxTbl,
                  sizeof(kQmpV6DpTxTbl) / sizeof(kQmpV6DpTxTbl[0]));

    /* 4. Configure TX swing/pre-emphasis */
    (void)a740_qmp_v4_configure_dp_tx(io, link_rate_code, v_level, p_level);

    /* 5. qmp_v456_configure_dp_phy() */
    hw_wr32(io, A740_DP_MMIO_QMP, QMP_V3_DP_PHY_BASE + QSERDES_DP_PHY_CFG_1, 0x0FU);
    a740_qmp_combo_configure_dp_mode(io, orient, lanes);

    hw_wr32(io, A740_DP_MMIO_QMP, QMP_V3_DP_PHY_BASE + QSERDES_DP_PHY_AUX_CFG1, 0x13U);
    hw_wr32(io, A740_DP_MMIO_QMP, QMP_V3_DP_PHY_BASE + QSERDES_DP_PHY_AUX_CFG2, 0xA4U);
    hw_wr32(io, A740_DP_MMIO_QMP, QMP_V3_DP_PHY_BASE + QSERDES_V4_DP_PHY_TX0_TX1_LANE_CTL, 0x05U);
    hw_wr32(io, A740_DP_MMIO_QMP, QMP_V3_DP_PHY_BASE + QSERDES_V4_DP_PHY_TX2_TX3_LANE_CTL, 0x05U);
    hw_wr32(io, A740_DP_MMIO_QMP, QMP_V3_DP_PHY_BASE + QSERDES_V6_DP_PHY_VCO_DIV, vco_div);

    hw_wr32(io, A740_DP_MMIO_QMP, QMP_V3_DP_PHY_BASE + QSERDES_DP_PHY_CFG, 0x01U);
    hw_wr32(io, A740_DP_MMIO_QMP, QMP_V3_DP_PHY_BASE + QSERDES_DP_PHY_CFG, 0x05U);
    hw_wr32(io, A740_DP_MMIO_QMP, QMP_V3_DP_PHY_BASE + QSERDES_DP_PHY_CFG, 0x01U);
    hw_wr32(io, A740_DP_MMIO_QMP, QMP_V3_DP_PHY_BASE + QSERDES_DP_PHY_CFG, 0x09U);
    hw_wr32(io, A740_DP_MMIO_QMP, QMP_V3_DP_SERDES_BASE + QSERDES_V6_COM_RESETSM_CNTRL, 0x20U);

    if (hw_poll_mask(io, A740_DP_MMIO_QMP, QMP_V3_DP_SERDES_BASE + QSERDES_V6_COM_C_READY_STATUS,
                     0x01U, 0x01U, 500U, 10000U) != 0) {
        return -3;
    }
    if (hw_poll_mask(io, A740_DP_MMIO_QMP, QMP_V3_DP_SERDES_BASE + QSERDES_V6_COM_CMN_STATUS,
                     0x01U, 0x01U, 500U, 10000U) != 0) {
        return -4;
    }
    if (hw_poll_mask(io, A740_DP_MMIO_QMP, QMP_V3_DP_SERDES_BASE + QSERDES_V6_COM_CMN_STATUS,
                     0x02U, 0x02U, 500U, 10000U) != 0) {
        return -5;
    }

    hw_wr32(io, A740_DP_MMIO_QMP, QMP_V3_DP_PHY_BASE + QSERDES_DP_PHY_CFG, 0x19U);
    if (hw_poll_mask(io, A740_DP_MMIO_QMP, QMP_V3_DP_PHY_BASE + QSERDES_V6_DP_PHY_STATUS,
                     0x01U, 0x01U, 500U, 10000U) != 0) {
        return -6;
    }
    if (hw_poll_mask(io, A740_DP_MMIO_QMP, QMP_V3_DP_PHY_BASE + QSERDES_V6_DP_PHY_STATUS,
                     0x02U, 0x02U, 500U, 10000U) != 0) {
        return -7;
    }

    /* 6. qmp_v4_configure_dp_phy() lane enable & transceiver bias per lanes/orientation */
    if (lanes == 1U) {
        bias0_en = reverse ? 0x3EU : 0x15U;
        bias1_en = reverse ? 0x15U : 0x3EU;
        drvr0_en = reverse ? 0x13U : 0x10U;
        drvr1_en = reverse ? 0x10U : 0x13U;
    } else if (lanes == 2U) {
        bias0_en = reverse ? 0x3FU : 0x15U;
        bias1_en = reverse ? 0x15U : 0x3FU;
        drvr0_en = 0x10U;
        drvr1_en = 0x10U;
    } else {
        bias0_en = 0x3FU;
        bias1_en = 0x3FU;
        drvr0_en = 0x10U;
        drvr1_en = 0x10U;
    }

    hw_wr32(io, A740_DP_MMIO_QMP, QMP_V3_DP_TXA_BASE + QSERDES_V6_TX_HIGHZ_DRVR_EN, drvr0_en);
    hw_wr32(io, A740_DP_MMIO_QMP, QMP_V3_DP_TXA_BASE + QSERDES_V6_TX_TRANSCEIVER_BIAS_EN, bias0_en);
    hw_wr32(io, A740_DP_MMIO_QMP, QMP_V3_DP_TXB_BASE + QSERDES_V6_TX_HIGHZ_DRVR_EN, drvr1_en);
    hw_wr32(io, A740_DP_MMIO_QMP, QMP_V3_DP_TXB_BASE + QSERDES_V6_TX_TRANSCEIVER_BIAS_EN, bias1_en);

    hw_wr32(io, A740_DP_MMIO_QMP, QMP_V3_DP_PHY_BASE + QSERDES_DP_PHY_CFG, 0x18U);
    hw_udelay(io, 2000U);
    hw_wr32(io, A740_DP_MMIO_QMP, QMP_V3_DP_PHY_BASE + QSERDES_DP_PHY_CFG, 0x19U);

    if (hw_poll_mask(io, A740_DP_MMIO_QMP, QMP_V3_DP_PHY_BASE + QSERDES_V6_DP_PHY_STATUS,
                     0x02U, 0x02U, 500U, 10000U) != 0) {
        return -8;
    }

    hw_wr32(io, A740_DP_MMIO_QMP, QMP_V3_DP_TXA_BASE + QSERDES_V6_TX_TX_POL_INV, 0x0AU);
    hw_wr32(io, A740_DP_MMIO_QMP, QMP_V3_DP_TXB_BASE + QSERDES_V6_TX_TX_POL_INV, 0x0AU);
    hw_wr32(io, A740_DP_MMIO_QMP, QMP_V3_DP_TXA_BASE + QSERDES_V6_TX_TX_DRV_LVL, 0x27U);
    hw_wr32(io, A740_DP_MMIO_QMP, QMP_V3_DP_TXB_BASE + QSERDES_V6_TX_TX_DRV_LVL, 0x27U);
    hw_wr32(io, A740_DP_MMIO_QMP, QMP_V3_DP_TXA_BASE + QSERDES_V6_TX_TX_EMP_POST1_LVL, 0x20U);
    hw_wr32(io, A740_DP_MMIO_QMP, QMP_V3_DP_TXB_BASE + QSERDES_V6_TX_TX_EMP_POST1_LVL, 0x20U);

    if (v_level != 0U || p_level != 0U) {
        (void)a740_qmp_v4_configure_dp_tx(io, link_rate_code, v_level, p_level);
    }
    return 0;
}

void a740_qmp_dp_power_off(const A740_DP_HW_IO *io)
{
    if (!io) return;
    hw_wr32(io, A740_DP_MMIO_QMP, QMP_V3_DP_PHY_BASE + QSERDES_DP_PHY_PD_CTL,
            DP_PHY_PD_CTL_PSR_PWRDN);
    /* Return shared QMP Combo PHY mux cleanly to USB3 mode so USB/charging works after DP unplug */
    hw_wr32(io, A740_DP_MMIO_QMP, QMP_V3_COM_BASE + QPHY_V3_DP_COM_PHY_MODE_CTRL,
            QMP_DP_COM_USB3_MODE);
}

void a740_qmp_dp_aux_calibrate(const A740_DP_HW_IO *io, uint32_t step)
{
    static const uint8_t kCfg1[3] = { 0x13U, 0x23U, 0x1DU };
    if (!io) return;
    hw_wr32(io, A740_DP_MMIO_QMP, QMP_V3_DP_PHY_BASE + QSERDES_DP_PHY_AUX_CFG1,
            kCfg1[step % 3U]);
}

/* ============================================================================
 * 3. DISP_CC DP0 Clocks (0x0AF00000, dispcc-sm8550.c)
 * ========================================================================== */

static int dispcc_rcg_update(const A740_DP_HW_IO *io, uint32_t cmd_rcgr)
{
    uint32_t cmd = hw_rd32(io, A740_DP_MMIO_DISPCC, cmd_rcgr);
    hw_wr32(io, A740_DP_MMIO_DISPCC, cmd_rcgr, cmd | 0x01U); /* CMD_UPDATE */
    return hw_poll_mask(io, A740_DP_MMIO_DISPCC, cmd_rcgr, 0x01U, 0x00U, 10U, 5000U);
}

static int dispcc_cbcr_enable(const A740_DP_HW_IO *io, uint32_t cbcr)
{
    uint32_t v = hw_rd32(io, A740_DP_MMIO_DISPCC, cbcr);
    hw_wr32(io, A740_DP_MMIO_DISPCC, cbcr, v | 0x01U);
    return hw_poll_mask(io, A740_DP_MMIO_DISPCC, cbcr, 0x80000000U, 0x00000000U, 10U, 5000U);
}

static void dispcc_cbcr_disable(const A740_DP_HW_IO *io, uint32_t cbcr)
{
    uint32_t v = hw_rd32(io, A740_DP_MMIO_DISPCC, cbcr);
    hw_wr32(io, A740_DP_MMIO_DISPCC, cbcr, v & ~0x01U);
}

static void dispcc_cbcr_disable_wait(const A740_DP_HW_IO *io, uint32_t cbcr)
{
    uint32_t v = hw_rd32(io, A740_DP_MMIO_DISPCC, cbcr);
    if ((v & 0x01U) != 0U) {
        hw_wr32(io, A740_DP_MMIO_DISPCC, cbcr, v & ~0x01U);
        (void)hw_poll_mask(io, A740_DP_MMIO_DISPCC, cbcr, 0x80000000U, 0x80000000U, 10U, 5000U);
    }
}

int a740_dispcc_mdss_ready(const A740_DP_HW_IO *io)
{
    uint32_t gdscr, ahb;
    if (!io) return 0;
    gdscr = hw_rd32(io, A740_DP_MMIO_DISPCC, DISP_CC_MDSS_CORE_GDSCR);
    ahb   = hw_rd32(io, A740_DP_MMIO_DISPCC, DISP_CC_MDSS_AHB_CBCR);
    if ((gdscr & 0x80000007U) != 0x80000000U) return 0;
    if ((ahb & 0x80000001U) != 0x00000001U)   return 0;
    return 1;
}

int a740_dispcc_enable_aux_clk(const A740_DP_HW_IO *io)
{
    if (!a740_dispcc_mdss_ready(io)) {
        return -1;
    }
    /* AUX RCGR @ 0x81BC: parent_map_0 src_sel=0 (BI_TCXO 19.2 MHz), div=1 (hid=0) */
    hw_wr32(io, A740_DP_MMIO_DISPCC, DISP_CC_MDSS_DPTX0_AUX_RCGR + 0x04U, 0x00000000U);
    if (dispcc_rcg_update(io, DISP_CC_MDSS_DPTX0_AUX_RCGR) != 0) {
        return -2;
    }
    /* AUX CBCR @ 0x8058: strictly require CLK_OFF == 0! */
    if (dispcc_cbcr_enable(io, DISP_CC_MDSS_DPTX0_AUX_CBCR) != 0) {
        return -3;
    }
    return 0;
}

int a740_dispcc_enable_link_clks(const A740_DP_HW_IO *io)
{
    uint32_t link_cbcr, link_cfg;
    if (!a740_dispcc_mdss_ready(io)) {
        return -1;
    }
    /* Never reprogram LINK_RCGR while LINK_CBCR is already actively clocked on the right parent */
    link_cbcr = hw_rd32(io, A740_DP_MMIO_DISPCC, DISP_CC_MDSS_DPTX0_LINK_CBCR);
    link_cfg  = hw_rd32(io, A740_DP_MMIO_DISPCC, DISP_CC_MDSS_DPTX0_LINK_RCGR + 0x04U);
    if ((link_cbcr & 0x80000001U) != 0x00000001U || link_cfg != (1U << 8)) {
        dispcc_cbcr_disable_wait(io, DISP_CC_MDSS_DPTX0_LINK_INTF_CBCR);
        dispcc_cbcr_disable_wait(io, DISP_CC_MDSS_DPTX0_LINK_CBCR);
        /* LINK RCGR @ 0x8170: parent_map_7 src_sel=1 (P_DP0_PHY_PLL_LINK_CLK), pre_div=0 (div 1) */
        hw_wr32(io, A740_DP_MMIO_DISPCC, DISP_CC_MDSS_DPTX0_LINK_RCGR + 0x04U, (1U << 8));
        if (dispcc_rcg_update(io, DISP_CC_MDSS_DPTX0_LINK_RCGR) != 0) {
            return -2;
        }
        /* Enable DPTX0_LINK_CBCR (0x8040) */
        if (dispcc_cbcr_enable(io, DISP_CC_MDSS_DPTX0_LINK_CBCR) != 0) {
            return -3;
        }
    }
    /* Ensure DPTX0_LINK_INTF_CBCR (0x8048) is live */
    if (dispcc_cbcr_enable(io, DISP_CC_MDSS_DPTX0_LINK_INTF_CBCR) != 0) {
        return -4;
    }
    return 0;
}

int a740_dispcc_enable_pixel0_clk(const A740_DP_HW_IO *io, uint8_t link_rate_code,
                                  uint32_t pixel_clk_khz)
{
    A740_DP_MND_RESULT mnd;
    uint32_t vco_div_khz = a740_dp_vco_div_clk_khz(link_rate_code);

    if (!a740_dispcc_mdss_ready(io)) {
        return -1;
    }
    if (a740_dp_calc_pixel_mnd(vco_div_khz, pixel_clk_khz, &mnd) != 0) {
        return -2;
    }

    /* Disable PIXEL0_CBCR (wait CLK_OFF==1) BEFORE reprogramming PIXEL0_RCGR M/N/D/CFG
     * to prevent glitching DP0/DISP_CC during 4K <-> 1080p mode switches. */
    dispcc_cbcr_disable_wait(io, DISP_CC_MDSS_DPTX0_PIXEL0_CBCR);

    /* PIXEL0 RCGR @ 0x818C: CFG=+0x04, M=+0x08, N=+0x0C, D=+0x10 */
    hw_wr32(io, A740_DP_MMIO_DISPCC, DISP_CC_MDSS_DPTX0_PIXEL0_RCGR + 0x08U, mnd.m);
    hw_wr32(io, A740_DP_MMIO_DISPCC, DISP_CC_MDSS_DPTX0_PIXEL0_RCGR + 0x0CU, mnd.n_reg);
    hw_wr32(io, A740_DP_MMIO_DISPCC, DISP_CC_MDSS_DPTX0_PIXEL0_RCGR + 0x10U, mnd.d_reg);
    hw_wr32(io, A740_DP_MMIO_DISPCC, DISP_CC_MDSS_DPTX0_PIXEL0_RCGR + 0x04U, mnd.cfg);
    if (dispcc_rcg_update(io, DISP_CC_MDSS_DPTX0_PIXEL0_RCGR) != 0) {
        return -3;
    }
    if (dispcc_cbcr_enable(io, DISP_CC_MDSS_DPTX0_PIXEL0_CBCR) != 0) {
        return -4;
    }
    return 0;
}

void a740_dispcc_disable_dp_clks(const A740_DP_HW_IO *io, uint8_t disable_aux)
{
    if (!a740_dispcc_mdss_ready(io)) {
        return;
    }
    dispcc_cbcr_disable_wait(io, DISP_CC_MDSS_DPTX0_PIXEL0_CBCR);
    /* Park shared PIXEL0_RCGR safely onto BI_TCXO (src_sel=0) BEFORE QMP DP PHY PLL powers off
     * (1:1 Linux clk_rcg2_shared_disable), preventing DISP_CC deadlock on unplug/replug! */
    hw_wr32(io, A740_DP_MMIO_DISPCC, DISP_CC_MDSS_DPTX0_PIXEL0_RCGR + 0x08U, 0U);
    hw_wr32(io, A740_DP_MMIO_DISPCC, DISP_CC_MDSS_DPTX0_PIXEL0_RCGR + 0x0CU, 0U);
    hw_wr32(io, A740_DP_MMIO_DISPCC, DISP_CC_MDSS_DPTX0_PIXEL0_RCGR + 0x10U, 0U);
    hw_wr32(io, A740_DP_MMIO_DISPCC, DISP_CC_MDSS_DPTX0_PIXEL0_RCGR + 0x04U, 0U);
    (void)dispcc_rcg_update(io, DISP_CC_MDSS_DPTX0_PIXEL0_RCGR);

    dispcc_cbcr_disable(io, DISP_CC_MDSS_DPTX0_CRYPTO_CBCR);
    dispcc_cbcr_disable_wait(io, DISP_CC_MDSS_DPTX0_LINK_INTF_CBCR);
    dispcc_cbcr_disable_wait(io, DISP_CC_MDSS_DPTX0_LINK_CBCR);
    /* Park shared LINK_RCGR safely onto BI_TCXO (src_sel=0) BEFORE QMP DP PHY PLL powers off */
    hw_wr32(io, A740_DP_MMIO_DISPCC, DISP_CC_MDSS_DPTX0_LINK_RCGR + 0x04U, 0U);
    (void)dispcc_rcg_update(io, DISP_CC_MDSS_DPTX0_LINK_RCGR);

    if (disable_aux) {
        dispcc_cbcr_disable_wait(io, DISP_CC_MDSS_DPTX0_AUX_CBCR);
    }
}

/* ============================================================================
 * 4. SM8550 DP Controller (AUX, DPCD, EDID, Link Training, Video Stream, Teardown)
 * ========================================================================== */

static uint32_t dp_ahb_rd(const A740_DP_HW_IO *io, uint32_t off)
{
    return hw_rd32(io, A740_DP_MMIO_DP, SM8550_DP_AHB_OFFSET + off);
}

static void dp_ahb_wr(const A740_DP_HW_IO *io, uint32_t off, uint32_t val)
{
    hw_wr32(io, A740_DP_MMIO_DP, SM8550_DP_AHB_OFFSET + off, val);
}

static uint32_t dp_aux_rd(const A740_DP_HW_IO *io, uint32_t off)
{
    return hw_rd32(io, A740_DP_MMIO_DP, SM8550_DP_AUX_OFFSET + off);
}

static void dp_aux_wr(const A740_DP_HW_IO *io, uint32_t off, uint32_t val)
{
    hw_wr32(io, A740_DP_MMIO_DP, SM8550_DP_AUX_OFFSET + off, val);
}

static uint32_t dp_link_rd(const A740_DP_HW_IO *io, uint32_t off)
{
    return hw_rd32(io, A740_DP_MMIO_DP, SM8550_DP_LINK_OFFSET + off);
}

static void dp_link_wr(const A740_DP_HW_IO *io, uint32_t off, uint32_t val)
{
    hw_wr32(io, A740_DP_MMIO_DP, SM8550_DP_LINK_OFFSET + off, val);
}

static uint32_t dp_p0_rd(const A740_DP_HW_IO *io, uint32_t off)
{
    return hw_rd32(io, A740_DP_MMIO_DP, SM8550_DP_P0_OFFSET + off);
}

static void dp_p0_wr(const A740_DP_HW_IO *io, uint32_t off, uint32_t val)
{
    hw_wr32(io, A740_DP_MMIO_DP, SM8550_DP_P0_OFFSET + off, val);
}

void a740_dp_ctrl_reset(const A740_DP_HW_IO *io)
{
    uint32_t sw;
    if (!io) return;
    sw = dp_ahb_rd(io, DP_REG_SW_RESET);
    dp_ahb_wr(io, DP_REG_SW_RESET, sw | DP_SW_RESET_BIT);
    hw_udelay(io, 1000U);
    dp_ahb_wr(io, DP_REG_SW_RESET, sw & ~DP_SW_RESET_BIT);
}

void a740_dp_ctrl_phy_reset(const A740_DP_HW_IO *io)
{
    if (!io) return;
    dp_ahb_wr(io, DP_REG_PHY_CTRL, DP_PHY_CTRL_SW_RESET | DP_PHY_CTRL_SW_RESET_PLL);
    hw_udelay(io, 1000U);
    dp_ahb_wr(io, DP_REG_PHY_CTRL, 0U);
}

static void dp_aux_clear_hw_intrs(const A740_DP_HW_IO *io)
{
    (void)dp_aux_rd(io, DP_AUX_PHY_INT_STATUS);
    dp_aux_wr(io, DP_AUX_PHY_INT_CLEAR, 0x1FU);
    dp_aux_wr(io, DP_AUX_PHY_INT_CLEAR, 0x9FU);
    dp_aux_wr(io, DP_AUX_PHY_INT_CLEAR, 0x00U);
}

static void dp_aux_reset_hw(const A740_DP_HW_IO *io)
{
    uint32_t ctrl = dp_aux_rd(io, DP_AUX_CTRL);
    dp_aux_wr(io, DP_AUX_CTRL, ctrl | DP_AUX_CTRL_RESET);
    hw_udelay(io, 1000U);
    dp_aux_wr(io, DP_AUX_CTRL, ctrl & ~DP_AUX_CTRL_RESET);
}

void a740_dp_aux_init_hw(const A740_DP_HW_IO *io)
{
    uint32_t ctrl;
    if (!io) return;
    dp_aux_wr(io, DP_AUX_TIMEOUT_COUNT, 0xFFFFU);
    dp_aux_wr(io, DP_AUX_LIMITS, 0xFFFFU);
    ctrl = dp_aux_rd(io, DP_AUX_CTRL);
    dp_aux_wr(io, DP_AUX_CTRL, ctrl | DP_AUX_CTRL_ENABLE);
}

void a740_dp_aux_deinit_hw(const A740_DP_HW_IO *io)
{
    uint32_t ctrl;
    if (!io) return;
    ctrl = dp_aux_rd(io, DP_AUX_CTRL);
    dp_aux_wr(io, DP_AUX_CTRL, ctrl & ~DP_AUX_CTRL_ENABLE);
}

/*
 * Single AUX transaction (up to 16 bytes native or I2C-over-AUX) with DEFER retries
 * and timeout AUX reset, matching Linux dp_aux.c msm_dp_aux_transfer().
 */
int a740_dp_aux_xfer(const A740_DP_HW_IO *io, uint8_t request, uint32_t addr,
                     uint8_t *buf, uint32_t len)
{
    uint8_t native = ((request & 0x08U) != 0U) ? 1U : 0U;
    uint8_t is_read = ((request & 0x01U) != 0U) ? 1U : 0U;
    uint8_t i2c_mot = ((request & DP_AUX_I2C_MOT) != 0U) ? 1U : 0U;
    uint32_t cal_step = 0U;

    if (!io) return -1;
    if (len == 0U || !buf) return 0;
    if (len > 16U) return -2;

    for (uint32_t attempt = 0U; attempt < 7U; attempt++) {
        uint8_t hdr[4];
        uint32_t tx_bytes = is_read ? 0U : len;
        uint32_t trans_ctrl = 0U;
        uint32_t intr = 0U;
        int got_intr = 0;

        /* Clear any stale AUX interrupts in DP_INTR_STATUS */
        {
            uint32_t stale = dp_ahb_rd(io, DP_REG_INTR_STATUS) & DP_INTR_AUX_ALL;
            if (stale != 0U) {
                dp_ahb_wr(io, DP_REG_INTR_STATUS, stale << 1);
            }
        }

        hdr[0] = (uint8_t)(((addr >> 16) & 0x0FU) | (is_read ? 0x10U : 0x00U));
        hdr[1] = (uint8_t)((addr >> 8) & 0xFFU);
        hdr[2] = (uint8_t)(addr & 0xFFU);
        hdr[3] = (uint8_t)((len - 1U) & 0xFFU);

        for (uint32_t i = 0U; i < tx_bytes + 4U; i++) {
            uint32_t reg = (i < 4U) ? (uint32_t)hdr[i] : (uint32_t)buf[i - 4U];
            reg = ((reg << DP_AUX_DATA_OFFSET) & DP_AUX_DATA_MASK) | DP_AUX_DATA_WRITE;
            if (i == 0U) {
                reg |= DP_AUX_DATA_INDEX_WRITE;
            }
            dp_aux_wr(io, DP_AUX_DATA, reg);
        }

        dp_aux_wr(io, DP_AUX_TRANS_CTRL, 0U);
        dp_aux_clear_hw_intrs(io);

        if (!native) {
            trans_ctrl |= DP_AUX_TRANS_CTRL_I2C;
            trans_ctrl |= DP_AUX_TRANS_CTRL_NO_ADDR;
            if (i2c_mot) {
                trans_ctrl |= DP_AUX_TRANS_CTRL_NO_STOP;
            }
        }
        trans_ctrl |= DP_AUX_TRANS_CTRL_GO;
        dp_aux_wr(io, DP_AUX_TRANS_CTRL, trans_ctrl);

        /* Poll REG_DP_INTR_STATUS up to 25 ms */
        for (uint32_t p = 0U; p < 500U; p++) {
            intr = dp_ahb_rd(io, DP_REG_INTR_STATUS);
            if ((intr & DP_INTR_AUX_ALL) != 0U) {
                dp_ahb_wr(io, DP_REG_INTR_STATUS, (intr & DP_INTR_AUX_ALL) << 1);
                got_intr = 1;
                break;
            }
            hw_udelay(io, 50U);
        }

        if (!got_intr || (intr & DP_INTR_TIMEOUT) != 0U) {
            cal_step++;
            if ((cal_step % 3U) == 0U) {
                a740_qmp_dp_aux_calibrate(io, cal_step);
            }
            dp_aux_reset_hw(io);
            a740_dp_aux_init_hw(io);
            hw_udelay(io, 500U);
            continue;
        }

        if ((intr & DP_INTR_AUX_ERROR) != 0U) {
            dp_aux_clear_hw_intrs(io);
            hw_udelay(io, 400U);
            continue;
        }

        if ((intr & DP_INTR_NACK_DEFER) != 0U ||
            (!native && (intr & DP_INTR_I2C_DEFER) != 0U && (intr & DP_INTR_AUX_XFER_DONE) == 0U)) {
            hw_udelay(io, 400U);
            continue;
        }

        if ((intr & DP_INTR_WRONG_ADDR) != 0U ||
            (!native && (intr & DP_INTR_I2C_NACK) != 0U)) {
            return -4; /* NACK / bad addr */
        }

        if ((intr & DP_INTR_AUX_XFER_DONE) != 0U) {
            if (is_read) {
                uint32_t tc = dp_aux_rd(io, DP_AUX_TRANS_CTRL);
                dp_aux_wr(io, DP_AUX_TRANS_CTRL, tc & ~DP_AUX_TRANS_CTRL_GO);
                dp_aux_wr(io, DP_AUX_DATA, DP_AUX_DATA_INDEX_WRITE | DP_AUX_DATA_READ);
                /* Discard dummy first read (matches msm_dp_aux_cmd_fifo_rx) */
                (void)dp_aux_rd(io, DP_AUX_DATA);
                for (uint32_t i = 0U; i < len; i++) {
                    uint32_t d = dp_aux_rd(io, DP_AUX_DATA);
                    buf[i] = (uint8_t)((d >> DP_AUX_DATA_OFFSET) & 0xFFU);
                }
            }
            return (int)len;
        }
    }

    return -5; /* Exhausted retries */
}

int a740_dp_dpcd_read(const A740_DP_HW_IO *io, uint32_t addr, uint8_t *buf, uint32_t len)
{
    uint32_t done = 0U;
    if (!io || !buf || len == 0U) return -1;
    while (done < len) {
        uint32_t chunk = (len - done > 16U) ? 16U : (len - done);
        int rc = a740_dp_aux_xfer(io, DP_AUX_NATIVE_READ, addr + done, buf + done, chunk);
        if (rc != (int)chunk) {
            return -2;
        }
        done += chunk;
    }
    return 0;
}

int a740_dp_dpcd_write(const A740_DP_HW_IO *io, uint32_t addr, const uint8_t *buf, uint32_t len)
{
    uint32_t done = 0U;
    uint8_t tmp[16];
    if (!io || !buf || len == 0U) return -1;
    while (done < len) {
        uint32_t chunk = (len - done > 16U) ? 16U : (len - done);
        for (uint32_t i = 0U; i < chunk; i++) tmp[i] = buf[done + i];
        int rc = a740_dp_aux_xfer(io, DP_AUX_NATIVE_WRITE, addr + done, tmp, chunk);
        if (rc != (int)chunk) {
            return -2;
        }
        done += chunk;
    }
    return 0;
}

static int dp_edid_read_block(const A740_DP_HW_IO *io, uint8_t block_idx, uint8_t out_blk[128])
{
    uint8_t seg = (uint8_t)(block_idx >> 1);
    uint8_t base_off = (uint8_t)((block_idx & 1U) ? 0x80U : 0x00U);

    for (uint32_t pos = 0U; pos < 128U; pos += 16U) {
        uint8_t off = (uint8_t)(base_off + pos);
        if (seg != 0U) {
            uint8_t seg_b = seg;
            if (a740_dp_aux_xfer(io, (uint8_t)(DP_AUX_I2C_WRITE | DP_AUX_I2C_MOT),
                                 0x30U, &seg_b, 1U) != 1) {
                return -1;
            }
        }
        if (a740_dp_aux_xfer(io, (uint8_t)(DP_AUX_I2C_WRITE | DP_AUX_I2C_MOT),
                             0x50U, &off, 1U) != 1) {
            return -2;
        }
        if (a740_dp_aux_xfer(io, DP_AUX_I2C_READ, 0x50U, &out_blk[pos], 16U) != 16) {
            return -3;
        }
    }

    /* Verify 128-byte block checksum */
    {
        uint8_t sum = 0U;
        for (uint32_t i = 0U; i < 128U; i++) {
            sum = (uint8_t)(sum + out_blk[i]);
        }
        if (sum != 0U) {
            return -4;
        }
    }
    return 0;
}

int a740_dp_edid_read(const A740_DP_HW_IO *io, uint8_t *edid_buf, uint32_t max_len,
                      uint32_t *out_len)
{
    static const uint8_t kHdr[8] = { 0x00U, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0x00U };
    if (!io || !edid_buf || max_len < 128U || !out_len) {
        return -1;
    }
    *out_len = 0U;

    if (dp_edid_read_block(io, 0U, edid_buf) != 0) {
        return -2;
    }
    for (uint32_t i = 0U; i < 8U; i++) {
        if (edid_buf[i] != kHdr[i]) {
            return -3;
        }
    }
    *out_len = 128U;

    /* Read extension blocks 1..N (CTA-861 + DisplayID 1.3/2.0 up to max_len, e.g. 512 bytes)
     * with retry per block so cold-boot active DP-to-HDMI bridges never drop CTA/DisplayID blocks. */
    {
        uint32_t ext_cnt = (uint32_t)edid_buf[126];
        uint32_t max_blocks = max_len / 128U;
        if (ext_cnt + 1U > max_blocks) {
            ext_cnt = max_blocks - 1U;
        }
        for (uint32_t blk = 1U; blk <= ext_cnt; blk++) {
            int ok = 0;
            for (uint32_t retry = 0U; retry < 3U; retry++) {
                if (dp_edid_read_block(io, (uint8_t)blk, edid_buf + blk * 128U) == 0) {
                    ok = 1;
                    break;
                }
                hw_udelay(io, 2000U);
            }
            if (!ok) {
                break;
            }
            *out_len = (blk + 1U) * 128U;
        }
    }
    return 0;
}

static void dp_ctrl_mainlink_enable(const A740_DP_HW_IO *io)
{
    uint32_t ctrl = dp_link_rd(io, DP_LINK_MAINLINK_CTRL);
    ctrl &= ~(DP_MAINLINK_CTRL_RESET | DP_MAINLINK_CTRL_ENABLE);
    dp_link_wr(io, DP_LINK_MAINLINK_CTRL, ctrl);
    ctrl |= DP_MAINLINK_CTRL_RESET;
    dp_link_wr(io, DP_LINK_MAINLINK_CTRL, ctrl);
    ctrl &= ~DP_MAINLINK_CTRL_RESET;
    dp_link_wr(io, DP_LINK_MAINLINK_CTRL, ctrl);
    ctrl |= DP_MAINLINK_CTRL_ENABLE | DP_MAINLINK_FB_BOUNDARY_SEL;
    dp_link_wr(io, DP_LINK_MAINLINK_CTRL, ctrl);
}

static void dp_ctrl_mainlink_disable(const A740_DP_HW_IO *io)
{
    uint32_t ctrl = dp_link_rd(io, DP_LINK_MAINLINK_CTRL);
    dp_link_wr(io, DP_LINK_MAINLINK_CTRL, ctrl & ~DP_MAINLINK_CTRL_ENABLE);
}

static int dp_ctrl_set_pattern_state_bit(const A740_DP_HW_IO *io, uint32_t state_bit)
{
    uint32_t bit = 1U << (state_bit - 1U);
    uint32_t ready_bit = bit << DP_MAINLINK_READY_LT_SHIFT;
    dp_link_wr(io, DP_LINK_STATE_CTRL, bit);
    return hw_poll_mask(io, A740_DP_MMIO_DP, SM8550_DP_LINK_OFFSET + DP_LINK_MAINLINK_READY,
                        ready_bit, ready_bit, 1000U, 10000U);
}

static int dp_ctrl_update_vx_px(const A740_DP_HW_IO *io, A740_DP_STATE *st)
{
    uint8_t buf[4];
    uint8_t max_bits = 0U;
    uint8_t val;

    if (a740_qmp_v4_configure_dp_tx(io, st->active_link_rate, st->v_level, st->p_level) != 0) {
        return -1;
    }
    if (st->v_level >= DP_TRAIN_LEVEL_MAX) max_bits |= DP_TRAIN_MAX_SWING_REACHED;
    if (st->p_level >= DP_TRAIN_LEVEL_MAX) max_bits |= DP_TRAIN_MAX_PRE_EMPHASIS_REACHED;
    val = (uint8_t)(st->v_level | (st->p_level << DP_TRAIN_PRE_EMPHASIS_SHIFT) | max_bits);
    for (uint8_t i = 0U; i < st->active_lanes; i++) {
        buf[i] = val;
    }
    return a740_dp_dpcd_write(io, DPCD_TRAINING_LANE0_SET, buf, st->active_lanes);
}

static int dp_ctrl_train_cr(const A740_DP_HW_IO *io, A740_DP_STATE *st)
{
    uint8_t status[6];
    uint8_t pat = (uint8_t)(DP_TRAINING_PATTERN_1 | DP_LINK_SCRAMBLING_DISABLE);
    uint8_t old_v = 0U;

    dp_link_wr(io, DP_LINK_STATE_CTRL, 0U);
    if (dp_ctrl_set_pattern_state_bit(io, 1U) != 0) {
        return -1;
    }
    if (a740_dp_dpcd_write(io, DPCD_TRAINING_PATTERN_SET, &pat, 1U) != 0) {
        return -2;
    }

    st->v_level = 0U;
    st->p_level = 0U;
    if (dp_ctrl_update_vx_px(io, st) != 0) {
        return -3;
    }

    old_v = st->v_level;
    for (uint32_t tries = 0U; tries < 5U; tries++) {
        hw_udelay(io, 100U);
        if (a740_dp_dpcd_read(io, DPCD_LANE0_1_STATUS, status, 6U) != 0) {
            return -4;
        }
        for (uint32_t k = 0U; k < 6U; k++) st->last_lstat[k] = status[k];
        if (a740_dp_check_cr_done(status, st->active_lanes)) {
            return 0;
        }
        if (st->v_level >= DP_TRAIN_LEVEL_MAX) {
            return -5; /* Max voltage swing reached without CR */
        }
        a740_dp_link_adjust_levels(status, st->active_lanes, &st->v_level, &st->p_level);
        if (st->v_level != old_v) {
            tries = 0U;
            old_v = st->v_level;
        }
        if (dp_ctrl_update_vx_px(io, st) != 0) {
            return -6;
        }
    }
    return -7;
}

static int dp_ctrl_train_eq(const A740_DP_HW_IO *io, A740_DP_STATE *st)
{
    uint8_t status[6];
    uint8_t pat;
    uint32_t state_bit;
    uint32_t eq_delay_us = 400U;

    if (st->caps.aux_rd_interval != 0U) {
        eq_delay_us = (uint32_t)st->caps.aux_rd_interval * 4000U;
        if (eq_delay_us > 16000U) eq_delay_us = 16000U;
    }

    dp_link_wr(io, DP_LINK_STATE_CTRL, 0U);
    /* Per DP 1.4 spec & Linux msm/dp/dp_ctrl.c: use TPS4 only at HBR3 when supported,
     * TPS3 at HBR2/HBR3 when supported, and TPS2 otherwise. Active DP-to-HDMI bridges
     * commonly advertise DPCD rev 1.4 + TPS4 but reject TPS4 during HBR2 fallback. */
    if (st->active_link_rate == DP_LINK_RATE_HBR3 && st->caps.tps4_supported) {
        pat = DP_TRAINING_PATTERN_4; /* TPS4 does NOT disable scrambler */
        state_bit = 4U;
    } else if (st->active_link_rate >= DP_LINK_RATE_HBR2 && st->caps.tps3_supported) {
        pat = (uint8_t)(DP_TRAINING_PATTERN_3 | DP_LINK_SCRAMBLING_DISABLE);
        state_bit = 3U;
    } else {
        pat = (uint8_t)(DP_TRAINING_PATTERN_2 | DP_LINK_SCRAMBLING_DISABLE);
        state_bit = 2U;
    }

    if (dp_ctrl_set_pattern_state_bit(io, state_bit) != 0) {
        return -1;
    }
    if (a740_dp_dpcd_write(io, DPCD_TRAINING_PATTERN_SET, &pat, 1U) != 0) {
        return -2;
    }

    for (uint32_t tries = 0U; tries <= 5U; tries++) {
        hw_udelay(io, eq_delay_us);
        if (a740_dp_dpcd_read(io, DPCD_LANE0_1_STATUS, status, 6U) != 0) {
            return -3;
        }
        for (uint32_t k = 0U; k < 6U; k++) st->last_lstat[k] = status[k];
        if (!a740_dp_check_cr_done(status, st->active_lanes)) {
            return -4; /* Lost CR during EQ */
        }
        if (a740_dp_check_eq_done(status, st->active_lanes)) {
            return 0;
        }
        a740_dp_link_adjust_levels(status, st->active_lanes, &st->v_level, &st->p_level);
        if (dp_ctrl_update_vx_px(io, st) != 0) {
            return -5;
        }
    }
    return -6;
}

static uint8_t dp_downshift_rate(uint8_t rate)
{
    switch (rate) {
    case DP_LINK_RATE_HBR3: return DP_LINK_RATE_HBR2;
    case DP_LINK_RATE_HBR2: return DP_LINK_RATE_HBR;
    case DP_LINK_RATE_HBR:  return DP_LINK_RATE_RBR;
    default:                return 0U;
    }
}

/*
 * Full DP 1.4 link discovery + training sequence:
 *   DPCD read -> SET_POWER D0 -> QMP PHY power on -> DISP_CC link clocks ->
 *   TPS1 CR + TPS2/3/4 EQ with automatic rate/lane fallback -> clear training pattern.
 */
int a740_dp_ctrl_train_link(const A740_DP_HW_IO *io, A740_DP_STATE *st, uint8_t max_pin_lanes)
{
    uint8_t pwr = DP_SET_POWER_D0;
    uint8_t rate, lanes;
    uint8_t max_lanes;
    uint8_t clear_pat = DP_TRAINING_PATTERN_DISABLE;

    if (!io || !st) return -1;
    if (max_pin_lanes == 0U || max_pin_lanes > 4U) max_pin_lanes = 4U;

    /* 1. Read 16-byte DPCD receiver capabilities (plus DP 1.3/1.4 Extended Receiver
     * Capability Field at 0x02200 when DPCD 0x0000E bit 7 is set — matching Linux
     * drm_dp_read_dpcd_caps(), essential for DP 1.4 HBR3 USB-C to HDMI 2.0/2.1 hubs
     * that report legacy 0x12/HBR2 in 0x00000 and real 0x14/HBR3 in 0x02200!) */
    st->ds_port_present = 0U;
    for (uint32_t i = 0U; i < 4U; i++) st->ds_port_caps[i] = 0U;
    st->dprx_feature_enum = 0U;
    st->vsc_sdp_colorimetry_supported = 0U;

    if (a740_dp_dpcd_read(io, DPCD_REV, st->dpcd_raw, 16U) != 0) {
        return -2;
    }
    if (a740_dp_parse_dpcd_caps(st->dpcd_raw, &st->caps) != 0) {
        return -3;
    }
    {
        uint8_t ext_present = ((st->dpcd_raw[DPCD_TRAINING_AUX_RD_INT] & DPCD_EXT_CAP_PRESENT_BIT) != 0U ||
                               (st->caps.dpcd_rev < 0x14U && (st->dpcd_raw[DPCD_MAX_DOWNSPREAD] & 0x80U) != 0U))
                                  ? 1U : 0U;
        uint8_t ds_present = (st->dpcd_raw[DPCD_DOWNSTREAM_PORT_PRESENT] & 0x01U) ? 1U : 0U;
        if (ext_present) {
            uint8_t ext_dpcd[16];
            A740_DP_LINK_CAPS ext_caps;
            if (a740_dp_dpcd_read(io, DPCD_EXT_REV, ext_dpcd, 16U) == 0 &&
                a740_dp_parse_dpcd_caps(ext_dpcd, &ext_caps) == 0 &&
                ext_caps.dpcd_rev >= st->caps.dpcd_rev &&
                ext_caps.max_link_rate >= st->caps.max_link_rate) {
                for (uint32_t i = 0U; i < 16U; i++) {
                    st->dpcd_raw[i] = ext_dpcd[i];
                }
                st->caps = ext_caps;
                if (st->dpcd_raw[DPCD_DOWNSTREAM_PORT_PRESENT] & 0x01U) {
                    ds_present = 1U;
                }
            }
        }
        if (ds_present) {
            uint8_t ds_caps[4];
            if (a740_dp_dpcd_read(io, DPCD_DOWNSTREAM_PORT_0, ds_caps, 4U) == 0) {
                st->ds_port_present = 1U;
                for (uint32_t i = 0U; i < 4U; i++) {
                    st->ds_port_caps[i] = ds_caps[i];
                }
            }
        }
        if (ext_present || st->caps.dpcd_rev >= 0x13U) {
            uint8_t feat = 0U;
            if (a740_dp_dpcd_read(io, DPCD_DPRX_FEATURE_ENUM, &feat, 1U) == 0) {
                st->dprx_feature_enum = feat;
                st->vsc_sdp_colorimetry_supported =
                    (feat & DPCD_VSC_SDP_EXT_COLORIMETRY_SUPPORTED) ? 1U : 0U;
            }
        }
    }

    /* 2. Wake sink to D0 (DPCD 0x600 = 0x01, matching msm_dp_aux_link_power_up) */
    if (st->caps.dpcd_rev >= 0x11U) {
        for (uint32_t r = 0U; r < 3U; r++) {
            if (a740_dp_dpcd_write(io, DPCD_SET_POWER, &pwr, 1U) == 0) {
                hw_udelay(io, 1000U);
                break;
            }
            hw_udelay(io, 1000U);
        }
    }

    max_lanes = (st->caps.max_lane_count < max_pin_lanes) ? st->caps.max_lane_count : max_pin_lanes;
    rate = st->caps.max_link_rate;
    lanes = max_lanes;

    st->last_train_stage = 0U;
    st->last_train_sub_rc = 0;
    for (uint32_t k = 0U; k < 6U; k++) st->last_lstat[k] = 0U;

    /* 3. Training + fallback loop (HBR3 -> HBR2 -> HBR -> RBR, then 4 -> 2 -> 1 lanes) */
    for (uint32_t iter = 0U; iter < 8U; iter++) {
        uint32_t cfg = 0U;
        uint8_t lane_set;
        uint8_t enc[2];
        int sub_rc;

        st->active_link_rate = rate;
        st->active_lanes = lanes;
        st->v_level = 0U;
        st->p_level = 0U;

        sub_rc = a740_qmp_v6_dp_power_on(io, st->orientation, lanes, rate, 0U, 0U);
        if (sub_rc != 0) {
            st->last_train_stage = 1U;
            st->last_train_sub_rc = (int8_t)sub_rc;
            goto fallback;
        }
        sub_rc = a740_dispcc_enable_link_clks(io);
        if (sub_rc != 0) {
            st->last_train_stage = 2U;
            st->last_train_sub_rc = (int8_t)sub_rc;
            goto fallback;
        }

        dp_ctrl_mainlink_enable(io);

        /* DP_CONFIGURATION_CTRL (msm_dp_ctrl_config_ctrl_link + 8bpc RGB stream) */
        cfg = (2U << DP_CONFIG_CTRL_LSCLK_DIV_SHIFT) |
              (((uint32_t)lanes - 1U) << DP_CONFIG_CTRL_NUM_LANES_SHIFT) |
              DP_CONFIG_CTRL_P_INTERLACED |
              DP_CONFIG_CTRL_STATIC_DYNAMIC_CN |
              DP_CONFIG_CTRL_SYNC_ASYNC_CLK |
              (1U << DP_CONFIG_CTRL_BPC_SHIFT); /* 8 bpc = DP_TEST_BIT_DEPTH_8 (1) */
        if (st->caps.enhanced_framing) cfg |= DP_CONFIG_CTRL_ENHANCED_FRAMING;
        if (st->caps.assr_capable)     cfg |= DP_CONFIG_CTRL_ASSR;
        dp_link_wr(io, DP_LINK_CONFIGURATION_CTRL, cfg);

        lane_set = lanes | (st->caps.enhanced_framing ? DP_LANE_COUNT_ENHANCED_EN : 0U);
        (void)a740_dp_dpcd_write(io, DPCD_LANE_COUNT_SET, &lane_set, 1U);
        (void)a740_dp_dpcd_write(io, DPCD_LINK_BW_SET, &rate, 1U);

        enc[0] = st->caps.downspread ? 0x10U : 0x00U;
        enc[1] = 0x01U; /* DP_SET_ANSI_8B10B */
        (void)a740_dp_dpcd_write(io, DPCD_DOWNSPREAD_CTRL, enc, 2U);

        sub_rc = dp_ctrl_train_cr(io, st);
        if (sub_rc != 0) {
            st->last_train_stage = 3U;
            st->last_train_sub_rc = (int8_t)sub_rc;
            goto fallback;
        }
        sub_rc = dp_ctrl_train_eq(io, st);
        if (sub_rc != 0) {
            st->last_train_stage = 4U;
            st->last_train_sub_rc = (int8_t)sub_rc;
            goto fallback;
        }
        /* Training succeeded! Transition to normal idle/video state */
        (void)a740_dp_dpcd_write(io, DPCD_TRAINING_PATTERN_SET, &clear_pat, 1U);
        dp_link_wr(io, DP_LINK_STATE_CTRL, 0U);
        st->link_trained = 1U;
        return 0;

fallback:
        (void)a740_dp_dpcd_write(io, DPCD_TRAINING_PATTERN_SET, &clear_pat, 1U);
        dp_link_wr(io, DP_LINK_STATE_CTRL, 0U);
        dp_ctrl_mainlink_disable(io);
        a740_dispcc_disable_dp_clks(io, 0U);
        /* Power down only DP mainlink lanes/PLL during rate fallback while keeping
         * DP_COM in DP/USB3+DP mode and AUX alive (never call a740_qmp_dp_power_off()
         * here, which switches DP_COM back to USB3-only and breaks all retry rates!). */
        hw_wr32(io, A740_DP_MMIO_QMP, QMP_V3_DP_PHY_BASE + QSERDES_DP_PHY_PD_CTL,
                DP_PHY_PD_CTL_PWRDN | DP_PHY_PD_CTL_AUX_PWRDN |
                DP_PHY_PD_CTL_PLL_PWRDN | DP_PHY_PD_CTL_DP_CLAMP_EN);
        hw_udelay(io, 2000U);

        {
            uint8_t next_rate = dp_downshift_rate(rate);
            if (next_rate != 0U) {
                rate = next_rate;
            } else if (lanes > 1U) {
                lanes = (uint8_t)(lanes >> 1);
                rate = st->caps.max_link_rate;
            } else {
                break;
            }
        }
    }

    st->link_trained = 0U;
    return -10;
}

static void dp_ctrl_program_color_sdps(const A740_DP_HW_IO *io, const A740_DP_STATE *st,
                                       uint8_t bpc, int use_vsc, int send_drm_if)
{
    uint32_t orig_sdp_cfg = dp_link_rd(io, REG_DP_SDP_CFG);
    uint32_t orig_sdp_cfg2 = dp_link_rd(io, REG_DP_SDP_CFG2);
    uint32_t sdp_cfg = orig_sdp_cfg;
    uint32_t sdp_cfg2 = orig_sdp_cfg2;
    uint32_t sdp[10];
    unsigned i;

    if (use_vsc && a740_dp_build_vsc_sdp(bpc, st->color_cfg.bt2020_rgb, sdp) == 0) {
        for (i = 0U; i < 10U; i++) {
            dp_link_wr(io, REG_DP_GENERIC0_0 + i * 4U, sdp[i]);
        }
        sdp_cfg |= DP_SDP_CFG_GEN0_SDP_EN;
        sdp_cfg2 |= DP_SDP_CFG2_GEN0_SDPSIZE_VALID;
    } else {
        sdp_cfg &= ~DP_SDP_CFG_GEN0_SDP_EN;
        sdp_cfg2 &= ~DP_SDP_CFG2_GEN0_SDPSIZE_VALID;
    }

    if (send_drm_if && st->color_cfg.hdr_meta.valid &&
        a740_dp_build_drm_infoframe_sdp(&st->color_cfg.hdr_meta, sdp) == 0) {
        for (i = 0U; i < 10U; i++) {
            dp_link_wr(io, REG_DP_GENERIC1_0 + i * 4U, sdp[i]);
        }
        sdp_cfg |= DP_SDP_CFG_GEN1_SDP_EN;
        sdp_cfg2 |= DP_SDP_CFG2_GEN1_SDPSIZE_VALID;
    } else {
        sdp_cfg &= ~DP_SDP_CFG_GEN1_SDP_EN;
        sdp_cfg2 &= ~DP_SDP_CFG2_GEN1_SDPSIZE_VALID;
    }

    dp_link_wr(io, REG_DP_SDP_CFG, sdp_cfg);
    dp_link_wr(io, REG_DP_SDP_CFG2, sdp_cfg2);
    if (sdp_cfg != orig_sdp_cfg || sdp_cfg2 != orig_sdp_cfg2 || use_vsc || send_drm_if) {
        dp_link_wr(io, REG_DP_SDP_CFG3, DP_SDP_CFG3_UPDATE_SDP);
        dp_link_wr(io, REG_DP_SDP_CFG3, 0U);
    }
}

/*
 * Exact 1:1 Linux msm_dp_ctrl_on_stream() + msm_dp_panel_timing_cfg() + msm_dp_ctrl_setup_tr_unit().
 */
int a740_dp_ctrl_on_stream(const A740_DP_HW_IO *io, A740_DP_STATE *st,
                           const A740_DP_TIMING *timing)
{
    uint32_t h_total, v_total, h_start_from_sync, v_start_from_sync;
    uint32_t hs_vs_pol, active_hv, misc_val, mvid, nvid;
    uint32_t dp_tu, valid_b1, valid_b2, cfg, mainlink_ctrl, p0_cfg;
    uint8_t bpc, bpp, bpc_code;
    int use_vsc, send_drm_if;
    A740_DP_TU_RESULT tu;

    if (!io || !st || !timing || !st->link_trained || timing->pixel_clk_khz == 0U) {
        return -1;
    }
    bpc = (st->color_cfg.bpc == 10U) ? 10U : 8U;
    bpp = (bpc == 10U) ? 30U : 24U;
    bpc_code = (bpc == 10U) ? DP_BIT_DEPTH_10BPC : DP_BIT_DEPTH_8BPC;
    /* DP 1.4 section 2.2.4.3: MISC1[6]=1 + VSC SDP colorimetry is only legal when
     * DPRX_FEATURE_ENUMERATION_LIST (DPCD 0x02210) bit 3 is advertised by the receiver/PCON. */
    if ((st->color_cfg.bt2020_rgb || st->color_cfg.hdr10_active) &&
        !st->vsc_sdp_colorimetry_supported) {
        return -6;
    }
    use_vsc = (st->color_cfg.bt2020_rgb || st->color_cfg.hdr10_active) ? 1 : 0;
    send_drm_if = (use_vsc && st->color_cfg.hdr10_active && st->color_cfg.hdr_meta.valid) ? 1 : 0;
    if (!a740_dp_timing_fits_bpp(timing, st->active_link_rate, st->active_lanes,
                                 bpp, st->hdr_caps.hdmi_max_tmds_mhz)) {
        return -4; /* Pixel clock exceeds 675 MHz, link bandwidth, or HDMI TMDS limit */
    }

    /* If reconfiguring an active stream, push idle cleanly before re-programming PIXEL0_RCGR */
    if (st->stream_active) {
        if ((hw_rd32(io, A740_DP_MMIO_DISPCC, DISP_CC_MDSS_DPTX0_LINK_CBCR) & 0x80000001U) == 0x00000001U) {
            dp_link_wr(io, DP_LINK_STATE_CTRL, DP_STATE_CTRL_PUSH_IDLE);
            hw_udelay(io, 1000U);
            dp_link_wr(io, DP_LINK_STATE_CTRL, 0U);
        }
        st->stream_active = 0U;
    }

    /* Ensure DISP_CC DPTX0 LINK + LINK_INTF clocks are live (in case stream was paused earlier) */
    if (a740_dispcc_enable_link_clks(io) != 0) {
        return -5;
    }

    /* 1. Enable DISP_CC DPTX0_PIXEL0 clock with exact 16-bit M/N/D rational divider */
    if (a740_dispcc_enable_pixel0_clk(io, st->active_link_rate, timing->pixel_clk_khz) != 0) {
        return -2;
    }

    /* 2. Logical-to-physical lane mapping (identity 0,1,2,3 -> 0xE4) */
    dp_link_wr(io, DP_LINK_LANE_MAPPING, (0U << 0) | (1U << 2) | (2U << 4) | (3U << 6));

    /* 3. Peripheral flush mode */
    mainlink_ctrl = dp_link_rd(io, DP_LINK_MAINLINK_CTRL);
    if (st->dp_hw_version >= DP_HW_VERSION_1_2) {
        mainlink_ctrl |= DP_MAINLINK_FLUSH_MODE_SDE_PERIPH;
    } else {
        mainlink_ctrl |= DP_MAINLINK_FLUSH_MODE_UPDATE_SDP;
    }
    dp_link_wr(io, DP_LINK_MAINLINK_CTRL, mainlink_ctrl);

    /* 4. Stream BPC in DP_CONFIGURATION_CTRL (keep bit 7 cleared for BT.2020 RGB;
     * VSC SDP is enabled via GEN0 + SDP_CFG/CFG2/CFG3 + MISC1[6]). */
    cfg = dp_link_rd(io, DP_LINK_CONFIGURATION_CTRL);
    cfg &= ~(DP_CONFIG_CTRL_RGB_YUV_MASK | DP_CONFIG_CTRL_BPC_MASK | DP_CONFIG_CTRL_SEND_VSC);
    cfg |= ((uint32_t)bpc_code << DP_CONFIG_CTRL_BPC_SHIFT);
    dp_link_wr(io, DP_LINK_CONFIGURATION_CTRL, cfg);

    /* 5. MISC1_MISC0 (synchronous clock + BPC; clear component/range/colorimetry bits [4:1]) */
    misc_val = dp_link_rd(io, DP_LINK_MISC1_MISC0);
    misc_val &= ~((0x07U << DP_MISC0_TEST_BITS_DEPTH_SHIFT) |
                  (0x0FU << DP_MISC0_COLORIMETRY_SHIFT) |
                  DP_MISC1_VSC_SDP_COLORIMETRY);
    misc_val |= ((uint32_t)bpc_code << DP_MISC0_TEST_BITS_DEPTH_SHIFT) | DP_MISC0_SYNCHRONOUS_CLK;
    if (use_vsc) {
        misc_val |= DP_MISC1_VSC_SDP_COLORIMETRY;
    }
    dp_link_wr(io, DP_LINK_MISC1_MISC0, misc_val);
    dp_ctrl_program_color_sdps(io, st, bpc, use_vsc, send_drm_if);

    /* 6. Panel timing MSA registers (msm_dp_panel_timing_cfg) */
    h_total = timing->h_active + timing->h_blank;
    v_total = timing->v_active + timing->v_blank;
    /* h_start_from_sync = htotal - hsync_start = h_blank - h_front_porch */
    h_start_from_sync = (timing->h_blank > timing->h_front_porch)
                            ? (timing->h_blank - timing->h_front_porch)
                            : timing->h_sync_width;
    v_start_from_sync = (timing->v_blank > timing->v_front_porch)
                            ? (timing->v_blank - timing->v_front_porch)
                            : timing->v_sync_width;

    hs_vs_pol = ((timing->v_sync_width & 0x7FFFU) << 16) |
                ((timing->vsync_pos ? 0U : 1U) << 31) |
                (timing->h_sync_width & 0x7FFFU) |
                ((timing->hsync_pos ? 0U : 1U) << 15);
    active_hv = ((timing->v_active & 0xFFFFU) << 16) | (timing->h_active & 0xFFFFU);

    dp_link_wr(io, DP_LINK_TOTAL_HOR_VER, ((v_total & 0xFFFFU) << 16) | (h_total & 0xFFFFU));
    dp_link_wr(io, DP_LINK_START_HOR_VER_SYNC,
               ((v_start_from_sync & 0xFFFFU) << 16) | (h_start_from_sync & 0xFFFFU));
    dp_link_wr(io, DP_LINK_HSYNC_VSYNC_WIDTH, hs_vs_pol);
    dp_link_wr(io, DP_LINK_ACTIVE_HOR_VER, active_hv);

    p0_cfg = dp_p0_rd(io, DP_P0_INTF_CONFIG);
    p0_cfg &= ~DP_P0_INTF_CONFIG_WIDE_BUS;
    dp_p0_wr(io, DP_P0_INTF_CONFIG, p0_cfg);
    dp_p0_wr(io, DP_P0_DSC_DTO, 0U);

    /* 7. MSA MVID / NVID (msm_dp_ctrl_config_msa) */
    a740_dp_calc_msa_mvid_nvid(timing->pixel_clk_khz, st->active_link_rate, &mvid, &nvid);
    dp_link_wr(io, DP_LINK_SOFTWARE_MVID, mvid);
    dp_link_wr(io, DP_LINK_SOFTWARE_NVID, nvid);

    /* 8. Transfer Unit (TU) calculation & programming (msm_dp_ctrl_setup_tr_unit) */
    a740_dp_calc_tu_parameters(a740_dp_rate_code_to_khz(st->active_link_rate),
                               timing->pixel_clk_khz,
                               timing->h_active, timing->h_blank,
                               st->active_lanes, bpp, &tu);

    dp_tu    = (uint32_t)tu.tu_size_minus1;
    valid_b1 = (uint32_t)tu.valid_boundary_link | ((uint32_t)tu.delay_start_link << 16);
    valid_b2 = ((uint32_t)tu.valid_lower_boundary_link << 1) |
               ((uint32_t)tu.upper_boundary_count << 16) |
               ((uint32_t)tu.lower_boundary_count << 20) |
               (tu.boundary_moderation_en ? 1U : 0U);

    dp_link_wr(io, DP_LINK_VALID_BOUNDARY, valid_b1);
    dp_link_wr(io, DP_LINK_TU, dp_tu);
    dp_link_wr(io, DP_LINK_VALID_BOUNDARY_2, valid_b2);

    /* 9. Trigger SEND_VIDEO and poll MAINLINK_READY_FOR_VIDEO */
    dp_link_wr(io, DP_LINK_STATE_CTRL, DP_STATE_CTRL_SEND_VIDEO);
    if (hw_poll_mask(io, A740_DP_MMIO_DP, SM8550_DP_LINK_OFFSET + DP_LINK_MAINLINK_READY,
                     DP_MAINLINK_READY_FOR_VIDEO, DP_MAINLINK_READY_FOR_VIDEO,
                     1000U, 20000U) != 0) {
        return -3;
    }

    st->active_timing = *timing;
    st->stream_active = 1U;
    return 0;
}

void a740_dp_ctrl_teardown(const A740_DP_HW_IO *io, A740_DP_STATE *st)
{
    int aux_live, link_live;
    if (!io || !st) return;

    aux_live = a740_dispcc_mdss_ready(io) &&
               ((hw_rd32(io, A740_DP_MMIO_DISPCC, DISP_CC_MDSS_DPTX0_AUX_CBCR) & 0x80000001U) == 0x00000001U);
    link_live = aux_live &&
                ((hw_rd32(io, A740_DP_MMIO_DISPCC, DISP_CC_MDSS_DPTX0_LINK_CBCR) & 0x80000001U) == 0x00000001U);
    if (aux_live) {
        if (link_live) {
            if (st->stream_active) {
                dp_link_wr(io, DP_LINK_STATE_CTRL, DP_STATE_CTRL_PUSH_IDLE);
                hw_udelay(io, 1000U);
                dp_link_wr(io, DP_LINK_STATE_CTRL, 0U);
            }
            /* Disable DP audio engine */
            {
                uint32_t acfg = dp_link_rd(io, REG_DP_AUDIO_CFG);
                if ((acfg & DP_AUDIO_CFG_ENABLE) != 0U) {
                    dp_link_wr(io, REG_DP_AUDIO_CFG, acfg & ~DP_AUDIO_CFG_ENABLE);
                }
            }
            dp_ctrl_mainlink_disable(io);
        }
        a740_dp_ctrl_reset(io);
        a740_dp_aux_deinit_hw(io);
    }

    a740_dispcc_disable_dp_clks(io, 0U);
    /* Reconfigure PS5169 to USB-only BEFORE clearing QMP_DP_COM_DP_MODE -> QMP_DP_COM_USB3_MODE
     * so QMP[0x0000] bit 1 acts as the final atomic ownership release barrier for QcomUsb! */
    (void)a740_ps5169_configure(io, st->orientation, A740_DP_PIN_NONE, 0U);
    a740_qmp_dp_power_off(io);

    st->audio_enabled = 0U;
    st->stream_active = 0U;
    st->link_trained = 0U;
    st->connected = 0U;
    st->edid_len = 0U;
    st->ds_port_present = 0U;
    for (uint32_t i = 0U; i < 4U; i++) st->ds_port_caps[i] = 0U;
    st->dprx_feature_enum = 0U;
    st->vsc_sdp_colorimetry_supported = 0U;
}

/* ============================================================================
 * 5. SM8550 DPU 9.0 INTF_0 Pipeline
 *    - w <= 2560: VIG2 -> LM2 -> PINGPONG_2 -> INTF_0 -> CTL_2
 *    - w >  2560: VIG2->LM2->PP2 + VIG3->LM3->PP3 -> MERGE_3D_1 -> INTF_0 -> CTL_2
 *      (SM8550 DPU 9.0 max_mixer_width = 2560 per dpu_9_0_sm8550.h; 4K 3840x2160
 *       MUST split into two 1920x2160 Layer Mixers merged via MERGE_3D_1!)
 *    Completely independent of Target 0 (VIG0+VIG1 / LM0+LM1 / INTF_1+2 / CTL_0).
 * ========================================================================== */

static void dpu9_dp_setup_sspp(const A740_DP_HW_IO *io, uint32_t sspp_off,
                               uint32_t w, uint32_t h,
                               uint32_t full_w, uint32_t full_h,
                               uint32_t fb_pa_32, uint32_t stride_bytes)
{
    uint32_t hw_wh = (h << 16) | w;
    uint32_t img_wh = (full_h << 16) | full_w;

    hw_wr32(io, A740_DP_MMIO_MDP, sspp_off + DPU9_SSPP_SRC_SIZE, hw_wh);
    hw_wr32(io, A740_DP_MMIO_MDP, sspp_off + DPU9_SSPP_SRC_IMG_SIZE, img_wh);
    hw_wr32(io, A740_DP_MMIO_MDP, sspp_off + DPU9_SSPP_SRC_XY, 0U);
    hw_wr32(io, A740_DP_MMIO_MDP, sspp_off + DPU9_SSPP_OUT_SIZE, hw_wh);
    hw_wr32(io, A740_DP_MMIO_MDP, sspp_off + DPU9_SSPP_OUT_XY, 0U);
    hw_wr32(io, A740_DP_MMIO_MDP, sspp_off + DPU9_SSPP_SRC0_ADDR, fb_pa_32);
    hw_wr32(io, A740_DP_MMIO_MDP, sspp_off + DPU9_SSPP_SRC1_ADDR, 0U);
    hw_wr32(io, A740_DP_MMIO_MDP, sspp_off + DPU9_SSPP_SRC2_ADDR, 0U);
    hw_wr32(io, A740_DP_MMIO_MDP, sspp_off + DPU9_SSPP_SRC3_ADDR, 0U);
    hw_wr32(io, A740_DP_MMIO_MDP, sspp_off + DPU9_SSPP_SRC_YSTRIDE0, stride_bytes);
    hw_wr32(io, A740_DP_MMIO_MDP, sspp_off + DPU9_SSPP_SRC_YSTRIDE1, 0U);
    hw_wr32(io, A740_DP_MMIO_MDP, sspp_off + DPU9_SSPP_SRC_FORMAT, DPU9_FMT_XRGB8888);
    hw_wr32(io, A740_DP_MMIO_MDP, sspp_off + DPU9_SSPP_SRC_UNPACK_PATTERN, DPU9_UNPACK_BGRX);
    hw_wr32(io, A740_DP_MMIO_MDP, sspp_off + DPU9_SSPP_UBWC_STATIC_CTRL, 0U);
    hw_wr32(io, A740_DP_MMIO_MDP, sspp_off + DPU9_SSPP_FETCH_CONFIG, DPU9_FETCH_CFG_RESET);
    hw_wr32(io, A740_DP_MMIO_MDP, sspp_off + DPU9_SSPP_SRC_OP_MODE, DPU9_SRC_OP_PE_OVERRIDE);
    hw_wr32(io, A740_DP_MMIO_MDP, sspp_off + DPU9_SSPP_UBWC_ERROR_STATUS, DPU9_UBWC_ERR_CLEAR_BIT);
    hw_wr32(io, A740_DP_MMIO_MDP, sspp_off + DPU9_SSPP_DECIMATION_CONFIG, 0U);
    hw_wr32(io, A740_DP_MMIO_MDP, sspp_off + DPU9_SSPP_MULTIRECT_OPMODE, 0U);

    /* Mandatory SW Pixel Extension registers whenever MDSS_MDP_OP_PE_OVERRIDE (BIT 31) is set
     * (dpu_hw_sspp.c: dpu_hw_sspp_setup_pe_config). Leaving REQ_PIXELS=0 fetches 0 lines! */
    hw_wr32(io, A740_DP_MMIO_MDP, sspp_off + DPU9_SSPP_SW_PIX_EXT_C0_LR, 0U);
    hw_wr32(io, A740_DP_MMIO_MDP, sspp_off + DPU9_SSPP_SW_PIX_EXT_C0_TB, 0U);
    hw_wr32(io, A740_DP_MMIO_MDP, sspp_off + DPU9_SSPP_SW_PIX_EXT_C0_REQ_PIXELS, hw_wh);
    hw_wr32(io, A740_DP_MMIO_MDP, sspp_off + DPU9_SSPP_SW_PIX_EXT_C1C2_LR, 0U);
    hw_wr32(io, A740_DP_MMIO_MDP, sspp_off + DPU9_SSPP_SW_PIX_EXT_C1C2_TB, 0U);
    hw_wr32(io, A740_DP_MMIO_MDP, sspp_off + DPU9_SSPP_SW_PIX_EXT_C1C2_REQ_PIXELS, hw_wh);
    hw_wr32(io, A740_DP_MMIO_MDP, sspp_off + DPU9_SSPP_SW_PIX_EXT_C3_LR, 0U);
    hw_wr32(io, A740_DP_MMIO_MDP, sspp_off + DPU9_SSPP_SW_PIX_EXT_C3_TB, 0U);
    hw_wr32(io, A740_DP_MMIO_MDP, sspp_off + DPU9_SSPP_SW_PIX_EXT_C3_REQ_PIXELS, hw_wh);

    /* Ensure VIG QSEED3/4 scaler & CSC10 are bypassed for 1:1 linear RGB scanout */
    hw_wr32(io, A740_DP_MMIO_MDP, sspp_off + DPU9_SSPP_VIG_QSEED_OP_MODE, 0U);
    hw_wr32(io, A740_DP_MMIO_MDP, sspp_off + DPU9_SSPP_VIG_CSC10_OP_MODE, 0U);

    /* SM8550 linear QoS LUT + CDP preload (dpu_9_0_sm8550.h sm8550_perf_data + sc7180_qos_linear) */
    hw_wr32(io, A740_DP_MMIO_MDP, sspp_off + DPU9_SSPP_DANGER_LUT, 0x0003FFFFU);
    hw_wr32(io, A740_DP_MMIO_MDP, sspp_off + DPU9_SSPP_SAFE_LUT, 0x0000FE00U);
    hw_wr32(io, A740_DP_MMIO_MDP, sspp_off + DPU9_SSPP_CREQ_LUT_0, 0x22335777U);
    hw_wr32(io, A740_DP_MMIO_MDP, sspp_off + DPU9_SSPP_CREQ_LUT_1, 0x00112222U);
    hw_wr32(io, A740_DP_MMIO_MDP, sspp_off + DPU9_SSPP_QOS_CTRL, 0x00000001U);
    hw_wr32(io, A740_DP_MMIO_MDP, sspp_off + DPU9_SSPP_CDP_CNTL, 0x00000009U); /* CDP_ENABLE | PRELOAD_64 */
}

static void dpu9_dp_setup_lm(const A740_DP_HW_IO *io, uint32_t lm_off,
                             uint32_t w, uint32_t h, int is_right_mixer)
{
    hw_wr32(io, A740_DP_MMIO_MDP, lm_off + DPU9_LM_OP_MODE, is_right_mixer ? (1U << 31) : 0U);
    hw_wr32(io, A740_DP_MMIO_MDP, lm_off + DPU9_LM_OUT_SIZE, (h << 16) | w);
    hw_wr32(io, A740_DP_MMIO_MDP, lm_off + DPU9_LM_BORDER_COLOR_0, 0U);
    hw_wr32(io, A740_DP_MMIO_MDP, lm_off + DPU9_LM_BORDER_COLOR_1, 0U);
    hw_wr32(io, A740_DP_MMIO_MDP, lm_off + DPU9_LM_BLEND0_CONST_ALPHA, 0x00FF0000U);
    hw_wr32(io, A740_DP_MMIO_MDP, lm_off + DPU9_LM_BLEND0_OP, 0x00000100U);
}

int a740_dpu9_dp_setup_pipeline(const A740_DP_HW_IO *io, const A740_DP_TIMING *timing,
                                uint32_t fb_pa_32, uint32_t stride_bytes)
{
    uint32_t w, h, h_bp, v_bp, hsync_period, vsync_period;
    uint32_t display_v_start, display_v_end, hsync_start_x, hsync_end_x;
    uint32_t active_hctl, display_hctl, hsync_ctl, polarity_ctl, display_data_hctl;
    uint32_t intf_sel, intf_cfg;
    int dual_lm;
    uint32_t left_w, right_w;

    if (!io || !timing || timing->h_active == 0U || timing->v_active == 0U ||
        fb_pa_32 == 0U || stride_bytes < timing->h_active * 4U) {
        return -1;
    }

    w = timing->h_active;
    h = timing->v_active;
    dual_lm = a740_dpu9_dp_needs_dual_lm(timing);
    left_w = dual_lm ? (w / 2U) : w;
    right_w = dual_lm ? (w - left_w) : 0U;

    h_bp = (timing->h_blank > (timing->h_front_porch + timing->h_sync_width))
               ? (timing->h_blank - timing->h_front_porch - timing->h_sync_width)
               : 0U;
    v_bp = (timing->v_blank > (timing->v_front_porch + timing->v_sync_width))
               ? (timing->v_blank - timing->v_front_porch - timing->v_sync_width)
               : 0U;

    /* 1. MDP TOP: select INTF_0 = INTF_DP (0x0A) preserving INTF_1/INTF_2 (bits [31:8]) */
    intf_sel = hw_rd32(io, A740_DP_MMIO_MDP, DPU9_MDP_DISP_INTF_SEL);
    intf_sel = (intf_sel & ~0xFFU) | 0x0AU;
    hw_wr32(io, A740_DP_MMIO_MDP, DPU9_MDP_DISP_INTF_SEL, intf_sel);

    /* Route DP PHY0 <-> INTF_0 (MDP_DP_PHY_INTF_SEL: INTF0=1, PHY0=1) */
    hw_wr32(io, A740_DP_MMIO_MDP, DPU9_MDP_DP_PHY_INTF_SEL, (1U << 0) | (1U << 6));

    /* 2. SSPP VIG2 (+ VIG3 for dual-LM > 2560px) + Layer Mixers LM2 (+ LM3) + MERGE_3D_1 */
    dpu9_dp_setup_sspp(io, DPU9_SSPP_VIG2_OFFSET, left_w, h, w, h, fb_pa_32, stride_bytes);
    dpu9_dp_setup_lm(io, DPU9_LM2_OFFSET, left_w, h, 0);

    if (dual_lm) {
        uint32_t right_pa = fb_pa_32 + (left_w * 4U);
        dpu9_dp_setup_sspp(io, DPU9_SSPP_VIG3_OFFSET, right_w, h, w, h, right_pa, stride_bytes);
        dpu9_dp_setup_lm(io, DPU9_LM3_OFFSET, right_w, h, 1);
        hw_wr32(io, A740_DP_MMIO_MDP, DPU9_MERGE_3D_1_OFFSET + DPU9_MERGE_3D_MUX, 0U);
        hw_wr32(io, A740_DP_MMIO_MDP, DPU9_MERGE_3D_1_OFFSET + DPU9_MERGE_3D_MODE,
                DPU9_MERGE_3D_MODE_H_ROW_INT);
    } else {
        hw_wr32(io, A740_DP_MMIO_MDP, DPU9_MERGE_3D_1_OFFSET + DPU9_MERGE_3D_MODE, 0U);
        hw_wr32(io, A740_DP_MMIO_MDP, DPU9_MERGE_3D_1_OFFSET + DPU9_MERGE_3D_MUX, 0U);
    }

    /* 3. INTF_0 (0x34000): bind PINGPONG_2 + exact dpu_hw_intf_setup_timing_engine(dp_intf=true) */
    hw_wr32(io, A740_DP_MMIO_MDP, DPU9_INTF0_OFFSET + DPU9_INTF_TIMING_ENGINE_EN, 0U);
    hw_wr32(io, A740_DP_MMIO_MDP, DPU9_INTF0_OFFSET + DPU9_INTF_MUX, 2U); /* PINGPONG_2 (paired with MERGE_3D_1) */

    hsync_period = timing->h_sync_width + h_bp + w + timing->h_front_porch;
    vsync_period = timing->v_sync_width + v_bp + h + timing->v_front_porch;

    display_v_start = ((timing->v_sync_width + v_bp) * hsync_period) +
                      timing->h_sync_width + h_bp;
    display_v_end = ((vsync_period - timing->v_front_porch) * hsync_period) -
                    timing->h_front_porch - 1U;

    hsync_start_x = h_bp + timing->h_sync_width;
    hsync_end_x = hsync_start_x + w - 1U;
    active_hctl = (hsync_end_x << 16) | hsync_start_x;
    display_hctl = active_hctl;
    display_data_hctl = active_hctl;
    hsync_ctl = (hsync_period << 16) | timing->h_sync_width;
    polarity_ctl = ((timing->vsync_pos ? 0U : 1U) << 1) |
                   ((timing->hsync_pos ? 0U : 1U) << 0);

    hw_wr32(io, A740_DP_MMIO_MDP, DPU9_INTF0_OFFSET + DPU9_INTF_HSYNC_CTL, hsync_ctl);
    hw_wr32(io, A740_DP_MMIO_MDP, DPU9_INTF0_OFFSET + DPU9_INTF_VSYNC_PERIOD_F0, vsync_period * hsync_period);
    hw_wr32(io, A740_DP_MMIO_MDP, DPU9_INTF0_OFFSET + DPU9_INTF_VSYNC_PULSE_WIDTH_F0,
            timing->v_sync_width * hsync_period);
    hw_wr32(io, A740_DP_MMIO_MDP, DPU9_INTF0_OFFSET + DPU9_INTF_DISPLAY_HCTL, display_hctl);
    hw_wr32(io, A740_DP_MMIO_MDP, DPU9_INTF0_OFFSET + DPU9_INTF_DISPLAY_V_START_F0, display_v_start);
    hw_wr32(io, A740_DP_MMIO_MDP, DPU9_INTF0_OFFSET + DPU9_INTF_DISPLAY_V_END_F0, display_v_end);
    hw_wr32(io, A740_DP_MMIO_MDP, DPU9_INTF0_OFFSET + DPU9_INTF_ACTIVE_HCTL, active_hctl);
    hw_wr32(io, A740_DP_MMIO_MDP, DPU9_INTF0_OFFSET + DPU9_INTF_ACTIVE_V_START_F0, display_v_start);
    hw_wr32(io, A740_DP_MMIO_MDP, DPU9_INTF0_OFFSET + DPU9_INTF_ACTIVE_V_END_F0,
            display_v_start + (h * hsync_period) - 1U);
    hw_wr32(io, A740_DP_MMIO_MDP, DPU9_INTF0_OFFSET + DPU9_INTF_BORDER_COLOR, 0U);
    hw_wr32(io, A740_DP_MMIO_MDP, DPU9_INTF0_OFFSET + DPU9_INTF_UNDERFLOW_COLOR, 0U);
    hw_wr32(io, A740_DP_MMIO_MDP, DPU9_INTF0_OFFSET + DPU9_INTF_HSYNC_SKEW, 0U);
    hw_wr32(io, A740_DP_MMIO_MDP, DPU9_INTF0_OFFSET + DPU9_INTF_POLARITY_CTL, polarity_ctl);
    hw_wr32(io, A740_DP_MMIO_MDP, DPU9_INTF0_OFFSET + DPU9_INTF_FRAME_LINE_COUNT_EN, 0x3U);

    intf_cfg = (1U << 29) | (1U << 30); /* ACTIVE_H_EN | ACTIVE_V_EN */
    if ((v_bp + timing->v_sync_width) < 24U && timing->v_front_porch > 0U) {
        uint32_t need_vfp = 24U - (v_bp + timing->v_sync_width);
        if (need_vfp > timing->v_front_porch) need_vfp = timing->v_front_porch;
        hw_wr32(io, A740_DP_MMIO_MDP, DPU9_INTF0_OFFSET + DPU9_INTF_PROG_FETCH_START,
                ((vsync_period - need_vfp) * hsync_period) + 1U);
        intf_cfg |= (1U << 31); /* PROG_FETCH_EN */
    }
    hw_wr32(io, A740_DP_MMIO_MDP, DPU9_INTF0_OFFSET + DPU9_INTF_CONFIG, intf_cfg);
    hw_wr32(io, A740_DP_MMIO_MDP, DPU9_INTF0_OFFSET + DPU9_INTF_PANEL_FORMAT, 0x0000213FU);
    hw_wr32(io, A740_DP_MMIO_MDP, DPU9_INTF0_OFFSET + DPU9_INTF_CONFIG2, (1U << 4)); /* DATA_HCTL_EN */
    hw_wr32(io, A740_DP_MMIO_MDP, DPU9_INTF0_OFFSET + DPU9_INTF_DISPLAY_DATA_HCTL, display_data_hctl);
    hw_wr32(io, A740_DP_MMIO_MDP, DPU9_INTF0_OFFSET + DPU9_INTF_ACTIVE_DATA_HCTL, 0U);

    /* 4. CTL_2 (0x17000): stage VIG2@LM2 (+ VIG3@LM3 + MERGE_3D_1 when dual_lm), bind INTF_0, flush & start */
    hw_wr32(io, A740_DP_MMIO_MDP, DPU9_CTL2_OFFSET + DPU9_CTL_TOP, (0xFU << 28)); /* video mode, group 0xf */
    hw_wr32(io, A740_DP_MMIO_MDP, DPU9_CTL2_OFFSET + DPU9_CTL_INTF_ACTIVE, (1U << 0)); /* INTF_0 */
    hw_wr32(io, A740_DP_MMIO_MDP, DPU9_CTL2_OFFSET + DPU9_CTL_INTF_MASTER, (1U << 0)); /* INTF_0 */
    hw_wr32(io, A740_DP_MMIO_MDP, DPU9_CTL2_OFFSET + DPU9_CTL_MERGE_3D_ACTIVE,
            dual_lm ? (1U << 1) : 0U); /* MERGE_3D_1 */
    hw_wr32(io, A740_DP_MMIO_MDP, DPU9_CTL2_OFFSET + DPU9_CTL_FETCH_PIPE_ACTIVE,
            dual_lm ? ((1U << 18) | (1U << 19)) : (1U << 18)); /* VIG2 [+ VIG3] */

    hw_wr32(io, A740_DP_MMIO_MDP, DPU9_CTL2_OFFSET + DPU9_CTL_LAYER_LM2,
            (1U << 24) | (1U << 6)); /* BORDER_OUT | VIG2@Stage0 */
    hw_wr32(io, A740_DP_MMIO_MDP, DPU9_CTL2_OFFSET + DPU9_CTL_LAYER_EXT_LM2, 0U);
    hw_wr32(io, A740_DP_MMIO_MDP, DPU9_CTL2_OFFSET + DPU9_CTL_LAYER_EXT2_LM2, 0U);
    hw_wr32(io, A740_DP_MMIO_MDP, DPU9_CTL2_OFFSET + DPU9_CTL_LAYER_EXT3_LM2, 0U);
    hw_wr32(io, A740_DP_MMIO_MDP, DPU9_CTL2_OFFSET + DPU9_CTL_LAYER_EXT4_LM2, 0U);

    hw_wr32(io, A740_DP_MMIO_MDP, DPU9_CTL2_OFFSET + DPU9_CTL_LAYER_LM3,
            dual_lm ? ((1U << 24) | (1U << 26)) : 0U); /* BORDER_OUT | VIG3@Stage0 */
    hw_wr32(io, A740_DP_MMIO_MDP, DPU9_CTL2_OFFSET + DPU9_CTL_LAYER_EXT_LM3, 0U);
    hw_wr32(io, A740_DP_MMIO_MDP, DPU9_CTL2_OFFSET + DPU9_CTL_LAYER_EXT2_LM3, 0U);
    hw_wr32(io, A740_DP_MMIO_MDP, DPU9_CTL2_OFFSET + DPU9_CTL_LAYER_EXT3_LM3, 0U);
    hw_wr32(io, A740_DP_MMIO_MDP, DPU9_CTL2_OFFSET + DPU9_CTL_LAYER_EXT4_LM3, 0U);

    hw_wr32(io, A740_DP_MMIO_MDP, DPU9_CTL2_OFFSET + DPU9_CTL_INTF_FLUSH, (1U << 0));
    hw_wr32(io, A740_DP_MMIO_MDP, DPU9_CTL2_OFFSET + DPU9_CTL_PERIPH_FLUSH, (1U << 0));
    if (dual_lm) {
        hw_wr32(io, A740_DP_MMIO_MDP, DPU9_CTL2_OFFSET + DPU9_CTL_MERGE_3D_FLUSH, (1U << 1));
        /* Flush: VIG2(2) | VIG3(18) | LM2(8) | LM3(9) | CTL(17) | MERGE_3D(23) | PERIPH(30) | INTF(31) */
        hw_wr32(io, A740_DP_MMIO_MDP, DPU9_CTL2_OFFSET + DPU9_CTL_FLUSH,
                (1U << 2) | (1U << 18) | (1U << 8) | (1U << 9) |
                (1U << 17) | (1U << 23) | (1U << 30) | (1U << 31));
    } else {
        /* Flush: VIG2(2) | LM2(8) | CTL(17) | PERIPH(30) | INTF(31) */
        hw_wr32(io, A740_DP_MMIO_MDP, DPU9_CTL2_OFFSET + DPU9_CTL_FLUSH,
                (1U << 2) | (1U << 8) | (1U << 17) | (1U << 30) | (1U << 31));
    }
    hw_wr32(io, A740_DP_MMIO_MDP, DPU9_INTF0_OFFSET + DPU9_INTF_TIMING_ENGINE_EN, 1U);
    hw_wr32(io, A740_DP_MMIO_MDP, DPU9_CTL2_OFFSET + DPU9_CTL_START, 1U);
    return 0;
}

void a740_dpu9_dp_flip(const A740_DP_HW_IO *io, uint32_t fb_pa_32, uint32_t stride_bytes)
{
    a740_dpu9_dp_flip_dual(io, fb_pa_32, stride_bytes, 0U, 0);
}

void a740_dpu9_dp_flip_ex(const A740_DP_HW_IO *io, uint32_t fb_pa_32, uint32_t stride_bytes,
                          uint32_t active_width)
{
    a740_dpu9_dp_flip_dual(io, fb_pa_32, stride_bytes, active_width,
                           (active_width > DPU9_MAX_MIXER_WIDTH) ? 1 : 0);
}

void a740_dpu9_dp_flip_dual(const A740_DP_HW_IO *io, uint32_t fb_pa_32, uint32_t stride_bytes,
                            uint32_t active_width, int dual_lm)
{
    if (!io || fb_pa_32 == 0U || stride_bytes == 0U) return;
    hw_wr32(io, A740_DP_MMIO_MDP, DPU9_SSPP_VIG2_OFFSET + DPU9_SSPP_SRC0_ADDR, fb_pa_32);
    hw_wr32(io, A740_DP_MMIO_MDP, DPU9_SSPP_VIG2_OFFSET + DPU9_SSPP_SRC_YSTRIDE0, stride_bytes);
    if (dual_lm && active_width >= 2U) {
        uint32_t right_pa = fb_pa_32 + ((active_width / 2U) * 4U);
        hw_wr32(io, A740_DP_MMIO_MDP, DPU9_SSPP_VIG3_OFFSET + DPU9_SSPP_SRC0_ADDR, right_pa);
        hw_wr32(io, A740_DP_MMIO_MDP, DPU9_SSPP_VIG3_OFFSET + DPU9_SSPP_SRC_YSTRIDE0, stride_bytes);
        hw_wr32(io, A740_DP_MMIO_MDP, DPU9_CTL2_OFFSET + DPU9_CTL_FLUSH, (1U << 2) | (1U << 18)); /* VIG2 | VIG3 */
    } else {
        hw_wr32(io, A740_DP_MMIO_MDP, DPU9_CTL2_OFFSET + DPU9_CTL_FLUSH, (1U << 2)); /* VIG2 */
    }
}

static void dpu9_dp_program_sspp_linear_mode(const A740_DP_HW_IO *io, uint32_t sspp_off,
                                             uint32_t active_width, uint32_t active_height,
                                             uint32_t src_format, uint32_t src_unpack)
{
    if (active_width > 0U && active_height > 0U) {
        hw_wr32(io, A740_DP_MMIO_MDP, sspp_off + DPU9_SSPP_SRC_IMG_SIZE,
                ((active_height & 0xFFFFU) << 16) | (active_width & 0xFFFFU));
    }
    hw_wr32(io, A740_DP_MMIO_MDP, sspp_off + DPU9_SSPP_SRC_XY, 0U);
    hw_wr32(io, A740_DP_MMIO_MDP, sspp_off + DPU9_SSPP_SRC1_ADDR, 0U);
    hw_wr32(io, A740_DP_MMIO_MDP, sspp_off + DPU9_SSPP_SRC2_ADDR, 0U);
    hw_wr32(io, A740_DP_MMIO_MDP, sspp_off + DPU9_SSPP_SRC3_ADDR, 0U);
    hw_wr32(io, A740_DP_MMIO_MDP, sspp_off + DPU9_SSPP_SRC_YSTRIDE1, 0U);
    hw_wr32(io, A740_DP_MMIO_MDP, sspp_off + DPU9_SSPP_SRC_FORMAT,
            src_format ? (src_format & ~DPU9_SRC_FMT_FETCH_UBWC) : DPU9_FMT_XRGB8888);
    hw_wr32(io, A740_DP_MMIO_MDP, sspp_off + DPU9_SSPP_SRC_UNPACK_PATTERN,
            src_unpack ? src_unpack : DPU9_UNPACK_BGRX);
    hw_wr32(io, A740_DP_MMIO_MDP, sspp_off + DPU9_SSPP_UBWC_STATIC_CTRL, 0U);
    hw_wr32(io, A740_DP_MMIO_MDP, sspp_off + DPU9_SSPP_FETCH_CONFIG, DPU9_FETCH_CFG_RESET);
    hw_wr32(io, A740_DP_MMIO_MDP, sspp_off + DPU9_SSPP_SRC_OP_MODE, DPU9_SRC_OP_PE_OVERRIDE);
    hw_wr32(io, A740_DP_MMIO_MDP, sspp_off + DPU9_SSPP_UBWC_ERROR_STATUS, DPU9_UBWC_ERR_CLEAR_BIT);
}

void a740_dpu9_dp_flip_dual_linear(const A740_DP_HW_IO *io, uint32_t fb_pa_32, uint32_t stride_bytes,
                                   uint32_t active_width, uint32_t active_height,
                                   uint32_t src_format, uint32_t src_unpack,
                                   int dual_lm, int full_teardown)
{
    if (!io || fb_pa_32 == 0U || stride_bytes == 0U) return;
    if (full_teardown) {
        dpu9_dp_program_sspp_linear_mode(io, DPU9_SSPP_VIG2_OFFSET,
                                         active_width, active_height, src_format, src_unpack);
        if (dual_lm && active_width >= 2U) {
            dpu9_dp_program_sspp_linear_mode(io, DPU9_SSPP_VIG3_OFFSET,
                                             active_width, active_height, src_format, src_unpack);
        }
    }
    a740_dpu9_dp_flip_dual(io, fb_pa_32, stride_bytes, active_width, dual_lm);
}

static void dpu9_dp_program_sspp_ubwc_mode(const A740_DP_HW_IO *io, uint32_t sspp_off,
                                           uint32_t src_x, uint32_t active_width, uint32_t active_height,
                                           uint32_t src_format, uint32_t hbb)
{
    uint32_t fmt = (src_format ? src_format : DPU9_FMT_XRGB8888) | DPU9_SRC_FMT_FETCH_UBWC;
    hw_wr32(io, A740_DP_MMIO_MDP, sspp_off + DPU9_SSPP_SRC_IMG_SIZE,
            ((active_height & 0xFFFFU) << 16) | (active_width & 0xFFFFU));
    hw_wr32(io, A740_DP_MMIO_MDP, sspp_off + DPU9_SSPP_SRC_XY, src_x & 0xFFFFU);
    hw_wr32(io, A740_DP_MMIO_MDP, sspp_off + DPU9_SSPP_SRC1_ADDR, 0U);
    hw_wr32(io, A740_DP_MMIO_MDP, sspp_off + DPU9_SSPP_SRC3_ADDR, 0U);
    hw_wr32(io, A740_DP_MMIO_MDP, sspp_off + DPU9_SSPP_SRC_FORMAT, fmt);
    hw_wr32(io, A740_DP_MMIO_MDP, sspp_off + DPU9_SSPP_SRC_UNPACK_PATTERN, DPU9_UNPACK_UBWC_WZYX);
    hw_wr32(io, A740_DP_MMIO_MDP, sspp_off + DPU9_SSPP_UBWC_STATIC_CTRL, DPU9_UBWC_STATIC_CTRL_RGB40);
    hw_wr32(io, A740_DP_MMIO_MDP, sspp_off + DPU9_SSPP_FETCH_CONFIG,
            a740_dpu9_encode_fetch_config(hbb ? hbb : DPU9_UBWC_DEFAULT_HBB));
    hw_wr32(io, A740_DP_MMIO_MDP, sspp_off + DPU9_SSPP_SRC_OP_MODE,
            DPU9_SRC_OP_BWC_EN | DPU9_SRC_OP_PE_OVERRIDE);
    hw_wr32(io, A740_DP_MMIO_MDP, sspp_off + DPU9_SSPP_UBWC_ERROR_STATUS, DPU9_UBWC_ERR_CLEAR_BIT);
}

void a740_dpu9_dp_flip_dual_ubwc(const A740_DP_HW_IO *io, uint32_t base_iova,
                                 uint32_t pixel_offset, uint32_t pixel_pitch, uint32_t flag_pitch,
                                 uint32_t active_width, uint32_t active_height,
                                 uint32_t src_format, uint32_t hbb,
                                 int dual_lm, int full_setup)
{
    uint32_t pix_addr;
    if (!io || base_iova == 0U || pixel_offset < 4096U || (pixel_offset & 4095U) != 0U ||
        pixel_pitch == 0U || flag_pitch == 0U || active_width < 16U || active_height == 0U) {
        return;
    }
    if ((uint64_t)base_iova + (uint64_t)pixel_offset > 0xFFFFFFFFULL) {
        return;
    }
    pix_addr = base_iova + pixel_offset;

    if (full_setup) {
        dpu9_dp_program_sspp_ubwc_mode(io, DPU9_SSPP_VIG2_OFFSET, 0U,
                                       active_width, active_height, src_format, hbb);
    }
    hw_wr32(io, A740_DP_MMIO_MDP, DPU9_SSPP_VIG2_OFFSET + DPU9_SSPP_SRC0_ADDR, pix_addr);
    hw_wr32(io, A740_DP_MMIO_MDP, DPU9_SSPP_VIG2_OFFSET + DPU9_SSPP_SRC2_ADDR, base_iova);
    hw_wr32(io, A740_DP_MMIO_MDP, DPU9_SSPP_VIG2_OFFSET + DPU9_SSPP_SRC_YSTRIDE0, pixel_pitch & 0xFFFFU);
    hw_wr32(io, A740_DP_MMIO_MDP, DPU9_SSPP_VIG2_OFFSET + DPU9_SSPP_SRC_YSTRIDE1, flag_pitch & 0xFFFFU);

    if (dual_lm && active_width >= 2U) {
        /* Dual-LM UBWC MUST share identical flag/pixel plane bases and use SRC_XY=half_w on VIG3! */
        if (full_setup) {
            dpu9_dp_program_sspp_ubwc_mode(io, DPU9_SSPP_VIG3_OFFSET, active_width / 2U,
                                           active_width, active_height, src_format, hbb);
        }
        hw_wr32(io, A740_DP_MMIO_MDP, DPU9_SSPP_VIG3_OFFSET + DPU9_SSPP_SRC0_ADDR, pix_addr);
        hw_wr32(io, A740_DP_MMIO_MDP, DPU9_SSPP_VIG3_OFFSET + DPU9_SSPP_SRC2_ADDR, base_iova);
        hw_wr32(io, A740_DP_MMIO_MDP, DPU9_SSPP_VIG3_OFFSET + DPU9_SSPP_SRC_YSTRIDE0, pixel_pitch & 0xFFFFU);
        hw_wr32(io, A740_DP_MMIO_MDP, DPU9_SSPP_VIG3_OFFSET + DPU9_SSPP_SRC_YSTRIDE1, flag_pitch & 0xFFFFU);
        hw_wr32(io, A740_DP_MMIO_MDP, DPU9_CTL2_OFFSET + DPU9_CTL_FLUSH, (1U << 2) | (1U << 18)); /* VIG2 | VIG3 */
    } else {
        hw_wr32(io, A740_DP_MMIO_MDP, DPU9_CTL2_OFFSET + DPU9_CTL_FLUSH, (1U << 2)); /* VIG2 */
    }
}

uint32_t a740_dpu9_dp_observe_ubwc_errors(const A740_DP_HW_IO *io, int dual_lm,
                                          A740_UBWC_ERR_STATE *err_state)
{
    uint32_t hits = 0U;
    uint32_t err;
    if (!io || !io->rd32 || !io->wr32) {
        return 0U;
    }
    err = hw_rd32(io, A740_DP_MMIO_MDP, DPU9_SSPP_VIG2_OFFSET + DPU9_SSPP_UBWC_ERROR_STATUS);
    if (err != 0U) {
        if (err_state) {
            (void)a740_ubwc_err_observe(err_state, A740_UBWC_PIPE_DP_VIG2, err);
        }
        hw_wr32(io, A740_DP_MMIO_MDP, DPU9_SSPP_VIG2_OFFSET + DPU9_SSPP_UBWC_ERROR_STATUS,
                DPU9_UBWC_ERR_CLEAR_BIT);
        hits++;
    }
    if (dual_lm) {
        err = hw_rd32(io, A740_DP_MMIO_MDP, DPU9_SSPP_VIG3_OFFSET + DPU9_SSPP_UBWC_ERROR_STATUS);
        if (err != 0U) {
            if (err_state) {
                (void)a740_ubwc_err_observe(err_state, A740_UBWC_PIPE_DP_VIG3, err);
            }
            hw_wr32(io, A740_DP_MMIO_MDP, DPU9_SSPP_VIG3_OFFSET + DPU9_SSPP_UBWC_ERROR_STATUS,
                    DPU9_UBWC_ERR_CLEAR_BIT);
            hits++;
        }
    }
    return hits;
}

void a740_dpu9_dp_disable(const A740_DP_HW_IO *io)
{
    if (!io) return;

    /* 1:1 Linux dpu_encoder_phys_vid_disable() + dpu_hw_intf_get_status() + dpu_hw_ctl_reset_control():
     * INTF_TIMING_ENGINE_EN is double-buffered and only latches at next VSync.
     * NEVER clear CTL_2 / LM2 / LM3 / MERGE_3D_1 while INTF_0 is still scanning out mid-frame! */
    hw_wr32(io, A740_DP_MMIO_MDP, DPU9_INTF0_OFFSET + DPU9_INTF_TIMING_ENGINE_EN, 0U);
    (void)hw_poll_mask(io, A740_DP_MMIO_MDP, DPU9_INTF0_OFFSET + DPU9_INTF_STATUS,
                       0x01U, 0x00U, 2000U, 60000U);

    /* Reset CTL_2 cleanly once INTF_0 is confirmed idle (dpu_hw_ctl_reset_control) */
    hw_wr32(io, A740_DP_MMIO_MDP, DPU9_CTL2_OFFSET + DPU9_CTL_SW_RESET, 1U);
    (void)hw_poll_mask(io, A740_DP_MMIO_MDP, DPU9_CTL2_OFFSET + DPU9_CTL_SW_RESET,
                       0x01U, 0x00U, 50U, 20000U);

    /* Unbind INTF_0 mux & clear CTL_2 / LM2+LM3 / MERGE_3D_1 routing */
    hw_wr32(io, A740_DP_MMIO_MDP, DPU9_INTF0_OFFSET + DPU9_INTF_MUX, 0x0FU);
    hw_wr32(io, A740_DP_MMIO_MDP, DPU9_CTL2_OFFSET + DPU9_CTL_LAYER_LM2, 0U);
    hw_wr32(io, A740_DP_MMIO_MDP, DPU9_CTL2_OFFSET + DPU9_CTL_LAYER_LM3, 0U);
    hw_wr32(io, A740_DP_MMIO_MDP, DPU9_CTL2_OFFSET + DPU9_CTL_MERGE_3D_ACTIVE, 0U);
    hw_wr32(io, A740_DP_MMIO_MDP, DPU9_CTL2_OFFSET + DPU9_CTL_FETCH_PIPE_ACTIVE, 0U);
    hw_wr32(io, A740_DP_MMIO_MDP, DPU9_CTL2_OFFSET + DPU9_CTL_INTF_ACTIVE, 0U);
    hw_wr32(io, A740_DP_MMIO_MDP, DPU9_CTL2_OFFSET + DPU9_CTL_INTF_MASTER, 0U);
    hw_wr32(io, A740_DP_MMIO_MDP, DPU9_MERGE_3D_1_OFFSET + DPU9_MERGE_3D_MODE, 0U);
    hw_wr32(io, A740_DP_MMIO_MDP, DPU9_MERGE_3D_1_OFFSET + DPU9_MERGE_3D_MUX, 0U);
    hw_wr32(io, A740_DP_MMIO_MDP, DPU9_LM2_OFFSET + DPU9_LM_OP_MODE, 0U);
    hw_wr32(io, A740_DP_MMIO_MDP, DPU9_LM3_OFFSET + DPU9_LM_OP_MODE, 0U);
    hw_wr32(io, A740_DP_MMIO_MDP, DPU9_CTL2_OFFSET + DPU9_CTL_INTF_FLUSH, (1U << 0));
    hw_wr32(io, A740_DP_MMIO_MDP, DPU9_CTL2_OFFSET + DPU9_CTL_MERGE_3D_FLUSH, (1U << 1));
    hw_wr32(io, A740_DP_MMIO_MDP, DPU9_CTL2_OFFSET + DPU9_CTL_FLUSH,
            (1U << 2) | (1U << 18) | (1U << 8) | (1U << 9) |
            (1U << 17) | (1U << 23) | (1U << 31));
}

void a740_dpu9_dp_flush_periph(const A740_DP_HW_IO *io)
{
    if (!io) return;
    /* Latch buffered DPTX SDP / InfoFrame updates under DP_MAINLINK_FLUSH_MODE_SDE_PERIPH. */
    hw_wr32(io, A740_DP_MMIO_MDP, DPU9_CTL2_OFFSET + DPU9_CTL_PERIPH_FLUSH, (1U << 0));
    hw_wr32(io, A740_DP_MMIO_MDP, DPU9_CTL2_OFFSET + DPU9_CTL_FLUSH, (1U << 30));
}

#endif /* A740_DP_HW_CORE_IMPL_GUARD */
