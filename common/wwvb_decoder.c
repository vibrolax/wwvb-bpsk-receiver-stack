#include "wwvb_decoder.h"
#include <math.h>
#include <string.h>
#include <stdio.h>

#undef WWVB_HISTORY_SEC
#if defined(STM32F303xC) || defined(STM32F407xx) || defined(STM32F429xx)
#define WWVB_CCM_BSS __attribute__((section(".ccmram")))
#else
#define WWVB_CCM_BSS
#endif

#undef WWVB_HISTORY_SEC
#ifdef STM32F303xC
#define WWVB_HISTORY_SEC   60U   /* 1-minute coherent window -> 36.0 KB SRAM1 on F303 */
#else
#define WWVB_HISTORY_SEC   120U  /* 2-minute coherent window on F4xx */
#endif

#define WWVB_BOXCAR_BINS   80U
#define WWVB_DIP_BINS      20U

WWVB_CCM_BSS static wwvb_bin_t bin_hist[WWVB_BINS_PER_SEC];
static int64_t box_i = 0;
static int64_t box_q = 0;
static int64_t dip_i = 0;
static int64_t dip_q = 0;
static uint32_t bin_idx = 0;
static uint32_t sec_count = 0;


/* 120-second (2-minute) symbol & AM-dip history across all 100 candidate bit boundaries */
static int16_t sym_i[WWVB_BINS_PER_SEC][WWVB_HISTORY_SEC];
static int16_t sym_q[WWVB_BINS_PER_SEC][WWVB_HISTORY_SEC];
static uint16_t sym_pow[WWVB_BINS_PER_SEC][WWVB_HISTORY_SEC];

static uint8_t  locked_best_b = 0;
static bool     has_locked_best_b = false;


/* Persistent free-running UTC clock & honest LOS / Holdover state */
static bool clock_locked = false;
static uint8_t missed_mins = 0;
static uint16_t los_secs = 0;
static uint32_t current_toc = 0;
static uint8_t current_sec = 0;
static uint8_t cached_dst = 0;
WWVB_CCM_BSS static uint32_t cand_toc[WWVB_FRAME_SYMBOLS];
WWVB_CCM_BSS static bool cand_valid[WWVB_FRAME_SYMBOLS];

static float last_snr_db = 0.0f;
static double prev_carrier_rad = 0.0;
static bool   has_prev_carrier = false;

/* --- Version 2: 25-Second Spectral Acquisition + Two-Gear Costas NCO --- */
#define WWVB_NCO_FS_HZ        100.0
#define WWVB_ACQ_BINS         2500U   /* 25.0 seconds coherent acquisition block */
#define WWVB_PULLIN_BINS      2500U   /* 25.0 seconds fast Costas pull-in gear */
#define WWVB_WATCHDOG_BINS    15000U  /* 150.0 seconds without frame lock -> re-acquire */
#define WWVB_ACQ_PRE_DECIM    2U      /* 2 x 10 ms = 20 ms pre-filter (50 Hz rate -> +/-12.5 Hz alias-free!) */
#define WWVB_ACQ_DECIM_BINS   500U    /* 500 x 20 ms = 10.0 s acquisition block */
#define WWVB_ACQ_FS_HZ        (WWVB_NCO_FS_HZ / (double)WWVB_ACQ_PRE_DECIM) /* 50.0 Hz */

static double   nco_pre_i        = 0.0;
static double   nco_pre_q        = 0.0;
static uint32_t nco_pre_cnt      = 0;

static bool     nco_acquired     = false;
static uint32_t nco_acq_count    = 0;
static uint32_t acq_blocks 		 = 0U;
static uint32_t nco_track_count  = 0;
#ifdef STM32F303xC
#define WWVB_ACQ_BUF_LEN   WWVB_ACQ_DECIM_BINS
#else
#define WWVB_ACQ_BUF_LEN   WWVB_ACQ_BINS
#endif

WWVB_CCM_BSS static float nco_acq_i2[WWVB_ACQ_BUF_LEN];
WWVB_CCM_BSS static float nco_acq_q2[WWVB_ACQ_BUF_LEN];
WWVB_CCM_BSS static float accum_mag2[441];

static float prev_phi_deg   = 0.0f;
static float phi_jitter_deg = 0.0f;
static double tracked_pow = 0.0;
static bool  has_prev_phi   = false;

static double   nco_phase_rad    = 0.0;
static double   nco_freq_hz      = 0.0;
static double	nco_acq_hz       = 0.0;
static double	learned_nco_hz   = 0.0;
static bool  	has_learned_nco  = false;

static double   nco_pow_ema      = 0.0;
static bool     nco_frame_locked = false;

static const uint8_t WWVB_SYNC_13[] = {1, 0, 0, 1, 0, 0, 0, 1, 1, 1, 1, 0, 1};

/* NIST Enhanced WWVB 6-minute Extended Mode (XX:10..XX:15 and XX:40..XX:45):
 *   sec   0..126: 127-bit PN m-sequence  b[n] = b[n-2] ^ b[n-5] ^ b[n-6] ^ b[n-7]
 *   sec 127..232: Fixed 106-bit sync word 0x3475966E30B4E950B8B5B7F8124
 *   sec 233..359: Mirrored 127-bit PN    b[n] = b[n-1] ^ b[n-2] ^ b[n-5] ^ b[n-7] */
static const uint8_t WWVB_EXT_SYNC_106[106] = {
    1,1,0,1,0,0,0,1,1,1,0,1,0,1,1,0,0,1,0,1,1,0,0,1,1,0,1,1,1,0,0,0,
    1,1,0,0,0,0,1,0,1,1,0,1,0,0,1,1,1,0,1,0,0,1,0,1,0,1,0,0,0,0,1,0,
    1,1,1,0,0,0,1,0,1,1,0,1,0,1,1,0,1,1,0,1,1,1,1,1,1,1,1,0,0,0,0,0,
    0,1,0,0,1,0,0,1,0,0
};

static bool ext_mode_active = false;

static bool verify_ext_frame(const uint8_t raw_bits[WWVB_FRAME_SYMBOLS], uint8_t m30)
{
    if (m30 < 11U || m30 > 16U)
    {
        return false;
    }

    for (uint8_t alt = 0U; alt <= 1U; alt++)
    {
        for (uint8_t inv = 0U; inv <= 1U; inv++)
        {
            if (m30 == 11U || m30 == 12U || m30 == 15U || m30 == 16U)
            {
                uint8_t b[WWVB_FRAME_SYMBOLS];
                uint8_t ones = 0U;
                for (uint8_t i = 0U; i < WWVB_FRAME_SYMBOLS; i++)
                {
                    b[i] = raw_bits[i] ^ inv ^ (alt ? (i & 1U) : 0U);
                    ones += b[i];
                }
                /* Valid 60-bit slices of the 127-bit m-sequence have 24..36 ones */
                if (ones < 16U || ones > 44U)
                {
                    continue;
                }

                uint8_t errs = 0U;
                if (m30 == 11U || m30 == 12U)
                {
                    /* Forward LFSR: b[n] = b[n-2] ^ b[n-5] ^ b[n-6] ^ b[n-7] */
                    for (uint8_t n = 7U; n < WWVB_FRAME_SYMBOLS; n++)
                    {
                        uint8_t pred = b[n - 2U] ^ b[n - 5U] ^ b[n - 6U] ^ b[n - 7U];
                        if (b[n] != pred) errs++;
                    }
                }
                else
                {
                    /* Reversed LFSR: b[n] = b[n-1] ^ b[n-2] ^ b[n-5] ^ b[n-7] */
                    for (uint8_t n = 7U; n < WWVB_FRAME_SYMBOLS; n++)
                    {
                        uint8_t pred = b[n - 1U] ^ b[n - 2U] ^ b[n - 5U] ^ b[n - 7U];
                        if (b[n] != pred) errs++;
                    }
                }
                if (errs <= 10U)
                {
                    return true;
                }
            }
            else if (m30 == 13U)
            {
                /* Minute :12/:42 -> raw_bits[7..59] is WWVB_EXT_SYNC_106[0..52] */
                uint8_t errs = 0U;
                for (uint8_t k = 0U; k < 53U; k++)
                {
                    uint8_t s = (uint8_t)(7U + k);
                    uint8_t bit_s = raw_bits[s] ^ inv ^ (alt ? (s & 1U) : 0U);
                    if (bit_s != WWVB_EXT_SYNC_106[k]) errs++;
                }
                if (errs <= 8U)
                {
                    return true;
                }
            }
            else /* m30 == 14U */
            {
                /* Minute :13/:43 -> raw_bits[0..52] is WWVB_EXT_SYNC_106[53..105] */
                uint8_t errs = 0U;
                for (uint8_t k = 0U; k < 53U; k++)
                {
                    uint8_t bit_s = raw_bits[k] ^ inv ^ (alt ? (k & 1U) : 0U);
                    if (bit_s != WWVB_EXT_SYNC_106[53U + k]) errs++;
                }
                if (errs <= 8U)
                {
                    return true;
                }
            }
        }
    }
    return false;
}


#define PAR_SCRAMBLE_MASK   0x0AU
#define TOC_SCRAMBLE_MASK   0x0355AAD5UL
#define DST_SCRAMBLE_MASK   0x0DU

static const uint32_t kGen[] = {
    0x00B3E375UL, 0x0167C6EAUL, 0x02CF8DD4UL, 0x012CF8DDUL, 0x0259F1BAUL
};

static uint8_t compute_hamming_parity(uint32_t toc26)
{
    uint8_t par = 0;
    for (uint8_t i = 0; i < 5U; i++)
    {
        uint32_t v = toc26 & kGen[i];
        v ^= v >> 16; v ^= v >> 8; v ^= v >> 4; v ^= v >> 2; v ^= v >> 1;
        if (v & 1UL) par |= (uint8_t)(1U << i);
    }
    return par;
}

static int8_t hamming31_decode_nist(uint8_t rx_par, uint32_t *toc26)
{
    uint8_t syn = rx_par ^ compute_hamming_parity(*toc26);
    if (syn == 0U) return 0;

    for (uint8_t p = 0; p < 5U; p++)
    {
        if (syn == (uint8_t)(1U << p)) return 1;
    }

    for (uint8_t b = 0; b < 26U; b++)
    {
        uint8_t col = 0;
        for (uint8_t r = 0; r < 5U; r++)
        {
            if ((kGen[r] >> b) & 1UL) col |= (uint8_t)(1U << r);
        }
        if (syn == col)
        {
            *toc26 ^= (1UL << b);
            return 1;
        }
    }
    return -1;
}

static void toc_to_utc(uint32_t toc, wwvb_status_t *st)
{
    st->minute = (uint8_t)(toc % 60UL);
    uint32_t total_hours = toc / 60UL;
    st->hour = (uint8_t)(total_hours % 24UL);
    uint32_t days = total_hours / 24UL;

    uint16_t year = 2000U;
    while (1)
    {
        bool leap = ((year % 4U == 0U) && ((year % 100U != 0U) || (year % 400U == 0U)));
        uint32_t diy = leap ? 366UL : 365UL;
        if (days < diy) break;
        days -= diy;
        year++;
    }
    st->year = year;

    static const uint8_t mdays_norm[] = { 31,28,31,30,31,30,31,31,30,31,30,31 };
    static const uint8_t mdays_leap[] = { 31,29,31,30,31,30,31,31,30,31,30,31 };
    bool leap = ((year % 4U == 0U) && ((year % 100U != 0U) || (year % 400U == 0U)));
    const uint8_t *mdays = leap ? mdays_leap : mdays_norm;

    uint8_t month = 1U;
    for (uint8_t m = 0; m < 12U; m++)
    {
        if (days < mdays[m]) { month = m + 1U; break; }
        days -= mdays[m];
    }
    st->month = month;
    st->day = (uint8_t)(days + 1UL);
}

bool wwvb_decoder_is_acquiring(uint32_t *rem_sec_out, uint32_t *blk_out)
{
    if (nco_acquired) return false;
    uint32_t elapsed_sec = ((nco_acq_count * WWVB_ACQ_PRE_DECIM) + nco_pre_cnt) / WWVB_BINS_PER_SEC;
    if (elapsed_sec > 25U) elapsed_sec = 25U;
    if (rem_sec_out) *rem_sec_out = 25U - elapsed_sec;
    if (blk_out)     *blk_out     = acq_blocks + 1U;
    return true;
}

static double nco_cal_hz = 0.0;

void wwvb_decoder_init(double wwvb_nco_cal_hz)
{
    nco_cal_hz      = wwvb_nco_cal_hz;
    nco_phase_rad   = 0.0;
    nco_freq_hz     = wwvb_nco_cal_hz;
    nco_acq_hz      = wwvb_nco_cal_hz;
    learned_nco_hz  = wwvb_nco_cal_hz;
    has_learned_nco = (wwvb_nco_cal_hz != 0.0);

    memset(bin_hist, 0, sizeof(bin_hist));
    memset(sym_i, 0, sizeof(sym_i));
    memset(sym_q, 0, sizeof(sym_q));
    memset(cand_valid, 0, sizeof(cand_valid));
    memset(nco_acq_i2, 0, sizeof(nco_acq_i2));
    memset(nco_acq_q2, 0, sizeof(nco_acq_q2));
    memset(accum_mag2, 0, sizeof(accum_mag2));
    memset(sym_pow, 0, sizeof(sym_pow));
    locked_best_b = 0;
    has_locked_best_b = false;

    box_i = 0;
    box_q = 0;
    dip_i = 0;
    dip_q = 0;
    bin_idx = 0;
    sec_count = 0;
    clock_locked = false;
    missed_mins = 0;
    ext_mode_active = false;
    los_secs = 0;
    has_prev_carrier = false;

    nco_acq_count    = 0;
    nco_track_count  = 0;
    nco_phase_rad    = 0.0;
    nco_freq_hz      = nco_cal_hz;
    nco_acq_hz   	 = nco_cal_hz;
    nco_acquired	 = (nco_cal_hz != 0.0);

    nco_pow_ema      = 0.0;
    nco_frame_locked = false;
    last_snr_db 	 = 0.0f;

    prev_phi_deg   = 0.0f;
    phi_jitter_deg = 0.0f;
    has_prev_phi   = false;

    current_toc = 0;
    current_sec = 0;
    cached_dst = 0;

    nco_pre_i = 0.0;
    nco_pre_q = 0.0;
    nco_pre_cnt = 0;
}

bool wwvb_decoder_process_bin(wwvb_bin_t bin, wwvb_status_t *status_out)
{
    /* === STAGE 1: 100 ms Pre-Filtered 25-Second Squared-Carrier Search (+/-5.5 Hz) === */
    if (!nco_acquired)
    {
        nco_pre_i += (double)bin.i;
        nco_pre_q += (double)bin.q;
        nco_pre_cnt++;

        if (nco_pre_cnt < WWVB_ACQ_PRE_DECIM)
        {
            return false;
        }

        double bi = nco_pre_i;
        double bq = nco_pre_q;
        nco_pre_i   = 0.0;
        nco_pre_q   = 0.0;
        nco_pre_cnt = 0U;

        double pow2 = (bi * bi) + (bq * bq);
        if (nco_pow_ema <= 0.0) nco_pow_ema = pow2;
        nco_pow_ema = (0.90 * nco_pow_ema) + (0.10 * pow2);

        if (pow2 > (0.4 * nco_pow_ema) && pow2 > 1.0)
        {
            double inv_pow = 1.0 / pow2;
            nco_acq_i2[nco_acq_count] = (float)(((bi * bi) - (bq * bq)) * inv_pow);
            nco_acq_q2[nco_acq_count] = (float)((2.0 * bi * bq) * inv_pow);
        }
        else
        {
            nco_acq_i2[nco_acq_count] = 0.0f;
            nco_acq_q2[nco_acq_count] = 0.0f;
        }

        nco_acq_count++;
        if (nco_acq_count >= WWVB_ACQ_DECIM_BINS)
        {
            const int K_MAX = 220;
            double best_mag2 = -1.0;
            double sum_mag2  = 0.0;
            int    best_k    = 0;
            int    active_bins = 0;
            acq_blocks++;

            double mean_i2 = 0.0, mean_q2 = 0.0;
            for (uint32_t n = 0; n < WWVB_ACQ_DECIM_BINS; n++)
            {
                mean_i2 += (double)nco_acq_i2[n];
                mean_q2 += (double)nco_acq_q2[n];
            }
            mean_i2 /= (double)WWVB_ACQ_DECIM_BINS;
            mean_q2 /= (double)WWVB_ACQ_DECIM_BINS;

            for (uint32_t n = 0; n < WWVB_ACQ_DECIM_BINS; n++)
            {
                nco_acq_i2[n] -= (float)mean_i2;
                nco_acq_q2[n] -= (float)mean_q2;
            }

            for (int k = -K_MAX; k <= K_MAX; k++)
            {
                double df = k * 0.025;

                /* Notch exact DC (k == 0, 0.000 Hz MCU clock sub-harmonic; already nulled by mean removal) */
                if (k == 0)
                {
                    accum_mag2[k + K_MAX] = 0.0;
                    continue;
                }

                /* Restrict search to +/- 0.35 Hz around calibrated OR previously locked crystal offset */
                double center_hz = (nco_cal_hz != 0.0) ? nco_cal_hz : learned_nco_hz;
                double span_hz   = (nco_cal_hz != 0.0) ? WWVB_NCO_CAL_SPAN_HZ : 0.35;
                if ((nco_cal_hz != 0.0 || has_learned_nco) && fabs(df - center_hz) > span_hz)
                {
                    accum_mag2[k + K_MAX] = 0.0;
                    continue;
                }

                double w2 = (2.0 * M_PI * (2.0 * df)) / WWVB_ACQ_FS_HZ;
                double c_step = cos(w2);
                double s_step = sin(w2);
                double c = 1.0, s = 0.0;
                double acc_i = 0.0, acc_q = 0.0;

                for (uint32_t n = 0; n < WWVB_ACQ_DECIM_BINS; n++)
                {
                    double zi = (double)nco_acq_i2[n];
                    double zq = (double)nco_acq_q2[n];
                    acc_i += (zi * c) + (zq * s);
                    acc_q += (zq * c) - (zi * s);

                    double next_c = (c * c_step) - (s * s_step);
                    s = (s * c_step) + (c * s_step);
                    c = next_c;
                }

                double mag2 = (acc_i * acc_i) + (acc_q * acc_q);
                if (acq_blocks == 1U)
                    accum_mag2[k + K_MAX] = mag2;
                else
                    accum_mag2[k + K_MAX] = (0.85 * accum_mag2[k + K_MAX]) + (0.15 * mag2);

                double cur = accum_mag2[k + K_MAX];
                sum_mag2 += cur;
                active_bins++;
                if (cur > best_mag2)
                {
                    best_mag2 = cur;
                    best_k    = k;
                }
            }

            /* 3-point parabolic interpolation on accumulated spectral magnitude */
            double frac_k = 0.0;
            if (best_k > -K_MAX && best_k < K_MAX && best_k != -1 && best_k != 1)
            {
                double y_m = sqrt(accum_mag2[best_k + K_MAX - 1]);
                double y_0 = sqrt(accum_mag2[best_k + K_MAX]);
                double y_p = sqrt(accum_mag2[best_k + K_MAX + 1]);
                double denom = (y_m - (2.0 * y_0) + y_p);
                if (fabs(denom) > 1e-12)
                {
                    frac_k = 0.5 * (y_m - y_p) / denom;
                    if (frac_k >  0.5) frac_k =  0.5;
                    if (frac_k < -0.5) frac_k = -0.5;
                }
            }

            double avg_mag2 = (active_bins > 0) ? (sum_mag2 / (double)active_bins) : 0.0;
            nco_acq_count = 0U;

            double eff_blocks = (acq_blocks < 8U) ? (double)acq_blocks : 8.0;
            double span_k     = (nco_cal_hz != 0.0 || has_learned_nco) ? 6.5 : 8.0;

            double ratio      = (avg_mag2 > 0.0) ? (best_mag2 / avg_mag2) : 0.0;
            double gate       = 1.0 + (span_k / sqrt(eff_blocks));

            double best_hz = ((double)best_k + frac_k) * 0.025;
            int hz_x1000   = (int)(best_hz * 1000.0 + (best_hz >= 0.0 ? 0.5 : -0.5));
            int hz_abs     = (hz_x1000 < 0) ? -hz_x1000 : hz_x1000;
            int rat_x100   = (int)(ratio * 100.0 + 0.5);
            int gate_x100  = (int)(gate * 100.0 + 0.5);

            char acq_msg[100];
            int alen = snprintf(acq_msg, sizeof(acq_msg),
                "ACQ BLK=%lu BEST=%s%d.%03dHz RATIO=%d.%02dx (gate=%d.%02dx)\r\n",
                (unsigned long)acq_blocks,
                (hz_x1000 < 0) ? "-" : "",
                hz_abs / 1000, hz_abs % 1000,
                rat_x100 / 100, rat_x100 % 100,
                gate_x100 / 100, gate_x100 % 100);

            if (alen > 0)
            {
            	extern void wwvb_console_write(const char *buf, uint16_t len);
            	wwvb_console_write(acq_msg, alen);
            }


            if (avg_mag2 > 0.0 && ratio > gate)
            {
                acq_blocks       = 0U;
                nco_freq_hz      = ((double)best_k + frac_k) * 0.025;
                nco_acq_hz       = nco_freq_hz;
                nco_phase_rad    = 0.0;
                nco_pow_ema      = 0.0;
                nco_track_count  = 0U;
                nco_frame_locked = false;
                nco_acquired     = true;
                memset(accum_mag2, 0, sizeof(accum_mag2));

                memset(bin_hist, 0, sizeof(bin_hist));
                memset(sym_i, 0, sizeof(sym_i));
                memset(sym_q, 0, sizeof(sym_q));
                memset(sym_pow, 0, sizeof(sym_pow));
                locked_best_b = 0;
                has_locked_best_b = false;

                prev_phi_deg   = 0.0f;
                phi_jitter_deg = 0.0f;
                tracked_pow = 0.0;
                has_prev_phi   = false;

                box_i = 0; box_q = 0;
                dip_i = 0; dip_q = 0;
                bin_idx = 0;
                sec_count = 0;
                has_prev_carrier = false;
            }
        }
        return false;
    }

    /* === STAGE 2: De-rotate 10 ms Bin & Two-Gear Costas Loop === */
    {
        double c = cos(nco_phase_rad);
        double s = sin(nco_phase_rad);
        double raw_i = (double)bin.i;
        double raw_q = (double)bin.q;

        double rot_i = (raw_i * c) + (raw_q * s);
        double rot_q = (raw_q * c) - (raw_i * s);

        bin.i = (int32_t)llround(rot_i);
        bin.q = (int32_t)llround(rot_q);

        double pow2 = (rot_i * rot_i) + (rot_q * rot_q);
        if (nco_pow_ema <= 0.0) nco_pow_ema = pow2;
        nco_pow_ema = (0.98 * nco_pow_ema) + (0.02 * pow2);

        if (pow2 > (0.5 * nco_pow_ema) && pow2 > 1.0)
        {
            double inv_pow = 1.0 / pow2;
            double i2 = ((rot_i * rot_i) - (rot_q * rot_q)) * inv_pow;
            double q2 = (2.0 * rot_i * rot_q) * inv_pow;

            double pll_err = 0.5 * atan2(q2, i2);
            const bool fast_gear = (nco_track_count < WWVB_PULLIN_BINS);
            const double Kp_pll = fast_gear ? 0.025   : 0.004;
            const double Ki_pll = fast_gear ? 0.00015 : 0.00001;

            nco_freq_hz   += (Ki_pll * pll_err);
            if (nco_freq_hz > nco_acq_hz + 0.35) nco_freq_hz = nco_acq_hz + 0.35;
            if (nco_freq_hz < nco_acq_hz - 0.35) nco_freq_hz = nco_acq_hz - 0.35;

            nco_phase_rad += ((2.0 * M_PI * nco_freq_hz) / WWVB_NCO_FS_HZ) + (Kp_pll * pll_err);
        }
        else
        {
            nco_phase_rad += (2.0 * M_PI * nco_freq_hz) / WWVB_NCO_FS_HZ;
        }

        if (nco_track_count < UINT32_MAX)
        {
            nco_track_count++;
        }

        if (nco_phase_rad >  M_PI) nco_phase_rad -= (2.0 * M_PI);
        if (nco_phase_rad < -M_PI) nco_phase_rad += (2.0 * M_PI);
    }

    uint32_t old80 = (bin_idx + WWVB_BINS_PER_SEC - WWVB_BOXCAR_BINS) % WWVB_BINS_PER_SEC;
    uint32_t old20 = (bin_idx + WWVB_BINS_PER_SEC - WWVB_DIP_BINS) % WWVB_BINS_PER_SEC;

    box_i += (int64_t)bin.i - (int64_t)bin_hist[old80].i;
    box_q += (int64_t)bin.q - (int64_t)bin_hist[old80].q;
    dip_i += (int64_t)bin.i - (int64_t)bin_hist[old20].i;
    dip_q += (int64_t)bin.q - (int64_t)bin_hist[old20].q;
    bin_hist[bin_idx] = bin;

    uint32_t slot = sec_count % WWVB_HISTORY_SEC;
    int32_t si_scaled = (int32_t)((box_i / (int64_t)WWVB_BOXCAR_BINS) >> 7);
    int32_t sq_scaled = (int32_t)((box_q / (int64_t)WWVB_BOXCAR_BINS) >> 7);
    if (si_scaled > 32767) si_scaled = 32767; else if (si_scaled < -32768) si_scaled = -32768;
    if (sq_scaled > 32767) sq_scaled = 32767; else if (sq_scaled < -32768) sq_scaled = -32768;
    sym_i[bin_idx][slot] = (int16_t)si_scaled;
    sym_q[bin_idx][slot] = (int16_t)sq_scaled;

    /* 1.00 s (100-bin) coherent BPSK symbol power scaled to uint16_t */
    int64_t full_i = (box_i + dip_i) >> 13;
    int64_t full_q = (box_q + dip_q) >> 13;
    uint32_t p100  = (uint32_t)(full_i * full_i + full_q * full_q);
    sym_pow[bin_idx][slot] = (p100 > UINT16_MAX) ? UINT16_MAX : (uint16_t)p100;

    bin_idx++;
    if (bin_idx < WWVB_BINS_PER_SEC)
    {
        return false;
    }

    bin_idx = 0;
    sec_count++;

    memset(status_out, 0, sizeof(*status_out));
    status_out->locked = clock_locked;
    status_out->dst_code = cached_dst;

    if (clock_locked)
    {
        current_sec++;
        if (current_sec >= WWVB_FRAME_SYMBOLS)
        {
            current_sec = 0;
            current_toc++;
        }
        toc_to_utc(current_toc, status_out);
        status_out->second = current_sec;
    }

    uint8_t  best_b  = 0;
    uint32_t win_len = (sec_count < WWVB_FRAME_SYMBOLS) ? sec_count : WWVB_FRAME_SYMBOLS;

    if (clock_locked && has_locked_best_b)
    {
        /* Once frame-locked, track +/- 1 bin (10 ms) drift without jumping on noise */
        uint8_t cand[3] = {
            (uint8_t)((locked_best_b + WWVB_BINS_PER_SEC - 1U) % WWVB_BINS_PER_SEC),
            locked_best_b,
            (uint8_t)((locked_best_b + 1U) % WWVB_BINS_PER_SEC)
        };
        uint64_t max_pow = 0;
        best_b = locked_best_b;

        for (uint8_t i = 0; i < 3U; i++)
        {
            uint8_t cb = cand[i];
            uint64_t pow_sum = 0;
            for (uint32_t k = 0; k < win_len; k++)
            {
                uint32_t s_idx = (sec_count - 1U - k) % WWVB_HISTORY_SEC;
                pow_sum += (uint64_t)sym_pow[cb][s_idx];
            }
            if (cb == locked_best_b)
            {
                pow_sum += (pow_sum >> 6); /* ~1.5% hysteresis against 1-bin chatter */
            }
            if (pow_sum > max_pow)
            {
                max_pow = pow_sum;
                best_b  = cb;
            }
        }
        locked_best_b = best_b;
    }
    else
    {
        uint64_t max_pow = 0;
        for (uint8_t b = 0; b < WWVB_BINS_PER_SEC; b++)
        {
            uint64_t pow_sum = 0;
            for (uint32_t k = 0; k < win_len; k++)
            {
                uint32_t s_idx = (sec_count - 1U - k) % WWVB_HISTORY_SEC;
                pow_sum += (uint64_t)sym_pow[b][s_idx];
            }
            if (pow_sum > max_pow)
            {
                max_pow = pow_sum;
                best_b  = b;
            }
        }
        if (clock_locked)
        {
            locked_best_b = best_b;
            has_locked_best_b = true;
        }
    }
    status_out->best_bin = best_b;

    uint32_t phase_len = (sec_count < WWVB_FRAME_SYMBOLS) ? sec_count : WWVB_FRAME_SYMBOLS;

    double dphi_per_sec = 0.0;
    if (phase_len >= 40U)
    {
        uint32_t half = phase_len / 2U;
        double c1 = 0.0, s1 = 0.0, c2 = 0.0, s2 = 0.0;
        for (uint32_t k = 0; k < half; k++)
        {
            uint32_t age1 = (phase_len - 1U) - k;
            uint32_t idx1 = (sec_count + WWVB_HISTORY_SEC - 1U - age1) % WWVB_HISTORY_SEC;
            double di1 = (double)sym_i[best_b][idx1];
            double dq1 = (double)sym_q[best_b][idx1];
            c1 += (di1 * di1) - (dq1 * dq1);
            s1 += 2.0 * di1 * dq1;

            uint32_t age2 = (phase_len - 1U) - (k + half);
            uint32_t idx2 = (sec_count + WWVB_HISTORY_SEC - 1U - age2) % WWVB_HISTORY_SEC;
            double di2 = (double)sym_i[best_b][idx2];
            double dq2 = (double)sym_q[best_b][idx2];
            c2 += (di2 * di2) - (dq2 * dq2);
            s2 += 2.0 * di2 * dq2;
        }
        double phi1 = 0.5 * atan2(s1, c1);
        double phi2 = 0.5 * atan2(s2, c2);
        double diff = phi2 - phi1;
        while (diff >  (M_PI * 0.5)) diff -= M_PI;
        while (diff < -(M_PI * 0.5)) diff += M_PI;
        dphi_per_sec = diff / (double)half;
    }

    double sum_cos2 = 0.0;
    double sum_sin2 = 0.0;

    for (uint32_t k = 0; k < phase_len; k++)
    {
        uint32_t age = (phase_len - 1U) - k;
        uint32_t idx = (sec_count + WWVB_HISTORY_SEC - 1U - age) % WWVB_HISTORY_SEC;
        double di = (double)sym_i[best_b][idx];
        double dq = (double)sym_q[best_b][idx];

        double ang = -((double)k) * dphi_per_sec;
        double c = cos(ang);
        double s = sin(ang);
        double ri = (di * c) - (dq * s);
        double rq = (di * s) + (dq * c);

        sum_cos2 += (ri * ri) - (rq * rq);
        sum_sin2 += 2.0 * ri * rq;
    }

    double carrier_rad = 0.5 * atan2(sum_sin2, sum_cos2);
    if (has_prev_carrier)
    {
        while ((carrier_rad - prev_carrier_rad) >  (M_PI * 0.5)) carrier_rad -= M_PI;
        while ((carrier_rad - prev_carrier_rad) < -(M_PI * 0.5)) carrier_rad += M_PI;
    }
    prev_carrier_rad = carrier_rad;
    has_prev_carrier = true;

    double ref_i = cos(carrier_rad);
    double ref_q = sin(carrier_rad);

    double sum_i[2][2] = {{0.0, 0.0}, {0.0, 0.0}};
    double sum_q[2][2] = {{0.0, 0.0}, {0.0, 0.0}};
    uint32_t cnt[2][2] = {{0U, 0U}, {0U, 0U}};

    for (uint32_t k = 0; k < phase_len; k++)
    {
        uint32_t age = (phase_len - 1U) - k;
        uint32_t idx = (sec_count + WWVB_HISTORY_SEC - 1U - age) % WWVB_HISTORY_SEC;
        double di = (double)sym_i[best_b][idx];
        double dq = (double)sym_q[best_b][idx];

        double ang = -((double)k) * dphi_per_sec;
        double c = cos(ang);
        double s = sin(ang);
        double ri = (di * c) - (dq * s);
        double rq = (di * s) + (dq * c);

        uint32_t par = k & 1U;
        uint32_t sgn = (((ri * ref_i) + (rq * ref_q)) >= 0.0) ? 0U : 1U;
        sum_i[par][sgn] += ri;
        sum_q[par][sgn] += rq;
        cnt[par][sgn]++;
    }

    double mean_i[2][2];
    double mean_q[2][2];
    for (uint32_t p = 0; p < 2U; p++)
    {
        for (uint32_t s = 0; s < 2U; s++)
        {
            mean_i[p][s] = (cnt[p][s] > 0U) ? (sum_i[p][s] / (double)cnt[p][s]) : 0.0;
            mean_q[p][s] = (cnt[p][s] > 0U) ? (sum_q[p][s] / (double)cnt[p][s]) : 0.0;
        }
    }

    double noise_pow = 0.0;
    double sig_pow   = 0.0;
    for (uint32_t k = 0; k < phase_len; k++)
    {
        uint32_t age = (phase_len - 1U) - k;
        uint32_t idx = (sec_count + WWVB_HISTORY_SEC - 1U - age) % WWVB_HISTORY_SEC;
        double di = (double)sym_i[best_b][idx];
        double dq = (double)sym_q[best_b][idx];

        double ang = -((double)k) * dphi_per_sec;
        double c = cos(ang);
        double s = sin(ang);
        double ri = (di * c) - (dq * s);
        double rq = (di * s) + (dq * c);

        uint32_t par = k & 1U;
        uint32_t sgn = (((ri * ref_i) + (rq * ref_q)) >= 0.0) ? 0U : 1U;
        double mi = mean_i[par][sgn];
        double mq = mean_q[par][sgn];
        double m_mag2 = (mi * mi) + (mq * mq);

        if (m_mag2 > 1.0)
        {
            double ei = ri - mi;
            double eq = rq - mq;
            double cross = (ei * mq) - (eq * mi);
            double perp_pow = (cross * cross) / m_mag2;
            noise_pow += 2.0 * perp_pow;
            sig_pow   += m_mag2;
        }
    }

    double dof_scale = (phase_len > 8U) ? ((double)phase_len / (double)(phase_len - 8U)) : 1.0;
    double est_noise = noise_pow * dof_scale;
    if (est_noise < 1.0) est_noise = 1.0;
    if (sig_pow < 1.0) sig_pow = 1.0;

    status_out->snr_db = (float)(10.0 * log10(sig_pow / est_noise));
    last_snr_db = status_out->snr_db;

    status_out->carrier_deg = (float)(carrier_rad * (180.0 / M_PI));
    status_out->nco_hz = (float)nco_freq_hz;

    bool ext_frame_verified = false;
    if (sec_count >= WWVB_FRAME_SYMBOLS)
    {
        uint8_t raw_bits[WWVB_FRAME_SYMBOLS];
        for (uint32_t k = 0; k < WWVB_FRAME_SYMBOLS; k++)
        {
            uint32_t age = (WWVB_FRAME_SYMBOLS - 1U) - k;
            uint32_t idx = (sec_count + WWVB_HISTORY_SEC - 1U - age) % WWVB_HISTORY_SEC;
            double di = (double)sym_i[best_b][idx];
            double dq = (double)sym_q[best_b][idx];

            double ang = -((double)k) * dphi_per_sec;
            double c = cos(ang);
            double s = sin(ang);
            double ri = (di * c) - (dq * s);
            double rq = (di * s) + (dq * c);

            double proj_par = (ri * ref_i) + (rq * ref_q);
            raw_bits[k] = (proj_par >= 0.0) ? 0U : 1U;
        }

        for (uint32_t k = 0; k < WWVB_FRAME_SYMBOLS; k++)
        {
            status_out->bits_str[k] = raw_bits[k] ? '1' : '0';
        }
        status_out->bits_str[WWVB_FRAME_SYMBOLS] = '\0';

        bool decoded_frame = false;
        for (uint8_t alt = 0; (alt <= 1U) && !decoded_frame; alt++)
        {
            for (uint8_t inv = 0; inv <= 1U; inv++)
            {
                uint8_t sync_errs = 0;
                for (uint8_t s = 0U; s <= 12U; s++)
                {
                    uint8_t bit_s = raw_bits[s] ^ inv ^ (alt ? (s & 1U) : 0U);
                    if (bit_s != WWVB_SYNC_13[s])
                    {
                        sync_errs++;
                    }
                }

                uint8_t max_sync_errs = 0U;
                if (sync_errs <= max_sync_errs)
                {
                    uint8_t par_scr = 0;
                    for (uint8_t i = 0; i < 5U; i++)
                    {
                        uint32_t s_par = 13U + i;
                        uint8_t bit_p = raw_bits[s_par] ^ inv ^ (alt ? (uint8_t)(s_par & 1U) : 0U);
                        par_scr = (uint8_t)((par_scr << 1) | bit_p);
                    }
                    uint8_t rx_par = par_scr ^ PAR_SCRAMBLE_MASK;

                    uint32_t toc_scr = 0;
                    for (uint8_t s = 18U; s <= 46U; s++)
                    {
                        if (s == 19U || s == 29U || s == 39U) continue;
                        uint8_t bit_t = raw_bits[s] ^ inv ^ (alt ? (s & 1U) : 0U);
                        toc_scr = (toc_scr << 1) | bit_t;
                    }
                    uint32_t toc = (toc_scr ^ TOC_SCRAMBLE_MASK) & 0x03FFFFFFUL;

                    int8_t corr = hamming31_decode_nist(rx_par, &toc);
                    if (corr >= 0)
                    {
                        uint8_t s47 = 47U, s48 = 48U, s50 = 50U, s51 = 51U, s52 = 52U;
                        uint8_t b47 = raw_bits[s47] ^ inv ^ (alt ? (s47 & 1U) : 0U);
                        uint8_t b48 = raw_bits[s48] ^ inv ^ (alt ? (s48 & 1U) : 0U);
                        uint8_t b50 = raw_bits[s50] ^ inv ^ (alt ? (s50 & 1U) : 0U);
                        uint8_t b51 = raw_bits[s51] ^ inv ^ (alt ? (s51 & 1U) : 0U);
                        uint8_t b52 = raw_bits[s52] ^ inv ^ (alt ? (s52 & 1U) : 0U);
                        uint8_t dst_scr =
                            (uint8_t)((b47 << 4) | (b48 << 3) | (b50 << 2) | (b51 << 1) | (b52 << 0));

                        status_out->cand_hit = true;
                        if (!clock_locked)
                        {
                            toc_to_utc(toc + 1UL, status_out);
                        }

                        uint32_t phase60 = sec_count % WWVB_FRAME_SYMBOLS;

                        if (cand_valid[phase60] && (toc == cand_toc[phase60] + 1UL))
                        {
                            clock_locked = true;
                            current_toc = toc + 1UL;
                            current_sec = 0U;
                            cached_dst = dst_scr ^ DST_SCRAMBLE_MASK;
                            status_out->dst_code = cached_dst;
                            status_out->locked = true;
                            status_out->valid = true;
                            status_out->err_corrected = corr;
                        }
                        else if (clock_locked &&
                                 (toc + 1UL == current_toc) &&
                                 (current_sec == 0U))
                        {
                            cached_dst = dst_scr ^ DST_SCRAMBLE_MASK;
                            status_out->dst_code = cached_dst;
                            status_out->locked = true;
                            status_out->valid = true;
                            status_out->err_corrected = corr;
                        }

                        cand_toc[phase60] = toc;
                        cand_valid[phase60] = true;
                        decoded_frame = true;
                        break;
                    }
                }
            }
        }
        if (!status_out->valid && clock_locked && (current_sec == 0U))
        {
            uint8_t m30 = (uint8_t)(current_toc % 30UL);
            ext_frame_verified = verify_ext_frame(raw_bits, m30);
        }
    }

    /* === PHASE-STABILITY & FRAME-INTEGRITY LOCK SUPERVISION === */
    uint32_t cur_slot = (sec_count - 1U) % WWVB_HISTORY_SEC;
    double   inst_i   = (double)sym_i[best_b][cur_slot];
    double   inst_q   = (double)sym_q[best_b][cur_slot];
    float    inst_phi = (float)(0.5 * atan2(2.0 * inst_i * inst_q,
                                           (inst_i * inst_i) - (inst_q * inst_q)) * (180.0 / M_PI));
    double inst_pow = (inst_i * inst_i) + (inst_q * inst_q);
    if (status_out->valid || (tracked_pow <= 0.0))
    {
        tracked_pow = (tracked_pow <= 0.0) ? inst_pow : (0.90 * tracked_pow + 0.10 * inst_pow);
    }
    else if (inst_pow > 0.25 * tracked_pow)
    {
        /* Slowly follow gradual diurnal skywave changes without chasing sudden LNA unplug */
        tracked_pow = 0.98 * tracked_pow + 0.02 * inst_pow;
    }

   /* Flatlined / unplugged LNA drops symbol power > 12 dB below tracked signal;
     * only trigger fast phase-scatter LOS once locked so weak afternoon acquisition isn't wiped */
    bool power_collapsed = (inst_pow <= 1.0) || ((tracked_pow > 0.0) && (inst_pow < 0.0625 * tracked_pow));
    bool phase_lost      = clock_locked && (fabsf(inst_phi) > 25.0f);

    if (power_collapsed || phase_lost)
    {
        if (los_secs < 255U) los_secs++;
    }
    else
    {
        los_secs = 0U;
    }

    if (has_prev_phi)
    {
        float dphi = fabsf(inst_phi - prev_phi_deg);
        if (dphi > 90.0f) dphi = 180.0f - dphi;
        phi_jitter_deg = (0.75f * phi_jitter_deg) + (0.25f * dphi);
    }
    prev_phi_deg = inst_phi;
    has_prev_phi = true;

    if (status_out->valid)
    {
        missed_mins      = 0U;
        los_secs         = 0U;
        ext_mode_active  = false;
        nco_frame_locked = true;
        learned_nco_hz   = nco_freq_hz;
        has_learned_nco  = true;
    }
    else if (clock_locked && (current_sec == 0U))
    {
        if (ext_frame_verified)
        {
            ext_mode_active = true;
        }
        else
        {
            ext_mode_active = false;
            if (missed_mins < 255U) missed_mins++;
        }
    }

    /* Drop lock & re-initialize on phase/power collapse (8 s) OR 8 missed non-extended minutes */
    if ((los_secs >= 8U) || (clock_locked && (missed_mins >= 8U)))
    {
        clock_locked       = false;
        nco_frame_locked   = false;
        has_locked_best_b  = false;
        missed_mins        = 0U;
        ext_mode_active    = false;
        los_secs           = 0U;
        sec_count          = 0U;
        has_prev_phi       = false;
        phi_jitter_deg     = 0.0f;
        tracked_pow        = 0.0;
        status_out->los    = true;

        if ((nco_cal_hz != 0.0) || has_learned_nco)
        {
            double cal_f      = (nco_cal_hz != 0.0) ? nco_cal_hz : learned_nco_hz;
            nco_freq_hz       = cal_f;
            nco_acq_hz        = cal_f;
            nco_phase_rad     = 0.0;
            nco_track_count   = 0U;
            nco_acquired      = true;
            box_i = 0; box_q = 0;
            dip_i = 0; dip_q = 0;
            bin_idx = 0;
            has_prev_carrier = false;
            memset(bin_hist, 0, sizeof(bin_hist));
            memset(sym_i, 0, sizeof(sym_i));
            memset(sym_q, 0, sizeof(sym_q));
            memset(sym_pow, 0, sizeof(sym_pow));
        }
        else
        {
            nco_acquired    = false;
            nco_acq_count   = 0U;
            acq_blocks      = 0U;
            nco_track_count = 0U;
            nco_pre_i       = 0.0;
            nco_pre_q       = 0.0;
            nco_pre_cnt     = 0U;
            memset(accum_mag2, 0, sizeof(accum_mag2));
        }
    }

    /* Stage-2 acquisition watchdog: if frame lock never occurs, return to Stage 1
     * (150 s when SNR < 4 dB -> noise false-lock; 540 s max -> CW spur false-lock) */
    if (!clock_locked && nco_acquired &&
        (((nco_track_count >= WWVB_WATCHDOG_BINS) && (status_out->snr_db < 4.0f)) ||
         (nco_track_count >= 54000U)))
    {
        extern void wwvb_console_write(const char *buf, uint16_t len);
        static const char wdog_msg[] = "ACQ WDOG: no frame lock, re-acquiring\r\n";
        wwvb_console_write(wdog_msg, (uint16_t)(sizeof(wdog_msg) - 1U));

        nco_acquired      = false;
        nco_acq_count     = 0U;
        acq_blocks        = 0U;
        nco_track_count   = 0U;
        nco_pre_i         = 0.0;
        nco_pre_q         = 0.0;
        nco_pre_cnt       = 0U;
        sec_count         = 0U;
        has_locked_best_b = false;
        has_prev_phi      = false;
        has_prev_carrier  = false;
        phi_jitter_deg    = 0.0f;
        tracked_pow       = 0.0;
        los_secs          = 0U;
        box_i = 0; box_q = 0;
        dip_i = 0; dip_q = 0;
        bin_idx = 0;
        memset(accum_mag2, 0, sizeof(accum_mag2));
        memset(bin_hist, 0, sizeof(bin_hist));
        memset(sym_i, 0, sizeof(sym_i));
        memset(sym_q, 0, sizeof(sym_q));
        memset(sym_pow, 0, sizeof(sym_pow));
        memset(cand_valid, 0, sizeof(cand_valid));
    }

    status_out->locked      = clock_locked;
    status_out->holdover    = (clock_locked && ((missed_mins > 0U) || ext_mode_active));
    status_out->ext_mode    = (clock_locked && ext_mode_active);
    status_out->missed_mins = missed_mins;

    return true;
}

