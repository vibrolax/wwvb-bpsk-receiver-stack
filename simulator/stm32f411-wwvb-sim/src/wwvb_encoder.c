#include "wwvb_encoder.h"
#include <string.h>

/* True NIST Enhanced WWVB normal-mode 13-bit time sync (sync_T, unscrambled) */
static const uint8_t NIST_SYNC_T[13] = {
    0, 0, 1, 1, 1, 0, 1, 1, 0, 1, 0, 0, 0
};

/* NIST Hamming(31,26) parity generator rows */
static const uint32_t NIST_HAMMING_GEN[5] = {
    0x00B3E375UL, 0x0167C6EAUL, 0x02CF8DD4UL, 0x012CF8DDUL, 0x0259F1BAUL
};

/* Fixed 106-bit NIST Extended Mode sync word (0x3475966E30B4E950B8B5B7F8124) */
static const uint8_t NIST_EXT_SYNC_106[106] = {
    1,1,0,1,0,0,0,1,1,1,0,1,0,1,1,0,0,1,0,1,1,0,0,1,1,0,1,1,1,0,0,0,
    1,1,0,0,0,0,1,0,1,1,0,1,0,0,1,1,1,0,1,0,0,1,0,1,0,1,0,0,0,0,1,0,
    1,1,1,0,0,0,1,0,1,1,0,1,0,1,1,0,1,1,0,1,1,1,1,1,1,1,1,0,0,0,0,0,
    0,1,0,0,1,0,0,1,0,0
};

bool wwvb_enc_is_leap_year(uint16_t year)
{
    return ((year % 4U == 0U) && ((year % 100U != 0U) || (year % 400U == 0U)));
}

uint8_t wwvb_enc_days_in_month(uint16_t year, uint8_t month)
{
    static const uint8_t k_days[12] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
    if (month == 2U && wwvb_enc_is_leap_year(year))
    {
        return 29U;
    }
    return (month >= 1U && month <= 12U) ? k_days[month - 1U] : 30U;
}

uint16_t wwvb_enc_day_of_year(uint16_t year, uint8_t month, uint8_t day)
{
    uint16_t doy = 0U;
    for (uint8_t m = 1U; m < month; m++)
    {
        doy = (uint16_t)(doy + wwvb_enc_days_in_month(year, m));
    }
    return (uint16_t)(doy + day);
}

uint32_t wwvb_enc_compute_toc(uint16_t year, uint8_t month, uint8_t day,
                              uint8_t hour, uint8_t minute)
{
    uint32_t days = 0UL;
    for (uint16_t y = 2000U; y < year; y++)
    {
        days += wwvb_enc_is_leap_year(y) ? 366UL : 365UL;
    }
    for (uint8_t m = 1U; m < month; m++)
    {
        days += (uint32_t)wwvb_enc_days_in_month(year, m);
    }
    days += (uint32_t)(day - 1U);
    return (days * 1440UL) + ((uint32_t)hour * 60UL) + (uint32_t)minute;
}

bool wwvb_enc_is_us_dst(uint16_t year, uint8_t month, uint8_t day, uint8_t hour)
{
    if (month < 3U || month > 11U) return false;
    if (month > 3U && month < 11U) return true;

    static const uint8_t t[12] = {0, 3, 2, 5, 0, 3, 5, 1, 4, 6, 2, 4};
    uint16_t y_adj = (uint16_t)(year - (month < 3U ? 1U : 0U));
    uint8_t dow = (uint8_t)((y_adj + y_adj / 4U - y_adj / 100U + y_adj / 400U +
                             t[month - 1U] + day) % 7U);
    uint8_t prev_sun = (day >= dow) ? (uint8_t)(day - dow) : 0U;

    if (month == 3U)
    {
        return (prev_sun >= 8U) && !(day == prev_sun && hour < 7U);
    }
    return (prev_sun == 0U) && !(day == prev_sun && hour >= 6U);
}

void wwvb_enc_advance_minute(wwvb_utc_t *utc)
{
    utc->minute++;
    if (utc->minute >= 60U)
    {
        utc->minute = 0U;
        utc->hour++;
        if (utc->hour >= 24U)
        {
            utc->hour = 0U;
            utc->day++;
            if (utc->day > wwvb_enc_days_in_month(utc->year, utc->month))
            {
                utc->day = 1U;
                utc->month++;
                if (utc->month > 12U)
                {
                    utc->month = 1U;
                    utc->year++;
                }
            }
        }
    }
}

void wwvb_enc_advance_second(wwvb_utc_t *utc)
{
    utc->second++;
    if (utc->second >= 60U)
    {
        utc->second = 0U;
        wwvb_enc_advance_minute(utc);
    }
}

static uint8_t compute_hamming_parity(uint32_t toc26)
{
    uint8_t par = 0U;
    for (uint8_t i = 0U; i < 5U; i++)
    {
        uint32_t v = toc26 & NIST_HAMMING_GEN[i];
        v ^= v >> 16; v ^= v >> 8; v ^= v >> 4; v ^= v >> 2; v ^= v >> 1;
        if (v & 1UL)
        {
            par |= (uint8_t)(1U << i);
        }
    }
    return par;
}

static void build_legacy_am(const wwvb_utc_t *utc, bool is_dst,
                            uint8_t am_syms[WWVB_ENC_FRAME_BITS])
{
    memset(am_syms, WWVB_AM_ZERO, WWVB_ENC_FRAME_BITS);

    /* Position & frame reference markers (800 ms dips) */
    am_syms[0]  = WWVB_AM_MARKER;
    am_syms[9]  = WWVB_AM_MARKER;
    am_syms[19] = WWVB_AM_MARKER;
    am_syms[29] = WWVB_AM_MARKER;
    am_syms[39] = WWVB_AM_MARKER;
    am_syms[49] = WWVB_AM_MARKER;
    am_syms[59] = WWVB_AM_MARKER;

    uint8_t m10 = (uint8_t)(utc->minute / 10U);
    uint8_t m1  = (uint8_t)(utc->minute % 10U);
    am_syms[1] = (uint8_t)((m10 >> 2) & 1U);
    am_syms[2] = (uint8_t)((m10 >> 1) & 1U);
    am_syms[3] = (uint8_t)((m10 >> 0) & 1U);
    am_syms[5] = (uint8_t)((m1  >> 3) & 1U);
    am_syms[6] = (uint8_t)((m1  >> 2) & 1U);
    am_syms[7] = (uint8_t)((m1  >> 1) & 1U);
    am_syms[8] = (uint8_t)((m1  >> 0) & 1U);

    uint8_t h10 = (uint8_t)(utc->hour / 10U);
    uint8_t h1  = (uint8_t)(utc->hour % 10U);
    am_syms[12] = (uint8_t)((h10 >> 1) & 1U);
    am_syms[13] = (uint8_t)((h10 >> 0) & 1U);
    am_syms[15] = (uint8_t)((h1  >> 3) & 1U);
    am_syms[16] = (uint8_t)((h1  >> 2) & 1U);
    am_syms[17] = (uint8_t)((h1  >> 1) & 1U);
    am_syms[18] = (uint8_t)((h1  >> 0) & 1U);

    uint16_t doy  = wwvb_enc_day_of_year(utc->year, utc->month, utc->day);
    uint8_t  d100 = (uint8_t)(doy / 100U);
    uint8_t  d10  = (uint8_t)((doy / 10U) % 10U);
    uint8_t  d1   = (uint8_t)(doy % 10U);
    am_syms[22] = (uint8_t)((d100 >> 1) & 1U);
    am_syms[23] = (uint8_t)((d100 >> 0) & 1U);
    am_syms[25] = (uint8_t)((d10  >> 3) & 1U);
    am_syms[26] = (uint8_t)((d10  >> 2) & 1U);
    am_syms[27] = (uint8_t)((d10  >> 1) & 1U);
    am_syms[28] = (uint8_t)((d10  >> 0) & 1U);
    am_syms[30] = (uint8_t)((d1   >> 3) & 1U);
    am_syms[31] = (uint8_t)((d1   >> 2) & 1U);
    am_syms[32] = (uint8_t)((d1   >> 1) & 1U);
    am_syms[33] = (uint8_t)((d1   >> 0) & 1U);

    uint8_t yy  = (uint8_t)(utc->year % 100U);
    uint8_t y10 = (uint8_t)(yy / 10U);
    uint8_t y1  = (uint8_t)(yy % 10U);
    am_syms[45] = (uint8_t)((y10 >> 3) & 1U);
    am_syms[46] = (uint8_t)((y10 >> 2) & 1U);
    am_syms[47] = (uint8_t)((y10 >> 1) & 1U);
    am_syms[48] = (uint8_t)((y10 >> 0) & 1U);
    am_syms[50] = (uint8_t)((y1  >> 3) & 1U);
    am_syms[51] = (uint8_t)((y1  >> 2) & 1U);
    am_syms[52] = (uint8_t)((y1  >> 1) & 1U);
    am_syms[53] = (uint8_t)((y1  >> 0) & 1U);

    am_syms[55] = wwvb_enc_is_leap_year(utc->year) ? WWVB_AM_ONE : WWVB_AM_ZERO;
    am_syms[57] = is_dst ? WWVB_AM_ONE : WWVB_AM_ZERO;
    am_syms[58] = is_dst ? WWVB_AM_ONE : WWVB_AM_ZERO;
}

void wwvb_enc_build_normal_frame(const wwvb_utc_t *utc,
                                 uint8_t bpsk_bits[WWVB_ENC_FRAME_BITS],
                                 uint8_t am_syms[WWVB_ENC_FRAME_BITS])
{
    uint32_t toc = wwvb_enc_compute_toc(utc->year, utc->month, utc->day,
                                        utc->hour, utc->minute) & 0x03FFFFFFUL;
    uint8_t  par = compute_hamming_parity(toc);
    bool     is_dst = wwvb_enc_is_us_dst(utc->year, utc->month, utc->day, utc->hour);

    /* Seconds 0..12: 13-bit NIST time sync word (sync_T) */
    for (uint8_t s = 0U; s <= 12U; s++)
    {
        bpsk_bits[s] = NIST_SYNC_T[s];
    }

    /* Seconds 13..17: 5-bit Hamming(31,26) parity (MSB first) */
    for (uint8_t i = 0U; i < 5U; i++)
    {
        bpsk_bits[13U + i] = (uint8_t)((par >> (4U - i)) & 1U);
    }

    /* Seconds 18..46 (excluding 19, 29, 39): 26-bit Time-of-Century (MSB first) */
    uint8_t bit_idx = 25U;
    for (uint8_t s = 18U; s <= 46U; s++)
    {
        if (s == 19U || s == 29U || s == 39U) continue;
        bpsk_bits[s] = (uint8_t)((toc >> bit_idx) & 1UL);
        if (bit_idx > 0U) bit_idx--;
    }

    /* Seconds 19, 29, 39: copies of TOC LSB (minute parity) */
    uint8_t toc_lsb = (uint8_t)(toc & 1UL);
    bpsk_bits[19] = toc_lsb;
    bpsk_bits[29] = toc_lsb;
    bpsk_bits[39] = toc_lsb;

    /* Seconds 47, 48, 50, 51, 52: 5-bit DST/leap-second code (unscrambled) */
    uint8_t dst_code = is_dst ? 0x03U : 0x08U;
    bpsk_bits[47] = (uint8_t)((dst_code >> 4) & 1U);
    bpsk_bits[48] = (uint8_t)((dst_code >> 3) & 1U);
    bpsk_bits[50] = (uint8_t)((dst_code >> 2) & 1U);
    bpsk_bits[51] = (uint8_t)((dst_code >> 1) & 1U);
    bpsk_bits[52] = (uint8_t)((dst_code >> 0) & 1U);

    /* Second 49: notice bit; Seconds 53..58: dst_next (0x1B = standard winter/summer notice) */
    bpsk_bits[49] = 1U;
    uint8_t dst_next = 0x1BU;
    for (uint8_t i = 0U; i < 6U; i++)
    {
        bpsk_bits[53U + i] = (uint8_t)((dst_next >> (5U - i)) & 1U);
    }

    /* Second 59: trailing 0 marker (extends next minute's sync_T to 14 bits) */
    bpsk_bits[59] = 0U;

    build_legacy_am(utc, is_dst, am_syms);
}

static void generate_pn127(uint8_t pn[127], uint8_t shift)
{
    /* Base 127-bit m-sequence: b[n] = b[n-2] ^ b[n-5] ^ b[n-6] ^ b[n-7] */
    uint8_t base[127];
    base[0] = 1U; base[1] = 0U; base[2] = 0U; base[3] = 1U;
    base[4] = 1U; base[5] = 0U; base[6] = 1U;
    for (uint8_t n = 7U; n < 127U; n++)
    {
        base[n] = (uint8_t)(base[n - 2U] ^ base[n - 5U] ^ base[n - 6U] ^ base[n - 7U]);
    }
    uint8_t sh = (uint8_t)(shift % 127U);
    for (uint8_t i = 0U; i < 127U; i++)
    {
        pn[i] = base[(uint8_t)((i + sh) % 127U)];
    }
}

void wwvb_enc_build_extended_frame(const wwvb_utc_t *utc,
                                   uint8_t ext_min_idx,
                                   uint8_t pn_shift,
                                   uint8_t bpsk_bits[WWVB_ENC_FRAME_BITS],
                                   uint8_t am_syms[WWVB_ENC_FRAME_BITS])
{
    uint8_t pn[127];
    generate_pn127(pn, pn_shift);

    uint16_t base_sec = (uint16_t)(ext_min_idx * 60U);
    for (uint8_t s = 0U; s < WWVB_ENC_FRAME_BITS; s++)
    {
        uint16_t g = (uint16_t)(base_sec + s);
        if (g < 127U)
        {
            bpsk_bits[s] = pn[g];
        }
        else if (g < 233U)
        {
            bpsk_bits[s] = NIST_EXT_SYNC_106[g - 127U];
        }
        else
        {
            /* Exact time-reversed mirror of PN1 (seconds 233..359 -> pn[126..0]) */
            bpsk_bits[s] = pn[359U - g];
        }
    }

    bool is_dst = wwvb_enc_is_us_dst(utc->year, utc->month, utc->day, utc->hour);
    build_legacy_am(utc, is_dst, am_syms);
}
