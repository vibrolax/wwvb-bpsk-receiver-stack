#ifndef WWVB_ENCODER_H
#define WWVB_ENCODER_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define WWVB_ENC_FRAME_BITS  60U

/* Legacy AM pulse-width symbols (NIST SP 432) */
#define WWVB_AM_ZERO         0U  /* 200 ms -17 dB dip */
#define WWVB_AM_ONE          1U  /* 500 ms -17 dB dip */
#define WWVB_AM_MARKER       2U  /* 800 ms -17 dB dip */

typedef struct {
    uint16_t year;    /* Full UTC year (2000..2099) */
    uint8_t  month;   /* 1..12 */
    uint8_t  day;     /* 1..31 */
    uint8_t  hour;    /* 0..23 */
    uint8_t  minute;  /* 0..59 */
    uint8_t  second;  /* 0..59 */
} wwvb_utc_t;

bool     wwvb_enc_is_leap_year(uint16_t year);
uint8_t  wwvb_enc_days_in_month(uint16_t year, uint8_t month);
uint16_t wwvb_enc_day_of_year(uint16_t year, uint8_t month, uint8_t day);
uint32_t wwvb_enc_compute_toc(uint16_t year, uint8_t month, uint8_t day,
                              uint8_t hour, uint8_t minute);
bool     wwvb_enc_is_us_dst(uint16_t year, uint8_t month, uint8_t day, uint8_t hour);
void     wwvb_enc_advance_second(wwvb_utc_t *utc);
void     wwvb_enc_advance_minute(wwvb_utc_t *utc);

/* Build standard 1-minute NIST Enhanced WWVB BPSK frame + legacy AM symbols */
void wwvb_enc_build_normal_frame(const wwvb_utc_t *utc,
                                 uint8_t bpsk_bits[WWVB_ENC_FRAME_BITS],
                                 uint8_t am_syms[WWVB_ENC_FRAME_BITS]);

/* Build one minute (ext_min_idx = 0..5) of the 6-minute NIST Extended Mode
 * (127-bit LFSR PN1 + 106-bit fixed sync 0x3475966E30B4E950B8B5B7F8124 + 127-bit mirrored PN2)
 * along with the legacy AM timecode for that minute. */
void wwvb_enc_build_extended_frame(const wwvb_utc_t *utc,
                                   uint8_t ext_min_idx,
                                   uint8_t pn_shift,
                                   uint8_t bpsk_bits[WWVB_ENC_FRAME_BITS],
                                   uint8_t am_syms[WWVB_ENC_FRAME_BITS]);

#ifdef __cplusplus
}
#endif

#endif /* WWVB_ENCODER_H */
