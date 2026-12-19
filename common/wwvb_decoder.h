#ifndef WWVB_DECODER_H
#define WWVB_DECODER_H

#include <stdint.h>
#include <stdbool.h>
#include "wwvb_dsp.h"

#ifdef __cplusplus
extern "C" {
#endif

#define WWVB_BINS_PER_SEC     100U
#define WWVB_BOXCAR_BINS      80U
#define WWVB_FRAME_SYMBOLS    60U
#define WWVB_CODEWORD_LEN     31U
#define WWVB_HISTORY_SEC      180U  /* 3-minute coherent boundary & phase integration */

/* Set to your board's measured NCO offset (Hz) for fast +/-0.6 Hz (+/-10 ppm) guided acquisition,
 * or leave at 0.0 for full +/-5.5 Hz (+/-92 ppm) uncalibrated cold-start search. */

#define WWVB_NCO_CAL_SPAN_HZ  0.600

typedef struct {
    bool valid;               /* True on the exact second a new 60 s frame decodes */
    bool locked;              /* True once clock has locked and is tracking seconds */
    bool holdover;            /* True when flywheeling across 1..4 missed minute frames */
    bool ext_mode;			  /* True when extended mode frame header has been detected */
    bool los;                 /* True when carrier/front-end SNR drops out for >= 15 s */
    uint8_t missed_mins;      /* Consecutive top-of-minute ticks without valid decode */
    uint8_t best_bin;         /* Optimal 10 ms bit boundary (0..99) */
    uint16_t year;            /* Full UTC year (e.g., 2026) */
    uint8_t month;            /* 1..12 */
    uint8_t day;              /* 1..31 */
    uint8_t hour;             /* 0..23 (UTC) */
    uint8_t minute;           /* 0..59 */
    uint8_t second;           /* 0..59 (UTC second within current minute) */
    uint8_t dst_code;         /* 5-bit unscrambled DST/notice field */
    int8_t err_corrected;     /* 0 = clean, 1 = 1-bit corrected, -1 = uncorrectable */
    float snr_db;             /* Estimated 1 Hz symbol SNR in dB */
    float carrier_deg;        /* Estimated carrier phase in degrees */
    int32_t last_i;           /* Latest 10 ms bin I value (diagnostic) */
    int32_t last_q;           /* Latest 10 ms bin Q value (diagnostic) */
    bool cand_hit;            /* True whenever a single 60 s frame passes Hamming + marker check */
    float nco_hz;			  /* offset of local software oscillator from the MCU crystal or external ADC clock */
    char bits_str[WWVB_FRAME_SYMBOLS+1];
} wwvb_status_t;

void wwvb_decoder_init(double wwvb_nco_cal_hz);
bool wwvb_decoder_is_acquiring(uint32_t *rem_sec_out, uint32_t *blk_out);
bool wwvb_decoder_process_bin(wwvb_bin_t bin, wwvb_status_t *status_out);

#ifdef __cplusplus
}
#endif

#endif /* WWVB_DECODER_H */
