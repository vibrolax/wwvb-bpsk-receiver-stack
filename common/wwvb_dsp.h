/*
 * wwvb_dsp.h
 *
 *  Created on: Nov 22, 2026
 *      Author: gwahno
 */

#ifndef WWVB_DSP_H
#define WWVB_DSP_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 480,000 samples/sec -> 8 samples per 60 kHz cycle -> 600 cycles per 10 ms bin */
#define WWVB_SAMPLES_PER_CYCLE   8U
#define WWVB_CYCLES_PER_BIN      600U
#define WWVB_BIN_RING_SIZE       128U  /* Power of 2; holds 1.28 s of 10 ms bins */

typedef struct {
    int32_t i;   /* 10 ms accumulated In-phase component */
    int32_t q;   /* 10 ms accumulated Quadrature component */
} wwvb_bin_t;

void wwvb_dsp_init(void);

/* Call from DMA HalfCplt / ConvCplt ISR.
 * n_samples MUST be a multiple of 8 (e.g., 5000 for ADC_BUFFER_SIZE = 10000). */
void wwvb_dsp_push_samples(const uint16_t *samples, uint32_t n_samples);

/* Call from main() loop to pop the next 10 ms (I, Q) bin. Returns false if empty. */
bool wwvb_dsp_pop_bin(wwvb_bin_t *out_bin);

/* Diagnostic counter for ring buffer overruns (should remain 0) */
uint32_t wwvb_dsp_get_overruns(void);

#ifdef __cplusplus
}
#endif

#endif /* WWVB_DSP_H */
