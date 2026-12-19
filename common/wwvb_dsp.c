/*
 * wwvb_dsp.c
 *
 *  Created on: Nov 22, 2026
 *      Author: gwahno
 */

#include <wwvb_dsp.h>

static int32_t acc_i = 0;
static int32_t acc_q = 0;
static uint32_t cycle_count = 0;

static volatile wwvb_bin_t bin_ring[WWVB_BIN_RING_SIZE];
static volatile uint32_t ring_head = 0;
static volatile uint32_t ring_tail = 0;
static volatile uint32_t ring_overruns = 0;

void wwvb_dsp_init(void)
{
    acc_i = 0;
    acc_q = 0;
    cycle_count = 0;
    ring_head = 0;
    ring_tail = 0;
    ring_overruns = 0;
}

void wwvb_dsp_push_samples(const uint16_t *samples, uint32_t n_samples)
{
    int32_t li = acc_i;
    int32_t lq = acc_q;
    uint32_t lcyc = cycle_count;
    uint32_t n_cycles = n_samples >> 3; /* n_samples / 8 */

    for (uint32_t c = 0; c < n_cycles; c++)
    {
        const uint16_t *x = &samples[c << 3];

        uint32_t i0=0, i1=1, i2=2, i3=3, i4=4, i5=5, i6=6, i7=7;
        /* True 60 kHz NCO (8 samples/cycle = 45 deg/step):
         * I weights = [+1, +1,  0, -1, -1, -1,  0, +1]
         * Q weights = [ 0, +1, +1, +1,  0, -1, -1, -1] */
        li += ((int32_t)x[i0] - (int32_t)x[i4]) + ((int32_t)x[i1] - (int32_t)x[i5]) + ((int32_t)x[i7] - (int32_t)x[i3]);
        lq += ((int32_t)x[i2] - (int32_t)x[i6]) + ((int32_t)x[i1] - (int32_t)x[i5]) + ((int32_t)x[i3] - (int32_t)x[i7]);

        if (++lcyc == WWVB_CYCLES_PER_BIN)
        {
            uint32_t next_head = (ring_head + 1U) & (WWVB_BIN_RING_SIZE - 1U);
            if (next_head != ring_tail)
            {
                bin_ring[ring_head].i = li;
                bin_ring[ring_head].q = lq;
                ring_head = next_head;
            }
            else
            {
                ring_overruns++;
            }
            li = 0;
            lq = 0;
            lcyc = 0;
        }
    }

    acc_i = li;
    acc_q = lq;
    cycle_count = lcyc;
}

bool wwvb_dsp_pop_bin(wwvb_bin_t *out_bin)
{
    if (ring_tail == ring_head)
    {
        return false;
    }
    out_bin->i = bin_ring[ring_tail].i;
    out_bin->q = bin_ring[ring_tail].q;
    ring_tail = (ring_tail + 1U) & (WWVB_BIN_RING_SIZE - 1U);
    return true;
}

uint32_t wwvb_dsp_get_overruns(void)
{
    return ring_overruns;
}

