#ifndef APP_STREAM_H
#define APP_STREAM_H

#include "stm32f4xx_hal.h"  // adjust for your family

#define STREAM_BUF_SIZE  1024      // bytes (256 I/Q pairs ≈ 4.27 ms @ 60 kHz)
#define NUM_STREAM_BUFS  2

typedef enum {
    STREAM_UNCONFIGURED = 0,
    STREAM_CONFIGURED,
    STREAM_IDLE,
    STREAM_START_REQUEST,
    STREAM_ACTIVE,
    STREAM_STOP_REQUEST,
    STREAM_DRAINING,
    STREAM_STOPPED
} StreamState_t;

// Globals (defined in app_stream.c)
extern uint8_t stream_buffers[NUM_STREAM_BUFS][STREAM_BUF_SIZE];
extern volatile uint32_t stream_write_pos;
extern volatile uint8_t  stream_active_buf;
extern volatile uint8_t  stream_buf_ready[NUM_STREAM_BUFS];   // uint8_t instead of bool
extern volatile StreamState_t stream_state;

// Public functions
void Stream_Init(void);
void Stream_Update(void);           // call from main loop
void Stream_PackPhasor(int16_t i_scaled, int16_t q_scaled);

StreamState_t process_stream(StreamState_t state);
void write_stream_iq(float i_sum, float q_sum);

#endif
