/*
 * app_stream.h
 *
 *  Created on: Feb 20, 2026
 *      Author: gwahno
 */

#include "app_stream.h"
#include "usart.h"
#include "usbd_cdc_if.h"   // for CDC_Transmit_HS

static char *stream_str[] = {
	    "STREAM_UNCONFIGURED",
	    "STREAM_CONFIGURED",
	    "STREAM_IDLE",
	    "STREAM_START_REQUEST",
	    "STREAM_ACTIVE",
	    "STREAM_STOP_REQUEST",
	    "STREAM_DRAINING",
	    "STREAM_STOPPED"
};

uint8_t stream_buffers[NUM_STREAM_BUFS][STREAM_BUF_SIZE];
volatile uint32_t stream_write_pos = 0;
volatile uint8_t  stream_active_buf = 0;
volatile uint8_t  stream_buf_ready[NUM_STREAM_BUFS] = {0, 0};
volatile StreamState_t stream_state = STREAM_UNCONFIGURED;

void Stream_Init(void)
{
    stream_state = STREAM_CONFIGURED;
    stream_write_pos = 0;
    stream_active_buf = 0;
    stream_buf_ready[0] = stream_buf_ready[1] = 0;
}

void Stream_Update(void)
{
    switch (stream_state) {
        case STREAM_START_REQUEST:
            stream_write_pos = 0;
            stream_active_buf = 0;
            stream_buf_ready[0] = stream_buf_ready[1] = 0;
            // Optional ack
            const char start_ack[] = "STREAM_START\r\n";
            CDC_Transmit_HS((uint8_t*)start_ack, sizeof(start_ack)-1);
            stream_state = STREAM_ACTIVE;
            break;

        case STREAM_ACTIVE:
            // Send any ready buffers
            for (uint8_t b = 0; b < NUM_STREAM_BUFS; b++) {
                if (stream_buf_ready[b]) {
                    uint8_t status = CDC_Transmit_HS(stream_buffers[b], STREAM_BUF_SIZE);
                    if (status == USBD_OK) {
                        stream_buf_ready[b] = 0;
                    }
                    // BUSY → retry next call
                }
            }
            break;

        case STREAM_STOP_REQUEST: {
            // Stop producing, drain existing buffers
            // Producer checks stream_state != STREAM_ACTIVE
            uint8_t drained = 1;
            for (uint8_t b = 0; b < NUM_STREAM_BUFS; b++) {
                if (stream_buf_ready[b]) drained = 0;
            }
            if (drained) {
                const char stop_ack[] = "STREAM_STOP\r\n";
                CDC_Transmit_HS((uint8_t*)stop_ack, sizeof(stop_ack)-1);
                stream_state = STREAM_STOPPED;
            }
            break;
        }

        case STREAM_STOPPED:
            // idle
            break;

        default:
            stream_state = STREAM_IDLE;
            break;
    }
}

void Stream_PackPhasor(int16_t i_scaled, int16_t q_scaled)
{
    if (stream_state != STREAM_ACTIVE) return;

    uint8_t *buf = stream_buffers[stream_active_buf];
    uint32_t pos = stream_write_pos;

    // Little-endian 16-bit I then Q
    buf[pos++] = (uint8_t)(i_scaled & 0xFF);
    buf[pos++] = (uint8_t)(i_scaled >> 8);
    buf[pos++] = (uint8_t)(q_scaled & 0xFF);
    buf[pos++] = (uint8_t)(q_scaled >> 8);

    stream_write_pos = pos;

    if (stream_write_pos >= STREAM_BUF_SIZE) {
        stream_buf_ready[stream_active_buf] = 1;
        stream_active_buf = 1 - stream_active_buf;
        stream_write_pos = 0;
    }
}

// Scaling constant (adjust if you want different dynamic range)
#define IQ_PRESCALE  (8.0f)  // tune to ~0.65–0.7 based on your max sum

void write_stream_iq(float i_sum, float q_sum)
{
    if (stream_state != STREAM_ACTIVE) return;

#ifdef NOTUSED
    float i_scaled_float = i_sum * IQ_PRESCALE;
    float q_scaled_float = q_sum * IQ_PRESCALE;

    // Optional soft clip
    if (i_scaled_float > 32767.0f) i_scaled_float = 32767.0f;
    if (i_scaled_float < -32767.0f) i_scaled_float = -32767.0f;
    if (q_scaled_float > 32767.0f) q_scaled_float = 32767.0f;
    if (q_scaled_float < -32767.0f) q_scaled_float = -32767.0f;
    int16_t i_scaled = (int16_t)i_scaled_float;
    int16_t q_scaled = (int16_t)q_scaled_float;
#endif
    int16_t i_scaled = (int16_t)i_sum;
    int16_t q_scaled = (int16_t)q_sum;

    // pack as before
    uint8_t *buf = stream_buffers[stream_active_buf];
    uint32_t pos = stream_write_pos;

    buf[pos++] = (uint8_t)(i_scaled & 0xFF);
    buf[pos++] = (uint8_t)(i_scaled >> 8);
    buf[pos++] = (uint8_t)(q_scaled & 0xFF);
    buf[pos++] = (uint8_t)(q_scaled >> 8);

    stream_write_pos = pos;

    static uint32_t drop_count = 0;

    if (stream_write_pos >= STREAM_BUF_SIZE) {
        if (stream_buf_ready[stream_active_buf] == 1) {
            drop_count++;  // underrun/overwrite
        }
        stream_buf_ready[stream_active_buf] = 1;
        stream_active_buf = 1 - stream_active_buf;
        stream_write_pos = 0;

        // Log every 100 drops or periodically
        if (drop_count % 100 == 0 && drop_count > 0) {
            char buf[64];
            int32_t ntw = sprintf(buf, "write_stream_iq(): Stream drop count: %lu\r\n", drop_count);
            HAL_UART_Transmit(&huart1, (uint8_t*)buf, ntw, 10);
        }
    }
}

StreamState_t process_stream(StreamState_t state)
{
	//static uint8_t stream_buf_ready[2] = {0, 0};
	//static uint32_t stream_write_pos = 0;
	//static uint8_t stream_active_buf = 0;

	StreamState_t current_state = state;

	switch (current_state)
	{
	case STREAM_UNCONFIGURED:
	  // One-time init if needed
	  stream_write_pos = 0;
	  stream_active_buf = 0;
	  stream_buf_ready[0] = stream_buf_ready[1] = 0;
	  state = STREAM_CONFIGURED;
	  break;

	case STREAM_CONFIGURED:
	  state = STREAM_IDLE;
	  break;

	case STREAM_IDLE:
	  if (pending_command == CMD_STREAM_IQ)
	  {
		pending_command = CMD_NONE;
		state = STREAM_START_REQUEST;
	  }
	  break;

	case STREAM_START_REQUEST:
	  // Reset
	  stream_write_pos = 0;
	  stream_active_buf = 0;
	  stream_buf_ready[0] = stream_buf_ready[1] = 0;

	  // Send start ack (optional)
	  const char start_ack[] = "STREAM_START";
	  uint8_t res = USBD_BUSY;
	  do {
		res = CDC_Transmit_HS((uint8_t*)start_ack, sizeof(start_ack)-1);
	  } while (res == USBD_BUSY);

	  state = STREAM_ACTIVE;
	  break;

	case STREAM_ACTIVE:
	  // Drain all ready buffers in one pass
	  for (uint8_t b = 0; b < 2; b++)
	  {
	    if (stream_buf_ready[b])
		{
	      uint8_t status = USBD_BUSY;
	  	  // do {
	  		res = CDC_Transmit_HS(stream_buffers[b], STREAM_BUF_SIZE);
	  	  // } while (res == USBD_BUSY);
		  if (status == USBD_OK)
		  {
			stream_buf_ready[b] = 0;
		  }
		  // BUSY → leave it marked ready, retry next loop iteration
		}
	  }

	  // Check for stop
	  if (pending_command == CMD_STOP)
	  {
		pending_command = CMD_NONE;
		state = STREAM_STOP_REQUEST;
	  }
	  break;

	case STREAM_STOP_REQUEST: {
	  // Drain remaining buffers
	  uint8_t all_drained = 1;
	  for (uint8_t b = 0; b < 2; b++)
	  {
		if (stream_buf_ready[b]) all_drained = 0;
	  }
	  if (all_drained)
	  {
		const char stop_ack[] = "STREAM_STOP";
		uint8_t res = USBD_BUSY;
		do {
		  res = CDC_Transmit_HS((uint8_t*)stop_ack, sizeof(stop_ack)-1);
		} while (res == USBD_BUSY);

		state = STREAM_STOPPED;
	  }
	  break;
	}

	case STREAM_STOPPED:
		// Idle
		state = STREAM_IDLE;
		break;

	default:
		state = STREAM_IDLE;
		break;
	}

	// Optional: log transition (same style as capture)
	if (state != current_state)
	{
		char buf[100];
		int32_t tw = sprintf(buf, "process_stream(%s) = %s\r\n",
				  stream_str[current_state], stream_str[state]);
		HAL_UART_Transmit(&huart1, (uint8_t*)buf, tw, 100);
	}

	return state;
}
