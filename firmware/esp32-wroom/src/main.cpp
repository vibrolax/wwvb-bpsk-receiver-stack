

#include <Arduino.h>
#include "esp_adc/adc_continuous.h"
#include "wwvb_decoder.h"

#define WWVB_ADC_CHANNEL    ADC_CHANNEL_6   // GPIO34
#define WWVB_PPS_PIN        25              // GPIO25 (100 ms 1PPS)
#define WWVB_LED_PIN        2               // GPIO2  (20 ms onboard LED)

#define ESP_FS_HZ           200000          // Exact integer divisor: 80,000,000 / 400 = 200.000 kHz
#define ESP_BIN_SAMPLES     2000            // 600 cycles of 60 kHz = 10.000 ms per bin
#define ESP_FRAME_BYTES     (ESP_BIN_SAMPLES * sizeof(adc_digi_output_data_t))

static adc_continuous_handle_t adc_handle = NULL;
static uint8_t       adc_raw_bytes[ESP_FRAME_BYTES];
static wwvb_status_t wwvb_st;
static uint32_t      bin_counter   = 0;
static uint32_t      seq_counter   = 0;
static uint8_t       pps_hold_bins = 0;

extern "C" void wwvb_console_write(const char *buf, uint16_t len)
{
    if (len > 0U) {
        Serial.write((const uint8_t *)buf, len);
    }
}

static void setup_adc_continuous(void)
{
    adc_continuous_handle_cfg_t handle_cfg = {
        .max_store_buf_size = ESP_FRAME_BYTES * 16,
        .conv_frame_size    = ESP_FRAME_BYTES,
    };
    ESP_ERROR_CHECK(adc_continuous_new_handle(&handle_cfg, &adc_handle));

    adc_digi_pattern_config_t pattern = {
        .atten     = ADC_ATTEN_DB_12,
        .channel   = WWVB_ADC_CHANNEL,
        .unit      = ADC_UNIT_1,
        .bit_width = ADC_BITWIDTH_12,
    };

    adc_continuous_config_t dig_cfg = {
        .pattern_num    = 1,
        .adc_pattern    = &pattern,
        .sample_freq_hz = ESP_FS_HZ,
        .conv_mode      = ADC_CONV_SINGLE_UNIT_1,
        .format         = ADC_DIGI_OUTPUT_FORMAT_TYPE1,

    };
    ESP_ERROR_CHECK(adc_continuous_config(adc_handle, &dig_cfg));
    ESP_ERROR_CHECK(adc_continuous_start(adc_handle));
}

static void wwvb_dsp_task(void *arg)
{
    uint32_t bytes_read = 0;
    wwvb_decoder_init(0.0);
    memset(&wwvb_st, 0, sizeof(wwvb_st));

    for (;;) {
        size_t total_bytes = 0;
        while (total_bytes < ESP_FRAME_BYTES) {
            esp_err_t ret = adc_continuous_read(adc_handle,
                                                adc_raw_bytes + total_bytes,
                                                ESP_FRAME_BYTES - total_bytes,
                                                &bytes_read, portMAX_DELAY);
            if (ret == ESP_OK) {
                total_bytes += bytes_read;
            }
        }

        const adc_digi_output_data_t *samples = (const adc_digi_output_data_t *)adc_raw_bytes;

        if (bin_counter == 100) { // Print after 1.0 s once Serial is attached
            Serial.printf("RAW12: %u %u %u %u %u %u %u %u | CH: %u\r\n",
                samples[0].type1.data, samples[1].type1.data,
                samples[2].type1.data, samples[3].type1.data,
                samples[4].type1.data, samples[5].type1.data,
                samples[6].type1.data, samples[7].type1.data,
                samples[0].type1.channel);
        }

        // 200 ksps quadrature demodulation: 10 samples = 3 cycles of 60 kHz (108 deg/sample)
        static const float COS_LUT[10] = {
             1.000000f, -0.309017f, -0.809017f,  0.809017f,  0.309017f,
            -1.000000f,  0.309017f,  0.809017f, -0.809017f, -0.309017f
        };
        static const float SIN_LUT[10] = {
             0.000000f,  0.951057f, -0.587785f, -0.587785f,  0.951057f,
             0.000000f, -0.951057f,  0.587785f,  0.587785f, -0.951057f
        };

      float acc_i = 0.0f;
     float acc_q = 0.0f;
     for (int n = 0; n < ESP_BIN_SAMPLES; n += 10) {
         for (int k = 0; k < 10; k++) {
             float s = (float)((int32_t)samples[n + k].type1.data - 2048);
             acc_i += s * COS_LUT[k];
             acc_q += s * SIN_LUT[k];
         }
     }

     // Keep bin magnitude in the sweet spot (~200k-400k) so int32_t accumulators never overflow
     wwvb_bin_t bin = { .i = (int32_t)(acc_i * 2.4f), .q = (int32_t)(acc_q * 2.4f) };

        bool sec_tick  = wwvb_decoder_process_bin(bin, &wwvb_st);

        uint32_t cur_bin = bin_counter % 100U;
        bin_counter++;

        if (wwvb_st.locked && (cur_bin == (uint32_t)wwvb_st.best_bin)) {
            digitalWrite(WWVB_PPS_PIN, HIGH);
            digitalWrite(WWVB_LED_PIN, HIGH);
            pps_hold_bins = 10U;
        } else if (pps_hold_bins > 0U) {
            pps_hold_bins--;
            if (pps_hold_bins == 8U) digitalWrite(WWVB_LED_PIN, LOW);
            if (pps_hold_bins == 0U) digitalWrite(WWVB_PPS_PIN, LOW);
        }

        if (sec_tick) {
          static int64_t last_sec_us = 0;
          int64_t now_us = esp_timer_get_time();
          int64_t dt_us  = (last_sec_us > 0) ? (now_us - last_sec_us) : 1000000;
          last_sec_us = now_us;
          (void)dt_us;
          // Serial.printf("DT_US=%lld\r\n", (long long)dt_us);
          // Serial.printf("IQ: bin=(%ld,%ld)\r\n", (long)bin.i, (long)bin.q);

            seq_counter++;
            const char *state_tag = "NO_LOCK";
            if (wwvb_st.locked) {
                if (wwvb_st.holdover) {
                    state_tag = wwvb_st.ext_mode ? "EXT_HOLD" : "HOLD";
                } else {
                    state_tag = "SYNC_LOCK";
                }
            }

            char line[224];
            int len = snprintf(line, sizeof(line),
                "SEQ=%lu BIN=%02u SNR=%.1fdB PHI=%.1fdeg LOCK=%d STATE=%s VAL=%d CAND=%d %04u-%02u-%02u %02u:%02u:%02uZ ERR=%d NCO=%.5f\r\nBITS=%s\r\n",
                (unsigned long)seq_counter,
                (unsigned int)wwvb_st.best_bin,
                (double)wwvb_st.snr_db,
                (double)wwvb_st.carrier_deg,
                wwvb_st.locked ? 1 : 0,
                state_tag,
                wwvb_st.valid ? 1 : 0,
                wwvb_st.cand_hit ? 1 : 0,
                (unsigned int)wwvb_st.year,
                (unsigned int)wwvb_st.month,
                (unsigned int)wwvb_st.day,
                (unsigned int)wwvb_st.hour,
                (unsigned int)wwvb_st.minute,
                (unsigned int)wwvb_st.second,
                (int)wwvb_st.err_corrected,
                wwvb_st.nco_hz,
                wwvb_st.bits_str);
            if (len > 0) {
                wwvb_console_write(line, (uint16_t)len);
            }
        }
    }
}

void setup()
{
    btStop();

    Serial.begin(115200);
    pinMode(WWVB_PPS_PIN, OUTPUT);
    pinMode(WWVB_LED_PIN, OUTPUT);
    digitalWrite(WWVB_PPS_PIN, LOW);
    digitalWrite(WWVB_LED_PIN, LOW);

    delay(300);
    Serial.println("WWVB ESP32-WROOM 200ksps (adc_continuous) Ready");

    setup_adc_continuous();
    xTaskCreatePinnedToCore(wwvb_dsp_task, "wwvb_dsp", 8192, NULL, 5, NULL, 1);
}

void loop()
{
    vTaskDelay(pdMS_TO_TICKS(1000));
}
