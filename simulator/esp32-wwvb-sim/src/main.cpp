/*
 * ESP32-WROOM NTP-Synced 60 kHz WWVB BPSK + -16.7 dB AM Simulator (esp32_wwvb_sim)
 *
 * Carrier generation (zero external RF hardware, ~0.1 ppm APLL precision):
 *   - I2S0 TX DMA driven by ESP32 Audio PLL (I2S_CLK_SRC_APLL):
 *       * sample_rate_hz = 120,000 Hz, Stereo 32-bit MSB-justified (zero gaps)
 *       * Bit clock = 120,000 * 64 = 7,680,000 Hz (~0.10 ppm / 0.006 Hz @ 60 kHz)
 *       * Every 4 uint32_t words = 1 cycle of 60.000 kHz on GPIO26 (I2S DOUT)
 *       * Full power (0 dB, 50.0% duty, symmetric): 64/128 bits centered at bit 63.5
 *       * AM dip (-16.67 dB, 4.69% duty, symmetric): 6/128 bits centered at bit 63.5
 *         -> Exact symmetry gives ZERO.000 deg AM-to-PM phase shift!
 *       * 180 deg BPSK: exact bitwise complement (~word) applied at t = 0.100 s
 *       * 10.000 ms DMA block = 600 cycles = 2,400 words (9,600 B); 10 blocks = 100.000 ms
 *         -> Symbol cadence is hardware-locked to the 60 kHz carrier with zero drift!
 *   - Wi-Fi + SNTP UTC sync on boot (credentials stored in NVS via 'wifi <ssid> <pass>'):
 *       * Aligns to exact UTC second boundary via gettimeofday(), then shuts Wi-Fi & BT
 *         completely OFF before starting the 60 kHz transmitter for quiet RF operation.
 *   - Pins:
 *       * GPIO26 : 60.000 kHz BPSK/AM TTL carrier -> TTL-to-RS-422 driver / attenuator / loop
 *       * GPIO25 : 100 ms active-high 1PPS sync output
 *       * GPIO2  : onboard LED (100 ms blink per second)
 */

#include <Arduino.h>
#include <WiFi.h>
#include <Preferences.h>
#include <sys/time.h>
#include <time.h>
#include <string.h>
#include <ctype.h>
#include "driver/i2s_std.h"
#include "esp_sntp.h"
#include "esp_clk_tree.h"
#include "soc/rtc.h"
#include "wwvb_encoder.h"

#define SIM_RF_OUT_PIN        GPIO_NUM_26   // 60.000 kHz I2S0 DOUT -> RS-422 driver
#define SIM_PPS_PIN           25            // 100 ms active-high 1PPS output
#define SIM_LED_PIN           2             // Onboard status LED

#define SIM_I2S_RATE_HZ       120000U       // 120 kHz * 64 bits/frame = 7.680000 Mbit/s
#define SIM_WORDS_PER_CYCLE   4U            // 4 * 32 = 128 bits = 1 cycle of 60.000 kHz
#define SIM_CYCLES_PER_10MS   600U          // 600 cycles = exact 10.000 ms
#define SIM_BLOCK_WORDS       (SIM_CYCLES_PER_10MS * SIM_WORDS_PER_CYCLE) // 2400 words (9600 B)

/* Symmetric 128-bit (4 x uint32_t MSB-first) 60 kHz cycle waveforms:
 * Centered identically at bit 63.5 -> 0.000 deg AM-to-PM phase shift!
 *   Full (64/128 = 50.00% duty): sin(pi * 0.5000) = 1.0000 (  0.00 dB)
 *   Dip  ( 6/128 =  4.69% duty): sin(pi * 0.0469) = 0.1467 (-16.67 dB, NIST spec -17 +/- 1 dB) */
static const uint32_t WAVE_FULL_0[4]   = { 0x00000000UL, 0xFFFFFFFFUL, 0xFFFFFFFFUL, 0x00000000UL };
static const uint32_t WAVE_FULL_180[4] = { 0xFFFFFFFFUL, 0x00000000UL, 0x00000000UL, 0xFFFFFFFFUL };
static const uint32_t WAVE_DIP_0[4]    = { 0x00000000UL, 0x00000007UL, 0xE0000000UL, 0x00000000UL };
static const uint32_t WAVE_DIP_180[4]  = { 0xFFFFFFFFUL, 0xFFFFFFF8UL, 0x1FFFFFFFUL, 0xFFFFFFFFUL };
static const uint32_t WAVE_MUTE[4]     = { 0x00000000UL, 0x00000000UL, 0x00000000UL, 0x00000000UL };

enum ExtPolicy : uint8_t {
    EXT_POLICY_AUTO = 0,
    EXT_POLICY_OFF  = 1
};

static i2s_chan_handle_t tx_chan = NULL;
static uint32_t          tx_block[SIM_BLOCK_WORDS];
static portMUX_TYPE      sim_mux = portMUX_INITIALIZER_UNLOCKED;

static uint8_t           cur_bpsk[WWVB_ENC_FRAME_BITS];
static uint8_t           cur_am[WWVB_ENC_FRAME_BITS];
static uint8_t           cur_is_ext      = 0U;
static wwvb_utc_t        sim_utc         = { 2026U, 12U, 19U, 0U, 0U, 0U };

static volatile uint8_t  rf_enabled      = 1U;
static volatile uint8_t  am_enabled      = 1U;
static volatile uint8_t  quiet_mode      = 0U;
static volatile uint16_t fade_rem_secs   = 0U;
static volatile uint8_t  ext_policy      = EXT_POLICY_AUTO;
static volatile uint8_t  ext_force_arm   = 0U;
static volatile uint8_t  ext_force_rem   = 0U;
static volatile uint8_t  reset_subsec    = 0U;
static volatile uint8_t  ntp_sync_req    = 0U;
static volatile uint8_t  tx_paused       = 0U;
static volatile uint8_t  tx_is_paused    = 0U;

static Preferences       prefs;
static uint32_t          base_apll_hz    = SIM_I2S_RATE_HZ * 256U;
static double            cal_ppm_req     = 0.0;
static double            cal_ppm_actual  = 0.0;

static bool apply_apll_cal_ppm(double ppm, bool verbose)
{
    if (ppm < -500.0) ppm = -500.0;
    if (ppm >  500.0) ppm =  500.0;

    double xtal_hz   = (double)rtc_clk_xtal_freq_get() * 1.0e6;
    if (xtal_hz < 1.0e6) xtal_hz = 40.0e6;
    double target_hz = (double)base_apll_hz * (1.0 + ppm * 1.0e-6);

    bool     found     = false;
    double   best_err  = 1.0e30;
    double   best_hz   = (double)base_apll_hz;
    uint32_t best_odiv = 0U, best_sdm2 = 0U, best_sdm1 = 0U, best_sdm0 = 0U;

    for (uint32_t o_div = 0U; o_div <= 31U; o_div++) {
        double div_factor = 2.0 * (double)(o_div + 2U);
        double f_vco      = target_hz * div_factor;
        if (f_vco < 350.0e6 || f_vco > 500.0e6) {
            continue;
        }
        double ratio = f_vco / xtal_hz;
        if (ratio < 4.0 || ratio >= 68.0) {
            continue;
        }
        long long total_sdm = llround((ratio - 4.0) * 65536.0);
        if (total_sdm < 0LL || total_sdm >= (64LL * 65536LL)) {
            continue;
        }
        uint32_t sdm2 = (uint32_t)((total_sdm >> 16) & 0x3FLL);
        uint32_t sdm1 = (uint32_t)((total_sdm >> 8)  & 0xFFLL);
        uint32_t sdm0 = (uint32_t)( total_sdm        & 0xFFLL);

        double actual_hz = xtal_hz * (4.0 + (double)sdm2 + (double)sdm1 / 256.0 + (double)sdm0 / 65536.0) / div_factor;
        double err       = fabs(actual_hz - target_hz);
        if (err < best_err) {
            found     = true;
            best_err  = err;
            best_hz   = actual_hz;
            best_odiv = o_div;
            best_sdm2 = sdm2;
            best_sdm1 = sdm1;
            best_sdm0 = sdm0;
        }
    }

    if (!found) {
        if (verbose) Serial.println("ERR: APLL calibration out of VCO lock range");
        return false;
    }

    rtc_clk_apll_coeff_set(best_odiv, best_sdm0, best_sdm1, best_sdm2);
    cal_ppm_req    = ppm;
    cal_ppm_actual = ((best_hz - (double)base_apll_hz) / (double)base_apll_hz) * 1.0e6;

    if (verbose) {
        double carrier_hz = 60000.0 * (1.0 + cal_ppm_actual * 1.0e-6);
        Serial.printf("CAL: req=%+.3f ppm -> set=%+.3f ppm (carrier=%.3f Hz, APLL=%.1f Hz, odiv=%u sdm=%u/%u/%u)\r\n",
                      cal_ppm_req, cal_ppm_actual, carrier_hz, best_hz,
                      (unsigned)best_odiv, (unsigned)best_sdm2, (unsigned)best_sdm1, (unsigned)best_sdm0);
    }
    return true;
}

static void rebuild_current_minute_frame_locked(void)
{
    uint8_t bpsk_tmp[WWVB_ENC_FRAME_BITS];
    uint8_t am_tmp[WWVB_ENC_FRAME_BITS];
    uint8_t is_ext  = 0U;
    uint8_t ext_idx = 0U;

    if (ext_force_arm) {
        ext_force_arm = 0U;
        ext_force_rem = 6U;
    }

    if (ext_force_rem > 0U) {
        is_ext  = 1U;
        ext_idx = (uint8_t)(6U - ext_force_rem);
        ext_force_rem = (uint8_t)(ext_force_rem - 1U);
    } else if (ext_policy == EXT_POLICY_AUTO) {
        uint8_t m30 = (uint8_t)(sim_utc.minute % 30U);
        if (m30 >= 10U && m30 <= 15U) {
            is_ext  = 1U;
            ext_idx = (uint8_t)(m30 - 10U);
        }
    }

    if (is_ext) {
        uint8_t pn_shift = (uint8_t)(((uint32_t)sim_utc.day * 48U +
                                      (uint32_t)sim_utc.hour * 2U +
                                      (uint32_t)(sim_utc.minute / 30U)) % 124U);
        wwvb_enc_build_extended_frame(&sim_utc, ext_idx, pn_shift, bpsk_tmp, am_tmp);
    } else {
        wwvb_enc_build_normal_frame(&sim_utc, bpsk_tmp, am_tmp);
    }

    memcpy(cur_bpsk, bpsk_tmp, WWVB_ENC_FRAME_BITS);
    memcpy(cur_am, am_tmp, WWVB_ENC_FRAME_BITS);
    cur_is_ext = is_ext;
}

static bool sync_time_via_ntp(void)
{
    prefs.begin("wwvb_sim", true);
    String ssid = prefs.getString("ssid", "");
    String pass = prefs.getString("pass", "");
    prefs.end();

    if (ssid.length() == 0) {
        Serial.println("NTP: no Wi-Fi configured (use 'wifi <ssid> <pass>' or 'time YYYY-MM-DD HH:MM:SS')");
        return false;
    }

    Serial.printf("NTP: connecting to Wi-Fi '%s'...\r\n", ssid.c_str());
    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);
    WiFi.begin(ssid.c_str(), pass.c_str());

    uint32_t t0 = millis();
    while (WiFi.status() != WL_CONNECTED && (millis() - t0) < 15000UL) {
        delay(250);
    }
    if (WiFi.status() != WL_CONNECTED) {
        Serial.println("NTP: Wi-Fi connect timeout; turning Wi-Fi OFF");
        WiFi.disconnect(true);
        WiFi.mode(WIFI_OFF);
        return false;
    }

    Serial.printf("NTP: Wi-Fi connected (%s), querying SNTP...\r\n", WiFi.localIP().toString().c_str());
    esp_sntp_stop();
    sntp_set_sync_status(SNTP_SYNC_STATUS_RESET);
    configTime(0, 0, "pool.ntp.org", "time.nist.gov", "time.google.com");

    struct timeval tv;
    t0 = millis();
    bool synced = false;
    while ((millis() - t0) < 15000UL) {
        gettimeofday(&tv, NULL);
        if (sntp_get_sync_status() == SNTP_SYNC_STATUS_COMPLETED && tv.tv_sec > 1700000000L) {
            synced = true;
            break;
        }
        delay(100);
    }
    esp_sntp_stop();

    /* Shut Wi-Fi completely OFF immediately after SNTP so 2.4 GHz radio stays silent */
    WiFi.disconnect(true);
    WiFi.mode(WIFI_OFF);

    if (!synced) {
        Serial.println("NTP: SNTP timeout; Wi-Fi OFF");
        return false;
    }

    /* Wait for exact top-of-second rollover so 60 kHz TX starts aligned within < 5 ms of UTC */
    gettimeofday(&tv, NULL);
    long wait_us = 1000000L - tv.tv_usec;
    if (wait_us > 2000L && wait_us < 1000000L) {
        delayMicroseconds((uint32_t)wait_us);
    }
    gettimeofday(&tv, NULL);

    struct tm gmt;
    time_t sec_now = tv.tv_sec;
    gmtime_r(&sec_now, &gmt);

    portENTER_CRITICAL(&sim_mux);
    sim_utc.year   = (uint16_t)(gmt.tm_year + 1900);
    sim_utc.month  = (uint8_t)(gmt.tm_mon + 1);
    sim_utc.day    = (uint8_t)gmt.tm_mday;
    sim_utc.hour   = (uint8_t)gmt.tm_hour;
    sim_utc.minute = (uint8_t)gmt.tm_min;
    sim_utc.second = (uint8_t)gmt.tm_sec;
    ext_force_rem  = 0U;
    reset_subsec   = 1U;
    rebuild_current_minute_frame_locked();
    portEXIT_CRITICAL(&sim_mux);

    Serial.printf("NTP: synced %04u-%02u-%02u %02u:%02u:%02uZ (Wi-Fi OFF for quiet 60 kHz TX)\r\n",
                  (unsigned)sim_utc.year, (unsigned)sim_utc.month, (unsigned)sim_utc.day,
                  (unsigned)sim_utc.hour, (unsigned)sim_utc.minute, (unsigned)sim_utc.second);
    return true;
}

static void setup_i2s_carrier(void)
{
    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
    chan_cfg.dma_desc_num  = 8;
    chan_cfg.dma_frame_num = 300; // 300 stereo 32-bit frames = 2400 B (<= 4092 B ESP32 DMA max) = 2.5 ms/desc
    chan_cfg.auto_clear    = true;
    ESP_ERROR_CHECK(i2s_new_channel(&chan_cfg, &tx_chan, NULL));

    i2s_std_config_t std_cfg = {};
    std_cfg.clk_cfg                = I2S_STD_CLK_DEFAULT_CONFIG(SIM_I2S_RATE_HZ);
    std_cfg.clk_cfg.clk_src        = I2S_CLK_SRC_APLL;
    std_cfg.clk_cfg.mclk_multiple  = I2S_MCLK_MULTIPLE_256; // 30.720000 MHz APLL -> 7.680000 MHz BCK
    std_cfg.slot_cfg               = I2S_STD_MSB_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_STEREO);
    std_cfg.gpio_cfg.mclk          = I2S_GPIO_UNUSED;
    std_cfg.gpio_cfg.bclk          = I2S_GPIO_UNUSED;
    std_cfg.gpio_cfg.ws            = I2S_GPIO_UNUSED;
    std_cfg.gpio_cfg.dout          = SIM_RF_OUT_PIN;
    std_cfg.gpio_cfg.din           = I2S_GPIO_UNUSED;
    std_cfg.gpio_cfg.invert_flags  = { false, false, false };

    ESP_ERROR_CHECK(i2s_channel_init_std_mode(tx_chan, &std_cfg));
    ESP_ERROR_CHECK(i2s_channel_enable(tx_chan));

    /* Query exact nominal APLL frequency configured by I2S0 (snap to exact 30.72 MHz multiple) */
    uint32_t cur_apll = 0U;
    if (esp_clk_tree_src_get_freq_hz(SOC_MOD_CLK_APLL, ESP_CLK_TREE_SRC_FREQ_PRECISION_EXACT, &cur_apll) == ESP_OK &&
        cur_apll >= 15000000U) {
        uint32_t mclk_nom = SIM_I2S_RATE_HZ * 256U;
        uint32_t mult     = (cur_apll + (mclk_nom / 2U)) / mclk_nom;
        if (mult < 1U) mult = 1U;
        base_apll_hz = mult * mclk_nom;
    } else {
        base_apll_hz = SIM_I2S_RATE_HZ * 256U;
    }

    prefs.begin("wwvb_sim", true);
    double saved_cal = prefs.getDouble("cal_ppm", 0.0);
    prefs.end();
    apply_apll_cal_ppm(saved_cal, true);
}

static void fill_10ms_block(const uint32_t wave[4])
{
    uint32_t w0 = wave[0], w1 = wave[1], w2 = wave[2], w3 = wave[3];
    for (uint32_t i = 0; i < SIM_BLOCK_WORDS; i += 4U) {
        tx_block[i + 0U] = w0;
        tx_block[i + 1U] = w1;
        tx_block[i + 2U] = w2;
        tx_block[i + 3U] = w3;
    }
}

static void wwvb_tx_task(void *arg)
{
    (void)arg;
    uint8_t bin_in_sec   = 0U; // 0..99 (exact 10.000 ms per bin, 100 bins = 1.000000 s)
    uint8_t cur_bit      = 0U;
    uint8_t active_bit   = 0U;
    uint8_t active_am    = 0U;
    uint8_t dip_end_bin  = 20U;
    uint8_t rf_live      = 1U;
    uint8_t is_ext_local = 0U;
    wwvb_utc_t utc_snap  = sim_utc;

    for (;;) {
        if (tx_paused) {
            fill_10ms_block(WAVE_MUTE);
            size_t bw = 0;
            i2s_channel_write(tx_chan, tx_block, sizeof(tx_block), &bw, portMAX_DELAY);
            tx_is_paused = 1U;
            continue;
        }
        tx_is_paused = 0U;

        if (reset_subsec) {
            reset_subsec = 0U;
            bin_in_sec   = 0U;
        }

        if (bin_in_sec == 0U) {
            portENTER_CRITICAL(&sim_mux);
            utc_snap     = sim_utc;
            active_bit   = cur_bpsk[sim_utc.second];
            active_am    = cur_am[sim_utc.second];
            is_ext_local = cur_is_ext;
            rf_live      = (rf_enabled && (fade_rem_secs == 0U)) ? 1U : 0U;
            portEXIT_CRITICAL(&sim_mux);

            dip_end_bin = (active_am == WWVB_AM_ZERO)   ? 20U :
                          (active_am == WWVB_AM_ONE)    ? 50U : 80U;

            digitalWrite(SIM_PPS_PIN, HIGH);
            digitalWrite(SIM_LED_PIN, HIGH);

            if (!quiet_mode) {
                static const char am_ch[3] = { '0', '1', 'M' };
                uint8_t am_i = (active_am <= 2U) ? active_am : 0U;
                Serial.printf("TX %04u-%02u-%02u %02u:%02u:%02uZ MODE=%s BPSK=%u AM=%c RF=%s\r\n",
                              (unsigned)utc_snap.year, (unsigned)utc_snap.month, (unsigned)utc_snap.day,
                              (unsigned)utc_snap.hour, (unsigned)utc_snap.minute, (unsigned)utc_snap.second,
                              is_ext_local ? "EXT" : "NORM",
                              (unsigned)active_bit,
                              am_enabled ? am_ch[am_i] : '-',
                              rf_live ? "ON" : "MUTE");
            }
        } else if (bin_in_sec == 10U) {
            /* Exact NIST BPSK phase transition at t = 0.100 s (100 ms into second, inside AM dip) */
            cur_bit = active_bit;
            digitalWrite(SIM_PPS_PIN, LOW);
            digitalWrite(SIM_LED_PIN, LOW);
        }

        const uint32_t *wave = WAVE_MUTE;
        if (rf_live) {
            bool in_dip = (am_enabled && (bin_in_sec < dip_end_bin));
            if (in_dip) {
                wave = cur_bit ? WAVE_DIP_180 : WAVE_DIP_0;
            } else {
                wave = cur_bit ? WAVE_FULL_180 : WAVE_FULL_0;
            }
        }

        fill_10ms_block(wave);
        size_t bytes_written = 0;
        i2s_channel_write(tx_chan, tx_block, sizeof(tx_block), &bytes_written, portMAX_DELAY);

        bin_in_sec++;
        if (bin_in_sec >= 100U) {
            bin_in_sec = 0U;
            portENTER_CRITICAL(&sim_mux);
            if (fade_rem_secs > 0U) {
                fade_rem_secs = (uint16_t)(fade_rem_secs - 1U);
            }
            wwvb_enc_advance_second(&sim_utc);
            if (sim_utc.second == 0U) {
                rebuild_current_minute_frame_locked();
            }
            portEXIT_CRITICAL(&sim_mux);
        }
    }
}

static void print_help(void)
{
    Serial.println(
        "\r\n=== ESP32-WROOM NTP-Synced WWVB 60 kHz BPSK/AM Simulator ===\r\n"
        "Pins: GPIO26=60kHz(I2S APLL), GPIO25=1PPS, GPIO2=LED\r\n"
        "Commands:\r\n"
        "  wifi <ssid> <password>    Save Wi-Fi to NVS & sync UTC via SNTP\r\n"
        "  wifi clear                Clear saved Wi-Fi credentials\r\n"
        "  ntp                       Re-sync UTC via SNTP now (pauses RF briefly)\r\n"
        "  time YYYY-MM-DD HH:MM:SS  Set UTC time manually\r\n"
        "  cal [<ppm>]               Trim 60 kHz APLL freq in ppm (saved in NVS)\r\n"
        "  rf on | off               Enable or mute 60 kHz carrier\r\n"
        "  am on | off               Toggle -16.7 dB legacy AM dip\r\n"
        "  ext auto | now | off      EXT mode (auto=:10/:40, now=next min, off)\r\n"
        "  fade <secs>               Mute RF for <secs> s (test HOLD/LOS)\r\n"
        "  quiet on | off            Toggle 1 Hz TX telemetry\r\n"
        "  status | help             Show current status/frame or help"
    );
}

static void print_status(void)
{
    wwvb_utc_t u;
    char bits[WWVB_ENC_FRAME_BITS + 1U];
    uint8_t is_ext;

    portENTER_CRITICAL(&sim_mux);
    u = sim_utc;
    is_ext = cur_is_ext;
    for (uint8_t i = 0; i < WWVB_ENC_FRAME_BITS; i++) {
        bits[i] = cur_bpsk[i] ? '1' : '0';
    }
    portEXIT_CRITICAL(&sim_mux);
    bits[WWVB_ENC_FRAME_BITS] = '\0';

    Serial.printf("SIM %04u-%02u-%02u %02u:%02u:%02uZ MODE=%s RF=%s AM=%s FADE=%us EXT_POL=%s CAL=%+.2fppm\r\nFRAME=%s\r\n",
                  (unsigned)u.year, (unsigned)u.month, (unsigned)u.day,
                  (unsigned)u.hour, (unsigned)u.minute, (unsigned)u.second,
                  is_ext ? "EXT" : "NORM",
                  (rf_enabled && fade_rem_secs == 0U) ? "ON" : "OFF",
                  am_enabled ? "ON(-16.7dB)" : "OFF",
                  (unsigned)fade_rem_secs,
                  (ext_policy == EXT_POLICY_AUTO) ? "AUTO" : "OFF",
                  cal_ppm_actual,
                  bits);
}

static void handle_cli_line(char *line)
{
    while (*line && isspace((unsigned char)*line)) line++;
    size_t n = strlen(line);
    while (n > 0U && isspace((unsigned char)line[n - 1U])) line[--n] = '\0';
    if (n == 0U) return;

    if (strcmp(line, "help") == 0 || strcmp(line, "?") == 0) {
        print_help();
    } else if (strcmp(line, "status") == 0) {
        print_status();
    } else if (strcmp(line, "rf on") == 0) {
        rf_enabled = 1U;
        fade_rem_secs = 0U;
        Serial.println("OK: RF ON");
    } else if (strcmp(line, "rf off") == 0) {
        rf_enabled = 0U;
        Serial.println("OK: RF OFF");
    } else if (strcmp(line, "am on") == 0) {
        am_enabled = 1U;
        Serial.println("OK: AM -16.7 dB dip ON");
    } else if (strcmp(line, "am off") == 0) {
        am_enabled = 0U;
        Serial.println("OK: AM dip OFF (pure BPSK)");
    } else if (strcmp(line, "ext auto") == 0) {
        portENTER_CRITICAL(&sim_mux);
        ext_policy = EXT_POLICY_AUTO;
        ext_force_arm = 0U;
        ext_force_rem = 0U;
        portEXIT_CRITICAL(&sim_mux);
        Serial.println("OK: EXT AUTO (:10..:15 & :40..:45)");
    } else if (strcmp(line, "ext off") == 0) {
        portENTER_CRITICAL(&sim_mux);
        ext_policy = EXT_POLICY_OFF;
        ext_force_arm = 0U;
        ext_force_rem = 0U;
        portEXIT_CRITICAL(&sim_mux);
        Serial.println("OK: EXT OFF (normal TOC only)");
    } else if (strcmp(line, "ext now") == 0) {
        ext_force_arm = 1U;
        Serial.println("OK: 6-min EXT frame armed for next minute boundary");
    } else if (strcmp(line, "quiet on") == 0) {
        quiet_mode = 1U;
        Serial.println("OK: 1 Hz telemetry muted");
    } else if (strcmp(line, "quiet off") == 0) {
        quiet_mode = 0U;
        Serial.println("OK: 1 Hz telemetry ON");
    } else if (strcmp(line, "wifi clear") == 0) {
        prefs.begin("wwvb_sim", false);
        prefs.remove("ssid");
        prefs.remove("pass");
        prefs.end();
        Serial.println("OK: Wi-Fi credentials cleared from NVS");
    } else if (strcmp(line, "cal") == 0) {
        double carrier_hz = 60000.0 * (1.0 + cal_ppm_actual * 1.0e-6);
        Serial.printf("CAL: req=%+.3f ppm, actual=%+.3f ppm (carrier=%.3f Hz, base_apll=%u Hz)\r\n",
                      cal_ppm_req, cal_ppm_actual, carrier_hz, (unsigned)base_apll_hz);
    } else if (strncmp(line, "cal ", 4) == 0) {
        char *endp = NULL;
        double ppm = strtod(line + 4, &endp);
        if (endp == (line + 4)) {
            Serial.println("ERR: use 'cal <ppm>' (e.g. 'cal -42.9' or 'cal 0')");
        } else if (apply_apll_cal_ppm(ppm, true)) {
            prefs.begin("wwvb_sim", false);
            prefs.putDouble("cal_ppm", cal_ppm_req);
            prefs.end();
            Serial.println("OK: calibration saved to NVS");
        }
    } else if (strncmp(line, "wifi ", 5) == 0) {
        char *p = line + 5;
        while (*p && isspace((unsigned char)*p)) p++;
        char *sp = strchr(p, ' ');
        if (!sp) {
            Serial.println("ERR: use 'wifi <ssid> <password>'");
            return;
        }
        *sp++ = '\0';
        while (*sp && isspace((unsigned char)*sp)) sp++;
        prefs.begin("wwvb_sim", false);
        prefs.putString("ssid", p);
        prefs.putString("pass", sp);
        prefs.end();
        Serial.printf("OK: saved Wi-Fi SSID '%s' to NVS; syncing SNTP...\r\n", p);
        ntp_sync_req = 1U;
    } else if (strcmp(line, "ntp") == 0) {
        ntp_sync_req = 1U;
    } else if (strncmp(line, "fade ", 5) == 0) {
        int secs = atoi(line + 5);
        if (secs < 0) secs = 0;
        if (secs > 3600) secs = 3600;
        fade_rem_secs = (uint16_t)secs;
        Serial.printf("OK: RF fade %u s\r\n", (unsigned)fade_rem_secs);
    } else if (strncmp(line, "time ", 5) == 0) {
        unsigned y, mo, d, h, mi, s;
        if (sscanf(line + 5, "%u-%u-%u %u:%u:%u", &y, &mo, &d, &h, &mi, &s) == 6 &&
            y >= 2000U && y <= 2099U && mo >= 1U && mo <= 12U &&
            d >= 1U && d <= 31U && h < 24U && mi < 60U && s < 60U) {
            portENTER_CRITICAL(&sim_mux);
            sim_utc.year   = (uint16_t)y;
            sim_utc.month  = (uint8_t)mo;
            sim_utc.day    = (uint8_t)d;
            sim_utc.hour   = (uint8_t)h;
            sim_utc.minute = (uint8_t)mi;
            sim_utc.second = (uint8_t)s;
            ext_force_rem  = 0U;
            reset_subsec   = 1U;
            rebuild_current_minute_frame_locked();
            portEXIT_CRITICAL(&sim_mux);
            Serial.println("OK: UTC updated");
            print_status();
        } else {
            Serial.println("ERR: use 'time YYYY-MM-DD HH:MM:SS'");
        }
    } else {
        Serial.println("ERR: unknown command (type 'help')");
    }
}

void setup()
{
    btStop();
    Serial.begin(115200);
    pinMode(SIM_PPS_PIN, OUTPUT);
    pinMode(SIM_LED_PIN, OUTPUT);
    digitalWrite(SIM_PPS_PIN, LOW);
    digitalWrite(SIM_LED_PIN, LOW);

    delay(300);
    print_help();

    portENTER_CRITICAL(&sim_mux);
    rebuild_current_minute_frame_locked();
    portEXIT_CRITICAL(&sim_mux);

    /* Sync UTC via Wi-Fi SNTP (if configured in NVS), then turn Wi-Fi OFF before RF TX */
    sync_time_via_ntp();
    print_status();

    setup_i2s_carrier();
    xTaskCreatePinnedToCore(wwvb_tx_task, "wwvb_tx", 4096, NULL, 5, NULL, 1);
}

void loop()
{
    static char cli_buf[128];
    static uint8_t cli_len = 0U;

    while (Serial.available() > 0) {
        char ch = (char)Serial.read();
        if (ch == '\r' || ch == '\n') {
            if (cli_len > 0U) {
                cli_buf[cli_len] = '\0';
                handle_cli_line(cli_buf);
                cli_len = 0U;
            }
        } else if (cli_len < (sizeof(cli_buf) - 1U)) {
            cli_buf[cli_len++] = ch;
        }
    }

    if (ntp_sync_req) {
        ntp_sync_req = 0U;
        tx_paused = 1U;
        uint32_t t0 = millis();
        while (!tx_is_paused && (millis() - t0) < 200UL) {
            delay(5);
        }
        sync_time_via_ntp();
        tx_paused = 0U;
        print_status();
    }

    delay(10);
}
