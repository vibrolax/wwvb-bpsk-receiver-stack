# WWVB 60 kHz BPSK/AM Receiver & Simulator Stack

## Build & Verification Commands
- Build all targets: `pio run`
- Build single target: `pio run -e <env>` where `<env>` is `disco_f303vc`, `blackpill_f411ce`, `disco_f429zi`, `esp32dev`, `f411_wwvb_sim`, or `esp32_wwvb_sim`
- Flash single target: `pio run -e <env> -t upload`
- Run MDEV/ADEV log analysis: `python3 tools/analyze_wwvb_mdev.py <logfile>`
- Decode 100 kHz stereo I/Q WAV capture: `python3 tools/decode_wwvb_from_100khz_wav.py <iq_wav_file>`

## Architecture & Critical Constraints
- **Shared DSP Core (`common/`):** Pure C (`wwvb_decoder.h/.c`, `wwvb_dsp.h/.c`). Do not add MCU-specific headers or C++ constructs to `common/`.
- **Decoder Init:** Always use `void wwvb_decoder_init(double wwvb_nco_cal_hz);` (`0.0` for blind ±5.5 Hz acquisition, or non-zero Hz hint).
- **Costas Loop Gains:** Keep tracking gains at `Kp = 0.004`, `Ki = 0.00001` unless explicitly asked to tune.
- **STM32F303 (`disco_f303vc`, `firmware/stm32f303-discovery/src/`):** Uses 8 KB CCM RAM (`WWVB_CCM_BSS` guarded by `#if defined(STM32F303xC)`). TIM3 480 kSPS ADC1 (PC0), 1 ms DMA 16-slot ring buffer, PA8/PE9 1PPS out, PE15 lock LED, TIM2 TIC (PA15 GPS 1PPS, PB3 loopback).
- **STM32F411 (`blackpill_f411ce`, `firmware/stm32f411-blackpill/`):** 96 MHz, TIM2 480 kSPS ADC1 (PA0), 10 ms DMA, USB CDC telemetry, RTC backup domain (`RTC_BKP_DR0 = 0x32F2`) synced on PB0 1PPS edge.
- **STM32F429 (`disco_f429zi`, `firmware/stm32f429-discovery/`):** 168 MHz (`-DHSE_VALUE=8000000U`), active `TIM2` 480 kSPS `ADC2_IN7` (`PA7`, `WWVB_SelectSource(1)`), legacy v1 `ADC1_IN5` (`PA5`) + `TIM3_ETR` (`PD2` 9.6 MHz ext. clock), 120 s coherent integration window, ILI9341 LCD + 8 MB SDRAM diagnostic streaming, USART1 telemetry (115200 baud).
- **ESP32 (`esp32dev`, `firmware/esp32-wroom/src/`):** 200 kSPS `adc_continuous` on `GPIO34` (`ADC1_CHANNEL_6`, `ADC_ATTEN_DB_12`), `GPIO25` 1PPS, `/dev/ttyESP32`. **NEVER** include `<WiFi.h>` or enable Bluetooth; `.dram0.bss` must stay strictly within DRAM limits.
- **STM32F411 Simulator (`f411_wwvb_sim`, `simulator/stm32f411-wwvb-sim/`):** Single-chip 60 kHz BPSK + `-17 dB` AM + 6-min Extended Mode simulator (`TIM1` center-aligned PWM on `PA8`/`PB13`, `PB0` 1PPS, USB CDC CLI, shared pure-C `wwvb_encoder.c`).
- **ESP32 Simulator (`esp32_wwvb_sim`, `simulator/esp32-wwvb-sim/`):** Single-chip Wi-Fi/SNTP-synced 60 kHz BPSK + `-16.7 dB` AM + 6-min Extended Mode simulator (`I2S0` + `I2S_CLK_SRC_APLL` on `GPIO26`, `GPIO25` 1PPS, live NVS `cal <ppm>` APLL trim, Wi-Fi/BT shut off before TX, reuses `wwvb_encoder.c`).
- **Tools, Logs & Sample Data (`tools/`, `tools/logs/`, `tools/data/`):** `analyze_wwvb_mdev.py` (ADEV/MDEV), `decode_wwvb_from_100khz_wav.py` (offline I/Q WAV decoder), `tools/logs/` (verified 4-MCU live WWVB logs & MDEV outputs), and `tools/data/` (instructions for large 100 kHz stereo I/Q WAV captures).

## Workflow Rules
- After modifying any C/C++ file in `common/`, `firmware/`, or `simulator/`, run `pio run -e <affected_env>` (or `pio run` if `common/` changed) to verify zero compiler errors and check RAM/Flash usage.

