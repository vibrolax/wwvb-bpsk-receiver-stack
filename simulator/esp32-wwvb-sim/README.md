# ESP32-WROOM NTP-Synced WWVB 60 kHz BPSK/AM Simulator (`esp32_wwvb_sim`)

A single-chip, Wi-Fi/SNTP-synchronized NIST Enhanced WWVB 60 kHz BPSK + legacy `-16.7 dB` AM simulator for ESP32-WROOM — setting both **Everset ES-100 / BPSK receivers** and **legacy AM atomic watches** with zero external synthesizer hardware and zero manual time entry.

## How It Works (ESP32 Audio PLL + I2S0 DMA)

Because the ESP32's 160 MHz / 80 MHz peripheral clocks do not divide evenly to 60 kHz (`160 MHz / 2667 = 59.9925 kHz`, `-125 ppm` error — outside receiver lock range), `esp32_wwvb_sim` uses the ESP32's **24-bit fractional-N Audio PLL (`I2S_CLK_SRC_APLL`)** driving **I2S0 TX DMA**:

- **60.000 kHz Carrier (`~0.10 ppm` / `0.006 Hz` APLL synthesis precision):** `I2S_CLK_SRC_APLL` generates `30.72 MHz` MCLK → `7.68 Mbit/s` continuous MSB-first bit stream (`120 kHz` stereo 32-bit, zero inter-word gaps) = **128 bits per 60.000 kHz cycle**.
- **Zero-Phase-Shift `-16.7 dB` AM Modulation:**
  - Full power (`0 dB`): `64 / 128` bits (`50.00%` duty, centered at bit 63.5)
  - AM dip (`-16.67 dB`, NIST spec `-17 ± 1 dB`): `6 / 128` bits (`4.69%` duty, **centered at exact bit 63.5** → `0.000°` AM-to-PM phase shift!)
- **Glitch-Free 180° BPSK:** Exact bitwise complement of the 128-bit cycle applied synchronously at `t = 0.100 s` inside the AM dip.
- **Radio-Quiet SNTP Sync:** On boot, connects briefly to Wi-Fi (credentials stored locally in NVS via CLI — never committed to Git), syncs UTC via SNTP (`pool.ntp.org` / `time.nist.gov` / `time.google.com`), aligns within `< 5 ms` of the top of the UTC second, and **shuts Wi-Fi and Bluetooth completely OFF** before enabling 60 kHz transmission.
- **Shared NIST Encoder:** Reuses the exact verified pure-C [`wwvb_encoder.c`](../stm32f411-wwvb-sim/src/wwvb_encoder.c) (normal unscrambled Fort Collins TOC frames + legacy AM PWM + 6-minute NIST Extended Mode `127 + 106 + 127`).
- **Live APLL Frequency Calibration (`cal <ppm>`):** Trims the 40 MHz crystal live via `rtc_clk_apll_coeff_set()` (`~0.3–0.5 ppm` resolution, persisted in NVS). Because ESP32 Wi-Fi PHY initialization shifts the crystal/analog baseline by ~10 ppm once run, calibrate *after* your initial `wifi <ssid> <password>` SNTP sync so the saved trim lands right on `60,000.00 Hz` across every subsequent SNTP boot.
- **Hardware Verified:** Confirmed locking both the **STM32F429** DSP receiver (`STATE=SYNC_LOCK`, `ERR=0`, within `0.3 ppm` of Fort Collins) and a commercial **Everset ES-100** receiver IC over the air.

## Hardware Pinout & Hookup

| ESP32 Pin | Function | Notes |
| :--- | :--- | :--- |
| **`GPIO26`** | 60.000 kHz BPSK/AM TTL carrier (`I2S0 DOUT`) | Connect to TTL-to-RS-422 driver (`DI`) or Watchtower-style coil/resistor |
| **`GPIO25`** | 1PPS sync output | 100 ms active-high pulse on exact UTC second boundary |
| **`GPIO2`** | Status LED (onboard) | 100 ms blink per second |
| **USB Serial** | 115200 baud CLI & 1 Hz TX log | Configure Wi-Fi/NTP, modes, and fades |

## Build & Flash

```bash
pio run -e esp32_wwvb_sim
pio run -e esp32_wwvb_sim -t upload
```

## Serial CLI (115200 baud)

| Command | Action |
| :--- | :--- |
| `wifi <ssid> <password>` | Save Wi-Fi credentials to NVS and sync UTC via SNTP |
| `wifi clear` | Erase saved Wi-Fi credentials from NVS |
| `ntp` | Pause RF briefly, re-sync UTC via SNTP, turn Wi-Fi back off, resume RF |
| `time YYYY-MM-DD HH:MM:SS` | Set UTC manually (offline mode) |
| `cal [<ppm>]` | Trim 60 kHz APLL frequency live in ppm (`±500 ppm`, ~0.3–0.5 ppm resolution, saved in NVS) |
| `rf on` / `rf off` | Enable or mute 60 kHz RF carrier |
| `am on` / `am off` | Toggle `-16.7 dB` legacy AM dip (pure BPSK when `off`) |
| `ext auto` / `ext now` / `ext off` | Extended mode: NIST `:10`/`:40` schedule, trigger next minute, or normal-only |
| `fade <secs>` | Temporarily mute RF for `<secs>` s (test receiver `HOLD` / `NO_LOCK`) |
| `quiet on` / `quiet off` | Mute/enable 1 Hz `TX ...` serial lines |
| `status` / `help` | Print current UTC time, mode, active 60-bit frame, or help |
