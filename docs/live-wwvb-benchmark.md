# Multi-MCU Live WWVB 60 kHz BPSK Reception & Stability Benchmark

**Capture Date:** 2026-12-19 UTC (02:26Z – 04:39Z, nighttime skywave propagation from Fort Collins, CO, > 2,600 km)  
**Front End:** 1 m tuned 60 kHz magnetic loop + 5:100 ferrite balun + SSM2017 LNA + 2-stage passive RC LPF + 1.643 V LP2951 mid-rail bias (see [`docs/front-end-lna.md`](front-end-lna.md))  
**Raw Logs & MDEV Tables:** [`tools/logs/`](../tools/logs/)  
**Analyzer:** `python3 tools/analyze_wwvb_mdev.py --no-plot tools/logs/*.log`

---

## 1. Executive Summary

All four receiver targets in the stack — **STM32F411 Black Pill**, **ESP32-WROOM**, **STM32F429 Discovery**, and **STM32F303 Discovery** — were validated live over the air on 60 kHz WWVB running the shared pure-C DSP core (`common/wwvb_decoder.c`) with the following verified fixes:

1. **Per-minute NIST Extended Mode verification (`EXT_HOLD` vs. signal-fade `HOLD`):** Actively verifies every minute of the twice-hourly 6-minute extended broadcast (`XX:10–XX:15` and `XX:40–XX:45` UTC) against its exact 53-bit LFSR / 106-bit fixed sync signature, distinguishing valid extended frames (`STATE=EXT_HOLD`) from real signal fades (`STATE=HOLD`).
2. **Costas tracking-gear fix (`nco_track_count++`):** Fixed a bug where `nco_track_count` was never incremented, leaving the Costas loop permanently stuck in fast pull-in gear (`Kp = 0.025, Ki = 0.00015`) instead of shifting after 25 s to narrow tracking gear (`Kp = 0.004, Ki = 0.00001`).
3. **Stage-2 acquisition watchdog & narrowed DC notch:** Added a two-tier watchdog (150 s if `SNR < 4 dB`; 540 s max for CW spur false-locks) and narrowed the Stage-1 notch from `±0.25 Hz` to exact DC (`k == 0`).
4. **5-decimal `NCO` telemetry (`0.01 mHz` = `0.17 ppb/LSB`) & BPSK-safe MDEV analysis:** Eliminated the previous 1 mHz (`16.7 ppb/LSB`) rounding floor in ADEV/MDEV, bridged `SYNC_LOCK + EXT_HOLD` as contiguous carrier-locked tracking, and fixed modulo-180° circular RMS phase jitter (`PHI RMS`).

---

## 2. Four-MCU Live WWVB Comparison (Post-Fix)

All four captures below ran with narrow tracking gear (`Kp = 0.004, Ki = 0.00001`), 5-decimal `NCO` telemetry (`0.17 ppb/LSB`), and achieved **zero Hamming bit errors (`ERR=0`) on every decoded minute**:

| Target Board | Clock Source | Sample Rate | Contiguous Lock (`ERR=0`) | Median SNR | `PHI` RMS (mod 180°) | 1-s `dNCO` RMS | Linear Drift | MDEV @ 50 s | MDEV @ 100 s | MDEV @ 200 s | Periodic NCO Spur (5–100 s) |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| **STM32F411 Black Pill** | Onboard 25 MHz xtal | 480 kSPS | 741 s (12.3 min) | **23.1 dB** | **0.98°** | **0.042 mHz (0.69 ppb)** | **-59.5 ppb/hr** | **`1.88e-09`** | **`2.60e-09`** | **`1.41e-09`** | **None** (`≤ 0.019 mHz`) |
| **ESP32-WROOM** | Onboard 40 MHz xtal | 200 kSPS | 865 s (14.4 min) | 12.3 dB | 4.86° | 0.068 mHz (1.14 ppb) | -661.8 ppb/hr *(warm-up)* | `8.47e-09` | `1.50e-08` | `2.55e-08` | **None** (`≤ 0.041 mHz`) |
| **STM32F429 Discovery** | Onboard 8 MHz xtal *(+ ST-Link/V2 on PCB)* | 480 kSPS | 1239 s (20.6 min) | 15.4 dB | 3.22° | 0.079 mHz (1.31 ppb) | -428.4 ppb/hr | `8.27e-09` | `1.25e-08` | `2.10e-08` | **`19.7 s`** (`0.0508 Hz`, `0.120 mHz`) |
| **STM32F303 Discovery** | ST-Link/V2 8 MHz MCO | 480 kSPS | 989 s (16.5 min) | 8.6 dB | 2.77° | 0.161 mHz (2.68 ppb) | -1009.1 ppb/hr | `1.28e-08` | `2.33e-08` | `4.03e-08` | **`32.5 s`** (`0.0308 Hz`, `0.409 mHz`) |

### Detailed ADEV / MDEV Curves (Post-Fix Captures)

| $\tau$ (s) | F411 ADEV / MDEV | ESP32 ADEV / MDEV | F429 ADEV / MDEV | F303 ADEV / MDEV |
| :---: | :---: | :---: | :---: | :---: |
| 1* | `4.90e-10` / `4.90e-10` | `8.05e-10` / `8.05e-10` | `9.26e-10` / `9.26e-10` | `1.90e-09` / `1.90e-09` |
| 2* | `5.65e-10` / `5.09e-10` | `1.00e-09` / `9.20e-10` | `1.66e-09` / `1.62e-09` | `3.64e-09` / `3.61e-09` |
| 5* | `7.45e-10` / `6.52e-10` | `1.55e-09` / `1.43e-09` | `3.34e-09` / `3.05e-09` | `8.24e-09` / `7.86e-09` |
| 10* | `9.40e-10` / `8.34e-10` | `2.37e-09` / `2.25e-09` | `3.98e-09` / `3.19e-09` | `1.27e-08` / `1.09e-08` |
| ~20* | `1.30e-09` / `1.20e-09` | `4.04e-09` / `3.85e-09` | `4.43e-09` / `4.14e-09` | `1.07e-08` / `7.26e-09` |
| ~50 | **`2.07e-09` / `1.88e-09`** | `8.67e-09` / `8.47e-09` | `8.77e-09` / `8.27e-09` | `1.37e-08` / `1.28e-08` |
| ~100 | **`2.81e-09` / `2.60e-09`** | `1.56e-08` / `1.50e-08` | `1.33e-08` / `1.25e-08` | `2.45e-08` / `2.33e-08` |
| ~200 | **`2.82e-09` / `1.41e-09`** | `2.76e-08` / `2.55e-08` | `2.35e-08` / `2.10e-08` | `4.38e-08` / `4.03e-08` |

> **\*Metrology Note on Short-$\tau$ Stability:** `NCO` is the frequency integrator of the 2nd-order Costas PLL (`Kp = 0.004`, `Ki = 0.00001` at 100 Hz, overdamped closed-loop poles at $\tau \approx 2.6\text{ s}$ and $\tau \approx 61\text{ s}$). Values at $\tau < 30\text{ s}$ are low-pass filtered by the loop; true uncompensated oscillator + skywave stability dominates for $\tau \ge 50\text{ s}$.

---

## 3. Verification of `EXT_HOLD` vs. Loss-of-Signal `HOLD`

In the NIST Enhanced WWVB broadcast format, the 6-minute Extended Mode frames transmitted at `XX:10–XX:15` and `XX:40–XX:45` UTC (360 s total) have **no static 13-bit header** at `:10:00` or `:40:00`. Instead, the 360 bits follow a `127 + 106 + 127` structure:

- **Seconds `0..126` (minutes `:10/:40` and `:11/:41`):** Time-dependent cyclic shift of a 127-bit LFSR m-sequence satisfying $b[n] = b[n-2] \oplus b[n-5] \oplus b[n-6] \oplus b[n-7]$ (53 parity checks per minute, popcount `24..36`).
- **Seconds `127..232` (minutes `:12/:42` and `:13/:43`):** Fixed 106-bit NIST Extended Sync Word `0x3475966E30B4E950B8B5B7F8124` (53 fixed bits in `raw_bits[7..59]` of minute 2, and 53 fixed bits in `raw_bits[0..52]` of minute 3).
- **Seconds `233..359` (minutes `:14/:44` and `:15/:45`):** Exact time-reversed mirror of the 127-bit PN sequence satisfying $b[n] = b[n-1] \oplus b[n-2] \oplus b[n-5] \oplus b[n-7]$ (53 parity checks per minute).

Live verification in [`tools/logs/f411_before_gear_fix_wwvb.log`](../tools/logs/f411_before_gear_fix_wwvb.log):
- `02:29:00Z – 02:40:59Z` (`SEQ 162..881`): `STATE=SYNC_LOCK`, `ERR=0` every minute.
- `02:41:00Z – 02:46:59Z` (`SEQ 882..1241`): **`STATE=EXT_HOLD` for exactly 360 s (6.00 min)**, actively verified at every top-of-minute (`:41`–`:46`) with 0/53 mismatches.
- `02:47:00Z` (`SEQ 1242`): Clean return to `STATE=SYNC_LOCK` (`VAL=1, ERR=0`).
- `Signal-Fade HOLD = 0 s`; `analyze_wwvb_mdev.py` bridged the entire 1146 s (19.1 min) carrier-locked run seamlessly across the extended broadcast.

---

## 4. Costas Tracking-Gear A/B Experiment (STM32F411)

Comparing [`f411_before_gear_fix_wwvb.log`](../tools/logs/f411_before_gear_fix_wwvb.log) (before `nco_track_count++`, stuck in pull-in gear `Kp = 0.025, Ki = 0.00015`) against [`f411_wwvb_gear_fix.log`](../tools/logs/f411_wwvb_gear_fix.log) (tracking gear `Kp = 0.004, Ki = 0.00001` engaging at 25 s):

| Metric | Before (Pull-In Gear Stuck) | After (Tracking Gear Active) | Improvement |
| :--- | :---: | :---: | :--- |
| **1-sec `dNCO` RMS** | `0.4100 mHz` (`6.83 ppb`) | **`0.0416 mHz` (`0.69 ppb`)** | **9.9× lower (~20 dB)** |
| **Max 1-sec `\|dNCO\|`** | `2.120 mHz` | **`0.130 mHz`** | **16× smaller** |
| **Total `NCO` span** | `4.240 mHz` | **`1.130 mHz`** | **3.8× tighter** |
| **`PHI` RMS jitter** | `0.37°` | `0.98°` | Expected (loop stops chasing fast phase noise) |
| **MDEV @ 50 s** | `2.60e-09` | **`1.88e-09`** | **28% lower** |
| **MDEV @ 100 s** | `3.26e-09` | **`2.60e-09`** | **20% lower** |
| **MDEV @ 200 s** | `3.50e-09` | **`1.41e-09`** | **60% lower** |

---

## 5. Platform-Specific Engineering Findings

- **STM32F411 Black Pill (Benchmark Winner):** Best overall RF SNR (`23.1 dB`), lowest crystal drift (`-59.5 ppb/hr`), lowest MDEV (`1.4–2.6e-9` at 50–200 s), and a completely clean `NCO` spectrum with zero periodic spurs.
- **ESP32-WROOM (200 kSPS `adc_continuous`):** Achieved **100% `SYNC_LOCK`** (`865 s`, 15/15 consecutive `ERR=0` decodes) at `12.3 dB` median SNR once narrow tracking gear + Stage-2 watchdog were fixed. The ~11 dB SNR gap relative to STM32F411 matches the hardware budget (`3.8 dB` from 200 vs. 480 kSPS oversampling plus ~7–8 dB from ESP32 ADC1 noise floor and 200 kSPS aliasing at 140/260/340 kHz). Its $\propto \tau$ ADEV/MDEV slope at $\tau = 50–203\text{ s}$ matches the theoretical linear thermal warm-up drift (`|D|·τ/√2 = 2.64e-8` at 203 s vs. `2.76e-8` measured for `D = -661.8 ppb/hr`).
- **STM32F303 & STM32F429 Discovery Boards (ST-Link/V2 Periodic FM):** Both ST Discovery boards exhibited a clean, reproducible periodic FM oscillation in `NCO` that persisted unchanged in period across both fast-gear and narrow-gear captures (proving it is external to the Costas loop), while neither the F411 Black Pill nor the ESP32-WROOM showed any periodic line:
  - **F303 Discovery (`32.5 s` period, `0.409 mHz` tracked):** Clocked directly by the ST-Link/V2 8 MHz MCO (`PF0` HSE bypass); produces a textbook sinusoidal-FM peak at $\tau \approx T/2 \approx 10\text{ s}$ (`MDEV = 1.09e-8`) and dip at $\tau \approx T \approx 20\text{ s}$ (`7.26e-9`). Because the narrow tracking loop lags a 32.5 s clock wobble, the untracked phase ripple lowers reported coherent SNR to `8.6 dB` despite 17/17 clean `ERR=0` decodes.
  - **F429 Discovery (`19.7 s` period, `0.120 mHz` tracked):** Uses its own onboard 8 MHz crystal (`X2`) seated adjacent to the ST-Link/V2 8 MHz domain (`X1`), exhibiting a smaller (~3.4× lower amplitude) periodic FM line while cleanly decoding 21/21 consecutive `ERR=0` minutes at `15.4 dB` SNR.

---

## 6. Included Files in [`tools/logs/`](../tools/logs/)

| Log File | Summary & MDEV CSV | Purpose |
| :--- | :--- | :--- |
| [`f411_wwvb_gear_fix.log`](../tools/logs/f411_wwvb_gear_fix.log) | [`_mdev_summary.txt`](../tools/logs/f411_wwvb_gear_fix_mdev_summary.txt) / [`_mdev_results.csv`](../tools/logs/f411_wwvb_gear_fix_mdev_results.csv) | STM32F411 Black Pill post-fix live WWVB benchmark |
| [`f411_before_gear_fix_wwvb.log`](../tools/logs/f411_before_gear_fix_wwvb.log) | [`_mdev_summary.txt`](../tools/logs/f411_before_gear_fix_wwvb_mdev_summary.txt) / [`_mdev_results.csv`](../tools/logs/f411_before_gear_fix_wwvb_mdev_results.csv) | Verified 360 s `EXT_HOLD` transition (`02:41–02:47Z`) + pre-gear-fix A/B baseline |
| [`esp32_fixed_wwvb.log`](../tools/logs/esp32_fixed_wwvb.log) | [`_mdev_summary.txt`](../tools/logs/esp32_fixed_wwvb_mdev_summary.txt) / [`_mdev_results.csv`](../tools/logs/esp32_fixed_wwvb_mdev_results.csv) | ESP32-WROOM 200 kSPS post-fix live WWVB capture |
| [`f429_fixed_wwvb.log`](../tools/logs/f429_fixed_wwvb.log) | [`_mdev_summary.txt`](../tools/logs/f429_fixed_wwvb_mdev_summary.txt) / [`_mdev_results.csv`](../tools/logs/f429_fixed_wwvb_mdev_results.csv) | STM32F429 Discovery post-fix live WWVB capture |
| [`f303_fixed_wwvb.log`](../tools/logs/f303_fixed_wwvb.log) | [`_mdev_summary.txt`](../tools/logs/f303_fixed_wwvb_mdev_summary.txt) / [`_mdev_results.csv`](../tools/logs/f303_fixed_wwvb_mdev_results.csv) | STM32F303 Discovery post-fix live WWVB capture |
