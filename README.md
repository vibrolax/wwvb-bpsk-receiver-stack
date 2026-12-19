# Open-Source Multi-MCU WWVB BPSK/AM Receiver & Simulator Stack

A portable, zero-allocation 60 kHz WWVB BPSK & AM timecode receiver, two single-chip zero-external-hardware WWVB RF simulators (STM32F411 & NTP-synced ESP32), and an Allan Deviation (ADEV/MDEV) analysis toolkit tested across four microcontroller families and validated over the air against Fort Collins, CO (> 2,600 km).

## Key Features

- **Portable Pure-C DSP Core (`common/`):** Shared `wwvb_decoder.c` / `wwvb_dsp.c` running identically across STM32F303, STM32F411, STM32F429, and ESP32-WROOM.
- **Integer-Multiple Quadrature Demodulation (480.000 kSPS on STM32, 200 kSPS on ESP32):** Exact 8 samples per 60 kHz carrier cycle (`+1, +0.707, 0, -0.707, -1, ...`) driven by hardware timer TRGO + circular DMA, eliminating per-sample trigonometric math.
- **Squared-Phasor Costas Acquisition & Tracking:** `(I + jQ)^2` non-coherent acquisition strips 180° BPSK phase reversals to lock onto crystal offsets within seconds, followed by a narrowband Costas tracking loop (`Kp = 0.004`, `Ki = 0.00001`).
- **Error-Correcting Timecode Decoder:** Decodes the NIST 60-second BPSK frame (13-bit sync word + Hamming(31,26) single-bit FEC + DST/leap-second flags) with `SYNC_LOCK`, `HOLD`, and `EXT_HOLD` states.
- **NCO-Disciplined 1PPS Holdover Flywheel & Battery-Backed RTC:** Uses the live tracked `nco_hz` crystal offset to discipline a 32-bit phase accumulator (1.000000 s 1PPS output with `< 0.25 ms/hr` residual drift during fade-outs) and syncs an onboard battery-backed RTC to the exact UTC second.
- **Single-Chip WWVB 60 kHz BPSK/AM Simulators (`simulator/`):**
  - **STM32F411 Black Pill ([`simulator/stm32f411-wwvb-sim/`](simulator/stm32f411-wwvb-sim/README.md)):** Zero-external-synthesizer `TIM1` center-aligned 60 kHz carrier with zero-phase-shift `-17 dB` AM, 180° BPSK, 6-minute NIST Extended Mode, `PB0` 1PPS, and USB CDC CLI.
  - **ESP32-WROOM NTP Sim ([`simulator/esp32-wwvb-sim/`](simulator/esp32-wwvb-sim/README.md)):** `I2S0` + Audio PLL 60 kHz carrier with zero-phase-shift `-16.7 dB` AM, Wi-Fi/SNTP UTC sync (Wi-Fi/BT shut off before TX), and live NVS-persisted `cal <ppm>` crystal trim. Both simulators are hardware-verified locking both the STM32F429 DSP receiver (`ERR=0`) and a commercial Everset ES-100 IC.
- **Offline Analysis & Verification Tools (`tools/`):**
  - `tools/analyze_wwvb_mdev.py` — Computes Overlapping Allan Deviation (ADEV) and Modified Allan Deviation (MDEV) directly from receiver serial logs.
  - `tools/decode_wwvb_from_100khz_wav.py` — Offline Python reference decoder for stereo I/Q WAV recordings centered at 100 kHz.

## Repository Layout

```text
wwvb-bpsk-receiver-stack/
├── platformio.ini                         # Unified multi-target PlatformIO build & flash config
├── common/                                # Shared pure-C WWVB DSP & timecode decoder
│   ├── wwvb_decoder.h / .c
│   └── wwvb_dsp.h / .c
├── firmware/
│   ├── stm32f303-discovery/src/           # STM32F303VCT6 target (disco_f303vc)
│   ├── stm32f411-blackpill/               # STM32F411CEU6 target + USB CDC (blackpill_f411ce)
│   ├── stm32f429-discovery/               # STM32F429ZIT6 target + ILI9341 LCD/SDRAM (disco_f429zi)
│   └── esp32-wroom/src/                   # ESP32-WROOM target (esp32dev)
├── simulator/
│   ├── stm32f411-wwvb-sim/                # STM32F411 Black Pill TIM1 60 kHz BPSK/AM simulator (f411_wwvb_sim)
│   └── esp32-wwvb-sim/                    # ESP32-WROOM NTP-synced I2S APLL 60 kHz BPSK/AM simulator (esp32_wwvb_sim)
├── tools/
│   ├── analyze_wwvb_mdev.py               # ADEV / MDEV log analyzer
│   ├── decode_wwvb_from_100khz_wav.py     # Offline 100 kHz I/Q WAV BPSK decoder
│   ├── logs/                              # Live 4-MCU WWVB logs & ADEV/MDEV results
│   └── data/                              # 100 kHz stereo I/Q WAV capture instructions
└── docs/
    ├── front-end-lna.md                   # Magnetic loop antenna, balun, LNA & bias schematic
    └── live-wwvb-benchmark.md             # 4-MCU live WWVB shootout, EXT_HOLD & MDEV report
```

## Supported Hardware Targets

| PlatformIO Env | Target Board | MCU & Clock | ADC / RF Architecture | Key Features |
| :--- | :--- | :--- | :--- | :--- |
| `disco_f303vc` | STM32F303 Discovery | STM32F303VCT6 @ 72 MHz | 12-bit ADC1 @ 480 kSPS (TIM3, PC0), 1 ms DMA | 8 KB CCM RAM ring buffer, NCO 1PPS flywheel (PA8/PE9), TIM2 TIC (PA15/PB3) |
| `blackpill_f411ce` | STM32F411 Black Pill | STM32F411CEU6 @ 96 MHz | 12-bit ADC1 @ 480 kSPS (TIM2, PA0), 10 ms DMA | CR1220 battery-backed RTC sync + 1PPS (PB0), USB CDC telemetry |
| `disco_f429zi` | STM32F429 Discovery | STM32F429ZIT6 @ 168 MHz | 12-bit `ADC2_IN7` (`PA7`) @ 480 kSPS (`TIM2`), DMA | 120 s coherent integration, ILI9341 LCD + 8 MB SDRAM diagnostics, USART1 telemetry *(retains legacy v1 `PA5` / `ADC1_IN5` + 9.6 MHz `PD2` ext. clock)* |
| `esp32dev` | ESP32-WROOM | Xtensa LX6 @ 240 MHz | 12-bit `ADC1_CH6` (`GPIO34`) @ 200 kSPS (`adc_continuous`) | Portable C decoder validation (no Wi-Fi/BT to preserve DRAM), `GPIO25` 1PPS |
| `f411_wwvb_sim` | STM32F411 Black Pill Sim | STM32F411CEU6 @ 96 MHz | `TIM1` center-aligned 60 kHz PWM (`PA8`/`PB13`), zero-phase `-17 dB` AM | Single-chip BPSK + AM + 6-min Extended Mode simulator, `PB0` 1PPS, USB CDC CLI |
| `esp32_wwvb_sim` | ESP32-WROOM NTP Sim | Xtensa LX6 @ 240 MHz | `I2S0` APLL 128-bit/cycle 60 kHz (`GPIO26`), zero-phase `-16.7 dB` AM | Wi-Fi/SNTP UTC sync (Wi-Fi OFF during TX), NVS `cal <ppm>` trim, BPSK + AM + 6-min Extended Mode, `GPIO25` 1PPS |

## Analog Front End

See [`docs/front-end-lna.md`](docs/front-end-lna.md) for the full schematic, component calculations, antenna recipe, and BOM:

- **Antenna & Balun:** 1 m diameter resonant magnetic loop (5 turns #12 AWG, 78 µH, tuned to 60 kHz ± 200 Hz with 0.1 µF + 0.68 µF film caps in series) + 5:100 ferrite balun (all 5 primary turns through 2 bonded 31 × 19 × 15 mm toroids, 100 turns #30 AWG secondary) → 47.5 kΩ ground returns + 470 Ω input stoppers.
- **LNA & Anti-Aliasing Filter:** SSM2017 (`47 Ω` gain resistor, ~46.6 dB, ±15 V linear PSU) → 2-stage passive RC low-pass (`330 Ω / 3 nF` → `2.2 kΩ / 500 pF`) + `100 nF` AC coupling.
- **ADC Mid-Rail Bias:** Dedicated LP2951CN LDO (`10 µF` in, `22 µF` out, `33 kΩ / 100 kΩ` divider → `1.643 V`) coupled via a `10 kΩ` isolation resistor to center the 12-bit ADC dynamic range without PSU switching noise.

## Quick Start

### 1. Build & Flash (PlatformIO)

Build all six targets from the repository root:

```bash
pio run
```

Build or flash a single target (`disco_f303vc`, `blackpill_f411ce`, `disco_f429zi`, `esp32dev`, `f411_wwvb_sim`, or `esp32_wwvb_sim`):

```bash
pio run -e disco_f303vc -t upload
pio run -e blackpill_f411ce -t upload
pio run -e disco_f429zi -t upload
pio run -e esp32dev -t upload
pio run -e f411_wwvb_sim -t upload  # Single-chip Black Pill 60 kHz BPSK/AM simulator
pio run -e esp32_wwvb_sim -t upload # Single-chip ESP32 NTP-synced 60 kHz BPSK/AM simulator
```

### 2. Connect Analog Front End

Feed the 1.643 V-biased 60 kHz LNA output into the receiver's ADC input pin:
- **STM32F303 Discovery:** `PC0` (`ADC1_IN6`)
- **STM32F411 Black Pill:** `PA0` (`ADC1_IN0`)
- **STM32F429 Discovery:** `PA7` (`ADC2_IN7`; legacy v1 externally-clocked path on `PA5` / `PD2`)
- **ESP32-WROOM:** `GPIO34` (`ADC1_CHANNEL_6`)

### 3. Monitor Telemetry (115200 baud)

```text
ACQ BLK=1 BEST=3.954Hz RATIO=159.54x (gate=9.00x)
SEQ=878 BIN=26 SNR=23.7dB PHI=0.5deg LOCK=1 STATE=SYNC_LOCK VAL=0 CAND=0 WWVB=2026-12-19 02:40:56Z RTC=2026-12-19 02:40:56Z ERR=0 NCO=3.95464
```

### 4. Analyze Oscillator Stability & Decode Offline Captures

Compute Overlapping ADEV and Modified ADEV (MDEV) from one or more receiver serial logs:

```bash
python3 tools/analyze_wwvb_mdev.py tools/logs/f411_wwvb_gear_fix.log
```

Decode a stereo I/Q WAV capture centered at 100 kHz:

```bash
python3 tools/decode_wwvb_from_100khz_wav.py tools/data/capture_100khz_iq.wav
```

## Live Benchmark Results & Logs

See [`docs/live-wwvb-benchmark.md`](docs/live-wwvb-benchmark.md) for the full 4-MCU over-the-air WWVB comparison (STM32F411, ESP32-WROOM, STM32F429, STM32F303), Costas tracking-gear A/B analysis, and 6-minute `EXT_HOLD` verification.

- **Verified live WWVB logs & ADEV/MDEV tables:** [`tools/logs/`](tools/logs/) (reproducible with `python3 tools/analyze_wwvb_mdev.py tools/logs/*.log`).
- **100 kHz stereo I/Q WAV capture instructions:** [`tools/data/`](tools/data/README.md).

## Attribution & Credits

- **VLF/LF Magnetic Loop Antenna & Balun Design:** Klaus (*Electronics Unmessed*, Stuttgart, Germany) — [YouTube VLF/LF loop antenna guide](https://www.youtube.com/watch?v=Sg8Je0r6p_A&t=327s), which made 60 kHz reception from Fort Collins at 2,600 km possible.
- **Bench Verification & Reference Tools:**
  - **Everset ES-100 ADK** ([Universal Solder](https://www.universal-solder.ca/product/everset-es100-atomic-clock-receiver-adk-diy-soldering-kit/)) — Independent commercial hardware verification of both single-chip WWVB BPSK/AM simulators (`f411_wwvb_sim` and `esp32_wwvb_sim`).
  - **SDRplay RSPdx-R2 & SDRConnect** ([sdrplay.com/product/rspdxr2/](https://sdrplay.com/product/rspdxr2/)) — Antenna resonance tuning and 100 kHz I/Q WAV captures.
- **Standards & Open-Source Libraries:**
  - **NIST** — WWVB Enhanced Phase-Modulated Broadcast Specification (SP 432) and *Handbook of Frequency Stability Analysis* (SP 1065, Overlapping ADEV & MDEV estimators).
  - **STMicroelectronics STM32Cube HAL/BSP**, **Espressif Arduino-ESP32 / ESP-IDF**, and **PlatformIO**.
- **AI-Assisted Engineering:** Google Gemini 4 Hydrogen assisted with WWVB BPSK encoder/decoder prototyping, offline Python I/Q decoding, and SSM2017 LNA design/debugging.

## License

This project is released under the [MIT License](LICENSE). Third-party libraries and HAL components retain their respective licenses.
