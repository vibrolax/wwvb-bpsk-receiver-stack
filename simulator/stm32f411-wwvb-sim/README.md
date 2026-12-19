# STM32F411 Black Pill WWVB 60 kHz BPSK/AM Simulator (`f411_wwvb_sim`)

A single-chip, zero-external-synthesizer NIST Enhanced WWVB 60 kHz BPSK + legacy `-17 dB` AM simulator running on an inexpensive STM32F411CEU6 Black Pill.

## How It Works (Single-Chip, Zero External RF Hardware)

- **Exact 60.000000 kHz Carrier (`TIM1` @ `96 MHz`):** Center-aligned PWM with `ARR = 800` (`2 × 800 = 1600` ticks/cycle) derived directly from the Black Pill's 25 MHz crystal (measured at `1.4–2.6e-9` MDEV in [`docs/live-wwvb-benchmark.md`](../../docs/live-wwvb-benchmark.md)).
- **Zero-Phase-Shift `-17 dB` AM Modulation:**
  - Full power (`0 dB`): `CCR1 = 400` (`50.0%` duty, fundamental $\propto \sin(\pi \cdot 0.50) = 1.000$)
  - AM dip (`-17.02 dB`): `CCR1 = 36` (`4.5%` duty, fundamental $\propto \sin(\pi \cdot 0.045) = 0.1409$)
  - Center-aligned PWM keeps the pulse centered at `0°` across duty changes — **zero AM-to-PM phase distortion**.
- **Glitch-Free 180° BPSK:** Switches `TIM1_CH1` between `PWM1` (`0°`) and `PWM2` (`180°`) at `t = 0.100 s` inside the `-17 dB` AM dip (exact NIST Enhanced WWVB specification).
- **Full NIST Protocol Support:**
  - True unscrambled Fort Collins normal 1-minute timecode (`sync_T = 0011101101000`, Hamming(31,26) parity, 26-bit TOC, DST flags) + legacy AM PWM (`200 ms = 0`, `500 ms = 1`, `800 ms = Marker`).
  - Verified **NIST 6-Minute Extended Mode (`127-bit PN1 + 106-bit fixed sync 0x3475966E30B4E950B8B5B7F8124 + 127-bit mirrored PN2`)** automatically at `:10–:15` and `:40–:45` UTC or triggered on demand (`ext now`) to bench-test `EXT_HOLD`.
  - Hardware-verified locking both the **Everset ES-100** commercial receiver IC and the **STM32F429** DSP receiver (`STATE=SYNC_LOCK`, `ERR=0`).

## Hardware Pinout & RS-422 Loop Hookup

| Black Pill Pin | Function | Notes |
| :--- | :--- | :--- |
| **`PA8`** (`TIM1_CH1`) | 60.000 kHz BPSK/AM TTL carrier | Connect to TTL-to-RS-422 driver input (`DI`) |
| **`PB13`** (`TIM1_CH1N`) | Complementary 60.000 kHz output | Optional direct differential pair with `PA8` |
| **`PB0`** | 1PPS sync output | 100 ms active-high pulse on exact UTC second boundary |
| **`PC13`** | Status LED (onboard blue) | 100 ms blink per second |
| **USB-C** (`PA11`/`PA12`) | USB CDC Virtual COM Port | 115200 baud CLI & 1 Hz TX log |

```text
Black Pill PA8 (60 kHz TTL) ──► TTL-to-RS-422 Driver ──► Step Attenuator ──► Tx Loop Antenna
           PB0 (1PPS)       ──► Scope / TIC Trigger         (40–80 dB)       (or passive RC LPF)
```

*(Optional: a simple single-pole RC low-pass around ~100 kHz before the attenuator, or the Q of a resonant 60 kHz loop, strips the odd square-wave harmonics cleanly.)*

## Build & Flash

```bash
pio run -e f411_wwvb_sim
pio run -e f411_wwvb_sim -t upload
```

## USB CDC Interactive CLI (115200 baud)

| Command | Action |
| :--- | :--- |
| `time YYYY-MM-DD HH:MM:SS` | Set UTC clock immediately and persist to onboard RTC backup |
| `rf on` / `rf off` | Enable or mute 60 kHz RF output (tests receiver `NO_LOCK`) |
| `fade <secs>` | Temporarily mute RF for `<secs>` s (tests receiver `HOLD` recovery) |
| `am on` / `am off` | Toggle `-17 dB` legacy AM dip (pure BPSK when `off`) |
| `ext auto` / `ext now` / `ext off` | Extended mode: NIST schedule (`:10`/`:40`), trigger next minute, or normal-only |
| `quiet on` / `quiet off` | Mute/enable 1 Hz `TX ...` serial lines |
| `status` / `help` | Print current state, active 60-bit frame, or command help |
