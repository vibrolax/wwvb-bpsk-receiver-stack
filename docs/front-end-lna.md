# 60 kHz WWVB Analog Front End & LNA

This document describes the magnetic loop antenna interface, low-noise differential amplifier (LNA), passive anti-aliasing filter, and isolated 1.643 V ADC mid-rail bias network used across the STM32 and ESP32 WWVB receivers.

## Signal Chain Overview

```text
                                                          +15 VDC (Linear PSU)
                          47.5 kΩ    470 Ω                      │
  1 m          5:100   ┌─────┬──────/\/\/───► (+IN) ┐    ┌──────┴──────┐
Magnetic ───┐  Balun   │     /                      ├───►│   SSM2017   │
  Loop      ├───||─────┤     \ 47.5 kΩ              │    │     LNA     ├──► LNA Out
 (5 turns)  │  Ferr.   │     │                      │    │  RG = 47 Ω  │
            └───||─────┤    GND                     │    │  (~46.6 dB) │
                       │     │                      │    └──────┬──────┘
                       │     / 47.5 kΩ              │           │
                       │     \       470 Ω          │     −15 VDC (Linear PSU)
                       └─────┴──────/\/\/───► (−IN) ┘

         Stage 1 LPF        Stage 2 LPF     AC Coup.
            330 Ω              2.2 kΩ        100 nF
   LNA ────/\/\/───┬──────────/\/\/───┬───────||──────┬───► To MCU ADC
   Out             │                  │               │     (PC0 / PA0 / PA7 / GPIO34)
                  === 3 nF           === 500 pF       │
                   │                  │               /
                  GND                GND              \ 10 kΩ Isolation
                                                      /
                                                      │
                            LP2951CN (1.643 V Bias)   │
                       +5 V ─┬─[IN]       [OUT]───────┴──┬─ (1.643 V)
                                 │  10 µF       22 µF    │
                                ===             ===      / 33 kΩ
                                 │               │       \
                                GND             GND      ├──► FB
                                                         / 100 kΩ
                                                         \
                                                         │
                                                        GND
```

## Stage-by-Stage Design Notes

### 1. Antenna & Balun
- **Antenna:** 1-meter diameter magnetic loop tuned to **60 kHz ± 200 Hz** (5 turns #12 AWG, `78 µH`, resonant with `0.1 µF` + `0.68 µF` series film caps).
- **Balun:** **5:100** (**1:20** turns ratio / **1:400** impedance ratio) ferrite transformer — all 5 turns of the `#12 AWG` primary loop pass through the center of 2 bonded `31 mm × 19 mm × 15 mm` toroids wound with 100 turns of `#30 AWG` magnet wire, matching the low-impedance loop into the balanced differential LNA input and rejecting common-mode electric-field noise. See [Antenna & 5:100 Balun Recipe](#antenna--5100-balun-recipe) below for full build details.

### 2. Differential Input Network & SSM2017 LNA
- **Ground-Return Resistors:** Two **47.5 kΩ** resistors to GND provide the DC base-current return path for the SSM2017 differential NPN input stage without heavily loading the balun secondary.
- **Input Stopper Resistors:** Two **470 Ω** series resistors damp parasitic VHF resonances and provide current limiting.
- **Amplifier:** **SSM2017** low-noise instrumentation / microphone preamplifier powered from a clean **±15 V linear power supply** for high headroom against strong out-of-band AM broadcast and switching-supply interference.
- **Gain Setting ($R_G = 47\ \Omega$):**
  $$G = 1 + \frac{10\,\text{k}\Omega}{47\ \Omega} \approx 213.8 \quad (\mathbf{46.6\text{ dB}})$$

### 3. Two-Stage Passive RC Low-Pass Filter
Attenuates AM broadcast-band signals (530–1700 kHz) and out-of-band noise prior to ADC sampling while keeping insertion loss minimal at 60 kHz:
- **Stage 1:** $330\ \Omega$ + $3\text{ nF}$ ($f_{c1} \approx 160.8\text{ kHz}$)
- **Stage 2:** $2.2\ \text{k}\Omega$ + $500\text{ pF}$ ($f_{c2} \approx 144.7\text{ kHz}$)
- The ~6.7× impedance step ($2.2\ \text{k}\Omega$ vs. $330\ \Omega$) keeps inter-stage loading low.

### 4. AC Coupling & Isolated 1.643 V ADC Bias
- **AC Coupling:** **100 nF** series capacitor blocks SSM2017 output DC offset. Together with the **10 kΩ** bias isolation resistor, this forms a **159 Hz** high-pass corner that strongly rejects 50/60 Hz mains hum while passing 60 kHz unattenuated.
- **Dedicated Quiet Mid-Rail Reference (LP2951CN, +5 V input):**
  - Feedback divider: **33 kΩ** (top) / **100 kΩ** (bottom) with $V_{\text{ref}} \approx 1.235\text{ V}$:
    $$V_{\text{bias}} = 1.235\text{ V} \times \left(1 + \frac{33\,\text{k}\Omega}{100\,\text{k}\Omega}\right) \approx \mathbf{1.643\text{ V}}$$
  - Bypass capacitors: **10 µF** on input, **22 µF** on output.
  - Feeds the ADC node through a **10 kΩ** isolation resistor, centering a 3.3 V 12-bit ADC right near mid-scale (~2039 / 4095 counts) without coupling digital MCU supply noise into the 60 kHz passband.

## Bill of Materials (LNA & Bias Stage)

| Stage | Component | Value / Part | Notes |
| :--- | :--- | :--- | :--- |
| Input | Bias return resistors (×2) | 47.5 kΩ | Differential inputs to GND |
| Input | Series stopper resistors (×2) | 470 Ω | Stability / input protection |
| LNA | Instrumentation amp | SSM2017 | Powered by ±15 VDC linear PSU |
| LNA | Gain resistor ($R_G$) | 47 Ω | ~46.6 dB voltage gain |
| LPF Stage 1 | Series resistor / shunt cap | 330 Ω / 3 nF | $f_c \approx 160.8\text{ kHz}$ |
| LPF Stage 2 | Series resistor / shunt cap | 2.2 kΩ / 500 pF | $f_c \approx 144.7\text{ kHz}$ |
| Coupling | Series DC-blocking cap | 100 nF | $f_{\text{hp}} \approx 159\text{ Hz}$ into 10 kΩ |
| Bias | Micropower LDO | LP2951CN | +5 V input, configured for 1.643 V output |
| Bias | Input / output caps | 10 µF / 22 µF | LDO decoupling & stability |
| Bias | Feedback divider | 33 kΩ / 100 kΩ | Sets $1.235 \times 1.33 = 1.643\text{ V}$ |
| Bias | Isolation resistor | 10 kΩ | Feeds DC bias to ADC input node |

## Receiver ADC Connections

Verified directly against each target's firmware initialization:

| Target Board | Active ADC Input Pin | ADC / Channel | Sample Rate & Trigger |
| :--- | :--- | :--- | :--- |
| STM32F303 Discovery (`disco_f303vc`) | `PC0` | `ADC1_IN6` (single-ended) | 480 kSPS (`TIM3 TRGO`, 72 MHz SYSCLK) |
| STM32F411 Black Pill (`blackpill_f411ce`) | `PA0` | `ADC1_IN0` | 480 kSPS (`TIM2 TRGO`, 96 MHz SYSCLK) |
| STM32F429 Discovery (`disco_f429zi`) | `PA7` | `ADC2_IN7` | 480 kSPS (`TIM2 TRGO`, internal crystal @ 168 MHz SYSCLK) |
| ESP32-WROOM (`esp32dev`) | `GPIO34` | `ADC1_CHANNEL_6` (`ADC_ATTEN_DB_12`) | 200 kSPS (`adc_continuous`, 240 MHz) |

> **STM32F429 Legacy v1 Input (`PA5` / `ADC1_IN5`):** The F429 firmware also retains the original v1 `ADC1_IN5` (`PA5`) path triggered by `TIM3 TRGO` from an external **9.6 MHz** GPSDVFO clock fed into `PD2` (`TIM3_ETR`, `Period = 19` → `480.000 kSPS`), which was used before carrier discovery and Costas loop tracking were implemented. Current builds select `PA7` (`ADC2_IN7` / `TIM2`) by default via `WWVB_SelectSource(1)`.

## Antenna & 5:100 Balun Recipe

Based on the VLF/LF magnetic loop and transformer design methodology from Klaus (*Electronics Unmessed*, [YouTube walkthrough](https://www.youtube.com/watch?v=Sg8Je0r6p_A&t=327s)):

- **Primary Loop:** 1-meter diameter loop wound with **5 turns of #12 AWG building wire**, with all 5 turns passing through the center of the balun toroids.
  - Measured primary inductance: **78 µH**.
- **60 kHz Resonant Tuning Capacitance:**
  - Theoretical resonance at 60 kHz: $C = \frac{1}{(2\pi \cdot 60\,\text{kHz})^2 \cdot 78\,\mu\text{H}} \approx \mathbf{90.2\text{ nF}}$.
  - Implemented using a **0.1 µF** and a **0.68 µF** film capacitor in series across the primary ($\approx 87.2\text{ nF}$ nominal; with stray capacitance, tunes the loop to **60 kHz ± 200 Hz**).
- **Secondary / 5:100 Ferrite Balun (1:20 turns, 1:400 impedance):** **2 bonded ferrite toroids (`31 mm × 19 mm × 15 mm`, stacked height 30 mm)** wound with **100 turns of #30 AWG magnet wire**.
  - Measured secondary inductance: **206 mH** ($X_L \approx 77.7\ \text{k}\Omega$ at 60 kHz, well matched to the `2 × 47.5 kΩ` differential bias network).
  - Inductance factor ($A_L$): $A_L = \frac{206\text{ mH}}{100^2} = \mathbf{20.6\ \mu\text{H/turn}^2}$ (`20,600 nH/turn²` for the bonded pair, or `10,300 nH/turn²` per single toroid).
  - Estimated effective permeability: $\mu_e \approx \mathbf{7{,}010}$ (high-$\mu$ MnZn ferrite, consistent with materials such as Fair-Rite 75/77 or EPCOS/TDK N30/T38).
- **Verification Method:** Sweep-tested using a GPS-disciplined Si5351 VFO as a signal source and an **SDRplay RSPdx-R2** (connected directly to Antenna Port A) to confirm the 60 kHz ± 200 Hz resonance peak and verify daytime reception of Fort Collins WWVB (> 2,600 km away).

## Construction & Bench Notes

- Built intentionally from parts on hand — an obsolete Analog Devices **SSM2017** low-noise bipolar instrumentation amplifier assembled on a RadioShack solderless protoboard with discrete input, 2-stage LPF, and LP2951CN bias networks.
- Despite the modest protoboard build, the front end provides sufficient gain, selectivity, and headroom for all four MCU targets (`STM32F303`, `STM32F411`, `STM32F429`, `ESP32-WROOM`) to acquire and decode Fort Collins WWVB BPSK frames over the air at 2,600 km. Future revisions aim for an optimized PCB LNA and a more compact antenna subsystem.
