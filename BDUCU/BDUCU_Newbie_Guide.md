# Red Bird Racing — BDUCU V1.2 Engineering Design Document & Onboarding Guide

**Standard:** ASD-STE100 (Simplified Technical English)  
**Project:** `GEN6_ELEC` — Battery Disconnect Unit Control Unit (`BDUCU`)  
**PCB Silkscreen Revision:** `RBR_AMS_MASTER_V1.2 | 20/10/2026 | PCB by Jasmine Lee`  
**Companion Presentation:** [RBR_BDUCU_V1.2 — Engineering Design Document](https://docs.google.com/presentation/d/1gawzK3egZzZNMWn1VcFQ7ZpWpuIaHVBGgpAhtuHZ4W8/edit)

---

## 1. Critical Audit Findings (Read Before Bench Testing)

During the `BDUCU.kicad_pcb`, `4_input.kicad_sch`, and `BDUCU.ino` audit, two hardware defects were identified:

1. **Missing `R64–R67` pull-down resistors on `BDUCU.kicad_pcb`:** `4_input.kicad_sch` includes `4.7 kΩ` pull-downs (`R64–R67`) on the `U16` (`LTV-847S`) emitter outputs (`TS_ACT_5`, `SDC_5`, `INPUT2_5V`, `RST`), but those four resistors are **not present on `BDUCU.kicad_pcb`**. Without them, `U12` inputs float when `U16` turns OFF.
2. **Logic polarity inversion on `4_input.kicad_sch`:** `U15` (`40106`) inverts the signal, and `U16` (`LTV-847S`) operates as a non-inverting emitter follower. Therefore, a `+12 V` input drives `0 V` (`LOW`) at the MCU pin, and `0 V` drives `+5 V` (`HIGH`) — the opposite of `BDUCU.ino`'s comments for `SDC` (active-high).

---

## 2. System Overview & Isolation Domains

The BDUCU measures pack and vehicle-side high voltage across a true galvanic isolation barrier, monitors current and temperature, executes the precharge sequence, and drives the Accumulator Isolation Relays (AIRs).

- **Board Dimensions:** `140.05 × 60.05 mm`, 2-layer FR4 (`1.6 mm`, `1 oz` copper), `0.20 mm` min trace/clearance.
- **Parts:** 172 footprints (`116` on `F.Cu`, `56` on `B.Cu`), 6× isolated M4 mounting holes.
- **Three Ground Domains:**
  - `GND1` (`AC−` / `+5VP`): Pack-side HV domain (`U1`, `U3`, `U4` left).
  - `GND2` (`TS−` / `+5VL`): Car-side HV domain (`U2`, `U5`, `U6` left).
  - `GND` (`+5V` / `+12V`): Low-voltage domain (`U7–U17`, `J6`, `J7`, `J10–J13`).

---

## 3. Circuit Behavior, States, and Calculations

### 3.1 HV Galvanically Isolated Voltage Sensing (`hv_iso_analog.kicad_sch`)

Both `AC` (pack side) and `TS` (car side) use **true galvanic isolation** across `U3/U5` (`B0505` 5 V–5 V isolated DC-DC converters) and `U4/U6` (`LOC110` linear optocouplers).

- **HV Divider Chain:** 6× `210 kΩ` in series ($R_{\text{top}} = 1.26\,\text{M}\Omega$) and `10 kΩ` bottom (`R10`, `R14`).
  - Divider ratio: $\frac{10\,\text{k}\Omega}{1260\,\text{k}\Omega + 10\,\text{k}\Omega} = \frac{1}{127}$
  - At `600 V`: $V_{\text{div}} = \frac{600}{127} = 4.7244\,\text{V}$
  - Full-scale (`5.00 V`): $5.00 \times 127 = 635.0\,\text{V}$ (matches `6350L / 1023` in `BDUCU.ino`).
  - Per resistor at `600 V`: $V_R = 99.21\,\text{V}$, $P_R = \frac{99.21^2}{210000} = 46.9\,\text{mW}$.
- **Protection:** `F1`/`F2` fuse HV inputs; `D1`/`D2` (`BZT52B5V1`) clamp divider outputs to `5.1 V`.
- **Linear Optocoupler (`LOC110`) Gain & Filtering:**
  - `R18 = 100 kΩ` (1%) and `R19 = 100 kΩ` (1%) yield unity gain ($G = 1.0\times$).
  - `C8/C9 = 100 nF` (1%) filter cutoff:
    $$f_c = \frac{1}{2\pi \times 100\,\text{k}\Omega \times 100\,\text{nF}} = 15.9\,\text{Hz}$$
- **MCU Pins:** `AC_ISO` → `PC0` (`U7A`), `TS_ISO` → `PC1` (`U7B`).

---

### 3.2 Digital Inputs (`4_input.kicad_sch`)

Four 12 V inputs enter through `J10`: `~TS_ACT` (`R53` 10 kΩ PU, `D10`), `RST_12` (`R54` 10 kΩ PU, `D11`), `SDC_IN` (`R55` 10 kΩ PD, `D9`), and `INPUT2` (`R52` 10 kΩ PD, `D8`).

- **TVS Clamp:** `D8–D11` (`SMF16CA`, 16 V bidirectional).
- **RC Filter (`R56–R59 = 1 kΩ`, `CA2–CA5 = 100 nF`):**
  $$\tau = 1\,\text{k}\Omega \times 100\,\text{nF} = 100\,\mu\text{s} \qquad f_c = \frac{1}{2\pi \times 1000 \times 100\times 10^{-9}} = 1.59\,\text{kHz}$$
- **Logic Stage:** `U15` (`40106`, `+12 V`) inverts; `U16` (`LTV-847S`) operates as a non-inverting emitter follower (common PCB `GND` — **level-shift only, not galvanic isolation**).

| Input Voltage | `U15` Out | `U16` LED / Q | MCU Pin *(with `R64–R67` installed)* |
| :---: | :---: | :---: | :---: |
| `0 V` | `+12 V` | ON / ON | **HIGH (`+5 V`)** |
| `+12 V` | `0 V` | OFF / OFF | **LOW (`0 V`)** |

*Reminder: Install `R64–R67` (`4.7 kΩ` pull-downs) on the PCB and align firmware logic polarity before testing.*

---

### 3.3 Low-Side Relay & Error Outputs (`power_mos.kicad_sch`)

Four active-low drivers control `~AIR−` (`PD1`, `Q1/Q2/D4`), `~AIR+` (`PD4`, `Q3/Q4/D5`), `~PRE` (`PD5`, `Q5/Q6/D6`), and `AMS_ERR_12` (`PD0`, `Q7/Q8/D7`).

- **Hardware Safety Interlock (`J6` pins 1–3):** `SDC_IN` supplies `+12 V` to the relay coils directly. If the shutdown circuit opens, all AIRs drop out regardless of software (**FSC 2026 `EV 6.1`**).

| MCU Pin | `Q1` (`MMBT3906`) | Gate `V_G` | `Q2` (`AO3400A`) | Output |
| :---: | :---: | :---: | :---: | :---: |
| `5 V` (HIGH / Reset) | OFF | `0.119 V` | OFF | **Open (Fail-safe)** |
| `0 V` (LOW) | ON | `≈ 4.8 V` | ON | **Sinks to `GND`** |

- **Calculations:**
  - OFF gate (`R33 = 100 kΩ` to `+12 V`, `R34 = 1 kΩ` to `GND`): $V_G = 12 \times \frac{1}{101} = 0.119\,\text{V}$
  - PNP base current (`MCU = 0 V`): $I_B = \frac{5.0 - 0.7}{1\,\text{k}\Omega} = 4.3\,\text{mA}$
  - Status LED (`D4 + R32 = 1 kΩ`): $I_{\text{LED}} \approx \frac{4.8 - 2.0}{1\,\text{k}\Omega} = 2.8\,\text{mA}$

---

### 3.4 Hall Current & Thermistor Sensing (`hall_isense.kicad_sch`)

| Signal | Buffer | MCU Pin | Notes |
| :--- | :--- | :---: | :--- |
| `HALL_LO` | `U8A` (`LM358`) | `PC2` | `±75 A → 0–5 V` |
| `HALL_HI` | `U8B` (`LM358`) | `PC3` | `±500 A → 0–5 V` (`2.50 V` zero, `200 A/V`) |
| `PRE_R_T` | `U9B` (`LM358`) | `PC4` | `R21 = 10 kΩ` pull-down (NTC divider) |
| `TS−_T` | `U9A` (`LM358`) | `PC5` | `R22 = 10 kΩ` pull-down (NTC divider) |

- **`HALL_HI` formula:** $I = |\text{ADC} - 512| \times \frac{500.0\,\text{A}}{512}$ (`0.977 A/LSB`). Overcurrent trip: `> 260.0 A` for `500 ms`.
- **Op-amp warning:** `LM358` is not rail-to-rail (`V_out,max ≈ 3.5 V` on a `5 V` supply). Replace with pin-compatible `SGM722` in the next revision to measure full positive current swing.

---

### 3.5 Precharge & Shutdown State Machine (`BDUCU.ino`)

`IDLE` → `NEGATIVE_ONLY` (`100 ms` settle) → `PRECHARGE` (`TS_ISO ≥ 95% × AC_ISO` in `< 5000 ms`) → `DRIVE` → `FAULT` (latched until reset/power cycle).

- **Ordered start arming:** `SDC` must be active while `TS_ACT` is inactive before `TS_ACT` transitions active.
- **Welded AIR check (`IDLE`):** Trips `FAULT` if `TS_ISO ≥ 30` raw counts (`≈ 18.6 V`) while relays are open.
- **Voltage window:** `308.0 V` to `369.6 V` (`500 ms` persist).
- **Overcurrent:** `|HALL_HI| > 260.0 A` (`500 ms` persist).

---

### 3.6 Power Stage (`voltage regulator.kicad_sch`)

- **`U17` (`TPS54302`):** `28 V`, `3 A` synchronous buck converter (`L1 = 10 µH`, `C36 = 100 nF` bootstrap).
- **Output voltage (`R68 = 49.9 Ω` + `R69 = 100 kΩ` in series, `R70 = 13.3 kΩ`):**
  $$V_{\text{out}} = 0.596\,\text{V} \times \left(\frac{100.0499\,\text{k}\Omega}{13.3\,\text{k}\Omega} + 1\right) = 5.079\,\text{V} \approx 5.08\,\text{V}$$
- **Output caps (all pre-`F3`):** `C37` (`22 µF`), `C38` (`22 µF`), `C39` (`100 nF`). Fuse `F3` protects the `+5 V` rail.

---

### 3.7 Dual CAN Bus (`can_controller.kicad_sch` ×2)

| Bus | Connector | ICs | Crystal | CS / Pull-Up | INT | Terminator |
| :--- | :---: | :--- | :---: | :--- | :--- | :---: |
| **CAN0** | `J10` | `U10` (`MCP2515`), `U11` (`TJA1050T`) | `Y1` (`20 MHz`) | `PD7` (`R24` `10 kΩ`) | `PD2` (`INT0`) | `R27` (`120 Ω`) |
| **CAN1** | `J11` | `U13` (`MCP2515`), `U14` (`TJA1050T`) | `Y3` (`20 MHz`) | `PD6` (`R48` `10 kΩ`) | `PD3` (`INT1`) | `R51` (`120 Ω`) |

- Unplugged termination: `120 Ω`. Connected to a terminated vehicle bus: `60 Ω`.

---

## 4. Connector Pinouts (Verified from `BDUCU.kicad_pcb`)

- **`J1`–`J4` (HV):** `J1 = TS+` (via `F1`), `J2 = TS−`, `J3 = AC+` (via `F2`), `J4 = AC−`.
- **`J6` (AIR / Precharge):** `1–3 = SDC_IN`, `4 = ~PRE`, `5 = ~AIR+`, `6 = ~AIR−`.
- **`J7` (LV Power):** `1 = +12V`, `2 = GND`.
- **`J10` (Control / CAN0):** `1 = ~TS_ACT`, `2 = GND`, `3 = SDC_IN`, `4 = AMS_ERR_12`, `5 = INPUT2`, `6 = RST_12`, `7 = CAN0_L`, `8 = CAN0_H`.
- **`J11` (CAN1):** `1 = GND`, `2 = +5V`, `3 = CAN1_L`, `4 = CAN1_H`.
- **`J12` (Hall Current):** `1 = HALL_HI`, `2 = HALL_LO`, `3 = +5V`, `4 = GND`.
- **`J13` (Thermistors):** `1 = PRE_R_T`, `2 = TS−_T`, `3 = +5V`, `4 = +5V`.

---

## 5. LV-First Bench Bring-Up Procedure (ASD-STE100)

An Electrical System Officer (ESO) must supervise any high-voltage test (**FSC 2026 `A 5.2.9`**).

1. **Inspect HV isolation barrier and check for shorts (Power OFF).** Confirm open circuit between `GND1`, `GND2`, and LV `GND`. Check `U10`, `U12`, and `U13` for solder bridges.
2. **Apply LV power only (`12.0 V`, `200 mA` limit).** Measure `+5 V` after `F3` (`≈ 5.08 V`), `+5VP` (`U3`), and `+5VL` (`U5`). Verify `D3` illuminates.
3. **Install `R64–R67` (`4.7 kΩ`) and flash `U12`.** Verify `R64–R67` pull-downs on the `U16` emitters. Flash `U12` via `AVR-ISP1` (actual PCB mapping: `PD6 = CAN1_CS`, `PD7 = CAN0_CS`, `PB1 = SDC_5`, `PB2 = TS_ACT_5`).
4. **Verify `4_input` and low-side output drivers.** Drive `~AIR−`, `~AIR+`, `~PRE`, and `AMS_ERR_12`. Verify `D4–D7` illuminate and confirm `SDC_IN` coil interlock on `J6`.
5. **Verify CAN termination and HV sensing at low voltage.** Power OFF: measure `~120 Ω` across `CAN0_H/L` and `CAN1_H/L`. Apply a low DC test voltage (`≤ 30 V`) to `AC+`/`TS+` before connecting the accumulator pack.
