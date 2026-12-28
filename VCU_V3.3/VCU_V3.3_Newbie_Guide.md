# Red Bird Racing — VCU V3.3 Engineering Design Document & Onboarding Guide

**Standard:** ASD-STE100 (Simplified Technical English)  
**Project:** `GEN6_ELEC` — Vehicle Control Unit (`VCU_V3.3`)  
**PCB Revision Silkscreen:** `RBR_VCU_V3.4 | 08/29/2026`  
**Authors:** PCB by Nicholas Chan | Firmware by Carson Cheung  
**Companion Presentation:** [RBR_VCU_V3.3 — Engineering Design & Onboarding Slides](https://docs.google.com/presentation/d/1ZRB82iMac11GV40fMVJSXWTY9RnkNySSwJfAkfAObGQ/edit)

---

## 1. Document Notices

Use the `.kicad_sch` and `.kicad_pcb` files as the source of truth. Note these three legacy file differences:

1. **Folder and silkscreen names:** The project folder is `VCU_V3.3`. The PCB silkscreen text is `RBR_VCU_V3.4 (08/29/2026)`.
2. **Power sheet filename:** The file `LM2575 AMS1117.kicad_sch` contains **`U18` (`TPS54302`)**. It does not contain an `LM2575` or an `AMS1117`.
3. **Outdated BOM file:** `VCU_V3.3.csv` is from May 2026 and lists obsolete components (`LM2575`, `OP07`, `AO3401A`, `330 µH`). Do not use that CSV for assembly or procurement.

---

## 2. System Overview

The Vehicle Control Unit (VCU) controls low-voltage signals, safety sensor inputs, and 12 V loads in the electric race car.

| Subsystem | Qty | Interface / Pins | Primary Function |
| :--- | :---: | :--- | :--- |
| Analog Inputs (`AIN`) | 5 | `ADC6`, `ADC7`, `PC0`, `PC1`, `PC2` | Reads APPS 5V, APPS 3V3, Hall current, and brake pressure *(Brake currently wired to `3V3` due to hysteresis — revise next rev)* |
| Digital Inputs (`DIN`) | 4 | `PD6`, `PC3`, `PC4`, `PC5` | Reads 12 V driver switches (`START`, `TS Activate`, drive mode, auxiliary) |
| Digital Outputs (`DOUT`) | 4 | `PD7`, `PB0`, `PB1`, `PB2` | Switches 12 V high-side loads (FRG, brake light, buzzer, RFE) |
| CAN Buses | 3 | `PD0–PD5` + shared SPI | Separates Motor, AMS, and Debug communication |
| Programming | 1 | `J3` (`AVR-ISP-6`) | Programs `U1` (`ATmega328P-A`) via SPI |

### KiCad Schematic File Map

| File | Sheet Path | Actual Contents |
| :--- | :--- | :--- |
| `VCU_V3.3.kicad_sch` | `/` | `U1` (`ATmega328P-A`), `Y1` (16 MHz), `J3` (`AVR-ISP-6`), `SW1`, `H1–H4` *(isolated on PCB; no net)* |
| `LM2575 AMS1117.kicad_sch` | `/Power Sector/` | `U18` (`TPS54302`) synchronous 5 V buck, `L2` (10 µH), `F3` fuse |
| `chad.kicad_sch` | `/Accelerator/` | `APPS 5V` & `APPS 3V3` conditioning (`U17` `SGM722`) |
| `AIN.kicad_sch` (×2) | `/Analog Input/`, `/Analog Input1/` | `U13`, `U16` (`SGM722`) unity-gain buffers for Brake and Hall current |
| `SRU.kicad_sch` | `/Digital Input/` | RC filter, `U10` (`40106`), `U11` (`ELQ3H7` / `LTV-847S`) |
| `PDU_P4.kicad_sch`, `PDU_P.kicad_sch` (×4) | `/PDU_P4_1/PDU_1..4/` | `U12` (`LTV-847S`), `Q1/3/5/7` (`MMBT3904`), `Q2/4/6/8` (`BSC030P03NS3`), `D2–D5` |
| `MCP2515+ TJA1051.kicad_sch` (×3) | `/CAN BUS_1..3/` | `U8/U9`, `U4/U5`, `U14/U15`, 20 MHz crystals, 47 kΩ CS pull-ups, 120 Ω terminators |
| `VCU_connector.kicad_sch` | `/Connectors/` | `J1` (24-pin power/PDU/DIN), `J2` (24-pin APPS/AIN/CAN) |

---

## 3. Circuit Behavior, States, and Calculations

### 3.1 Digital Input (`DIN_1`–`DIN_4`) — `SRU.kicad_sch`

Each digital input accepts a 12 V active-high switch signal (such as `START` and `TS Activate`). The circuit uses three stages:

1. **Stage 1 (RC Filter & Pull-Down):** `1 kΩ` series (`R33–R35, R40`), `10 kΩ` pull-down (`R36–R39`), and `100 nF` capacitor (`CA1–CA4`).
2. **Stage 2 (Schmitt Trigger):** `U10` (`40106`, supplied with `+12 V`) removes slow edges and switch bounce through hysteresis.
3. **Stage 3 (Optocoupler Level-Shift):** `U11` (`ELQ3H7` / `LTV-847S` compatible) level-shifts 12 V inputs to 5 V and protects MCU I/O pins from transients. Both sides share the same PCB `GND` net, so this stage is **not galvanically isolated**. `R45–R48` (`4.7 kΩ`) pull the MCU lines to `+5 V`.

#### Logic State Table

| Input (`DIN_x`) | `U10` (`40106`) Output | `U11` Opto LED / Transistor | MCU Pin (`DIN5V_x`) | Logic Level |
| :---: | :---: | :---: | :---: | :---: |
| `0 V` (Open / Low) | `+12 V` (HIGH) | LED ON / Transistor ON | `≈ 0.2 V` | **LOW** |
| `+12 V` (Active) | `0 V` (LOW) | LED OFF / Transistor OFF | `+5.0 V` | **HIGH** |

*Double inversion in `U10` and `U11` cancels out. A `12 V` input produces a `HIGH` state at the MCU.*

#### Calculations

- **Steady-state node voltage (12 V applied):**
  $$V_{\text{node}} = 12\,\text{V} \times \frac{10\,\text{k}\Omega}{1\,\text{k}\Omega + 10\,\text{k}\Omega} = 10.91\,\text{V}$$
- **RC charge time constant & cutoff frequency:**
  $$R_{\text{eq}} = 1\,\text{k}\Omega \parallel 10\,\text{k}\Omega = 909\,\Omega$$
  $$\tau_{\text{on}} = 909\,\Omega \times 100\,\text{nF} = 90.9\,\mu\text{s} \qquad \tau_{\text{off}} = 10\,\text{k}\Omega \times 100\,\text{nF} = 1.0\,\text{ms}$$
  $$f_c = \frac{1}{2\pi R_{\text{eq}} C} = \frac{1}{2\pi \times 909 \times 100 \times 10^{-9}} = 1.75\,\text{kHz}$$
- **Optocoupler currents (nominal):**
  $$I_F = \frac{12\,\text{V} - 1.2\,\text{V}}{1\,\text{k}\Omega} = 10.8\,\text{mA} \qquad I_C = \frac{5.0\,\text{V} - 0.2\,\text{V}}{4.7\,\text{k}\Omega} = 1.02\,\text{mA}$$

---

### 3.2 Digital Output (`DOUT` / `PDU_1`–`PDU_4`) — `PDU_P4.kicad_sch` + `PDU_P.kicad_sch`

Each channel switches `+12 V` on the **high side** to a chassis-grounded load (FRG, brake light, buzzer, RFE). High-side switching prevents unintended load activation if a wire shorts to the chassis.

Signal path: `MCU OUT_x` (`R49–R52` `4.7 kΩ` pull-downs to `GND`) → `1 kΩ (R53–R56)` → `U12` (`LTV-847S`, common PCB `GND`) → `1 kΩ` → `Q1/3/5/7` (`MMBT3904` NPN) → `Q2/4/6/8` (`BSC030P03NS3` P-MOSFET) → `J1` (2 parallel pins) + status LED (`D2–D5`).

*Note: `R49–R52` (`4.7 kΩ`) pull `OUT_1..4` to `GND` on the MCU side so `U12` stays OFF during reset. Because both sides of `U12` share PCB `GND`, it provides voltage level-shifting and signal-path protection, not galvanic isolation.*

#### Logic State Table

| MCU `OUT_x` | `U12` Opto | `Q1` (`MMBT3904`) | P-MOS Gate `V_GS` | `PDU_x` Output | LED (`D2–D5`) |
| :---: | :---: | :---: | :---: | :---: | :---: |
| `0 V` (LOW / Reset) | OFF | OFF | `≈ -0.12 V` (`R7` 1 kΩ PU, `R8` 100 kΩ PD) | **OFF** *(Fail-safe)* | OFF |
| `5 V` (HIGH) | ON | ON | `≈ -11.7 V` | **`+12 V` ON** | ON |

#### Calculations

- **Optocoupler LED current (`OUT_x = 5 V`):**
  $$I_F = \frac{5.0\,\text{V} - 1.2\,\text{V}}{1\,\text{k}\Omega} = 3.8\,\text{mA}$$
- **OFF-state gate voltage (`Q1` OFF, `R7 = 1 kΩ` to `+12 V`, `R8 = 100 kΩ` to `GND`):**
  $$V_G = 12\,\text{V} \times \frac{100\,\text{k}\Omega}{1\,\text{k}\Omega + 100\,\text{k}\Omega} = 11.88\,\text{V} \implies V_{GS} = -0.12\,\text{V} \text{ (OFF)}$$
- **ON-state gate voltage (`Q1` ON):**
  $$V_G \approx V_{CE(\text{sat})} \approx 0.3\,\text{V} \implies V_{GS} = 0.3\,\text{V} - 12\,\text{V} = -11.7\,\text{V}$$
- **Conduction power loss (`BSC030P03NS3`, $R_{DS(\text{on})} \approx 3\,\text{m}\Omega$):**
  $$P_{\text{loss}}(5\,\text{A}) = (5\,\text{A})^2 \times 0.003\,\Omega = 0.075\,\text{W}$$
- **Status LED current (`D2 + R6 = 1 kΩ`, $V_{\text{LED}} \approx 2.0\,\text{V}$, `Q1` ON):**
  $$I_{\text{LED}} = \frac{12\,\text{V} - 2.0\,\text{V} - 0.3\,\text{V}}{1\,\text{k}\Omega} = 9.7\,\text{mA}$$

---

### 3.3 Analog Input (`AIN`) — `AIN.kicad_sch` (×2)

The analog buffer sheets condition three sensor signals before the `ATmega328P-A` ADC:

| Sensor Signal | Op-Amp Channel | MCU Pin | Gain |
| :--- | :--- | :---: | :---: |
| `BRAKE_AIN` | `U13A` (`SGM722`, pins 1–3) | `PC0` *(see note)* | `1.0×` |
| `CURRENT_HI` | `U16A` (`SGM722`, pins 1–3) | `PC1` | `1.0×` |
| `CURRENT_LO` | `U16B` (`SGM722`, pins 5–7) | `PC2` | `1.0×` |

*(Channel `U13B`, pins 5–7, is the unused spare op-amp.)*

> **Revision Note (`BRAKE_AIN`):** The brake pressure sensor is currently wired into the **`3V3` (`U17A`)** channel due to hysteresis. Update this routing in the next hardware revision so `BRAKE_AIN` uses its dedicated `PC0` buffer channel cleanly.

#### Behavior and Calculations

- **Why buffer?** Long harness wires add source impedance. A unity-gain `SGM722` rail-to-rail buffer provides high input impedance and low output impedance to charge the ADC sample-and-hold capacitor (`~14 pF`) cleanly.
- **Noise filtering:** `100 nF` capacitors on each buffer input and output suppress high-frequency noise.
- **Transfer function:** $V_{\text{out}} = V_{\text{in}}$ (range `0 V` to `5.0 V`).
- **10-bit ADC resolution ($V_{\text{ref}} = 5.0\,\text{V}$):**
  $$\Delta V = \frac{5.0\,\text{V}}{1024} = 4.88\,\text{mV/LSB} \qquad \text{Code} = \left\lfloor \frac{V_{\text{in}}}{5.0\,\text{V}} \times 1024 \right\rfloor$$

---

### 3.4 APPS 5V & 3V3 — FSC 2026 Rules Compliance & Calculations (`chad.kicad_sch`)

#### Formula Student China (FSC) 2026 Rules Citations

- **Rule `T 12.9.5` (Independent Sensors):** The vehicle must use at least two independent Accelerator Pedal Position Sensors (APPS). Independent means separate power wires and separate signal wires.
- **Rule `T 12.9.6` (Non-Intersecting Transfer Functions):** Analog APPS channels must have **different, non-intersecting transfer functions**. If the two signal wires short together, only `0%` pedal travel can be plausible.
- **Rule `T 12.9.7`–`T 12.9.9` (Plausibility & Shutdown):** APPS signals are System Critical Signals (SCS). If pedal travel differs by more than **`10%`**, or an SCS fault persists for more than **`100 ms`**, the system must cut motor power completely.
- **Rule `T 12.10.2` (Single-Point Faults):** A single-point failure must enter a safe state:
  - **(a)** Open circuit or **short to ground** (`GND`).
  - **(b)** **Short to power rail** (`+5 V`).
  - **(c)** Out-of-range value (mechanically impossible angle).

#### Why `AMS1117` Was Removed

Earlier revisions included an `AMS1117-3.3` linear regulator. That regulator supplied **only** the `APPS 3V3` reference rail. Because no other circuit required `3.3 V`, VCU V3.3 removed `AMS1117` and uses a **resistor voltage divider (`R76 = 2 kΩ`, `R77 = 330 Ω`) directly from `+5 V`**. This change removes one IC and its bulk capacitors while maintaining fault-window detection and non-intersecting transfer curves.

#### `APPS 5V` Channel (`U17B` `SGM722` → `ADC6`, 10 kΩ Linear Potentiometer)

- **Bias network:** `R70 = 680 Ω` (to `+5 V`), `R75 = 680 Ω` (to `GND`), `C44 = 100 nF`, `C46 = 100 nF`. Total resistance: $R_{\text{tot}} = 680 + 10000 + 680 = 11.36\,\text{k}\Omega$.
- **Gain:** Unity-gain follower ($G = 1.0\times$).
- **Full-pot operating range (10 kΩ linear pot):**
  $$V_{\min} = 5.0\,\text{V} \times \frac{680}{11360} = 0.299\,\text{V} \qquad V_{\max} = 5.0\,\text{V} \times \frac{10680}{11360} = 4.701\,\text{V}$$
- **Fault behavior:**
  - Short to `GND`: `0.00 V` → outside valid band → **FAULT**.
  - Short to `+5 V`: `5.00 V` → outside valid band → **FAULT**.
  - Open `APPS_5VIN` wire → pulled to `0.00 V` (**FAULT**); open `APPS_5VGND` wire → pulled to `5.00 V` (**FAULT**).
  - Open `APPS_5VOUT` (wiper) wire → `U17B` `+` input floats (only `C44 = 100 nF` to `GND`; add a high-value pull-down resistor in a future revision if deterministic open-wiper detection is required).

#### `APPS 3V3` Channel (`U17A` `SGM722` → `ADC7`, 10 kΩ Linear Potentiometer)

- **Divider bias network:** `R76 = 2 kΩ` (to `+5 V`), `R77 = 330 Ω` (to `GND`), `C39 = 100 nF`, `C41 = 100 nF`. Total resistance: $R_{\text{tot}} = 2000 + 10000 + 330 = 12.33\,\text{k}\Omega$.
- **Full-pot wiper voltage (10 kΩ linear pot):**
  $$V_{w,\min} = 5.0\,\text{V} \times \frac{330}{12330} = 0.134\,\text{V} \qquad V_{w,\max} = 5.0\,\text{V} \times \frac{10330}{12330} = 4.189\,\text{V}$$
- **Non-inverting gain (`R79 = 1 kΩ`, `R78 = 330 Ω`):**
  $$G = 1 + \frac{R_{79}}{R_{78}} = 1 + \frac{1000\,\Omega}{330\,\Omega} = 4.030\times$$
- **Conditioned output behavior:**
  - At `0%` pot rotation: $V_{\text{out}} = 0.134\,\text{V} \times 4.030 = 0.539\,\text{V}$ (`> 0.299 V` on `APPS 5V`).
  - `U17A` saturates at `+5.0 V` when $V_{\text{wiper}} > 1.241\,\text{V}$ (**`27.3%` of full pot rotation**, matching a typical mechanical pedal stroke on a ~300° potentiometer).
  - Because `APPS 3V3` output starts higher and climbs `~3.7×` faster than `APPS 5V`, the two transfer functions **do not intersect** (`T 12.9.6`).
- **Open-wire note:** `R76` and `R77` are only connected through the external potentiometer. Opening `APPS_3VIN` pulls the wiper to `0 V`; opening `APPS_3VGND` pulls it to `+5 V`; opening `APPS_3VOUT` leaves `U17A` `+` input floating (`C39 = 100 nF` only).

*(Note: `U17` is an `SGM722` dual 5 V rail-to-rail op-amp. It replaces the legacy `OP07`, which could not swing to the rails on a single 5 V supply. **Revision Note:** The brake pressure sensor is currently wired into this `3V3` (`U17A`) channel due to hysteresis — update routing in the next hardware revision.)*

---

### 3.5 Power Stage (`U18` = `TPS54302`) — `LM2575 AMS1117.kicad_sch`

`U18` (`TPS54302`) is a 28 V, 3 A synchronous buck converter that converts `+12 V` to `+5 V`.

- **Output voltage calculation (`R80 = 49.9 Ω` in series with `R81 = 100 kΩ`, `R82 = 13.3 kΩ`, $V_{\text{ref}} = 0.596\,\text{V}$):**
  $$V_{\text{out}} = 0.596\,\text{V} \times \left(\frac{100.0499\,\text{k}\Omega}{13.3\,\text{k}\Omega} + 1\right) = 5.079\,\text{V} \approx 5.08\,\text{V}$$
  Setting `5.08 V` offsets small voltage drops in the external sensor harness.
- **Efficiency comparison (1 A load from 12 V):**
  - Linear regulator (`AMS1117`): $P_{\text{loss}} = (12 - 5) \times 1 = 7.0\,\text{W}$ (42% efficiency).
  - Synchronous buck (`TPS54302`, ~90% efficiency): $P_{\text{loss}} < 0.6\,\text{W}$.
- **Supporting parts:**
  - `L2 = 10 µH` (replaces legacy `330 µH` `SLF12575`).
  - `R80 = 49.9 Ω` loop-gain test resistor.
  - Input caps: `C40` (`47 µF`), `C42` (`10 µF`), `C45` (`100 nF`).
  - Output caps (all on `/Power Sector/vout`, before `F3`): `C48` (`22 µF`), `C49` (`22 µF`), `C50` (`100 nF`).
  - Bootstrap cap: `C47` (`100 nF`).
  - Output fuse: `F3` protects the `+5 V` rail from external shorts on `J2`.

---

### 3.6 MCU Core (`U1` = `ATmega328P-A`) — `VCU_V3.3.kicad_sch`

- **5 V native logic:** Matches `MCP2515`, `TJA1051T`, and `APPS 5V` directly. No level shifters are required.
- **Clock:** `Y1` (`16 MHz`) with `C5 = C6 = 20 pF` and `R3 = 10 MΩ`.
- **UART removed:** `PD0–PD5` are dedicated to CAN chip-select (`CS`) and interrupt (`INT`) lines.
- **Reset & ISP:** `SW1` resets the MCU (`R4 = 4.7 kΩ` pull-up). `J3` is an `AVR-ISP-6` header sharing `MOSI/MISO/SCK` (`PB3–PB5`).

| `U1` Pin | Port | Net | Function |
| :---: | :---: | :--- | :--- |
| 1 | `PD3` (`INT1`) | `AMS_INT` | CAN 2 (AMS) interrupt |
| 2 | `PD4` | `Debug_INT` | CAN 3 (Debug) interrupt |
| 9 | `PD5` | `CS_Debug_CAN` | CAN 3 Chip Select |
| 10 | `PD6` | `DIN5V_1` | Digital Input 1 |
| 11–14 | `PD7, PB0–PB2` | `OUT_1..4` | PDU Channels 1–4 control |
| 15–17 | `PB3–PB5` | `MOSI, MISO, SCK` | Shared SPI bus + `J3` ISP |
| 19, 22 | `ADC6, ADC7` | `APPS_5V, APPS_3V3` | Conditioned APPS inputs |
| 23–25 | `PC0–PC2` | `BRAKE_AIN_MCU`, `CURRENT_HI/LO_MCU` | Buffered analog inputs |
| 26–28 | `PC3–PC5` | `DIN5V_2..4` | Digital Inputs 2–4 (`DIN_4` was `IGN_12V`) |
| 29 | `PC6` | `RESET` | Active-low reset |
| 30–31 | `PD0–PD1` | `CS_Motor_CAN, CS_AMS_CAN` | CAN 1 & CAN 2 Chip Select |
| 32 | `PD2` (`INT0`) | `Motor_INT` | CAN 1 (Motor) interrupt |

---

### 3.7 Triple Independent CAN Bus — `MCP2515+ TJA1051.kicad_sch` (×3)

| Bus | Role | ICs | Crystal | CS / Pull-Up | INT | Terminator |
| :--- | :--- | :--- | :---: | :--- | :--- | :---: |
| **CAN 1** | Motor / Inverter | `U8` / `U9` | `Y3` (20 MHz) | `PD0` / `R84` (47 kΩ) | `PD2` (`INT0`) | `R32` (120 Ω) |
| **CAN 2** | AMS / Battery | `U4` / `U5` | `Y2` (20 MHz) | `PD1` / `R83` (47 kΩ) | `PD3` (`INT1`) | `R23` (120 Ω) |
| **CAN 3** | Debug / Telemetry | `U14` / `U15` | `Y4` (20 MHz) | `PD5` / `R85` (47 kΩ) | `PD4` | `R73` (120 Ω) |

- **Fault isolation:** A short on the Debug bus does not stop Motor or AMS messages.
- **47 kΩ CS pull-ups (`R83–R85`):** Keep all `MCP2515` devices deselected when MCU pins float during reset or ISP flashing.
- **Termination calculation:**
  - Unplugged board across `CANx+` / `CANx-`: $R = 120\,\Omega$.
  - Connected to a terminated vehicle bus: $R_{\text{bus}} = 120\,\Omega \parallel 120\,\Omega = 60\,\Omega$.

---

## 4. Connector Pinouts (Verified on `VCU_V3.3.kicad_pcb`)

### `J1` — Power, PDU Outputs & Digital Inputs (HD241, 24-pin)

| Row A (1–8) | Row B (9–16) | Row C (17–24) |
| :--- | :--- | :--- |
| 1: `+12V` | 9: `+12V` | 17: `+12V` |
| 2: `+12V` | 10: `+12V` | 18: `+12V` |
| 3: `PDU_1` | 11: `PDU_1` | 19: `DIN_1` |
| 4: `PDU_2` | 12: `PDU_2` | 20: `DIN_2` |
| 5: `PDU_3` | 13: `PDU_3` | 21: `DIN_3` |
| 6: `PDU_4` | 14: `PDU_4` | 22: `DIN_4` |
| 7: `GND` | 15: `GND` | 23: `GND` |
| 8: `GND` | 16: `GND` | 24: `GND` |

### `J2` — APPS, Analog Sensors & Triple CAN (HD241, 24-pin)

| Row A (1–8) | Row B (9–16) | Row C (17–24) |
| :--- | :--- | :--- |
| 1: `APPS_5VIN` | 9: `APPS_5VOUT` | 17: `APPS_5VGND` |
| 2: `APPS_3VIN` | 10: `APPS_3VOUT` | 18: `APPS_3VGND` |
| 3: `+5V` | 11: `BRAKE_AIN` | 19: `GND` |
| 4: `+5V` | 12: `CURRENT_HI` | 20: `GND` |
| 5: `+5V` | 13: `CURRENT_LO` | 21: `GND` |
| 6: `CAN1+` | 14: `CAN2+` | 22: `CAN3+` |
| 7: `CAN1-` | 15: `CAN2-` | 23: `CAN3-` |
| 8: `GND` | 16: `GND` | 24: `GND` |

### `J3` — `AVR-ISP-6`

| Pin | Net | Note |
| :---: | :--- | :--- |
| 1 | `MISO` | Square pad (Pin 1) |
| 2 | `+5V` | Supply rail |
| 3 | `SCK` | SPI clock |
| 4 | `MOSI` | SPI data out |
| 5 | `RESET` | Active-low reset |
| 6 | `GND` | Ground |

---

## 5. Bench Bring-Up Procedure (ASD-STE100)

Do not connect a newly assembled PCB directly to the vehicle harness. Complete these steps in order:

1. **Inspect and check for shorts (Power OFF).** Check all fine-pitch pins on `U1`, `U4`, `U8`, and `U14` for solder bridges. Measure resistance between `+12V` and `GND`, and between `+5V` and `GND`. Confirm that no short circuit exists.
2. **Apply current-limited power.** Set the bench supply to `12.0 V` and `200 mA` limit. Connect `+12V` to `J1` pin 1 and `GND` to `J1` pin 7. Measure `+5V` after fuse `F3`. Verify that the voltage is approximately `5.08 V`.
3. **Program the MCU through `J3`.** Connect the AVR-ISP programmer. Align Pin 1 (`MISO`, square pad). Set fuses for the external `16 MHz` crystal (`Y1`). Flash the VCU firmware.
4. **Verify `PDU_1..4` and `DIN_1..4`.** Command each `OUT_x` line HIGH. Verify that `D2–D5` illuminate and `J1` outputs `+12 V`. Apply `+12 V` to `DIN_1..4` one at a time. Verify that the MCU reads `HIGH`.
5. **Verify CAN termination and APPS channels.** Turn power OFF. Measure approximately `120 Ω` across `CAN1+`/`CAN1-`, `CAN2+`/`CAN2-`, and `CAN3+`/`CAN3-` on `J2`. Turn power ON and test `APPS 5V` and `APPS 3V3` with a potentiometer. Confirm smooth ADC readings and fault detection for open, short-to-GND, and short-to-5V conditions.
