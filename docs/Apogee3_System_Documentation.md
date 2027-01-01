# Apogee3 Rocket Avionics & Launch Control — System Manual & Architecture Report

**Hardware Revision:** `Apogee3_Elec` (KiCad 10.0)  
**Boards Covered:**
1. **`Apogee_FC_Mainboard`** — Flight Computer (`2-layer`, `54 mm Ø` circle, double-sided assembly)
2. **`Apogee3_FC_Powerboard`** — Rocket Power Supply & Recovery Stage (`2-layer`, `54 mm Ø` circle, single-sided)
3. **`Apogee_Ground_Station`** — Laptop-Powered Ground Control & Telemetry Receiver (`2-layer`, `81.19 × 35.14 mm`, `27` parts)
4. **`Apogee3_Launchpad`** — Remote Pad Controller & Status Light Rail (`2-layer`, `90.96 × 52.18 mm`)

---

## 1. System Architecture & Board Interdependencies

The Apogee3 system consists of an **Airborne Flight Stack** inside the rocket and a **Ground & Pad Segment** on the field, coordinated over a shared **433 MHz LoRa (`SX1278` / `Ra-02`)** radio link:

- **Airborne Flight Stack:** `Apogee_FC_Mainboard` and `Apogee3_FC_Powerboard` bolt coaxially via four `M3` standoffs (`H1`–`H4`) and mate electrically through **`J5`** (`2×5` stacking header). The Powerboard has **no microcontroller**—it supplies regulated `+5V` and scaled `/VBAT_ADC` to the Mainboard while relying on the Mainboard's `STM32F405RGT6` for control signals (`/BUZZ`, `/PYRO_ARM`, `/PYRO_FIRE`).
- **Ground & Pad Segment:** `Apogee_Ground_Station` runs directly off **laptop USB-C power** (no battery required) and bridges the operator's serial console (`115200` baud) to both `Apogee3_Launchpad` (commands/ACKs) and `Apogee_FC_Mainboard` (live 5 Hz flight telemetry).

```mermaid
flowchart LR
    PC["Operator Laptop (Serial Console & USB-C Power)"] <-->|"USB-C (CH340C 115200 baud)"| GS["Ground Station (ESP32-WROOM-32UE)"]

    subgraph Pad ["Launch Pad System"]
        LP["Launch Pad Board (ESP32-WROOM-32UE)"] -->|"J5 (IO13/IO4/IO33)"| LEDS["Indicator LED Rail (Red / Yellow / Green)"]
        LP -->|"IO27 (Q7)"| LP_BZ["Pad Buzzer (BZ1)"]
        LP -->|"J4 (SW1 + Q4 + Q6)"| PAD_OUT["Pad Output Stage (Isolated Battery J3)"]
    end

    subgraph Rocket ["Airborne Rocket Stack (54 mm Tube)"]
        PB["Powerboard (TPS54302 + Dual-Stage FETs)"] -->|"+5V, VBAT_ADC via J5"| FC["Mainboard (STM32F405RGT6)"]
        FC -->|"/BUZZ, /PYRO_ARM, /PYRO_FIRE via J5"| PB
        FC <-->|"I2C1 / USART2 / SPI2 / SPI3"| SENS["BMP390 + MPU9250 + GY-271 + NEO-M8N + W25Q128 + MicroSD"]
        PB -->|"J4 (SW1 + Q2 + Q4)"| REC_OUT["Recovery Stage (Isolated Battery J2)"]
        FC <-->|"USB-C (DFU / CSV Dump)"| PC_POST["Post-Flight PC Extraction"]
    end

    GS <-->|"433 MHz LoRa (Commands & ACKs)"| LP
    FC -->|"433 MHz LoRa (5 Hz Telemetry)"| GS
```

### Interdependency Matrix

| Board | Depends On | Provides To Others | Works Standalone? |
| :--- | :--- | :--- | :--- |
| **`Apogee_FC_Mainboard`** | `Powerboard` for battery `+5V` (in flight) & `/VBAT_ADC` | Drives `/BUZZ`, `/PYRO_ARM`, `/PYRO_FIRE` on `Powerboard`; broadcasts 433 MHz telemetry to `GroundStation` | **Yes on bench via USB-C** (`+5V_USB` feeds `3.3 V` rail via `D2`) |
| **`Apogee3_FC_Powerboard`** | `Mainboard` for all logic signals (`PB0`, `PB1`, `PC4`) & `PA0` ADC reading | Supplies `+5V` (`TPS54302`, up to 3 A) & `/VBAT_ADC` to `Mainboard`; hosts isolated recovery power stage | **No** (passive analog/MOSFET board; has no MCU) |
| **`Apogee_Ground_Station`** | Laptop USB-C (`5 V` + Serial), `Mainboard` (telemetry), `Launchpad` (ACKs) | Sends `PING`, `IDLE`, `LOAD`, `COUNTDOWN`, `ABORT` over LoRa to `Launchpad`; streams CSV telemetry to laptop | **Yes** (always USB-C laptop-powered) |
| **`Apogee3_Launchpad`** | `GroundStation` for state & countdown commands over LoRa | Drives `J5` LED rail (Yellow/Red/Green), `BZ1` buzzer, and `J4` pad output; sends LoRa ACKs/status to `GroundStation` | **Partial** (boots to `LP_IDLE` blinking Yellow, waits for GS commands) |

### End-to-End Mission Sequence

```mermaid
sequenceDiagram
    participant Op as Operator Laptop
    participant GS as Ground Station
    participant LP as Launch Pad
    participant FC as Flight Computer (Mainboard + Powerboard)

    Note over LP: Boots in LP_IDLE (Blinks Yellow)
    Op->>GS: LOAD
    GS->>LP: CMD_SET_LOAD (433 MHz)
    LP-->>GS: ACK (State = LP_LOADED, Blinks Red)
    Note over FC: Powered via Powerboard XT30, logging sensors in FC_PAD_IDLE
    FC-->>GS: 5 Hz Telemetry (Pad Alt = 0 m, Sensors OK)
    Op->>GS: COUNTDOWN 10 + CONFIRM
    GS->>LP: CMD_COUNTDOWN (10 s)
    Note over LP: Alternates Red / Yellow every 1 s + Buzzer tick
    LP-->>GS: 1 Hz Status (cd = 9..0)
    Note over LP: 1 s after cd = 0 -> LP_LAUNCHED (Green ON)
    Note over FC: Liftoff detected -> FC_BOOST -> FC_COAST (tracks maxAltM)
    FC-->>GS: Live Alt, Peak Alt, Accel, Gyro, GPS, VBAT
    Note over FC: (maxAltM - alt) >= 5.0 m -> FC_APOGEE_DETECTED -> FC_DESCENT -> FC_LANDED
    Op->>FC: Post-flight USB-C "DUMP" -> CSV extracted from W25Q128
```

---

## 2. How to Use & Safety Precautions (Switch Order & Field Procedure)

### Master Switch & Jumper Reference

| Board & Switch | Positions / States | Visual Indicator | When to Change It |
| :--- | :--- | :--- | :--- |
| **`Mainboard SW2`** (`CAS-120A1` slide, `BOOT0`) | **Toward `GND`** = Normal Flight Firmware<br>**Toward `+3V3`** = USB-C DFU Bootloader | None (check slide position) | Keep on **`+3V3` ONLY** when flashing STM32 firmware over USB-C; **always return to `GND`** and press `SW1` before flight. |
| **`Mainboard SW1`** (Pushbutton, `NRST`) | Momentary press = Hardware Reset | Buzzer boot chirp (`2×` short = sensors OK) | Press after toggling `SW2` to enter DFU mode or restart flight firmware. |
| **`Powerboard SW1`** (`1×3` SPDT, `SAFE` / `LAUNCH`) | **`SAFE_MODE` (Pins 2–3):** `J2` battery physically disconnected from `Q2`/`J4`<br>**`LAUNCH_MODE` (Pins 2–1):** Connects `J2` battery to `Q2` | **`D5` Green LED ON** = SAFE<br>**`D4` Red LED ON** = ARMED/LAUNCH | Keep in **`SAFE_MODE` (Green)** during all bench work, assembly, and recovery. Switch to **`LAUNCH_MODE` (Red)** **only on the pad** right before clearing the range. |
| **`Launchpad SW1`** (2-pin terminal, external key/toggle switch) | **OPEN:** `J3` pad battery physically cut off from `Q4`/`Q6`/`J4`<br>**CLOSED:** Arms pad high-current stage | External switch state (and `LP_LOADED` Red LED via GS) | Keep **OPEN** while connecting leads or placing the rocket on the pad. Close **last**, just before retreating to Ground Station. |

---

### Step-by-Step Operating Procedure ("What Switch Goes On When")

#### Phase A — Bench Flashing & Pre-Flight Sensor Check (Everything SAFE)
1. **Verify Mechanical Safety First:** Confirm **`Powerboard SW1` is in `SAFE_MODE` (`D5` Green)** and **`Launchpad SW1` is OPEN** (no batteries connected to `J2` or `J3`).
2. **Flash `Mainboard`:** Slide `SW2` (`BOOT0`) toward `+3V3`, tap `SW1` (`NRST`), upload via USB-C DFU (`pio run -d mainboard -t upload`), then slide `SW2` **back toward `GND`** and tap `SW1` again.
3. **Flash `GroundStation` & `Launchpad`:** Plug each into your laptop over USB-C and upload (`CH340C` auto-resets via `DTR`/`RTS`).
4. **Bench Telemetry Check:** Attach **433 MHz antennas to all three `SX1278` modules** before powering them on. Open `Mainboard` over USB-C (`115200` baud) and send `INFO` (verify all sensor/SD/Flash flags are healthy, then send `ERASE` if clearing old `W25Q128` flight data). Insert a FAT32-formatted MicroSD card into `J8`.

#### Phase B — Field Setup & Safe Arming Order (Power First, Arm Last)
1. **Start Ground Station:** Plug `Apogee_Ground_Station` into your laptop USB-C port (`D5` `+3V3` LED turns ON) and open serial monitor at `115200` baud.
2. **Power Launch Pad (Unarmed):** With **`Launchpad SW1` OPEN**, plug in the Launch Pad's main logic battery (`J1`). Confirm Launch Pad blinks **Yellow (`LP_IDLE`)** and responds to `PING` from the Ground Station.
3. **Power Rocket Flight Computer (Safe Mode):** With **`Powerboard SW1` in `SAFE_MODE`**, connect the Powerboard's main avionics battery (`J1`). Confirm:
   - Powerboard **`D5` Green LED** is ON (`SAFE_MODE`).
   - Mainboard chirps **2 short beeps** (all core sensors + LoRa healthy).
   - Ground Station receives 5 Hz `FC` telemetry showing `st=PAD_IDLE`, normal `vbat`, and clean altitude/IMU/GPS values.
4. **Load Rocket & Connect Outputs:** Seat the rocket on the rail and wire `J4` terminals while **both `Powerboard SW1` (`SAFE_MODE`) and `Launchpad SW1` (OPEN)** are mechanically safe.
5. **Final Mechanical Arming (On Pad, Just Before Clearing):**
   - Switch **`Powerboard SW1`** from `SAFE_MODE` → **`LAUNCH_MODE`** (verify **`D4` Red LED** turns ON and `D5` Green turns OFF; Ground Station still shows `st=PAD_IDLE`).
   - Close **`Launchpad SW1`** (external safety key/switch), then clear all personnel to the Ground Station safe perimeter.

#### Phase C — Launch Sequence (From Ground Station Serial Console)
1. Send **`LOAD`** → Launch Pad enters `LP_LOADED` and blinks **Red**.
2. Send **`COUNTDOWN 10`** (or `1..120 s`), verify everything is clear, then send **`CONFIRM`** within `10 s`.
3. Launch Pad alternates **Red & Yellow every `1 s`** with buzzer chirps (`ABORT` cancels immediately at any time and returns to `LP_LOADED`).
4. `1 s` after countdown reaches `0`, Launch Pad transitions to `LP_LAUNCHED` (**Green LED ON**).
5. During flight, `Mainboard` logs 50 Hz sensor data to `MicroSD` (`/FLT_XXX.CSV`) and `W25Q128`, streams 5 Hz telemetry to `GroundStation`, tracks live `maxAltM`, and flags `FC_APOGEE_DETECTED` when `(maxAltM - alt) >= 5.0 m` for 5 consecutive samples.

#### Phase D — Post-Flight Recovery & Data Extraction (Disarm First!)
1. **Disarm Before Handling:** At the pad, **open `Launchpad SW1`**; upon recovering the rocket, immediately flip **`Powerboard SW1` back to `SAFE_MODE` (`D5` Green ON)** before disconnecting batteries.
2. **Read Data:** Pull the MicroSD card for `/FLT_XXX.CSV`, and plug USB-C into `Mainboard` at `115200` baud to send **`DUMP`** (extracting the crash-resilient `W25Q128` flash backup as CSV).

### Critical Safety Precautions
- **Never power an `SX1278` (`Ra-02`) without an antenna connected** — transmitting into an open RF port can burn out the transceiver power amplifier.
- **Never fly with `Mainboard SW2` (`BOOT0`) on `+3V3`** — the STM32 will boot into DFU bootloader mode and ignore your flight firmware.
- **Always verify mechanical switches before touching outputs** — `Powerboard SW1` (`SAFE_MODE`, Green LED) and `Launchpad SW1` (OPEN) physically break battery current regardless of MCU state.
- **Follow range safety rules** — adhere to standard amateur rocketry safety codes (NAR / Tripoli) for safe distances, clear flight corridors, and misfire wait times.

---

## 3. Board 1: `Apogee_FC_Mainboard` (Flight Computer)

- **Form Factor:** `54 mm Ø` circle (`Edge.Cuts` radius `27 mm`), 4 × M3 mounting holes (`H1`–`H4`)
- **Stackup:** **2-Layer** (`F.Cu` & `B.Cu` Signal/Components + stitched `GND` copper pours on both layers)
- **MCU:** `STM32F405RGT6` (`LQFP-64`), `25 MHz` SMD crystal (`Y1`) with `20 pF` load caps (`C13`, `C14`)
- **Part Count:** `48` electrical/connector parts + `4` mounting holes (`52` total)

### Visual Reference

#### Schematic
![Apogee_FC_Mainboard Schematic](./images/mainboard_sch.png)

#### 3D PCB Top (`F.Cu`)
![Apogee_FC_Mainboard 3D Top (F.Cu)](./images/mainboard_pcb_top.png)

#### 3D PCB Bottom (`B.Cu`)
![Apogee_FC_Mainboard 3D Bottom (B.Cu)](./images/mainboard_pcb_bottom.jpg)

### Circuit Description
1. **`5V POWER OR-ING & 3.3V REGULATOR` (`D1`, `D2`, `U3`, `C16`, `C17`):** `SS14` Schottky diodes OR-combine Powerboard `+5V` (`J5.1`) and USB-C `/+5V_USB` without back-feeding; `U3` (`AP2112K-3.3`, 600 mA LDO) feeds the `+3V3` distribution traces (`0.35 mm`) across the board.
2. **`USB-C INTERFACE & ESD PROTECTION` (`J1`, `U2`, `R2`–`R4`, `C15`):** `5.1 kΩ` `CC1`/`CC2` pulldowns (`R3`, `R2`), `USBLC6-2SC6` (`U2`) placed right beside `J1` protecting `D+`/`D-` (`PA12`/`PA11`), and `R4` (`10 kΩ`) VBUS sense on `PA9`.
3. **`STM32F405` Core, Boot & Debug (`U1`, `Y1`, `SW1`, `SW2`, `J11`, `FB1`):** `2.2 µF` `VCAP_1`/`VCAP_2` (`C10`, `C11`), ferrite-bead `VDDA` filter (`FB1`, `C7`, `C8`), `SW1` (`NRST`), `SW2` (`BOOT0` slide switch), `R7` (`10 kΩ` `PB2` pulldown), and `J11` (`SWD`).
4. **`MCU POWER DECOUPLING` (`C1`–`C6`, `C9`):** Clustered directly under `U1` on `B.Cu` with short vias straight up to `U1`'s `VDD`/`VSS` pins and stitched `GND` pours.
5. **Sensors, Storage & LoRa:**
   - **`I2C1` (`PB6`/`PB7`):** `BMP390` (`J2`, `0x76`, `INT=PB9`), `MPU9250` (`J3`, `INT=PB8`), `GY-271` (`J4`, `QMC5883L`/`HMC5883L`).
   - **`USART2` (`PA2`/`PA3`):** `NEO-M8N` GPS (`J6`, `9600` baud).
   - **`SPI1` (`PA4`–`PA7`, `PC5`, `PB10`):** `SX1278` / `Ra-02` (`J9`/`J10` on `B.Cu`, `C18` `10 µF`).
   - **`SPI2` (`PB12`–`PB15`):** `W25Q128` 16 MB flash (`J7`).
   - **`SPI3` (`PD2`, `PC10`–`PC12`):** `MicroSD` reader (`J8`, `3.3 V`).
6. **`B2B INTERCONNECT` (`J5`, `R5`, `R6`):** `2×5` stacking header to Powerboard with `10 kΩ` pulldowns (`R5`, `R6`) keeping `/PYRO_ARM` (`PB1`) and `/PYRO_FIRE` (`PC4`) `LOW` during reset.

---

## 4. Board 2: `Apogee3_FC_Powerboard` (Power & Recovery Stage)

- **Form Factor:** `54 mm Ø` circle (`Edge.Cuts` radius `27 mm`), identical `H1`–`H4` holes to `Mainboard`
- **Stackup:** **2-Layer**, single-sided (`F.Cu`)
- **Part Count:** `41` electrical/connector parts + `4` mounting holes (`45` total)

### Visual Reference

#### Schematic
![Apogee3_FC_Powerboard Schematic](./images/powerboard_sch.png)

#### 3D PCB Top (`F.Cu`)
![Apogee3_FC_Powerboard 3D Top (F.Cu)](./images/powerboard_pcb_top.jpg)

### Circuit Description
1. **`POWER INPUT` (`J1`, `Q1`, `D1`, `D2`, `U1`, `U2`):** `Q1` (`AO3401A`) + `D1` (`BZX84C10`) reverse-polarity guard + `D2` (`SMAJ15A`) TVS; `R4`/`R5` (`100 kΩ`/`27 kΩ`) `/VBAT_ADC` divider (`4.70:1`, `1.79 V` @ 2S / `2.68 V` @ 3S); `U1` (`TPS54302`, `10 µH` `L1`, `100 kΩ`/`13.3 kΩ` feedback) outputting **`5.08 V`** to `J5.1` and `BZ1`, plus auxiliary `AP2112K-3.3` (`U2`).
2. **`PYRO STAGE & BUZZER` (`J2`, `SW1`, `Q2`–`Q5`, `D3`–`D5`, `J4`, `BZ1`):** `J2` battery passes through `SW1` (`SAFE_MODE` Green `D5` / `LAUNCH_MODE` Red `D4`) into high-side `Q2` (`AO3401A`, driven by `Q3` on `/PYRO_ARM` + `6.8 V` Zener `D3`) and low-side `Q4` (`AOD4184A`, driven on `/PYRO_FIRE`), with `100 kΩ` gate pulldowns (`R8`, `R10`). `BZ1` is driven low-side by `Q5` (`/BUZZ`).

---

## 5. Board 3: `Apogee_Ground_Station` (Laptop-Powered Ground Control)

- **Form Factor:** Rectangular **`81.19 × 35.14 mm`**, **2-layer**, single-sided (`F.Cu`)
- **MCU / RF:** `ESP32-WROOM-32UE` (`U4`) + `SX1278` / `Ra-02` (`J9`/`J10`)
- **Part Count:** `27` components (streamlined for laptop USB-C-only operation; battery & buck stage removed)

### Visual Reference

#### Schematic
![Apogee_Ground_Station Schematic](./images/groundstation_sch.png)

#### 3D PCB Top (`F.Cu`)
![Apogee_Ground_Station 3D Top (F.Cu)](./images/groundstation_pcb_top.png)

### Circuit Description
1. **`POWER INPUT` (`J2`, `C10`, `U3`, `C6`, `D5`, `R11`):** Powered purely from the laptop over `J2` USB-C: `/+5V_USB` goes straight through `1 µF` input cap `C10` into `U3` (`AP2112K-3.3`), outputting regulated `+3V3` with `10 µF` (`C6`) + `22 µF`/`0.1 µF` decoupling (`C11`, `C12`) and `D5` green/power indicator LED (`R11` `330 Ω`).
2. **`USB-C INTERFACE`, `CH340C` & Auto-Reset (`J2`, `U2`, `U5`, `Q2`, `Q3`):** `5.1 kΩ` `CC1`/`CC2` (`R3`, `R2`), `USBLC6-2SC6` (`U2`), `CH340C` (`U5` at `3.3 V`, `VCC` & `V3` tied to `+3V3`), and dual-`MMBT3904` (`Q2`/`Q3`) `~DTR`/`~RTS` auto-reset into `EN` (`R8` `10k`, `C13` `1 µF`) and `IO0`.
3. **`ESP32-WROOM-32UE` & `SX1278` (`U4`, `J9`, `J10`):** Drives `Ra-02` on VSPI (`NSS=IO5`, `MOSI=IO23`, `MISO=IO19`, `SCK=IO18`, `RST=IO14`, `DIO0=IO26`), forwarding laptop serial commands to the Launch Pad and printing 5 Hz FC telemetry CSV lines back to the laptop.

---

## 6. Board 4: `Apogee3_Launchpad` (Pad Controller & Status Rail)

- **Form Factor:** Rectangular `90.96 × 52.18 mm`, **2-layer**, single-sided (`F.Cu`)
- **MCU / RF:** `ESP32-WROOM-32UE` (`U4`) + `SX1278` / `Ra-02` (`J9`/`J10`)
- **Part Count:** `72` components

### Visual Reference

#### Schematic
![Apogee3_Launchpad Schematic](./images/launchpad_sch.png)

#### 3D PCB Top (`F.Cu`)
![Apogee3_Launchpad 3D Top (F.Cu)](./images/launchpad_pcb_compact.jpg)

### Circuit Description
1. **Shared Control Core (`POWER INPUT`, `USB-C`, `CH340C`, `ESP32-WROOM-32UE`, `SX1278`):** Battery input (`J1`) + `Q1`/`D1`/`D2` protection + `TPS54302` `5.08 V` buck OR-ed with USB-C (`D3`/`D4` → `/5V_OR`) into `AP2112K-3.3`, `VBAT_ADC` on `IO34`, `CH340C` auto-reset, and `Ra-02` LoRa.
2. **`INDICATOR LED` Rail (`F1`, `J5`, `Q8`–`Q10`, `R18`–`R20`):** `150 mA` fused (`F1`) `+3V3` supply (`J5.1`) with three low-side `2N7002` MOSFETs (`100 kΩ` gate pulldowns): `Q10`/`IO13` (Red, `J5.2`), `Q9`/`IO4` (Yellow, `J5.3`), and `Q8`/`IO33` (Green, `J5.4`).
3. **`LAUNCH PYRO` Stage & Buzzer (`J3`, `SW1`, `Q4`–`Q7`, `D6`, `D7`, `J4`, `BZ1`):** External battery (`J3`) → physical safety switch (`SW1`) → high-side `Q4` (`AO3401A`, driven by `Q5` on `IO25` + `6.8 V` Zener `D6`) → `J4` (with `D7` `SS34` reverse-biased across `J4` for flyback suppression) → low-side `Q6` (`AOD4184A`, driven on `IO32`), plus `BZ1` buzzer via `Q7` (`IO27`).

---

## 7. Shared Protocol & Pre-Fab Checklist

- **Shared LoRa Protocol (`firmware/common/apogee_protocol.h`):** `433 MHz` (`SF7`, `125 kHz`, Sync Word `0xA3`), `0xA3 0x5A` header + `src`/`dst`/`type`/`seq` + `CRC-16/CCITT-FALSE` isolating `NODE_FC` telemetry (`5 Hz`), `NODE_GS → NODE_LP` commands, and `NODE_LP → NODE_GS` ACKs/status (`1 Hz`).
- **Pre-Fab Checks Before Generating Gerbers:**
  1. **Align `J5` (`Mainboard` ↔ `Powerboard`):** Currently `Mainboard J5` is at `(184.404, 96.139, 180°)` and `Powerboard J5` is at `(183.810, 94.825, 180°)` (`~1.44 mm` offset while `H1`–`H4` match). Set both `J5`s to identical `(x, y)` coordinates.
  2. **Clean Orphan Duplicate Footprint (`F8` → Delete extra footprints):** `Powerboard` still shows an unpopulated `1×2` `SW1` below `C7` (`157.43, 111.07`) alongside the real `1×3` `SW1` at top-left. (`Launchpad`'s orphan `1×2` `J5` has already been removed.)
  3. **Widen Remaining `0.2 mm` Terminal Segments:** Bump `Powerboard Net-(J2-Pin_1)` and `Launchpad Net-(J3-Pin_1)` from `0.2 mm` to `0.5 mm` right at the battery terminals.
