# Apogee3 Firmware (PlatformIO / Arduino)

Avionics, telemetry, data logging, and indicator state-machine firmware for all 3 programmable boards in `Apogee3_Elec`.

> **Safety Note:** All physical actuator / pyrotechnic output pins (`PB1`/`PC4` on `Mainboard`, `IO25`/`IO32` on `Launchpad`) are intentionally **not driven** by this firmware. Dynamic peak-altitude detection (`onApogeeConfirmed()`) and post-countdown transition (`onLaunchSequenceComplete()`) are provided as clean software event hooks (updating state, logging, telemetry, LEDs, and buzzer).

---

## Project Layout
- `common/apogee_protocol.h` — Shared 433 MHz LoRa binary packet format (`0xA3 0x5A` magic + CRC-16/CCITT-FALSE), node IDs, and message structs.
- `mainboard/` — **STM32F405RGT6** Flight Computer (`BMP390`, `MPU9250`/`MPU6500`, `GY-271` auto-detect, `NEO-M8N`, `W25Q128`, `MicroSD`, `SX1278` LoRa, USB-C CDC log extraction).
- `ground_station/` — **ESP32-WROOM-32UE** Ground Station (LoRa telemetry receiver + two-step launch-pad command console).
- `launchpad/` — **ESP32-WROOM-32UE** Launch Pad (LoRa command receiver + LED rail + countdown + buzzer).

---

## Build & Upload (PlatformIO)

1. **`ground_station`** & **`launchpad`** (USB-C via `CH340C`):
   ```powershell
   pio run -d ground_station -t upload
   pio run -d launchpad -t upload
   ```
2. **`mainboard`** (native USB-C **DFU bootloader**):
   - Flip `SW2` (`BOOT0`) toward `+3V3` and tap `SW1` (`NRST`).
   - Run:
     ```powershell
     pio run -d mainboard -t upload
     ```
   - Flip `SW2` (`BOOT0`) back toward `GND` and tap `SW1` (`NRST`).

---

## Runtime Serial Commands

### `Mainboard` (USB-C CDC @ 115200 baud)
- `INFO` — Prints flight state, peripheral health flags, live/max altitude, battery voltage, and `W25Q128` record count.
- `DUMP` — Streams all recorded `W25Q128` flight data as CSV.
- `ERASE` — Chip-erases `W25Q128` (~20–40 s).
- `PING` — Responds `PONG`.

### `GroundStation` (USB-C @ 115200 baud)
- `PING` — Pings Launch Pad.
- `IDLE` — Sets Launch Pad to `IDLE` (blinks **Yellow**).
- `LOAD` — Sets Launch Pad to `LOADED` (blinks **Red**).
- `COUNTDOWN <sec>` — Prepares a `1..120 s` countdown; requires `CONFIRM` within `10 s`.
- `CONFIRM` — Starts the countdown (Launch Pad alternates **Red/Yellow** every 1 s, then turns **Green** 1 s after reaching `0`).
- `ABORT` — Cancels an active countdown immediately.
- `STATUS` — Prints GS power mode (`USB-C`) and last FC/LP RSSI/age.

---

## Hardware Pin Reference

| Peripheral | Mainboard (`STM32F405`) | Ground Station (`ESP32`) | Launch Pad (`ESP32`) |
| :--- | :--- | :--- | :--- |
| **LoRa `SX1278`** | `NSS=PA4`, `SCK=PA5`, `MISO=PA6`, `MOSI=PA7`, `RST=PC5`, `DIO0=PB10` | `NSS=5`, `SCK=18`, `MISO=19`, `MOSI=23`, `RST=14`, `DIO0=26` | Same as GS |
| **I²C Sensors** | `SCL=PB6`, `SDA=PB7` (`BMP390` `0x76`/`0x77`, `MPU9250` `0x68`/`0x69`, `GY-271` `0x0D`/`0x1E`) | — | — |
| **GPS (`NEO-M8N`)** | `TX=PA2`→RX, `RX=PA3`←TX (`9600`) | — | — |
| **`W25Q128` Flash** | `CS=PB12`, `SCK=PB13`, `MISO=PB14`, `MOSI=PB15` | — | — |
| **`MicroSD`** | `CS=PD2`, `SCK=PC10`, `MISO=PC11`, `MOSI=PC12` | — | — |
| **`VBAT_ADC`** | `PA0` (`100k/27k`) | — *(USB-C powered)* | `IO34` (`100k/27k`) |
| **Buzzer** | `PB0` | — | `IO27` |
| **LED Rail (`J5`)** | — | — | `RED=IO13` (`Q10`), `YELLOW=IO4` (`Q9`), `GREEN=IO33` (`Q8`) |
