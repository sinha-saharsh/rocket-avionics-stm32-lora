# Apogee3 Rocket Avionics & Launch Control

Custom 4-board KiCad 10 electronics suite, PlatformIO/Arduino firmware, and system documentation for the **Apogee3** rocket avionics stack and ground/pad launch control system.

## Hardware Overview (`hardware/`)

All 4 PCBs are **2-layer** designs built in **KiCad 10.0**:

| Board | Form Factor | MCU / Radio | Role |
| :--- | :---: | :--- | :--- |
| **`Apogee_FC_Mainboard`** | `54 mm Ø` (double-sided) | `STM32F405RGT6` + `SX1278` (433 MHz) | Flight computer: `BMP390`, `MPU9250`, `GY-271`, `NEO-M8N` GPS, dual logging (`W25Q128` + `MicroSD`), USB-C DFU & log extraction |
| **`Apogee3_FC_Powerboard`** | `54 mm Ø` (single-sided) | None (stacks via `J5`) | Reverse-polarity/TVS protection, `TPS54302` 5.08 V buck, `VBAT_ADC` divider, SPDT `SAFE`/`LAUNCH` switch, dual-stage switching output, buzzer |
| **`Apogee_Ground_Station`** | `81.19 × 35.14 mm` | `ESP32-WROOM-32UE` + `SX1278` (433 MHz) | Laptop USB-C-powered ground station (no battery); receives 5 Hz FC telemetry and sends two-step Launch Pad commands |
| **`Apogee3_Launchpad`** | `90.96 × 66.01 mm` | `ESP32-WROOM-32UE` + `SX1278` (433 MHz) | Remote pad controller, 3-color indicator LED rail (`J5`), buzzer, external arming switch (`SW1`), isolated pad output (`J4`) |

## Repository Structure

- `hardware/` — Clean KiCad 10 projects (`.kicad_pro`, `.kicad_sch`, `.kicad_pcb`, `.kicad_prl`) for all 4 boards.
- `firmware/` — PlatformIO/Arduino projects for `mainboard/`, `ground_station/`, and `launchpad/`, plus shared packet header `common/apogee_protocol.h`.
- `docs/` — Full system manual & architecture report (`Apogee3_System_Documentation.pdf` and `.md`) with schematics, 3D PCB renders, interdependency diagrams, operating sequence, and switch safety checklist.

## Documentation

See **[docs/Apogee3_System_Documentation.pdf](docs/Apogee3_System_Documentation.pdf)** (or [Markdown version](docs/Apogee3_System_Documentation.md)) for full schematics, PCB views, board interdependencies, step-by-step operating procedures, and pre-fab notes.

## Pre-Fab Notes

Before ordering Gerbers from `hardware/`:
1. Align `J5` (`2×5` stacking header) coordinates exactly between `Apogee_FC_Mainboard` and `Apogee3_FC_Powerboard`.
2. Remove orphan duplicate footprints (`1×2` `SW1` on `Powerboard`, `1×2` `J5` on `Launchpad`) via `F8` (*Delete extra footprints*) if not keeping as spares.
3. Widen remaining `0.2 mm` terminal segments (`Powerboard Net-(J2-Pin_1)`, `Launchpad Net-(J3-Pin_1)`) to `0.5 mm`.

## Safety Notice

Follow applicable amateur rocketry safety codes (e.g., NAR / Tripoli) during testing, arming, and launch operations. Always keep mechanical arming switches (`Powerboard SW1` = `SAFE_MODE`, `Launchpad SW1` = `OPEN`) safe during bench work and assembly, and never power `SX1278` LoRa transceivers without antennas attached.
