# G-Lock — Rev 6 Ultralight Vacuum-Suction Micromouse (83.5 g • 4.0 G)

**Autonomous High-Speed Labyrinth Robot — Official Entry for Relativity Robotics Challenge 2027 (Edition III)**  
*Engineered by **G-Lock Team** (Sergiu Nistor)*

![G-Lock Rev 6 Master CAD Engineering Sheet](docs/00_GLOCK_REV6_83G_CAD.png)

---

## Overview

**G-Lock Rev 6** is an ultralight (`83.50 g` race-ready with 2S LiHV battery) autonomous Micromouse robot built around a **single structural 4-layer `0.80 mm` FR4 Matte-Black ENIG PCB (`84.0 × 82.0 mm`, `JLC04081H-3313`)** reinforced by a bolted 3D structural arch (`155×` bending stiffness increase under vacuum load, `0.0055 mm` deflection).

An onboard `35 mm` brushless ducted fan (`HappyModel EX1202.5 8000KV` + `HQProp 35mm` driven via `DShot600` DMA through a snap-in ventilated `FlyingRC Mini 40A AM32 ESC`) evacuates a continuous `35.27 cm²` underbody plenum sealed by a `0.4 mm` compliant silicone skirt, generating **`352.3 gf` (`3.46 N`) of active downforce — `4.22×` the robot's own weight** and unlocking **`3.99 G` longitudinal acceleration** and **`4.07 G` cornering grip**.

![G-Lock Rev 6 Electronics & 64-Pin STM32G474 Architecture](docs/01_GLOCK_REV6_SYSTEM_AND_PINOUT.png)

---

## 4-Layer `0.80 mm` Matte-Black ENIG PCB (`GLock_SinglePCB_Rev6`)

![G-Lock Rev 6 4-Layer 0.80mm PCB & JLCPCB Spec](docs/02_GLOCK_REV6_PCB_4LAYER_AND_BOM.png)

- **Zero-Wire Sensor Architecture:**
  - **`2×` Front `Pololu #3692` (`VL53L4CD` ToF @ `Z = 14.8 mm`, `+6.5°` UP):** Plugs directly into `J_TOF_0L` / `J_TOF_0R` via the standard `1×7` `2.54 mm` pin header included in the Pololu bag (`339.0 mm > 300 mm` floor-hit clearance, **0 wires**).
  - **`4×` Pulsed `4 kHz` IR (`45L, 45R, 90L, 90R` @ `Z = 14.5 mm`, `+6.0°` UP):** `Everlight IR204-A` + `PT204-6B` leads bend `90°` straight down through 4 individual `Ø1.10 mm` insulated guide tubes inside `05B_TwinBarrel_IR_Hood` directly into `J_IR_*` (`332.1 mm > 300 mm` floor-hit clearance, **0 wires**).
- **Verified Production Checks:** `0` DRC errors (`644` tracks, `424` vias), `89/89` routed nets, `0` PTH overlaps on the bottom silicone vacuum-skirt gasket, `0` shorts/islands on `50 µm` internal plane flood-fill (`In1.Cu = GND`, `In2.Cu = 3V3`), and `100%` spacious `0805` passives (`ZERO 0603s`).

![G-Lock Rev 6 Pin-by-Pin Visual Wiring & Assembly Guide](docs/03_GLOCK_REV6_CONECTARE_MURA_IN_GURA.png)

---

## Verified Key Specifications

| Subsystem | Specification | Verified Value |
|---|---|---|
| **Static Envelope (`W × L × H`)** | Recessed wheels (`81.5 mm`) inside `84.0 mm` PCB bumpers (`1.25 mm` crash margin/side) | **`84.0 × 82.0 × 34.2 mm`** |
| **Total Race Mass** | With `GNB 380mAh 2S 90C LiHV` (`22.0 g`) / Practice `530mAh 2S HV` (`26.0 g`) | **`83.50 g`** / `87.50 g` |
| **Main Chassis & Avionics PCB** | Single 4-Layer `0.80 mm` FR4 ENIG Matte Black (`In1=GND`, `In2=3V3`), `100% 0805` passives | **`8.5 g`** (`0.0055 mm` arch deflection) |
| **Compute & Inertial Navigation** | `STM32G474RET6` (`170 MHz` Cortex-M4F + CORDIC/FMAC) + `ICM-42688-P` (`24 MHz` SPI1 @ `4 kHz`) | **`250 µs` deterministic loop** |
| **Zero-Wire Hybrid Wall Sensing** | `4×` High-Side `4 kHz` `ON - OFF` IR (`IR204-A` + `PT204-6B`) + `2×` Direct-Header `VL53L4CD` ToF | **`< 0.35 ms` corner-post lock** |
| **Drivetrain & 4-Layer Gear Shield** | `2× Pololu #4787` (`15:1` HPCB) + `#3081` (`183 ticks/rev`) + `2× TI DRV8874` (`ITRIP = 1.804 A`) | **`3.35 m/s` top speed, `3.99 G` accel** |
| **CNC Machined Wheel Hubs** | 6-Spoke Pocketed **Aluminum `6061-T6`** (`Ø20 × 8.5 mm`, true `3.0 mm` D-bore + `M3` set screw) | **`2.17 g` per hub (`< 0.02 mm` runout)** |
| **Active EDF Downforce System** | `HappyModel EX1202.5 8000KV` + `HQProp 35mm` + `FlyingRC 40A AM32` (`417.6k < 450k eRPM`) | **`352.3 gf` (`4.22×` weight!)** |
| **Blackbox & Video Sync Suite** | `500 Hz` `40-Byte` Binary SRAM/Flash Recorder (`.csv` USB-C / `921.6k` BLE UART) + Camera RGB | **`4.29 s` theoretical `12 m` RRC lap** |

---

## Repository Structure

- [`docs/`](docs/) — High-resolution 4-panel CAD sheet, 64-pin STM32G474 architecture diagram, 4-layer PCB & BOM poster, pin-by-pin assembly guide (`RO`), & interactive offline 3D HTML viewer.
- [`pcb/`](pcb/) — Production `JLCPCB` 4-layer `0.80 mm` Gerbers + Excellon drill `.zip`, native `KiCad 8` `.kicad_pcb`, Hybrid 3-Chip SMT BOM/CPL (`U2, U5, U6`), and `LCSC` 0805 BOM.
- [`cad_preview/`](cad_preview/) — Single-solid `.stl` components (`35 mm` EX1202.5 Venturi Duct with snap-in ESC pocket, `+6.5°` Direct-Header ToF Tower, `+6.0°` Guided-Lead Twin-Barrel IR Hood, and `2.17 g` 6-Spoke CNC `6061-T6` Wheel Hub).
- [`firmware/`](firmware/) — Complete C++20 `STM32G474RET6` flight controller (`board_pins.h`, `pulsed_ir_4khz.h`, `hpcb_gear_shield.h`, `motion_ekf.h`, `maze_solver.h` for RRC 2027 Unknown Exit-Zone & IEEE `16×16`, `blackbox_logger.h`, `src/main.cpp`, `platformio.ini`, and `tests/test_rev6_host.cpp`).

### Running the Firmware Host Verification Suite
```bash
clang++ -std=c++20 -Wall -Wextra -Werror -Ifirmware/include firmware/tests/test_rev6_host.cpp -o test_rev6_host
./test_rev6_host
```

---

## Manufacturing & Build Series

We are documenting the full manufacturing, hand-soldering, `4 kHz` sensor calibration, upside-down EDF suction test, and **RRC 2027** race participation on **YouTube** (`G-Lock Team`):
- **4-Layer `0.80 mm` ENIG Matte Black PCB & Hybrid SMT Assembly:** Designed for **JLCPCB**
- **6-Spoke Ultralight `6061-T6` Aluminum Wheel Hubs (`2.17 g`):** Designed for **JLCCNC**

---

*© 2026–2027 G-Lock Team — Built for Relativity Robotics Challenge 2027.*
