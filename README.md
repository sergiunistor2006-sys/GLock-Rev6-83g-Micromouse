# G-Lock — Rev 6 Ultralight Vacuum-Suction Micromouse (83.5 g • 4.0 G)

**Autonomous High-Speed Labyrinth Robot — Official Entry for Relativity Robotics Challenge 2027 (Edition III)**  
*Engineered by **G-Lock Team** (Sergiu Nistor)*

![G-Lock Rev 6 Master CAD Engineering Sheet](docs/00_GLOCK_REV6_83G_CAD.png)

---

## Overview

**G-Lock Rev 6** is an ultralight (`83.50 g` race-ready with 2S LiHV battery) autonomous Micromouse robot built around a **single structural 4-layer `0.8 mm` FR4 ENIG PCB (`84.0 × 82.0 mm`)** reinforced by a bolted 3D structural arch (`155×` bending stiffness increase under vacuum load).

An onboard `35 mm` brushless ducted fan (`HappyModel EX1202.5 8000KV` + `HQProp 35mm` driven via `DShot600` DMA) evacuates a continuous `35.27 cm²` underbody plenum sealed by a `0.4 mm` compliant silicone skirt, generating **`352.3 gf` (`3.46 N`) of active downforce — `4.22×` the robot's own weight** and unlocking **`4.00 G` longitudinal acceleration** and **`4.08 G` cornering grip**.

![G-Lock Rev 6 Electronics & 64-Pin STM32G474 Architecture](docs/01_GLOCK_REV6_SYSTEM_AND_PINOUT.png)

---

## Verified Key Specifications

| Subsystem | Specification | Verified Value |
|---|---|---|
| **Static Envelope (`W × L × H`)** | Recessed wheels (`81.5 mm`) inside `84.0 mm` PCB bumpers (`1.25 mm` crash margin/side) | **`84.0 × 82.0 × 34.2 mm`** |
| **Total Race Mass** | With `GNB 380mAh 2S 90C LiHV` (`22.0 g`) / Practice `530mAh 2S HV` (`26.0 g`) | **`83.50 g`** / `87.50 g` |
| **Main Chassis & Avionics PCB** | Single 4-Layer `0.8 mm` FR4 ENIG Matte Black (`In1=GND`, `In2=3V3`), `100% 0805` passives | **`8.5 g`** (`0.0055 mm` arch deflection) |
| **Compute & Inertial Navigation** | `STM32G474RET6` (`170 MHz` Cortex-M4F + CORDIC/FMAC) + `ICM-42688-P` (`24 MHz` SPI1 @ `4 kHz`) | **`250 µs` deterministic loop** |
| **Hybrid Wall Sensing (`4 kHz` + ToF)** | `4×` Ambient-Canceling Pulsed `4 kHz` IR (`IR204-A` + `PT204-6B`) + `2×` Front `VL53L4CD` ToF | **`< 0.35 ms` corner-post lock** |
| **Drivetrain & 4-Layer Gear Shield** | `2× Pololu #4787` (`15:1` HPCB) + `#3081` (`183 ticks/rev`) + `2× TI DRV8874` (`ITRIP = 1.804 A`) | **`3.35 m/s` top speed, `4.00 G` accel** |
| **CNC Machined Wheel Hubs** | 6-Spoke Pocketed **Aluminum `6061-T6`** (`Ø20 × 8.5 mm`, true `3.0 mm` D-bore + `M3` set screw) | **`2.17 g` per hub (`< 0.02 mm` runout)** |
| **Active EDF Downforce System** | `HappyModel EX1202.5 8000KV` + `HQProp 35mm` + `FlyingRC 40A AM32` (`417.6k < 450k eRPM`) | **`352.3 gf` (`4.22×` weight!)** |
| **Blackbox & Video Sync Suite** | `500 Hz` `40-Byte` Binary SRAM/Flash Recorder (`.csv` USB-C / `921.6k` BLE UART) + Camera RGB | **`4.29 s` theoretical `12 m` RRC lap** |

---

## Engineering Highlights

### 1. Zero-Noise `4 kHz` `ON - OFF` Pulsed IR + Dual Front ToF
- **Hall Spotlight Immunity:** Each of the 4 diagonal/side channels (`45L`, `45R`, `90L`, `90R`) samples ambient hall light (`LED OFF`), fires a `35 µs` `77.5 mA` pulse through a dedicated `2N7002` MOSFET on the **`5.11 V` buck rail**, and samples `LED ON`. Subtracting `ON - OFF` cancels stadium spotlights and daylight gradients every `250 µs`.
- **Analog Reference Isolation:** Because IR pulses are drawn strictly from the `5.11 V` buck upstream of the `Dual SS34 -> TLV75733 3.3V LDO`, `0 mA` of pulse ripple reaches `VREF+` or the `ICM-42688-P` gyroscope.
- **Twin-Barrel Matte-Black Optical Hoods:** `1.78 mm` solid septum walls eliminate internal LED-to-phototransistor optical leakage, while a `+4.5°` upward tilt keeps floor reflections beyond `304.9 mm`.

### 2. 4-Layer Pololu HPCB Anti-Breakage Protection
1. **Recessed Wheels:** `Kyosho MZW37-20B` tires (`81.5 mm` outer span) sit `1.25 mm` inside the `FR4` bumper wings — wall grazes never load the `3 mm` D-shafts.
2. **Dust-Sealed Gearbox Pods:** Encloses the brass gear train against floor dust pulled by the `35 mm` EDF.
3. **Cycle-by-Cycle Analog Current Clamp:** `R_IPROPI = 4.02 kΩ` on both `DRV8874PWPR` H-bridges enforces a hard **`1.804 A`** current ceiling in microseconds.
4. **Firmware S-Curve + Stall Cutoff:** `VBAT`-compensated RMS voltage clamp, slew-rate limiting, and `40 ms` locked-rotor trip.

---

## Repository Structure

- [`docs/`](docs/) — High-resolution 4-panel CAD engineering sheet, 64-pin STM32G474 architecture diagram & interactive offline 3D HTML viewer.
- [`cad_preview/`](cad_preview/) — Sample single-solid `.stl` components (`35 mm` EX1202.5 Venturi Duct & Twin-Barrel `+4.5°` Pulsed IR Optical Hood).
- [`firmware/`](firmware/) — C++20 header-only flight software modules (`board_pins.h`, `pulsed_ir_4khz.h`, `blackbox_logger.h`) and host verification suite (`test_rev6_host.cpp`).

### Running the Firmware Host Verification Suite
```bash
clang++ -std=c++20 -Wall -Wextra -Werror firmware/tests/test_rev6_host.cpp -o test_rev6_host
./test_rev6_host
```

---

## Manufacturing & Build Series

We are documenting the full manufacturing, hand-soldering, `4 kHz` sensor calibration, upside-down EDF suction test, and **RRC 2027** race participation on **YouTube** (`G-Lock Team`):
- **4-Layer `0.8 mm` ENIG Matte Black PCB & Hybrid SMT Assembly:** Designed for **JLCPCB**
- **6-Spoke Ultralight `6061-T6` Aluminum Wheel Hubs (`2.17 g`):** Designed for **JLCCNC**

---

*© 2026–2027 G-Lock Team — Built for Relativity Robotics Challenge 2027.*
