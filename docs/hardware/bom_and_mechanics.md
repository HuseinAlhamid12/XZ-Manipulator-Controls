# Bill of Materials & Mechanical Specification

**Project:** 2-Axis (XZ) Cartesian Manipulator & Vision-Based Sorting Conveyor  
**Undergraduate Thesis:** Integrasi Computer Vision dan Sistem Sortasi Konveyor untuk Pengendalian Kualitas Komponen Kapasitor Berdasarkan Polaritas  

---

## 1. System Overview & Gantry Kinematics

The physical sorting manipulator is a 2-Axis Cartesian Robot operating in the vertical-longitudinal plane ($X$ and $Z$ axes):
- **$X$-Axis (Horizontal / Conveyor Transverse):** Moves the end-effector across the conveyor belt width to align with detected capacitors or sorting bins.
- **$Z$-Axis (Vertical / Pick-and-Place):** Lowers and raises the pneumatic suction gripper toward the conveyor bed.
- **End-Effector:** Integrated vacuum suction cup with a miniature servo motor for continuous angular polarity correction ($[0^\circ, 360^\circ)$).

```text
                  +===============================+
                  |       X-Axis Linear Rail      |
                  +===============================+
                                  |
                                  v  [X-Carriage]
                         +-----------------+
                         |  Z-Axis Column  |
                         |   (Lead Screw)  |
                         +-----------------+
                                  |
                                  v  [Z-Stage]
                         +-----------------+
                         | Reorientation   |
                         | Servo Motor     |
                         +-----------------+
                                  |
                                  v
                        ( Vacuum Suction )
                               (Cup)
                                 |
                                 v
               === [ Moving Conveyor Belt ] ===
```

---

## 2. Mechanical Hardware Specifications

| Component | Specification | Description |
| :--- | :--- | :--- |
| **X-Axis Drive** | GT2 Timing Belt (2 mm pitch, 6 mm width) / Linear Guide Rail | High-speed horizontal positioning |
| **X-Axis Resolution** | 20-tooth GT2 Pulley (40 mm/rev) | $\approx 80\ \text{steps/mm}$ @ 1/16 microstepping |
| **Z-Axis Drive** | T8 Lead Screw (8 mm diameter, 2 mm pitch, 4-start, 8 mm lead) | High holding force against gravitational sag |
| **Z-Axis Resolution** | 8 mm advance per revolution | $\approx 400\ \text{steps/mm}$ @ 1/16 microstepping |
| **Stroke Length** | $X$: 300 mm, $Z$: 150 mm | Tailored to industrial conveyor width |
| **End-Effector Gripper**| Pneumatic Suction Cup (SMC / Festo industrial silicone cup) | Non-destructive capacitor pick-up |
| **End-Effector Rotation**| MG90S / SG90 Metal-Gear Micro Servo *(thesis baseline)* | Continuous capacitor polarity angle adjustment *(see note below)* |

> [!NOTE]
> **End-Effector Rotation Hardware Option:** The thesis baseline BOM specifies a compact PWM servo (`MG90S`/`SG90`) for rotational correction. The current harness document instead provisions an optional third BTT/MKS TMC2240 in the SKR Octopus Pro **Driver 2 / `MOTOR2_1`** socket (`PF11`/`PG3`/`PG5`/`PC6`) with an open-loop NEMA 11 stepper for $\theta$-axis actuation (`BIGTREETECH Octopus Pro V1.1-sch.pdf`, Sheet 1; `docs/hardware/wiring.md` §1). Neither rotational actuator nor the vacuum valve is driven in the current dry-run `motion_diagnostics` firmware profile.

---

## 3. Electrical & Actuator Bill of Materials (BOM)

| Subsystem | Part Name | Manufacturer / Model | Quantity | Operating Specs |
| :--- | :--- | :--- | :---: | :--- |
| **MCU Board** | SKR Octopus Pro V1.1 | BIGTREETECH `SKR Octopus Pro V1.1` with STM32H723ZET6 | 1 | Arm Cortex-M7 up to 550 MHz (configured at 400 MHz in `MotionFirmware`), 512 KB Flash, 564 KB RAM (`ST DS13313`, external, not bundled in repo) |
| **Stepper Drivers** | TMC2240 Stepper Driver | BIGTREETECH (BTT) / MKS TMC2240 v1.0 (SPI Mode) | 3 | 4.5–36 V DC (`VS` abs max 41 V), up to 3.0 A peak / 2.1 A RMS (`R_REF = 12 kΩ`, `ADI TMC2240 Datasheet` Rev. 2, pp. 1, 11, 46–48; `BTT TMC2240 v1.0 User Manual` p. 4); sockets `MOTOR0` (X), `MOTOR1` (Z), `MOTOR2_1` ($\theta$) on shared `SPI1` |
| **Position Feedback** | Magnetic Rotary Encoders | ams-OSRAM / Infineon `AS5600` Breakout Module | 2 | 12-bit contactless rotary encoder (4096 counts/rev, ±1° system INL, fixed 7-bit I2C `0x36`; `ams/Infineon AS5600 Datasheet` v1-06, pp. 8, 10), dual hardware I2C buses (`I2C4` on `PB6`/`PB7` `J43` + `J35` 3.3 V for X, `I2C1` on `PB8`/`PB9` `J73` for Z) |
| **Proximity Sensor** | 3-Wire Inductive Proximity Sensor | 5V NPN/PNP Inductive Sensor | 1 | Connect through the board's dedicated `PROBE` input (`PC5`, `EL357C` optocoupler; internal pull-down on `PC5` documented in `BTT_Octopus_pro_EN.pdf` V1.0 manual §2.7, p. 13 — verify on V1.1) |
| **Motors** | Bipolar Stepper Motors | NEMA 17 (1.5 A - 1.8 A/phase) | 2 | $1.8^\circ$ step angle (200 full steps/rev) |
| **Pneumatics** | Vacuum Generator / Ejector | Venturi Vacuum Ejector + Solenoid Valve (12V/24V) | 1 | Fast-response vacuum pull and blow-off release |
| **Power Supply** | Industrial SMPS | 24V DC, 10A (240W) | 1 | Powers stepper drivers, PLC, and solenoid valves |
| **Logic Supply** | Step-down Regulators | 24V ➔ 5V (3A) and 5V/24V ➔ 3.3V | 1 set | Powers auxiliary 5V loads and 3.3V logic/sensors as required |
| **Vision Camera** | Overhead Inspection Camera | USB 2.0 / USB 3.0 Industrial Webcam | 1 | 1080p @ 30 FPS, fixed focal length, overhead perpendicular mount |
| **Conveyor PLC** | Programmable Logic Controller| OMRON CP2E / CP1E | 1 | Relay/Transistor outputs for AC/DC conveyor motor & interlocks |

---

## 4. Pneumatic & Solenoid Gripper Control

The vacuum suction subsystem is driven by the STM32 via an optocoupled MOSFET / relay module:

```text
    STM32 GPIO (3.3V) ➔ Optocoupler (PC817) ➔ Power MOSFET (IRFZ44N / Relay) ➔ 24V Solenoid Valve ➔ Vacuum Generator
```

- **Pick Action:** Solenoid valve energized $\to$ Venturi generator creates vacuum $\to$ Suction cup secures capacitor.
- **Drop/Sort Action:** Solenoid valve de-energized $\to$ Atmospheric bleed valve opens $\to$ Capacitor drops into sorting bin.
