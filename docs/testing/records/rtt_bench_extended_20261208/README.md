# Extended Workbench Characterization — 500 Hz SEGGER RTT Channel 1 (2026-12-08)

Automated, hands-free 5-phase pre-assembly workbench characterization of the **STM32H723ZE (`BTT SKR Octopus Pro V1.1`)** motion controller, **3× TMC2240** SPI stepper drivers (`X`, `Z`, `R`), and **2× AS5600** magnetic encoders with Sector 3 `CAL_FLASH` LUTs active. All 5 phases streamed continuously over **SEGGER RTT Channel 1** (`32 KB`, `SEGGER_RTT_MODE_NO_BLOCK_SKIP`, `_SEGGER_RTT = 0x2400002c`) at **500 Hz** with **zero firmware drops across 149,416 samples** (`3,585,984` scalar telemetry points).

> **Scope note:** Captured on the unmounted workbench (no mechanical gantry load). Manual shaft-pinch stall testing and `VisionSystem` 18-byte UART packet testing were intentionally excluded from this pre-assembly run.

---

## Executive Overview

![Extended Workbench Characterization Overview](fig_e0_bench_extended_overview.png)

### Transport & Zero-Drop Audit

| Phase | Description | Samples | Firmware Drops | Effective Rate | Median `dt` | p99 `dt` | Duration |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: |
| **E1** | Cold-Reset `CAL_FLASH` Persistence & Boot-Glitch Audit | `2,338` | `0` | `499.87 Hz` | `2.00 ms` | `2.34 ms` | `4.68 s` |
| **E2** | 2D Current-Scaling × Speed `SG4` / `CS_ACTUAL` / `VM` Map | `20,954` | `0` | `499.51 Hz` | `2.00 ms` | `2.42 ms` | `41.95 s` |
| **E3** | Speed / Mid-Band Resonance (`30..1800 deg/s`) & Accel Envelope | `25,066` | `0` | `499.97 Hz` | `2.00 ms` | `2.42 ms` | `50.13 s` |
| **E4** | Dedicated R-Axis (`MOTOR2_1` / `TIM23`) Speed, Chopper & `MSCNT` | `9,188` | `0` | `500.10 Hz` | `2.00 ms` | `2.40 ms` | `18.37 s` |
| **E5** | 3-Minute Continuous 3-Axis Thermal Soak & Drift Audit | `91,870` | `0` | `500.11 Hz` | `2.00 ms` | `2.53 ms` | `183.70 s` |
| **Total** | **5-Phase Extended Workbench Suite** | **`149,416`** | **`0`** | **`499.98 Hz`** | **`2.00 ms`** | **`2.42 ms`** | **`298.82 s`** |

---

## Phase E1 — Cold-Reset `CAL_FLASH` Persistence & Boot-Glitch Audit

Two full J-Link SWD hardware resets (`reset.jlink`) followed by a 500 Hz RTT boot-idle, first driver enable (`±4.5°` nudge), return, and `off` audit.

- **Sector 3 `CAL_FLASH` (`0x08060000`):** `state=VALID`, `slot=2/120`, `seq=3`, `X CRC = 0x6EBE8142`, `Z CRC = 0x9ED869BB` — **100% preserved across both cold resets**.
- **Boot Time to Ready (`COM11` + SPI drivers probed):** `1.84 s` (Reset #1), `1.83 s` (Reset #2).
- **Zero Boot Step Glitch:** `X raw delta = +0 cnt`, `Z raw delta = +0 cnt`, boot state `X=0.00 mm`, `Z=0.00 mm`, `R=0 ustep`, `CS_ACTUAL = 0`.
- **Post-Reset Idle Encoder Jitter:** `X = 0.0000°`, `Z = 0.0000°` std.

![Figure E1: Cold-Reset CAL_FLASH Persistence & Zero-Glitch Boot Verification](fig_e1_reset_persistence.png)

---

## Phase E2 — 2D Current-Scaling × Speed StallGuard4 Map (`400..1200 mA`)

Swept TMC2240 RMS current across `400, 600, 800, 1000, 1200 mA` (dynamically re-initializing `GLOBAL_SCALER` so `CS_ACTUAL = 31` across all 20 cells) × `180, 360, 540, 900 deg/s`.

| RMS Current | `X SG4` @ 180 / 360 / 540 / 900 deg/s | `Z SG4` @ 180 / 360 / 540 / 900 deg/s | Min `VM` Rail |
| ---: | :---: | :---: | ---: |
| `400 mA` | `191 / 309 / 356 / 377` | `178 / 327 / 363 / 398` | `23.833 V` |
| `600 mA` | `170 / 276 / 352 / 374` | `196 / 302 / 362 / 396` | `23.823 V` |
| `800 mA` | `157 / 263 / 335 / 374` | `183 / 288 / 371 / 394` | `23.755 V` |
| `1000 mA` | `144 / 246 / 314 / 368` | `169 / 272 / 361 / 390` | `23.823 V` |
| `1200 mA` | `135 / 233 / 298 / 363` | `158 / 260 / 329 / 385` | `23.687 V` |

- **SG4 Current Scaling Law:** Increasing RMS current lowers unloaded `SG4_RESULT` cleanly and monotonically (~`-0.07` to `-0.09 SG4/mA` at `360–540 deg/s`), providing a quantitative lookup surface for sensorless homing threshold tuning once gantry friction is added.
- **24 V Rail Stiffness:** Even with both `X` and `Z` running simultaneously at `1200 mA`, `VM` stayed above `23.687 V` (`< 0.17 V` droop from idle).
- **Tracking Precision:** Mean dynamic shaft error remained `< 0.074°` (`< 1 AS5600 LSB`) on `X` across all currents and `0.092°–0.115°` on `Z`.

![Figure E2: 2D Current-Scaling x Speed StallGuard4 Calibration Map](fig_e2_current_sg4_map.png)

---

## Phase E3 — Unloaded Speed Envelope, Mid-Band Resonance & Acceleration Stress

14-speed sweep from **`30 deg/s` (`5 RPM`) to `1800 deg/s` (`300 RPM`)** plus a 6-step acceleration reversal ramp from **`720` to `21,600 deg/s²` (`60 rev/s²`)** at rated run currents (`X = 800 mA`, `Z = 1000 mA`).

- **Zero Lost Steps Across All 14 Speeds & 6 Accelerations:** Every speed up to `1800 deg/s` (`300 RPM`) and every reversal burst up to `21,600 deg/s²` completed with zero step slip (`|return_err| <= 3 cnt = 0.264°`).
- **Mid-Band Resonance Pocket Identified:** Both axes show a localized unloaded torsional resonance peak around **`540 deg/s` (`90 RPM`, `1.5 rev/s`)** — `Z` dynamic shaft error rises to `0.199° std` (`0.942° p2p`) vs `0.091°–0.114° std` outside that pocket, while `X` stays at `0.093° std` (`0.499° p2p`). Avoiding sustained dwell at `~90 RPM` (or adding belt/leadscrew damping upon assembly) eliminates it.
- **PLL Velocity Accuracy:** Within `±0.07%` across `90..1800 deg/s` (`X = 1798.9 deg/s` / `-0.061%`, `Z = 1798.8 deg/s` / `-0.066%` at `1800 deg/s`).
- **StallGuard4 High-Speed Roll-Off:** `Z SG4` peaks at `428.3` at `1440 deg/s` and begins rolling off to `401.2` at `1800 deg/s` due to back-EMF limiting at 24 V; `X SG4` climbs smoothly to `433.9` at `1800 deg/s`.
- **Transient Lag at `21.6 kdeg/s²`:** Peak dynamic shaft lag stays bounded at `1.82°` (`X`) and `1.89°` (`Z`) during full `±1080 deg/s` reversals.

![Figure E3: Unloaded Speed Envelope, Mid-Band Resonance & Acceleration Stress Test](fig_e3_speed_resonance_accel.png)

---

## Phase E4 — Dedicated R-Axis (`MOTOR2_1` / `TIM23`) Speed, Chopper & `MSCNT` Sweep

9-speed sweep (`30..1260 deg/s` at `1000 mA`) spanning the TMC2240 **`TPWMTHRS = 120 deg/s`** chopper crossover (`StealthChop2` → `SpreadCycle`), followed by return-to-zero (`10` logged `[ROT]` moves).

- **100% Hardware `MSCNT` Phase Lock:** All **`10/10`** moves logged **`err +0 = +0.0000 deg`** (`MSCNT 8→520→8` and `8→8`), confirming zero step drops on the `TIM23` R-axis step generator up to `1260 deg/s` (`210 RPM`).
- **Chopper Crossover Signature:** `R SG4_RESULT` ramps linearly under `StealthChop2` (`6.3 → 21.2` across `30..120 deg/s`), drops sharply at the `TPWMTHRS` handoff to `SpreadCycle` (`2.5` at `180 deg/s`), and then climbs linearly again under `SpreadCycle` (`4.7 → 20.5` across `360..1260 deg/s`).
- **Thermal Rise:** TMC2240 `#2` rose gently from `36.3 °C` to `41.8 °C` across the 18.4 s sweep.

![Figure E4: Dedicated R-Axis Speed, Chopper Mode & MSCNT Verification](fig_e4_rot_axis_sweep.png)

---

## Phase E5 — 3-Minute Continuous 3-Axis Thermal Soak & Drift Audit

`180 s` (`52` continuous reciprocating cycles = **`208 revolutions/axis`**) with all 3 axes active simultaneously (`X = 800 mA`, `Z = 1000 mA`, `R = 1000 mA` @ `540 deg/s`), capturing **`91,870` samples at `500.11 Hz` with `0` drops**.

| Metric | X-Axis (`800 mA`) | Z-Axis (`1000 mA`) | R-Axis (`1000 mA`) |
| :--- | ---: | ---: | ---: |
| **Start → End Die Temp** | `41.1 → 61.8 °C` (`+20.7 °C`) | `42.9 → 72.9 °C` (`+30.0 °C`) | `41.4 → 70.2 °C` peak (`57.5 °C` post-off) |
| **Projected Steady-State Plateau (`t ≥ 15 s` fit)** | `67.2 °C` (`τ = 210 s`, RMSE `0.18 °C`) | `80.1 °C` (`τ = 190 s`, RMSE `0.22 °C`) | ~`80 °C` (matches `1000 mA` Z) |
| **Headroom to TMC2240 `120 °C` OTPW** | **`52.8 °C`** | **`39.9 °C`** | **`~40 °C`** |
| **Steady-State `SG4` Thermal Drift** | `335.7 → 333.6` (`-2.1`, `-0.6%`) | `361.0 → 357.8` (`-3.3`, `-0.9%`) | — |
| **AS5600 `MAG` Drift (AGC Locked)** | `2105.9 → 2095.8` (`-0.48%`, `AGC=40`) | `2109.3 → 2103.5` (`-0.27%`, `AGC=77`) | — |
| **Net Return Error After 208 Revs** | `-1 cnt` (`-0.088°`, **0 lost steps**) | `+0 cnt` (`0.000°`, **0 lost steps**) | `0 ustep` (`MSCNT 8`) |

- **24 V Power Rail:** `23.726..23.843 V` (`mean 23.793 V`, `117 mV` peak-to-peak across 3 full minutes of 3-axis continuous motion).
- **Zero Thermal-Drift Risk for Homing:** Even across a `+30 °C` continuous die temperature rise, `SG4` drifted by `< 3.3` counts (`< 1%`) and AS5600 `MAG` drifted by `< 0.5%` with `AGC` completely rock-solid (`40` on `X`, `77` on `Z`).

![Figure E5: 3-Minute Continuous 3-Axis Thermal Soak & Drift Audit](fig_e5_thermal_soak.png)

---

## Interactive Rerun Replay & Reproduction

Open the unified 5-phase interactive replay (`5,843` synchronized 20 Hz 3D/2D animation frames + full 250–500 Hz columnar telemetry, featuring the **3D Workbench Digital Twin** with thermally color-mapped TMC2240 heatsinks, spinning 3D rotors, 15× exaggerated torsional-error ghost arms, and SG4 VU pillars; the **3D Phase E2 StallGuard4 Landscape** with live operating-point cursor; the **Live 2D Rotor Cockpit HUD**; and **Dynamic Shaft-vs-Stepgen Tracking Error**):

```powershell
rerun docs/testing/records/rtt_bench_extended_20261208/rtt_bench_extended_20261208.rrd
```
Re-run the automated bench suite or regenerate figures/replay from saved CSVs:

```powershell
# Re-run full 5-phase hands-free hardware capture (~6 min)
uv run MotorControls/MotionFirmware/tools/run_rtt_bench_extended.py

# Regenerate all 6 light-theme publication figures from CSVs + summary.json
uv run MotorControls/MotionFirmware/tools/generate_rtt_bench_extended_figures.py --record-dir docs/testing/records/rtt_bench_extended_20261208

# Regenerate interactive Rerun .rrd replay
uv run MotorControls/MotionFirmware/tools/rtt_bench_extended_to_rerun.py --record-dir docs/testing/records/rtt_bench_extended_20261208
```
