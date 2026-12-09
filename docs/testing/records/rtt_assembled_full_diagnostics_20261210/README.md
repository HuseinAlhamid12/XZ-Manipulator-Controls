# Full Assembled XZ-Manipulator Diagnostics — 500 Hz SEGGER RTT Channel 1 (2026-12-10)

End-to-end, hands-free 6-phase loaded characterization of the **fully assembled XZ-Manipulator** driven by the **STM32H723ZE (`BTT SKR Octopus Pro V1.1`)** motion controller, **3× TMC2240** SPI stepper drivers (`X` GT2 40 mm/rev, `Z` T8×8 leadscrew 8 mm/rev, `R` `MOTOR2_1` / `TIM23` rotary gripper), and **2× AS5600** 12-bit magnetic encoders with Sector 3 `CAL_FLASH` harmonic LUTs active. All 6 phases streamed continuously over **SEGGER RTT Channel 1** (`32 KB`, `SEGGER_RTT_MODE_NO_BLOCK_SKIP`, `_SEGGER_RTT = 0x2400002c`) at **500 Hz** with **zero firmware drops across 218,007 samples** (`5,232,168` scalar telemetry values).

---

## Executive Overview

![Full 6-Phase Assembled XZ-Manipulator Diagnostic Overview](fig_a0_assembled_overview.png)

### Transport & Zero-Drop Audit

| Phase | Description | Samples | Firmware Drops | Effective Rate | Median `dt` | p99 `dt` | Duration |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: |
| **A1** | 3× 2-End StallGuard4 Homing & Mechanical Span Repeatability | `36,982` | `0` | `498.77 Hz` | `2.00 ms` | `2.43 ms` | `74.14 s` |
| **A2** | Loaded Full-Stroke Closed-Loop Tracking, Gravity & Backlash | `25,662` | `0` | `500.13 Hz` | `2.00 ms` | `2.33 ms` | `51.31 s` |
| **A3** | Loaded Speed & Acceleration Envelope (Inside Soft Limits) | `41,085` | `0` | `499.52 Hz` | `2.00 ms` | `2.33 ms` | `82.25 s` |
| **A4** | Coordinated 3-Axis Pick-and-Place Cycles (`X + Z + R`, 6×) | `46,849` | `0` | `500.12 Hz` | `2.00 ms` | `2.33 ms` | `93.67 s` |
| **A5** | 2-Minute Continuous Loaded 3-Axis Thermal & Endurance Soak | `62,338` | `0` | `500.11 Hz` | `2.00 ms` | `2.33 ms` | `124.65 s` |
| **A6** | Loaded Standstill PWM EMI (`HOLD` vs `OFF`) & Z Gravity Hold | `5,091` | `0` | `500.06 Hz` | `2.00 ms` | `2.33 ms` | `10.18 s` |
| **Total** | **6-Phase Assembled XZ-Manipulator Suite** | **`218,007`** | **`0`** | **`499.78 Hz`** | **`2.00 ms`** | **`2.35 ms`** | **`436.20 s`** |

---

## Live Hardware Discovery & In-Situ Z LUT Remediation

During the initial assembled diagnostic pass, Phases A1, A2, and the full X-axis envelope (`30..250 mm/s`) passed cleanly, but the Z-axis tripped `STEP_LOSS` (`32 µsteps` = `0.080 mm`) repeatedly near `73.15–73.19 mm` on downward moves despite zero actual step loss (`SG4` stayed flat at `375.5` UP / `384.4` DN).

500 Hz RTT telemetry (`z_raw` vs. `z_uncal`) revealed that the pre-assembly Dec 8 Z LUT (`0x9ED869BB`) was phase-shifted relative to the assembled Z-axis magnet orientation after mechanical assembly, amplifying the 2nd harmonic (`0.423° → 0.582°`) to `0.505°` RMS (`2.000°` p2p) and biasing `enc_ratio`.

Running an in-situ **`cal_lut z 8`** directly on the assembled gantry resolved this permanently and persisted the new LUT to Sector 3 `CAL_FLASH` (`slot=3/120`, `seq=4`, `CRC=0x42CEDC00`, `monotone=1`):

| Z-Axis AS5600 Metric | Stale Dec 8 LUT (`0x9ED869BB`) | Uncalibrated (Assembled) | Post In-Situ `cal_lut z 8` (`0x42CEDC00`) | Improvement |
| :--- | ---: | ---: | ---: | ---: |
| **360° INL Peak-to-Peak** | `2.000°` (`44.4 µm`) | `1.526°` (`33.9 µm`) | **`0.106°` (`2.35 µm`)** | **14.4×** (vs. uncal) / **18.9×** (vs. stale) |
| **360° INL RMS** | `0.505°` (`11.2 µm`) | `0.422°` (`9.4 µm`) | **`0.044°` (`0.98 µm`)** | **9.6×** (vs. uncal) / **11.5×** (vs. stale) |
| **CW/CCW Hysteresis** | — | — | **`0.104°` (`2.3 µm`)** | — |
| **Assembled Suite Faults** | False `STEP_LOSS` @ `73.2 mm` | — | **`0` faults across all 6 phases** | **100% resolved** |

---

## Unloaded Bench (Dec 8) vs. Assembled Gantry (Dec 10) Comparison

| Metric | Unloaded Bench (`2026-12-08`) | Assembled XZ-Manipulator (`2026-12-10`) | Physical Takeaway |
| :--- | ---: | ---: | :--- |
| **X Dynamic Error @ 90 RPM** | `0.093°` RMS | `0.089°` (`+X`) / `0.106°` (`-X`) RMS | Belt & carriage inertia smoothly damped |
| **Z Dynamic Error @ 90 RPM** | `0.199°` RMS (resonance pocket) | **`0.080°` UP / `0.066°` DN** (`1.77 / 1.47 µm`) | **Leadscrew nut + carriage gravity eliminates 90 RPM resonance (-60% to -67%)** |
| **Peak Loaded Speed Tested** | `300 RPM` (unloaded) | **X `250 mm/s` (`375 RPM`), Z `30 mm/s` (`225 RPM`)** | Zero step loss; `1.55°` margin to `3.6°` watchdog |
| **Z Gravity Load Asymmetry (`ΔSG4`)** | `~0` (horizontal bench) | **`+9.27 SG4`** (`374.7` UP vs. `384.0` DN) | Clean, repeatable vertical gravity torque signature |
| **TMC2240 Thermal Plateau (`T∞`)** | X `67.2 °C`, Z `80.1 °C` (3-min soak) | **X `60.1 °C`, Z `78.2 °C`** (2-min loaded soak) | **`41.8 °C` margin** to `120 °C` OTPW under continuous loaded cycles |
| **24 V Bus Rail (`VM`)** | `23.73..23.84 V` | **`23.77..23.87 V`** (`mean 23.82 V`) | `< 110 mV` p2p droop under 3-axis loaded motion |
| **AS5600 `AGC` Lock** | `X=40`, `Z=77` | **`X=41..41`, `Z=66..68`** | Rock-solid magnetic airgap across full stroke and thermal soak |

---

## Phase A1 — 3× 2-End StallGuard4 Homing & Mechanical Span Repeatability

Three consecutive full 2-end sensorless homing cycles (`Z` MAX→MIN @ `12 mm/s`, `600 mA`; `X` MIN→MAX @ `60 mm/s`, `500 mA`) verifying hard-stop `SG4` drop margins, calibrated soft limits, and automatic encoder-to-stepgen ratio calibration.

| Axis | Cycle 1 / 2 / 3 Travel (Encoder) | Mean Travel | Repeatability (`1σ` / Range) | Stepgen Mean | Soft Limits | Calibrated `enc_ratio` (Nominal `1.2800`) |
| :--- | :---: | ---: | ---: | ---: | :---: | ---: |
| **Z (T8×8)** | `93.64 / 93.64 / 93.67 mm` | `93.65 mm` | **`14.1 µm`** (`30.0 µm`) | `93.80 mm` | `5.00..88.67 mm` | **`1.2795`** (`99.96%`) |
| **X (GT2)** | `223.76 / 224.29 / 223.99 mm` | `224.01 mm` | **`217.0 µm`** (`530.0 µm`) | `223.97 mm` | `10.00..213.99 mm` | **`1.2789`** (`99.91%`) |

- **Hard-Stop `SG4` Drop Margins (Cycle #1–#3):** `Z UP` `328 → 147–162` (`-51%` to `-55%`), `Z DN` `342 → 210–223` (`-35%` to `-38%`), `X MIN` `341–347 → 98–159` (`-54%` to `-71%`), `X MAX` `350–355 → 160–248` (`-29%` to `-55%`).
- **Sector 3 `CAL_FLASH` Verified Active:** `X CRC = 0x6EBE8142`, `Z CRC = 0x42CEDC00`.

![Figure A1: 2-End StallGuard4 Homing & Mechanical Span Repeatability](fig_a1_homing_repeatability.png)

---

## Phase A2 — Loaded Full-Stroke Closed-Loop Tracking, Gravity & Backlash

Full-stroke traverses (`Z` `10↔80 mm` @ `20 mm/s`, `X` `30↔194 mm` @ `150 mm/s`) followed by 3× bidirectional midpoint approaches (`Z = 46.87 mm`, `X = 111.86 mm`) to separate gravity load asymmetry, unidirectional repeatability, and mechanical backlash.

| Axis & Direction | Steady `SG4` (`mean ± 1σ`) | Steady Tracking Error (`1σ`) | Tracking Error (`p2p`) | Peak Transient Lag | Midpoint Unidir `1σ` | Bidirectional Hysteresis |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: |
| **Z UP** (vs. gravity) | `374.68 ± 2.49` | **`1.86 µm`** (`0.0837°`) | `10.78 µm` (`0.485°`) | `1.666°` (`0.037 mm`) | `0.0 µm` (3/3 hits `46.87`) | **`1.95 µm`** (1 AS5600 LSB) |
| **Z DN** (with gravity) | `383.95 ± 2.47` (`+9.27`) | **`1.37 µm`** (`0.0617°`) | `8.75 µm` (`0.394°`) | `1.773°` (`0.039 mm`) | `0.0 µm` (3/3 hits `46.87`) | |
| **X +POS** (away post) | `404.80 ± 4.07` | **`10.56 µm`** (`0.0950°`) | `58.98 µm` (`0.531°`) | `1.857°` (`0.206 mm`) | `0.0 µm` (3/3 hits `111.86`) | **`9.77 µm`** (1 AS5600 LSB) |
| **X -NEG** (toward post) | `404.04 ± 3.74` (`-0.76`) | **`9.95 µm`** (`0.0895°`) | `57.81 µm` (`0.520°`) | `1.633°` (`0.181 mm`) | `0.0 µm` (3/3 hits `111.86`) | |

- **Quantization-Limited Backlash:** Both axes achieved **`0.0 µm` unidirectional repeatability** and **exact 1-LSB bidirectional hysteresis** (`1.95 µm` on Z T8×8 gravity-preloaded nut; `9.77 µm` on X GT2 belt + closed-loop settle trim).
- **Full-Stroke Magnetic Integrity:** `X MAG = 2061..2089` (`AGC = 41..41`), `Z MAG = 2052..2117` (`AGC = 66..68`).

![Figure A2: Loaded Full-Stroke Closed-Loop Tracking, Gravity Asymmetry & Backlash](fig_a2_closed_loop_tracking.png)

---

## Phase A3 — Loaded Speed & Acceleration Envelope (Inside Calibrated Soft Limits)

Bidirectional speed and acceleration sweep covering **12 X-axis legs (`30..250 mm/s`, `45..375 RPM`, `400..3000 mm/s²`)** and **10 Z-axis legs (`6..30 mm/s`, `45..225 RPM`, `100..450 mm/s²`)** inside calibrated soft limits. **All 22/22 legs passed with zero `STEP_LOSS` faults.**

| Axis | Linear Speed | Motor RPM | Accel | Dir 1 (`+X`/`UP`) `SG4` / Err `1σ` / Peak Lag | Dir 2 (`-X`/`DN`) `SG4` / Err `1σ` / Peak Lag | Velocity Error |
| :--- | ---: | ---: | ---: | :---: | :---: | ---: |
| **X** | `30 mm/s` | `45 RPM` | `400 mm/s²` | `206.7` / `9.43 µm` (`0.085°`) / `1.36°` | `209.1` / `9.30 µm` (`0.084°`) / `1.28°` | `-0.009%` |
| **X** | `60 mm/s` | `90 RPM` | `800 mm/s²` | `325.3` / `9.91 µm` (`0.089°`) / `1.77°` | `327.2` / `11.82 µm` (`0.106°`) / `1.81°` | `-0.009%` |
| **X** | `100 mm/s` | `150 RPM` | `1200 mm/s²` | `367.4` / `8.32 µm` (`0.075°`) / `1.90°` | `369.8` / `8.54 µm` (`0.077°`) / `1.87°` | `-0.015%` |
| **X** | `150 mm/s` | `225 RPM` | `1500 mm/s²` | `406.2` / `10.85 µm` (`0.098°`) / `1.90°` | `406.3` / `10.26 µm` (`0.092°`) / `2.05°` | `-0.032%` |
| **X** | `200 mm/s` | `300 RPM` | `2200 mm/s²` | `428.0` / `14.59 µm` (`0.131°`) / `1.92°` | `428.4` / `17.68 µm` (`0.159°`) / `1.92°` | `-0.047%` |
| **X** | **`250 mm/s`** | **`375 RPM`** | **`3000 mm/s²`** | **`445.9` / `15.75 µm` (`0.142°`) / `2.05°`** | **`446.3` / `13.94 µm` (`0.126°`) / `1.80°`** | `-0.055%` |
| **Z** | `6 mm/s` | `45 RPM` | `100 mm/s²` | `213.7` / `1.73 µm` (`0.078°`) / `1.17°` | `214.7` / `1.64 µm` (`0.074°`) / `1.23°` | `+0.001%` |
| **Z** | `12 mm/s` | `90 RPM` | `160 mm/s²` | `314.5` / `1.77 µm` (`0.080°`) / `1.58°` | `323.5` / `1.47 µm` (`0.066°`) / `1.60°` | `-0.004%` |
| **Z** | `18 mm/s` | `135 RPM` | `240 mm/s²` | `362.7` / `2.09 µm` (`0.094°`) / `1.87°` | `371.3` / `1.83 µm` (`0.082°`) / `1.98°` | `+0.000%` |
| **Z** | `24 mm/s` | `180 RPM` | `320 mm/s²` | `392.7` / `1.96 µm` (`0.088°`) / `1.88°` | `401.3` / `1.79 µm` (`0.080°`) / `1.87°` | `-0.009%` |
| **Z** | **`30 mm/s`** | **`225 RPM`** | **`450 mm/s²`** | **`413.7` / `2.13 µm` (`0.096°`) / `1.94°`** | **`422.4` / `1.87 µm` (`0.084°`) / `1.84°`** | `-0.010%` |

- **Watchdog Headroom:** Maximum transient shaft lag across all 22 loaded moves was **`2.05°`** (`X` @ `250 mm/s`, `3000 mm/s²`) and **`1.98°`** (`Z` @ `18 mm/s`), maintaining a **`1.55°` (`43%`) safety margin** below the firmware `3.6°` (2-fullstep) `STEP_LOSS` threshold.
- **Gravity Signature Consistency:** Across `12..30 mm/s`, Z exhibits a rock-steady `ΔSG4 = +8.6..+9.0` between downward (gravity-assisted) and upward (gravity-opposed) travel.

![Figure A3: Loaded Speed & Acceleration Envelope](fig_a3_loaded_speed_envelope.png)

---

## Phase A4 — Coordinated 3-Axis Pick-and-Place Cycles (`X + Z + R`)

Six complete simulated capacitor pick-and-place cycles exercising coordinated `X`, `Z`, and arbitrary continuous `R` gripper orientation moves (`45.0° → 135.0° → 213.3° → 317.5° → 180.0° → 0.0°`).

- **Cycle Time & Throughput:** `14.91, 14.94, 15.01, 15.01, 15.00, 15.02 s` → mean **`14.98 s`** (**`4.0 picks/min`**, cycle jitter `< 0.11 s`).
- **100% Hardware `MSCNT` Phase Lock on `R`:** All **`6/6`** `R`-axis moves logged **`err +0 = +0.0000 deg`** (`MSCNT 8→264→776→648→104→8→8`); `R` TMC2240 die rose `37.4 → 48.5 °C`.
- **Structural Cross-Axis Decoupling:** Stationary encoder RMS during orthogonal-axis motion was **`0.0352°` (`0.78 µm`)** on `Z` during `X` moves and **`0.0020°` (`0.22 µm`)** on `X` during `Z` moves — sub-micron structural rigidity.
- **24 V Bus Integrity:** `23.785..23.872 V` (`mean 23.829 V`, `87 mV` p2p across simultaneous 3-axis motion).

![Figure A4: Coordinated 3-Axis Pick-and-Place Cycles](fig_a4_3axis_pick_place.png)

---

## Phase A5 — 2-Minute Continuous Loaded 3-Axis Thermal & Endurance Soak

Continuous loaded 3-axis reciprocating endurance soak (`124.6 s`, **19 full 3-axis cycles**, total loaded travel **`X = 5.42 m`, `Z = 2.23 m`**) streaming **`62,338` samples at `500.11 Hz` with `0` drops** and **zero faults**.

| Metric | X-Axis (`GT2`, `150 mm/s`) | Z-Axis (`T8×8`, `20 mm/s`) | R-Axis (`TIM23`) |
| :--- | ---: | ---: | ---: |
| **Start → End Die Temp** | `55.3 → 56.8 °C` (`+1.5 °C`) | `59.7 → 72.9 °C` (`+13.2 °C`) | `53.3 → 60.3 °C` peak (`56.1 °C` post) |
| **Projected Steady-State `T∞`** | `60.1 °C` (`τ = 120 s`) | `78.2 °C` (`τ = 175 s`, RMSE `0.19 °C`) | `~65 °C` |
| **Margin to `120 °C` OTPW** | **`59.9 °C`** | **`41.8 °C`** | **`~55 °C`** |
| **Cycle-Mean `SG4` Drift** | `405.4 → 404.5` (`-0.9`, `-0.22%`) | `UP 374.6 → 372.3` (`-2.3`), `DN 383.1 → 381.0` (`-2.1`) | — |
| **AS5600 `MAG` & `AGC`** | `2073 → 2066` (`AGC = 41..41`) | `2093 → 2074` (`AGC = 68..68`) | — |
| **Stationary Net Return Error** | **`0 cnt` (`0.0 µm`)** | **`+3 cnt` (`+5.86 µm`)** | `0 ustep` (`MSCNT 8`) |

- **24 V Rail Stability:** `23.765..23.862 V` (`mean 23.821 V`, `97 mV` p2p).
- **Zero Thermal Drift Risk:** Across 19 loaded cycles and `+13.2 °C` die rise on Z, `SG4` drifted by `< 0.6%` (`-2.3` counts) and both AS5600 AGC loops remained locked to a single code (`41` on X, `68` on Z).

![Figure A5: 2-Minute Continuous Loaded 3-Axis Thermal & Endurance Soak](fig_a5_loaded_thermal_soak.png)

---

## Phase A6 — Loaded Standstill PWM EMI Audit & Z-Leadscrew Gravity Self-Locking

Mid-stroke standstill recording (`5 s` energized `HOLD` at `CS_ACTUAL = 15`, then instantaneous `off` to `CS_ACTUAL = 0` for `5 s`) testing StealthChop2 PWM EMI coupling into the AS5600 and proving mechanical self-locking of the vertical T8×8 leadscrew under full cantilevered X-carriage weight.

| Condition | X Jitter `1σ` | Z Jitter `1σ` | `HOLD → OFF` Linear Shift | Self-Locking Audit (`< 250 µm`) |
| :--- | ---: | ---: | ---: | :---: |
| **`HOLD` (`CS = 15`)** | `0.0043°` (`0.48 µm`) | `0.0439°` (`0.98 µm`) | — | — |
| **`OFF` (`CS = 0`)** | `0.0077°` (`0.85 µm`) | **`0.0000°` (`0.00 µm`)** | **Z: `-11.72 µm`** (`-0.527°` / `-6 cnt`), **X: `-29.30 µm`** (`-0.264°` / `-3 cnt`) | **PASS (`-11.7 µm` << `250 µm`)** |

- **Self-Locking Verified:** De-energizing all coils mid-stroke produced only a **`-11.72 µm`** elastic settling step on Z (zero continued creep over the 5 s `OFF` window; `0.00 µm` jitter after settle) — confirming the assembled T8×8 leadscrew is **100% mechanically self-locking** on power loss or E-stop.
- **Sub-Micron EMI Floor:** StealthChop2 PWM hold current adds `< 1.0 µm` (`0.044°`) broadband noise on Z and `< 0.5 µm` (`0.004°`) on X, with zero narrowband tonal spikes in the 0–250 Hz Welch PSD.

![Figure A6: Loaded Standstill PWM EMI Audit & Z-Leadscrew Gravity Self-Locking](fig_a6_standstill_gravity_hold.png)

---

## Interactive 3D CAD Rerun Replay & Reproduction

Open the unified 6-phase interactive `.rrd` replay (`38.3 MiB`, **full 500 Hz** on all 10 kinematic, PLL velocity, StallGuard4, and following-error channels, lossless 25 Hz on slow-polled SPI/I2C channels, and **`8,723` synchronized 20 Hz 3D Siemens NX CAD digital-twin animation frames** built from `Hardware/CAD/FullAsm.stpx` with spinning T8×8 leadscrew, gliding Z boom, sliding X saddle, counter-rotating meshing 20T gold spur gears + yawing hexagonal gripper, soft-limit wireframe, live amber nozzle trail, and thermally color-mapped TMC2240 heatsinks):

```powershell
rerun docs/testing/records/rtt_assembled_full_diagnostics_20261210/rtt_assembled_full_diagnostics_20261210.rrd
```

Re-run the automated assembled diagnostics suite on hardware or regenerate the CAD GLB sub-assemblies, all 7 figures, and `.rrd` offline from the archived STEP files and CSVs:

```powershell
# Run full 6-phase assembled hardware capture over COM11 + J-Link RTT Ch 1 (~8 min)
uv run MotorControls/MotionFirmware/tools/run_rtt_assembled_diagnostics.py

# Regenerate all 7 light-theme publication PNGs from CSVs + summary.json
uv run MotorControls/MotionFirmware/tools/generate_rtt_assembled_figures.py

# Convert Siemens NX AP242 STEP assembly (Hardware/CAD/FullAsm.stpx) -> 6 kinematic GLBs
uv run MotorControls/MotionFirmware/tools/build_cad_glbs.py

# Rebuild the interactive 3D CAD Rerun .rrd replay from CSVs + summary.json + CAD GLBs
uv run MotorControls/MotionFirmware/tools/rtt_assembled_to_rerun.py
```
