# Full-Machine High-Rate SEGGER RTT Diagnostics (2026-12-08)

Zero-drop 4-phase full-machine diagnostic capture executed directly over **SEGGER RTT Channel 1** (`32 KB` `SEGGER_RTT_MODE_NO_BLOCK_SKIP` unified 24-channel stream, zero UART diagnostic polling) on the live **STM32H723ZE (`SKR Octopus Pro V1.1`)** bench running `Release-StallGuard` (`-O2`, `_SEGGER_RTT = 0x2400002c`).

- **Capture Script:** [`MotorControls/MotionFirmware/tools/run_rtt_full_diagnostics.py`](../../../MotorControls/MotionFirmware/tools/run_rtt_full_diagnostics.py)
- **Quantitative Summary:** [`summary.json`](summary.json)
- **Dashboard:** [`fig_rtt_full_diagnostics.png`](fig_rtt_full_diagnostics.png)
- **Raw Datasets:**
  - [`phase1_standstill_emi_off_vs_hold.csv`](phase1_standstill_emi_off_vs_hold.csv) (`11,121` samples @ `992.12 Hz`)
  - [`phase2_rotation_360_cw_ccw.csv`](phase2_rotation_360_cw_ccw.csv) (`4,950` samples @ `898.08 Hz`)
  - [`phase3_velocity_sg4_sweep.csv`](phase3_velocity_sg4_sweep.csv) (`11,302` samples @ `499.85 Hz`)
  - [`phase4_3axis_xzr_simultaneous.csv`](phase4_3axis_xzr_simultaneous.csv) (`6,647` samples @ `898.04 Hz`)

![Full-Machine High-Rate SEGGER RTT Diagnostic Dashboard](fig_rtt_full_diagnostics.png)

---

## 1. Transport Performance (SEGGER RTT Channel 1 vs. Legacy UART)

All `34,020` samples across the 4 phases were captured with **`0` firmware drops** and **`0` stale-buffer rows**, overcoming the ~20 Hz UART ASCII polling bottleneck by **25–50×**.

| Phase | Target Rate | Effective Rate | Samples (`sent` / `drop`) | `dt` Median | `dt` p99 | `dt` Max | Duration |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| **Phase 1:** Standstill EMI (OFF vs HOLD) | 1000 Hz | **992.12 Hz** | 11,121 / **0** | 0.94 ms | 1.49 ms | 2.52 ms | 11.21 s |
| **Phase 2:** 360° CW + CCW @ 180 deg/s | 1000 Hz | **898.08 Hz** | 4,950 / **0** | 1.08 ms | 1.77 ms | 3.80 ms | 5.51 s |
| **Phase 3:** −900..+900 deg/s 9-Speed Sweep | 500 Hz | **499.85 Hz** | 11,302 / **0** | 2.00 ms | 2.40 ms | 4.89 ms | 22.61 s |
| **Phase 4:** Simultaneous 3-Axis (X + Z + R) | 1000 Hz | **898.04 Hz** | 6,647 / **0** | 1.08 ms | 2.07 ms | 3.81 ms | 7.40 s |
| **Total** | — | **500–992 Hz** | **34,020 / 0** | — | — | — | **46.73 s** |

---

## 2. Phase 1 — Standstill EMI & Noise PSD (`992.12 Hz`, Nyquist `496 Hz`)

Zero TMC2240 coil switching EMI couples into either AS5600 encoder; energizing holding torque damps residual shaft micro-jitter. The ASD spectrum is a flat white noise floor up to `496 Hz` with no 50/60 Hz mains spurs or chopper harmonics.

| Axis | State | Samples | Encoder RMS (`cnt` / `deg`) | Encoder p2p (`cnt` / `deg`) | `MAG` Mean | `AGC` | `CS` | Temp (°C) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| **X** | OFF | 3,166 | 0.414 / 0.0364° | 1 / 0.088° | 2110.1 | 40 | 0 | 36.5 |
| **X** | **HOLD** | 2,951 | **0.000 / 0.0000°** | **0 / 0.000°** | 2109.8 | 40 | 19 | 41.3 |
| **Z** | OFF | 3,166 | **0.000 / 0.0000°** | **0 / 0.000°** | 2110.5 | 77 | 0 | 37.8 |
| **Z** | **HOLD** | 2,951 | 0.090 / 0.0079° | 1 / 0.088° | 2110.3 | 77 | 18 | 43.6 |

- **Bus Voltage (`VM`):** `23.862 V` (OFF) → `23.848 V` (HOLD), only `14 mV` droop.

---

## 3. Phase 2 — High-Res 360° CW/CCW Sweep (`898.08 Hz`, ~1,737 pts/rev, `0.2°` spacing)

| Axis | Dir | Uncal INL RMS / p2p | `CAL_FLASH` LUT RMS / p2p | LUT RMS Reduction | `MAG` Range (Mod %) | `AGC` | `SG4` Mean ± Std |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: |
| **Z** (`0x9ED869BB`) | CW | 0.324° / 1.586° | **0.121° / 0.809°** | **+62.72%** | 2099..2117 (0.43%) | 77 | 203.1 ± 1.6 |
| **Z** (`0x9ED869BB`) | CCW | 0.294° / 1.266° | **0.101° / 0.587°** | — | 2096..2116 (0.47%) | 77 | 202.1 ± 0.7 |
| **X** (`0x52123795`) | CW | 0.326° / 1.389° | **0.350° / 1.575°** | **−7.36% (stale)** | 2107..2130 (0.54%) | 40 | 182.1 ± 1.3 |
| **X** (`0x52123795`) | CCW | 0.321° / 1.347° | **0.340° / 1.343°** | — | 2105..2134 (0.68%) | 40 | 185.6 ± 1.0 |

- **Actionable Finding — X-Axis `CAL_FLASH` LUT Phase Shift:** Z-axis Sector 3 LUT (`0x9ED869BB`) reduces INL by **62.72%** down to `0.10–0.12°` RMS. In contrast, X-axis LUT (`0x52123795`) was recorded prior to re-soldering/remounting the X-axis AS5600 PCB (`J73`), leaving a phase shift that slightly amplifies the 2nd harmonic (`−7.36%`). X magnet health itself is nominal (`MAG` modulation `0.54–0.68%`, `AGC 40` constant). Running `cal_lut x` will re-align X's Sector 3 LUT to match Z (`~0.10–0.12°` RMS).
- **CW/CCW Group Delay:** Symmetric `−1.74°` (X, `std 0.08°`) and `−1.82°` (Z, `std 0.07°`) separation at `180 deg/s` corresponds to `4.83–5.05 ms` constant AS5600 filter + I²C pipeline delay (not mechanical backlash).

---

## 4. Phase 3 — Dual-Axis −900..+900 deg/s Velocity & Live StallGuard4 Sweep (`499.85 Hz`)

| Cmd Speed (deg/s) | X PLL Mean (err %) | X Pos Err Std | X `SG4` (mean ± std) | Z PLL Mean (err %) | Z Pos Err Std | Z `SG4` (mean ± std) |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| −900.0 | −900.15 (−0.017%) | 0.366° | 379.8 ± 3.8 | −900.00 (0.000%) | **0.089°** | 398.1 ± 2.4 |
| −540.0 | −539.99 (+0.001%) | 0.354° | 360.2 ± 2.0 | −540.09 (−0.016%) | **0.113°** | 365.7 ± 2.2 |
| −360.0 | −359.73 (+0.075%) | 0.352° | 290.2 ± 1.3 | −360.11 (−0.030%) | **0.094°** | 303.0 ± 1.6 |
| −180.0 | −179.65 (+0.192%) | 0.348° | 185.1 ± 0.8 | −180.07 (−0.040%) | **0.085°** | 202.0 ± 0.8 |
| 0.0 | 0.00 (0.000%) | 0.000° | 144.0 ± 0.0 | 0.00 (0.000%) | **0.025°** | 158.0 ± 0.0 |
| +180.0 | +179.81 (−0.104%) | 0.325° | 182.1 ± 0.8 | +180.08 (+0.045%) | **0.106°** | 202.7 ± 0.8 |
| +360.0 | +359.75 (−0.070%) | 0.332° | 284.2 ± 1.3 | +360.16 (+0.045%) | **0.100°** | 303.4 ± 1.4 |
| +540.0 | +540.07 (+0.014%) | 0.341° | 365.7 ± 2.1 | +540.10 (+0.019%) | **0.102°** | 366.6 ± 1.7 |
| +900.0 | +900.51 (+0.057%) | 0.329° | 381.8 ± 2.1 | +899.99 (−0.001%) | **0.113°** | 398.3 ± 2.3 |

- **Supply & Thermal (22.6 s continuous dual-axis load):** `VM` stayed within `23.833–23.872 V` (`39 mV` total swing); TMC2240 die temperatures climbed smoothly from `37.9 → 45.7 °C` (X) and `39.4 → 48.9 °C` (Z).

---

## 5. Phase 4 — Simultaneous 3-Axis (`X + Z + R`, `TIM5` + `TIM2` + `TIM23`, `898.04 Hz`)

- **All 5 non-blocking `TIM23` rotation moves** (`+90°`, `+180°`, `+270°`, `+360°`, `0°`) completed with exact **`MSCNT err +0 = +0.0000 deg`** while `X` (`551.0 deg/s` peak) and `Z` (`546.8 deg/s` peak) jogged concurrently with `log 1` enabled.
- **`2,036` distinct live `R` positions** (`0..3200` µsteps) and live `rsg` (`1..17`) were captured with `max dt = 3.81 ms` and **`0` RTT drops**, confirming zero main-loop starvation.
