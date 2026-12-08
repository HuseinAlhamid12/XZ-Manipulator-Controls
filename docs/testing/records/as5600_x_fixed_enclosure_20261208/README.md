# AS5600 Final 3D-Printed X-Enclosure Diagnostic Study (2026-12-08)

Quantitative bench verification of the **new closer 3D-printed X-axis AS5600 enclosure** (`X = MOTOR0 + I2C1 J73`) alongside the nominal **Z-axis** reference (`Z = MOTOR1 + I2C4 J43 + J35 3.3 V`), completing a **3-stage airgap progression** on the exact same physical X-axis motor, magnet, and AS5600 sensor:

1. **Stage 1 — Too Far / Saturated ([`as5600_weak_magnet_baseline_20261206`](../as5600_weak_magnet_baseline_20261206/README.md)):** `STATUS = 0x33` (`ML = 1`), `AGC = 128` (0 headroom), `MAG = 1667.5`, **REJECTED** by qualification gate.
2. **Stage 2 — Marginal Manual Gap ([`as5600_x_marginal_gap_20261208`](../as5600_x_marginal_gap_20261208/README.md)):** `STATUS = 0x27` (`ML = 0`), `AGC = 121–123` (5–7 cnt headroom), `MAG = 2115.2`, passes gate but thermally exposed.
3. **Stage 3 — New 3D-Printed Close Enclosure (this dataset):** `STATUS = 0x67` (`MD=1, ML=0, MH=0`), **`AGC = 36–38`** (**90–92 cnt headroom below `ML`**, 36 cnt above the `AGC = 0` (`MH`) floor), **`MAG = 2109.5`**, **4/4 PASS** on official qualification gate, **`0.000°` (`0 cnt`)** return-to-zero repeatability across 17 multi-speed cycles.

---

## 1. 3-Stage Airgap Trade-Off Summary (X-Axis, `I2C1` / `J73`)

![3-Stage X Airgap Progression](fig_3stage_airgap_progression_x.png)

| Metric (X-Axis, `I2C1` / `J73`) | Stage 1: Too Far (`AGC=128`) | Stage 2: Marginal (`AGC=121–123`) | Stage 3: 3D Enclosure (`AGC=36–38`) | Z Reference (`I2C4`, `AGC=73`) |
| :--- | :---: | :---: | :---: | :---: |
| **`STATUS` (360°)** | `0x33` (**`ML=1` FAIL**) | `0x27` (`ML=0` PASS) | **`0x67` (`ML=0` PASS)** | `0x67` (`ML=0` PASS) |
| **`AGC` (0–128 @ 3.3 V)** | `128–128` (`0` margin) | `121–123` (`5–7` margin) | **`36–36`** (rot) / **`38`** (static) (`90–92` margin) | `73–73` (`55` margin) |
| **`MAGNITUDE` Mean (Min–Max)** | `1667.5` (`1654–1680`) | `2115.2` (`2098–2139`) | **`2109.5` (`2063–2136`)** | `2121.7` (`2107–2130`) |
| **`MAG` 360° Modulation** | `1.45%` | `1.62%` | **`3.16%`** | `1.03%` |
| **360° Angular INL P2P (`e(θ)`)** | `0.580°` (`6.6 cnt`) | `0.580°` (`6.6 cnt`) | **`1.807°` (`20.6 cnt`, `±0.90°`)** | `1.006°` (`11.4 cnt`) |
| **Linear Equivalent on X (40 mm/rev)** | `±0.032 mm` | `±0.032 mm` | **`±0.100 mm`** (`0.201 mm` P2P) | `±0.011 mm` *(Z: 8 mm/rev)* |
| **Harmonics `H1` / `H2` / `H4`** | `0.144°` / `0.174°` / `0.068°` | `0.089°` / `0.149°` / `0.097°` | **`0.288°` / `0.414°` / `0.396°`** | `0.347°` / `0.178°` / `0.030°` |
| **Multi-Speed Return Error (17 cyc)** | `0.000°` (`0 cnt`) | `0.000°` (`0 cnt`) | **`0.000°` (`0 cnt`)** | `0.176°` (`2 cnt`) |
| **24 V Holding-PWM EMI (OFF → ON)** | `0.000 → 0.197 cnt` | `0.000 → 0.000 cnt` | **`0.402 → 0.100 cnt` (`1 cnt` P2P)** | `0.000 → 0.000 cnt` |
| **Official `enc_noise` Gate (Phase 3)** | **FAIL (`ML=1`)** | **4/4 PASS** | **4/4 PASS** (`0` err, `0` overruns) | **4/4 PASS** (`0` err, `0` overruns) |

### Key Thesis Finding — The Airgap Headroom vs. Near-Field Linearity Trade-Off
Comparing all three stages on the **same physical motor and sensor** directly demonstrates the classic Hall-effect rotary encoder airgap trade-off:
1. **Excessive airgap (`AGC = 128`, Stage 1):** Smooth far-field flux yields low harmonic distortion (`INL = 0.58°`, `H4 = 0.068°`), **but saturates AGC (`ML = 1`)** with zero thermal/mechanical margin and blocks firmware qualification.
2. **Close 3D-printed enclosure (`AGC = 36–38`, Stage 3):** Eliminates `ML = 1` with **90–92 counts of headroom** against NdFeB thermal flux loss (~−0.12%/°C as the NEMA 17 warms to 60–80 °C) and passes all qualification gates with **`0.000°` bidirectional repeatability** and `0` I2C errors. However, the steeper near-field flux gradient amplifies radial eccentricity (`H1: 0.089° → 0.288°`), tilt/ellipticity (`H2: 0.149° → 0.414°`), and 4-fold Hall-array harmonic distortion (`H4: 0.097° → 0.396°`), increasing 360° INL from `0.58°` to **`1.81°` P2P (`±0.90°`, equivalent to `±0.10 mm` on the 40 mm/rev X belt)** — well inside Cartesian pick-and-place tolerances.
3. **Optimal mechanical sweet spot (`AGC ≈ 60–75`, demonstrated by Z at `AGC = 73`):** Balances ~55 counts of AGC headroom on both sides with minimal near-field distortion (`MAG mod = 1.03%`, `H4 = 0.030°`, `INL = 1.01°` P2P). Adding a thin **~0.5–0.8 mm spacer/shim** beneath the X PCB would shift X from `AGC = 36` right into `AGC ≈ 60–75` if sub-0.1 mm linear INL is ever required.

---

## 2. Detailed Phase Results

### Phase 1A — Full-Revolution (0°–360°) Profile (`phase1a_rotation_360.csv`)
![Figure 1: 360-degree profile](fig1_rotation_360_profile.png)
![Before vs Final X Comparison](fig_compare_x_before_vs_after.png)

### Phase 1B — Multi-Speed & Multi-Revolution Repeatability (`phase1b_multispeed_repeatability.csv`)
![Figure 4: Multi-speed repeatability](fig4_multispeed_repeatability.png)

| Profile | Speed | Travel | X Max `|Return Err|` | X Mean `|Fwd Err|` | Z Max `|Return Err|` | Z Mean `|Fwd Err|` | `ML=1` Cycles (X / Z) |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `slow_0.25rps` | `0.25 rev/s` | `±1 rev` × 5 | `0.000°` (`0 cnt`) | `2.0 cnt` | `0.176°` (`2 cnt`) | `1.4 cnt` | `0/5` / `0/5` |
| `med_1.0rps` | `1.00 rev/s` | `±1 rev` × 5 | `0.000°` (`0 cnt`) | `1.6 cnt` | `0.000°` (`0 cnt`) | `1.0 cnt` | `0/5` / `0/5` |
| `fast_2.5rps` | `2.50 rev/s` | `±1 rev` × 5 | `0.000°` (`0 cnt`) | `1.8 cnt` | `0.000°` (`0 cnt`) | `1.0 cnt` | `0/5` / `0/5` |
| `long_5rev_1.5rps` | `1.50 rev/s` | `±5 rev` × 2 | `0.000°` (`0 cnt`) | `2.0 cnt` | `0.000°` (`0 cnt`) | `1.0 cnt` | `0/2` / `0/2` |

### Phase 2 — Uniform-Cadence Noise, `SF`/`HYST` Sweeps & FFT/PSD (Python + MATLAB R2025b)
Lossless `500 Hz` captures (`0` overruns, `0` drops, `0` I2C errors) cross-verified bit-identically between Python (`summary.json`) and MATLAB R2025b ([`matlab_as5600_analysis/as5600_noise_summary.csv`](matlab_as5600_analysis/as5600_noise_summary.csv)).

![Figure 2: Static noise and PSD](fig2_static_noise_and_psd.png)
![Figure 3: Filter and EMI trade-offs](fig3_filter_and_emi_tradeoffs.png)

| Axis | `SF` | `HYST` | Rate (Hz) | `N` | `AGC` | `MAG` | `STATUS` | RMS (cnt) | RMS (°) | P2P (cnt) | Dom. Freq (Hz) | MATLAB Recommendation |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| **X** | `2×` | `0` | 500 | 2048 | 38 | 2131 | `0x67` | `0.2789` | `0.0245°` | 1 | `43.21` | Hardware SF sufficient |
| **X** | `4×` | `0` | 500 | 2048 | 38 | 2131 | `0x67` | `0.4777` | `0.0420°` | 1 | `231.20` | Hardware SF sufficient |
| **X** | `8×` | `0` | 500 | 2048 | 38 | 2130 | `0x67` | `0.3969` | `0.0349°` | 1 | `216.06` | Hardware SF sufficient |
| **X** | `16×` | `0` | 500 | 2048 | 38 | 2130 | `0x67` | `0.2533` | `0.0223°` | 1 | `234.86` | Hardware SF sufficient |
| **Z** | `2×` | `0` | 500 | 2048 | 73 | 2125 | `0x67` | `0.0313` | `0.0027°` | 2 | `125.00` | Hardware SF sufficient |
| **Z** | `4×` | `0` | 500 | 2048 | 73 | 2124 | `0x67` | `0.0383` | `0.0034°` | 1 | `133.54` | Hardware SF sufficient |
| **Z** | `8×` | `0` | 500 | 2048 | 73 | 2123 | `0x67` | `0.0000` | `0.0000°` | 0 | `0.24` | Hardware SF sufficient |
| **Z** | `16×` | `0` | 500 | 2048 | 73 | 2124 | `0x67` | `0.0000` | `0.0000°` | 0 | `0.24` | Hardware SF sufficient |

*(Note: During Phase 2, X's standstill rotor rested almost exactly on a `0.5 LSB` quantization threshold, producing a benign `1-LSB` binary dither (`P2P = 1 cnt`, `0.088°`, max RMS `0.478 cnt` ≈ theoretical `0.50 cnt` ceiling for a 2-level boundary toggle). MATLAB confirms hardware `SF` is sufficient with no extra software filter needed.)*

### Phase 3 — `MotionFirmware_Characterization` Qualification Gate
- **I2C Throughput (`encoder_rate`):** X (`I2C1`), Z (`I2C4`), and `both` — **100% pass, 0 errors**.
- **TMC2240 SPI Margin (`spi_rate`):** `SPI/256` through `SPI/32` (`3.125 MHz`) — **100% pass, 0 mismatches** (`SPI/16` upper limit verified and restored to `/32`).
- **Official `enc_noise` Gate (`SF = 2, 4, 8, 16`, 500 Hz × 2048):**
  - **X:** **4/4 PASS** (`status = 0x67`, `agc = 38`, `mag = 2130–2131`, `p2p_cnt = 1`, `errors = 0`, `overruns = 0`).
  - **Z:** **4/4 PASS** (`status = 0x67`, `agc = 73`, `mag = 2123–2124`, `p2p_cnt = 0–1`, `errors = 0`, `overruns = 0`).

---

## 3. Offline Calibration & Velocity Observer Simulations (Reproducible)

All simulation figures, JSON metrics, and the firmware LUT header (`MotorControls/MotionFirmware/Apps/motion_diagnostics/Inc/as5600_lut_data.h`) are generated deterministically from this record via `MotorControls/MotionFirmware/tools/as5600_magnet_study.py`:

```powershell
# 1. Regenerate CW+CCW 256-bin Fourier LUTs (H=6), fig_lut_calibration_sim.png, lut_calibration_sim.json, and C header
uv run --with numpy --with matplotlib python MotorControls/MotionFirmware/tools/as5600_magnet_study.py calibrate-lut `
  --dir docs/testing/records/as5600_x_fixed_enclosure_20261208 --harmonics 6 `
  --out-header MotorControls/MotionFirmware/Apps/motion_diagnostics/Inc/as5600_lut_data.h

# 2. Regenerate 2nd-order PLL velocity observer simulation on real 1 kHz noise (fig_observer_sim.png, observer_sim.json)
uv run --with numpy --with matplotlib python MotorControls/MotionFirmware/tools/as5600_magnet_study.py simulate-observer `
  --dir docs/testing/records/as5600_x_fixed_enclosure_20261208
```

### 3.1 CW+CCW 256-Bin Fourier-Smoothed LUT (`H=6`, `lut_calibration_sim.json`)
![Figure 5: Before vs After 256-bin LUT calibration simulation](fig_lut_calibration_sim.png)

| Axis | Before INL P2P / RMS | Before Linear (±mm) | After LUT `int12` P2P / RMS | After Linear (±mm) | Reduction | 50/50 Held-Out CV P2P | Hysteresis Floor (RMS) | Monotonicity (`0..4095`) | CRC32 |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **X (`40 mm/rev`)** | `1.763°` / `0.458°` | `±0.0979 mm` | **`0.204°` / `0.049°`** | **`±0.0113 mm`** | **8.7×** | `0.204°` | `0.128°` | Strict PASS (`min_step_q4 > 0`) | `0xD4F08015` |
| **Z (`8 mm/rev`)** | `1.005°` / `0.281°` | `±0.0112 mm` | **`0.207°` / `0.054°`** | **`±0.0023 mm`** | **4.8×** | `0.183°` | `0.082°` | Strict PASS (`min_step_q4 > 0`) | `0x878D6C4D` |

*(50/50 held-out cross-validation fits on 25 even stops and evaluates on 25 unseen odd stops, confirming zero overfitting.)*

### 3.2 2nd-Order Critically Damped PLL Velocity Observer (`observer_sim.json`)
![Figure 6: 2nd-order PLL observer simulation on real 1 kHz Stage 3 noise](fig_observer_sim.png)

- **Real 1 kHz Standstill (`phase2c_1khz_broadband_events.jsonl`, `N = 4061` X / `4072` Z samples, actual `t_us` deltas):**
  - **X-axis:** Raw 1-sample FD `35.64°/s` RMS (`90.5°/s` peak) → PLL `20 Hz` **`0.617°/s` RMS (`0.0685 mm/s`, 57.8× suppression)**, `3.90°/s` peak (`0.434 mm/s`, 23.2× suppression).
  - **Z-axis:** Raw 1-sample FD `3.42°/s` RMS (`88.6°/s` peak) → PLL `20 Hz` **`0.053°/s` RMS (`0.0012 mm/s`, 64.1× suppression)**, `1.23°/s` peak (`0.0274 mm/s`, 71.8× suppression).
- **Trapezoidal `2.5 rev/s` Ramp (`a = 5.0 rev/s²`, X `40 mm/rev`) with injected real Stage 3 noise:**
  - PLL `20 Hz` without `a_ff`: `-27.76°/s` (`-3.084 mm/s`) steady-state accel-plateau lag (`24.04°/s` RMS).
  - PLL `20 Hz` with commanded `a_ff`: **`+0.029°/s` (`+0.0032 mm/s`, ~973× lag reduction)**, `0.867°/s` RMS (`0.096 mm/s`) vs. Raw FD `52.20°/s` RMS (`5.80 mm/s`).

### 3.3 Interactive Rerun Offline Replay (`as5600_cal_before_after_20261208.rrd`)
An offline before-vs-after replay comparing raw Stage 3 measurements against the `H=6` LUT applied to the same sweep (with embedded `/provenance` Markdown metadata including held-out 50/50 CV numbers) plus 1,000 real 1 kHz standstill samples (Raw FD vs 20 Hz PLL):

```powershell
# Regenerate from Stage 3 CSV + 1 kHz JSONL:
uv run MotorControls\MotionFirmware\tools\as5600_cal_to_rerun.py `
  --record-dir docs\testing\records\as5600_x_fixed_enclosure_20261208 `
  --out docs\testing\records\as5600_x_fixed_enclosure_20261208\as5600_cal_before_after_20261208.rrd

# Open in Rerun viewer:
uv run --with rerun-sdk==0.39.0 rerun docs\testing\records\as5600_x_fixed_enclosure_20261208\as5600_cal_before_after_20261208.rrd
```

---

## 4. Hardware-Pending Verification Checklist

The following items are implemented, host-tested (mock HAL), and cross-compiled for STM32H723, and remain to be measured on physical hardware once the Octopus Pro bench is connected:

1. **AS5600 `0x0C` register-pointer persistence on silicon:** Verify bare 2-byte `HAL_I2C_Master_Receive_IT` returns valid `RAW_ANGLE` consecutively after initial `Mem_Read_IT(0x0C)` and cleanly re-arms after 20 ms `STATUS`/`AGC`/`CONF` diagnostic reads.
2. **Concurrent `I2C1` + `I2C4` EV/ER IRQ timing & actual wall-clock latency:** Measure real dual-axis read duration via DWT `CYCCNT` / `encoder_rate` (note: `read_raw_dual_concurrent` overlaps the two buses in parallel while polling for completion in the foreground; it does not yet yield CPU time during the transfer, and true latency gain depends on HAL setup overhead vs. wire airtime).
3. **Prefetch vs. `encoder_sampler_poll` cadence & timeout abort recovery:** Confirm zero duplicate reads under `x_due || z_due` phase-locked gating (`last_poll_us = poll_now - 2000U`), and confirm `HAL_I2C_Master_Abort_IT` cleanly recovers without latching `HAL_BUSY` if an I²C bus glitch occurs.
4. **On-target LUT verification sweep:** Re-run `phase1a_rotation_360` with `AS5600_STAGE3_LUT_X/Z` active and verify empirical post-LUT INL matches the `~0.20°` P2P offline simulation.
5. **On-target `cal_lut` sweep & STM32H7 Flash Sector 3 persistence:** Run `cal_lut x 6` / `cal_lut z 6` in `stallguard_cli`, verify `lut_status` shows a valid append-only slot in `CAL_FLASH` (`0x08060000`, 128 KB), power-cycle the board, and verify both profiles load the saved LUT from Flash (`motion_diagnostics`: `Flash > Stage 3 default > identity`, `stallguard_cli`: `Flash > identity`, zero ECC errors).
6. **On-target 20 Hz PLL velocity telemetry & `diag` parser check:** Verify `stallguard_cli` `diag x`/`diag z` reports `vel ... deg/s` cleanly through `as5600_magnet_study.py` (`parse_diag_axis`) at standstill and during motion, and verify `motion_diagnostics` RTT `[PICK]` prints non-empty `peak_vel_x`/`peak_vel_z` (deg/s) matching commanded move speeds.
