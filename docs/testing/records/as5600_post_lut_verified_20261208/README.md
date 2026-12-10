# AS5600 Post-LUT On-Silicon Diagnostic Study (2026-12-08)

Empirical post-calibration bench verification of the **AS5600 256-bin Fourier-smoothed (`H = 6`) linearization LUTs** and **2nd-order critically damped 20 Hz PLL velocity observer** running live on the **BIGTREETECH SKR Octopus Pro V1.1 (`STM32H723ZET6`, 400 MHz, `VM = 23.8 V`)** with the Stage 3 close 3D-printed X-axis enclosure (`X = MOTOR0 + I2C1 J73`) and nominal Z-axis mount (`Z = MOTOR1 + I2C4 J43 + J35 3.3 V`).

This record is intentionally stored in its own directory so live post-LUT measurements stay separate from the pre-LUT airgap progression datasets:

1. **Stage 1 — Too Far / Saturated:** [`as5600_weak_magnet_baseline_20261206`](../as5600_weak_magnet_baseline_20261206/README.md) (`AGC = 128`, `ML = 1`)
2. **Stage 2 — Marginal Manual Gap:** [`as5600_x_marginal_gap_20261208`](../as5600_x_marginal_gap_20261208/README.md) (`AGC = 121–123`, `ML = 0`)
3. **Stage 3 — Final 3D Enclosure (Pre-LUT Baseline):** [`as5600_x_fixed_enclosure_20261208`](../as5600_x_fixed_enclosure_20261208/README.md) (`AGC = 36–38`, `ML = 0`, offline LUT sim)
4. **Stage 4 — Live Flash-LUT Verified (this dataset):** Identical Stage 3 hardware with on-target `cal_lut` persisted in STM32H7 Sector 3 `CAL_FLASH` (`0x08060000`), verified empirically across 360° CW+CCW sweeps, 17 multi-speed repeatability cycles, 24 V holding-PWM EMI tests, and a `−900..+900 deg/s` (`±2.5 rev/s`) live PLL velocity tracking sweep.

---

## 1. Active `CAL_FLASH` LUT Provenance (`phase1_lut_status.log`)

Both LUTs were generated directly on-target via `stallguard_cli` (`cal_lut x 6`, `cal_lut z 6`), persisted append-only into STM32H7 Bank 1 Sector 3 (`0x08060000`, 128 KB, 120 × 1024-byte slots), and verified across hard MCU reset (`AIRCR.SYSRESETREQ`) and cross-profile firmware flashes (`stallguard_cli` and `motion_diagnostics`):

```text
[LUT] sector3 addr=0x08060000 state=VALID slot=1/120 axis_mask=0x03 seq=2 x_saved=1 z_saved=1
[LUT] axis=Z store_slot=1 active=yes src=flash crc=0x9ED869BB monotone=1 vel_dps=-0.00
[LUT] axis=X store_slot=0 active=yes src=flash crc=0x52123795 monotone=1 vel_dps=-0.55
```

- **Cross-profile boot confirmation (`MotionFirmware_Diagnostics` RTT):**
  - `[TMC1] startup GSTAT=00` → `[BOOT] axis=X sensor=ok motor=ok lut=flash; 2000 steps/s cap`
  - `[TMC0] startup GSTAT=00` → `[BOOT] axis=Z sensor=ok motor=ok lut=flash; 2000 steps/s cap`

---

## 2. Pre-LUT vs. Empirical Post-LUT Comparison (`comparison_pre_vs_post_lut.json`)

![Before vs After Flash-LUT 360-degree INL Comparison](fig_before_vs_after_lut_xz.png)

| Metric | X-Axis (`I2C1`, `40 mm/rev`, `0x52123795`) | Z-Axis (`I2C4`, `8 mm/rev`, `0x9ED869BB`) |
| :--- | :---: | :---: |
| **`STATUS` / `AGC` / `MAG` (360°)** | `0x67` (`MD=1, ML=0, MH=0`) / `36–38` / `2096.9` (`2.98%` mod) | `0x67` (`MD=1, ML=0, MH=0`) / `74` / `2131.1` (`1.01%` mod) |
| **Stage 3 Pre-LUT INL (P2P / RMS)** | `1.8070°` / `0.4601°` (`±0.1004 mm`) | `1.0055°` / `0.2773°` (`±0.0112 mm`) |
| **Same-Sweep Raw `uncal` INL (P2P / RMS)** | `1.6093°` / `0.4176°` (`±0.0894 mm`) | `0.9835°` / `0.2696°` (`±0.0109 mm`) |
| **Offline `H=6` LUT Sim Prediction (P2P)** | `0.2039°` (`±0.0113 mm`) | `0.2074°` (`±0.0023 mm`) |
| **Empirical Live Flash-LUT INL (P2P / RMS)** | **`0.2109°` (`2.40 cnt`) / `0.0398°`** | **`0.1723°` (`1.96 cnt`) / `0.0388°`** |
| **Empirical Linear Equivalent** | **`±0.0117 mm`** (`0.0234 mm` P2P) | **`±0.0019 mm`** (`0.0038 mm` P2P) |
| **INL Reduction vs. Stage 3 (P2P / RMS)** | **`8.57×` P2P / `11.56×` RMS** (`7.63×` same-sweep P2P) | **`5.84×` P2P / `7.15×` RMS** (`5.71×` same-sweep P2P) |
| **Harmonics `H1` / `H2` / `H4` (Pre → Post)** | `0.288° / 0.414° / 0.396°` → **`0.0161° / 0.0163° / 0.0090°`** | `0.347° / 0.178° / 0.030°` → **`0.0141° / 0.0028° / 0.0170°`** |
| **CW/CCW Hysteresis Floor (RMS / Max)** | `0.1470°` / `0.1758°` (`2.0 cnt`) | `0.0841°` / `0.1758°` (`2.0 cnt`) |
| **360° Closure / Return-to-0° Error** | `−0.1406°` / `+0.0088°` | `−0.0879°` / `0.0000°` |
| **I²C Errors (`i2c_errors_max`)** | `0` | `0` |

### Key Takeaway
The live on-MCU Flash LUT completely cancels the Stage 3 near-field eccentricity (`H1`), tilt (`H2`), and 4-fold Hall-array (`H4`) distortion — driving **every harmonic `H1..H8` below `0.02°`** and bringing empirical residual INL right onto the `~2 cnt` (`~0.17°–0.21°`) 12-bit quantization and stepper detent floor:
- **X-axis:** linear angular error shrinks from **`±0.100 mm`** down to **`±0.0117 mm`** (`11.7 µm` — nearly **10× tighter** while preserving **90–92 counts of AGC headroom**).
- **Z-axis:** linear angular error shrinks from **`±0.011 mm`** down to **`±0.0019 mm`** (`1.9 µm`, even beating the `0.207°` offline simulation).

---

## 3. Detailed Phase Results (`summary.json`)

### Phase 1A — Post-LUT 360° CW+CCW Profile (`phase1a_rotation_360.csv`)
50 stops × 10 samples/stop CW + CCW (`1010` rows per axis), capturing both live Flash-LUT `raw` and hardware `raw_uncal` simultaneously at every stop.

![Figure 1: Post-LUT 360-degree profile](fig1_rotation_360_profile.png)

### Phase 1B — Multi-Speed & Multi-Revolution Repeatability (`phase1b_multispeed_repeatability.csv`)
![Figure 4: Multi-speed repeatability](fig4_multispeed_repeatability.png)

| Profile | Speed | Travel | X Max `\|Return Err\|` | X Mean `\|Fwd Err\|` | Z Max `\|Return Err\|` | Z Mean `\|Fwd Err\|` | `ML=1` Cycles (X / Z) |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `slow_0.25rps` | `0.25 rev/s` | `±1 rev` × 5 | `0.0879°` (`1 cnt`)* | `1.6 cnt` | `0.4395°` (`5 cnt`)* | `2.0 cnt` | `0/5` / `0/5` |
| `med_1.0rps` | `1.00 rev/s` | `±1 rev` × 5 | **`0.0000°` (`0 cnt`)** | `1.8 cnt` | **`0.0000°` (`0 cnt`)** | `1.0 cnt` | `0/5` / `0/5` |
| `fast_2.5rps` | `2.50 rev/s` | `±1 rev` × 5 | **`0.0000°` (`0 cnt`)** | `1.6 cnt` | **`0.0000°` (`0 cnt`)** | `1.0 cnt` | `0/5` / `0/5` |
| `long_5rev_1.5rps` | `1.50 rev/s` | `±5 rev` × 2 | **`0.0000°` (`0 cnt`)** | `2.0 cnt` | **`0.0000°` (`0 cnt`)** | `1.0 cnt` | `0/2` / `0/2` |

*\*Note: Both non-zero `slow_0.25rps` return errors occurred solely on **Cycle 1** (`X: 497 → 496`, `−1 cnt`; `Z: 2424 → 2419`, `−5 cnt`), reflecting initial rotor detent pull-in from unenergized rest. Across all remaining **16/16 energized cycles** on both X and Z (`slow` cycles 2–5, `med` 1–5, `fast` 1–5, `long_5rev` 1–2), return-to-zero error was identically **`0.0000°` (`0 cnt`)** with `0` I²C errors.*

### Phase 1C — 24 V Holding-PWM EMI & Static Stability (`phase1c_hold_vs_off_emi.csv`)
![Figure 3: Post-LUT 24 V Holding-PWM EMI and static stability](fig3_filter_and_emi_tradeoffs.png)

| Axis | Drivers OFF (`CS_ACTUAL = 0`, `N = 120`) | 24 V Hold ON (`N = 120`) | `ML = 1` Rate |
| :--- | :---: | :---: | :---: |
| **X (`AGC = 38`, `MAG = 2114`)** | `0.4839 cnt` (`0.0425°`) RMS, `1 cnt` P2P | `0.2898 cnt` (`0.0255°`) RMS, `1 cnt` P2P (`CS = 19`) | `0.0%` |
| **Z (`AGC = 74`, `MAG = 2138`)** | **`0.0000 cnt` (`0.0000°`) RMS, `0 cnt` P2P** | **`0.0000 cnt` (`0.0000°`) RMS, `0 cnt` P2P** (`CS = 18`) | `0.0%` |

*(Note: Phase 2 `as5600_tuner` raw-register `SF`/`HYST` sweeps and Phase 3 `enc_noise` qualification gates read unlinearized hardware registers and are already recorded on this exact physical Stage 3 enclosure in [`as5600_x_fixed_enclosure_20261208`](../as5600_x_fixed_enclosure_20261208/README.md#2-detailed-phase-results).)*

---

## 4. Phase 1D — Live 20 Hz PLL Velocity Tracking (`−900..+900 deg/s`)

Measured live via `stallguard_cli` `diag` telemetry (`vel_dps`) during constant-speed jogs across 9 setpoints from **`−2.5 rev/s` to `+2.5 rev/s`** (`N = 10` steady-state samples per setpoint per axis, `180` samples total; [`phase1d_pll_velocity_tracking.csv`](phase1d_pll_velocity_tracking.csv), [`phase1d_pll_velocity_summary.json`](phase1d_pll_velocity_summary.json)).

![Figure 5: Live 20 Hz PLL velocity tracking across -900 to +900 deg/s](fig5_post_lut_pll_velocity.png)

| Commanded Speed | X Measured Mean ± Std (`deg/s`) | X Mean Error (`deg/s` / `%`) | Z Measured Mean ± Std (`deg/s`) | Z Mean Error (`deg/s` / `%`) |
| :---: | :---: | :---: | :---: | :---: |
| `−900.0 deg/s` (`−2.5 rps`) | `−900.05 ± 2.01` | `−0.05` (`−0.006%`) | `−901.28 ± 2.02` | `−1.28` (`−0.142%`) |
| `−540.0 deg/s` (`−1.5 rps`) | `−540.26 ± 1.59` | `−0.26` (`−0.048%`) | `−539.63 ± 2.36` | `+0.37` (`+0.069%`) |
| `−360.0 deg/s` (`−1.0 rps`) | `−360.66 ± 1.60` | `−0.66` (`−0.182%`) | `−360.91 ± 1.92` | `−0.91` (`−0.252%`) |
| `−180.0 deg/s` (`−0.5 rps`) | `−179.99 ± 2.40` | `+0.01` (`+0.007%`) | `−179.59 ± 1.43` | `+0.41` (`+0.226%`) |
| `0.0 deg/s` (standstill) | `−0.31 ± 1.66` | `−0.31` | `+0.18 ± 1.29` | `+0.18` |
| `+180.0 deg/s` (`+0.5 rps`) | `+179.81 ± 2.10` | `−0.19` (`−0.104%`) | `+179.34 ± 1.91` | `−0.66` (`−0.366%`) |
| `+360.0 deg/s` (`+1.0 rps`) | `+360.11 ± 1.40` | `+0.11` (`+0.031%`) | `+360.10 ± 2.01` | `+0.10` (`+0.027%`) |
| `+540.0 deg/s` (`+1.5 rps`) | `+539.87 ± 2.32` | `−0.13` (`−0.024%`) | `+539.94 ± 1.29` | `−0.06` (`−0.012%`) |
| `+900.0 deg/s` (`+2.5 rps`) | `+900.15 ± 2.88` | `+0.15` (`+0.016%`) | `+900.07 ± 1.71` | `+0.07` (`+0.007%`) |

- **X-axis summary:** max `|mean err| = 0.66 deg/s` (**`≤ 0.18%`** full-range tracking accuracy, `std = 1.40–2.88 deg/s`).
- **Z-axis summary:** max `|mean err| = 1.28 deg/s` (**`≤ 0.37%`** full-range tracking accuracy, `std = 1.29–2.36 deg/s`).

---

## 5. On-Silicon Concurrent Dual-I²C Latency (DWT `CYCCNT` @ 400 MHz)

Measured on the same board (`I2C1` + `I2C4` at `100 kHz`, `Timing = 0x10C0ECFF`, `N = 100` dual-axis reads per mode):

| Read Mode | Mean Latency | Min–Max | Speedup vs. Mode A | Reduction |
| :--- | :---: | :---: | :---: | :---: |
| **Mode A:** Sequential blocking `Mem_Read(0x0C)` | `1006 µs` | `1005–1007 µs` | `1.00×` | baseline |
| **Mode B:** Sequential blocking cached `Master_Receive` | `604 µs` | `603–604 µs` | `1.67×` | `−40.0%` |
| **Mode C:** Concurrent IT unarmed `Mem_Read_IT(0x0C)` | `507 µs` | `507–508 µs` | `1.98×` | `−49.6%` |
| **Mode D:** Concurrent IT armed `Master_Receive_IT` | **`304 µs`** | **`304–305 µs`** | **`3.31×`** | **`−69.8%`** |

---

## 5B. High-Speed 500 Hz SEGGER RTT Channel 1 Verification (`phase1d_rtt_500hz_sweep.csv`)

Following the telemetry transport split policy (`AGENTS.md` Directive #4 & [`test_methodology.md`](../../test_methodology.md)), the full `−900..+900 deg/s` (`±2.5 rev/s`, `9000 deg/s²` matched rotational acceleration) simultaneous dual-axis sweep was re-captured over dedicated **SEGGER RTT Channel 1** (`16 KB` `SEGGER_RTT_MODE_NO_BLOCK_SKIP` buffer at `_SEGGER_RTT = 0x24000024`, decoupled from 115,200-baud UART / RTT Channel 0) using `rtt-bridge jlink --channel 1` and [`capture_rtt_500hz_sweep.py`](../../../../MotorControls/MotionFirmware/tools/capture_rtt_500hz_sweep.py).

- **Capture Integrity:** **`11,286 / 11,286` frames delivered (`0` firmware drops, `0` text lines)** over `22.858 s` (**`493.7 Hz` effective**, **`median dt = 2.000 ms`** — `25×` faster than legacy ~20 Hz UART polling, capturing `200 samples/rev` at `900 deg/s` = `1.80°/sample` with zero rotation gaps).
- **Steady-State 20 Hz PLL Accuracy (`N ≈ 814` samples/step across `0.82–4.11` continuous revolutions):**
  - **Z-Axis (`I2C4`, `0x9ED869BB`):** Max `|mean err| = 0.133 deg/s` (**`≤ 0.074%`**); at `+900 deg/s`, mean `+900.025 deg/s` (`+0.003%`), dynamic shaft-vs-stepgen angle tracking **`0.117°` std** (`0.66°` P2P across `4.11` continuous revs).
  - **X-Axis (`I2C1`, `0x52123795`):** Max `|mean err| = 0.328 deg/s` (**`≤ 0.181%`**); at `+900 deg/s`, mean `+900.202 deg/s` (`+0.022%`). Dynamic shaft-vs-stepgen error (`0.333°` std, `1.34°` P2P) clearly resolved a `1×/rev` (`2.5 Hz`) harmonic from minor PCB/magnet re-seating (`AGC 38 -> 40`) after re-soldering the X-axis I²C header — proving 500 Hz RTT resolves sub-degree mechanical harmonics while spinning at 150 RPM (re-run `cal_lut x` once permanently bolted into the assembled frame).

![500 Hz SEGGER RTT Channel 1 Dynamic Verification](fig6_rtt_500hz_dynamic_sweep.png)

---

## 6. Interactive 2-Act Rerun Dashboard (`as5600_post_lut_empirical_20261208.rrd`)

An interactive 2-act Rerun 0.39 dashboard with a custom `rerun.blueprint` layout:
- **Act 1 (`0–10 s`):** Live 360° CW+CCW sweep on animated dual-axis **Rotor Dials** (`15×` angular exaggeration: Red same-sweep `raw_uncal` orbit vs. Green live Flash-LUT orbit), **2D X–Z Linear Carriage Bullseye (`mm`)** (`0.02 / 0.05 / 0.10 mm` rings), **Harmonics `H1–H8` Collapse** tab, and synchronized INL/mm plots.
- **Act 2 (`10.5–33.4 s`):** True **500 Hz SEGGER RTT Channel 1** continuous velocity sweep (`11,286` samples, `0` drops, `−900..+900 deg/s`) driving **smooth 100 Hz continuous spinning shaft dials (`2,258` frames, zero missing rotation)** + perimeter speedometer arcs alongside full 500 Hz velocity waveforms, velocity residual error, and dynamic shaft-vs-stepgen angle error tabs.

```powershell
# Regenerate directly from this record + Stage 3 baseline:
uv run MotorControls\MotionFirmware\tools\as5600_cal_to_rerun.py `
  --record-dir docs\testing\records\as5600_post_lut_verified_20261208 `
  --baseline-dir docs\testing\records\as5600_x_fixed_enclosure_20261208 `
  --out docs\testing\records\as5600_post_lut_verified_20261208\as5600_post_lut_empirical_20261208.rrd

# Open in Rerun viewer (press Space to play both acts):
uv run --with rerun-sdk==0.39.0 rerun docs\testing\records\as5600_post_lut_verified_20261208\as5600_post_lut_empirical_20261208.rrd
```

## 7. File Manifest

| File | Description |
| :--- | :--- |
| `phase1_baseline_dump.log` | Initial `stallguard_cli` `status` / `diag` / `lut_status` dump before sweeps |
| `phase1_lut_status.log` | Active `CAL_FLASH` Sector 3 slot, CRCs, monotonicity, and standstill PLL status |
| `phase1a_rotation_360.csv` | 50-stop CW+CCW 360° sweep (`1010` rows/axis, live Flash-LUT `raw` + `raw_uncal` + `vel_dps`) |
| `phase1b_multispeed_repeatability.csv` | 17 bidirectional multi-speed/multi-rev repeatability cycles per axis |
| `phase1c_hold_vs_off_emi.csv` | 120 drivers-OFF vs. 120 24 V hold-ON EMI samples per axis |
| `phase1d_pll_velocity_tracking.csv` | 180 live 20 Hz PLL velocity samples across `−900..+900 deg/s` |
| `phase1d_pll_velocity_summary.json` | Per-setpoint PLL velocity mean, error, `%` error, and std |
| `summary.json` | Full `as5600_magnet_study.py analyze` numerical summary |
| `comparison_pre_vs_post_lut.json` | Stage 3 pre-LUT vs. same-sweep uncal vs. offline sim vs. empirical post-LUT metrics |
| `fig_before_vs_after_lut_xz.png` | 2-axis pre-LUT vs. empirical post-LUT 360° INL & harmonic suppression chart |
| `fig1_rotation_360_profile.png` | Full Phase 1A 360° post-LUT INL, AGC, MAG, and harmonic profile |
| `fig3_filter_and_emi_tradeoffs.png` | Phase 1C static angle residual, CORDIC `MAG` stability & 24 V hold EMI summary |
| `fig4_multispeed_repeatability.png` | Phase 1B 17-cycle multi-speed repeatability chart |
| `fig5_post_lut_pll_velocity.png` | Legacy Phase 1D `−900..+900 deg/s` 20 Hz UART PLL velocity tracking chart |
| `phase1d_rtt_500hz_sweep.csv` | **500 Hz SEGGER RTT Ch 1** continuous dual-axis sweep (`11,286` samples, `0` drops, `−900..+900 deg/s`) |
| `phase1d_rtt_500hz_summary.json` | 500 Hz RTT Ch 1 capture integrity & per-setpoint PLL + dynamic tracking metrics |
| `fig6_rtt_500hz_dynamic_sweep.png` | 4-panel 500 Hz RTT Ch 1 dynamic sweep, +900 deg/s ramp/sawtooth, PLL bias, and shaft-vs-stepgen error |
| `as5600_post_lut_empirical_20261208.rrd` | Interactive 2-act Rerun 0.39 dashboard (Act 1 360° Flash-LUT + Act 2 `11,286`-sample 500 Hz RTT Ch 1 sweep) |
