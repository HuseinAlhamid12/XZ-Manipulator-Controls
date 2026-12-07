# AS5600 Weak-Magnet Baseline Diagnostic Study (2026-12-06)

Quantitative bench characterization comparing a **healthy AS5600 magnet** (X-axis on `I2C4`, `J43` + `J35` 3.3 V: `STATUS=0x27`, `AGC=71`, `MAG≈2124`) against a **weak / excessive-airgap AS5600 magnet** (Z-axis on `I2C1`, `J73`: `STATUS=0x33`, `ML=1`, `AGC=128` saturated, `MAG≈1667`).

This dataset serves as the immutable **Before (Weak Z Magnet)** thesis baseline for direct comparison after reducing Z's axial magnet airgap.

---

## 1. Test Setup & Hardware Conditions

- **Date / Time:** `2026-12-06` (22:20–22:30 WIB, UTC+7)
- **Controller:** BIGTREETECH SKR Octopus Pro V1.1 (`STM32H723ZET6` @ 400 MHz, 24 V SMPS `VM ≈ 23.8 V`)
- **Mechanical State:** Unmounted NEMA 17 motors on bench (free shafts, zero external load, ambient ~26 °C, TMC2240 die ~35 °C)
- **AS5600 Bus Mapping (`docs/hardware/wiring.md` §3):**
  - **X-axis (`MOTOR0`, `TIM5`):** `I2C4` (`PB6` SCL / `PB7` SDA on `J43` `BL_Touch`, 3.3 V from `J35` `PWR-DET` Pin 3; `J43` Pin 4 `5V` unconnected)
  - **Z-axis (`MOTOR1`, `TIM2`):** `I2C1` (`PB8` SCL / `PB9` SDA + 3.3 V + GND on `J73`)
- **Firmware Profiles Used:**
  1. `MotionFirmware_StallGuardCLI` (Phase 1: 360° angular sweep, multi-speed repeatability, 24 V holding-PWM EMI)
  2. `MotionFirmware_AS5600Tuner` (Phase 2: 100% passive `ENN=HIGH`, uniform-cadence 500 Hz `SF` & `HYST` sweeps, 1 kHz broadband FFT)
  3. `MotionFirmware_Characterization` (Phase 3: 100% passive `ENN=HIGH`, I2C throughput, TMC2240 SPI margin, official magnet qualification gate)
- **Capture & Analysis Script:** [`MotorControls/MotionFirmware/tools/as5600_magnet_study.py`](../../../../MotorControls/MotionFirmware/tools/as5600_magnet_study.py) + MATLAB R2025b [`MotorControls/matlab/scripts/analyze_as5600_noise.m`](../../../../MotorControls/matlab/scripts/analyze_as5600_noise.m)

---

## 2. Executive Summary — Where the Weak Magnet Makes a Difference

| Metric / Test | X-Axis (Healthy Magnet) | Z-Axis (Weak Magnet, `ML=1`) | Delta / Thesis Significance |
| :--- | :---: | :---: | :--- |
| **`STATUS` register (360°)** | `0x27` (`MD=1, ML=0, MH=0`) | `0x33` (`MD=1, ML=1, MH=0`) | **`ML=1` across 100% of revolution** on Z (0% on X) |
| **`AGC` (0–128 @ 3.3 V)** | **71** (55.5% FS, 57 steps margin) | **128** (100% FS, **0 margin**) | **AGC railed at hardware ceiling** across all 360° |
| **`MAGNITUDE` (CORDIC, 360°)** | `2124.5` (`2113–2138`, 1.09% mod) | `1667.5` (`1654–1680`, 1.45% mod) | **−21.5% lower magnetic flux** on Z |
| **Firmware Safety Gate (`motion_characterization`)** | **PASS** (`static` + `enc_noise` OK) | **REJECTED** (`bad_magnet_status`, `status=51`) | **Hard system-level qualification blocker** |
| **Static RMS Noise @ `SF=2×`, 500 Hz (`HYST=0`)** | `0.0585 cnt` (`0.0051°`), 7/2048 spikes (`0.34%`) | `0.0797 cnt` (`0.0070°`), 13/2048 spikes (`0.63%`) | **+36.3% higher RMS noise**, **1.86× more jitter spikes** |
| **Hysteresis Suppression (`SF=2×, HYST=2 LSB`)** | `0.0000 cnt` RMS, `0 cnt` P2P | `0.0541 cnt` RMS, `2 cnt` P2P | X goes completely quiet at `HYST=2`; Z still jitters `2 cnt` |
| **Broadband 1 kHz P2P (`SF=2×, HYST=0`)** | `1 cnt` (`0.088°`), `0.0703 cnt` RMS | `2 cnt` (`0.176°`), `0.0735 cnt` RMS | **2× peak-to-peak excursion** on Z |
| **24 V Holding-PWM EMI (`ENN` OFF → ON)** | `0.100 → 0.197 cnt` RMS (`1.97×`) | `0.000 → 0.197 cnt` RMS (`p2p 0 → 1`) | 24 V chopper EMI dominates static noise on both axes |
| **I2C Bus Throughput (400 kHz, 3072 reads)** | `504–506 µs` (~1.98 kHz), **0 errors** | `496–497 µs` (~2.01 kHz), **0 errors** | Confirms electrical bus is 100% healthy (fault is purely magnetic) |
| **360° Angular INL (`e(θ)`, 50 stops × 7.2°)** | `1.08°` P2P (`0.30°` RMS), `H1=0.364°` | `0.58°` P2P (`0.17°` RMS), `H1=0.144°` | Z is radially **better centered** than X (low eccentricity), only axial gap is too large |
| **Bidirectional Repeatability (17 cycles, 0.25–2.5 rps)** | Max return err `0.176°` (`2 cnt`), 0 I2C err | Max return err `0.000°` (`0 cnt`), 0 I2C err | Bench room-temp tracking still works, but with **zero thermal/vibration headroom** |

### Key Engineering Takeaway for the Thesis
1. **Why this fault is deceptive in naive bench tests:** At room temperature (35 °C) with zero mechanical load, Z's well-centered magnet still produces low 360° INL (`0.58° p2p`, inside the AS5600 ±1° datasheet envelope) and 0-count return error across 17 multi-speed cycles. A superficial check that only inspects `RAW ANGLE` would falsely conclude the sensor is fine.
2. **Why it MUST be fixed before production/mounted operation:**
   - **Zero AGC margin:** `AGC = 128` is clamped at the 3.3 V ceiling for 100% of the revolution (`MAG = 1667`, −21.5% below X). Any NdFeB thermal flux drop (~−0.12%/°C as the NEMA 17 shaft warms to 60–80 °C under continuous holding current) or axial shaft play on the Z T8 lead screw directly degrades SNR and risks `MD=0` loss of lock.
   - **Measurable noise & hysteresis degradation:** At the active `CONF = 0x0300` (`SF=2×, HYST=0`) configuration, Z exhibits **+36% higher static RMS noise** and **1.86× more `±1 count` impulse spikes** (verified independently in Python and MATLAB R2025b), and fails to silence at `HYST=2 LSB` where X drops to `0.000 cnt`.
   - **Hard firmware qualification block:** `MotionFirmware_Characterization` rejects Z (`reason="bad_magnet_status"`, `status=0x33`) on both `RUN static` and `RUN enc_noise`, preventing formal Stage-2 axis qualification until `ML=0` and `AGC` returns near the ~64 midpoint.
3. **Actionable mechanical insight:** When re-seating Z's magnet, **reduce only the axial airgap** (closer to the AS5600 package, aiming for `AGC ≈ 55–80` and `MAG ≈ 2100–2500`) while preserving its already-good radial concentricity (`H1 = 0.144°`). Conversely, X has ideal axial gap (`AGC = 71`) with slight radial eccentricity (`H1 = 0.364°`, `1.08° p2p` INL).

---

## 3. Detailed Phase Results

### Phase 1A — Full-Revolution (0°–360°) Angular Profile (`phase1a_rotation_360.csv`)
Stepped in **50 exact electrical-cycle stops × 7.2°** (`4 full steps = 64 µsteps/stop`, `0.800 mm` X / `0.160 mm` Z, forward 0°→360° and reverse 360°→0°, 5 readings/stop = 505 rows/axis). Landing on identical phase current vectors eliminates TMC2240 microstep harmonic error and isolates pure AS5600 magnetic INL.

![Figure 1: 360-degree profile](fig1_rotation_360_profile.png)

| Axis | `MAG` Mean (Min–Max) | `MAG` Mod | `AGC` Range | `ML=1` Duty | INL P2P | INL RMS | 1st Harm (`H1`, Ecc.) | 2nd Harm (`H2`, Tilt) | FWD/REV Hyst RMS | 360° Closure Err |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **X (`I2C4`)** | `2124.5` (`2113–2138`) | `1.09%` | `71–71` | `0.0%` | `1.076°` (`12.2 cnt`) | `0.300°` | `0.364°` | `0.208°` | `0.119°` | `-0.158°` |
| **Z (`I2C1`)** | `1667.5` (`1654–1680`) | `1.45%` | `128–128` | `100.0%` | `0.580°` (`6.6 cnt`) | `0.168°` | `0.144°` | `0.174°` | `0.071°` | `-0.088°` |

### Phase 1B — Multi-Speed & Multi-Revolution Repeatability (`phase1b_multispeed_repeatability.csv`)
![Figure 4: Multi-speed repeatability](fig4_multispeed_repeatability.png)

| Profile | Speed | Travel | X Max `|Return Err|` | X Mean `|Fwd Err|` | Z Max `|Return Err|` | Z Mean `|Fwd Err|` | Z `ML=1` Cycles |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `slow_0.25rps` | `0.25 rev/s` | `±1 rev` × 5 | `0.176°` (`2 cnt`) | `2.4 cnt` | `0.000°` (`0 cnt`) | `1.0 cnt` | `5/5` |
| `med_1.0rps` | `1.00 rev/s` | `±1 rev` × 5 | `0.088°` (`1 cnt`) | `1.8 cnt` | `0.000°` (`0 cnt`) | `1.0 cnt` | `5/5` |
| `fast_2.5rps` | `2.50 rev/s` | `±1 rev` × 5 | `0.088°` (`1 cnt`) | `1.6 cnt` | `0.000°` (`0 cnt`) | `1.0 cnt` | `5/5` |
| `long_5rev_1.5rps` | `1.50 rev/s` | `±5 rev` × 2 | `0.000°` (`0 cnt`) | `2.0 cnt` | `0.000°` (`0 cnt`) | `1.0 cnt` | `2/2` |

### Phase 2 — High-Rate Uniform-Cadence Noise, `SF`/`HYST` Sweeps & FFT/PSD
Lossless `500 Hz` captures (`0` overruns, `0` drops, `0` I2C errors) cross-verified between Python (`summary.json`) and MATLAB R2025b ([`matlab_as5600_analysis/as5600_noise_summary.csv`](matlab_as5600_analysis/as5600_noise_summary.csv)).

![Figure 2: Static noise and PSD](fig2_static_noise_and_psd.png)
![Figure 3: Filter and EMI trade-offs](fig3_filter_and_emi_tradeoffs.png)

| Axis | `SF` | `HYST` | Rate (Hz) | `N` | `AGC` | `MAG` | `STATUS` | RMS (cnt) | RMS (°) | P2P (cnt) | Deviating Samples |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **X** | `2×` | `0` | 500 | 2048 | 71 | 2120 | `0x27` | `0.0585` | `0.0051°` | 2 | `7 / 2048` (`0.34%`) |
| **X** | `4×` | `0` | 500 | 2048 | 71 | 2121 | `0x27` | `0.1314` | `0.0116°` | 1 | `36 / 2048` (`1.76%`) |
| **X** | `8×` | `0` | 500 | 2048 | 71 | 2119 | `0x27` | `0.0383` | `0.0034°` | 1 | `3 / 2048` (`0.15%`) |
| **X** | `16×` | `0` | 500 | 2048 | 71 | 2120 | `0x27` | `0.0000` | `0.0000°` | 0 | `0 / 2048` (`0.00%`) |
| **Z** | `2×` | `0` | 500 | 2048 | 128 | 1646 | `0x33` | `0.0797` | `0.0070°` | 2 | `13 / 2048` (`0.63%`) |
| **Z** | `4×` | `0` | 500 | 2048 | 128 | 1648 | `0x33` | `0.1076` | `0.0095°` | 1 | `24 / 2048` (`1.17%`) |
| **Z** | `8×` | `0` | 500 | 2048 | 128 | 1648 | `0x33` | `0.0221` | `0.0019°` | 1 | `1 / 2048` (`0.05%`) |
| **Z** | `16×` | `0` | 500 | 2048 | 128 | 1647 | `0x33` | `0.0000` | `0.0000°` | 0 | `0 / 2048` (`0.00%`) |

*(Note: The small `SF=4×` single-LSB boundary toggle on both axes occurs when a standstill rotor sits near a `0.5 LSB` quantization threshold; at `SF=16×`, both axes quantize to 0 LSB jitter at standstill.)*

### Phase 3 — `MotionFirmware_Characterization` Bus Throughput & Qualification Gate
- **I2C Throughput (`encoder_rate`, 400 kHz Fast Mode, `TIMINGR = 0x10C0ECFF`):**
  - **X (`I2C4`):** 3 × 1024 reads, `504–506 µs/read` (~1,979 Hz), `0` NACK, `0` timeouts.
  - **Z (`I2C1`):** 3 × 1024 reads, `496–497 µs/read` (~2,013 Hz), `0` NACK, `0` timeouts.
  - **Alternating (`both`):** 3 × 2048 reads, `max_gap = 1004 µs` (~996 Hz/axis), `0` errors.
- **TMC2240 SPI Margin (`spi_rate`, all 3 drivers `ver=0x40`, `GSTAT=0x00`):**
  - `SPI/256` (`391 kHz`), `SPI/128` (`781 kHz`), `SPI/64` (`1.56 MHz`), and nominal `SPI/32` (`3.125 MHz`): **100% pass (3072/3072 reads, 0 mismatches)**.
  - `SPI/16` (`6.25 MHz`): 100% mismatch (upper bus speed boundary characterized; automatically restored to `/32`).
- **Magnet Qualification Gate:**
  - `RUN static x`: **PASS** (`n=1024`, `errors=0`, `p2p=0`, `status=0x27`, `agc=71`, `mag=2121`).
  - `RUN static z`: **FAIL** (`reason="bad_magnet_status"`, `status=0x33`).
  - `RUN enc_noise z (SF=2,4,8,16)`: **FAIL** (`reason="bad_magnet_status"`, `status=0x33`, `agc=128`, `mag=1647–1648`).

---

## 4. Files Recorded in This Directory

| File | Contents |
| :--- | :--- |
| `phase1_baseline_dump.log` | Full `stallguard_cli` `status`, `get`, and `diag` TMC2240 + AS5600 register dump |
| `phase1a_rotation_360.csv` | 1,010 rows: 0°–360° FWD + REV sweep (50 stops × 7.2° × 5 samples/stop, X & Z) |
| `phase1b_multispeed_repeatability.csv` | 34 rows: multi-speed (`0.25–2.5 rev/s`) & 5-rev bidirectional repeatability trials |
| `phase1c_hold_vs_off_emi.csv` | 400 rows: Drivers ON (24 V holding PWM) vs Drivers OFF (`ENN` HIGH) static EMI |
| `phase2_tuner_status.json` / `phase2_tuner_summary.json` | `as5600_tuner` profile metadata and trial summaries |
| `phase2a_sf_sweep_events.jsonl` | 16,384 lossless 500 Hz samples across `SF=2,4,8,16` (MATLAB-compatible NDJSON) |
| `phase2b_hyst_sweep_events.jsonl` | 8,192 lossless 500 Hz samples across `HYST=0,1,2,3` (`SF=2×`) |
| `phase2c_1khz_broadband_events.jsonl` | 1000 Hz broadband captures (Nyquist 500 Hz) |
| `phase3_characterization_events.jsonl` / `phase3_characterization_summary.json` | I2C rate, SPI rate, static precision, and official qualification-gate records |
| `summary.json` | Complete machine-readable summary of all phases |
| `fig1_rotation_360_profile.png` .. `fig4_multispeed_repeatability.png` | 300-DPI thesis figures |
| `matlab_as5600_analysis/` | Official MATLAB R2025b `analyze_as5600_noise.m` CSV, JSON, and spectral figure |

---

## 5. How to Re-Run & Generate the Before-vs-After Comparison Later

After adjusting Z's axial magnet airgap (you can flash `.\flash.cmd as5600_tuner` and run `stream z 20` on `COM11` to watch `AGC` drop from `128` toward `~64` live while positioning the magnet!), capture the post-fix dataset and generate the automatic Before-vs-After comparison:

```powershell
$post = "docs/testing/records/as5600_fixed_magnet_post_$(Get-Date -Format yyyyMMdd)"
$py   = "MotorControls/MotionFirmware/tools/as5600_magnet_study.py"

# 1. With stallguard_cli flashed:
uv run --with pyserial --with polars --with numpy --with scipy --with matplotlib python $py phase1-stallguard --port COM11 --out $post

# 2. Flash passive as5600_tuner and capture 500 Hz / 1 kHz sweeps:
MotorControls\MotionFirmware\flash.cmd as5600_tuner
Start-Sleep -Seconds 2
uv run --with pyserial --with polars --with numpy --with scipy --with matplotlib python $py phase2-tuner --port COM11 --out $post

# 3. Flash passive motion_characterization and confirm Z now passes the gate:
MotorControls\MotionFirmware\flash.cmd characterization
Start-Sleep -Seconds 2
uv run --with pyserial --with polars --with numpy --with scipy --with matplotlib python $py phase3-characterization --port COM11 --out $post

# 4. Analyze post-fix dataset + MATLAB + generate Before-vs-After overlay:
uv run --with pyserial --with polars --with numpy --with scipy --with matplotlib python $py analyze --dir $post
uv run --with pyserial --with polars --with numpy --with scipy --with matplotlib python $py compare `
    --before docs/testing/records/as5600_weak_magnet_baseline_20261206 `
    --after $post `
    --out "$post/before_vs_after"
```
