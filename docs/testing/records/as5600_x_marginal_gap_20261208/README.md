# AS5600 Intermediate Airgap Diagnostic Study — Adjusted X Magnet (2026-12-08)

Quantitative bench characterization with the **canonical `docs/hardware/wiring.md` motor + I2C mapping** restored (`X = MOTOR0 + I2C1 J73`, `Z = MOTOR1 + I2C4 J43 + J35 3.3 V`) after the first manual airgap adjustment on the **X-axis (`I2C1`, `J73`)** AS5600 module while a closer 3D-printed X enclosure is being fabricated.

- **X-axis (`MOTOR0`, `I2C1` / `J73`):** `STATUS = 0x27` (`MD=1, ML=0, MH=0`), **`AGC = 121–123`** (94.5–96.1% FS — **only 5–7 counts headroom** below the 128 ceiling), `MAG = 2079–2139` (`2115.2` mean across 360°).
- **Z-axis (`MOTOR1`, `I2C4` / `J43` + `J35` 3.3 V):** `STATUS = 0x67` (`MD=1, ML=0, MH=0`), **`AGC = 73–73`** (57.0% FS — **55 counts headroom**), `MAG = 2108–2130` (`2121.9` mean across 360°).

This dataset captures the **Intermediate / Marginal X Airgap (`AGC ≈ 121–123`, `ML = 0`)** operating point — sitting cleanly between the saturated `I2C1 / J73` weak-magnet baseline ([`as5600_weak_magnet_baseline_20261206`](../as5600_weak_magnet_baseline_20261206/README.md), `AGC = 128`, `ML = 1`, `MAG ≈ 1667`) and the completed **Final 3D-Printed Close Enclosure** run ([`as5600_x_fixed_enclosure_20261208`](../as5600_x_fixed_enclosure_20261208/README.md), `AGC = 36–38`).

---

## 1. Test Setup & Hardware Conditions

- **Date / Time:** `2026-12-08` (00:43–00:53 WIB, UTC+7)
- **Controller:** BIGTREETECH SKR Octopus Pro V1.1 (`STM32H723ZET6` @ 400 MHz, 24 V SMPS `VM ≈ 23.8 V`)
- **Mechanical State:** Unmounted NEMA 17 motors on bench (free shafts, zero external load, TMC2240 die ~32 °C)
- **Verified Motor & AS5600 Mapping (`docs/hardware/wiring.md` §1 & §3):**
  - **X-axis (`MOTOR0`, Driver 0, `TIM5`, 40 mm/rev):** `I2C1` (`PB8` SCL / `PB9` SDA + 3.3 V + GND on `J73`)
  - **Z-axis (`MOTOR1`, Driver 1, `TIM2`, 8 mm/rev):** `I2C4` (`PB6` SCL / `PB7` SDA on `J43` `BL_Touch`, 3.3 V from `J35` `PWR-DET` Pin 3)
  - Confirmed 1-to-1 before capture via +45° jog verification (`jog x` moves only `I2C1`, `jog z` moves only `I2C4`).
- **Firmware Profiles Used (rebuilt after reverting `9a49c06`):**
  1. `MotionFirmware_StallGuardCLI` (Phase 1: 360° profile, multi-speed repeatability, 24 V holding-PWM EMI)
  2. `MotionFirmware_AS5600Tuner` (Phase 2: 100% passive `ENN=HIGH`, 500 Hz `SF` & `HYST` sweeps, 1 kHz broadband FFT)
  3. `MotionFirmware_Characterization` (Phase 3: 100% passive `ENN=HIGH`, I2C throughput, TMC2240 SPI margin, official `enc_noise` gate)
- **Capture & Analysis Scripts:** [`MotorControls/MotionFirmware/tools/as5600_magnet_study.py`](../../../../MotorControls/MotionFirmware/tools/as5600_magnet_study.py) + MATLAB R2025b [`MotorControls/matlab/scripts/analyze_as5600_noise.m`](../../../../MotorControls/matlab/scripts/analyze_as5600_noise.m)

---

## 2. Executive Summary — X (Marginal `AGC=121–123`) vs Z (Nominal `AGC=73`)

| Metric / Test | X-Axis (`I2C1` / `J73`, Marginal Gap) | Z-Axis (`I2C4` / `J43+J35`, Nominal Gap) | Engineering Interpretation |
| :--- | :---: | :---: | :--- |
| **`STATUS` register (360°)** | `0x27` (`MD=1, ML=0, MH=0`) | `0x67` (`MD=1, ML=0, MH=0`) | **`ML=1` cleared on X** across 100% of revolution |
| **`AGC` (0–128 @ 3.3 V)** | **`121–123`** (94.5–96.1% FS, **5–7 cnt margin**) | **`73–73`** (57.0% FS, **55 cnt margin**) | X is functional at room temp, but **vulnerable to thermal flux drop** (~−0.12%/°C) until the closer 3D-printed mount brings AGC into `55–80` |
| **`MAGNITUDE` (CORDIC, 360°)** | `2115.2` (`2098–2139`, `1.62%` mod) | `2121.9` (`2108–2130`, `0.99%` mod) | **+26.8% flux recovery on `J73`** vs previous `1667.5` weak baseline; AGC loop is back in regulation |
| **Firmware `enc_noise` Gate (`motion_characterization`)** | **PASS** (all 4 `SF = 2, 4, 8, 16`, `0` err, `0` overruns) | **PASS** (all 4 `SF = 2, 4, 8, 16`, `0` err, `0` overruns) | Official Stage-2 `enc_noise` gate now passes on **both** axes |
| **360° Angular INL (`e(θ)`, 50 stops × 7.2°)** | **`0.580°` P2P** (`0.142°` RMS), `H1=0.089°` | `0.932°` P2P (`0.273°` RMS), `H1=0.338°` | X's radial concentricity is **excellent** (`H1 = 0.089°`); preserve this alignment in the new 3D-printed housing |
| **Bidirectional Repeatability (17 cycles, 0.25–2.5 rps)** | **Max return err `0.000°` (`0 cnt`)**, 0 I2C err | Max return err `0.176°` (`2 cnt`), 0 I2C err | Both axes repeat cleanly within `≤ 2 counts` |
| **Static RMS Noise @ `SF=2×`, 500 Hz (`HYST=0`)** | `0.1529 cnt` (`0.0134°`), `1 cnt` P2P | `0.1938 cnt` (`0.0170°`), `1 cnt` P2P | Both sit well under 1 LSB P2P; MATLAB recommends hardware `SF` only (no software filter needed) |
| **Static RMS Noise @ `SF=16×`, 500 Hz (`HYST=0`)** | `0.0312 cnt` (`0.0027°`), `1 cnt` P2P | `0.1008 cnt` (`0.0089°`), `1 cnt` P2P | Smooth monotonic bandwidth roll-off on both axes |
| **24 V Holding-PWM EMI (`ENN` OFF → ON)** | `0.000 → 0.000 cnt` (`p2p 0 → 0`) | `0.239 → 0.409 cnt` (`1.72×`, `p2p 1 → 1`) | Both remain `≤ 1 count` P2P under 24 V StealthChop hold |
| **I2C Bus Throughput (400 kHz, 3072 reads)** | `499–501 µs` (~1.998 kHz), **0 errors** | `508–511 µs` (~1.961 kHz), **0 errors** | Both independent buses run error-free; alternating `max_gap = 1012 µs` |

---

## 3. Detailed Phase Results

### Phase 1A — Full-Revolution (0°–360°) Angular Profile (`phase1a_rotation_360.csv`)
![Figure 1: 360-degree profile](fig1_rotation_360_profile.png)

| Axis | `MAG` Mean (Min–Max) | `MAG` Mod | `AGC` Range | `ML=1` Duty | INL P2P | INL RMS | 1st Harm (`H1`, Ecc.) | 2nd Harm (`H2`, Tilt) | FWD/REV Hyst RMS | 360° Closure Err |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **X (`I2C1`)** | `2115.2` (`2098–2139`) | `1.62%` | `121–123` | `0.0%` | `0.580°` (`6.6 cnt`) | `0.142°` | `0.089°` | `0.149°` | `0.100°` | `-0.088°` |
| **Z (`I2C4`)** | `2121.9` (`2108–2130`) | `0.99%` | `73–73` | `0.0%` | `0.932°` (`10.6 cnt`) | `0.273°` | `0.338°` | `0.180°` | `0.098°` | `-0.088°` |

### Phase 1B — Multi-Speed & Multi-Revolution Repeatability (`phase1b_multispeed_repeatability.csv`)
![Figure 4: Multi-speed repeatability](fig4_multispeed_repeatability.png)

| Profile | Speed | Travel | X Max `|Return Err|` | X Mean `|Fwd Err|` | Z Max `|Return Err|` | Z Mean `|Fwd Err|` | `ML=1` Cycles (X / Z) |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `slow_0.25rps` | `0.25 rev/s` | `±1 rev` × 5 | `0.000°` (`0 cnt`) | `1.2 cnt` | `0.176°` (`2 cnt`) | `1.8 cnt` | `0/5` / `0/5` |
| `med_1.0rps` | `1.00 rev/s` | `±1 rev` × 5 | `0.000°` (`0 cnt`) | `1.2 cnt` | `0.088°` (`1 cnt`) | `1.2 cnt` | `0/5` / `0/5` |
| `fast_2.5rps` | `2.50 rev/s` | `±1 rev` × 5 | `0.000°` (`0 cnt`) | `1.6 cnt` | `0.088°` (`1 cnt`) | `1.0 cnt` | `0/5` / `0/5` |
| `long_5rev_1.5rps` | `1.50 rev/s` | `±5 rev` × 2 | `0.000°` (`0 cnt`) | `1.5 cnt` | `0.088°` (`1 cnt`) | `1.0 cnt` | `0/2` / `0/2` |

### Phase 2 — Uniform-Cadence Noise, `SF`/`HYST` Sweeps & FFT/PSD
Lossless `500 Hz` captures (`0` overruns, `0` drops, `0` I2C errors) cross-verified bit-identically between Python (`summary.json`) and MATLAB R2025b ([`matlab_as5600_analysis/as5600_noise_summary.csv`](matlab_as5600_analysis/as5600_noise_summary.csv)).

![Figure 2: Static noise and PSD](fig2_static_noise_and_psd.png)
![Figure 3: Filter and EMI trade-offs](fig3_filter_and_emi_tradeoffs.png)

| Axis | `SF` | `HYST` | Rate (Hz) | `N` | `AGC` | `MAG` | `STATUS` | RMS (cnt) | RMS (°) | P2P (cnt) | Dom. Freq (Hz) | MATLAB Recommendation |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| **X** | `2×` | `0` | 500 | 2048 | 121 | 2080 | `0x27` | `0.1529` | `0.0134°` | 1 | `131.35` | Hardware SF sufficient |
| **X** | `4×` | `0` | 500 | 2048 | 121 | 2080 | `0x27` | `0.3152` | `0.0277°` | 1 | `127.44` | Hardware SF sufficient |
| **X** | `8×` | `0` | 500 | 2048 | 121 | 2079 | `0x27` | `0.1498` | `0.0132°` | 1 | `202.88` | Hardware SF sufficient |
| **X** | `16×` | `0` | 500 | 2048 | 121 | 2080 | `0x27` | `0.0312` | `0.0027°` | 1 | `187.50` | Hardware SF sufficient |
| **Z** | `2×` | `0` | 500 | 2048 | 73 | 2124 | `0x67` | `0.1938` | `0.0170°` | 1 | `80.32` | Hardware SF sufficient |
| **Z** | `4×` | `0` | 500 | 2048 | 73 | 2123 | `0x67` | `0.3920` | `0.0344°` | 1 | `36.87` | Hardware SF sufficient |
| **Z** | `8×` | `0` | 500 | 2048 | 73 | 2124 | `0x67` | `0.2598` | `0.0228°` | 1 | `229.00` | Hardware SF sufficient |
| **Z** | `16×` | `0` | 500 | 2048 | 73 | 2124 | `0x67` | `0.1008` | `0.0089°` | 1 | `37.84` | Hardware SF sufficient |

*(Note: Both standstill rotors happened to rest near a `0.5 LSB` quantization boundary during Phase 2, causing harmless single-LSB boundary toggling (`P2P = 1 cnt`); at `SF=16×`, RMS drops to `0.031 cnt` on X and `0.101 cnt` on Z.)*

### Phase 3 — `MotionFirmware_Characterization` Bus Throughput & Qualification Gate
- **I2C Throughput (`encoder_rate`, 400 kHz Fast Mode, `TIMINGR = 0x10C0ECFF`):**
  - **X (`I2C1`):** 3 × 1024 reads, `499–501 µs/read` (~1,998 Hz), `0` NACK, `0` timeouts.
  - **Z (`I2C4`):** 3 × 1024 reads, `508–511 µs/read` (~1,961 Hz), `0` NACK, `0` timeouts.
  - **Alternating (`both`):** 3 × 2048 reads, `max_gap = 1012 µs` (~988 Hz/axis), `0` errors.
- **TMC2240 SPI Margin (`spi_rate`, all 3 drivers `ver=0x40`, `GSTAT=0x00`):**
  - `SPI/256` (`391 kHz`), `SPI/128` (`781 kHz`), `SPI/64` (`1.56 MHz`), and nominal `SPI/32` (`3.125 MHz`): **100% pass (3072/3072 reads, 0 mismatches)**.
  - `SPI/16` (`6.25 MHz`): 100% mismatch; automatically restored to `/32`.
- **Official `enc_noise` Qualification Gate (`SF = 2, 4, 8, 16`, 500 Hz × 2048):**
  - **X:** **4/4 PASS** (`status = 0x27`, `agc = 121`, `mag = 2079–2080`, `p2p_cnt = 1`, `errors = 0`, `overruns = 0`).
  - **Z:** **4/4 PASS** (`status = 0x67`, `agc = 73`, `mag = 2123`, `p2p_cnt = 1`, `errors = 0`, `overruns = 0`).

---

## 4. Direct Comparison vs Weak-Magnet Baseline (`2026-12-06` -> `2026-12-08`)

Overlay of the same physical **X (`I2C1 / J73`)** motor and magnet from [`as5600_weak_magnet_baseline_20261206`](../as5600_weak_magnet_baseline_20261206/README.md) (`AGC = 128`, `ML = 100%`, `MAG = 1667.5`) to this intermediate adjusted gap (`AGC = 121–123`, `ML = 0%`, `MAG = 2115.2`):

![Before vs Intermediate X-Axis Comparison](fig_compare_x_before_vs_after.png)

- **Magnetic flux recovery:** `+447.7` counts (`+26.8%`, `1667.5 -> 2115.2`), unpinning `AGC` from `128 -> 121–123` and clearing `ML = 1` across 100% of 360°.
- **Physical identity proof:** Panel (c) shows the 360° angular non-linearity residual `e(θ)` overlays phase-for-phase (`INL P2P = 0.58°` in both runs), confirming identical physical rotor/magnet geometry.

---

## 5. Completed Follow-Up — Final 3D-Printed X Enclosure

1. The closer 3D-printed AS5600 enclosure on **X (`MOTOR0`, `J73`)** has been mounted and characterized in [`as5600_x_fixed_enclosure_20261208`](../as5600_x_fixed_enclosure_20261208/README.md) (`AGC = 36–38`, `ML = 0`, 4/4 PASS, `0.000°` repeatability; `INL P2P = 1.81°` due to near-field/mount harmonics).
2. Re-run or reproduce the before-vs-after comparison with:
   ```powershell
   uv run --with pyserial --with polars --with numpy --with scipy --with matplotlib `
       python MotorControls/MotionFirmware/tools/as5600_magnet_study.py compare `
       --before docs/testing/records/as5600_x_marginal_gap_20261208 `
       --after  docs/testing/records/as5600_x_fixed_enclosure_20261208 `
       --axis x --out docs/testing/records/as5600_x_fixed_enclosure_20261208
   ```
