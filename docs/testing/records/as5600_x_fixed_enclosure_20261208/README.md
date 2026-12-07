# AS5600 Final 3D-Printed X-Enclosure Diagnostic Study (2026-12-08)

Quantitative bench verification of the **new closer 3D-printed X-axis AS5600 enclosure** (`X = MOTOR0 + I2C1 J73`) alongside the nominal **Z-axis** reference (`Z = MOTOR1 + I2C4 J43 + J35 3.3 V`), completing a **3-stage airgap progression** on the exact same physical X-axis motor, magnet, and AS5600 sensor:

1. **Stage 1 — Too Far / Saturated ([`as5600_weak_magnet_baseline_20261206`](../as5600_weak_magnet_baseline_20261206/README.md)):** `STATUS = 0x33` (`ML = 1`), `AGC = 128` (0 headroom), `MAG = 1667.5`, **REJECTED** by qualification gate.
2. **Stage 2 — Marginal Manual Gap ([`as5600_x_marginal_gap_20261208`](../as5600_x_marginal_gap_20261208/README.md)):** `STATUS = 0x27` (`ML = 0`), `AGC = 121–123` (5–7 cnt headroom), `MAG = 2115.2`, passes gate but thermally exposed.
3. **Stage 3 — New 3D-Printed Close Enclosure (this dataset):** `STATUS = 0x67` (`MD=1, ML=0, MH=0`), **`AGC = 36–38`** (**90–92 cnt headroom below `ML`**, 36 cnt above `MH`), **`MAG = 2109.5`**, **4/4 PASS** on official qualification gate, **`0.000°` (`0 cnt`)** return-to-zero repeatability across 17 multi-speed cycles.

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
