#set page(
  paper: "us-letter",
  margin: (top: 0.46in, bottom: 0.46in, left: 0.50in, right: 0.50in),
  footer: context [
    #set text(size: 7.0pt, fill: rgb("#475569"))
    #line(length: 100%, stroke: 0.4pt + rgb("#CBD5E1"))
    #v(-4pt)
    XZ-Manipulator Controls — Empirical Calibration Proof Record (`as5600_post_lut_verified_20261208`)
    #h(1fr)
    STM32H723ZET6 · `CAL_FLASH 0x08060000` · Page #counter(page).display("1 of 1", both: true)
  ],
)

#set text(font: ("New Computer Modern", "Times New Roman"), size: 8.1pt, fill: rgb("#0F172A"))
#set par(justify: true, leading: 0.50em, first-line-indent: 0pt, spacing: 0.46em)
#set math.equation(numbering: "(1)")

#show heading.where(level: 1): it => {
  v(0.42em, weak: true)
  align(center)[
    #text(size: 8.6pt, weight: "bold", tracking: 0.04em)[#smallcaps(it.body)]
  ]
  v(0.20em, weak: true)
}

#let proofbox(title, body) = block(
  width: 100%,
  breakable: false,
  inset: (x: 5.5pt, y: 4pt),
  radius: 2pt,
  fill: rgb("#F8FAFC"),
  stroke: (left: 1.8pt + rgb("#0072B2"), rest: 0.4pt + rgb("#CBD5E1")),
)[
  #text(weight: "bold", size: 7.9pt, fill: rgb("#0F172A"))[#title] #body
]

// ==================== TITLE BANNER ====================
#align(center)[
  #text(size: 13.0pt, weight: "bold", tracking: -0.01em)[
    On-Silicon Fourier-Smoothed Look-Up Table Linearization of AS5600 12-Bit Magnetic Encoders: Mathematical Formulation and Empirical Proof
  ]
  #v(2pt)
  #text(size: 8.2pt, fill: rgb("#334155"))[
    XZ-Manipulator Motion Control Verification · Hardware-in-the-Loop Study (`2026-12-08`) · STM32H723ZET6 (400 MHz, $V_M = 23.8$ V)
  ]
]

#v(3pt)
#block(
  width: 100%,
  inset: (x: 7pt, y: 4.5pt),
  fill: rgb("#F1F5F9"),
  radius: 2pt,
  stroke: 0.4pt + rgb("#CBD5E1"),
)[
  #text(weight: "bold", size: 8.0pt)[Abstract—]#text(size: 7.9pt)[
    Diametric Hall magnetic encoders (ams AS5600, 12-bit) exhibit $0.9 degree$–$1.8 degree$ peak-to-peak (P2P) Integral Non-Linearity (INL) dominated by low-order spatial harmonics ($H_1, H_2, H_4$, typically attributed to magnet eccentricity, axial tilt, and Hall-array mismatch). We formulate and prove monotonicity and interpolation bounds for an on-MCU 256-bin Fourier-smoothed ($H = 6$) Q4 Look-Up Table (LUT) in STM32H7 Flash (`0x08060000`). Across simultaneous same-sweep raw vs. Flash-LUT 360° evaluations (referenced to stepper commanded angle), INL drops *7.53× P2P / 10.52× RMS* on X ($1.587 degree -> 0.211 degree$, $plus.minus 11.7 thin mu "m"$) and *5.41× P2P / 6.87× RMS* on Z ($0.932 degree -> 0.172 degree$, $plus.minus 1.9 thin mu "m"$), with all post-LUT harmonics $H_1$–$H_8 <= 0.019 degree$.
  ]
]

#v(3pt)

// ==================== FULL-WIDTH FIGURE 1 ====================
#figure(
  image("fig_inl_harmonics.svg", width: 97%),
  gap: 3.5pt,
  caption: text(size: 7.3pt)[
    *Empirical 360° Flash-LUT Proof (Simultaneous `raw_uncal` vs. Live Flash-LUT `raw`, 50 forward stops × 10 samples).* (a) X-axis (`I2C1`, 40 mm/rev) INL drops from $1.59 degree$ same-sweep raw to $0.21 degree$ P2P ($plus.minus 11.7 thin mu "m"$); (b) Z-axis (`I2C4`, 8 mm/rev) drops from $0.93 degree$ to $0.17 degree$ P2P ($plus.minus 1.9 thin mu "m"$), both approaching the shaded $plus.minus 1$ LSB ($plus.minus 0.088 degree$) floor; (c) dominant harmonics $H_1, H_2, H_4$ drop sharply and all post-LUT harmonics $H_1$–$H_8$ remain $<= 0.019 degree$.
  ],
)
#v(3pt)

// ==================== TWO-COLUMN BODY ====================
#columns(2, gutter: 0.20in)[

= I. Error Model & Fourier LUT Formulation
Let $theta in [0, 2 pi)$ be stepper-commanded shaft angle and $c in {0, dots, 4095}$ the AS5600 12-bit output ($Delta = 360 degree slash 4096 approx 0.0879 degree$). Under healthy near-field mounting (`AGC 36–74`, `MD=1`, `ML=0`, `MH=0`), measured angle obeys:
$ theta_"meas" (theta) = theta + underbrace(sum_(k=1)^6 [a_k cos(k theta) + b_k sin(k theta)], hat(e)_6 (theta)) + r(theta) + epsilon_q, $
where $|epsilon_q| <= Delta slash 2$. Low orders ($k = 1, 2, 4$) are typically associated with radial eccentricity, tilt, and 4-fold Hall orthogonality, while $H = 6$ acts as a zero-phase spatial low-pass filter rejecting high-frequency detent ripple.

The inverse map $f(theta) = theta - hat(e)_6(theta)$ is discretized at $N = 256$ uniform bins $phi_m = 2 pi m slash 256$ in Q4 fixed-point counts ($16 times$ native resolution) and evaluated in $O(1)$ via $i = floor(c slash 16)$ and $alpha = (c mod 16) slash 16$:
$ hat(theta)(c) = L[i] + alpha dot (L[(i + 1) mod 256] - L[i]). $

#proofbox("Theorem 1 (Strict Monotonicity & Bijectivity).")[
  If $sup_(theta in bb(T)^1) |(hat(e)_6)'(theta)| < 1$, then $f'(theta) = 1 - (hat(e)_6)'(theta) > 0$, making $f: bb(T)^1 -> bb(T)^1$ a strictly increasing bijection with zero foldback. _Proof:_ By the triangle inequality on Eq. (1) in phase-amplitude form, $|(hat(e)_6)'(theta)| <= sum_(k=1)^6 k A_k$. From the X-axis raw harmonics, $sum_(k=1)^6 k A_k = 3.11 degree = 0.0543 "rad/rad" << 1$, giving $f'(theta) >= 0.945 > 0$. Firmware `cal_lut` certifies discrete Q4 step $min_m Delta L_m = 15 > 0$ on both axes before Flash commit. #h(1fr) $square$
]

#v(2.5pt)
#proofbox("Theorem 2 (256-Bin Interpolation Bound).")[
  Over bin width $h = 2 pi slash 256 approx 0.0245$ rad, piecewise-linear error satisfies $||hat(e)_6 - hat(e)_"lin"||_infinity <= (h^2 slash 8) sum_(k=1)^6 k^2 A_k = 8.0 times 10^(-4) thin "deg" << Delta slash 2 = 0.044 degree$ ($> 55 times$ below quantization), fitting cleanly in a 1024-byte append-only `CAL_FLASH` slot. #h(1fr) $square$
]

#v(2.5pt)
#align(center)[
  #block(width: 100%, breakable: false, inset: (x: 3pt, y: 3.5pt), radius: 2pt, stroke: 0.4pt + rgb("#CBD5E1"), fill: rgb("#FFFFFF"))[
    #set text(size: 6.7pt)
    #grid(
      columns: (1fr, auto, 1fr, auto, 1fr, auto, 1fr),
      align: center + horizon,
      gutter: 1.5pt,
      rect(inset: 3pt, radius: 2pt, fill: rgb("#FEF3C7"), stroke: 0.6pt + rgb("#D97706"))[*AS5600* \ 12-bit $c$ \ 304 $mu$s IT],
      $->$,
      rect(inset: 3pt, radius: 2pt, fill: rgb("#E0F2FE"), stroke: 0.6pt + rgb("#0284C7"))[*CAL_FLASH* \ $i = c gt.double 4$ \ 256-bin Q4],
      $->$,
      rect(inset: 3pt, radius: 2pt, fill: rgb("#DCFCE7"), stroke: 0.6pt + rgb("#16A34A"))[*Q4 Interp* \ Eq. (2) \ $O(1)$ MAC],
      $->$,
      rect(inset: 3pt, radius: 2pt, fill: rgb("#F3E8FF"), stroke: 0.6pt + rgb("#7C3AED"))[*20 Hz PLL* \ $hat(theta), hat(omega)$ \ 500 Hz RTT],
    )
    #v(1.5pt)
    #text(size: 6.7pt, fill: rgb("#475569"))[*Fig. 2.* On-MCU runtime linearization & velocity observer (`STM32H723`).]
  ]
]

#colbreak()

= II. Empirical Verification (STM32H723)
LUTs were calibrated on-target (`cal_lut x 6`, `cal_lut z 6`), persisted in Bank 1 Sector 3 (`0x08060000`, CRC32 `0x52123795` X / `0x9ED869BB` Z), and verified across hard resets (`AIRCR.SYSRESETREQ`) on a separate post-calibration sweep with concurrent dual-I#super[2]C reads at *304 µs* (3.31× speedup).

#v(1.5pt)
#align(center)[
  #text(size: 7.3pt, weight: "bold")[TABLE I. Same-Sweep Raw vs. Live Flash-LUT Verification]
  #v(1.5pt)
  #set text(size: 6.85pt)
  #table(
    columns: (1.46fr, 0.97fr, 0.97fr),
    align: (left, center, center),
    stroke: none,
    inset: (x: 2.5pt, y: 2.3pt),
    table.hline(stroke: 0.85pt + black),
    table.header(
      [*Metric*], [*X-Axis* (40 mm/rev)], [*Z-Axis* (8 mm/rev)],
    ),
    table.hline(stroke: 0.45pt + black),
    [Same-Sweep Raw (P2P / RMS)], [`1.587°` / `0.419°`], [`0.932°` / `0.266°`],
    [Prior Stage 3 Run (cross-check)], [`1.807°` / `0.460°`], [`1.006°` / `0.277°`],
    [Offline `H=6` Sim (P2P)], [`0.204°` ($plus.minus 11.3 thin mu "m"$)], [`0.207°` ($plus.minus 2.3 thin mu "m"$)],
    table.hline(stroke: 0.35pt + rgb("#94A3B8")),
    [*Live Flash-LUT (P2P / RMS)*], [*`0.211°` / `0.040°`*], [*`0.172°` / `0.039°`*],
    [*Linear Carriage Equivalent*], [*`±11.7 µm`*], [*`±1.9 µm`*],
    [*Same-Sweep Reduction*], [*`7.53×` / `10.52×`*], [*`5.41×` / `6.87×`*],
    [Max Harmonic $H_1$–$H_8$ (Post)], [`0.0163°` (`≤0.019°`)], [`0.0186°` (`≤0.019°`)],
    [CW/CCW Hysteresis (RMS)], [`0.147°` (max `0.176°`)], [`0.084°` (max `0.176°`)],
    [Repeatability (16/16 cyc)], [`0.0000°` (0 cnt)], [`0.0000°` (0 cnt)],
    [24 V Hold EMI (`N=120`)], [`0.0255°` RMS, `ML=0`], [`0.0000°` RMS, `ML=0`],
    [500 Hz RTT PLL (`±900°/s`)], [`≤ 0.181%` (`0` drops)], [`≤ 0.074%` (`0` drops)],
    table.hline(stroke: 0.85pt + black),
  )
]

#v(1.5pt)
*Repeatability, EMI & Dynamic Velocity:* Across 17 multi-speed cycles ($0.25$–$2.5$ rev/s, up to $plus.minus 5$ revs), 16/16 energized cycles returned to *0.0000° (0 cnt)* with 0 I#super[2]C faults. Under 24 V hold PWM, static RMS noise stayed $<= 0.0255 degree$. Across an `11,286`-frame zero-drop 500 Hz SEGGER RTT sweep ($-900 dots +900 degree slash "s"$), the 20 Hz PLL tracked speed within *$<= 0.181%$* (X) and *$<= 0.074%$* (Z, $0.117 degree$ std shaft-vs-stepgen).

= III. Discussion & Conclusion
1. *Sim-to-Silicon Match:* Live P2P INL ($0.211 degree$ X, $0.172 degree$ Z) matches or beats the offline $H = 6$ simulation ($0.204 degree$ / $0.207 degree$), confirming negligible fixed-point or firmware implementation loss.
2. *Quantization & Detent Floor:* Residual RMS ($0.039 degree$–$0.040 degree$) sits near the 12-bit quantization floor ($Delta slash sqrt(12) = 0.0254 degree$) alongside CW/CCW stepper detent hysteresis ($0.084 degree$–$0.147 degree$ RMS); higher orders ($H > 6$) risk fitting stochastic detent ripple rather than deterministic magnetic distortion.
3. *Closed-Loop Readiness:* Reducing same-sweep INL to *$plus.minus 11.7 thin mu "m"$* (X) and *$plus.minus 1.9 thin mu "m"$* (Z) in $O(1)$ Flash lookup provides sub-20 $mu$m feedback across static and 150 RPM operation.
]
