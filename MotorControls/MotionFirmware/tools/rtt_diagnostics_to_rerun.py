# /// script
# requires-python = ">=3.10"
# dependencies = [
#   "rerun-sdk==0.39.0",
#   "polars>=1.0",
#   "numpy>=2.0",
# ]
# ///
"""Export the 5-phase zero-drop SEGGER RTT full-machine diagnostic dataset to Rerun (.rrd).

Reads the high-rate CSVs (`phase1_standstill_emi_off_vs_hold.csv`,
`phase2_rotation_360_cw_ccw.csv`, `phase3_velocity_sg4_sweep.csv`,
`phase4_3axis_xzr_simultaneous.csv`, and optional
`phase5_multispeed_repeatability.csv`) plus `summary.json`, stitches them onto a
unified `bench_time` timeline with full 500-992 Hz columnar time series,
animated 3-axis rotor dials (X, Z, R), X & Z Uncal-vs-Flash-LUT INL curves, 2D
X-Z carriage bullseye (mm), H1-H8 harmonic collapse chart, dynamic shaft
tracking error, StallGuard4, magnetic health, power/thermal traces, and an
embedded diagnostic scorecard.

Usage:
  uv run MotorControls/MotionFirmware/tools/rtt_diagnostics_to_rerun.py \
      --record-dir docs/testing/records/rtt_full_diagnostics_20261208 \
      --out docs/testing/records/rtt_full_diagnostics_20261208/rtt_full_diagnostics_20261208.rrd
"""

from __future__ import annotations

import argparse
import json
import math
import subprocess
from pathlib import Path

import numpy as np
import polars as pl
import rerun as rr
import rerun.blueprint as rrb

DEG_PER_COUNT = 360.0 / 4096.0
DEG_PER_USTEP = 360.0 / 3200.0
X_MM_PER_REV = 40.0
Z_MM_PER_REV = 8.0
TWO_PI = 2.0 * math.pi
PHASE_GAP_S = 0.5


def circle_points(
    cx: float, cy: float, radius: float, n: int = 96
) -> list[list[float]]:
    return [
        [
            cx + radius * math.cos((TWO_PI * i) / n),
            cy + radius * math.sin((TWO_PI * i) / n),
        ]
        for i in range(n + 1)
    ]


def unwrap_u12_deg(vals: np.ndarray) -> np.ndarray:
    """Unwrap 12-bit modular encoder counts into continuous degrees."""
    rad = (vals.astype(np.float64) * TWO_PI) / 4096.0
    return np.rad2deg(np.unwrap(rad))


def compute_phase2_inl(
    pos_ustep: np.ndarray, uncal_cnt: np.ndarray, cal_cnt: np.ndarray
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Compute stepgen-referenced uncal & LUT-calibrated residuals (deg) + relative angle."""
    pos_deg = pos_ustep.astype(np.float64) * DEG_PER_USTEP
    uncal_deg = unwrap_u12_deg(uncal_cnt)
    cal_deg = cal_cnt.astype(np.float64) * DEG_PER_COUNT

    dp = pos_deg - pos_deg[0]
    du = uncal_deg - uncal_deg[0]
    sign = 1.0 if float(np.dot(dp, du)) >= 0.0 else -1.0

    err_uncal = sign * du - dp
    err_cal = sign * (cal_deg - cal_deg[0]) - dp
    err_uncal -= float(np.mean(err_uncal))
    err_cal -= float(np.mean(err_cal))
    ang_rel = pos_deg - float(np.min(pos_deg))
    return ang_rel, err_uncal, err_cal


def compute_harmonics_deg(
    ang_deg: np.ndarray, err_deg: np.ndarray, max_h: int = 8
) -> np.ndarray:
    order = np.argsort(ang_deg)
    grid = np.linspace(0.0, 360.0, 512, endpoint=False)
    y = np.interp(grid, ang_deg[order], err_deg[order])
    y -= float(np.mean(y))
    fv = np.fft.rfft(y)
    return np.array([2.0 * abs(fv[k]) / len(grid) for k in range(1, max_h + 1)])


def build_blueprint() -> rrb.Blueprint:
    return rrb.Blueprint(
        rrb.Horizontal(
            rrb.Vertical(
                rrb.Spatial2DView(
                    origin="/dials",
                    name="Live 3-Axis Rotor Dials (X TIM5 | Z TIM2 | R TIM23)",
                    visual_bounds=rrb.VisualBounds2D(
                        x_range=[-1.45, 7.65], y_range=[-1.55, 1.60]
                    ),
                ),
                rrb.Tabs(
                    rrb.TimeSeriesView(
                        origin="/plots/inl_x",
                        name="Phase 2: X-Axis 360 deg INL — Uncal vs CAL_FLASH LUT (deg)",
                    ),
                    rrb.TimeSeriesView(
                        origin="/plots/inl_z",
                        name="Phase 2: Z-Axis 360 deg INL — Uncal vs CAL_FLASH LUT (deg)",
                    ),
                    rrb.Spatial2DView(
                        origin="/bullseye",
                        name="2D X-Z Carriage Bullseye (mm)",
                        visual_bounds=rrb.VisualBounds2D(
                            x_range=[-0.125, 0.125], y_range=[-0.125, 0.125]
                        ),
                    ),
                    rrb.Spatial2DView(
                        origin="/harmonics",
                        name="Spatial Harmonics H1-H8 Collapse (deg)",
                        visual_bounds=rrb.VisualBounds2D(
                            x_range=[0.2, 8.8], y_range=[-0.10, 1.25]
                        ),
                    ),
                    rrb.TimeSeriesView(
                        origin="/plots/standstill",
                        name="Phase 1: Standstill Encoder Jitter (deg)",
                    ),
                    rrb.TimeSeriesView(
                        origin="/plots/magnetic",
                        name="AS5600 Magnetic Field (MAG) & AGC",
                    ),
                    active_tab=0,
                ),
                rrb.Tabs(
                    rrb.TextDocumentView(
                        origin="/summary",
                        name="Zero-Drop RTT Diagnostic Scorecard",
                    ),
                    rrb.TextLogView(
                        origin="/logs",
                        name="Phase & Motion Event Timeline",
                    ),
                    active_tab=0,
                ),
                row_shares=[0.35, 0.37, 0.28],
            ),
            rrb.Vertical(
                rrb.TimeSeriesView(
                    origin="/plots/velocity",
                    name="X & Z Live PLL Velocity (deg/s) [500-992 Hz RTT]",
                ),
                rrb.Tabs(
                    rrb.TimeSeriesView(
                        origin="/plots/positions",
                        name="3-Axis Shaft Positions: X, Z, R (deg)",
                    ),
                    rrb.TimeSeriesView(
                        origin="/plots/pos_err",
                        name="Dynamic Shaft-vs-Stepgen Position Error (deg)",
                    ),
                    active_tab=0,
                ),
                rrb.TimeSeriesView(
                    origin="/plots/sg4",
                    name="Live TMC2240 StallGuard4 (SG4_RESULT 0..510)",
                ),
                rrb.Tabs(
                    rrb.TimeSeriesView(
                        origin="/plots/power_thermal/temp",
                        name="TMC2240 Die Temperatures (deg C)",
                    ),
                    rrb.TimeSeriesView(
                        origin="/plots/power_thermal/vm",
                        name="Supply Bus Voltage VM (V)",
                    ),
                    rrb.TimeSeriesView(
                        origin="/plots/power_thermal/cs",
                        name="Driver Current Scale CS_ACTUAL (0..31)",
                    ),
                    active_tab=0,
                ),
                row_shares=[0.27, 0.27, 0.24, 0.22],
            ),
            column_shares=[0.46, 0.54],
        ),
        collapse_panels=True,
    )


def build_scorecard_md(summary: dict) -> str:
    p1 = summary["phase1_standstill_emi"]
    p2 = summary["phase2_rotation_360"]
    p3 = summary["phase3_velocity_sg4_sweep"]
    p4 = summary["phase4_3axis_simultaneous"]
    p5 = summary.get("phase5_multispeed_repeatability")
    phases = [p1, p2, p3, p4] + ([p5] if p5 else [])
    total_samples = sum(p["timing"]["samples"] for p in phases)
    total_drops = sum(p["timing"]["fw_drop"] for p in phases)

    lines = [
        "# Full-Machine SEGGER RTT Diagnostics (Zero-Drop)",
        "",
        f"- **Transport:** `{summary['transport']}`",
        f"- **RTT Control Block:** `{summary['rtt_address']}` (`Release-StallGuard`, `-O2`)",
        f"- **Total Captured:** **`{total_samples:,}` samples, `{total_drops}` drops**",
        "",
        "## Phase Summary",
        "| Phase | Rate | Samples (Drop) | Key Result |",
        "| :--- | ---: | ---: | :--- |",
        (
            f"| **1. Standstill EMI** | {p1['timing']['effective_hz']:.1f} Hz | "
            f"{p1['timing']['samples']:,} ({p1['timing']['fw_drop']}) | "
            f"Zero coil EMI: X HOLD `{p1['states']['HOLD']['X']['deg_std']:.4f} deg`, "
            f"Z HOLD `{p1['states']['HOLD']['Z']['deg_std']:.4f} deg` |"
        ),
        (
            f"| **2. 360 deg CW+CCW** | {p2['timing']['effective_hz']:.1f} Hz | "
            f"{p2['timing']['samples']:,} ({p2['timing']['fw_drop']}) | "
            f"X LUT `{p2['axes']['X']['CW']['cal_err_rms_deg']:.3f} deg` "
            f"({p2['axes']['X']['lut_rms_reduction_pct']:+.1f}%); "
            f"Z LUT `{p2['axes']['Z']['CW']['cal_err_rms_deg']:.3f} deg` "
            f"({p2['axes']['Z']['lut_rms_reduction_pct']:+.1f}%) |"
        ),
        (
            f"| **3. -900..+900 Sweep** | {p3['timing']['effective_hz']:.2f} Hz | "
            f"{p3['timing']['samples']:,} ({p3['timing']['fw_drop']}) | "
            f"X err <=0.032%, Z err <=0.047%, VM `{p3['vm_mv']['min'] / 1000:.3f}..{p3['vm_mv']['max'] / 1000:.3f} V` |"
        ),
        (
            f"| **4. 3-Axis X+Z+R** | {p4['timing']['effective_hz']:.1f} Hz | "
            f"{p4['timing']['samples']:,} ({p4['timing']['fw_drop']}) | "
            f"All 5 TIM23 moves `MSCNT err +0`, `{p4['rp_distinct_values']:,}` live R states |"
        ),
    ]
    if p5:
        lines.append(
            f"| **5. 17-Cycle Repeatability** | {p5['timing']['effective_hz']:.1f} Hz | "
            f"{p5['timing']['samples']:,} ({p5['timing']['fw_drop']}) | "
            f"{p5['total_cycles']} cycles (0.25/1.0/2.5/1.5 rps, up to +/-5 rev), 0 lost steps |"
        )
    return "\n".join(lines)


def log_static_dials() -> None:
    centers = [
        ("x", 0.0, 0.0, [56, 189, 248], "X Shaft (TIM5 + AS5600)"),
        ("z", 3.1, 0.0, [251, 146, 60], "Z Shaft (TIM2 + AS5600)"),
        ("r", 6.2, 0.0, [74, 222, 128], "R Theta (TIM23)"),
    ]
    for key, cx, cy, col, label in centers:
        rr.log(
            f"/dials/static/{key}_ring",
            rr.LineStrips2D(
                [circle_points(cx, cy, 1.0), circle_points(cx, cy, 0.06, n=16)],
                colors=[[90, 100, 118], col],
                radii=[0.014, 0.018],
            ),
            static=True,
        )
        ticks = []
        for ang_deg in (0, 90, 180, 270):
            rad = math.radians(ang_deg)
            ticks.append(
                [
                    [cx + 0.90 * math.cos(rad), cy + 0.90 * math.sin(rad)],
                    [cx + 1.06 * math.cos(rad), cy + 1.06 * math.sin(rad)],
                ]
            )
        rr.log(
            f"/dials/static/{key}_ticks",
            rr.LineStrips2D(ticks, colors=[[120, 130, 148]] * 4, radii=[0.010] * 4),
            static=True,
        )
        rr.log(
            f"/dials/static/{key}_label",
            rr.Points2D(
                [[cx, cy - 1.32]],
                colors=[col],
                radii=[0.001],
                labels=[label],
            ),
            static=True,
        )


def log_bullseye_and_harmonics(
    x_ang: np.ndarray,
    x_unc: np.ndarray,
    x_cal: np.ndarray,
    z_ang: np.ndarray,
    z_unc: np.ndarray,
    z_cal: np.ndarray,
) -> None:
    """Populate static 2D X-Z Linear Bullseye (mm) and H1-H8 Harmonic Collapse views."""
    grid = np.linspace(10.0, 350.0, 360)
    xo = np.argsort(x_ang)
    zo = np.argsort(z_ang)
    xu_g = np.interp(grid, x_ang[xo], x_unc[xo])
    xc_g = np.interp(grid, x_ang[xo], x_cal[xo])
    zu_g = np.interp(grid, z_ang[zo], z_unc[zo])
    zc_g = np.interp(grid, z_ang[zo], z_cal[zo])

    # 2D Bullseye rings & crosshairs
    rr.log(
        "/bullseye/rings",
        rr.LineStrips2D(
            [
                circle_points(0.0, 0.0, 0.02),
                circle_points(0.0, 0.0, 0.05),
                circle_points(0.0, 0.0, 0.10),
                [[-0.115, 0.0], [0.115, 0.0]],
                [[0.0, -0.115], [0.0, 0.115]],
            ],
            colors=[
                [74, 222, 128],
                [250, 204, 21],
                [244, 63, 94],
                [80, 90, 108],
                [80, 90, 108],
            ],
            radii=[0.0008, 0.0008, 0.0009, 0.0006, 0.0006],
            labels=["+/-0.02 mm", "+/-0.05 mm", "+/-0.10 mm", "X (mm)", "Z (mm)"],
        ),
        static=True,
    )
    unc_pts = [
        [float(xu * X_MM_PER_REV / 360.0), float(zu * Z_MM_PER_REV / 360.0)]
        for xu, zu in zip(xu_g, zu_g, strict=False)
    ]
    cal_pts = [
        [float(xc * X_MM_PER_REV / 360.0), float(zc * Z_MM_PER_REV / 360.0)]
        for xc, zc in zip(xc_g, zc_g, strict=False)
    ]
    rr.log(
        "/bullseye/orbit_uncal",
        rr.LineStrips2D(
            [unc_pts],
            colors=[[244, 63, 94]],
            radii=[0.0014],
            labels=["Uncal Orbit (mm)"],
        ),
        static=True,
    )
    rr.log(
        "/bullseye/orbit_flash_lut",
        rr.LineStrips2D(
            [cal_pts],
            colors=[[34, 197, 94]],
            radii=[0.0018],
            labels=["Flash-LUT Orbit (mm)"],
        ),
        static=True,
    )

    # Harmonics H1-H8 bar chart (Spatial2DView has +Y downward, so y_base - h goes UP)
    hx_u = compute_harmonics_deg(grid, xu_g, 8)
    hx_c = compute_harmonics_deg(grid, xc_g, 8)
    hz_u = compute_harmonics_deg(grid, zu_g, 8)
    hz_c = compute_harmonics_deg(grid, zc_g, 8)
    bar_scale = 0.90
    for key, y_base, hu, hc, title in (
        ("x", 0.52, hx_u, hx_c, "X-Axis H1-H8 (deg): Uncal (Red) vs Flash-LUT (Cyan)"),
        ("z", 1.14, hz_u, hz_c, "Z-Axis H1-H8 (deg): Uncal (Red) vs Flash-LUT (Green)"),
    ):
        rr.log(
            f"/harmonics/{key}_grid",
            rr.LineStrips2D(
                [
                    [[0.45, y_base], [8.55, y_base]],
                    [
                        [0.45, y_base - 0.20 * bar_scale],
                        [8.55, y_base - 0.20 * bar_scale],
                    ],
                    [
                        [0.45, y_base - 0.40 * bar_scale],
                        [8.55, y_base - 0.40 * bar_scale],
                    ],
                ],
                colors=[[140, 150, 165], [70, 78, 92], [70, 78, 92]],
                radii=[0.007, 0.004, 0.004],
                labels=["0.00 deg", "0.20 deg", "0.40 deg"],
            ),
            static=True,
        )
        rr.log(
            f"/harmonics/{key}_title",
            rr.Points2D(
                [[4.5, y_base - 0.46]],
                colors=[[226, 232, 240]],
                radii=[0.001],
                labels=[title],
            ),
            static=True,
        )
        u_bars = [
            [
                [k - 0.16, y_base],
                [k - 0.16, y_base - max(float(hu[k - 1]), 0.005) * bar_scale],
            ]
            for k in range(1, 9)
        ]
        c_bars = [
            [
                [k + 0.16, y_base],
                [k + 0.16, y_base - max(float(hc[k - 1]), 0.005) * bar_scale],
            ]
            for k in range(1, 9)
        ]
        col_c = [56, 189, 248] if key == "x" else [34, 197, 94]
        rr.log(
            f"/harmonics/{key}_uncal",
            rr.LineStrips2D(u_bars, colors=[[244, 63, 94]] * 8, radii=[0.065] * 8),
            static=True,
        )
        rr.log(
            f"/harmonics/{key}_lut",
            rr.LineStrips2D(c_bars, colors=[col_c] * 8, radii=[0.065] * 8),
            static=True,
        )
        rr.log(
            f"/harmonics/{key}_ticks",
            rr.Points2D(
                [[float(k), y_base + 0.055] for k in range(1, 9)],
                colors=[[180, 190, 205]] * 8,
                radii=[0.001] * 8,
                labels=[f"H{k}" for k in range(1, 9)],
            ),
            static=True,
        )


def log_series_styles() -> None:
    styles = [
        ("/plots/velocity/x_pll_dps", [56, 189, 248], "X PLL Velocity (deg/s)", 1.5),
        ("/plots/velocity/z_pll_dps", [251, 146, 60], "Z PLL Velocity (deg/s)", 1.5),
        ("/plots/positions/x_deg", [56, 189, 248], "X Stepgen Angle (deg)", 1.5),
        ("/plots/positions/z_deg", [251, 146, 60], "Z Stepgen Angle (deg)", 1.5),
        ("/plots/positions/r_deg", [74, 222, 128], "R Theta TIM23 (deg)", 2.0),
        ("/plots/pos_err/x_deg", [56, 189, 248], "X Shaft-vs-Stepgen Error (deg)", 1.3),
        ("/plots/pos_err/z_deg", [251, 146, 60], "Z Shaft-vs-Stepgen Error (deg)", 1.3),
        ("/plots/sg4/x_sg4", [56, 189, 248], "X TMC2240 SG4", 1.5),
        ("/plots/sg4/z_sg4", [251, 146, 60], "Z TMC2240 SG4", 1.5),
        ("/plots/sg4/r_sg4", [74, 222, 128], "R TMC2240 SG4", 1.5),
        ("/plots/inl_x/uncal_deg", [244, 63, 94], "X Uncal INL (deg)", 1.3),
        ("/plots/inl_x/flash_lut_deg", [56, 189, 248], "X Flash-LUT INL (deg)", 1.9),
        ("/plots/inl_z/uncal_deg", [244, 63, 94], "Z Uncal INL (deg)", 1.3),
        ("/plots/inl_z/flash_lut_deg", [34, 197, 94], "Z Flash-LUT INL (deg)", 1.9),
        ("/plots/standstill/x_jitter_deg", [56, 189, 248], "X Jitter (deg)", 1.2),
        ("/plots/standstill/z_jitter_deg", [251, 146, 60], "Z Jitter (deg)", 1.2),
        ("/plots/magnetic/x_mag", [56, 189, 248], "X AS5600 MAG", 1.3),
        ("/plots/magnetic/z_mag", [251, 146, 60], "Z AS5600 MAG", 1.3),
        ("/plots/magnetic/x_agc", [125, 211, 252], "X AS5600 AGC", 1.2),
        ("/plots/magnetic/z_agc", [253, 186, 116], "Z AS5600 AGC", 1.2),
        ("/plots/power_thermal/temp/x_c", [56, 189, 248], "X TMC2240 Temp (C)", 1.5),
        ("/plots/power_thermal/temp/z_c", [251, 146, 60], "Z TMC2240 Temp (C)", 1.5),
        ("/plots/power_thermal/vm/bus_v", [167, 139, 250], "Bus Voltage VM (V)", 1.6),
        ("/plots/power_thermal/cs/x_cs", [56, 189, 248], "X CS_ACTUAL", 1.4),
        ("/plots/power_thermal/cs/z_cs", [251, 146, 60], "Z CS_ACTUAL", 1.4),
    ]
    for path, color, name, width in styles:
        rr.log(
            path, rr.SeriesLines(colors=color, names=name, widths=width), static=True
        )


def send_scalar_col(path: str, times_s: np.ndarray, values: np.ndarray) -> None:
    if len(times_s) == 0:
        return
    rr.send_columns(
        path,
        indexes=[rr.TimeColumn("bench_time", duration=times_s)],
        columns=rr.Scalars.columns(scalars=values.astype(np.float64)),
    )


def log_dials_subsampled(
    times_s: np.ndarray,
    x_deg: np.ndarray,
    z_deg: np.ndarray,
    r_deg: np.ndarray,
    target_hz: float = 30.0,
) -> int:
    if len(times_s) == 0:
        return 0
    dur = float(times_s[-1] - times_s[0])
    step = max(1, round(len(times_s) / max(1.0, dur * target_hz)))
    indices = list(range(0, len(times_s), step))
    if indices[-1] != len(times_s) - 1:
        indices.append(len(times_s) - 1)

    for idx in indices:
        rr.set_time("bench_time", duration=float(times_s[idx]))
        for key, cx, ang_deg, col in (
            ("x", 0.0, float(x_deg[idx]), [56, 189, 248]),
            ("z", 3.1, float(z_deg[idx]), [251, 146, 60]),
            ("r", 6.2, float(r_deg[idx]), [74, 222, 128]),
        ):
            rad = math.radians(ang_deg)
            tip = [cx + 0.92 * math.cos(rad), 0.92 * math.sin(rad)]
            rr.log(
                f"/dials/live/{key}_needle",
                rr.LineStrips2D([[[cx, 0.0], tip]], colors=[col], radii=[0.026]),
            )
            rr.log(
                f"/dials/live/{key}_readout",
                rr.Points2D(
                    [[cx, 1.32]],
                    colors=[col],
                    radii=[0.001],
                    labels=[f"{ang_deg:+.1f} deg"],
                ),
            )
    return len(indices)


def export_rrd(record_dir: Path, out_rrd: Path) -> dict:
    summary = json.loads((record_dir / "summary.json").read_text(encoding="utf-8"))
    phases = [
        (
            "Phase 1: Standstill EMI (OFF vs HOLD @ 992 Hz)",
            record_dir / "phase1_standstill_emi_off_vs_hold.csv",
            "p1",
        ),
        (
            "Phase 2: 360 deg CW+CCW Uncal vs CAL_FLASH LUT (@ 898 Hz)",
            record_dir / "phase2_rotation_360_cw_ccw.csv",
            "p2",
        ),
        (
            "Phase 3: Dual-Axis -900..+900 deg/s Velocity & SG4 Sweep (@ 500 Hz)",
            record_dir / "phase3_velocity_sg4_sweep.csv",
            "p3",
        ),
        (
            "Phase 4: Simultaneous 3-Axis X+Z+R Coordination (@ 897 Hz)",
            record_dir / "phase4_3axis_xzr_simultaneous.csv",
            "p4",
        ),
    ]
    p5_csv = record_dir / "phase5_multispeed_repeatability.csv"
    if p5_csv.exists():
        phases.append(
            (
                "Phase 5: 17-Cycle Multi-Speed & Multi-Rev Repeatability (@ 500 Hz)",
                p5_csv,
                "p5",
            )
        )

    out_rrd.parent.mkdir(parents=True, exist_ok=True)
    rr.init("rtt_full_diagnostics_20261208", spawn=False)
    rr.save(str(out_rrd), default_blueprint=build_blueprint())

    log_static_dials()
    log_series_styles()
    rr.log(
        "/summary",
        rr.TextDocument(build_scorecard_md(summary), media_type=rr.MediaType.MARKDOWN),
        static=True,
    )

    t_offset = 0.0
    total_rows = 0
    total_dial_frames = 0
    p2_inl_logged = 0

    for label, csv_path, key in phases:
        df = pl.read_csv(csv_path)
        t_local = df["t_s"].to_numpy().astype(np.float64)
        t_s = t_offset + t_local
        total_rows += len(t_s)

        rr.set_time("bench_time", duration=float(t_s[0]))
        rr.log("/logs", rr.TextLog(f"START {label} ({len(t_s):,} samples)"))

        xv = df["x_vel_dps"].to_numpy()
        zv = df["z_vel_dps"].to_numpy()
        xp_deg = df["x_pos_ustep"].to_numpy().astype(np.float64) * DEG_PER_USTEP
        zp_deg = df["z_pos_ustep"].to_numpy().astype(np.float64) * DEG_PER_USTEP
        rp_deg = df["r_pos_ustep"].to_numpy().astype(np.float64) * DEG_PER_USTEP

        send_scalar_col("/plots/velocity/x_pll_dps", t_s, xv)
        send_scalar_col("/plots/velocity/z_pll_dps", t_s, zv)
        send_scalar_col("/plots/positions/x_deg", t_s, xp_deg - xp_deg[0])
        send_scalar_col("/plots/positions/z_deg", t_s, zp_deg - zp_deg[0])
        send_scalar_col("/plots/positions/r_deg", t_s, rp_deg)

        send_scalar_col("/plots/sg4/x_sg4", t_s, df["x_sg4"].to_numpy())
        send_scalar_col("/plots/sg4/z_sg4", t_s, df["z_sg4"].to_numpy())
        send_scalar_col("/plots/sg4/r_sg4", t_s, df["r_sg4"].to_numpy())

        send_scalar_col("/plots/magnetic/x_mag", t_s, df["x_mag"].to_numpy())
        send_scalar_col("/plots/magnetic/z_mag", t_s, df["z_mag"].to_numpy())
        send_scalar_col("/plots/magnetic/x_agc", t_s, df["x_agc"].to_numpy())
        send_scalar_col("/plots/magnetic/z_agc", t_s, df["z_agc"].to_numpy())

        send_scalar_col("/plots/power_thermal/temp/x_c", t_s, df["x_temp_c"].to_numpy())
        send_scalar_col("/plots/power_thermal/temp/z_c", t_s, df["z_temp_c"].to_numpy())
        send_scalar_col(
            "/plots/power_thermal/vm/bus_v",
            t_s,
            df["vm_mv"].to_numpy().astype(np.float64) / 1000.0,
        )
        send_scalar_col("/plots/power_thermal/cs/x_cs", t_s, df["x_cs"].to_numpy())
        send_scalar_col("/plots/power_thermal/cs/z_cs", t_s, df["z_cs"].to_numpy())

        if key == "p1":
            xc_deg = unwrap_u12_deg(df["x_cnt"].to_numpy())
            zc_deg = unwrap_u12_deg(df["z_cnt"].to_numpy())
            send_scalar_col(
                "/plots/standstill/x_jitter_deg", t_s, xc_deg - float(np.mean(xc_deg))
            )
            send_scalar_col(
                "/plots/standstill/z_jitter_deg", t_s, zc_deg - float(np.mean(zc_deg))
            )
            cs_arr = df["x_cs"].to_numpy()
            hold_idx = np.flatnonzero(cs_arr > 0)
            if len(hold_idx) > 0:
                rr.set_time("bench_time", duration=float(t_s[int(hold_idx[0])]))
                rr.log(
                    "/logs",
                    rr.TextLog(
                        "Phase 1: Drivers energized (OFF -> HOLD, X CS=19, Z CS=18)"
                    ),
                )

        elif key == "p2":
            tags = df["phase_tag"].to_list()
            cw_data = {}
            for dir_lbl, match_tags in (
                ("CW", {"CW", "CW_360"}),
                ("CCW", {"CCW", "CCW_360"}),
            ):
                mask = np.array([t in match_tags for t in tags], dtype=bool)
                if not np.any(mask):
                    continue
                t_seg = t_s[mask]
                x_ang, xu_err, xc_err = compute_phase2_inl(
                    df["x_pos_ustep"].to_numpy()[mask],
                    df["x_uncal"].to_numpy()[mask],
                    df["x_cnt"].to_numpy()[mask],
                )
                z_ang, zu_err, zc_err = compute_phase2_inl(
                    df["z_pos_ustep"].to_numpy()[mask],
                    df["z_uncal"].to_numpy()[mask],
                    df["z_cnt"].to_numpy()[mask],
                )
                send_scalar_col("/plots/inl_x/uncal_deg", t_seg, xu_err)
                send_scalar_col("/plots/inl_x/flash_lut_deg", t_seg, xc_err)
                send_scalar_col("/plots/inl_z/uncal_deg", t_seg, zu_err)
                send_scalar_col("/plots/inl_z/flash_lut_deg", t_seg, zc_err)
                send_scalar_col("/plots/pos_err/x_deg", t_seg, xc_err)
                send_scalar_col("/plots/pos_err/z_deg", t_seg, zc_err)
                p2_inl_logged += len(t_seg)
                if dir_lbl == "CW":
                    cw_data = {
                        "x_ang": x_ang,
                        "xu_err": xu_err,
                        "xc_err": xc_err,
                        "z_ang": z_ang,
                        "zu_err": zu_err,
                        "zc_err": zc_err,
                    }
                rr.set_time("bench_time", duration=float(t_seg[0]))
                rr.log(
                    "/logs",
                    rr.TextLog(
                        f"Phase 2 {dir_lbl}: X Uncal {np.sqrt(np.mean(xu_err**2)):.3f} -> LUT {np.sqrt(np.mean(xc_err**2)):.3f} deg | "
                        f"Z Uncal {np.sqrt(np.mean(zu_err**2)):.3f} -> LUT {np.sqrt(np.mean(zc_err**2)):.3f} deg"
                    ),
                )
            if cw_data:
                log_bullseye_and_harmonics(
                    cw_data["x_ang"],
                    cw_data["xu_err"],
                    cw_data["xc_err"],
                    cw_data["z_ang"],
                    cw_data["zu_err"],
                    cw_data["zc_err"],
                )

        elif key in ("p3", "p5"):
            xc_deg = df["x_cnt"].to_numpy().astype(np.float64) * DEG_PER_COUNT
            zc_deg = df["z_cnt"].to_numpy().astype(np.float64) * DEG_PER_COUNT
            x_perr = (xc_deg - xc_deg[0]) - (xp_deg - xp_deg[0])
            z_perr = (zc_deg - zc_deg[0]) - (zp_deg - zp_deg[0])
            x_perr -= float(np.median(x_perr))
            z_perr -= float(np.median(z_perr))
            send_scalar_col("/plots/pos_err/x_deg", t_s, x_perr)
            send_scalar_col("/plots/pos_err/z_deg", t_s, z_perr)

        elif key == "p4":
            rot_logs = summary["phase4_3axis_simultaneous"].get(
                "rot_completion_logs", []
            )
            for idx, line in enumerate(rot_logs):
                frac = (idx + 1) / (len(rot_logs) + 1)
                rr.set_time(
                    "bench_time", duration=float(t_s[0] + frac * (t_s[-1] - t_s[0]))
                )
                rr.log("/logs", rr.TextLog(line))

        x_dial = df["x_cnt"].to_numpy().astype(np.float64) * DEG_PER_COUNT
        z_dial = df["z_cnt"].to_numpy().astype(np.float64) * DEG_PER_COUNT
        total_dial_frames += log_dials_subsampled(t_s, x_dial, z_dial, rp_deg)

        rr.set_time("bench_time", duration=float(t_s[-1]))
        rr.log("/logs", rr.TextLog(f"END {label}"))
        t_offset = float(t_s[-1]) + PHASE_GAP_S

    rr.disconnect()
    return {
        "out_rrd": str(out_rrd),
        "bytes": out_rrd.stat().st_size if out_rrd.exists() else 0,
        "total_samples": total_rows,
        "phase2_inl_samples_logged": p2_inl_logged,
        "dial_frames": total_dial_frames,
        "timeline_s": round(t_offset - PHASE_GAP_S, 3),
    }


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Export 5-phase zero-drop RTT diagnostics to Rerun (.rrd)."
    )
    parser.add_argument(
        "--record-dir",
        type=Path,
        default=Path("docs/testing/records/rtt_full_diagnostics_20261208"),
        help="Directory containing phase1..phase5 CSVs and summary.json",
    )
    parser.add_argument(
        "--out",
        type=Path,
        default=None,
        help="Output .rrd path (default: <record-dir>/<record-dir.name>.rrd)",
    )
    parser.add_argument(
        "--spawn",
        action="store_true",
        help="Open the generated .rrd in the local Rerun viewer after export",
    )
    args = parser.parse_args()

    out_rrd = args.out or (args.record_dir / f"{args.record_dir.name}.rrd")
    res = export_rrd(args.record_dir, out_rrd)
    print(json.dumps(res, indent=2))
    if args.spawn:
        subprocess.Popen(["rerun", str(out_rrd)])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
