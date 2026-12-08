# /// script
# requires-python = ">=3.10"
# dependencies = [
#   "rerun-sdk==0.39.0",
#   "polars>=1.0",
#   "numpy>=2.0",
# ]
# ///
"""Export the 4-phase zero-drop SEGGER RTT full-machine diagnostic dataset to Rerun (.rrd).

Reads the 4 high-rate CSVs (`phase1_standstill_emi_off_vs_hold.csv`,
`phase2_rotation_360_cw_ccw.csv`, `phase3_velocity_sg4_sweep.csv`,
`phase4_3axis_xzr_simultaneous.csv`) and `summary.json` produced by
`run_rtt_full_diagnostics.py`, stitches them onto a unified `bench_time`
timeline with full 500-992 Hz columnar time series, animated 3-axis rotor dials
(X, Z, R), uncalibrated-vs-LUT INL curves, StallGuard4, magnetic health, power/
thermal traces, and an embedded diagnostic scorecard.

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
) -> tuple[np.ndarray, np.ndarray]:
    """Compute stepgen-referenced uncal and LUT-calibrated angle residuals (deg)."""
    pos_deg = pos_ustep.astype(np.float64) * DEG_PER_USTEP
    uncal_deg = unwrap_u12_deg(uncal_cnt)
    cal_deg = unwrap_u12_deg(cal_cnt)

    # Align sign against stepgen motion
    dp = pos_deg - pos_deg[0]
    du = uncal_deg - uncal_deg[0]
    sign = 1.0 if float(np.dot(dp, du)) >= 0.0 else -1.0

    err_uncal = sign * du - dp
    err_cal = sign * (cal_deg - cal_deg[0]) - dp
    err_uncal -= float(np.mean(err_uncal))
    err_cal -= float(np.mean(err_cal))
    return err_uncal, err_cal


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
                        origin="/plots/inl",
                        name="Phase 2: 360 deg INL — Uncal vs CAL_FLASH LUT (deg)",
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
                row_shares=[0.38, 0.34, 0.28],
            ),
            rrb.Vertical(
                rrb.TimeSeriesView(
                    origin="/plots/velocity",
                    name="X & Z Live PLL Velocity (deg/s) [500-992 Hz RTT]",
                ),
                rrb.TimeSeriesView(
                    origin="/plots/positions",
                    name="3-Axis Shaft Positions: X, Z, R (deg)",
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
    total_samples = (
        p1["timing"]["samples"]
        + p2["timing"]["samples"]
        + p3["timing"]["samples"]
        + p4["timing"]["samples"]
    )
    total_drops = (
        p1["timing"]["fw_drop"]
        + p2["timing"]["fw_drop"]
        + p3["timing"]["fw_drop"]
        + p4["timing"]["fw_drop"]
    )
    return "\n".join(
        [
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
                f"Z LUT `{p2['axes']['Z']['CW']['cal_err_rms_deg']:.3f} deg` "
                f"(**+{p2['axes']['Z']['lut_rms_reduction_pct']:.1f}%**); "
                f"**X LUT stale** (`{p2['axes']['X']['CW']['cal_err_rms_deg']:.3f} deg`, run `cal_lut x`) |"
            ),
            (
                f"| **3. -900..+900 Sweep** | {p3['timing']['effective_hz']:.2f} Hz | "
                f"{p3['timing']['samples']:,} ({p3['timing']['fw_drop']}) | "
                f"Z err <=0.045%, VM `{p3['vm_mv']['min'] / 1000:.3f}..{p3['vm_mv']['max'] / 1000:.3f} V`, "
                f"SG4 144..398 |"
            ),
            (
                f"| **4. 3-Axis X+Z+R** | {p4['timing']['effective_hz']:.1f} Hz | "
                f"{p4['timing']['samples']:,} ({p4['timing']['fw_drop']}) | "
                f"All 5 TIM23 moves `MSCNT err +0`, `{p4['rp_distinct_values']:,}` live R states |"
            ),
        ]
    )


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
        # Cardinal tick marks (0, 90, 180, 270 deg)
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


def log_series_styles() -> None:
    styles = [
        ("/plots/velocity/x_pll_dps", [56, 189, 248], "X PLL Velocity (deg/s)", 1.5),
        ("/plots/velocity/z_pll_dps", [251, 146, 60], "Z PLL Velocity (deg/s)", 1.5),
        ("/plots/positions/x_deg", [56, 189, 248], "X Stepgen Angle (deg)", 1.5),
        ("/plots/positions/z_deg", [251, 146, 60], "Z Stepgen Angle (deg)", 1.5),
        ("/plots/positions/r_deg", [74, 222, 128], "R Theta TIM23 (deg)", 2.0),
        ("/plots/sg4/x_sg4", [56, 189, 248], "X TMC2240 SG4", 1.5),
        ("/plots/sg4/z_sg4", [251, 146, 60], "Z TMC2240 SG4", 1.5),
        ("/plots/sg4/r_sg4", [74, 222, 128], "R TMC2240 SG4", 1.5),
        ("/plots/inl/x_uncal_deg", [148, 163, 184], "X Uncal INL (deg)", 1.1),
        ("/plots/inl/x_lut_deg", [244, 63, 94], "X Flash-LUT INL (stale, deg)", 1.8),
        ("/plots/inl/z_uncal_deg", [253, 186, 116], "Z Uncal INL (deg)", 1.1),
        ("/plots/inl/z_lut_deg", [34, 197, 94], "Z Flash-LUT INL (aligned, deg)", 1.8),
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
    target_hz: float = 60.0,
) -> int:
    """Log animated 3-axis needles at ~60 Hz so scrubbing is buttery smooth."""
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
            "Phase 4: Simultaneous 3-Axis X+Z+R Coordination (@ 898 Hz)",
            record_dir / "phase4_3axis_xzr_simultaneous.csv",
            "p4",
        ),
    ]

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
        send_scalar_col("/plots/positions/x_deg", t_s, xp_deg)
        send_scalar_col("/plots/positions/z_deg", t_s, zp_deg)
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
            # Mark OFF -> HOLD transition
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
            for tag_name in ("CW", "CCW"):
                mask = np.array([t == tag_name for t in tags], dtype=bool)
                if not np.any(mask):
                    continue
                t_seg = t_s[mask]
                xu_err, xc_err = compute_phase2_inl(
                    df["x_pos_ustep"].to_numpy()[mask],
                    df["x_uncal"].to_numpy()[mask],
                    df["x_cnt"].to_numpy()[mask],
                )
                zu_err, zc_err = compute_phase2_inl(
                    df["z_pos_ustep"].to_numpy()[mask],
                    df["z_uncal"].to_numpy()[mask],
                    df["z_cnt"].to_numpy()[mask],
                )
                send_scalar_col("/plots/inl/x_uncal_deg", t_seg, xu_err)
                send_scalar_col("/plots/inl/x_lut_deg", t_seg, xc_err)
                send_scalar_col("/plots/inl/z_uncal_deg", t_seg, zu_err)
                send_scalar_col("/plots/inl/z_lut_deg", t_seg, zc_err)
                rr.set_time("bench_time", duration=float(t_seg[0]))
                rr.log(
                    "/logs",
                    rr.TextLog(
                        f"Phase 2 {tag_name}: Z LUT RMS {np.sqrt(np.mean(zc_err**2)):.3f} deg | "
                        f"X LUT RMS {np.sqrt(np.mean(xc_err**2)):.3f} deg (stale, needs cal_lut x)"
                    ),
                )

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

        # Animate 3-axis dials using live calibrated encoder angles for X/Z and TIM23 angle for R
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
        "dial_frames": total_dial_frames,
        "timeline_s": round(t_offset - PHASE_GAP_S, 3),
    }


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Export 4-phase zero-drop RTT diagnostics to Rerun (.rrd)."
    )
    parser.add_argument(
        "--record-dir",
        type=Path,
        default=Path("docs/testing/records/rtt_full_diagnostics_20261208"),
        help="Directory containing phase1..phase4 CSVs and summary.json",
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
