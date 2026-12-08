# /// script
# requires-python = ">=3.10"
# dependencies = [
#   "rerun-sdk==0.39.0",
#   "polars>=1.0",
#   "numpy>=2.0",
# ]
# ///
"""Export the 5-phase extended workbench RTT characterization suite into an interactive .rrd replay."""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np
import polars as pl
import rerun as rr
import rerun.blueprint as rrb

DEG_PER_COUNT = 360.0 / 4096.0
DEG_PER_USTEP = 360.0 / 3200.0

PHASES = [
    (
        "E1_Reset_Persistence",
        "phase_e1_reset_persistence.csv",
        "phase_e1_reset_persistence",
    ),
    ("E2_Current_SG4_Map", "phase_e2_current_sg4_map.csv", "phase_e2_current_sg4_map"),
    (
        "E3_Speed_Resonance_Accel",
        "phase_e3_speed_resonance_accel.csv",
        "phase_e3_speed_resonance_accel",
    ),
    ("E4_R_Axis_Sweep", "phase_e4_rot_axis_sweep.csv", "phase_e4_rot_axis_sweep"),
    ("E5_Thermal_Soak", "phase_e5_thermal_soak.csv", "phase_e5_thermal_soak"),
]


def build_scorecard_md(summary: dict) -> str:
    e1 = summary["phase_e1_reset_persistence"]
    e2 = summary["phase_e2_current_sg4_map"]
    e3 = summary["phase_e3_speed_resonance_accel"]
    e4 = summary["phase_e4_rot_axis_sweep"]
    e5 = summary["phase_e5_thermal_soak"]
    total_s = sum(summary[k]["timing"]["samples"] for _, _, k in PHASES)
    total_d = sum(summary[k]["timing"]["fw_drop"] for _, _, k in PHASES)
    any_slip = any(
        r["X"]["lost_steps"] or r["Z"]["lost_steps"] for r in e3["speed_sweep"]
    )
    tf = e5["thermal_fit"]
    return (
        "# Extended Workbench RTT Characterization Scorecard\n\n"
        f"- **Total Samples:** `{total_s:,}` @ `500 Hz` RTT Ch 1 (**Drops = `{total_d}`**)\n"
        f"- **E1 Cold-Reset Persistence:** 2x J-Link SWD resets — CAL_FLASH CRCs preserved = **`{e1['all_crcs_preserved']}`**\n"
        f"- **E2 Current x Speed SG4 Map:** `400..1200 mA` x `180..900 deg/s` (`{e2['timing']['samples']:,}` samples)\n"
        f"- **E3 Speed & Accel Envelope:** `30..1800 deg/s` (300 RPM) & `720..21,600 deg/s^2` — Lost steps: **`{'YES' if any_slip else 'ZERO'}`**\n"
        f"- **E4 R-Axis (`TIM23`):** `30..1260 deg/s`, `{e4['rot_completion_count']}` moves — All `MSCNT err = 0`: **`{e4['all_mscnt_zero']}`**\n"
        f"- **E5 3-Min Thermal Soak:** X `{tf['X']['t_start_c']:.1f} -> {tf['X']['t_end_c']:.1f} °C` "
        f"(plateau `{tf['X']['projected_plateau_c']:.1f} °C`), "
        f"Z `{tf['Z']['t_start_c']:.1f} -> {tf['Z']['t_end_c']:.1f} °C` "
        f"(plateau `{tf['Z']['projected_plateau_c']:.1f} °C`)\n"
    )


def build_blueprint() -> rrb.Blueprint:
    return rrb.Blueprint(
        rrb.Vertical(
            rrb.Horizontal(
                rrb.TimeSeriesView(
                    origin="/plots/velocity",
                    name="Angular Velocity — X/Z PLL & R Derived (deg/s)",
                ),
                rrb.TimeSeriesView(
                    origin="/plots/stallguard",
                    name="TMC2240 StallGuard4 — X / Z / R (SG4_RESULT)",
                ),
                column_shares=[1, 1],
            ),
            rrb.Horizontal(
                rrb.TimeSeriesView(
                    origin="/plots/thermal",
                    name="Thermal Soak & Current Scale (Temp °C / CS_ACTUAL)",
                ),
                rrb.TimeSeriesView(
                    origin="/plots/power_mag",
                    name="24 V Supply Rail (VM) & AS5600 Magnet Flux (MAG)",
                ),
                column_shares=[1, 1],
            ),
            rrb.Horizontal(
                rrb.TimeSeriesView(
                    origin="/plots/position",
                    name="Shaft Positions — X / Z / R (deg)",
                ),
                rrb.Tabs(
                    rrb.TextDocumentView(
                        origin="/summary", name="Extended Bench Scorecard"
                    ),
                    rrb.TextLogView(
                        origin="/events", name="Phase & Step Event Timeline"
                    ),
                ),
                column_shares=[1.2, 0.8],
            ),
            row_shares=[1.0, 1.0, 0.85],
        ),
        collapse_panels=True,
    )


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument(
        "--record-dir",
        type=Path,
        default=Path("docs/testing/records/rtt_bench_extended_20261208"),
    )
    args = ap.parse_args()
    record_dir = args.record_dir
    summary = json.loads((record_dir / "summary.json").read_text(encoding="utf-8"))
    out_rrd = record_dir / f"{record_dir.name}.rrd"

    rr.init("STM32H723_Extended_Workbench_RTT", spawn=False)
    rr.save(str(out_rrd))
    rr.send_blueprint(build_blueprint())

    # Static series styling matching light/consistent palette (X blue, Z emerald, R violet)
    series_styles = [
        ("/plots/velocity/X_vel_dps", [37, 99, 235], "X PLL Vel (deg/s)", 1.6),
        ("/plots/velocity/Z_vel_dps", [5, 150, 105], "Z PLL Vel (deg/s)", 1.6),
        ("/plots/velocity/R_vel_dps", [124, 58, 237], "R Derived Vel (deg/s)", 1.6),
        ("/plots/stallguard/X_sg4", [37, 99, 235], "X SG4", 1.5),
        ("/plots/stallguard/Z_sg4", [5, 150, 105], "Z SG4", 1.5),
        ("/plots/stallguard/R_sg4", [124, 58, 237], "R SG4", 1.8),
        ("/plots/thermal/X_temp_c", [37, 99, 235], "X Temp (°C)", 1.8),
        ("/plots/thermal/Z_temp_c", [5, 150, 105], "Z Temp (°C)", 1.8),
        ("/plots/thermal/X_cs", [96, 165, 250], "X CS_ACTUAL", 1.1),
        ("/plots/thermal/Z_cs", [52, 211, 153], "Z CS_ACTUAL", 1.1),
        ("/plots/power_mag/VM_V", [124, 58, 237], "VM Bus (V)", 1.5),
        ("/plots/power_mag/X_mag_div100", [37, 99, 235], "X MAG / 100", 1.3),
        ("/plots/power_mag/Z_mag_div100", [5, 150, 105], "Z MAG / 100", 1.3),
        ("/plots/position/X_deg", [37, 99, 235], "X Pos (deg)", 1.5),
        ("/plots/position/Z_deg", [5, 150, 105], "Z Pos (deg)", 1.5),
        ("/plots/position/R_deg", [124, 58, 237], "R Pos (deg)", 1.7),
    ]
    for path, col, nm, w in series_styles:
        rr.log(path, rr.SeriesLines(colors=col, names=nm, widths=w), static=True)

    rr.log(
        "/summary",
        rr.TextDocument(build_scorecard_md(summary), media_type=rr.MediaType.MARKDOWN),
        static=True,
    )

    t_offset = 0.0
    for phase_lbl, csv_name, _sum_key in PHASES:
        csv_path = record_dir / csv_name
        if not csv_path.exists():
            continue
        df = pl.read_csv(csv_path)
        t_local = df["t_s"].to_numpy().astype(np.float64)
        t_global = t_offset + t_local

        rr.set_time("time_s", duration=t_offset)
        rr.log(
            "/events", rr.TextLog(f"=== START {phase_lbl} ({len(df):,} samples) ===")
        )

        # Log tag transitions
        tags = df["phase_tag"].to_list()
        prev_tag = None
        for idx, tg in enumerate(tags):
            if tg != prev_tag:
                rr.set_time("time_s", duration=float(t_global[idx]))
                rr.log("/events", rr.TextLog(f"[{phase_lbl}] {tg}"))
                prev_tag = tg

        # Decimate ultra-long E5 soak by 2x (still 250 Hz!) so .rrd stays snappy & compact
        step = 2 if len(df) > 50000 else 1
        tg_s = t_global[::step]
        tl_s = t_local[::step]
        r_deg = df["r_pos_ustep"].to_numpy()[::step] * DEG_PER_USTEP
        dt = np.maximum(np.diff(tl_s), 1e-4)
        r_vel = np.concatenate([[0.0], np.diff(r_deg) / dt])

        times = rr.TimeColumn("time_s", duration=tg_s)
        columns_map = {
            "/plots/velocity/X_vel_dps": df["x_vel_dps"].to_numpy()[::step],
            "/plots/velocity/Z_vel_dps": df["z_vel_dps"].to_numpy()[::step],
            "/plots/velocity/R_vel_dps": r_vel,
            "/plots/stallguard/X_sg4": df["x_sg4"].to_numpy()[::step],
            "/plots/stallguard/Z_sg4": df["z_sg4"].to_numpy()[::step],
            "/plots/stallguard/R_sg4": df["r_sg4"].to_numpy()[::step],
            "/plots/thermal/X_temp_c": df["x_temp_c"].to_numpy()[::step],
            "/plots/thermal/Z_temp_c": df["z_temp_c"].to_numpy()[::step],
            "/plots/thermal/X_cs": df["x_cs"].to_numpy()[::step],
            "/plots/thermal/Z_cs": df["z_cs"].to_numpy()[::step],
            "/plots/power_mag/VM_V": df["vm_mv"].to_numpy()[::step] / 1000.0,
            "/plots/power_mag/X_mag_div100": df["x_mag"].to_numpy()[::step] / 100.0,
            "/plots/power_mag/Z_mag_div100": df["z_mag"].to_numpy()[::step] / 100.0,
            "/plots/position/X_deg": (
                df["x_pos_ustep"].to_numpy()[::step] - df["x_pos_ustep"].to_numpy()[0]
            )
            * DEG_PER_USTEP,
            "/plots/position/Z_deg": (
                df["z_pos_ustep"].to_numpy()[::step] - df["z_pos_ustep"].to_numpy()[0]
            )
            * DEG_PER_USTEP,
            "/plots/position/R_deg": r_deg,
        }
        for path, arr in columns_map.items():
            rr.send_columns(
                path,
                indexes=[times],
                columns=rr.Scalars.columns(scalars=arr.astype(np.float64)),
            )

        t_offset = float(t_global[-1]) + 2.0

    print(f"Saved {out_rrd} ({out_rrd.stat().st_size:,} bytes)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
