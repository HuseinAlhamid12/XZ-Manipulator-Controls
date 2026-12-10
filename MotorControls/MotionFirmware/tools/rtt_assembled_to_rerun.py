# /// script
# requires-python = ">=3.10"
# dependencies = [
#   "rerun-sdk==0.39.0",
#   "polars>=1.0",
#   "numpy>=2.0",
# ]
# ///
"""Export the 6-phase assembled XZ-Manipulator RTT diagnostics into an interactive .rrd replay.

Features:
- Real Siemens NX CAD 3D Digital Twin (/gantry3d): loads color-preserving kinematic GLBs built
  from Hardware/CAD/FullAsm.stpx (static 40x40 Z column + rail + top bearing + Z stepper/AS5600,
  spinning T8x8 leadscrew + flexible coupler, gliding Z carriage + cantilevered X boom + X motor,
  sliding X-Carriage saddle + R NEMA-11 stepper, and counter-rotating meshing 20T gold spur gears
  + yawing hexagonal gripper with index marker), plus soft-limit workspace wireframe, live amber
  nozzle trajectory trail, and thermally color-mapped TMC2240 heatsinks on the Octopus Pro PCB.
- Full-rate (500 Hz) columnar time series for all kinematic, PLL velocity, StallGuard4, and
  following-error channels, plus lossless 25 Hz slow-polled SPI/I2C channels (temp, CS, VM, MAG).
- Executive Markdown Scorecard (/summary) & Phase/Step Event Timeline (/events).
"""

from __future__ import annotations

import argparse
import json
import math
from itertools import pairwise
from pathlib import Path

import numpy as np
import polars as pl
import rerun as rr
import rerun.blueprint as rrb

DEG_PER_COUNT = 360.0 / 4096.0
DEG_PER_USTEP = 360.0 / 3200.0
X_MM_PER_REV = 40.0
Z_MM_PER_REV = 8.0
X_MM_PER_USTEP = X_MM_PER_REV / 3200.0
Z_MM_PER_USTEP = Z_MM_PER_REV / 3200.0

COL_X = [56, 189, 248]
COL_Z = [16, 185, 129]
COL_R = [167, 139, 250]
COL_AMBER = [251, 191, 36]
COL_RED = [244, 63, 94]

# Exact CAD kinematic pivots (meters) in FullAsm.stpx coordinate frame:
#   CAD +Z = vertical Z axis (leadscrew at X=61 mm, Y=0 mm)
#   CAD +Y = horizontal X-boom axis (MGN12 rail along Y=[-30, 270] mm)
#   CAD +X = front depth (X-Carriage shelf protrudes along +X)
PIVOT_LEADSCREW = [0.061, 0.0, 0.0]
PIVOT_R_MOTOR = [0.13172, 0.11938, 0.003]
PIVOT_R_NOZZLE = [0.15140, 0.09670, 0.003]
NOZZLE_TIP_CAD = [0.15140, 0.09670, -0.035]  # bottom tip of hex gripper at CAD pose

# Offsets mapping hardware homed coordinates (x_mm, z_mm) -> CAD displacement (dy_m, dz_m):
#   Z: CAD pose sits at z_mm = 20.0 mm so z=[0..93.7] maps to dz=[-20.0..+73.7] mm
#      (clears flexible coupler below and stops 2 mm shy of ZaxisTopMount at Z=150 mm)
#   X: CAD pose sits at x_mm = 38.0 mm so x=[0..224.0] maps to dy=[-38.0..+186.0] mm
#      (soft min 10 mm clears ZGantry cleanly; soft max 213.8 mm reaches far tip of MGN12 rail)
CAD_Z_REF_MM = 20.0
CAD_X_REF_MM = 38.0

CAD_GLB_FILES = (
    "static_column.glb",
    "z_leadscrew.glb",
    "z_boom.glb",
    "x_saddle.glb",
    "r_motor_gear.glb",
    "r_nozzle_gear.glb",
)

PHASES = [
    ("A1_Homing_Repeatability", "phase_a1_homing_repeatability.csv", "phase_a1_homing"),
    (
        "A2_Closed_Loop_Tracking",
        "phase_a2_closed_loop_tracking.csv",
        "phase_a2_closed_loop",
    ),
    (
        "A3_Loaded_Speed_Envelope",
        "phase_a3_loaded_speed_envelope.csv",
        "phase_a3_speed_envelope",
    ),
    ("A4_3Axis_Pick_Place", "phase_a4_3axis_pick_place.csv", "phase_a4_pick_place"),
    (
        "A5_Loaded_Thermal_Soak",
        "phase_a5_loaded_thermal_soak.csv",
        "phase_a5_thermal_soak",
    ),
    (
        "A6_Standstill_Gravity",
        "phase_a6_standstill_gravity_hold.csv",
        "phase_a6_standstill_hold",
    ),
]


def lerp(a: float, b: float, t: float) -> float:
    return a + (b - a) * t


def lerp_rgb(c0: list[int], c1: list[int], t: float) -> list[int]:
    tc = max(0.0, min(1.0, t))
    return [round(lerp(c0[i], c1[i], tc)) for i in range(3)]


def temp_to_rgb(temp_c: float) -> list[int]:
    stops = [
        (32.0, [56, 189, 248]),
        (45.0, [52, 211, 153]),
        (58.0, [250, 204, 21]),
        (72.0, [249, 115, 22]),
        (88.0, [239, 68, 68]),
    ]
    if temp_c <= stops[0][0]:
        return list(stops[0][1])
    for (t0, c0), (t1, c1) in pairwise(stops):
        if temp_c <= t1:
            return lerp_rgb(c0, c1, (temp_c - t0) / (t1 - t0))
    return list(stops[-1][1])


def compute_follow_err_um(
    pos_ustep: np.ndarray,
    enc_cnt: np.ndarray,
    enc_ratio: float,
    mm_per_ustep: float,
) -> np.ndarray:
    ratio = enc_ratio if abs(enc_ratio) > 0.5 else 1.28
    dp = pos_ustep.astype(np.float64) - float(pos_ustep[0])
    dc = (enc_cnt.astype(np.float64) - float(enc_cnt[0])) / ratio
    err_um = (dc - dp) * mm_per_ustep * 1000.0
    err_um -= float(np.median(err_um))
    return err_um


def build_scorecard_md(summary: dict) -> str:
    a1 = summary["phase_a1_homing"]
    a2 = summary["phase_a2_closed_loop"]
    a3 = summary["phase_a3_speed_envelope"]
    a4 = summary["phase_a4_pick_place"]
    a5 = summary["phase_a5_thermal_soak"]
    a6 = summary["phase_a6_standstill_hold"]
    cal = summary["calibrated_workspace"]
    rep = a1["repeatability"]
    bl = a2["backlash_midpoint"]
    tf = a5["thermal_fit"]
    gb = a6["gravity_backdrive_on_off"]
    ret = a5["net_return_err_cnt"]

    total_s = sum(summary[k]["timing"]["samples"] for _, _, k in PHASES)
    total_d = sum(summary[k]["timing"]["fw_drop"] for _, _, k in PHASES)
    return (
        "# Assembled XZ-Manipulator Full RTT Diagnostic Scorecard\n\n"
        f"- **Total Telemetry:** `{total_s:,}` samples @ `500 Hz` RTT Ch 1 (**Drops = `{total_d}`**)\n"
        f"- **A1 3\u00d7 2-End Homing:** X `{rep['X']['travel_mean_mm']:.2f} mm` (`\u03c3 = {rep['X']['travel_std_um']:.1f} µm`, soft `{cal['X']['soft_min_mm']:.1f}..{cal['X']['soft_max_mm']:.1f} mm`), "
        f"Z `{rep['Z']['travel_mean_mm']:.2f} mm` (`\u03c3 = {rep['Z']['travel_std_um']:.1f} µm`, soft `{cal['Z']['soft_min_mm']:.1f}..{cal['Z']['soft_max_mm']:.1f} mm`)\n"
        f"- **A2 Closed-Loop & Backlash:** X backlash `{bl['X']['bidir_hysteresis_um']:.1f} µm`, Z backlash `{bl['Z']['bidir_hysteresis_um']:.1f} µm`; "
        f"Z gravity SG4 UP `{a2['gravity_asymmetry_Z'].get('UP', {}).get('sg4_mean', 0):.1f}` vs DN `{a2['gravity_asymmetry_Z'].get('DOWN', {}).get('sg4_mean', 0):.1f}`\n"
        f"- **A3 Loaded Speed Envelope:** `{len(a3.get('X_envelope', []))}` X legs, `{len(a3.get('Z_envelope', []))}` Z legs, faults = `{len(a3.get('faults', []))}`\n"
        f"- **A4 3-Axis Pick-and-Place:** `{a4['cycles_completed']}` cycles, mean `{a4['mean_cycle_time_s']:.2f} s` (`{a4['throughput_picks_per_min']:.1f} picks/min`), R `MSCNT=0` = **`{a4['all_mscnt_zero']}`**\n"
        f"- **A5 2-Min Loaded Thermal Soak:** `{a5['soak_cycles']}` cycles (`X {a5['total_distance_m']['X']:.1f} m`, `Z {a5['total_distance_m']['Z']:.1f} m`); "
        f"X `{tf['X']['t_start_c']:.1f} -> {tf['X']['t_end_c']:.1f} °C` (`T\u221e {tf['X']['projected_plateau_c']:.1f} °C`), "
        f"Z `{tf['Z']['t_start_c']:.1f} -> {tf['Z']['t_end_c']:.1f} °C` (`T\u221e {tf['Z']['projected_plateau_c']:.1f} °C`), "
        f"return err `X {ret['X']:+d} cnt`, `Z {ret['Z']:+d} cnt`\n"
        f"- **A6 Standstill & Gravity Hold:** Z `OFF` back-drive drop = **`{gb['Z_shift_um']:+.1f} µm`** (`{'PASS' if gb['Z_self_locking_pass'] else 'CHECK'}`); "
        f"HOLD jitter X `{a6['HOLD']['X']['std_um']:.1f} µm`, Z `{a6['HOLD']['Z']['std_um']:.1f} µm`\n"
    )


def build_blueprint(use_cad: bool, x_span_m: float, z_span_m: float) -> rrb.Blueprint:
    if use_cad:
        # Front-isometric studio angle matching the Siemens NX assembly view:
        # Z column on left, X boom extending upper-right (+Y), X-Carriage & R head facing front (+X)
        eye_pos = [0.46, -0.24, 0.21]
        look_at = [0.08, 0.09, 0.01]
        view_name = (
            "3D CAD XZ-Manipulator Digital Twin (FullAsm.stpx + Live X/Z/R & Thermal)"
        )
    else:
        cx = x_span_m * 0.5
        cz = z_span_m * 0.5 + 0.04
        dist = max(x_span_m, z_span_m, 0.25) * 1.9
        eye_pos = [cx + 0.08, -dist, cz + 0.14]
        look_at = [cx, 0.0, cz]
        view_name = "3D Assembled XZ-Manipulator Digital Twin (X / Z / R + Thermal)"

    return rrb.Blueprint(
        rrb.Horizontal(
            rrb.Vertical(
                rrb.Spatial3DView(
                    origin="/gantry3d",
                    name=view_name,
                    background=rrb.Background(color=[16, 20, 30]),
                    eye_controls=rrb.EyeControls3D(
                        position=eye_pos,
                        look_target=look_at,
                        eye_up=[0.0, 0.0, 1.0],
                    ),
                ),
                rrb.Tabs(
                    rrb.TextDocumentView(
                        origin="/summary", name="Assembled Diagnostic Scorecard"
                    ),
                    rrb.TextLogView(
                        origin="/events", name="Phase & Motion Event Timeline"
                    ),
                    active_tab=0,
                ),
                row_shares=[0.66, 0.34],
            ),
            rrb.Vertical(
                rrb.TimeSeriesView(
                    origin="/plots/position",
                    name="Linear Positions X / Z (mm) & R Angle (deg)",
                ),
                rrb.TimeSeriesView(
                    origin="/plots/velocity",
                    name="Encoder PLL Angular Velocity \u2014 X / Z (deg/s)",
                ),
                rrb.TimeSeriesView(
                    origin="/plots/stallguard",
                    name="TMC2240 StallGuard4 \u2014 X / Z / R (SG4_RESULT)",
                ),
                rrb.Tabs(
                    rrb.TimeSeriesView(
                        origin="/plots/follow_err",
                        name="Dynamic Following Error \u2014 X / Z (µm)",
                    ),
                    rrb.TimeSeriesView(
                        origin="/plots/thermal",
                        name="TMC2240 Die Temp (°C) & CS_ACTUAL",
                    ),
                    rrb.TimeSeriesView(
                        origin="/plots/power_mag",
                        name="24 V Rail VM (V) & AS5600 Magnet Flux (MAG)",
                    ),
                    active_tab=0,
                ),
                row_shares=[0.25, 0.24, 0.25, 0.26],
            ),
            column_shares=[0.50, 0.50],
        ),
        collapse_panels=True,
    )


def has_cad_glbs(cad_glb_dir: Path) -> bool:
    return all((cad_glb_dir / name).exists() for name in CAD_GLB_FILES)


def log_static_cad_scene(cad_glb_dir: Path, cal: dict) -> None:
    """Log real Siemens NX CAD GLB meshes, soft-limit nozzle box, and Octopus PCB."""
    rr.log("/gantry3d", rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True)

    # Static 40x40 column, Z rail, top plate + KFL08 bearing, Z stepper + Z AS5600
    rr.log(
        "/gantry3d/static_column",
        rr.Asset3D(path=cad_glb_dir / "static_column.glb"),
        static=True,
    )
    # Rotating T8x8 leadscrew + flexible coupler + Z magnet (parented transform animates spin)
    rr.log(
        "/gantry3d/z_leadscrew/mesh",
        rr.Asset3D(path=cad_glb_dir / "z_leadscrew.glb"),
        static=True,
    )
    # Translating Z carriage + cantilevered 20x20 X boom + MGN12 rail + X motor/AS5600
    rr.log(
        "/gantry3d/z_boom/mesh",
        rr.Asset3D(path=cad_glb_dir / "z_boom.glb"),
        static=True,
    )
    # Translating X saddle + MGN12C + belt tabs + R NEMA-11 stepper + collar
    rr.log(
        "/gantry3d/x_saddle/mesh",
        rr.Asset3D(path=cad_glb_dir / "x_saddle.glb"),
        static=True,
    )
    # Counter-rotating meshing 20T gold spur gears + hex gripper (children of /gantry3d/x_saddle)
    rr.log(
        "/gantry3d/x_saddle/r_motor_gear/mesh",
        rr.Asset3D(path=cad_glb_dir / "r_motor_gear.glb"),
        static=True,
    )
    rr.log(
        "/gantry3d/x_saddle/r_nozzle_gear/mesh",
        rr.Asset3D(path=cad_glb_dir / "r_nozzle_gear.glb"),
        static=True,
    )

    # Calibrated soft-limit workspace wireframe at exact hex nozzle tip plane (X = 151.4 mm)
    y0 = NOZZLE_TIP_CAD[1] + (cal["X"]["soft_min_mm"] - CAD_X_REF_MM) * 1e-3
    y1 = NOZZLE_TIP_CAD[1] + (cal["X"]["soft_max_mm"] - CAD_X_REF_MM) * 1e-3
    z0 = NOZZLE_TIP_CAD[2] + (cal["Z"]["soft_min_mm"] - CAD_Z_REF_MM) * 1e-3
    z1 = NOZZLE_TIP_CAD[2] + (cal["Z"]["soft_max_mm"] - CAD_Z_REF_MM) * 1e-3
    nx = NOZZLE_TIP_CAD[0]
    rr.log(
        "/gantry3d/static/soft_limits",
        rr.LineStrips3D(
            [[[nx, y0, z0], [nx, y1, z0], [nx, y1, z1], [nx, y0, z1], [nx, y0, z0]]],
            colors=[[52, 211, 153]],
            radii=[0.0012],
        ),
        static=True,
    )

    # SKR Octopus Pro V1.1 controller PCB placed cleanly behind the Z column base
    rr.log(
        "/gantry3d/static/octopus_pcb",
        rr.Boxes3D(
            centers=[[-0.10, 0.08, -0.145]],
            sizes=[[0.09, 0.16, 0.006]],
            colors=[[24, 34, 48]],
            labels=["SKR Octopus Pro V1.1 (STM32H723ZE)"],
            fill_mode="solid",
        ),
        static=True,
    )


def log_static_procedural_gantry(cal: dict) -> tuple[float, float]:
    """Fallback lightweight box gantry if Hardware/CAD/glb/*.glb has not been built."""
    rr.log("/gantry3d", rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True)
    x_tr = max(cal["X"]["travel_mm"], 80.0) * 1e-3
    z_tr = max(cal["Z"]["travel_mm"], 80.0) * 1e-3
    x_s0, x_s1 = cal["X"]["soft_min_mm"] * 1e-3, cal["X"]["soft_max_mm"] * 1e-3
    z_s0, z_s1 = cal["Z"]["soft_min_mm"] * 1e-3, cal["Z"]["soft_max_mm"] * 1e-3
    z_base = 0.04

    rr.log(
        "/gantry3d/static/frame",
        rr.Boxes3D(
            centers=[
                [x_tr * 0.45, 0.0, 0.012],
                [-0.045, 0.0, z_base + z_tr * 0.5 + 0.03],
                [-0.045, 0.0, z_base + z_tr + 0.07],
            ],
            sizes=[
                [x_tr + 0.14, 0.12, 0.024],
                [0.040, 0.040, z_tr + 0.10],
                [0.044, 0.044, 0.020],
            ],
            colors=[[40, 50, 66], [100, 116, 139], [56, 189, 248]],
            labels=["Base Frame", "Z Column (T8\u00d78)", "Z Top Stop"],
            fill_mode="solid",
        ),
        static=True,
    )
    rr.log(
        "/gantry3d/static/soft_limits",
        rr.LineStrips3D(
            [
                [
                    [x_s0, 0.0, z_base + z_s0],
                    [x_s1, 0.0, z_base + z_s0],
                    [x_s1, 0.0, z_base + z_s1],
                    [x_s0, 0.0, z_base + z_s1],
                    [x_s0, 0.0, z_base + z_s0],
                ]
            ],
            colors=[[52, 211, 153]],
            radii=[0.0012],
        ),
        static=True,
    )
    return x_tr, z_tr


def export_rrd(record_dir: Path, out_rrd: Path, cad_glb_dir: Path) -> None:
    summary = json.loads((record_dir / "summary.json").read_text(encoding="utf-8"))
    cal = summary["calibrated_workspace"]
    x_tr = max(cal["X"]["travel_mm"], 80.0) * 1e-3
    z_tr = max(cal["Z"]["travel_mm"], 80.0) * 1e-3
    use_cad = has_cad_glbs(cad_glb_dir)

    rr.init("xz_manipulator_assembled_diagnostics_20261210", spawn=False)
    rr.save(str(out_rrd), default_blueprint=build_blueprint(use_cad, x_tr, z_tr))

    if use_cad:
        log_static_cad_scene(cad_glb_dir, cal)
    else:
        log_static_procedural_gantry(cal)

    rr.log(
        "/summary",
        rr.TextDocument(build_scorecard_md(summary), media_type="text/markdown"),
        static=True,
    )

    series_styles = [
        ("/plots/position/X_mm", COL_X, "X Position (mm)"),
        ("/plots/position/Z_mm", COL_Z, "Z Position (mm)"),
        ("/plots/position/R_deg", COL_R, "R Angle (deg)"),
        ("/plots/velocity/X_dps", COL_X, "X PLL Velocity (deg/s)"),
        ("/plots/velocity/Z_dps", COL_Z, "Z PLL Velocity (deg/s)"),
        ("/plots/stallguard/X_SG4", COL_X, "X SG4"),
        ("/plots/stallguard/Z_SG4", COL_Z, "Z SG4"),
        ("/plots/stallguard/R_SG4", COL_R, "R SG4"),
        ("/plots/follow_err/X_um", COL_X, "X Follow Err (µm)"),
        ("/plots/follow_err/Z_um", COL_Z, "Z Follow Err (µm)"),
        ("/plots/thermal/X_temp_C", COL_X, "X Die Temp (°C)"),
        ("/plots/thermal/Z_temp_C", COL_Z, "Z Die Temp (°C)"),
        ("/plots/thermal/X_CS", [147, 197, 253], "X CS_ACTUAL"),
        ("/plots/thermal/Z_CS", [110, 231, 183], "Z CS_ACTUAL"),
        ("/plots/power_mag/VM_V", COL_R, "VM Rail (V)"),
        ("/plots/power_mag/X_MAG_k", COL_X, "X MAG (\u00d7100)"),
        ("/plots/power_mag/Z_MAG_k", COL_Z, "Z MAG (\u00d7100)"),
    ]
    for path, col, name in series_styles:
        rr.log(path, rr.SeriesLines(colors=[col], names=[name]), static=True)

    # Concatenate all 6 phases monotonically along unified "diag_time" timeline
    t_offset_s = 0.0
    all_t: list[np.ndarray] = []
    all_x_mm: list[np.ndarray] = []
    all_z_mm: list[np.ndarray] = []
    all_r_deg: list[np.ndarray] = []
    all_xv: list[np.ndarray] = []
    all_zv: list[np.ndarray] = []
    all_xsg: list[np.ndarray] = []
    all_zsg: list[np.ndarray] = []
    all_rsg: list[np.ndarray] = []
    all_xerr: list[np.ndarray] = []
    all_zerr: list[np.ndarray] = []
    all_xt: list[np.ndarray] = []
    all_zt: list[np.ndarray] = []
    all_xcs: list[np.ndarray] = []
    all_zcs: list[np.ndarray] = []
    all_vm: list[np.ndarray] = []
    all_xmg: list[np.ndarray] = []
    all_zmg: list[np.ndarray] = []

    event_rows: list[tuple[float, str]] = []
    anim_frames: list[tuple[float, float, float, float, float, float]] = []

    for phase_name, csv_name, _sum_key in PHASES:
        csv_path = record_dir / csv_name
        if not csv_path.exists():
            continue
        df = pl.read_csv(csv_path)
        if df.height == 0:
            continue

        t_raw = df["t_s"].to_numpy().astype(np.float64)
        dt = np.diff(t_raw, prepend=t_raw[0] - 0.002)
        dt = np.maximum(dt, 1e-4)
        t_mono = np.cumsum(dt)
        t_mono = (t_mono - t_mono[0]) + t_offset_s

        xp = df["x_pos_ustep"].to_numpy().astype(np.float64)
        zp = df["z_pos_ustep"].to_numpy().astype(np.float64)
        rp = df["r_pos_ustep"].to_numpy().astype(np.float64)
        xc = df["x_cnt"].to_numpy().astype(np.float64)
        zc = df["z_cnt"].to_numpy().astype(np.float64)

        x_mm = xp * X_MM_PER_USTEP
        z_mm = zp * Z_MM_PER_USTEP
        r_deg = rp * DEG_PER_USTEP

        all_t.append(t_mono)
        all_x_mm.append(x_mm)
        all_z_mm.append(z_mm)
        all_r_deg.append(r_deg)
        all_xv.append(df["x_vel_dps"].to_numpy().astype(np.float64))
        all_zv.append(df["z_vel_dps"].to_numpy().astype(np.float64))
        all_xsg.append(df["x_sg4"].to_numpy().astype(np.float64))
        all_zsg.append(df["z_sg4"].to_numpy().astype(np.float64))
        all_rsg.append(df["r_sg4"].to_numpy().astype(np.float64))
        all_xerr.append(
            compute_follow_err_um(xp, xc, cal["X"]["enc_ratio"], X_MM_PER_USTEP)
        )
        all_zerr.append(
            compute_follow_err_um(zp, zc, cal["Z"]["enc_ratio"], Z_MM_PER_USTEP)
        )
        xt = df["x_temp_c"].to_numpy().astype(np.float64)
        zt = df["z_temp_c"].to_numpy().astype(np.float64)
        all_xt.append(xt)
        all_zt.append(zt)
        all_xcs.append(df["x_cs"].to_numpy().astype(np.float64))
        all_zcs.append(df["z_cs"].to_numpy().astype(np.float64))
        all_vm.append(df["vm_mv"].to_numpy().astype(np.float64) / 1000.0)
        all_xmg.append(df["x_mag"].to_numpy().astype(np.float64) / 100.0)
        all_zmg.append(df["z_mag"].to_numpy().astype(np.float64) / 100.0)

        tags = df["phase_tag"].to_list()
        event_rows.append(
            (float(t_mono[0]), f"=== START {phase_name} ({df.height:,} samples) ===")
        )
        prev_tg = tags[0]
        for ti, tg in zip(t_mono, tags, strict=False):
            if tg != prev_tg:
                event_rows.append((float(ti), f"[{phase_name}] -> {tg}"))
                prev_tg = tg

        # 20 Hz lightweight Transform3D animation (~8,700 frames)
        stride = max(1, round(500.0 / 20.0))
        x_max_mm = cal["X"]["travel_mm"]
        z_max_mm = cal["Z"]["travel_mm"]
        for idx in range(0, df.height, stride):
            anim_frames.append(
                (
                    float(t_mono[idx]),
                    float(np.clip(x_mm[idx], -5.0, x_max_mm + 5.0)),
                    float(np.clip(z_mm[idx], -5.0, z_max_mm + 5.0)),
                    float(r_deg[idx]),
                    float(xt[idx]),
                    float(zt[idx]),
                )
            )

        t_offset_s = float(t_mono[-1]) + 2.0

    # Columnar send: full 500 Hz for all 10 kinematic/SG4/following-error series,
    # lossless 25 Hz (::20) for slow-polled (<=10 Hz) SPI/I2C channels (temp, CS, VM, MAG).
    t_cat = np.concatenate(all_t)
    t_col_fast = rr.TimeColumn("diag_time", duration=t_cat)
    slow_stride = 20
    t_col_slow = rr.TimeColumn("diag_time", duration=t_cat[::slow_stride])

    fast_scalar_map = {
        "/plots/position/X_mm": np.concatenate(all_x_mm),
        "/plots/position/Z_mm": np.concatenate(all_z_mm),
        "/plots/position/R_deg": np.concatenate(all_r_deg),
        "/plots/velocity/X_dps": np.concatenate(all_xv),
        "/plots/velocity/Z_dps": np.concatenate(all_zv),
        "/plots/stallguard/X_SG4": np.concatenate(all_xsg),
        "/plots/stallguard/Z_SG4": np.concatenate(all_zsg),
        "/plots/stallguard/R_SG4": np.concatenate(all_rsg),
        "/plots/follow_err/X_um": np.concatenate(all_xerr),
        "/plots/follow_err/Z_um": np.concatenate(all_zerr),
    }
    for entity, arr in fast_scalar_map.items():
        rr.send_columns(
            entity, indexes=[t_col_fast], columns=rr.Scalars.columns(scalars=arr)
        )

    slow_scalar_map = {
        "/plots/thermal/X_temp_C": np.concatenate(all_xt)[::slow_stride],
        "/plots/thermal/Z_temp_C": np.concatenate(all_zt)[::slow_stride],
        "/plots/thermal/X_CS": np.concatenate(all_xcs)[::slow_stride],
        "/plots/thermal/Z_CS": np.concatenate(all_zcs)[::slow_stride],
        "/plots/power_mag/VM_V": np.concatenate(all_vm)[::slow_stride],
        "/plots/power_mag/X_MAG_k": np.concatenate(all_xmg)[::slow_stride],
        "/plots/power_mag/Z_MAG_k": np.concatenate(all_zmg)[::slow_stride],
    }
    for entity, arr in slow_scalar_map.items():
        rr.send_columns(
            entity, indexes=[t_col_slow], columns=rr.Scalars.columns(scalars=arr)
        )

    event_rows.sort(key=lambda x: x[0])
    for ti, msg in event_rows:
        rr.set_time("diag_time", duration=ti)
        rr.log("/events", rr.TextLog(msg))

    # Animate 3D digital twin
    trail: list[list[float]] = []
    for f_idx, (ti, x_mm_i, z_mm_i, r_deg_i, xt_c, zt_c) in enumerate(anim_frames):
        rr.set_time("diag_time", duration=ti)
        if use_cad:
            dy_m = (x_mm_i - CAD_X_REF_MM) * 1e-3
            dz_m = (z_mm_i - CAD_Z_REF_MM) * 1e-3
            lead_rad = (z_mm_i / Z_MM_PER_REV) * 2.0 * math.pi

            rr.log(
                "/gantry3d/z_leadscrew",
                rr.Transform3D(
                    translation=PIVOT_LEADSCREW,
                    rotation=rr.RotationAxisAngle(
                        axis=[0.0, 0.0, 1.0], radians=lead_rad
                    ),
                ),
            )
            rr.log(
                "/gantry3d/z_boom",
                rr.Transform3D(translation=[0.0, 0.0, dz_m]),
            )
            rr.log(
                "/gantry3d/x_saddle",
                rr.Transform3D(translation=[0.0, dy_m, dz_m]),
            )
            rr.log(
                "/gantry3d/x_saddle/r_motor_gear",
                rr.Transform3D(
                    translation=PIVOT_R_MOTOR,
                    rotation=rr.RotationAxisAngle(
                        axis=[0.0, 0.0, 1.0], degrees=r_deg_i
                    ),
                ),
            )
            rr.log(
                "/gantry3d/x_saddle/r_nozzle_gear",
                rr.Transform3D(
                    translation=PIVOT_R_NOZZLE,
                    rotation=rr.RotationAxisAngle(
                        axis=[0.0, 0.0, 1.0], degrees=-r_deg_i
                    ),
                ),
            )

            tip = [
                NOZZLE_TIP_CAD[0],
                NOZZLE_TIP_CAD[1] + dy_m,
                NOZZLE_TIP_CAD[2] + dz_m,
            ]
            trail.append(tip)
            if len(trail) > 90:
                trail = trail[-90:]
            if len(trail) >= 2:
                rr.log(
                    "/gantry3d/moving/trail",
                    rr.LineStrips3D([trail], colors=[COL_AMBER], radii=[0.0014]),
                )

            # Update thermal heatsink blocks & HUD readout at 5 Hz (every 4th frame)
            if f_idx % 4 == 0:
                rr.log(
                    "/gantry3d/moving/heatsinks",
                    rr.Boxes3D(
                        centers=[[-0.10, 0.04, -0.134], [-0.10, 0.12, -0.134]],
                        sizes=[[0.022, 0.022, 0.014], [0.022, 0.022, 0.014]],
                        colors=[temp_to_rgb(xt_c), temp_to_rgb(zt_c)],
                        labels=[f"X {xt_c:.1f}°C", f"Z {zt_c:.1f}°C"],
                        fill_mode="solid",
                    ),
                )
                rr.log(
                    "/gantry3d/moving/nozzle_tip",
                    rr.Points3D(
                        [tip],
                        colors=[COL_AMBER],
                        radii=[0.003],
                        labels=[f"X={x_mm_i:.1f} Z={z_mm_i:.1f} R={r_deg_i:.1f}°"],
                    ),
                )
        else:
            xm, zm = x_mm_i * 1e-3, z_mm_i * 1e-3
            z_world = 0.04 + zm
            rr.log(
                "/gantry3d/moving/x_head",
                rr.Boxes3D(
                    centers=[[xm, -0.012, z_world]],
                    sizes=[[0.030, 0.028, 0.034]],
                    colors=[COL_X],
                    labels=[f"X={x_mm_i:.1f}mm Z={z_mm_i:.1f}mm R={r_deg_i:.1f}°"],
                    fill_mode="solid",
                ),
            )

    mode = "CAD GLB (FullAsm.stpx)" if use_cad else "procedural fallback"
    print(
        f"Saved {out_rrd} [{mode}] ({len(t_cat):,} 500 Hz samples, {len(anim_frames):,} 3D frames)"
    )


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument(
        "record_dir",
        type=Path,
        nargs="?",
        default=Path("docs/testing/records/rtt_assembled_full_diagnostics_20261210"),
    )
    ap.add_argument("--out", type=Path, default=None)
    ap.add_argument("--cad-glb-dir", type=Path, default=Path("Hardware/CAD/glb"))
    args = ap.parse_args()
    out_rrd = args.out or (
        args.record_dir / "rtt_assembled_full_diagnostics_20261210.rrd"
    )
    export_rrd(args.record_dir, out_rrd, args.cad_glb_dir)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
