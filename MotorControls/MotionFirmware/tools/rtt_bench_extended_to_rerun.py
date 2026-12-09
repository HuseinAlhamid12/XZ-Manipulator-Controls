# /// script
# requires-python = ">=3.10"
# dependencies = [
#   "rerun-sdk==0.39.0",
#   "polars>=1.0",
#   "numpy>=2.0",
# ]
# ///
"""Export the 5-phase extended workbench RTT characterization suite into an interactive .rrd replay.

Features:
- 3D Workbench Digital Twin (/bench3d): BTT SKR Octopus Pro V1.1 PCB, live thermally
  color-mapped TMC2240 driver heatsinks, 3x NEMA-17 steppers (X TIM5, Z TIM2, R TIM23)
  with spinning 3D rotor shafts, 15x exaggerated torsional-error ghost arms on X & Z,
  live 3D velocity halo arcs, and dynamic StallGuard4 vertical VU load pillars.
- 3D StallGuard4 Calibration Landscape (/sg4_surface): Phase E2 5x4 (current x speed -> SG4)
  shaded 3D surfaces for X & Z with a live operating-point cursor gliding across the terrain
  during Phase E2 playback.
- Live 2D Rotor Cockpit & Telemetry HUD (/cockpit): 3-axis dials with perimeter speedometer
  arcs, inner SG4 load gauges, dual stepgen-vs-encoder needles, thermal badges, and a live
  phase/sub-test banner.
- Full-rate (250-500 Hz) columnar time series: PLL velocity, StallGuard4, dynamic shaft
  tracking error, shaft positions, thermal soak + CS_ACTUAL, and VM rail + AS5600 MAG.
"""

from __future__ import annotations

import argparse
import json
import math
import re
from itertools import pairwise
from pathlib import Path

import numpy as np
import polars as pl
import rerun as rr
import rerun.blueprint as rrb

DEG_PER_COUNT = 360.0 / 4096.0
DEG_PER_USTEP = 360.0 / 3200.0
TWO_PI = 2.0 * math.pi
ERROR_EXAGGERATION = 15.0  # 1 deg torsional shaft error -> 15 deg visual needle offset
MAX_SPEED_DPS = 1800.0
MAX_SG4 = 510.0

# Cohesive axis palette (RGB): X royal blue, Z emerald teal, R violet
COL_X = [56, 189, 248]
COL_Z = [16, 185, 129]
COL_R = [167, 139, 250]
COL_ERR = [251, 113, 133]
COL_AMBER = [251, 191, 36]
COL_MUTED = [100, 116, 139]

# 3D Workbench layout (meters, Z-up right-handed)
MOTOR_LAYOUT = [
    ("x", -0.145, COL_X, "X Axis (TIM5 + AS5600)"),
    ("z", 0.000, COL_Z, "Z Axis (TIM2 + AS5600)"),
    ("r", 0.145, COL_R, "R Axis (TIM23)"),
]
MOTOR_Y = 0.00
MOTOR_Z = 0.032
SHAFT_FRONT_Y = -0.044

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

E2_TAG_RE = re.compile(r"^I(\d+)_V(\d+)$")


def lerp(a: float, b: float, t: float) -> float:
    return a + (b - a) * t


def lerp_rgb(c0: list[int], c1: list[int], t: float) -> list[int]:
    t_c = max(0.0, min(1.0, t))
    return [round(lerp(c0[i], c1[i], t_c)) for i in range(3)]


def temp_to_rgb(temp_c: float) -> list[int]:
    """Map TMC2240 die temperature (35..85 deg C) onto a cool-to-hot thermal ramp."""
    stops = [
        (35.0, [56, 189, 248]),  # cool cyan-blue
        (48.0, [52, 211, 153]),  # warm emerald
        (60.0, [250, 204, 21]),  # amber
        (72.0, [249, 115, 22]),  # hot orange
        (85.0, [239, 68, 68]),  # critical red
    ]
    if temp_c <= stops[0][0]:
        return list(stops[0][1])
    for (t0, c0), (t1, c1) in pairwise(stops):
        if temp_c <= t1:
            return lerp_rgb(c0, c1, (temp_c - t0) / (t1 - t0))
    return list(stops[-1][1])


def sg4_to_rgb(sg4: float) -> list[int]:
    """Map StallGuard4 (0..450) from low-load amber-red to high-headroom emerald-cyan."""
    frac = max(0.0, min(1.0, sg4 / 450.0))
    if frac < 0.35:
        return lerp_rgb([244, 63, 94], [250, 204, 21], frac / 0.35)
    if frac < 0.70:
        return lerp_rgb([250, 204, 21], [16, 185, 129], (frac - 0.35) / 0.35)
    return lerp_rgb([16, 185, 129], [56, 189, 248], (frac - 0.70) / 0.30)


def circle_2d(cx: float, cy: float, r: float, n: int = 72) -> list[list[float]]:
    return [
        [cx + r * math.cos(TWO_PI * i / n), cy + r * math.sin(TWO_PI * i / n)]
        for i in range(n + 1)
    ]


def arc_2d(
    cx: float, cy: float, r: float, start_deg: float, end_deg: float, n: int = 36
) -> list[list[float]]:
    steps = max(2, int(abs(end_deg - start_deg) / 6.0) + 2)
    steps = min(steps, n)
    return [
        [
            cx + r * math.cos(math.radians(start_deg + (end_deg - start_deg) * i / steps)),
            cy + r * math.sin(math.radians(start_deg + (end_deg - start_deg) * i / steps)),
        ]
        for i in range(steps + 1)
    ]


def arc_3d_xz(
    cx: float,
    y: float,
    cz: float,
    r: float,
    start_deg: float,
    end_deg: float,
    n: int = 32,
) -> list[list[float]]:
    """3D circular arc in the X-Z plane (facing -Y camera) starting at top (+Z = 90 deg)."""
    steps = max(2, min(n, int(abs(end_deg - start_deg) / 7.0) + 2))
    pts: list[list[float]] = []
    for i in range(steps + 1):
        ang = math.radians(start_deg + (end_deg - start_deg) * i / steps)
        pts.append([cx + r * math.cos(ang), y, cz + r * math.sin(ang)])
    return pts


def compute_shaft_error_deg(
    pos_ustep: np.ndarray, enc_cnt: np.ndarray
) -> np.ndarray:
    """Compute stepgen-referenced shaft tracking error (deg), median-centered."""
    dp = (pos_ustep.astype(np.float64) - float(pos_ustep[0])) * DEG_PER_USTEP
    dc = (enc_cnt.astype(np.float64) - float(enc_cnt[0])) * DEG_PER_COUNT
    dot = float(np.dot(dp, dc))
    sign = 1.0 if dot >= 0.0 else -1.0
    err = sign * dc - dp
    err -= float(np.median(err))
    return err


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
        f"  - *Watch item:* localized unloaded resonance pocket near **`540 deg/s` (90 RPM)** visible on the 3D ghost arms & tracking-error plot\n"
        f"- **E4 R-Axis (`TIM23`):** `30..1260 deg/s`, `{e4['rot_completion_count']}` moves — All `MSCNT err = 0`: **`{e4['all_mscnt_zero']}`** (`TPWMTHRS = 120 deg/s` crossover)\n"
        f"- **E5 3-Min Thermal Soak:** X `{tf['X']['t_start_c']:.1f} -> {tf['X']['t_end_c']:.1f} °C` "
        f"(plateau `{tf['X']['projected_plateau_c']:.1f} °C`), "
        f"Z `{tf['Z']['t_start_c']:.1f} -> {tf['Z']['t_end_c']:.1f} °C` "
        f"(plateau `{tf['Z']['projected_plateau_c']:.1f} °C`)\n"
    )


def build_blueprint() -> rrb.Blueprint:
    return rrb.Blueprint(
        rrb.Horizontal(
            rrb.Vertical(
                rrb.Tabs(
                    rrb.Spatial3DView(
                        origin="/bench3d",
                        name="3D Workbench Digital Twin (X/Z/R + Thermal + SG4)",
                        background=rrb.Background(color=[14, 18, 28]),
                        eye_controls=rrb.EyeControls3D(
                            position=[0.02, -0.36, 0.21],
                            look_target=[0.0, 0.02, 0.045],
                            eye_up=[0.0, 0.0, 1.0],
                        ),
                    ),
                    rrb.Spatial3DView(
                        origin="/sg4_surface",
                        name="3D StallGuard4 Landscape (E2: Current x Speed)",
                        background=rrb.Background(color=[14, 18, 28]),
                        eye_controls=rrb.EyeControls3D(
                            position=[2.15, -1.95, 1.45],
                            look_target=[0.5, 0.5, 0.45],
                            eye_up=[0.0, 0.0, 1.0],
                        ),
                    ),
                    active_tab=0,
                ),
                rrb.Tabs(
                    rrb.Spatial2DView(
                        origin="/cockpit",
                        name="Live 2D Rotor Cockpit & Telemetry HUD",
                        background=rrb.Background(color=[14, 18, 28]),
                        visual_bounds=rrb.VisualBounds2D(
                            x_range=[-1.55, 7.75], y_range=[-1.95, 1.75]
                        ),
                    ),
                    rrb.TextDocumentView(
                        origin="/summary", name="Extended Bench Scorecard"
                    ),
                    rrb.TextLogView(
                        origin="/events", name="Phase & Step Event Timeline"
                    ),
                    active_tab=0,
                ),
                row_shares=[0.57, 0.43],
            ),
            rrb.Vertical(
                rrb.TimeSeriesView(
                    origin="/plots/velocity",
                    name="Angular Velocity — X/Z PLL & R Derived (deg/s)",
                ),
                rrb.TimeSeriesView(
                    origin="/plots/stallguard",
                    name="TMC2240 StallGuard4 — X / Z / R (SG4_RESULT)",
                ),
                rrb.Tabs(
                    rrb.TimeSeriesView(
                        origin="/plots/pos_err",
                        name="Dynamic Shaft-vs-Stepgen Tracking Error (deg)",
                    ),
                    rrb.TimeSeriesView(
                        origin="/plots/position",
                        name="Shaft Positions — X / Z / R (deg)",
                    ),
                    active_tab=0,
                ),
                rrb.Tabs(
                    rrb.TimeSeriesView(
                        origin="/plots/thermal",
                        name="Thermal Soak & Current Scale (Temp °C / CS_ACTUAL)",
                    ),
                    rrb.TimeSeriesView(
                        origin="/plots/power_mag",
                        name="24 V Supply Rail (VM) & AS5600 Magnet Flux (MAG)",
                    ),
                    active_tab=0,
                ),
                row_shares=[0.27, 0.25, 0.25, 0.23],
            ),
            column_shares=[0.52, 0.48],
        ),
        collapse_panels=True,
    )


def log_static_3d_bench() -> None:
    """Build static 3D workbench hardware geometry (PCB, motors, AS5600 PCBs, rotor arms)."""
    rr.log("/bench3d", rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True)

    # Subtle workbench grid (X: -0.26..+0.26, Y: -0.10..+0.18, Z: 0.0)
    grid_lines: list[list[list[float]]] = []
    for gx in np.linspace(-0.26, 0.26, 14):
        grid_lines.append([[float(gx), -0.10, 0.0], [float(gx), 0.18, 0.0]])
    for gy in np.linspace(-0.10, 0.18, 8):
        grid_lines.append([[-0.26, float(gy), 0.0], [0.26, float(gy), 0.0]])
    rr.log(
        "/bench3d/static/grid",
        rr.LineStrips3D(grid_lines, colors=[[38, 48, 66]] * len(grid_lines), radii=[0.0005]),
        static=True,
    )

    # BTT SKR Octopus Pro V1.1 PCB behind the motors
    rr.log(
        "/bench3d/static/octopus_pcb",
        rr.Boxes3D(
            centers=[[0.0, 0.105, 0.008], [-0.085, 0.112, 0.015]],
            sizes=[[0.36, 0.115, 0.006], [0.024, 0.024, 0.005]],
            colors=[[24, 34, 48], [45, 55, 72]],
            labels=["BTT SKR Octopus Pro V1.1", "STM32H723ZE"],
            fill_mode="solid",
        ),
        static=True,
    )
    rr.log(
        "/bench3d/static/pcb_border",
        rr.LineStrips3D(
            [
                [
                    [-0.18, 0.048, 0.012],
                    [0.18, 0.048, 0.012],
                    [0.18, 0.162, 0.012],
                    [-0.18, 0.162, 0.012],
                    [-0.18, 0.048, 0.012],
                ]
            ],
            colors=[[71, 85, 105]],
            radii=[0.0012],
        ),
        static=True,
    )

    # 3x NEMA-17 motors + rear AS5600 encoders + static rotor arm geometry under transform nodes
    rot_y_axis = rr.RotationAxisAngle(axis=[1.0, 0.0, 0.0], degrees=90.0)
    for key, mx, col, label in MOTOR_LAYOUT:
        # Motor stator housing + aluminum endcaps
        rr.log(
            f"/bench3d/motors/{key}/body",
            rr.Boxes3D(
                centers=[
                    [mx, MOTOR_Y, MOTOR_Z],
                    [mx, MOTOR_Y - 0.024, MOTOR_Z],
                    [mx, MOTOR_Y + 0.024, MOTOR_Z],
                ],
                sizes=[
                    [0.042, 0.036, 0.042],
                    [0.042, 0.008, 0.042],
                    [0.042, 0.008, 0.042],
                ],
                colors=[[30, 36, 46], [148, 163, 184], [148, 163, 184]],
                labels=[label, "", ""],
                fill_mode="solid",
            ),
            static=True,
        )
        # Front mounting boss ring
        rr.log(
            f"/bench3d/motors/{key}/boss",
            rr.Cylinders3D(
                centers=[[mx, MOTOR_Y - 0.030, MOTOR_Z]],
                lengths=[0.004],
                radii=[0.011],
                rotation_axis_angles=[rot_y_axis],
                colors=[[180, 192, 208]],
                fill_mode="solid",
            ),
            static=True,
        )
        # Reference dial ring floating around shaft nose
        rr.log(
            f"/bench3d/motors/{key}/halo_ring",
            rr.LineStrips3D(
                [arc_3d_xz(mx, SHAFT_FRONT_Y - 0.004, MOTOR_Z, 0.032, 0.0, 360.0, n=48)],
                colors=[[60, 74, 96]],
                radii=[0.0008],
            ),
            static=True,
        )
        # Static rotor geometry (spun by Transform3D on /bench3d/motors/{key}/rotor)
        rr.log(
            f"/bench3d/motors/{key}/rotor/shaft",
            rr.Cylinders3D(
                centers=[[0.0, 0.006, 0.0]],
                lengths=[0.022],
                radii=[0.0032],
                rotation_axis_angles=[rot_y_axis],
                colors=[[226, 232, 240]],
                fill_mode="solid",
            ),
            static=True,
        )
        rr.log(
            f"/bench3d/motors/{key}/rotor/flag",
            rr.Boxes3D(
                centers=[[0.0, -0.003, 0.014], [0.0, -0.003, 0.027]],
                sizes=[[0.0045, 0.004, 0.026], [0.007, 0.0055, 0.005]],
                colors=[col, [255, 255, 255]],
                fill_mode="solid",
            ),
            static=True,
        )
        # X & Z have rear AS5600 encoder PCBs + 15x exaggerated torsional-error ghost arm
        if key in ("x", "z"):
            rr.log(
                f"/bench3d/motors/{key}/as5600",
                rr.Boxes3D(
                    centers=[[mx, MOTOR_Y + 0.035, MOTOR_Z]],
                    sizes=[[0.026, 0.003, 0.026]],
                    colors=[[22, 101, 52]],
                    labels=[f"{key.upper()} AS5600"],
                    fill_mode="solid",
                ),
                static=True,
            )
            rr.log(
                f"/bench3d/motors/{key}/ghost_rotor/arm",
                rr.Boxes3D(
                    centers=[[0.0, -0.008, 0.0155]],
                    sizes=[[0.0022, 0.0022, 0.030]],
                    colors=[COL_ERR],
                    fill_mode="solid",
                ),
                static=True,
            )

        # SG4 VU pillar pedestal base
        sg_x = mx + 0.042
        rr.log(
            f"/bench3d/motors/{key}/sg4_base",
            rr.Boxes3D(
                centers=[[sg_x, MOTOR_Y, 0.002]],
                sizes=[[0.014, 0.014, 0.004]],
                colors=[[51, 65, 85]],
                fill_mode="solid",
            ),
            static=True,
        )


def log_static_3d_sg4_landscape(summary: dict) -> dict:
    """Build the 3D Phase E2 StallGuard4 calibration terrain (Current x Speed -> SG4)."""
    rr.log("/sg4_surface", rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True)
    e2 = summary["phase_e2_current_sg4_map"]
    currents = [float(c) for c in e2["currents_ma"]]
    speeds = [float(s) for s in e2["speeds_dps"]]
    grid = e2["grid"]

    c_min, c_max = currents[0], currents[-1]
    s_min, s_max = speeds[0], speeds[-1]
    sg_min, sg_max = 100.0, 440.0

    def norm_c(c: float) -> float:
        return (c - c_min) / max(1.0, c_max - c_min)

    def norm_s(s: float) -> float:
        return (s - s_min) / max(1.0, s_max - s_min)

    def norm_sg(v: float) -> float:
        return max(0.0, (v - sg_min) / (sg_max - sg_min))

    # Ground axes & tick labels
    axis_lines = [
        [[0.0, 0.0, 0.0], [1.05, 0.0, 0.0]],
        [[0.0, 0.0, 0.0], [0.0, 1.05, 0.0]],
        [[0.0, 0.0, 0.0], [0.0, 0.0, 1.05]],
    ]
    rr.log(
        "/sg4_surface/axes",
        rr.LineStrips3D(
            axis_lines,
            colors=[[148, 163, 184]] * 3,
            radii=[0.006] * 3,
            labels=["Current (400..1200 mA)", "Speed (180..900 deg/s)", "SG4 (100..440)"],
        ),
        static=True,
    )
    tick_pts: list[list[float]] = []
    tick_lbls: list[str] = []
    for c in currents:
        tick_pts.append([norm_c(c), -0.08, 0.0])
        tick_lbls.append(f"{int(c)} mA")
    for s in speeds:
        tick_pts.append([-0.10, norm_s(s), 0.0])
        tick_lbls.append(f"{int(s)} dps")
    for sg in (150, 250, 350, 420):
        tick_pts.append([-0.08, -0.06, norm_sg(float(sg))])
        tick_lbls.append(f"SG4 {sg}")
    rr.log(
        "/sg4_surface/ticks",
        rr.Points3D(
            tick_pts,
            colors=[[180, 195, 215]] * len(tick_pts),
            radii=[0.004] * len(tick_pts),
            labels=tick_lbls,
        ),
        static=True,
    )

    # Build Mesh3D + wireframe for X (offset slightly in Z? No, true SG4 height — X & Z naturally separate!)
    n_c, n_s = len(currents), len(speeds)
    for axis_key, tint_lo, tint_hi in (
        ("X", [30, 64, 175], [56, 189, 248]),
        ("Z", [6, 95, 70], [52, 211, 153]),
    ):
        verts: list[list[float]] = []
        vcols: list[list[int]] = []
        for c in currents:
            for s in speeds:
                sg_val = float(grid[str(int(c))][str(int(s))][axis_key]["sg4_mean"])
                z_h = norm_sg(sg_val)
                verts.append([norm_c(c), norm_s(s), z_h])
                vcols.append(lerp_rgb(tint_lo, tint_hi, z_h))

        tris: list[list[int]] = []
        for ic in range(n_c - 1):
            for is_ in range(n_s - 1):
                i00 = ic * n_s + is_
                i01 = ic * n_s + (is_ + 1)
                i10 = (ic + 1) * n_s + is_
                i11 = (ic + 1) * n_s + (is_ + 1)
                tris.append([i00, i10, i11])
                tris.append([i00, i11, i01])

        rr.log(
            f"/sg4_surface/{axis_key.lower()}_mesh",
            rr.Mesh3D(
                vertex_positions=verts,
                triangle_indices=tris,
                vertex_colors=vcols,
            ),
            static=True,
        )

        # Crisp grid wireframe over the surface
        wire: list[list[list[float]]] = []
        for ic in range(n_c):
            wire.append([verts[ic * n_s + is_] for is_ in range(n_s)])
        for is_ in range(n_s):
            wire.append([verts[ic * n_s + is_] for ic in range(n_c)])
        rr.log(
            f"/sg4_surface/{axis_key.lower()}_wire",
            rr.LineStrips3D(
                wire,
                colors=[tint_hi] * len(wire),
                radii=[0.005] * len(wire),
            ),
            static=True,
        )

    return {
        "c_min": c_min,
        "c_max": c_max,
        "s_min": s_min,
        "s_max": s_max,
        "sg_min": sg_min,
        "sg_max": sg_max,
    }


def log_static_2d_cockpit() -> None:
    """Build static dial rings, tick marks, and axis headers for the 2D HUD."""
    dials = [
        ("x", 0.0, COL_X, "X Shaft (TIM5 + AS5600)"),
        ("z", 3.1, COL_Z, "Z Shaft (TIM2 + AS5600)"),
        ("r", 6.2, COL_R, "R Theta (TIM23)"),
    ]
    for key, cx, col, title in dials:
        rr.log(
            f"/cockpit/static/{key}_rings",
            rr.LineStrips2D(
                [
                    circle_2d(cx, 0.0, 1.00),
                    circle_2d(cx, 0.0, 1.18),
                    circle_2d(cx, 0.0, 0.72),
                    circle_2d(cx, 0.0, 0.06, n=16),
                ],
                colors=[[75, 88, 110], [46, 56, 74], [46, 56, 74], col],
                radii=[0.015, 0.008, 0.008, 0.018],
            ),
            static=True,
        )
        ticks = []
        for deg in range(0, 360, 30):
            rad = math.radians(deg)
            r0 = 0.88 if deg % 90 == 0 else 0.94
            ticks.append(
                [
                    [cx + r0 * math.cos(rad), r0 * math.sin(rad)],
                    [cx + 1.04 * math.cos(rad), 1.04 * math.sin(rad)],
                ]
            )
        rr.log(
            f"/cockpit/static/{key}_ticks",
            rr.LineStrips2D(
                ticks,
                colors=[[110, 125, 145] if i % 3 == 0 else [60, 70, 88] for i in range(12)],
                radii=[0.012 if i % 3 == 0 else 0.006 for i in range(12)],
            ),
            static=True,
        )
        rr.log(
            f"/cockpit/static/{key}_title",
            rr.Points2D(
                [[cx, -1.42]],
                colors=[col],
                radii=[0.001],
                labels=[title],
            ),
            static=True,
        )


def log_animation_frames(
    phase_lbl: str,
    t_global: np.ndarray,
    tags: list[str],
    x_pos_deg: np.ndarray,
    z_pos_deg: np.ndarray,
    r_pos_deg: np.ndarray,
    x_err_deg: np.ndarray,
    z_err_deg: np.ndarray,
    x_vel: np.ndarray,
    z_vel: np.ndarray,
    r_vel: np.ndarray,
    x_sg4: np.ndarray,
    z_sg4: np.ndarray,
    r_sg4: np.ndarray,
    x_temp: np.ndarray,
    z_temp: np.ndarray,
    x_cs: np.ndarray,
    z_cs: np.ndarray,
    vm_v: np.ndarray,
    r_temp_est: np.ndarray,
    sg4_bounds: dict,
    target_hz: float = 20.0,
) -> int:
    """Log synchronized 3D digital twin, 2D cockpit HUD, and E2 3D SG4 cursor frames."""
    n = len(t_global)
    if n == 0:
        return 0
    dur = float(t_global[-1] - t_global[0])
    step = max(1, round(n / max(1.0, dur * target_hz)))
    indices = list(range(0, n, step))
    if indices[-1] != n - 1:
        indices.append(n - 1)

    c_min, c_max = sg4_bounds["c_min"], sg4_bounds["c_max"]
    s_min, s_max = sg4_bounds["s_min"], sg4_bounds["s_max"]
    sg_min, sg_max = sg4_bounds["sg_min"], sg4_bounds["sg_max"]

    for idx in indices:
        rr.set_time("time_s", duration=float(t_global[idx]))
        tag = tags[idx]

        # Axis kinematics & telemetry at this frame
        ax_data = [
            ("x", -0.145, 0.0, COL_X, float(x_pos_deg[idx]), float(x_err_deg[idx]), float(x_vel[idx]), float(x_sg4[idx]), float(x_temp[idx]), float(x_cs[idx])),
            ("z", 0.000, 3.1, COL_Z, float(z_pos_deg[idx]), float(z_err_deg[idx]), float(z_vel[idx]), float(z_sg4[idx]), float(z_temp[idx]), float(z_cs[idx])),
            ("r", 0.145, 6.2, COL_R, float(r_pos_deg[idx]), 0.0, float(r_vel[idx]), float(r_sg4[idx]), float(r_temp_est[idx]), 31.0 if abs(float(r_vel[idx])) > 1.0 else 0.0),
        ]

        # --- 3D Workbench Digital Twin ---
        hs_centers: list[list[float]] = []
        hs_sizes: list[list[float]] = []
        hs_colors: list[list[int]] = []
        hs_labels: list[str] = []
        sg_centers: list[list[float]] = []
        sg_sizes: list[list[float]] = []
        sg_colors: list[list[int]] = []
        halo_strips: list[list[list[float]]] = []
        halo_colors: list[list[int]] = []

        for key, mx, _cx2d, col, pos_d, err_d, vel_d, sg4_v, temp_v, cs_v in ax_data:
            # 1) Spin 3D rotor shaft
            rr.log(
                f"/bench3d/motors/{key}/rotor",
                rr.Transform3D(
                    translation=[mx, SHAFT_FRONT_Y, MOTOR_Z],
                    rotation=rr.RotationAxisAngle(axis=[0.0, 1.0, 0.0], degrees=pos_d),
                ),
            )
            # 2) Spin 15x exaggerated torsional-error ghost arm (X & Z)
            if key in ("x", "z"):
                ghost_d = pos_d + ERROR_EXAGGERATION * err_d
                rr.log(
                    f"/bench3d/motors/{key}/ghost_rotor",
                    rr.Transform3D(
                        translation=[mx, SHAFT_FRONT_Y, MOTOR_Z],
                        rotation=rr.RotationAxisAngle(axis=[0.0, 1.0, 0.0], degrees=ghost_d),
                    ),
                )

            # 3) 3D Velocity halo arc around motor shaft nose
            vel_frac = max(-1.0, min(1.0, vel_d / MAX_SPEED_DPS))
            if abs(vel_frac) > 0.008:
                sweep = vel_frac * 270.0
                halo_strips.append(
                    arc_3d_xz(mx, SHAFT_FRONT_Y - 0.005, MOTOR_Z, 0.032, 90.0, 90.0 - sweep)
                )
                halo_colors.append(COL_AMBER if abs(vel_d - 540.0) < 40.0 else col)

            # 4) 3D StallGuard4 VU pillar height (0..0.11 m)
            sg_h = max(0.004, (max(0.0, min(MAX_SG4, sg4_v)) / MAX_SG4) * 0.11)
            sg_centers.append([mx + 0.042, MOTOR_Y, 0.004 + sg_h * 0.5])
            sg_sizes.append([0.011, 0.011, sg_h])
            sg_colors.append(sg4_to_rgb(sg4_v))

            # 5) TMC2240 heatsink on Octopus Pro PCB colored by live die temperature
            hs_h = 0.014 + 0.008 * max(0.0, min(1.0, cs_v / 31.0))
            hs_centers.append([mx * 0.72, 0.088, 0.011 + hs_h * 0.5])
            hs_sizes.append([0.024, 0.024, hs_h])
            hs_colors.append(temp_to_rgb(temp_v))
            hs_labels.append(
                f"{key.upper()} {temp_v:.1f}C" + (" (est)" if key == "r" else "")
            )

        rr.log(
            "/bench3d/live/heatsinks",
            rr.Boxes3D(
                centers=hs_centers,
                sizes=hs_sizes,
                colors=hs_colors,
                labels=hs_labels,
                fill_mode="solid",
            ),
        )
        rr.log(
            "/bench3d/live/sg4_pillars",
            rr.Boxes3D(
                centers=sg_centers,
                sizes=sg_sizes,
                colors=sg_colors,
                fill_mode="solid",
            ),
        )
        if halo_strips:
            rr.log(
                "/bench3d/live/vel_halos",
                rr.LineStrips3D(halo_strips, colors=halo_colors, radii=[0.0022] * len(halo_strips)),
            )
        else:
            rr.log("/bench3d/live/vel_halos", rr.Clear(recursive=False))

        # --- 2D Rotor Cockpit & Telemetry HUD ---
        needles: list[list[list[float]]] = []
        needle_cols: list[list[int]] = []
        needle_radii: list[float] = []
        arcs_2d: list[list[list[float]]] = []
        arc_cols: list[list[int]] = []
        arc_radii: list[float] = []
        readout_pts: list[list[float]] = []
        readout_cols: list[list[int]] = []
        readout_lbls: list[str] = []

        for key, _mx, cx2d, col, pos_d, err_d, vel_d, sg4_v, temp_v, _cs_v in ax_data:
            # Primary shaft needle (0 deg = top / -Y in 2D image coords)
            rad = math.radians(pos_d - 90.0)
            needles.append([[cx2d, 0.0], [cx2d + 0.92 * math.cos(rad), 0.92 * math.sin(rad)]])
            needle_cols.append(col)
            needle_radii.append(0.028)

            # 15x exaggerated error ghost needle for X & Z
            if key in ("x", "z"):
                grad = math.radians(pos_d + ERROR_EXAGGERATION * err_d - 90.0)
                needles.append([[cx2d, 0.0], [cx2d + 0.84 * math.cos(grad), 0.84 * math.sin(grad)]])
                needle_cols.append(COL_ERR)
                needle_radii.append(0.014)

            # Outer perimeter velocity arc (-90 deg top, CW/CCW proportional to 1800 deg/s)
            v_frac = max(-1.0, min(1.0, vel_d / MAX_SPEED_DPS))
            if abs(v_frac) > 0.008:
                arcs_2d.append(arc_2d(cx2d, 0.0, 1.18, -90.0, -90.0 + v_frac * 270.0))
                arc_cols.append(COL_AMBER if abs(vel_d - 540.0) < 40.0 else col)
                arc_radii.append(0.036)

            # Inner StallGuard4 arc (0..510 -> 0..270 deg)
            sg_frac = max(0.0, min(1.0, sg4_v / MAX_SG4))
            if sg_frac > 0.01:
                arcs_2d.append(arc_2d(cx2d, 0.0, 0.72, 135.0, 135.0 + sg_frac * 270.0))
                arc_cols.append(sg4_to_rgb(sg4_v))
                arc_radii.append(0.026)

            readout_pts.append([cx2d, 1.46])
            readout_cols.append(col)
            readout_lbls.append(
                f"{vel_d:+.0f} dps | SG4 {sg4_v:.0f} | {temp_v:.1f}C"
            )

        # Top live HUD banner
        readout_pts.append([3.1, -1.78])
        readout_cols.append([226, 232, 240])
        readout_lbls.append(
            f"[{phase_lbl}]  {tag}   |   VM {float(vm_v[idx]):.3f} V   |   t = {float(t_global[idx]):.1f} s"
        )

        rr.log(
            "/cockpit/live/needles",
            rr.LineStrips2D(needles, colors=needle_cols, radii=needle_radii),
        )
        if arcs_2d:
            rr.log(
                "/cockpit/live/arcs",
                rr.LineStrips2D(arcs_2d, colors=arc_cols, radii=arc_radii),
            )
        else:
            rr.log("/cockpit/live/arcs", rr.Clear(recursive=False))
        rr.log(
            "/cockpit/live/hud",
            rr.Points2D(
                readout_pts,
                colors=readout_cols,
                radii=[0.001] * len(readout_pts),
                labels=readout_lbls,
            ),
        )

        # --- Phase E2 Live Cursor on 3D SG4 Calibration Surface ---
        m = E2_TAG_RE.match(tag)
        if m:
            cur_ma = float(m.group(1))
            spd_dps = float(m.group(2))
            nx = (cur_ma - c_min) / max(1.0, c_max - c_min)
            ny = (spd_dps - s_min) / max(1.0, s_max - s_min)
            zx = max(0.0, (float(x_sg4[idx]) - sg_min) / (sg_max - sg_min))
            zz = max(0.0, (float(z_sg4[idx]) - sg_min) / (sg_max - sg_min))
            rr.log(
                "/sg4_surface/live_cursor",
                rr.Points3D(
                    [[nx, ny, zx], [nx, ny, zz]],
                    colors=[[255, 255, 255], [250, 204, 21]],
                    radii=[0.028, 0.028],
                    labels=[
                        f"X: {int(cur_ma)}mA @ {int(spd_dps)}dps -> SG4 {x_sg4[idx]:.0f}",
                        f"Z: {int(cur_ma)}mA @ {int(spd_dps)}dps -> SG4 {z_sg4[idx]:.0f}",
                    ],
                ),
            )
            rr.log(
                "/sg4_surface/live_drop",
                rr.LineStrips3D(
                    [[[nx, ny, 0.0], [nx, ny, max(zx, zz)]]],
                    colors=[[250, 204, 21]],
                    radii=[0.008],
                ),
            )

    return len(indices)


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
    rr.save(str(out_rrd), default_blueprint=build_blueprint())

    # Static 3D digital twin, 3D SG4 landscape, and 2D cockpit
    log_static_3d_bench()
    sg4_bounds = log_static_3d_sg4_landscape(summary)
    log_static_2d_cockpit()

    # Static time-series styling
    series_styles = [
        ("/plots/velocity/X_vel_dps", COL_X, "X PLL Vel (deg/s)", 1.6),
        ("/plots/velocity/Z_vel_dps", COL_Z, "Z PLL Vel (deg/s)", 1.6),
        ("/plots/velocity/R_vel_dps", COL_R, "R Derived Vel (deg/s)", 1.6),
        ("/plots/stallguard/X_sg4", COL_X, "X SG4", 1.5),
        ("/plots/stallguard/Z_sg4", COL_Z, "Z SG4", 1.5),
        ("/plots/stallguard/R_sg4", COL_R, "R SG4", 1.8),
        ("/plots/pos_err/X_err_deg", COL_X, "X Shaft Error (deg)", 1.3),
        ("/plots/pos_err/Z_err_deg", COL_Z, "Z Shaft Error (deg)", 1.3),
        ("/plots/thermal/X_temp_c", COL_X, "X Temp (°C)", 1.8),
        ("/plots/thermal/Z_temp_c", COL_Z, "Z Temp (°C)", 1.8),
        ("/plots/thermal/X_cs", [147, 197, 253], "X CS_ACTUAL", 1.1),
        ("/plots/thermal/Z_cs", [110, 231, 183], "Z CS_ACTUAL", 1.1),
        ("/plots/power_mag/VM_V", COL_R, "VM Bus (V)", 1.5),
        ("/plots/power_mag/X_mag_div100", COL_X, "X MAG / 100", 1.3),
        ("/plots/power_mag/Z_mag_div100", COL_Z, "Z MAG / 100", 1.3),
        ("/plots/position/X_deg", COL_X, "X Pos (deg)", 1.5),
        ("/plots/position/Z_deg", COL_Z, "Z Pos (deg)", 1.5),
        ("/plots/position/R_deg", COL_R, "R Pos (deg)", 1.7),
    ]
    for path, col, nm, w in series_styles:
        rr.log(path, rr.SeriesLines(colors=col, names=nm, widths=w), static=True)

    rr.log(
        "/summary",
        rr.TextDocument(build_scorecard_md(summary), media_type=rr.MediaType.MARKDOWN),
        static=True,
    )

    e4_pre_c = float(summary["phase_e4_rot_axis_sweep"].get("r_temp_pre_c", 36.3))
    e4_post_c = float(summary["phase_e4_rot_axis_sweep"].get("r_temp_post_c", 41.8))

    t_offset = 0.0
    total_anim_frames = 0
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
        tags_all = df["phase_tag"].to_list()
        prev_tag = None
        for idx, tg in enumerate(tags_all):
            if tg != prev_tag:
                rr.set_time("time_s", duration=float(t_global[idx]))
                rr.log("/events", rr.TextLog(f"[{phase_lbl}] {tg}"))
                prev_tag = tg

        # Decimate ultra-long E5 soak by 2x (still 250 Hz!) so .rrd stays snappy & compact
        step = 2 if len(df) > 50000 else 1
        tg_s = t_global[::step]
        tl_s = t_local[::step]
        tags_s = tags_all[::step]

        x_ustep = df["x_pos_ustep"].to_numpy()[::step]
        z_ustep = df["z_pos_ustep"].to_numpy()[::step]
        r_ustep = df["r_pos_ustep"].to_numpy()[::step]
        x_cnt = df["x_cnt"].to_numpy()[::step]
        z_cnt = df["z_cnt"].to_numpy()[::step]

        x_pos_deg = (x_ustep - x_ustep[0]) * DEG_PER_USTEP
        z_pos_deg = (z_ustep - z_ustep[0]) * DEG_PER_USTEP
        r_pos_deg = r_ustep * DEG_PER_USTEP

        x_err_deg = compute_shaft_error_deg(x_ustep, x_cnt)
        z_err_deg = compute_shaft_error_deg(z_ustep, z_cnt)

        x_vel = df["x_vel_dps"].to_numpy()[::step].astype(np.float64)
        z_vel = df["z_vel_dps"].to_numpy()[::step].astype(np.float64)
        dt = np.maximum(np.diff(tl_s), 1e-4)
        r_vel = np.concatenate([[0.0], np.diff(r_pos_deg) / dt])

        x_sg4 = df["x_sg4"].to_numpy()[::step].astype(np.float64)
        z_sg4 = df["z_sg4"].to_numpy()[::step].astype(np.float64)
        r_sg4 = df["r_sg4"].to_numpy()[::step].astype(np.float64)
        x_temp = df["x_temp_c"].to_numpy()[::step].astype(np.float64)
        z_temp = df["z_temp_c"].to_numpy()[::step].astype(np.float64)
        x_cs = df["x_cs"].to_numpy()[::step].astype(np.float64)
        z_cs = df["z_cs"].to_numpy()[::step].astype(np.float64)
        vm_v = df["vm_mv"].to_numpy()[::step].astype(np.float64) / 1000.0

        # Estimate R die temperature for 3D heatsink glow (R is not in the 24-ch RTT ADC poll)
        if phase_lbl == "E4_R_Axis_Sweep":
            r_temp_est = np.linspace(e4_pre_c, e4_post_c, len(tg_s))
        elif phase_lbl == "E5_Thermal_Soak":
            # Both Z and R run continuously at 1000 mA during E5 (R peaks at 70.2 C vs Z 72.9 C)
            r_temp_est = np.maximum(36.0, z_temp - 2.0)
        else:
            r_temp_est = np.full(len(tg_s), 36.0, dtype=np.float64)

        times = rr.TimeColumn("time_s", duration=tg_s)
        columns_map = {
            "/plots/velocity/X_vel_dps": x_vel,
            "/plots/velocity/Z_vel_dps": z_vel,
            "/plots/velocity/R_vel_dps": r_vel,
            "/plots/stallguard/X_sg4": x_sg4,
            "/plots/stallguard/Z_sg4": z_sg4,
            "/plots/stallguard/R_sg4": r_sg4,
            "/plots/pos_err/X_err_deg": x_err_deg,
            "/plots/pos_err/Z_err_deg": z_err_deg,
            "/plots/thermal/X_temp_c": x_temp,
            "/plots/thermal/Z_temp_c": z_temp,
            "/plots/thermal/X_cs": x_cs,
            "/plots/thermal/Z_cs": z_cs,
            "/plots/power_mag/VM_V": vm_v,
            "/plots/power_mag/X_mag_div100": df["x_mag"].to_numpy()[::step] / 100.0,
            "/plots/power_mag/Z_mag_div100": df["z_mag"].to_numpy()[::step] / 100.0,
            "/plots/position/X_deg": x_pos_deg,
            "/plots/position/Z_deg": z_pos_deg,
            "/plots/position/R_deg": r_pos_deg,
        }
        for path, arr in columns_map.items():
            rr.send_columns(
                path,
                indexes=[times],
                columns=rr.Scalars.columns(scalars=arr.astype(np.float64)),
            )

        total_anim_frames += log_animation_frames(
            phase_lbl=phase_lbl,
            t_global=tg_s,
            tags=tags_s,
            x_pos_deg=x_pos_deg,
            z_pos_deg=z_pos_deg,
            r_pos_deg=r_pos_deg,
            x_err_deg=x_err_deg,
            z_err_deg=z_err_deg,
            x_vel=x_vel,
            z_vel=z_vel,
            r_vel=r_vel,
            x_sg4=x_sg4,
            z_sg4=z_sg4,
            r_sg4=r_sg4,
            x_temp=x_temp,
            z_temp=z_temp,
            x_cs=x_cs,
            z_cs=z_cs,
            vm_v=vm_v,
            r_temp_est=r_temp_est,
            sg4_bounds=sg4_bounds,
            target_hz=20.0,
        )

        # Clear E2 cursor when leaving E2
        if phase_lbl == "E2_Current_SG4_Map":
            rr.set_time("time_s", duration=float(t_global[-1]) + 0.1)
            rr.log("/sg4_surface/live_cursor", rr.Clear(recursive=False))
            rr.log("/sg4_surface/live_drop", rr.Clear(recursive=False))

        t_offset = float(t_global[-1]) + 2.0

    rr.disconnect()
    print(
        f"Saved {out_rrd} ({out_rrd.stat().st_size:,} bytes, "
        f"{total_anim_frames:,} 3D/2D animation frames)"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
