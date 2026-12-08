# /// script
# requires-python = ">=3.10"
# dependencies = [
#   "rerun-sdk==0.39.0",
#   "numpy>=2.0",
# ]
# ///
"""Generate a synchronized Before-vs-After AS5600 LUT Calibration & PLL Observer Rerun (.rrd) animation.

Reads real bench records (`phase1a_rotation_360.csv` and `phase2c_1khz_broadband_events.jsonl`),
fits the exact 256-bin Q4 CW+CCW Fourier LUT used in STM32H723 firmware, and exports an interactive
Rerun (.rrd) recording comparing Before (Raw AS5600) vs After (LUT + 20 Hz 2nd-order PLL).

Usage (via uv, no manual venv setup needed):
  uv run MotorControls\\MotionFirmware\\tools\\as5600_cal_to_rerun.py ^
      --record-dir docs\\testing\\records\\as5600_x_fixed_enclosure_20261208 ^
      --out docs\\testing\\records\\as5600_x_fixed_enclosure_20261208\\as5600_cal_before_after_20261208.rrd
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import subprocess
import sys
from pathlib import Path

import numpy as np
import rerun as rr
import rerun.blueprint as rrb

# Reuse exact LUT math from sibling tool so CRC32 and INL match firmware & JSON bit-for-bit.
sys.path.insert(0, str(Path(__file__).resolve().parent))
from as5600_magnet_study import (
    DEG_PER_COUNT,
    _circ_mean_raw,
    _fit_fourier_lut,
    _wrap_signed_counts,
)

TWO_PI = 2.0 * math.pi
MM_PER_REV = {"x": 40.0, "z": 8.0}
ERROR_MAG_RADIAL = 0.28  # radial exaggeration per 1.0 deg of INL on unit circle (r = 1.0)
ERROR_MAG_ANGLE = 15.0  # angular needle exaggeration factor (15x) so 1 deg error = 15 deg visual


def circle_points(
    cx: float, cy: float, radius: float, n: int = 128
) -> list[list[float]]:
    pts: list[list[float]] = []
    for i in range(n + 1):
        ang = (TWO_PI * i) / n
        pts.append([cx + radius * math.cos(ang), cy + radius * math.sin(ang)])
    return pts


def run_pll_2nd_order(
    raw_u12: np.ndarray, t_us: np.ndarray, f_bw_hz: float = 20.0
) -> tuple[np.ndarray, np.ndarray]:
    """Mirror of MotorControls/Drivers/AS5600/src/as5600_observer.c (critically damped 2nd-order PLL)."""
    n = len(raw_u12)
    omega_n = TWO_PI * f_bw_hz
    pos_turns = 0
    pos_frac = float(raw_u12[0])
    vel_cps = 0.0
    vel_pll_deg_s = np.zeros(n, dtype=float)
    vel_fd_deg_s = np.zeros(n, dtype=float)
    prev_raw = float(raw_u12[0])

    for i in range(1, n):
        dt = max(1e-5, float(t_us[i] - t_us[i - 1]) * 1e-6)
        raw_i = float(raw_u12[i])
        d_raw = _wrap_signed_counts(raw_i - prev_raw)
        vel_fd_deg_s[i] = (d_raw * DEG_PER_COUNT) / dt
        prev_raw = raw_i

        # Predict
        pos_frac += vel_cps * dt
        while pos_frac >= 4096.0:
            pos_frac -= 4096.0
            pos_turns += 1
        while pos_frac < 0.0:
            pos_frac += 4096.0
            pos_turns -= 1

        # Exact z-domain double-pole gains
        p = math.exp(-omega_n * dt)
        alpha = 1.0 - (p * p)
        beta = (1.0 - p) * (1.0 - p)

        err = _wrap_signed_counts(raw_i - pos_frac)
        pos_frac += alpha * err
        while pos_frac >= 4096.0:
            pos_frac -= 4096.0
            pos_turns += 1
        while pos_frac < 0.0:
            pos_frac += 4096.0
            pos_turns -= 1
        vel_cps += (beta / dt) * err
        vel_pll_deg_s[i] = vel_cps * DEG_PER_COUNT

    return vel_fd_deg_s, vel_pll_deg_s


def load_rotation_data(csv_path: Path, harmonics: int) -> dict[str, dict]:
    rows_by_axis: dict[str, dict[float, dict[str, list[int]]]] = {"x": {}, "z": {}}
    with csv_path.open(newline="", encoding="utf-8") as f:
        for r in csv.DictReader(f):
            ax = r["axis"].strip().lower()
            if ax not in rows_by_axis:
                continue
            deg = float(r["cmd_deg"])
            if deg >= 360.0:
                continue
            rows_by_axis[ax].setdefault(deg, {"fwd": [], "rev": []})[
                r["direction"].strip().lower()
            ].append(int(r["raw"]))

    out: dict[str, dict] = {}
    for ax in ("x", "z"):
        degs = sorted(rows_by_axis[ax].keys())
        cw = [_circ_mean_raw(rows_by_axis[ax][d]["fwd"]) for d in degs]
        ccw = [_circ_mean_raw(rows_by_axis[ax][d]["rev"]) for d in degs]
        fit = _fit_fourier_lut(degs, cw, ccw, harmonics)
        apply_int = fit["apply_int12"]
        sign = float(fit["detected_sign"])

        # Build full 100-stop CW (0..352.8) then CCW (352.8..0) sequence
        cw_cal = [float(apply_int(round(m) & 0xFFF)) for m in cw]
        ccw_cal = [float(apply_int(round(m) & 0xFFF)) for m in ccw]

        # Align zero reference to stop 0 midpoint so before/after share exact origin
        m0_raw = cw[0] + 0.5 * _wrap_signed_counts(ccw[0] - cw[0])
        m0_cal = cw_cal[0] + 0.5 * _wrap_signed_counts(ccw_cal[0] - cw_cal[0])

        frames: list[dict] = []
        # CW pass: i = 0..49
        for i, deg in enumerate(degs):
            exp = m0_raw + sign * (deg / DEG_PER_COUNT)
            exp_cal = m0_cal + sign * (deg / DEG_PER_COUNT)
            err_before = _wrap_signed_counts(cw[i] - exp) * DEG_PER_COUNT
            err_after = _wrap_signed_counts(cw_cal[i] - exp_cal) * DEG_PER_COUNT
            frames.append(
                {
                    "phase": "CW",
                    "stop": i,
                    "cmd_deg": deg,
                    "err_before_deg": err_before,
                    "err_after_deg": err_after,
                }
            )
        # CCW pass: i = 49..0
        for i in range(len(degs) - 1, -1, -1):
            deg = degs[i]
            exp = m0_raw + sign * (deg / DEG_PER_COUNT)
            exp_cal = m0_cal + sign * (deg / DEG_PER_COUNT)
            err_before = _wrap_signed_counts(ccw[i] - exp) * DEG_PER_COUNT
            err_after = _wrap_signed_counts(ccw_cal[i] - exp_cal) * DEG_PER_COUNT
            frames.append(
                {
                    "phase": "CCW",
                    "stop": i,
                    "cmd_deg": deg,
                    "err_before_deg": err_before,
                    "err_after_deg": err_after,
                }
            )

        # Remove common DC offset so plots center cleanly around 0 deg
        dc_before = float(np.mean([fr["err_before_deg"] for fr in frames]))
        dc_after = float(np.mean([fr["err_after_deg"] for fr in frames]))
        for fr in frames:
            fr["err_before_deg"] -= dc_before
            fr["err_after_deg"] -= dc_after
            fr["err_before_mm"] = fr["err_before_deg"] * (MM_PER_REV[ax] / 360.0)
            fr["err_after_mm"] = fr["err_after_deg"] * (MM_PER_REV[ax] / 360.0)

        out[ax] = {"fit": fit, "frames": frames}
    return out


def load_1khz_standstill(
    jsonl_path: Path,
) -> tuple[dict[str, tuple[np.ndarray, np.ndarray]], int]:
    data: dict[str, tuple[list[int], list[int]]] = {"x": ([], []), "z": ([], [])}
    skipped = 0
    if not jsonl_path.exists():
        return {}, 0
    with jsonl_path.open(encoding="utf-8-sig", errors="replace") as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            if not line.startswith("{"):
                skipped += 1
                continue
            try:
                ev = json.loads(line)
            except json.JSONDecodeError:
                skipped += 1
                continue
            if ev.get("kind") != "sample":
                continue
            ax = str(ev.get("axis", "")).lower()
            if ax in data and "raw" in ev and "t_us" in ev:
                data[ax][0].append(int(ev["t_us"]))
                data[ax][1].append(int(ev["raw"]))
    return (
        {
            ax: (np.array(ts, dtype=np.int64), np.array(raws, dtype=np.int32))
            for ax, (ts, raws) in data.items()
            if len(ts) > 10
        },
        skipped,
    )


def build_blueprint() -> rrb.Blueprint:
    return rrb.Blueprint(
        rrb.Horizontal(
            rrb.Vertical(
                rrb.Spatial2DView(
                    origin="/dials",
                    name="Offline Replay Rotor Dials: Raw (Red) vs In-Sample LUT (Green) [15x Exag]",
                    visual_bounds=rrb.VisualBounds2D(
                        x_range=[-1.7, 4.9], y_range=[-1.65, 1.75]
                    ),
                ),
                rrb.Spatial2DView(
                    origin="/bullseye",
                    name="Offline Replay X-Z Error Bullseye (mm): Raw (Red) vs LUT (Green)",
                    visual_bounds=rrb.VisualBounds2D(
                        x_range=[-0.14, 0.14], y_range=[-0.14, 0.14]
                    ),
                ),
                rrb.TextDocumentView(
                    origin="/provenance",
                    name="Dataset Provenance & Held-Out 50/50 CV",
                ),
                row_shares=[0.42, 0.38, 0.20],
            ),
            rrb.Vertical(
                rrb.TimeSeriesView(
                    origin="/plots/x/inl_deg",
                    name="X-Axis INL Offline Replay (deg): Raw vs In-Sample LUT (H=6)",
                ),
                rrb.TimeSeriesView(
                    origin="/plots/z/inl_deg",
                    name="Z-Axis INL Offline Replay (deg): Raw vs In-Sample LUT (H=6)",
                ),
                rrb.TimeSeriesView(
                    origin="/plots/linear_mm",
                    name="Linear Carriage Error Offline Replay (mm): X (40 mm/rev) & Z (8 mm/rev)",
                ),
                rrb.TimeSeriesView(
                    origin="/plots/observer_vel",
                    name="1 kHz Standstill Velocity (deg/s): Raw 1-Sample FD vs 20 Hz 2nd-Order PLL",
                ),
                rrb.TextLogView(
                    origin="/logs",
                    name="Calibration Metrics & Sweep Phase Events",
                ),
                row_shares=[0.22, 0.22, 0.20, 0.22, 0.14],
            ),
            column_shares=[0.46, 0.54],
        ),
        collapse_panels=True,
    )


def export_rrd(record_dir: Path, out_rrd: Path, harmonics: int = 6) -> dict:
    csv_path = record_dir / "phase1a_rotation_360.csv"
    jsonl_path = record_dir / "phase2c_1khz_broadband_events.jsonl"
    if not csv_path.exists():
        raise FileNotFoundError(f"Missing {csv_path}")

    rot = load_rotation_data(csv_path, harmonics)
    standstill, jsonl_skipped = load_1khz_standstill(jsonl_path)
    cv_json_path = record_dir / "lut_calibration_sim.json"
    cv_meta = (
        json.loads(cv_json_path.read_text(encoding="utf-8"))
        if cv_json_path.exists()
        else {}
    )

    out_rrd.parent.mkdir(parents=True, exist_ok=True)
    rr.init("as5600_calibration_offline_replay", spawn=False)
    rr.save(str(out_rrd), default_blueprint=build_blueprint())

    cv_x = cv_meta.get("axes", {}).get("x", {})
    cv_z = cv_meta.get("axes", {}).get("z", {})
    prov_md = "\n".join(
        [
            "# AS5600 Calibration Offline Replay (In-Sample LUT Fit)",
            "",
            "- **Mode:** Offline simulation replay — `Before` is raw Stage 3 AS5600 counts; "
            f"`After` applies the fitted 256-bin Q4 LUT (`H={harmonics}`) to the same sweep "
            "(not a live post-LUT hardware measurement; on-device `cal_lut` defaults to `H=4`).",
            f"- **Source CSV:** `{csv_path.as_posix()}`",
            f"- **Source 1 kHz JSONL:** `{jsonl_path.as_posix()}` (`skipped_non_json_lines={jsonl_skipped}`)",
            f"- **X-Axis (`CRC32=0x{rot['x']['fit']['crc32']:08X}`):** "
            f"In-sample `{rot['x']['fit']['inl_before_p2p_deg']:.3f}° -> {rot['x']['fit']['inl_after_int_p2p_deg']:.3f}°` P2P | "
            f"Held-out 50/50 CV: `{cv_x.get('heldout_cv_p2p_deg', 'n/a')}°` P2P (`{cv_x.get('heldout_cv_rms_deg', 'n/a')}°` RMS)",
            f"- **Z-Axis (`CRC32=0x{rot['z']['fit']['crc32']:08X}`):** "
            f"In-sample `{rot['z']['fit']['inl_before_p2p_deg']:.3f}° -> {rot['z']['fit']['inl_after_int_p2p_deg']:.3f}°` P2P | "
            f"Held-out 50/50 CV: `{cv_z.get('heldout_cv_p2p_deg', 'n/a')}°` P2P (`{cv_z.get('heldout_cv_rms_deg', 'n/a')}°` RMS)",
        ]
    )
    rr.log(
        "/provenance",
        rr.TextDocument(prov_md, media_type=rr.MediaType.MARKDOWN),
        static=True,
    )

    # --- Static rotor dial rings (X at cx=0.0, Z at cx=3.2) ---
    dial_centers = {"x": (0.0, 0.0), "z": (3.2, 0.0)}
    for ax, (cx, cy) in dial_centers.items():
        rr.log(
            f"/dials/static/{ax}_ring_ref",
            rr.LineStrips2D(
                [circle_points(cx, cy, 1.0)],
                colors=[[140, 150, 165]],
                radii=[0.014],
                labels=[f"{ax.upper()} 0.00 deg Ideal Circle"],
            ),
            static=True,
        )
        rr.log(
            f"/dials/static/{ax}_ring_bounds",
            rr.LineStrips2D(
                [
                    circle_points(cx, cy, 1.0 + ERROR_MAG_RADIAL),
                    circle_points(cx, cy, 1.0 - ERROR_MAG_RADIAL),
                ],
                colors=[[75, 82, 95], [75, 82, 95]],
                radii=[0.007, 0.007],
            ),
            static=True,
        )
        # Cardinal crosshairs
        rr.log(
            f"/dials/static/{ax}_ticks",
            rr.LineStrips2D(
                [
                    [[cx - 1.12, cy], [cx - 0.92, cy]],
                    [[cx + 0.92, cy], [cx + 1.12, cy]],
                    [[cx, cy - 1.12], [cx, cy - 0.92]],
                    [[cx, cy + 0.92], [cx, cy + 1.12]],
                ],
                colors=[[110, 118, 130]] * 4,
                radii=[0.008] * 4,
            ),
            static=True,
        )
        rr.log(
            f"/dials/static/{ax}_title",
            rr.Points2D(
                [[cx, 1.52]],
                colors=[[220, 230, 245]],
                radii=[0.001],
                labels=[
                    f"{ax.upper()}-Axis (INL {rot[ax]['fit']['inl_before_p2p_deg']:.2f} deg -> "
                    f"{rot[ax]['fit']['inl_after_int_p2p_deg']:.2f} deg)"
                ],
            ),
            static=True,
        )

    # --- Static X-Z Bullseye rings (0.02, 0.05, 0.10 mm) ---
    rr.log(
        "/bullseye/static/rings",
        rr.LineStrips2D(
            [
                circle_points(0.0, 0.0, 0.02),
                circle_points(0.0, 0.0, 0.05),
                circle_points(0.0, 0.0, 0.10),
                [[-0.13, 0.0], [0.13, 0.0]],
                [[0.0, -0.13], [0.0, 0.13]],
            ],
            colors=[
                [60, 185, 115],
                [195, 165, 65],
                [210, 80, 80],
                [95, 102, 115],
                [95, 102, 115],
            ],
            radii=[0.0012, 0.0012, 0.0014, 0.0008, 0.0008],
            labels=["0.02 mm", "0.05 mm", "0.10 mm", "X error (mm)", "Z error (mm)"],
        ),
        static=True,
    )

    # --- Static Time-Series styling ---
    series_styles = [
        ("/plots/x/inl_deg/before_raw", [230, 75, 75], "X Before LUT (Raw)", 2.0),
        ("/plots/x/inl_deg/after_lut", [46, 204, 113], "X After LUT (H=6)", 2.2),
        ("/plots/z/inl_deg/before_raw", [230, 75, 75], "Z Before LUT (Raw)", 2.0),
        ("/plots/z/inl_deg/after_lut", [46, 204, 113], "Z After LUT (H=6)", 2.2),
        ("/plots/linear_mm/x_before", [230, 75, 75], "X Before (mm)", 2.0),
        ("/plots/linear_mm/x_after", [46, 204, 113], "X After LUT (mm)", 2.2),
        ("/plots/linear_mm/z_before", [235, 155, 55], "Z Before (mm)", 1.6),
        ("/plots/linear_mm/z_after", [65, 175, 235], "Z After LUT (mm)", 1.8),
        (
            "/plots/observer_vel/x_raw_fd",
            [230, 75, 75],
            "X Raw 1-Sample FD (deg/s)",
            1.4,
        ),
        (
            "/plots/observer_vel/x_pll_20hz",
            [46, 204, 113],
            "X 2nd-Order PLL 20 Hz (deg/s)",
            2.2,
        ),
    ]
    for path, color, name, width in series_styles:
        rr.log(
            path,
            rr.SeriesLines(colors=color, names=name, widths=width),
            static=True,
        )

    # --- Animate 100 CW + CCW stops (0.10 s per stop -> 10.0 s smooth scrub) ---
    n_frames = min(len(rot["x"]["frames"]), len(rot["z"]["frames"]))
    orbits_before: dict[str, list[list[float]]] = {"x": [], "z": []}
    orbits_after: dict[str, list[list[float]]] = {"x": [], "z": []}
    bullseye_before: list[list[float]] = []
    bullseye_after: list[list[float]] = []

    for idx in range(n_frames):
        t_s = idx * 0.10
        rr.set_time("sweep_time", duration=t_s)

        fx = rot["x"]["frames"][idx]
        fz = rot["z"]["frames"][idx]

        if idx == 0:
            rr.log(
                "/logs",
                rr.TextLog(
                    f"START CW 0->360 deg | X LUT CRC32=0x{rot['x']['fit']['crc32']:08X} "
                    f"({rot['x']['fit']['inl_before_p2p_deg']:.3f} -> {rot['x']['fit']['inl_after_int_p2p_deg']:.3f} deg) | "
                    f"Z LUT CRC32=0x{rot['z']['fit']['crc32']:08X} "
                    f"({rot['z']['fit']['inl_before_p2p_deg']:.3f} -> {rot['z']['fit']['inl_after_int_p2p_deg']:.3f} deg)",
                    level=rr.TextLogLevel.INFO,
                ),
            )
        elif idx == 50:
            rr.log(
                "/logs",
                rr.TextLog(
                    "TURNAROUND -> CCW 360->0 deg (shows mechanical hysteresis band vs LUT residual)",
                    level=rr.TextLogLevel.INFO,
                ),
            )

        for ax, fr in (("x", fx), ("z", fz)):
            cx, cy = dial_centers[ax]
            cmd_rad = math.radians(fr["cmd_deg"])
            # Exaggerated needle angles so error is immediately visible on rotor dial
            raw_rad = math.radians(fr["cmd_deg"] + ERROR_MAG_ANGLE * fr["err_before_deg"])
            cal_rad = math.radians(fr["cmd_deg"] + ERROR_MAG_ANGLE * fr["err_after_deg"])

            r_before = max(0.35, 1.0 + ERROR_MAG_RADIAL * fr["err_before_deg"])
            r_after = max(0.35, 1.0 + ERROR_MAG_RADIAL * fr["err_after_deg"])

            pt_before = [cx + r_before * math.cos(cmd_rad), cy + r_before * math.sin(cmd_rad)]
            pt_after = [cx + r_after * math.cos(cmd_rad), cy + r_after * math.sin(cmd_rad)]
            orbits_before[ax].append(pt_before)
            orbits_after[ax].append(pt_after)

            # Needles
            rr.log(
                f"/dials/{ax}/cmd_needle",
                rr.LineStrips2D(
                    [[[cx, cy], [cx + 1.0 * math.cos(cmd_rad), cy + 1.0 * math.sin(cmd_rad)]]],
                    colors=[[220, 225, 235]],
                    radii=[0.016],
                ),
            )
            rr.log(
                f"/dials/{ax}/before_needle",
                rr.LineStrips2D(
                    [[[cx, cy], [cx + 0.92 * math.cos(raw_rad), cy + 0.92 * math.sin(raw_rad)]]],
                    colors=[[235, 70, 70]],
                    radii=[0.022],
                ),
            )
            rr.log(
                f"/dials/{ax}/after_needle",
                rr.LineStrips2D(
                    [[[cx, cy], [cx + 0.96 * math.cos(cal_rad), cy + 0.96 * math.sin(cal_rad)]]],
                    colors=[[46, 204, 113]],
                    radii=[0.022],
                ),
            )
            if len(orbits_before[ax]) >= 2:
                rr.log(
                    f"/dials/{ax}/orbit_before",
                    rr.LineStrips2D(
                        [orbits_before[ax]],
                        colors=[[235, 70, 70]],
                        radii=[0.018],
                    ),
                )
                rr.log(
                    f"/dials/{ax}/orbit_after",
                    rr.LineStrips2D(
                        [orbits_after[ax]],
                        colors=[[46, 204, 113]],
                        radii=[0.020],
                    ),
                )

            # Time-series scalars
            rr.log(f"/plots/{ax}/inl_deg/before_raw", rr.Scalars(fr["err_before_deg"]))
            rr.log(f"/plots/{ax}/inl_deg/after_lut", rr.Scalars(fr["err_after_deg"]))
            rr.log(f"/plots/linear_mm/{ax}_before", rr.Scalars(fr["err_before_mm"]))
            rr.log(f"/plots/linear_mm/{ax}_after", rr.Scalars(fr["err_after_mm"]))

        # X-Z Bullseye crosshair
        pb = [fx["err_before_mm"], fz["err_before_mm"]]
        pa = [fx["err_after_mm"], fz["err_after_mm"]]
        bullseye_before.append(pb)
        bullseye_after.append(pa)
        if len(bullseye_before) >= 2:
            rr.log(
                "/bullseye/trail_before",
                rr.LineStrips2D([bullseye_before], colors=[[235, 75, 75]], radii=[0.0018]),
            )
            rr.log(
                "/bullseye/trail_after",
                rr.LineStrips2D([bullseye_after], colors=[[46, 204, 113]], radii=[0.0020]),
            )
        rr.log(
            "/bullseye/marker_before",
            rr.Points2D(
                [pb],
                colors=[[235, 75, 75]],
                radii=[0.0055],
                labels=[f"Before ({pb[0]:+.3f}, {pb[1]:+.3f}) mm"],
            ),
        )
        rr.log(
            "/bullseye/marker_after",
            rr.Points2D(
                [pa],
                colors=[[46, 204, 113]],
                radii=[0.0055],
                labels=[f"After ({pa[0]:+.3f}, {pa[1]:+.3f}) mm"],
            ),
        )

    # --- Overlay real 1 kHz X standstill observer velocity on same 0..4 s window ---
    obs_logged = 0
    if "x" in standstill:
        t_us, raw_u12 = standstill["x"]
        vel_fd, vel_pll = run_pll_2nd_order(raw_u12, t_us, f_bw_hz=20.0)
        # Log first 1000 samples (1.0 s) mapped cleanly onto 0..10 s sweep_time (10 ms/sample)
        stride = max(1, len(vel_fd) // 1000)
        sub_idx = range(1, min(len(vel_fd), 1000 * stride), stride)
        for k, si in enumerate(sub_idx):
            rr.set_time("sweep_time", duration=k * 0.01)
            rr.log("/plots/observer_vel/x_raw_fd", rr.Scalars(float(vel_fd[si])))
            rr.log("/plots/observer_vel/x_pll_20hz", rr.Scalars(float(vel_pll[si])))
            obs_logged += 1

    rr.set_time("sweep_time", duration=n_frames * 0.10)
    rr.log(
        "/logs",
        rr.TextLog(
            f"DONE: {n_frames} CW+CCW stops + {obs_logged} 1 kHz observer samples exported.",
            level=rr.TextLogLevel.INFO,
        ),
    )

    return {
        "out_rrd": str(out_rrd),
        "n_frames": n_frames,
        "obs_samples": obs_logged,
        "jsonl_skipped_lines": jsonl_skipped,
        "x_crc32": f"0x{rot['x']['fit']['crc32']:08X}",
        "z_crc32": f"0x{rot['z']['fit']['crc32']:08X}",
    }


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Export Before-vs-After AS5600 LUT Calibration & PLL Observer animation to Rerun (.rrd)."
    )
    parser.add_argument(
        "--record-dir",
        type=Path,
        default=Path("docs/testing/records/as5600_x_fixed_enclosure_20261208"),
        help="Bench record directory containing phase1a_rotation_360.csv and phase2c_1khz_broadband_events.jsonl",
    )
    parser.add_argument(
        "--out",
        type=Path,
        default=Path(
            "docs/testing/records/as5600_x_fixed_enclosure_20261208/as5600_cal_before_after_20261208.rrd"
        ),
        help="Output .rrd file path",
    )
    parser.add_argument(
        "--harmonics",
        type=int,
        default=6,
        help="Fourier harmonic order (default: 6)",
    )
    parser.add_argument(
        "--spawn",
        action="store_true",
        help="Open the generated .rrd in the Rerun viewer after export",
    )
    args = parser.parse_args()

    summary = export_rrd(args.record_dir, args.out, harmonics=args.harmonics)
    print(json.dumps(summary, indent=2))

    if args.spawn:
        subprocess.Popen(["rerun", str(args.out)])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
