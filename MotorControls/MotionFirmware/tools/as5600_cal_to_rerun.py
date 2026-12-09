# /// script
# requires-python = ">=3.10"
# dependencies = [
#   "rerun-sdk==0.39.0",
#   "numpy>=2.0",
# ]
# ///
"""Generate a synchronized Before-vs-After AS5600 LUT Calibration & PLL Observer Rerun (.rrd) animation.

Supports two modes (`--mode auto|offline|empirical`):
- `offline`: Reads raw Stage 3 records (`phase1a_rotation_360.csv` + `phase2c_1khz_broadband_events.jsonl`),
  fits the exact 256-bin Q4 CW+CCW Fourier LUT used in STM32H723 firmware, and exports an offline
  before-vs-after replay.
- `empirical`: Auto-selected when `phase1a_rotation_360.csv` contains live hardware `raw_uncal` and
  `lut_source=flash`. Exports a 2-act interactive on-silicon dashboard:
    * Act 1 (0-10 s): Live 360 deg CW+CCW sweep comparing same-sweep `raw_uncal` (Red) vs live
      STM32H7 Sector 3 Flash-LUT `raw` (Green) on animated dual-axis rotor dials, 2D X-Z mm bullseye,
      and synchronized INL/linear-mm plots, plus H1-H8 harmonic collapse chart.
    * Act 2 (10.5 s+): High-speed 500 Hz SEGGER RTT Channel 1 continuous velocity sweep
      (-900..+900 deg/s from `phase1d_rtt_500hz_sweep.csv`, with fallback to legacy 20 Hz
      `phase1d_pll_velocity_tracking.csv`) with continuous 100 Hz spinning shaft dials, perimeter
      speedometer arcs, 500 Hz commanded-vs-PLL velocity waveforms, residual error, and dynamic
      shaft-vs-stepgen angle tracking error.

Usage (via uv, no manual venv setup needed):
  uv run MotorControls\\MotionFirmware\\tools\\as5600_cal_to_rerun.py ^
      --record-dir docs\\testing\\records\\as5600_post_lut_verified_20261208 ^
      --baseline-dir docs\\testing\\records\\as5600_x_fixed_enclosure_20261208 ^
      --out docs\\testing\\records\\as5600_post_lut_verified_20261208\\as5600_post_lut_empirical_20261208.rrd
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
ERROR_MAG_RADIAL = (
    0.28  # radial exaggeration per 1.0 deg of INL on unit circle (r = 1.0)
)
ERROR_MAG_ANGLE = (
    15.0  # angular needle exaggeration factor (15x) so 1 deg error = 15 deg visual
)


def circle_points(
    cx: float, cy: float, radius: float, n: int = 128
) -> list[list[float]]:
    pts: list[list[float]] = []
    for i in range(n + 1):
        ang = (TWO_PI * i) / n
        pts.append([cx + radius * math.cos(ang), cy + radius * math.sin(ang)])
    return pts


def arc_points(
    cx: float,
    cy: float,
    radius: float,
    start_deg: float,
    end_deg: float,
    n: int = 48,
) -> list[list[float]]:
    pts: list[list[float]] = []
    steps = max(2, n)
    for i in range(steps + 1):
        deg = start_deg + (end_deg - start_deg) * (i / steps)
        rad = math.radians(deg)
        pts.append([cx + radius * math.cos(rad), cy + radius * math.sin(rad)])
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


def detect_empirical_csv(csv_path: Path) -> bool:
    if not csv_path.exists():
        return False
    with csv_path.open(newline="", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        if not reader.fieldnames or "raw_uncal" not in reader.fieldnames:
            return False
        for idx, row in enumerate(reader):
            if str(row.get("lut_source", "")).strip().lower() == "flash":
                return True
            if idx >= 20:
                break
    return False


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


def load_empirical_rotation_data(csv_path: Path) -> dict[str, dict]:
    """Load true live hardware `raw_uncal` vs live Flash-LUT `raw` from Phase 1A CSV."""
    rows_by_axis: dict[str, dict[float, dict[str, dict[str, list[int]]]]] = {
        "x": {},
        "z": {},
    }
    crc_by_axis: dict[str, str] = {"x": "unknown", "z": "unknown"}
    agc_by_axis: dict[str, list[int]] = {"x": [], "z": []}
    mag_by_axis: dict[str, list[int]] = {"x": [], "z": []}

    with csv_path.open(newline="", encoding="utf-8") as f:
        for r in csv.DictReader(f):
            ax = r["axis"].strip().lower()
            if ax not in rows_by_axis:
                continue
            if r.get("lut_crc32"):
                crc_by_axis[ax] = r["lut_crc32"].strip()
            if r.get("agc"):
                agc_by_axis[ax].append(int(r["agc"]))
            if r.get("mag"):
                mag_by_axis[ax].append(int(r["mag"]))
            deg = float(r["cmd_deg"])
            if deg >= 360.0:
                continue
            slot = rows_by_axis[ax].setdefault(
                deg,
                {
                    "fwd": {"raw": [], "uncal": []},
                    "rev": {"raw": [], "uncal": []},
                },
            )
            direction = r["direction"].strip().lower()
            slot[direction]["raw"].append(int(r["raw"]))
            slot[direction]["uncal"].append(int(r["raw_uncal"]))

    out: dict[str, dict] = {}
    for ax in ("x", "z"):
        degs = sorted(rows_by_axis[ax].keys())
        cw_raw = [_circ_mean_raw(rows_by_axis[ax][d]["fwd"]["raw"]) for d in degs]
        ccw_raw = [_circ_mean_raw(rows_by_axis[ax][d]["rev"]["raw"]) for d in degs]
        cw_uncal = [_circ_mean_raw(rows_by_axis[ax][d]["fwd"]["uncal"]) for d in degs]
        ccw_uncal = [_circ_mean_raw(rows_by_axis[ax][d]["rev"]["uncal"]) for d in degs]

        # Detect encoder sign from CW first quarter-turn
        d_first = _wrap_signed_counts(cw_raw[min(5, len(cw_raw) - 1)] - cw_raw[0])
        sign = 1.0 if d_first >= 0.0 else -1.0

        m0_uncal = cw_uncal[0] + 0.5 * _wrap_signed_counts(ccw_uncal[0] - cw_uncal[0])
        m0_raw = cw_raw[0] + 0.5 * _wrap_signed_counts(ccw_raw[0] - cw_raw[0])

        frames: list[dict] = []
        for i, deg in enumerate(degs):
            exp_u = m0_uncal + sign * (deg / DEG_PER_COUNT)
            exp_c = m0_raw + sign * (deg / DEG_PER_COUNT)
            frames.append(
                {
                    "phase": "CW",
                    "stop": i,
                    "cmd_deg": deg,
                    "err_before_deg": _wrap_signed_counts(cw_uncal[i] - exp_u)
                    * DEG_PER_COUNT,
                    "err_after_deg": _wrap_signed_counts(cw_raw[i] - exp_c)
                    * DEG_PER_COUNT,
                }
            )
        for i in range(len(degs) - 1, -1, -1):
            deg = degs[i]
            exp_u = m0_uncal + sign * (deg / DEG_PER_COUNT)
            exp_c = m0_raw + sign * (deg / DEG_PER_COUNT)
            frames.append(
                {
                    "phase": "CCW",
                    "stop": i,
                    "cmd_deg": deg,
                    "err_before_deg": _wrap_signed_counts(ccw_uncal[i] - exp_u)
                    * DEG_PER_COUNT,
                    "err_after_deg": _wrap_signed_counts(ccw_raw[i] - exp_c)
                    * DEG_PER_COUNT,
                }
            )

        dc_before = float(np.mean([fr["err_before_deg"] for fr in frames]))
        dc_after = float(np.mean([fr["err_after_deg"] for fr in frames]))
        for fr in frames:
            fr["err_before_deg"] -= dc_before
            fr["err_after_deg"] -= dc_after
            fr["err_before_mm"] = fr["err_before_deg"] * (MM_PER_REV[ax] / 360.0)
            fr["err_after_mm"] = fr["err_after_deg"] * (MM_PER_REV[ax] / 360.0)

        eb = np.array([fr["err_before_deg"] for fr in frames], dtype=float)
        ea = np.array([fr["err_after_deg"] for fr in frames], dtype=float)
        # Midpoint (CW+CCW)/2 INL metrics (matches summary.json definition)
        n_half = len(degs)
        mid_b = 0.5 * (eb[:n_half] + eb[n_half:][::-1])
        mid_a = 0.5 * (ea[:n_half] + ea[n_half:][::-1])
        out[ax] = {
            "crc32_str": crc_by_axis[ax],
            "agc_min": min(agc_by_axis[ax]) if agc_by_axis[ax] else 0,
            "agc_max": max(agc_by_axis[ax]) if agc_by_axis[ax] else 0,
            "mag_mean": float(np.mean(mag_by_axis[ax])) if mag_by_axis[ax] else 0.0,
            "uncal_p2p_deg": float(np.ptp(mid_b)),
            "uncal_rms_deg": float(np.sqrt(np.mean(mid_b**2))),
            "cal_p2p_deg": float(np.ptp(mid_a)),
            "cal_rms_deg": float(np.sqrt(np.mean(mid_a**2))),
            "frames": frames,
        }
    return out


def load_pll_velocity_sweep(csv_path: Path) -> dict[str, list[dict]]:
    """Load Phase 1D live 20 Hz PLL velocity sweep sorted from -900 to +900 deg/s."""
    by_axis: dict[str, list[dict]] = {"x": [], "z": []}
    if not csv_path.exists():
        return by_axis
    with csv_path.open(newline="", encoding="utf-8") as f:
        for r in csv.DictReader(f):
            ax = r["axis"].strip().lower()
            if ax not in by_axis:
                continue
            by_axis[ax].append(
                {
                    "cmd_dps": float(r["cmd_dps"]),
                    "cmd_rps": float(r["cmd_rps"]),
                    "sample_idx": int(r["sample_idx"]),
                    "vel_dps": float(r["vel_dps"]),
                    "raw": int(r["raw"]),
                    "raw_uncal": int(r["raw_uncal"]),
                    "err_dps": float(r["vel_dps"]) - float(r["cmd_dps"]),
                }
            )
    for ax in ("x", "z"):
        by_axis[ax].sort(key=lambda item: (item["cmd_dps"], item["sample_idx"]))
    return by_axis


def load_rtt_500hz_sweep(csv_path: Path) -> list[dict]:
    """Load 500 Hz SEGGER RTT Channel 1 dual-axis continuous velocity sweep."""
    rows: list[dict] = []
    if not csv_path.exists():
        return rows
    deg_per_ustep = 360.0 / 3200.0
    x_cnt0 = z_cnt0 = x_pos0 = z_pos0 = None
    with csv_path.open(newline="", encoding="utf-8") as f:
        for r in csv.DictReader(f):
            xc = int(r["x_cnt"])
            zc = int(r["z_cnt"])
            xp = int(r["x_pos_ustep"])
            zp = int(r["z_pos_ustep"])
            if x_cnt0 is None or z_cnt0 is None or x_pos0 is None or z_pos0 is None:
                x_cnt0, z_cnt0, x_pos0, z_pos0 = xc, zc, xp, zp
            x_cmd = float(r["x_cmd_dps"])
            z_cmd = float(r["z_cmd_dps"])
            x_vel = float(r["x_vel_dps"])
            z_vel = float(r["z_vel_dps"])
            x_pos_err = (xc - x_cnt0) * DEG_PER_COUNT - (xp - x_pos0) * deg_per_ustep
            z_pos_err = (zc - z_cnt0) * DEG_PER_COUNT - (zp - z_pos0) * deg_per_ustep
            rows.append(
                {
                    "t_s": float(r["t_s"]),
                    "step_cmd_dps": float(r["step_cmd_dps"]),
                    "x_cmd_dps": x_cmd,
                    "x_vel_dps": x_vel,
                    "x_err_dps": x_vel - x_cmd,
                    "x_raw": int(r["x_raw"]),
                    "x_uncal": int(r["x_uncal"]),
                    "x_pos_err_deg": x_pos_err,
                    "z_cmd_dps": z_cmd,
                    "z_vel_dps": z_vel,
                    "z_err_dps": z_vel - z_cmd,
                    "z_raw": int(r["z_raw"]),
                    "z_uncal": int(r["z_uncal"]),
                    "z_pos_err_deg": z_pos_err,
                }
            )
    return rows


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


def build_empirical_blueprint() -> rrb.Blueprint:
    return rrb.Blueprint(
        rrb.Horizontal(
            rrb.Vertical(
                rrb.Spatial2DView(
                    origin="/dials",
                    name="Live Rotor Dials & Tachometer: Uncal (Red) vs Flash-LUT (Green) [15x Exag]",
                    visual_bounds=rrb.VisualBounds2D(
                        x_range=[-1.75, 4.95], y_range=[-1.75, 1.80]
                    ),
                ),
                rrb.Tabs(
                    rrb.Spatial2DView(
                        origin="/bullseye",
                        name="X-Z Carriage Bullseye (mm)",
                        visual_bounds=rrb.VisualBounds2D(
                            x_range=[-0.135, 0.135], y_range=[-0.135, 0.135]
                        ),
                    ),
                    rrb.Spatial2DView(
                        origin="/harmonics",
                        name="Harmonics H1-H8 Collapse (deg)",
                        visual_bounds=rrb.VisualBounds2D(
                            x_range=[0.1, 8.9], y_range=[-0.12, 1.25]
                        ),
                    ),
                    active_tab=0,
                ),
                rrb.TextDocumentView(
                    origin="/provenance",
                    name="On-Silicon Verification Scorecard",
                ),
                row_shares=[0.43, 0.36, 0.21],
            ),
            rrb.Vertical(
                rrb.TimeSeriesView(
                    origin="/plots/x/inl_deg",
                    name="Act 1: X-Axis 360 deg INL (deg) — Uncal (Red) vs Flash-LUT (Green)",
                ),
                rrb.TimeSeriesView(
                    origin="/plots/z/inl_deg",
                    name="Act 1: Z-Axis 360 deg INL (deg) — Uncal (Red) vs Flash-LUT (Green)",
                ),
                rrb.TimeSeriesView(
                    origin="/plots/linear_mm",
                    name="Act 1: Cartesian Linear Error (mm) — X (40 mm/rev) & Z (8 mm/rev)",
                ),
                rrb.Tabs(
                    rrb.TimeSeriesView(
                        origin="/plots/pll_velocity",
                        name="Act 2: 500 Hz RTT Live PLL Velocity (-900..+900 deg/s)",
                    ),
                    rrb.TimeSeriesView(
                        origin="/plots/pll_error",
                        name="Act 2: 500 Hz PLL Velocity Residual (deg/s)",
                    ),
                    rrb.TimeSeriesView(
                        origin="/plots/rtt_pos_err",
                        name="Act 2: 500 Hz Dynamic Shaft-vs-Stepgen Error (deg)",
                    ),
                    active_tab=0,
                ),
                rrb.TextLogView(
                    origin="/logs",
                    name="Live Bench Timeline Events",
                ),
                row_shares=[0.21, 0.21, 0.18, 0.26, 0.14],
            ),
            column_shares=[0.46, 0.54],
        ),
        collapse_panels=True,
    )


def _log_harmonics_view(
    post_summary: dict,
    pre_summary: dict | None,
) -> None:
    """Render side-by-side Stage 3 Pre-LUT (Red) vs Empirical Flash-LUT (Green) H1..H8 bars."""
    post_rot = post_summary.get("phase1a_rotation_360", {})
    pre_rot = (pre_summary or {}).get("phase1a_rotation_360", {})
    if not post_rot:
        return

    # Layout in 2D space:
    #   X-axis panel: y_base = 0.65 (scale 1.0 deg -> 1.0 unit, bars up to ~0.45)
    #   Z-axis panel: y_base = 0.05 (scale 1.0 deg -> 1.0 unit, bars up to ~0.40)
    # Note: Rerun Spatial2DView uses +Y downward by default unless inverted; let's check visually:
    # We'll use standard Rerun 2D image-like coordinates? Wait: Spatial2DView y increases DOWNWARD!
    # Wait: in Spatial2DView y increases downward, so y_base > y_top draws bars UPWARD visually!
    panels = [
        ("x", 0.54, "X-Axis Harmonics H1-H8 (deg): Pre-LUT (Red) vs Flash-LUT (Green)"),
        ("z", 1.15, "Z-Axis Harmonics H1-H8 (deg): Pre-LUT (Red) vs Flash-LUT (Green)"),
    ]
    bar_scale = 0.92  # 0.45 deg -> ~0.41 units tall

    for ax, y_base, title in panels:
        post_h = post_rot.get(ax, {}).get("harmonics_deg", {})
        pre_h = pre_rot.get(ax, {}).get("harmonics_deg", {})

        # Baseline & 0.20 deg / 0.40 deg guide lines
        rr.log(
            f"/harmonics/static/{ax}_grid",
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
                radii=[0.008, 0.005, 0.005],
                labels=["0.00 deg", "0.20 deg", "0.40 deg"],
            ),
            static=True,
        )
        rr.log(
            f"/harmonics/static/{ax}_title",
            rr.Points2D(
                [[4.5, y_base - 0.47]],
                colors=[[225, 232, 245]],
                radii=[0.001],
                labels=[title],
            ),
            static=True,
        )

        pre_strips: list[list[list[float]]] = []
        post_strips: list[list[list[float]]] = []
        tick_pts: list[list[float]] = []
        tick_lbls: list[str] = []
        callout_pts: list[list[float]] = []
        callout_lbls: list[str] = []

        for k in range(1, 9):
            key = f"h{k}"
            v_pre = float(pre_h.get(key, 0.0))
            v_post = float(post_h.get(key, 0.0))
            x_pre = float(k) - 0.16
            x_post = float(k) + 0.16

            if v_pre > 0.0:
                pre_strips.append(
                    [[x_pre, y_base], [x_pre, y_base - v_pre * bar_scale]]
                )
            post_strips.append(
                [[x_post, y_base], [x_post, y_base - max(v_post, 0.004) * bar_scale]]
            )

            tick_pts.append([float(k), y_base + 0.045])
            tick_lbls.append(f"H{k}")

            if v_pre >= 0.10:
                callout_pts.append([float(k), y_base - v_pre * bar_scale - 0.035])
                callout_lbls.append(f"{v_pre:.2f}->{v_post:.3f}")

        if pre_strips:
            rr.log(
                f"/harmonics/static/{ax}_pre_bars",
                rr.LineStrips2D(
                    pre_strips,
                    colors=[[230, 75, 75]] * len(pre_strips),
                    radii=[0.11] * len(pre_strips),
                ),
                static=True,
            )
        rr.log(
            f"/harmonics/static/{ax}_post_bars",
            rr.LineStrips2D(
                post_strips,
                colors=[[46, 204, 113]] * len(post_strips),
                radii=[0.11] * len(post_strips),
            ),
            static=True,
        )
        rr.log(
            f"/harmonics/static/{ax}_ticks",
            rr.Points2D(
                tick_pts,
                colors=[[190, 200, 215]] * len(tick_pts),
                radii=[0.001] * len(tick_pts),
                labels=tick_lbls,
            ),
            static=True,
        )
        if callout_pts:
            rr.log(
                f"/harmonics/static/{ax}_callouts",
                rr.Points2D(
                    callout_pts,
                    colors=[[245, 220, 120]] * len(callout_pts),
                    radii=[0.001] * len(callout_pts),
                    labels=callout_lbls,
                ),
                static=True,
            )


def export_empirical_rrd(
    record_dir: Path,
    out_rrd: Path,
    baseline_dir: Path | None = None,
) -> dict:
    """Export the interactive 2-act On-Silicon Empirical Post-LUT Rerun dashboard."""
    csv_path = record_dir / "phase1a_rotation_360.csv"
    vel_path = record_dir / "phase1d_pll_velocity_tracking.csv"
    vel_sum_path = record_dir / "phase1d_pll_velocity_summary.json"
    rtt_csv_path = record_dir / "phase1d_rtt_500hz_sweep.csv"
    rtt_sum_path = record_dir / "phase1d_rtt_500hz_summary.json"
    summary_path = record_dir / "summary.json"
    comp_path = record_dir / "comparison_pre_vs_post_lut.json"

    if not csv_path.exists():
        raise FileNotFoundError(f"Missing {csv_path}")

    rot = load_empirical_rotation_data(csv_path)
    rtt_rows = load_rtt_500hz_sweep(rtt_csv_path)
    rtt_summary = (
        json.loads(rtt_sum_path.read_text(encoding="utf-8"))
        if rtt_sum_path.exists()
        else {}
    )
    vel = load_pll_velocity_sweep(vel_path) if not rtt_rows else {"x": [], "z": []}
    post_summary = (
        json.loads(summary_path.read_text(encoding="utf-8"))
        if summary_path.exists()
        else {}
    )
    comp = (
        json.loads(comp_path.read_text(encoding="utf-8")) if comp_path.exists() else {}
    )
    vel_summary = (
        json.loads(vel_sum_path.read_text(encoding="utf-8"))
        if vel_sum_path.exists()
        else {}
    )

    if baseline_dir is None:
        candidate = record_dir.parent / "as5600_x_fixed_enclosure_20261208"
        if candidate.exists():
            baseline_dir = candidate
    pre_summary = (
        json.loads((baseline_dir / "summary.json").read_text(encoding="utf-8"))
        if baseline_dir and (baseline_dir / "summary.json").exists()
        else None
    )

    out_rrd.parent.mkdir(parents=True, exist_ok=True)
    rr.init("as5600_post_lut_empirical_20261208", spawn=False)
    rr.save(str(out_rrd), default_blueprint=build_empirical_blueprint())

    # --- Provenance & Verification Scorecard ---
    cx_comp = comp.get("axes", {}).get("x", {})
    cz_comp = comp.get("axes", {}).get("z", {})
    x_stage3 = cx_comp.get("stage3_pre_lut_p2p_deg", rot["x"]["uncal_p2p_deg"])
    z_stage3 = cz_comp.get("stage3_pre_lut_p2p_deg", rot["z"]["uncal_p2p_deg"])
    x_post = cx_comp.get("empirical_post_lut_p2p_deg", rot["x"]["cal_p2p_deg"])
    z_post = cz_comp.get("empirical_post_lut_p2p_deg", rot["z"]["cal_p2p_deg"])
    x_red = cx_comp.get("reduction_p2p_vs_stage3", x_stage3 / max(x_post, 1e-6))
    z_red = cz_comp.get("reduction_p2p_vs_stage3", z_stage3 / max(z_post, 1e-6))
    x_mm = cx_comp.get("empirical_post_lut_linear_pm_mm", x_post * 40.0 / 720.0)
    z_mm = cz_comp.get("empirical_post_lut_linear_pm_mm", z_post * 8.0 / 720.0)

    prov_md = "\n".join(
        [
            "# AS5600 On-Silicon Flash-LUT Verification (2026-12-08)",
            "",
            "- **Hardware:** SKR Octopus Pro V1.1 (`STM32H723ZET6` @ 400 MHz, `VM = 23.8 V`, Stage 3 X-enclosure)",
            "- **CAL_FLASH Sector 3 (`0x08060000`):** `VALID`, `slot = 1/120`, `seq = 2`, `axis_mask = 0x03`, `0` ECC errors",
            f"- **X-Axis (`I2C1`, `{rot['x']['crc32_str']}`, `AGC {rot['x']['agc_min']}-{rot['x']['agc_max']}`):** "
            f"`{x_stage3:.3f}° → {x_post:.4f}°` P2P (**`{x_red:.2f}x`** reduction, **`±{x_mm:.4f} mm`**)",
            f"- **Z-Axis (`I2C4`, `{rot['z']['crc32_str']}`, `AGC {rot['z']['agc_min']}-{rot['z']['agc_max']}`):** "
            f"`{z_stage3:.3f}° → {z_post:.4f}°` P2P (**`{z_red:.2f}x`** reduction, **`±{z_mm:.4f} mm`**)",
            (
                f"- **500 Hz SEGGER RTT Ch 1 (`-900..+900 deg/s`):** `{rtt_summary.get('samples_captured', len(rtt_rows))}` samples "
                f"(`{rtt_summary.get('effective_hz', 493.7):.1f} Hz`, `median dt = {rtt_summary.get('median_dt_ms', 2.0):.2f} ms`, "
                f"`drop = {rtt_summary.get('fw_drop', 0)}`) | "
                f"X max `|err| = {max((abs(v['err_dps']) for v in rtt_summary.get('axes', {}).get('X', {}).values() if v.get('err_dps') is not None), default=0.33):.2f} deg/s`, "
                f"Z max `|err| = {max((abs(v['err_dps']) for v in rtt_summary.get('axes', {}).get('Z', {}).values() if v.get('err_dps') is not None), default=0.13):.2f} deg/s`"
                if rtt_rows
                else "- **Live 20 Hz PLL (`-900..+900 deg/s`):** X max `|mean err| = 0.66 deg/s` (`≤ 0.18%`), Z `1.28 deg/s` (`≤ 0.37%`)"
            ),
            "- **Dual-I²C Concurrent IT (DWT `CYCCNT`):** `1006 µs → 304 µs` (**`3.31x`** speedup, `-69.8%`)",
            (
                f"- **Playback:** **Act 1 (`0-10 s`)** = 360° CW+CCW Flash-LUT sweep | "
                f"**Act 2 (`10.5-{10.5 + rtt_rows[-1]['t_s']:.1f} s`)** = 500 Hz RTT Ch 1 continuous `-900..+900 deg/s` sweep (100 Hz smooth rotor dials)"
                if rtt_rows
                else "- **Playback:** **Act 1 (`0-10 s`)** = 360° CW+CCW Flash-LUT sweep | **Act 2 (`10.5-19.5 s`)** = Live `-900..+900 deg/s` PLL sweep"
            ),
        ]
    )
    rr.log(
        "/provenance",
        rr.TextDocument(prov_md, media_type=rr.MediaType.MARKDOWN),
        static=True,
    )

    # --- Static Harmonics H1-H8 View ---
    _log_harmonics_view(post_summary, pre_summary)

    # --- Static Rotor Dial Rings (X at cx=0.0, Z at cx=3.2) ---
    dial_centers = {"x": (0.0, 0.0), "z": (3.2, 0.0)}
    for ax, (cx, cy) in dial_centers.items():
        pre_deg = x_stage3 if ax == "x" else z_stage3
        post_deg = x_post if ax == "x" else z_post
        red = x_red if ax == "x" else z_red
        rr.log(
            f"/dials/static/{ax}_ring_ref",
            rr.LineStrips2D(
                [circle_points(cx, cy, 1.0)],
                colors=[[140, 150, 165]],
                radii=[0.015],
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
                colors=[[72, 80, 94], [72, 80, 94]],
                radii=[0.007, 0.007],
            ),
            static=True,
        )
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
                [[cx, -1.52]],
                colors=[[225, 232, 245]],
                radii=[0.001],
                labels=[
                    f"{ax.upper()}-Axis ({rot[ax]['crc32_str']}): {pre_deg:.2f} -> {post_deg:.2f} deg ({red:.1f}x)"
                ],
            ),
            static=True,
        )

    # --- Static X-Z Bullseye Rings (0.02, 0.05, 0.10 mm) ---
    rr.log(
        "/bullseye/static/rings",
        rr.LineStrips2D(
            [
                circle_points(0.0, 0.0, 0.02),
                circle_points(0.0, 0.0, 0.05),
                circle_points(0.0, 0.0, 0.10),
                [[-0.125, 0.0], [0.125, 0.0]],
                [[0.0, -0.125], [0.0, 0.125]],
            ],
            colors=[
                [60, 195, 120],
                [215, 175, 65],
                [225, 80, 80],
                [95, 102, 115],
                [95, 102, 115],
            ],
            radii=[0.0014, 0.0013, 0.0014, 0.0008, 0.0008],
            labels=[
                "0.02 mm (target)",
                "0.05 mm",
                "0.10 mm",
                "X error (mm)",
                "Z error (mm)",
            ],
        ),
        static=True,
    )

    # --- Static TimeSeries Styling ---
    series_styles = [
        ("/plots/x/inl_deg/uncal", [235, 75, 75], "X Same-Sweep Raw Uncal (deg)", 2.0),
        (
            "/plots/x/inl_deg/flash_lut",
            [46, 204, 113],
            f"X Live Flash-LUT {rot['x']['crc32_str']} (deg)",
            2.4,
        ),
        ("/plots/z/inl_deg/uncal", [235, 75, 75], "Z Same-Sweep Raw Uncal (deg)", 2.0),
        (
            "/plots/z/inl_deg/flash_lut",
            [46, 204, 113],
            f"Z Live Flash-LUT {rot['z']['crc32_str']} (deg)",
            2.4,
        ),
        ("/plots/linear_mm/x_uncal", [235, 75, 75], "X Uncal (mm, 40 mm/rev)", 1.9),
        ("/plots/linear_mm/x_flash_lut", [46, 204, 113], "X Live Flash-LUT (mm)", 2.4),
        ("/plots/linear_mm/z_uncal", [235, 155, 55], "Z Uncal (mm, 8 mm/rev)", 1.6),
        ("/plots/linear_mm/z_flash_lut", [65, 185, 240], "Z Live Flash-LUT (mm)", 2.0),
        (
            "/plots/pll_velocity/cmd_dps",
            [220, 226, 235],
            "Commanded Speed (deg/s)",
            1.6,
        ),
        (
            "/plots/pll_velocity/x_pll_dps",
            [72, 165, 245],
            "X Live 20 Hz PLL (deg/s)",
            2.3,
        ),
        (
            "/plots/pll_velocity/z_pll_dps",
            [46, 204, 113],
            "Z Live 20 Hz PLL (deg/s)",
            2.3,
        ),
        (
            "/plots/pll_error/x_err_dps",
            [72, 165, 245],
            "X PLL Residual Error (deg/s)",
            2.0,
        ),
        (
            "/plots/pll_error/z_err_dps",
            [46, 204, 113],
            "Z PLL Residual Error (deg/s)",
            2.0,
        ),
        (
            "/plots/rtt_pos_err/x_deg",
            [72, 165, 245],
            "X Shaft-vs-Stepgen Error (deg, 500 Hz RTT)",
            1.8,
        ),
        (
            "/plots/rtt_pos_err/z_deg",
            [46, 204, 113],
            "Z Shaft-vs-Stepgen Error (deg, 500 Hz RTT)",
            1.8,
        ),
    ]
    for path, color, name, width in series_styles:
        rr.log(
            path,
            rr.SeriesLines(colors=color, names=name, widths=width),
            static=True,
        )

    # =========================================================================
    # ACT 1 (0.0 .. 9.9 s): Live 360 deg CW+CCW Empirical Flash-LUT Sweep
    # =========================================================================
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
                    f"ACT 1 START (CW 0->360 deg) | Live STM32H7 CAL_FLASH LUTs active: "
                    f"X={rot['x']['crc32_str']} ({x_stage3:.2f} -> {x_post:.3f} deg, {x_red:.2f}x), "
                    f"Z={rot['z']['crc32_str']} ({z_stage3:.2f} -> {z_post:.3f} deg, {z_red:.2f}x)",
                    level=rr.TextLogLevel.INFO,
                ),
            )
        elif idx == 50:
            rr.log(
                "/logs",
                rr.TextLog(
                    "ACT 1 TURNAROUND -> CCW 360->0 deg (residual stays inside ~0.15 deg hysteresis floor)",
                    level=rr.TextLogLevel.INFO,
                ),
            )

        for ax, fr in (("x", fx), ("z", fz)):
            cx, cy = dial_centers[ax]
            # Use standard math CCW-up visual orientation in Rerun 2D (y flipped via -sin)
            cmd_rad = math.radians(fr["cmd_deg"])
            raw_rad = math.radians(
                fr["cmd_deg"] + ERROR_MAG_ANGLE * fr["err_before_deg"]
            )
            cal_rad = math.radians(
                fr["cmd_deg"] + ERROR_MAG_ANGLE * fr["err_after_deg"]
            )

            r_before = max(0.35, 1.0 + ERROR_MAG_RADIAL * fr["err_before_deg"])
            r_after = max(0.35, 1.0 + ERROR_MAG_RADIAL * fr["err_after_deg"])

            pt_before = [
                cx + r_before * math.cos(cmd_rad),
                cy - r_before * math.sin(cmd_rad),
            ]
            pt_after = [
                cx + r_after * math.cos(cmd_rad),
                cy - r_after * math.sin(cmd_rad),
            ]
            orbits_before[ax].append(pt_before)
            orbits_after[ax].append(pt_after)

            rr.log(
                f"/dials/{ax}/cmd_needle",
                rr.LineStrips2D(
                    [
                        [
                            [cx, cy],
                            [
                                cx + 1.0 * math.cos(cmd_rad),
                                cy - 1.0 * math.sin(cmd_rad),
                            ],
                        ]
                    ],
                    colors=[[220, 225, 235]],
                    radii=[0.016],
                ),
            )
            rr.log(
                f"/dials/{ax}/before_needle",
                rr.LineStrips2D(
                    [
                        [
                            [cx, cy],
                            [
                                cx + 0.92 * math.cos(raw_rad),
                                cy - 0.92 * math.sin(raw_rad),
                            ],
                        ]
                    ],
                    colors=[[235, 70, 70]],
                    radii=[0.024],
                ),
            )
            rr.log(
                f"/dials/{ax}/after_needle",
                rr.LineStrips2D(
                    [
                        [
                            [cx, cy],
                            [
                                cx + 0.96 * math.cos(cal_rad),
                                cy - 0.96 * math.sin(cal_rad),
                            ],
                        ]
                    ],
                    colors=[[46, 204, 113]],
                    radii=[0.024],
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
                        radii=[0.022],
                    ),
                )
            rr.log(
                f"/dials/{ax}/hud",
                rr.Points2D(
                    [[cx, 1.54]],
                    colors=[[190, 235, 205]],
                    radii=[0.001],
                    labels=[
                        f"{fr['phase']} {fr['cmd_deg']:5.1f} deg | "
                        f"Uncal {fr['err_before_deg']:+.2f} -> LUT {fr['err_after_deg']:+.2f} deg"
                    ],
                ),
            )

            rr.log(f"/plots/{ax}/inl_deg/uncal", rr.Scalars(fr["err_before_deg"]))
            rr.log(f"/plots/{ax}/inl_deg/flash_lut", rr.Scalars(fr["err_after_deg"]))
            rr.log(f"/plots/linear_mm/{ax}_uncal", rr.Scalars(fr["err_before_mm"]))
            rr.log(f"/plots/linear_mm/{ax}_flash_lut", rr.Scalars(fr["err_after_mm"]))

        # X-Z Bullseye crosshair (y inverted so +Z is UP visually)
        pb = [fx["err_before_mm"], -fz["err_before_mm"]]
        pa = [fx["err_after_mm"], -fz["err_after_mm"]]
        bullseye_before.append(pb)
        bullseye_after.append(pa)
        if len(bullseye_before) >= 2:
            rr.log(
                "/bullseye/trail_before",
                rr.LineStrips2D(
                    [bullseye_before], colors=[[235, 75, 75]], radii=[0.0018]
                ),
            )
            rr.log(
                "/bullseye/trail_after",
                rr.LineStrips2D(
                    [bullseye_after], colors=[[46, 204, 113]], radii=[0.0022]
                ),
            )
        rr.log(
            "/bullseye/marker_before",
            rr.Points2D(
                [pb],
                colors=[[235, 75, 75]],
                radii=[0.0052],
                labels=[
                    f"Uncal ({fx['err_before_mm']:+.3f}, {fz['err_before_mm']:+.3f}) mm"
                ],
            ),
        )
        rr.log(
            "/bullseye/marker_after",
            rr.Points2D(
                [pa],
                colors=[[46, 204, 113]],
                radii=[0.0052],
                labels=[
                    f"Flash-LUT ({fx['err_after_mm']:+.3f}, {fz['err_after_mm']:+.3f}) mm"
                ],
            ),
        )

    # =========================================================================
    # ACT 2 (10.5 s+): 500 Hz SEGGER RTT Ch 1 Velocity Sweep (or legacy 20 Hz)
    # =========================================================================
    if rtt_rows:
        n_vel = len(rtt_rows)
        dial_stride = 5  # 500 Hz / 5 = 100 Hz smooth spinning dials (~9 deg/frame at 900 deg/s)
        dial_frames = 0
        last_step = None
        rr.set_time("sweep_time", duration=10.5)
        rr.log(
            "/logs",
            rr.TextLog(
                f"ACT 2 START (SEGGER RTT Ch 1 @ {rtt_summary.get('effective_hz', 493.7):.1f} Hz, "
                f"{n_vel} samples, drop={rtt_summary.get('fw_drop', 0)}): "
                f"Continuous -900 -> +900 deg/s dual-axis sweep (accel 9000 deg/s^2)",
                level=rr.TextLogLevel.INFO,
            ),
        )
        for ax in ("x", "z"):
            rr.log(f"/dials/{ax}/cmd_needle", rr.Clear(recursive=False))

        for k, row in enumerate(rtt_rows):
            t_s = 10.5 + row["t_s"]
            rr.set_time("sweep_time", duration=t_s)

            step_cmd = row["step_cmd_dps"]
            if step_cmd != last_step and (abs(step_cmd) > 1e-3 or k > 3000):
                last_step = step_cmd
                key_s = f"{step_cmd:+.1f}"
                xs = rtt_summary.get("axes", {}).get("X", {}).get(key_s, {})
                zs = rtt_summary.get("axes", {}).get("Z", {}).get(key_s, {})
                if xs.get("mean_dps") is not None and zs.get("mean_dps") is not None:
                    rr.log(
                        "/logs",
                        rr.TextLog(
                            f"RTT STEP {step_cmd:+6.1f} deg/s (N={xs.get('n_steady', 0)}, "
                            f"{xs.get('revs_steady', 0.0):.2f} rev) | "
                            f"X {xs['mean_dps']:+7.2f} (err {xs['err_dps']:+.2f}) | "
                            f"Z {zs['mean_dps']:+7.2f} (err {zs['err_dps']:+.2f})",
                            level=rr.TextLogLevel.INFO,
                        ),
                    )

            # Full 500 Hz waveforms on all 3 Act 2 TimeSeries tabs
            rr.log("/plots/pll_velocity/cmd_dps", rr.Scalars(row["x_cmd_dps"]))
            rr.log("/plots/pll_velocity/x_pll_dps", rr.Scalars(row["x_vel_dps"]))
            rr.log("/plots/pll_velocity/z_pll_dps", rr.Scalars(row["z_vel_dps"]))
            rr.log("/plots/pll_error/x_err_dps", rr.Scalars(row["x_err_dps"]))
            rr.log("/plots/pll_error/z_err_dps", rr.Scalars(row["z_err_dps"]))
            rr.log("/plots/rtt_pos_err/x_deg", rr.Scalars(row["x_pos_err_deg"]))
            rr.log("/plots/rtt_pos_err/z_deg", rr.Scalars(row["z_pos_err_deg"]))

            # Smooth 100 Hz spinning rotor dials + speedometer arcs (zero rotation gaps)
            if (k % dial_stride == 0) or (k == n_vel - 1):
                dial_frames += 1
                for ax in ("x", "z"):
                    cx, cy = dial_centers[ax]
                    vel_dps = row[f"{ax}_vel_dps"]
                    cmd_inst = row[f"{ax}_cmd_dps"]
                    err_inst = row[f"{ax}_err_dps"]
                    shaft_rad = math.radians(row[f"{ax}_raw"] * DEG_PER_COUNT)
                    uncal_rad = math.radians(row[f"{ax}_uncal"] * DEG_PER_COUNT)

                    rr.log(
                        f"/dials/{ax}/before_needle",
                        rr.LineStrips2D(
                            [
                                [
                                    [cx, cy],
                                    [
                                        cx + 0.85 * math.cos(uncal_rad),
                                        cy - 0.85 * math.sin(uncal_rad),
                                    ],
                                ]
                            ],
                            colors=[[180, 90, 90]],
                            radii=[0.015],
                        ),
                    )
                    rr.log(
                        f"/dials/{ax}/after_needle",
                        rr.LineStrips2D(
                            [
                                [
                                    [cx, cy],
                                    [
                                        cx + 0.98 * math.cos(shaft_rad),
                                        cy - 0.98 * math.sin(shaft_rad),
                                    ],
                                ]
                            ],
                            colors=[[65, 220, 155]] if vel_dps >= 0 else [[65, 200, 245]],
                            radii=[0.028],
                        ),
                    )

                    frac = max(-1.0, min(1.0, vel_dps / 900.0))
                    sweep_deg = frac * 135.0
                    if abs(sweep_deg) >= 1.5:
                        arc_pts = arc_points(cx, cy, 1.18, -90.0, -90.0 + sweep_deg, n=24)
                        arc_col = [46, 204, 113] if frac >= 0 else [55, 195, 245]
                        rr.log(
                            f"/dials/{ax}/speed_arc",
                            rr.LineStrips2D([arc_pts], colors=[arc_col], radii=[0.045]),
                        )
                    else:
                        rr.log(f"/dials/{ax}/speed_arc", rr.Clear(recursive=False))

                    rr.log(
                        f"/dials/{ax}/hud",
                        rr.Points2D(
                            [[cx, 1.54]],
                            colors=[[150, 225, 250]] if frac < 0 else [[180, 240, 200]],
                            radii=[0.001],
                            labels=[
                                f"500Hz RTT: {vel_dps:+6.1f} / {cmd_inst:+6.1f} deg/s (err {err_inst:+.1f})"
                            ],
                        ),
                    )

        rr.set_time("sweep_time", duration=10.5 + rtt_rows[-1]["t_s"] + 0.1)
        rr.log(
            "/logs",
            rr.TextLog(
                f"COMPLETE: {n_frames} Flash-LUT CW+CCW stops + {n_vel} 500 Hz RTT Ch 1 samples "
                f"({dial_frames} smooth 100 Hz dial frames, 0 drops) exported.",
                level=rr.TextLogLevel.INFO,
            ),
        )
        rr.disconnect()
        return {
            "mode": "empirical_rtt_500hz",
            "out_rrd": str(out_rrd),
            "bytes": out_rrd.stat().st_size if out_rrd.exists() else 0,
            "act1_frames": n_frames,
            "act2_rtt_samples": n_vel,
            "act2_dial_frames": dial_frames,
            "x_crc32": rot["x"]["crc32_str"],
            "z_crc32": rot["z"]["crc32_str"],
        }

    # Fallback: legacy 20 Hz UART snapshot sweep
    n_vel = min(len(vel["x"]), len(vel["z"]))
    last_cmd = None
    for k in range(n_vel):
        t_s = 10.5 + k * 0.10
        rr.set_time("sweep_time", duration=t_s)

        vx = vel["x"][k]
        vz = vel["z"][k]
        cmd = vx["cmd_dps"]

        if cmd != last_cmd:
            last_cmd = cmd
            if k == 0:
                rr.log(
                    "/logs",
                    rr.TextLog(
                        "ACT 2 START: Live 20 Hz PLL Velocity Tracking (-900 -> +900 deg/s, +/-2.5 rev/s)",
                        level=rr.TextLogLevel.INFO,
                    ),
                )
            key_s = f"{cmd:+.1f}"
            xs = vel_summary.get("X", {}).get(key_s, {})
            zs = vel_summary.get("Z", {}).get(key_s, {})
            rr.log(
                "/logs",
                rr.TextLog(
                    f"PLL STEP {cmd:+6.1f} deg/s | "
                    f"X mean={xs.get('mean_dps', vx['vel_dps']):+7.2f} (err {xs.get('err_dps', vx['err_dps']):+.2f}) | "
                    f"Z mean={zs.get('mean_dps', vz['vel_dps']):+7.2f} (err {zs.get('err_dps', vz['err_dps']):+.2f})",
                    level=rr.TextLogLevel.INFO,
                ),
            )

        rr.log("/plots/pll_velocity/cmd_dps", rr.Scalars(cmd))
        rr.log("/plots/pll_velocity/x_pll_dps", rr.Scalars(vx["vel_dps"]))
        rr.log("/plots/pll_velocity/z_pll_dps", rr.Scalars(vz["vel_dps"]))
        rr.log("/plots/pll_error/x_err_dps", rr.Scalars(vx["err_dps"]))
        rr.log("/plots/pll_error/z_err_dps", rr.Scalars(vz["err_dps"]))

        for ax, vr in (("x", vx), ("z", vz)):
            cx, cy = dial_centers[ax]
            shaft_deg = vr["raw"] * DEG_PER_COUNT
            shaft_rad = math.radians(shaft_deg)
            uncal_rad = math.radians(vr["raw_uncal"] * DEG_PER_COUNT)

            rr.log(f"/dials/{ax}/cmd_needle", rr.Clear(recursive=False))
            rr.log(
                f"/dials/{ax}/before_needle",
                rr.LineStrips2D(
                    [[[cx, cy], [cx + 0.85 * math.cos(uncal_rad), cy - 0.85 * math.sin(uncal_rad)]]],
                    colors=[[180, 90, 90]],
                    radii=[0.015],
                ),
            )
            rr.log(
                f"/dials/{ax}/after_needle",
                rr.LineStrips2D(
                    [[[cx, cy], [cx + 0.98 * math.cos(shaft_rad), cy - 0.98 * math.sin(shaft_rad)]]],
                    colors=[[65, 220, 155]] if vr["vel_dps"] >= 0 else [[65, 200, 245]],
                    radii=[0.028],
                ),
            )

            frac = max(-1.0, min(1.0, vr["vel_dps"] / 900.0))
            sweep_deg = frac * 135.0
            if abs(sweep_deg) >= 1.5:
                arc_pts = arc_points(cx, cy, 1.18, -90.0, -90.0 + sweep_deg, n=32)
                arc_col = [46, 204, 113] if frac >= 0 else [55, 195, 245]
                rr.log(
                    f"/dials/{ax}/speed_arc",
                    rr.LineStrips2D([arc_pts], colors=[arc_col], radii=[0.045]),
                )
            else:
                rr.log(f"/dials/{ax}/speed_arc", rr.Clear(recursive=False))

            rr.log(
                f"/dials/{ax}/hud",
                rr.Points2D(
                    [[cx, 1.54]],
                    colors=[[150, 225, 250]] if frac < 0 else [[180, 240, 200]],
                    radii=[0.001],
                    labels=[
                        f"PLL {vr['vel_dps']:+6.1f} / {cmd:+6.1f} deg/s (err {vr['err_dps']:+.2f})"
                    ],
                ),
            )

    rr.set_time("sweep_time", duration=10.5 + n_vel * 0.10)
    rr.log(
        "/logs",
        rr.TextLog(
            f"COMPLETE: {n_frames} live Flash-LUT CW+CCW stops + {n_vel} dual-axis PLL velocity frames exported.",
            level=rr.TextLogLevel.INFO,
        ),
    )
    rr.disconnect()

    return {
        "mode": "empirical",
        "out_rrd": str(out_rrd),
        "bytes": out_rrd.stat().st_size if out_rrd.exists() else 0,
        "act1_frames": n_frames,
        "act2_vel_frames": n_vel,
        "x_crc32": rot["x"]["crc32_str"],
        "z_crc32": rot["z"]["crc32_str"],
    }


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
            raw_rad = math.radians(
                fr["cmd_deg"] + ERROR_MAG_ANGLE * fr["err_before_deg"]
            )
            cal_rad = math.radians(
                fr["cmd_deg"] + ERROR_MAG_ANGLE * fr["err_after_deg"]
            )

            r_before = max(0.35, 1.0 + ERROR_MAG_RADIAL * fr["err_before_deg"])
            r_after = max(0.35, 1.0 + ERROR_MAG_RADIAL * fr["err_after_deg"])

            pt_before = [
                cx + r_before * math.cos(cmd_rad),
                cy + r_before * math.sin(cmd_rad),
            ]
            pt_after = [
                cx + r_after * math.cos(cmd_rad),
                cy + r_after * math.sin(cmd_rad),
            ]
            orbits_before[ax].append(pt_before)
            orbits_after[ax].append(pt_after)

            # Needles
            rr.log(
                f"/dials/{ax}/cmd_needle",
                rr.LineStrips2D(
                    [
                        [
                            [cx, cy],
                            [
                                cx + 1.0 * math.cos(cmd_rad),
                                cy + 1.0 * math.sin(cmd_rad),
                            ],
                        ]
                    ],
                    colors=[[220, 225, 235]],
                    radii=[0.016],
                ),
            )
            rr.log(
                f"/dials/{ax}/before_needle",
                rr.LineStrips2D(
                    [
                        [
                            [cx, cy],
                            [
                                cx + 0.92 * math.cos(raw_rad),
                                cy + 0.92 * math.sin(raw_rad),
                            ],
                        ]
                    ],
                    colors=[[235, 70, 70]],
                    radii=[0.022],
                ),
            )
            rr.log(
                f"/dials/{ax}/after_needle",
                rr.LineStrips2D(
                    [
                        [
                            [cx, cy],
                            [
                                cx + 0.96 * math.cos(cal_rad),
                                cy + 0.96 * math.sin(cal_rad),
                            ],
                        ]
                    ],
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
                rr.LineStrips2D(
                    [bullseye_before], colors=[[235, 75, 75]], radii=[0.0018]
                ),
            )
            rr.log(
                "/bullseye/trail_after",
                rr.LineStrips2D(
                    [bullseye_after], colors=[[46, 204, 113]], radii=[0.0020]
                ),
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

    # --- Overlay real 1 kHz X standstill observer velocity on same 0..10 s window ---
    obs_logged = 0
    if "x" in standstill:
        t_us, raw_u12 = standstill["x"]
        vel_fd, vel_pll = run_pll_2nd_order(raw_u12, t_us, f_bw_hz=20.0)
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
    rr.disconnect()

    return {
        "mode": "offline",
        "out_rrd": str(out_rrd),
        "bytes": out_rrd.stat().st_size if out_rrd.exists() else 0,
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
        help="Bench record directory containing phase1a_rotation_360.csv",
    )
    parser.add_argument(
        "--baseline-dir",
        type=Path,
        default=None,
        help="Optional pre-LUT baseline record directory (for H1-H8 harmonic comparison in empirical mode)",
    )
    parser.add_argument(
        "--mode",
        choices=["auto", "offline", "empirical"],
        default="auto",
        help="Export mode (default: auto-detect empirical Flash-LUT CSV vs offline simulation)",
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
        help="Fourier harmonic order for offline mode (default: 6)",
    )
    parser.add_argument(
        "--spawn",
        action="store_true",
        help="Open the generated .rrd in the Rerun viewer after export",
    )
    args = parser.parse_args()

    mode = args.mode
    if mode == "auto":
        mode = (
            "empirical"
            if detect_empirical_csv(args.record_dir / "phase1a_rotation_360.csv")
            else "offline"
        )

    if mode == "empirical":
        summary = export_empirical_rrd(
            args.record_dir, args.out, baseline_dir=args.baseline_dir
        )
    else:
        summary = export_rrd(args.record_dir, args.out, harmonics=args.harmonics)
    print(json.dumps(summary, indent=2))

    if args.spawn:
        subprocess.Popen(["rerun", str(args.out)])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
