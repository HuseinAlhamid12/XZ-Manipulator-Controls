#!/usr/bin/env python3
"""Generate publication-quality 4-panel figure from the 500 Hz SEGGER RTT Channel 1 sweep."""

from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument(
        "--record-dir",
        type=Path,
        default=Path("docs/testing/records/as5600_post_lut_verified_20261208"),
    )
    args = ap.parse_args()

    rec: Path = args.record_dir
    csv_path = rec / "phase1d_rtt_500hz_sweep.csv"
    sum_path = rec / "phase1d_rtt_500hz_summary.json"
    out_png = rec / "fig6_rtt_500hz_dynamic_sweep.png"

    summary = json.loads(sum_path.read_text(encoding="utf-8"))
    with csv_path.open(newline="", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))

    t_s = np.array([float(r["t_s"]) for r in rows])
    x_cmd = np.array([float(r["x_cmd_dps"]) for r in rows])
    x_vel = np.array([float(r["x_vel_dps"]) for r in rows])
    z_vel = np.array([float(r["z_vel_dps"]) for r in rows])
    z_raw = np.array([int(r["z_raw"]) for r in rows])
    x_cnt = np.array([int(r["x_cnt"]) for r in rows])
    z_cnt = np.array([int(r["z_cnt"]) for r in rows])
    x_pos = np.array([int(r["x_pos_ustep"]) for r in rows])
    z_pos = np.array([int(r["z_pos_ustep"]) for r in rows])

    deg_per_cnt = 360.0 / 4096.0
    deg_per_ustep = 360.0 / 3200.0

    # Light publication theme matching repo MATLAB/Python polished aesthetic
    plt.rcParams.update(
        {
            "figure.facecolor": "#FFFFFF",
            "axes.facecolor": "#FAFBFD",
            "axes.edgecolor": "#CBD5E1",
            "axes.grid": True,
            "grid.color": "#E2E8F0",
            "grid.linewidth": 0.7,
            "font.family": "DejaVu Sans",
            "font.size": 9.5,
            "axes.titlesize": 10.8,
            "axes.titleweight": "bold",
            "axes.labelsize": 9.5,
            "legend.framealpha": 0.94,
            "legend.edgecolor": "#CBD5E1",
        }
    )

    fig = plt.figure(figsize=(14.5, 9.2), dpi=200)
    gs = fig.add_gridspec(
        2, 2, hspace=0.34, wspace=0.25, left=0.065, right=0.965, top=0.885, bottom=0.075
    )

    # -------------------------------------------------------------------------
    # Panel A: Full 22.9 s 500 Hz RTT Ch 1 continuous velocity staircase
    # -------------------------------------------------------------------------
    ax_a = fig.add_subplot(gs[0, 0])
    ax_a.plot(
        t_s,
        x_cmd,
        color="#334155",
        lw=1.2,
        ls="--",
        label="Stepgen Cmd (dθ/dt)",
        zorder=4,
    )
    ax_a.plot(
        t_s,
        x_vel,
        color="#2563EB",
        lw=1.1,
        alpha=0.88,
        label="X-Axis 20 Hz PLL (I2C1)",
        zorder=3,
    )
    ax_a.plot(
        t_s,
        z_vel,
        color="#059669",
        lw=1.1,
        alpha=0.92,
        label="Z-Axis 20 Hz PLL (I2C4)",
        zorder=3,
    )
    ax_a.set_title(
        "A. Full 22.9 s Continuous 500 Hz RTT Ch 1 Velocity Sweep (-900..+900 deg/s)"
    )
    ax_a.set_xlabel("Hardware DWT Time (s)")
    ax_a.set_ylabel("Angular Velocity (deg/s)")
    ax_a.set_ylim(-1060, 1080)
    ax_a.set_yticks([-900, -540, -360, -180, 0, 180, 360, 540, 900])
    ax_a.legend(loc="upper left", fontsize=8.5)
    ax_a.text(
        0.985,
        0.04,
        f"N = {summary['samples_captured']:,} samples | {summary['effective_hz']:.1f} Hz\n"
        f"median dt = {summary['median_dt_ms']:.2f} ms | drops = {summary['fw_drop']}",
        transform=ax_a.transAxes,
        ha="right",
        va="bottom",
        fontsize=8.3,
        bbox={
            "boxstyle": "round,pad=0.35",
            "facecolor": "#FFFFFF",
            "edgecolor": "#94A3B8",
        },
    )

    # -------------------------------------------------------------------------
    # Panel B: Zoomed +900 deg/s (+2.5 rev/s) transient + continuous 360° sawtooth
    # -------------------------------------------------------------------------
    # Locate the +900 deg/s pulse cleanly
    hi_idx = np.where(x_cmd > 800.0)[0]
    t_lo = max(0.0, t_s[hi_idx[0]] - 0.18)
    t_hi = min(t_s[-1], t_s[hi_idx[-1]] + 0.25)
    m = (t_s >= t_lo) & (t_s <= t_hi)
    tz = t_s[m] - t_lo

    ax_b = fig.add_subplot(gs[0, 1])
    ax_b.plot(
        tz,
        x_cmd[m],
        color="#334155",
        lw=1.3,
        ls="--",
        label="Stepgen Cmd (+900 deg/s)",
        zorder=4,
    )
    ax_b.plot(
        tz,
        x_vel[m],
        color="#2563EB",
        lw=1.2,
        alpha=0.88,
        label="X PLL (deg/s)",
        zorder=3,
    )
    ax_b.plot(
        tz,
        z_vel[m],
        color="#059669",
        lw=1.3,
        alpha=0.92,
        label="Z PLL (deg/s)",
        zorder=3,
    )
    ax_b.set_title(
        "B. Zoomed +900 deg/s (+150 RPM) Ramp & 360° Shaft Sawtooth"
    )
    ax_b.set_xlabel("Window Elapsed Time (s)")
    ax_b.set_ylabel("Angular Velocity (deg/s)", color="#0F172A")
    ax_b.set_ylim(-80, 1080)

    # Secondary axis: Z continuous wrapped angle (0..360 deg), insert NaN on wrap for clean sawtooth
    ax_b2 = ax_b.twinx()
    z_ang = z_raw[m] * deg_per_cnt
    z_ang_plot = z_ang.astype(float).copy()
    wraps = np.where(np.abs(np.diff(z_ang_plot)) > 180.0)[0]
    for w_i in wraps:
        z_ang_plot[w_i] = np.nan
    ax_b2.plot(
        tz,
        z_ang_plot,
        color="#D97706",
        lw=1.0,
        alpha=0.72,
        label="Z Shaft Angle (0-360°)",
    )
    ax_b2.set_ylabel("Wrapped Shaft Angle (deg)", color="#B45309")
    ax_b2.tick_params(axis="y", colors="#B45309")
    ax_b2.set_ylim(-20, 420)
    ax_b2.set_yticks([0, 90, 180, 270, 360])
    ax_b2.grid(False)

    # Combined legend placed cleanly in open mid-lower area
    h1, l1 = ax_b.get_legend_handles_labels()
    h2, l2 = ax_b2.get_legend_handles_labels()
    ax_b.legend(
        h1 + h2, l1 + l2, loc="center right", fontsize=8.1, bbox_to_anchor=(0.99, 0.36)
    )
    ax_b.text(
        0.02,
        0.96,
        "200 samples/rev @ 900 deg/s\n(1.80°/sample — zero rotation gaps)",
        transform=ax_b.transAxes,
        ha="left",
        va="top",
        fontsize=8.2,
        bbox={
            "boxstyle": "round,pad=0.3",
            "facecolor": "#FFFBEB",
            "edgecolor": "#F59E0B",
        },
    )

    # -------------------------------------------------------------------------
    # Panel C: Steady-state mean velocity error across all 9 speeds
    # -------------------------------------------------------------------------
    ax_c = fig.add_subplot(gs[1, 0])
    speeds = [-900.0, -540.0, -360.0, -180.0, 0.0, 180.0, 360.0, 540.0, 900.0]
    x_errs = [summary["axes"]["X"][f"{s:+.1f}"]["err_dps"] for s in speeds]
    z_errs = [summary["axes"]["Z"][f"{s:+.1f}"]["err_dps"] for s in speeds]
    x_pos_bars = np.arange(len(speeds))
    w_bar = 0.34

    ax_c.axhline(0.0, color="#64748B", lw=0.9)
    b1 = ax_c.bar(
        x_pos_bars - w_bar / 2,
        x_errs,
        w_bar,
        color="#2563EB",
        alpha=0.88,
        label="X-Axis (max 0.33 deg/s, ≤0.18%)",
    )
    b2 = ax_c.bar(
        x_pos_bars + w_bar / 2,
        z_errs,
        w_bar,
        color="#059669",
        alpha=0.88,
        label="Z-Axis (max 0.13 deg/s, ≤0.07%)",
    )
    ax_c.set_xticks(x_pos_bars)
    ax_c.set_xticklabels([f"{int(s):+d}" if s != 0 else "0" for s in speeds])
    ax_c.set_xlabel("Commanded Angular Velocity (deg/s)")
    ax_c.set_ylabel("Steady-State Mean Error (deg/s)")
    ax_c.set_title(
        "C. Steady-State 20 Hz PLL Bias Across -900..+900 deg/s (N ≈ 814/step)"
    )
    ax_c.set_ylim(-0.28, 0.48)
    ax_c.legend(loc="upper left", fontsize=8.4)
    for bars, col in ((b1, "#1D4ED8"), (b2, "#047857")):
        for rect in bars:
            val = rect.get_height()
            if abs(val) < 0.005:
                continue
            va = "bottom" if val >= 0 else "top"
            dy = 0.012 if val >= 0 else -0.014
            ax_c.text(
                rect.get_x() + rect.get_width() / 2,
                val + dy,
                f"{val:+.2f}",
                ha="center",
                va=va,
                fontsize=7.0,
                color=col,
            )

    # -------------------------------------------------------------------------
    # Panel D: Dynamic Shaft-vs-Stepgen Angle Residual during +900 deg/s cruise
    # -------------------------------------------------------------------------
    ax_d = fig.add_subplot(gs[1, 1])
    # Steady +900 deg/s window (trimmed 150 ms after ramp, 50 ms before decel)
    cruise = hi_idx[75:-25]
    tc = t_s[cruise] - t_s[cruise[0]]
    x_perr = (x_cnt[cruise] - x_cnt[cruise[0]]) * deg_per_cnt - (
        x_pos[cruise] - x_pos[cruise[0]]
    ) * deg_per_ustep
    z_perr = (z_cnt[cruise] - z_cnt[cruise[0]]) * deg_per_cnt - (
        z_pos[cruise] - z_pos[cruise[0]]
    ) * deg_per_ustep
    # Center around mean for clear dynamic ripple comparison
    x_perr -= np.mean(x_perr)
    z_perr -= np.mean(z_perr)

    ax_d.plot(
        tc,
        x_perr,
        color="#2563EB",
        lw=1.15,
        alpha=0.88,
        label=f"X-Axis Dynamic Ripple (std {np.std(x_perr):.3f}°, P2P {np.ptp(x_perr):.2f}° — post-resolder shift)",
    )
    ax_d.plot(
        tc,
        z_perr,
        color="#059669",
        lw=1.25,
        alpha=0.92,
        label=f"Z-Axis Dynamic Ripple (std {np.std(z_perr):.3f}°, P2P {np.ptp(z_perr):.2f}° — locked Flash-LUT)",
    )
    ax_d.axhline(0.0, color="#64748B", lw=0.8, ls=":")
    ax_d.set_title(
        "D. Dynamic Shaft-vs-Stepgen Error at +900 deg/s (4.11 Revs)"
    )
    ax_d.set_xlabel("Steady-State Cruise Time (s) [4.11 Full Revolutions]")
    ax_d.set_ylabel("Detrended Shaft Angle Error (deg)")
    ax_d.set_ylim(-1.12, 1.12)
    ax_d.legend(loc="upper right", fontsize=8.1)
    ax_d.text(
        0.02,
        0.05,
        "500 Hz RTT resolves 1x/rev mechanical harmonic (2.5 Hz @ 900 deg/s)\n"
        "invisible to 20 Hz UART polling; Z Flash-LUT holds ±0.12° std at 150 RPM",
        transform=ax_d.transAxes,
        ha="left",
        va="bottom",
        fontsize=8.1,
        bbox={
            "boxstyle": "round,pad=0.32",
            "facecolor": "#FFFFFF",
            "edgecolor": "#94A3B8",
        },
    )

    fig.suptitle(
        "STM32H723 High-Speed 500 Hz SEGGER RTT Channel 1 Dynamic Verification (X & Z Dual-Axis, 0 Drops)",
        fontsize=13.0,
        fontweight="bold",
        y=0.965,
        color="#0F172A",
    )
    fig.text(
        0.5,
        0.928,
        "SKR Octopus Pro V1.1 | RTT Ch 1 (16 KB NO_BLOCK_SKIP, 0x24000024) decoupled from UART | "
        "Active Sector 3 CAL_FLASH LUTs (X=0x52123795, Z=0x9ED869BB) | VM = 23.8 V",
        ha="center",
        fontsize=9.3,
        color="#475569",
    )

    fig.savefig(out_png, dpi=200)
    plt.close(fig)
    print(f"Saved {out_png} ({out_png.stat().st_size:,} bytes)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
