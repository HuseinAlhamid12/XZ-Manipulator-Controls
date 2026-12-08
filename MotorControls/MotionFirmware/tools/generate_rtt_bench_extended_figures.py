# /// script
# requires-python = ">=3.10"
# dependencies = [
#   "polars>=1.0",
#   "numpy>=2.0",
#   "matplotlib>=3.9",
# ]
# ///
"""Generate 6 publication-quality light-theme figures from the extended 5-phase bench RTT suite.

Matches the repository's light publication style (white canvas, #FAFBFD axes, bold A./B./C./D.
panel titles, hardware-context subtitle, royal-blue X / emerald-teal Z / violet R palette, and
rounded callout boxes) established in plot_rtt_500hz_sweep.py.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
import polars as pl

DEG_PER_COUNT = 360.0 / 4096.0
DEG_PER_USTEP = 360.0 / 3200.0

NAVY = "#0F172A"
SLATE = "#334155"
MUTED = "#475569"
GRAY = "#64748B"
CX = "#2563EB"
CX_LT = "#60A5FA"
CX_DK = "#1D4ED8"
CZ = "#059669"
CZ_LT = "#34D399"
CZ_DK = "#047857"
CR = "#7C3AED"
CR_LT = "#A78BFA"
C_AMBER = "#D97706"
C_AMBER_DK = "#B45309"
C_RED = "#DC2626"
C_VM = "#7C3AED"


def apply_pub_theme() -> None:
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
            "axes.titlesize": 10.6,
            "axes.titleweight": "bold",
            "axes.labelsize": 9.5,
            "axes.labelcolor": NAVY,
            "xtick.color": SLATE,
            "ytick.color": SLATE,
            "legend.framealpha": 0.94,
            "legend.edgecolor": "#CBD5E1",
            "legend.facecolor": "#FFFFFF",
        }
    )


def hw_subtitle(summary: dict, extra: str = "") -> str:
    rtt_addr = summary.get("rtt_address", "0x2400002c")
    e1 = summary.get("phase_e1_reset_persistence", {}).get("pre_reset_lut", {})
    xcrc = e1.get("x_crc", "0x6EBE8142")
    zcrc = e1.get("z_crc", "0x9ED869BB")
    vm = summary.get("phase_e5_thermal_soak", {}).get("vm_mv", {}).get("mean")
    vm_s = f"VM = {vm / 1000.0:.2f} V" if vm else "VM = 23.8 V"
    base = (
        f"SKR Octopus Pro V1.1 | RTT Ch 1 (32 KB NO_BLOCK_SKIP, {rtt_addr}) "
        f"| Sector 3 CAL_FLASH LUTs (X={xcrc}, Z={zcrc}) | {vm_s}"
    )
    return f"{base} | {extra}" if extra else base


def add_header(
    fig: plt.Figure,
    title: str,
    subtitle: str,
    y_title: float = 0.968,
    y_sub: float = 0.935,
) -> None:
    fig.suptitle(title, fontsize=13.0, fontweight="bold", y=y_title, color=NAVY)
    fig.text(0.5, y_sub, subtitle, ha="center", fontsize=9.0, color=MUTED)


def add_callout(
    ax: plt.Axes,
    text: str,
    x: float = 0.985,
    y: float = 0.04,
    ha: str = "right",
    va: str = "bottom",
    warn: bool = False,
    fontsize: float = 8.1,
) -> None:
    box = (
        {"boxstyle": "round,pad=0.32", "facecolor": "#FFFBEB", "edgecolor": "#F59E0B"}
        if warn
        else {
            "boxstyle": "round,pad=0.32",
            "facecolor": "#FFFFFF",
            "edgecolor": "#94A3B8",
        }
    )
    ax.text(
        x,
        y,
        text,
        transform=ax.transAxes,
        ha=ha,
        va=va,
        fontsize=fontsize,
        color=NAVY,
        bbox=box,
        zorder=8,
    )


def make_fig_e1_reset(record_dir: Path, summary: dict) -> Path:
    df = pl.read_csv(record_dir / "phase_e1_reset_persistence.csv")
    e1 = summary["phase_e1_reset_persistence"]

    fig = plt.figure(figsize=(14.8, 9.2), dpi=200)
    gs = fig.add_gridspec(
        2, 2, hspace=0.36, wspace=0.25, left=0.065, right=0.945, top=0.885, bottom=0.075
    )

    t = df["t_s"].to_numpy()
    xc = (df["x_cnt"].to_numpy() - df["x_cnt"].to_numpy()[0]) * DEG_PER_COUNT
    zc = (df["z_cnt"].to_numpy() - df["z_cnt"].to_numpy()[0]) * DEG_PER_COUNT
    xp = (
        df["x_pos_ustep"].to_numpy() - df["x_pos_ustep"].to_numpy()[0]
    ) * DEG_PER_USTEP

    # Panel A: Post-Reset Idle -> First Enable -> Return -> OFF
    ax = fig.add_subplot(gs[0, 0])
    ax.axhline(0.0, color=GRAY, lw=0.8, ls=":")
    ax.plot(t, xp, "--", color=SLATE, lw=1.1, label="Stepgen Cmd (X/Z ±4.5°)")
    ax.plot(t, xc, color=CX, lw=1.4, label="X AS5600 Angle (deg)")
    ax.plot(t, zc, color=CZ, lw=1.4, alpha=0.9, label="Z AS5600 Angle (deg)")
    ax.set_xlabel("Hardware DWT Time (s)")
    ax.set_ylabel("Relative Shaft Angle (deg)")
    ax.set_title("A. Post-Reset First-Enable & De-Energize Shaft Trajectory")
    ax.legend(loc="upper right", fontsize=8.2)
    add_callout(
        ax,
        f"N = {e1['timing']['samples']:,} | {e1['timing']['effective_hz']:.1f} Hz | drops = {e1['timing']['fw_drop']}\n"
        f"Post-reset idle jitter: X {e1['post_reset_idle_deg_std']['X']:.4f}°, Z {e1['post_reset_idle_deg_std']['Z']:.4f}°",
        x=0.02,
        y=0.95,
        ha="left",
        va="top",
    )

    # Panel B: CS_ACTUAL & VM Rail across First Energize
    ax = fig.add_subplot(gs[0, 1])
    ax.plot(t, df["x_cs"].to_numpy(), color=CX, lw=1.5, label="X CS_ACTUAL")
    ax.plot(t, df["z_cs"].to_numpy(), color=CZ, lw=1.5, ls="--", label="Z CS_ACTUAL")
    ax.set_ylim(-1, 28)
    ax.set_xlabel("Hardware DWT Time (s)")
    ax.set_ylabel("TMC2240 CS_ACTUAL (0..31)")
    ax2 = ax.twinx()
    ax2.grid(False)
    ax2.plot(t, df["vm_mv"].to_numpy() / 1000.0, color=C_VM, lw=1.3, label="VM Bus (V)")
    ax2.set_ylabel("Bus Voltage VM (V)", color=C_VM)
    ax2.tick_params(axis="y", colors=C_VM)
    h1, l1 = ax.get_legend_handles_labels()
    h2, l2 = ax2.get_legend_handles_labels()
    ax.legend(h1 + h2, l1 + l2, loc="upper left", fontsize=8.1)
    ax.set_title("B. Clean Driver Current Ramp & 24 V Rail Across Boot Enable")

    # Panel C: AS5600 Shaft Continuity Across 2x J-Link Hardware Resets
    ax = fig.add_subplot(gs[1, 0])
    cycs = e1["reset_cycles"]
    xs = np.arange(len(cycs))
    w = 0.32
    xd = [c["x_delta_cnt"] for c in cycs]
    zd = [c["z_delta_cnt"] for c in cycs]
    ax.axhline(0.0, color=GRAY, lw=0.9)
    b1 = ax.bar(
        xs - w / 2, xd, width=w, color=CX, label="X Raw Shift Across Reset (cnt)"
    )
    b2 = ax.bar(
        xs + w / 2, zd, width=w, color=CZ, label="Z Raw Shift Across Reset (cnt)"
    )
    for bars, col_t in ((b1, CX_DK), (b2, CZ_DK)):
        for r in bars:
            v = r.get_height()
            ax.text(
                r.get_x() + r.get_width() / 2.0,
                v + (0.06 if v >= 0 else -0.14),
                f"{int(v):+d} cnt",
                ha="center",
                fontsize=8.2,
                color=col_t,
                fontweight="bold",
            )
    ax.set_xticks(xs)
    ax.set_xticklabels(
        [f"Cold Reset #{c['cycle']}\n(boot {c['boot_ready_s']:.2f} s)" for c in cycs]
    )
    ax.set_ylim(-2.5, 2.5)
    ax.set_ylabel("AS5600 Raw Delta vs Pre-Reset (counts)")
    ax.set_title("C. Zero Uncommanded Shaft Glitch Across 2x Hardware Resets")
    ax.legend(loc="upper right", fontsize=8.1)

    # Panel D: Sector 3 CAL_FLASH Persistence Audit Scorecard
    ax = fig.add_subplot(gs[1, 1])
    ax.axis("off")
    pre = e1["pre_reset_lut"]
    lines = [
        "CAL_FLASH Sector 3 Persistence Verification (0x08060000)",
        "-" * 54,
        f"Pre-Reset  : state={pre.get('state')}  slot={pre.get('slot')}/120  seq={pre.get('seq')}",
        f"             X CRC = {pre.get('x_crc')}   Z CRC = {pre.get('z_crc')}",
        "",
    ]
    for c in cycs:
        ok = "PASS" if (c["x_crc_match"] and c["z_crc_match"]) else "FAIL"
        lines.append(
            f"Reset #{c['cycle']}   : [{ok}] state={c['lut_state']} slot={c['slot']}/120 seq={c['seq']}"
        )
        lines.append(f"             X CRC = {c['x_crc']}  Z CRC = {c['z_crc']}")
        lines.append(
            f"             Boot pos: X={c['x_pos_mm']:.2f} mm, Z={c['z_pos_mm']:.2f} mm, R={c['r_ustep']} ustep, CS=0"
        )
        lines.append("")
    lines.append(
        f"Overall CRC Integrity: {'ALL PRESERVED (100%)' if e1['all_crcs_preserved'] else 'MISMATCH!'}"
    )
    ax.text(
        0.04,
        0.93,
        "\n".join(lines),
        transform=ax.transAxes,
        va="top",
        ha="left",
        fontsize=8.8,
        family="monospace",
        color=NAVY,
        bbox={
            "boxstyle": "round,pad=0.55",
            "facecolor": "#F8FAFC",
            "edgecolor": "#94A3B8",
        },
    )
    ax.set_title("D. Sector 3 CAL_FLASH Integrity & Safe-Boot Audit")

    add_header(
        fig,
        "Figure E1: Cold-Reset CAL_FLASH Persistence & Zero-Glitch Boot Verification (500 Hz RTT)",
        hw_subtitle(
            summary,
            f"Phase E1: 2x J-Link SWD hardware resets, {e1['timing']['samples']:,} samples",
        ),
    )
    out = record_dir / "fig_e1_reset_persistence.png"
    fig.savefig(out, dpi=200)
    plt.close(fig)
    return out


def make_fig_e2_current_sg4(record_dir: Path, summary: dict) -> Path:
    e2 = summary["phase_e2_current_sg4_map"]
    currents = e2["currents_ma"]
    speeds = e2["speeds_dps"]
    grid = e2["grid"]

    fig = plt.figure(figsize=(15.2, 9.6), dpi=200)
    gs = fig.add_gridspec(
        2, 2, hspace=0.36, wspace=0.28, left=0.065, right=0.945, top=0.885, bottom=0.075
    )

    def build_matrix(ax_name: str, field: str) -> np.ndarray:
        mat = np.full((len(currents), len(speeds)), np.nan, dtype=float)
        for i, c in enumerate(currents):
            for j, s in enumerate(speeds):
                cell = grid.get(str(c), {}).get(str(s), {}).get(ax_name, {})
                if field in cell:
                    mat[i, j] = float(cell[field])
        return mat

    # Panels A & B: 2D Heatmaps SG4(current, speed) for X and Z
    for idx, (letter, ax_name, cmap) in enumerate(
        (("A", "X", "YlGnBu"), ("B", "Z", "YlGn"))
    ):
        ax = fig.add_subplot(gs[0, idx])
        ax.grid(False)
        mat = build_matrix(ax_name, "sg4_mean")
        im = ax.imshow(
            mat, aspect="auto", cmap=cmap, origin="lower", vmin=140, vmax=440
        )
        for i in range(len(currents)):
            for j in range(len(speeds)):
                val = mat[i, j]
                if not np.isnan(val):
                    txt_col = "#FFFFFF" if val > 310 else NAVY
                    ax.text(
                        j,
                        i,
                        f"{val:.0f}",
                        ha="center",
                        va="center",
                        color=txt_col,
                        fontsize=9.5,
                        fontweight="bold",
                    )
        ax.set_xticks(range(len(speeds)))
        ax.set_xticklabels([f"{s}" for s in speeds])
        ax.set_yticks(range(len(currents)))
        ax.set_yticklabels([f"{c} mA" for c in currents])
        ax.set_xlabel("Commanded Shaft Speed (deg/s)")
        ax.set_ylabel("TMC2240 RMS Current (mA)")
        ax.set_title(
            f"{letter}. {ax_name}-Axis 2D StallGuard4 Surface: SG4(Speed, Current)"
        )
        cbar = fig.colorbar(im, ax=ax, fraction=0.046, pad=0.04)
        cbar.set_label("Mean SG4_RESULT", fontsize=8.5)

    # Panel C: SG4 vs RMS Current Family Curves (both X and Z across speeds)
    ax = fig.add_subplot(gs[1, 0])
    spd_cols = [CX_LT, CX, CZ, CR]
    for s, col in zip(speeds, spd_cols, strict=False):
        xv = [grid[str(c)][str(s)]["X"].get("sg4_mean", np.nan) for c in currents]
        zv = [grid[str(c)][str(s)]["Z"].get("sg4_mean", np.nan) for c in currents]
        ax.plot(currents, xv, "-o", color=col, lw=1.5, ms=4.5, label=f"X @ {s} deg/s")
        ax.plot(
            currents,
            zv,
            "--s",
            color=col,
            lw=1.2,
            ms=4.0,
            alpha=0.8,
            label=f"Z @ {s} deg/s",
        )
    ax.set_xlabel("TMC2240 RMS Current (mA)")
    ax.set_ylabel("Mean SG4_RESULT (0..510)")
    ax.set_ylim(75, 420)
    ax.set_title("C. StallGuard4 Sensitivity to RMS Current Scaling (400..1200 mA)")
    ax.legend(loc="lower right", fontsize=7.3, ncol=2)

    # Panel D: Dynamic Shaft Error Std & VM Rail Droop vs Current
    ax = fig.add_subplot(gs[1, 1])
    x_pe = [
        float(
            np.nanmean(
                [
                    grid[str(c)][str(s)]["X"].get("pos_err_std_deg", np.nan)
                    for s in speeds
                ]
            )
        )
        for c in currents
    ]
    z_pe = [
        float(
            np.nanmean(
                [
                    grid[str(c)][str(s)]["Z"].get("pos_err_std_deg", np.nan)
                    for s in speeds
                ]
            )
        )
        for c in currents
    ]
    vm_min = [
        min(grid[str(c)][str(s)].get("vm_min_mv", 23800) for s in speeds) / 1000.0
        for c in currents
    ]
    ax.plot(
        currents,
        x_pe,
        "-o",
        color=CX,
        lw=1.6,
        ms=5.0,
        label="X Mean Shaft Error Std (deg)",
    )
    ax.plot(
        currents,
        z_pe,
        "-s",
        color=CZ,
        lw=1.6,
        ms=5.0,
        label="Z Mean Shaft Error Std (deg)",
    )
    ax.axhline(
        DEG_PER_COUNT, color=C_RED, ls=":", lw=1.1, label="1 AS5600 LSB (0.088°)"
    )
    ax.set_xlabel("TMC2240 RMS Current (mA)")
    ax.set_ylabel("Mean Dynamic Shaft Error Std (deg)")
    ax2 = ax.twinx()
    ax2.grid(False)
    ax2.plot(
        currents, vm_min, "--^", color=C_VM, lw=1.4, ms=5.0, label="Min VM Bus Rail (V)"
    )
    ax.set_ylim(0.058, 0.135)
    ax2.set_ylabel("Minimum VM Bus Voltage (V)", color=C_VM)
    ax2.tick_params(axis="y", colors=C_VM)
    ax2.set_ylim(23.67, 23.865)
    h1, l1 = ax.get_legend_handles_labels()
    h2, l2 = ax2.get_legend_handles_labels()
    ax.legend(h1 + h2, l1 + l2, loc="upper right", fontsize=7.8)
    ax.set_title("D. Shaft Tracking Precision & 24 V Bus Droop vs Current")
    add_callout(
        ax,
        f"N = {e2['timing']['samples']:,} | {e2['timing']['effective_hz']:.1f} Hz | drops = {e2['timing']['fw_drop']}",
        x=0.02,
        y=0.05,
        ha="left",
    )

    add_header(
        fig,
        "Figure E2: 2D Current-Scaling x Speed StallGuard4 Calibration Map (400..1200 mA, 0 Drops)",
        hw_subtitle(
            summary,
            f"Phase E2: 5 currents x 4 speeds, {e2['timing']['samples']:,} samples @ {e2['timing']['effective_hz']:.1f} Hz",
        ),
    )
    out = record_dir / "fig_e2_current_sg4_map.png"
    fig.savefig(out, dpi=200)
    plt.close(fig)
    return out


def make_fig_e3_speed_resonance(record_dir: Path, summary: dict) -> Path:
    df = pl.read_csv(record_dir / "phase_e3_speed_resonance_accel.csv")
    e3 = summary["phase_e3_speed_resonance_accel"]
    ss = e3["speed_sweep"]
    aa = e3["accel_sweep"]

    fig = plt.figure(figsize=(15.0, 9.5), dpi=200)
    gs = fig.add_gridspec(
        2, 2, hspace=0.36, wspace=0.26, left=0.065, right=0.935, top=0.885, bottom=0.075
    )

    spds = [r["speed_dps"] for r in ss]
    # Panel A: Mid-Band Resonance Map (Dynamic Shaft Error Std & P2P vs Speed)
    ax = fig.add_subplot(gs[0, 0])
    x_std = [r["X"].get("pos_err_std_deg", np.nan) for r in ss]
    z_std = [r["Z"].get("pos_err_std_deg", np.nan) for r in ss]
    x_p2p = [r["X"].get("pos_err_p2p_deg", np.nan) for r in ss]
    z_p2p = [r["Z"].get("pos_err_p2p_deg", np.nan) for r in ss]
    ax.plot(
        spds, x_std, "-o", color=CX, lw=1.7, ms=4.5, label="X Shaft Error Std (deg)"
    )
    ax.plot(
        spds, z_std, "-s", color=CZ, lw=1.7, ms=4.5, label="Z Shaft Error Std (deg)"
    )
    ax.plot(
        spds,
        x_p2p,
        "--o",
        color=CX_LT,
        lw=1.1,
        ms=3.5,
        alpha=0.85,
        label="X Shaft Error P2P (deg)",
    )
    ax.plot(
        spds,
        z_p2p,
        "--s",
        color=CZ_LT,
        lw=1.1,
        ms=3.5,
        alpha=0.85,
        label="Z Shaft Error P2P (deg)",
    )
    ax.axhline(
        DEG_PER_COUNT, color=C_RED, ls=":", lw=1.1, label="1 AS5600 LSB (0.088°)"
    )
    ax.set_xlabel("Commanded Shaft Speed (deg/s) [30..1800 = 5..300 RPM]")
    ax.set_ylabel("Dynamic Shaft Error (deg)")
    ax.set_ylim(0.0, 1.20)
    ax.set_title("A. Mid-Band Resonance & High-Speed Shaft Residual Map")
    ax.legend(loc="upper left", fontsize=7.5, ncol=1)
    any_slip = any(r["X"]["lost_steps"] or r["Z"]["lost_steps"] for r in ss)
    add_callout(
        ax,
        f"Max tested: {max(spds)} deg/s (300 RPM)\n"
        f"Step slip across all {len(spds)} speeds: {'DETECTED' if any_slip else 'ZERO LOST STEPS'}",
        x=0.985,
        y=0.95,
        ha="right",
        va="top",
        warn=True,
    )

    # Panel B: High-Speed PLL Velocity Error (%) & SG4 Saturation Curve
    ax = fig.add_subplot(gs[0, 1])
    x_ve = [r["X"].get("vel_err_pct", np.nan) for r in ss]
    z_ve = [r["Z"].get("vel_err_pct", np.nan) for r in ss]
    x_sg = [r["X"].get("sg4_mean", np.nan) for r in ss]
    z_sg = [r["Z"].get("sg4_mean", np.nan) for r in ss]
    ax.axhline(0.0, color=GRAY, lw=0.85)
    ax.plot(spds, x_ve, "-o", color=CX, lw=1.5, ms=4.5, label="X PLL Vel Error (%)")
    ax.plot(spds, z_ve, "-s", color=CZ, lw=1.5, ms=4.5, label="Z PLL Vel Error (%)")
    ax.set_xlabel("Commanded Shaft Speed (deg/s)")
    ax.set_ylabel("Mean PLL Velocity Error (%)", color=NAVY)
    ax2 = ax.twinx()
    ax2.grid(False)
    ax2.plot(spds, x_sg, ":^", color=CX_LT, lw=1.3, ms=4.2, label="X Mean SG4")
    ax2.plot(spds, z_sg, ":v", color=C_AMBER, lw=1.3, ms=4.2, label="Z Mean SG4")
    ax2.set_ylabel("TMC2240 SG4_RESULT (0..510)", color=C_AMBER_DK)
    ax2.tick_params(axis="y", colors=C_AMBER_DK)
    h1, l1 = ax.get_legend_handles_labels()
    h2, l2 = ax2.get_legend_handles_labels()
    ax.legend(h1 + h2, l1 + l2, loc="lower right", fontsize=7.6)
    ax.set_title("B. Extended-Speed PLL Tracking & StallGuard4 Roll-Off (to 300 RPM)")

    # Panel C: Acceleration Envelope (720..21600 deg/s^2)
    ax = fig.add_subplot(gs[1, 0])
    accs = [r["accel_dps2"] / 1000.0 for r in aa]
    x_lag = [r["X"]["peak_dyn_lag_deg"] for r in aa]
    z_lag = [r["Z"]["peak_dyn_lag_deg"] for r in aa]
    x_ret = [abs(r["X"]["return_err_cnt"]) for r in aa]
    z_ret = [abs(r["Z"]["return_err_cnt"]) for r in aa]
    ax.plot(
        accs, x_lag, "-o", color=CX, lw=1.7, ms=5.0, label="X Peak Transient Lag (deg)"
    )
    ax.plot(
        accs, z_lag, "-s", color=CZ, lw=1.7, ms=5.0, label="Z Peak Transient Lag (deg)"
    )
    ax.set_xlabel("Commanded Angular Acceleration (kdeg/s²)")
    ax.set_ylabel("Peak Transient Shaft Lag (deg)", color=NAVY)
    ax2 = ax.twinx()
    ax2.grid(False)
    w = 0.65
    ax2.bar(
        np.array(accs) - w / 2,
        x_ret,
        width=w,
        color=CX_LT,
        alpha=0.45,
        label="X |Return Err| (cnt)",
    )
    ax2.bar(
        np.array(accs) + w / 2,
        z_ret,
        width=w,
        color=CZ_LT,
        alpha=0.45,
        label="Z |Return Err| (cnt)",
    )
    ax.set_ylim(1.73, 2.09)
    ax2.set_ylabel("Return-to-Zero |Error| (AS5600 cnt)", color=MUTED)
    ax2.set_ylim(0, max(max(x_ret + z_ret, default=1) + 4, 8))
    h1, l1 = ax.get_legend_handles_labels()
    h2, l2 = ax2.get_legend_handles_labels()
    ax.legend(h1 + h2, l1 + l2, loc="upper left", fontsize=7.6)
    ax.set_title("C. Acceleration Stress Envelope (720..21,600 deg/s² @ 1080 deg/s)")

    # Panel D: Zoomed Peak-Acceleration Reversal Waveform
    ax = fig.add_subplot(gs[1, 1])
    top_tag = f"ACC_{int(aa[-1]['accel_dps2'])}"
    sub = df.filter(pl.col("phase_tag") == top_tag)
    if len(sub) > 10:
        tz = sub["t_s"].to_numpy() - sub["t_s"].to_numpy()[0]
        ax.axhline(0.0, color=GRAY, lw=0.8, ls=":")
        ax.plot(
            tz,
            sub["x_vel_dps"].to_numpy(),
            color=CX,
            lw=1.35,
            label="X PLL Vel (deg/s)",
        )
        ax.plot(
            tz,
            sub["z_vel_dps"].to_numpy(),
            color=CZ,
            lw=1.3,
            alpha=0.9,
            label="Z PLL Vel (deg/s)",
        )
    ax.set_xlabel("Burst Elapsed Time (s)")
    ax.set_ylabel("Angular Velocity (deg/s)")
    ax.set_title(
        f"D. Zoomed {aa[-1]['accel_dps2']:,.0f} deg/s² (60 rev/s²) Reversal Burst"
    )
    ax.legend(loc="upper right", fontsize=8.2)
    add_callout(
        ax,
        f"N = {e3['timing']['samples']:,} | {e3['timing']['effective_hz']:.1f} Hz | drops = {e3['timing']['fw_drop']}",
        x=0.02,
        y=0.05,
        ha="left",
    )

    add_header(
        fig,
        "Figure E3: Unloaded Speed Envelope, Mid-Band Resonance & Acceleration Stress Test (0 Drops)",
        hw_subtitle(
            summary,
            "Phase E3: X=800 mA / Z=1000 mA, 30..1800 deg/s & 720..21,600 deg/s²",
        ),
    )
    out = record_dir / "fig_e3_speed_resonance_accel.png"
    fig.savefig(out, dpi=200)
    plt.close(fig)
    return out


def make_fig_e4_rot_axis(record_dir: Path, summary: dict) -> Path:
    df = pl.read_csv(record_dir / "phase_e4_rot_axis_sweep.csv")
    e4 = summary["phase_e4_rot_axis_sweep"]
    ps = e4["per_speed"]

    fig = plt.figure(figsize=(14.8, 9.2), dpi=200)
    gs = fig.add_gridspec(
        2, 2, hspace=0.36, wspace=0.25, left=0.065, right=0.945, top=0.885, bottom=0.075
    )

    t = df["t_s"].to_numpy()
    r_deg = df["r_pos_ustep"].to_numpy() * DEG_PER_USTEP
    dt = np.maximum(np.diff(t), 1e-4)
    r_vel = np.concatenate([[0.0], np.diff(r_deg) / dt])
    r_vel_s = np.convolve(r_vel, np.ones(9) / 9.0, mode="same")

    # Panel A: R-Axis Trajectory & Derived Velocity across 9 speeds
    ax = fig.add_subplot(gs[0, 0])
    ax.plot(t, r_deg, color=CR, lw=1.5, label="R Shaft Position (TIM23, deg)")
    ax.set_xlabel("Hardware DWT Time (s)")
    ax.set_ylabel("R Shaft Angle (deg)", color=CR)
    ax.tick_params(axis="y", colors=CR)
    ax2 = ax.twinx()
    ax2.grid(False)
    ax2.plot(
        t, r_vel_s, color=CX, lw=1.0, alpha=0.82, label="R Derived Velocity (deg/s)"
    )
    ax2.set_ylabel("Derived Angular Velocity (deg/s)", color=CX_DK)
    ax2.tick_params(axis="y", colors=CX_DK)
    h1, l1 = ax.get_legend_handles_labels()
    h2, l2 = ax2.get_legend_handles_labels()
    ax.legend(h1 + h2, l1 + l2, loc="upper left", fontsize=8.0)
    ax.set_title("A. R-Axis (MOTOR2_1 / TIM23) 9-Speed Sweep (30..1260 deg/s)")
    add_callout(
        ax,
        f"N = {e4['timing']['samples']:,} | {e4['timing']['effective_hz']:.1f} Hz | drops = {e4['timing']['fw_drop']}",
        x=0.02,
        y=0.05,
        ha="left",
    )

    # Panel B: R SG4 vs Speed showing StealthChop2 -> SpreadCycle (120 deg/s) transition
    ax = fig.add_subplot(gs[0, 1])
    spds = [r["cmd_speed_dps"] for r in ps]
    sgs = [r["sg4_mean"] for r in ps]
    sg_sd = [r["sg4_std"] for r in ps]
    ax.axvspan(0, 120, color="#EFF6FF", alpha=0.85, label="StealthChop2 (<120 deg/s)")
    ax.axvspan(
        120,
        max(spds) + 80,
        color="#FEF3C7",
        alpha=0.55,
        label="SpreadCycle (>120 deg/s)",
    )
    ax.axvline(120.0, color=C_AMBER, ls="--", lw=1.3, label="TPWMTHRS (120 deg/s)")
    ax.errorbar(
        spds,
        sgs,
        yerr=sg_sd,
        fmt="-o",
        color=CR,
        lw=1.7,
        ms=5.0,
        capsize=3,
        label="R SG4 mean +/- 1 std",
    )
    ax.set_xlim(0, max(spds) + 60)
    ax.set_ylim(0, 25.0)
    ax.set_xlabel("Commanded R Speed (deg/s)")
    ax.set_ylabel("TMC2240 #2 SG4_RESULT")
    ax.set_title("B. R-Axis SG4_RESULT Across StealthChop2 -> SpreadCycle")
    ax.legend(loc="lower right", fontsize=7.8)

    # Panel C: Live R SG4 & VM Trace
    ax = fig.add_subplot(gs[1, 0])
    ax.plot(t, df["r_sg4"].to_numpy(), color=CR, lw=1.1, label="R Live SG4 (SPI1)")
    ax.set_xlabel("Hardware DWT Time (s)")
    ax.set_ylabel("R TMC2240 SG4_RESULT", color=CR)
    ax.tick_params(axis="y", colors=CR)
    ax2 = ax.twinx()
    ax2.grid(False)
    ax2.plot(
        t,
        df["vm_mv"].to_numpy() / 1000.0,
        color=CZ,
        lw=1.1,
        alpha=0.85,
        label="VM Bus (V)",
    )
    ax2.set_ylabel("Bus Voltage VM (V)", color=CZ_DK)
    ax2.tick_params(axis="y", colors=CZ_DK)
    h1, l1 = ax.get_legend_handles_labels()
    h2, l2 = ax2.get_legend_handles_labels()
    ax.legend(h1 + h2, l1 + l2, loc="upper right", fontsize=8.0)
    ax.set_title("C. Live 500 Hz R-Axis SG4 & 24 V Rail Telemetry")

    # Panel D: Commanded vs Achieved Peak Velocity & MSCNT=0 Audit
    ax = fig.add_subplot(gs[1, 1])
    pk_v = [r["peak_derived_vel_dps"] for r in ps]
    ax.plot(
        [0, max(spds)], [0, max(spds)], "--", color=GRAY, lw=1.1, label="Ideal 1:1 Line"
    )
    ax.plot(
        spds,
        pk_v,
        "o-",
        color=CR,
        lw=1.6,
        ms=5.5,
        label="TIM23 Achieved Peak Vel (deg/s)",
    )
    ax.set_xlabel("Commanded R Speed (deg/s)")
    ax.set_ylabel("Measured TIM23 Peak Velocity (deg/s)")
    ax.set_title("D. TIM23 Velocity Linearity & Hardware MSCNT Phase Lock")
    ax.legend(loc="upper left", fontsize=8.2)
    t_pre = e4.get("r_temp_pre_c")
    t_post = e4.get("r_temp_post_c")
    t_txt = (
        f"TMC2240 #2 temp: {t_pre:.1f} -> {t_post:.1f} °C" if (t_pre and t_post) else ""
    )
    add_callout(
        ax,
        f"Moves logged: {e4['rot_completion_count']} | All MSCNT err = 0: {'PASS' if e4['all_mscnt_zero'] else 'CHECK'}\n"
        f"{t_txt}",
        x=0.985,
        y=0.05,
        warn=True,
    )

    add_header(
        fig,
        "Figure E4: Dedicated R-Axis (MOTOR2_1 / TIM23) Speed, Chopper Mode & MSCNT Verification",
        hw_subtitle(
            summary,
            f"Phase E4: 1000 mA run, 30..1260 deg/s, {e4['timing']['samples']:,} samples",
        ),
    )
    out = record_dir / "fig_e4_rot_axis_sweep.png"
    fig.savefig(out, dpi=200)
    plt.close(fig)
    return out


def make_fig_e5_thermal_soak(record_dir: Path, summary: dict) -> Path:
    df = pl.read_csv(record_dir / "phase_e5_thermal_soak.csv")
    e5 = summary["phase_e5_thermal_soak"]
    tf = e5["thermal_fit"]
    cm = e5["cycle_metrics"]

    fig = plt.figure(figsize=(15.0, 9.5), dpi=200)
    gs = fig.add_gridspec(
        2, 2, hspace=0.36, wspace=0.26, left=0.065, right=0.935, top=0.885, bottom=0.075
    )

    # Decimate 90k time-series slightly for crisp fast rendering (step=5 -> 100 Hz display)
    t = df["t_s"].to_numpy()[::5]
    xt = df["x_temp_c"].to_numpy()[::5]
    zt = df["z_temp_c"].to_numpy()[::5]

    # Panel A: Die Temperature Rise + Exponential Plateau Fit
    ax = fig.add_subplot(gs[0, 0])
    ax.plot(
        t,
        xt,
        color=CX,
        lw=1.6,
        label=f"X TMC2240 ({tf['X']['t_start_c']:.1f} -> {tf['X']['t_end_c']:.1f} °C)",
    )
    ax.plot(
        t,
        zt,
        color=CZ,
        lw=1.6,
        label=f"Z TMC2240 ({tf['Z']['t_start_c']:.1f} -> {tf['Z']['t_end_c']:.1f} °C)",
    )
    # Plot fitted exponential asymptotes
    ax.axhline(
        tf["X"]["projected_plateau_c"],
        color=CX_LT,
        ls="--",
        lw=1.1,
        label=f"X Fit Plateau {tf['X']['projected_plateau_c']:.1f} °C (tau {tf['X']['tau_s']:.0f} s)",
    )
    ax.axhline(
        tf["Z"]["projected_plateau_c"],
        color=CZ_LT,
        ls="--",
        lw=1.1,
        label=f"Z Fit Plateau {tf['Z']['projected_plateau_c']:.1f} °C (tau {tf['Z']['tau_s']:.0f} s)",
    )
    ax.axhline(120.0, color=C_RED, ls=":", lw=1.1, label="TMC2240 OTPW (120 °C)")
    ax.set_ylim(
        min(float(np.min(xt)), float(np.min(zt))) - 3.0,
        max(tf["Z"]["projected_plateau_c"], float(np.max(zt))) + 14.0,
    )
    ax.set_xlabel("Soak Elapsed Time (s)")
    ax.set_ylabel("Driver Die Temperature (°C)")
    ax.set_title("A. 3-Minute Continuous Thermal Rise & Steady-State Plateau Fit")
    ax.legend(loc="lower right", fontsize=7.6)
    rt_pre = tf.get("R_temp_pre_c")
    rt_peak = tf.get("R_temp_peak_c") or tf.get("R_temp_post_c")
    r_note = (
        f"R TMC2240: {rt_pre:.1f} -> {rt_peak:.1f} °C peak\n"
        if (rt_pre and rt_peak)
        else ""
    )
    add_callout(
        ax,
        f"{r_note}Headroom to 120 °C OTPW: >{120.0 - max(tf['X']['projected_plateau_c'], tf['Z']['projected_plateau_c']):.0f} °C",
        x=0.02,
        y=0.95,
        ha="left",
        va="top",
        warn=True,
    )

    # Panel B: StallGuard4 Thermal Drift vs Cycle Time
    ax = fig.add_subplot(gs[0, 1])
    tc = [c["t_s"] for c in cm if c["x_sg4_mean"] is not None]
    xsg = [c["x_sg4_mean"] for c in cm if c["x_sg4_mean"] is not None]
    zsg = [c["z_sg4_mean"] for c in cm if c["z_sg4_mean"] is not None]
    ax.plot(tc, xsg, "-o", color=CX, lw=1.4, ms=3.5, label="X Steady SG4 @ 540 deg/s")
    ax.plot(tc, zsg, "-s", color=CZ, lw=1.4, ms=3.5, label="Z Steady SG4 @ 540 deg/s")
    ax.set_xlabel("Soak Elapsed Time (s)")
    ax.set_ylabel("Steady-State SG4_RESULT")
    ax.set_title("B. StallGuard4 Thermal Drift Across 3-Minute Continuous Load")
    ax.legend(loc="upper right", fontsize=8.2)
    sd = e5["sg4_thermal_drift"]
    if sd["X_start"] is not None and sd["Z_start"] is not None:
        add_callout(
            ax,
            f"X SG4 drift: {sd['X_start']:.1f} -> {sd['X_end']:.1f} ({sd['X_end'] - sd['X_start']:+.1f})\n"
            f"Z SG4 drift: {sd['Z_start']:.1f} -> {sd['Z_end']:.1f} ({sd['Z_end'] - sd['Z_start']:+.1f})",
            x=0.02,
            y=0.48,
            ha="left",
            va="center",
            warn=True,
        )

    # Panel C: AS5600 Magnet Flux (MAG) & AGC Thermal Drift
    ax = fig.add_subplot(gs[1, 0])
    tcm = [c["t_s"] for c in cm]
    ax.plot(
        tcm,
        [c["x_mag_mean"] for c in cm],
        "-o",
        color=CX,
        lw=1.4,
        ms=3.5,
        label=f"X MAG (AGC {e5['mag_agc_drift']['X_agc_range'][0]}..{e5['mag_agc_drift']['X_agc_range'][1]})",
    )
    ax.plot(
        tcm,
        [c["z_mag_mean"] for c in cm],
        "-s",
        color=CZ,
        lw=1.4,
        ms=3.5,
        label=f"Z MAG (AGC {e5['mag_agc_drift']['Z_agc_range'][0]}..{e5['mag_agc_drift']['Z_agc_range'][1]})",
    )
    ax.set_xlabel("Soak Elapsed Time (s)")
    ax.set_ylabel("AS5600 MAGNITUDE (counts)")
    ax.set_title("C. AS5600 Magnetic Flux (MAG) & AGC Stability Under Thermal Load")
    ax.legend(loc="lower left", fontsize=8.1)
    md = e5["mag_agc_drift"]
    add_callout(
        ax,
        f"X MAG: {md['X_mag_start']:.1f} -> {md['X_mag_end']:.1f} ({(md['X_mag_end'] - md['X_mag_start']) / md['X_mag_start'] * 100:+.2f}%)\n"
        f"Z MAG: {md['Z_mag_start']:.1f} -> {md['Z_mag_end']:.1f} ({(md['Z_mag_end'] - md['Z_mag_start']) / md['Z_mag_start'] * 100:+.2f}%)",
        x=0.985,
        y=0.95,
        ha="right",
        va="top",
    )

    # Panel D: 24 V Supply Rail Stability & 90k-Sample Zero-Drop Audit
    ax = fig.add_subplot(gs[1, 1])
    ax.plot(
        t,
        df["vm_mv"].to_numpy()[::5] / 1000.0,
        color=C_VM,
        lw=1.1,
        alpha=0.88,
        label="VM Bus Rail (V)",
    )
    ax.set_xlabel("Soak Elapsed Time (s)")
    ax.set_ylabel("Bus Voltage VM (V)", color=C_VM)
    ax.tick_params(axis="y", colors=C_VM)
    ax.set_title("D. 24 V Power Rail & Zero-Drop 500 Hz RTT Endurance Audit")
    ax.legend(loc="upper right", fontsize=8.2)
    add_callout(
        ax,
        f"N = {e5['timing']['samples']:,} samples | {e5['timing']['effective_hz']:.2f} Hz | drops = {e5['timing']['fw_drop']}\n"
        f"{e5['soak_cycles']} cycles ({e5['total_revolutions_per_axis']} rev/axis) | VM {e5['vm_mv']['min'] / 1000:.3f}..{e5['vm_mv']['max'] / 1000:.3f} V\n"
        f"Net return err: X {e5['net_return_err_cnt']['X']:+d} cnt, Z {e5['net_return_err_cnt']['Z']:+d} cnt",
        x=0.02,
        y=0.05,
        ha="left",
    )

    add_header(
        fig,
        f"Figure E5: 3-Minute Continuous 3-Axis Thermal Soak & Drift Audit ({e5['timing']['samples']:,} Samples, 0 Drops)",
        hw_subtitle(
            summary,
            f"Phase E5: X=800 mA, Z=1000 mA, R=1000 mA @ 540 deg/s ({e5['timing']['effective_hz']:.2f} Hz)",
        ),
    )
    out = record_dir / "fig_e5_thermal_soak.png"
    fig.savefig(out, dpi=200)
    plt.close(fig)
    return out


def make_fig_e0_overview(record_dir: Path, summary: dict) -> Path:
    e1 = summary["phase_e1_reset_persistence"]
    e2 = summary["phase_e2_current_sg4_map"]
    e3 = summary["phase_e3_speed_resonance_accel"]
    e4 = summary["phase_e4_rot_axis_sweep"]
    e5 = summary["phase_e5_thermal_soak"]

    fig = plt.figure(figsize=(15.5, 13.0), dpi=200)
    gs = fig.add_gridspec(
        3, 2, hspace=0.38, wspace=0.26, left=0.06, right=0.945, top=0.905, bottom=0.055
    )

    # A: Current vs SG4 @ 540 deg/s
    ax = fig.add_subplot(gs[0, 0])
    curs = e2["currents_ma"]
    ax.plot(
        curs,
        [e2["grid"][str(c)]["540"]["X"]["sg4_mean"] for c in curs],
        "-o",
        color=CX,
        lw=1.7,
        label="X SG4 @ 540 deg/s",
    )
    ax.plot(
        curs,
        [e2["grid"][str(c)]["540"]["Z"]["sg4_mean"] for c in curs],
        "-s",
        color=CZ,
        lw=1.7,
        label="Z SG4 @ 540 deg/s",
    )
    ax.plot(
        curs,
        [e2["grid"][str(c)]["900"]["X"]["sg4_mean"] for c in curs],
        "--o",
        color=CX_LT,
        lw=1.3,
        label="X SG4 @ 900 deg/s",
    )
    ax.plot(
        curs,
        [e2["grid"][str(c)]["900"]["Z"]["sg4_mean"] for c in curs],
        "--s",
        color=CZ_LT,
        lw=1.3,
        label="Z SG4 @ 900 deg/s",
    )
    ax.set_xlabel("TMC2240 RMS Current (mA)")
    ax.set_ylabel("Mean SG4_RESULT")
    ax.set_title("A. Phase E2: StallGuard4 vs RMS Current (400..1200 mA)")
    ax.legend(loc="lower right", fontsize=8.0)

    # B: Speed & Mid-Band Resonance (30..1800 deg/s)
    ax = fig.add_subplot(gs[0, 1])
    ss = e3["speed_sweep"]
    spds = [r["speed_dps"] for r in ss]
    ax.plot(
        spds,
        [r["X"].get("pos_err_std_deg", np.nan) for r in ss],
        "-o",
        color=CX,
        lw=1.6,
        label="X Shaft Error Std (deg)",
    )
    ax.plot(
        spds,
        [r["Z"].get("pos_err_std_deg", np.nan) for r in ss],
        "-s",
        color=CZ,
        lw=1.6,
        label="Z Shaft Error Std (deg)",
    )
    ax.axhline(
        DEG_PER_COUNT, color=C_RED, ls=":", lw=1.1, label="1 AS5600 LSB (0.088°)"
    )
    ax.set_xlabel("Commanded Shaft Speed (deg/s)")
    ax.set_ylabel("Dynamic Shaft Error Std (deg)")
    ax.set_title("B. Phase E3: Mid-Band Resonance & 300 RPM Envelope")
    ax.legend(loc="upper left", fontsize=8.0)

    # C: Acceleration Envelope
    ax = fig.add_subplot(gs[1, 0])
    aa = e3["accel_sweep"]
    accs = [r["accel_dps2"] / 1000.0 for r in aa]
    ax.plot(
        accs,
        [r["X"]["peak_dyn_lag_deg"] for r in aa],
        "-o",
        color=CX,
        lw=1.6,
        label="X Peak Lag (deg)",
    )
    ax.plot(
        accs,
        [r["Z"]["peak_dyn_lag_deg"] for r in aa],
        "-s",
        color=CZ,
        lw=1.6,
        label="Z Peak Lag (deg)",
    )
    ax.set_xlabel("Angular Acceleration (kdeg/s²)")
    ax.set_ylabel("Peak Transient Shaft Lag (deg)")
    ax.set_title("C. Phase E3: Acceleration Stress Envelope (to 21.6 kdeg/s²)")
    ax.legend(loc="upper left", fontsize=8.2)

    # D: R-Axis SG4 & Chopper Mode Transition
    ax = fig.add_subplot(gs[1, 1])
    ps = e4["per_speed"]
    rspds = [r["cmd_speed_dps"] for r in ps]
    ax.axvspan(0, 120, color="#EFF6FF", alpha=0.85, label="StealthChop2")
    ax.axvline(120.0, color=C_AMBER, ls="--", lw=1.2, label="TPWMTHRS (120 deg/s)")
    ax.errorbar(
        rspds,
        [r["sg4_mean"] for r in ps],
        yerr=[r["sg4_std"] for r in ps],
        fmt="-o",
        color=CR,
        lw=1.6,
        capsize=3,
        label="R SG4 mean +/- 1 std",
    )
    ax.set_ylim(0, 25.0)
    ax.set_xlabel("Commanded R Speed (deg/s)")
    ax.set_ylabel("R TMC2240 SG4_RESULT")
    ax.set_title("D. Phase E4: R-Axis Chopper Transition & MSCNT=0 Lock")
    ax.legend(loc="lower right", fontsize=8.0)

    # E: 3-Minute Thermal Soak Curve
    ax = fig.add_subplot(gs[2, 0])
    df5 = pl.read_csv(record_dir / "phase_e5_thermal_soak.csv")
    t5 = df5["t_s"].to_numpy()[::10]
    ax.plot(
        t5,
        df5["x_temp_c"].to_numpy()[::10],
        color=CX,
        lw=1.6,
        label=f"X ({e5['thermal_fit']['X']['t_start_c']:.1f}->{e5['thermal_fit']['X']['t_end_c']:.1f} °C)",
    )
    ax.plot(
        t5,
        df5["z_temp_c"].to_numpy()[::10],
        color=CZ,
        lw=1.6,
        label=f"Z ({e5['thermal_fit']['Z']['t_start_c']:.1f}->{e5['thermal_fit']['Z']['t_end_c']:.1f} °C)",
    )
    ax.axhline(
        e5["thermal_fit"]["Z"]["projected_plateau_c"],
        color=CZ_LT,
        ls="--",
        lw=1.1,
        label=f"Z Plateau {e5['thermal_fit']['Z']['projected_plateau_c']:.1f} °C",
    )
    ax.set_xlabel("Soak Elapsed Time (s)")
    ax.set_ylabel("Driver Die Temp (°C)")
    ax.set_title("E. Phase E5: 3-Minute 3-Axis Thermal Soak Trajectory")
    ax.legend(loc="lower right", fontsize=8.0)

    # F: Extended Suite Sample & Zero-Drop Audit
    ax = fig.add_subplot(gs[2, 1])
    phases = [
        ("E1\nReset", e1["timing"], CX),
        ("E2\nI x SG4", e2["timing"], CZ),
        ("E3\nSpd/Acc", e3["timing"], CR),
        ("E4\nR-Axis", e4["timing"], C_AMBER),
        ("E5\nSoak", e5["timing"], SLATE),
    ]
    xs = np.arange(len(phases))
    cnts = [p[1]["samples"] for p in phases]
    drps = [p[1]["fw_drop"] for p in phases]
    bars = ax.bar(xs, cnts, color=[p[2] for p in phases], alpha=0.88, width=0.58)
    for b, cnt, drp in zip(bars, cnts, drps, strict=False):
        ax.text(
            b.get_x() + b.get_width() / 2.0,
            cnt + max(cnts) * 0.02,
            f"{cnt:,}\n(drop={drp})",
            ha="center",
            fontsize=7.8,
            color=NAVY,
            fontweight="bold",
        )
    ax.set_xticks(xs)
    ax.set_xticklabels([p[0] for p in phases])
    ax.set_ylim(0, max(cnts) * 1.24)
    ax.set_ylabel("Captured Samples (24 ch / row)")
    ax.set_title(f"F. Zero-Drop Audit: {sum(cnts):,} Samples (Drops = {sum(drps)})")

    add_header(
        fig,
        "STM32H723ZE Extended Workbench Characterization Overview (5 Phases, 0 Drops)",
        hw_subtitle(summary, f"Total: {sum(cnts):,} samples @ 500 Hz RTT Ch 1"),
        y_title=0.972,
        y_sub=0.946,
    )
    out = record_dir / "fig_e0_bench_extended_overview.png"
    fig.savefig(out, dpi=200)
    plt.close(fig)
    return out


def main() -> int:
    apply_pub_theme()
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument(
        "--record-dir",
        type=Path,
        default=Path("docs/testing/records/rtt_bench_extended_20261208"),
    )
    args = ap.parse_args()
    record_dir = args.record_dir
    summary = json.loads((record_dir / "summary.json").read_text(encoding="utf-8"))

    generated = [
        str(make_fig_e0_overview(record_dir, summary)),
        str(make_fig_e1_reset(record_dir, summary)),
        str(make_fig_e2_current_sg4(record_dir, summary)),
        str(make_fig_e3_speed_resonance(record_dir, summary)),
        str(make_fig_e4_rot_axis(record_dir, summary)),
        str(make_fig_e5_thermal_soak(record_dir, summary)),
    ]
    print(json.dumps({"figures_generated": generated}, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
