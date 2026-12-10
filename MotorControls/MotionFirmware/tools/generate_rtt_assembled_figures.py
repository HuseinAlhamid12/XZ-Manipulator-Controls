# /// script
# requires-python = ">=3.10"
# dependencies = [
#   "polars>=1.0",
#   "numpy>=2.0",
#   "matplotlib>=3.9",
# ]
# ///
"""Generate 7 publication-quality light-theme figures from the 6-phase assembled XZ-Manipulator RTT suite.

Matches the repository's light publication style (white canvas, #FAFBFD axes, bold A./B./C./D.
panel titles, hardware-context subtitle, royal-blue X / emerald-teal Z / violet R palette, and
rounded callout boxes) established in plot_rtt_500hz_sweep.py and generate_rtt_bench_extended_figures.py.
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
X_MM_PER_REV = 40.0
Z_MM_PER_REV = 8.0
X_MM_PER_USTEP = X_MM_PER_REV / 3200.0  # 0.0125 mm
Z_MM_PER_USTEP = Z_MM_PER_REV / 3200.0  # 0.0025 mm
X_MM_PER_COUNT = X_MM_PER_REV / 4096.0
Z_MM_PER_COUNT = Z_MM_PER_REV / 4096.0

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
    pre = summary.get("phase_a1_homing", {}).get("pre_diag", {})
    xcrc = pre.get("X", {}).get("as5600", {}).get("lut_crc", "0x6EBE8142")
    zcrc = pre.get("Z", {}).get("as5600", {}).get("lut_crc", "0x9ED869BB")
    vm = summary.get("phase_a5_thermal_soak", {}).get("vm_mv", {}).get("mean")
    if not vm:
        vm = summary.get("phase_a4_pick_place", {}).get("vm_mv", {}).get("mean")
    vm_s = f"VM = {vm / 1000.0:.2f} V" if vm else "VM = 23.8 V"
    base = (
        f"Assembled XZ-Manipulator | SKR Octopus Pro V1.1 | RTT Ch 1 (32 KB NO_BLOCK_SKIP, {rtt_addr}) "
        f"| CAL_FLASH LUTs (X={xcrc}, Z={zcrc}) | {vm_s}"
    )
    return f"{base} | {extra}" if extra else base


def add_header(
    fig: plt.Figure,
    title: str,
    subtitle: str,
    y_title: float = 0.968,
    y_sub: float = 0.935,
) -> None:
    fig.suptitle(title, fontsize=12.8, fontweight="bold", y=y_title, color=NAVY)
    fig.text(0.5, y_sub, subtitle, ha="center", fontsize=8.8, color=MUTED)


def add_callout(
    ax: plt.Axes,
    text: str,
    x: float = 0.985,
    y: float = 0.04,
    ha: str = "right",
    va: str = "bottom",
    warn: bool = False,
    fontsize: float = 8.0,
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


def welch_psd_1d(
    x: np.ndarray, fs: float, nperseg: int = 512
) -> tuple[np.ndarray, np.ndarray]:
    """Lightweight Welch PSD using Hann window and 50% overlap (zero extra deps)."""
    y = x.astype(np.float64) - float(np.mean(x))
    n = len(y)
    seg_len = min(nperseg, n)
    if seg_len < 16:
        return np.array([0.0]), np.array([1e-12])
    step = max(seg_len // 2, 1)
    win = np.hanning(seg_len)
    win_norm = float(np.sum(win**2))
    acc = np.zeros(seg_len // 2 + 1, dtype=np.float64)
    k = 0
    for start in range(0, n - seg_len + 1, step):
        seg = y[start : start + seg_len] * win
        spec = np.fft.rfft(seg)
        acc += (np.abs(spec) ** 2) / (fs * win_norm)
        k += 1
    if k == 0:
        seg = y[:seg_len] * win
        spec = np.fft.rfft(seg)
        acc = (np.abs(spec) ** 2) / (fs * win_norm)
        k = 1
    psd = acc / k
    if len(psd) > 2:
        psd[1:-1] *= 2.0
    freqs = np.fft.rfftfreq(seg_len, d=1.0 / fs)
    return freqs, np.maximum(psd, 1e-12)


# =============================================================================
# Fig A1: 2-End StallGuard4 Homing & Mechanical Span Repeatability
# =============================================================================
def make_fig_a1_homing(record_dir: Path, summary: dict) -> Path:
    df = pl.read_csv(record_dir / "phase_a1_homing_repeatability.csv")
    a1 = summary["phase_a1_homing"]
    cal = summary["calibrated_workspace"]

    fig = plt.figure(figsize=(14.8, 9.2), dpi=200)
    gs = fig.add_gridspec(
        2, 2, hspace=0.38, wspace=0.26, left=0.065, right=0.945, top=0.885, bottom=0.075
    )

    # Filter Cycle #1 rows for waveform panels A & B
    c1 = df.filter(pl.col("phase_tag").str.starts_with("HOME1"))
    if c1.height < 50:
        c1 = df
    t1 = c1["t_s"].to_numpy()
    t1 = t1 - t1[0]
    zp_mm = c1["z_pos_ustep"].to_numpy() * Z_MM_PER_USTEP
    xp_mm = c1["x_pos_ustep"].to_numpy() * X_MM_PER_USTEP
    zsg = c1["z_sg4"].to_numpy()
    xsg = c1["x_sg4"].to_numpy()

    # Panel A: Cycle #1 Sequential Homing Position Trajectory (Z MAX->MIN, X MIN->MAX)
    ax = fig.add_subplot(gs[0, 0])
    ax.plot(t1, zp_mm, color=CZ, lw=1.6, label="Z Position (mm, T8x8 @ 12 mm/s)")
    ax.plot(t1, xp_mm, color=CX, lw=1.6, label="X Position (mm, GT2 @ 60 mm/s)")
    ax.set_xlabel("Cycle #1 Hardware DWT Time (s)")
    ax.set_ylabel("Stepgen Position (mm)")
    ax.set_ylim(-15.0, 265.0)
    ax.set_title("A. Cycle #1 Sequential 2-End StallGuard4 Homing Trajectory")
    ax.legend(loc="upper left", fontsize=8.2)
    add_callout(
        ax,
        f"Z travel: {cal['Z']['travel_mm']:.2f} mm (soft {cal['Z']['soft_min_mm']:.1f}..{cal['Z']['soft_max_mm']:.1f})\n"
        f"X travel: {cal['X']['travel_mm']:.2f} mm (soft {cal['X']['soft_min_mm']:.1f}..{cal['X']['soft_max_mm']:.1f})",
        x=0.02,
        y=0.04,
        ha="left",
        va="bottom",
    )

    # Panel B: 500 Hz StallGuard4 Signatures Across All 4 Hard-Stop Impacts (Cycle #1)
    ax = fig.add_subplot(gs[0, 1])
    ax.plot(t1, zsg, color=CZ, lw=1.1, alpha=0.92, label="Z SG4_RESULT (600 mA home)")
    ax.plot(t1, xsg, color=CX, lw=1.1, alpha=0.88, label="X SG4_RESULT (500 mA home)")
    ax.set_ylim(-15, 535)
    ax.set_xlabel("Cycle #1 Hardware DWT Time (s)")
    ax.set_ylabel("TMC2240 StallGuard4 (0..510)")
    ax.set_title("B. 500 Hz StallGuard4 Cruise-to-Hard-Stop Impact Signatures")
    ax.legend(loc="upper right", fontsize=8.2)

    sgs = a1["cycles"][0].get("rtt_sg4_seeks", {})
    lines = []
    for k, lbl in (
        ("Z_UP", "Z UP"),
        ("Z_DOWN", "Z DN"),
        ("X_MIN", "X MIN"),
        ("X_MAX", "X MAX"),
    ):
        if k in sgs:
            v = sgs[k]
            lines.append(
                f"{lbl}: {v['free_mean']:.0f} -> {v['impact_min']} (-{v['drop_pct']:.0f}%)"
            )
    if lines:
        add_callout(
            ax,
            "Free-run -> Impact min:\n" + "\n".join(lines),
            x=0.02,
            y=0.04,
            ha="left",
            va="bottom",
            fontsize=7.8,
        )

    # Panel C: 3x Homing Span Repeatability (Deviation from Mean in um)
    ax = fig.add_subplot(gs[1, 0])
    rep = a1["repeatability"]
    z_tr = np.array(rep["Z"]["travel_enc_mm"], dtype=float)
    x_tr = np.array(rep["X"]["travel_enc_mm"], dtype=float)
    n_c = max(len(z_tr), len(x_tr), 1)
    xs = np.arange(1, n_c + 1)
    w = 0.34
    z_dev = (z_tr - np.mean(z_tr)) * 1000.0 if len(z_tr) else np.zeros(n_c)
    x_dev = (x_tr - np.mean(x_tr)) * 1000.0 if len(x_tr) else np.zeros(n_c)
    ax.axhline(0.0, color=GRAY, lw=0.9)
    b1 = ax.bar(
        xs - w / 2,
        x_dev,
        width=w,
        color=CX,
        label=f"X Span Dev (mean {rep['X']['travel_mean_mm']:.2f} mm)",
    )
    b2 = ax.bar(
        xs + w / 2,
        z_dev,
        width=w,
        color=CZ,
        label=f"Z Span Dev (mean {rep['Z']['travel_mean_mm']:.2f} mm)",
    )
    for bars, col_t in ((b1, CX_DK), (b2, CZ_DK)):
        for r in bars:
            v = r.get_height()
            ax.text(
                r.get_x() + r.get_width() / 2.0,
                v + (6.0 if v >= 0 else -12.0),
                f"{v:+.0f}",
                ha="center",
                va="bottom" if v >= 0 else "top",
                fontsize=8.0,
                color=col_t,
                fontweight="bold",
            )
    lim = max(float(np.max(np.abs(np.concatenate([x_dev, z_dev])))) * 1.45, 80.0)
    ax.set_ylim(-lim, lim)
    ax.set_xticks(xs)
    ax.set_xticklabels([f"Home #{i}" for i in xs])
    ax.set_ylabel("Travel Deviation from Mean (µm)")
    ax.set_title("C. 3\u00d7 Sensorless Homing Mechanical Span Repeatability")
    ax.legend(loc="upper right", fontsize=8.0)
    add_callout(
        ax,
        f"X std = {rep['X']['travel_std_um']:.1f} µm (range {rep['X']['travel_range_um']:.1f} µm)\n"
        f"Z std = {rep['Z']['travel_std_um']:.1f} µm (range {rep['Z']['travel_range_um']:.1f} µm)",
        x=0.02,
        y=0.04,
        ha="left",
        va="bottom",
    )

    # Panel D: Auto-Calibrated Encoder Ratio & Encoder-vs-Command Travel Audit
    ax = fig.add_subplot(gs[1, 1])
    x_enc = rep["X"]["travel_enc_mm"]
    x_cmd = rep["X"]["travel_cmd_mm"]
    z_enc = rep["Z"]["travel_enc_mm"]
    z_cmd = rep["Z"]["travel_cmd_mm"]
    cats = ["X Encoder", "X Stepgen", "Z Encoder", "Z Stepgen"]
    vals = [
        float(np.mean(x_enc)) if x_enc else 0.0,
        float(np.mean(x_cmd)) if x_cmd else 0.0,
        float(np.mean(z_enc)) if z_enc else 0.0,
        float(np.mean(z_cmd)) if z_cmd else 0.0,
    ]
    cols = [CX, CX_LT, CZ, CZ_LT]
    bars = ax.bar(np.arange(4), vals, width=0.55, color=cols)
    for b, v in zip(bars, vals, strict=False):
        ax.text(
            b.get_x() + b.get_width() / 2.0,
            v + max(vals) * 0.02,
            f"{v:.2f} mm",
            ha="center",
            va="bottom",
            fontsize=8.3,
            color=NAVY,
            fontweight="bold",
        )
    ax.set_ylim(0, max(vals) * 1.24 if max(vals) > 0 else 100.0)
    ax.set_xticks(np.arange(4))
    ax.set_xticklabels(cats)
    ax.set_ylabel("Measured Mechanical Travel (mm)")
    ax.set_title("D. Encoder vs Stepgen Travel Agreement & Calibration Ratios")
    add_callout(
        ax,
        f"Auto-calibrated ratios (nominal 1.2800 cnt/ustep):\n"
        f"  X = {rep['X']['enc_ratio_mean']:+.4f} cnt/ustep ({abs(rep['X']['enc_ratio_mean']) / 1.28 * 100:.2f}%)\n"
        f"  Z = {rep['Z']['enc_ratio_mean']:+.4f} cnt/ustep ({abs(rep['Z']['enc_ratio_mean']) / 1.28 * 100:.2f}%)\n"
        f"Samples: {a1['timing']['samples']:,} @ {a1['timing']['effective_hz']:.1f} Hz | drops = {a1['timing']['fw_drop']}",
        x=0.98,
        y=0.96,
        ha="right",
        va="top",
        fontsize=7.9,
    )

    add_header(
        fig,
        "Phase A1 \u2014 2-End StallGuard4 Homing & Mechanical Span Repeatability (3\u00d7 Cycles)",
        hw_subtitle(
            summary,
            f"N = {a1['timing']['samples']:,} | fw_drop = {a1['timing']['fw_drop']}",
        ),
    )
    out = record_dir / "fig_a1_homing_repeatability.png"
    fig.savefig(out, dpi=200)
    plt.close(fig)
    return out


# =============================================================================
# Fig A2: Loaded Full-Stroke Closed-Loop Tracking, Gravity & Backlash
# =============================================================================
def make_fig_a2_closed_loop(record_dir: Path, summary: dict) -> Path:
    df = pl.read_csv(record_dir / "phase_a2_closed_loop_tracking.csv")
    a2 = summary["phase_a2_closed_loop"]
    cal = summary["calibrated_workspace"]

    fig = plt.figure(figsize=(14.8, 9.2), dpi=200)
    gs = fig.add_gridspec(
        2, 2, hspace=0.38, wspace=0.26, left=0.065, right=0.945, top=0.885, bottom=0.075
    )

    t = df["t_s"].to_numpy()
    zp_mm = df["z_pos_ustep"].to_numpy() * Z_MM_PER_USTEP
    xp_mm = df["x_pos_ustep"].to_numpy() * X_MM_PER_USTEP

    # Panel A: Full-Stroke & Bidirectional Midpoint Trajectories (Z then X)
    ax = fig.add_subplot(gs[0, 0])
    ax.plot(t, zp_mm, color=CZ, lw=1.5, label="Z Closed-Loop Position (mm)")
    ax.plot(t, xp_mm, color=CX, lw=1.5, label="X Closed-Loop Position (mm)")
    ax.set_xlabel("Hardware DWT Time (s)")
    ax.set_ylabel("Position (mm)")
    ax.set_ylim(-15.0, 255.0)
    ax.set_title("A. Full-Stroke & 3\u00d7 Bidirectional Midpoint Closed-Loop Sequence")
    ax.legend(loc="upper right", fontsize=8.2)
    dx_tr = a2.get("diag_after", {}).get("X", {})
    dz_tr = a2.get("diag_after", {}).get("Z", {})
    z_u0 = a2["gravity_asymmetry_Z"].get("UP", {})
    z_d0 = a2["gravity_asymmetry_Z"].get("DOWN", {})
    x_p0 = a2["direction_asymmetry_X"].get("POS", {})
    x_n0 = a2["direction_asymmetry_X"].get("NEG", {})
    z_pk = max(z_u0.get("peak_lag_mm", 0.0), z_d0.get("peak_lag_mm", 0.0))
    x_pk = max(x_p0.get("peak_lag_mm", 0.0), x_n0.get("peak_lag_mm", 0.0))
    add_callout(
        ax,
        "500 Hz RTT closed-loop tracking (steady \u03c3 / peak lag):\n"
        f"  Z: {z_u0.get('pos_err_std_um', 0):.2f} UP / {z_d0.get('pos_err_std_um', 0):.2f} DN µm RMS (peak {z_pk:.3f} mm)\n"
        f"  X: {x_p0.get('pos_err_std_um', 0):.1f} +X / {x_n0.get('pos_err_std_um', 0):.1f} -X µm RMS (peak {x_pk:.3f} mm)",
        x=0.02,
        y=0.04,
        ha="left",
        va="bottom",
        fontsize=7.8,
    )

    # Panel B: Gravity & Directional SG4 Asymmetry (Z UP vs DOWN, X POS vs NEG)
    ax = fig.add_subplot(gs[0, 1])
    z_up = a2["gravity_asymmetry_Z"].get("UP", {})
    z_dn = a2["gravity_asymmetry_Z"].get("DOWN", {})
    x_pos = a2["direction_asymmetry_X"].get("POS", {})
    x_neg = a2["direction_asymmetry_X"].get("NEG", {})

    labels = [
        "Z UP\n(vs gravity)",
        "Z DOWN\n(with gravity)",
        "X +POS\n(away post)",
        "X -NEG\n(toward post)",
    ]
    sg_means = [
        z_up.get("sg4_mean", 0.0),
        z_dn.get("sg4_mean", 0.0),
        x_pos.get("sg4_mean", 0.0),
        x_neg.get("sg4_mean", 0.0),
    ]
    sg_stds = [
        z_up.get("sg4_std", 0.0),
        z_dn.get("sg4_std", 0.0),
        x_pos.get("sg4_std", 0.0),
        x_neg.get("sg4_std", 0.0),
    ]
    pe_um = [
        z_up.get("pos_err_std_um", 0.0),
        z_dn.get("pos_err_std_um", 0.0),
        x_pos.get("pos_err_std_um", 0.0),
        x_neg.get("pos_err_std_um", 0.0),
    ]
    xs = np.arange(4)
    cols = [CZ_DK, CZ_LT, CX_DK, CX_LT]
    bars = ax.bar(
        xs, sg_means, yerr=sg_stds, capsize=4, width=0.52, color=cols, ecolor=SLATE
    )
    for b, v, p_u in zip(bars, sg_means, pe_um, strict=False):
        ax.text(
            b.get_x() + b.get_width() / 2.0,
            v + 18.0,
            f"SG4={v:.0f}\n(\u03c3={p_u:.1f}µm)",
            ha="center",
            va="bottom",
            fontsize=7.8,
            color=NAVY,
            fontweight="bold",
        )
    ax.set_ylim(0, max(sg_means + [200.0]) * 1.52)
    ax.set_xticks(xs)
    ax.set_xticklabels(labels, fontsize=8.4)
    ax.set_ylabel("Steady-State StallGuard4 (mean ± 1\u03c3)")
    ax.set_title("B. Gravity Load Asymmetry (Z UP vs DN) & Belt Symmetry (X)")
    dz_sg = z_dn.get("sg4_mean", 0.0) - z_up.get("sg4_mean", 0.0)
    dx_sg = x_pos.get("sg4_mean", 0.0) - x_neg.get("sg4_mean", 0.0)
    add_callout(
        ax,
        f"Z gravity \u0394SG4 (DN - UP) = {dz_sg:+.1f}\nX directional \u0394SG4 (+X - -X) = {dx_sg:+.1f}",
        x=0.98,
        y=0.96,
        ha="right",
        va="top",
        fontsize=8.0,
    )

    # Panel C: Bidirectional Midpoint Backlash & Repeatability (um)
    ax = fig.add_subplot(gs[1, 0])
    bl = a2["backlash_midpoint"]
    cats = [
        "X Unidir \u03c3\n(from LOW)",
        "X Unidir \u03c3\n(from HIGH)",
        "X Bidir\nHysteresis",
        "Z Unidir \u03c3\n(from LOW)",
        "Z Unidir \u03c3\n(from HIGH)",
        "Z Bidir\nHysteresis",
    ]
    vals = [
        bl["X"]["unidir_lo_std_um"],
        bl["X"]["unidir_hi_std_um"],
        bl["X"]["bidir_hysteresis_um"],
        bl["Z"]["unidir_lo_std_um"],
        bl["Z"]["unidir_hi_std_um"],
        bl["Z"]["bidir_hysteresis_um"],
    ]
    cols = [CX_LT, CX_LT, CX_DK, CZ_LT, CZ_LT, CZ_DK]
    bars = ax.bar(np.arange(6), vals, width=0.58, color=cols)
    for b, v in zip(bars, vals, strict=False):
        ax.text(
            b.get_x() + b.get_width() / 2.0,
            v + max(vals + [10.0]) * 0.025,
            f"{v:.1f} µm",
            ha="center",
            va="bottom",
            fontsize=8.0,
            color=NAVY,
            fontweight="bold",
        )
    ax.set_ylim(0, max(vals + [20.0]) * 1.28)
    ax.set_xticks(np.arange(6))
    ax.set_xticklabels(cats, fontsize=7.8)
    ax.set_ylabel("AS5600 Midpoint Error / Hysteresis (µm)")
    ax.set_title(
        "C. 3\u00d7 Bidirectional Midpoint Repeatability & Mechanical Backlash"
    )
    add_callout(
        ax,
        f"X midpoint backlash: {bl['X']['bidir_hysteresis_um']:.1f} µm (GT2 belt + trim)\n"
        f"Z midpoint backlash: {bl['Z']['bidir_hysteresis_um']:.1f} µm (T8x8 nut + gravity preload)",
        x=0.98,
        y=0.96,
        ha="right",
        va="top",
        fontsize=7.9,
    )

    # Panel D: Spatial AS5600 Magnet Flux (MAG) & AGC Across Full Stroke
    ax = fig.add_subplot(gs[1, 1])
    x_mag = df["x_mag"].to_numpy()
    z_mag = df["z_mag"].to_numpy()
    x_agc = df["x_agc"].to_numpy()
    z_agc = df["z_agc"].to_numpy()
    ax.plot(
        t,
        x_mag,
        color=CX,
        lw=1.2,
        label=f"X AS5600 MAG ({int(np.min(x_mag))}..{int(np.max(x_mag))})",
    )
    ax.plot(
        t,
        z_mag,
        color=CZ,
        lw=1.2,
        label=f"Z AS5600 MAG ({int(np.min(z_mag))}..{int(np.max(z_mag))})",
    )
    ax.set_xlabel("Hardware DWT Time (s)")
    ax.set_ylabel("AS5600 Magnitude (ADC counts)")
    ax2 = ax.twinx()
    ax2.grid(False)
    ax2.plot(
        t,
        x_agc,
        "--",
        color=CX_LT,
        lw=1.0,
        label=f"X AGC ({int(np.min(x_agc))}..{int(np.max(x_agc))})",
    )
    ax2.plot(
        t,
        z_agc,
        "--",
        color=CZ_LT,
        lw=1.0,
        label=f"Z AGC ({int(np.min(z_agc))}..{int(np.max(z_agc))})",
    )
    ax2.set_ylabel("AS5600 AGC (0..255)", color=SLATE)
    ax2.set_ylim(0, 140)
    h1, l1 = ax.get_legend_handles_labels()
    h2, l2 = ax2.get_legend_handles_labels()
    ax.legend(h1 + h2, l1 + l2, loc="lower left", fontsize=7.6, ncol=2)
    ax.set_title("D. Full-Stroke AS5600 Magnet Flux (MAG) & AGC Stability")
    add_callout(
        ax,
        f"X span: {cal['X']['soft_min_mm']:.1f}..{cal['X']['soft_max_mm']:.1f} mm | I2C err = {dx_tr.get('as5600', {}).get('errors', 0)}\n"
        f"Z span: {cal['Z']['soft_min_mm']:.1f}..{cal['Z']['soft_max_mm']:.1f} mm | I2C err = {dz_tr.get('as5600', {}).get('errors', 0)}",
        x=0.98,
        y=0.96,
        ha="right",
        va="top",
        fontsize=7.8,
    )

    add_header(
        fig,
        "Phase A2 \u2014 Loaded Full-Stroke Closed-Loop Tracking, Gravity Asymmetry & Backlash",
        hw_subtitle(
            summary,
            f"N = {a2['timing']['samples']:,} | fw_drop = {a2['timing']['fw_drop']}",
        ),
    )
    out = record_dir / "fig_a2_closed_loop_tracking.png"
    fig.savefig(out, dpi=200)
    plt.close(fig)
    return out


# =============================================================================
# Fig A3: Loaded Speed & Acceleration Envelope
# =============================================================================
def make_fig_a3_envelope(record_dir: Path, summary: dict) -> Path:
    df = pl.read_csv(record_dir / "phase_a3_loaded_speed_envelope.csv")
    a3 = summary["phase_a3_speed_envelope"]
    x_env = a3.get("X_envelope", [])
    z_env = a3.get("Z_envelope", [])

    fig = plt.figure(figsize=(14.8, 9.2), dpi=200)
    gs = fig.add_gridspec(
        2, 2, hspace=0.38, wspace=0.26, left=0.065, right=0.945, top=0.885, bottom=0.075
    )

    def by_dir(recs: list[dict], d: str) -> tuple[np.ndarray, list[dict]]:
        sub = [r for r in recs if r.get("dir") == d and r.get("n_steady", 0) > 0]
        return np.array([r["speed_mm_s"] for r in sub], dtype=float), sub

    # Panel A: Loaded Dynamic Tracking Error (um RMS) vs Linear Speed
    ax = fig.add_subplot(gs[0, 0])
    xv_p, xr_p = by_dir(x_env, "POS")
    xv_n, xr_n = by_dir(x_env, "NEG")
    if len(xv_p):
        ax.plot(
            xv_p,
            [r["pos_err_std_um"] for r in xr_p],
            "o-",
            color=CX,
            lw=1.6,
            label="X +POS (GT2, µm RMS)",
        )
    if len(xv_n):
        ax.plot(
            xv_n,
            [r["pos_err_std_um"] for r in xr_n],
            "s--",
            color=CX_LT,
            lw=1.3,
            label="X -NEG (GT2, µm RMS)",
        )
    ax.set_xlabel("X Linear Speed (mm/s)")
    ax.set_ylabel("X Steady-State Tracking Error \u03c3 (µm)", color=CX_DK)
    ax.tick_params(axis="y", colors=CX_DK)

    ax2 = ax.twinx()
    ax2.grid(False)
    zv_u, zr_u = by_dir(z_env, "UP")
    zv_d, zr_d = by_dir(z_env, "DN")
    # Plot Z on top x-axis? Better: scale Z speed x8 to share x-axis visually or plot vs motor RPM!
    # Plotting vs motor RPM (deg/s) lets X and Z share the EXACT same horizontal axis cleanly!
    ax.clear()
    ax2.remove()
    if len(xv_p):
        ax.plot(
            [r["speed_dps"] / 6.0 for r in xr_p],
            [r["pos_err_std_deg"] for r in xr_p],
            "o-",
            color=CX,
            lw=1.6,
            label="X +POS (deg RMS)",
        )
    if len(xv_n):
        ax.plot(
            [r["speed_dps"] / 6.0 for r in xr_n],
            [r["pos_err_std_deg"] for r in xr_n],
            "s--",
            color=CX_LT,
            lw=1.3,
            label="X -NEG (deg RMS)",
        )
    if len(zv_u):
        ax.plot(
            [r["speed_dps"] / 6.0 for r in zr_u],
            [r["pos_err_std_deg"] for r in zr_u],
            "^-",
            color=CZ,
            lw=1.6,
            label="Z UP (deg RMS)",
        )
    if len(zv_d):
        ax.plot(
            [r["speed_dps"] / 6.0 for r in zr_d],
            [r["pos_err_std_deg"] for r in zr_d],
            "v--",
            color=CZ_LT,
            lw=1.3,
            label="Z DOWN (deg RMS)",
        )
    ax.axvline(90.0, color=C_AMBER, ls=":", lw=1.2, label="Unloaded 90 RPM resonance")
    ax.set_xlabel("Motor Shaft Speed (RPM)")
    ax.set_ylabel("Steady-State Shaft Tracking Error \u03c3 (deg)")
    ax.set_title("A. Loaded Shaft Tracking Error vs Speed (X & Z, Same RPM Axis)")
    ax.legend(loc="upper left", fontsize=7.8, ncol=2)
    faults = a3.get("faults", [])
    if faults:
        f_txt = "\n".join(
            f"Limit hit: {f.get('axis')} @ {f.get('speed_mm_s')} mm/s ({f.get('dir')})"
            for f in faults
        )
        add_callout(ax, f_txt, x=0.98, y=0.04, ha="right", va="bottom", warn=True)
    else:
        add_callout(
            ax,
            "ZERO step-loss faults across entire envelope\n"
            f"X up to {max([r['speed_mm_s'] for r in x_env] + [0]):.0f} mm/s | Z up to {max([r['speed_mm_s'] for r in z_env] + [0]):.0f} mm/s",
            x=0.98,
            y=0.04,
            ha="right",
            va="bottom",
        )

    # Panel B: Loaded StallGuard4 (SG4) vs Speed (X & Z, Directional)
    ax = fig.add_subplot(gs[0, 1])
    if len(xv_p):
        ax.plot(
            [r["speed_dps"] / 6.0 for r in xr_p],
            [r["sg4_mean"] for r in xr_p],
            "o-",
            color=CX,
            lw=1.6,
            label="X +POS SG4",
        )
    if len(xv_n):
        ax.plot(
            [r["speed_dps"] / 6.0 for r in xr_n],
            [r["sg4_mean"] for r in xr_n],
            "s--",
            color=CX_LT,
            lw=1.3,
            label="X -NEG SG4",
        )
    if len(zv_u):
        ax.plot(
            [r["speed_dps"] / 6.0 for r in zr_u],
            [r["sg4_mean"] for r in zr_u],
            "^-",
            color=CZ,
            lw=1.6,
            label="Z UP SG4 (vs gravity)",
        )
    if len(zv_d):
        ax.plot(
            [r["speed_dps"] / 6.0 for r in zr_d],
            [r["sg4_mean"] for r in zr_d],
            "v--",
            color=CZ_LT,
            lw=1.3,
            label="Z DN SG4 (with gravity)",
        )
    ax.set_xlabel("Motor Shaft Speed (RPM)")
    ax.set_ylabel("Steady-State StallGuard4 (SG4_RESULT)")
    ax.set_title("B. Loaded StallGuard4 Load Signature vs Speed & Direction")
    ax.legend(loc="best", fontsize=8.0, ncol=2)

    # Panel C: Peak Transient Lag (deg) vs 2-Fullstep Watchdog Threshold (3.6 deg)
    ax = fig.add_subplot(gs[1, 0])
    if len(xv_p):
        ax.plot(
            [r["speed_dps"] / 6.0 for r in xr_p],
            [r["peak_lag_deg"] for r in xr_p],
            "o-",
            color=CX,
            lw=1.6,
            label="X +POS Peak Lag (deg)",
        )
    if len(xv_n):
        ax.plot(
            [r["speed_dps"] / 6.0 for r in xr_n],
            [r["peak_lag_deg"] for r in xr_n],
            "s--",
            color=CX_LT,
            lw=1.3,
            label="X -NEG Peak Lag (deg)",
        )
    if len(zv_u):
        ax.plot(
            [r["speed_dps"] / 6.0 for r in zr_u],
            [r["peak_lag_deg"] for r in zr_u],
            "^-",
            color=CZ,
            lw=1.6,
            label="Z UP Peak Lag (deg)",
        )
    if len(zv_d):
        ax.plot(
            [r["speed_dps"] / 6.0 for r in zr_d],
            [r["peak_lag_deg"] for r in zr_d],
            "v--",
            color=CZ_LT,
            lw=1.3,
            label="Z DN Peak Lag (deg)",
        )
    ax.axhline(
        3.6,
        color=C_RED,
        ls="--",
        lw=1.3,
        label="Firmware STEP_LOSS Limit (2 fullsteps = 3.6°)",
    )
    ax.set_xlabel("Motor Shaft Speed (RPM)")
    ax.set_ylabel("Peak Transient Shaft Lag (deg)")
    ax.set_title("C. Peak Accel/Cruise Lag vs Closed-Loop Watchdog Limit")
    ax.legend(loc="upper left", fontsize=7.8)

    # Panel D: Peak-Speed Loaded Velocity & SG4 Waveform (highest completed X & Z leg)
    ax = fig.add_subplot(gs[1, 1])
    ok_x = [r for r in x_env if r.get("ok")]
    ok_z = [r for r in z_env if r.get("ok")]
    top_x_tag = f"X_{int(ok_x[-1]['speed_mm_s'])}mms_{ok_x[-1]['dir']}" if ok_x else ""
    top_z_tag = f"Z_{int(ok_z[-1]['speed_mm_s'])}mms_{ok_z[-1]['dir']}" if ok_z else ""
    sx = df.filter(pl.col("phase_tag") == top_x_tag) if top_x_tag else pl.DataFrame()
    sz = df.filter(pl.col("phase_tag") == top_z_tag) if top_z_tag else pl.DataFrame()
    if sx.height > 10:
        tx = sx["t_s"].to_numpy()
        tx = tx - tx[0]
        ax.plot(
            tx,
            np.abs(sx["x_vel_dps"].to_numpy()) / 6.0,
            color=CX,
            lw=1.5,
            label=f"X Speed ({int(ok_x[-1]['speed_mm_s'])} mm/s, RPM)",
        )
    if sz.height > 10:
        tz = sz["t_s"].to_numpy()
        tz = tz - tz[0]
        ax.plot(
            tz,
            np.abs(sz["z_vel_dps"].to_numpy()) / 6.0,
            color=CZ,
            lw=1.5,
            label=f"Z Speed ({int(ok_z[-1]['speed_mm_s'])} mm/s, RPM)",
        )
    ax.set_xlabel("Move Time from Trigger (s)")
    ax.set_ylabel("AS5600 PLL Speed (RPM)")
    ax2 = ax.twinx()
    ax2.grid(False)
    if sx.height > 10:
        ax2.plot(tx, sx["x_sg4"].to_numpy(), ":", color=CX_DK, lw=1.2, label="X SG4")
    if sz.height > 10:
        ax2.plot(tz, sz["z_sg4"].to_numpy(), ":", color=CZ_DK, lw=1.2, label="Z SG4")
    ax.set_ylim(-15.0, 500.0)
    ax2.set_ylim(0.0, 620.0)
    ax2.set_ylabel("StallGuard4 (SG4_RESULT)", color=SLATE)
    h1, l1 = ax.get_legend_handles_labels()
    h2, l2 = ax2.get_legend_handles_labels()
    ax.legend(h1 + h2, l1 + l2, loc="upper right", fontsize=7.8)
    ax.set_title("D. Peak-Speed Loaded Move Profile (PLL Velocity & SG4)")

    add_header(
        fig,
        "Phase A3 \u2014 Loaded Speed & Acceleration Envelope (Inside Calibrated Soft Limits)",
        hw_subtitle(
            summary,
            f"N = {a3['timing']['samples']:,} | fw_drop = {a3['timing']['fw_drop']}",
        ),
    )
    out = record_dir / "fig_a3_loaded_speed_envelope.png"
    fig.savefig(out, dpi=200)
    plt.close(fig)
    return out


# =============================================================================
# Fig A4: Coordinated 3-Axis Pick-and-Place Cycles (X + Z + R)
# =============================================================================
def make_fig_a4_pick_place(record_dir: Path, summary: dict) -> Path:
    df = pl.read_csv(record_dir / "phase_a4_3axis_pick_place.csv")
    a4 = summary["phase_a4_pick_place"]

    fig = plt.figure(figsize=(14.8, 9.2), dpi=200)
    gs = fig.add_gridspec(
        2, 2, hspace=0.38, wspace=0.26, left=0.065, right=0.945, top=0.885, bottom=0.075
    )

    t = df["t_s"].to_numpy()
    xp_mm = df["x_pos_ustep"].to_numpy() * X_MM_PER_USTEP
    zp_mm = df["z_pos_ustep"].to_numpy() * Z_MM_PER_USTEP
    rp_deg = df["r_pos_ustep"].to_numpy() * DEG_PER_USTEP

    # Panel A: Synchronized 3-Axis Pick-and-Place Trajectory
    ax = fig.add_subplot(gs[0, 0])
    ax.plot(t, xp_mm, color=CX, lw=1.4, label="X Position (mm)")
    ax.plot(t, zp_mm, color=CZ, lw=1.4, label="Z Position (mm)")
    ax.set_xlabel("Hardware DWT Time (s)")
    ax.set_ylabel("Linear Axis Position (mm)")
    ax2 = ax.twinx()
    ax2.grid(False)
    ax2.plot(t, rp_deg, color=CR, lw=1.3, alpha=0.88, label="R Orientation (deg)")
    ax2.set_ylabel("R Axis Angle (deg)", color=CR)
    ax2.tick_params(axis="y", colors=CR)
    h1, l1 = ax.get_legend_handles_labels()
    h2, l2 = ax2.get_legend_handles_labels()
    ax.legend(h1 + h2, l1 + l2, loc="upper right", fontsize=7.9)
    ax.set_title("A. Coordinated 3-Axis Pick-and-Place Trajectory (6 Cycles)")

    # Panel B: Cycle Time Breakdown & Throughput
    ax = fig.add_subplot(gs[0, 1])
    cts = a4.get("cycle_times_s", [])
    xs = np.arange(1, len(cts) + 1)
    bars = ax.bar(xs, cts, width=0.52, color=CX, label="Full Pick-and-Place Cycle (s)")
    mean_ct = a4.get("mean_cycle_time_s", 0.0)
    if mean_ct > 0:
        ax.axhline(
            mean_ct,
            color=C_AMBER,
            ls="--",
            lw=1.4,
            label=f"Mean = {mean_ct:.2f} s ({a4.get('throughput_picks_per_min', 0):.1f} picks/min)",
        )
    for b, v in zip(bars, cts, strict=False):
        ax.text(
            b.get_x() + b.get_width() / 2.0,
            v + 0.12,
            f"{v:.2f}s",
            ha="center",
            va="bottom",
            fontsize=8.2,
            color=NAVY,
            fontweight="bold",
        )
    ax.set_ylim(0, max(cts + [5.0]) * 1.44)
    ax.set_xticks(xs)
    ax.set_xticklabels([f"Cyc {i}" for i in xs])
    ax.set_ylabel("Cycle Duration (s)")
    ax.set_title("B. Pick-and-Place Cycle Time & Production Throughput")
    ax.legend(loc="upper right", fontsize=8.0)
    add_callout(
        ax,
        f"R-axis moves logged: {a4.get('rot_moves_logged', 0)} | All MSCNT err == 0: {a4.get('all_mscnt_zero')}\n"
        f"R die temp: {a4.get('r_temp_pre_c', 0):.1f} -> {a4.get('r_temp_post_c', 0):.1f} °C",
        x=0.02,
        y=0.96,
        ha="left",
        va="top",
        fontsize=7.9,
    )

    # Panel C: 3-Axis Simultaneous StallGuard4 Traces (X, Z, R)
    ax = fig.add_subplot(gs[1, 0])
    ax.plot(t, df["x_sg4"].to_numpy(), color=CX, lw=1.0, alpha=0.85, label="X SG4")
    ax.plot(t, df["z_sg4"].to_numpy(), color=CZ, lw=1.0, alpha=0.85, label="Z SG4")
    ax.plot(
        t, df["r_sg4"].to_numpy(), color=CR, lw=1.1, alpha=0.90, label="R SG4 (TIM23)"
    )
    ax.set_ylim(-15, 535)
    ax.set_xlabel("Hardware DWT Time (s)")
    ax.set_ylabel("TMC2240 StallGuard4 (0..510)")
    ax.set_title("C. Concurrent 3-Axis StallGuard4 Telemetry During Pick-and-Place")
    ax.legend(loc="upper right", fontsize=8.0, ncol=3)

    # Panel D: 24 V Supply Rail Sag & Cross-Axis Coupling Audit
    ax = fig.add_subplot(gs[1, 1])
    vm_v = df["vm_mv"].to_numpy() / 1000.0
    ax.plot(t, vm_v, color=C_VM, lw=1.3, label="24 V Bus Rail VM (V)")
    ax.axhline(24.0, color=GRAY, ls=":", lw=0.9, label="Nominal 24.0 V")
    vmin, vmax = float(np.min(vm_v)), float(np.max(vm_v))
    pad = max((vmax - vmin) * 0.5, 0.15)
    ax.set_ylim(vmin - pad, vmax + pad * 1.3)
    ax.set_xlabel("Hardware DWT Time (s)")
    ax.set_ylabel("Bus Voltage VM (V)")
    ax.set_title("D. 3-Axis Simultaneous 24 V Rail Integrity & Cross-Axis Coupling")
    ax.legend(loc="upper right", fontsize=8.0)
    cc = a4.get("cross_axis_coupling_deg_std", {})
    add_callout(
        ax,
        f"VM range: {a4['vm_mv']['min'] / 1000:.2f} .. {a4['vm_mv']['max'] / 1000:.2f} V (mean {a4['vm_mv']['mean'] / 1000:.2f} V)\n"
        f"Cross-axis stationary coupling \u03c3:\n"
        f"  Z during X move: {cc.get('Z_during_X_move', 0):.4f}° ({cc.get('Z_during_X_move', 0) * Z_MM_PER_REV / 360 * 1000:.1f} µm)\n"
        f"  X during Z move: {cc.get('X_during_Z_move', 0):.4f}° ({cc.get('X_during_Z_move', 0) * X_MM_PER_REV / 360 * 1000:.1f} µm)",
        x=0.02,
        y=0.04,
        ha="left",
        va="bottom",
        fontsize=7.9,
    )

    add_header(
        fig,
        "Phase A4 \u2014 Coordinated 3-Axis Pick-and-Place Cycles (X + Z + R)",
        hw_subtitle(
            summary,
            f"N = {a4['timing']['samples']:,} | fw_drop = {a4['timing']['fw_drop']}",
        ),
    )
    out = record_dir / "fig_a4_3axis_pick_place.png"
    fig.savefig(out, dpi=200)
    plt.close(fig)
    return out


# =============================================================================
# Fig A5: 2-Minute Continuous Loaded 3-Axis Thermal & Endurance Soak
# =============================================================================
def make_fig_a5_thermal(record_dir: Path, summary: dict) -> Path:
    df = pl.read_csv(record_dir / "phase_a5_loaded_thermal_soak.csv")
    a5 = summary["phase_a5_thermal_soak"]
    tf = a5["thermal_fit"]

    fig = plt.figure(figsize=(14.8, 9.2), dpi=200)
    gs = fig.add_gridspec(
        2, 2, hspace=0.38, wspace=0.26, left=0.065, right=0.945, top=0.885, bottom=0.075
    )

    t = df["t_s"].to_numpy()
    xt = df["x_temp_c"].to_numpy()
    zt = df["z_temp_c"].to_numpy()

    # Panel A: Die Temperature Rise & Slow-Branch Plateau Fit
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
    ax.axhline(
        tf["X"]["projected_plateau_c"],
        color=CX_LT,
        ls="--",
        lw=1.1,
        label=f"X T\u221e = {tf['X']['projected_plateau_c']:.1f} °C (τ={tf['X']['tau_s']:.0f}s)",
    )
    ax.axhline(
        tf["Z"]["projected_plateau_c"],
        color=CZ_LT,
        ls="--",
        lw=1.1,
        label=f"Z T\u221e = {tf['Z']['projected_plateau_c']:.1f} °C (τ={tf['Z']['tau_s']:.0f}s)",
    )
    ax.axhline(120.0, color=C_RED, ls=":", lw=1.2, label="TMC2240 OTPW Limit (120 °C)")
    ax.set_ylim(min(float(np.min(xt)), float(np.min(zt))) - 4.0, 130.0)
    ax.set_xlabel("Soak Time (s)")
    ax.set_ylabel("Driver Die Temperature (°C)")
    ax.set_title("A. Loaded 3-Axis Die Thermal Rise & Steady-State Projection")
    ax.legend(loc="center right", fontsize=7.6)
    add_callout(
        ax,
        f"R die: {tf.get('R_temp_pre_c', 0):.1f} -> peak {tf.get('R_temp_peak_c', 0):.1f} -> {tf.get('R_temp_post_c', 0):.1f} °C\n"
        f"Margin to 120 °C OTPW: {120.0 - max(tf['X']['projected_plateau_c'], tf['Z']['projected_plateau_c']):.1f} °C",
        x=0.02,
        y=0.81,
        ha="left",
        va="top",
        fontsize=7.9,
    )

    # Panel B: Loaded SG4 Thermal Drift Across Cycles (X, Z UP, Z DN)
    ax = fig.add_subplot(gs[0, 1])
    cm = a5.get("cycle_metrics", [])
    ct = [c["t_s"] for c in cm]
    x_sg = [c["x_sg4_mean"] for c in cm]
    zu_sg = [c["z_up_sg4_mean"] for c in cm]
    zd_sg = [c["z_dn_sg4_mean"] for c in cm]
    if any(v is not None for v in x_sg):
        pts = [(ti, vi) for ti, vi in zip(ct, x_sg, strict=False) if vi is not None]
        ax.plot(
            [p[0] for p in pts],
            [p[1] for p in pts],
            "o-",
            color=CX,
            lw=1.5,
            ms=4.5,
            label="X Steady SG4 (150 mm/s)",
        )
    if any(v is not None for v in zu_sg):
        pts = [(ti, vi) for ti, vi in zip(ct, zu_sg, strict=False) if vi is not None]
        ax.plot(
            [p[0] for p in pts],
            [p[1] for p in pts],
            "^-",
            color=CZ_DK,
            lw=1.5,
            ms=4.5,
            label="Z UP Steady SG4 (20 mm/s)",
        )
    if any(v is not None for v in zd_sg):
        pts = [(ti, vi) for ti, vi in zip(ct, zd_sg, strict=False) if vi is not None]
        ax.plot(
            [p[0] for p in pts],
            [p[1] for p in pts],
            "v--",
            color=CZ_LT,
            lw=1.4,
            ms=4.5,
            label="Z DN Steady SG4 (20 mm/s)",
        )
    ax.set_xlabel("Soak Time (s)")
    ax.set_ylabel("Cycle-Mean StallGuard4 (SG4_RESULT)")
    ax.set_title("B. Loaded StallGuard4 Thermal Drift Across Continuous Cycles")
    ax.legend(loc="best", fontsize=8.0)

    # Panel C: AS5600 MAG & AGC Thermal Drift
    ax = fig.add_subplot(gs[1, 0])
    step = max(len(t) // 2500, 1)
    ax.plot(
        t[::step],
        df["x_mag"].to_numpy()[::step],
        color=CX,
        lw=1.1,
        label="X AS5600 MAG",
    )
    ax.plot(
        t[::step],
        df["z_mag"].to_numpy()[::step],
        color=CZ,
        lw=1.1,
        label="Z AS5600 MAG",
    )
    ax.set_xlabel("Soak Time (s)")
    ax.set_ylabel("AS5600 Magnitude (ADC counts)")
    ax2 = ax.twinx()
    ax2.grid(False)
    ax2.plot(
        t[::step],
        df["x_agc"].to_numpy()[::step],
        "--",
        color=CX_LT,
        lw=1.0,
        label="X AGC",
    )
    ax2.plot(
        t[::step],
        df["z_agc"].to_numpy()[::step],
        "--",
        color=CZ_LT,
        lw=1.0,
        label="Z AGC",
    )
    ax2.set_ylabel("AS5600 AGC (0..255)", color=SLATE)
    ax2.set_ylim(0, 140)
    h1, l1 = ax.get_legend_handles_labels()
    h2, l2 = ax2.get_legend_handles_labels()
    ax.legend(h1 + h2, l1 + l2, loc="lower left", fontsize=7.8, ncol=2)
    ax.set_title("C. AS5600 Magnet Flux (MAG) & AGC Thermal Drift")
    md = a5["mag_agc_drift"]
    add_callout(
        ax,
        f"X MAG: {md['X_mag_start']:.0f} -> {md['X_mag_end']:.0f} (AGC {md['X_agc_range'][0]}..{md['X_agc_range'][1]})\n"
        f"Z MAG: {md['Z_mag_start']:.0f} -> {md['Z_mag_end']:.0f} (AGC {md['Z_agc_range'][0]}..{md['Z_agc_range'][1]})",
        x=0.98,
        y=0.96,
        ha="right",
        va="top",
        fontsize=7.8,
    )

    # Panel D: 24 V Supply Rail & Endurance Summary
    ax = fig.add_subplot(gs[1, 1])
    vm_v = df["vm_mv"].to_numpy()[::step] / 1000.0
    ax.plot(t[::step], vm_v, color=C_VM, lw=1.2, label="24 V Bus Rail VM (V)")
    ax.axhline(24.0, color=GRAY, ls=":", lw=0.9, label="Nominal 24.0 V")
    vmin, vmax = float(np.min(vm_v)), float(np.max(vm_v))
    pad = max((vmax - vmin) * 0.5, 0.15)
    ax.set_ylim(vmin - pad, vmax + pad * 1.4)
    ax.set_xlabel("Soak Time (s)")
    ax.set_ylabel("Bus Voltage VM (V)")
    ax.set_title("D. 24 V Power Rail & Continuous Endurance Scorecard")
    ax.legend(loc="upper right", fontsize=8.0)
    dist = a5["total_distance_m"]
    ret = a5["net_return_err_cnt"]
    add_callout(
        ax,
        f"Completed: {a5['soak_cycles']} full 3-axis cycles | Fault: {a5['fault'] or 'NONE'}\n"
        f"Distance traveled: X = {dist['X']:.2f} m, Z = {dist['Z']:.2f} m\n"
        f"Net return error: X = {ret['X']:+d} cnt ({ret['X'] * X_MM_PER_COUNT * 1000:+.1f} µm), Z = {ret['Z']:+d} cnt ({ret['Z'] * Z_MM_PER_COUNT * 1000:+.1f} µm)\n"
        f"RTT Ch 1: {a5['timing']['samples']:,} samples @ {a5['timing']['effective_hz']:.1f} Hz | drops = {a5['timing']['fw_drop']}",
        x=0.02,
        y=0.04,
        ha="left",
        va="bottom",
        fontsize=7.8,
    )

    add_header(
        fig,
        "Phase A5 \u2014 2-Minute Continuous Loaded 3-Axis Thermal & Endurance Soak",
        hw_subtitle(
            summary,
            f"N = {a5['timing']['samples']:,} | fw_drop = {a5['timing']['fw_drop']}",
        ),
    )
    out = record_dir / "fig_a5_loaded_thermal_soak.png"
    fig.savefig(out, dpi=200)
    plt.close(fig)
    return out


# =============================================================================
# Fig A6: Loaded Standstill EMI (HOLD vs OFF) & Z Gravity Back-Drive Audit
# =============================================================================
def make_fig_a6_standstill(record_dir: Path, summary: dict) -> Path:
    df = pl.read_csv(record_dir / "phase_a6_standstill_gravity_hold.csv")
    a6 = summary["phase_a6_standstill_hold"]

    fig = plt.figure(figsize=(14.8, 9.2), dpi=200)
    gs = fig.add_gridspec(
        2, 2, hspace=0.38, wspace=0.26, left=0.065, right=0.945, top=0.885, bottom=0.075
    )

    t = df["t_s"].to_numpy()
    hold_df = df.filter(pl.col("phase_tag") == "HOLD_ACTIVE")
    off_df = df.filter(pl.col("phase_tag") == "DRIVERS_OFF")
    t_switch = float(off_df["t_s"][0]) if off_df.height else t[len(t) // 2]

    z0 = (
        float(np.median(hold_df["z_cnt"].to_numpy()[:100]))
        if hold_df.height > 10
        else float(df["z_cnt"][0])
    )
    x0 = (
        float(np.median(hold_df["x_cnt"].to_numpy()[:100]))
        if hold_df.height > 10
        else float(df["x_cnt"][0])
    )
    z_um = (df["z_cnt"].to_numpy() - z0) * Z_MM_PER_COUNT * 1000.0
    x_um = (df["x_cnt"].to_numpy() - x0) * X_MM_PER_COUNT * 1000.0

    # Panel A: HOLD -> DRIVERS OFF Time Series (Gravity Back-Drive Step)
    ax = fig.add_subplot(gs[0, 0])
    ax.axvline(
        t_switch, color=C_RED, ls="--", lw=1.3, label="Coils De-Energized (`off`)"
    )
    ax.plot(t, z_um, color=CZ, lw=1.5, label="Z Linear Shift (µm, T8x8 leadscrew)")
    ax.plot(
        t, x_um, color=CX, lw=1.3, alpha=0.88, label="X Linear Shift (µm, GT2 belt)"
    )
    ax.set_xlabel("Hardware DWT Time (s)")
    ax.set_ylabel("AS5600 Linear Displacement from HOLD (µm)")
    ax.set_ylim(-46.0, 22.0)
    ax.set_title("A. Coils HOLD \u2192 OFF Transition & Z-Leadscrew Gravity Hold")
    ax.legend(loc="upper left", fontsize=8.0)
    gb = a6["gravity_backdrive_on_off"]
    add_callout(
        ax,
        f"Z gravity drop on OFF: {gb['Z_shift_um']:+.1f} µm ({gb['Z_shift_deg']:+.3f}° / {gb['Z_shift_cnt']:+.1f} cnt)\n"
        f"X belt relax on OFF: {gb['X_shift_um']:+.1f} µm ({gb['X_shift_deg']:+.3f}°)\n"
        f"Z self-locking audit (<250 µm): {'PASS' if gb['Z_self_locking_pass'] else 'CHECK'}",
        x=0.98,
        y=0.04,
        ha="right",
        va="bottom",
        warn=not gb["Z_self_locking_pass"],
        fontsize=7.9,
    )

    fs = float(a6["timing"].get("effective_hz", 500.0)) or 500.0

    # Panel B: Z Standstill Welch PSD (HOLD vs OFF)
    ax = fig.add_subplot(gs[0, 1])
    if hold_df.height > 64 and off_df.height > 120:
        zh = hold_df["z_cnt"].to_numpy() * DEG_PER_COUNT
        zo = off_df["z_cnt"].to_numpy()[75:] * DEG_PER_COUNT
        fh, ph = welch_psd_1d(zh, fs)
        fo, po = welch_psd_1d(zo, fs)
        ax.semilogy(
            fh[1:], ph[1:], color=CZ, lw=1.3, label="Z HOLD (StealthChop2 PWM active)"
        )
        ax.semilogy(
            fo[1:],
            po[1:],
            color=SLATE,
            lw=1.2,
            alpha=0.85,
            label="Z OFF (ENN high, zero PWM)",
        )
    ax.set_xlabel("Frequency (Hz)")
    ax.set_ylabel("PSD (deg²/Hz)")
    ax.set_ylim(3e-13, 3e-4)
    ax.set_title("B. Z-Axis Standstill Encoder Noise PSD (HOLD vs OFF)")
    ax.legend(loc="upper right", fontsize=8.0)

    # Panel C: X Standstill Welch PSD (HOLD vs OFF)
    ax = fig.add_subplot(gs[1, 0])
    if hold_df.height > 64 and off_df.height > 120:
        xh = hold_df["x_cnt"].to_numpy() * DEG_PER_COUNT
        xo = off_df["x_cnt"].to_numpy()[75:] * DEG_PER_COUNT
        fh, ph = welch_psd_1d(xh, fs)
        fo, po = welch_psd_1d(xo, fs)
        ax.semilogy(
            fh[1:], ph[1:], color=CX, lw=1.3, label="X HOLD (StealthChop2 PWM active)"
        )
        ax.semilogy(
            fo[1:],
            po[1:],
            color=SLATE,
            lw=1.2,
            alpha=0.85,
            label="X OFF (ENN high, zero PWM)",
        )
    ax.set_xlabel("Frequency (Hz)")
    ax.set_ylabel("PSD (deg²/Hz)")
    ax.set_ylim(1.5e-8, 1.5e-6)
    ax.set_title("C. X-Axis Standstill Encoder Noise PSD (HOLD vs OFF)")
    ax.legend(loc="upper right", fontsize=8.0)

    # Panel D: Standstill Jitter Comparison (HOLD vs OFF in deg & um)
    ax = fig.add_subplot(gs[1, 1])
    cats = ["X HOLD", "X OFF", "Z HOLD", "Z OFF"]
    vals_deg = [
        a6["HOLD"]["X"]["std_deg"],
        a6["OFF"]["X"]["std_deg"],
        a6["HOLD"]["Z"]["std_deg"],
        a6["OFF"]["Z"]["std_deg"],
    ]
    vals_um = [
        a6["HOLD"]["X"]["std_um"],
        a6["OFF"]["X"]["std_um"],
        a6["HOLD"]["Z"]["std_um"],
        a6["OFF"]["Z"]["std_um"],
    ]
    cols = [CX, CX_LT, CZ, CZ_LT]
    bars = ax.bar(np.arange(4), vals_deg, width=0.52, color=cols)
    for b, vd, vu in zip(bars, vals_deg, vals_um, strict=False):
        ax.text(
            b.get_x() + b.get_width() / 2.0,
            vd + max(vals_deg + [0.02]) * 0.03,
            f"{vd:.4f}°\n({vu:.1f} µm)",
            ha="center",
            va="bottom",
            fontsize=8.0,
            color=NAVY,
            fontweight="bold",
        )
    ax.set_ylim(0, max(vals_deg + [0.05]) * 1.35)
    ax.set_xticks(np.arange(4))
    ax.set_xticklabels(cats)
    ax.set_ylabel("Standstill AS5600 Jitter 1\u03c3 (deg)")
    ax.set_title("D. PWM EMI Floor Audit \u2014 HOLD vs OFF Standstill Jitter")
    add_callout(
        ax,
        f"HOLD CS_ACTUAL: X={a6['HOLD']['X']['cs_median']}, Z={a6['HOLD']['Z']['cs_median']}\n"
        f"OFF CS_ACTUAL: X={a6['OFF']['X']['cs_median']}, Z={a6['OFF']['Z']['cs_median']}\n"
        f"Samples: {a6['timing']['samples']:,} @ {fs:.1f} Hz | drops = {a6['timing']['fw_drop']}",
        x=0.98,
        y=0.96,
        ha="right",
        va="top",
        fontsize=7.9,
    )

    add_header(
        fig,
        "Phase A6 \u2014 Loaded Standstill PWM EMI Audit & Z-Leadscrew Gravity Self-Locking",
        hw_subtitle(
            summary,
            f"N = {a6['timing']['samples']:,} | fw_drop = {a6['timing']['fw_drop']}",
        ),
    )
    out = record_dir / "fig_a6_standstill_gravity_hold.png"
    fig.savefig(out, dpi=200)
    plt.close(fig)
    return out


# =============================================================================
# Fig A0: 6-Panel Executive Assembled Diagnostics Overview
# =============================================================================
def make_fig_a0_overview(record_dir: Path, summary: dict) -> Path:
    a1 = summary["phase_a1_homing"]
    a2 = summary["phase_a2_closed_loop"]
    a3 = summary["phase_a3_speed_envelope"]
    a4 = summary["phase_a4_pick_place"]
    a5 = summary["phase_a5_thermal_soak"]
    a6 = summary["phase_a6_standstill_hold"]

    fig = plt.figure(figsize=(16.0, 9.6), dpi=200)
    gs = fig.add_gridspec(
        2, 3, hspace=0.40, wspace=0.28, left=0.055, right=0.965, top=0.885, bottom=0.075
    )

    # Panel A: A1 Homing Workspace & Repeatability
    ax = fig.add_subplot(gs[0, 0])
    rep = a1["repeatability"]
    bars = ax.bar(
        [0, 1],
        [rep["X"]["travel_mean_mm"], rep["Z"]["travel_mean_mm"]],
        width=0.5,
        color=[CX, CZ],
    )
    for b, ax_k in zip(bars, ("X", "Z"), strict=False):
        v = b.get_height()
        ax.text(
            b.get_x() + b.get_width() / 2.0,
            v
            + max(rep["X"]["travel_mean_mm"], rep["Z"]["travel_mean_mm"], 10.0) * 0.03,
            f"{v:.2f} mm\n(\u03c3={rep[ax_k]['travel_std_um']:.0f} µm)",
            ha="center",
            va="bottom",
            fontsize=8.2,
            color=NAVY,
            fontweight="bold",
        )
    ax.set_ylim(
        0, max(rep["X"]["travel_mean_mm"], rep["Z"]["travel_mean_mm"], 20.0) * 1.28
    )
    ax.set_xticks([0, 1])
    ax.set_xticklabels(["X Travel (GT2)", "Z Travel (T8\u00d78)"])
    ax.set_ylabel("Measured Span (mm)")
    ax.set_title("A. Phase A1 \u2014 3\u00d7 Homing Span")

    # Panel B: A2 Gravity & Backlash Summary
    ax = fig.add_subplot(gs[0, 1])
    bl = a2["backlash_midpoint"]
    z_up_sg = a2["gravity_asymmetry_Z"].get("UP", {}).get("sg4_mean", 0.0)
    z_dn_sg = a2["gravity_asymmetry_Z"].get("DOWN", {}).get("sg4_mean", 0.0)
    x_pos_sg = a2["direction_asymmetry_X"].get("POS", {}).get("sg4_mean", 0.0)
    x_neg_sg = a2["direction_asymmetry_X"].get("NEG", {}).get("sg4_mean", 0.0)
    bars = ax.bar(
        np.arange(4),
        [z_up_sg, z_dn_sg, x_pos_sg, x_neg_sg],
        width=0.55,
        color=[CZ_DK, CZ_LT, CX_DK, CX_LT],
    )
    for b in bars:
        v = b.get_height()
        ax.text(
            b.get_x() + b.get_width() / 2.0,
            v + 8.0,
            f"{v:.0f}",
            ha="center",
            va="bottom",
            fontsize=8.0,
            fontweight="bold",
            color=NAVY,
        )
    ax.set_ylim(0, max(z_up_sg, z_dn_sg, x_pos_sg, x_neg_sg, 100.0) * 1.3)
    ax.set_xticks(np.arange(4))
    ax.set_xticklabels(["Z UP", "Z DN", "X +", "X -"], fontsize=8.4)
    ax.set_ylabel("Steady SG4_RESULT")
    ax.set_title("B. Phase A2 \u2014 Gravity SG4 & Backlash")
    add_callout(
        ax,
        f"Backlash: X={bl['X']['bidir_hysteresis_um']:.1f} µm, Z={bl['Z']['bidir_hysteresis_um']:.1f} µm",
        x=0.5,
        y=0.95,
        ha="center",
        va="top",
        fontsize=7.6,
    )

    # Panel C: A3 Loaded Speed Envelope
    ax = fig.add_subplot(gs[0, 2])
    x_ok = [
        r
        for r in a3.get("X_envelope", [])
        if r.get("dir") == "POS" and r.get("n_steady", 0) > 0
    ]
    z_ok = [
        r
        for r in a3.get("Z_envelope", [])
        if r.get("dir") == "UP" and r.get("n_steady", 0) > 0
    ]
    if x_ok:
        ax.plot(
            [r["speed_dps"] / 6.0 for r in x_ok],
            [r["pos_err_std_deg"] for r in x_ok],
            "o-",
            color=CX,
            lw=1.6,
            label="X Loaded (deg \u03c3)",
        )
    if z_ok:
        ax.plot(
            [r["speed_dps"] / 6.0 for r in z_ok],
            [r["pos_err_std_deg"] for r in z_ok],
            "^-",
            color=CZ,
            lw=1.6,
            label="Z Loaded (deg \u03c3)",
        )
    ax.set_xlabel("Motor Speed (RPM)")
    ax.set_ylabel("Tracking Error \u03c3 (deg)")
    ax.set_title("C. Phase A3 \u2014 Loaded Speed Envelope")
    ax.legend(loc="best", fontsize=8.0)

    # Panel D: A4 3-Axis Pick-and-Place Throughput
    ax = fig.add_subplot(gs[1, 0])
    cts = a4.get("cycle_times_s", [])
    ax.bar(np.arange(1, len(cts) + 1), cts, width=0.55, color=CR)
    ax.axhline(a4.get("mean_cycle_time_s", 0.0), color=C_AMBER, ls="--", lw=1.3)
    ax.set_ylim(0.0, max(cts + [5.0]) * 1.38)
    ax.set_xticks(np.arange(1, len(cts) + 1))
    ax.set_xticklabels([f"C{i}" for i in range(1, len(cts) + 1)])
    ax.set_ylabel("Cycle Time (s)")
    ax.set_title("D. Phase A4 \u2014 3-Axis Pick & Place")
    add_callout(
        ax,
        f"{a4.get('throughput_picks_per_min', 0):.1f} picks/min | MSCNT=0: {a4.get('all_mscnt_zero')}",
        x=0.5,
        y=0.95,
        ha="center",
        va="top",
        fontsize=7.6,
    )

    # Panel E: A5 Loaded Thermal Soak
    ax = fig.add_subplot(gs[1, 1])
    df5 = pl.read_csv(record_dir / "phase_a5_loaded_thermal_soak.csv")
    t5 = df5["t_s"].to_numpy()
    st5 = max(len(t5) // 1000, 1)
    tf = a5["thermal_fit"]
    ax.plot(
        t5[::st5],
        df5["x_temp_c"].to_numpy()[::st5],
        color=CX,
        lw=1.5,
        label=f"X -> {tf['X']['t_end_c']:.1f}°C (T\u221e {tf['X']['projected_plateau_c']:.0f}°)",
    )
    ax.plot(
        t5[::st5],
        df5["z_temp_c"].to_numpy()[::st5],
        color=CZ,
        lw=1.5,
        label=f"Z -> {tf['Z']['t_end_c']:.1f}°C (T\u221e {tf['Z']['projected_plateau_c']:.0f}°)",
    )
    ax.axhline(120.0, color=C_RED, ls=":", lw=1.1, label="120 °C OTPW")
    ax.set_ylim(25, 128)
    ax.set_xlabel("Soak Time (s)")
    ax.set_ylabel("Die Temp (°C)")
    ax.set_title("E. Phase A5 \u2014 2-Min Thermal Soak")
    ax.legend(loc="center right", fontsize=7.4)

    # Panel F: Zero-Drop 500 Hz RTT Sample Counts + A6 Gravity Hold
    ax = fig.add_subplot(gs[1, 2])
    p_labels = ["A1", "A2", "A3", "A4", "A5", "A6"]
    p_dicts = [a1, a2, a3, a4, a5, a6]
    counts_k = [d["timing"]["samples"] / 1000.0 for d in p_dicts]
    total_s = sum(d["timing"]["samples"] for d in p_dicts)
    total_d = sum(d["timing"]["fw_drop"] for d in p_dicts)
    bars = ax.bar(
        np.arange(6), counts_k, width=0.58, color=[CX, CZ, CX_LT, CR, C_AMBER, SLATE]
    )
    for b, v in zip(bars, counts_k, strict=False):
        ax.text(
            b.get_x() + b.get_width() / 2.0,
            v + max(counts_k) * 0.03,
            f"{v:.1f}k",
            ha="center",
            va="bottom",
            fontsize=7.8,
            fontweight="bold",
            color=NAVY,
        )
    ax.set_ylim(0, max(counts_k + [10.0]) * 1.32)
    ax.set_xticks(np.arange(6))
    ax.set_xticklabels(p_labels)
    ax.set_ylabel("500 Hz RTT Samples (\u00d71000)")
    ax.set_title("F. RTT Ch 1 Integrity & Z Gravity Hold")
    gb = a6["gravity_backdrive_on_off"]
    add_callout(
        ax,
        f"Total: {total_s:,} samples | Drops: {total_d}\nZ OFF drop: {gb['Z_shift_um']:+.1f} µm ({'PASS' if gb['Z_self_locking_pass'] else 'CHECK'})",
        x=0.98,
        y=0.96,
        ha="right",
        va="top",
        fontsize=7.6,
    )

    add_header(
        fig,
        "Assembled XZ-Manipulator \u2014 Full 6-Phase SEGGER RTT Channel 1 Diagnostic Overview",
        hw_subtitle(
            summary, f"Total = {total_s:,} samples @ 500 Hz | Total Drops = {total_d}"
        ),
    )
    out = record_dir / "fig_a0_assembled_overview.png"
    fig.savefig(out, dpi=200)
    plt.close(fig)
    return out


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument(
        "record_dir",
        type=Path,
        nargs="?",
        default=Path("docs/testing/records/rtt_assembled_full_diagnostics_20261210"),
    )
    args = ap.parse_args()
    record_dir: Path = args.record_dir
    summary = json.loads((record_dir / "summary.json").read_text(encoding="utf-8"))

    apply_pub_theme()
    outs = [
        make_fig_a0_overview(record_dir, summary),
        make_fig_a1_homing(record_dir, summary),
        make_fig_a2_closed_loop(record_dir, summary),
        make_fig_a3_envelope(record_dir, summary),
        make_fig_a4_pick_place(record_dir, summary),
        make_fig_a5_thermal(record_dir, summary),
        make_fig_a6_standstill(record_dir, summary),
    ]
    for p in outs:
        print(f"Saved {p}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
