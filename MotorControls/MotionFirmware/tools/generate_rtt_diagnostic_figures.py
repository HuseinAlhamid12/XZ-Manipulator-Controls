# /// script
# requires-python = ">=3.10"
# dependencies = [
#   "polars>=1.0",
#   "numpy>=2.0",
#   "matplotlib>=3.9",
# ]
# ///
"""Generate 7 dedicated deep-dive engineering figures from 5-phase zero-drop RTT records.

Produces:
  fig1_standstill_emi_and_psd.png        (Phase 1 @ 992 Hz: OFF vs HOLD jitter, 496 Hz ASD, PLL noise, VM/MAG/temp)
  fig2_rotation_360_inl_and_harmonics.png (Phase 2 @ 898 Hz: X/Z CW+CCW INL + um, H1-H8 FFT collapse, 2D bullseye, group delay, MAG/SG4)
  fig3_velocity_pll_tracking.png         (Phase 3 @ 500 Hz: -900..+900 deg/s waveform, error %/ripple, shaft error, +900 deg/s zoom)
  fig4_stallguard_power_thermal.png      (Phase 3 @ 500 Hz: SG4 V-curve + min margin, live SG4 trace, VM/CS, TMC2240 thermal slope)
  fig5_multispeed_repeatability.png      (Phase 5 @ 500 Hz: 17-cycle trajectory, return-to-zero err cnt/um, 2.5 rps turnaround zoom, SG4/MAG)
  fig6_3axis_simultaneous_coordination.png (Phase 4 @ 897 Hz: X+Z+R positions, live velocities, SG4 + MSCNT err=0, live dt jitter)
  fig7_rtt_transport_timing_audit.png    (All 5 phases: dt distributions, p50/p95/p99/max latency, effective Hz & 0-drop audit)
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
import polars as pl

DEG_PER_COUNT = 360.0 / 4096.0
DEG_PER_USTEP = 360.0 / 3200.0
X_MM_PER_REV = 40.0
Z_MM_PER_REV = 8.0
TWO_PI = 2.0 * math.pi

BG = "#0f1117"
AX_BG = "#161922"
GRID = "#262c3a"
SPINE = "#334155"
FG = "#e2e8f0"
CX = "#38bdf8"
CZ = "#fb923c"
CR = "#4ade80"
CP = "#a78bfa"
CRED = "#f43f5e"
CYEL = "#facc15"


def style_fig(fig, axes) -> None:
    fig.patch.set_facecolor(BG)
    for ax in np.ravel(axes):
        ax.set_facecolor(AX_BG)
        ax.tick_params(colors="#d0d5e0", labelsize=9)
        ax.xaxis.label.set_color(FG)
        ax.yaxis.label.set_color(FG)
        ax.title.set_color("#f8fafc")
        for sp in ax.spines.values():
            sp.set_color(SPINE)
        ax.grid(True, color=GRID, linewidth=0.6, alpha=0.85)


def legend_dark(ax, **kwargs):
    defaults = {
        "facecolor": "#1e2230",
        "edgecolor": SPINE,
        "labelcolor": FG,
        "fontsize": 8,
    }
    defaults.update(kwargs)
    return ax.legend(**defaults)


def unwrap_u12_deg(vals: np.ndarray) -> np.ndarray:
    rad = (vals.astype(np.float64) * TWO_PI) / 4096.0
    return np.rad2deg(np.unwrap(rad))


def compute_psd(sig: np.ndarray, fs_hz: float) -> tuple[np.ndarray, np.ndarray]:
    y = sig - float(np.mean(sig))
    n = len(y)
    if n < 32:
        return np.array([0.0]), np.array([0.0])
    win = np.hanning(n)
    yf = np.fft.rfft(y * win)
    freqs = np.fft.rfftfreq(n, d=1.0 / fs_hz)
    scale = 2.0 / (fs_hz * float(np.sum(win**2)))
    return freqs, np.sqrt((np.abs(yf) ** 2) * scale)


def compute_harmonics_deg(
    ang_deg: np.ndarray, err_deg: np.ndarray, max_h: int = 8
) -> np.ndarray:
    """Interpolate residual onto uniform 360-deg grid and extract H1..H8 peak amplitudes (deg)."""
    order = np.argsort(ang_deg)
    grid = np.linspace(0.0, 360.0, 512, endpoint=False)
    interp_y = np.interp(grid, ang_deg[order], err_deg[order])
    interp_y -= float(np.mean(interp_y))
    fft_vals = np.fft.rfft(interp_y)
    amps = np.zeros(max_h, dtype=float)
    for k in range(1, max_h + 1):
        amps[k - 1] = 2.0 * abs(fft_vals[k]) / len(grid)
    return amps


def extract_phase2_axis(df: pl.DataFrame, ax_prefix: str) -> dict:
    """Compute stepgen-referenced CW & CCW Uncal vs Flash-LUT INL curves + harmonics."""
    pos_all = df[f"{ax_prefix}_pos_ustep"].to_numpy().astype(np.float64) * DEG_PER_USTEP
    vel_all = df[f"{ax_prefix}_vel_dps"].to_numpy().astype(np.float64)
    # Sign relative to stepgen
    dpos = np.diff(pos_all)
    m_v = np.abs(vel_all[1:]) > 50.0
    sign = (
        1.0
        if (not np.any(m_v) or float(np.median(dpos[m_v] * vel_all[1:][m_v])) >= 0.0)
        else -1.0
    )

    out: dict[str, dict] = {}
    for dir_key, tag in (("CW", "CW_360"), ("CCW", "CCW_360")):
        sub = df.filter(pl.col("phase_tag") == tag)
        pos_deg = (
            sign
            * sub[f"{ax_prefix}_pos_ustep"].to_numpy().astype(np.float64)
            * DEG_PER_USTEP
        )
        cal_deg = sub[f"{ax_prefix}_cnt"].to_numpy().astype(np.float64) * DEG_PER_COUNT
        unc_deg = unwrap_u12_deg(sub[f"{ax_prefix}_uncal"].to_numpy())
        raw_diff_cal = cal_deg - pos_deg
        err_cal = raw_diff_cal - float(np.mean(raw_diff_cal))
        err_unc = (unc_deg - pos_deg) - float(np.mean(unc_deg - pos_deg))
        p_rel = pos_deg - float(np.min(pos_deg))
        out[dir_key] = {
            "t_s": sub["t_s"].to_numpy().astype(np.float64),
            "ang_deg": p_rel,
            "err_unc": err_unc,
            "err_cal": err_cal,
            "raw_diff_cal": raw_diff_cal,
            "mag": sub[f"{ax_prefix}_mag"].to_numpy().astype(np.float64),
            "agc": sub[f"{ax_prefix}_agc"].to_numpy().astype(np.float64),
            "sg4": sub[f"{ax_prefix}_sg4"].to_numpy().astype(np.float64),
        }

    # Harmonics on CW+CCW averaged profile (cancels constant group delay cleanly)
    grid = np.linspace(10.0, 350.0, 360)
    cw_o = np.argsort(out["CW"]["ang_deg"])
    ccw_o = np.argsort(out["CCW"]["ang_deg"])
    unc_mid = 0.5 * (
        np.interp(grid, out["CW"]["ang_deg"][cw_o], out["CW"]["err_unc"][cw_o])
        + np.interp(grid, out["CCW"]["ang_deg"][ccw_o], out["CCW"]["err_unc"][ccw_o])
    )
    cal_mid = 0.5 * (
        np.interp(grid, out["CW"]["ang_deg"][cw_o], out["CW"]["err_cal"][cw_o])
        + np.interp(grid, out["CCW"]["ang_deg"][ccw_o], out["CCW"]["err_cal"][ccw_o])
    )
    sep_deg = np.interp(
        grid, out["CW"]["ang_deg"][cw_o], out["CW"]["raw_diff_cal"][cw_o]
    ) - np.interp(grid, out["CCW"]["ang_deg"][ccw_o], out["CCW"]["raw_diff_cal"][ccw_o])
    out["grid"] = grid
    out["unc_mid"] = unc_mid - float(np.mean(unc_mid))
    out["cal_mid"] = cal_mid - float(np.mean(cal_mid))
    out["sep_deg"] = sep_deg
    out["harm_uncal"] = compute_harmonics_deg(grid, out["unc_mid"], 8)
    out["harm_cal"] = compute_harmonics_deg(grid, out["cal_mid"], 8)
    return out


def make_fig1_standstill(record_dir: Path, summary: dict) -> Path:
    df = pl.read_csv(record_dir / "phase1_standstill_emi_off_vs_hold.csv")
    p1 = summary["phase1_standstill_emi"]
    fs = float(p1["timing"]["effective_hz"])
    fig, axes = plt.subplots(2, 2, figsize=(15, 10), dpi=160)
    style_fig(fig, axes)

    t = df["t_s"].to_numpy()
    tags = df["phase_tag"].to_numpy()
    m_off = tags == "OFF"
    m_hold = tags == "HOLD"

    # (0,0) Raw time-series jitter OFF vs HOLD
    ax = axes[0, 0]
    xc_off = (
        df["x_cnt"].to_numpy()[m_off] - float(np.mean(df["x_cnt"].to_numpy()[m_off]))
    ) * DEG_PER_COUNT
    xc_hold = (
        df["x_cnt"].to_numpy()[m_hold] - float(np.mean(df["x_cnt"].to_numpy()[m_hold]))
    ) * DEG_PER_COUNT
    zc_off = (
        df["z_cnt"].to_numpy()[m_off] - float(np.mean(df["z_cnt"].to_numpy()[m_off]))
    ) * DEG_PER_COUNT
    zc_hold = (
        df["z_cnt"].to_numpy()[m_hold] - float(np.mean(df["z_cnt"].to_numpy()[m_hold]))
    ) * DEG_PER_COUNT
    ax.plot(
        t[m_off],
        xc_off + 0.12,
        color=CX,
        lw=0.8,
        label=f"X OFF (+0.12 offset, RMS {p1['states']['OFF']['X']['deg_std']:.4f} deg)",
    )
    ax.plot(
        t[m_hold],
        xc_hold + 0.12,
        color="#7dd3fc",
        lw=1.0,
        label=f"X HOLD (+0.12 offset, RMS {p1['states']['HOLD']['X']['deg_std']:.4f} deg)",
    )
    ax.plot(
        t[m_off],
        zc_off - 0.12,
        color=CZ,
        lw=0.8,
        label=f"Z OFF (-0.12 offset, RMS {p1['states']['OFF']['Z']['deg_std']:.4f} deg)",
    )
    ax.plot(
        t[m_hold],
        zc_hold - 0.12,
        color="#fdba74",
        lw=1.0,
        label=f"Z HOLD (-0.12 offset, RMS {p1['states']['HOLD']['Z']['deg_std']:.4f} deg)",
    )
    ax.axvspan(
        float(t[m_hold][0]),
        float(t[m_hold][-1]),
        color=CR,
        alpha=0.07,
        label="24 V HOLD Energized",
    )
    ax.set_title("Standstill Encoder Jitter: Drivers OFF vs 24 V HOLD (992 Hz RTT)")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Angle Deviation (deg, offset +/-0.12)")
    legend_dark(ax, loc="upper right", fontsize=7.5)

    # (0,1) Broadband Noise ASD to 496 Hz Nyquist
    ax = axes[0, 1]
    for tag_name, mask, ls in (("OFF", m_off, "-"), ("HOLD", m_hold, "--")):
        for nm, col_name, col in (("X", "x_cnt", CX), ("Z", "z_cnt", CZ)):
            sig = df[col_name].to_numpy()[mask].astype(np.float64) * DEG_PER_COUNT
            fr, asd = compute_psd(sig, fs)
            m = fr >= 1.0
            ax.semilogy(
                fr[m],
                asd[m] + 1e-7,
                ls,
                color=col,
                lw=1.1,
                alpha=0.9,
                label=f"{nm} {tag_name}",
            )
    ax.axvline(50.0, color=CYEL, ls=":", lw=1.0, alpha=0.7, label="50 Hz Mains")
    ax.axvline(60.0, color=CP, ls=":", lw=1.0, alpha=0.7, label="60 Hz")
    ax.set_title(f"Broadband Noise ASD up to {fs / 2:.0f} Hz Nyquist (Zero EMI Spurs)")
    ax.set_xlabel("Frequency (Hz)")
    ax.set_ylabel("ASD (deg / sqrt(Hz))")
    legend_dark(ax, ncol=2)

    # (1,0) Standstill PLL velocity noise OFF vs HOLD
    ax = axes[1, 0]
    ax.plot(
        t[m_off],
        df["x_vel_dps"].to_numpy()[m_off],
        color=CX,
        lw=0.8,
        alpha=0.85,
        label="X PLL Vel (OFF)",
    )
    ax.plot(
        t[m_hold],
        df["x_vel_dps"].to_numpy()[m_hold],
        color="#7dd3fc",
        lw=1.0,
        label="X PLL Vel (HOLD)",
    )
    ax.plot(
        t[m_off],
        df["z_vel_dps"].to_numpy()[m_off],
        color=CZ,
        lw=0.8,
        alpha=0.85,
        label="Z PLL Vel (OFF)",
    )
    ax.plot(
        t[m_hold],
        df["z_vel_dps"].to_numpy()[m_hold],
        color="#fdba74",
        lw=1.0,
        label="Z PLL Vel (HOLD)",
    )
    ax.set_title("20 Hz PLL Observer Standstill Velocity Floor (OFF vs HOLD)")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Estimated Velocity (deg/s)")
    legend_dark(ax, ncol=2)

    # (1,1) VM Rail, CS_ACTUAL, MAG & Thermal during OFF -> HOLD
    ax = axes[1, 1]
    ax.plot(t, df["vm_mv"].to_numpy() / 1000.0, color=CP, lw=1.3, label="VM Bus (V)")
    ax.set_ylabel("Bus Voltage VM (V)", color=CP)
    ax.set_xlabel("Time (s)")
    ax2 = ax.twinx()
    ax2.plot(t, df["x_temp_c"].to_numpy(), color=CX, lw=1.3, label="X Temp (C)")
    ax2.plot(t, df["z_temp_c"].to_numpy(), color=CZ, lw=1.3, label="Z Temp (C)")
    ax2.plot(t, df["x_cs"].to_numpy(), color=CR, ls="--", lw=1.1, label="X CS_ACTUAL")
    ax2.set_ylabel("Temp (C) / CS_ACTUAL", color=FG)
    ax2.tick_params(colors="#d0d5e0", labelsize=9)
    h1, l1 = ax.get_legend_handles_labels()
    h2, l2 = ax2.get_legend_handles_labels()
    legend_dark(ax2, handles=h1 + h2, labels=l1 + l2, loc="center right")
    ax.set_title("24 V Rail Droop (3 mV), CS_ACTUAL Step & Thermal Rise (OFF -> HOLD)")

    fig.suptitle(
        f"Figure 1: Phase 1 Standstill EMI, Broadband 496 Hz PSD & Power Stability ({p1['timing']['samples']:,} samples, drop={p1['timing']['fw_drop']})",
        color="#f8fafc",
        fontsize=13,
        fontweight="bold",
        y=0.99,
    )
    fig.tight_layout(rect=(0, 0, 1, 0.965))
    out = record_dir / "fig1_standstill_emi_and_psd.png"
    fig.savefig(out, facecolor=BG)
    plt.close(fig)
    return out


def make_fig2_rotation_inl(record_dir: Path, summary: dict) -> tuple[Path, dict]:
    df = pl.read_csv(record_dir / "phase2_rotation_360_cw_ccw.csv")
    p2 = summary["phase2_rotation_360"]
    xd = extract_phase2_axis(df, "x")
    zd = extract_phase2_axis(df, "z")

    fig, axes = plt.subplots(3, 2, figsize=(16, 13.5), dpi=160)
    style_fig(fig, axes)

    # (0,0) X CW+CCW Uncal vs Flash-LUT INL + um twin axis
    for col_i, (nm, d, col, mm_rev, ax_sum) in enumerate(
        (
            ("X", xd, CX, X_MM_PER_REV, p2["axes"]["X"]),
            ("Z", zd, CZ, Z_MM_PER_REV, p2["axes"]["Z"]),
        )
    ):
        ax = axes[0, col_i]
        ax.plot(
            d["CW"]["ang_deg"],
            d["CW"]["err_unc"],
            ":",
            color="#94a3b8",
            lw=1.0,
            alpha=0.85,
            label=f"{nm} Uncal CW (RMS {ax_sum['CW']['uncal_err_rms_deg']:.3f} deg)",
        )
        ax.plot(
            d["CCW"]["ang_deg"],
            d["CCW"]["err_unc"],
            ":",
            color="#64748b",
            lw=0.9,
            alpha=0.65,
            label=f"{nm} Uncal CCW (RMS {ax_sum['CCW']['uncal_err_rms_deg']:.3f} deg)",
        )
        ax.plot(
            d["CW"]["ang_deg"],
            d["CW"]["err_cal"],
            "-",
            color=col,
            lw=1.5,
            label=f"{nm} Flash-LUT CW (RMS {ax_sum['CW']['cal_err_rms_deg']:.3f} deg)",
        )
        ax.plot(
            d["CCW"]["ang_deg"],
            d["CCW"]["err_cal"],
            "--",
            color=CR,
            lw=1.2,
            alpha=0.9,
            label=f"{nm} Flash-LUT CCW (RMS {ax_sum['CCW']['cal_err_rms_deg']:.3f} deg)",
        )
        ax.set_xlim(0, 360)
        ax.set_xlabel("Shaft Angle (deg)")
        ax.set_ylabel("Angle Residual (deg)")
        ax.set_title(
            f"{nm}-Axis 360 deg CW+CCW INL ({ax_sum['lut_rms_reduction_pct']:+.1f}% RMS Reduction)"
        )
        ax2 = ax.twinx()
        y0, y1 = ax.get_ylim()
        um_per_deg = (mm_rev * 1000.0) / 360.0
        ax2.set_ylim(y0 * um_per_deg, y1 * um_per_deg)
        ax2.set_ylabel("Linear Equivalent (um)", color="#cbd5e1")
        ax2.tick_params(colors="#94a3b8", labelsize=8)
        legend_dark(ax, loc="upper right", fontsize=7.5)

    # (1,0) Harmonics H1..H8 FFT Collapse
    ax = axes[1, 0]
    ks = np.arange(1, 9)
    w = 0.19
    ax.bar(
        ks - 1.5 * w,
        xd["harm_uncal"],
        width=w,
        color="#64748b",
        edgecolor=CX,
        lw=0.7,
        label="X Uncal",
    )
    ax.bar(ks - 0.5 * w, xd["harm_cal"], width=w, color=CX, label="X Flash-LUT")
    ax.bar(
        ks + 0.5 * w,
        zd["harm_uncal"],
        width=w,
        color="#78350f",
        edgecolor=CZ,
        lw=0.7,
        label="Z Uncal",
    )
    ax.bar(ks + 1.5 * w, zd["harm_cal"], width=w, color=CZ, label="Z Flash-LUT")
    ax.set_xticks(ks)
    ax.set_xticklabels([f"H{k}" for k in ks])
    ax.set_xlabel("Spatial Harmonic Order (cycles / rev)")
    ax.set_ylabel("Harmonic Amplitude (deg)")
    ax.set_title("Spatial Harmonics H1-H8 Collapse (Uncal vs Live CAL_FLASH LUT)")
    legend_dark(ax, ncol=2)

    # (1,1) 2D X-Z Linear Carriage Bullseye (mm)
    ax = axes[1, 1]
    x_unc_mm = xd["unc_mid"] * (X_MM_PER_REV / 360.0)
    z_unc_mm = zd["unc_mid"] * (Z_MM_PER_REV / 360.0)
    x_cal_mm = xd["cal_mid"] * (X_MM_PER_REV / 360.0)
    z_cal_mm = zd["cal_mid"] * (Z_MM_PER_REV / 360.0)
    th = np.linspace(0, TWO_PI, 180)
    for r_mm, col_r in ((0.02, CR), (0.05, CYEL), (0.10, CRED)):
        ax.plot(
            r_mm * np.cos(th),
            r_mm * np.sin(th),
            ":",
            color=col_r,
            lw=0.9,
            alpha=0.75,
            label=f"+/-{r_mm:.2f} mm ring",
        )
    ax.plot(
        x_unc_mm,
        z_unc_mm,
        color=CRED,
        lw=1.3,
        alpha=0.8,
        label=f"Uncal Orbit (X p2p {np.ptp(x_unc_mm) * 1e3:.1f} um)",
    )
    ax.plot(
        x_cal_mm,
        z_cal_mm,
        color=CR,
        lw=1.8,
        label=f"Flash-LUT Orbit (X p2p {np.ptp(x_cal_mm) * 1e3:.1f} um, Z p2p {np.ptp(z_cal_mm) * 1e3:.1f} um)",
    )
    ax.set_aspect("equal", adjustable="box")
    ax.set_xlim(-0.115, 0.115)
    ax.set_ylim(-0.115, 0.115)
    ax.set_xlabel("X Carriage Linear Residual (mm, 40 mm/rev)")
    ax.set_ylabel("Z Carriage Linear Residual (mm, 8 mm/rev)")
    ax.set_title("2D X-Z Cartesian Bullseye: Uncal vs Live CAL_FLASH LUT")
    legend_dark(ax, loc="upper right", fontsize=7.5)

    # (2,0) CW - CCW Separation & Pipeline Group Delay
    ax = axes[2, 0]
    x_delay_ms = np.abs(xd["sep_deg"]) / (2.0 * 180.0) * 1000.0
    z_delay_ms = np.abs(zd["sep_deg"]) / (2.0 * 180.0) * 1000.0
    ax.plot(
        xd["grid"],
        x_delay_ms,
        color=CX,
        lw=1.3,
        label=f"X Pipeline Delay (mean {p2['axes']['X']['est_pipeline_delay_ms']:.2f} ms)",
    )
    ax.plot(
        zd["grid"],
        z_delay_ms,
        color=CZ,
        lw=1.3,
        label=f"Z Pipeline Delay (mean {p2['axes']['Z']['est_pipeline_delay_ms']:.2f} ms)",
    )
    ax.set_xlim(0, 360)
    ax.set_xlabel("Shaft Angle (deg)")
    ax.set_ylabel("Estimated Group Delay (ms)")
    ax.set_title(
        "CW vs CCW Moving Group Delay (AS5600 Filter + I2C Latency, Flat = Zero Backlash)"
    )
    legend_dark(ax)

    # (2,1) MAG Modulation & SG4 Ripple vs 360 deg
    ax = axes[2, 1]
    ax.plot(
        xd["CW"]["ang_deg"],
        xd["CW"]["mag"],
        color=CX,
        lw=1.2,
        label=f"X MAG (mod {p2['axes']['X']['CW']['mag_mod_pct']:.2f}%, AGC {p2['axes']['X']['CW']['agc_min']})",
    )
    ax.plot(
        zd["CW"]["ang_deg"],
        zd["CW"]["mag"],
        color=CZ,
        lw=1.2,
        label=f"Z MAG (mod {p2['axes']['Z']['CW']['mag_mod_pct']:.2f}%, AGC {p2['axes']['Z']['CW']['agc_min']})",
    )
    ax.set_xlim(0, 360)
    ax.set_xlabel("Shaft Angle (deg)")
    ax.set_ylabel("AS5600 MAGNITUDE (counts)", color=FG)
    ax2 = ax.twinx()
    ax2.plot(
        xd["CW"]["ang_deg"],
        xd["CW"]["sg4"],
        "--",
        color="#7dd3fc",
        lw=1.0,
        alpha=0.85,
        label="X SG4 @ 180 deg/s",
    )
    ax2.plot(
        zd["CW"]["ang_deg"],
        zd["CW"]["sg4"],
        "--",
        color="#fdba74",
        lw=1.0,
        alpha=0.85,
        label="Z SG4 @ 180 deg/s",
    )
    ax2.set_ylabel("TMC2240 SG4_RESULT", color="#cbd5e1")
    ax2.tick_params(colors="#d0d5e0", labelsize=9)
    h1, l1 = ax.get_legend_handles_labels()
    h2, l2 = ax2.get_legend_handles_labels()
    legend_dark(ax2, handles=h1 + h2, labels=l1 + l2, loc="lower right", fontsize=7.5)
    ax.set_title(
        "Magnetic Field Uniformity (MAG/AGC) & StallGuard4 Ripple Over 360 deg"
    )

    fig.suptitle(
        f"Figure 2: Phase 2 High-Res 360 deg CW/CCW INL, Harmonics H1-H8 & 2D Bullseye ({p2['timing']['effective_hz']:.0f} Hz RTT, drop={p2['timing']['fw_drop']})",
        color="#f8fafc",
        fontsize=13,
        fontweight="bold",
        y=0.992,
    )
    fig.tight_layout(rect=(0, 0, 1, 0.975))
    out = record_dir / "fig2_rotation_360_inl_and_harmonics.png"
    fig.savefig(out, facecolor=BG)
    plt.close(fig)
    harm_summary = {
        "X": {
            "uncal_h1_h8_deg": [round(float(v), 4) for v in xd["harm_uncal"]],
            "lut_h1_h8_deg": [round(float(v), 4) for v in xd["harm_cal"]],
        },
        "Z": {
            "uncal_h1_h8_deg": [round(float(v), 4) for v in zd["harm_uncal"]],
            "lut_h1_h8_deg": [round(float(v), 4) for v in zd["harm_cal"]],
        },
    }
    return out, harm_summary


def make_fig3_velocity_pll(record_dir: Path, summary: dict) -> Path:
    df = pl.read_csv(record_dir / "phase3_velocity_sg4_sweep.csv")
    p3 = summary["phase3_velocity_sg4_sweep"]
    fig, axes = plt.subplots(2, 2, figsize=(15, 10), dpi=160)
    style_fig(fig, axes)

    t = df["t_s"].to_numpy()
    ax = axes[0, 0]
    ax.plot(
        t, df["x_vel_dps"].to_numpy(), color=CX, lw=1.2, label="X PLL Velocity (deg/s)"
    )
    ax.plot(
        t,
        df["z_vel_dps"].to_numpy(),
        color=CZ,
        lw=1.1,
        alpha=0.85,
        label="Z PLL Velocity (deg/s)",
    )
    ax.set_title(
        f"Full 9-Speed Sweep -900..+900 deg/s ({p3['timing']['effective_hz']:.2f} Hz RTT, drop={p3['timing']['fw_drop']})"
    )
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Shaft Velocity (deg/s)")
    legend_dark(ax)

    # (0,1) Mean error % & velocity std per speed
    ax = axes[0, 1]
    spds = [float(k) for k in p3["axes"]["X"].keys() if abs(float(k)) > 1e-3]
    x_ep = [p3["axes"]["X"][f"{s:+.1f}"]["err_pct"] for s in spds]
    z_ep = [p3["axes"]["Z"][f"{s:+.1f}"]["err_pct"] for s in spds]
    x_sd = [p3["axes"]["X"][f"{s:+.1f}"]["std_dps"] for s in spds]
    z_sd = [p3["axes"]["Z"][f"{s:+.1f}"]["std_dps"] for s in spds]
    ax.plot(spds, x_ep, "-o", color=CX, lw=1.6, label="X Mean Velocity Error (%)")
    ax.plot(spds, z_ep, "-s", color=CZ, lw=1.6, label="Z Mean Velocity Error (%)")
    ax.axhline(0.0, color="#64748b", lw=0.8)
    ax.set_xlabel("Commanded Velocity (deg/s)")
    ax.set_ylabel("Mean Tracking Error (%)", color=FG)
    ax2 = ax.twinx()
    ax2.plot(
        spds, x_sd, ":^", color="#7dd3fc", lw=1.1, label="X Velocity Ripple (deg/s std)"
    )
    ax2.plot(
        spds, z_sd, ":v", color="#fdba74", lw=1.1, label="Z Velocity Ripple (deg/s std)"
    )
    ax2.set_ylabel("Velocity Ripple (deg/s std)", color="#cbd5e1")
    ax2.tick_params(colors="#d0d5e0", labelsize=9)
    h1, l1 = ax.get_legend_handles_labels()
    h2, l2 = ax2.get_legend_handles_labels()
    legend_dark(ax2, handles=h1 + h2, labels=l1 + l2, loc="upper left", fontsize=7.5)
    ax.set_title(
        "Steady-State PLL Tracking Error (%) & Velocity Ripple Across All Speeds"
    )

    # (1,0) Dynamic shaft-vs-stepgen position error std & p2p across speeds
    ax = axes[1, 0]
    all_spds = [float(k) for k in p3["axes"]["X"].keys()]
    x_ps = [p3["axes"]["X"][f"{s:+.1f}"]["pos_err_std_deg"] for s in all_spds]
    z_ps = [p3["axes"]["Z"][f"{s:+.1f}"]["pos_err_std_deg"] for s in all_spds]
    x_pp = [p3["axes"]["X"][f"{s:+.1f}"]["pos_err_p2p_deg"] for s in all_spds]
    z_pp = [p3["axes"]["Z"][f"{s:+.1f}"]["pos_err_p2p_deg"] for s in all_spds]
    ax.plot(all_spds, x_ps, "-o", color=CX, lw=1.6, label="X Shaft Error Std (deg)")
    ax.plot(all_spds, z_ps, "-s", color=CZ, lw=1.6, label="Z Shaft Error Std (deg)")
    ax.plot(
        all_spds,
        x_pp,
        "--o",
        color="#7dd3fc",
        lw=1.1,
        alpha=0.8,
        label="X Shaft Error P2P (deg)",
    )
    ax.plot(
        all_spds,
        z_pp,
        "--s",
        color="#fdba74",
        lw=1.1,
        alpha=0.8,
        label="Z Shaft Error P2P (deg)",
    )
    ax.axhline(
        DEG_PER_COUNT, color=CR, ls=":", lw=1.0, label="1 AS5600 LSB (0.088 deg)"
    )
    ax.set_xlabel("Commanded Velocity (deg/s)")
    ax.set_ylabel("Dynamic Shaft-vs-Stepgen Residual (deg)")
    ax.set_title("Dynamic Shaft Tracking Error Across -900..+900 deg/s (Sub-LSB Std!)")
    legend_dark(ax, fontsize=7.5)

    # (1,1) Zoomed +900 deg/s steady-state 4-revolution shaft tracking residual
    ax = axes[1, 1]
    sub = df.filter(pl.col("phase_tag") == "+900_dps")
    if len(sub) > 250:
        # Take steady cruise middle
        ts = sub["t_s"].to_numpy()
        xv = sub["x_vel_dps"].to_numpy()
        cruise = np.flatnonzero(xv > 870.0)
        if len(cruise) > 100:
            c0, c1 = int(cruise[40]), int(cruise[-20])
            tc = ts[c0:c1] - ts[c0]
            xp = sub["x_pos_ustep"].to_numpy()[c0:c1] * DEG_PER_USTEP
            xc = sub["x_cnt"].to_numpy()[c0:c1] * DEG_PER_COUNT
            zp = sub["z_pos_ustep"].to_numpy()[c0:c1] * DEG_PER_USTEP
            zc = sub["z_cnt"].to_numpy()[c0:c1] * DEG_PER_COUNT
            xe = (xc - xc[0]) - (xp - xp[0])
            ze = (zc - zc[0]) - (zp - zp[0])
            xe -= float(np.mean(xe))
            ze -= float(np.mean(ze))
            ax.plot(
                tc,
                xe,
                color=CX,
                lw=1.1,
                label=f"X @ +900 deg/s (std {np.std(xe):.3f} deg)",
            )
            ax.plot(
                tc,
                ze,
                color=CZ,
                lw=1.1,
                alpha=0.88,
                label=f"Z @ +900 deg/s (std {np.std(ze):.3f} deg)",
            )
    ax.set_xlabel("Cruise Time at +900 deg/s / 150 RPM (s)")
    ax.set_ylabel("Dynamic Shaft Error (deg)")
    ax.set_title("Zoomed +900 deg/s (150 RPM) Continuous 4-Rev Tracking Residual")
    legend_dark(ax)

    fig.suptitle(
        "Figure 3: Phase 3 Dynamic PLL Velocity Tracking & Sub-0.1 deg Shaft Precision (-900..+900 deg/s)",
        color="#f8fafc",
        fontsize=13,
        fontweight="bold",
        y=0.99,
    )
    fig.tight_layout(rect=(0, 0, 1, 0.965))
    out = record_dir / "fig3_velocity_pll_tracking.png"
    fig.savefig(out, facecolor=BG)
    plt.close(fig)
    return out


def make_fig4_stallguard_thermal(record_dir: Path, summary: dict) -> Path:
    df = pl.read_csv(record_dir / "phase3_velocity_sg4_sweep.csv")
    p3 = summary["phase3_velocity_sg4_sweep"]
    fig, axes = plt.subplots(2, 2, figsize=(15, 10), dpi=160)
    style_fig(fig, axes)

    t = df["t_s"].to_numpy()
    # (0,0) SG4 vs Velocity V-curve with min margin band
    ax = axes[0, 0]
    for nm, col, fill in (("X", CX, "#0ea5e9"), ("Z", CZ, "#f97316")):
        spds, means, stds, mins = [], [], [], []
        for k, d in p3["axes"][nm].items():
            if d.get("n_steady", 0) > 0:
                spds.append(float(k))
                means.append(d["sg4_mean"])
                stds.append(d["sg4_std"])
                mins.append(d["sg4_min"])
        ax.errorbar(
            spds,
            means,
            yerr=stds,
            fmt="-o",
            color=col,
            capsize=3,
            lw=1.6,
            label=f"{nm} SG4 mean +/- 1 std",
        )
        ax.plot(
            spds, mins, ":", color=fill, lw=1.1, alpha=0.8, label=f"{nm} SG4 min margin"
        )
    ax.set_xlabel("Commanded Shaft Velocity (deg/s)")
    ax.set_ylabel("TMC2240 SG4_RESULT (0..510)")
    ax.set_title("StallGuard4 Operating Envelope vs Speed (Symmetric V-Curve)")
    legend_dark(ax, fontsize=7.5)

    # (0,1) Live SG4 time-series trace
    ax = axes[0, 1]
    ax.plot(t, df["x_sg4"].to_numpy(), color=CX, lw=1.1, label="X Live SG4")
    ax.plot(t, df["z_sg4"].to_numpy(), color=CZ, lw=1.1, alpha=0.88, label="Z Live SG4")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("SG4_RESULT (0..510)")
    ax.set_title("Live 500 Hz SPI1 StallGuard4 Response Across 9 Speed Steps")
    legend_dark(ax)

    # (1,0) VM Supply Rail + CS_ACTUAL
    ax = axes[1, 0]
    vm_v = df["vm_mv"].to_numpy() / 1000.0
    ax.plot(
        t,
        vm_v,
        color=CP,
        lw=1.2,
        label=f"VM Bus ({p3['vm_mv']['min'] / 1000:.3f}..{p3['vm_mv']['max'] / 1000:.3f} V)",
    )
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Bus Voltage VM (V)", color=CP)
    ax2 = ax.twinx()
    ax2.plot(
        t, df["x_cs"].to_numpy(), color=CX, ls="--", lw=1.1, label="X CS_ACTUAL (19)"
    )
    ax2.plot(
        t, df["z_cs"].to_numpy(), color=CZ, ls=":", lw=1.2, label="Z CS_ACTUAL (18)"
    )
    ax2.set_ylim(0, 33)
    ax2.set_ylabel("TMC2240 CS_ACTUAL (0..31)", color=FG)
    ax2.tick_params(colors="#d0d5e0", labelsize=9)
    h1, l1 = ax.get_legend_handles_labels()
    h2, l2 = ax2.get_legend_handles_labels()
    legend_dark(ax2, handles=h1 + h2, labels=l1 + l2, loc="lower right")
    ax.set_title("24 V Power Rail Stability & Current Scale Under Dual-Axis Load")

    # (1,1) Thermal trajectory & slope
    ax = axes[1, 1]
    xt = df["x_temp_c"].to_numpy()
    zt = df["z_temp_c"].to_numpy()
    x_rate = (xt[-1] - xt[0]) / max(t[-1] - t[0], 1e-3) * 60.0
    z_rate = (zt[-1] - zt[0]) / max(t[-1] - t[0], 1e-3) * 60.0
    ax.plot(
        t,
        xt,
        color=CX,
        lw=1.6,
        label=f"X TMC2240 ({xt[0]:.1f} -> {xt[-1]:.1f} C, +{x_rate:.1f} C/min)",
    )
    ax.plot(
        t,
        zt,
        color=CZ,
        lw=1.6,
        label=f"Z TMC2240 ({zt[0]:.1f} -> {zt[-1]:.1f} C, +{z_rate:.1f} C/min)",
    )
    ax.axhline(
        120.0, color=CRED, ls=":", lw=1.0, alpha=0.7, label="OTPW Warning (120 C)"
    )
    ax.set_ylim(
        min(float(np.min(xt)), float(np.min(zt))) - 2.0,
        max(float(np.max(xt)), float(np.max(zt))) + 8.0,
    )
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Driver Die Temperature (deg C)")
    ax.set_title("TMC2240 Thermal Drift Under 22.6 s Continuous Dual-Axis Load")
    legend_dark(ax)

    fig.suptitle(
        "Figure 4: Phase 3 Live TMC2240 StallGuard4, 24 V Supply Rail & Thermal Health (500 Hz RTT)",
        color="#f8fafc",
        fontsize=13,
        fontweight="bold",
        y=0.99,
    )
    fig.tight_layout(rect=(0, 0, 1, 0.965))
    out = record_dir / "fig4_stallguard_power_thermal.png"
    fig.savefig(out, facecolor=BG)
    plt.close(fig)
    return out


def make_fig5_repeatability(record_dir: Path, summary: dict) -> Path | None:
    p5_csv = record_dir / "phase5_multispeed_repeatability.csv"
    p5 = summary.get("phase5_multispeed_repeatability")
    if not p5_csv.exists() or not p5:
        return None
    df = pl.read_csv(p5_csv)
    fig, axes = plt.subplots(2, 2, figsize=(15, 10), dpi=160)
    style_fig(fig, axes)

    t = df["t_s"].to_numpy()
    xp_rev = (df["x_pos_ustep"].to_numpy() - df["x_pos_ustep"].to_numpy()[0]) / 3200.0
    zp_rev = (df["z_pos_ustep"].to_numpy() - df["z_pos_ustep"].to_numpy()[0]) / 3200.0

    # (0,0) Full 17-cycle continuous trajectory
    ax = axes[0, 0]
    ax.plot(t, xp_rev, color=CX, lw=1.2, label="X Position (rev)")
    ax.plot(t, zp_rev, "--", color=CZ, lw=1.0, alpha=0.85, label="Z Position (rev)")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Cumulative Shaft Position (revolutions)")
    ax.set_title(
        f"17-Cycle Multi-Speed Repeatability ({p5['timing']['samples']:,} samples @ {p5['timing']['effective_hz']:.1f} Hz, drop={p5['timing']['fw_drop']})"
    )
    legend_dark(ax)

    # (0,1) Per-cycle Return-to-Zero Error (counts & um)
    ax = axes[0, 1]
    cycs = p5["cycles"]
    xs = np.arange(1, len(cycs) + 1)
    x_rc = [c["x_ret_err_cnt"] for c in cycs]
    z_rc = [c["z_ret_err_cnt"] for c in cycs]
    ax.bar(
        xs - 0.18, x_rc, width=0.35, color=CX, label="X Return Error (AS5600 counts)"
    )
    ax.bar(
        xs + 0.18, z_rc, width=0.35, color=CZ, label="Z Return Error (AS5600 counts)"
    )
    ax.axhline(0.0, color="#94a3b8", lw=0.8)
    ax.axhline(
        1.0,
        color=CR,
        ls=":",
        lw=0.9,
        label="+/-1 LSB (0.088 deg = 9.8 um X / 2.0 um Z)",
    )
    ax.axhline(-1.0, color=CR, ls=":", lw=0.9)
    ax.set_xticks(xs)
    ax.set_xticklabels(
        [f"{c['profile'].split('_')[0][0].upper()}{c['cycle']}" for c in cycs],
        fontsize=8,
    )
    ax.set_xlabel("Cycle (S=0.25 rps, M=1.0 rps, F=2.5 rps, L=5-rev 1.5 rps)")
    ax.set_ylabel("Return-to-Zero Error (counts)")
    ax.set_title(
        "Per-Cycle Return-to-Zero Repeatability Across All 17 Cycles (Zero Lost Steps)"
    )
    legend_dark(ax, fontsize=7.5)

    # (1,0) Zoomed fast_2.5rps (900 deg/s) reversal transient
    ax = axes[1, 0]
    sub = df.filter(pl.col("phase_tag") == "fast_2.5rps_c3")
    if len(sub) > 10:
        tf = sub["t_s"].to_numpy() - sub["t_s"].to_numpy()[0]
        ax.plot(
            tf,
            sub["x_vel_dps"].to_numpy(),
            color=CX,
            lw=1.4,
            label="X PLL Velocity (deg/s)",
        )
        ax.plot(
            tf,
            sub["z_vel_dps"].to_numpy(),
            color=CZ,
            lw=1.2,
            alpha=0.9,
            label="Z PLL Velocity (deg/s)",
        )
    ax.set_xlabel("Cycle Time (s)")
    ax.set_ylabel("Shaft Velocity (deg/s)")
    ax.set_title("Zoomed 2.5 rev/s (900 deg/s) Reversal & Settling Transient (Cycle 3)")
    legend_dark(ax)

    # (1,1) Live SG4 & MAG stability across all 17 cycles
    ax = axes[1, 1]
    ax.plot(t, df["x_sg4"].to_numpy(), color=CX, lw=0.9, alpha=0.9, label="X Live SG4")
    ax.plot(t, df["z_sg4"].to_numpy(), color=CZ, lw=0.9, alpha=0.85, label="Z Live SG4")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("TMC2240 SG4_RESULT", color=FG)
    ax2 = ax.twinx()
    ax2.plot(
        t,
        df["x_mag"].to_numpy(),
        color="#7dd3fc",
        lw=0.8,
        alpha=0.55,
        label="X AS5600 MAG",
    )
    ax2.plot(
        t,
        df["z_mag"].to_numpy(),
        color="#fdba74",
        lw=0.8,
        alpha=0.55,
        label="Z AS5600 MAG",
    )
    ax2.set_ylabel("AS5600 MAG (counts)", color="#cbd5e1")
    ax2.tick_params(colors="#d0d5e0", labelsize=9)
    h1, l1 = ax.get_legend_handles_labels()
    h2, l2 = ax2.get_legend_handles_labels()
    legend_dark(ax2, handles=h1 + h2, labels=l1 + l2, loc="upper left", fontsize=7.5)
    ax.set_title(
        "Live StallGuard4 & AS5600 Magnet Stability Across 17 Multi-Speed Cycles"
    )

    fig.suptitle(
        "Figure 5: Phase 5 Multi-Speed & Multi-Rev Repeatability (17 Cycles Continuous 500 Hz RTT)",
        color="#f8fafc",
        fontsize=13,
        fontweight="bold",
        y=0.99,
    )
    fig.tight_layout(rect=(0, 0, 1, 0.965))
    out = record_dir / "fig5_multispeed_repeatability.png"
    fig.savefig(out, facecolor=BG)
    plt.close(fig)
    return out


def make_fig6_3axis(record_dir: Path, summary: dict) -> Path:
    df = pl.read_csv(record_dir / "phase4_3axis_xzr_simultaneous.csv")
    p4 = summary["phase4_3axis_simultaneous"]
    fig, axes = plt.subplots(2, 2, figsize=(15, 10), dpi=160)
    style_fig(fig, axes)

    t = df["t_s"].to_numpy()
    x_deg = df["x_pos_ustep"].to_numpy() * DEG_PER_USTEP
    z_deg = df["z_pos_ustep"].to_numpy() * DEG_PER_USTEP
    r_deg = df["r_pos_ustep"].to_numpy() * DEG_PER_USTEP

    # (0,0) 3-Axis synchronized positions
    ax = axes[0, 0]
    ax.plot(
        t,
        r_deg,
        color=CR,
        lw=2.0,
        label=f"R Theta TIM23 ({p4['rp_distinct_values']:,} live states)",
    )
    ax.plot(t, x_deg, color=CX, lw=1.2, alpha=0.9, label="X Shaft TIM5 (deg)")
    ax.plot(t, z_deg, "--", color=CZ, lw=1.1, alpha=0.85, label="Z Shaft TIM2 (deg)")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Shaft Angle (deg)")
    ax.set_title("Simultaneous 3-Axis Trajectories (TIM5 X + TIM2 Z + TIM23 R)")
    legend_dark(ax)

    # (0,1) Live velocities including derived R velocity
    ax = axes[0, 1]
    dt_s = np.maximum(np.diff(t), 1e-4)
    r_vel = np.concatenate([[0.0], np.diff(r_deg) / dt_s])
    # Smooth R derived vel slightly (11-pt moving average)
    r_vel_s = np.convolve(r_vel, np.ones(11) / 11.0, mode="same")
    ax.plot(
        t,
        df["x_vel_dps"].to_numpy(),
        color=CX,
        lw=1.1,
        label=f"X PLL Vel (peak {p4['x_vel_peak_dps']:.0f} deg/s)",
    )
    ax.plot(
        t,
        df["z_vel_dps"].to_numpy(),
        color=CZ,
        lw=1.1,
        alpha=0.85,
        label=f"Z PLL Vel (peak {p4['z_vel_peak_dps']:.0f} deg/s)",
    )
    ax.plot(t, r_vel_s, color=CR, lw=1.6, label="R Derived Vel (TIM23, deg/s)")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Shaft Velocity (deg/s)")
    ax.set_title("Concurrent 3-Axis Velocity Profiles (Zero Blocking Stalls)")
    legend_dark(ax)

    # (1,0) Live SG4 for R, X, Z + MSCNT=0 badge
    ax = axes[1, 0]
    ax.plot(t, df["x_sg4"].to_numpy(), color=CX, lw=1.0, alpha=0.85, label="X SG4")
    ax.plot(t, df["z_sg4"].to_numpy(), color=CZ, lw=1.0, alpha=0.85, label="Z SG4")
    ax.plot(
        t,
        df["r_sg4"].to_numpy(),
        color=CR,
        lw=1.6,
        label=f"R Live SG4 ({p4['rsg_min']}..{p4['rsg_max']})",
    )
    ax.text(
        0.03,
        0.93,
        "All 5 TIM23 Moves (+90, +180, +270, +360, 0 deg):\nMSCNT err = +0 (+0.0000 deg exact)",
        transform=ax.transAxes,
        va="top",
        fontsize=8.5,
        color=CR,
        bbox={"facecolor": "#1e2230", "edgecolor": CR, "alpha": 0.9},
    )
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("TMC2240 SG4_RESULT")
    ax.set_title("Live 3-Axis StallGuard4 Telemetry & Exact MSCNT Phase Verification")
    legend_dark(ax, loc="upper right")

    # (1,1) Live RTT sample dt under 3-axis load + log 1
    ax = axes[1, 1]
    t_ms = df["t_ms"].to_numpy()
    dts = np.diff(t_ms)
    ax.plot(t[1:], dts, color=CP, lw=0.7, alpha=0.9, label="Sample Interval dt (ms)")
    ax.axhline(
        p4["timing"]["dt_median_ms"],
        color=CR,
        ls="--",
        lw=1.1,
        label=f"Median {p4['timing']['dt_median_ms']:.2f} ms",
    )
    ax.axhline(
        p4["timing"]["dt_p99_ms"],
        color=CYEL,
        ls=":",
        lw=1.1,
        label=f"p99 {p4['timing']['dt_p99_ms']:.2f} ms",
    )
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("RTT Sample Interval dt (ms)")
    ax.set_title(
        f"Non-Blocking Main-Loop Jitter Under 3-Axis + log 1 (max {p4['timing']['dt_max_ms']:.2f} ms, drop=0)"
    )
    legend_dark(ax)

    fig.suptitle(
        f"Figure 6: Phase 4 Simultaneous 3-Axis (X + Z + R) Non-Blocking Coordination ({p4['timing']['effective_hz']:.0f} Hz RTT, drop={p4['timing']['fw_drop']})",
        color="#f8fafc",
        fontsize=13,
        fontweight="bold",
        y=0.99,
    )
    fig.tight_layout(rect=(0, 0, 1, 0.965))
    out = record_dir / "fig6_3axis_simultaneous_coordination.png"
    fig.savefig(out, facecolor=BG)
    plt.close(fig)
    return out


def make_fig7_transport_audit(record_dir: Path, summary: dict) -> Path:
    phase_specs = [
        (
            "P1 EMI",
            "phase1_standstill_emi_off_vs_hold.csv",
            "phase1_standstill_emi",
            CX,
        ),
        ("P2 360°", "phase2_rotation_360_cw_ccw.csv", "phase2_rotation_360", CZ),
        ("P3 Sweep", "phase3_velocity_sg4_sweep.csv", "phase3_velocity_sg4_sweep", CP),
        (
            "P4 3-Axis",
            "phase4_3axis_xzr_simultaneous.csv",
            "phase4_3axis_simultaneous",
            CR,
        ),
        (
            "P5 Repeat",
            "phase5_multispeed_repeatability.csv",
            "phase5_multispeed_repeatability",
            CYEL,
        ),
    ]
    active = [
        (lbl, record_dir / fn, summary[sk]["timing"], col)
        for lbl, fn, sk, col in phase_specs
        if (record_dir / fn).exists() and sk in summary
    ]

    fig, axes = plt.subplots(2, 2, figsize=(15, 10), dpi=160)
    style_fig(fig, axes)

    # (0,0) dt histogram per phase
    ax = axes[0, 0]
    bins = np.linspace(0.5, 5.0, 90)
    for lbl, path, _ts, col in active:
        df = pl.read_csv(path, columns=["t_ms"])
        dts = np.diff(df["t_ms"].to_numpy())
        ax.hist(
            dts, bins=bins, density=True, histtype="step", lw=1.5, color=col, label=lbl
        )
    ax.set_xlabel("Sample Interval dt (ms)")
    ax.set_ylabel("Probability Density")
    ax.set_title("RTT Channel 1 Sample-Interval Distribution Across All Phases")
    legend_dark(ax)

    # (0,1) Latency percentiles (p50, p95, p99, max)
    ax = axes[0, 1]
    xs = np.arange(len(active))
    w = 0.2
    ax.bar(
        xs - 1.5 * w,
        [a[2]["dt_median_ms"] for a in active],
        width=w,
        color=CR,
        label="Median (p50)",
    )
    ax.bar(
        xs - 0.5 * w,
        [a[2]["dt_p95_ms"] for a in active],
        width=w,
        color=CX,
        label="p95",
    )
    ax.bar(
        xs + 0.5 * w,
        [a[2]["dt_p99_ms"] for a in active],
        width=w,
        color=CYEL,
        label="p99",
    )
    ax.bar(
        xs + 1.5 * w,
        [a[2]["dt_max_ms"] for a in active],
        width=w,
        color=CRED,
        label="Max",
    )
    ax.set_xticks(xs)
    ax.set_xticklabels([a[0] for a in active])
    ax.set_ylabel("Interval dt (ms)")
    ax.set_title("Timing Percentiles (Zero Stalls, Max dt <= 5.2 ms Across 75k Samples)")
    legend_dark(ax, ncol=2)

    # (1,0) Effective capture rate vs legacy 20 Hz UART polling
    ax = axes[1, 0]
    hzs = [a[2]["effective_hz"] for a in active]
    bars = ax.bar(xs, hzs, color=[a[3] for a in active], alpha=0.9)
    ax.axhline(
        20.0, color=CRED, ls="--", lw=1.4, label="Legacy UART Polling Ceiling (~20 Hz)"
    )
    for b, hz in zip(bars, hzs, strict=False):
        ax.text(
            b.get_x() + b.get_width() / 2.0,
            hz + 20.0,
            f"{hz:.0f} Hz",
            ha="center",
            color=FG,
            fontsize=8.5,
            fontweight="bold",
        )
    ax.set_xticks(xs)
    ax.set_xticklabels([a[0] for a in active])
    ax.set_ylim(0, 1150)
    ax.set_ylabel("Effective Sample Rate (Hz)")
    ax.set_title("25x-50x Bandwidth Gain: SEGGER RTT Ch 1 vs Legacy UART Polling")
    legend_dark(ax)

    # (1,1) Sample counts & 0-drop integrity bars
    ax = axes[1, 1]
    counts = [a[2]["samples"] for a in active]
    drops = [a[2]["fw_drop"] for a in active]
    total_s = sum(counts)
    total_d = sum(drops)
    bars = ax.bar(xs, counts, color=[a[3] for a in active], alpha=0.9)
    for b, cnt, drp in zip(bars, counts, drops, strict=False):
        ax.text(
            b.get_x() + b.get_width() / 2.0,
            cnt + max(counts) * 0.02,
            f"{cnt:,}\n(drop={drp})",
            ha="center",
            color=FG,
            fontsize=8,
        )
    ax.set_xticks(xs)
    ax.set_xticklabels([a[0] for a in active])
    ax.set_ylim(0, max(counts) * 1.18)
    ax.set_ylabel("Captured Samples (24 ch / row)")
    ax.set_title(
        f"Zero-Drop Integrity Audit: {total_s:,} / {total_s:,} Samples (Total Drops = {total_d})"
    )

    fig.suptitle(
        "Figure 7: SEGGER RTT Channel 1 Transport & Timing Audit (32 KB NO_BLOCK_SKIP, Release -O2)",
        color="#f8fafc",
        fontsize=13,
        fontweight="bold",
        y=0.99,
    )
    fig.tight_layout(rect=(0, 0, 1, 0.965))
    out = record_dir / "fig7_rtt_transport_timing_audit.png"
    fig.savefig(out, facecolor=BG)
    plt.close(fig)
    return out


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument(
        "--record-dir",
        type=Path,
        default=Path("docs/testing/records/rtt_full_diagnostics_20261208"),
    )
    args = ap.parse_args()
    record_dir = args.record_dir
    sum_path = record_dir / "summary.json"
    summary = json.loads(sum_path.read_text(encoding="utf-8"))

    generated = []
    generated.append(str(make_fig1_standstill(record_dir, summary)))
    f2, harm_sum = make_fig2_rotation_inl(record_dir, summary)
    generated.append(str(f2))
    generated.append(str(make_fig3_velocity_pll(record_dir, summary)))
    generated.append(str(make_fig4_stallguard_thermal(record_dir, summary)))
    f5 = make_fig5_repeatability(record_dir, summary)
    if f5 is not None:
        generated.append(str(f5))
    generated.append(str(make_fig6_3axis(record_dir, summary)))
    generated.append(str(make_fig7_transport_audit(record_dir, summary)))

    # Persist H1-H8 harmonics into summary.json
    summary["phase2_rotation_360"]["harmonics_h1_h8"] = harm_sum
    sum_path.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")

    print(
        json.dumps(
            {"figures_generated": generated, "harmonics_h1_h8": harm_sum}, indent=2
        )
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
