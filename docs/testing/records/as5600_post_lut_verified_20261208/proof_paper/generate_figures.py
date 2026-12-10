"""Generate publication-grade vector figures for the AS5600 LUT Calibration Proof Paper (Polars-based)."""
import cmath
import math
from pathlib import Path

import matplotlib as mpl
import matplotlib.pyplot as plt
import polars as pl
import scienceplots  # noqa: F401

REC_DIR = Path(
    r"C:\Users\limbongmoris\Documents\kampus\XZ-Manipulator-Controls\docs\testing\records\as5600_post_lut_verified_20261208"
)
OUT_DIR = REC_DIR / "proof_paper"
OUT_DIR.mkdir(parents=True, exist_ok=True)

plt.style.use(["science", "no-latex"])
mpl.rcParams.update({
    "font.family": "serif",
    "font.serif": ["STIXGeneral", "DejaVu Serif", "Times New Roman"],
    "mathtext.fontset": "stix",
    "font.size": 7.8,
    "axes.titlesize": 8.0,
    "axes.labelsize": 7.6,
    "xtick.labelsize": 7.0,
    "ytick.labelsize": 7.0,
    "legend.fontsize": 6.5,
    "axes.linewidth": 0.7,
    "lines.linewidth": 1.15,
    "svg.fonttype": "none",
})

# Colorblind-safe Okabe-Ito academic palette
C_UNCAL_X = "#D55E00"   # vermilion
C_LUT_X = "#0072B2"     # deep blue
C_UNCAL_Z = "#E69F00"   # amber
C_LUT_Z = "#009E73"     # teal green
C_BAND = "#CBD5E1"      # light slate


def unwrap_deg(counts: list[float]) -> list[float]:
    """Unwrap 12-bit encoder counts (0..4095) into continuous degrees."""
    scale = 360.0 / 4096.0
    out = [counts[0] * scale]
    for i in range(1, len(counts)):
        d = (counts[i] - counts[i - 1]) * scale
        if d > 180.0:
            d -= 360.0
        elif d < -180.0:
            d += 360.0
        out.append(out[-1] + d)
    return out


def rfft_harmonics(samples: list[float], max_k: int = 8) -> list[float]:
    """Exact single-sided DFT harmonic amplitudes H1..H_max_k (deg)."""
    n = len(samples)
    amps = []
    for k in range(1, max_k + 1):
        acc = 0j
        for m, val in enumerate(samples):
            acc += val * cmath.exp(-2j * math.pi * k * m / n)
        amps.append(2.0 * abs(acc) / n)
    return amps


def extract_axis(df: pl.DataFrame, axis: str) -> dict:
    sub = df.filter((pl.col("axis") == axis) & (pl.col("direction") == "fwd"))
    out = {}
    for col in ("raw_uncal", "raw"):
        grp = (
            sub.group_by(["stop_idx", "cmd_deg"])
            .agg(pl.col(col).mean().alias("val"))
            .sort("stop_idx")
        )
        cmd = grp["cmd_deg"].to_list()
        ang = unwrap_deg(grp["val"].to_list())
        a0 = ang[0]
        raw_err = [(a - a0) - c for a, c in zip(ang, cmd)]
        mean_err = sum(raw_err) / len(raw_err)
        err = [e - mean_err for e in raw_err]

        p2p = max(err) - min(err)
        rms = math.sqrt(sum(e * e for e in err) / len(err))
        harmonics = rfft_harmonics(err[:-1], max_k=8)
        out[col] = {
            "cmd": cmd,
            "err": err,
            "p2p": p2p,
            "rms": rms,
            "harmonics": harmonics,
        }
    return out


def main():
    df = pl.read_csv(REC_DIR / "phase1a_rotation_360.csv")
    x_data = extract_axis(df, "x")
    z_data = extract_axis(df, "z")

    x_p2p_red = x_data["raw_uncal"]["p2p"] / x_data["raw"]["p2p"]
    x_rms_red = x_data["raw_uncal"]["rms"] / x_data["raw"]["rms"]
    z_p2p_red = z_data["raw_uncal"]["p2p"] / z_data["raw"]["p2p"]
    z_rms_red = z_data["raw_uncal"]["rms"] / z_data["raw"]["rms"]

    fig, axes = plt.subplots(
        1, 3,
        figsize=(7.2, 2.32),
        gridspec_kw={"width_ratios": [1.08, 1.08, 1.12]},
    )

    lsb = 360.0 / 4096.0  # 0.08789 deg

    # --- Panel (a): X-Axis 360-deg INL ---
    ax = axes[0]
    ax.axhspan(-lsb, lsb, color=C_BAND, alpha=0.48, zorder=0, label="±1 LSB (±0.088°)")
    ax.axhline(0.0, color="#64748B", lw=0.5, ls=":", zorder=1)
    ax.plot(
        x_data["raw_uncal"]["cmd"], x_data["raw_uncal"]["err"],
        color=C_UNCAL_X, ls="--", lw=1.05, alpha=0.92,
        label=f"Raw uncal ({x_data['raw_uncal']['p2p']:.2f}° P2P)",
    )
    ax.plot(
        x_data["raw"]["cmd"], x_data["raw"]["err"],
        color=C_LUT_X, ls="-", lw=1.35,
        label=f"Flash-LUT ({x_data['raw']['p2p']:.2f}° P2P)",
    )
    ax.set_title(f"(a) X-Axis INL ({x_p2p_red:.1f}× P2P, {x_rms_red:.1f}× RMS)", pad=5)
    ax.set_xlabel(r"Commanded Angle $\theta$ (deg)")
    ax.set_ylabel(r"Angular Error $e(\theta)$ (deg)")
    ax.set_xlim(0, 360)
    ax.set_xticks([0, 90, 180, 270, 360])
    ax.set_ylim(-1.12, 1.12)
    ax.legend(
        loc="lower right", frameon=True, facecolor="white",
        framealpha=0.92, edgecolor="none", borderpad=0.22, handlelength=1.4,
    )
    ax_r0 = ax.twinx()
    ax_r0.set_ylim(-1.12 * 40000 / 360, 1.12 * 40000 / 360)
    ax_r0.set_ylabel(r"Linear ($\mu$m)", labelpad=2)
    ax_r0.tick_params(axis="y", labelsize=6.6)

    # --- Panel (b): Z-Axis 360-deg INL ---
    ax = axes[1]
    ax.axhspan(-lsb, lsb, color=C_BAND, alpha=0.48, zorder=0, label="±1 LSB (±0.088°)")
    ax.axhline(0.0, color="#64748B", lw=0.5, ls=":", zorder=1)
    ax.plot(
        z_data["raw_uncal"]["cmd"], z_data["raw_uncal"]["err"],
        color=C_UNCAL_Z, ls="--", lw=1.05, alpha=0.95,
        label=f"Raw uncal ({z_data['raw_uncal']['p2p']:.2f}° P2P)",
    )
    ax.plot(
        z_data["raw"]["cmd"], z_data["raw"]["err"],
        color=C_LUT_Z, ls="-", lw=1.35,
        label=f"Flash-LUT ({z_data['raw']['p2p']:.2f}° P2P)",
    )
    ax.set_title(f"(b) Z-Axis INL ({z_p2p_red:.1f}× P2P, {z_rms_red:.1f}× RMS)", pad=5)
    ax.set_xlabel(r"Commanded Angle $\theta$ (deg)")
    ax.set_ylabel(r"Angular Error $e(\theta)$ (deg)")
    ax.set_xlim(0, 360)
    ax.set_xticks([0, 90, 180, 270, 360])
    ax.set_ylim(-0.72, 0.72)
    ax.legend(
        loc="upper center", frameon=True, facecolor="white",
        framealpha=0.92, edgecolor="none", borderpad=0.22, handlelength=1.4,
    )
    ax_r1 = ax.twinx()
    ax_r1.set_ylim(-0.72 * 8000 / 360, 0.72 * 8000 / 360)
    ax_r1.set_ylabel(r"Linear ($\mu$m)", labelpad=2)
    ax_r1.tick_params(axis="y", labelsize=6.6)

    # --- Panel (c): Harmonic Spectrum H1-H8 (Before vs After) ---
    ax = axes[2]
    k = list(range(1, 9))
    w = 0.20
    ax.bar([i - 1.5 * w for i in k], x_data["raw_uncal"]["harmonics"], width=w, color=C_UNCAL_X, alpha=0.88, label="X Raw")
    ax.bar([i - 0.5 * w for i in k], x_data["raw"]["harmonics"], width=w, color=C_LUT_X, label="X LUT")
    ax.bar([i + 0.5 * w for i in k], z_data["raw_uncal"]["harmonics"], width=w, color=C_UNCAL_Z, alpha=0.90, label="Z Raw")
    ax.bar([i + 1.5 * w for i in k], z_data["raw"]["harmonics"], width=w, color=C_LUT_Z, label="Z LUT")
    ax.axhline(0.02, color="#334155", ls="--", lw=0.75, zorder=4)
    ax.text(8.4, 0.028, "0.02° ceiling", ha="right", va="bottom", fontsize=6.2, color="#334155")
    ax.set_title(r"(c) Spatial Harmonics $H_1$–$H_8$", pad=5)
    ax.set_xlabel(r"Harmonic Order $k$")
    ax.set_ylabel("Amplitude (deg)")
    ax.set_xticks(k)
    ax.set_xticklabels([f"$H_{i}$" for i in k])
    ax.set_ylim(0, 0.46)
    ax.legend(
        loc="upper right", bbox_to_anchor=(0.99, 0.99), ncol=2,
        frameon=True, facecolor="white", framealpha=0.94, edgecolor="none",
        columnspacing=0.5, handletextpad=0.3, handlelength=1.0,
    )

    fig.subplots_adjust(left=0.068, right=0.985, bottom=0.19, top=0.87, wspace=0.60)
    svg_path = OUT_DIR / "fig_inl_harmonics.svg"
    png_path = OUT_DIR / "fig_inl_harmonics.png"
    fig.savefig(svg_path)
    fig.savefig(png_path, dpi=250)
    plt.close(fig)
    print(f"Wrote {svg_path} and {png_path} (Polars-only)")


if __name__ == "__main__":
    main()
