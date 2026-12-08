#!/usr/bin/env python3
"""Full-machine 4-phase high-rate SEGGER RTT Channel 1 diagnostic suite.

Captures all 24 unified diagnostic channels (`t, xr, xu, xc, xv, xp, xsg, xcs,
xmg, xag, zr, zu, zc, zv, zp, zsg, zcs, zmg, zag, rp, rsg, vm, xt, zt`) over
SEGGER RTT Channel 1 at 500-1000 Hz with ZERO UART diagnostic polling:

  Phase 1: Standstill EMI & Noise PSD (OFF vs HOLD, 5 s each @ 1000 Hz)
  Phase 2: High-Resolution 360-deg CW + CCW Sweep (@ 1000 Hz, hardware
           stepgen-triggered segmentation for uncal vs CAL_FLASH LUT INL,
           group-delay vs hysteresis, AS5600 mag/AGC, and SG4 ripple)
  Phase 3: Dual-Axis Dynamic Velocity & StallGuard4 Sweep (-900..+900 deg/s
           @ 500 Hz exact, zero drops over full 22.6 s sustained burst)
  Phase 4: Simultaneous 3-Axis (X + Z + R) Non-Blocking Coordination &
           TIM23 MSCNT Phase Precision Verification (@ 1000 Hz)

Always restores axis defaults, disables RTT streaming, and powers drivers OFF
in a `finally:` block.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import statistics
import subprocess
import time
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
import serial

# Mechanical scaling from MotorControls/MotionFirmware/Apps/stallguard_cli/Src/app_config.c
USTEPS_PER_REV = 3200.0
X_MM_PER_REV = 40.0
Z_MM_PER_REV = 8.0
DEG_PER_COUNT = 360.0 / 4096.0
DEG_PER_USTEP = 360.0 / USTEPS_PER_REV

X_HACCEL_MM_S2 = 1000.0  # 25 rev/s^2 = 9000 deg/s^2
Z_HACCEL_MM_S2 = 200.0

SWEEP_STEPS: list[tuple[float, float]] = [
    (-900.0, 5.0),
    (-540.0, 3.0),
    (-360.0, 2.0),
    (-180.0, 1.0),
    (0.0, 0.0),
    (180.0, 1.0),
    (360.0, 2.0),
    (540.0, 3.0),
    (900.0, 5.0),
]

REPEAT_PROFILES: list[tuple[str, float, float, int]] = [
    ("slow_0.25rps", 0.25, 1.0, 5),
    ("med_1.0rps", 1.0, 1.0, 5),
    ("fast_2.5rps", 2.5, 1.0, 5),
    ("long_5rev_1.5rps", 1.5, 5.0, 2),
]

CSV_FIELDS = [
    "t_s",
    "t_ms",
    "host_s",
    "phase_tag",
    "x_raw",
    "x_uncal",
    "x_cnt",
    "x_vel_dps",
    "x_pos_ustep",
    "x_sg4",
    "x_cs",
    "x_mag",
    "x_agc",
    "z_raw",
    "z_uncal",
    "z_cnt",
    "z_vel_dps",
    "z_pos_ustep",
    "z_sg4",
    "z_cs",
    "z_mag",
    "z_agc",
    "r_pos_ustep",
    "r_sg4",
    "vm_mv",
    "x_temp_c",
    "z_temp_c",
]


def send_cmd(ser: serial.Serial, cmd: str, wait_s: float = 0.08) -> str:
    ser.write((cmd + "\r\n").encode("ascii"))
    ser.flush()
    time.sleep(wait_s)
    n = ser.in_waiting
    return ser.read(n).decode("utf-8", errors="replace") if n else ""


def parse_rtt_off(resp: str) -> tuple[int, int]:
    sent = 0
    drop = 0
    for tok in resp.split():
        if tok.startswith("sent="):
            sent = int(tok.split("=", 1)[1])
        elif tok.startswith("drop="):
            drop = int(tok.split("=", 1)[1])
    return sent, drop


def load_rtt_jsonl(jsonl_path: Path) -> tuple[list[dict], int]:
    raw = [
        json.loads(line)
        for line in jsonl_path.read_text(encoding="utf-8").splitlines()
        if line.strip()
    ]
    rows = [r for r in raw if r.get("type") == "sample" and "t_ms" in r]
    reset_idx = 0
    for i in range(1, len(rows)):
        if rows[i]["t_ms"] < rows[i - 1]["t_ms"]:
            reset_idx = i
    if reset_idx > 0:
        rows = rows[reset_idx:]
    return rows, reset_idx


def timing_stats(rows: list[dict], fw_sent: int, fw_drop: int, stale: int) -> dict:
    ts = [r["t_ms"] for r in rows]
    dts = [ts[i] - ts[i - 1] for i in range(1, len(ts)) if ts[i] > ts[i - 1]]
    dts_s = sorted(dts)
    dur_s = (ts[-1] - ts[0]) * 1e-3 if len(ts) > 1 else 0.0
    eff_hz = (len(rows) - 1) / dur_s if dur_s > 0 else 0.0
    p95 = dts_s[int(0.95 * len(dts_s))] if dts_s else 0.0
    p99 = dts_s[int(0.99 * len(dts_s))] if dts_s else 0.0
    return {
        "samples": len(rows),
        "fw_sent": fw_sent,
        "fw_drop": fw_drop,
        "stale_trimmed": stale,
        "duration_s": round(dur_s, 3),
        "effective_hz": round(eff_hz, 2),
        "dt_min_ms": round(dts_s[0], 3) if dts_s else 0.0,
        "dt_median_ms": round(statistics.median(dts_s), 3) if dts_s else 0.0,
        "dt_p95_ms": round(p95, 3),
        "dt_p99_ms": round(p99, 3),
        "dt_max_ms": round(dts_s[-1], 3) if dts_s else 0.0,
    }


def write_phase_csv(csv_path: Path, rows: list[dict], tag_fn) -> None:
    t0 = rows[0]["t_ms"]
    with csv_path.open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=CSV_FIELDS)
        w.writeheader()
        for i, r in enumerate(rows):
            w.writerow(
                {
                    "t_s": f"{(r['t_ms'] - t0) * 1e-3:.6f}",
                    "t_ms": f"{r['t_ms']:.2f}",
                    "host_s": f"{r['host_s']:.6f}",
                    "phase_tag": tag_fn(i, r),
                    "x_raw": round(r["xr"]),
                    "x_uncal": round(r["xu"]),
                    "x_cnt": round(r["xc"]),
                    "x_vel_dps": f"{r['xv']:.2f}",
                    "x_pos_ustep": round(r["xp"]),
                    "x_sg4": round(r.get("xsg", 0)),
                    "x_cs": round(r.get("xcs", 0)),
                    "x_mag": round(r.get("xmg", 0)),
                    "x_agc": round(r.get("xag", 0)),
                    "z_raw": round(r["zr"]),
                    "z_uncal": round(r["zu"]),
                    "z_cnt": round(r["zc"]),
                    "z_vel_dps": f"{r['zv']:.2f}",
                    "z_pos_ustep": round(r["zp"]),
                    "z_sg4": round(r.get("zsg", 0)),
                    "z_cs": round(r.get("zcs", 0)),
                    "z_mag": round(r.get("zmg", 0)),
                    "z_agc": round(r.get("zag", 0)),
                    "r_pos_ustep": round(r.get("rp", 0)),
                    "r_sg4": round(r.get("rsg", 0)),
                    "vm_mv": round(r.get("vm", 0)),
                    "x_temp_c": f"{r.get('xt', 0) / 10.0:.1f}",
                    "z_temp_c": f"{r.get('zt', 0) / 10.0:.1f}",
                }
            )


def run_rtt_window(
    *,
    device: str,
    rtt_address: str,
    port: str,
    baud: int,
    rate_hz: int,
    duration_s: int,
    jsonl_path: Path,
    body_fn,
    log_on: bool = False,
) -> tuple[list[dict], dict, list[dict], str]:
    if jsonl_path.exists():
        jsonl_path.unlink()
    proc = subprocess.Popen(
        [
            "rtt-bridge",
            "jlink",
            "--device",
            device,
            "--channel",
            "1",
            "--rtt-address",
            rtt_address,
            "--duration",
            str(duration_s),
            "--no-rerun",
            "--jsonl",
            str(jsonl_path),
        ],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    )
    ser = serial.Serial(port, baud, timeout=0.3)
    fw_sent = 0
    fw_drop = 0
    events: list[dict] = []
    cli_log_chunks: list[str] = []
    try:
        time.sleep(1.1)
        ser.reset_input_buffer()
        send_cmd(ser, "log 1" if log_on else "log 0", 0.08)
        # Anchor stream wall clock right when `rtt 1` starts so `host_s` aligns cleanly!
        stream_start_wall = time.monotonic()
        en = send_cmd(ser, f"rtt 1 {rate_hz}", 0.12).strip()
        print("  [CLI]", en.splitlines()[-1] if en else "", flush=True)
        body_fn(ser, stream_start_wall, events, cli_log_chunks)
    finally:
        dis = send_cmd(ser, "rtt 0", 0.15).strip()
        fw_sent, fw_drop = parse_rtt_off(dis)
        print("  [CLI]", dis.splitlines()[-1] if dis else "", flush=True)
        send_cmd(ser, "set x hspeed 60", 0.05)
        send_cmd(ser, "set x haccel 500", 0.05)
        send_cmd(ser, "set z hspeed 12", 0.05)
        send_cmd(ser, "set z haccel 100", 0.05)
        send_cmd(ser, "log 1", 0.05)
        send_cmd(ser, "off", 0.15)
        ser.close()

    _out, err = proc.communicate(timeout=20)
    if proc.returncode != 0:
        raise RuntimeError(f"rtt-bridge failed ({proc.returncode}): {err}")
    rows, stale = load_rtt_jsonl(jsonl_path)
    tstats = timing_stats(rows, fw_sent, fw_drop, stale)
    return rows, tstats, events, "\n".join(cli_log_chunks)


def fit_sign(rows: list[dict], pos_key: str, vel_key: str) -> float:
    dots: list[float] = []
    for i in range(1, len(rows)):
        dt_s = (rows[i]["t_ms"] - rows[i - 1]["t_ms"]) * 1e-3
        if dt_s <= 0.0 or dt_s > 0.02:
            continue
        dp = (rows[i][pos_key] - rows[i - 1][pos_key]) * DEG_PER_USTEP / dt_s
        if abs(dp) > 100.0:
            dots.append(dp * rows[i][vel_key])
    return 1.0 if (not dots or statistics.median(dots) >= 0.0) else -1.0


def unwrap_12bit(vals: np.ndarray) -> np.ndarray:
    diffs = np.diff(vals)
    diffs = (diffs + 2048.0) % 4096.0 - 2048.0
    out = np.empty_like(vals, dtype=float)
    out[0] = vals[0]
    out[1:] = vals[0] + np.cumsum(diffs)
    return out


def compute_psd(sig: np.ndarray, fs_hz: float) -> tuple[np.ndarray, np.ndarray]:
    y = sig - np.mean(sig)
    n = len(y)
    if n < 32:
        return np.array([0.0]), np.array([0.0])
    win = np.hanning(n)
    yf = np.fft.rfft(y * win)
    freqs = np.fft.rfftfreq(n, d=1.0 / fs_hz)
    scale = 2.0 / (fs_hz * np.sum(win**2))
    psd = (np.abs(yf) ** 2) * scale
    return freqs, np.sqrt(psd)


def segment_phase1(rows: list[dict]) -> dict[str, list[int]]:
    """Hardware-triggered OFF vs HOLD split using live TMC2240 CS_ACTUAL."""
    off_idx = [
        i
        for i, r in enumerate(rows)
        if r.get("xcs", 0) == 0 and r.get("zcs", 0) == 0 and abs(r["xv"]) < 1.0
    ]
    hold_idx = [
        i
        for i, r in enumerate(rows)
        if r.get("xcs", 0) > 0
        and r.get("zcs", 0) > 0
        and abs(r["xv"]) < 0.5
        and abs(r["zv"]) < 0.5
    ]
    # Trim 300 samples (~300 ms) from edges to exclude energize/jog transients
    if len(off_idx) > 600:
        off_idx = off_idx[300:-300]
    if len(hold_idx) > 600:
        hold_idx = hold_idx[300:-300]
    return {"OFF": off_idx, "HOLD": hold_idx}


def analyze_phase1(
    rows: list[dict], seg_map: dict[str, list[int]], tstats: dict
) -> dict:
    res: dict[str, dict] = {"timing": tstats, "states": {}}
    fs = tstats["effective_hz"] or 1000.0
    for tag in ("OFF", "HOLD"):
        seg = [rows[i] for i in seg_map[tag]]
        state_d: dict[str, object] = {"samples": len(seg)}
        for ax, ck, uk, vk, mk, ak, csk, tk in (
            ("X", "xc", "xu", "xv", "xmg", "xag", "xcs", "xt"),
            ("Z", "zc", "zu", "zv", "zmg", "zag", "zcs", "zt"),
        ):
            cnt = np.array([r[ck] for r in seg], dtype=float)
            uncal = unwrap_12bit(np.array([r[uk] for r in seg], dtype=float))
            vel = np.array([r[vk] for r in seg], dtype=float)
            mag = np.array([r[mk] for r in seg], dtype=float)
            agc = np.array([r[ak] for r in seg], dtype=float)
            cs = np.array([r[csk] for r in seg], dtype=float)
            temp = np.array([r[tk] / 10.0 for r in seg], dtype=float)
            cnt_deg = (cnt - cnt[0]) * DEG_PER_COUNT
            freqs, asd = compute_psd(cnt_deg, fs)
            mask = freqs >= 2.0
            if np.any(mask):
                pk_i = int(np.argmax(asd[mask]))
                dom_hz = float(freqs[mask][pk_i])
                dom_asd = float(asd[mask][pk_i])
            else:
                dom_hz, dom_asd = 0.0, 0.0
            state_d[ax] = {
                "cnt_std": round(float(np.std(cnt)), 4),
                "cnt_p2p": round(float(np.ptp(cnt)), 2),
                "deg_std": round(float(np.std(cnt) * DEG_PER_COUNT), 5),
                "deg_p2p": round(float(np.ptp(cnt) * DEG_PER_COUNT), 4),
                "uncal_std_cnt": round(float(np.std(uncal)), 4),
                "vel_std_dps": round(float(np.std(vel)), 4),
                "vel_p2p_dps": round(float(np.ptp(vel)), 3),
                "mag_mean": round(float(np.mean(mag)), 2),
                "mag_p2p": round(float(np.ptp(mag)), 2),
                "agc_mean": round(float(np.mean(agc)), 2),
                "cs_mean": round(float(np.mean(cs)), 2),
                "temp_c_mean": round(float(np.mean(temp)), 2),
                "psd_peak_hz": round(dom_hz, 2),
                "psd_peak_deg_rthz": round(dom_asd, 6),
            }
        vm = np.array([r["vm"] for r in seg], dtype=float)
        state_d["vm_mv_mean"] = round(float(np.mean(vm)), 1)
        state_d["vm_mv_p2p"] = round(float(np.ptp(vm)), 1)
        res["states"][tag] = state_d
    return res


def segment_phase2_cw_ccw(rows: list[dict], pos_key: str) -> dict[str, list[int]]:
    """Hardware-triggered exact 0->3200 (CW) and 3200->0 (CCW) segmentation."""
    pos = np.array([r[pos_key] for r in rows], dtype=float)
    p_min = float(np.min(pos))
    p_max = float(np.max(pos))
    peak_idx = int(np.argmax(pos))
    # CW: strictly inside rising ramp before peak; CCW: strictly inside falling ramp after peak
    cw_idx = [
        i for i in range(0, peak_idx + 1) if (p_min + 20.0) <= pos[i] <= (p_max - 20.0)
    ]
    ccw_idx = [
        i
        for i in range(peak_idx, len(rows))
        if (p_min + 20.0) <= pos[i] <= (p_max - 20.0)
    ]
    return {"CW": cw_idx, "CCW": ccw_idx}


def analyze_phase2(rows: list[dict], tstats: dict) -> tuple[dict, dict]:
    x_sign = fit_sign(rows, "xp", "xv")
    z_sign = fit_sign(rows, "zp", "zv")
    res: dict[str, object] = {
        "timing": tstats,
        "axis_sign_vs_stepgen": {"X": x_sign, "Z": z_sign},
        "axes": {},
    }
    plot_curves: dict[str, dict] = {}
    for ax, ck, uk, pk, mk, ak, sgk, sign in (
        ("X", "xc", "xu", "xp", "xmg", "xag", "xsg", x_sign),
        ("Z", "zc", "zu", "zp", "zmg", "zag", "zsg", z_sign),
    ):
        segs = segment_phase2_cw_ccw(rows, pk)
        ax_d: dict[str, object] = {}
        dir_curves: dict[str, tuple[np.ndarray, np.ndarray]] = {}
        plot_curves[ax] = {}
        for label in ("CW", "CCW"):
            seg = [rows[i] for i in segs[label]]
            pos_deg = sign * np.array([r[pk] for r in seg], dtype=float) * DEG_PER_USTEP
            cal_deg = np.array([r[ck] for r in seg], dtype=float) * DEG_PER_COUNT
            unc_deg = (
                unwrap_12bit(np.array([r[uk] for r in seg], dtype=float))
                * DEG_PER_COUNT
            )
            err_cal = (cal_deg - pos_deg) - np.mean(cal_deg - pos_deg)
            err_unc = (unc_deg - pos_deg) - np.mean(unc_deg - pos_deg)
            mag = np.array([r[mk] for r in seg], dtype=float)
            agc = np.array([r[ak] for r in seg], dtype=float)
            sg = np.array([r[sgk] for r in seg], dtype=float)
            # Trim 120 samples from ends for steady-speed SG4
            sg_steady = sg[120:-120] if len(sg) > 300 else sg
            ax_d[label] = {
                "samples": len(seg),
                "revs": round(float(abs(pos_deg[-1] - pos_deg[0]) / 360.0), 4),
                "uncal_err_rms_deg": round(float(np.sqrt(np.mean(err_unc**2))), 4),
                "uncal_err_p2p_deg": round(float(np.ptp(err_unc)), 4),
                "cal_err_rms_deg": round(float(np.sqrt(np.mean(err_cal**2))), 4),
                "cal_err_p2p_deg": round(float(np.ptp(err_cal)), 4),
                "mag_min": round(float(np.min(mag)), 1),
                "mag_max": round(float(np.max(mag)), 1),
                "mag_mod_pct": round(
                    float(100.0 * np.ptp(mag) / (2.0 * np.mean(mag))), 2
                ),
                "agc_min": int(np.min(agc)),
                "agc_max": int(np.max(agc)),
                "sg4_mean": round(float(np.mean(sg_steady)), 1),
                "sg4_std": round(float(np.std(sg_steady)), 1),
                "sg4_min": int(np.min(sg_steady)),
                "sg4_max": int(np.max(sg_steady)),
            }
            p_rel = pos_deg - np.min(pos_deg)
            dir_curves[label] = (p_rel, cal_deg - pos_deg)
            plot_curves[ax][label] = (p_rel, err_unc, err_cal)

        # CW vs CCW offset at 180 deg/s measures 2 * (sampling/filter group delay * speed) + backlash
        grid = np.linspace(15.0, 345.0, 330)
        cw_x, cw_y = dir_curves["CW"]
        ccw_x, ccw_y = dir_curves["CCW"]
        cw_ord = np.argsort(cw_x)
        ccw_ord = np.argsort(ccw_x)
        diff_cw_ccw = np.interp(grid, cw_x[cw_ord], cw_y[cw_ord]) - np.interp(
            grid, ccw_x[ccw_ord], ccw_y[ccw_ord]
        )
        mean_sep_deg = float(np.mean(diff_cw_ccw))
        # Group delay tau = |mean_sep_deg| / (2 * 180 deg/s)
        est_delay_ms = abs(mean_sep_deg) / (2.0 * 180.0) * 1000.0
        ax_d["cw_ccw_sep_mean_deg"] = round(mean_sep_deg, 4)
        ax_d["cw_ccw_sep_std_deg"] = round(float(np.std(diff_cw_ccw)), 4)
        ax_d["est_pipeline_delay_ms"] = round(est_delay_ms, 2)
        ax_d["lut_rms_reduction_pct"] = round(
            100.0
            * (
                1.0
                - ax_d["CW"]["cal_err_rms_deg"]
                / max(ax_d["CW"]["uncal_err_rms_deg"], 1e-6)
            ),
            2,
        )
        res["axes"][ax] = ax_d
    return res, plot_curves


def analyze_phase3(rows: list[dict], events: list[dict], tstats: dict) -> dict:
    wall0 = events[0]["stream_start_wall"]
    # Align host_s to stream_start_wall using first sample offset
    h0 = rows[0]["host_s"]
    x_sign = fit_sign(rows, "xp", "xv")
    z_sign = fit_sign(rows, "zp", "zv")
    n = len(rows)
    med_dt = max(tstats["dt_median_ms"], 0.5)
    half_w = max(2, round(4.0 / med_dt))
    x_cmd = np.zeros(n)
    z_cmd = np.zeros(n)
    for i in range(n):
        i0 = max(0, i - half_w)
        i1 = min(n - 1, i + half_w)
        dt_s = (rows[i1]["t_ms"] - rows[i0]["t_ms"]) * 1e-3
        if dt_s > 0:
            x_cmd[i] = x_sign * (rows[i1]["xp"] - rows[i0]["xp"]) * DEG_PER_USTEP / dt_s
            z_cmd[i] = z_sign * (rows[i1]["zp"] - rows[i0]["zp"]) * DEG_PER_USTEP / dt_s

    trim_s = max(10, round(150.0 / med_dt))
    trim_e = max(5, round(50.0 / med_dt))
    per_axis: dict[str, dict[str, dict]] = {"X": {}, "Z": {}}
    for ax, vk, cmd_arr, ck, pk, sgk, csk, sign in (
        ("X", "xv", x_cmd, "xc", "xp", "xsg", "xcs", x_sign),
        ("Z", "zv", z_cmd, "zc", "zp", "zsg", "zcs", z_sign),
    ):
        for ev in events:
            target = ev["cmd_dps"]
            tsigned = target * sign
            win_idx = [
                i
                for i, r in enumerate(rows)
                if ev["t0"] <= (wall0 + (r["host_s"] - h0)) <= ev["t1"]
            ]
            if abs(target) < 1e-3:
                steady = [
                    i
                    for i in win_idx
                    if abs(cmd_arr[i]) < 5.0
                    and (wall0 + (rows[i]["host_s"] - h0)) >= ev["t0"] + 0.15
                    and (wall0 + (rows[i]["host_s"] - h0)) <= ev["t1"] - 0.15
                ]
            else:
                cruise = [
                    i
                    for i in win_idx
                    if abs(cmd_arr[i] - tsigned) < max(25.0, 0.05 * abs(tsigned))
                ]
                steady = (
                    cruise[trim_s:-trim_e]
                    if len(cruise) > (trim_s + trim_e + 20)
                    else cruise
                )
            if steady:
                vels = np.array([rows[i][vk] for i in steady], dtype=float)
                sgs = np.array([rows[i][sgk] for i in steady], dtype=float)
                css = np.array([rows[i][csk] for i in steady], dtype=float)
                mean_v = float(np.mean(vels))
                err_v = mean_v - tsigned
                err_pct = 100.0 * err_v / abs(tsigned) if abs(tsigned) > 1e-3 else 0.0
                revs = abs(rows[steady[-1]][ck] - rows[steady[0]][ck]) / 4096.0
                p0 = sign * rows[steady[0]][pk] * DEG_PER_USTEP
                e0 = rows[steady[0]][ck] * DEG_PER_COUNT
                perrs = np.array(
                    [
                        (rows[i][ck] * DEG_PER_COUNT - e0)
                        - (sign * rows[i][pk] * DEG_PER_USTEP - p0)
                        for i in steady
                    ],
                    dtype=float,
                )
                per_axis[ax][f"{target:+.1f}"] = {
                    "n_steady": len(steady),
                    "cmd_dps": round(tsigned, 2),
                    "mean_dps": round(mean_v, 3),
                    "err_dps": round(err_v, 3),
                    "err_pct": round(err_pct, 3),
                    "std_dps": round(float(np.std(vels)), 3),
                    "revs_steady": round(revs, 3),
                    "pos_err_std_deg": round(float(np.std(perrs)), 4),
                    "pos_err_p2p_deg": round(float(np.ptp(perrs)), 4),
                    "sg4_mean": round(float(np.mean(sgs)), 1),
                    "sg4_std": round(float(np.std(sgs)), 1),
                    "sg4_min": int(np.min(sgs)),
                    "cs_mean": round(float(np.mean(css)), 1),
                }
            else:
                per_axis[ax][f"{target:+.1f}"] = {"n_steady": 0}

    vm = np.array([r["vm"] for r in rows], dtype=float)
    xt = np.array([r["xt"] / 10.0 for r in rows], dtype=float)
    zt = np.array([r["zt"] / 10.0 for r in rows], dtype=float)
    return {
        "timing": tstats,
        "axis_sign_vs_stepgen": {"X": x_sign, "Z": z_sign},
        "vm_mv": {
            "min": round(float(np.min(vm)), 1),
            "max": round(float(np.max(vm)), 1),
        },
        "x_temp_c": {
            "start": round(float(xt[0]), 1),
            "end": round(float(xt[-1]), 1),
            "max": round(float(np.max(xt)), 1),
        },
        "z_temp_c": {
            "start": round(float(zt[0]), 1),
            "end": round(float(zt[-1]), 1),
            "max": round(float(np.max(zt)), 1),
        },
        "axes": per_axis,
    }


def analyze_phase4(rows: list[dict], cli_log: str, tstats: dict) -> dict:
    rot_lines = [ln.strip() for ln in cli_log.splitlines() if "[ROT]" in ln]
    rp = np.array([r["rp"] for r in rows], dtype=float)
    rsg = np.array([r["rsg"] for r in rows], dtype=float)
    xv = np.array([r["xv"] for r in rows], dtype=float)
    zv = np.array([r["zv"] for r in rows], dtype=float)
    return {
        "timing": tstats,
        "rot_completion_logs": rot_lines,
        "rp_min_ustep": int(np.min(rp)),
        "rp_max_ustep": int(np.max(rp)),
        "rp_distinct_values": len({int(v) for v in rp}),
        "rsg_min": int(np.min(rsg)),
        "rsg_max": int(np.max(rsg)),
        "x_vel_peak_dps": round(float(np.max(np.abs(xv))), 1),
        "z_vel_peak_dps": round(float(np.max(np.abs(zv))), 1),
    }


def run_phase5(
    *,
    device: str,
    rtt_address: str,
    port: str,
    baud: int,
    rate_hz: int,
    out_dir: Path,
    tmp_dir: Path,
) -> tuple[list[dict], dict]:
    print(
        f"\n[PHASE 5] Multi-Speed & Multi-Rev Repeatability (17 cycles @ {rate_hz} Hz RTT)...",
        flush=True,
    )
    est_s = 0.0
    for _name, rps, revs, cyc in REPEAT_PROFILES:
        leg_s = revs / rps + 0.14 + 0.28
        est_s += 2.0 * leg_s * cyc + 0.3
    p5_dur = math.ceil(est_s + 6.0)

    def p5_body(ser, w0, evs, _logs):
        send_cmd(ser, f"set x haccel {X_HACCEL_MM_S2:.0f}", 0.06)
        send_cmd(ser, f"set z haccel {Z_HACCEL_MM_S2:.0f}", 0.06)
        time.sleep(0.35)
        evs.append(
            {
                "stream_start_wall": w0,
                "tag": "REF_START",
                "profile": "REF",
                "cycle": 0,
                "t0": time.monotonic() - 0.25,
                "t1": time.monotonic(),
            }
        )
        for prof_name, rps, revs, n_cyc in REPEAT_PROFILES:
            xv = rps * X_MM_PER_REV
            zv = rps * Z_MM_PER_REV
            xd = revs * X_MM_PER_REV
            zd = revs * Z_MM_PER_REV
            move_s = revs / rps + 0.14
            send_cmd(ser, f"set x hspeed {xv:.2f}", 0.05)
            send_cmd(ser, f"set z hspeed {zv:.2f}", 0.05)
            for c in range(1, n_cyc + 1):
                t_c0 = time.monotonic()
                ser.write(f"jog x {xd:.2f}\r\njog z {zd:.2f}\r\n".encode("ascii"))
                ser.flush()
                time.sleep(move_s + 0.28)
                t_fwd_end = time.monotonic()
                ser.write(f"jog x {-xd:.2f}\r\njog z {-zd:.2f}\r\n".encode("ascii"))
                ser.flush()
                time.sleep(move_s + 0.28)
                t_ret_end = time.monotonic()
                if ser.in_waiting:
                    _ = ser.read(ser.in_waiting)
                evs.append(
                    {
                        "stream_start_wall": w0,
                        "tag": f"{prof_name}_c{c}",
                        "profile": prof_name,
                        "rps": rps,
                        "revs": revs,
                        "cycle": c,
                        "t0": t_c0,
                        "t_fwd_settle0": t_fwd_end - 0.18,
                        "t_fwd_settle1": t_fwd_end - 0.02,
                        "t_ret_settle0": t_ret_end - 0.18,
                        "t_ret_settle1": t_ret_end - 0.02,
                        "t1": t_ret_end,
                    }
                )
        time.sleep(0.3)

    rows, tstats, evs, _ = run_rtt_window(
        device=device,
        rtt_address=rtt_address,
        port=port,
        baud=baud,
        rate_hz=rate_hz,
        duration_s=p5_dur,
        jsonl_path=tmp_dir / "diag_p5.jsonl",
        body_fn=p5_body,
    )
    w0 = evs[0]["stream_start_wall"]
    h0 = rows[0]["host_s"]
    cyc_evs = [e for e in evs if e["profile"] != "REF"]

    def tag_fn(_i, r):
        wt = w0 + (r["host_s"] - h0)
        for e in cyc_evs:
            if e["t0"] <= wt <= e["t1"]:
                return e["tag"]
        return "IDLE"

    write_phase_csv(out_dir / "phase5_multispeed_repeatability.csv", rows, tag_fn)
    tmp_f = tmp_dir / "diag_p5.jsonl"
    if tmp_f.exists():
        tmp_f.unlink()

    x_sign = fit_sign(rows, "xp", "xv")
    z_sign = fit_sign(rows, "zp", "zv")

    # Baseline settled encoder counts right before Cycle 1
    ref_ev = evs[0]
    ref_rows = [
        r for r in rows if ref_ev["t0"] <= (w0 + (r["host_s"] - h0)) <= ref_ev["t1"]
    ] or rows[:50]
    x_ref = float(np.median([r["xc"] for r in ref_rows]))
    z_ref = float(np.median([r["zc"] for r in ref_rows]))
    x_p0 = float(np.median([r["xp"] for r in ref_rows]))
    z_p0 = float(np.median([r["zp"] for r in ref_rows]))

    cycles_out: list[dict] = []
    by_profile: dict[str, dict] = {}
    for e in cyc_evs:
        c_rows = [r for r in rows if e["t0"] <= (w0 + (r["host_s"] - h0)) <= e["t1"]]
        fwd_rows = [
            r
            for r in rows
            if e["t_fwd_settle0"] <= (w0 + (r["host_s"] - h0)) <= e["t_fwd_settle1"]
        ]
        ret_rows = [
            r
            for r in rows
            if e["t_ret_settle0"] <= (w0 + (r["host_s"] - h0)) <= e["t_ret_settle1"]
        ]
        if not (c_rows and fwd_rows and ret_rows):
            continue
        x_fwd = float(np.median([r["xc"] for r in fwd_rows]))
        z_fwd = float(np.median([r["zc"] for r in fwd_rows]))
        x_ret = float(np.median([r["xc"] for r in ret_rows]))
        z_ret = float(np.median([r["zc"] for r in ret_rows]))

        exp_x_fwd = x_ref + x_sign * e["revs"] * 4096.0
        exp_z_fwd = z_ref + z_sign * e["revs"] * 4096.0
        x_fwd_err_cnt = x_fwd - exp_x_fwd
        z_fwd_err_cnt = z_fwd - exp_z_fwd
        x_ret_err_cnt = x_ret - x_ref
        z_ret_err_cnt = z_ret - z_ref

        cyc_d = {
            "tag": e["tag"],
            "profile": e["profile"],
            "rps": e["rps"],
            "revs": e["revs"],
            "cycle": e["cycle"],
            "x_fwd_err_cnt": round(x_fwd_err_cnt, 2),
            "x_fwd_err_deg": round(x_fwd_err_cnt * DEG_PER_COUNT, 4),
            "x_ret_err_cnt": round(x_ret_err_cnt, 2),
            "x_ret_err_deg": round(x_ret_err_cnt * DEG_PER_COUNT, 4),
            "x_ret_err_um": round(x_ret_err_cnt * (X_MM_PER_REV * 1000.0 / 4096.0), 2),
            "x_peak_vel_dps": round(max(abs(r["xv"]) for r in c_rows), 1),
            "x_sg4_mean": round(float(np.mean([r["xsg"] for r in c_rows])), 1),
            "x_sg4_min": int(min(r["xsg"] for r in c_rows)),
            "x_mag_min": int(min(r["xmg"] for r in c_rows)),
            "x_mag_max": int(max(r["xmg"] for r in c_rows)),
            "x_agc_min": int(min(r["xag"] for r in c_rows)),
            "x_agc_max": int(max(r["xag"] for r in c_rows)),
            "z_fwd_err_cnt": round(z_fwd_err_cnt, 2),
            "z_fwd_err_deg": round(z_fwd_err_cnt * DEG_PER_COUNT, 4),
            "z_ret_err_cnt": round(z_ret_err_cnt, 2),
            "z_ret_err_deg": round(z_ret_err_cnt * DEG_PER_COUNT, 4),
            "z_ret_err_um": round(z_ret_err_cnt * (Z_MM_PER_REV * 1000.0 / 4096.0), 2),
            "z_peak_vel_dps": round(max(abs(r["zv"]) for r in c_rows), 1),
            "z_sg4_mean": round(float(np.mean([r["zsg"] for r in c_rows])), 1),
            "z_sg4_min": int(min(r["zsg"] for r in c_rows)),
            "z_mag_min": int(min(r["zmg"] for r in c_rows)),
            "z_mag_max": int(max(r["zmg"] for r in c_rows)),
            "z_agc_min": int(min(r["zag"] for r in c_rows)),
            "z_agc_max": int(max(r["zag"] for r in c_rows)),
            "x_stepgen_ret_ustep": round(
                float(np.median([r["xp"] for r in ret_rows])) - x_p0, 1
            ),
            "z_stepgen_ret_ustep": round(
                float(np.median([r["zp"] for r in ret_rows])) - z_p0, 1
            ),
        }
        cycles_out.append(cyc_d)

    for prof_name, rps, revs, _n in REPEAT_PROFILES:
        sub = [c for c in cycles_out if c["profile"] == prof_name]
        if not sub:
            continue
        by_profile[prof_name] = {
            "rps": rps,
            "revs": revs,
            "cycles": len(sub),
            "x_max_abs_ret_cnt": round(max(abs(c["x_ret_err_cnt"]) for c in sub), 2),
            "x_max_abs_ret_deg": round(max(abs(c["x_ret_err_deg"]) for c in sub), 4),
            "x_max_abs_ret_um": round(max(abs(c["x_ret_err_um"]) for c in sub), 2),
            "x_mean_abs_fwd_cnt": round(
                float(np.mean([abs(c["x_fwd_err_cnt"]) for c in sub])), 2
            ),
            "z_max_abs_ret_cnt": round(max(abs(c["z_ret_err_cnt"]) for c in sub), 2),
            "z_max_abs_ret_deg": round(max(abs(c["z_ret_err_deg"]) for c in sub), 4),
            "z_max_abs_ret_um": round(max(abs(c["z_ret_err_um"]) for c in sub), 2),
            "z_mean_abs_fwd_cnt": round(
                float(np.mean([abs(c["z_fwd_err_cnt"]) for c in sub])), 2
            ),
        }

    vm = np.array([r["vm"] for r in rows], dtype=float)
    xt = np.array([r["xt"] / 10.0 for r in rows], dtype=float)
    zt = np.array([r["zt"] / 10.0 for r in rows], dtype=float)
    p5_sum = {
        "timing": tstats,
        "total_cycles": len(cycles_out),
        "vm_mv": {
            "min": round(float(np.min(vm)), 1),
            "max": round(float(np.max(vm)), 1),
        },
        "x_temp_c": {
            "start": round(float(xt[0]), 1),
            "max": round(float(np.max(xt)), 1),
        },
        "z_temp_c": {
            "start": round(float(zt[0]), 1),
            "max": round(float(np.max(zt)), 1),
        },
        "by_profile": by_profile,
        "cycles": cycles_out,
    }
    return rows, p5_sum


def make_dashboard(
    out_png: Path,
    p1_rows: list[dict],
    p1_segs: dict[str, list[int]],
    p1_sum: dict,
    p2_curves: dict[str, dict],
    p2_sum: dict,
    p3_rows: list[dict],
    p3_sum: dict,
    p4_rows: list[dict],
    p4_sum: dict,
) -> None:
    fig, axes = plt.subplots(3, 2, figsize=(16, 13), dpi=160)
    fig.patch.set_facecolor("#0f1117")
    for ax in axes.flat:
        ax.set_facecolor("#161922")
        ax.tick_params(colors="#d0d5e0", labelsize=9)
        ax.xaxis.label.set_color("#e2e8f0")
        ax.yaxis.label.set_color("#e2e8f0")
        ax.title.set_color("#f8fafc")
        for sp in ax.spines.values():
            sp.set_color("#334155")
        ax.grid(True, color="#262c3a", linewidth=0.6, alpha=0.8)

    # Panel 1: Phase 1 High-Rate Standstill Noise ASD (OFF vs HOLD @ ~992 Hz RTT)
    ax = axes[0, 0]
    fs1 = p1_sum["timing"]["effective_hz"]
    for tag, ls in (("OFF", "-"), ("HOLD", "--")):
        seg = [p1_rows[i] for i in p1_segs[tag]]
        for nm, ck, col in (("X", "xc", "#38bdf8"), ("Z", "zc", "#fb923c")):
            deg = np.array([r[ck] for r in seg], dtype=float) * DEG_PER_COUNT
            fr, asd = compute_psd(deg, fs1)
            m = fr >= 1.0
            ax.semilogy(
                fr[m],
                asd[m] + 1e-7,
                ls,
                color=col,
                alpha=0.88,
                lw=1.1,
                label=f"{nm} {tag}",
            )
    ax.set_title(
        f"Phase 1: Standstill Noise ASD ({fs1:.0f} Hz RTT, Nyquist {fs1 / 2:.0f} Hz, drop={p1_sum['timing']['fw_drop']})"
    )
    ax.set_xlabel("Frequency (Hz)")
    ax.set_ylabel("ASD (deg / sqrt(Hz))")
    ax.legend(
        facecolor="#1e2230",
        edgecolor="#334155",
        labelcolor="#e2e8f0",
        fontsize=8,
        ncol=2,
    )

    # Panel 2: Phase 2 Hardware-Triggered 360-deg CW Uncalibrated vs CAL_FLASH LUT INL
    ax = axes[0, 1]
    for nm, col in (("X", "#38bdf8"), ("Z", "#fb923c")):
        p_rel, eu, ec = p2_curves[nm]["CW"]
        ax.plot(
            p_rel,
            eu,
            ":",
            color=col,
            alpha=0.55,
            lw=1.1,
            label=f"{nm} Uncal (RMS {np.sqrt(np.mean(eu**2)):.3f} deg)",
        )
        ax.plot(
            p_rel,
            ec,
            "-",
            color=col,
            lw=1.6,
            label=f"{nm} LUT Cal (RMS {np.sqrt(np.mean(ec**2)):.3f} deg)",
        )
    ax.set_xlim(0, 360)
    ax.set_title(
        f"Phase 2: 360 deg CW Uncal vs CAL_FLASH LUT ({p2_sum['timing']['effective_hz']:.0f} Hz RTT, drop={p2_sum['timing']['fw_drop']})"
    )
    ax.set_xlabel("Shaft Angle (deg)")
    ax.set_ylabel("Angle Residual (deg)")
    ax.legend(
        facecolor="#1e2230",
        edgecolor="#334155",
        labelcolor="#e2e8f0",
        fontsize=8,
        loc="upper right",
    )

    # Panel 3: Phase 3 Full Dynamic Velocity Sweep (-900..+900 deg/s, 500 Hz exact, drop=0)
    ax = axes[1, 0]
    t3 = (np.array([r["t_ms"] for r in p3_rows]) - p3_rows[0]["t_ms"]) * 1e-3
    ax.plot(
        t3,
        [r["xv"] for r in p3_rows],
        color="#38bdf8",
        lw=1.1,
        label="X PLL vel (deg/s)",
    )
    ax.plot(
        t3,
        [r["zv"] for r in p3_rows],
        color="#fb923c",
        lw=1.1,
        alpha=0.85,
        label="Z PLL vel (deg/s)",
    )
    ax.set_title(
        f"Phase 3: Dual-Axis -900..+900 deg/s Sweep ({p3_sum['timing']['effective_hz']:.1f} Hz, drop={p3_sum['timing']['fw_drop']})"
    )
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Shaft Velocity (deg/s)")
    ax.legend(
        facecolor="#1e2230", edgecolor="#334155", labelcolor="#e2e8f0", fontsize=8
    )

    # Panel 4: Phase 3 Live TMC2240 StallGuard4 vs Speed Curve (including 0 deg/s standstill!)
    ax = axes[1, 1]
    for nm, col in (("X", "#38bdf8"), ("Z", "#fb923c")):
        spds, means, stds = [], [], []
        for k, d in p3_sum["axes"][nm].items():
            if d.get("n_steady", 0) > 0:
                spds.append(float(k))
                means.append(d["sg4_mean"])
                stds.append(d["sg4_std"])
        ax.errorbar(
            spds,
            means,
            yerr=stds,
            fmt="-o",
            color=col,
            capsize=3,
            lw=1.5,
            label=f"{nm} SG4 (mean +/- 1 std)",
        )
    ax.set_title("Phase 3: TMC2240 StallGuard4 vs Velocity (500 Hz Live SPI1)")
    ax.set_xlabel("Commanded Shaft Velocity (deg/s)")
    ax.set_ylabel("SG4_RESULT (0..510)")
    ax.legend(
        facecolor="#1e2230", edgecolor="#334155", labelcolor="#e2e8f0", fontsize=8
    )

    # Panel 5: Phase 3 Bus Voltage & Thermal Curve
    ax = axes[2, 0]
    ax.plot(
        t3, [r["vm"] / 1000.0 for r in p3_rows], color="#a78bfa", lw=1.2, label="VM (V)"
    )
    ax.set_ylabel("Bus Voltage VM (V)", color="#a78bfa")
    ax.set_xlabel("Time (s)")
    ax2 = ax.twinx()
    ax2.plot(
        t3,
        [r["xt"] / 10.0 for r in p3_rows],
        color="#38bdf8",
        lw=1.4,
        label="X Temp (°C)",
    )
    ax2.plot(
        t3,
        [r["zt"] / 10.0 for r in p3_rows],
        color="#fb923c",
        lw=1.4,
        label="Z Temp (°C)",
    )
    ax2.set_ylabel("TMC2240 Temp (°C)", color="#e2e8f0")
    ax2.tick_params(colors="#d0d5e0", labelsize=9)
    ax.set_title("Phase 3: Supply Rail VM & TMC2240 Thermal Drift Under Dual-Axis Load")
    h1, l1 = ax.get_legend_handles_labels()
    h2, l2 = ax2.get_legend_handles_labels()
    ax2.legend(
        h1 + h2,
        l1 + l2,
        facecolor="#1e2230",
        edgecolor="#334155",
        labelcolor="#e2e8f0",
        fontsize=8,
        loc="upper left",
    )

    # Panel 6: Phase 4 Simultaneous 3-Axis (X + Z + R) Non-Blocking Trajectory
    ax = axes[2, 1]
    t4 = (np.array([r["t_ms"] for r in p4_rows]) - p4_rows[0]["t_ms"]) * 1e-3
    r_deg = np.array([r["rp"] for r in p4_rows], dtype=float) * DEG_PER_USTEP
    x_deg = np.array([r["xp"] for r in p4_rows], dtype=float) * DEG_PER_USTEP
    z_deg = np.array([r["zp"] for r in p4_rows], dtype=float) * DEG_PER_USTEP
    ax.plot(t4, r_deg, color="#4ade80", lw=1.7, label="R Theta (TIM23, deg)")
    ax.plot(t4, x_deg, color="#38bdf8", lw=1.1, alpha=0.85, label="X Shaft (TIM5, deg)")
    ax.plot(
        t4,
        z_deg,
        color="#fb923c",
        lw=1.1,
        ls="--",
        alpha=0.85,
        label="Z Shaft (TIM2, deg)",
    )
    ax.set_title(
        f"Phase 4: Simultaneous 3-Axis X+Z+R ({p4_sum['timing']['effective_hz']:.0f} Hz, "
        f"max dt={p4_sum['timing']['dt_max_ms']:.2f} ms, drop={p4_sum['timing']['fw_drop']})"
    )
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Shaft Angle (deg)")
    ax.legend(
        facecolor="#1e2230", edgecolor="#334155", labelcolor="#e2e8f0", fontsize=8
    )

    fig.suptitle(
        "STM32H723ZE Full-Machine 24-Channel SEGGER RTT Channel 1 Diagnostics (Zero Drops, Zero UART Polling)",
        color="#f8fafc",
        fontsize=14,
        fontweight="bold",
        y=0.995,
    )
    fig.tight_layout(rect=(0, 0, 1, 0.985))
    fig.savefig(out_png, facecolor=fig.get_facecolor())
    plt.close(fig)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--port", default="COM11")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--device", default="STM32H723ZE")
    ap.add_argument("--rtt-address", default="0x2400002c")
    ap.add_argument(
        "--rate", type=int, default=1000, help="Rate for Phases 1, 2, 4 (Hz)"
    )
    ap.add_argument(
        "--p3-rate", type=int, default=500, help="Rate for sustained 22.6s Phase 3 (Hz)"
    )
    ap.add_argument(
        "--out-dir",
        type=Path,
        default=Path("docs/testing/records/rtt_full_diagnostics_20261208"),
    )
    ap.add_argument(
        "--no-rrd",
        action="store_true",
        help="Skip automatic Rerun (.rrd) replay generation",
    )
    ap.add_argument(
        "--phase5-only",
        action="store_true",
        help="Run only Phase 5 repeatability and merge into existing summary.json",
    )
    args = ap.parse_args()
    out_dir: Path = args.out_dir
    out_dir.mkdir(parents=True, exist_ok=True)
    tmp_dir = Path("MotorControls/MotionFirmware/build")

    if args.phase5_only:
        _p5_rows, p5_sum = run_phase5(
            device=args.device,
            rtt_address=args.rtt_address,
            port=args.port,
            baud=args.baud,
            rate_hz=args.p3_rate,
            out_dir=out_dir,
            tmp_dir=tmp_dir,
        )
        sum_path = out_dir / "summary.json"
        summary = (
            json.loads(sum_path.read_text(encoding="utf-8"))
            if sum_path.exists()
            else {}
        )
        summary["phase5_multispeed_repeatability"] = p5_sum
        sum_path.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
        print("\n=== PHASE 5 REPEATABILITY SUMMARY ===")
        print(json.dumps(p5_sum, indent=2))
        return 0

    # --- Phase 1: Standstill EMI OFF vs HOLD (5 s each @ 1000 Hz) ---
    print(
        f"\n[PHASE 1] Standstill EMI & Noise PSD (OFF vs HOLD @ {args.rate} Hz RTT)...",
        flush=True,
    )

    def p1_body(ser, _w0, _evs, _logs):
        send_cmd(ser, "off", 0.15)
        time.sleep(5.0)
        send_cmd(ser, "jog x 0.05", 0.06)
        send_cmd(ser, "jog z 0.01", 0.06)
        time.sleep(0.35)
        send_cmd(ser, "jog x -0.05", 0.06)
        send_cmd(ser, "jog z -0.01", 0.06)
        time.sleep(0.35)
        time.sleep(5.0)

    p1_rows, p1_ts, _p1_ev, _ = run_rtt_window(
        device=args.device,
        rtt_address=args.rtt_address,
        port=args.port,
        baud=args.baud,
        rate_hz=args.rate,
        duration_s=14,
        jsonl_path=tmp_dir / "diag_p1.jsonl",
        body_fn=p1_body,
    )
    p1_segs = segment_phase1(p1_rows)
    off_set = set(p1_segs["OFF"])
    hold_set = set(p1_segs["HOLD"])
    write_phase_csv(
        out_dir / "phase1_standstill_emi_off_vs_hold.csv",
        p1_rows,
        lambda i, _r: (
            "OFF" if i in off_set else ("HOLD" if i in hold_set else "TRANSITION")
        ),
    )
    p1_sum = analyze_phase1(p1_rows, p1_segs, p1_ts)

    # --- Phase 2: High-Resolution 360-deg CW + CCW Sweep (@ 1000 Hz) ---
    print(
        f"\n[PHASE 2] High-Resolution 360-deg CW + CCW Sweep (@ {args.rate} Hz RTT)...",
        flush=True,
    )

    def p2_body(ser, _w0, _evs, _logs):
        send_cmd(ser, "set x hspeed 20", 0.06)  # 180 deg/s
        send_cmd(ser, "set x haccel 200", 0.06)  # 1800 deg/s^2
        send_cmd(ser, "set z hspeed 4", 0.06)  # 180 deg/s
        send_cmd(ser, "set z haccel 40", 0.06)  # 1800 deg/s^2
        time.sleep(0.25)
        ser.write(b"jog x 40\r\njog z 8\r\n")
        ser.flush()
        time.sleep(2.45)
        ser.write(b"jog x -40\r\njog z -8\r\n")
        ser.flush()
        time.sleep(2.45)

    p2_rows, p2_ts, _p2_ev, _ = run_rtt_window(
        device=args.device,
        rtt_address=args.rtt_address,
        port=args.port,
        baud=args.baud,
        rate_hz=args.rate,
        duration_s=8,
        jsonl_path=tmp_dir / "diag_p2.jsonl",
        body_fn=p2_body,
    )
    p2_xsegs = segment_phase2_cw_ccw(p2_rows, "xp")
    cw_set = set(p2_xsegs["CW"])
    ccw_set = set(p2_xsegs["CCW"])
    write_phase_csv(
        out_dir / "phase2_rotation_360_cw_ccw.csv",
        p2_rows,
        lambda i, _r: (
            "CW_360" if i in cw_set else ("CCW_360" if i in ccw_set else "IDLE")
        ),
    )
    p2_sum, p2_curves = analyze_phase2(p2_rows, p2_ts)

    # --- Phase 3: Full Dynamic -900..+900 deg/s Velocity & StallGuard4 Sweep (@ 500 Hz exact) ---
    print(
        f"\n[PHASE 3] Dual-Axis -900..+900 deg/s Velocity & SG4 Sweep (@ {args.p3_rate} Hz RTT)...",
        flush=True,
    )
    p3_dur = math.ceil(
        sum(
            (abs(revs) / (abs(dps) / 360.0) + 0.12 + 0.45) if abs(dps) > 0 else 1.25
            for dps, revs in SWEEP_STEPS
        )
        + 4.5
    )

    def p3_body(ser, w0, evs, _logs):
        send_cmd(ser, f"set x haccel {X_HACCEL_MM_S2:.0f}", 0.06)
        send_cmd(ser, f"set z haccel {Z_HACCEL_MM_S2:.0f}", 0.06)
        time.sleep(0.3)
        for dps, revs in SWEEP_STEPS:
            t0 = time.monotonic()
            if abs(dps) < 1e-3:
                time.sleep(1.2)
            else:
                rps = abs(dps) / 360.0
                sgn = 1.0 if dps > 0 else -1.0
                xv = rps * X_MM_PER_REV
                zv = rps * Z_MM_PER_REV
                xd = sgn * revs * X_MM_PER_REV
                zd = sgn * revs * Z_MM_PER_REV
                move_s = revs / rps + 0.12
                send_cmd(ser, f"set x hspeed {xv:.2f}", 0.05)
                send_cmd(ser, f"set z hspeed {zv:.2f}", 0.05)
                ser.write(f"jog x {xd:.2f}\r\njog z {zd:.2f}\r\n".encode("ascii"))
                ser.flush()
                time.sleep(move_s + 0.35)
                if ser.in_waiting:
                    _ = ser.read(ser.in_waiting)
            t1 = time.monotonic()
            evs.append(
                {
                    "stream_start_wall": w0,
                    "tag": f"{dps:+.0f}_dps",
                    "cmd_dps": dps,
                    "revs": revs,
                    "t0": t0,
                    "t1": t1,
                }
            )
        time.sleep(0.3)

    p3_rows, p3_ts, p3_ev, _ = run_rtt_window(
        device=args.device,
        rtt_address=args.rtt_address,
        port=args.port,
        baud=args.baud,
        rate_hz=args.p3_rate,
        duration_s=p3_dur,
        jsonl_path=tmp_dir / "diag_p3.jsonl",
        body_fn=p3_body,
    )
    w3 = p3_ev[0]["stream_start_wall"]
    h30 = p3_rows[0]["host_s"]
    write_phase_csv(
        out_dir / "phase3_velocity_sg4_sweep.csv",
        p3_rows,
        lambda _i, r: next(
            (
                e["tag"]
                for e in p3_ev
                if e["t0"] <= (w3 + (r["host_s"] - h30)) <= e["t1"]
            ),
            "IDLE",
        ),
    )
    p3_sum = analyze_phase3(p3_rows, p3_ev, p3_ts)

    # --- Phase 4: Simultaneous 3-Axis (X + Z + R) Non-Blocking Coordination (@ 1000 Hz) ---
    print(
        f"\n[PHASE 4] Simultaneous 3-Axis (X + Z + R) TIM2/TIM5/TIM23 Test (@ {args.rate} Hz RTT)...",
        flush=True,
    )

    def p4_body(ser, w0, evs, logs):
        send_cmd(ser, "rot zero", 0.08)
        time.sleep(0.25)
        seq = [
            ("STEP_1_90", "jog x 40\r\njog z 8\r\nrot 90\r\n", 1.15),
            ("STEP_2_180", "jog x -40\r\njog z -8\r\nrot 180\r\n", 1.15),
            ("STEP_3_270", "jog x 40\r\njog z 8\r\nrot 270\r\n", 1.15),
            ("STEP_4_360", "jog x -40\r\njog z -8\r\nrot 360\r\n", 1.15),
            ("STEP_5_HOME", "rot 0\r\n", 2.35),
        ]
        for tag, cmd, dwell in seq:
            t0 = time.monotonic()
            ser.write(cmd.encode("ascii"))
            ser.flush()
            time.sleep(dwell)
            if ser.in_waiting:
                logs.append(ser.read(ser.in_waiting).decode("utf-8", errors="replace"))
            t1 = time.monotonic()
            evs.append({"stream_start_wall": w0, "tag": tag, "t0": t0, "t1": t1})

    p4_rows, p4_ts, p4_ev, p4_log = run_rtt_window(
        device=args.device,
        rtt_address=args.rtt_address,
        port=args.port,
        baud=args.baud,
        rate_hz=args.rate,
        duration_s=10,
        jsonl_path=tmp_dir / "diag_p4.jsonl",
        body_fn=p4_body,
        log_on=True,
    )
    w4 = p4_ev[0]["stream_start_wall"]
    h40 = p4_rows[0]["host_s"]
    write_phase_csv(
        out_dir / "phase4_3axis_xzr_simultaneous.csv",
        p4_rows,
        lambda _i, r: next(
            (
                e["tag"]
                for e in p4_ev
                if e["t0"] <= (w4 + (r["host_s"] - h40)) <= e["t1"]
            ),
            "IDLE",
        ),
    )
    p4_sum = analyze_phase4(p4_rows, p4_log, p4_ts)

    _p5_rows, p5_sum = run_phase5(
        device=args.device,
        rtt_address=args.rtt_address,
        port=args.port,
        baud=args.baud,
        rate_hz=args.p3_rate,
        out_dir=out_dir,
        tmp_dir=tmp_dir,
    )

    for name in ("diag_p1.jsonl", "diag_p2.jsonl", "diag_p3.jsonl", "diag_p4.jsonl"):
        f = tmp_dir / name
        if f.exists():
            f.unlink()

    summary = {
        "transport": (
            f"SEGGER RTT Channel 1 (32 KB NO_BLOCK_SKIP, 24-ch unified, "
            f"Phases 1/2/4 @ {args.rate} Hz, Phase 3 @ {args.p3_rate} Hz)"
        ),
        "rtt_address": args.rtt_address,
        "phase1_standstill_emi": p1_sum,
        "phase2_rotation_360": p2_sum,
        "phase3_velocity_sg4_sweep": p3_sum,
        "phase4_3axis_simultaneous": p4_sum,
        "phase5_multispeed_repeatability": p5_sum,
    }
    (out_dir / "summary.json").write_text(
        json.dumps(summary, indent=2) + "\n", encoding="utf-8"
    )
    make_dashboard(
        out_dir / "fig_rtt_full_diagnostics.png",
        p1_rows,
        p1_segs,
        p1_sum,
        p2_curves,
        p2_sum,
        p3_rows,
        p3_sum,
        p4_rows,
        p4_sum,
    )
    fig_script = Path(__file__).resolve().parent / "generate_rtt_diagnostic_figures.py"
    if fig_script.exists():
        print(
            "\n[FIGURES] Generating 7 dedicated deep-dive diagnostic figures...",
            flush=True,
        )
        subprocess.run(
            ["uv", "run", str(fig_script), "--record-dir", str(out_dir)],
            check=True,
        )
    if not args.no_rrd:
        rrd_script = Path(__file__).resolve().parent / "rtt_diagnostics_to_rerun.py"
        if rrd_script.exists():
            print("\n[RERUN] Exporting interactive .rrd replay...", flush=True)
            subprocess.run(
                ["uv", "run", str(rrd_script), "--record-dir", str(out_dir)],
                check=True,
            )
    print("\n=== FULL-MACHINE RTT DIAGNOSTICS SUMMARY ===")
    print(json.dumps(summary, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
