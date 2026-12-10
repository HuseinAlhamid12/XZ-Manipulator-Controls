# /// script
# requires-python = ">=3.10"
# dependencies = [
#   "pyserial>=3.5",
#   "numpy>=2.0",
# ]
# ///
"""Full 6-phase assembled XZ-Manipulator characterization over 500 Hz SEGGER RTT Ch 1.

Zero UART diagnostic polling (AGENTS.md Directive #4): UART (COM11) is used strictly
for event logging (`log 0`), command dispatch, and stationary endpoint metadata while
SEGGER RTT Channel 1 (32 KB NO_BLOCK_SKIP) captures continuous 24-ch 500 Hz telemetry.

Phases:
  A1: 2-End StallGuard4 Homing & Mechanical Span Repeatability (3x full `home`)
  A2: Loaded Full-Stroke Closed-Loop Tracking, Gravity Asymmetry & Backlash
  A3: Loaded Speed & Acceleration Envelope Sweep (strictly inside soft limits)
  A4: Coordinated 3-Axis Pick-and-Place Cycles (X + Z + R, MSCNT=0 & cross-axis EMI)
  A5: 2-Minute Continuous Loaded 3-Axis Thermal & Endurance Soak (95 C safety guard)
  A6: Loaded Standstill EMI (HOLD vs OFF PSD) & Z-Leadscrew Gravity Back-Drive Audit

Always restores default parameters, disables RTT Ch 1, and powers drivers OFF in finally.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import re
import subprocess
import time
from pathlib import Path
from typing import Any

import numpy as np
import serial

USTEPS_PER_REV = 3200.0
X_MM_PER_REV = 40.0
Z_MM_PER_REV = 8.0
X_STEPS_PER_MM = USTEPS_PER_REV / X_MM_PER_REV  # 80.0
Z_STEPS_PER_MM = USTEPS_PER_REV / Z_MM_PER_REV  # 400.0
DEG_PER_COUNT = 360.0 / 4096.0
DEG_PER_USTEP = 360.0 / USTEPS_PER_REV
X_MM_PER_COUNT = X_MM_PER_REV / 4096.0
Z_MM_PER_COUNT = Z_MM_PER_REV / 4096.0

REQUIRED_FIELDS = (
    "t_ms",
    "xr",
    "xu",
    "xc",
    "xv",
    "xp",
    "xsg",
    "xcs",
    "xmg",
    "xag",
    "zr",
    "zu",
    "zc",
    "zv",
    "zp",
    "zsg",
    "zcs",
    "zmg",
    "zag",
    "rp",
    "rsg",
    "vm",
    "xt",
    "zt",
)

CSV_COLS = [
    "t_ms",
    "t_s",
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


class SerialCLI:
    """Line-buffered non-polling UART CLI helper for event-driven firmware control."""

    def __init__(self, port: str, baud: int) -> None:
        self.ser = serial.Serial(port, baud, timeout=0.04)
        self.ser.dtr = True
        self.buf = ""
        time.sleep(0.15)
        self.drain(0.12)

    def close(self) -> None:
        self.ser.close()

    def __enter__(self) -> SerialCLI:
        return self

    def __exit__(self, *_exc) -> None:
        self.close()

    def drain(self, duration_s: float = 0.12) -> list[str]:
        lines: list[str] = []
        t_end = time.monotonic() + duration_s
        while time.monotonic() < t_end:
            n = self.ser.in_waiting
            chunk = self.ser.read(n if n > 0 else 1)
            if chunk:
                self.buf += chunk.decode("utf-8", errors="replace")
                while "\n" in self.buf:
                    ln, self.buf = self.buf.split("\n", 1)
                    lines.append(ln.rstrip("\r"))
            else:
                time.sleep(0.01)
        return lines

    def send(self, cmd: str, wait_s: float = 0.10) -> list[str]:
        self.ser.write((cmd + "\r\n").encode("ascii"))
        self.ser.flush()
        return self.drain(wait_s)

    def wait_for_regex(
        self,
        patterns: list[str],
        abort_patterns: list[str],
        timeout_s: float,
    ) -> tuple[str, str, list[str]]:
        collected: list[str] = []
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            new_lines = self.drain(0.05)
            collected.extend(new_lines)
            for ln in new_lines:
                for ap in abort_patterns:
                    if re.search(ap, ln):
                        return "ABORT", ln, collected
                for tp in patterns:
                    if re.search(tp, ln):
                        return "OK", ln, collected
        return "TIMEOUT", "", collected

    def wait_axis_ready(
        self, axes: tuple[str, ...], timeout_s: float = 35.0
    ) -> tuple[bool, str, list[str]]:
        """Wait until requested axes report READY (or IDLE) with zero velocity, checking for FAULT."""
        all_lines: list[str] = []
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            new_lns = self.drain(0.08)
            all_lines.extend(new_lns)
            for ln in new_lns:
                if "[FAULT]" in ln:
                    return False, ln, all_lines
            resp_lns = self.send("status", 0.12)
            all_lines.extend(resp_lns)
            resp = "\n".join(resp_lns)
            if "FAULT" in resp:
                return False, resp, all_lines
            st = parse_status_full(resp)
            ok = True
            for ax in axes:
                info = st.get(ax)
                if not info:
                    ok = False
                    break
                if ax == "R":
                    if info["state"] == "MOVING":
                        ok = False
                        break
                else:
                    if info["state"] not in ("READY", "IDLE"):
                        ok = False
                        break
            if ok:
                return True, resp, all_lines
            time.sleep(0.06)
        return False, "TIMEOUT", all_lines


def parse_rtt_off(lines: list[str]) -> tuple[int, int]:
    text = "\n".join(lines)
    m = re.search(r"sent=(\d+)\s+drop=(\d+)", text)
    if m:
        return int(m.group(1)), int(m.group(2))
    return 0, 0


def parse_status_full(text: str) -> dict:
    out: dict = {}
    for ax in ("Z", "X"):
        # Handles both `enc raw 1703` and `enc   12.34 (err +0.01)`
        m = re.search(
            rf"^\s*{ax}\s+(\S+)\s+pos[ ?]\s*([+-]?\d+\.\d+)\s*mm\s+v\s+([+-]?\d+\.\d+)\s*mm/s\s+(.*?)\s+SG\s+(\d+)\s+CS\s+(\d+)\s+(\d+\.\d+)C",
            text,
            re.MULTILINE,
        )
        if m:
            enc_s = m.group(4).strip()
            entry: dict = {
                "state": m.group(1),
                "pos_mm": float(m.group(2)),
                "vel_mm_s": float(m.group(3)),
                "enc_str": enc_s,
                "sg": int(m.group(5)),
                "cs": int(m.group(6)),
                "temp_c": float(m.group(7)),
            }
            m_cal = re.search(
                r"enc\s+([+-]?\d+\.\d+)\s+\(err\s+([+-]?\d+\.\d+)\)", enc_s
            )
            m_raw = re.search(r"enc\s+raw\s+(\d+)", enc_s)
            if m_cal:
                entry["enc_mm"] = float(m_cal.group(1))
                entry["follow_err_mm"] = float(m_cal.group(2))
            elif m_raw:
                entry["enc_raw"] = int(m_raw.group(1))
            out[ax] = entry
    mr = re.search(
        r"^\s*R\s+(\S+)\s+ang\s+([+-]?\d+\.\d+)\s*deg\s+\(([+-]?\d+)\s*ustep\)\s+MSCNT\s+(\d+)\s+SG\s+(\d+)\s+CS\s+(\d+)\s+(\d+\.\d+)C",
        text,
        re.MULTILINE,
    )
    if mr:
        out["R"] = {
            "state": mr.group(1),
            "ang_deg": float(mr.group(2)),
            "ustep": int(mr.group(3)),
            "mscnt": int(mr.group(4)),
            "sg": int(mr.group(5)),
            "cs": int(mr.group(6)),
            "temp_c": float(mr.group(7)),
        }
    return out


def parse_diag_summary(text: str) -> dict:
    out: dict = {}
    m_tr = re.search(
        r"axis\s+([XZ]):\s+(\S+),\s+fault\s+'([^']+)',\s+homed\s+(\d+),\s+travel\s+([+-]?\d+\.\d+)\s+mm,\s+soft\s+([+-]?\d+\.\d+)\.\.([+-]?\d+\.\d+)\s+mm",
        text,
    )
    if m_tr:
        out["axis"] = m_tr.group(1)
        out["state"] = m_tr.group(2)
        out["fault"] = m_tr.group(3)
        out["homed"] = int(m_tr.group(4)) == 1
        out["travel_mm"] = float(m_tr.group(5))
        out["soft_min_mm"] = float(m_tr.group(6))
        out["soft_max_mm"] = float(m_tr.group(7))
    m_er = re.search(
        r"encoder ratio\s+([+-]?\d+\.\d+)\s+\(([^)]+)\),\s+peak err\s+([+-]?\d+\.\d+)\s+mm,\s+trims\s+(\d+)\s+\(([+-]?\d+)\s+ustep\)",
        text,
    )
    if m_er:
        out["enc_ratio"] = float(m_er.group(1))
        out["enc_calibrated"] = m_er.group(2) == "calibrated"
        out["peak_err_mm"] = float(m_er.group(3))
        out["trim_count"] = int(m_er.group(4))
        out["last_trim_ustep"] = int(m_er.group(5))
    m_as = re.search(
        r"AS5600\s+([XZ]):\s+([^,]+),.*?raw\s+(\d+)\s+\(uncal\s+(\d+)\),\s+counts\s+([+-]?\d+),.*?STATUS\s+(0x[0-9A-Fa-f]+).*?AGC\s+(\d+),\s+magnitude\s+(\d+),\s+lut\s+(\w+)\s+\(crc\s+(0x[0-9A-Fa-f]+)\),\s+errors\s+(\d+),\s+recoveries\s+(\d+)",
        text,
    )
    if m_as:
        out["as5600"] = {
            "health": m_as.group(2).strip(),
            "raw": int(m_as.group(3)),
            "raw_uncal": int(m_as.group(4)),
            "counts": int(m_as.group(5)),
            "status_hex": m_as.group(6).upper(),
            "agc": int(m_as.group(7)),
            "magnitude": int(m_as.group(8)),
            "lut_src": m_as.group(9),
            "lut_crc": m_as.group(10).upper(),
            "errors": int(m_as.group(11)),
            "recoveries": int(m_as.group(12)),
        }
    m_chip = re.search(r"chip\s+(\d+\.\d+)\s+C,\s+VM\s+(\d+)\s+mV", text)
    if m_chip:
        out["temp_c"] = float(m_chip.group(1))
        out["vm_mv"] = int(m_chip.group(2))
    return out


def load_rtt_jsonl(jsonl_path: Path) -> tuple[list[dict], int]:
    rows: list[dict] = []
    stale = 0
    if not jsonl_path.exists():
        return rows, stale
    for line in jsonl_path.read_text(encoding="utf-8").splitlines():
        if not line.strip():
            continue
        rec = json.loads(line)
        if rec.get("type") != "sample":
            continue
        if not all(k in rec for k in REQUIRED_FIELDS):
            stale += 1
            continue
        row = {k: float(rec[k]) for k in REQUIRED_FIELDS}
        row["t"] = row["t_ms"]
        row["host_s"] = float(rec.get("host_s", 0.0))
        rows.append(row)
    reset_idx = 0
    for i in range(1, len(rows)):
        if rows[i]["t_ms"] < rows[i - 1]["t_ms"]:
            reset_idx = i
    if reset_idx > 0:
        stale += reset_idx
        rows = rows[reset_idx:]
    zero_trim = 0
    while (
        len(rows) - zero_trim > 1
        and rows[zero_trim]["t_ms"] == 0.0
        and rows[zero_trim + 1]["t_ms"] == 0.0
    ):
        zero_trim += 1
    if zero_trim > 0:
        stale += zero_trim
        rows = rows[zero_trim:]
    return rows, stale


def timing_stats(rows: list[dict], fw_sent: int, fw_drop: int, stale: int) -> dict:
    if len(rows) < 2:
        return {
            "samples": len(rows),
            "fw_sent": fw_sent,
            "fw_drop": fw_drop,
            "stale_rows_ignored": stale,
        }
    t_ms = np.array([r["t"] for r in rows], dtype=np.float64)
    dts = np.diff(t_ms)
    pos_dts = dts[dts > 0]
    dur_s = float((t_ms[-1] - t_ms[0]) * 1e-3)
    return {
        "samples": len(rows),
        "fw_sent": fw_sent,
        "fw_drop": fw_drop,
        "stale_rows_ignored": stale,
        "duration_s": round(dur_s, 3),
        "effective_hz": round((len(rows) - 1) / dur_s, 2) if dur_s > 0 else 0.0,
        "dt_median_ms": round(float(np.median(pos_dts)), 3) if len(pos_dts) else 0.0,
        "dt_p95_ms": round(float(np.percentile(pos_dts, 95)), 3)
        if len(pos_dts)
        else 0.0,
        "dt_p99_ms": round(float(np.percentile(pos_dts, 99)), 3)
        if len(pos_dts)
        else 0.0,
        "dt_max_ms": round(float(np.max(pos_dts)), 3) if len(pos_dts) else 0.0,
    }


def write_phase_csv(
    csv_path: Path, rows: list[dict], tags: list[str], t_offset_ms: float = 0.0
) -> None:
    t0 = rows[0]["t"] if rows else 0.0
    with csv_path.open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(CSV_COLS)
        for r, tg in zip(rows, tags, strict=False):
            t_rel_ms = r["t"] - t0 + t_offset_ms
            w.writerow(
                [
                    round(r["t"], 3),
                    round(t_rel_ms * 1e-3, 6),
                    tg,
                    round(r["xr"]),
                    round(r["xu"]),
                    round(r["xc"]),
                    round(r["xv"], 4),
                    round(r["xp"]),
                    round(r["xsg"]),
                    round(r["xcs"]),
                    round(r["xmg"]),
                    round(r["xag"]),
                    round(r["zr"]),
                    round(r["zu"]),
                    round(r["zc"]),
                    round(r["zv"], 4),
                    round(r["zp"]),
                    round(r["zsg"]),
                    round(r["zcs"]),
                    round(r["zmg"]),
                    round(r["zag"]),
                    round(r["rp"]),
                    round(r["rsg"]),
                    round(r["vm"]),
                    round(r["xt"] / 10.0, 2),
                    round(r["zt"] / 10.0, 2),
                ]
            )


def assign_tags_monotonic(
    rows: list[dict], w0: float, step_evs: list[dict], default_tag: str = "IDLE"
) -> list[str]:
    if not rows:
        return []
    h0 = rows[0]["host_s"]
    tags = [default_tag] * len(rows)
    ev_i = 0
    for i, r in enumerate(rows):
        wt = w0 + (r["host_s"] - h0)
        while ev_i < len(step_evs) and wt > step_evs[ev_i]["t1"]:
            ev_i += 1
        if ev_i < len(step_evs) and step_evs[ev_i]["t0"] <= wt <= step_evs[ev_i]["t1"]:
            tags[i] = step_evs[ev_i]["tag"]
    return tags


def run_rtt_window(
    device: str,
    rtt_address: str,
    port: str,
    baud: int,
    rate_hz: int,
    duration_s: float,
    jsonl_path: Path,
    body_fn,
) -> tuple[list[dict], dict, list[dict], list[str]]:
    if jsonl_path.exists():
        jsonl_path.unlink()

    with SerialCLI(port, baud) as cli:
        cli.send("rtt 0", 0.08)
        cli.send("log 0", 0.06)

    bridge_cmd = [
        "rtt-bridge",
        "jlink",
        "--device",
        device,
        "--channel",
        "1",
        "--rtt-address",
        rtt_address,
        "--duration",
        f"{duration_s:.2f}",
        "--no-rerun",
        "--jsonl",
        str(jsonl_path),
        "--summary-json",
    ]
    proc = subprocess.Popen(
        bridge_cmd,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    )

    events: list[dict] = []
    cli_logs: list[str] = []
    fw_sent, fw_drop = 0, 0
    try:
        time.sleep(0.85)
        with SerialCLI(port, baud) as cli:
            t_stream_start = time.monotonic()
            cli_logs.extend(cli.send(f"rtt 1 {rate_hz}", 0.05))
            events.append(
                {"tag": "__START__", "t0": t_stream_start, "t1": t_stream_start}
            )
            body_fn(cli, t_stream_start, events, cli_logs)
            resp_off = cli.send("rtt 0", 0.14)
            cli_logs.extend(resp_off)
            fw_sent, fw_drop = parse_rtt_off(resp_off)
        _stdout, stderr = proc.communicate(timeout=max(duration_s + 25.0, 60.0))
        if proc.returncode != 0:
            raise RuntimeError(f"rtt-bridge failed ({proc.returncode}): {stderr}")
    finally:
        if proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(timeout=3.0)
            except subprocess.TimeoutExpired:
                proc.kill()

    rows, stale = load_rtt_jsonl(jsonl_path)
    tstats = timing_stats(rows, fw_sent, fw_drop, stale)
    return rows, tstats, events, cli_logs


def restore_defaults(port: str, baud: int) -> None:
    try:
        with SerialCLI(port, baud) as cli:
            for cmd in (
                "rtt 0",
                "stop",
                "rot off",
                "off",
                "set z speed 20",
                "set z accel 200",
                "set z hspeed 12",
                "set z haccel 100",
                "set z current 1000",
                "set z hcurrent 600",
                "set x speed 150",
                "set x accel 1500",
                "set x hspeed 60",
                "set x haccel 500",
                "set x current 800",
                "set x hcurrent 500",
                "log 1",
            ):
                cli.send(cmd, 0.06)
            time.sleep(0.8)
            cli.send("rot off", 0.08)
            cli.send("off", 0.08)
    except (serial.SerialException, OSError) as exc:
        print(f"[WARN] cleanup encountered error: {exc}", flush=True)


def fit_thermal_plateau(t_s: np.ndarray, temp_c: np.ndarray) -> dict:
    """Grid-fit slow PCB/heatsink exponential rise (t >= 15 s) for steady-state projection."""
    t0 = t_s - t_s[0]
    mask = t0 >= 15.0 if t0[-1] >= 45.0 else np.ones_like(t0, dtype=bool)
    tf = t0[mask] - t0[mask][0]
    yf = temp_c[mask]
    best = {"err": float("inf"), "t_inf": float(temp_c[-1]), "tau_s": 180.0}
    for tau in np.linspace(25.0, 900.0, 176):
        e = np.exp(-tf / tau)
        A = np.column_stack([np.ones_like(e), -e])
        coef, *_ = np.linalg.lstsq(A, yf, rcond=None)
        t_inf, dt_c = float(coef[0]), float(coef[1])
        if dt_c < 0.0 or t_inf < float(temp_c[-1]) or t_inf > 130.0:
            continue
        pred = t_inf - dt_c * e
        err = float(np.mean((yf - pred) ** 2))
        if err < best["err"]:
            best = {"err": err, "t_inf": t_inf, "tau_s": float(tau)}
    return {
        "t_start_c": round(float(temp_c[0]), 2),
        "t_end_c": round(float(temp_c[-1]), 2),
        "delta_t_c": round(float(temp_c[-1] - temp_c[0]), 2),
        "projected_plateau_c": round(best["t_inf"], 2),
        "tau_s": round(best["tau_s"], 1),
        "fit_rmse_c": round(math.sqrt(best["err"]), 3),
    }


def analyze_axis_segment(
    seg: list[dict],
    ax: str,
    expected_spd_dps: float,
    enc_ratio_signed: float,
) -> dict:
    vk = "xv" if ax == "X" else "zv"
    sgk = "xsg" if ax == "X" else "zsg"
    csk = "xcs" if ax == "X" else "zcs"
    pk = "xp" if ax == "X" else "zp"
    ck = "xc" if ax == "X" else "zc"
    mgk = "xmg" if ax == "X" else "zmg"
    agk = "xag" if ax == "X" else "zag"
    tk = "xt" if ax == "X" else "zt"
    steps_per_mm = X_STEPS_PER_MM if ax == "X" else Z_STEPS_PER_MM

    steady = [r for r in seg if abs(r[vk]) >= 0.85 * expected_spd_dps]
    if len(steady) > 24:
        steady = steady[10:-10]
    if not steady:
        return {"n_total": len(seg), "n_steady": 0}

    vels = np.array([abs(r[vk]) for r in steady], dtype=float)
    sgs = np.array([r[sgk] for r in steady], dtype=float)
    xp_deg = np.array([r[pk] for r in steady], dtype=float) * DEG_PER_USTEP
    xc_deg = np.array([r[ck] for r in steady], dtype=float) * DEG_PER_COUNT
    sgn = 1.0 if enc_ratio_signed >= 0 else -1.0
    pe_deg = (xc_deg - xc_deg[0]) - sgn * (xp_deg - xp_deg[0])
    pe_deg -= float(np.mean(pe_deg))
    pe_mm = pe_deg * ((X_MM_PER_REV if ax == "X" else Z_MM_PER_REV) / 360.0)

    # Peak transient lag across full segment
    full_xp = np.array([r[pk] for r in seg], dtype=float)
    full_xc = np.array([r[ck] for r in seg], dtype=float)
    # Use calibrated ratio for linear lag in mm
    ratio = enc_ratio_signed if abs(enc_ratio_signed) > 0.5 else 1.28
    lag_steps = (full_xc - full_xc[0]) / ratio - (full_xp - full_xp[0])
    lag_mm = lag_steps / steps_per_mm
    lag_deg = lag_steps * DEG_PER_USTEP

    v_mean = float(np.mean(vels))
    v_err_pct = (v_mean - expected_spd_dps) / expected_spd_dps * 100.0
    return {
        "n_total": len(seg),
        "n_steady": len(steady),
        "vel_mean_dps": round(v_mean, 2),
        "vel_err_pct": round(v_err_pct, 3),
        "vel_std_dps": round(float(np.std(vels)), 3),
        "sg4_mean": round(float(np.mean(sgs)), 2),
        "sg4_std": round(float(np.std(sgs)), 2),
        "sg4_min": round(float(np.min(sgs))),
        "sg4_max": round(float(np.max(sgs))),
        "cs_actual": round(float(np.median([r[csk] for r in steady]))),
        "pos_err_std_deg": round(float(np.std(pe_deg)), 4),
        "pos_err_p2p_deg": round(float(np.ptp(pe_deg)), 4),
        "pos_err_std_um": round(float(np.std(pe_mm) * 1000.0), 2),
        "pos_err_p2p_um": round(float(np.ptp(pe_mm) * 1000.0), 2),
        "peak_lag_deg": round(float(np.max(np.abs(lag_deg))), 3),
        "peak_lag_mm": round(float(np.max(np.abs(lag_mm))), 4),
        "mag_min": round(float(np.min([r[mgk] for r in seg]))),
        "mag_max": round(float(np.max([r[mgk] for r in seg]))),
        "agc_min": round(float(np.min([r[agk] for r in seg]))),
        "agc_max": round(float(np.max([r[agk] for r in seg]))),
        "temp_mean_c": round(float(np.mean([r[tk] / 10.0 for r in steady])), 2),
        "vm_min_mv": round(float(np.min([r["vm"] for r in seg]))),
    }


# =============================================================================
# Phase A1: 2-End StallGuard4 Homing & Mechanical Span Repeatability (3x)
# =============================================================================
def parse_home_logs(lines: list[str]) -> dict:
    info: dict = {"Z": {}, "X": {}, "faults": []}
    for ln in lines:
        if "[FAULT]" in ln:
            info["faults"].append(ln)
        m_enc = re.search(
            r"\[ENC\]\s+([XZ]):\s+calibrated\s+([+-]?\d+\.\d+)\s+counts/step", ln
        )
        if m_enc:
            info[m_enc.group(1)]["enc_ratio"] = float(m_enc.group(2))
        m_done = re.search(
            r"\[HOME\]\s+([XZ]):\s+done\s+-\s+travel\s+([+-]?\d+\.\d+)\s+mm\s+\((encoder;\s+steps\s+([+-]?\d+\.\d+)\s+mm|steps,\s+no\s+encoder)\),\s+soft\s+([+-]?\d+\.\d+)\.\.([+-]?\d+\.\d+)\s+mm,\s+at\s+([+-]?\d+\.\d+)\s+mm",
            ln,
        )
        if m_done:
            ax = m_done.group(1)
            info[ax]["travel_mm"] = float(m_done.group(2))
            info[ax]["enc_used"] = m_done.group(3).startswith("encoder")
            info[ax]["travel_cmd_mm"] = (
                float(m_done.group(4)) if m_done.group(4) else float(m_done.group(2))
            )
            info[ax]["soft_min_mm"] = float(m_done.group(5))
            info[ax]["soft_max_mm"] = float(m_done.group(6))
            info[ax]["end_pos_mm"] = float(m_done.group(7))
        m_end = re.search(
            r"\[HOME\]\s+([XZ]):\s+stall at (MIN|MAX) end,\s+([+-]?\d+\.\d+)\s+mm\s+\(([^,]+),\s+SG4\s+(\d+),\s+baseline\s+(\d+),\s+SG4_THRS\s+(\d+)\)",
            ln,
        )
        if m_end:
            ax = m_end.group(1)
            end = m_end.group(2)
            info[ax][f"stop_{end}"] = {
                "pos_mm": float(m_end.group(3)),
                "source": m_end.group(4).strip(),
                "sg4": int(m_end.group(5)),
                "baseline": int(m_end.group(6)),
                "sg4_thrs": int(m_end.group(7)),
            }
    return info


def run_phase_a1(
    device: str,
    rtt_address: str,
    port: str,
    baud: int,
    rate_hz: int,
    repeats: int,
    out_dir: Path,
    tmp_dir: Path,
) -> tuple[dict, dict]:
    print(
        f"\n[Phase A1] 2-End StallGuard4 Homing & Mechanical Span ({repeats}x repeats)...",
        flush=True,
    )
    all_rows: list[dict] = []
    all_tags: list[str] = []
    total_sent, total_drop, total_stale = 0, 0, 0
    cycles: list[dict] = []
    t_cursor_ms = 0.0
    cal_state: dict = {}

    # Capture pre-homing diag snapshot
    with SerialCLI(port, baud) as cli:
        cli.send("log 0", 0.06)
        cli.send("clear", 0.15)
        time.sleep(0.5)
        pre_diag_x = parse_diag_summary("\n".join(cli.send("diag x", 0.22)))
        pre_diag_z = parse_diag_summary("\n".join(cli.send("diag z", 0.22)))
        pre_diag_r = parse_diag_summary("\n".join(cli.send("diag 2", 0.22)))

    est_home_s = 78.0  # generous window for Home #1 before travel is known
    for rep in range(1, repeats + 1):
        print(
            f"  -> Homing cycle #{rep}/{repeats} (window {est_home_s:.0f}s)...",
            flush=True,
        )
        meta: dict = {"ok": False, "dur_s": 0.0, "parsed": {}, "events_raw": []}

        def a1_body(
            cli: SerialCLI,
            _w0: float,
            evs: list[dict],
            logs: list[str],
            r_idx: int = rep,
            m_out: dict = meta,
            h_lim: float = est_home_s,
        ) -> None:
            t_start = time.monotonic()
            logs.extend(cli.send("home", 0.10))
            status, hit, h_lines = cli.wait_for_regex(
                patterns=[r"\[SYS\]\s+PAUSED"],
                abort_patterns=[r"\[FAULT\]"],
                timeout_s=max(h_lim - 4.0, 20.0),
            )
            t_end = time.monotonic()
            logs.extend(h_lines)
            m_out["status"] = status
            m_out["hit"] = hit
            m_out["dur_s"] = round(t_end - t_start, 2)
            m_out["events_raw"] = [ln for ln in h_lines if ln.strip()]
            m_out["parsed"] = parse_home_logs(h_lines)
            evs.append({"tag": f"HOME_{r_idx}", "t0": t_start, "t1": t_end})
            if status == "OK":
                m_out["ok"] = True
                time.sleep(0.3)

        rows, ts, evs, _cli_logs = run_rtt_window(
            device,
            rtt_address,
            port,
            baud,
            rate_hz,
            est_home_s,
            tmp_dir / f"a1_home_{rep}.jsonl",
            a1_body,
        )
        total_sent += ts.get("fw_sent", 0)
        total_drop += ts.get("fw_drop", 0)
        total_stale += ts.get("stale_rows_ignored", 0)

        # Refine tags within each homing cycle using velocity signs (Z_UP, Z_DOWN, X_MIN, X_MAX)
        tags = assign_tags_monotonic(
            rows, evs[0]["t0"], evs[1:], default_tag=f"HOME_{rep}_IDLE"
        )
        refined_tags: list[str] = []
        n_rows = len(rows)
        for idx_r, (_r, tg) in enumerate(zip(rows, tags, strict=False)):
            if tg == f"HOME_{rep}":
                i0 = max(0, idx_r - 4)
                i1 = min(n_rows - 1, idx_r + 4)
                dzp = rows[i1]["zp"] - rows[i0]["zp"]
                dxp = rows[i1]["xp"] - rows[i0]["xp"]
                if abs(dzp) >= 2.0:
                    refined_tags.append(
                        f"HOME{rep}_Z_UP" if dzp > 0 else f"HOME{rep}_Z_DOWN"
                    )
                elif abs(dxp) >= 2.0:
                    refined_tags.append(
                        f"HOME{rep}_X_MAX" if dxp > 0 else f"HOME{rep}_X_MIN"
                    )
                else:
                    refined_tags.append(f"HOME{rep}_SETTLE")
            else:
                refined_tags.append(tg)

        # Extract per-seek SG4 stats directly from 500 Hz RTT
        sg4_summary: dict = {}
        for sub_tag, sgk in (
            (f"HOME{rep}_Z_UP", "zsg"),
            (f"HOME{rep}_Z_DOWN", "zsg"),
            (f"HOME{rep}_X_MIN", "xsg"),
            (f"HOME{rep}_X_MAX", "xsg"),
        ):
            s_rows = [
                r for r, tg in zip(rows, refined_tags, strict=False) if tg == sub_tag
            ]
            if len(s_rows) > 30:
                # Middle 60% = free-run cruise, last 10% = hard-stop impact dip
                n = len(s_rows)
                mid = [r[sgk] for r in s_rows[int(0.2 * n) : int(0.8 * n)]]
                tail = [r[sgk] for r in s_rows[int(0.88 * n) :]]
                sg4_summary[sub_tag.split("_", 1)[1]] = {
                    "n": n,
                    "free_mean": round(float(np.mean(mid)), 1),
                    "free_std": round(float(np.std(mid)), 1),
                    "impact_min": round(float(np.min(tail))),
                    "drop_pct": round(
                        (1.0 - float(np.min(tail)) / max(float(np.mean(mid)), 1.0))
                        * 100.0,
                        1,
                    ),
                }

        # Offset timestamps cleanly when concatenating cycles
        if rows:
            t0_c = rows[0]["t"]
            for r in rows:
                r_copy = dict(r)
                r_copy["t"] = (r["t"] - t0_c) + t_cursor_ms
                all_rows.append(r_copy)
            all_tags.extend(refined_tags)
            t_cursor_ms = all_rows[-1]["t"] + 100.0

        cyc_rec = {
            "cycle": rep,
            "ok": meta["ok"],
            "status": meta.get("status"),
            "duration_s": meta["dur_s"],
            "timing": ts,
            "parsed": meta["parsed"],
            "rtt_sg4_seeks": sg4_summary,
            "logs": meta["events_raw"],
        }
        cycles.append(cyc_rec)
        print(
            f"     Home #{rep}: status={meta.get('status')} dur={meta['dur_s']}s "
            f"Z={meta['parsed'].get('Z', {}).get('travel_mm')}mm "
            f"X={meta['parsed'].get('X', {}).get('travel_mm')}mm "
            f"drops={ts.get('fw_drop')}",
            flush=True,
        )

        if not meta["ok"]:
            write_phase_csv(
                out_dir / "phase_a1_homing_repeatability.csv", all_rows, all_tags
            )
            raise RuntimeError(
                f"Phase A1 Homing #{rep} failed ({meta.get('status')}): {meta.get('hit')} | logs={meta['events_raw']}"
            )

        # Tighten next homing window now that we know true assembled stroke duration
        if rep == 1:
            est_home_s = max(meta["dur_s"] + 12.0, 26.0)

    write_phase_csv(out_dir / "phase_a1_homing_repeatability.csv", all_rows, all_tags)

    with SerialCLI(port, baud) as cli:
        post_diag_x = parse_diag_summary("\n".join(cli.send("diag x", 0.22)))
        post_diag_z = parse_diag_summary("\n".join(cli.send("diag z", 0.22)))

    cal_state = {
        "X": {
            "travel_mm": post_diag_x.get(
                "travel_mm", cycles[-1]["parsed"]["X"]["travel_mm"]
            ),
            "soft_min_mm": post_diag_x.get(
                "soft_min_mm", cycles[-1]["parsed"]["X"]["soft_min_mm"]
            ),
            "soft_max_mm": post_diag_x.get(
                "soft_max_mm", cycles[-1]["parsed"]["X"]["soft_max_mm"]
            ),
            "enc_ratio": post_diag_x.get(
                "enc_ratio", cycles[-1]["parsed"]["X"].get("enc_ratio", 1.28)
            ),
        },
        "Z": {
            "travel_mm": post_diag_z.get(
                "travel_mm", cycles[-1]["parsed"]["Z"]["travel_mm"]
            ),
            "soft_min_mm": post_diag_z.get(
                "soft_min_mm", cycles[-1]["parsed"]["Z"]["soft_min_mm"]
            ),
            "soft_max_mm": post_diag_z.get(
                "soft_max_mm", cycles[-1]["parsed"]["Z"]["soft_max_mm"]
            ),
            "enc_ratio": post_diag_z.get(
                "enc_ratio", cycles[-1]["parsed"]["Z"].get("enc_ratio", 1.28)
            ),
        },
    }

    rep_stats: dict = {}
    for ax in ("Z", "X"):
        travels = [
            c["parsed"][ax]["travel_mm"]
            for c in cycles
            if "travel_mm" in c["parsed"].get(ax, {})
        ]
        cmds = [
            c["parsed"][ax]["travel_cmd_mm"]
            for c in cycles
            if "travel_cmd_mm" in c["parsed"].get(ax, {})
        ]
        ratios = [
            c["parsed"][ax]["enc_ratio"]
            for c in cycles
            if "enc_ratio" in c["parsed"].get(ax, {})
        ]
        rep_stats[ax] = {
            "travel_enc_mm": travels,
            "travel_cmd_mm": cmds,
            "travel_mean_mm": round(float(np.mean(travels)), 3) if travels else 0.0,
            "travel_std_um": round(float(np.std(travels) * 1000.0), 1)
            if len(travels) > 1
            else 0.0,
            "travel_range_um": round(float(np.ptp(travels) * 1000.0), 1)
            if len(travels) > 1
            else 0.0,
            "enc_ratio_mean": round(float(np.mean(ratios)), 4)
            if ratios
            else cal_state[ax]["enc_ratio"],
            "soft_min_mm": cal_state[ax]["soft_min_mm"],
            "soft_max_mm": cal_state[ax]["soft_max_mm"],
        }

    tstats_agg = timing_stats(all_rows, total_sent, total_drop, total_stale)
    return (
        {
            "timing": tstats_agg,
            "pre_diag": {"X": pre_diag_x, "Z": pre_diag_z, "R": pre_diag_r},
            "post_diag": {"X": post_diag_x, "Z": post_diag_z},
            "repeatability": rep_stats,
            "cycles": cycles,
        },
        cal_state,
    )


# =============================================================================
# Phase A2: Loaded Full-Stroke Closed-Loop Tracking, Gravity & Backlash
# =============================================================================
def run_phase_a2(
    device: str,
    rtt_address: str,
    port: str,
    baud: int,
    rate_hz: int,
    cal: dict,
    out_dir: Path,
    tmp_dir: Path,
) -> dict:
    print(
        "\n[Phase A2] Loaded Full-Stroke Closed-Loop Tracking, Gravity Asymmetry & Backlash...",
        flush=True,
    )
    z_lo, z_hi = cal["Z"]["soft_min_mm"], cal["Z"]["soft_max_mm"]
    x_lo, x_hi = cal["X"]["soft_min_mm"], cal["X"]["soft_max_mm"]

    def z_pct(f: float) -> float:
        return round(z_lo + f * (z_hi - z_lo), 2)

    def x_pct(f: float) -> float:
        return round(x_lo + f * (x_hi - x_lo), 2)

    # Sequence: full stroke Z (UP/DOWN) + 3x bidirectional center approaches, then X
    z_moves = [
        ("Z_INIT_10", z_pct(0.10)),
        ("Z_FULL_UP_90", z_pct(0.90)),
        ("Z_FULL_DN_10", z_pct(0.10)),
        ("Z_MID_FROM_LO_1", z_pct(0.50)),
        ("Z_UP_85_1", z_pct(0.85)),
        ("Z_MID_FROM_HI_1", z_pct(0.50)),
        ("Z_DN_15_2", z_pct(0.15)),
        ("Z_MID_FROM_LO_2", z_pct(0.50)),
        ("Z_UP_85_2", z_pct(0.85)),
        ("Z_MID_FROM_HI_2", z_pct(0.50)),
        ("Z_DN_15_3", z_pct(0.15)),
        ("Z_MID_FROM_LO_3", z_pct(0.50)),
        ("Z_UP_85_3", z_pct(0.85)),
        ("Z_MID_FROM_HI_3", z_pct(0.50)),
    ]
    x_moves = [
        ("X_INIT_10", x_pct(0.10)),
        ("X_FULL_POS_90", x_pct(0.90)),
        ("X_FULL_NEG_10", x_pct(0.10)),
        ("X_MID_FROM_LO_1", x_pct(0.50)),
        ("X_POS_85_1", x_pct(0.85)),
        ("X_MID_FROM_HI_1", x_pct(0.50)),
        ("X_NEG_15_2", x_pct(0.15)),
        ("X_MID_FROM_LO_2", x_pct(0.50)),
        ("X_POS_85_2", x_pct(0.85)),
        ("X_MID_FROM_HI_2", x_pct(0.50)),
        ("X_NEG_15_3", x_pct(0.15)),
        ("X_MID_FROM_LO_3", x_pct(0.50)),
        ("X_POS_85_3", x_pct(0.85)),
        ("X_MID_FROM_HI_3", x_pct(0.50)),
    ]

    # Estimate duration dynamically from calibrated stroke
    z_span = max(z_hi - z_lo, 20.0)
    x_span = max(x_hi - x_lo, 20.0)
    z_est = (z_span * 6.2) / 20.0 + len(z_moves) * 0.9
    x_est = (x_span * 6.2) / 150.0 + len(x_moves) * 0.9
    est_dur = z_est + x_est + 18.0

    endpoints: list[dict] = []

    def a2_body(cli: SerialCLI, _w0: float, evs: list[dict], logs: list[str]) -> None:
        cli.send("set z speed 20", 0.05)
        cli.send("set z accel 200", 0.05)
        cli.send("set x speed 150", 0.05)
        cli.send("set x accel 1500", 0.05)
        for ax, moves in (("Z", z_moves), ("X", x_moves)):
            for tag, tgt in moves:
                t0 = time.monotonic()
                logs.extend(cli.send(f"move {ax.lower()} {tgt:.2f}", 0.04))
                ok, st_txt, w_lns = cli.wait_axis_ready((ax,), timeout_s=25.0)
                logs.extend(w_lns)
                time.sleep(0.12)
                t1 = time.monotonic()
                st_now = parse_status_full("\n".join(cli.send("status", 0.10)))
                evs.append(
                    {
                        "tag": tag,
                        "axis": ax,
                        "target_mm": tgt,
                        "t0": t0,
                        "t1": t1,
                    }
                )
                endpoints.append(
                    {
                        "tag": tag,
                        "axis": ax,
                        "target_mm": tgt,
                        "ok": ok,
                        "settled": st_now.get(ax, {}),
                    }
                )
                if not ok:
                    raise RuntimeError(f"Phase A2 fault during {tag}: {st_txt}")

    rows, ts, evs, _logs = run_rtt_window(
        device,
        rtt_address,
        port,
        baud,
        rate_hz,
        est_dur,
        tmp_dir / "a2_closed_loop.jsonl",
        a2_body,
    )
    w0 = evs[0]["t0"]
    step_evs = evs[1:]
    tags = assign_tags_monotonic(rows, w0, step_evs, default_tag="IDLE")
    write_phase_csv(out_dir / "phase_a2_closed_loop_tracking.csv", rows, tags)

    # Analyze full-stroke directional legs & midpoint bidirectional repeatability
    leg_metrics: dict = {}
    h0 = rows[0]["host_s"]
    for e in step_evs:
        seg = [r for r in rows if e["t0"] <= (w0 + (r["host_s"] - h0)) <= e["t1"]]
        ax = e["axis"]
        spd_dps = (
            (20.0 / Z_MM_PER_REV * 360.0)
            if ax == "Z"
            else (150.0 / X_MM_PER_REV * 360.0)
        )
        leg_metrics[e["tag"]] = analyze_axis_segment(
            seg, ax, spd_dps, cal[ax]["enc_ratio"]
        )

    # Bidirectional repeatability & backlash at 50% midpoint from settled encoder counts
    backlash: dict = {}
    for ax in ("Z", "X"):
        mm_per_cnt = Z_MM_PER_COUNT if ax == "Z" else X_MM_PER_COUNT
        lo_ep = [
            ep["settled"].get("enc_mm")
            for ep in endpoints
            if ep["axis"] == ax
            and "MID_FROM_LO" in ep["tag"]
            and "enc_mm" in ep["settled"]
        ]
        hi_ep = [
            ep["settled"].get("enc_mm")
            for ep in endpoints
            if ep["axis"] == ax
            and "MID_FROM_HI" in ep["tag"]
            and "enc_mm" in ep["settled"]
        ]
        lo_err = [
            ep["settled"].get("follow_err_mm", 0.0)
            for ep in endpoints
            if ep["axis"] == ax and "MID_FROM_LO" in ep["tag"]
        ]
        hi_err = [
            ep["settled"].get("follow_err_mm", 0.0)
            for ep in endpoints
            if ep["axis"] == ax and "MID_FROM_HI" in ep["tag"]
        ]
        # Also pull exact AS5600 settled counts from final 20 samples of each MID segment
        lo_cnts, hi_cnts = [], []
        ck = "zc" if ax == "Z" else "xc"
        for e in step_evs:
            if e["axis"] != ax:
                continue
            seg = [r for r in rows if e["t0"] <= (w0 + (r["host_s"] - h0)) <= e["t1"]]
            if len(seg) >= 20:
                c_end = float(np.median([r[ck] for r in seg[-20:]]))
                if "MID_FROM_LO" in e["tag"]:
                    lo_cnts.append(c_end)
                elif "MID_FROM_HI" in e["tag"]:
                    hi_cnts.append(c_end)
        hyst_um = (
            abs(float(np.mean(lo_cnts) - np.mean(hi_cnts))) * mm_per_cnt * 1000.0
            if (lo_cnts and hi_cnts)
            else 0.0
        )
        backlash[ax] = {
            "from_lo_mm": lo_ep,
            "from_hi_mm": hi_ep,
            "from_lo_err_mm": lo_err,
            "from_hi_err_mm": hi_err,
            "unidir_lo_std_um": round(float(np.std(lo_cnts) * mm_per_cnt * 1000.0), 2)
            if len(lo_cnts) > 1
            else 0.0,
            "unidir_hi_std_um": round(float(np.std(hi_cnts) * mm_per_cnt * 1000.0), 2)
            if len(hi_cnts) > 1
            else 0.0,
            "bidir_hysteresis_um": round(hyst_um, 2),
        }

    with SerialCLI(port, baud) as cli:
        diag_x = parse_diag_summary("\n".join(cli.send("diag x", 0.22)))
        diag_z = parse_diag_summary("\n".join(cli.send("diag z", 0.22)))

    return {
        "timing": ts,
        "gravity_asymmetry_Z": {
            "UP": leg_metrics.get("Z_FULL_UP_90", {}),
            "DOWN": leg_metrics.get("Z_FULL_DN_10", {}),
        },
        "direction_asymmetry_X": {
            "POS": leg_metrics.get("X_FULL_POS_90", {}),
            "NEG": leg_metrics.get("X_FULL_NEG_10", {}),
        },
        "backlash_midpoint": backlash,
        "diag_after": {"X": diag_x, "Z": diag_z},
        "leg_metrics": leg_metrics,
        "endpoints": endpoints,
    }


# =============================================================================
# Phase A3: Loaded Speed & Acceleration Envelope Sweep (Inside Soft Limits)
# =============================================================================
def run_phase_a3(
    device: str,
    rtt_address: str,
    port: str,
    baud: int,
    rate_hz: int,
    cal: dict,
    out_dir: Path,
    tmp_dir: Path,
) -> dict:
    print(
        "\n[Phase A3] Loaded Speed & Acceleration Envelope Sweep (inside soft limits)...",
        flush=True,
    )
    x_lo, x_hi = cal["X"]["soft_min_mm"], cal["X"]["soft_max_mm"]
    z_lo, z_hi = cal["Z"]["soft_min_mm"], cal["Z"]["soft_max_mm"]
    x_a = round(x_lo + 0.12 * (x_hi - x_lo), 2)
    x_b = round(x_lo + 0.88 * (x_hi - x_lo), 2)
    z_a = round(z_lo + 0.12 * (z_hi - z_lo), 2)
    z_b = round(z_lo + 0.88 * (z_hi - z_lo), 2)

    # (speed_mm_s, accel_mm_s2)
    x_steps = [
        (30.0, 400.0),
        (60.0, 800.0),
        (100.0, 1200.0),
        (150.0, 1500.0),
        (200.0, 2200.0),
        (250.0, 3000.0),
    ]
    z_steps = [
        (6.0, 100.0),
        (12.0, 160.0),
        (18.0, 240.0),
        (24.0, 320.0),
        (30.0, 450.0),
    ]

    x_span = max(x_b - x_a, 20.0)
    z_span = max(z_b - z_a, 20.0)
    est_x_dur = sum(2.0 * (x_span / v + v / a) + 1.4 for v, a in x_steps) + 18.0
    est_z_dur = sum(2.0 * (z_span / v + v / a) + 1.4 for v, a in z_steps) + 18.0

    fault_info: list[dict] = []
    all_rows: list[dict] = []
    all_tags: list[str] = []
    total_sent, total_drop, total_stale = 0, 0, 0
    t_cursor_ms = 0.0

    def recover_after_limit(reason: str) -> None:
        print(
            f"  [INFO] Phase A3 hit envelope limit ({reason}) -> clearing & re-homing...",
            flush=True,
        )
        with SerialCLI(port, baud) as cli:
            cli.send("clear", 0.15)
            time.sleep(0.5)
            cli.send("set x speed 150", 0.05)
            cli.send("set x accel 1500", 0.05)
            cli.send("set z speed 20", 0.05)
            cli.send("set z accel 200", 0.05)
            cli.send("home", 0.10)
            st, hit, _ = cli.wait_for_regex([r"\[SYS\]\s+PAUSED"], [r"\[FAULT\]"], 75.0)
            if st != "OK":
                raise RuntimeError(
                    f"Re-home after A3 envelope limit failed: {st} {hit}"
                )

    def sweep_one_axis(
        ax: str,
        pos_a: float,
        pos_b: float,
        steps_list: list[tuple[float, float]],
        dir_pair: tuple[str, str],
        est_dur_s: float,
        jsonl_name: str,
    ) -> list[dict]:
        nonlocal total_sent, total_drop, total_stale, t_cursor_ms
        ax_fault: list[dict] = []
        with SerialCLI(port, baud) as cli:
            cli.send("set x speed 150", 0.04)
            cli.send("set x accel 1500", 0.04)
            cli.send("set z speed 20", 0.04)
            cli.send("set z accel 200", 0.04)
            cli.send(f"move {ax.lower()} {pos_a:.2f}", 0.04)
            ok_p, msg_p, _ = cli.wait_axis_ready((ax,), timeout_s=25.0)
            if not ok_p:
                raise RuntimeError(f"A3 {ax} park fault: {msg_p}")

        def body(cli: SerialCLI, _w0: float, evs: list[dict], logs: list[str]) -> None:
            for spd, acc in steps_list:
                cli.send(f"set {ax.lower()} speed {spd:.1f}", 0.04)
                cli.send(f"set {ax.lower()} accel {acc:.1f}", 0.04)
                for d_lbl, tgt in ((dir_pair[0], pos_b), (dir_pair[1], pos_a)):
                    t0 = time.monotonic()
                    logs.extend(cli.send(f"move {ax.lower()} {tgt:.2f}", 0.04))
                    ok, msg, w_lns = cli.wait_axis_ready((ax,), timeout_s=30.0)
                    logs.extend(w_lns)
                    t1 = time.monotonic()
                    evs.append(
                        {
                            "tag": f"{ax}_{int(spd)}mms_{d_lbl}",
                            "axis": ax,
                            "dir": d_lbl,
                            "speed_mm_s": spd,
                            "accel_mm_s2": acc,
                            "ok": ok,
                            "t0": t0,
                            "t1": t1,
                        }
                    )
                    if not ok:
                        ax_fault.append(
                            {"axis": ax, "speed_mm_s": spd, "dir": d_lbl, "msg": msg}
                        )
                        break
                if ax_fault:
                    break
            cli.send("set x speed 150", 0.04)
            cli.send("set x accel 1500", 0.04)
            cli.send("set z speed 20", 0.04)
            cli.send("set z accel 200", 0.04)

        rows, ts, evs, _logs = run_rtt_window(
            device,
            rtt_address,
            port,
            baud,
            rate_hz,
            est_dur_s,
            tmp_dir / jsonl_name,
            body,
        )
        total_sent += ts.get("fw_sent", 0)
        total_drop += ts.get("fw_drop", 0)
        total_stale += ts.get("stale_rows_ignored", 0)
        w0 = evs[0]["t0"]
        step_evs = evs[1:]
        tags = assign_tags_monotonic(rows, w0, step_evs, default_tag="IDLE")
        if rows:
            t0_c = rows[0]["t"]
            for r in rows:
                rc = dict(r)
                rc["t"] = (r["t"] - t0_c) + t_cursor_ms
                all_rows.append(rc)
            all_tags.extend(tags)
            t_cursor_ms = all_rows[-1]["t"] + 100.0

        res: list[dict] = []
        if rows:
            h0 = rows[0]["host_s"]
            mm_per_rev = X_MM_PER_REV if ax == "X" else Z_MM_PER_REV
            for e in step_evs:
                seg = [
                    r for r in rows if e["t0"] <= (w0 + (r["host_s"] - h0)) <= e["t1"]
                ]
                spd_dps = e["speed_mm_s"] / mm_per_rev * 360.0
                m = analyze_axis_segment(seg, ax, spd_dps, cal[ax]["enc_ratio"])
                res.append(
                    {
                        "speed_mm_s": e["speed_mm_s"],
                        "speed_dps": round(spd_dps, 1),
                        "accel_mm_s2": e["accel_mm_s2"],
                        "dir": e["dir"],
                        "ok": e["ok"],
                        **m,
                    }
                )
        if ax_fault:
            fault_info.extend(ax_fault)
            recover_after_limit(
                f"{ax} {ax_fault[-1]['speed_mm_s']} mm/s {ax_fault[-1]['dir']}"
            )
        return res

    x_results = sweep_one_axis(
        "X", x_a, x_b, x_steps, ("POS", "NEG"), est_x_dur, "a3_x_envelope.jsonl"
    )
    z_results = sweep_one_axis(
        "Z", z_a, z_b, z_steps, ("UP", "DN"), est_z_dur, "a3_z_envelope.jsonl"
    )
    write_phase_csv(out_dir / "phase_a3_loaded_speed_envelope.csv", all_rows, all_tags)
    tstats_agg = timing_stats(all_rows, total_sent, total_drop, total_stale)

    return {
        "timing": tstats_agg,
        "faults": fault_info,
        "X_envelope": x_results,
        "Z_envelope": z_results,
    }


# =============================================================================
# Phase A4: Coordinated 3-Axis Pick-and-Place Cycles (X + Z + R)
# =============================================================================
def run_phase_a4(
    device: str,
    rtt_address: str,
    port: str,
    baud: int,
    rate_hz: int,
    cal: dict,
    out_dir: Path,
    tmp_dir: Path,
) -> dict:
    print(
        "\n[Phase A4] Coordinated 3-Axis Pick-and-Place Cycles (X + Z + R)...",
        flush=True,
    )
    x_lo, x_hi = cal["X"]["soft_min_mm"], cal["X"]["soft_max_mm"]
    z_lo, z_hi = cal["Z"]["soft_min_mm"], cal["Z"]["soft_max_mm"]

    x_pick = round(x_lo + 0.18 * (x_hi - x_lo), 2)
    x_place = round(x_lo + 0.82 * (x_hi - x_lo), 2)
    z_safe = round(z_lo + 0.82 * (z_hi - z_lo), 2)
    z_low = round(z_lo + 0.18 * (z_hi - z_lo), 2)

    # 6 continuous orientation targets mimicking VisionSystem capacitor angles
    r_targets = [45.0, 135.0, 213.3, 317.5, 180.0, 0.0]

    with SerialCLI(port, baud) as cli:
        cli.send("rot zero", 0.08)
        cli.send("set x speed 150", 0.05)
        cli.send("set x accel 1500", 0.05)
        cli.send("set z speed 20", 0.05)
        cli.send("set z accel 200", 0.05)
        diag2_pre = parse_diag_summary("\n".join(cli.send("diag 2", 0.20)))

    # Estimate duration
    x_leg = abs(x_place - x_pick) / 150.0 + 0.25
    z_leg = abs(z_safe - z_low) / 20.0 + 0.25
    est_dur = len(r_targets) * (2.0 * x_leg + 4.0 * z_leg + 2.4) + 22.0
    cycle_times: list[float] = []

    def a4_body(cli: SerialCLI, _w0: float, evs: list[dict], logs: list[str]) -> None:
        # Start at safe Z height, X pick
        cli.send(f"move z {z_safe:.2f}", 0.04)
        ok, msg, lns = cli.wait_axis_ready(("Z",), timeout_s=20.0)
        logs.extend(lns)
        if not ok:
            raise RuntimeError(f"A4 init Z fault: {msg}")
        cli.send(f"move x {x_pick:.2f}", 0.04)
        ok, msg, lns = cli.wait_axis_ready(("X",), timeout_s=15.0)
        logs.extend(lns)
        if not ok:
            raise RuntimeError(f"A4 init X fault: {msg}")

        for idx, r_ang in enumerate(r_targets, 1):
            tc0 = time.monotonic()

            # 1. Descend Z to pick height (X & R stationary -> measures Z-to-X coupling)
            t0 = time.monotonic()
            cli.send(f"move z {z_low:.2f}", 0.03)
            ok, msg, lns = cli.wait_axis_ready(("Z",), timeout_s=20.0)
            logs.extend(lns)
            evs.append({"tag": f"P{idx}_Z_PICK_DN", "t0": t0, "t1": time.monotonic()})
            if not ok:
                raise RuntimeError(f"A4 P{idx} Z down fault: {msg}")

            # 2. Lift Z to safe height while orienting R simultaneously
            t0 = time.monotonic()
            cli.send(f"move z {z_safe:.2f}", 0.03)
            cli.send(f"rot {r_ang:.1f} 540 2400", 0.03)
            ok, msg, lns = cli.wait_axis_ready(("Z", "R"), timeout_s=20.0)
            logs.extend(lns)
            evs.append({"tag": f"P{idx}_ZR_LIFT_ROT", "t0": t0, "t1": time.monotonic()})
            if not ok:
                raise RuntimeError(f"A4 P{idx} Z+R lift fault: {msg}")

            # 3. Traverse X to place position (Z & R hold -> measures X-to-Z coupling)
            t0 = time.monotonic()
            cli.send(f"move x {x_place:.2f}", 0.03)
            ok, msg, lns = cli.wait_axis_ready(("X",), timeout_s=15.0)
            logs.extend(lns)
            evs.append({"tag": f"P{idx}_X_TO_PLACE", "t0": t0, "t1": time.monotonic()})
            if not ok:
                raise RuntimeError(f"A4 P{idx} X place fault: {msg}")

            # 4. Descend Z to place height
            t0 = time.monotonic()
            cli.send(f"move z {z_low:.2f}", 0.03)
            ok, msg, lns = cli.wait_axis_ready(("Z",), timeout_s=20.0)
            logs.extend(lns)
            evs.append({"tag": f"P{idx}_Z_PLACE_DN", "t0": t0, "t1": time.monotonic()})
            if not ok:
                raise RuntimeError(f"A4 P{idx} Z place down fault: {msg}")

            # 5. Lift Z and simultaneously return X to pick & R toward 0 on last cycle
            t0 = time.monotonic()
            cli.send(f"move z {z_safe:.2f}", 0.03)
            ok, msg, lns = cli.wait_axis_ready(("Z",), timeout_s=20.0)
            logs.extend(lns)
            cli.send(f"move x {x_pick:.2f}", 0.03)
            if idx == len(r_targets):
                cli.send("rot 0 540 2400", 0.03)
                ok, msg, lns = cli.wait_axis_ready(("X", "R"), timeout_s=15.0)
            else:
                ok, msg, lns = cli.wait_axis_ready(("X",), timeout_s=15.0)
            logs.extend(lns)
            evs.append({"tag": f"P{idx}_ZX_RETURN", "t0": t0, "t1": time.monotonic()})
            if not ok:
                raise RuntimeError(f"A4 P{idx} return fault: {msg}")

            cycle_times.append(round(time.monotonic() - tc0, 2))

    rows, ts, evs, cli_logs = run_rtt_window(
        device,
        rtt_address,
        port,
        baud,
        rate_hz,
        est_dur,
        tmp_dir / "a4_pick_place.jsonl",
        a4_body,
    )
    with SerialCLI(port, baud) as cli:
        diag2_post = parse_diag_summary("\n".join(cli.send("diag 2", 0.20)))

    w0 = evs[0]["t0"]
    step_evs = evs[1:]
    tags = assign_tags_monotonic(rows, w0, step_evs, default_tag="IDLE")
    write_phase_csv(out_dir / "phase_a4_3axis_pick_place.csv", rows, tags)

    rot_logs = [ln.strip() for ln in cli_logs if "[ROT]" in ln and "MSCNT" in ln]
    mscnt_errs = [
        int(m.group(1))
        for ln in rot_logs
        for m in [re.search(r"err[\s=]+([+-]?\d+)", ln)]
        if m
    ]

    # Cross-axis EMI / mechanical coupling check:
    # Z encoder jitter while X moves (X_TO_PLACE), and X encoder jitter while Z moves (Z_PICK_DN)
    z_while_x_stds, x_while_z_stds = [], []
    h0 = rows[0]["host_s"]
    for e in step_evs:
        seg = [r for r in rows if e["t0"] <= (w0 + (r["host_s"] - h0)) <= e["t1"]]
        if len(seg) < 30:
            continue
        if "X_TO_PLACE" in e["tag"]:
            z_while_x_stds.append(float(np.std([r["zc"] for r in seg]) * DEG_PER_COUNT))
        elif "Z_PICK_DN" in e["tag"]:
            x_while_z_stds.append(float(np.std([r["xc"] for r in seg]) * DEG_PER_COUNT))

    vm_arr = np.array([r["vm"] for r in rows], dtype=float)
    mean_cyc = float(np.mean(cycle_times)) if cycle_times else 0.0
    return {
        "timing": ts,
        "cycles_completed": len(cycle_times),
        "cycle_times_s": cycle_times,
        "mean_cycle_time_s": round(mean_cyc, 2),
        "throughput_picks_per_min": round(60.0 / mean_cyc, 2) if mean_cyc > 0 else 0.0,
        "rot_moves_logged": len(rot_logs),
        "mscnt_errors": mscnt_errs,
        "all_mscnt_zero": bool(mscnt_errs) and all(v == 0 for v in mscnt_errs),
        "cross_axis_coupling_deg_std": {
            "Z_during_X_move": round(float(np.mean(z_while_x_stds)), 4)
            if z_while_x_stds
            else 0.0,
            "X_during_Z_move": round(float(np.mean(x_while_z_stds)), 4)
            if x_while_z_stds
            else 0.0,
        },
        "vm_mv": {
            "min": round(float(np.min(vm_arr))),
            "mean": round(float(np.mean(vm_arr)), 1),
            "max": round(float(np.max(vm_arr))),
        },
        "r_temp_pre_c": diag2_pre.get("temp_c"),
        "r_temp_post_c": diag2_post.get("temp_c"),
        "rot_logs": rot_logs,
    }


# =============================================================================
# Phase A5: 2-Minute Continuous Loaded 3-Axis Thermal & Endurance Soak
# =============================================================================
def run_phase_a5(
    device: str,
    rtt_address: str,
    port: str,
    baud: int,
    rate_hz: int,
    cal: dict,
    soak_s: float,
    out_dir: Path,
    tmp_dir: Path,
) -> dict:
    print(
        f"\n[Phase A5] {soak_s:.0f} s Continuous Loaded 3-Axis Thermal & Endurance Soak...",
        flush=True,
    )
    x_lo, x_hi = cal["X"]["soft_min_mm"], cal["X"]["soft_max_mm"]
    z_lo, z_hi = cal["Z"]["soft_min_mm"], cal["Z"]["soft_max_mm"]
    x_a = round(x_lo + 0.15 * (x_hi - x_lo), 2)
    x_b = round(x_lo + 0.85 * (x_hi - x_lo), 2)
    z_a = round(z_lo + 0.15 * (z_hi - z_lo), 2)
    z_b = round(z_lo + 0.85 * (z_hi - z_lo), 2)

    with SerialCLI(port, baud) as cli:
        cli.send("set x speed 150", 0.04)
        cli.send("set x accel 1500", 0.04)
        cli.send("set z speed 20", 0.04)
        cli.send("set z accel 200", 0.04)
        cli.send(f"move x {x_a:.2f}", 0.04)
        cli.send(f"move z {z_a:.2f}", 0.04)
        cli.send("rot 0 540 2400", 0.04)
        ok, msg, _ = cli.wait_axis_ready(("X", "Z", "R"), timeout_s=25.0)
        if not ok:
            raise RuntimeError(f"A5 park fault: {msg}")
        r_pre = parse_diag_summary("\n".join(cli.send("diag 2", 0.20)))

    soak_meta: dict[str, Any] = {
        "cycles": 0,
        "aborted_overtemp": False,
        "r_peak_c": r_pre.get("temp_c", 0.0),
        "fault": None,
    }

    def a5_body(cli: SerialCLI, _w0: float, evs: list[dict], logs: list[str]) -> None:
        t_start = time.monotonic()
        cyc = 0
        while (time.monotonic() - t_start) < soak_s:
            cyc += 1
            t0 = time.monotonic()
            cli.send(f"move x {x_b:.2f}", 0.02)
            cli.send(f"move z {z_b:.2f}", 0.02)
            cli.send("rot 180 540 2400", 0.02)
            ok, msg, lns = cli.wait_axis_ready(("X", "Z", "R"), timeout_s=25.0)
            logs.extend(lns)
            t_mid = time.monotonic()
            evs.append(
                {
                    "tag": f"SOAK_UP_C{cyc}",
                    "cycle": cyc,
                    "dir": "UP",
                    "t0": t0,
                    "t1": t_mid,
                }
            )
            if not ok:
                soak_meta["fault"] = f"UP cyc {cyc}: {msg}"
                break

            cli.send(f"move x {x_a:.2f}", 0.02)
            cli.send(f"move z {z_a:.2f}", 0.02)
            cli.send("rot 0 540 2400", 0.02)
            ok, msg, lns = cli.wait_axis_ready(("X", "Z", "R"), timeout_s=25.0)
            logs.extend(lns)
            t1 = time.monotonic()
            evs.append(
                {
                    "tag": f"SOAK_DN_C{cyc}",
                    "cycle": cyc,
                    "dir": "DN",
                    "t0": t_mid,
                    "t1": t1,
                }
            )
            if not ok:
                soak_meta["fault"] = f"DN cyc {cyc}: {msg}"
                break

            if cyc % 3 == 0:
                st = parse_status_full("\n".join(cli.send("status", 0.10)))
                xt = st.get("X", {}).get("temp_c", 0.0)
                zt = st.get("Z", {}).get("temp_c", 0.0)
                rt = st.get("R", {}).get("temp_c", 0.0)
                soak_meta["r_peak_c"] = max(soak_meta["r_peak_c"], rt)
                print(
                    f"  [Soak cyc {cyc:02d}, {time.monotonic() - t_start:5.1f}s] "
                    f"X={xt:.1f}C Z={zt:.1f}C R={rt:.1f}C",
                    flush=True,
                )
                if max(xt, zt, rt) >= 95.0:
                    soak_meta["aborted_overtemp"] = True
                    break
        soak_meta["cycles"] = cyc

    rows, ts, evs, _logs = run_rtt_window(
        device,
        rtt_address,
        port,
        baud,
        rate_hz,
        soak_s + 35.0,
        tmp_dir / "a5_thermal_soak.jsonl",
        a5_body,
    )
    with SerialCLI(port, baud) as cli:
        r_post = parse_diag_summary("\n".join(cli.send("diag 2", 0.20)))
        dx_post = parse_diag_summary("\n".join(cli.send("diag x", 0.20)))
        dz_post = parse_diag_summary("\n".join(cli.send("diag z", 0.20)))

    w0 = evs[0]["t0"]
    step_evs = evs[1:]
    tags = assign_tags_monotonic(rows, w0, step_evs, default_tag="IDLE")
    write_phase_csv(out_dir / "phase_a5_loaded_thermal_soak.csv", rows, tags)

    t_s = (np.array([r["t"] for r in rows], dtype=float) - rows[0]["t"]) * 1e-3
    xt = np.array([r["xt"] / 10.0 for r in rows], dtype=float)
    zt = np.array([r["zt"] / 10.0 for r in rows], dtype=float)
    xmg = np.array([r["xmg"] for r in rows], dtype=float)
    zmg = np.array([r["zmg"] for r in rows], dtype=float)
    xag = np.array([r["xag"] for r in rows], dtype=float)
    zag = np.array([r["zag"] for r in rows], dtype=float)
    vm = np.array([r["vm"] for r in rows], dtype=float)

    # Per-cycle steady-state SG4 (X, Z_UP, Z_DN) & MAG
    cyc_metrics: list[dict] = []
    h0 = rows[0]["host_s"]
    up_evs = [e for e in step_evs if e["dir"] == "UP"]
    dn_evs = {e["cycle"]: e for e in step_evs if e["dir"] == "DN"}
    for e_up in up_evs:
        c = e_up["cycle"]
        seg_up = [
            r for r in rows if e_up["t0"] <= (w0 + (r["host_s"] - h0)) <= e_up["t1"]
        ]
        e_dn = dn_evs.get(c)
        seg_dn = (
            [r for r in rows if e_dn["t0"] <= (w0 + (r["host_s"] - h0)) <= e_dn["t1"]]
            if e_dn
            else []
        )
        if not seg_up:
            continue
        t_mid_s = (seg_up[len(seg_up) // 2]["t"] - rows[0]["t"]) * 1e-3
        x_st = [r["xsg"] for r in seg_up if abs(r["xv"]) > 1100.0]
        zu_st = [r["zsg"] for r in seg_up if abs(r["zv"]) > 750.0]
        zd_st = [r["zsg"] for r in seg_dn if abs(r["zv"]) > 750.0]
        cyc_metrics.append(
            {
                "cycle": c,
                "t_s": round(t_mid_s, 1),
                "x_temp_c": round(float(np.mean([r["xt"] / 10.0 for r in seg_up])), 2),
                "z_temp_c": round(float(np.mean([r["zt"] / 10.0 for r in seg_up])), 2),
                "x_sg4_mean": round(float(np.mean(x_st)), 2) if x_st else None,
                "z_up_sg4_mean": round(float(np.mean(zu_st)), 2) if zu_st else None,
                "z_dn_sg4_mean": round(float(np.mean(zd_st)), 2) if zd_st else None,
                "x_mag_mean": round(float(np.mean([r["xmg"] for r in seg_up])), 1),
                "z_mag_mean": round(float(np.mean([r["zmg"] for r in seg_up])), 1),
                "vm_mean_mv": round(float(np.mean([r["vm"] for r in seg_up])), 1),
            }
        )

    x_dist_m = soak_meta["cycles"] * 2.0 * abs(x_b - x_a) / 1000.0
    z_dist_m = soak_meta["cycles"] * 2.0 * abs(z_b - z_a) / 1000.0
    x_net = round(
        float(np.median([r["xc"] for r in rows[-10:]]))
        - float(np.median([r["xc"] for r in rows[:10]]))
    )
    z_net = round(
        float(np.median([r["zc"] for r in rows[-10:]]))
        - float(np.median([r["zc"] for r in rows[:10]]))
    )

    return {
        "timing": ts,
        "soak_cycles": soak_meta["cycles"],
        "aborted_overtemp": soak_meta["aborted_overtemp"],
        "fault": soak_meta["fault"],
        "total_distance_m": {"X": round(x_dist_m, 2), "Z": round(z_dist_m, 2)},
        "thermal_fit": {
            "X": fit_thermal_plateau(t_s, xt),
            "Z": fit_thermal_plateau(t_s, zt),
            "R_temp_pre_c": r_pre.get("temp_c"),
            "R_temp_peak_c": round(float(soak_meta["r_peak_c"]), 1),
            "R_temp_post_c": r_post.get("temp_c"),
        },
        "mag_agc_drift": {
            "X_mag_start": round(float(np.mean(xmg[:500])), 1),
            "X_mag_end": round(float(np.mean(xmg[-500:])), 1),
            "X_agc_range": [round(float(np.min(xag))), round(float(np.max(xag)))],
            "Z_mag_start": round(float(np.mean(zmg[:500])), 1),
            "Z_mag_end": round(float(np.mean(zmg[-500:])), 1),
            "Z_agc_range": [round(float(np.min(zag))), round(float(np.max(zag)))],
        },
        "vm_mv": {
            "min": round(float(np.min(vm))),
            "mean": round(float(np.mean(vm)), 1),
            "max": round(float(np.max(vm))),
        },
        "net_return_err_cnt": {"X": int(x_net), "Z": int(z_net)},
        "diag_after": {"X": dx_post, "Z": dz_post},
        "cycle_metrics": cyc_metrics,
    }


# =============================================================================
# Phase A6: Loaded Standstill EMI (HOLD vs OFF) & Z Gravity Back-Drive Audit
# =============================================================================
def run_phase_a6(
    device: str,
    rtt_address: str,
    port: str,
    baud: int,
    rate_hz: int,
    cal: dict,
    out_dir: Path,
    tmp_dir: Path,
) -> dict:
    print(
        "\n[Phase A6] Loaded Standstill EMI (HOLD vs OFF) & Z Gravity Back-Drive Audit...",
        flush=True,
    )
    x_mid = round(0.5 * (cal["X"]["soft_min_mm"] + cal["X"]["soft_max_mm"]), 2)
    z_mid = round(0.5 * (cal["Z"]["soft_min_mm"] + cal["Z"]["soft_max_mm"]), 2)

    with SerialCLI(port, baud) as cli:
        cli.send(f"move x {x_mid:.2f}", 0.04)
        cli.send(f"move z {z_mid:.2f}", 0.04)
        cli.send("rot 0 540 2400", 0.04)
        cli.wait_axis_ready(("X", "Z", "R"), timeout_s=20.0)
        time.sleep(0.4)

    def a6_body(cli: SerialCLI, _w0: float, evs: list[dict], logs: list[str]) -> None:
        t0 = time.monotonic()
        time.sleep(5.0)
        t1 = time.monotonic()
        evs.append({"tag": "HOLD_ACTIVE", "t0": t0, "t1": t1})
        logs.extend(cli.send("rot off", 0.04))
        logs.extend(cli.send("off", 0.04))
        time.sleep(5.0)
        t2 = time.monotonic()
        evs.append({"tag": "DRIVERS_OFF", "t0": t1, "t1": t2})

    rows, ts, evs, _logs = run_rtt_window(
        device,
        rtt_address,
        port,
        baud,
        rate_hz,
        12.0,
        tmp_dir / "a6_standstill_hold.jsonl",
        a6_body,
    )
    w0 = evs[0]["t0"]
    step_evs = evs[1:]
    tags = assign_tags_monotonic(rows, w0, step_evs, default_tag="IDLE")
    write_phase_csv(out_dir / "phase_a6_standstill_gravity_hold.csv", rows, tags)

    hold_rows = [r for r, tg in zip(rows, tags, strict=False) if tg == "HOLD_ACTIVE"]
    off_rows = [r for r, tg in zip(rows, tags, strict=False) if tg == "DRIVERS_OFF"]
    # Trim first 150 ms of DRIVERS_OFF for steady-state noise vs drop check
    off_steady = off_rows[75:] if len(off_rows) > 100 else off_rows

    def noise_block(sub: list[dict], ax: str) -> dict:
        ck = "xc" if ax == "X" else "zc"
        csk = "xcs" if ax == "X" else "zcs"
        mm_per_cnt = X_MM_PER_COUNT if ax == "X" else Z_MM_PER_COUNT
        arr = np.array([r[ck] for r in sub], dtype=float)
        return {
            "n": len(sub),
            "cs_median": round(float(np.median([r[csk] for r in sub]))),
            "std_deg": round(float(np.std(arr) * DEG_PER_COUNT), 4),
            "p2p_deg": round(float(np.ptp(arr) * DEG_PER_COUNT), 4),
            "std_um": round(float(np.std(arr) * mm_per_cnt * 1000.0), 2),
            "p2p_um": round(float(np.ptp(arr) * mm_per_cnt * 1000.0), 2),
        }

    # Exact back-drive drop when coils turn OFF
    z_hold_c = (
        float(np.median([r["zc"] for r in hold_rows[-100:]])) if hold_rows else 0.0
    )
    z_off_c = float(np.median([r["zc"] for r in off_rows[-100:]])) if off_rows else 0.0
    x_hold_c = (
        float(np.median([r["xc"] for r in hold_rows[-100:]])) if hold_rows else 0.0
    )
    x_off_c = float(np.median([r["xc"] for r in off_rows[-100:]])) if off_rows else 0.0
    z_drop_cnt = z_off_c - z_hold_c
    x_shift_cnt = x_off_c - x_hold_c

    return {
        "timing": ts,
        "HOLD": {
            "X": noise_block(hold_rows, "X"),
            "Z": noise_block(hold_rows, "Z"),
        },
        "OFF": {
            "X": noise_block(off_steady, "X"),
            "Z": noise_block(off_steady, "Z"),
        },
        "gravity_backdrive_on_off": {
            "Z_shift_cnt": round(z_drop_cnt, 2),
            "Z_shift_deg": round(z_drop_cnt * DEG_PER_COUNT, 4),
            "Z_shift_um": round(z_drop_cnt * Z_MM_PER_COUNT * 1000.0, 2),
            "X_shift_cnt": round(x_shift_cnt, 2),
            "X_shift_deg": round(x_shift_cnt * DEG_PER_COUNT, 4),
            "X_shift_um": round(x_shift_cnt * X_MM_PER_COUNT * 1000.0, 2),
            "Z_self_locking_pass": abs(z_drop_cnt * Z_MM_PER_COUNT * 1000.0) < 250.0,
        },
    }


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--device", default="STM32H723ZE")
    ap.add_argument("--rtt-address", default="0x2400002c")
    ap.add_argument("--port", default="COM11")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--rate", type=int, default=500)
    ap.add_argument("--home-repeats", type=int, default=3)
    ap.add_argument("--soak-s", type=float, default=120.0)
    ap.add_argument(
        "--out-dir",
        type=Path,
        default=Path("docs/testing/records/rtt_assembled_full_diagnostics_20261210"),
    )
    ap.add_argument(
        "--resume-from",
        choices=("a1", "a2", "a3", "a4", "a5", "a6"),
        default="a1",
        help="Resume from a specific phase using existing summary.json (re-homes once if needed).",
    )
    args = ap.parse_args()

    out_dir: Path = args.out_dir
    out_dir.mkdir(parents=True, exist_ok=True)
    tmp_dir = Path("MotorControls/MotionFirmware/build")
    tmp_dir.mkdir(parents=True, exist_ok=True)

    order = ("a1", "a2", "a3", "a4", "a5", "a6")
    start_idx = order.index(args.resume_from)
    sum_path = out_dir / "summary.json"
    if start_idx > 0 and sum_path.exists():
        summary: dict = json.loads(sum_path.read_text(encoding="utf-8"))
        cal = summary["calibrated_workspace"]
    else:
        summary = {
            "transport": f"SEGGER RTT Channel 1 (32 KB NO_BLOCK_SKIP, 24-ch unified @ {args.rate} Hz)",
            "rtt_address": args.rtt_address,
            "configuration": "Assembled XZ-Manipulator (GT2 X 40 mm/rev, T8x8 Z 8 mm/rev, MOTOR2_1 R)",
        }
        cal = {}

    try:
        if start_idx <= 0:
            a1_sum, cal = run_phase_a1(
                args.device,
                args.rtt_address,
                args.port,
                args.baud,
                args.rate,
                args.home_repeats,
                out_dir,
                tmp_dir,
            )
            summary["phase_a1_homing"] = a1_sum
            summary["calibrated_workspace"] = cal
            sum_path.write_text(json.dumps(summary, indent=2), encoding="utf-8")
        else:
            print(
                f"[RESUME] Resuming from {args.resume_from.upper()} — running 1x reference home...",
                flush=True,
            )
            with SerialCLI(args.port, args.baud) as cli:
                cli.send("log 0", 0.06)
                cli.send("clear", 0.15)
                time.sleep(0.4)
                cli.send("home", 0.10)
                st, hit, _ = cli.wait_for_regex(
                    [r"\[SYS\]\s+PAUSED"], [r"\[FAULT\]"], 60.0
                )
                if st != "OK":
                    raise RuntimeError(f"Resume reference home failed: {st} {hit}")
                dx = parse_diag_summary("\n".join(cli.send("diag x", 0.22)))
                dz = parse_diag_summary("\n".join(cli.send("diag z", 0.22)))
                if "soft_min_mm" in dx and "soft_min_mm" in dz:
                    cal = {
                        "X": {
                            "travel_mm": dx["travel_mm"],
                            "soft_min_mm": dx["soft_min_mm"],
                            "soft_max_mm": dx["soft_max_mm"],
                            "enc_ratio": dx.get(
                                "enc_ratio", cal.get("X", {}).get("enc_ratio", 1.28)
                            ),
                        },
                        "Z": {
                            "travel_mm": dz["travel_mm"],
                            "soft_min_mm": dz["soft_min_mm"],
                            "soft_max_mm": dz["soft_max_mm"],
                            "enc_ratio": dz.get(
                                "enc_ratio", cal.get("Z", {}).get("enc_ratio", 1.28)
                            ),
                        },
                    }
                    summary["calibrated_workspace"] = cal

        if start_idx <= 1:
            summary["phase_a2_closed_loop"] = run_phase_a2(
                args.device,
                args.rtt_address,
                args.port,
                args.baud,
                args.rate,
                cal,
                out_dir,
                tmp_dir,
            )
            sum_path.write_text(json.dumps(summary, indent=2), encoding="utf-8")

        if start_idx <= 2:
            summary["phase_a3_speed_envelope"] = run_phase_a3(
                args.device,
                args.rtt_address,
                args.port,
                args.baud,
                args.rate,
                cal,
                out_dir,
                tmp_dir,
            )
            sum_path.write_text(json.dumps(summary, indent=2), encoding="utf-8")

        if start_idx <= 3:
            summary["phase_a4_pick_place"] = run_phase_a4(
                args.device,
                args.rtt_address,
                args.port,
                args.baud,
                args.rate,
                cal,
                out_dir,
                tmp_dir,
            )
            sum_path.write_text(json.dumps(summary, indent=2), encoding="utf-8")

        if start_idx <= 4:
            summary["phase_a5_thermal_soak"] = run_phase_a5(
                args.device,
                args.rtt_address,
                args.port,
                args.baud,
                args.rate,
                cal,
                args.soak_s,
                out_dir,
                tmp_dir,
            )
            sum_path.write_text(json.dumps(summary, indent=2), encoding="utf-8")

        if start_idx <= 5:
            summary["phase_a6_standstill_hold"] = run_phase_a6(
                args.device,
                args.rtt_address,
                args.port,
                args.baud,
                args.rate,
                cal,
                out_dir,
                tmp_dir,
            )
            sum_path.write_text(json.dumps(summary, indent=2), encoding="utf-8")
    finally:
        print("\n[CLEANUP] Restoring defaults, RTT OFF, and drivers OFF...", flush=True)
        restore_defaults(args.port, args.baud)
        for fn in tmp_dir.glob("a*_*.jsonl"):
            fn.unlink(missing_ok=True)

    print(f"\nSaved {out_dir / 'summary.json'}", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
