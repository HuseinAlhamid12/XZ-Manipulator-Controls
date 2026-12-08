#!/usr/bin/env python3
"""Capture a high-rate continuous dual-axis velocity sweep over SEGGER RTT Channel 1.

Transport split (per AGENTS.md Directive #4 & docs/testing/test_methodology.md):
  - SEGGER RTT Channel 1 (`rtt-bridge jlink --channel 1`): 500-1000 Hz continuous
    unified 24-channel full-machine telemetry stream (`t, xr, xu, xc, xv, xp, xsg,
    xcs, xmg, xag, zr, zu, zc, zv, zp, zsg, zcs, zmg, zag, rp, rsg, vm, xt, zt`),
    zero drops.
  - UART (`COM11`, 115200 baud): low-rate CLI control commands ONLY (`set`, `jog`, `rtt`, `off`).

Always restores default axis parameters and turns motor drivers OFF in a `finally:` block.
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

import serial

# Mechanical scaling from MotorControls/MotionFirmware/Apps/stallguard_cli/Src/app_config.c
USTEPS_PER_REV = 3200.0
X_MM_PER_REV = 40.0
Z_MM_PER_REV = 8.0
DEG_PER_COUNT = 360.0 / 4096.0
DEG_PER_USTEP = 360.0 / USTEPS_PER_REV

# Rotational acceleration matched across both axes: 9000 deg/s^2 (25 rev/s^2)
# -> X = 25 * 40 = 1000 mm/s^2, Z = 25 * 8 = 200 mm/s^2 (0.10 s ramp to 900 deg/s)
# Note: unhomed `jog` uses `hspeed` & `haccel` in axis_ctrl_jog_mm().
X_HACCEL_MM_S2 = 1000.0
Z_HACCEL_MM_S2 = 200.0

# Symmetric -900..+900 deg/s staircase (total net displacement = 0 rev on both axes)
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


def send_cmd(ser: serial.Serial, cmd: str, wait_s: float = 0.08) -> str:
    ser.write((cmd + "\r\n").encode("ascii"))
    ser.flush()
    time.sleep(wait_s)
    n = ser.in_waiting
    return ser.read(n).decode("utf-8", errors="replace") if n else ""


def _fit_axis_sign(rows: list[dict], pos_key: str, vel_key: str) -> float:
    """Detect whether +stepgen microsteps correspond to +encoder velocity (+1 or -1)."""
    dots: list[float] = []
    for i in range(1, len(rows)):
        dt_s = (rows[i]["t_ms"] - rows[i - 1]["t_ms"]) * 1e-3
        if dt_s <= 0.0 or dt_s > 0.02:
            continue
        dp_dps = (rows[i][pos_key] - rows[i - 1][pos_key]) * DEG_PER_USTEP / dt_s
        if abs(dp_dps) > 120.0:
            dots.append(dp_dps * rows[i][vel_key])
    if not dots:
        return 1.0
    return 1.0 if statistics.median(dots) >= 0.0 else -1.0


def analyze_and_export(
    jsonl_path: Path,
    csv_out: Path,
    summary_out: Path,
    step_events: list[dict],
    fw_sent: int,
    fw_drop: int,
    rtt_address: str = "0x24000028",
    requested_hz: int = 500,
) -> dict:
    raw_rows = [
        json.loads(line)
        for line in jsonl_path.read_text(encoding="utf-8").splitlines()
        if line.strip()
    ]
    rows = [r for r in raw_rows if r.get("type") == "sample" and "t_ms" in r]
    if len(rows) < 20:
        raise RuntimeError(
            f"Too few RTT samples captured ({len(rows)}) in {jsonl_path}"
        )

    # Discard any stale samples drained from the RTT ring buffer prior to `rtt 1` reset
    reset_idx = 0
    for i in range(1, len(rows)):
        if rows[i]["t_ms"] < rows[i - 1]["t_ms"]:
            reset_idx = i
    if reset_idx > 0:
        rows = rows[reset_idx:]

    t0_ms = rows[0]["t_ms"]
    dts_ms = [rows[i]["t_ms"] - rows[i - 1]["t_ms"] for i in range(1, len(rows))]
    valid_dts = [d for d in dts_ms if d > 0.0]
    med_dt_ms = statistics.median(valid_dts) if valid_dts else (1000.0 / requested_hz)
    dur_s = (rows[-1]["t_ms"] - t0_ms) * 1e-3
    eff_hz = (len(rows) - 1) / dur_s if dur_s > 0 else 0.0

    # Determine mechanical sign relationship between stepgen microsteps and encoder velocity
    x_sign = _fit_axis_sign(rows, "xp", "xv")
    z_sign = _fit_axis_sign(rows, "zp", "zv")

    # Compute exact hardware commanded velocity (from stepgen xp/zp) using a central
    # difference (~8 ms window) so quantization at 180 deg/s is smooth without lag.
    n = len(rows)
    x_cmd_dps = [0.0] * n
    z_cmd_dps = [0.0] * n
    half_w = max(2, round(4.0 / max(med_dt_ms, 0.5)))
    for i in range(n):
        i0 = max(0, i - half_w)
        i1 = min(n - 1, i + half_w)
        dt_s = (rows[i1]["t_ms"] - rows[i0]["t_ms"]) * 1e-3
        if dt_s > 0.0:
            x_cmd_dps[i] = (
                x_sign * (rows[i1]["xp"] - rows[i0]["xp"]) * DEG_PER_USTEP / dt_s
            )
            z_cmd_dps[i] = (
                z_sign * (rows[i1]["zp"] - rows[i0]["zp"]) * DEG_PER_USTEP / dt_s
            )

    # Map each RTT sample to its sweep step label via recorded host_s windows
    wall_offset = step_events[0]["bridge_start_wall"] if step_events else 0.0

    def step_label_for(host_s: float) -> float:
        wall = wall_offset + host_s
        for ev in step_events:
            if ev["t_start_wall"] <= wall <= ev["t_end_wall"]:
                return ev["cmd_dps"]
        return 0.0

    has_unified = "xsg" in rows[0]

    # Write clean high-rate CSV (includes full 24-ch unified diagnostics when present)
    csv_out.parent.mkdir(parents=True, exist_ok=True)
    fieldnames = [
        "t_s",
        "t_ms",
        "host_s",
        "step_cmd_dps",
        "x_cmd_dps",
        "x_vel_dps",
        "x_raw",
        "x_uncal",
        "x_cnt",
        "x_pos_ustep",
        "z_cmd_dps",
        "z_vel_dps",
        "z_raw",
        "z_uncal",
        "z_cnt",
        "z_pos_ustep",
    ]
    if has_unified:
        fieldnames.extend(
            [
                "x_sg4",
                "x_cs",
                "x_mag",
                "x_agc",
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
        )

    with csv_out.open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=fieldnames)
        w.writeheader()
        for i, r in enumerate(rows):
            t_rel_s = (r["t_ms"] - t0_ms) * 1e-3
            out_row: dict[str, object] = {
                "t_s": f"{t_rel_s:.6f}",
                "t_ms": f"{r['t_ms']:.2f}",
                "host_s": f"{r['host_s']:.6f}",
                "step_cmd_dps": f"{step_label_for(r['host_s']):.1f}",
                "x_cmd_dps": f"{x_cmd_dps[i]:.3f}",
                "x_vel_dps": f"{r['xv']:.2f}",
                "x_raw": round(r["xr"]),
                "x_uncal": round(r["xu"]),
                "x_cnt": round(r["xc"]),
                "x_pos_ustep": round(r["xp"]),
                "z_cmd_dps": f"{z_cmd_dps[i]:.3f}",
                "z_vel_dps": f"{r['zv']:.2f}",
                "z_raw": round(r["zr"]),
                "z_uncal": round(r["zu"]),
                "z_cnt": round(r["zc"]),
                "z_pos_ustep": round(r["zp"]),
            }
            if has_unified:
                out_row.update(
                    {
                        "x_sg4": round(r.get("xsg", 0)),
                        "x_cs": round(r.get("xcs", 0)),
                        "x_mag": round(r.get("xmg", 0)),
                        "x_agc": round(r.get("xag", 0)),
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
            w.writerow(out_row)

    # Steady-state plateau analysis per axis & speed step
    trim_start = max(10, round(150.0 / max(med_dt_ms, 0.5)))
    trim_end = max(5, round(50.0 / max(med_dt_ms, 0.5)))
    per_axis: dict[str, dict[str, dict]] = {"X": {}, "Z": {}}
    for ax, vel_key, cmd_arr, cnt_key, pos_key, sign in (
        ("X", "xv", x_cmd_dps, "xc", "xp", x_sign),
        ("Z", "zv", z_cmd_dps, "zc", "zp", z_sign),
    ):
        for ev in step_events:
            target = ev["cmd_dps"]
            target_signed = target * sign
            win_idx = [
                i
                for i, r in enumerate(rows)
                if ev["t_start_wall"] <= (wall_offset + r["host_s"]) <= ev["t_end_wall"]
            ]
            if abs(target) < 1e-3:
                steady_idx = [
                    i
                    for i in win_idx
                    if abs(cmd_arr[i]) < 5.0
                    and (wall_offset + rows[i]["host_s"]) >= ev["t_start_wall"] + 0.15
                    and (wall_offset + rows[i]["host_s"]) <= ev["t_end_wall"] - 0.15
                ]
            else:
                cruise_idx = [
                    i
                    for i in win_idx
                    if abs(cmd_arr[i] - target_signed)
                    < max(25.0, 0.05 * abs(target_signed))
                ]
                steady_idx = (
                    cruise_idx[trim_start:-trim_end]
                    if len(cruise_idx) > (trim_start + trim_end + 20)
                    else cruise_idx
                )

            vels = [rows[i][vel_key] for i in steady_idx]
            if vels:
                mean_v = statistics.fmean(vels)
                std_v = statistics.pstdev(vels) if len(vels) > 1 else 0.0
                err_v = mean_v - target_signed
                err_pct = (
                    (100.0 * err_v / abs(target_signed))
                    if abs(target_signed) > 1e-3
                    else 0.0
                )
                revs_covered = (
                    abs(rows[steady_idx[-1]][cnt_key] - rows[steady_idx[0]][cnt_key])
                    / 4096.0
                )
                p0_deg = sign * rows[steady_idx[0]][pos_key] * DEG_PER_USTEP
                e0_deg = rows[steady_idx[0]][cnt_key] * DEG_PER_COUNT
                pos_errs = [
                    (rows[i][cnt_key] * DEG_PER_COUNT - e0_deg)
                    - (sign * rows[i][pos_key] * DEG_PER_USTEP - p0_deg)
                    for i in steady_idx
                ]
                pos_err_std = statistics.pstdev(pos_errs) if len(pos_errs) > 1 else 0.0
                pos_err_p2p = max(pos_errs) - min(pos_errs)
            else:
                mean_v = std_v = err_v = err_pct = revs_covered = pos_err_std = (
                    pos_err_p2p
                ) = math.nan

            key = f"{target:+.1f}"
            per_axis[ax][key] = {
                "n_steady": len(steady_idx),
                "cmd_dps": round(target_signed, 2),
                "nominal_cmd_dps": round(target, 2),
                "mean_dps": round(mean_v, 3) if not math.isnan(mean_v) else None,
                "err_dps": round(err_v, 3) if not math.isnan(err_v) else None,
                "err_pct": round(err_pct, 3) if not math.isnan(err_pct) else None,
                "std_dps": round(std_v, 3) if not math.isnan(std_v) else None,
                "revs_steady": round(revs_covered, 3)
                if not math.isnan(revs_covered)
                else None,
                "pos_err_std_deg": round(pos_err_std, 4)
                if not math.isnan(pos_err_std)
                else None,
                "pos_err_p2p_deg": round(pos_err_p2p, 4)
                if not math.isnan(pos_err_p2p)
                else None,
            }

    summary = {
        "transport": (
            "SEGGER RTT Channel 1 (rtt-bridge jlink, 32 KB NO_BLOCK_SKIP, "
            f"{'24-ch unified' if has_unified else '11-ch legacy'})"
        ),
        "rtt_address": rtt_address,
        "requested_hz": requested_hz,
        "samples_captured": len(rows),
        "stale_trimmed": reset_idx,
        "duration_s": round(dur_s, 3),
        "effective_hz": round(eff_hz, 2),
        "median_dt_ms": round(med_dt_ms, 3),
        "max_dt_ms": round(max(valid_dts), 3) if valid_dts else 0.0,
        "fw_sent": fw_sent,
        "fw_drop": fw_drop,
        "axis_sign_vs_stepgen": {"X": x_sign, "Z": z_sign},
        "accel_deg_s2": 9000.0,
        "axes": per_axis,
    }
    summary_out.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    return summary


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--port", default="COM11")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--device", default="STM32H723ZE")
    ap.add_argument("--rtt-address", default="0x24000028")
    ap.add_argument(
        "--rate", type=int, default=500, help="RTT stream rate (10..1000 Hz)"
    )
    ap.add_argument(
        "--out-dir",
        type=Path,
        default=Path("docs/testing/records/as5600_post_lut_verified_20261208"),
    )
    args = ap.parse_args()

    out_dir: Path = args.out_dir
    out_dir.mkdir(parents=True, exist_ok=True)
    jsonl_path = out_dir / "phase1d_rtt_500hz_sweep.jsonl"
    csv_path = out_dir / "phase1d_rtt_500hz_sweep.csv"
    summary_path = out_dir / "phase1d_rtt_500hz_summary.json"

    total_move_s = sum(
        (abs(revs) / (abs(dps) / 360.0) + 0.12 + 0.45) if abs(dps) > 0 else 1.25
        for dps, revs in SWEEP_STEPS
    )
    bridge_dur_s = math.ceil(total_move_s + 4.5)
    print(
        f"[RTT-{args.rate}Hz] Launching rtt-bridge (duration={bridge_dur_s}s) -> {jsonl_path}"
    )

    bridge_start_wall = time.monotonic()
    proc = subprocess.Popen(
        [
            "rtt-bridge",
            "jlink",
            "--device",
            args.device,
            "--channel",
            "1",
            "--rtt-address",
            args.rtt_address,
            "--duration",
            str(bridge_dur_s),
            "--no-rerun",
            "--jsonl",
            str(jsonl_path),
            "--summary-json",
        ],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    )

    ser = serial.Serial(args.port, args.baud, timeout=0.5)
    step_events: list[dict] = []
    fw_sent = 0
    fw_drop = 0

    try:
        # Wait for J-Link to attach & drain any stale Ch 1 bytes so drop == 0
        time.sleep(1.5)
        ser.reset_input_buffer()
        send_cmd(ser, "log 0", 0.1)
        send_cmd(ser, f"set x haccel {X_HACCEL_MM_S2:.0f}", 0.08)
        send_cmd(ser, f"set z haccel {Z_HACCEL_MM_S2:.0f}", 0.08)
        en_resp = send_cmd(ser, f"rtt 1 {args.rate}", 0.15)
        print("[CLI]", en_resp.strip())
        time.sleep(0.35)  # brief quiet lead-in

        for cmd_dps, revs in SWEEP_STEPS:
            t_start = time.monotonic()
            if abs(cmd_dps) < 1e-3:
                print("[SWEEP]   +0.0 deg/s (standstill 1.20 s)")
                time.sleep(1.20)
            else:
                rps = abs(cmd_dps) / 360.0
                sign = 1.0 if cmd_dps > 0 else -1.0
                x_v = rps * X_MM_PER_REV
                z_v = rps * Z_MM_PER_REV
                x_d = sign * revs * X_MM_PER_REV
                z_d = sign * revs * Z_MM_PER_REV
                move_s = revs / rps + 0.12  # trapezoidal ramp overhead (~0.10 s)
                print(
                    f"[SWEEP] {cmd_dps:+6.1f} deg/s ({revs:.1f} rev) | "
                    f"X: hspeed={x_v:.1f} d={x_d:+.1f} mm | Z: hspeed={z_v:.1f} d={z_d:+.1f} mm (~{move_s:.2f} s)"
                )
                send_cmd(ser, f"set x hspeed {x_v:.2f}", 0.05)
                send_cmd(ser, f"set z hspeed {z_v:.2f}", 0.05)
                # Send both jogs back-to-back so X and Z spin simultaneously!
                ser.write(f"jog x {x_d:.2f}\r\njog z {z_d:.2f}\r\n".encode("ascii"))
                ser.flush()
                time.sleep(move_s + 0.38)
                if ser.in_waiting:
                    _ = ser.read(ser.in_waiting)
            t_end = time.monotonic()
            step_events.append(
                {
                    "bridge_start_wall": bridge_start_wall,
                    "cmd_dps": cmd_dps,
                    "revs": revs,
                    "t_start_wall": t_start,
                    "t_end_wall": t_end,
                }
            )

        time.sleep(0.35)  # quiet tail
    finally:
        # Always stop RTT streaming, restore defaults, and turn motor drivers OFF!
        dis_resp = send_cmd(ser, "rtt 0", 0.2)
        print("[CLI]", dis_resp.strip())
        for tok in dis_resp.split():
            if tok.startswith("sent="):
                fw_sent = int(tok.split("=", 1)[1])
            elif tok.startswith("drop="):
                fw_drop = int(tok.split("=", 1)[1])
        send_cmd(ser, "set x hspeed 60", 0.05)
        send_cmd(ser, "set x haccel 500", 0.05)
        send_cmd(ser, "set z hspeed 12", 0.05)
        send_cmd(ser, "set z haccel 100", 0.05)
        send_cmd(ser, "log 1", 0.05)
        off_resp = send_cmd(ser, "off", 0.2)
        print("[CLI] off ->", off_resp.strip())
        ser.close()

    _stdout, stderr = proc.communicate(timeout=20)
    print("[rtt-bridge] rc=", proc.returncode)
    if stderr.strip():
        print("[rtt-bridge]", stderr.strip())
    if proc.returncode != 0:
        raise RuntimeError(f"rtt-bridge exited with {proc.returncode}")

    summary = analyze_and_export(
        jsonl_path=jsonl_path,
        csv_out=csv_path,
        summary_out=summary_path,
        step_events=step_events,
        fw_sent=fw_sent,
        fw_drop=fw_drop,
        rtt_address=args.rtt_address,
        requested_hz=args.rate,
    )
    print(f"\n=== {args.rate} Hz RTT CHANNEL 1 SWEEP SUMMARY ===")
    print(json.dumps(summary, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
