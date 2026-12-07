#!/usr/bin/env python3
"""Comprehensive AS5600 magnet-strength diagnostic & thesis comparison suite.

Captures quantitative before/after bench evidence comparing a healthy AS5600
magnet (e.g. Z-axis: MD=1, ML=0, AGC~73) against a weak magnet (e.g. X-axis:
MD=1, ML=1, AGC=128 saturated) across three firmware profiles:

  1. phase1-stallguard      (MotionFirmware_StallGuardCLI):
       - Full 360-deg rotational profile (50 stops x 7.2 deg = 1 electrical
         cycle/stop, forward + reverse) -> MAG(theta), AGC(theta), ML(theta),
         INL angle residual e(theta), harmonic decomposition, hysteresis.
       - Multi-speed bidirectional repeatability (0.25, 1.0, 2.5 rev/s x 5
         cycles + 5-rev long travel) on both X and Z.
       - Drivers ON (24 V holding PWM) vs Drivers OFF (ENN HIGH) static noise
         & coupled EMI comparison.
  2. phase2-tuner           (MotionFirmware_AS5600Tuner, 100% passive):
       - 500 Hz x 2048 uniform-cadence Slow Filter sweep (SF = 2, 4, 8, 16)
         on X and Z (directly compatible with analyze_as5600_noise.m).
       - 500 Hz x 1024 Hysteresis sweep (HYST = 0, 1, 2, 3 at SF=2).
       - 1000 Hz x 4096 broadband FFT/PSD capture (Nyquist 500 Hz).
  3. phase3-characterization (MotionFirmware_Characterization, 100% passive):
       - HELLO, I2C encoder_rate (x/z/both), TMC2240 spi_rate, static precision
         (x/z), and enc_noise qualification gate (documents bad_magnet_status
         rejection on weak axis vs pass on healthy axis).
  4. analyze                Generate 300-DPI thesis figures, summary.json, and
                            Markdown report from a capture directory.
  5. compare                Generate Before-vs-After overlay figures & delta
                            tables once the weak magnet has been fixed.

Usage (from repository root):
  uv run --with pyserial --with polars --with numpy --with scipy --with matplotlib \\
      python MotorControls/MotionFirmware/tools/as5600_magnet_study.py <subcmd> ...
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import re
import time
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

DEG_PER_COUNT = 360.0 / 4096.0
COUNTS_PER_REV = 4096.0
USTEPS_PER_REV = 3200.0
MM_PER_REV = {"x": 40.0, "z": 8.0}

# ---------------------------------------------------------------------------
# Serial helpers
# ---------------------------------------------------------------------------


def _open_serial(port: str, baud: int = 115200, timeout: float = 0.25):
    import serial

    ser = serial.Serial(port, baud, timeout=timeout, write_timeout=2.0)
    time.sleep(0.15)
    ser.reset_input_buffer()
    return ser


def _send_and_collect(
    ser,
    cmd: str,
    wait_s: float = 0.20,
    end_marker: str | None = None,
    max_s: float = 2.0,
) -> str:
    ser.reset_input_buffer()
    ser.write((cmd + "\r\n").encode("ascii"))
    ser.flush()
    t0 = time.perf_counter()
    chunks: list[str] = []
    while True:
        now = time.perf_counter()
        n = ser.in_waiting
        if n:
            chunks.append(ser.read(n).decode("utf-8", "replace"))
            text = "".join(chunks)
            if end_marker and end_marker in text:
                time.sleep(0.02)
                if ser.in_waiting:
                    chunks.append(ser.read(ser.in_waiting).decode("utf-8", "replace"))
                break
        else:
            if not end_marker and (now - t0) >= wait_s:
                break
            if (now - t0) >= max_s:
                break
            time.sleep(0.01)
    return "".join(chunks)


# ---------------------------------------------------------------------------
# stallguard_cli `diag <x|z>` parser
# ---------------------------------------------------------------------------

_RE_AS5600 = re.compile(
    r"AS5600\s+(?P<axis>[XZ]):\s+(?P<state>[^,]+),\s+last\s+(?P<last>[^,]+),\s+"
    r"raw\s+(?P<raw>\d+),\s+counts\s+(?P<counts>-?\d+),\s+"
    r"STATUS\s+0x(?P<status>[0-9A-Fa-f]+)\s*\([^)]*\),\s+"
    r"AGC\s+(?P<agc>\d+),\s+magnitude\s+(?P<mag>\d+),\s+"
    r"errors\s+(?P<errors>\d+),\s+recoveries\s+(?P<recoveries>\d+),\s+epoch\s+(?P<epoch>\d+)"
)
_RE_DRV = re.compile(r"DRV_STATUS:\s+SG\s+(?P<sg4>\d+),\s+CS_ACTUAL\s+(?P<cs>\d+)")
_RE_TEMP_VM = re.compile(r"chip\s+(?P<temp>-?[\d.]+)\s+C,\s+VM\s+(?P<vm>\d+)\s+mV")
_RE_MSCNT = re.compile(r"MSCNT\s+\(0x6A\)\s*=\s*0x(?P<mscnt>[0-9A-Fa-f]+)")
_RE_PWMSCALE = re.compile(r"PWM_SCALE\s+\(0x71\)\s*=\s*0x(?P<pwm>[0-9A-Fa-f]+)")


def parse_diag_axis(text: str, axis: str) -> dict[str, Any] | None:
    m = _RE_AS5600.search(text)
    if not m or m.group("axis").lower() != axis.lower():
        return None
    status = int(m.group("status"), 16)
    rec: dict[str, Any] = {
        "axis": axis.lower(),
        "enc_state": m.group("state").strip(),
        "enc_last": m.group("last").strip(),
        "raw": int(m.group("raw")),
        "counts": int(m.group("counts")),
        "status": status,
        "status_hex": f"0x{status:02X}",
        "md": int((status & 0x20) != 0),
        "ml": int((status & 0x10) != 0),
        "mh": int((status & 0x08) != 0),
        "agc": int(m.group("agc")),
        "mag": int(m.group("mag")),
        "errors": int(m.group("errors")),
        "recoveries": int(m.group("recoveries")),
        "epoch": int(m.group("epoch")),
    }
    md = _RE_DRV.search(text)
    rec["sg4"] = int(md.group("sg4")) if md else -1
    rec["cs_actual"] = int(md.group("cs")) if md else -1
    mt = _RE_TEMP_VM.search(text)
    rec["temp_c"] = float(mt.group("temp")) if mt else float("nan")
    rec["vm_mv"] = int(mt.group("vm")) if mt else -1
    mm = _RE_MSCNT.search(text)
    rec["mscnt"] = int(mm.group("mscnt"), 16) if mm else -1
    mp = _RE_PWMSCALE.search(text)
    rec["pwm_scale_hex"] = f"0x{int(mp.group('pwm'), 16):08X}" if mp else ""
    return rec


def query_diag(ser, axis: str, retries: int = 3) -> dict[str, Any]:
    for _ in range(retries):
        out = _send_and_collect(
            ser, f"diag {axis}", wait_s=0.08, end_marker="epoch ", max_s=0.8
        )
        # Read a tiny bit more so the rest of the epoch line arrives
        time.sleep(0.015)
        if ser.in_waiting:
            out += ser.read(ser.in_waiting).decode("utf-8", "replace")
        parsed = parse_diag_axis(out, axis)
        if parsed is not None:
            return parsed
        time.sleep(0.05)
    raise RuntimeError(f"Failed to parse `diag {axis}` output: {out!r}")


def wait_axis_idle(ser, axis: str, timeout_s: float = 15.0) -> None:
    """Poll `status` until the given axis reports IDLE and v == +0.0 mm/s."""
    pat = re.compile(rf"^\s*{axis.upper()}\s+(IDLE|HOLD)\b", re.MULTILINE)
    t0 = time.perf_counter()
    while (time.perf_counter() - t0) < timeout_s:
        out = _send_and_collect(ser, "status", wait_s=0.08, end_marker="R ", max_s=0.5)
        if pat.search(out):
            return
        time.sleep(0.04)
    raise TimeoutError(f"Axis {axis} did not return to IDLE within {timeout_s}s")


# ---------------------------------------------------------------------------
# Phase 1: stallguard_cli active motion + 360-deg profile + EMI test
# ---------------------------------------------------------------------------


def cmd_phase1_stallguard(args: argparse.Namespace) -> int:
    out_dir = Path(args.out)
    out_dir.mkdir(parents=True, exist_ok=True)
    log_lines: list[str] = []

    ser = _open_serial(args.port)
    try:
        # Silence periodic status chatter and dump initial full baseline
        _send_and_collect(ser, "log 0", wait_s=0.15)
        for init_cmd in ("status", "get", "diag"):
            resp = _send_and_collect(ser, init_cmd, wait_s=0.35, max_s=1.0)
            log_lines.append(f"=== {init_cmd} ===\n{resp}\n")
        (out_dir / "phase1_baseline_dump.log").write_text(
            "\n".join(log_lines), encoding="utf-8"
        )
        print("[Phase 1] Baseline dump saved.")

        # ------------------------------------------------------------------
        # Test 1A: Full 360-deg angular sweep (50 stops x 7.2 deg, FWD + REV)
        # 50 stops/rev = exact 4 full steps = 1 electrical cycle = 64 usteps
        # -> X: 0.800 mm/stop, Z: 0.160 mm/stop (zero rounding error)
        # ------------------------------------------------------------------
        n_stops = args.stops  # default 50 -> 7.2 deg/stop
        n_samples_stop = args.samples_per_stop  # default 5
        rot_rows: list[dict[str, Any]] = []

        for axis in ("x", "z"):
            mm_rev = MM_PER_REV[axis]
            step_mm = mm_rev / n_stops
            deg_step = 360.0 / n_stops
            # Smooth identical angular speed: 0.5 rev/s, accel 5 rev/s^2
            spd_mm_s = 0.5 * mm_rev
            acc_mm_s2 = 5.0 * mm_rev
            _send_and_collect(ser, f"set {axis} speed {spd_mm_s:.3f}", wait_s=0.1)
            _send_and_collect(ser, f"set {axis} accel {acc_mm_s2:.3f}", wait_s=0.1)

            # Engage holding torque cleanly with a tiny +1/-1 electrical cycle wiggle
            _send_and_collect(ser, f"jog {axis} {step_mm:.4f}", wait_s=0.05)
            wait_axis_idle(ser, axis)
            _send_and_collect(ser, f"jog {axis} {-step_mm:.4f}", wait_s=0.05)
            wait_axis_idle(ser, axis)
            time.sleep(0.15)

            print(
                f"[Test 1A] Axis {axis.upper()}: 360-deg sweep ({n_stops} stops x {deg_step:.2f} deg, FWD + REV)..."
            )
            # Forward: stop 0..n_stops (0 -> 360 deg), then Reverse: n_stops-1..0 (352.8 -> 0 deg)
            sequence: list[tuple[str, int, float]] = [("fwd", 0, 0.0)]
            for idx in range(1, n_stops + 1):
                sequence.append(("fwd", idx, +step_mm))
            for idx in range(n_stops - 1, -1, -1):
                sequence.append(("rev", idx, -step_mm))

            t_start = time.perf_counter()
            for direction, stop_idx, delta_mm in sequence:
                if delta_mm != 0.0:
                    _send_and_collect(ser, f"jog {axis} {delta_mm:.4f}", wait_s=0.04)
                    wait_axis_idle(ser, axis)
                    time.sleep(0.11)  # >= 2x APP_HEALTH_PERIOD_MS (50 ms)
                cmd_deg = stop_idx * deg_step
                for s_idx in range(n_samples_stop):
                    d = query_diag(ser, axis)
                    d["t_s"] = round(time.perf_counter() - t_start, 4)
                    d["direction"] = direction
                    d["stop_idx"] = stop_idx
                    d["cmd_deg"] = round(cmd_deg, 4)
                    d["sample_idx"] = s_idx
                    rot_rows.append(d)
                    if s_idx + 1 < n_samples_stop:
                        time.sleep(0.055)  # allow fresh 50 ms health poll

            _send_and_collect(ser, "off", wait_s=0.15)
            print(
                f"[Test 1A] Axis {axis.upper()} complete ({len(sequence) * n_samples_stop} rows)."
            )

        _write_csv(out_dir / "phase1a_rotation_360.csv", rot_rows)

        # ------------------------------------------------------------------
        # Test 1B: Multi-speed & multi-rev bidirectional repeatability
        # ------------------------------------------------------------------
        rep_rows: list[dict[str, Any]] = []
        speed_profiles = [
            ("slow_0.25rps", 0.25, 2.5, 1.0, 5),
            ("med_1.0rps", 1.00, 10.0, 1.0, 5),
            ("fast_2.5rps", 2.50, 25.0, 1.0, 5),
            ("long_5rev_1.5rps", 1.50, 15.0, 5.0, 2),
        ]
        for axis in ("x", "z"):
            mm_rev = MM_PER_REV[axis]
            print(
                f"[Test 1B] Axis {axis.upper()}: multi-speed bidirectional repeatability..."
            )
            for label, rps, acc_rps2, revs, cycles in speed_profiles:
                spd_mm_s = rps * mm_rev
                acc_mm_s2 = acc_rps2 * mm_rev
                dist_mm = revs * mm_rev
                _send_and_collect(ser, f"set {axis} speed {spd_mm_s:.3f}", wait_s=0.08)
                _send_and_collect(ser, f"set {axis} accel {acc_mm_s2:.3f}", wait_s=0.08)
                for cyc in range(1, cycles + 1):
                    d0 = query_diag(ser, axis)
                    t0 = time.perf_counter()
                    _send_and_collect(ser, f"jog {axis} {dist_mm:.4f}", wait_s=0.04)
                    wait_axis_idle(ser, axis)
                    t_fwd = time.perf_counter() - t0
                    time.sleep(0.12)
                    d1 = query_diag(ser, axis)

                    t1 = time.perf_counter()
                    _send_and_collect(ser, f"jog {axis} {-dist_mm:.4f}", wait_s=0.04)
                    wait_axis_idle(ser, axis)
                    t_rev = time.perf_counter() - t1
                    time.sleep(0.12)
                    d2 = query_diag(ser, axis)

                    expected_cnt = revs * COUNTS_PER_REV
                    delta_fwd = d1["counts"] - d0["counts"]
                    delta_rev = d2["counts"] - d1["counts"]
                    return_err = d2["counts"] - d0["counts"]
                    fwd_err_cnt = abs(delta_fwd) - expected_cnt
                    rev_err_cnt = abs(delta_rev) - expected_cnt

                    rep_rows.append(
                        {
                            "axis": axis,
                            "profile": label,
                            "speed_rps": rps,
                            "revs": revs,
                            "cycle": cyc,
                            "expected_counts": int(expected_cnt),
                            "start_counts": d0["counts"],
                            "peak_counts": d1["counts"],
                            "end_counts": d2["counts"],
                            "delta_fwd_cnt": delta_fwd,
                            "delta_rev_cnt": delta_rev,
                            "fwd_err_cnt": round(fwd_err_cnt, 3),
                            "rev_err_cnt": round(rev_err_cnt, 3),
                            "return_err_cnt": return_err,
                            "return_err_deg": round(return_err * DEG_PER_COUNT, 4),
                            "t_fwd_s": round(t_fwd, 3),
                            "t_rev_s": round(t_rev, 3),
                            "status_start": d0["status_hex"],
                            "status_peak": d1["status_hex"],
                            "status_end": d2["status_hex"],
                            "ml_any": int(d0["ml"] or d1["ml"] or d2["ml"]),
                            "agc_start": d0["agc"],
                            "agc_peak": d1["agc"],
                            "agc_end": d2["agc"],
                            "mag_start": d0["mag"],
                            "mag_peak": d1["mag"],
                            "mag_end": d2["mag"],
                            "errors_end": d2["errors"],
                            "temp_c": d2["temp_c"],
                            "vm_mv": d2["vm_mv"],
                        }
                    )
            _send_and_collect(ser, "off", wait_s=0.15)
            # Restore nominal speeds
            if axis == "x":
                _send_and_collect(ser, "set x speed 150", wait_s=0.05)
                _send_and_collect(ser, "set x accel 1500", wait_s=0.05)
            else:
                _send_and_collect(ser, "set z speed 20", wait_s=0.05)
                _send_and_collect(ser, "set z accel 200", wait_s=0.05)
            print(f"[Test 1B] Axis {axis.upper()} complete.")

        _write_csv(out_dir / "phase1b_multispeed_repeatability.csv", rep_rows)

        # ------------------------------------------------------------------
        # Test 1C: Drivers ON (24 V holding PWM) vs Drivers OFF (ENN HIGH)
        # ------------------------------------------------------------------
        emi_rows: list[dict[str, Any]] = []
        n_emi = args.emi_samples  # default 100
        for axis in ("x", "z"):
            mm_rev = MM_PER_REV[axis]
            step_mm = mm_rev / 50.0
            print(
                f"[Test 1C] Axis {axis.upper()}: Drivers ON (holding) vs OFF EMI test ({n_emi} samples each)..."
            )
            # Engage holding torque
            _send_and_collect(ser, f"jog {axis} {step_mm:.4f}", wait_s=0.04)
            wait_axis_idle(ser, axis)
            _send_and_collect(ser, f"jog {axis} {-step_mm:.4f}", wait_s=0.04)
            wait_axis_idle(ser, axis)
            time.sleep(0.25)

            t0 = time.perf_counter()
            for idx in range(n_emi):
                d = query_diag(ser, axis)
                d["mode"] = "hold_on_24v"
                d["sample_idx"] = idx
                d["t_s"] = round(time.perf_counter() - t0, 4)
                emi_rows.append(d)
                time.sleep(0.055)

            _send_and_collect(ser, "off", wait_s=0.25)
            time.sleep(0.30)

            t0 = time.perf_counter()
            for idx in range(n_emi):
                d = query_diag(ser, axis)
                d["mode"] = "drivers_off"
                d["sample_idx"] = idx
                d["t_s"] = round(time.perf_counter() - t0, 4)
                emi_rows.append(d)
                time.sleep(0.055)

        _write_csv(out_dir / "phase1c_hold_vs_off_emi.csv", emi_rows)
        print("[Phase 1] All stallguard_cli tests complete. Drivers OFF.")
    finally:
        try:
            _send_and_collect(ser, "off", wait_s=0.15)
        except OSError as exc:
            print(f"[Phase 1] Warning: failed to send final `off`: {exc}")
        ser.close()
    return 0


# ---------------------------------------------------------------------------
# Phase 2: MotionFirmware_AS5600Tuner high-rate uniform-cadence captures
# ---------------------------------------------------------------------------


def _tuner_run_capture(
    ser,
    axis: str,
    sf: int,
    hyst: int,
    fth: int,
    rate_hz: int,
    n_samples: int,
    jsonl_fh,
) -> dict[str, Any]:
    # Configure AS5600 CONF register (volatile)
    ser.reset_input_buffer()
    ser.write(f"conf {axis} {sf} {hyst} {fth}\n".encode("ascii"))
    ser.flush()
    t0 = time.perf_counter()
    conf_rec = None
    while (time.perf_counter() - t0) < 2.0:
        line = ser.readline().decode("utf-8", "replace").strip()
        if not line:
            continue
        jsonl_fh.write(line + "\n")
        try:
            obj = json.loads(line)
        except json.JSONDecodeError:
            continue
        if obj.get("kind") == "conf":
            conf_rec = obj
            break
    if not conf_rec or not conf_rec.get("ok"):
        raise RuntimeError(
            f"CONF failed for {axis} sf={sf} hyst={hyst} fth={fth}: {conf_rec}"
        )

    # Let AS5600 slow filter settle after CONF change
    time.sleep(0.08)

    # Start uniform-cadence capture
    ser.write(f"capture {axis} {rate_hz} {n_samples}\n".encode("ascii"))
    ser.flush()
    expected_s = n_samples / float(rate_hz)
    deadline = time.perf_counter() + max(6.0, expected_s * 3.0 + 3.0)
    res_rec = None
    sample_count = 0
    while time.perf_counter() < deadline:
        line = ser.readline().decode("utf-8", "replace").strip()
        if not line:
            continue
        jsonl_fh.write(line + "\n")
        try:
            obj = json.loads(line)
        except json.JSONDecodeError:
            continue
        kind = obj.get("kind")
        if kind == "sample":
            sample_count += 1
        elif kind == "result":
            res_rec = obj
            break
        elif kind == "error":
            raise RuntimeError(f"Tuner capture error: {obj}")
    if res_rec is None:
        raise TimeoutError(
            f"Timeout waiting for tuner result ({axis} sf={sf} hyst={hyst}, got {sample_count} samples)"
        )
    res_rec["_rx_samples"] = sample_count
    res_rec["_hyst"] = hyst
    res_rec["_fth"] = fth
    return res_rec


def cmd_phase2_tuner(args: argparse.Namespace) -> int:
    out_dir = Path(args.out)
    out_dir.mkdir(parents=True, exist_ok=True)
    ser = _open_serial(args.port, timeout=0.5)
    try:
        # Verify profile is as5600_tuner
        ser.write(b"hello\n")
        ser.flush()
        hello_line = ser.readline().decode("utf-8", "replace").strip()
        hello = json.loads(hello_line)
        if hello.get("profile") != "as5600_tuner":
            raise RuntimeError(f"Expected as5600_tuner profile, got: {hello}")
        print(f"[Phase 2] Connected to {hello['profile']}.")

        # Status snapshot
        ser.write(b"status\n")
        ser.flush()
        status_recs = []
        for _ in range(2):
            ln = ser.readline().decode("utf-8", "replace").strip()
            if ln:
                status_recs.append(json.loads(ln))
        (out_dir / "phase2_tuner_status.json").write_text(
            json.dumps({"hello": hello, "status": status_recs}, indent=2) + "\n",
            encoding="utf-8",
        )

        # 2A: Slow Filter sweep (SF = 2, 4, 8, 16; HYST = 0, FTH = 0; 500 Hz x 2048)
        sf_summary = []
        with (out_dir / "phase2a_sf_sweep_events.jsonl").open(
            "w", encoding="utf-8"
        ) as fh:
            for axis in ("x", "z"):
                for sf in (2, 4, 8, 16):
                    print(
                        f"[Test 2A] Capture axis={axis.upper()} SF={sf}x HYST=0 @ 500 Hz x 2048..."
                    )
                    res = _tuner_run_capture(ser, axis, sf, 0, 0, 500, 2048, fh)
                    sf_summary.append(res)
                    print(
                        f"          -> ok={res.get('ok')} span={res.get('span_cnt')} cnt "
                        f"agc={res.get('agc')} mag={res.get('mag')} status=0x{res.get('status', 0):02X} "
                        f"rx={res.get('_rx_samples')}"
                    )

        # 2B: Hysteresis sweep (HYST = 0, 1, 2, 3 at SF = 2, FTH = 0; 500 Hz x 1024)
        hyst_summary = []
        with (out_dir / "phase2b_hyst_sweep_events.jsonl").open(
            "w", encoding="utf-8"
        ) as fh:
            for axis in ("x", "z"):
                for hyst in (0, 1, 2, 3):
                    print(
                        f"[Test 2B] Capture axis={axis.upper()} SF=2x HYST={hyst} @ 500 Hz x 1024..."
                    )
                    res = _tuner_run_capture(ser, axis, 2, hyst, 0, 500, 1024, fh)
                    hyst_summary.append(res)
                    print(
                        f"          -> ok={res.get('ok')} span={res.get('span_cnt')} cnt "
                        f"agc={res.get('agc')} mag={res.get('mag')} rx={res.get('_rx_samples')}"
                    )

        # 2C: Broadband 1000 Hz x 4096 (SF = 2, HYST = 0, FTH = 0; Nyquist = 500 Hz)
        bb_summary = []
        with (out_dir / "phase2c_1khz_broadband_events.jsonl").open(
            "w", encoding="utf-8"
        ) as fh:
            for axis in ("x", "z"):
                print(
                    f"[Test 2C] Capture axis={axis.upper()} SF=2x HYST=0 @ 1000 Hz x 4096..."
                )
                res = _tuner_run_capture(ser, axis, 2, 0, 0, 1000, 4096, fh)
                bb_summary.append(res)
                print(
                    f"          -> ok={res.get('ok')} span={res.get('span_cnt')} cnt "
                    f"overruns={res.get('overruns')} tx_drops={res.get('tx_drops')} rx={res.get('_rx_samples')}"
                )

        # Restore SF=2, HYST=0, FTH=0 on both axes
        for axis in ("x", "z"):
            ser.write(f"conf {axis} 2 0 0\n".encode("ascii"))
            ser.flush()
            ser.readline()

        (out_dir / "phase2_tuner_summary.json").write_text(
            json.dumps(
                {
                    "sf_sweep": sf_summary,
                    "hyst_sweep": hyst_summary,
                    "broadband_1khz": bb_summary,
                },
                indent=2,
            )
            + "\n",
            encoding="utf-8",
        )
        print("[Phase 2] All as5600_tuner captures complete.")
    finally:
        ser.close()
    return 0


# ---------------------------------------------------------------------------
# Phase 3: MotionFirmware_Characterization passive qualification gate tests
# ---------------------------------------------------------------------------


def _mc_send(
    ser,
    req_id: int,
    cmd: str,
    jsonl_fh,
    wait_kind: str = "result",
    wait_test: str | None = None,
    timeout_s: float = 15.0,
) -> list[dict[str, Any]]:
    ser.write(f"{req_id} {cmd}\n".encode("ascii"))
    ser.flush()
    recs: list[dict[str, Any]] = []
    deadline = time.perf_counter() + timeout_s
    while time.perf_counter() < deadline:
        line = ser.readline().decode("utf-8", "replace").strip()
        if not line:
            continue
        jsonl_fh.write(line + "\n")
        try:
            obj = json.loads(line)
        except json.JSONDecodeError:
            continue
        recs.append(obj)
        kind = obj.get("kind")
        if kind == wait_kind and obj.get("request_id") == req_id:
            if (
                wait_test is None
                or obj.get("test") == wait_test
                or obj.get("ok") is False
            ):
                break
        if kind == "reject" and obj.get("request_id") == req_id:
            break
    return recs


def cmd_phase3_characterization(args: argparse.Namespace) -> int:
    out_dir = Path(args.out)
    out_dir.mkdir(parents=True, exist_ok=True)
    ser = _open_serial(args.port, timeout=0.5)
    req_id = 0

    def next_id() -> int:
        nonlocal req_id
        req_id += 1
        return req_id

    results: dict[str, Any] = {}
    try:
        with (out_dir / "phase3_characterization_events.jsonl").open(
            "w", encoding="utf-8"
        ) as fh:
            hello_recs = _mc_send(
                ser, next_id(), "HELLO", fh, wait_kind="hello", timeout_s=3.0
            )
            hello = next((r for r in hello_recs if r.get("kind") == "hello"), None)
            if not hello or hello.get("profile") != "motion_characterization":
                raise RuntimeError(
                    f"Expected motion_characterization profile, got: {hello_recs}"
                )
            results["hello"] = hello
            print(f"[Phase 3] Connected to {hello['profile']}.")

            _mc_send(
                ser, next_id(), "SET session xz", fh, wait_kind="ack", timeout_s=3.0
            )

            for label, cmd, tmo in [
                ("encoder_rate_x", "RUN encoder_rate x", 12.0),
                ("encoder_rate_z", "RUN encoder_rate z", 12.0),
                ("encoder_rate_both", "RUN encoder_rate both", 12.0),
                ("spi_rate_all", "RUN spi_rate all", 12.0),
                ("static_x", "RUN static x", 12.0),
                ("static_z", "RUN static z", 12.0),
            ]:
                print(f"[Phase 3] {cmd}...")
                recs = _mc_send(
                    ser, next_id(), cmd, fh, wait_kind="result", timeout_s=tmo
                )
                res = next(
                    (
                        r
                        for r in reversed(recs)
                        if r.get("kind") in ("result", "reject")
                    ),
                    None,
                )
                results[label] = res
                print(f"          -> {res}")

            # Official firmware enc_noise qualification gate (SF=2..16 on X and Z)
            _mc_send(
                ser,
                next_id(),
                "SET noise_rate_hz 500",
                fh,
                wait_kind="ack",
                timeout_s=3.0,
            )
            _mc_send(
                ser, next_id(), "SET noise_n 2048", fh, wait_kind="ack", timeout_s=3.0
            )
            _mc_send(
                ser, next_id(), "SET noise_hold 0", fh, wait_kind="ack", timeout_s=3.0
            )

            enc_noise_gate: list[dict[str, Any]] = []
            for axis in ("x", "z"):
                for sf in (2, 4, 8, 16):
                    _mc_send(
                        ser,
                        next_id(),
                        f"SET noise_sf {sf}",
                        fh,
                        wait_kind="ack",
                        timeout_s=3.0,
                    )
                    print(f"[Phase 3] RUN enc_noise {axis} (SF={sf}x)...")
                    recs = _mc_send(
                        ser,
                        next_id(),
                        f"RUN enc_noise {axis}",
                        fh,
                        wait_kind="result",
                        wait_test="enc_noise",
                        timeout_s=15.0,
                    )
                    res = next(
                        (
                            r
                            for r in reversed(recs)
                            if r.get("kind") in ("result", "reject")
                        ),
                        None,
                    )
                    enc_noise_gate.append({"axis": axis, "sf": sf, "result": res})
                    print(f"          -> {res}")
            results["enc_noise_gate"] = enc_noise_gate

        (out_dir / "phase3_characterization_summary.json").write_text(
            json.dumps(results, indent=2) + "\n", encoding="utf-8"
        )
        print("[Phase 3] Passive characterization qualification checks complete.")
    finally:
        ser.close()
    return 0


# ---------------------------------------------------------------------------
# Offline analysis & thesis figure generation
# ---------------------------------------------------------------------------


def _write_csv(path: Path, rows: list[dict[str, Any]]) -> None:
    if not rows:
        return
    fieldnames = list(rows[0].keys())
    with path.open("w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=fieldnames)
        w.writeheader()
        w.writerows(rows)


def _load_tuner_trials(jsonl_path: Path) -> list[dict[str, Any]]:
    import numpy as np

    samples: dict[int, list[float]] = {}
    results: dict[int, dict[str, Any]] = {}
    confs: dict[str, dict[str, Any]] = {}
    trial_conf: dict[int, dict[str, Any]] = {}

    for ln in jsonl_path.read_text(encoding="utf-8").splitlines():
        ln = ln.strip()
        if not ln:
            continue
        try:
            obj = json.loads(ln)
        except json.JSONDecodeError:
            continue
        kind = obj.get("kind")
        if kind == "conf":
            confs[obj["axis"]] = obj
        elif kind == "ack" and "trial_id" in obj:
            tid = int(obj["trial_id"])
            ax = obj.get("axis", "")
            trial_conf[tid] = dict(confs.get(ax, {}))
        elif kind == "sample" and "trial_id" in obj and "unwrapped" in obj:
            tid = int(obj["trial_id"])
            samples.setdefault(tid, []).append(float(obj["unwrapped"]))
        elif kind == "result" and "trial_id" in obj:
            tid = int(obj["trial_id"])
            results[tid] = obj

    out: list[dict[str, Any]] = []
    for tid in sorted(results):
        res = results[tid]
        arr = np.asarray(samples.get(tid, []), dtype=np.float64)
        if arr.size < 8:
            continue
        x = arr - np.mean(arr)
        fs = float(res["rate_hz"])
        n = x.size
        rms_cnt = float(np.std(x, ddof=1))
        p2p_cnt = float(np.max(x) - np.min(x))
        win = np.hanning(n)
        cg = float(np.mean(win))
        spec = np.abs(np.fft.rfft(x * win)) / (n * cg)
        if spec.size > 2:
            spec[1:-1] *= 2.0
        freqs = np.fft.rfftfreq(n, d=1.0 / fs)
        # Exclude DC bin 0 for dominant noise peak
        dom_idx = int(np.argmax(spec[1:]) + 1) if spec.size > 1 else 0
        # PSD in counts^2 / Hz
        psd = (np.abs(np.fft.rfft(x * win)) ** 2) / (fs * np.sum(win**2))
        if psd.size > 2:
            psd[1:-1] *= 2.0
        cf = trial_conf.get(tid, {})
        status = int(res.get("status", 0))
        out.append(
            {
                "trial_id": tid,
                "axis": res["axis"],
                "sf": int(res["sf"]),
                "hyst": int(cf.get("hyst", 0)),
                "fth": int(cf.get("fth", 0)),
                "conf": int(cf.get("conf", 0)),
                "rate_hz": fs,
                "n": int(n),
                "agc": int(res.get("agc", 0)),
                "mag": int(res.get("mag", 0)),
                "status": status,
                "status_hex": f"0x{status:02X}",
                "md": int((status & 0x20) != 0),
                "ml": int((status & 0x10) != 0),
                "mh": int((status & 0x08) != 0),
                "rms_cnt": rms_cnt,
                "rms_deg": rms_cnt * DEG_PER_COUNT,
                "p2p_cnt": p2p_cnt,
                "p2p_deg": p2p_cnt * DEG_PER_COUNT,
                "dom_freq_hz": float(freqs[dom_idx]),
                "dom_amp_cnt": float(spec[dom_idx]),
                "noise_floor_med_cnt_rthz": float(np.sqrt(np.median(psd[1:]))),
                "overruns": int(res.get("overruns", 0)),
                "tx_drops": int(res.get("tx_drops", 0)),
                "err_n": int(res.get("err_n", 0)),
                "_x": x,
                "_freqs": freqs,
                "_spec": spec,
                "_psd": psd,
            }
        )
    return out


def _analyze_rotation_360(csv_path: Path) -> dict[str, Any]:
    import numpy as np
    import polars as pl

    df = pl.read_csv(csv_path)
    out: dict[str, Any] = {}
    for axis in ("x", "z"):
        sub = df.filter(pl.col("axis") == axis)
        # Aggregate per (direction, stop_idx)
        agg = (
            sub.group_by(["direction", "stop_idx", "cmd_deg"])
            .agg(
                [
                    pl.col("counts").mean().alias("counts_mean"),
                    pl.col("counts").std().fill_null(0.0).alias("counts_std"),
                    (pl.col("counts").max() - pl.col("counts").min()).alias(
                        "counts_span"
                    ),
                    pl.col("raw").mean().alias("raw_mean"),
                    pl.col("mag").mean().alias("mag_mean"),
                    pl.col("mag").min().alias("mag_min"),
                    pl.col("mag").max().alias("mag_max"),
                    pl.col("agc").mean().alias("agc_mean"),
                    pl.col("ml").max().alias("ml_any"),
                    pl.col("ml").mean().alias("ml_frac"),
                    pl.col("md").min().alias("md_all"),
                    pl.col("mh").max().alias("mh_any"),
                    pl.col("errors").max().alias("errors_max"),
                ]
            )
            .sort(["direction", "stop_idx"])
        )
        fwd = agg.filter(pl.col("direction") == "fwd").sort("stop_idx")
        rev = agg.filter(pl.col("direction") == "rev").sort("stop_idx")

        fwd_deg_cmd = fwd["cmd_deg"].to_numpy()
        fwd_cnt = fwd["counts_mean"].to_numpy()
        # Determine encoder sign from overall 360-deg delta
        sign = 1.0 if (fwd_cnt[-1] - fwd_cnt[0]) >= 0 else -1.0
        fwd_meas_deg = sign * (fwd_cnt - fwd_cnt[0]) * DEG_PER_COUNT
        # Remove linear slope drift (or keep exact 1:1 nominal) and mean offset
        fwd_err_raw = fwd_meas_deg - fwd_deg_cmd
        fwd_err = fwd_err_raw - np.mean(fwd_err_raw)

        rev_deg_cmd = rev["cmd_deg"].to_numpy()
        rev_cnt = rev["counts_mean"].to_numpy()
        rev_meas_deg = sign * (rev_cnt - fwd_cnt[0]) * DEG_PER_COUNT
        rev_err_raw = rev_meas_deg - rev_deg_cmd
        rev_err = rev_err_raw - np.mean(fwd_err_raw)

        # Hysteresis at matching stop_idx (0..49)
        common_n = min(len(fwd_err), len(rev_err))
        hyst_deg = rev_err[:common_n] - fwd_err[:common_n]

        # Harmonic FFT of 360-deg INL error (use stops 0..N-1 excluding duplicate 360 deg)
        inl_ring = fwd_err[:-1]
        n_ring = len(inl_ring)
        h_fft = np.abs(np.fft.rfft(inl_ring)) * (2.0 / n_ring)
        if len(h_fft) > 0:
            h_fft[0] /= 2.0
        harmonics = {
            f"h{k}": round(float(h_fft[k]), 4) for k in range(1, min(9, len(h_fft)))
        }

        mag_arr = fwd["mag_mean"].to_numpy()
        agc_arr = fwd["agc_mean"].to_numpy()
        mag_mod_pct = (
            100.0
            * (float(np.max(mag_arr)) - float(np.min(mag_arr)))
            / max(1.0, float(np.mean(mag_arr)))
        )

        out[axis] = {
            "encoder_sign": int(sign),
            "n_stops": len(fwd_deg_cmd),
            "mag_min": float(np.min(sub["mag"].to_numpy())),
            "mag_max": float(np.max(sub["mag"].to_numpy())),
            "mag_mean": float(np.mean(sub["mag"].to_numpy())),
            "mag_modulation_pct": round(mag_mod_pct, 2),
            "agc_min": int(np.min(sub["agc"].to_numpy())),
            "agc_max": int(np.max(sub["agc"].to_numpy())),
            "agc_mean": round(float(np.mean(sub["agc"].to_numpy())), 2),
            "ml_duty_pct": round(100.0 * float(np.mean(sub["ml"].to_numpy())), 1),
            "md_duty_pct": round(100.0 * float(np.mean(sub["md"].to_numpy())), 1),
            "mh_duty_pct": round(100.0 * float(np.mean(sub["mh"].to_numpy())), 1),
            "inl_rms_deg": round(float(np.sqrt(np.mean(fwd_err**2))), 4),
            "inl_p2p_deg": round(float(np.max(fwd_err) - np.min(fwd_err)), 4),
            "inl_max_abs_deg": round(float(np.max(np.abs(fwd_err))), 4),
            "inl_p2p_cnt": round(
                float((np.max(fwd_err) - np.min(fwd_err)) / DEG_PER_COUNT), 2
            ),
            "fwd_rev_hyst_rms_deg": round(float(np.sqrt(np.mean(hyst_deg**2))), 4),
            "fwd_rev_hyst_max_deg": round(float(np.max(np.abs(hyst_deg))), 4),
            "closure_360_err_deg": round(float(fwd_err_raw[-1] - fwd_err_raw[0]), 4),
            "return_0_err_deg": round(float(rev_err_raw[0] - fwd_err_raw[0]), 4),
            "per_stop_std_mean_cnt": round(
                float(np.mean(fwd["counts_std"].to_numpy())), 3
            ),
            "per_stop_std_max_cnt": round(
                float(np.max(fwd["counts_std"].to_numpy())), 3
            ),
            "i2c_errors_max": int(np.max(sub["errors"].to_numpy())),
            "harmonics_deg": harmonics,
            # Arrays for plotting (stripped before JSON dump)
            "_fwd_deg": fwd_deg_cmd,
            "_fwd_err": fwd_err,
            "_rev_deg": rev_deg_cmd,
            "_rev_err": rev_err,
            "_fwd_mag": mag_arr,
            "_fwd_agc": agc_arr,
            "_fwd_ml": fwd["ml_any"].to_numpy(),
            "_fwd_std": fwd["counts_std"].to_numpy(),
            "_h_fft": h_fft,
        }
    return out


def _analyze_emi(csv_path: Path) -> dict[str, Any]:
    import numpy as np
    import polars as pl

    df = pl.read_csv(csv_path)
    out: dict[str, Any] = {}
    for axis in ("x", "z"):
        out[axis] = {}
        for mode in ("drivers_off", "hold_on_24v"):
            sub = df.filter((pl.col("axis") == axis) & (pl.col("mode") == mode))
            cnt = sub["counts"].to_numpy().astype(np.float64)
            cnt_z = cnt - np.mean(cnt)
            mag = sub["mag"].to_numpy().astype(np.float64)
            agc = sub["agc"].to_numpy().astype(np.float64)
            out[axis][mode] = {
                "n": int(cnt.size),
                "rms_cnt": round(float(np.std(cnt_z, ddof=1)), 4),
                "rms_deg": round(float(np.std(cnt_z, ddof=1) * DEG_PER_COUNT), 4),
                "p2p_cnt": float(np.max(cnt_z) - np.min(cnt_z)),
                "p2p_deg": round(
                    float((np.max(cnt_z) - np.min(cnt_z)) * DEG_PER_COUNT), 4
                ),
                "mag_mean": round(float(np.mean(mag)), 1),
                "mag_std": round(float(np.std(mag, ddof=1)), 2),
                "agc_mean": round(float(np.mean(agc)), 1),
                "cs_actual_mean": round(float(np.mean(sub["cs_actual"].to_numpy())), 1),
                "ml_pct": round(100.0 * float(np.mean(sub["ml"].to_numpy())), 1),
                "_cnt_z": cnt_z,
            }
    return out


def _analyze_repeatability(csv_path: Path) -> dict[str, Any]:
    import numpy as np
    import polars as pl

    df = pl.read_csv(csv_path)
    out: dict[str, Any] = {}
    for axis in ("x", "z"):
        out[axis] = {}
        sub_ax = df.filter(pl.col("axis") == axis)
        for prof in sub_ax["profile"].unique(maintain_order=True).to_list():
            sub = sub_ax.filter(pl.col("profile") == prof)
            ret = sub["return_err_cnt"].to_numpy().astype(np.float64)
            fwd_e = sub["fwd_err_cnt"].to_numpy().astype(np.float64)
            rev_e = sub["rev_err_cnt"].to_numpy().astype(np.float64)
            out[axis][prof] = {
                "cycles": len(ret),
                "speed_rps": float(sub["speed_rps"][0]),
                "revs": float(sub["revs"][0]),
                "return_err_mean_cnt": round(float(np.mean(ret)), 2),
                "return_err_max_abs_cnt": float(np.max(np.abs(ret))),
                "return_err_max_abs_deg": round(
                    float(np.max(np.abs(ret)) * DEG_PER_COUNT), 4
                ),
                "fwd_err_mean_cnt": round(float(np.mean(fwd_e)), 2),
                "fwd_err_std_cnt": round(
                    float(np.std(fwd_e, ddof=1)) if len(fwd_e) > 1 else 0.0, 2
                ),
                "rev_err_mean_cnt": round(float(np.mean(rev_e)), 2),
                "ml_any_cycles": int(np.sum(sub["ml_any"].to_numpy())),
                "errors_end": int(np.max(sub["errors_end"].to_numpy())),
            }
    return out


def _strip_private(obj: Any) -> Any:
    if isinstance(obj, dict):
        return {
            k: _strip_private(v) for k, v in obj.items() if not str(k).startswith("_")
        }
    if isinstance(obj, list):
        return [_strip_private(x) for x in obj]
    return obj


def _make_figures(
    out_dir: Path,
    rot: dict[str, Any] | None,
    emi: dict[str, Any] | None,
    rep: dict[str, Any] | None,
    sf_trials: list[dict[str, Any]],
    hyst_trials: list[dict[str, Any]],
    bb_trials: list[dict[str, Any]],
) -> list[str]:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import numpy as np

    plt.rcParams.update(
        {
            "font.size": 10,
            "axes.titlesize": 11,
            "axes.labelsize": 10,
            "legend.fontsize": 8.5,
            "figure.dpi": 150,
            "savefig.dpi": 300,
        }
    )
    x_weak = bool(
        (rot is not None and rot["x"]["ml_duty_pct"] > 0.0)
        or any(t["axis"] == "x" and (int(t.get("status", 0)) & 0x10) for t in sf_trials)
    )
    z_weak = bool(
        (rot is not None and rot["z"]["ml_duty_pct"] > 0.0)
        or any(
            t["axis"] == "z" and (int(t.get("status", 0)) & 0x10) for t in sf_trials
        )
    )
    COL_X = "#d62728" if x_weak else "#1f77b4"
    COL_Z = (
        "#d62728"
        if (z_weak and not x_weak)
        else ("#ff7f0e" if z_weak else "#1f77b4" if x_weak else "#2ca02c")
    )
    LBL_X = "X (Weak Magnet, ML=1)" if x_weak else "X (Healthy)"
    LBL_Z = "Z (Weak Magnet, ML=1)" if z_weak else "Z (Healthy)"
    figs_made: list[str] = []

    # ------------------------------------------------------------------
    # Fig 1: 360-degree Rotational Profile (MAG, AGC, INL Error, Harmonics)
    # ------------------------------------------------------------------
    if rot is not None:
        fig, axes = plt.subplots(2, 2, figsize=(13, 8.5), constrained_layout=True)
        fig.suptitle(
            f"AS5600 Full-Revolution (0°-360°) Characterization: {LBL_X} vs {LBL_Z}",
            fontsize=13,
            fontweight="bold",
        )

        # Panel A: MAG(theta)
        ax = axes[0, 0]
        ax.plot(
            rot["x"]["_fwd_deg"],
            rot["x"]["_fwd_mag"],
            "-o",
            ms=3,
            color=COL_X,
            label=f"X (I2C1) mean={rot['x']['mag_mean']:.0f}, mod={rot['x']['mag_modulation_pct']:.1f}%",
        )
        ax.plot(
            rot["z"]["_fwd_deg"],
            rot["z"]["_fwd_mag"],
            "-s",
            ms=3,
            color=COL_Z,
            label=f"Z (I2C4) mean={rot['z']['mag_mean']:.0f}, mod={rot['z']['mag_modulation_pct']:.1f}%",
        )
        ax.set_title("(a) CORDIC Magnitude vs Rotor Angle")
        ax.set_xlabel("Commanded Rotor Angle (deg)")
        ax.set_ylabel("AS5600 MAGNITUDE (counts)")
        ax.set_xlim(0, 360)
        ax.grid(True, alpha=0.3)
        ax.legend(loc="best")

        # Panel B: AGC(theta) + ML shading
        ax = axes[0, 1]
        ax.plot(
            rot["x"]["_fwd_deg"],
            rot["x"]["_fwd_agc"],
            "-o",
            ms=3,
            color=COL_X,
            label=f"X AGC (range {rot['x']['agc_min']}-{rot['x']['agc_max']}, ML={rot['x']['ml_duty_pct']:.0f}%)",
        )
        ax.plot(
            rot["z"]["_fwd_deg"],
            rot["z"]["_fwd_agc"],
            "-s",
            ms=3,
            color=COL_Z,
            label=f"Z AGC (range {rot['z']['agc_min']}-{rot['z']['agc_max']}, ML={rot['z']['ml_duty_pct']:.0f}%)",
        )
        ax.axhline(
            128,
            color="black",
            ls="--",
            lw=1,
            label="3.3 V AGC ceiling (128 = saturated)",
        )
        ax.axhline(64, color="green", ls=":", lw=1, label="3.3 V nominal midpoint (64)")
        ax.set_title("(b) Automatic Gain Control (AGC) Saturation")
        ax.set_xlabel("Commanded Rotor Angle (deg)")
        ax.set_ylabel("AS5600 AGC (0-128 @ 3.3 V)")
        ax.set_xlim(0, 360)
        ax.set_ylim(0, 140)
        ax.grid(True, alpha=0.3)
        ax.legend(loc="lower right")

        # Panel C: Angle Residual / INL error (Forward & Reverse)
        ax = axes[1, 0]
        ax.plot(
            rot["x"]["_fwd_deg"],
            rot["x"]["_fwd_err"],
            "-",
            lw=1.6,
            color=COL_X,
            label=f"X FWD (INL p2p={rot['x']['inl_p2p_deg']:.2f}°, RMS={rot['x']['inl_rms_deg']:.2f}°)",
        )
        ax.plot(
            rot["x"]["_rev_deg"],
            rot["x"]["_rev_err"],
            "--",
            lw=1.1,
            color=COL_X,
            alpha=0.65,
            label="X REV",
        )
        ax.plot(
            rot["z"]["_fwd_deg"],
            rot["z"]["_fwd_err"],
            "-",
            lw=1.6,
            color=COL_Z,
            label=f"Z FWD (INL p2p={rot['z']['inl_p2p_deg']:.2f}°, RMS={rot['z']['inl_rms_deg']:.2f}°)",
        )
        ax.plot(
            rot["z"]["_rev_deg"],
            rot["z"]["_rev_err"],
            "--",
            lw=1.1,
            color=COL_Z,
            alpha=0.65,
            label="Z REV",
        )
        ax.axhline(0, color="gray", lw=0.8)
        ax.set_title(
            "(c) Angular Non-Linearity Residual e(θ) = θ_AS5600 - θ_cmd (1 elec. cycle/stop)"
        )
        ax.set_xlabel("Commanded Rotor Angle (deg)")
        ax.set_ylabel("Angle Residual (deg)")
        ax.set_xlim(0, 360)
        ax.grid(True, alpha=0.3)
        ax.legend(loc="best")

        # Panel D: Harmonic FFT Decomposition of INL error
        ax = axes[1, 1]
        ks = np.arange(1, 9)
        hx = [rot["x"]["harmonics_deg"].get(f"h{k}", 0.0) for k in ks]
        hz = [rot["z"]["harmonics_deg"].get(f"h{k}", 0.0) for k in ks]
        w = 0.36
        ax.bar(ks - w / 2, hx, width=w, color=COL_X, label=LBL_X)
        ax.bar(ks + w / 2, hz, width=w, color=COL_Z, label=LBL_Z)
        ax.set_title("(d) Spatial Harmonics of 360° Error (1st=Eccentricity, 2nd=Tilt)")
        ax.set_xlabel("Spatial Harmonic Order (cycles / rev)")
        ax.set_ylabel("Amplitude (deg)")
        ax.set_xticks(ks)
        ax.grid(True, axis="y", alpha=0.3)
        ax.legend(loc="best")

        fname = "fig1_rotation_360_profile.png"
        fig.savefig(out_dir / fname)
        plt.close(fig)
        figs_made.append(fname)

    # ------------------------------------------------------------------
    # Fig 2: Static Noise Time Series, Histograms & Broadband FFT/PSD
    # ------------------------------------------------------------------
    if sf_trials:
        fig, axes = plt.subplots(2, 2, figsize=(13, 8.5), constrained_layout=True)
        fig.suptitle(
            "AS5600 Static Angle Noise Floor & Spectral Density (500 Hz / 1000 Hz, HYST=0): X vs Z",
            fontsize=13,
            fontweight="bold",
        )
        t_x2 = next((t for t in sf_trials if t["axis"] == "x" and t["sf"] == 2), None)
        t_z2 = next(
            (t for t in sf_trials if t["axis"] == "z" and t["sf"] == 2), None
        )

        # Panel A: Time series at SF=2x (500 Hz)
        ax = axes[0, 0]
        if t_x2:
            t_s = np.arange(t_x2["n"]) / t_x2["rate_hz"]
            ax.plot(
                t_s,
                t_x2["_x"],
                lw=0.7,
                alpha=0.85,
                color=COL_X,
                label=f"X SF=2x (RMS={t_x2['rms_cnt']:.2f} cnt / {t_x2['rms_deg']:.3f}°, p2p={t_x2['p2p_cnt']:.0f} cnt)",
            )
        if t_z2:
            t_s = np.arange(t_z2["n"]) / t_z2["rate_hz"]
            ax.plot(
                t_s,
                t_z2["_x"],
                lw=0.7,
                alpha=0.75,
                color=COL_Z,
                label=f"Z SF=2x (RMS={t_z2['rms_cnt']:.2f} cnt / {t_z2['rms_deg']:.3f}°, p2p={t_z2['p2p_cnt']:.0f} cnt)",
            )
        ax.set_title(
            "(a) Standstill Raw Angle Noise Time Series (SF=2x, 500 Hz, n=2048)"
        )
        ax.set_xlabel("Time (s)")
        ax.set_ylabel("Zero-Mean Angle Error (counts)")
        ax.grid(True, alpha=0.3)
        ax.legend(loc="best")

        # Panel B: Histogram at SF=2x
        ax = axes[0, 1]
        if t_x2 and t_z2:
            lo = math.floor(min(np.min(t_x2["_x"]), np.min(t_z2["_x"]))) - 0.5
            hi = math.ceil(max(np.max(t_x2["_x"]), np.max(t_z2["_x"]))) + 0.5
            bins = np.arange(lo, hi + 1.0, 1.0)
            ax.hist(
                t_x2["_x"],
                bins=bins,
                density=True,
                alpha=0.6,
                color=COL_X,
                label=f"X (AGC={t_x2['agc']}, MAG={t_x2['mag']}"
                + (", ML=1)" if x_weak else ")"),
            )
            ax.hist(
                t_z2["_x"],
                bins=bins,
                density=True,
                alpha=0.55,
                color=COL_Z,
                label=f"Z (AGC={t_z2['agc']}, MAG={t_z2['mag']}"
                + (", ML=1)" if z_weak else ")"),
            )
        ax.set_title("(b) Standstill Noise Distribution (SF=2x, HYST=0)")
        ax.set_xlabel("Angle Deviation from Mean (counts, 1 cnt = 0.0879°)")
        ax.set_yscale("log")
        ax.set_ylim(2e-4, 2.0)
        ax.set_ylabel("Probability Density (log scale)")
        ax.grid(True, which="both", alpha=0.3)
        ax.legend(loc="best")

        # Panel C: Broadband 1000 Hz PSD (or 500 Hz if 1 kHz unavailable)
        ax = axes[1, 0]
        src_bb = bb_trials if bb_trials else [t for t in sf_trials if t["sf"] == 2]
        for t in src_bb:
            col = COL_X if t["axis"] == "x" else COL_Z
            ax.semilogy(
                t["_freqs"][1:],
                np.sqrt(t["_psd"][1:]),
                lw=0.9,
                alpha=0.85,
                color=col,
                label=f"{t['axis'].upper()} {t['rate_hz']:.0f} Hz (median={t['noise_floor_med_cnt_rthz']:.3f} cnt/√Hz)",
            )
        ax.set_title("(c) Amplitude Spectral Density (ASD, Hann Window, SF=2x)")
        ax.set_xlabel("Frequency (Hz)")
        ax.set_ylabel("Noise Spectral Density (counts / √Hz)")
        ax.grid(True, which="both", alpha=0.3)
        ax.legend(loc="best")

        # Panel D: SF=16x vs SF=2x PSD overlay
        ax = axes[1, 1]
        for sf, ls in ((2, "-"), (16, "--")):
            for axis, col in (("x", COL_X), ("z", COL_Z)):
                t = next(
                    (r for r in sf_trials if r["axis"] == axis and r["sf"] == sf), None
                )
                if t:
                    ax.semilogy(
                        t["_freqs"][1:],
                        np.sqrt(t["_psd"][1:]),
                        ls=ls,
                        lw=1.0,
                        alpha=0.85,
                        color=col,
                        label=f"{axis.upper()} SF={sf}x (RMS={t['rms_cnt']:.2f} cnt)",
                    )
        ax.set_title("(d) Slow-Filter Bandwidth Roll-Off (SF=2x vs SF=16x @ 500 Hz)")
        ax.set_xlabel("Frequency (Hz)")
        ax.set_ylabel("Noise Spectral Density (counts / √Hz)")
        ax.grid(True, which="both", alpha=0.3)
        ax.legend(loc="best")

        fname = "fig2_static_noise_and_psd.png"
        fig.savefig(out_dir / fname)
        plt.close(fig)
        figs_made.append(fname)

    # ------------------------------------------------------------------
    # Fig 3: SF Sweep, Hysteresis Sweep, and Drivers ON (24V EMI) vs OFF
    # ------------------------------------------------------------------
    if sf_trials or hyst_trials or emi:
        fig, axes = plt.subplots(1, 3, figsize=(15, 4.8), constrained_layout=True)
        fig.suptitle(
            "AS5600 Filter Trade-Offs & 24 V Stepper Holding-Current EMI Sensitivity: X vs Z",
            fontsize=13,
            fontweight="bold",
        )

        # Panel A: RMS & P2P vs SF
        ax = axes[0]
        sfs = [2, 4, 8, 16]
        for axis, col, mk in (("x", COL_X, "o"), ("z", COL_Z, "s")):
            rms_vals = [
                next(
                    (
                        t["rms_cnt"]
                        for t in sf_trials
                        if t["axis"] == axis and t["sf"] == sf
                    ),
                    np.nan,
                )
                for sf in sfs
            ]
            p2p_vals = [
                next(
                    (
                        t["p2p_cnt"]
                        for t in sf_trials
                        if t["axis"] == axis and t["sf"] == sf
                    ),
                    np.nan,
                )
                for sf in sfs
            ]
            ax.plot(
                sfs,
                rms_vals,
                f"-{mk}",
                color=col,
                lw=2,
                label=f"{axis.upper()} RMS (cnt)",
            )
            ax.plot(
                sfs,
                p2p_vals,
                f"--{mk}",
                color=col,
                lw=1.2,
                alpha=0.6,
                label=f"{axis.upper()} P2P (cnt)",
            )
        ax.set_title("(a) Noise vs Slow Filter (SF, HYST=0)")
        ax.set_xlabel("AS5600 Slow Filter Factor (SF)")
        ax.set_ylabel("Noise (counts)")
        ax.set_xticks(sfs)
        ax.grid(True, alpha=0.3)
        ax.legend(loc="best")

        # Panel B: RMS & P2P vs HYST
        ax = axes[1]
        hysts = [0, 1, 2, 3]
        for axis, col, mk in (("x", COL_X, "o"), ("z", COL_Z, "s")):
            rms_vals = [
                next(
                    (
                        t["rms_cnt"]
                        for t in hyst_trials
                        if t["axis"] == axis and t["hyst"] == h
                    ),
                    np.nan,
                )
                for h in hysts
            ]
            p2p_vals = [
                next(
                    (
                        t["p2p_cnt"]
                        for t in hyst_trials
                        if t["axis"] == axis and t["hyst"] == h
                    ),
                    np.nan,
                )
                for h in hysts
            ]
            ax.plot(
                hysts,
                rms_vals,
                f"-{mk}",
                color=col,
                lw=2,
                label=f"{axis.upper()} RMS (cnt)",
            )
            ax.plot(
                hysts,
                p2p_vals,
                f"--{mk}",
                color=col,
                lw=1.2,
                alpha=0.6,
                label=f"{axis.upper()} P2P (cnt)",
            )
        ax.set_title("(b) Noise vs Hysteresis (HYST LSB, SF=2x)")
        ax.set_xlabel("AS5600 Hysteresis Setting (LSB)")
        ax.set_ylabel("Noise (counts)")
        ax.set_xticks(hysts)
        ax.grid(True, alpha=0.3)
        ax.legend(loc="best")

        # Panel C: Drivers OFF vs Drivers ON (24 V Holding EMI)
        ax = axes[2]
        if emi:
            labels = ["Drivers OFF\n(ENN=HIGH)", "Drivers ON\n(24V Hold PWM)"]
            x_vals = [
                emi["x"]["drivers_off"]["rms_cnt"],
                emi["x"]["hold_on_24v"]["rms_cnt"],
            ]
            z_vals = [
                emi["z"]["drivers_off"]["rms_cnt"],
                emi["z"]["hold_on_24v"]["rms_cnt"],
            ]
            pos = np.arange(2)
            w = 0.34
            b1 = ax.bar(pos - w / 2, x_vals, width=w, color=COL_X, label=LBL_X)
            b2 = ax.bar(pos + w / 2, z_vals, width=w, color=COL_Z, label=LBL_Z)
            for bars in (b1, b2):
                for bar in bars:
                    h = bar.get_height()
                    ax.text(
                        bar.get_x() + bar.get_width() / 2,
                        h + 0.02,
                        f"{h:.2f}",
                        ha="center",
                        va="bottom",
                        fontsize=8.5,
                    )
            ax.set_xticks(pos)
            ax.set_xticklabels(labels)
            ax.set_title("(c) 24 V Stepper Holding-Current EMI Effect")
            ax.set_ylim(0, max(x_vals + z_vals) * 1.22)
            ax.set_ylabel("Static RMS Noise (counts)")
            ax.grid(True, axis="y", alpha=0.3)
            ax.legend(loc="best")

        fname = "fig3_filter_and_emi_tradeoffs.png"
        fig.savefig(out_dir / fname)
        plt.close(fig)
        figs_made.append(fname)

    # ------------------------------------------------------------------
    # Fig 4: Multi-Speed Bidirectional Repeatability
    # ------------------------------------------------------------------
    if rep:
        fig, axes = plt.subplots(1, 2, figsize=(12, 4.6), constrained_layout=True)
        fig.suptitle(
            "Multi-Speed Bidirectional Repeatability & Full-Revolution Error: X vs Z",
            fontsize=13,
            fontweight="bold",
        )
        profs = list(rep["x"].keys())
        pos = np.arange(len(profs))
        w = 0.35

        ax = axes[0]
        x_ret = [rep["x"][p]["return_err_max_abs_deg"] for p in profs]
        z_ret = [rep["z"][p]["return_err_max_abs_deg"] for p in profs]
        ax.bar(pos - w / 2, x_ret, width=w, color=COL_X, label=LBL_X)
        ax.bar(pos + w / 2, z_ret, width=w, color=COL_Z, label=LBL_Z)
        ax.set_title("(a) Max Bidirectional Return-to-Zero Error")
        ax.set_ylabel("Max |Return Error| (deg)")
        ax.set_xticks(pos)
        ax.set_xticklabels(profs, rotation=15, ha="right")
        ax.grid(True, axis="y", alpha=0.3)
        ax.legend(loc="best")

        ax = axes[1]
        x_fe = [abs(rep["x"][p]["fwd_err_mean_cnt"]) * DEG_PER_COUNT for p in profs]
        z_fe = [abs(rep["z"][p]["fwd_err_mean_cnt"]) * DEG_PER_COUNT for p in profs]
        ax.bar(pos - w / 2, x_fe, width=w, color=COL_X, label=LBL_X)
        ax.bar(pos + w / 2, z_fe, width=w, color=COL_Z, label=LBL_Z)
        ax.set_title("(b) Mean Endpoint Displacement Error (|Δθ_meas - Δθ_cmd|)")
        ax.set_ylabel("Mean |Displacement Error| (deg)")
        ax.set_xticks(pos)
        ax.set_xticklabels(profs, rotation=15, ha="right")
        ax.grid(True, axis="y", alpha=0.3)
        ax.legend(loc="best")

        fname = "fig4_multispeed_repeatability.png"
        fig.savefig(out_dir / fname)
        plt.close(fig)
        figs_made.append(fname)

    return figs_made


def cmd_analyze(args: argparse.Namespace) -> int:
    out_dir = Path(args.dir)
    rot_path = out_dir / "phase1a_rotation_360.csv"
    rep_path = out_dir / "phase1b_multispeed_repeatability.csv"
    emi_path = out_dir / "phase1c_hold_vs_off_emi.csv"
    sf_path = out_dir / "phase2a_sf_sweep_events.jsonl"
    hyst_path = out_dir / "phase2b_hyst_sweep_events.jsonl"
    bb_path = out_dir / "phase2c_1khz_broadband_events.jsonl"
    p3_path = out_dir / "phase3_characterization_summary.json"

    rot = _analyze_rotation_360(rot_path) if rot_path.is_file() else None
    rep = _analyze_repeatability(rep_path) if rep_path.is_file() else None
    emi = _analyze_emi(emi_path) if emi_path.is_file() else None
    sf_trials = _load_tuner_trials(sf_path) if sf_path.is_file() else []
    hyst_trials = _load_tuner_trials(hyst_path) if hyst_path.is_file() else []
    bb_trials = _load_tuner_trials(bb_path) if bb_path.is_file() else []
    p3 = json.loads(p3_path.read_text(encoding="utf-8")) if p3_path.is_file() else None

    figs = _make_figures(out_dir, rot, emi, rep, sf_trials, hyst_trials, bb_trials)

    summary = {
        "generated_utc": datetime.now(timezone.utc).isoformat(),
        "record_dir": str(out_dir),
        "figures": figs,
        "phase1a_rotation_360": _strip_private(rot),
        "phase1b_repeatability": rep,
        "phase1c_emi_hold_vs_off": _strip_private(emi),
        "phase2a_sf_sweep": _strip_private(sf_trials),
        "phase2b_hyst_sweep": _strip_private(hyst_trials),
        "phase2c_1khz_broadband": _strip_private(bb_trials),
        "phase3_characterization_gate": p3,
    }
    (out_dir / "summary.json").write_text(
        json.dumps(summary, indent=2) + "\n", encoding="utf-8"
    )
    print(f"[Analyze] Wrote {out_dir / 'summary.json'} and {len(figs)} figures: {figs}")
    return 0


def cmd_compare(args: argparse.Namespace) -> int:
    """Compare a Before (weak magnet) and After (fixed magnet) record directory."""
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import numpy as np

    before_dir = Path(args.before)
    after_dir = Path(args.after)
    out_dir = Path(args.out)
    out_dir.mkdir(parents=True, exist_ok=True)

    b_sum = json.loads((before_dir / "summary.json").read_text(encoding="utf-8"))
    a_sum = json.loads((after_dir / "summary.json").read_text(encoding="utf-8"))

    b_rot = _analyze_rotation_360(before_dir / "phase1a_rotation_360.csv")
    a_rot = _analyze_rotation_360(after_dir / "phase1a_rotation_360.csv")
    b_sf = _load_tuner_trials(before_dir / "phase2a_sf_sweep_events.jsonl")
    a_sf = _load_tuner_trials(after_dir / "phase2a_sf_sweep_events.jsonl")

    ax_key = getattr(args, "axis", "auto")
    if ax_key == "auto":
        ax_key = (
            "x" if b_rot["x"]["ml_duty_pct"] >= b_rot[ax_key]["ml_duty_pct"] else "z"
        )
    ax_lbl = ax_key.upper()

    fig, axes = plt.subplots(2, 2, figsize=(13, 8.5), constrained_layout=True)
    fig.suptitle(
        f"{ax_lbl}-Axis AS5600 Magnet Airgap Remediation: Before (Weak, ML=1) vs After (Fixed)",
        fontsize=13,
        fontweight="bold",
    )
    COL_B, COL_A = "#d62728", "#2ca02c"

    ax = axes[0, 0]
    ax.plot(
        b_rot[ax_key]["_fwd_deg"],
        b_rot[ax_key]["_fwd_mag"],
        "-s",
        ms=3,
        color=COL_B,
        label=f"Before (mean={b_rot[ax_key]['mag_mean']:.0f})",
    )
    ax.plot(
        a_rot[ax_key]["_fwd_deg"],
        a_rot[ax_key]["_fwd_mag"],
        "-o",
        ms=3,
        color=COL_A,
        label=f"After (mean={a_rot[ax_key]['mag_mean']:.0f})",
    )
    ax.set_title(f"(a) {ax_lbl}-Axis CORDIC Magnitude(θ)")
    ax.set_xlabel("Angle (deg)")
    ax.set_ylabel("MAGNITUDE (counts)")
    ax.grid(True, alpha=0.3)
    ax.legend()

    ax = axes[0, 1]
    ax.plot(
        b_rot[ax_key]["_fwd_deg"],
        b_rot[ax_key]["_fwd_agc"],
        "-s",
        ms=3,
        color=COL_B,
        label=f"Before (AGC={b_rot[ax_key]['agc_mean']:.0f}, ML={b_rot[ax_key]['ml_duty_pct']:.0f}%)",
    )
    ax.plot(
        a_rot[ax_key]["_fwd_deg"],
        a_rot[ax_key]["_fwd_agc"],
        "-o",
        ms=3,
        color=COL_A,
        label=f"After (AGC={a_rot[ax_key]['agc_mean']:.0f}, ML={a_rot[ax_key]['ml_duty_pct']:.0f}%)",
    )
    ax.axhline(128, color="black", ls="--", lw=1)
    ax.axhline(64, color="green", ls=":", lw=1)
    ax.set_title(f"(b) {ax_lbl}-Axis AGC(θ)")
    ax.set_xlabel("Angle (deg)")
    ax.set_ylabel("AGC (0-128)")
    ax.set_ylim(0, 140)
    ax.grid(True, alpha=0.3)
    ax.legend()

    ax = axes[1, 0]
    ax.plot(
        b_rot[ax_key]["_fwd_deg"],
        b_rot[ax_key]["_fwd_err"],
        "-",
        lw=1.6,
        color=COL_B,
        label=f"Before (INL p2p={b_rot[ax_key]['inl_p2p_deg']:.2f}°)",
    )
    ax.plot(
        a_rot[ax_key]["_fwd_deg"],
        a_rot[ax_key]["_fwd_err"],
        "-",
        lw=1.6,
        color=COL_A,
        label=f"After (INL p2p={a_rot[ax_key]['inl_p2p_deg']:.2f}°)",
    )
    ax.set_title(f"(c) {ax_lbl}-Axis 360° Non-Linearity Residual e(θ)")
    ax.set_xlabel("Angle (deg)")
    ax.set_ylabel("Residual (deg)")
    ax.grid(True, alpha=0.3)
    ax.legend()

    ax = axes[1, 1]
    sfs = [2, 4, 8, 16]
    b_rms = [
        next(
            (t["rms_cnt"] for t in b_sf if t["axis"] == ax_key and t["sf"] == sf),
            np.nan,
        )
        for sf in sfs
    ]
    a_rms = [
        next(
            (t["rms_cnt"] for t in a_sf if t["axis"] == ax_key and t["sf"] == sf),
            np.nan,
        )
        for sf in sfs
    ]
    ax.plot(sfs, b_rms, "-s", color=COL_B, lw=2, label=f"Before (Weak {ax_lbl})")
    ax.plot(sfs, a_rms, "-o", color=COL_A, lw=2, label=f"After (Fixed {ax_lbl})")
    ax.set_title(f"(d) {ax_lbl}-Axis Static RMS Noise vs Slow Filter (SF)")
    ax.set_xlabel("Slow Filter Factor (SF)")
    ax.set_ylabel("RMS Noise (counts)")
    ax.set_xticks(sfs)
    ax.grid(True, alpha=0.3)
    ax.legend()

    fig.savefig(out_dir / f"fig_compare_{ax_key}_before_vs_after.png")
    plt.close(fig)

    delta = {
        "before_dir": str(before_dir),
        "after_dir": str(after_dir),
        "axis": ax_key,
        "rotation_before": b_sum.get("phase1a_rotation_360", {}).get(ax_key),
        "rotation_after": a_sum.get("phase1a_rotation_360", {}).get(ax_key),
    }
    (out_dir / "comparison_summary.json").write_text(
        json.dumps(delta, indent=2) + "\n", encoding="utf-8"
    )
    print(f"[Compare] Wrote {out_dir / f'fig_compare_{ax_key}_before_vs_after.png'}")
    return 0


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description="AS5600 magnet-strength bench diagnostic & thesis comparison suite."
    )
    sub = p.add_subparsers(dest="subcmd", required=True)

    p1 = sub.add_parser(
        "phase1-stallguard",
        help="Run 360-deg profile, repeatability, and EMI tests on stallguard_cli",
    )
    p1.add_argument("--port", default="COM11")
    p1.add_argument("--out", required=True)
    p1.add_argument(
        "--stops",
        type=int,
        default=50,
        help="Stops per revolution (50 = 7.2 deg = 1 electrical cycle)",
    )
    p1.add_argument("--samples-per-stop", type=int, default=5)
    p1.add_argument("--emi-samples", type=int, default=100)

    p2 = sub.add_parser(
        "phase2-tuner",
        help="Run 500 Hz SF/HYST sweeps and 1 kHz FFT capture on as5600_tuner",
    )
    p2.add_argument("--port", default="COM11")
    p2.add_argument("--out", required=True)

    p3 = sub.add_parser(
        "phase3-characterization",
        help="Run passive qualification gate checks on motion_characterization",
    )
    p3.add_argument("--port", default="COM11")
    p3.add_argument("--out", required=True)

    pa = sub.add_parser(
        "analyze",
        help="Analyze a capture directory and generate thesis figures + summary.json",
    )
    pa.add_argument("--dir", required=True)

    pc = sub.add_parser(
        "compare", help="Compare Before (weak) vs After (fixed) capture directories"
    )
    pc.add_argument("--before", required=True)
    pc.add_argument("--after", required=True)
    pc.add_argument("--out", required=True)
    pc.add_argument("--axis", choices=("auto", "x", "z"), default="auto")
    return p


def main() -> int:
    args = build_parser().parse_args()
    if args.subcmd == "phase1-stallguard":
        return cmd_phase1_stallguard(args)
    if args.subcmd == "phase2-tuner":
        return cmd_phase2_tuner(args)
    if args.subcmd == "phase3-characterization":
        return cmd_phase3_characterization(args)
    if args.subcmd == "analyze":
        return cmd_analyze(args)
    if args.subcmd == "compare":
        return cmd_compare(args)
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
