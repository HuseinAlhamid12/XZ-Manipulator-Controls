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
import struct
import time
import zlib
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

_RE_AS5600_LINE = re.compile(
    r"AS5600\s+(?P<axis>[XZ]):\s+(?P<state>[^,]+),\s+last\s+(?P<last>[^,]+),(?P<rest>[^\r\n]*)"
)
_RE_RAW = re.compile(r"\braw\s+(?P<raw>\d+)(?:\s*\(uncal\s+(?P<raw_uncal>\d+)\))?")
_RE_COUNTS = re.compile(r"\bcounts\s+(?P<counts>-?\d+)")
_RE_VEL = re.compile(r"\bvel\s+(?P<vel>-?[\d.]+)\s+deg/s")
_RE_STATUS = re.compile(r"\bSTATUS\s+0x(?P<status>[0-9A-Fa-f]+)\s*\([^)]*\)")
_RE_AGC = re.compile(r"\bAGC\s+(?P<agc>\d+)")
_RE_MAG = re.compile(r"\bmagnitude\s+(?P<mag>\d+)")
_RE_LUT = re.compile(r"\blut\s+(?P<src>\w+)\s*\(crc\s+0x(?P<crc>[0-9A-Fa-f]+)\)")
_RE_ERRORS = re.compile(r"\berrors\s+(?P<errors>\d+)")
_RE_RECOVERIES = re.compile(r"\brecoveries\s+(?P<recoveries>\d+)")
_RE_EPOCH = re.compile(r"\bepoch\s+(?P<epoch>\d+)")
_RE_DRV = re.compile(r"DRV_STATUS:\s+SG\s+(?P<sg4>\d+),\s+CS_ACTUAL\s+(?P<cs>\d+)")
_RE_TEMP_VM = re.compile(r"chip\s+(?P<temp>-?[\d.]+)\s+C,\s+VM\s+(?P<vm>\d+)\s+mV")
_RE_MSCNT = re.compile(r"MSCNT\s+\(0x6A\)\s*=\s*0x(?P<mscnt>[0-9A-Fa-f]+)")
_RE_PWMSCALE = re.compile(r"PWM_SCALE\s+\(0x71\)\s*=\s*0x(?P<pwm>[0-9A-Fa-f]+)")


def parse_diag_axis(text: str, axis: str) -> dict[str, Any] | None:
    m_line = None
    for cand in _RE_AS5600_LINE.finditer(text):
        if cand.group("axis").lower() == axis.lower():
            m_line = cand
            break
    if m_line is None:
        return None
    rest = m_line.group("rest")
    m_raw = _RE_RAW.search(rest)
    m_cnt = _RE_COUNTS.search(rest)
    m_st = _RE_STATUS.search(rest)
    m_agc = _RE_AGC.search(rest)
    m_mag = _RE_MAG.search(rest)
    m_err = _RE_ERRORS.search(rest)
    m_rec = _RE_RECOVERIES.search(rest)
    m_ep = _RE_EPOCH.search(rest)
    if not all((m_raw, m_cnt, m_st, m_agc, m_mag, m_err, m_rec, m_ep)):
        return None
    assert m_raw and m_cnt and m_st and m_agc and m_mag and m_err and m_rec and m_ep
    status = int(m_st.group("status"), 16)
    raw_val = int(m_raw.group("raw"))
    rec: dict[str, Any] = {
        "axis": axis.lower(),
        "enc_state": m_line.group("state").strip(),
        "enc_last": m_line.group("last").strip(),
        "raw": raw_val,
        "raw_uncal": int(m_raw.group("raw_uncal")) if m_raw.group("raw_uncal") else raw_val,
        "counts": int(m_cnt.group("counts")),
        "status": status,
        "status_hex": f"0x{status:02X}",
        "md": int((status & 0x20) != 0),
        "ml": int((status & 0x10) != 0),
        "mh": int((status & 0x08) != 0),
        "agc": int(m_agc.group("agc")),
        "mag": int(m_mag.group("mag")),
        "errors": int(m_err.group("errors")),
        "recoveries": int(m_rec.group("recoveries")),
        "epoch": int(m_ep.group("epoch")),
    }
    m_vel = _RE_VEL.search(rest)
    if m_vel:
        rec["vel_dps"] = float(m_vel.group("vel"))
    m_lut = _RE_LUT.search(rest)
    if m_lut:
        rec["lut_source"] = m_lut.group("src")
        rec["lut_crc32"] = f"0x{int(m_lut.group('crc'), 16):08X}"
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
                "_mag_delta": mag - np.mean(mag),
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
    if emi and not sf_trials and not hyst_trials:
        fig, axes = plt.subplots(1, 3, figsize=(15.5, 4.8), constrained_layout=True)
        fig.suptitle(
            "AS5600 Post-LUT 24 V Stepper Holding-Current EMI & Static Stability (Phase 1C): X vs Z",
            fontsize=13,
            fontweight="bold",
        )

        # Panel A: Static Angle Jitter Time-Series (Drivers OFF vs 24 V Hold ON)
        ax = axes[0]
        for axis, col in (("x", COL_X), ("z", COL_Z)):
            off_y = emi[axis]["drivers_off"]["_cnt_z"]
            on_y = emi[axis]["hold_on_24v"]["_cnt_z"]
            n_off = len(off_y)
            n_on = len(on_y)
            x_off = np.arange(n_off)
            x_on = np.arange(n_off, n_off + n_on)
            ax.plot(
                x_off,
                off_y,
                "-",
                lw=1.3,
                color=col,
                alpha=0.85,
                label=f"{axis.upper()} OFF (RMS={emi[axis]['drivers_off']['rms_cnt']:.2f} cnt)",
            )
            ax.plot(
                x_on,
                on_y,
                "--",
                lw=1.3,
                color=col,
                alpha=0.95,
                label=f"{axis.upper()} 24V ON (RMS={emi[axis]['hold_on_24v']['rms_cnt']:.2f} cnt)",
            )
        n_split = len(emi["x"]["drivers_off"]["_cnt_z"])
        ax.axvline(n_split - 0.5, color="black", ls=":", lw=1.2)
        ax.text(n_split * 0.5, 0.92, "Drivers OFF", ha="center", va="top", transform=ax.get_xaxis_transform(), fontsize=8.5, color="#444")
        ax.text(n_split * 1.5, 0.92, "24V Hold ON", ha="center", va="top", transform=ax.get_xaxis_transform(), fontsize=8.5, color="#444")
        ax.set_title("(a) Static Angle Residual (counts vs mean)")
        ax.set_xlabel("Sample Index (0-119 OFF, 120-239 24V Hold ON)")
        ax.set_ylabel("Angle Residual (counts)")
        ax.set_ylim(-1.2, 1.2)
        ax.grid(True, alpha=0.3)
        ax.legend(loc="lower left", fontsize=8)

        # Panel B: CORDIC Magnitude Stability under 24 V Holding PWM
        ax = axes[1]
        for axis, col in (("x", COL_X), ("z", COL_Z)):
            off_m = emi[axis]["drivers_off"]["_mag_delta"]
            on_m = emi[axis]["hold_on_24v"]["_mag_delta"]
            n_off = len(off_m)
            x_off = np.arange(n_off)
            x_on = np.arange(n_off, n_off + len(on_m))
            ax.plot(
                x_off,
                off_m,
                "-",
                lw=1.2,
                color=col,
                alpha=0.75,
                label=f"{axis.upper()} OFF (std={emi[axis]['drivers_off']['mag_std']:.2f})",
            )
            ax.plot(
                x_on,
                on_m,
                "--",
                lw=1.3,
                color=col,
                alpha=0.95,
                label=f"{axis.upper()} 24V ON (std={emi[axis]['hold_on_24v']['mag_std']:.2f})",
            )
        ax.axvline(n_split - 0.5, color="black", ls=":", lw=1.2)
        ax.text(n_split * 0.5, 0.92, "Drivers OFF", ha="center", va="top", transform=ax.get_xaxis_transform(), fontsize=8.5, color="#444")
        ax.text(n_split * 1.5, 0.92, "24V Hold ON", ha="center", va="top", transform=ax.get_xaxis_transform(), fontsize=8.5, color="#444")
        ax.set_title("(b) Magnetic Field Stability (CORDIC MAG Δ)")
        ax.set_xlabel("Sample Index (0-119 OFF, 120-239 24V Hold ON)")
        ax.set_ylabel("MAGNITUDE - Mean (counts)")
        ax.set_ylim(-5.0, 5.0)
        ax.grid(True, alpha=0.3)
        ax.legend(loc="lower left", fontsize=8)

        # Panel C: Drivers OFF vs Drivers ON (24 V Holding EMI) Bar Summary
        ax = axes[2]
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
        for bars, p2ps in (
            (b1, [emi["x"]["drivers_off"]["p2p_cnt"], emi["x"]["hold_on_24v"]["p2p_cnt"]]),
            (b2, [emi["z"]["drivers_off"]["p2p_cnt"], emi["z"]["hold_on_24v"]["p2p_cnt"]]),
        ):
            for bar, p2p in zip(bars, p2ps):
                h = bar.get_height()
                ax.text(
                    bar.get_x() + bar.get_width() / 2,
                    h + 0.015,
                    f"{h:.2f} RMS\n({p2p:.0f} P2P)",
                    ha="center",
                    va="bottom",
                    fontsize=8.0,
                )
        ax.set_xticks(pos)
        ax.set_xticklabels(labels)
        ax.set_title("(c) 24 V Holding-Current EMI Summary\n(Raw SF/HYST sweeps in Stage 3)")
        ax.set_ylim(0, max(x_vals + z_vals + [0.1]) * 1.32)
        ax.set_ylabel("Static RMS Noise (counts)")
        ax.grid(True, axis="y", alpha=0.3)
        ax.legend(loc="upper right", fontsize=8.5)

        fname = "fig3_filter_and_emi_tradeoffs.png"
        fig.savefig(out_dir / fname)
        plt.close(fig)
        figs_made.append(fname)
    elif sf_trials or hyst_trials or emi:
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

# ---------------------------------------------------------------------------
# Reproducible CW+CCW 256-bin Fourier LUT calibration & header export
# ---------------------------------------------------------------------------

AS5600_LUT_SIZE = 256
AS5600_LUT_MAGIC = 0x41354C54  # "A5LT"
AS5600_LUT_VERSION = 1


def _wrap_signed_counts(diff: float) -> float:
    return ((diff + 2048.0) % 4096.0) - 2048.0


def _circ_mean_raw(values: list[int]) -> int:
    import numpy as np

    ang = np.asarray(values, dtype=float) * (2.0 * math.pi / COUNTS_PER_REV)
    mean_ang = math.atan2(float(np.mean(np.sin(ang))), float(np.mean(np.cos(ang))))
    return round((mean_ang % (2.0 * math.pi)) * (COUNTS_PER_REV / (2.0 * math.pi))) & 0x0FFF


def _fit_fourier_lut(
    ref_deg: list[float],
    cw_raw: list[int],
    ccw_raw: list[int],
    harmonics: int,
) -> dict[str, Any]:
    """Fit 256-bin Q4 Fourier-smoothed LUT matching MotorControls/Drivers/AS5600/src/as5600_lut.c."""
    import numpy as np

    n = len(ref_deg)
    if n < 16 or n <= 2 * harmonics + 1:
        raise ValueError(f"Need > {2 * harmonics + 1} stops (got {n})")

    # Auto-detect encoder sign
    dot = 0.0
    for i in range(1, n):
        d_ref = ref_deg[i] - ref_deg[i - 1]
        d_raw = _wrap_signed_counts(float((cw_raw[i] & 0xFFF) - (cw_raw[i - 1] & 0xFFF)))
        dot += d_ref * d_raw
    sign = -1 if dot < 0.0 else 1

    meas = np.empty(n, dtype=float)
    hyst_sq = 0.0
    for i in range(n):
        c = float(cw_raw[i] & 0xFFF)
        r = float(ccw_raw[i] & 0xFFF)
        delta = _wrap_signed_counts(r - c)
        hyst_sq += delta * delta
        meas[i] = (c + 0.5 * delta) % COUNTS_PER_REV

    ref_cnt = np.asarray(ref_deg, dtype=float) * (COUNTS_PER_REV / 360.0)
    exp = meas[0] + sign * (ref_cnt - ref_cnt[0])
    err = np.array([_wrap_signed_counts(m - e) for m, e in zip(meas, exp)], dtype=float)
    err -= float(np.mean(err))

    # Design matrix in measured-angle space: [1, cos(k*phi), sin(k*phi)]
    phi = meas * (2.0 * math.pi / COUNTS_PER_REV)
    cols = [np.ones(n, dtype=float)]
    for k in range(1, harmonics + 1):
        cols.append(np.cos(k * phi))
        cols.append(np.sin(k * phi))
    design = np.column_stack(cols)
    coeff, *_ = np.linalg.lstsq(design, err, rcond=None)

    # Bake 256-entry Q4 table (0, 16, ..., 4080)
    offset_q4: list[int] = []
    for b in range(AS5600_LUT_SIZE):
        theta = (b * 16.0) * (2.0 * math.pi / COUNTS_PER_REV)
        val = float(coeff[0])
        for k in range(1, harmonics + 1):
            val += float(coeff[2 * k - 1]) * math.cos(k * theta)
            val += float(coeff[2 * k]) * math.sin(k * theta)
        scaled = val * 16.0
        rounded = math.floor(scaled + 0.5) if scaled >= 0.0 else math.ceil(scaled - 0.5)
        offset_q4.append(max(-32768, min(32767, int(rounded))))

    def apply_q4(raw_cnt: int) -> int:
        raw_m = raw_cnt & 0x0FFF
        idx = raw_m >> 4
        nxt = (idx + 1) & 0xFF
        frac = raw_m & 0x0F
        c0 = offset_q4[idx]
        c1 = offset_q4[nxt]
        interp = (c0 << 4) + (c1 - c0) * frac
        corr_q4 = (interp + 8) >> 4 if interp >= 0 else -((-interp + 8) >> 4)
        return ((raw_m << 4) - corr_q4) & 0xFFFF

    def apply_int12(raw_cnt: int) -> int:
        q4 = apply_q4(raw_cnt)
        return ((q4 + 8) >> 4) & 0x0FFF

    # Strict monotonicity check across all 4096 counts (Q4 and int12)
    min_step_q4 = 65536
    min_step_int = 4096
    for raw_i in range(4096):
        a0 = apply_q4(raw_i)
        a1 = apply_q4((raw_i + 1) & 0x0FFF)
        dq4 = ((a1 - a0 + 32768) % 65536) - 32768
        if dq4 < min_step_q4:
            min_step_q4 = dq4
        i0 = apply_int12(raw_i)
        i1 = apply_int12((raw_i + 1) & 0x0FFF)
        di = ((i1 - i0 + 2048) % 4096) - 2048
        if di < min_step_int:
            min_step_int = di

    corr_int = np.array([apply_int12(round(m) & 0xFFF) for m in meas], dtype=float)
    corr_q4 = np.array([apply_q4(round(m) & 0xFFF) / 16.0 for m in meas], dtype=float)
    e_after_int = np.array([_wrap_signed_counts(ci - ex) for ci, ex in zip(corr_int, exp)])
    e_after_int -= float(np.mean(e_after_int))
    e_after_q4 = np.array([_wrap_signed_counts(cq - ex) for cq, ex in zip(corr_q4, exp)])
    e_after_q4 -= float(np.mean(e_after_q4))

    b_p2p_deg = float(np.max(err) - np.min(err)) * DEG_PER_COUNT
    b_rms_deg = float(np.sqrt(np.mean(err**2))) * DEG_PER_COUNT
    ai_p2p_deg = float(np.max(e_after_int) - np.min(e_after_int)) * DEG_PER_COUNT
    ai_rms_deg = float(np.sqrt(np.mean(e_after_int**2))) * DEG_PER_COUNT
    aq_p2p_deg = float(np.max(e_after_q4) - np.min(e_after_q4)) * DEG_PER_COUNT
    aq_rms_deg = float(np.sqrt(np.mean(e_after_q4**2))) * DEG_PER_COUNT
    hyst_rms_deg = math.sqrt(hyst_sq / n) * DEG_PER_COUNT

    inl_before_mdeg = round(b_p2p_deg * 1000.0)
    inl_after_mdeg = round(ai_p2p_deg * 1000.0)
    packed = struct.pack(
        "<IHBBII256h",
        AS5600_LUT_MAGIC,
        AS5600_LUT_VERSION,
        harmonics,
        1,
        inl_before_mdeg,
        inl_after_mdeg,
        *offset_q4,
    )
    crc32 = zlib.crc32(packed) & 0xFFFFFFFF

    return {
        "harmonics": harmonics,
        "detected_sign": sign,
        "offset_q4": offset_q4,
        "inl_before_p2p_deg": b_p2p_deg,
        "inl_before_rms_deg": b_rms_deg,
        "inl_after_int_p2p_deg": ai_p2p_deg,
        "inl_after_int_rms_deg": ai_rms_deg,
        "inl_after_q4_p2p_deg": aq_p2p_deg,
        "inl_after_q4_rms_deg": aq_rms_deg,
        "fwd_rev_hyst_rms_deg": hyst_rms_deg,
        "inl_before_p2p_mdeg": inl_before_mdeg,
        "inl_after_p2p_mdeg": inl_after_mdeg,
        "crc32": crc32,
        "min_step_q4": min_step_q4,
        "min_step_int": min_step_int,
        "monotone_q4": min_step_q4 > 0,
        "monotone_int": min_step_int >= 0,
        "e_before_deg": (err * DEG_PER_COUNT).tolist(),
        "e_after_int_deg": (e_after_int * DEG_PER_COUNT).tolist(),
        "e_after_q4_deg": (e_after_q4 * DEG_PER_COUNT).tolist(),
        "apply_int12": apply_int12,
        "meas": meas,
        "exp": exp,
    }


def _format_c_lut_entry(sym_name: str, fit: dict[str, Any], axis_label: str) -> str:
    lines = [
        f"/* {axis_label}: H={fit['harmonics']}, INL P2P {fit['inl_before_p2p_deg']:.3f} deg -> "
        f"{fit['inl_after_int_p2p_deg']:.3f} deg (CRC32=0x{fit['crc32']:08X}) */",
        f"static const as5600_lut_t {sym_name} = {{",
        "    .magic = AS5600_LUT_MAGIC,",
        "    .version = AS5600_LUT_VERSION,",
        f"    .harmonics = UINT8_C({fit['harmonics']}),",
        "    .valid = UINT8_C(1),",
        f"    .inl_before_p2p_mdeg = UINT32_C({fit['inl_before_p2p_mdeg']}),",
        f"    .inl_after_p2p_mdeg = UINT32_C({fit['inl_after_p2p_mdeg']}),",
        "    .offset_q4 = {",
    ]
    vals = fit["offset_q4"]
    for row in range(0, AS5600_LUT_SIZE, 16):
        chunk = ", ".join(f"{v:4d}" for v in vals[row : row + 16])
        lines.append(f"        {chunk},")
    lines.extend(
        [
            "    },",
            f"    .crc32 = UINT32_C(0x{fit['crc32']:08X}),",
            "};",
        ]
    )
    return "\n".join(lines)


def cmd_calibrate_lut(args: argparse.Namespace) -> int:
    """Build reproducible CW+CCW 256-bin LUTs, validate monotonicity + 50/50 CV, and export C header/plot/JSON."""
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import numpy as np

    rec_dir = Path(args.dir)
    csv_path = rec_dir / "phase1a_rotation_360.csv"
    if not csv_path.exists():
        raise FileNotFoundError(f"Missing {csv_path}")

    harmonics = int(args.harmonics)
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

    fig, axes = plt.subplots(2, 2, figsize=(12.5, 7.5), dpi=180)
    summary: dict[str, Any] = {
        "source_csv": str(csv_path).replace("\\", "/"),
        "harmonics": harmonics,
        "axes": {},
    }
    fits: dict[str, dict[str, Any]] = {}

    for row_idx, ax in enumerate(("x", "z")):
        degs = sorted(rows_by_axis[ax].keys())
        cw = [_circ_mean_raw(rows_by_axis[ax][d]["fwd"]) for d in degs]
        ccw = [_circ_mean_raw(rows_by_axis[ax][d]["rev"]) for d in degs]
        fit = _fit_fourier_lut(degs, cw, ccw, harmonics)
        if not fit["monotone_q4"] or not fit["monotone_int"]:
            raise RuntimeError(
                f"Axis {ax}: LUT violated monotonicity "
                f"(min_step_q4={fit['min_step_q4']}, min_step_int={fit['min_step_int']})"
            )

        # 50/50 held-out cross-validation: fit on even stops, score on unseen odd stops
        even_idx = list(range(0, len(degs), 2))
        odd_idx = list(range(1, len(degs), 2))
        fit_cv = _fit_fourier_lut(
            [degs[i] for i in even_idx],
            [cw[i] for i in even_idx],
            [ccw[i] for i in even_idx],
            harmonics,
        )
        corr_odd = np.array(
            [fit_cv["apply_int12"](round(fit["meas"][i]) & 0xFFF) for i in odd_idx],
            dtype=float,
        )
        e_odd = np.array(
            [_wrap_signed_counts(ci - fit["exp"][i]) for ci, i in zip(corr_odd, odd_idx)]
        )
        e_odd -= float(np.mean(e_odd))
        cv_p2p_deg = float(np.max(e_odd) - np.min(e_odd)) * DEG_PER_COUNT
        cv_rms_deg = float(np.sqrt(np.mean(e_odd**2))) * DEG_PER_COUNT

        mm_per_deg = MM_PER_REV[ax] / 360.0
        fits[ax] = fit
        summary["axes"][ax] = {
            "n_stops": len(degs),
            "detected_sign": fit["detected_sign"],
            "inl_before_p2p_deg": round(fit["inl_before_p2p_deg"], 4),
            "inl_before_rms_deg": round(fit["inl_before_rms_deg"], 4),
            "inl_before_half_mm": round(0.5 * fit["inl_before_p2p_deg"] * mm_per_deg, 5),
            "inl_after_int_p2p_deg": round(fit["inl_after_int_p2p_deg"], 4),
            "inl_after_int_rms_deg": round(fit["inl_after_int_rms_deg"], 4),
            "inl_after_int_half_mm": round(0.5 * fit["inl_after_int_p2p_deg"] * mm_per_deg, 5),
            "inl_after_q4_p2p_deg": round(fit["inl_after_q4_p2p_deg"], 4),
            "inl_after_q4_rms_deg": round(fit["inl_after_q4_rms_deg"], 4),
            "reduction_p2p_x": round(
                fit["inl_before_p2p_deg"] / max(fit["inl_after_int_p2p_deg"], 1e-6), 2
            ),
            "heldout_cv_p2p_deg": round(cv_p2p_deg, 4),
            "heldout_cv_rms_deg": round(cv_rms_deg, 4),
            "fwd_rev_hyst_rms_deg": round(fit["fwd_rev_hyst_rms_deg"], 4),
            "monotone_q4": fit["monotone_q4"],
            "monotone_int": fit["monotone_int"],
            "min_step_q4": fit["min_step_q4"],
            "crc32_hex": f"0x{fit['crc32']:08X}",
        }
        print(
            f"[LUT {ax.upper()}] H={harmonics}: "
            f"Before {fit['inl_before_p2p_deg']:.3f} deg -> After(int12) {fit['inl_after_int_p2p_deg']:.3f} deg "
            f"({summary['axes'][ax]['reduction_p2p_x']:.1f}x, CV={cv_p2p_deg:.3f} deg, "
            f"Hyst={fit['fwd_rev_hyst_rms_deg']:.3f} deg, CRC=0x{fit['crc32']:08X}, monotone=OK)"
        )

        e_b = np.asarray(fit["e_before_deg"])
        e_ai = np.asarray(fit["e_after_int_deg"])
        e_aq = np.asarray(fit["e_after_q4_deg"])

        ax0 = axes[row_idx, 0]
        ax0.plot(degs, e_b, "o-", color="#d62728", lw=1.6, ms=3, label=f"Before LUT (P2P={np.ptp(e_b):.2f}°)")
        ax0.plot(degs, e_ai, "s-", color="#1f77b4", lw=1.6, ms=3, label=f"After C LUT int12 (P2P={np.ptp(e_ai):.2f}°)")
        ax0.plot(degs, e_aq, "--", color="#2ca02c", lw=1.3, label=f"After C LUT Q4 (P2P={np.ptp(e_aq):.2f}°)")
        ax0.axhline(0, color="gray", lw=0.7, ls=":")
        ax0.set_title(f"{ax.upper()}-Axis 360° INL: Before vs After 256-Bin LUT (H={harmonics})")
        ax0.set_xlabel("Commanded Rotor Angle (deg)")
        ax0.set_ylabel("Angular Residual e(θ) (deg)")
        ax0.grid(True, alpha=0.3)
        ax0.legend(fontsize=8.5)

        ax1 = axes[row_idx, 1]
        fft_b = np.abs(np.fft.rfft(e_b)) * 2.0 / len(e_b)
        fft_a = np.abs(np.fft.rfft(e_ai)) * 2.0 / len(e_ai)
        ks = np.arange(1, 9)
        w = 0.36
        ax1.bar(ks - w / 2, fft_b[1:9], width=w, color="#d62728", alpha=0.85, label="Before LUT")
        ax1.bar(ks + w / 2, fft_a[1:9], width=w, color="#1f77b4", alpha=0.85, label="After C LUT (int12)")
        ax1.set_title(f"{ax.upper()}-Axis Spatial Harmonics (H1-H8)")
        ax1.set_xlabel("Spatial Harmonic Order (cycles / rev)")
        ax1.set_ylabel("Amplitude (deg)")
        ax1.set_xticks(ks)
        ax1.grid(True, axis="y", alpha=0.3)
        ax1.legend(fontsize=8.5)

    plt.tight_layout()
    out_plot = Path(args.out_plot) if args.out_plot else rec_dir / "fig_lut_calibration_sim.png"
    out_plot.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_plot, dpi=180)
    plt.close(fig)
    print(f"[LUT] Wrote plot: {out_plot}")

    out_json = Path(args.out_json) if args.out_json else rec_dir / "lut_calibration_sim.json"
    out_json.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    print(f"[LUT] Wrote JSON: {out_json}")

    if args.out_header:
        out_hdr = Path(args.out_header)
        out_hdr.parent.mkdir(parents=True, exist_ok=True)
        header_text = "\n".join(
            [
                "/* Auto-generated by MotorControls/MotionFirmware/tools/as5600_magnet_study.py calibrate-lut",
                f" * Source: {summary['source_csv']} (H={harmonics})",
                " * Do not hand-edit; regenerate from the bench CSV.",
                " */",
                "#ifndef AS5600_LUT_DATA_H",
                "#define AS5600_LUT_DATA_H",
                "",
                '#include "as5600_lut.h"',
                "",
                _format_c_lut_entry("AS5600_STAGE3_LUT_X", fits["x"], "X-axis Stage 3 (AGC=36-38)"),
                "",
                _format_c_lut_entry("AS5600_STAGE3_LUT_Z", fits["z"], "Z-axis Stage 3 (AGC=73)"),
                "",
                "#endif /* AS5600_LUT_DATA_H */",
                "",
            ]
        )
        out_hdr.write_text(header_text, encoding="utf-8")
        print(f"[LUT] Wrote C header: {out_hdr}")
    return 0


# ---------------------------------------------------------------------------
# Reproducible observer simulation (mirror of MotorControls/Drivers/AS5600/src/as5600_observer.c)
# ---------------------------------------------------------------------------

OBS_MIN_DT_S = 1.0e-5
OBS_MAX_DT_S = 0.25
OBS_NOMINAL_DT_S = 0.001
OBS_BW_SWEEP_HZ = (10.0, 15.0, 20.0, 30.0, 50.0)
OBS_HEADLINE_BW_HZ = 20.0
OBS_WARMUP_SAMPLES = 100

# Synthetic trapezoidal profile (fast_2.5rps from phase1b_multispeed_repeatability.csv)
SIM_V_PEAK_RPS = 2.5
SIM_ACCEL_RPS2 = 5.0
SIM_DISTANCE_REV = 2.0  # long enough to include a 0.3 s cruise plateau at 2.5 rev/s
SIM_REST_S = 0.2
SIM_RATE_HZ = 1000.0


def _obs_wrap_counts(diff: float) -> float:
    """Mirror of wrap_pm_half_rev(): modulo into [-2048, +2048)."""
    return diff - COUNTS_PER_REV * math.floor((diff + 2048.0) / COUNTS_PER_REV)


class _ObserverMirror:
    """Python mirror of as5600_observer_t (float64 instead of float32)."""

    def __init__(self, bandwidth_hz: float, nominal_dt_s: float = OBS_NOMINAL_DT_S) -> None:
        self.omega_n = 2.0 * math.pi * bandwidth_hz
        self.turns = 0
        self.pos_frac = 0.0
        self.vel_cps = 0.0
        self.seeded = False
        self.alpha = 0.0
        self.beta_over_dt = 0.0
        self.cached_dt = 0.0
        self._update_gains(nominal_dt_s)

    def _update_gains(self, dt_s: float) -> None:
        p = math.exp(-self.omega_n * dt_s)
        self.alpha = 1.0 - p * p
        self.beta_over_dt = (1.0 - p) * (1.0 - p) / dt_s
        self.cached_dt = dt_s

    def update(self, raw_counts: int, dt_s: float, accel_ff_cps2: float = 0.0) -> None:
        meas = float(raw_counts & 0x0FFF)
        if not self.seeded:
            self.turns = 0
            self.pos_frac = meas
            self.vel_cps = 0.0
            self.seeded = True
            if abs(dt_s - self.cached_dt) > 1.0e-7:
                self._update_gains(dt_s)
            return
        if abs(dt_s - self.cached_dt) > 1.0e-7:
            self._update_gains(dt_s)
        pos_pred = self.pos_frac + self.vel_cps * dt_s + 0.5 * accel_ff_cps2 * dt_s * dt_s
        vel_pred = self.vel_cps + accel_ff_cps2 * dt_s
        err = _obs_wrap_counts(meas - pos_pred)
        pos_new = pos_pred + self.alpha * err
        self.vel_cps = vel_pred + self.beta_over_dt * err
        carry = math.floor(pos_new / COUNTS_PER_REV)
        self.turns += carry
        self.pos_frac = pos_new - carry * COUNTS_PER_REV


def _run_observer(raw: Any, dt_s: Any, bandwidth_hz: float, accel_cps2: Any = None) -> Any:
    """Return observer velocity (counts/s) for each sample; sample 0 seeds the observer."""
    import numpy as np

    obs = _ObserverMirror(bandwidth_hz)
    out = np.zeros(len(raw), dtype=float)
    for k in range(len(raw)):
        a_ff = 0.0 if accel_cps2 is None else float(accel_cps2[k])
        obs.update(int(raw[k]), float(dt_s[k]), a_ff)
        out[k] = obs.vel_cps
    return out


def _finite_diff_cps(raw: Any, dt_s: Any) -> Any:
    import numpy as np

    diff = np.diff(np.asarray(raw, dtype=float))
    diff = diff - COUNTS_PER_REV * np.floor((diff + 2048.0) / COUNTS_PER_REV)
    out = np.zeros(len(raw), dtype=float)
    out[1:] = diff / np.asarray(dt_s, dtype=float)[1:]
    return out


def _load_observer_samples(path: Path) -> dict[str, dict[str, Any]]:
    """Load enc_noise sample records per axis (largest trial), tolerant of truncated JSONL lines."""
    import numpy as np

    per_axis: dict[str, dict[Any, list[tuple[int, int]]]] = {}
    n_bad = 0
    with path.open("r", encoding="utf-8", errors="replace") as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            try:
                rec = json.loads(line)
            except json.JSONDecodeError:
                n_bad += 1
                continue
            if not isinstance(rec, dict) or rec.get("kind") != "sample":
                continue
            axis = rec.get("axis")
            if axis not in ("x", "z") or "t_us" not in rec or "raw" not in rec:
                continue
            per_axis.setdefault(axis, {}).setdefault(rec.get("trial_id"), []).append(
                (int(rec["t_us"]), int(rec["raw"]) & 0x0FFF)
            )
    out: dict[str, dict[str, Any]] = {}
    for axis, trials in per_axis.items():
        trial_id, rows = max(trials.items(), key=lambda kv: len(kv[1]))
        t_us = np.array([r[0] for r in rows], dtype=np.int64)
        raw = np.array([r[1] for r in rows], dtype=np.int64)
        dt_s = np.full(len(rows), OBS_NOMINAL_DT_S, dtype=float)
        n_fallback = 0
        for k in range(1, len(rows)):
            d = (int(t_us[k]) - int(t_us[k - 1])) * 1.0e-6
            if d <= 0.0 or d < OBS_MIN_DT_S or d > OBS_MAX_DT_S:
                n_fallback += 1
            else:
                dt_s[k] = d
        out[axis] = {
            "trial_id": trial_id,
            "t_us": t_us,
            "raw": raw,
            "dt_s": dt_s,
            "n_dt_fallback": n_fallback,
            "n_skipped_lines": n_bad,
        }
    return out


def _standstill_stats(
    axis: str, raw: Any, dt_s: Any
) -> tuple[dict[str, Any], dict[str, Any]]:
    """Return (JSON-able stats, velocity traces in deg/s) for one axis standstill capture."""
    import numpy as np

    mm_per_deg = MM_PER_REV[axis] / 360.0
    cps_to_dps = DEG_PER_COUNT
    sl = slice(OBS_WARMUP_SAMPLES, None)

    def stats(v_cps: Any) -> dict[str, float]:
        v_dps = np.asarray(v_cps, dtype=float)[sl] * cps_to_dps
        rms = float(np.sqrt(np.mean(v_dps**2)))
        peak = float(np.max(np.abs(v_dps)))
        return {
            "rms_dps": rms,
            "rms_mmps": rms * mm_per_deg,
            "peak_dps": peak,
            "peak_mmps": peak * mm_per_deg,
        }

    fd_cps = _finite_diff_cps(raw, dt_s)
    traces: dict[str, Any] = {"fd": fd_cps * cps_to_dps}
    fd_stats = stats(fd_cps)
    obs_stats: dict[str, Any] = {}
    for bw in OBS_BW_SWEEP_HZ:
        v_cps = _run_observer(raw, dt_s, bw)
        traces[f"pll_{bw:g}"] = v_cps * cps_to_dps
        s = stats(v_cps)
        s["rms_suppression_x"] = fd_stats["rms_dps"] / s["rms_dps"]
        s["peak_suppression_x"] = fd_stats["peak_dps"] / s["peak_dps"]
        obs_stats[f"{bw:g}"] = s
    raw_f = np.asarray(raw, dtype=float)
    ref = float(raw_f[0])
    mean_counts = ref + float(np.mean([_obs_wrap_counts(float(r) - ref) for r in raw_f]))
    spread = [_obs_wrap_counts(float(r) - mean_counts) for r in raw_f]
    stats_out = {
        "n_samples": len(raw_f),
        "warmup_samples_discarded": OBS_WARMUP_SAMPLES,
        "raw_std_counts": float(np.std(spread)),
        "raw_peak_to_peak_counts": float(np.max(raw_f) - np.min(raw_f)),
        "dt_ms_mean": float(np.mean(dt_s[1:]) * 1e3),
        "dt_ms_min": float(np.min(dt_s[1:]) * 1e3),
        "dt_ms_max": float(np.max(dt_s[1:]) * 1e3),
        "raw_finite_difference": fd_stats,
        "pll": obs_stats,
    }
    return stats_out, traces


def _trapezoid_profile(t: Any) -> tuple[Any, Any, Any, dict[str, float]]:
    """True position (rev), velocity (rev/s), acceleration (rev/s^2) of 0->v->0 trapezoid with rest padding."""
    import numpy as np

    v, a, dist = SIM_V_PEAK_RPS, SIM_ACCEL_RPS2, SIM_DISTANCE_REV
    t_acc = v / a
    d_acc = 0.5 * a * t_acc**2
    t_cruise = (dist - 2.0 * d_acc) / v
    if t_cruise < 0.0:
        raise ValueError("SIM_DISTANCE_REV too short for a trapezoid at SIM_V_PEAK_RPS")
    t0 = SIM_REST_S
    t1 = t0 + t_acc
    t2 = t1 + t_cruise
    t3 = t2 + t_acc
    tt = np.asarray(t, dtype=float)
    pos = np.zeros_like(tt)
    vel = np.zeros_like(tt)
    acc = np.zeros_like(tt)
    m = (tt >= t0) & (tt < t1)
    pos[m] = 0.5 * a * (tt[m] - t0) ** 2
    vel[m] = a * (tt[m] - t0)
    acc[m] = a
    m = (tt >= t1) & (tt < t2)
    pos[m] = d_acc + v * (tt[m] - t1)
    vel[m] = v
    m = (tt >= t2) & (tt < t3)
    tau = tt[m] - t2
    pos[m] = d_acc + v * t_cruise + v * tau - 0.5 * a * tau**2
    vel[m] = v - a * tau
    acc[m] = -a
    pos[tt >= t3] = dist
    return pos, vel, acc, {"t_accel_start": t0, "t_cruise_start": t1, "t_decel_start": t2, "t_decel_end": t3}


def _ramp_metrics(
    axis: str, t: Any, v_est_dps: Any, v_true_dps: Any, ph: dict[str, float]
) -> dict[str, float]:
    import numpy as np

    mm_per_deg = MM_PER_REV[axis] / 360.0
    err = v_est_dps - v_true_dps
    mov = (t >= ph["t_accel_start"]) & (t < ph["t_decel_end"])
    # Accel plateau: skip the first 0.1 s of settling after the acceleration step.
    acc_m = (t >= ph["t_accel_start"] + 0.1) & (t < ph["t_cruise_start"])
    dec_m = (t >= ph["t_decel_start"] + 0.1) & (t < ph["t_decel_end"])
    rms = float(np.sqrt(np.mean(err[mov] ** 2)))
    peak = float(np.max(np.abs(err[mov])))
    lag_acc = float(np.mean(err[acc_m]))
    lag_dec = float(np.mean(err[dec_m]))
    return {
        "rms_err_dps": rms,
        "rms_err_mmps": rms * mm_per_deg,
        "peak_abs_err_dps": peak,
        "peak_abs_err_mmps": peak * mm_per_deg,
        "mean_err_accel_plateau_dps": lag_acc,
        "mean_err_accel_plateau_mmps": lag_acc * mm_per_deg,
        "mean_err_decel_plateau_dps": lag_dec,
        "mean_err_decel_plateau_mmps": lag_dec * mm_per_deg,
    }


def _simulate_ramp(axis: str, noise_counts: Any) -> tuple[dict[str, Any], dict[str, Any]]:
    import numpy as np

    dt = 1.0 / SIM_RATE_HZ
    _, _, _, ph = _trapezoid_profile(np.zeros(1))
    n = round((ph["t_decel_end"] + SIM_REST_S) * SIM_RATE_HZ) + 1
    t = np.arange(n) * dt
    pos_rev, vel_rps, _, ph = _trapezoid_profile(t)
    # Feedforward acceleration applies over (t[k-1], t[k]]: sample the command at the interval midpoint.
    _, _, acc_mid_rps2, _ = _trapezoid_profile(t - 0.5 * dt)
    acc_cps2 = acc_mid_rps2 * COUNTS_PER_REV
    dt_arr = np.full(n, dt, dtype=float)
    v_true_dps = vel_rps * 360.0

    # Real standstill noise (zero-mean circular deviation) injected sequentially, repeating if too short.
    noise = np.asarray(noise_counts, dtype=float)
    noise = np.resize(noise, n)
    true_counts = pos_rev * COUNTS_PER_REV
    variants = {
        "noisy": np.round(true_counts + noise).astype(np.int64) & 0x0FFF,
        "noise_free": np.round(true_counts).astype(np.int64) & 0x0FFF,
    }
    res: dict[str, Any] = {}
    traces: dict[str, Any] = {"t": t, "true_dps": v_true_dps}
    for label, raw in variants.items():
        fd = _finite_diff_cps(raw, dt_arr) * DEG_PER_COUNT
        no_ff = _run_observer(raw, dt_arr, OBS_HEADLINE_BW_HZ) * DEG_PER_COUNT
        with_ff = _run_observer(raw, dt_arr, OBS_HEADLINE_BW_HZ, acc_cps2) * DEG_PER_COUNT
        res[label] = {
            "raw_finite_difference": _ramp_metrics(axis, t, fd, v_true_dps, ph),
            "pll_no_ff": _ramp_metrics(axis, t, no_ff, v_true_dps, ph),
            "pll_with_ff": _ramp_metrics(axis, t, with_ff, v_true_dps, ph),
        }
        if label == "noisy":
            traces.update({"fd_dps": fd, "no_ff_dps": no_ff, "ff_dps": with_ff})
    lag_no = res["noisy"]["pll_no_ff"]["mean_err_accel_plateau_dps"]
    lag_ff = res["noisy"]["pll_with_ff"]["mean_err_accel_plateau_dps"]
    res["accel_plateau_lag_reduction_x"] = abs(lag_no) / max(abs(lag_ff), 1e-12)
    res["profile"] = {
        "axis_for_mm_per_s": axis,
        "v_peak_rps": SIM_V_PEAK_RPS,
        "accel_rps2": SIM_ACCEL_RPS2,
        "distance_rev": SIM_DISTANCE_REV,
        "rest_pad_s": SIM_REST_S,
        "rate_hz": SIM_RATE_HZ,
        "bandwidth_hz": OBS_HEADLINE_BW_HZ,
        "phases_s": ph,
        "n_samples": int(n),
    }
    return res, traces


def cmd_simulate_observer(args: argparse.Namespace) -> int:
    """Compare raw finite-difference velocity vs the 2nd-order PLL observer on real 1 kHz noise + a synthetic ramp."""
    import matplotlib
    import numpy as np

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    rec_dir = Path(args.dir)
    src = rec_dir / "phase2c_1khz_broadband_events.jsonl"
    out_plot = Path(args.out_plot) if args.out_plot else rec_dir / "fig_observer_sim.png"
    out_json = Path(args.out_json) if args.out_json else rec_dir / "observer_sim.json"
    data = _load_observer_samples(src)
    for ax_name in ("x", "z"):
        if ax_name not in data or len(data[ax_name]["raw"]) <= OBS_WARMUP_SAMPLES + 1:
            raise SystemExit(f"[OBS] {src} has no usable {ax_name.upper()} sample records")

    standstill: dict[str, Any] = {}
    still_traces: dict[str, Any] = {}
    for ax_name in ("x", "z"):
        d = data[ax_name]
        st, tr = _standstill_stats(ax_name, d["raw"], d["dt_s"])
        st.update(
            {
                "trial_id": d["trial_id"],
                "n_dt_fallback_0p001s": int(d["n_dt_fallback"]),
                "n_malformed_jsonl_lines_skipped": int(d["n_skipped_lines"]),
            }
        )
        standstill[ax_name] = st
        still_traces[ax_name] = tr

    # Stage 3 noise sequence for ramp injection: zero-mean circular deviation of X standstill raw counts.
    xr = data["x"]["raw"].astype(float)
    ref = xr[0]
    dev = np.array([_obs_wrap_counts(float(r) - ref) for r in xr])
    noise_x = dev - float(np.mean(dev))
    ramp, ramp_tr = _simulate_ramp("x", noise_x)

    result = {
        "schema_version": 1,
        "source": str(src.as_posix()),
        "observer": {
            "model": "critically damped alpha-beta (exact z-domain), mirror of as5600_observer.c (float64)",
            "alpha": "1 - p^2",
            "beta_over_dt": "(1 - p)^2 / dt",
            "p": "exp(-2*pi*f_bw*dt)",
            "wrap_counts": "[-2048, +2048)",
            "bandwidths_hz": list(OBS_BW_SWEEP_HZ),
            "dt_fallback_s": OBS_NOMINAL_DT_S,
            "dt_valid_range_s": [OBS_MIN_DT_S, OBS_MAX_DT_S],
        },
        "mm_per_rev": MM_PER_REV,
        "standstill_1khz": standstill,
        "trapezoid_2p5rps": ramp,
    }
    out_json.parent.mkdir(parents=True, exist_ok=True)
    out_json.write_text(json.dumps(result, indent=2), encoding="utf-8")
    print(f"[OBS] Wrote JSON: {out_json}")

    # ---- Figure ----------------------------------------------------------------
    c_fd, c_pll, c_ff, c_true = "#9aa0a6", "#1f77b4", "#2ca02c", "#111111"
    fig, axs = plt.subplots(2, 2, figsize=(14, 9.5))

    ax = axs[0, 0]
    tx = (data["x"]["t_us"] - data["x"]["t_us"][0]) * 1e-6
    ax.plot(tx, still_traces["x"]["fd"], color=c_fd, lw=0.6, label="Raw 1-sample FD")
    ax.plot(tx, still_traces["x"][f"pll_{OBS_HEADLINE_BW_HZ:g}"], color=c_pll, lw=1.2, label="PLL 20 Hz")
    fdx = standstill["x"]["raw_finite_difference"]
    plx = standstill["x"]["pll"][f"{OBS_HEADLINE_BW_HZ:g}"]
    ax.set_title("X-axis 1 kHz standstill velocity")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Velocity (deg/s)")
    ax.text(
        0.02,
        0.97,
        f"RMS: FD {fdx['rms_dps']:.1f} -> PLL {plx['rms_dps']:.2f} deg/s ({plx['rms_suppression_x']:.0f}x)\n"
        f"Peak: FD {fdx['peak_dps']:.0f} -> PLL {plx['peak_dps']:.1f} deg/s",
        transform=ax.transAxes,
        va="top",
        fontsize=9,
        bbox={"boxstyle": "round", "fc": "white", "ec": "#cccccc", "alpha": 0.9},
    )
    ax.set_ylim(-1.5 * fdx["peak_dps"], 1.1 * fdx["peak_dps"])
    ax.grid(True, alpha=0.3)
    ax.legend(loc="lower right", fontsize=9)

    ax = axs[0, 1]
    bws = list(OBS_BW_SWEEP_HZ)
    for ax_name, col, mk in (("x", "#d62728", "o"), ("z", "#1f77b4", "s")):
        st = standstill[ax_name]
        ax.plot(
            bws,
            [st["pll"][f"{b:g}"]["rms_dps"] for b in bws],
            color=col,
            marker=mk,
            lw=1.8,
            label=f"{ax_name.upper()} PLL",
        )
        ax.axhline(
            st["raw_finite_difference"]["rms_dps"],
            color=col,
            ls="--",
            lw=1.2,
            label=f"{ax_name.upper()} Raw FD ({st['raw_finite_difference']['rms_dps']:.1f})",
        )
    ax.set_yscale("log")
    ax.set_xticks(bws)
    ax.set_title("Standstill velocity RMS vs observer bandwidth")
    ax.set_xlabel("Observer bandwidth f_bw (Hz)")
    ax.set_ylabel("RMS velocity (deg/s, log)")
    ax.grid(True, which="both", alpha=0.3)
    ax.legend(fontsize=9)

    ax = axs[1, 0]
    tr = ramp_tr
    ax.plot(tr["t"], tr["fd_dps"], color=c_fd, lw=0.6, label="Raw 1-sample FD")
    ax.plot(tr["t"], tr["no_ff_dps"], color=c_pll, lw=1.3, label="PLL 20 Hz (no a_ff)")
    ax.plot(tr["t"], tr["ff_dps"], color=c_ff, lw=1.3, label="PLL 20 Hz + a_ff")
    ax.plot(tr["t"], tr["true_dps"], color=c_true, lw=1.2, ls="--", label="True")
    ax.set_title("Trapezoidal 2.5 rev/s ramp (a = 5 rev/s$^2$) with injected real noise")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Velocity (deg/s)")
    ax.grid(True, alpha=0.3)
    ax.legend(loc="upper right", fontsize=9)

    ax = axs[1, 1]
    ax.plot(tr["t"], tr["no_ff_dps"] - tr["true_dps"], color=c_pll, lw=1.2, label="PLL 20 Hz (no a_ff)")
    ax.plot(tr["t"], tr["ff_dps"] - tr["true_dps"], color=c_ff, lw=1.2, label="PLL 20 Hz + a_ff")
    ax.axhline(0.0, color=c_true, lw=0.8)
    nm = ramp["noisy"]["pll_no_ff"]
    wf = ramp["noisy"]["pll_with_ff"]
    ax.text(
        0.02,
        0.03,
        f"Accel-plateau mean err: no a_ff {nm['mean_err_accel_plateau_dps']:.1f} deg/s "
        f"({nm['mean_err_accel_plateau_mmps']:.2f} mm/s)\n"
        f"with a_ff {wf['mean_err_accel_plateau_dps']:.1f} deg/s "
        f"({wf['mean_err_accel_plateau_mmps']:.2f} mm/s)",
        transform=ax.transAxes,
        va="bottom",
        fontsize=9,
        bbox={"boxstyle": "round", "fc": "white", "ec": "#cccccc", "alpha": 0.9},
    )
    ax.set_ylim(-48.0, 42.0)
    ax.set_title("Ramp velocity tracking error (est - true)")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Velocity error (deg/s)")
    ax.grid(True, alpha=0.3)
    ax.legend(loc="upper left", fontsize=9)

    fig.suptitle("AS5600 2nd-order PLL observer simulation (real 1 kHz Stage 3 noise)", fontsize=13)
    fig.tight_layout()
    out_plot.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_plot, dpi=180)
    plt.close(fig)
    print(f"[OBS] Wrote plot: {out_plot}")

    for ax_name in ("x", "z"):
        st = standstill[ax_name]
        fd = st["raw_finite_difference"]
        print(
            f"[OBS] {ax_name.upper()} standstill FD: RMS {fd['rms_dps']:.2f} deg/s ({fd['rms_mmps']:.3f} mm/s), "
            f"peak {fd['peak_dps']:.1f} deg/s ({fd['peak_mmps']:.3f} mm/s)"
        )
        for b in bws:
            s = st["pll"][f"{b:g}"]
            print(
                f"[OBS]   PLL {b:g} Hz: RMS {s['rms_dps']:.3f} deg/s ({s['rms_mmps']:.4f} mm/s) "
                f"[{s['rms_suppression_x']:.1f}x], peak {s['peak_dps']:.2f} deg/s "
                f"({s['peak_mmps']:.4f} mm/s) [{s['peak_suppression_x']:.1f}x]"
            )
    print(
        f"[OBS] Ramp accel-plateau lag: no a_ff {nm['mean_err_accel_plateau_dps']:.2f} deg/s -> "
        f"a_ff {wf['mean_err_accel_plateau_dps']:.2f} deg/s ({ramp['accel_plateau_lag_reduction_x']:.1f}x)"
    )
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

    pl = sub.add_parser(
        "calibrate-lut",
        help="Fit reproducible CW+CCW 256-bin LUTs, verify monotonicity + 50/50 CV, and export C header/plot/JSON",
    )
    pl.add_argument("--dir", required=True, help="Record directory containing phase1a_rotation_360.csv")
    pl.add_argument("--harmonics", type=int, default=6, choices=range(1, 9))
    pl.add_argument("--out-header", default="", help="Optional C header output path (as5600_lut_data.h)")
    pl.add_argument("--out-plot", default="", help="Optional PNG plot output path")
    pl.add_argument("--out-json", default="", help="Optional JSON metrics output path")

    po = sub.add_parser(
        "simulate-observer",
        help="Simulate 2nd-order PLL observer vs raw finite-difference on real 1 kHz noise and a 2.5 rev/s ramp",
    )
    po.add_argument("--dir", required=True, help="Record directory containing phase2c_1khz_broadband_events.jsonl")
    po.add_argument("--out-plot", default="", help="PNG output path (default: <dir>/fig_observer_sim.png)")
    po.add_argument("--out-json", default="", help="JSON output path (default: <dir>/observer_sim.json)")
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
    if args.subcmd == "calibrate-lut":
        return cmd_calibrate_lut(args)
    if args.subcmd == "simulate-observer":
        return cmd_simulate_observer(args)
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
