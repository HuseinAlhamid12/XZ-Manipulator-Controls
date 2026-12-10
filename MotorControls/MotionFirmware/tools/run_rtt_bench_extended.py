# /// script
# requires-python = ">=3.10"
# dependencies = [
#   "pyserial>=3.5",
#   "numpy>=2.0",
# ]
# ///
"""Extended hands-free workbench 500 Hz SEGGER RTT Channel 1 characterization suite.

Covers the 5 remaining pre-assembly workbench characterizations (zero manual shaft load,
zero UART diagnostic polling):
  Phase E1: Cold-Reset CAL_FLASH Persistence & Boot-Glitch Audit (2x J-Link hardware reset)
  Phase E2: 2D Current-Scaling x Speed SG4 / CS_ACTUAL / VM Map (400..1200 mA x 180..900 deg/s)
  Phase E3: Unloaded Speed / Mid-Band Resonance (30..1800 deg/s) & Acceleration Envelope Sweep
  Phase E4: Dedicated R-Axis (MOTOR2_1 / TIM23) Speed, StealthChop2->SpreadCycle & MSCNT Sweep
  Phase E5: 3-Minute Continuous 3-Axis Thermal Soak & Thermal-Drift Characterization (T, MAG, SG4)

Always restores default parameters, disables RTT Channel 1, and powers all drivers OFF in finally.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import re
import statistics
import subprocess
import time
from pathlib import Path

import numpy as np
import serial
import serial.tools.list_ports

USTEPS_PER_REV = 3200.0
X_MM_PER_REV = 40.0
Z_MM_PER_REV = 8.0
DEG_PER_COUNT = 360.0 / 4096.0
DEG_PER_USTEP = 360.0 / USTEPS_PER_REV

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


def send_cmd(ser: serial.Serial, cmd: str, wait_s: float = 0.08) -> str:
    ser.reset_input_buffer()
    ser.write((cmd + "\r\n").encode("ascii"))
    ser.flush()
    time.sleep(wait_s)
    return ser.read(ser.in_waiting or 1).decode("utf-8", errors="replace")


def drain_serial(ser: serial.Serial, duration_s: float = 0.15) -> str:
    chunks: list[str] = []
    t_end = time.monotonic() + duration_s
    while time.monotonic() < t_end:
        n = ser.in_waiting
        if n > 0:
            chunks.append(ser.read(n).decode("utf-8", errors="replace"))
        else:
            time.sleep(0.02)
    return "".join(chunks)


def parse_rtt_off(resp: str) -> tuple[int, int]:
    sent, drop = 0, 0
    m = re.search(r"sent=(\d+)\s+drop=(\d+)", resp)
    if m:
        sent, drop = int(m.group(1)), int(m.group(2))
    return sent, drop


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
    # Trim any stale pre-reset frames drained from the RTT ring buffer before `rtt 1`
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
            "stale": stale,
        }
    t_ms = np.array([r["t"] for r in rows], dtype=np.float64)
    dts = np.diff(t_ms)
    dur_s = float((t_ms[-1] - t_ms[0]) * 1e-3)
    return {
        "samples": len(rows),
        "fw_sent": fw_sent,
        "fw_drop": fw_drop,
        "stale_rows_ignored": stale,
        "duration_s": round(dur_s, 3),
        "effective_hz": round((len(rows) - 1) / dur_s, 2) if dur_s > 0 else 0.0,
        "dt_median_ms": round(float(np.median(dts)), 3),
        "dt_p95_ms": round(float(np.percentile(dts, 95)), 3),
        "dt_p99_ms": round(float(np.percentile(dts, 99)), 3),
        "dt_max_ms": round(float(np.max(dts)), 3),
    }


def write_phase_csv(csv_path: Path, rows: list[dict], tag_fn) -> None:
    t0 = rows[0]["t"] if rows else 0.0
    with csv_path.open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(CSV_COLS)
        for i, r in enumerate(rows):
            w.writerow(
                [
                    round(r["t"], 3),
                    round((r["t"] - t0) * 1e-3, 6),
                    tag_fn(i, r),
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


def run_rtt_window(
    device: str,
    rtt_address: str,
    port: str,
    baud: int,
    rate_hz: int,
    duration_s: float,
    jsonl_path: Path,
    body_fn,
) -> tuple[list[dict], dict, list[dict], str]:
    if jsonl_path.exists():
        jsonl_path.unlink()

    with serial.Serial(port, baud, timeout=0.05) as ser:
        send_cmd(ser, "rtt 0", 0.08)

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
        with serial.Serial(port, baud, timeout=0.05) as ser:
            t_stream_start = time.monotonic()
            cli_logs.append(send_cmd(ser, f"rtt 1 {rate_hz}", 0.05))
            events.append(
                {"tag": "__START__", "t0": t_stream_start, "t1": t_stream_start}
            )
            body_fn(ser, t_stream_start, events, cli_logs)
            resp_off = send_cmd(ser, "rtt 0", 0.12)
            cli_logs.append(resp_off)
            fw_sent, fw_drop = parse_rtt_off(resp_off)
        _stdout, stderr = proc.communicate(timeout=max(duration_s + 20.0, 45.0))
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
    return rows, tstats, events, "\n".join(cli_logs)


def wait_for_port(port: str, timeout_s: float = 12.0) -> None:
    t_end = time.monotonic() + timeout_s
    while time.monotonic() < t_end:
        ports = {p.device.upper() for p in serial.tools.list_ports.comports()}
        if port.upper() in ports:
            try:
                with serial.Serial(port, 115200, timeout=0.1) as ser:
                    resp = send_cmd(ser, "status", 0.15)
                    if "Z " in resp or "X " in resp or "IDLE" in resp:
                        return
            except serial.SerialException:
                pass
        time.sleep(0.25)
    raise TimeoutError(f"Timed out waiting for {port} after MCU reset")


def wait_drivers_ready(ser: serial.Serial, timeout_s: float = 4.0) -> str:
    t_end = time.monotonic() + timeout_s
    last = ""
    while time.monotonic() < t_end:
        last = send_cmd(ser, "status", 0.14)
        if (
            "DISABLED" not in last
            and ("Z IDLE" in last or "Z READY" in last)
            and ("X IDLE" in last or "X READY" in last)
        ):
            return last
        time.sleep(0.18)
    return last


def parse_lut_status(resp: str) -> dict:
    out: dict = {"raw": resp.strip()}
    m_sec = re.search(
        r"state=(\w+)\s+slot=(\d+)/(\d+)\s+axis_mask=(0x[0-9A-Fa-f]+)\s+seq=(\d+)",
        resp,
    )
    if m_sec:
        out["state"] = m_sec.group(1)
        out["slot"] = int(m_sec.group(2))
        out["slot_total"] = int(m_sec.group(3))
        out["axis_mask"] = m_sec.group(4)
        out["seq"] = int(m_sec.group(5))
    for ax in ("X", "Z"):
        m_ax = re.search(
            rf"axis={ax}\s+store_slot=\d+\s+active=(\w+)\s+src=(\w+)\s+crc=(0x[0-9A-Fa-f]+)\s+monotone=(\d+)",
            resp,
        )
        if m_ax:
            out[ax] = {
                "active": m_ax.group(1),
                "src": m_ax.group(2),
                "crc": m_ax.group(3).upper(),
                "monotone": int(m_ax.group(4)),
            }
    return out


def parse_status_enc(resp: str) -> dict:
    out: dict = {}
    for ax in ("Z", "X"):
        m = re.search(
            rf"^\s*{ax}\s+(\w+)\s+pos\??\s*([+-]?\d+\.\d+)\s*mm.*enc raw\s+(\d+)\s+SG\s+(\d+)\s+CS\s+(\d+)\s+(\d+\.\d+)C",
            resp,
            re.MULTILINE,
        )
        if m:
            out[ax] = {
                "state": m.group(1),
                "pos_mm": float(m.group(2)),
                "enc_raw": int(m.group(3)),
                "sg": int(m.group(4)),
                "cs": int(m.group(5)),
                "temp_c": float(m.group(6)),
            }
    mr = re.search(
        r"^\s*R\s+(\w+)\s+ang\s+([+-]?\d+\.\d+)\s*deg\s+\(([+-]?\d+)\s*ustep\)\s+MSCNT\s+(\d+)\s+SG\s+(\d+)\s+CS\s+(\d+)\s+(\d+\.\d+)C",
        resp,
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


def restore_defaults(port: str, baud: int) -> None:
    with serial.Serial(port, baud, timeout=0.1) as ser:
        for cmd in (
            "rtt 0",
            "log 0",
            "stop",
            "rot off",
            "off",
            "set x current 800",
            "set x hcurrent 500",
            "set x hspeed 60",
            "set x haccel 500",
            "set z current 1000",
            "set z hcurrent 600",
            "set z hspeed 12",
            "set z haccel 100",
        ):
            send_cmd(ser, cmd, 0.07)
        wait_drivers_ready(ser, 3.0)
        send_cmd(ser, "rot off", 0.08)
        send_cmd(ser, "off", 0.08)


# =============================================================================
# Phase E1: Cold-Reset CAL_FLASH Persistence & Boot-Glitch Check (Item 6)
# =============================================================================
def run_phase_e1(
    device: str,
    rtt_address: str,
    port: str,
    baud: int,
    rate_hz: int,
    out_dir: Path,
    tmp_dir: Path,
) -> dict:
    print(
        "\n[Phase E1] Cold-Reset CAL_FLASH Persistence & Boot-Glitch Audit...",
        flush=True,
    )
    reset_script = Path("MotorControls/MotionFirmware/reset.jlink").resolve()

    with serial.Serial(port, baud, timeout=0.1) as ser:
        send_cmd(ser, "rtt 0", 0.06)
        send_cmd(ser, "log 0", 0.06)
        time.sleep(0.35)
        send_cmd(ser, "rot off", 0.06)
        send_cmd(ser, "off", 0.08)
        pre_lut = parse_lut_status(send_cmd(ser, "lut_status", 0.16))
        pre_st = parse_status_enc(send_cmd(ser, "status", 0.16))

    reset_cycles: list[dict] = []
    for cyc in range(1, 3):
        t0 = time.monotonic()
        try:
            res = subprocess.run(
                [
                    "JLink",
                    "-NoGui",
                    "1",
                    "-ExitOnError",
                    "1",
                    "-device",
                    device,
                    "-if",
                    "SWD",
                    "-speed",
                    "4000",
                    "-autoconnect",
                    "1",
                    "-CommanderScript",
                    str(reset_script),
                ],
                capture_output=True,
                text=True,
                timeout=20.0,
                check=True,
            )
        except subprocess.TimeoutExpired as exc:
            raise RuntimeError(
                "JLink reset timed out after 20s (accept the daily SEGGER "
                "ST-LINK-to-J-Link Terms of Use dialog by running "
                "MotorControls/MotionFirmware/reset.cmd once)"
            ) from exc
        time.sleep(1.5)
        wait_for_port(port, timeout_s=12.0)
        boot_s = round(time.monotonic() - t0, 2)
        with serial.Serial(port, baud, timeout=0.1) as ser:
            wait_drivers_ready(ser, 4.0)
            lut = parse_lut_status(send_cmd(ser, "lut_status", 0.18))
            st = parse_status_enc(send_cmd(ser, "status", 0.18))
        x_d = (st["X"]["enc_raw"] - pre_st["X"]["enc_raw"] + 2048) % 4096 - 2048
        z_d = (st["Z"]["enc_raw"] - pre_st["Z"]["enc_raw"] + 2048) % 4096 - 2048
        reset_cycles.append(
            {
                "cycle": cyc,
                "boot_ready_s": boot_s,
                "jlink_ok": res.returncode == 0,
                "lut_state": lut.get("state"),
                "slot": lut.get("slot"),
                "seq": lut.get("seq"),
                "x_crc": lut.get("X", {}).get("crc"),
                "z_crc": lut.get("Z", {}).get("crc"),
                "x_crc_match": lut.get("X", {}).get("crc")
                == pre_lut.get("X", {}).get("crc"),
                "z_crc_match": lut.get("Z", {}).get("crc")
                == pre_lut.get("Z", {}).get("crc"),
                "x_raw": st["X"]["enc_raw"],
                "z_raw": st["Z"]["enc_raw"],
                "x_delta_cnt": x_d,
                "z_delta_cnt": z_d,
                "x_pos_mm": st["X"]["pos_mm"],
                "z_pos_mm": st["Z"]["pos_mm"],
                "r_ustep": st["R"]["ustep"],
                "x_cs": st["X"]["cs"],
                "z_cs": st["Z"]["cs"],
            }
        )

    # Capture 500 Hz RTT boot-state + first driver energize / de-energize glitch check
    def e1_body(
        ser: serial.Serial, _w0: float, evs: list[dict], logs: list[str]
    ) -> None:
        t0 = time.monotonic()
        time.sleep(1.5)
        t1 = time.monotonic()
        evs.append({"tag": "POST_RESET_IDLE", "t0": t0, "t1": t1})

        # Tiny 0.5-deg nudge to verify clean first-enable without uncommanded jump, then return & OFF
        logs.append(send_cmd(ser, "set x hspeed 20", 0.05))
        logs.append(send_cmd(ser, "set z hspeed 4", 0.05))
        t2 = time.monotonic()
        logs.append(send_cmd(ser, "jog x 0.5", 0.04))
        logs.append(send_cmd(ser, "jog z 0.1", 0.04))
        time.sleep(0.8)
        t3 = time.monotonic()
        evs.append({"tag": "FIRST_ENABLE_HOLD", "t0": t2, "t1": t3})

        logs.append(send_cmd(ser, "jog x -0.5", 0.04))
        logs.append(send_cmd(ser, "jog z -0.1", 0.04))
        time.sleep(0.8)
        t4 = time.monotonic()
        evs.append({"tag": "RETURN_HOLD", "t0": t3, "t1": t4})

        logs.append(send_cmd(ser, "off", 0.06))
        time.sleep(1.2)
        t5 = time.monotonic()
        evs.append({"tag": "POST_OFF", "t0": t4, "t1": t5})

    rows, ts, evs, _log = run_rtt_window(
        device,
        rtt_address,
        port,
        baud,
        rate_hz,
        5.8,
        tmp_dir / "e1_reset.jsonl",
        e1_body,
    )
    w0 = evs[0]["t0"]
    h0 = rows[0]["host_s"]

    def tag_fn(_i: int, r: dict) -> str:
        wt = w0 + (r["host_s"] - h0)
        for e in evs[1:]:
            if e["t0"] <= wt <= e["t1"]:
                return e["tag"]
        return "IDLE"

    write_phase_csv(out_dir / "phase_e1_reset_persistence.csv", rows, tag_fn)
    idle_rows = [r for i, r in enumerate(rows) if tag_fn(i, r) == "POST_RESET_IDLE"]
    idle_x_std = (
        float(np.std([r["xc"] for r in idle_rows]) * DEG_PER_COUNT)
        if idle_rows
        else 0.0
    )
    idle_z_std = (
        float(np.std([r["zc"] for r in idle_rows]) * DEG_PER_COUNT)
        if idle_rows
        else 0.0
    )

    return {
        "timing": ts,
        "pre_reset_lut": {
            "state": pre_lut.get("state"),
            "slot": pre_lut.get("slot"),
            "seq": pre_lut.get("seq"),
            "x_crc": pre_lut.get("X", {}).get("crc"),
            "z_crc": pre_lut.get("Z", {}).get("crc"),
        },
        "pre_reset_enc": {
            "x_raw": pre_st["X"]["enc_raw"],
            "z_raw": pre_st["Z"]["enc_raw"],
        },
        "reset_cycles": reset_cycles,
        "all_crcs_preserved": all(
            c["x_crc_match"] and c["z_crc_match"] for c in reset_cycles
        ),
        "post_reset_idle_deg_std": {
            "X": round(idle_x_std, 4),
            "Z": round(idle_z_std, 4),
        },
    }


# =============================================================================
# Phase E2: 2D Current-Scaling x Speed SG4 & VM Map (Item 2)
# =============================================================================
def run_phase_e2(
    device: str,
    rtt_address: str,
    port: str,
    baud: int,
    rate_hz: int,
    out_dir: Path,
    tmp_dir: Path,
) -> dict:
    print("\n[Phase E2] 2D Current-Scaling x Speed SG4 / CS / VM Map...", flush=True)
    currents_ma = [400, 600, 800, 1000, 1200]
    speeds_dps = [180.0, 360.0, 540.0, 900.0]

    def e2_body(
        ser: serial.Serial, _w0: float, evs: list[dict], logs: list[str]
    ) -> None:
        logs.append(send_cmd(ser, "set x haccel 1000", 0.05))
        logs.append(send_cmd(ser, "set z haccel 200", 0.05))
        for cur in currents_ma:
            logs.append(send_cmd(ser, "off", 0.05))
            logs.append(send_cmd(ser, f"set x current {cur}", 0.06))
            logs.append(send_cmd(ser, f"set x hcurrent {cur}", 0.06))
            logs.append(send_cmd(ser, f"set z current {cur}", 0.06))
            logs.append(send_cmd(ser, f"set z hcurrent {cur}", 0.06))
            logs.append(wait_drivers_ready(ser, 3.0))
            time.sleep(0.15)
            sign = 1.0
            for spd in speeds_dps:
                rev_s = spd / 360.0
                x_mm_s = rev_s * X_MM_PER_REV
                z_mm_s = rev_s * Z_MM_PER_REV
                # Pick revs so steady cruise is ~1.1 s
                revs = max(1.0, min(3.5, round(rev_s * 1.15 * 2.0) / 2.0))
                x_mm = sign * revs * X_MM_PER_REV
                z_mm = sign * revs * Z_MM_PER_REV
                logs.append(send_cmd(ser, f"set x hspeed {x_mm_s:.2f}", 0.04))
                logs.append(send_cmd(ser, f"set z hspeed {z_mm_s:.2f}", 0.04))
                t0 = time.monotonic()
                logs.append(send_cmd(ser, f"jog x {x_mm:.2f}", 0.02))
                logs.append(send_cmd(ser, f"jog z {z_mm:.2f}", 0.02))
                move_s = revs / rev_s + (rev_s / 25.0) + 0.35
                time.sleep(move_s)
                t1 = time.monotonic()
                evs.append(
                    {
                        "tag": f"I{cur}_V{int(spd)}",
                        "current_ma": cur,
                        "speed_dps": spd,
                        "sign": sign,
                        "t0": t0,
                        "t1": t1,
                    }
                )
                sign = -sign
        logs.append(send_cmd(ser, "off", 0.08))

    est_dur = (
        len(currents_ma)
        * (
            1.8
            + sum(
                max(1.0, min(3.5, round((s / 360.0) * 1.15 * 2) / 2)) / (s / 360.0)
                + 0.6
                for s in speeds_dps
            )
        )
        + 10.0
    )
    rows, ts, evs, _log = run_rtt_window(
        device,
        rtt_address,
        port,
        baud,
        rate_hz,
        est_dur,
        tmp_dir / "e2_current_sg4.jsonl",
        e2_body,
    )
    w0 = evs[0]["t0"]
    h0 = rows[0]["host_s"]
    step_evs = evs[1:]

    def tag_fn(_i: int, r: dict) -> str:
        wt = w0 + (r["host_s"] - h0)
        for e in step_evs:
            if e["t0"] <= wt <= e["t1"]:
                return e["tag"]
        return "RECONFIG"

    write_phase_csv(out_dir / "phase_e2_current_sg4_map.csv", rows, tag_fn)

    grid: dict[str, dict] = {}
    for e in step_evs:
        seg = [r for r in rows if e["t0"] <= (w0 + (r["host_s"] - h0)) <= e["t1"]]
        spd = float(e["speed_dps"])
        cur_k = str(e["current_ma"])
        spd_k = str(int(spd))
        grid.setdefault(cur_k, {})
        cell: dict = {"n_total": len(seg)}
        for ax, vk, sgk, csk, pk, ck in (
            ("X", "xv", "xsg", "xcs", "xp", "xc"),
            ("Z", "zv", "zsg", "zcs", "zp", "zc"),
        ):
            steady = [r for r in seg if abs(r[vk]) >= 0.90 * spd]
            if len(steady) > 20:
                steady = steady[10:-10]
            if steady:
                sgs = np.array([r[sgk] for r in steady], dtype=float)
                xp = np.array([r[pk] for r in steady], dtype=float) * DEG_PER_USTEP
                xc = np.array([r[ck] for r in steady], dtype=float) * DEG_PER_COUNT
                # Fit sign automatically
                sgn = 1.0 if np.median(np.diff(xp) * np.diff(xc)) >= 0 else -1.0
                pe = (xc - xc[0]) - sgn * (xp - xp[0])
                pe -= float(np.mean(pe))
                cell[ax] = {
                    "n_steady": len(steady),
                    "sg4_mean": round(float(np.mean(sgs)), 2),
                    "sg4_std": round(float(np.std(sgs)), 2),
                    "sg4_min": round(float(np.min(sgs))),
                    "cs_actual": round(float(np.median([r[csk] for r in steady]))),
                    "pos_err_std_deg": round(float(np.std(pe)), 4),
                    "temp_mean_c": round(
                        float(
                            np.mean(
                                [r["xt" if ax == "X" else "zt"] / 10.0 for r in steady]
                            )
                        ),
                        2,
                    ),
                }
            else:
                cell[ax] = {"n_steady": 0}
        if seg:
            vms = [r["vm"] for r in seg]
            cell["vm_min_mv"] = round(min(vms))
            cell["vm_mean_mv"] = round(statistics.mean(vms), 1)
        grid[cur_k][spd_k] = cell

    return {
        "timing": ts,
        "currents_ma": currents_ma,
        "speeds_dps": [int(s) for s in speeds_dps],
        "grid": grid,
    }


# =============================================================================
# Phase E3: Speed/Resonance Sweep (30..1800 deg/s) & Accel Envelope (Item 3)
# =============================================================================
def run_phase_e3(
    device: str,
    rtt_address: str,
    port: str,
    baud: int,
    rate_hz: int,
    out_dir: Path,
    tmp_dir: Path,
) -> dict:
    print(
        "\n[Phase E3] Unloaded Speed/Resonance (30..1800 deg/s) & Accel Envelope...",
        flush=True,
    )
    # Run at rated operational currents: X=800 mA, Z=1000 mA
    speeds_dps = [30, 60, 90, 120, 180, 270, 360, 540, 720, 900, 1080, 1260, 1440, 1800]
    accels_rps2 = [2.0, 5.0, 10.0, 20.0, 40.0, 60.0]  # 720..21600 deg/s^2

    def e3_body(
        ser: serial.Serial, _w0: float, evs: list[dict], logs: list[str]
    ) -> None:
        logs.append(send_cmd(ser, "off", 0.05))
        logs.append(send_cmd(ser, "set x current 800", 0.05))
        logs.append(send_cmd(ser, "set x hcurrent 800", 0.05))
        logs.append(send_cmd(ser, "set z current 1000", 0.05))
        logs.append(send_cmd(ser, "set z hcurrent 1000", 0.05))
        logs.append(wait_drivers_ready(ser, 3.0))
        logs.append(send_cmd(ser, "set x haccel 1000", 0.05))  # 25 rev/s^2
        logs.append(send_cmd(ser, "set z haccel 200", 0.05))

        # 3A: Fine speed & resonance sweep (alternating sign to bound position)
        sign = 1.0
        for spd in speeds_dps:
            rev_s = spd / 360.0
            # Choose revolutions so steady cruise >= ~1.0 s (min 0.25 rev at 30 deg/s, max 6 rev at 1800 deg/s)
            if spd <= 60:
                revs = 0.35
            elif spd <= 180:
                revs = 0.75
            elif spd <= 540:
                revs = 1.5
            elif spd <= 1080:
                revs = 3.0
            else:
                revs = 5.0
            x_mm_s = rev_s * X_MM_PER_REV
            z_mm_s = rev_s * Z_MM_PER_REV
            logs.append(send_cmd(ser, f"set x hspeed {x_mm_s:.2f}", 0.04))
            logs.append(send_cmd(ser, f"set z hspeed {z_mm_s:.2f}", 0.04))
            t0 = time.monotonic()
            logs.append(send_cmd(ser, f"jog x {sign * revs * X_MM_PER_REV:.2f}", 0.02))
            logs.append(send_cmd(ser, f"jog z {sign * revs * Z_MM_PER_REV:.2f}", 0.02))
            dur = revs / rev_s + rev_s / 25.0 + 0.32
            time.sleep(dur)
            t1 = time.monotonic()
            evs.append(
                {
                    "tag": f"SPD_{spd}",
                    "kind": "speed",
                    "speed_dps": float(spd),
                    "revs": revs,
                    "sign": sign,
                    "t0": t0,
                    "t1": t1,
                }
            )
            sign = -sign

        # 3B: Acceleration stress ramp at 1080 deg/s (3 rev/s), +/-2 rev forward & back
        logs.append(send_cmd(ser, f"set x hspeed {3.0 * X_MM_PER_REV:.2f}", 0.04))
        logs.append(send_cmd(ser, f"set z hspeed {3.0 * Z_MM_PER_REV:.2f}", 0.04))
        for acc in accels_rps2:
            logs.append(send_cmd(ser, f"set x haccel {acc * X_MM_PER_REV:.1f}", 0.04))
            logs.append(send_cmd(ser, f"set z haccel {acc * Z_MM_PER_REV:.1f}", 0.04))
            t0 = time.monotonic()
            revs = 2.0
            for sgn in (1.0, -1.0):
                logs.append(
                    send_cmd(ser, f"jog x {sgn * revs * X_MM_PER_REV:.2f}", 0.02)
                )
                logs.append(
                    send_cmd(ser, f"jog z {sgn * revs * Z_MM_PER_REV:.2f}", 0.02)
                )
                # Trapezoid/triangle time
                t_ramp = 3.0 / acc
                d_ramp = 3.0 * t_ramp
                if revs >= d_ramp:
                    t_move = 2.0 * t_ramp + (revs - d_ramp) / 3.0
                else:
                    t_move = 2.0 * math.sqrt(revs / acc)
                time.sleep(t_move + 0.25)
            t1 = time.monotonic()
            evs.append(
                {
                    "tag": f"ACC_{int(acc * 360)}",
                    "kind": "accel",
                    "accel_rps2": acc,
                    "accel_dps2": acc * 360.0,
                    "t0": t0,
                    "t1": t1,
                }
            )
        logs.append(send_cmd(ser, "off", 0.08))

    rows, ts, evs, _log = run_rtt_window(
        device,
        rtt_address,
        port,
        baud,
        rate_hz,
        56.0,
        tmp_dir / "e3_speed_accel.jsonl",
        e3_body,
    )
    w0 = evs[0]["t0"]
    h0 = rows[0]["host_s"]
    step_evs = evs[1:]

    def tag_fn(_i: int, r: dict) -> str:
        wt = w0 + (r["host_s"] - h0)
        for e in step_evs:
            if e["t0"] <= wt <= e["t1"]:
                return e["tag"]
        return "IDLE"

    write_phase_csv(out_dir / "phase_e3_speed_resonance_accel.csv", rows, tag_fn)

    speed_results: list[dict] = []
    accel_results: list[dict] = []
    for e in step_evs:
        seg = [r for r in rows if e["t0"] <= (w0 + (r["host_s"] - h0)) <= e["t1"]]
        if len(seg) < 10:
            continue
        if e["kind"] == "speed":
            spd = e["speed_dps"]
            entry: dict = {"speed_dps": int(spd), "revs": e["revs"]}
            for ax, vk, sgk, pk, ck in (
                ("X", "xv", "xsg", "xp", "xc"),
                ("Z", "zv", "zsg", "zp", "zc"),
            ):
                # End-to-end slip check (rest start -> rest end)
                d_step_deg = (seg[-1][pk] - seg[0][pk]) * DEG_PER_USTEP
                d_enc_deg = (seg[-1][ck] - seg[0][ck]) * DEG_PER_COUNT
                sgn = 1.0 if d_step_deg * d_enc_deg >= 0 else -1.0
                slip_deg = abs(d_enc_deg) - abs(d_step_deg)

                steady = [r for r in seg if abs(r[vk]) >= 0.88 * spd]
                if len(steady) > 20:
                    steady = steady[10:-10]
                if steady:
                    vs = np.array([abs(r[vk]) for r in steady], dtype=float)
                    sgs = np.array([r[sgk] for r in steady], dtype=float)
                    xp = np.array([r[pk] for r in steady], dtype=float) * DEG_PER_USTEP
                    xc = np.array([r[ck] for r in steady], dtype=float) * DEG_PER_COUNT
                    pe = (xc - xc[0]) - sgn * (xp - xp[0])
                    pe -= float(np.mean(pe))
                    entry[ax] = {
                        "n_steady": len(steady),
                        "vel_mean_dps": round(float(np.mean(vs)), 2),
                        "vel_err_pct": round(
                            (float(np.mean(vs)) - spd) / spd * 100.0, 3
                        ),
                        "vel_std_dps": round(float(np.std(vs)), 3),
                        "pos_err_std_deg": round(float(np.std(pe)), 4),
                        "pos_err_p2p_deg": round(float(np.ptp(pe)), 4),
                        "sg4_mean": round(float(np.mean(sgs)), 2),
                        "slip_deg": round(float(slip_deg), 4),
                        "lost_steps": abs(slip_deg) > 1.8,
                    }
                else:
                    entry[ax] = {
                        "n_steady": 0,
                        "slip_deg": round(float(slip_deg), 4),
                        "lost_steps": abs(slip_deg) > 1.8,
                    }
            speed_results.append(entry)
        else:
            entry = {
                "accel_rps2": e["accel_rps2"],
                "accel_dps2": e["accel_dps2"],
            }
            for ax, pk, ck, vk in (("X", "xp", "xc", "xv"), ("Z", "zp", "zc", "zv")):
                xp = np.array([r[pk] for r in seg], dtype=float) * DEG_PER_USTEP
                xc = np.array([r[ck] for r in seg], dtype=float) * DEG_PER_COUNT
                # Fit sign from correlation of displacements
                dxp = xp - xp[0]
                dxc = xc - xc[0]
                sgn = 1.0 if float(np.dot(dxp, dxc)) >= 0 else -1.0
                pe = dxc - sgn * dxp
                ret_err_cnt = round(
                    (seg[-1][ck] - seg[0][ck])
                    - sgn * (seg[-1][pk] - seg[0][pk]) * (4096.0 / 3200.0)
                )
                entry[ax] = {
                    "peak_vel_dps": round(
                        float(np.max(np.abs([r[vk] for r in seg]))), 1
                    ),
                    "peak_dyn_lag_deg": round(float(np.max(np.abs(pe))), 3),
                    "return_err_cnt": int(ret_err_cnt),
                    "return_err_deg": round(ret_err_cnt * DEG_PER_COUNT, 4),
                    "lost_steps": abs(ret_err_cnt) > 20,
                }
            accel_results.append(entry)

    return {
        "timing": ts,
        "currents_used_ma": {"X": 800, "Z": 1000},
        "speed_sweep": speed_results,
        "accel_sweep": accel_results,
    }


# =============================================================================
# Phase E4: Dedicated R-Axis (MOTOR2_1 / TIM23) Speed & MSCNT Sweep (Item 4)
# =============================================================================
def run_phase_e4(
    device: str,
    rtt_address: str,
    port: str,
    baud: int,
    rate_hz: int,
    out_dir: Path,
    tmp_dir: Path,
) -> dict:
    print(
        "\n[Phase E4] Dedicated R-Axis (TIM23) Speed, Chopper & MSCNT Sweep...",
        flush=True,
    )
    # 30..1260 deg/s spanning StealthChop2 (<120 deg/s) and SpreadCycle (>120 deg/s)
    r_speeds = [30, 60, 90, 120, 180, 360, 540, 900, 1260]

    with serial.Serial(port, baud, timeout=0.1) as ser:
        send_cmd(ser, "off", 0.08)
        send_cmd(ser, "rot zero", 0.08)
        diag2_pre = send_cmd(ser, "diag 2", 0.20)

    def e4_body(
        ser: serial.Serial, _w0: float, evs: list[dict], logs: list[str]
    ) -> None:
        cur_target = 0.0
        sign = 1.0
        for spd in r_speeds:
            # Choose delta deg so cruise is ~0.9-1.2 s
            if spd <= 60:
                delta = 90.0
            elif spd <= 180:
                delta = 180.0
            elif spd <= 540:
                delta = 360.0
            else:
                delta = 720.0
            accel = max(1080.0, spd * 6.0)
            cur_target += sign * delta
            t0 = time.monotonic()
            logs.append(send_cmd(ser, f"rot {cur_target:.1f} {spd} {accel:.0f}", 0.04))
            move_s = delta / spd + spd / accel + 0.35
            logs.append(drain_serial(ser, move_s))
            t1 = time.monotonic()
            evs.append(
                {
                    "tag": f"R_{spd}_dps",
                    "speed_dps": float(spd),
                    "accel_dps2": float(accel),
                    "delta_deg": sign * delta,
                    "target_deg": cur_target,
                    "t0": t0,
                    "t1": t1,
                }
            )
            sign = -sign
        # Return R to 0 deg cleanly
        if abs(cur_target) > 0.1:
            t0 = time.monotonic()
            logs.append(send_cmd(ser, "rot 0 360 1800", 0.04))
            logs.append(drain_serial(ser, abs(cur_target) / 360.0 + 0.5))
            t1 = time.monotonic()
            evs.append(
                {
                    "tag": "R_RETURN_0",
                    "speed_dps": 360.0,
                    "accel_dps2": 1800.0,
                    "delta_deg": -cur_target,
                    "target_deg": 0.0,
                    "t0": t0,
                    "t1": t1,
                }
            )
        logs.append(send_cmd(ser, "rot off", 0.08))

    rows, ts, evs, cli_log = run_rtt_window(
        device,
        rtt_address,
        port,
        baud,
        rate_hz,
        26.0,
        tmp_dir / "e4_rot_sweep.jsonl",
        e4_body,
    )
    with serial.Serial(port, baud, timeout=0.1) as ser:
        diag2_post = send_cmd(ser, "diag 2", 0.20)

    w0 = evs[0]["t0"]
    h0 = rows[0]["host_s"]
    step_evs = evs[1:]

    def tag_fn(_i: int, r: dict) -> str:
        wt = w0 + (r["host_s"] - h0)
        for e in step_evs:
            if e["t0"] <= wt <= e["t1"]:
                return e["tag"]
        return "IDLE"

    write_phase_csv(out_dir / "phase_e4_rot_axis_sweep.csv", rows, tag_fn)

    # Parse all [ROT] completion lines for MSCNT error
    rot_logs = [
        ln.strip() for ln in cli_log.splitlines() if "[ROT]" in ln and "MSCNT" in ln
    ]
    mscnt_errs = [
        int(m.group(1))
        for ln in rot_logs
        for m in [re.search(r"err[\s=]+([+-]?\d+)", ln)]
        if m
    ]

    m_tpre = re.search(r"chip\s+(\d+\.\d+)\s*C", diag2_pre)
    m_tpost = re.search(r"chip\s+(\d+\.\d+)\s*C", diag2_post)

    per_speed: list[dict] = []
    for e in step_evs:
        if e["tag"] == "R_RETURN_0":
            continue
        seg = [r for r in rows if e["t0"] <= (w0 + (r["host_s"] - h0)) <= e["t1"]]
        if len(seg) < 10:
            continue
        t_s = np.array([r["t"] * 1e-3 for r in seg], dtype=float)
        r_deg = np.array([r["rp"] * DEG_PER_USTEP for r in seg], dtype=float)
        dt = np.maximum(np.diff(t_s), 1e-4)
        rv = np.abs(np.diff(r_deg) / dt)
        # Smooth 7-pt moving avg to remove 1-sample ustep quantization noise
        rv_s = np.convolve(rv, np.ones(7) / 7.0, mode="valid") if len(rv) >= 7 else rv
        sg_arr = np.array([r["rsg"] for r in seg[1:]], dtype=float)
        moving_mask = rv > 0.75 * e["speed_dps"]
        sgs_mv = sg_arr[moving_mask] if np.any(moving_mask) else sg_arr
        per_speed.append(
            {
                "cmd_speed_dps": int(e["speed_dps"]),
                "chopper_mode": "StealthChop2"
                if e["speed_dps"] < 120.0
                else "SpreadCycle",
                "delta_deg": e["delta_deg"],
                "peak_derived_vel_dps": round(float(np.max(rv_s)), 1)
                if len(rv_s)
                else 0.0,
                "sg4_mean": round(float(np.mean(sgs_mv)), 2),
                "sg4_std": round(float(np.std(sgs_mv)), 2),
                "sg4_min": round(float(np.min(sgs_mv))),
                "sg4_max": round(float(np.max(sgs_mv))),
                "distinct_rp": len({round(r["rp"]) for r in seg}),
            }
        )

    return {
        "timing": ts,
        "rot_completion_count": len(rot_logs),
        "mscnt_errors": mscnt_errs,
        "all_mscnt_zero": bool(mscnt_errs) and all(v == 0 for v in mscnt_errs),
        "r_temp_pre_c": float(m_tpre.group(1)) if m_tpre else None,
        "r_temp_post_c": float(m_tpost.group(1)) if m_tpost else None,
        "per_speed": per_speed,
        "rot_logs": rot_logs,
    }


# =============================================================================
# Phase E5: 3-Minute Continuous 3-Axis Thermal Soak & Drift (Item 1)
# =============================================================================
def fit_thermal_plateau(t_s: np.ndarray, temp_c: np.ndarray) -> dict:
    """Grid-fit slow PCB/heatsink exponential rise (t >= 15 s) for steady-state projection."""
    t0 = t_s - t_s[0]
    mask = t0 >= 15.0 if t0[-1] >= 60.0 else np.ones_like(t0, dtype=bool)
    tf = t0[mask] - t0[mask][0]
    yf = temp_c[mask]
    best = {
        "err": float("inf"),
        "t_inf": float(temp_c[-1]),
        "tau_s": 180.0,
        "dt_c": 0.0,
    }
    for tau in np.linspace(25.0, 900.0, 176):
        e = np.exp(-tf / tau)
        # Linear least squares: y = a + b * e  -> T_inf = a, dT = -b
        A = np.column_stack([np.ones_like(e), -e])
        coef, *_ = np.linalg.lstsq(A, yf, rcond=None)
        t_inf, dt_c = float(coef[0]), float(coef[1])
        if dt_c < 0.0 or t_inf < float(temp_c[-1]) or t_inf > 130.0:
            continue
        pred = t_inf - dt_c * e
        err = float(np.mean((yf - pred) ** 2))
        if err < best["err"]:
            best = {"err": err, "t_inf": t_inf, "tau_s": float(tau), "dt_c": dt_c}
    return {
        "t_start_c": round(float(temp_c[0]), 2),
        "t_end_c": round(float(temp_c[-1]), 2),
        "delta_t_c": round(float(temp_c[-1] - temp_c[0]), 2),
        "projected_plateau_c": round(best["t_inf"], 2),
        "tau_s": round(best["tau_s"], 1),
        "fit_rmse_c": round(math.sqrt(best["err"]), 3),
    }


def run_phase_e5(
    device: str,
    rtt_address: str,
    port: str,
    baud: int,
    rate_hz: int,
    soak_s: float,
    out_dir: Path,
    tmp_dir: Path,
) -> dict:
    print(
        f"\n[Phase E5] {soak_s:.0f} s Continuous 3-Axis Thermal Soak & Drift Characterization...",
        flush=True,
    )
    # Rated run currents: X=800 mA, Z=1000 mA, R=1000 mA
    # Continuous reciprocating +/-2 rev @ 540 deg/s (1.5 rev/s) + R toggling 0 <-> 180 deg
    rev_s = 1.5
    revs = 2.0
    x_mm_s = rev_s * X_MM_PER_REV
    z_mm_s = rev_s * Z_MM_PER_REV
    x_delta = revs * X_MM_PER_REV
    z_delta = revs * Z_MM_PER_REV

    with serial.Serial(port, baud, timeout=0.1) as ser:
        send_cmd(ser, "off", 0.05)
        send_cmd(ser, "rot zero", 0.05)
        send_cmd(ser, "set x current 800", 0.05)
        send_cmd(ser, "set x hcurrent 800", 0.05)
        send_cmd(ser, "set z current 1000", 0.05)
        send_cmd(ser, "set z hcurrent 1000", 0.05)
        wait_drivers_ready(ser, 3.0)
        send_cmd(ser, f"set x hspeed {x_mm_s:.2f}", 0.04)
        send_cmd(ser, f"set z hspeed {z_mm_s:.2f}", 0.04)
        send_cmd(ser, "set x haccel 1000", 0.04)
        send_cmd(ser, "set z haccel 200", 0.04)
        r_diag_pre = send_cmd(ser, "diag 2", 0.18)

    soak_meta = {"cycles": 0, "aborted_overtemp": False}

    def e5_body(
        ser: serial.Serial, _w0: float, evs: list[dict], logs: list[str]
    ) -> None:
        time.sleep(0.35)
        t_start = time.monotonic()
        cyc = 0
        while (time.monotonic() - t_start) < soak_s:
            cyc += 1
            t_c0 = time.monotonic()
            # Forward +2 rev on X/Z, +180 deg on R
            send_cmd(ser, f"jog x {x_delta:.2f}", 0.02)
            send_cmd(ser, f"jog z {z_delta:.2f}", 0.02)
            send_cmd(ser, "rot 180 360 1800", 0.02)
            time.sleep(revs / rev_s + 0.30)
            t_mid = time.monotonic()
            evs.append(
                {
                    "tag": f"SOAK_FWD_C{cyc}",
                    "dir": "FWD",
                    "cycle": cyc,
                    "t0": t_c0,
                    "t1": t_mid,
                }
            )

            # Reverse -2 rev on X/Z, back to 0 deg on R
            send_cmd(ser, f"jog x {-x_delta:.2f}", 0.02)
            send_cmd(ser, f"jog z {-z_delta:.2f}", 0.02)
            send_cmd(ser, "rot 0 360 1800", 0.02)
            time.sleep(revs / rev_s + 0.30)
            t_c1 = time.monotonic()
            evs.append(
                {
                    "tag": f"SOAK_REV_C{cyc}",
                    "dir": "REV",
                    "cycle": cyc,
                    "t0": t_mid,
                    "t1": t_c1,
                }
            )

            # Periodic safety check every 10 cycles (~33 s)
            if cyc % 10 == 0:
                st = parse_status_enc(send_cmd(ser, "status", 0.12))
                xt = st.get("X", {}).get("temp_c", 0.0)
                zt = st.get("Z", {}).get("temp_c", 0.0)
                rt = st.get("R", {}).get("temp_c", 0.0)
                print(
                    f"  [Soak cyc {cyc:02d}, {time.monotonic() - t_start:5.1f}s] "
                    f"X={xt:.1f}C Z={zt:.1f}C R={rt:.1f}C",
                    flush=True,
                )
                if max(xt, zt, rt) >= 95.0:
                    soak_meta["aborted_overtemp"] = True
                    logs.append(f"SAFETY ABORT: temp reached {max(xt, zt, rt):.1f}C")
                    break
        soak_meta["cycles"] = cyc
        time.sleep(0.35)
        send_cmd(ser, "rot off", 0.06)
        send_cmd(ser, "off", 0.08)

    rows, ts, evs, _log = run_rtt_window(
        device,
        rtt_address,
        port,
        baud,
        rate_hz,
        soak_s + 10.0,
        tmp_dir / "e5_thermal_soak.jsonl",
        e5_body,
    )
    with serial.Serial(port, baud, timeout=0.1) as ser:
        r_diag_post = send_cmd(ser, "diag 2", 0.18)

    w0 = evs[0]["t0"]
    h0 = rows[0]["host_s"]
    step_evs = evs[1:]

    # Fast monotonic tag assignment (90k rows -> avoid O(N*M) nested loop)
    tags_out: list[str] = ["IDLE"] * len(rows)
    ev_i = 0
    for i, r in enumerate(rows):
        wt = w0 + (r["host_s"] - h0)
        while ev_i < len(step_evs) and wt > step_evs[ev_i]["t1"]:
            ev_i += 1
        if ev_i < len(step_evs) and step_evs[ev_i]["t0"] <= wt <= step_evs[ev_i]["t1"]:
            tags_out[i] = step_evs[ev_i]["tag"]

    write_phase_csv(
        out_dir / "phase_e5_thermal_soak.csv", rows, lambda i, _r: tags_out[i]
    )

    t_s = (np.array([r["t"] for r in rows], dtype=float) - rows[0]["t"]) * 1e-3
    xt = np.array([r["xt"] / 10.0 for r in rows], dtype=float)
    zt = np.array([r["zt"] / 10.0 for r in rows], dtype=float)
    xmg = np.array([r["xmg"] for r in rows], dtype=float)
    zmg = np.array([r["zmg"] for r in rows], dtype=float)
    xag = np.array([r["xag"] for r in rows], dtype=float)
    zag = np.array([r["zag"] for r in rows], dtype=float)
    vm = np.array([r["vm"] for r in rows], dtype=float)

    # Compute per-cycle steady-state SG4 & MAG drift over time
    cyc_metrics: list[dict] = []
    # Index rows by tag prefix
    tag_buckets: dict[int, list[dict]] = {}
    for i, r in enumerate(rows):
        tg = tags_out[i]
        if tg.startswith("SOAK_FWD_C"):
            c_num = int(tg.split("_C")[1])
            tag_buckets.setdefault(c_num, []).append(r)

    for c_num in sorted(tag_buckets):
        seg = tag_buckets[c_num]
        t_mid_s = (seg[len(seg) // 2]["t"] - rows[0]["t"]) * 1e-3
        x_st = [r for r in seg if abs(r["xv"]) > 490.0]
        z_st = [r for r in seg if abs(r["zv"]) > 490.0]
        cyc_metrics.append(
            {
                "cycle": c_num,
                "t_s": round(t_mid_s, 1),
                "x_temp_c": round(float(np.mean([r["xt"] / 10.0 for r in seg])), 2),
                "z_temp_c": round(float(np.mean([r["zt"] / 10.0 for r in seg])), 2),
                "x_sg4_mean": round(float(np.mean([r["xsg"] for r in x_st])), 2)
                if x_st
                else None,
                "z_sg4_mean": round(float(np.mean([r["zsg"] for r in z_st])), 2)
                if z_st
                else None,
                "x_mag_mean": round(float(np.mean([r["xmg"] for r in seg])), 1),
                "z_mag_mean": round(float(np.mean([r["zmg"] for r in seg])), 1),
                "vm_mean_mv": round(float(np.mean([r["vm"] for r in seg])), 1),
            }
        )

    # First vs last 3 cycles comparison for SG4 and MAG thermal drift
    valid_xsg = [c["x_sg4_mean"] for c in cyc_metrics if c["x_sg4_mean"] is not None]
    valid_zsg = [c["z_sg4_mean"] for c in cyc_metrics if c["z_sg4_mean"] is not None]
    m_rpre = re.search(r"chip\s+(\d+\.\d+)\s*C", r_diag_pre)
    m_rpost = re.search(r"chip\s+(\d+\.\d+)\s*C", r_diag_post)

    # Net end-to-end return check (start idle -> end idle)
    x_net_cnt = round(rows[-1]["xc"] - rows[0]["xc"])
    z_net_cnt = round(rows[-1]["zc"] - rows[0]["zc"])

    return {
        "timing": ts,
        "soak_cycles": soak_meta["cycles"],
        "total_revolutions_per_axis": soak_meta["cycles"] * 4,
        "aborted_overtemp": soak_meta["aborted_overtemp"],
        "thermal_fit": {
            "X": fit_thermal_plateau(t_s, xt),
            "Z": fit_thermal_plateau(t_s, zt),
            "R_temp_pre_c": float(m_rpre.group(1)) if m_rpre else None,
            "R_temp_post_c": float(m_rpost.group(1)) if m_rpost else None,
        },
        "sg4_thermal_drift": {
            "X_start": round(float(np.mean(valid_xsg[:3])), 2)
            if len(valid_xsg) >= 3
            else None,
            "X_end": round(float(np.mean(valid_xsg[-3:])), 2)
            if len(valid_xsg) >= 3
            else None,
            "Z_start": round(float(np.mean(valid_zsg[:3])), 2)
            if len(valid_zsg) >= 3
            else None,
            "Z_end": round(float(np.mean(valid_zsg[-3:])), 2)
            if len(valid_zsg) >= 3
            else None,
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
        "net_return_err_cnt": {"X": int(x_net_cnt), "Z": int(z_net_cnt)},
        "cycle_metrics": cyc_metrics,
    }


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--device", default="STM32H723ZE")
    ap.add_argument("--rtt-address", default="0x2400002c")
    ap.add_argument("--port", default="COM11")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--rate", type=int, default=500)
    ap.add_argument("--soak-s", type=float, default=180.0)
    ap.add_argument(
        "--out-dir",
        type=Path,
        default=Path("docs/testing/records/rtt_bench_extended_20261208"),
    )
    args = ap.parse_args()

    out_dir: Path = args.out_dir
    out_dir.mkdir(parents=True, exist_ok=True)
    tmp_dir = Path("MotorControls/MotionFirmware/build")
    tmp_dir.mkdir(parents=True, exist_ok=True)

    summary: dict = {
        "transport": f"SEGGER RTT Channel 1 (32 KB NO_BLOCK_SKIP, 24-ch unified @ {args.rate} Hz)",
        "rtt_address": args.rtt_address,
    }
    try:
        summary["phase_e1_reset_persistence"] = run_phase_e1(
            args.device,
            args.rtt_address,
            args.port,
            args.baud,
            args.rate,
            out_dir,
            tmp_dir,
        )
        summary["phase_e2_current_sg4_map"] = run_phase_e2(
            args.device,
            args.rtt_address,
            args.port,
            args.baud,
            args.rate,
            out_dir,
            tmp_dir,
        )
        summary["phase_e3_speed_resonance_accel"] = run_phase_e3(
            args.device,
            args.rtt_address,
            args.port,
            args.baud,
            args.rate,
            out_dir,
            tmp_dir,
        )
        summary["phase_e4_rot_axis_sweep"] = run_phase_e4(
            args.device,
            args.rtt_address,
            args.port,
            args.baud,
            args.rate,
            out_dir,
            tmp_dir,
        )
        summary["phase_e5_thermal_soak"] = run_phase_e5(
            args.device,
            args.rtt_address,
            args.port,
            args.baud,
            args.rate,
            args.soak_s,
            out_dir,
            tmp_dir,
        )
    finally:
        print(
            "\n[CLEANUP] Restoring default currents, speeds, RTT OFF, and drivers OFF...",
            flush=True,
        )
        restore_defaults(args.port, args.baud)
        for fn in (
            "e1_reset.jsonl",
            "e2_current_sg4.jsonl",
            "e3_speed_accel.jsonl",
            "e4_rot_sweep.jsonl",
            "e5_thermal_soak.jsonl",
        ):
            fp = tmp_dir / fn
            if fp.exists():
                fp.unlink()

    sum_path = out_dir / "summary.json"
    sum_path.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    print(f"\nSaved {sum_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
