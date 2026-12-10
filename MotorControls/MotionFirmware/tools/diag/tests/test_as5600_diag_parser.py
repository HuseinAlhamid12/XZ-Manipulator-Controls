"""Host regression tests for stallguard_cli `diag <x|z>` parser in as5600_magnet_study.py."""

from __future__ import annotations

import importlib.util
from pathlib import Path

_SCRIPT_PATH = Path(__file__).resolve().parents[2] / "as5600_magnet_study.py"
_SPEC = importlib.util.spec_from_file_location("as5600_magnet_study", _SCRIPT_PATH)
assert _SPEC is not None and _SPEC.loader is not None
_MOD = importlib.util.module_from_spec(_SPEC)
_SPEC.loader.exec_module(_MOD)
parse_diag_axis = _MOD.parse_diag_axis


def test_parse_current_print_encoder_line() -> None:
    """Literal output of stallguard_cli/Src/app.c::print_encoder() with uncal, vel, and lut."""
    sample = (
        "  AS5600 X: healthy, last ok, raw 492 (uncal 498), counts -1234, "
        "vel -12.34 deg/s, STATUS 0x67 (magnet), AGC 36, magnitude 2109, "
        "lut flash (crc 0xD4F08015), errors 0, recoveries 1, epoch 3\r\n"
        "  DRV_STATUS: SG 142, CS_ACTUAL 18\r\n"
        "  chip 38.5 C, VM 24120 mV\r\n"
        "  MSCNT (0x6A) = 0x000001A4\r\n"
        "  PWM_SCALE (0x71) = 0x00000042\r\n"
    )
    rec = parse_diag_axis(sample, "x")
    assert rec is not None
    assert rec["axis"] == "x"
    assert rec["enc_state"] == "healthy"
    assert rec["raw"] == 492
    assert rec["raw_uncal"] == 498
    assert rec["counts"] == -1234
    assert rec["vel_dps"] == -12.34
    assert rec["status"] == 0x67
    assert rec["md"] == 1 and rec["ml"] == 0 and rec["mh"] == 0
    assert rec["agc"] == 36
    assert rec["mag"] == 2109
    assert rec["lut_source"] == "flash"
    assert rec["lut_crc32"] == "0xD4F08015"
    assert rec["errors"] == 0
    assert rec["recoveries"] == 1
    assert rec["epoch"] == 3
    assert rec["sg4"] == 142
    assert rec["cs_actual"] == 18
    assert rec["mscnt"] == 0x1A4


def test_parse_legacy_stage3_diag_line() -> None:
    """Legacy Stage 1-3 diag output without uncal, vel, or lut fields remains supported."""
    sample = (
        "  AS5600 Z: healthy, last ok, raw 2086, counts 0, STATUS 0x67 (magnet), "
        "AGC 73, magnitude 2124, errors 0, recoveries 0, epoch 1\r\n"
    )
    rec = parse_diag_axis(sample, "z")
    assert rec is not None
    assert rec["raw"] == 2086
    assert rec["raw_uncal"] == 2086
    assert rec["agc"] == 73
    assert rec["mag"] == 2124
    assert "vel_dps" not in rec
    assert "lut_source" not in rec


def test_parse_wrong_axis_and_incomplete_line() -> None:
    sample = (
        "  AS5600 X: healthy, last ok, raw 492 (uncal 498), counts 0, "
        "vel 0.00 deg/s, STATUS 0x67 (magnet), AGC 36, magnitude 2109, "
        "lut flash (crc 0xD4F08015), errors 0, recoveries 0, epoch 1\r\n"
    )
    assert parse_diag_axis(sample, "z") is None
    assert parse_diag_axis("  AS5600 X: healthy, last ok, raw 492\r\n", "x") is None
