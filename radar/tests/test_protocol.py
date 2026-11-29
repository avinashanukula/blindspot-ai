"""Unit tests for HLK-LD2451 V1.03 binary protocol definitions (Phase 4)."""

from __future__ import annotations

from pathlib import Path
import sys

import pytest

PROJECT_ROOT = Path(__file__).resolve().parent.parent
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from radar.radar_protocol import (  # noqa: E402
    COMMAND_HEADER,
    COMMAND_TAIL,
    DEFAULT_BAUDRATE,
    HAS_CHECKSUM,
    REPORT_HEADER,
    REPORT_TAIL,
    build_enable_config_command,
    build_end_config_command,
    build_report_frame,
    validate_payload_structure,
)


def test_documented_protocol_constants() -> None:
    assert REPORT_HEADER == b"\xf4\xf3\xf2\xf1"
    assert REPORT_TAIL == b"\xf8\xf7\xf6\xf5"
    assert COMMAND_HEADER == b"\xfd\xfc\xfb\xfa"
    assert COMMAND_TAIL == b"\x04\x03\x02\x01"
    assert DEFAULT_BAUDRATE == 115200
    assert HAS_CHECKSUM is False


def test_payload_validation_rules() -> None:
    # Empty payload valid by default
    ok, err = validate_payload_structure(b"")
    assert ok is True and err is None

    # 1-target valid payload: count=1, alarm=1, angle=0x80(0deg), dist=13m, dir=1, speed=3km/h, snr=123
    valid_one = bytes([1, 1, 0x80, 13, 1, 3, 123])
    ok, err = validate_payload_structure(valid_one)
    assert ok is True and err is None

    # Truncated / mismatched length
    ok, err = validate_payload_structure(bytes([1, 1, 0x80, 13]))
    assert ok is False and "mismatch" in (err or "")

    # Invalid alarm flag
    ok, err = validate_payload_structure(bytes([1, 0x05, 0x80, 13, 1, 3, 123]))
    assert ok is False and "alarm" in (err or "")

    # Invalid direction byte
    ok, err = validate_payload_structure(bytes([1, 1, 0x80, 13, 0x09, 3, 123]))
    assert ok is False and "direction" in (err or "")


def test_frame_and_command_builders() -> None:
    empty_frame = build_report_frame([])
    assert empty_frame == bytes.fromhex("F4 F3 F2 F1 00 00 F8 F7 F6 F5")

    one_frame = build_report_frame([(-10, 25, 0x01, 36, 150)], alarm_active=True)
    assert one_frame.startswith(REPORT_HEADER)
    assert one_frame.endswith(REPORT_TAIL)
    assert len(one_frame) == 4 + 2 + 2 + 5 + 4

    en_cmd = build_enable_config_command()
    assert en_cmd == bytes.fromhex("FD FC FB FA 04 00 FF 00 01 00 04 03 02 01")

    end_cmd = build_end_config_command()
    assert end_cmd == bytes.fromhex("FD FC FB FA 02 00 FE 00 04 03 02 01")

