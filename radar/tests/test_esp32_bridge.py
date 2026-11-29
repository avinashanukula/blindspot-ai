"""Unit tests for ESP32 JSON bridge driver and telemetry parsing."""

from __future__ import annotations

import json
from pathlib import Path
import sys

import pytest
import serial

PROJECT_ROOT = Path(__file__).resolve().parent.parent
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from radar.esp32_bridge import ESP32JsonBridgeDriver, parse_esp32_json_line  # noqa: E402
from radar.radar_config import SerialConfig  # noqa: E402
from radar.radar_interface import RadarInterface  # noqa: E402
from radar.radar_models import FrameStatus, MotionDirection, SourceMode  # noqa: E402


class _FakeClock:
    def __init__(self, now: float = 0.0) -> None:
        self.now = now

    def __call__(self) -> float:
        return self.now


class _FakeEspPort:
    def __init__(self, chunks: list[bytes | Exception]) -> None:
        self._chunks = list(chunks)
        self.is_open = True

    @property
    def in_waiting(self) -> int:
        if not self._chunks:
            return 0
        item = self._chunks[0]
        return len(item) if isinstance(item, bytes) else 1

    def read(self, size: int = 1) -> bytes:
        if not self._chunks:
            return b""
        item = self._chunks.pop(0)
        if isinstance(item, Exception):
            raise item
        return item

    def write(self, data: bytes) -> int:
        return len(data)

    def close(self) -> None:
        self.is_open = False


def test_parse_esp32_json_line_valid_stale_and_corrupt() -> None:
    assert parse_esp32_json_line('{"event":"ESP32_BLINDSPOT_BOOT"}\n', 1.0) is None

    valid_json = json.dumps(
        {
            "source_mode": "HARDWARE",
            "frame_id": 12,
            "frame_valid": True,
            "is_stale": False,
            "tracks": [
                {
                    "track_id": 1,
                    "distance_m": 11.5,
                    "closing_speed_mps": 4.2,
                    "angle_deg": -5.0,
                    "snr": 140,
                }
            ],
        }
    )
    frame = parse_esp32_json_line(valid_json, 2.0)
    assert frame is not None
    assert frame.is_valid is True
    assert frame.status == FrameStatus.VALID
    assert frame.source_mode == SourceMode.HARDWARE
    assert len(frame.targets) == 1
    assert frame.targets[0].distance_m == pytest.approx(11.5)
    assert frame.targets[0].direction == MotionDirection.APPROACHING

    stale_json = json.dumps(
        {
            "frame_id": 13,
            "frame_valid": False,
            "is_stale": True,
            "fault_reason": "Stale UART",
        }
    )
    stale_frame = parse_esp32_json_line(stale_json, 3.0)
    assert stale_frame is not None
    assert stale_frame.is_valid is False
    assert stale_frame.status == FrameStatus.STALE

    corrupt = parse_esp32_json_line("{broken_json", 4.0)
    assert corrupt is not None
    assert corrupt.status == FrameStatus.INVALID_PACKET
    assert corrupt.is_valid is False


def test_esp32_bridge_driver_lifecycle_and_disconnect() -> None:
    clock = _FakeClock(1.0)
    boot_line = b'{"event":"ESP32_BLINDSPOT_BOOT"}\n'
    data_line = (
        json.dumps(
            {
                "frame_id": 1,
                "frame_valid": True,
                "is_stale": False,
                "tracks": [{"track_id": 1, "distance_m": 8.0, "closing_speed_mps": 3.0, "angle_deg": 0.0, "snr": 100}],
            }
        ).encode("utf-8")
        + b"\n"
    )
    fake = _FakeEspPort([boot_line + data_line, serial.SerialException("USB unplugged")])
    driver = ESP32JsonBridgeDriver(
        SerialConfig(port="COM5"),
        serial_factory=lambda _: fake,
        clock=clock,
    )
    assert isinstance(driver, RadarInterface)

    with driver:
        f1 = driver.read_frame()
        assert f1.is_valid is True
        assert f1.targets[0].distance_m == pytest.approx(8.0)

        clock.now = 1.2
        f2 = driver.read_frame()
        assert f2.status == FrameStatus.DISCONNECTED
        assert f2.is_valid is False
