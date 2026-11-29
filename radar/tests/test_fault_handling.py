"""Unit tests for HLKLD2451SerialDriver fault handling, reconnection, and shutdown (Phase 4)."""

from __future__ import annotations

from pathlib import Path
import sys

import pytest
import serial

PROJECT_ROOT = Path(__file__).resolve().parent.parent
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from radar.radar_config import SerialConfig  # noqa: E402
from radar.radar_interface import RadarConnectionError, RadarInterface  # noqa: E402
from radar.radar_models import FrameStatus, SourceMode  # noqa: E402
from radar.radar_protocol import build_report_frame  # noqa: E402
from radar.radar_serial import HLKLD2451SerialDriver  # noqa: E402


class FakeClock:
    def __init__(self, start: float = 0.0) -> None:
        self.now = start

    def __call__(self) -> float:
        return self.now

    def advance(self, dt: float) -> None:
        self.now += dt


class FakeSerialPort:
    """Scripted serial port substitute for deterministic UART testing."""

    def __init__(self, chunks: list[bytes | Exception]) -> None:
        self._chunks = list(chunks)
        self.is_open = True
        self.closed = False

    @property
    def in_waiting(self) -> int:
        if not self._chunks:
            return 0
        head = self._chunks[0]
        return len(head) if isinstance(head, bytes) else 1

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
        self.closed = True


def test_serial_driver_valid_partial_and_malformed_frames() -> None:
    clock = FakeClock(10.0)
    pkt1 = build_report_frame([(0, 18, 0x01, 36, 200)], alarm_active=True)
    bad_pkt = bytes.fromhex("F4 F3 F2 F1 07 00 01 01 80 10 09 20 50 F8 F7 F6 F5")  # invalid dir 0x09
    half_pkt = pkt1[:6]

    fake_port = FakeSerialPort([pkt1, bad_pkt, half_pkt, b""])
    cfg = SerialConfig(port="COM_TEST", timeout_s=0.2, stale_threshold_s=0.5)
    driver = HLKLD2451SerialDriver(
        serial_config=cfg,
        serial_factory=lambda _: fake_port,
        clock=clock,
    )

    assert isinstance(driver, RadarInterface)
    assert driver.get_source_mode() == SourceMode.HARDWARE

    with driver:
        assert driver.is_connected() is True
        f1 = driver.read_frame()
        assert f1.is_valid is True
        assert f1.source_mode == SourceMode.HARDWARE
        assert f1.targets[0].distance_m == pytest.approx(18.0)

        clock.advance(0.1)
        f2 = driver.read_frame()
        assert f2.is_valid is False
        assert f2.status == FrameStatus.INVALID_PACKET

        # Read partial frame, then advance past timeout_s -> PARTIAL_FRAME fault
        clock.advance(0.1)
        f3 = driver.read_frame()
        assert f3.is_valid is False
        assert f3.status == FrameStatus.DELAYED

        clock.advance(0.25)
        f4 = driver.read_frame()
        assert f4.is_valid is False
        assert f4.status == FrameStatus.PARTIAL_FRAME

    # Graceful shutdown verified
    assert fake_port.closed is True
    assert driver.is_connected() is False


def test_serial_disconnection_reconnection_and_stale_detection() -> None:
    clock = FakeClock(0.0)
    pkt_valid = build_report_frame([(5, 12, 0x01, 18, 160)], alarm_active=True)
    pkt_after = build_report_frame([(2, 10, 0x01, 18, 175)], alarm_active=True)

    port1 = FakeSerialPort([pkt_valid, serial.SerialException("USB unplugged")])
    port2 = FakeSerialPort([pkt_after, b"", b""])
    ports = [port1, port2]

    cfg = SerialConfig(
        port="COM_TEST",
        timeout_s=0.1,
        reconnect_interval_s=0.5,
        stale_threshold_s=0.4,
    )
    driver = HLKLD2451SerialDriver(
        serial_config=cfg,
        serial_factory=lambda _: ports.pop(0),
        clock=clock,
        auto_reconnect=True,
    )

    driver.connect()
    f_ok = driver.read_frame()
    assert f_ok.is_valid is True

    # Mid-stream SerialException -> DISCONNECTED
    clock.advance(0.1)
    f_drop = driver.read_frame()
    assert f_drop.status == FrameStatus.DISCONNECTED
    assert f_drop.is_valid is False
    assert driver.is_connected() is False

    # Reconnect after reconnect_interval_s elapses
    clock.advance(0.6)
    f_rec = driver.read_frame()
    assert f_rec.is_valid is True
    assert f_rec.targets[0].distance_m == pytest.approx(10.0)
    assert driver.get_health().reconnections == 1

    # Silence exceeding stale_threshold_s -> STALE
    clock.advance(0.2)
    f_delayed = driver.read_frame()
    assert f_delayed.status == FrameStatus.DELAYED

    clock.advance(0.3)
    f_stale = driver.read_frame()
    assert f_stale.status == FrameStatus.STALE
    assert f_stale.is_valid is False
    assert driver.get_health().is_stale is True

    driver.disconnect()


def test_serial_connect_failure_raises_radar_connection_error() -> None:
    def failing_factory(_: SerialConfig) -> FakeSerialPort:
        raise serial.SerialException("Port busy")

    driver = HLKLD2451SerialDriver(serial_factory=failing_factory)
    with pytest.raises(RadarConnectionError):
        driver.connect()
