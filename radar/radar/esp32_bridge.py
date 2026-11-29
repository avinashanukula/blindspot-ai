"""Python host bridge driver for ESP32 HLK-LD2451 JSON telemetry mode.

Note:
- When the ESP32 firmware runs with ESP32_OUTPUT_MODE = ESP32_OUTPUT_MODE_BINARY,
  use HLKLD2451SerialDriver (radar/radar_serial.py) directly on the ESP32 COM port.
- When the ESP32 firmware runs with ESP32_OUTPUT_MODE = ESP32_OUTPUT_MODE_JSON,
  use ESP32JsonBridgeDriver below to ingest ESP32 edge JSON lines into the
  standard RadarInterface / RadarFrame pipeline.
- Physical ESP32 + HLK-LD2451 operation remains HARDWARE-UNVERIFIED until
  bench-tested on live hardware.
"""

from __future__ import annotations

import json
import logging
import time
from typing import Any, Callable, Optional

import serial

from processing.direction_analysis import classify_motion_direction
from radar.radar_config import SerialConfig
from radar.radar_interface import RadarConnectionError, RadarInterface
from radar.radar_models import (
    FrameStatus,
    RadarFrame,
    RadarTargetMeasurement,
    SensorHealth,
    SourceMode,
)
from radar.radar_serial import SerialFactory, _default_serial_factory, SerialPortLike


logger = logging.getLogger("blindspot_ai.esp32_bridge")


def parse_esp32_json_line(line: str, host_timestamp_s: float) -> Optional[RadarFrame]:
    """Parse one JSON line emitted by ld2451_blindspot_node.ino into RadarFrame.

    Returns None for informational boot/event lines without frame telemetry.
    Returns an INVALID_PACKET RadarFrame if JSON is malformed.
    """
    stripped = line.strip()
    if not stripped:
        return None

    try:
        payload: dict[str, Any] = json.loads(stripped)
    except json.JSONDecodeError as exc:
        return RadarFrame(
            frame_id=-1,
            timestamp=host_timestamp_s,
            source_mode=SourceMode.HARDWARE,
            targets=[],
            status=FrameStatus.INVALID_PACKET,
            is_valid=False,
            fault_reason=f"Malformed ESP32 JSON line: {exc}",
            raw_packet_reference=f"ESP32_RAW:{stripped[:80]}",
        )

    if "event" in payload and "frame_valid" not in payload:
        logger.info("ESP32 event received: %s", payload.get("event"))
        return None

    frame_id = int(payload.get("frame_id", 0))
    frame_valid = bool(payload.get("frame_valid", False))
    is_stale = bool(payload.get("is_stale", False))
    fault_reason = payload.get("fault_reason") or None

    if is_stale:
        status = FrameStatus.STALE
    elif not frame_valid:
        status = FrameStatus.INVALID_PACKET
    else:
        status = FrameStatus.VALID

    targets: list[RadarTargetMeasurement] = []
    if frame_valid and not is_stale:
        for trk in payload.get("tracks", []):
            vel = float(trk["closing_speed_mps"]) if trk.get("closing_speed_mps") is not None else None
            targets.append(
                RadarTargetMeasurement(
                    timestamp=host_timestamp_s,
                    target_id=int(trk["track_id"]) if trk.get("track_id") is not None else None,
                    distance_m=float(trk["distance_m"]) if trk.get("distance_m") is not None else None,
                    radial_velocity_mps=vel,
                    direction=classify_motion_direction(vel),
                    angle_deg=float(trk["angle_deg"]) if trk.get("angle_deg") is not None else None,
                    signal_quality=float(trk["snr"]) if trk.get("snr") is not None else None,
                    measurement_valid=True,
                    source_mode=SourceMode.HARDWARE,
                    raw_packet_reference=f"ESP32_JSON:FRAME_{frame_id}",
                )
            )

    return RadarFrame(
        frame_id=frame_id,
        timestamp=host_timestamp_s,
        source_mode=SourceMode.HARDWARE,
        targets=targets,
        status=status,
        is_valid=frame_valid and not is_stale,
        fault_reason=fault_reason if not (frame_valid and not is_stale) else None,
        raw_packet_reference=f"ESP32_JSON:FRAME_{frame_id}",
    )


class ESP32JsonBridgeDriver(RadarInterface):
    """Serial JSON-line bridge driver for ESP32 HLK-LD2451 nodes."""

    def __init__(
        self,
        serial_config: Optional[SerialConfig] = None,
        serial_factory: Optional[SerialFactory] = None,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        self.config = serial_config if serial_config is not None else SerialConfig()
        self.config.validate()
        self._serial_factory = (
            serial_factory if serial_factory is not None else _default_serial_factory
        )
        self._clock = clock
        self._port: Optional[SerialPortLike] = None
        self._connected = False
        self._line_buffer = bytearray()
        self._last_valid_ts: Optional[float] = None
        self._frames_received = 0
        self._invalid_frames = 0
        self._last_fault: Optional[str] = None

    def connect(self) -> bool:
        if self._connected and self._port is not None and self._port.is_open:
            return True
        try:
            self._port = self._serial_factory(self.config)
            self._connected = bool(getattr(self._port, "is_open", True))
            self._last_fault = None
            return self._connected
        except (serial.SerialException, OSError) as exc:
            self._connected = False
            self._port = None
            self._last_fault = f"ESP32 USB UART connect failed: {exc}"
            raise RadarConnectionError(self._last_fault) from exc

    def disconnect(self) -> None:
        if self._port is not None:
            try:
                self._port.close()
            except (serial.SerialException, OSError):
                pass
            finally:
                self._port = None
        self._connected = False
        self._line_buffer.clear()

    def is_connected(self) -> bool:
        return self._connected and self._port is not None and bool(self._port.is_open)

    def get_source_mode(self) -> SourceMode:
        return SourceMode.HARDWARE

    def get_health(self) -> SensorHealth:
        now_s = self._clock()
        age = (now_s - self._last_valid_ts) if self._last_valid_ts is not None else None
        is_stale = (age is not None) and (age > self.config.stale_threshold_s)
        return SensorHealth(
            connected=self.is_connected(),
            source_mode=SourceMode.HARDWARE,
            last_frame_timestamp=self._last_valid_ts,
            measurement_age_s=age,
            is_stale=is_stale,
            frames_received=self._frames_received,
            invalid_frames=self._invalid_frames,
            fault_message=self._last_fault,
        )

    def read_frame(self) -> RadarFrame:
        now_s = self._clock()
        if not self.is_connected():
            return RadarFrame(
                frame_id=-1,
                timestamp=now_s,
                source_mode=SourceMode.HARDWARE,
                targets=[],
                status=FrameStatus.DISCONNECTED,
                is_valid=False,
                fault_reason=self._last_fault or "ESP32 USB UART disconnected",
            )

        assert self._port is not None
        try:
            waiting = max(1, int(self._port.in_waiting))
            chunk = self._port.read(waiting)
        except (serial.SerialException, OSError) as exc:
            self.disconnect()
            self._last_fault = f"ESP32 USB UART error: {exc}"
            return RadarFrame(
                frame_id=-1,
                timestamp=now_s,
                source_mode=SourceMode.HARDWARE,
                targets=[],
                status=FrameStatus.DISCONNECTED,
                is_valid=False,
                fault_reason=self._last_fault,
            )

        if chunk:
            self._line_buffer.extend(chunk)

        while b"\n" in self._line_buffer:
            idx = self._line_buffer.index(b"\n")
            raw_line = bytes(self._line_buffer[:idx]).decode("utf-8", errors="replace")
            del self._line_buffer[: idx + 1]
            frame = parse_esp32_json_line(raw_line, now_s)
            if frame is None:
                continue
            self._frames_received += 1
            if frame.is_valid:
                self._last_valid_ts = now_s
                self._last_fault = None
            else:
                self._invalid_frames += 1
                self._last_fault = frame.fault_reason
            return frame

        if self._last_valid_ts is not None and (now_s - self._last_valid_ts) > self.config.stale_threshold_s:
            msg = "Stale ESP32 JSON telemetry stream"
            self._last_fault = msg
            return RadarFrame(
                frame_id=-1,
                timestamp=self._last_valid_ts,
                source_mode=SourceMode.HARDWARE,
                targets=[],
                status=FrameStatus.STALE,
                is_valid=False,
                measurement_delay_s=now_s - self._last_valid_ts,
                fault_reason=msg,
            )

        return RadarFrame(
            frame_id=-1,
            timestamp=now_s,
            source_mode=SourceMode.HARDWARE,
            targets=[],
            status=FrameStatus.DELAYED,
            is_valid=False,
            fault_reason="Waiting for complete ESP32 JSON telemetry line",
        )
