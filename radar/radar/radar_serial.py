"""UART/TTL hardware driver for HLK-LD2451 implementing RadarInterface (Mode B).

IMPORTANT HARDWARE VERIFICATION NOTICE:
Protocol framing and byte fields follow the official Hi-Link HLK-LD2451 V1.03
documentation and verified reference captures, but live UART operation with a
physical HLK-LD2451 unit remains HARDWARE-UNVERIFIED until bench-tested.
"""

from __future__ import annotations

import logging
import time
from typing import Callable, Optional, Protocol

import serial

from radar.radar_config import SerialConfig
from radar.radar_decoder import HLKLD2451Decoder
from radar.radar_interface import RadarConnectionError, RadarInterface
from radar.radar_models import (
    FrameStatus,
    RadarFrame,
    SensorHealth,
    SourceMode,
)
from radar.radar_protocol import HLKLD2451ProtocolConfig


logger = logging.getLogger("blindspot_ai.serial")


class SerialPortLike(Protocol):
    """Minimal serial port protocol enabling clean dependency injection in tests."""

    is_open: bool

    @property
    def in_waiting(self) -> int: ...

    def read(self, size: int = 1) -> bytes: ...

    def write(self, data: bytes) -> int: ...

    def close(self) -> None: ...


SerialFactory = Callable[[SerialConfig], SerialPortLike]


def _default_serial_factory(cfg: SerialConfig) -> SerialPortLike:
    parity_map = {
        "N": serial.PARITY_NONE,
        "E": serial.PARITY_EVEN,
        "O": serial.PARITY_ODD,
    }
    return serial.Serial(
        port=cfg.port,
        baudrate=cfg.baudrate,
        bytesize=cfg.bytesize,
        parity=parity_map.get(cfg.parity.upper(), serial.PARITY_NONE),
        stopbits=cfg.stopbits,
        timeout=cfg.timeout_s,
    )


class HLKLD2451SerialDriver(RadarInterface):
    """Buffered UART driver for HLK-LD2451 with reconnection and stale checks."""

    def __init__(
        self,
        serial_config: Optional[SerialConfig] = None,
        protocol_config: Optional[HLKLD2451ProtocolConfig] = None,
        serial_factory: Optional[SerialFactory] = None,
        clock: Callable[[], float] = time.monotonic,
        auto_reconnect: bool = True,
    ) -> None:
        self.config = serial_config if serial_config is not None else SerialConfig()
        self.config.validate()
        self.decoder = HLKLD2451Decoder(protocol_config=protocol_config)
        self._serial_factory = (
            serial_factory if serial_factory is not None else _default_serial_factory
        )
        self._clock = clock
        self._auto_reconnect = auto_reconnect

        self._port: Optional[SerialPortLike] = None
        self._connected = False
        self._pending_frames: list[RadarFrame] = []
        self._last_valid_timestamp: Optional[float] = None
        self._last_reconnect_attempt_s: Optional[float] = None
        self._last_partial_activity_s: Optional[float] = None

        self._frames_received = 0
        self._reconnections = 0
        self._fault_counter = 0
        self._last_fault_message: Optional[str] = None

    def connect(self) -> bool:
        """Open the configured UART port."""
        if self._connected and self._port is not None and self._port.is_open:
            return True
        try:
            self._port = self._serial_factory(self.config)
            self._connected = bool(getattr(self._port, "is_open", True))
            self._last_fault_message = None
            logger.info(
                "Connected HLK-LD2451 UART port=%s baud=%d (hardware_verified=%s)",
                self.config.port,
                self.config.baudrate,
                self.config.hardware_protocol_verified,
            )
            return self._connected
        except (serial.SerialException, OSError) as exc:
            self._connected = False
            self._port = None
            self._last_fault_message = f"UART connect failed on {self.config.port}: {exc}"
            logger.error(self._last_fault_message)
            raise RadarConnectionError(self._last_fault_message) from exc

    def disconnect(self) -> None:
        """Close the UART port and clear buffered incomplete frames."""
        if self._port is not None:
            try:
                self._port.close()
            except (serial.SerialException, OSError) as exc:
                logger.warning("Error while closing UART port %s: %s", self.config.port, exc)
            finally:
                self._port = None
        self._connected = False
        self._pending_frames.clear()
        self.decoder.reset()
        logger.info("Disconnected HLK-LD2451 UART port=%s", self.config.port)

    def is_connected(self) -> bool:
        """Return True when the UART handle is open."""
        return self._connected and self._port is not None and bool(self._port.is_open)

    def get_source_mode(self) -> SourceMode:
        """Return SourceMode.HARDWARE."""
        return SourceMode.HARDWARE

    def get_health(self) -> SensorHealth:
        """Return current connection, staleness, and decoder error statistics."""
        now_s = self._clock()
        age_s: Optional[float] = None
        is_stale = False
        if self._last_valid_timestamp is not None:
            age_s = max(0.0, now_s - self._last_valid_timestamp)
            is_stale = age_s > self.config.stale_threshold_s
        return SensorHealth(
            connected=self.is_connected(),
            source_mode=SourceMode.HARDWARE,
            last_frame_timestamp=self._last_valid_timestamp,
            measurement_age_s=age_s,
            is_stale=is_stale,
            frames_received=self._frames_received,
            invalid_frames=self.decoder.invalid_frame_count,
            partial_frames=self.decoder.partial_frame_count,
            reconnections=self._reconnections,
            fault_message=self._last_fault_message,
        )

    def _next_fault_id(self) -> int:
        self._fault_counter += 1
        return -self._fault_counter

    def _attempt_reconnect(self, now_s: float) -> bool:
        if not self._auto_reconnect:
            return False
        if (
            self._last_reconnect_attempt_s is not None
            and (now_s - self._last_reconnect_attempt_s) < self.config.reconnect_interval_s
        ):
            return False
        self._last_reconnect_attempt_s = now_s
        try:
            self._port = self._serial_factory(self.config)
            self._connected = bool(getattr(self._port, "is_open", True))
            if self._connected:
                self._reconnections += 1
                self.decoder.reset()
                self._last_fault_message = None
                logger.info("Reconnected HLK-LD2451 UART port=%s", self.config.port)
                return True
        except (serial.SerialException, OSError) as exc:
            self._last_fault_message = f"Reconnect failed on {self.config.port}: {exc}"
            logger.warning(self._last_fault_message)
        return False

    def read_frame(self) -> RadarFrame:
        """Read buffered UART bytes and return the next decoded or fault RadarFrame."""
        now_s = self._clock()

        if self._pending_frames:
            frame = self._pending_frames.pop(0)
            self._record_frame_stats(frame, now_s)
            return frame

        if not self.is_connected():
            if not self._attempt_reconnect(now_s):
                msg = self._last_fault_message or f"UART port {self.config.port} disconnected"
                return RadarFrame(
                    frame_id=self._next_fault_id(),
                    timestamp=now_s,
                    source_mode=SourceMode.HARDWARE,
                    targets=[],
                    status=FrameStatus.DISCONNECTED,
                    is_valid=False,
                    fault_reason=msg,
                )

        assert self._port is not None
        try:
            waiting = max(1, int(self._port.in_waiting))
            chunk = self._port.read(waiting)
        except (serial.SerialException, OSError) as exc:
            self._connected = False
            try:
                self._port.close()
            except Exception:
                pass
            self._port = None
            self._last_fault_message = f"UART read failure on {self.config.port}: {exc}"
            logger.error(self._last_fault_message)
            return RadarFrame(
                frame_id=self._next_fault_id(),
                timestamp=now_s,
                source_mode=SourceMode.HARDWARE,
                targets=[],
                status=FrameStatus.DISCONNECTED,
                is_valid=False,
                fault_reason=self._last_fault_message,
            )

        if chunk:
            self._last_partial_activity_s = now_s
            decoded = self.decoder.feed(chunk, timestamp_s=now_s)
            if decoded:
                self._pending_frames.extend(decoded)
                frame = self._pending_frames.pop(0)
                self._record_frame_stats(frame, now_s)
                return frame

        # No complete frame produced yet: check partial frame timeout or stale link
        if (
            self.decoder.buffered_bytes > 0
            and self._last_partial_activity_s is not None
            and (now_s - self._last_partial_activity_s) >= self.config.timeout_s
        ):
            partial_frame = self.decoder.flush_partial(timestamp_s=now_s)
            if partial_frame is not None:
                self._last_fault_message = partial_frame.fault_reason
                self._frames_received += 1
                return partial_frame

        if self._last_valid_timestamp is not None:
            age_s = now_s - self._last_valid_timestamp
            if age_s > self.config.stale_threshold_s:
                msg = (
                    f"Stale hardware stream: no valid frame for {age_s:.3f}s "
                    f"(threshold={self.config.stale_threshold_s:.3f}s)"
                )
                self._last_fault_message = msg
                return RadarFrame(
                    frame_id=self._next_fault_id(),
                    timestamp=self._last_valid_timestamp,
                    source_mode=SourceMode.HARDWARE,
                    targets=[],
                    status=FrameStatus.STALE,
                    is_valid=False,
                    measurement_delay_s=age_s,
                    fault_reason=msg,
                )

        # No data available yet before stale threshold: return explicit delayed/empty status
        return RadarFrame(
            frame_id=self._next_fault_id(),
            timestamp=now_s,
            source_mode=SourceMode.HARDWARE,
            targets=[],
            status=FrameStatus.DELAYED,
            is_valid=False,
            fault_reason="No complete HLK-LD2451 frame available in read cycle",
        )

    def _record_frame_stats(self, frame: RadarFrame, now_s: float) -> None:
        self._frames_received += 1
        if frame.is_valid:
            self._last_valid_timestamp = now_s
            self._last_fault_message = None
        else:
            self._last_fault_message = frame.fault_reason

