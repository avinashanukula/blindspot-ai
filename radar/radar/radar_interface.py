"""Abstract interface and common exceptions for radar acquisition sources."""

from __future__ import annotations

from abc import ABC, abstractmethod
from types import TracebackType
from typing import Optional

from radar.radar_models import RadarFrame, SensorHealth, SourceMode


class RadarError(Exception):
    """Base exception for radar subsystem errors."""


class RadarConfigurationError(RadarError):
    """Raised when radar or simulator configuration is invalid."""


class RadarConnectionError(RadarError):
    """Raised when connecting to or communicating with a radar source fails."""


class RadarReadError(RadarError):
    """Raised on fatal read errors that cannot be returned as a fault frame."""


class RadarInterface(ABC):
    """Common contract implemented by both RadarSimulator and hardware drivers."""

    @abstractmethod
    def connect(self) -> bool:
        """Open/initialize the radar acquisition source.

        Returns:
            True if the source is connected and ready to yield frames.
        """

    @abstractmethod
    def disconnect(self) -> None:
        """Gracefully close/release the radar acquisition source."""

    @abstractmethod
    def is_connected(self) -> bool:
        """Return True if the acquisition source is currently connected."""

    @abstractmethod
    def read_frame(self) -> RadarFrame:
        """Acquire and return the next RadarFrame in SI units.

        Implementations should return explicit fault/disconnected/stale
        RadarFrame instances rather than silently fabricating valid data.
        """

    @abstractmethod
    def get_source_mode(self) -> SourceMode:
        """Return SourceMode.SIMULATED or SourceMode.HARDWARE."""

    @abstractmethod
    def get_health(self) -> SensorHealth:
        """Return current connection and integrity diagnostics."""

    def __enter__(self) -> "RadarInterface":
        self.connect()
        return self

    def __exit__(
        self,
        exc_type: Optional[type[BaseException]],
        exc_val: Optional[BaseException],
        exc_tb: Optional[TracebackType],
    ) -> None:
        self.disconnect()

