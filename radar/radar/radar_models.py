"""Internal SI-unit data models for BLINDSPOT AI radar subsystem.

All internal physical quantities strictly use SI units:
- Distance: metres (m)
- Velocity: metres per second (m/s)
- Acceleration: metres per second squared (m/s^2)
- Angle: degrees (deg), relative to sensor boresight (0.0 deg = boresight)
- Time / timestamps: seconds (s)

Radial velocity sign convention:
- Positive (+): Target is approaching / closing toward the radar sensor
  (distance is decreasing).
- Negative (-): Target is receding / moving away from the radar sensor
  (distance is increasing).
- Zero (0.0): Target has zero radial velocity relative to the radar.
"""

from __future__ import annotations

from dataclasses import asdict, dataclass, field
from enum import Enum
import math
from typing import Any, Optional


class SourceMode(str, Enum):
    """Origin of a radar frame or measurement."""

    SIMULATED = "SIMULATED"
    HARDWARE = "HARDWARE"


class MotionDirection(str, Enum):
    """Target radial motion direction relative to the radar sensor."""

    APPROACHING = "APPROACHING"
    RECEDING = "RECEDING"
    STATIONARY = "STATIONARY"
    UNKNOWN = "UNKNOWN"


class FrameStatus(str, Enum):
    """Operational and integrity status of a received radar frame."""

    VALID = "VALID"
    DISCONNECTED = "DISCONNECTED"
    STALE = "STALE"
    DELAYED = "DELAYED"
    INVALID_PACKET = "INVALID_PACKET"
    PARTIAL_FRAME = "PARTIAL_FRAME"
    SENSOR_FAULT = "SENSOR_FAULT"


@dataclass
class SensorHealth:
    """Health and diagnostic snapshot for a radar source."""

    connected: bool
    source_mode: SourceMode
    last_frame_timestamp: Optional[float] = None
    measurement_age_s: Optional[float] = None
    is_stale: bool = False
    frames_received: int = 0
    invalid_frames: int = 0
    partial_frames: int = 0
    reconnections: int = 0
    fault_message: Optional[str] = None

    def to_dict(self) -> dict[str, Any]:
        """Serialize sensor health to a plain dictionary."""
        data = asdict(self)
        data["source_mode"] = self.source_mode.value
        return data


@dataclass
class RadarTargetMeasurement:
    """Standard internal measurement for a single radar target detection.

    Optional fields remain None when the active sensor or frame does not
    provide them. Never fabricate physical measurements.
    """

    timestamp: float
    source_mode: SourceMode
    measurement_valid: bool
    target_id: Optional[int] = None
    distance_m: Optional[float] = None
    radial_velocity_mps: Optional[float] = None
    direction: Optional[MotionDirection] = None
    angle_deg: Optional[float] = None
    signal_quality: Optional[float] = None
    raw_packet_reference: Optional[str] = None
    simulated_metadata: Optional[dict[str, Any]] = None

    def __post_init__(self) -> None:
        if not isinstance(self.source_mode, SourceMode):
            self.source_mode = SourceMode(self.source_mode)
        if self.direction is not None and not isinstance(self.direction, MotionDirection):
            self.direction = MotionDirection(self.direction)
        if self.source_mode == SourceMode.SIMULATED:
            meta = dict(self.simulated_metadata or {})
            meta.setdefault("label", "SIMULATED")
            self.simulated_metadata = meta
            if self.raw_packet_reference is None:
                self.raw_packet_reference = "SIMULATED:SYNTHETIC_TARGET"
            elif not self.raw_packet_reference.startswith("SIMULATED"):
                self.raw_packet_reference = f"SIMULATED:{self.raw_packet_reference}"

    @property
    def is_simulated(self) -> bool:
        """Return True when this measurement originated from the simulator."""
        return self.source_mode == SourceMode.SIMULATED

    def has_finite_distance(self) -> bool:
        """Return True if distance_m is present, finite, and non-negative."""
        return (
            self.distance_m is not None
            and math.isfinite(self.distance_m)
            and self.distance_m >= 0.0
        )

    def to_dict(self) -> dict[str, Any]:
        """Convert the measurement to a JSON-serializable dictionary."""
        return {
            "timestamp": self.timestamp,
            "target_id": self.target_id,
            "distance_m": self.distance_m,
            "radial_velocity_mps": self.radial_velocity_mps,
            "direction": self.direction.value if self.direction is not None else None,
            "angle_deg": self.angle_deg,
            "signal_quality": self.signal_quality,
            "measurement_valid": self.measurement_valid,
            "source_mode": self.source_mode.value,
            "raw_packet_reference": self.raw_packet_reference,
            "simulated_metadata": self.simulated_metadata,
        }


@dataclass
class GroundTruthTarget:
    """Synthetic ground-truth target state emitted ONLY by simulation scenarios.

    Kept strictly separate from radar measurements so evaluation can compare
    radar detections against known simulator state without leaking truth into
    the processing pipeline.
    """

    true_target_id: int
    timestamp: float
    distance_m: float
    radial_velocity_mps: float
    direction: MotionDirection
    angle_deg: Optional[float] = None
    acceleration_mps2: float = 0.0
    in_blindspot_zone: Optional[bool] = None
    label: str = "SIMULATED_GROUND_TRUTH"

    def to_dict(self) -> dict[str, Any]:
        """Serialize ground-truth state to a plain dictionary."""
        return {
            "true_target_id": self.true_target_id,
            "timestamp": self.timestamp,
            "distance_m": self.distance_m,
            "radial_velocity_mps": self.radial_velocity_mps,
            "direction": self.direction.value,
            "angle_deg": self.angle_deg,
            "acceleration_mps2": self.acceleration_mps2,
            "in_blindspot_zone": self.in_blindspot_zone,
            "label": self.label,
        }


@dataclass
class RadarFrame:
    """Single acquisition frame produced by either simulator or hardware driver."""

    frame_id: int
    timestamp: float
    source_mode: SourceMode
    targets: list[RadarTargetMeasurement] = field(default_factory=list)
    status: FrameStatus = FrameStatus.VALID
    is_valid: bool = True
    fault_reason: Optional[str] = None
    raw_packet_reference: Optional[str] = None
    measurement_delay_s: float = 0.0
    simulated_ground_truth: Optional[list[GroundTruthTarget]] = None

    def __post_init__(self) -> None:
        if not isinstance(self.source_mode, SourceMode):
            self.source_mode = SourceMode(self.source_mode)
        if not isinstance(self.status, FrameStatus):
            self.status = FrameStatus(self.status)
        if self.source_mode == SourceMode.SIMULATED:
            if self.raw_packet_reference is None:
                self.raw_packet_reference = f"SIMULATED:FRAME_{self.frame_id}"
            elif not self.raw_packet_reference.startswith("SIMULATED"):
                self.raw_packet_reference = f"SIMULATED:{self.raw_packet_reference}"

    @property
    def is_simulated(self) -> bool:
        """Return True when this frame originated from the simulator."""
        return self.source_mode == SourceMode.SIMULATED

    @property
    def target_count(self) -> int:
        """Return total number of target records in this frame."""
        return len(self.targets)

    @property
    def valid_target_count(self) -> int:
        """Return count of targets marked measurement_valid=True."""
        return sum(1 for target in self.targets if target.measurement_valid)

    def to_dict(self) -> dict[str, Any]:
        """Serialize frame and nested targets to a plain dictionary."""
        return {
            "frame_id": self.frame_id,
            "timestamp": self.timestamp,
            "source_mode": self.source_mode.value,
            "status": self.status.value,
            "is_valid": self.is_valid,
            "fault_reason": self.fault_reason,
            "raw_packet_reference": self.raw_packet_reference,
            "measurement_delay_s": self.measurement_delay_s,
            "targets": [t.to_dict() for t in self.targets],
            "simulated_ground_truth": (
                [gt.to_dict() for gt in self.simulated_ground_truth]
                if self.simulated_ground_truth is not None
                else None
            ),
        }

