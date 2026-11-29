"""Measurement validation and quality gating for BLINDSPOT AI."""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import Optional

from radar.radar_models import (
    FrameStatus,
    RadarFrame,
    RadarTargetMeasurement,
    SourceMode,
)


@dataclass
class ValidationConfig:
    """Configurable bounds for validating incoming radar frames and targets."""

    min_range_m: float = 0.2
    max_range_m: float = 100.0
    max_abs_radial_velocity_mps: float = 70.0
    max_abs_angle_deg: float = 45.0
    min_signal_quality: float = 0.0
    stale_threshold_s: float = 0.5
    allow_delayed_frames: bool = True

    def validate(self) -> None:
        if self.min_range_m < 0.0 or self.max_range_m <= self.min_range_m:
            raise ValueError("Invalid range bounds in ValidationConfig")
        if self.max_abs_radial_velocity_mps <= 0.0:
            raise ValueError("max_abs_radial_velocity_mps must be > 0")
        if self.max_abs_angle_deg <= 0.0:
            raise ValueError("max_abs_angle_deg must be > 0")
        if self.stale_threshold_s <= 0.0:
            raise ValueError("stale_threshold_s must be > 0")


@dataclass
class RejectedTarget:
    """Record of a measurement rejected during validation and why."""

    measurement: RadarTargetMeasurement
    reasons: list[str]


@dataclass
class FrameValidationResult:
    """Result of validating a RadarFrame and its target list."""

    frame_id: int
    timestamp: float
    source_mode: SourceMode
    frame_status: FrameStatus
    frame_valid: bool
    is_stale: bool
    measurement_age_s: float
    fault_reason: Optional[str]
    valid_targets: list[RadarTargetMeasurement] = field(default_factory=list)
    rejected_targets: list[RejectedTarget] = field(default_factory=list)


def validate_target_measurement(
    target: RadarTargetMeasurement,
    config: Optional[ValidationConfig] = None,
) -> tuple[bool, list[str]]:
    """Validate a single RadarTargetMeasurement against physical and quality limits."""
    cfg = config if config is not None else ValidationConfig()
    reasons: list[str] = []

    if not target.measurement_valid:
        reasons.append("measurement_valid=False")

    if not math.isfinite(target.timestamp) or target.timestamp < 0.0:
        reasons.append("invalid_timestamp")

    if target.distance_m is None or not math.isfinite(target.distance_m):
        reasons.append("missing_or_nonfinite_distance")
    elif target.distance_m < cfg.min_range_m or target.distance_m > cfg.max_range_m:
        reasons.append(
            f"distance_out_of_bounds({target.distance_m:.2f}m not in [{cfg.min_range_m}, {cfg.max_range_m}])"
        )

    if target.radial_velocity_mps is not None:
        if not math.isfinite(target.radial_velocity_mps):
            reasons.append("nonfinite_radial_velocity")
        elif abs(target.radial_velocity_mps) > cfg.max_abs_radial_velocity_mps:
            reasons.append(
                f"velocity_out_of_bounds({target.radial_velocity_mps:.2f}m/s)"
            )

    if target.angle_deg is not None:
        if not math.isfinite(target.angle_deg):
            reasons.append("nonfinite_angle")
        elif abs(target.angle_deg) > cfg.max_abs_angle_deg:
            reasons.append(f"angle_out_of_bounds({target.angle_deg:.2f}deg)")

    if target.signal_quality is not None:
        if not math.isfinite(target.signal_quality):
            reasons.append("nonfinite_signal_quality")
        elif target.signal_quality < cfg.min_signal_quality:
            reasons.append(
                f"low_signal_quality({target.signal_quality:.1f} < {cfg.min_signal_quality:.1f})"
            )

    return (len(reasons) == 0), reasons


def validate_frame(
    frame: RadarFrame,
    config: Optional[ValidationConfig] = None,
    reference_time_s: Optional[float] = None,
) -> FrameValidationResult:
    """Validate frame integrity, freshness, and each contained target measurement."""
    cfg = config if config is not None else ValidationConfig()
    cfg.validate()

    age_s = max(0.0, frame.measurement_delay_s)
    if reference_time_s is not None and math.isfinite(reference_time_s):
        age_s = max(age_s, reference_time_s - frame.timestamp)

    is_stale = (
        frame.status == FrameStatus.STALE
        or age_s > cfg.stale_threshold_s
    )

    frame_valid = frame.is_valid and not is_stale
    if frame.status == FrameStatus.DELAYED and not cfg.allow_delayed_frames:
        frame_valid = False

    fault_reason = frame.fault_reason
    if is_stale and fault_reason is None:
        fault_reason = (
            f"Stale measurement (age={age_s:.3f}s > threshold={cfg.stale_threshold_s:.3f}s)"
        )

    valid_targets: list[RadarTargetMeasurement] = []
    rejected_targets: list[RejectedTarget] = []

    if not frame_valid:
        reason = fault_reason or f"Invalid frame status: {frame.status.value}"
        for target in frame.targets:
            rejected_targets.append(RejectedTarget(measurement=target, reasons=[reason]))
        return FrameValidationResult(
            frame_id=frame.frame_id,
            timestamp=frame.timestamp,
            source_mode=frame.source_mode,
            frame_status=FrameStatus.STALE if is_stale else frame.status,
            frame_valid=False,
            is_stale=is_stale,
            measurement_age_s=age_s,
            fault_reason=fault_reason,
            valid_targets=[],
            rejected_targets=rejected_targets,
        )

    for target in frame.targets:
        ok, reasons = validate_target_measurement(target, cfg)
        if ok:
            valid_targets.append(target)
        else:
            rejected_targets.append(RejectedTarget(measurement=target, reasons=reasons))

    return FrameValidationResult(
        frame_id=frame.frame_id,
        timestamp=frame.timestamp,
        source_mode=frame.source_mode,
        frame_status=frame.status,
        frame_valid=True,
        is_stale=False,
        measurement_age_s=age_s,
        fault_reason=fault_reason,
        valid_targets=valid_targets,
        rejected_targets=rejected_targets,
    )
