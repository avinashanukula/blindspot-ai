"""Frame-level target processing orchestrating validation and kinematic analysis."""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Optional

from processing.direction_analysis import resolve_target_direction
from processing.distance_analysis import RangeBand, classify_range_band
from processing.measurement_validation import (
    RejectedTarget,
    ValidationConfig,
    validate_frame,
)
from processing.velocity_analysis import compute_relative_closing_speed, is_closing
from radar.radar_models import (
    FrameStatus,
    MotionDirection,
    RadarFrame,
    RadarTargetMeasurement,
    SourceMode,
)


@dataclass
class ProcessedTarget:
    """Validated target measurement enriched with derived SI kinematic properties."""

    measurement: RadarTargetMeasurement
    distance_m: float
    closing_speed_mps: Optional[float]
    direction: MotionDirection
    range_band: RangeBand
    is_closing: bool
    direction_conflict: bool = False
    angle_deg: Optional[float] = None
    signal_quality: Optional[float] = None


@dataclass
class ProcessedFrame:
    """Processed radar frame ready for filtering, tracking, and zone detection."""

    frame_id: int
    timestamp: float
    source_mode: SourceMode
    status: FrameStatus
    is_valid: bool
    is_stale: bool
    measurement_age_s: float
    fault_reason: Optional[str] = None
    targets: list[ProcessedTarget] = field(default_factory=list)
    rejected_targets: list[RejectedTarget] = field(default_factory=list)
    nearest_distance_m: Optional[float] = None
    max_closing_speed_mps: Optional[float] = None


class TargetProcessor:
    """Processes raw RadarFrame instances through validation and kinematic stages."""

    def __init__(
        self,
        validation_config: Optional[ValidationConfig] = None,
        stationary_deadband_mps: float = 0.15,
    ) -> None:
        self.validation_config = (
            validation_config if validation_config is not None else ValidationConfig()
        )
        self.validation_config.validate()
        self.stationary_deadband_mps = stationary_deadband_mps

    def process_frame(
        self,
        frame: RadarFrame,
        reference_time_s: Optional[float] = None,
    ) -> ProcessedFrame:
        """Validate frame & targets and derive range band, closing speed, and direction."""
        val_result = validate_frame(
            frame,
            config=self.validation_config,
            reference_time_s=reference_time_s,
        )

        processed_targets: list[ProcessedTarget] = []
        for target in val_result.valid_targets:
            assert target.distance_m is not None
            resolved_dir, dir_conflict = resolve_target_direction(
                target,
                stationary_deadband_mps=self.stationary_deadband_mps,
            )
            closing_speed = compute_relative_closing_speed(
                measured_radial_velocity_mps=target.radial_velocity_mps,
                direction=resolved_dir,
            )
            processed_targets.append(
                ProcessedTarget(
                    measurement=target,
                    distance_m=float(target.distance_m),
                    closing_speed_mps=closing_speed,
                    direction=resolved_dir,
                    range_band=classify_range_band(target.distance_m),
                    is_closing=is_closing(
                        closing_speed,
                        min_closing_speed_mps=self.stationary_deadband_mps,
                    ),
                    direction_conflict=dir_conflict,
                    angle_deg=target.angle_deg,
                    signal_quality=target.signal_quality,
                )
            )

        nearest_dist = (
            min(t.distance_m for t in processed_targets) if processed_targets else None
        )
        closing_speeds = [
            t.closing_speed_mps
            for t in processed_targets
            if t.closing_speed_mps is not None
        ]
        max_closing = max(closing_speeds) if closing_speeds else None

        return ProcessedFrame(
            frame_id=val_result.frame_id,
            timestamp=val_result.timestamp,
            source_mode=val_result.source_mode,
            status=val_result.frame_status,
            is_valid=val_result.frame_valid,
            is_stale=val_result.is_stale,
            measurement_age_s=val_result.measurement_age_s,
            fault_reason=val_result.fault_reason,
            targets=processed_targets,
            rejected_targets=val_result.rejected_targets,
            nearest_distance_m=nearest_dist,
            max_closing_speed_mps=max_closing,
        )
