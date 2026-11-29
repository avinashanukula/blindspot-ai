"""Target radial direction classification and consistency checks."""

from __future__ import annotations

from typing import Optional

from radar.radar_models import MotionDirection, RadarTargetMeasurement


def classify_motion_direction(
    radial_velocity_mps: Optional[float],
    stationary_deadband_mps: float = 0.15,
) -> MotionDirection:
    """Determine MotionDirection from signed closing radial velocity."""
    if radial_velocity_mps is None:
        return MotionDirection.UNKNOWN
    if radial_velocity_mps > stationary_deadband_mps:
        return MotionDirection.APPROACHING
    if radial_velocity_mps < -stationary_deadband_mps:
        return MotionDirection.RECEDING
    return MotionDirection.STATIONARY


def resolve_target_direction(
    target: RadarTargetMeasurement,
    stationary_deadband_mps: float = 0.15,
) -> tuple[MotionDirection, bool]:
    """Resolve effective direction and detect conflicts with reported direction.

    Returns:
        (resolved_direction, has_conflict)
    """
    vel_dir = classify_motion_direction(
        target.radial_velocity_mps,
        stationary_deadband_mps=stationary_deadband_mps,
    )
    reported = target.direction

    if reported is None or reported == MotionDirection.UNKNOWN:
        return vel_dir, False

    if vel_dir == MotionDirection.UNKNOWN:
        return reported, False

    conflict = (
        (reported == MotionDirection.APPROACHING and vel_dir == MotionDirection.RECEDING)
        or (reported == MotionDirection.RECEDING and vel_dir == MotionDirection.APPROACHING)
    )
    return reported, conflict

