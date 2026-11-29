"""Velocity and closing-speed analysis in SI units (m/s).

Sign convention (Section 6.5):
- Positive closing speed (V_c > 0): target distance to the radar is decreasing
  (approaching / closing target).
- Negative closing speed (V_c < 0): target distance is increasing (receding).
- When only relative radial velocity is provided by the radar sensor, it is
  used directly instead of fabricating absolute ego or target speeds.
"""

from __future__ import annotations

import math
from typing import Optional

from radar.radar_models import MotionDirection, RadarTargetMeasurement


def compute_relative_closing_speed(
    ego_speed_mps: Optional[float] = None,
    target_speed_mps: Optional[float] = None,
    measured_radial_velocity_mps: Optional[float] = None,
    direction: Optional[MotionDirection] = None,
) -> Optional[float]:
    """Compute closing speed V_c in m/s using documented sign conventions.

    Priority:
    1. If both ego_speed_mps and target_speed_mps are explicitly supplied in a
       collinear 1D closing convention (V_c = V_ego - V_target), return that.
    2. Otherwise, use measured_radial_velocity_mps directly (which already uses
       positive = approaching / closing). If magnitude is unsigned and direction
       is RECEDING, negate it.
    """
    if ego_speed_mps is not None and target_speed_mps is not None:
        if not (math.isfinite(ego_speed_mps) and math.isfinite(target_speed_mps)):
            return None
        return ego_speed_mps - target_speed_mps

    if measured_radial_velocity_mps is None or not math.isfinite(measured_radial_velocity_mps):
        return None

    if direction == MotionDirection.RECEDING and measured_radial_velocity_mps > 0.0:
        return -measured_radial_velocity_mps
    if direction == MotionDirection.APPROACHING and measured_radial_velocity_mps < 0.0:
        return -measured_radial_velocity_mps
    return measured_radial_velocity_mps


def is_closing(
    closing_speed_mps: Optional[float],
    min_closing_speed_mps: float = 0.15,
) -> bool:
    """Return True if closing speed exceeds the stationary deadband."""
    return closing_speed_mps is not None and closing_speed_mps > min_closing_speed_mps


def check_velocity_consistency(
    radial_velocity_mps: Optional[float],
    distance_rate_closing_mps: Optional[float],
    tolerance_mps: float = 3.0,
) -> Optional[bool]:
    """Compare Doppler radial velocity against finite-difference range closing rate.

    Returns None when either input is unavailable.
    """
    if radial_velocity_mps is None or distance_rate_closing_mps is None:
        return None
    return abs(radial_velocity_mps - distance_rate_closing_mps) <= tolerance_mps


def kmh_to_mps(speed_kmh: float) -> float:
    """Convert km/h to SI m/s."""
    return speed_kmh / 3.6


def mps_to_kmh(speed_mps: float) -> float:
    """Convert SI m/s to km/h (display layer only)."""
    return speed_mps * 3.6

