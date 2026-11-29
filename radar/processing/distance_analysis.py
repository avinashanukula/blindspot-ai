"""Distance analysis helpers in SI units (metres)."""

from __future__ import annotations

from enum import Enum
from typing import Iterable, Optional

from radar.radar_models import RadarTargetMeasurement


class RangeBand(str, Enum):
    """Coarse proximity bands relative to the radar mounting origin."""

    IMMEDIATE = "IMMEDIATE"   # <= 3.0 m
    NEAR = "NEAR"             # 3.0 m < d <= 10.0 m
    MEDIUM = "MEDIUM"         # 10.0 m < d <= 25.0 m
    FAR = "FAR"               # > 25.0 m
    UNKNOWN = "UNKNOWN"


def classify_range_band(
    distance_m: Optional[float],
    immediate_max_m: float = 3.0,
    near_max_m: float = 10.0,
    medium_max_m: float = 25.0,
) -> RangeBand:
    """Classify a target's distance into a coarse range band."""
    if distance_m is None or distance_m < 0.0:
        return RangeBand.UNKNOWN
    if distance_m <= immediate_max_m:
        return RangeBand.IMMEDIATE
    if distance_m <= near_max_m:
        return RangeBand.NEAR
    if distance_m <= medium_max_m:
        return RangeBand.MEDIUM
    return RangeBand.FAR


def compute_closing_rate_from_distances(
    previous_distance_m: float,
    current_distance_m: float,
    dt_s: float,
) -> Optional[float]:
    """Compute finite-difference closing speed (positive when distance decreases).

    Returns:
        (previous_distance_m - current_distance_m) / dt_s in m/s, or None if dt_s <= 0.
    """
    if dt_s <= 0.0:
        return None
    return (previous_distance_m - current_distance_m) / dt_s


def find_nearest_target(
    targets: Iterable[RadarTargetMeasurement],
) -> Optional[RadarTargetMeasurement]:
    """Return the valid target with minimum finite distance_m, or None."""
    candidates = [
        t for t in targets if t.measurement_valid and t.has_finite_distance()
    ]
    if not candidates:
        return None
    return min(candidates, key=lambda t: t.distance_m)  # type: ignore[arg-type, return-value]


def summarize_distances(targets: Iterable[RadarTargetMeasurement]) -> dict[str, Optional[float]]:
    """Compute min, max, and mean distance across valid measurements."""
    distances = [
        float(t.distance_m)
        for t in targets
        if t.measurement_valid and t.has_finite_distance()
    ]
    if not distances:
        return {"min_distance_m": None, "max_distance_m": None, "mean_distance_m": None}
    return {
        "min_distance_m": min(distances),
        "max_distance_m": max(distances),
        "mean_distance_m": sum(distances) / len(distances),
    }

