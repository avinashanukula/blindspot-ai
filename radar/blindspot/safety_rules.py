"""Configurable prototype risk thresholds and safety rule definitions.

DISCLAIMER:
All default numeric thresholds in this module are PROTOTYPE PARAMETERS for
research and simulation evaluation. They are NOT manufacturer-approved or
regulatory automotive safety thresholds and must be empirically validated.
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import IntEnum, Enum
from typing import Optional


class RiskLevel(IntEnum):
    """Ordered risk severity levels plus UNCERTAIN for invalid/stale frames."""

    SAFE = 0
    LOW = 1
    MEDIUM = 2
    HIGH = 3
    CRITICAL = 4
    UNCERTAIN = 5  # Invalid, disconnected, or stale sensor state (never SAFE)


class MeasurementReliabilityState(str, Enum):
    """Health/reliability state of measurements entering risk assessment."""

    CONFIDENT = "CONFIDENT"
    STALE_DATA = "STALE_DATA"
    INVALID_MEASUREMENT = "INVALID_MEASUREMENT"
    SENSOR_FAULT = "SENSOR_FAULT"


@dataclass
class RiskRuleConfig:
    """Configurable prototype thresholds for rule-based blind-spot risk scoring."""

    min_closing_speed_mps: float = 0.15
    critical_distance_m: float = 4.0
    critical_ttc_s: float = 1.5
    high_distance_m: float = 8.0
    high_ttc_s: float = 3.0
    medium_distance_m: float = 15.0
    medium_ttc_s: float = 5.0
    min_track_hits_for_confident: int = 2
    min_signal_quality: Optional[float] = None
    require_zone_occupancy_for_ttc: bool = True

    def validate(self) -> None:
        if self.min_closing_speed_mps < 0.0:
            raise ValueError("min_closing_speed_mps must be >= 0")
        if not (0.0 < self.critical_distance_m <= self.high_distance_m <= self.medium_distance_m):
            raise ValueError(
                "Distances must satisfy 0 < critical <= high <= medium"
            )
        if not (0.0 < self.critical_ttc_s <= self.high_ttc_s <= self.medium_ttc_s):
            raise ValueError(
                "TTC thresholds must satisfy 0 < critical <= high <= medium"
            )
        if self.min_track_hits_for_confident <= 0:
            raise ValueError("min_track_hits_for_confident must be > 0")


@dataclass
class WarningRuleConfig:
    """Configurable hysteresis, priority, and suppression settings for WarningEngine."""

    persistence_time_s: float = 0.3
    release_time_s: float = 0.8
    emergency_immediate_activation: bool = True
    suppress_duplicate_warnings: bool = True
    minimum_warning_risk: RiskLevel = RiskLevel.LOW

    def validate(self) -> None:
        if self.persistence_time_s < 0.0:
            raise ValueError("persistence_time_s must be >= 0")
        if self.release_time_s < 0.0:
            raise ValueError("release_time_s must be >= 0")

