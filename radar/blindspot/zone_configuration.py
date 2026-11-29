"""Heavy-vehicle geometry, sensor mounting, and blind-spot zone configuration.

Vehicle Coordinate System (Right-Handed 2D Top-View, SI units):
- Origin (0.0, 0.0): Center of vehicle rear axle.
- +X axis: Forward along the longitudinal centerline (metres).
- +Y axis: Left lateral side (metres); -Y is right lateral side (metres).
- Yaw (deg): Counter-clockwise from +X (0=forward, +90=left, +/-180=rearward, -90=right).

Observability Enforcement (Section 9):
- When angle_supported is False (range-only mode), a single directional radar
  cannot discriminate left vs right lateral position. Only zones aligned with
  mounted_side are permitted, and opposing/multi-side zones are marked
  UNAVAILABLE.
- When angle_supported is True, zones whose geometry does not intersect the
  configured sensor FOV wedge [yaw - fov, yaw + fov] x [min_range, max_range]
  are automatically marked UNAVAILABLE for that sensor mount.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
import math
from pathlib import Path
from typing import Any, Optional

import yaml


DEFAULT_ZONES_PATH = Path(__file__).resolve().parent.parent / "config" / "radar_zones.yaml"


class ZoneConfigurationError(Exception):
    """Raised when blind-spot zone configuration is invalid."""


class ZoneType(str, Enum):
    """Supported blind-spot zone categories."""

    LEFT_SIDE = "LEFT_SIDE"
    RIGHT_SIDE = "RIGHT_SIDE"
    REAR_SIDE = "REAR_SIDE"
    CUSTOM = "CUSTOM"


class MountedSide(str, Enum):
    """Physical mounting side/face on the heavy vehicle."""

    LEFT = "LEFT"
    RIGHT = "RIGHT"
    REAR = "REAR"
    CUSTOM = "CUSTOM"


@dataclass
class VehicleDimensions:
    """Physical dimensions of the host heavy vehicle in metres."""

    name: str = "heavy_truck_prototype"
    length_m: float = 12.0
    width_m: float = 2.5
    rear_overhang_m: float = 2.2

    def validate(self) -> None:
        if self.length_m <= 0.0 or self.width_m <= 0.0:
            raise ZoneConfigurationError("Vehicle length_m and width_m must be > 0")
        if self.rear_overhang_m < 0.0 or self.rear_overhang_m >= self.length_m:
            raise ZoneConfigurationError("rear_overhang_m must be in [0, length_m)")

    @property
    def x_rear_m(self) -> float:
        return -self.rear_overhang_m

    @property
    def x_front_m(self) -> float:
        return self.length_m - self.rear_overhang_m

    @property
    def y_half_width_m(self) -> float:
        return self.width_m / 2.0


@dataclass
class SensorMountConfig:
    """Radar mounting pose and physical observability limits."""

    mount_id: str = "right_side_mirror_rearward"
    mounted_side: MountedSide = MountedSide.RIGHT
    x_m: float = 7.5
    y_m: float = -1.25
    yaw_deg: float = -168.0
    horizontal_fov_half_deg: float = 15.0
    min_valid_range_m: float = 1.0
    max_valid_range_m: float = 60.0
    angle_supported: bool = True
    angle_sign: int = 1

    def validate(self) -> None:
        if not isinstance(self.mounted_side, MountedSide):
            self.mounted_side = MountedSide(str(self.mounted_side).upper())
        if not 0.0 < self.horizontal_fov_half_deg <= 90.0:
            raise ZoneConfigurationError("horizontal_fov_half_deg must be in (0, 90]")
        if self.min_valid_range_m < 0.0 or self.max_valid_range_m <= self.min_valid_range_m:
            raise ZoneConfigurationError("Require 0 <= min_valid_range_m < max_valid_range_m")
        if self.angle_sign not in (-1, 1):
            raise ZoneConfigurationError("angle_sign must be +1 or -1")


@dataclass
class ZoneTimingConfig:
    """Freshness and warning hysteresis timing parameters (prototype defaults)."""

    freshness_threshold_s: float = 0.5
    warning_persistence_s: float = 0.4
    warning_release_s: float = 0.8

    def validate(self) -> None:
        if self.freshness_threshold_s <= 0.0:
            raise ZoneConfigurationError("freshness_threshold_s must be > 0")
        if self.warning_persistence_s < 0.0 or self.warning_release_s < 0.0:
            raise ZoneConfigurationError("persistence and release times must be >= 0")


@dataclass
class DetectionZone:
    """Rectangular blind-spot region in vehicle coordinates plus range bounds."""

    zone_id: str
    name: str
    zone_type: ZoneType
    x_min_m: float
    x_max_m: float
    y_min_m: float
    y_max_m: float
    min_range_m: float = 0.5
    max_range_m: float = 30.0
    enabled: bool = True

    def validate(self) -> None:
        if not self.zone_id:
            raise ZoneConfigurationError("zone_id must not be empty")
        if not isinstance(self.zone_type, ZoneType):
            self.zone_type = ZoneType(str(self.zone_type).upper())
        if self.x_max_m <= self.x_min_m or self.y_max_m <= self.y_min_m:
            raise ZoneConfigurationError(
                f"Zone {self.zone_id} requires x_max > x_min and y_max > y_min"
            )
        if self.min_range_m < 0.0 or self.max_range_m <= self.min_range_m:
            raise ZoneConfigurationError(
                f"Zone {self.zone_id} requires 0 <= min_range_m < max_range_m"
            )

    def contains_vehicle_point(self, x_m: float, y_m: float) -> bool:
        """Return True if vehicle-frame (x_m, y_m) lies within the zone box."""
        return (
            self.x_min_m <= x_m <= self.x_max_m
            and self.y_min_m <= y_m <= self.y_max_m
        )


@dataclass
class ZoneSupportStatus:
    """Documents whether a zone is physically observable by the sensor mount."""

    zone_id: str
    zone_type: ZoneType
    is_supported: bool
    coordinate_mode: str  # "VEHICLE_2D" or "RANGE_ONLY_LIMITED" or "UNAVAILABLE"
    reason: str


@dataclass
class BlindSpotZoneConfig:
    """Complete blind-spot zone configuration for a host heavy vehicle."""

    vehicle: VehicleDimensions = field(default_factory=VehicleDimensions)
    sensor_mount: SensorMountConfig = field(default_factory=SensorMountConfig)
    timing: ZoneTimingConfig = field(default_factory=ZoneTimingConfig)
    zones: list[DetectionZone] = field(default_factory=list)

    def validate(self) -> None:
        self.vehicle.validate()
        self.sensor_mount.validate()
        self.timing.validate()
        seen_ids: set[str] = set()
        for zone in self.zones:
            zone.validate()
            if zone.zone_id in seen_ids:
                raise ZoneConfigurationError(f"Duplicate zone_id: {zone.zone_id}")
            seen_ids.add(zone.zone_id)


def _rect_intersects_fov_wedge(
    zone: DetectionZone,
    mount: SensorMountConfig,
) -> bool:
    """Sample the sensor FOV wedge to verify physical overlap with zone box."""
    r_lo = max(mount.min_valid_range_m, zone.min_range_m)
    r_hi = min(mount.max_valid_range_m, zone.max_range_m)
    if r_hi < r_lo:
        return False

    fov = mount.horizontal_fov_half_deg
    # Dense enough angular + radial grid to cover narrow lateral blind-spot boxes
    n_ang = 31
    n_rad = 25
    for i in range(n_ang):
        ang_deg = mount.yaw_deg - fov + (2.0 * fov) * (i / (n_ang - 1))
        ang_rad = math.radians(ang_deg)
        cos_a = math.cos(ang_rad)
        sin_a = math.sin(ang_rad)
        for j in range(n_rad):
            r = r_lo + (r_hi - r_lo) * (j / (n_rad - 1))
            xv = mount.x_m + r * cos_a
            yv = mount.y_m + r * sin_a
            if zone.contains_vehicle_point(xv, yv):
                return True
    return False


def evaluate_zone_support(
    zone: DetectionZone,
    mount: SensorMountConfig,
) -> ZoneSupportStatus:
    """Check whether a zone can be validly monitored by the configured radar mount."""
    if not zone.enabled:
        return ZoneSupportStatus(
            zone_id=zone.zone_id,
            zone_type=zone.zone_type,
            is_supported=False,
            coordinate_mode="UNAVAILABLE",
            reason="Zone is disabled in configuration.",
        )

    expected_side_by_zone = {
        ZoneType.LEFT_SIDE: MountedSide.LEFT,
        ZoneType.RIGHT_SIDE: MountedSide.RIGHT,
        ZoneType.REAR_SIDE: MountedSide.REAR,
    }

    if not mount.angle_supported:
        # Range-only mode: cannot distinguish left vs right laterally!
        req_side = expected_side_by_zone.get(zone.zone_type)
        if req_side is not None and req_side != mount.mounted_side:
            return ZoneSupportStatus(
                zone_id=zone.zone_id,
                zone_type=zone.zone_type,
                is_supported=False,
                coordinate_mode="UNAVAILABLE",
                reason=(
                    f"Range-only mode cannot observe {zone.zone_type.value} from a "
                    f"{mount.mounted_side.value}-mounted single radar (no lateral angle)."
                ),
            )
        if zone.zone_type == ZoneType.CUSTOM and mount.mounted_side == MountedSide.CUSTOM:
            pass
        return ZoneSupportStatus(
            zone_id=zone.zone_id,
            zone_type=zone.zone_type,
            is_supported=True,
            coordinate_mode="RANGE_ONLY_LIMITED",
            reason=(
                "Range-only observability: zone evaluated strictly by radial range "
                "along the mounted sensor side without 2D lateral localization."
            ),
        )

    # Angle-supported mode: verify side compatibility AND geometric FOV intersection
    req_side = expected_side_by_zone.get(zone.zone_type)
    if (
        req_side is not None
        and mount.mounted_side != MountedSide.CUSTOM
        and req_side != mount.mounted_side
        and not _rect_intersects_fov_wedge(zone, mount)
    ):
        return ZoneSupportStatus(
            zone_id=zone.zone_id,
            zone_type=zone.zone_type,
            is_supported=False,
            coordinate_mode="UNAVAILABLE",
            reason=(
                f"Zone {zone.zone_type.value} lies outside the +/-{mount.horizontal_fov_half_deg:.0f} deg "
                f"FOV of the {mount.mounted_side.value}-mounted sensor."
            ),
        )

    if not _rect_intersects_fov_wedge(zone, mount):
        return ZoneSupportStatus(
            zone_id=zone.zone_id,
            zone_type=zone.zone_type,
            is_supported=False,
            coordinate_mode="UNAVAILABLE",
            reason=(
                f"Zone '{zone.zone_id}' does not intersect sensor FOV "
                f"(yaw={mount.yaw_deg:.1f} deg +/- {mount.horizontal_fov_half_deg:.1f} deg, "
                f"range=[{mount.min_valid_range_m}, {mount.max_valid_range_m}] m)."
            ),
        )

    return ZoneSupportStatus(
        zone_id=zone.zone_id,
        zone_type=zone.zone_type,
        is_supported=True,
        coordinate_mode="VEHICLE_2D",
        reason="Observable within configured sensor mount FOV and range bounds.",
    )


def load_zone_config(config_path: Optional[str | Path] = None) -> BlindSpotZoneConfig:
    """Load and validate BlindSpotZoneConfig from a YAML file."""
    path = Path(config_path) if config_path is not None else DEFAULT_ZONES_PATH
    if not path.exists():
        raise ZoneConfigurationError(f"Zone configuration file not found: {path}")

    try:
        with path.open("r", encoding="utf-8") as handle:
            raw: dict[str, Any] = yaml.safe_load(handle) or {}
    except (OSError, yaml.YAMLError) as exc:
        raise ZoneConfigurationError(f"Failed to read zone config {path}: {exc}") from exc

    if not isinstance(raw, dict):
        raise ZoneConfigurationError("Zone configuration YAML root must be a mapping")

    vehicle = VehicleDimensions(**(raw.get("vehicle") or {}))
    mount_raw = dict(raw.get("sensor_mount") or {})
    if "mounted_side" in mount_raw:
        mount_raw["mounted_side"] = MountedSide(str(mount_raw["mounted_side"]).upper())
    mount = SensorMountConfig(**mount_raw)
    timing = ZoneTimingConfig(**(raw.get("timing") or {}))

    zones: list[DetectionZone] = []
    for item in raw.get("zones") or []:
        z_data = dict(item)
        z_data["zone_type"] = ZoneType(str(z_data["zone_type"]).upper())
        zones.append(DetectionZone(**z_data))

    cfg = BlindSpotZoneConfig(
        vehicle=vehicle,
        sensor_mount=mount,
        timing=timing,
        zones=zones,
    )
    cfg.validate()
    return cfg

