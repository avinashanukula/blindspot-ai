"""Sensor-to-vehicle coordinate transforms and blind-spot zone occupancy engine."""

from __future__ import annotations

from dataclasses import dataclass, field
import logging
import math
from typing import Optional

from blindspot.zone_configuration import (
    BlindSpotZoneConfig,
    DetectionZone,
    SensorMountConfig,
    ZoneSupportStatus,
    evaluate_zone_support,
)
from radar.radar_models import SourceMode
from radar.radar_tracker import TrackedTarget, TrackingFrameResult


logger = logging.getLogger("blindspot_ai.zone_detection")


@dataclass
class TargetZoneState:
    """Zone evaluation result for a single tracked target."""

    track_id: int
    distance_m: float
    closing_speed_mps: float
    angle_deg: Optional[float]
    vehicle_x_m: Optional[float]
    vehicle_y_m: Optional[float]
    coordinate_mode: str
    occupied_zone_ids: list[str] = field(default_factory=list)
    in_any_supported_zone: bool = False
    is_stale: bool = False
    source_mode: SourceMode = SourceMode.SIMULATED


@dataclass
class ZoneOccupancyStatus:
    """Occupancy and entry/exit transition snapshot for one supported zone."""

    zone_id: str
    zone_name: str
    occupied: bool
    active_track_ids: list[int] = field(default_factory=list)
    entered_track_ids: list[int] = field(default_factory=list)
    exited_track_ids: list[int] = field(default_factory=list)
    nearest_distance_m: Optional[float] = None


@dataclass
class BlindSpotFrameResult:
    """Complete blind-spot zone assessment for one tracking frame."""

    frame_id: int
    timestamp: float
    source_mode: SourceMode
    frame_valid: bool
    is_stale: bool
    fault_reason: Optional[str]
    available_zones: list[ZoneSupportStatus] = field(default_factory=list)
    unavailable_zones: list[ZoneSupportStatus] = field(default_factory=list)
    zone_statuses: dict[str, ZoneOccupancyStatus] = field(default_factory=dict)
    target_states: list[TargetZoneState] = field(default_factory=list)
    any_zone_occupied: bool = False


def sensor_to_vehicle_coordinates(
    distance_m: float,
    angle_deg: Optional[float],
    mount: SensorMountConfig,
) -> Optional[tuple[float, float]]:
    """Transform polar radar (distance_m, angle_deg) to 2D vehicle (x_m, y_m).

    Returns None when angle_deg is unavailable or mount.angle_supported is False,
    preventing fabrication of lateral coordinates.
    """
    if not mount.angle_supported or angle_deg is None or not math.isfinite(angle_deg):
        return None
    if not math.isfinite(distance_m) or distance_m < 0.0:
        return None

    phi_rad = math.radians(mount.yaw_deg + mount.angle_sign * angle_deg)
    x_v = mount.x_m + distance_m * math.cos(phi_rad)
    y_v = mount.y_m + distance_m * math.sin(phi_rad)
    return x_v, y_v


class ZoneOccupancyEngine:
    """Evaluates tracked targets against physically observable blind-spot zones."""

    def __init__(self, config: Optional[BlindSpotZoneConfig] = None) -> None:
        self.config = config if config is not None else BlindSpotZoneConfig()
        self.config.validate()

        self._zone_support: dict[str, ZoneSupportStatus] = {}
        self._supported_zones: list[DetectionZone] = []
        self._unavailable_zones: list[ZoneSupportStatus] = []
        self._previous_occupants: dict[str, set[int]] = {}
        self._refresh_zone_support()

    def _refresh_zone_support(self) -> None:
        self._zone_support.clear()
        self._supported_zones.clear()
        self._unavailable_zones.clear()

        for zone in self.config.zones:
            status = evaluate_zone_support(zone, self.config.sensor_mount)
            self._zone_support[zone.zone_id] = status
            if status.is_supported:
                self._supported_zones.append(zone)
                self._previous_occupants.setdefault(zone.zone_id, set())
            else:
                self._unavailable_zones.append(status)
                logger.info(
                    "Zone '%s' marked UNAVAILABLE: %s", zone.zone_id, status.reason
                )

    def reset(self) -> None:
        """Clear zone occupancy transition history."""
        for key in self._previous_occupants:
            self._previous_occupants[key].clear()

    @property
    def available_zone_statuses(self) -> list[ZoneSupportStatus]:
        return [
            self._zone_support[z.zone_id] for z in self._supported_zones
        ]

    @property
    def unavailable_zone_statuses(self) -> list[ZoneSupportStatus]:
        return list(self._unavailable_zones)

    def _target_in_zone(
        self,
        track: TrackedTarget,
        zone: DetectionZone,
        vehicle_xy: Optional[tuple[float, float]],
    ) -> bool:
        mount = self.config.sensor_mount
        r_min = max(mount.min_valid_range_m, zone.min_range_m)
        r_max = min(mount.max_valid_range_m, zone.max_range_m)
        if not (r_min <= track.distance_m <= r_max):
            return False

        support = self._zone_support[zone.zone_id]
        if support.coordinate_mode == "RANGE_ONLY_LIMITED":
            return True

        # VEHICLE_2D requires valid azimuth within sensor FOV and inside zone box
        if vehicle_xy is None or track.angle_deg is None:
            return False
        if abs(track.angle_deg) > mount.horizontal_fov_half_deg:
            return False
        return zone.contains_vehicle_point(vehicle_xy[0], vehicle_xy[1])

    def evaluate(self, tracking_result: TrackingFrameResult) -> BlindSpotFrameResult:
        """Evaluate zone occupancy and entry/exit events for one tracking frame."""
        mount = self.config.sensor_mount
        freshness_limit = self.config.timing.freshness_threshold_s
        ts = tracking_result.timestamp

        frame_stale = tracking_result.is_stale or not tracking_result.frame_valid
        zone_active_ids: dict[str, set[int]] = {
            z.zone_id: set() for z in self._supported_zones
        }
        zone_nearest: dict[str, Optional[float]] = {
            z.zone_id: None for z in self._supported_zones
        }
        target_states: list[TargetZoneState] = []

        if not frame_stale:
            for track in tracking_result.tracks:
                age_s = max(0.0, ts - track.last_seen_timestamp)
                track_stale = track.measurement_stale or (age_s > freshness_limit)
                vehicle_xy = sensor_to_vehicle_coordinates(
                    track.distance_m, track.angle_deg, mount
                )
                coord_mode = (
                    "VEHICLE_2D"
                    if (mount.angle_supported and vehicle_xy is not None)
                    else "RANGE_ONLY_LIMITED"
                )

                occupied_ids: list[str] = []
                if not track_stale:
                    for zone in self._supported_zones:
                        if self._target_in_zone(track, zone, vehicle_xy):
                            occupied_ids.append(zone.zone_id)
                            zone_active_ids[zone.zone_id].add(track.track_id)
                            prev_min = zone_nearest[zone.zone_id]
                            if prev_min is None or track.distance_m < prev_min:
                                zone_nearest[zone.zone_id] = track.distance_m

                target_states.append(
                    TargetZoneState(
                        track_id=track.track_id,
                        distance_m=track.distance_m,
                        closing_speed_mps=track.closing_speed_mps,
                        angle_deg=track.angle_deg,
                        vehicle_x_m=vehicle_xy[0] if vehicle_xy is not None else None,
                        vehicle_y_m=vehicle_xy[1] if vehicle_xy is not None else None,
                        coordinate_mode=coord_mode,
                        occupied_zone_ids=occupied_ids,
                        in_any_supported_zone=len(occupied_ids) > 0,
                        is_stale=track_stale,
                        source_mode=track.source_mode,
                    )
                )

        zone_statuses: dict[str, ZoneOccupancyStatus] = {}
        for zone in self._supported_zones:
            curr = zone_active_ids[zone.zone_id]
            prev = self._previous_occupants[zone.zone_id]
            entered = sorted(curr - prev)
            exited = sorted(prev - curr)
            for tid in entered:
                logger.info("Zone entry | zone=%s | track_id=%d", zone.zone_id, tid)
            for tid in exited:
                logger.info("Zone exit | zone=%s | track_id=%d", zone.zone_id, tid)
            self._previous_occupants[zone.zone_id] = set(curr)

            zone_statuses[zone.zone_id] = ZoneOccupancyStatus(
                zone_id=zone.zone_id,
                zone_name=zone.name,
                occupied=len(curr) > 0,
                active_track_ids=sorted(curr),
                entered_track_ids=entered,
                exited_track_ids=exited,
                nearest_distance_m=zone_nearest[zone.zone_id],
            )

        return BlindSpotFrameResult(
            frame_id=tracking_result.frame_id,
            timestamp=ts,
            source_mode=tracking_result.source_mode,
            frame_valid=tracking_result.frame_valid,
            is_stale=frame_stale,
            fault_reason=tracking_result.fault_reason,
            available_zones=self.available_zone_statuses,
            unavailable_zones=self.unavailable_zone_statuses,
            zone_statuses=zone_statuses,
            target_states=target_states,
            any_zone_occupied=any(z.occupied for z in zone_statuses.values()),
        )

