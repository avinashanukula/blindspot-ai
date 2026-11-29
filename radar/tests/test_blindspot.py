"""Unit tests for heavy-vehicle blind-spot zone configuration and occupancy (Phase 5)."""

from __future__ import annotations

from pathlib import Path
import sys

import pytest

PROJECT_ROOT = Path(__file__).resolve().parent.parent
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from blindspot.zone_configuration import (  # noqa: E402
    BlindSpotZoneConfig,
    DetectionZone,
    MountedSide,
    SensorMountConfig,
    VehicleDimensions,
    ZoneConfigurationError,
    ZoneTimingConfig,
    ZoneType,
    load_zone_config,
)
from blindspot.zone_detection import (  # noqa: E402
    ZoneOccupancyEngine,
    sensor_to_vehicle_coordinates,
)
from radar.radar_models import MotionDirection, SourceMode  # noqa: E402
from radar.radar_tracker import TrackStatus, TrackedTarget, TrackingFrameResult  # noqa: E402


def _make_tracking_frame(
    frame_id: int,
    timestamp_s: float,
    tracks: list[tuple[int, float, float, float | None]],
    frame_valid: bool = True,
    is_stale: bool = False,
) -> TrackingFrameResult:
    items = [
        TrackedTarget(
            track_id=tid,
            status=TrackStatus.CONFIRMED,
            distance_m=dist,
            closing_speed_mps=vel,
            range_rate_mps=-vel,
            direction=MotionDirection.APPROACHING if vel >= 0 else MotionDirection.RECEDING,
            angle_deg=ang,
            signal_quality=120.0,
            hits=3,
            missed_frames=0,
            age_frames=3,
            created_timestamp=0.0,
            last_update_timestamp=timestamp_s,
            last_seen_timestamp=timestamp_s,
            is_estimated=False,
            measurement_stale=is_stale,
            source_mode=SourceMode.SIMULATED,
        )
        for tid, dist, vel, ang in tracks
    ]
    return TrackingFrameResult(
        frame_id=frame_id,
        timestamp=timestamp_s,
        source_mode=SourceMode.SIMULATED,
        frame_valid=frame_valid,
        is_stale=is_stale,
        fault_reason="Stale test frame" if is_stale else None,
        tracks=items,
    )


def test_load_default_zones_and_single_sensor_observability() -> None:
    cfg = load_zone_config()
    engine = ZoneOccupancyEngine(cfg)

    avail_ids = {z.zone_id for z in engine.available_zone_statuses}
    unavail_ids = {z.zone_id for z in engine.unavailable_zone_statuses}

    # Right-side mount supports right_blindspot & rear_right_approach, NOT left_blindspot
    assert "right_blindspot" in avail_ids
    assert "rear_right_approach" in avail_ids
    assert "left_blindspot" in unavail_ids


def test_invalid_zone_config_raises() -> None:
    with pytest.raises(ZoneConfigurationError):
        VehicleDimensions(length_m=-5.0).validate()
    with pytest.raises(ZoneConfigurationError):
        DetectionZone(
            zone_id="bad",
            name="Bad",
            zone_type=ZoneType.RIGHT_SIDE,
            x_min_m=5.0,
            x_max_m=2.0,
            y_min_m=-3.0,
            y_max_m=-1.0,
        ).validate()


def test_sensor_to_vehicle_coordinate_transform() -> None:
    # Sensor at (0, -1.25) facing straight right (-90 deg), boresight angle 0 deg -> (0, -11.25)
    mount = SensorMountConfig(
        mounted_side=MountedSide.RIGHT,
        x_m=0.0,
        y_m=-1.25,
        yaw_deg=-90.0,
        angle_supported=True,
    )
    xy = sensor_to_vehicle_coordinates(distance_m=10.0, angle_deg=0.0, mount=mount)
    assert xy is not None
    assert xy[0] == pytest.approx(0.0, abs=1e-6)
    assert xy[1] == pytest.approx(-11.25, abs=1e-6)

    # Range-only sensor must return None (never fabricate 2D position)
    mount_no_ang = SensorMountConfig(
        mounted_side=MountedSide.RIGHT,
        x_m=0.0,
        y_m=-1.25,
        yaw_deg=-90.0,
        angle_supported=False,
    )
    assert sensor_to_vehicle_coordinates(10.0, 5.0, mount_no_ang) is None


def test_range_only_mode_restricts_zones_and_avoids_coordinate_fabrication() -> None:
    cfg = BlindSpotZoneConfig(
        vehicle=VehicleDimensions(),
        sensor_mount=SensorMountConfig(
            mounted_side=MountedSide.RIGHT,
            angle_supported=False,
            min_valid_range_m=1.0,
            max_valid_range_m=30.0,
        ),
        timing=ZoneTimingConfig(),
        zones=[
            DetectionZone("right_bs", "Right", ZoneType.RIGHT_SIDE, -2.0, 6.0, -4.5, -1.25, 1.5, 15.0),
            DetectionZone("left_bs", "Left", ZoneType.LEFT_SIDE, -2.0, 6.0, 1.25, 4.5, 1.5, 15.0),
        ],
    )
    engine = ZoneOccupancyEngine(cfg)
    assert [z.zone_id for z in engine.available_zone_statuses] == ["right_bs"]
    assert engine.available_zone_statuses[0].coordinate_mode == "RANGE_ONLY_LIMITED"
    assert [z.zone_id for z in engine.unavailable_zone_statuses] == ["left_bs"]

    res = engine.evaluate(_make_tracking_frame(1, 0.1, [(1, 8.0, 3.0, None)]))
    assert res.zone_statuses["right_bs"].occupied is True
    assert res.target_states[0].vehicle_x_m is None
    assert res.target_states[0].vehicle_y_m is None
    assert res.target_states[0].coordinate_mode == "RANGE_ONLY_LIMITED"


@pytest.mark.parametrize(
    ("mounted_side", "mount_xy_yaw", "zone", "outside_dist", "inside_dist"),
    [
        (
            MountedSide.RIGHT,
            (7.5, -1.25, -168.0),
            DetectionZone("z_right", "Right", ZoneType.RIGHT_SIDE, -2.5, 7.0, -4.8, -1.25, 1.0, 20.0),
            24.0,
            6.0,
        ),
        (
            MountedSide.LEFT,
            (7.5, 1.25, 168.0),
            DetectionZone("z_left", "Left", ZoneType.LEFT_SIDE, -2.5, 7.0, 1.25, 4.8, 1.0, 20.0),
            24.0,
            6.0,
        ),
        (
            MountedSide.REAR,
            (-2.2, 0.0, 180.0),
            DetectionZone("z_rear", "Rear", ZoneType.REAR_SIDE, -18.0, -2.5, -2.0, 2.0, 0.5, 16.0),
            22.0,
            8.0,
        ),
        (
            MountedSide.RIGHT,
            (7.5, -1.25, -168.0),
            DetectionZone("z_custom", "Custom", ZoneType.CUSTOM, -25.0, -2.5, -6.5, -0.5, 8.0, 38.0),
            42.0,
            18.0,
        ),
    ],
)
def test_target_entering_remaining_and_leaving_each_supported_zone(
    mounted_side: MountedSide,
    mount_xy_yaw: tuple[float, float, float],
    zone: DetectionZone,
    outside_dist: float,
    inside_dist: float,
) -> None:
    mx, my, myaw = mount_xy_yaw
    cfg = BlindSpotZoneConfig(
        vehicle=VehicleDimensions(),
        sensor_mount=SensorMountConfig(
            mounted_side=mounted_side,
            x_m=mx,
            y_m=my,
            yaw_deg=myaw,
            horizontal_fov_half_deg=15.0,
            min_valid_range_m=0.5,
            max_valid_range_m=50.0,
            angle_supported=True,
        ),
        timing=ZoneTimingConfig(freshness_threshold_s=0.5),
        zones=[zone],
    )
    engine = ZoneOccupancyEngine(cfg)
    assert [z.zone_id for z in engine.available_zone_statuses] == [zone.zone_id]

    # Frame 1: Outside zone
    r1 = engine.evaluate(_make_tracking_frame(1, 0.1, [(10, outside_dist, 4.0, 0.0)]))
    assert r1.zone_statuses[zone.zone_id].occupied is False
    assert r1.zone_statuses[zone.zone_id].entered_track_ids == []

    # Frame 2: Enters zone
    r2 = engine.evaluate(_make_tracking_frame(2, 0.2, [(10, inside_dist, 4.0, 0.0)]))
    assert r2.zone_statuses[zone.zone_id].occupied is True
    assert r2.zone_statuses[zone.zone_id].entered_track_ids == [10]
    assert r2.zone_statuses[zone.zone_id].exited_track_ids == []

    # Frame 3: Remains in zone
    r3 = engine.evaluate(_make_tracking_frame(3, 0.3, [(10, inside_dist - 0.5, 4.0, 0.0)]))
    assert r3.zone_statuses[zone.zone_id].occupied is True
    assert r3.zone_statuses[zone.zone_id].entered_track_ids == []
    assert r3.zone_statuses[zone.zone_id].active_track_ids == [10]

    # Frame 4: Leaves zone
    r4 = engine.evaluate(_make_tracking_frame(4, 0.4, [(10, outside_dist, -4.0, 0.0)]))
    assert r4.zone_statuses[zone.zone_id].occupied is False
    assert r4.zone_statuses[zone.zone_id].exited_track_ids == [10]


def test_stale_frame_blocks_confident_zone_occupancy() -> None:
    cfg = load_zone_config()
    engine = ZoneOccupancyEngine(cfg)
    stale_frame = _make_tracking_frame(1, 1.0, [(1, 6.0, 3.0, 0.0)], frame_valid=False, is_stale=True)
    res = engine.evaluate(stale_frame)
    assert res.is_stale is True
    assert res.frame_valid is False
    assert res.any_zone_occupied is False

