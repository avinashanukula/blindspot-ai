"""Unit tests for measurement validation and kinematic target processing (Phase 3)."""

from __future__ import annotations

import math
from pathlib import Path
import sys

import pytest

PROJECT_ROOT = Path(__file__).resolve().parent.parent
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from processing.direction_analysis import classify_motion_direction, resolve_target_direction  # noqa: E402
from processing.distance_analysis import (  # noqa: E402
    RangeBand,
    classify_range_band,
    compute_closing_rate_from_distances,
    find_nearest_target,
    summarize_distances,
)
from processing.measurement_validation import ValidationConfig, validate_frame  # noqa: E402
from processing.target_processing import TargetProcessor  # noqa: E402
from processing.velocity_analysis import (  # noqa: E402
    check_velocity_consistency,
    compute_relative_closing_speed,
    kmh_to_mps,
    mps_to_kmh,
)
from radar.radar_models import (  # noqa: E402
    FrameStatus,
    MotionDirection,
    RadarFrame,
    RadarTargetMeasurement,
    SourceMode,
)
from radar.radar_simulator import RadarSimulator  # noqa: E402


def test_distance_and_velocity_helpers() -> None:
    assert classify_range_band(2.0) == RangeBand.IMMEDIATE
    assert classify_range_band(8.0) == RangeBand.NEAR
    assert classify_range_band(18.0) == RangeBand.MEDIUM
    assert classify_range_band(40.0) == RangeBand.FAR
    assert classify_range_band(-1.0) == RangeBand.UNKNOWN

    # Approaching: 20m -> 15m in 0.5s => +10.0 m/s closing speed
    rate = compute_closing_rate_from_distances(20.0, 15.0, 0.5)
    assert rate == pytest.approx(10.0)

    assert kmh_to_mps(72.0) == pytest.approx(20.0)
    assert mps_to_kmh(20.0) == pytest.approx(72.0)

    # Collinear ego/target convention Vc = V_ego - V_target
    assert compute_relative_closing_speed(ego_speed_mps=22.0, target_speed_mps=15.0) == pytest.approx(7.0)
    # Direct radial velocity with RECEDING direction normalizes sign
    assert (
        compute_relative_closing_speed(
            measured_radial_velocity_mps=5.0,
            direction=MotionDirection.RECEDING,
        )
        == pytest.approx(-5.0)
    )
    assert check_velocity_consistency(10.0, 9.2, tolerance_mps=1.5) is True
    assert check_velocity_consistency(10.0, 4.0, tolerance_mps=1.5) is False


def test_direction_classification_and_conflict() -> None:
    assert classify_motion_direction(3.0) == MotionDirection.APPROACHING
    assert classify_motion_direction(-3.0) == MotionDirection.RECEDING
    assert classify_motion_direction(0.05) == MotionDirection.STATIONARY
    assert classify_motion_direction(None) == MotionDirection.UNKNOWN

    conflict_meas = RadarTargetMeasurement(
        timestamp=1.0,
        source_mode=SourceMode.SIMULATED,
        measurement_valid=True,
        distance_m=12.0,
        radial_velocity_mps=5.0,
        direction=MotionDirection.RECEDING,
    )
    resolved, has_conflict = resolve_target_direction(conflict_meas)
    assert resolved == MotionDirection.RECEDING
    assert has_conflict is True


def test_validation_rejects_bad_targets_and_stale_frames() -> None:
    cfg = ValidationConfig(min_range_m=0.5, max_range_m=50.0, min_signal_quality=20.0, stale_threshold_s=0.5)
    good = RadarTargetMeasurement(
        timestamp=1.0,
        source_mode=SourceMode.SIMULATED,
        measurement_valid=True,
        distance_m=15.0,
        radial_velocity_mps=4.0,
        angle_deg=3.0,
        signal_quality=100.0,
    )
    bad_range = RadarTargetMeasurement(
        timestamp=1.0,
        source_mode=SourceMode.SIMULATED,
        measurement_valid=True,
        distance_m=120.0,
        radial_velocity_mps=4.0,
        signal_quality=100.0,
    )
    bad_nan = RadarTargetMeasurement(
        timestamp=1.0,
        source_mode=SourceMode.SIMULATED,
        measurement_valid=False,
        distance_m=-1.0,
        radial_velocity_mps=math.nan,
        signal_quality=5.0,
    )
    frame = RadarFrame(
        frame_id=1,
        timestamp=1.0,
        source_mode=SourceMode.SIMULATED,
        targets=[good, bad_range, bad_nan],
    )
    res = validate_frame(frame, config=cfg, reference_time_s=1.1)
    assert res.frame_valid is True
    assert len(res.valid_targets) == 1
    assert len(res.rejected_targets) == 2

    # Stale frame rejects entire frame
    stale_res = validate_frame(frame, config=cfg, reference_time_s=2.0)
    assert stale_res.frame_valid is False
    assert stale_res.is_stale is True
    assert len(stale_res.valid_targets) == 0


def test_target_processor_with_simulator_invalid_packet() -> None:
    sim = RadarSimulator(scenario="invalid_packet", seed=1)
    frames = sim.run_steps(10)
    processor = TargetProcessor()

    processed = [processor.process_frame(f) for f in frames]
    # Step 5 is INVALID_PACKET, step 8 has an injected invalid measurement
    assert processed[5].is_valid is False
    assert len(processed[5].targets) == 0
    assert processed[8].is_valid is True
    assert len(processed[8].rejected_targets) == 1
    assert processed[0].nearest_distance_m is not None
    assert find_nearest_target(frames[0].targets) is not None
    assert summarize_distances(frames[0].targets)["min_distance_m"] is not None

