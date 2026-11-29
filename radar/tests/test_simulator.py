"""Automated tests for radar data models, YAML config, and simulator (Phase 2)."""

from __future__ import annotations

from pathlib import Path
import sys

import pytest

PROJECT_ROOT = Path(__file__).resolve().parent.parent
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from radar.radar_config import (  # noqa: E402
    LoggingConfig,
    SimulationConfig,
    configure_logging,
    load_settings,
)
from radar.radar_interface import (  # noqa: E402
    RadarConfigurationError,
    RadarConnectionError,
    RadarInterface,
)
from radar.radar_models import (  # noqa: E402
    FrameStatus,
    MotionDirection,
    RadarFrame,
    RadarTargetMeasurement,
    SourceMode,
)
from radar.radar_simulator import (  # noqa: E402
    PREDEFINED_SCENARIOS,
    RadarSimulator,
    SimulatedTargetSpec,
    list_scenarios,
)


def test_load_default_settings_and_logging(tmp_path: Path) -> None:
    cfg = load_settings()
    assert cfg.mode == SourceMode.SIMULATED
    assert cfg.simulation.update_rate_hz == pytest.approx(10.0)
    assert cfg.serial.hardware_protocol_verified is False

    log_cfg = LoggingConfig(
        level="INFO",
        log_dir=str(tmp_path / "logs"),
        max_bytes=10_000,
        backup_count=2,
        console_enabled=False,
    )
    logger = configure_logging(log_cfg, run_name="test_phase2")
    logger.info("Phase 2 structured logging test")
    for h in list(logger.handlers):
        h.flush()
        h.close()
        logger.removeHandler(h)

    log_files = list((tmp_path / "logs").glob("test_phase2_*.log"))
    assert len(log_files) == 1
    assert "Phase 2 structured logging test" in log_files[0].read_text(encoding="utf-8")


def test_invalid_configurations_raise() -> None:
    with pytest.raises(RadarConfigurationError):
        SimulationConfig(missed_detection_prob=1.5).validate()

    with pytest.raises(RadarConfigurationError):
        SimulationConfig(min_range_m=20.0, max_range_m=10.0).validate()

    with pytest.raises(RadarConfigurationError):
        load_settings("nonexistent_settings_file.yaml")


def test_simulator_interface_and_simulated_labeling() -> None:
    sim = RadarSimulator(scenario="single_approaching", seed=123)
    assert isinstance(sim, RadarInterface)
    assert sim.get_source_mode() == SourceMode.SIMULATED
    assert sim.is_connected() is False

    with pytest.raises(RadarConnectionError):
        sim.read_frame()

    with sim:
        assert sim.is_connected() is True
        frame = sim.read_frame()
        assert isinstance(frame, RadarFrame)
        assert frame.is_simulated is True
        assert frame.source_mode == SourceMode.SIMULATED
        assert frame.raw_packet_reference is not None
        assert frame.raw_packet_reference.startswith("SIMULATED:")
        assert len(frame.targets) == 1
        target = frame.targets[0]
        assert isinstance(target, RadarTargetMeasurement)
        assert target.is_simulated is True
        assert target.target_id is None  # Hardware-parity: no fabricated native ID
        assert target.simulated_metadata is not None
        assert target.simulated_metadata["label"] == "SIMULATED"
        assert frame.simulated_ground_truth is not None
        assert frame.simulated_ground_truth[0].label == "SIMULATED_GROUND_TRUTH"

    assert sim.is_connected() is False


def test_simulator_repeatability_with_seed() -> None:
    cfg = SimulationConfig(
        distance_noise_std_m=0.5,
        velocity_noise_std_mps=0.5,
        false_detection_prob=0.2,
    )
    sim_a = RadarSimulator(config=cfg, scenario="single_approaching", seed=99)
    sim_b = RadarSimulator(config=cfg, scenario="single_approaching", seed=99)
    sim_c = RadarSimulator(config=cfg, scenario="single_approaching", seed=100)

    frames_a = sim_a.run_steps(15)
    frames_b = sim_b.run_steps(15)
    frames_c = sim_c.run_steps(15)

    dists_a = [t.distance_m for f in frames_a for t in f.targets]
    dists_b = [t.distance_m for f in frames_b for t in f.targets]
    dists_c = [t.distance_m for f in frames_c for t in f.targets]

    assert dists_a == dists_b
    assert dists_a != dists_c

    sim_a.reset(seed=99)
    frames_a_reset = sim_a.run_steps(15)
    assert [t.distance_m for f in frames_a_reset for t in f.targets] == dists_a


def test_all_14_predefined_scenarios_registered() -> None:
    expected = {
        "empty_road",
        "single_approaching",
        "single_departing",
        "entering_blindspot",
        "leaving_blindspot",
        "multiple_targets",
        "temporary_disappearance",
        "noisy_measurements",
        "false_detections",
        "sensor_disconnection",
        "stale_measurement",
        "rapidly_changing_distance",
        "invalid_packet",
        "partial_serial_frame",
    }
    assert set(PREDEFINED_SCENARIOS.keys()) == expected
    assert set(list_scenarios().keys()) == expected


def test_scenario_empty_road() -> None:
    sim = RadarSimulator(scenario="empty_road", seed=1)
    frames = sim.run_steps(10)
    assert all(f.is_valid and f.status == FrameStatus.VALID for f in frames)
    assert all(len(f.targets) == 0 for f in frames)
    assert all(len(f.simulated_ground_truth or []) == 0 for f in frames)


def test_scenario_approaching_and_departing() -> None:
    cfg = SimulationConfig(
        distance_noise_std_m=0.0,
        velocity_noise_std_mps=0.0,
        angle_noise_std_deg=0.0,
    )
    app = RadarSimulator(config=cfg, scenario="single_approaching", seed=1).run_steps(20)
    assert app[0].targets[0].distance_m > app[-1].targets[0].distance_m
    assert app[0].targets[0].direction == MotionDirection.APPROACHING
    assert app[0].targets[0].radial_velocity_mps > 0.0

    dep = RadarSimulator(config=cfg, scenario="single_departing", seed=1).run_steps(20)
    assert dep[0].targets[0].distance_m < dep[-1].targets[0].distance_m
    assert dep[0].targets[0].direction == MotionDirection.RECEDING
    assert dep[0].targets[0].radial_velocity_mps < 0.0


def test_scenario_entering_and_leaving_blindspot() -> None:
    cfg = SimulationConfig(distance_noise_std_m=0.0, velocity_noise_std_mps=0.0)
    enter_frames = RadarSimulator(config=cfg, scenario="entering_blindspot", seed=1).run_steps(35)
    assert enter_frames[0].simulated_ground_truth[0].in_blindspot_zone is False
    assert enter_frames[-1].simulated_ground_truth[0].in_blindspot_zone is True

    leave_frames = RadarSimulator(config=cfg, scenario="leaving_blindspot", seed=1).run_steps(35)
    assert leave_frames[0].simulated_ground_truth[0].in_blindspot_zone is True
    assert leave_frames[-1].simulated_ground_truth[0].in_blindspot_zone is False


def test_scenario_multiple_targets_including_stationary() -> None:
    cfg = SimulationConfig(distance_noise_std_m=0.0, velocity_noise_std_mps=0.0)
    frames = RadarSimulator(config=cfg, scenario="multiple_targets", seed=1).run_steps(5)
    directions = {t.direction for t in frames[0].targets}
    assert MotionDirection.APPROACHING in directions
    assert MotionDirection.RECEDING in directions
    assert MotionDirection.STATIONARY in directions
    assert len(frames[0].targets) == 3


def test_scenario_temporary_disappearance() -> None:
    frames = RadarSimulator(scenario="temporary_disappearance", seed=1).run_steps(35)
    # Between t=1.5s (step 15) and t=2.5s (step 25) radar detection disappears
    # while ground truth still exists.
    assert len(frames[5].targets) == 1
    assert len(frames[20].targets) == 0
    assert len(frames[20].simulated_ground_truth or []) == 1
    assert len(frames[30].targets) == 1


def test_scenario_noisy_and_false_detections() -> None:
    noisy_frames = RadarSimulator(scenario="noisy_measurements", seed=7).run_steps(40)
    errors = [
        abs(f.targets[0].distance_m - f.simulated_ground_truth[0].distance_m)
        for f in noisy_frames
    ]
    assert max(errors) > 0.5

    fa_frames = RadarSimulator(scenario="false_detections", seed=7).run_steps(50)
    false_alarms = [
        t
        for f in fa_frames
        for t in f.targets
        if t.simulated_metadata and t.simulated_metadata.get("is_false_alarm")
    ]
    assert len(false_alarms) > 0


def test_scenario_disconnection_and_reconnection() -> None:
    sim = RadarSimulator(scenario="sensor_disconnection", seed=1)
    frames = sim.run_steps(30)
    disconnected = [f for f in frames if f.status == FrameStatus.DISCONNECTED]
    assert len(disconnected) > 0
    assert all(not f.is_valid and len(f.targets) == 0 for f in disconnected)
    # Should recover after window ends (t > 2.0s -> step > 20)
    assert frames[25].status == FrameStatus.VALID
    assert frames[25].is_valid is True
    assert sim.get_health().reconnections >= 1


def test_scenario_stale_and_rapidly_changing_distance() -> None:
    stale_frames = RadarSimulator(scenario="stale_measurement", seed=1).run_steps(30)
    stale_steps = [f for f in stale_frames if f.status == FrameStatus.STALE]
    assert len(stale_steps) > 0
    assert all(not f.is_valid for f in stale_steps)
    assert any(f.status == FrameStatus.DELAYED for f in stale_frames)

    rapid_frames = RadarSimulator(scenario="rapidly_changing_distance", seed=1).run_steps(30)
    gt_first = rapid_frames[0].simulated_ground_truth[0]
    gt_last = rapid_frames[-1].simulated_ground_truth[0]
    assert gt_last.radial_velocity_mps > gt_first.radial_velocity_mps
    assert gt_last.distance_m < gt_first.distance_m


def test_scenario_invalid_packet_and_partial_frame() -> None:
    inv_frames = RadarSimulator(scenario="invalid_packet", seed=1).run_steps(15)
    assert inv_frames[5].status == FrameStatus.INVALID_PACKET
    assert inv_frames[5].is_valid is False
    assert any(not t.measurement_valid for t in inv_frames[8].targets)

    partial_frames = RadarSimulator(scenario="partial_serial_frame", seed=1).run_steps(15)
    assert partial_frames[4].status == FrameStatus.PARTIAL_FRAME
    assert partial_frames[4].is_valid is False


def test_custom_targets_override() -> None:
    custom = [
        SimulatedTargetSpec(
            target_id=7,
            initial_distance_m=15.0,
            initial_radial_velocity_mps=2.0,
            initial_angle_deg=-5.0,
        )
    ]
    sim = RadarSimulator(scenario="empty_road", custom_targets=custom, seed=5)
    frames = sim.run_steps(3)
    assert len(frames[0].targets) == 1
    assert frames[0].simulated_ground_truth[0].true_target_id == 7

