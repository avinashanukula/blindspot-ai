"""Unit tests for multi-target association and track lifecycle (Phase 3)."""

from __future__ import annotations

from pathlib import Path
import sys

import pytest

PROJECT_ROOT = Path(__file__).resolve().parent.parent
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from processing.target_processing import TargetProcessor  # noqa: E402
from radar.radar_config import SimulationConfig  # noqa: E402
from radar.radar_simulator import RadarSimulator  # noqa: E402
from radar.radar_tracker import TargetTracker, TrackStatus, TrackerConfig  # noqa: E402


def test_tracker_creation_confirmation_and_software_id_label() -> None:
    cfg = SimulationConfig(distance_noise_std_m=0.1, velocity_noise_std_mps=0.1)
    sim = RadarSimulator(config=cfg, scenario="single_approaching", seed=10)
    processor = TargetProcessor()
    tracker = TargetTracker(TrackerConfig(min_hits_to_confirm=3))

    frames = sim.run_steps(5)
    results = [tracker.update(processor.process_frame(f)) for f in frames]

    assert results[0].created_track_ids == [1]
    assert results[0].tracks[0].status == TrackStatus.TENTATIVE
    assert results[0].tracks[0].id_origin == "SOFTWARE_ASSIGNED_TRACK_ID"

    # Confirmed by 3rd hit
    assert results[2].tracks[0].status == TrackStatus.CONFIRMED
    assert results[4].tracks[0].track_id == 1
    assert results[4].tracks[0].distance_m < results[0].tracks[0].distance_m


def test_tracker_coasting_during_temporary_disappearance() -> None:
    sim = RadarSimulator(scenario="temporary_disappearance", seed=3)
    processor = TargetProcessor()
    tracker = TargetTracker(
        TrackerConfig(
            min_hits_to_confirm=2,
            max_missed_frames=15,
            track_timeout_s=2.0,
        )
    )
    frames = sim.run_steps(35)
    results = [tracker.update(processor.process_frame(f)) for f in frames]

    # Before dropout (step 10), track 1 is confirmed
    assert results[10].tracks[0].status == TrackStatus.CONFIRMED
    # During dropout window (1.5s..2.5s -> step 20), track 1 coasts cleanly
    assert results[20].tracks[0].track_id == 1
    assert results[20].tracks[0].status == TrackStatus.COASTING
    assert results[20].tracks[0].is_estimated is True
    # After reappearance (step 30), track 1 re-associates without creating a new ID
    assert len(results[30].tracks) == 1
    assert results[30].tracks[0].track_id == 1
    assert results[30].tracks[0].status == TrackStatus.CONFIRMED


def test_tracker_deletes_expired_tracks_and_handles_multiple_targets() -> None:
    cfg = SimulationConfig(distance_noise_std_m=0.1, velocity_noise_std_mps=0.1)
    sim = RadarSimulator(config=cfg, scenario="multiple_targets", seed=5)
    processor = TargetProcessor()
    tracker = TargetTracker(TrackerConfig(min_hits_to_confirm=2, max_missed_frames=2, track_timeout_s=0.3))

    frames = sim.run_steps(10)
    results = [tracker.update(processor.process_frame(f)) for f in frames]
    assert len(results[-1].tracks) == 3

    # Feed empty road frames -> tracks should timeout and delete
    empty_sim = RadarSimulator(scenario="empty_road", seed=1)
    empty_frames = empty_sim.run_steps(10)
    deleted_all = []
    for i, ef in enumerate(empty_frames):
        ef.timestamp = 1.0 + (i + 1) * 0.1
        res = tracker.update(processor.process_frame(ef))
        deleted_all.extend(res.deleted_track_ids)

    assert len(deleted_all) == 3
    assert tracker.active_track_count == 0


def test_tracker_handles_stale_and_invalid_frames_without_corrupting_tracks() -> None:
    sim = RadarSimulator(scenario="stale_measurement", seed=1)
    processor = TargetProcessor()
    tracker = TargetTracker(TrackerConfig(min_hits_to_confirm=2, max_missed_frames=20, track_timeout_s=3.0))

    frames = sim.run_steps(25)
    results = [tracker.update(processor.process_frame(f)) for f in frames]

    # During stale window (steps 12..24), frames are stale -> tracks marked stale & coasting
    stale_res = results[16]
    assert stale_res.frame_valid is False
    assert stale_res.is_stale is True
    assert all(t.measurement_stale for t in stale_res.tracks)
    assert all(t.status == TrackStatus.COASTING for t in stale_res.tracks)

