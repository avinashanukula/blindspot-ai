"""Numerical validation and unit tests for mathematical models and evaluation metrics (Phase 8)."""

from __future__ import annotations

import json
import math
from pathlib import Path
import sys

import pytest

PROJECT_ROOT = Path(__file__).resolve().parent.parent
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from blindspot.safety_rules import RiskLevel  # noqa: E402
from blindspot.warning_engine import (  # noqa: E402
    BuzzerPattern,
    VisualWarningState,
    WarningDecision,
    WarningType,
)
from evaluation.benchmark_runner import (  # noqa: E402
    BenchmarkScenarioSpec,
    run_benchmark_suite,
    validate_disjoint_splits,
)
from evaluation.detection_metrics import (  # noqa: E402
    DetectionObservation,
    MatchingConfig,
    compute_classification_metrics,
    match_detections_to_ground_truth,
)
from evaluation.false_alarm_analysis import analyze_false_alarms  # noqa: E402
from evaluation.ground_truth import GroundTruthDataset, GroundTruthFrame  # noqa: E402
from evaluation.latency_analysis import compute_detection_latency  # noqa: E402
from evaluation.range_accuracy import (  # noqa: E402
    compute_angle_accuracy,
    compute_distance_error,
    compute_error_summary,
    compute_range_accuracy,
)
from evaluation.statistical_analysis import wilson_confidence_interval  # noqa: E402
from evaluation.velocity_accuracy import (  # noqa: E402
    compute_velocity_accuracy,
    compute_velocity_error,
)
from radar.mathematical_model import (  # noqa: E402
    FORMULA_SUPPORT_REGISTRY,
    SPEED_OF_LIGHT_MPS,
    compute_doppler_radial_velocity_mps,
    compute_fmcw_range_from_beat_freq_m,
    compute_fmcw_range_resolution_m,
    compute_radar_wavelength_m,
)
from radar.radar_models import GroundTruthTarget, MotionDirection, SourceMode  # noqa: E402


def test_radar_physics_formulas_and_hardware_support_flags() -> None:
    # 1. Wavelength at 24.125 GHz: c / 24.125e9 = 0.01242663038... m
    lam = compute_radar_wavelength_m(24.125e9)
    assert lam == pytest.approx(SPEED_OF_LIGHT_MPS / 24.125e9, rel=1e-9)

    # 2. Theoretical FMCW range resolution for B = 150 MHz: c / (2 * 150e6) = 0.999308... m
    dr = compute_fmcw_range_resolution_m(150.0e6)
    assert dr == pytest.approx(0.9993081933, rel=1e-7)

    # 3. Theoretical FMCW beat-frequency range: f_b = 100 kHz, S = 500 MHz/ms = 5e11 Hz/s
    # R = (299792458 * 1e5) / (2 * 5e11) = 29.9792458 m
    rng = compute_fmcw_range_from_beat_freq_m(100.0e3, 5.0e11)
    assert rng == pytest.approx(29.9792458, rel=1e-7)

    # 4. Doppler velocity: f_D = 1609.45 Hz at lambda = 0.01242663 m -> ~10.0 m/s
    vr = compute_doppler_radial_velocity_mps(1609.4465, wavelength_m=lam)
    assert vr == pytest.approx((lam * 1609.4465) / 2.0, rel=1e-9)

    # 5. Verify hardware support registry honesty
    assert FORMULA_SUPPORT_REGISTRY["radar_wavelength"].supported_by_hlk_ld2451_uart is True
    assert FORMULA_SUPPORT_REGISTRY["fmcw_range_resolution"].supported_by_hlk_ld2451_uart is False
    assert FORMULA_SUPPORT_REGISTRY["fmcw_beat_frequency_range"].supported_by_hlk_ld2451_uart is False


def test_matching_prevents_double_matching_and_computes_metrics() -> None:
    gt = [
        GroundTruthTarget(
            true_target_id=1,
            timestamp=1.0,
            distance_m=10.0,
            radial_velocity_mps=5.0,
            direction=MotionDirection.APPROACHING,
            angle_deg=2.0,
        )
    ]
    # Two detections near the single GT target -> 1 TP, 1 FP (no double-match!)
    dets = [
        DetectionObservation(distance_m=10.2, radial_velocity_mps=5.1, angle_deg=2.1),
        DetectionObservation(distance_m=10.8, radial_velocity_mps=4.9, angle_deg=2.5),
    ]
    res1 = match_detections_to_ground_truth(dets, gt, MatchingConfig(distance_tolerance_m=2.0), frame_id=1, timestamp=1.0)
    assert res1.tp == 1
    assert res1.fp == 1
    assert res1.fn == 0
    assert res1.matched_pairs[0].detection.distance_m == pytest.approx(10.2)

    # Missed GT target in frame 2 -> 1 FN
    res2 = match_detections_to_ground_truth([], gt, frame_id=2, timestamp=1.1)
    assert res2.fn == 1

    # Undefined negative evaluation units -> accuracy must be None (not inflated!)
    cls_no_tn = compute_classification_metrics([res1, res2])
    assert cls_no_tn.tp == 1
    assert cls_no_tn.fp == 1
    assert cls_no_tn.fn == 1
    assert cls_no_tn.tn is None
    assert cls_no_tn.accuracy is None
    assert cls_no_tn.precision == pytest.approx(0.5)
    assert cls_no_tn.recall == pytest.approx(0.5)
    assert cls_no_tn.detection_probability == pytest.approx(0.5)
    assert cls_no_tn.f1_score == pytest.approx(0.5)

    # Explicitly defined negative evaluation unit -> TN=1, Accuracy = (1+1)/(1+1+1+1) = 0.5
    res3 = match_detections_to_ground_truth(
        [], [], frame_id=3, timestamp=1.2, is_negative_evaluation_unit=True
    )
    cls_with_tn = compute_classification_metrics([res1, res2, res3])
    assert cls_with_tn.tn == 1
    assert cls_with_tn.accuracy == pytest.approx(0.5)


def test_mae_rmse_and_bias_numerical_accuracy() -> None:
    # Hand-calculated errors: [1.0, -3.0, 2.0, 0.0]
    # MAE = (1 + 3 + 2 + 0)/4 = 1.5
    # RMSE = sqrt((1 + 9 + 4 + 0)/4) = sqrt(3.5) = 1.8708286933869707
    # Bias = (1 - 3 + 2 + 0)/4 = 0.0
    errs = [
        compute_distance_error(11.0, 10.0),
        compute_distance_error(17.0, 20.0),
        compute_distance_error(32.0, 30.0),
        compute_distance_error(40.0, 40.0),
    ]
    summary = compute_error_summary(errs)
    assert summary.sample_count == 4
    assert summary.mae == pytest.approx(1.5)
    assert summary.rmse == pytest.approx(math.sqrt(3.5))
    assert summary.bias == pytest.approx(0.0)

    assert compute_velocity_error(12.5, 10.0) == pytest.approx(2.5)

    # Check pair-based range, velocity, and angle aggregators
    gt = [GroundTruthTarget(1, 0.0, 10.0, 5.0, MotionDirection.APPROACHING, angle_deg=0.0)]
    det = [DetectionObservation(11.0, 6.0, angle_deg=2.0)]
    m = match_detections_to_ground_truth(det, gt)
    assert compute_range_accuracy(m.matched_pairs).bias == pytest.approx(1.0)
    assert compute_velocity_accuracy(m.matched_pairs).bias == pytest.approx(1.0)
    assert compute_angle_accuracy(m.matched_pairs).mae == pytest.approx(2.0)


def test_false_alarm_grouping_and_detection_latency() -> None:
    def _warn(fid: int, ts: float, active: bool, wtype: WarningType) -> WarningDecision:
        return WarningDecision(
            frame_id=fid,
            timestamp=ts,
            source_mode=SourceMode.SIMULATED,
            warning_active=active,
            warning_type=wtype,
            visual_state=VisualWarningState.WARNING if active else VisualWarningState.CLEAR,
            buzzer_pattern=BuzzerPattern.FAST_PULSE if active else BuzzerPattern.OFF,
            emergency_active=False,
            sensor_fault_warning=False,
            stale_data_warning=False,
            risk_level=RiskLevel.HIGH if active else RiskLevel.SAFE,
            message="test",
        )

    gt_frames = [
        GroundTruthFrame(0, 0.0, [], is_negative_evaluation_unit=True),
        GroundTruthFrame(1, 0.1, [], is_negative_evaluation_unit=True),
        GroundTruthFrame(2, 0.2, [], is_negative_evaluation_unit=True),
        GroundTruthFrame(
            3,
            1.0,
            [GroundTruthTarget(1, 1.0, 10.0, 4.0, MotionDirection.APPROACHING, in_blindspot_zone=True)],
        ),
        GroundTruthFrame(
            4,
            1.4,
            [GroundTruthTarget(1, 1.4, 8.4, 4.0, MotionDirection.APPROACHING, in_blindspot_zone=True)],
        ),
    ]
    # Continuous false alert at t=0.0, 0.1, 0.2 (1 grouped false event) + true alert at t=1.4
    decisions = [
        _warn(0, 0.0, True, WarningType.MEDIUM_CAUTION),
        _warn(1, 0.1, True, WarningType.MEDIUM_CAUTION),
        _warn(2, 0.2, True, WarningType.MEDIUM_CAUTION),
        _warn(3, 1.0, False, WarningType.NONE),
        _warn(4, 1.4, True, WarningType.HIGH_WARNING),
    ]

    # Over 1800 s (0.5 hour): 1 false warning event => FAR = 2.0 events/hour
    far = analyze_false_alarms(decisions, gt_frames, test_duration_s=1800.0)
    assert far.total_warning_episodes == 2
    assert far.false_warning_events == 1
    assert far.false_alarm_rate_per_hour == pytest.approx(2.0)

    # Zone entry at 1.0s, warning at 1.4s -> Latency = 400.0 ms
    lat = compute_detection_latency(gt_frames, decisions)
    assert lat.zone_entry_events == 1
    assert lat.detected_events == 1
    assert lat.mean_latency_ms == pytest.approx(400.0)


def test_wilson_confidence_interval() -> None:
    # For 90/100 at 95% confidence: Wilson interval ~ [0.8256, 0.9448]
    ci = wilson_confidence_interval(90, 100, confidence_level=0.95)
    assert ci.estimate == pytest.approx(0.90)
    assert ci.lower_bound == pytest.approx(0.8256, abs=1e-3)
    assert ci.upper_bound == pytest.approx(0.9448, abs=1e-3)

    empty_ci = wilson_confidence_interval(0, 0)
    assert empty_ci.estimate is None


def test_ground_truth_file_loading_split_guard_and_benchmark_runner(tmp_path: Path) -> None:
    # Verify disjoint split guard rejects overlapping (scenario, seed)
    s_tune = [BenchmarkScenarioSpec("single_approaching", seed=555)]
    s_eval = [BenchmarkScenarioSpec("single_approaching", seed=555)]
    with pytest.raises(ValueError, match="disjoint"):
        validate_disjoint_splits(s_tune, s_eval)

    # Verify CSV ground-truth loader
    csv_file = tmp_path / "gt.csv"
    csv_file.write_text(
        "frame_id,timestamp,true_target_id,distance_m,radial_velocity_mps,direction,angle_deg,in_blindspot_zone,is_negative_evaluation_unit\n"
        "0,0.0,1,15.0,4.0,APPROACHING,2.0,True,False\n"
        "1,0.1,,,,, , ,True\n",
        encoding="utf-8",
    )
    ds = GroundTruthDataset.from_csv_file(csv_file, name="csv_test", dataset_split="EVALUATION")
    assert len(ds.frames) == 2
    assert ds.frames[0].targets[0].distance_m == pytest.approx(15.0)
    assert ds.frames[1].is_negative_evaluation_unit is True

    # Run benchmark suite on 2 scenarios and verify CSV + JSON outputs
    specs = [
        BenchmarkScenarioSpec("empty_road", seed=2001, num_steps=20, mark_empty_as_negative_unit=True),
        BenchmarkScenarioSpec("single_approaching", seed=2002, num_steps=25),
    ]
    summaries, paths = run_benchmark_suite(
        specs=specs,
        dataset_split="EVALUATION",
        output_dir=tmp_path,
        save_reports=True,
    )
    assert len(summaries) == 2
    assert paths["csv"].exists()
    assert paths["json"].exists()
    report_json = json.loads(paths["json"].read_text(encoding="utf-8"))
    assert len(report_json["scenarios"]) == 2
    assert summaries[0].tn == 20
    assert summaries[1].detection_probability is not None
    assert summaries[1].detection_probability >= 0.90

