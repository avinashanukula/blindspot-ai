"""Automated benchmark runner for BLINDSPOT AI evaluation (Sections 14-15).

Enforces strict separation between TUNING and EVALUATION dataset seeds so the
same ground-truth sequence is never used for both parameter tuning and final
performance reporting.
"""

from __future__ import annotations

from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Optional, Sequence

from blindspot.risk_assessment import RiskAssessmentEngine
from blindspot.safety_rules import RiskRuleConfig, WarningRuleConfig
from blindspot.warning_engine import WarningDecision, WarningEngine
from blindspot.zone_configuration import BlindSpotZoneConfig, load_zone_config
from blindspot.zone_detection import ZoneOccupancyEngine
from evaluation.detection_metrics import (
    DetectionObservation,
    FrameMatchResult,
    MatchingConfig,
    compute_classification_metrics,
    match_detections_to_ground_truth,
)
from evaluation.evaluation_report import (
    ScenarioEvaluationSummary,
    save_evaluation_reports,
)
from evaluation.false_alarm_analysis import analyze_false_alarms
from evaluation.ground_truth import GroundTruthDataset
from evaluation.latency_analysis import compute_detection_latency
from evaluation.range_accuracy import compute_angle_accuracy, compute_range_accuracy
from evaluation.statistical_analysis import wilson_confidence_interval
from evaluation.velocity_accuracy import compute_velocity_accuracy
from processing.target_processing import TargetProcessor
from radar.radar_config import SimulationConfig
from radar.radar_simulator import RadarSimulator
from radar.radar_tracker import TargetTracker, TrackerConfig


@dataclass
class PrototypePerformanceTargets:
    """Configurable prototype engineering evaluation targets (NOT hardware specs)."""

    min_detection_probability: float = 0.90
    min_precision: float = 0.95
    min_f1_score: float = 0.92
    label: str = "PROTOTYPE_PROJECT_TARGET_NOT_CERTIFIED"


@dataclass(frozen=True)
class BenchmarkScenarioSpec:
    """Single scenario execution specification."""

    scenario_name: str
    seed: int
    num_steps: int = 50
    mark_empty_as_negative_unit: bool = False


DEFAULT_TUNING_SPECS: list[BenchmarkScenarioSpec] = [
    BenchmarkScenarioSpec("single_approaching", seed=101, num_steps=50),
    BenchmarkScenarioSpec("entering_blindspot", seed=102, num_steps=50),
    BenchmarkScenarioSpec("multiple_targets", seed=103, num_steps=50),
]

DEFAULT_EVALUATION_SPEEDS_SCENARIOS: list[BenchmarkScenarioSpec] = [
    BenchmarkScenarioSpec("empty_road", seed=1001, num_steps=50, mark_empty_as_negative_unit=True),
    BenchmarkScenarioSpec("single_approaching", seed=1002, num_steps=50),
    BenchmarkScenarioSpec("single_departing", seed=1003, num_steps=50),
    BenchmarkScenarioSpec("entering_blindspot", seed=1004, num_steps=50),
    BenchmarkScenarioSpec("leaving_blindspot", seed=1005, num_steps=50),
    BenchmarkScenarioSpec("multiple_targets", seed=1006, num_steps=50),
    BenchmarkScenarioSpec("temporary_disappearance", seed=1007, num_steps=50),
    BenchmarkScenarioSpec("noisy_measurements", seed=1008, num_steps=50),
    BenchmarkScenarioSpec("false_detections", seed=1009, num_steps=50),
]


def validate_disjoint_splits(
    tuning_specs: Sequence[BenchmarkScenarioSpec],
    evaluation_specs: Sequence[BenchmarkScenarioSpec],
) -> None:
    """Ensure tuning and final evaluation never share identical (scenario, seed) pairs."""
    tuning_pairs = {(s.scenario_name, s.seed) for s in tuning_specs}
    eval_pairs = {(s.scenario_name, s.seed) for s in evaluation_specs}
    overlap = tuning_pairs & eval_pairs
    if overlap:
        raise ValueError(
            f"Tuning and evaluation datasets must be disjoint! Overlap: {sorted(overlap)}"
        )


def evaluate_scenario(
    spec: BenchmarkScenarioSpec,
    dataset_split: str = "EVALUATION",
    matching_config: Optional[MatchingConfig] = None,
    targets_config: Optional[PrototypePerformanceTargets] = None,
    zone_config: Optional[BlindSpotZoneConfig] = None,
    evaluate_raw_detections: bool = True,
) -> ScenarioEvaluationSummary:
    """Run one repeatable scenario through the full pipeline and compute all metrics."""
    split = dataset_split.upper()
    if split not in {"TUNING", "EVALUATION"}:
        raise ValueError("dataset_split must be 'TUNING' or 'EVALUATION'")

    z_cfg = zone_config if zone_config is not None else load_zone_config()
    m_cfg = matching_config if matching_config is not None else MatchingConfig()
    perf_targets = (
        targets_config if targets_config is not None else PrototypePerformanceTargets()
    )

    sim = RadarSimulator(
        config=SimulationConfig(random_seed=spec.seed),
        scenario=spec.scenario_name,
        seed=spec.seed,
    )
    processor = TargetProcessor()
    tracker = TargetTracker(TrackerConfig())
    zone_engine = ZoneOccupancyEngine(z_cfg)
    risk_engine = RiskAssessmentEngine(RiskRuleConfig())
    warning_engine = WarningEngine(WarningRuleConfig())

    frames = sim.run_steps(spec.num_steps)
    sim.disconnect()

    gt_dataset = GroundTruthDataset.from_radar_frames(
        name=spec.scenario_name,
        dataset_split=split,
        frames=frames,
        mark_empty_as_negative_unit=spec.mark_empty_as_negative_unit,
    )

    match_results: list[FrameMatchResult] = []
    warning_decisions: list[WarningDecision] = []

    for frame, gt_frame in zip(frames, gt_dataset.frames):
        proc = processor.process_frame(frame)
        trk = tracker.update(proc)
        bs = zone_engine.evaluate(trk)
        risk = risk_engine.evaluate(bs, trk)
        warn = warning_engine.update(risk)
        warning_decisions.append(warn)

        if evaluate_raw_detections:
            observations = [
                DetectionObservation(
                    distance_m=pt.distance_m,
                    radial_velocity_mps=pt.closing_speed_mps,
                    angle_deg=pt.angle_deg,
                )
                for pt in proc.targets
            ]
        else:
            observations = [
                DetectionObservation(
                    distance_m=t.distance_m,
                    radial_velocity_mps=t.closing_speed_mps,
                    angle_deg=t.angle_deg,
                    det_id=t.track_id,
                )
                for t in trk.tracks
            ]

        match_results.append(
            match_detections_to_ground_truth(
                detections=observations,
                ground_truths=gt_frame.targets,
                config=m_cfg,
                frame_id=frame.frame_id,
                timestamp=frame.timestamp,
                is_negative_evaluation_unit=gt_frame.is_negative_evaluation_unit,
            )
        )

    cls_metrics = compute_classification_metrics(match_results)
    range_acc = compute_range_accuracy(cls_metrics.matched_pairs)
    vel_acc = compute_velocity_accuracy(cls_metrics.matched_pairs)
    ang_acc = compute_angle_accuracy(cls_metrics.matched_pairs)

    pd_ci = wilson_confidence_interval(
        cls_metrics.tp,
        cls_metrics.tp + cls_metrics.fn,
    )
    prec_ci = wilson_confidence_interval(
        cls_metrics.tp,
        cls_metrics.tp + cls_metrics.fp,
    )

    duration_s = spec.num_steps / sim.config.update_rate_hz
    far_res = analyze_false_alarms(
        warning_decisions=warning_decisions,
        ground_truth_frames=gt_dataset.frames,
        test_duration_s=duration_s,
    )
    lat_res = compute_detection_latency(
        ground_truth_frames=gt_dataset.frames,
        warning_decisions=warning_decisions,
    )

    targets_met: Optional[bool] = None
    if (
        cls_metrics.detection_probability is not None
        and cls_metrics.precision is not None
        and cls_metrics.f1_score is not None
    ):
        targets_met = (
            cls_metrics.detection_probability >= perf_targets.min_detection_probability
            and cls_metrics.precision >= perf_targets.min_precision
            and cls_metrics.f1_score >= perf_targets.min_f1_score
        )

    now_utc = datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")
    return ScenarioEvaluationSummary(
        scenario_name=spec.scenario_name,
        timestamp_utc=now_utc,
        mode="SIMULATED",
        dataset_split=split,
        random_seed=spec.seed,
        ground_truth_targets=cls_metrics.total_ground_truth_targets,
        detections=cls_metrics.total_detections,
        tp=cls_metrics.tp,
        fp=cls_metrics.fp,
        fn=cls_metrics.fn,
        tn=cls_metrics.tn,
        negative_units_evaluated=cls_metrics.negative_units_evaluated,
        precision=cls_metrics.precision,
        recall=cls_metrics.recall,
        f1_score=cls_metrics.f1_score,
        detection_probability=cls_metrics.detection_probability,
        accuracy=cls_metrics.accuracy,
        pd_ci_95_low=pd_ci.lower_bound,
        pd_ci_95_high=pd_ci.upper_bound,
        precision_ci_95_low=prec_ci.lower_bound,
        precision_ci_95_high=prec_ci.upper_bound,
        range_mae_m=range_acc.mae,
        range_rmse_m=range_acc.rmse,
        range_bias_m=range_acc.bias,
        velocity_mae_mps=vel_acc.mae,
        velocity_rmse_mps=vel_acc.rmse,
        velocity_bias_mps=vel_acc.bias,
        angle_mae_deg=ang_acc.mae,
        false_warning_events=far_res.false_warning_events,
        false_alarm_rate_per_hour=far_res.false_alarm_rate_per_hour,
        test_duration_s=duration_s,
        mean_latency_ms=lat_res.mean_latency_ms,
        targets_met=targets_met,
    )


def run_benchmark_suite(
    specs: Optional[Sequence[BenchmarkScenarioSpec]] = None,
    dataset_split: str = "EVALUATION",
    output_dir: Optional[str | Path] = None,
    save_reports: bool = True,
) -> tuple[list[ScenarioEvaluationSummary], dict[str, Path]]:
    """Run multiple benchmark scenarios and optionally save CSV/JSON reports."""
    validate_disjoint_splits(DEFAULT_TUNING_SPECS, DEFAULT_EVALUATION_SPEEDS_SCENARIOS)
    selected = list(
        specs
        if specs is not None
        else (
            DEFAULT_TUNING_SPECS
            if dataset_split.upper() == "TUNING"
            else DEFAULT_EVALUATION_SPEEDS_SCENARIOS
        )
    )
    summaries = [evaluate_scenario(spec, dataset_split=dataset_split) for spec in selected]
    paths: dict[str, Path] = {}
    if save_reports:
        paths = save_evaluation_reports(
            summaries,
            output_dir=output_dir,
            prefix=f"benchmark_{dataset_split.lower()}",
        )
    return summaries, paths

