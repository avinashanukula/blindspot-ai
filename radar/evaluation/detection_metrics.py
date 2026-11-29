"""1-to-1 ground-truth matching and detection classification metrics (Section 7)."""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import Any, Optional, Sequence

import numpy as np
from scipy.optimize import linear_sum_assignment

from radar.radar_models import GroundTruthTarget


@dataclass
class MatchingConfig:
    """Configurable tolerances for 1-to-1 radar-to-ground-truth matching."""

    distance_tolerance_m: float = 2.5
    velocity_tolerance_mps: Optional[float] = 3.5
    angle_tolerance_deg: Optional[float] = 8.0

    def validate(self) -> None:
        if self.distance_tolerance_m <= 0.0:
            raise ValueError("distance_tolerance_m must be > 0")
        if self.velocity_tolerance_mps is not None and self.velocity_tolerance_mps <= 0.0:
            raise ValueError("velocity_tolerance_mps must be > 0")
        if self.angle_tolerance_deg is not None and self.angle_tolerance_deg <= 0.0:
            raise ValueError("angle_tolerance_deg must be > 0")


@dataclass
class DetectionObservation:
    """Minimal detection/track adapter for matching against ground truth."""

    distance_m: float
    radial_velocity_mps: Optional[float] = None
    angle_deg: Optional[float] = None
    det_id: Optional[int] = None


@dataclass
class MatchedPair:
    """A verified 1-to-1 match between a radar detection and a ground-truth target."""

    detection: DetectionObservation
    ground_truth: GroundTruthTarget
    distance_error_m: float
    velocity_error_mps: Optional[float]
    angle_error_deg: Optional[float]


@dataclass
class FrameMatchResult:
    """Per-frame matching outcomes."""

    frame_id: int
    timestamp: float
    matched_pairs: list[MatchedPair] = field(default_factory=list)
    unmatched_detections: list[DetectionObservation] = field(default_factory=list)
    missed_targets: list[GroundTruthTarget] = field(default_factory=list)
    tp: int = 0
    fp: int = 0
    fn: int = 0
    tn: Optional[int] = None


@dataclass
class ClassificationMetricsResult:
    """Aggregate detection and classification metrics across an evaluation run."""

    total_ground_truth_targets: int
    total_detections: int
    tp: int
    fp: int
    fn: int
    tn: Optional[int]
    negative_units_evaluated: int
    detection_probability: Optional[float]
    precision: Optional[float]
    recall: Optional[float]
    f1_score: Optional[float]
    accuracy: Optional[float]
    matched_pairs: list[MatchedPair] = field(default_factory=list)


def match_detections_to_ground_truth(
    detections: Sequence[DetectionObservation],
    ground_truths: Sequence[GroundTruthTarget],
    config: Optional[MatchingConfig] = None,
    frame_id: int = 0,
    timestamp: float = 0.0,
    is_negative_evaluation_unit: bool = False,
) -> FrameMatchResult:
    """Perform 1-to-1 optimal gated assignment without double-matching targets."""
    cfg = config if config is not None else MatchingConfig()
    cfg.validate()

    n_det = len(detections)
    n_gt = len(ground_truths)

    if n_det == 0 and n_gt == 0:
        tn_val = 1 if is_negative_evaluation_unit else None
        return FrameMatchResult(
            frame_id=frame_id,
            timestamp=timestamp,
            tp=0,
            fp=0,
            fn=0,
            tn=tn_val,
        )

    if n_det == 0 or n_gt == 0:
        return FrameMatchResult(
            frame_id=frame_id,
            timestamp=timestamp,
            unmatched_detections=list(detections),
            missed_targets=list(ground_truths),
            tp=0,
            fp=n_det,
            fn=n_gt,
            tn=None,
        )

    INF_COST = 1e9
    cost_matrix = np.full((n_det, n_gt), INF_COST, dtype=float)

    for i, det in enumerate(detections):
        for j, gt in enumerate(ground_truths):
            d_err = abs(det.distance_m - gt.distance_m)
            if d_err > cfg.distance_tolerance_m:
                continue
            cost = d_err / cfg.distance_tolerance_m

            if (
                cfg.velocity_tolerance_mps is not None
                and det.radial_velocity_mps is not None
            ):
                v_err = abs(det.radial_velocity_mps - gt.radial_velocity_mps)
                if v_err > cfg.velocity_tolerance_mps:
                    continue
                cost += 0.3 * (v_err / cfg.velocity_tolerance_mps)

            if (
                cfg.angle_tolerance_deg is not None
                and det.angle_deg is not None
                and gt.angle_deg is not None
            ):
                a_err = abs(det.angle_deg - gt.angle_deg)
                if a_err > cfg.angle_tolerance_deg:
                    continue
                cost += 0.2 * (a_err / cfg.angle_tolerance_deg)

            cost_matrix[i, j] = cost

    row_ind, col_ind = linear_sum_assignment(cost_matrix)
    matched_det_idxs: set[int] = set()
    matched_gt_idxs: set[int] = set()
    pairs: list[MatchedPair] = []

    for i, j in zip(row_ind.tolist(), col_ind.tolist()):
        if cost_matrix[i, j] >= INF_COST * 0.5:
            continue
        det = detections[i]
        gt = ground_truths[j]
        matched_det_idxs.add(i)
        matched_gt_idxs.add(j)

        vel_err = (
            det.radial_velocity_mps - gt.radial_velocity_mps
            if det.radial_velocity_mps is not None
            else None
        )
        ang_err = (
            det.angle_deg - gt.angle_deg
            if (det.angle_deg is not None and gt.angle_deg is not None)
            else None
        )
        pairs.append(
            MatchedPair(
                detection=det,
                ground_truth=gt,
                distance_error_m=det.distance_m - gt.distance_m,
                velocity_error_mps=vel_err,
                angle_error_deg=ang_err,
            )
        )

    unmatched_dets = [d for idx, d in enumerate(detections) if idx not in matched_det_idxs]
    missed_gts = [g for idx, g in enumerate(ground_truths) if idx not in matched_gt_idxs]

    return FrameMatchResult(
        frame_id=frame_id,
        timestamp=timestamp,
        matched_pairs=pairs,
        unmatched_detections=unmatched_dets,
        missed_targets=missed_gts,
        tp=len(pairs),
        fp=len(unmatched_dets),
        fn=len(missed_gts),
        tn=None,
    )


def compute_classification_metrics(
    frame_results: Sequence[FrameMatchResult],
) -> ClassificationMetricsResult:
    """Compute Pd, Precision, Recall, F1, and valid Accuracy across matched frames."""
    tp = sum(r.tp for r in frame_results)
    fp = sum(r.fp for r in frame_results)
    fn = sum(r.fn for r in frame_results)
    tn_values = [r.tn for r in frame_results if r.tn is not None]
    neg_units = len(tn_values)
    tn: Optional[int] = sum(tn_values) if neg_units > 0 else None

    all_pairs = [p for r in frame_results for p in r.matched_pairs]
    total_gt = tp + fn
    total_det = tp + fp

    recall = (tp / (tp + fn)) if (tp + fn) > 0 else None
    precision = (tp / (tp + fp)) if (tp + fp) > 0 else None
    pd_val = recall

    if precision is not None and recall is not None and (precision + recall) > 0.0:
        f1 = 2.0 * (precision * recall) / (precision + recall)
    elif precision == 0.0 and recall == 0.0:
        f1 = 0.0
    else:
        f1 = None

    accuracy: Optional[float] = None
    if tn is not None and (tp + tn + fp + fn) > 0:
        accuracy = (tp + tn) / (tp + tn + fp + fn)

    return ClassificationMetricsResult(
        total_ground_truth_targets=total_gt,
        total_detections=total_det,
        tp=tp,
        fp=fp,
        fn=fn,
        tn=tn,
        negative_units_evaluated=neg_units,
        detection_probability=pd_val,
        precision=precision,
        recall=recall,
        f1_score=f1,
        accuracy=accuracy,
        matched_pairs=all_pairs,
    )

