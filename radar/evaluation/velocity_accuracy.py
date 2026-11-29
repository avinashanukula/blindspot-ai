"""Velocity measurement error metrics (MAE, RMSE, Bias)."""

from __future__ import annotations

from typing import Sequence

from evaluation.detection_metrics import MatchedPair
from evaluation.range_accuracy import AccuracyMetrics, compute_error_summary


def compute_velocity_error(measured_mps: float, actual_mps: float) -> float:
    """Compute signed velocity error e_i = V_measured - V_actual (m/s)."""
    return measured_mps - actual_mps


def compute_velocity_accuracy(matched_pairs: Sequence[MatchedPair]) -> AccuracyMetrics:
    """Compute radial velocity MAE, RMSE, and Bias across matched pairs."""
    errors = [
        p.velocity_error_mps
        for p in matched_pairs
        if p.velocity_error_mps is not None
    ]
    return compute_error_summary(errors)

