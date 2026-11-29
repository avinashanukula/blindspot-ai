"""Range and angular measurement error metrics (MAE, RMSE, Bias)."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Optional, Sequence

from evaluation.detection_metrics import MatchedPair


@dataclass
class AccuracyMetrics:
    """Standard error summary for a scalar physical quantity."""

    sample_count: int
    mae: Optional[float]
    rmse: Optional[float]
    bias: Optional[float]
    max_abs_error: Optional[float]


def compute_error_summary(errors: Sequence[float]) -> AccuracyMetrics:
    """Compute MAE, RMSE, Bias, and Max Absolute Error from signed errors e_i."""
    finite_errors = [float(e) for e in errors if math.isfinite(e)]
    n = len(finite_errors)
    if n == 0:
        return AccuracyMetrics(
            sample_count=0,
            mae=None,
            rmse=None,
            bias=None,
            max_abs_error=None,
        )
    abs_errs = [abs(e) for e in finite_errors]
    mae = sum(abs_errs) / n
    rmse = math.sqrt(sum(e * e for e in finite_errors) / n)
    bias = sum(finite_errors) / n
    return AccuracyMetrics(
        sample_count=n,
        mae=mae,
        rmse=rmse,
        bias=bias,
        max_abs_error=max(abs_errs),
    )


def compute_distance_error(measured_m: float, actual_m: float) -> float:
    """Compute signed distance error e_i = R_measured - R_actual (metres)."""
    return measured_m - actual_m


def compute_range_accuracy(matched_pairs: Sequence[MatchedPair]) -> AccuracyMetrics:
    """Compute distance MAE, RMSE, and Bias across matched radar/ground-truth pairs."""
    errors = [p.distance_error_m for p in matched_pairs]
    return compute_error_summary(errors)


def compute_angle_accuracy(matched_pairs: Sequence[MatchedPair]) -> AccuracyMetrics:
    """Compute azimuth angle MAE, RMSE, and Bias ONLY where both values exist."""
    errors = [p.angle_error_deg for p in matched_pairs if p.angle_error_deg is not None]
    return compute_error_summary(errors)

