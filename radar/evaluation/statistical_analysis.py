"""Statistical confidence intervals for binomial detection metrics (Section 14)."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Optional

from scipy.stats import norm


@dataclass
class BinomialConfidenceInterval:
    """Proportion estimate and Wilson score confidence bounds."""

    successes: int
    total: int
    estimate: Optional[float]
    lower_bound: Optional[float]
    upper_bound: Optional[float]
    confidence_level: float


def wilson_confidence_interval(
    successes: int,
    total: int,
    confidence_level: float = 0.95,
) -> BinomialConfidenceInterval:
    """Compute Wilson score binomial confidence interval.

    Formula:
        (p_hat + z^2 / (2n) +/- z * sqrt(p_hat*(1-p_hat)/n + z^2/(4n^2))) / (1 + z^2/n)
    """
    if not 0.0 < confidence_level < 1.0:
        raise ValueError("confidence_level must be strictly inside (0, 1)")
    if total < 0 or successes < 0 or successes > total:
        raise ValueError(f"Invalid counts: successes={successes}, total={total}")

    if total == 0:
        return BinomialConfidenceInterval(
            successes=0,
            total=0,
            estimate=None,
            lower_bound=None,
            upper_bound=None,
            confidence_level=confidence_level,
        )

    n = float(total)
    p_hat = successes / n
    z = float(norm.ppf(1.0 - (1.0 - confidence_level) / 2.0))
    z2 = z * z
    denom = 1.0 + z2 / n
    center = p_hat + z2 / (2.0 * n)
    margin = z * math.sqrt((p_hat * (1.0 - p_hat) / n) + (z2 / (4.0 * n * n)))

    lower = max(0.0, (center - margin) / denom)
    upper = min(1.0, (center + margin) / denom)
    return BinomialConfidenceInterval(
        successes=successes,
        total=total,
        estimate=p_hat,
        lower_bound=lower,
        upper_bound=upper,
        confidence_level=confidence_level,
    )

