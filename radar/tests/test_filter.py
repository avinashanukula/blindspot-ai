"""Unit tests for Alpha-Beta and Kalman target filters (Phase 3)."""

from __future__ import annotations

from pathlib import Path
import sys

import pytest

PROJECT_ROOT = Path(__file__).resolve().parent.parent
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from radar.radar_filter import (  # noqa: E402
    AlphaBetaConfig,
    AlphaBetaFilter,
    ConstantVelocityKalmanFilter,
    KalmanConfig,
)


def test_alpha_beta_exact_numerical_equations() -> None:
    """Validate Alpha-Beta filter against hand-calculated Section 8 equations."""
    cfg = AlphaBetaConfig(alpha=0.5, beta=0.2, angle_alpha=0.5)
    flt = AlphaBetaFilter(cfg)

    # Initialize at t=0.0s, R=30.0m, closing_speed=+5.0m/s (range_rate=-5.0m/s)
    snap0 = flt.initialize(distance_m=30.0, timestamp_s=0.0, closing_speed_mps=5.0, angle_deg=4.0)
    assert snap0.distance_m == pytest.approx(30.0)
    assert snap0.range_rate_mps == pytest.approx(-5.0)
    assert snap0.closing_speed_mps == pytest.approx(5.0)

    # At t=0.1s: x_pred = 30.0 + 0.1 * (-5.0) = 29.5
    # Suppose z_1 = 29.3 -> residual r_1 = 29.3 - 29.5 = -0.2
    # x_1 = 29.5 + 0.5 * (-0.2) = 29.4
    # v_1 = -5.0 + (0.2 / 0.1) * (-0.2) = -5.0 - 0.4 = -5.4 (closing = +5.4)
    snap1 = flt.update(measured_distance_m=29.3, timestamp_s=0.1, measured_angle_deg=6.0)
    assert snap1.residual_m == pytest.approx(-0.2)
    assert snap1.distance_m == pytest.approx(29.4)
    assert snap1.range_rate_mps == pytest.approx(-5.4)
    assert snap1.closing_speed_mps == pytest.approx(5.4)
    assert snap1.angle_deg == pytest.approx(5.0)


def test_alpha_beta_predict_only_coasting() -> None:
    flt = AlphaBetaFilter(AlphaBetaConfig(alpha=0.4, beta=0.1))
    flt.initialize(distance_m=20.0, timestamp_s=0.0, closing_speed_mps=4.0, angle_deg=None)
    snap = flt.predict_only(timestamp_s=0.5)
    assert snap.distance_m == pytest.approx(18.0)
    assert snap.closing_speed_mps == pytest.approx(4.0)
    assert snap.angle_deg is None  # Never fabricates missing angle


def test_kalman_filter_convergence_on_approaching_target() -> None:
    kf = ConstantVelocityKalmanFilter(
        KalmanConfig(
            process_noise_accel_var=0.5,
            measurement_noise_range_var=0.25,
        )
    )
    # True target: starts at 40m, closing at 6 m/s
    for step in range(25):
        t = step * 0.1
        z = 40.0 - 6.0 * t
        snap = kf.update(measured_distance_m=z, timestamp_s=t)

    assert snap.distance_m == pytest.approx(40.0 - 6.0 * 2.4, abs=0.2)
    assert snap.closing_speed_mps == pytest.approx(6.0, abs=0.4)


def test_invalid_filter_configs_raise() -> None:
    with pytest.raises(ValueError):
        AlphaBetaConfig(alpha=0.0).validate()
    with pytest.raises(ValueError):
        KalmanConfig(measurement_noise_range_var=0.0).validate()

