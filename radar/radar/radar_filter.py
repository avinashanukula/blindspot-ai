"""Configurable target state filters (Alpha-Beta and Linear Kalman) in SI units.

Sign convention:
- Internal state x is range/distance in metres (m).
- Internal state v is range rate (dR/dt) in m/s so standard kinematic
  prediction x_{k|k-1} = x_{k-1} + dt * v_{k-1} holds directly.
- closing_speed_mps = -range_rate_mps, so positive closing speed denotes an
  approaching target (range decreasing).
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

import numpy as np


@dataclass
class AlphaBetaConfig:
    """Parameters for the 1D range / range-rate Alpha-Beta filter."""

    alpha: float = 0.45
    beta: float = 0.15
    angle_alpha: float = 0.40
    min_dt_s: float = 1e-4
    max_dt_s: float = 2.0

    def validate(self) -> None:
        if not 0.0 < self.alpha <= 1.0:
            raise ValueError(f"alpha must be in (0, 1], got {self.alpha}")
        if not 0.0 < self.beta <= 1.0:
            raise ValueError(f"beta must be in (0, 1], got {self.beta}")
        if not 0.0 < self.angle_alpha <= 1.0:
            raise ValueError(f"angle_alpha must be in (0, 1], got {self.angle_alpha}")
        if self.min_dt_s <= 0.0 or self.max_dt_s <= self.min_dt_s:
            raise ValueError("Invalid dt bounds in AlphaBetaConfig")


@dataclass
class KalmanConfig:
    """Parameters for the 2-state Constant-Velocity Linear Kalman Filter.

    State vector: x = [distance_m, range_rate_mps]^T
    Process model: x_k = F * x_{k-1} + w_k, F = [[1, dt], [0, 1]]
    Measurement model: z_k = H * x_k + v_k, H = [1, 0]
    Assumptions: locally constant range rate over dt with white-noise
    acceleration disturbance variance process_noise_accel_var.
    """

    process_noise_accel_var: float = 1.5
    measurement_noise_range_var: float = 0.25
    initial_range_var: float = 1.0
    initial_rate_var: float = 25.0
    angle_alpha: float = 0.40
    min_dt_s: float = 1e-4
    max_dt_s: float = 2.0

    def validate(self) -> None:
        if self.process_noise_accel_var < 0.0:
            raise ValueError("process_noise_accel_var must be >= 0")
        if self.measurement_noise_range_var <= 0.0:
            raise ValueError("measurement_noise_range_var must be > 0")
        if self.initial_range_var <= 0.0 or self.initial_rate_var <= 0.0:
            raise ValueError("Initial state variances must be > 0")
        if not 0.0 < self.angle_alpha <= 1.0:
            raise ValueError("angle_alpha must be in (0, 1]")
        if self.min_dt_s <= 0.0 or self.max_dt_s <= self.min_dt_s:
            raise ValueError("Invalid dt bounds in KalmanConfig")


@dataclass
class FilterStateSnapshot:
    """Estimated state output produced after a filter predict/update step."""

    distance_m: float
    range_rate_mps: float
    closing_speed_mps: float
    residual_m: Optional[float]
    angle_deg: Optional[float]
    timestamp_s: float


class AlphaBetaFilter:
    """Alpha-Beta filter for range and range-rate tracking."""

    def __init__(self, config: Optional[AlphaBetaConfig] = None) -> None:
        self.config = config if config is not None else AlphaBetaConfig()
        self.config.validate()
        self.initialized = False
        self.distance_m = 0.0
        self.range_rate_mps = 0.0
        self.angle_deg: Optional[float] = None
        self.last_timestamp_s: Optional[float] = None

    @property
    def closing_speed_mps(self) -> float:
        """Estimated closing speed (+ approaching, - receding)."""
        return -self.range_rate_mps

    def initialize(
        self,
        distance_m: float,
        timestamp_s: float,
        closing_speed_mps: Optional[float] = None,
        angle_deg: Optional[float] = None,
    ) -> FilterStateSnapshot:
        """Initialize filter state from the first valid measurement."""
        self.distance_m = max(0.0, float(distance_m))
        self.range_rate_mps = (
            -float(closing_speed_mps) if closing_speed_mps is not None else 0.0
        )
        self.angle_deg = float(angle_deg) if angle_deg is not None else None
        self.last_timestamp_s = float(timestamp_s)
        self.initialized = True
        return FilterStateSnapshot(
            distance_m=self.distance_m,
            range_rate_mps=self.range_rate_mps,
            closing_speed_mps=self.closing_speed_mps,
            residual_m=0.0,
            angle_deg=self.angle_deg,
            timestamp_s=self.last_timestamp_s,
        )

    def predict(self, timestamp_s: float) -> tuple[float, float]:
        """Compute predicted (distance_m, range_rate_mps) at timestamp_s without mutating."""
        if not self.initialized or self.last_timestamp_s is None:
            raise RuntimeError("AlphaBetaFilter must be initialized before predict()")
        dt = float(timestamp_s) - self.last_timestamp_s
        if dt <= 0.0:
            return self.distance_m, self.range_rate_mps
        dt = min(dt, self.config.max_dt_s)
        x_pred = max(0.0, self.distance_m + dt * self.range_rate_mps)
        return x_pred, self.range_rate_mps

    def predict_only(self, timestamp_s: float) -> FilterStateSnapshot:
        """Advance state forward during temporary measurement loss (coasting)."""
        if not self.initialized or self.last_timestamp_s is None:
            raise RuntimeError("AlphaBetaFilter must be initialized before predict_only()")
        x_pred, v_pred = self.predict(timestamp_s)
        self.distance_m = x_pred
        self.range_rate_mps = v_pred
        self.last_timestamp_s = float(timestamp_s)
        return FilterStateSnapshot(
            distance_m=self.distance_m,
            range_rate_mps=self.range_rate_mps,
            closing_speed_mps=self.closing_speed_mps,
            residual_m=None,
            angle_deg=self.angle_deg,
            timestamp_s=self.last_timestamp_s,
        )

    def update(
        self,
        measured_distance_m: float,
        timestamp_s: float,
        measured_closing_speed_mps: Optional[float] = None,
        measured_angle_deg: Optional[float] = None,
    ) -> FilterStateSnapshot:
        """Run one Alpha-Beta predict + residual update cycle."""
        if not self.initialized or self.last_timestamp_s is None:
            return self.initialize(
                distance_m=measured_distance_m,
                timestamp_s=timestamp_s,
                closing_speed_mps=measured_closing_speed_mps,
                angle_deg=measured_angle_deg,
            )

        dt = float(timestamp_s) - self.last_timestamp_s
        if dt < self.config.min_dt_s:
            # Duplicate or near-simultaneous timestamp: smooth position only
            residual = float(measured_distance_m) - self.distance_m
            self.distance_m = max(0.0, self.distance_m + self.config.alpha * residual)
            if measured_angle_deg is not None:
                self._update_angle(measured_angle_deg)
            self.last_timestamp_s = float(timestamp_s)
            return FilterStateSnapshot(
                distance_m=self.distance_m,
                range_rate_mps=self.range_rate_mps,
                closing_speed_mps=self.closing_speed_mps,
                residual_m=residual,
                angle_deg=self.angle_deg,
                timestamp_s=self.last_timestamp_s,
            )

        dt_clamped = min(dt, self.config.max_dt_s)
        x_pred = self.distance_m + dt_clamped * self.range_rate_mps
        residual = float(measured_distance_m) - x_pred

        self.distance_m = max(0.0, x_pred + self.config.alpha * residual)
        self.range_rate_mps = self.range_rate_mps + (self.config.beta / dt_clamped) * residual

        if measured_angle_deg is not None:
            self._update_angle(measured_angle_deg)

        self.last_timestamp_s = float(timestamp_s)
        return FilterStateSnapshot(
            distance_m=self.distance_m,
            range_rate_mps=self.range_rate_mps,
            closing_speed_mps=self.closing_speed_mps,
            residual_m=residual,
            angle_deg=self.angle_deg,
            timestamp_s=self.last_timestamp_s,
        )

    def _update_angle(self, measured_angle_deg: float) -> None:
        if self.angle_deg is None:
            self.angle_deg = float(measured_angle_deg)
        else:
            a = self.config.angle_alpha
            self.angle_deg = (1.0 - a) * self.angle_deg + a * float(measured_angle_deg)


class ConstantVelocityKalmanFilter:
    """2-state Constant-Velocity Linear Kalman Filter for [distance_m, range_rate_mps]."""

    def __init__(self, config: Optional[KalmanConfig] = None) -> None:
        self.config = config if config is not None else KalmanConfig()
        self.config.validate()
        self.initialized = False
        self.x = np.zeros(2, dtype=float)
        self.P = np.eye(2, dtype=float)
        self.angle_deg: Optional[float] = None
        self.last_timestamp_s: Optional[float] = None

    @property
    def distance_m(self) -> float:
        return float(self.x[0])

    @property
    def range_rate_mps(self) -> float:
        return float(self.x[1])

    @property
    def closing_speed_mps(self) -> float:
        return -float(self.x[1])

    def initialize(
        self,
        distance_m: float,
        timestamp_s: float,
        closing_speed_mps: Optional[float] = None,
        angle_deg: Optional[float] = None,
    ) -> FilterStateSnapshot:
        """Initialize state vector and covariance matrix."""
        init_rate = -float(closing_speed_mps) if closing_speed_mps is not None else 0.0
        self.x = np.array([max(0.0, float(distance_m)), init_rate], dtype=float)
        self.P = np.diag(
            [self.config.initial_range_var, self.config.initial_rate_var]
        ).astype(float)
        self.angle_deg = float(angle_deg) if angle_deg is not None else None
        self.last_timestamp_s = float(timestamp_s)
        self.initialized = True
        return FilterStateSnapshot(
            distance_m=self.distance_m,
            range_rate_mps=self.range_rate_mps,
            closing_speed_mps=self.closing_speed_mps,
            residual_m=0.0,
            angle_deg=self.angle_deg,
            timestamp_s=self.last_timestamp_s,
        )

    def predict(self, timestamp_s: float) -> tuple[float, float]:
        """Compute predicted (distance_m, range_rate_mps) without mutating."""
        if not self.initialized or self.last_timestamp_s is None:
            raise RuntimeError("ConstantVelocityKalmanFilter must be initialized before predict()")
        dt = float(timestamp_s) - self.last_timestamp_s
        if dt <= 0.0:
            return self.distance_m, self.range_rate_mps
        dt = min(dt, self.config.max_dt_s)
        return max(0.0, float(self.x[0] + dt * self.x[1])), float(self.x[1])

    def _predict_step(self, dt: float) -> None:
        F = np.array([[1.0, dt], [0.0, 1.0]], dtype=float)
        q = self.config.process_noise_accel_var
        dt2 = dt * dt
        dt3 = dt2 * dt
        dt4 = dt2 * dt2
        Q = q * np.array([[0.25 * dt4, 0.5 * dt3], [0.5 * dt3, dt2]], dtype=float)
        self.x = F @ self.x
        self.x[0] = max(0.0, self.x[0])
        self.P = F @ self.P @ F.T + Q

    def predict_only(self, timestamp_s: float) -> FilterStateSnapshot:
        """Advance state and covariance forward during temporary measurement loss."""
        if not self.initialized or self.last_timestamp_s is None:
            raise RuntimeError("ConstantVelocityKalmanFilter must be initialized before predict_only()")
        dt = max(0.0, float(timestamp_s) - self.last_timestamp_s)
        if dt >= self.config.min_dt_s:
            self._predict_step(min(dt, self.config.max_dt_s))
        self.last_timestamp_s = float(timestamp_s)
        return FilterStateSnapshot(
            distance_m=self.distance_m,
            range_rate_mps=self.range_rate_mps,
            closing_speed_mps=self.closing_speed_mps,
            residual_m=None,
            angle_deg=self.angle_deg,
            timestamp_s=self.last_timestamp_s,
        )

    def update(
        self,
        measured_distance_m: float,
        timestamp_s: float,
        measured_closing_speed_mps: Optional[float] = None,
        measured_angle_deg: Optional[float] = None,
    ) -> FilterStateSnapshot:
        """Run one Kalman predict + measurement update cycle."""
        if not self.initialized or self.last_timestamp_s is None:
            return self.initialize(
                distance_m=measured_distance_m,
                timestamp_s=timestamp_s,
                closing_speed_mps=measured_closing_speed_mps,
                angle_deg=measured_angle_deg,
            )

        dt = max(0.0, float(timestamp_s) - self.last_timestamp_s)
        if dt >= self.config.min_dt_s:
            self._predict_step(min(dt, self.config.max_dt_s))

        H = np.array([[1.0, 0.0]], dtype=float)
        R = np.array([[self.config.measurement_noise_range_var]], dtype=float)
        z = np.array([float(measured_distance_m)], dtype=float)

        y = z - H @ self.x
        S = H @ self.P @ H.T + R
        K = self.P @ H.T @ np.linalg.inv(S)

        self.x = self.x + (K @ y).ravel()
        self.x[0] = max(0.0, self.x[0])
        I = np.eye(2, dtype=float)
        self.P = (I - K @ H) @ self.P

        if measured_angle_deg is not None:
            if self.angle_deg is None:
                self.angle_deg = float(measured_angle_deg)
            else:
                a = self.config.angle_alpha
                self.angle_deg = (1.0 - a) * self.angle_deg + a * float(measured_angle_deg)

        self.last_timestamp_s = float(timestamp_s)
        return FilterStateSnapshot(
            distance_m=self.distance_m,
            range_rate_mps=self.range_rate_mps,
            closing_speed_mps=self.closing_speed_mps,
            residual_m=float(y[0]),
            angle_deg=self.angle_deg,
            timestamp_s=self.last_timestamp_s,
        )
