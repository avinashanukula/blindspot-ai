"""Unit tests for TTC, rule-based risk assessment, and warning engine (Phase 6)."""

from __future__ import annotations

from pathlib import Path
import sys

import pytest

PROJECT_ROOT = Path(__file__).resolve().parent.parent
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from blindspot.risk_assessment import (  # noqa: E402
    RiskAssessmentEngine,
    compute_time_to_collision,
)
from blindspot.safety_rules import (  # noqa: E402
    MeasurementReliabilityState,
    RiskLevel,
    RiskRuleConfig,
    WarningRuleConfig,
)
from blindspot.warning_engine import (  # noqa: E402
    BuzzerPattern,
    SimulatedBuzzer,
    VisualWarningState,
    WarningEngine,
    WarningType,
)
from blindspot.zone_detection import BlindSpotFrameResult, TargetZoneState  # noqa: E402
from radar.radar_models import SourceMode  # noqa: E402


def _make_bs_frame(
    frame_id: int,
    timestamp_s: float,
    targets: list[tuple[int, float, float, bool]],
    frame_valid: bool = True,
    is_stale: bool = False,
    fault_reason: str | None = None,
) -> BlindSpotFrameResult:
    states = [
        TargetZoneState(
            track_id=tid,
            distance_m=dist,
            closing_speed_mps=vel,
            angle_deg=0.0,
            vehicle_x_m=2.0,
            vehicle_y_m=-2.5,
            coordinate_mode="VEHICLE_2D",
            occupied_zone_ids=["right_blindspot"] if in_zone else [],
            in_any_supported_zone=in_zone,
            is_stale=is_stale,
            source_mode=SourceMode.SIMULATED,
        )
        for tid, dist, vel, in_zone in targets
    ]
    return BlindSpotFrameResult(
        frame_id=frame_id,
        timestamp=timestamp_s,
        source_mode=SourceMode.SIMULATED,
        frame_valid=frame_valid,
        is_stale=is_stale,
        fault_reason=fault_reason,
        target_states=states,
        any_zone_occupied=any(in_zone for _, _, _, in_zone in targets),
    )


def test_ttc_formula_and_edge_cases() -> None:
    # D = 12 m, Vc = 4 m/s -> TTC = 3.0 s
    assert compute_time_to_collision(12.0, 4.0) == pytest.approx(3.0)
    # Zero or negative closing speed must never return negative TTC
    assert compute_time_to_collision(12.0, 0.0) is None
    assert compute_time_to_collision(12.0, -5.0) is None
    # Stale or irrelevant trajectory returns None
    assert compute_time_to_collision(12.0, 4.0, measurement_fresh=False) is None
    assert compute_time_to_collision(12.0, 4.0, trajectory_relevant=False) is None


def test_risk_levels_safe_low_medium_high_critical() -> None:
    engine = RiskAssessmentEngine(RiskRuleConfig())

    r_safe = engine.evaluate(_make_bs_frame(1, 0.1, [(1, 25.0, 5.0, False)]))
    assert r_safe.overall_risk == RiskLevel.SAFE
    assert r_safe.reliability_state == MeasurementReliabilityState.CONFIDENT

    # In zone, far edge (18 m) & receding (-2 m/s) -> LOW
    r_low = engine.evaluate(_make_bs_frame(2, 0.2, [(1, 18.0, -2.0, True)]))
    assert r_low.overall_risk == RiskLevel.LOW
    assert r_low.min_ttc_s is None

    # In zone, 12 m & receding -> MEDIUM (distance <= 15m)
    r_med = engine.evaluate(_make_bs_frame(3, 0.3, [(1, 12.0, -1.0, True)]))
    assert r_med.overall_risk == RiskLevel.MEDIUM

    # In zone, 7 m & closing 2.5 m/s (TTC = 2.8s <= 3.0s, dist <= 8m) -> HIGH
    r_high = engine.evaluate(_make_bs_frame(4, 0.4, [(1, 7.0, 2.5, True)]))
    assert r_high.overall_risk == RiskLevel.HIGH
    assert r_high.min_ttc_s == pytest.approx(2.8)

    # In zone, 3.5 m & closing 5 m/s -> CRITICAL
    r_crit = engine.evaluate(_make_bs_frame(5, 0.5, [(1, 3.5, 5.0, True)]))
    assert r_crit.overall_risk == RiskLevel.CRITICAL
    assert r_crit.min_ttc_s == pytest.approx(0.7)


def test_stale_and_invalid_frames_never_become_safe() -> None:
    engine = RiskAssessmentEngine()

    stale = engine.evaluate(_make_bs_frame(1, 1.0, [], frame_valid=False, is_stale=True))
    assert stale.overall_risk == RiskLevel.UNCERTAIN
    assert stale.overall_risk != RiskLevel.SAFE
    assert stale.reliability_state == MeasurementReliabilityState.STALE_DATA

    disconnected = engine.evaluate(
        _make_bs_frame(2, 1.1, [], frame_valid=False, is_stale=False, fault_reason="Sensor disconnected")
    )
    assert disconnected.overall_risk == RiskLevel.UNCERTAIN
    assert disconnected.reliability_state == MeasurementReliabilityState.SENSOR_FAULT


def test_warning_engine_activation_persistence_release_and_deduplication() -> None:
    risk_engine = RiskAssessmentEngine()
    buzzer = SimulatedBuzzer()
    warn_engine = WarningEngine(
        WarningRuleConfig(
            persistence_time_s=0.3,
            release_time_s=0.5,
            emergency_immediate_activation=True,
            suppress_duplicate_warnings=True,
        ),
        buzzer=buzzer,
    )

    # Hazard appears at t=0.0 -> below persistence_time_s (0.3s), still CLEAR
    d0 = warn_engine.update(risk_engine.evaluate(_make_bs_frame(0, 0.0, [(1, 7.0, 2.5, True)])))
    assert d0.warning_active is False

    # Still present at t=0.35 -> activates HIGH_WARNING
    d1 = warn_engine.update(risk_engine.evaluate(_make_bs_frame(1, 0.35, [(1, 7.0, 2.5, True)])))
    assert d1.warning_active is True
    assert d1.warning_type == WarningType.HIGH_WARNING
    assert d1.new_event_emitted is True
    assert buzzer.current_pattern == BuzzerPattern.FAST_PULSE

    # Repeated identical hazard at t=0.50 -> suppressed duplicate
    d2 = warn_engine.update(risk_engine.evaluate(_make_bs_frame(2, 0.50, [(1, 7.0, 2.5, True)])))
    assert d2.warning_active is True
    assert d2.new_event_emitted is False
    assert d2.suppressed_duplicates == 1

    # Hazard clears at t=0.60 -> held during release hysteresis (< 0.5s)
    d3 = warn_engine.update(risk_engine.evaluate(_make_bs_frame(3, 0.60, [])))
    assert d3.warning_active is True

    # Remains clear at t=1.15 (elapsed 0.55s >= 0.5s) -> released
    d4 = warn_engine.update(risk_engine.evaluate(_make_bs_frame(4, 1.15, [])))
    assert d4.warning_active is False
    assert d4.warning_type == WarningType.NONE
    assert d4.visual_state == VisualWarningState.CLEAR
    assert buzzer.current_pattern == BuzzerPattern.OFF


def test_warning_engine_emergency_fault_and_stale_alerts() -> None:
    risk_engine = RiskAssessmentEngine()
    warn_engine = WarningEngine(WarningRuleConfig(persistence_time_s=0.5, emergency_immediate_activation=True))

    # Immediate CRITICAL -> EMERGENCY without waiting 0.5s
    d_crit = warn_engine.update(risk_engine.evaluate(_make_bs_frame(1, 0.0, [(1, 3.0, 4.0, True)])))
    assert d_crit.emergency_active is True
    assert d_crit.warning_type == WarningType.EMERGENCY

    # Stale frame triggers STALE_DATA warning
    warn_engine.reset()
    d_stale = warn_engine.update(
        risk_engine.evaluate(_make_bs_frame(2, 0.1, [], frame_valid=False, is_stale=True))
    )
    assert d_stale.stale_data_warning is True
    assert d_stale.warning_type == WarningType.STALE_DATA

    # Sensor fault triggers SENSOR_FAULT warning
    warn_engine.reset()
    d_fault = warn_engine.update(
        risk_engine.evaluate(
            _make_bs_frame(3, 0.2, [], frame_valid=False, is_stale=False, fault_reason="Serial disconnected")
        )
    )
    assert d_fault.sensor_fault_warning is True
    assert d_fault.warning_type == WarningType.SENSOR_FAULT

