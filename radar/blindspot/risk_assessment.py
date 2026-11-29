"""Transparent rule-based risk assessment and validated TTC engine.

Safety invariants:
- TTC = D / V_c is calculated ONLY when V_c > min_closing_speed_mps, D is valid
  and non-negative, measurements are fresh, and the target trajectory is
  relevant (in a monitored zone when require_zone_occupancy_for_ttc is True).
- If V_c <= 0, TTC is returned as None (undefined / non-closing), never negative.
- Invalid, disconnected, or stale sensor frames NEVER silently become SAFE;
  they return RiskLevel.UNCERTAIN with explicit MeasurementReliabilityState.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import logging
import math
from typing import Optional

from blindspot.safety_rules import (
    MeasurementReliabilityState,
    RiskLevel,
    RiskRuleConfig,
)
from blindspot.zone_detection import BlindSpotFrameResult, TargetZoneState
from radar.radar_models import SourceMode
from radar.radar_tracker import TrackedTarget, TrackingFrameResult


logger = logging.getLogger("blindspot_ai.risk")


@dataclass
class TargetRiskAssessment:
    """Per-target risk breakdown produced by RiskAssessmentEngine."""

    track_id: int
    distance_m: float
    closing_speed_mps: float
    ttc_s: Optional[float]
    in_monitored_zone: bool
    occupied_zone_ids: list[str]
    risk_level: RiskLevel
    reasons: list[str] = field(default_factory=list)
    low_persistence: bool = False


@dataclass
class FrameRiskAssessment:
    """Aggregate frame-level risk state and measurement reliability status."""

    frame_id: int
    timestamp: float
    source_mode: SourceMode
    overall_risk: RiskLevel
    reliability_state: MeasurementReliabilityState
    fault_reason: Optional[str]
    min_ttc_s: Optional[float]
    nearest_zone_distance_m: Optional[float]
    highest_risk_track_id: Optional[int]
    target_risks: list[TargetRiskAssessment] = field(default_factory=list)
    explanation: str = ""


def compute_time_to_collision(
    distance_m: Optional[float],
    closing_speed_mps: Optional[float],
    measurement_fresh: bool = True,
    trajectory_relevant: bool = True,
    min_closing_speed_mps: float = 0.15,
) -> Optional[float]:
    """Compute Time to Collision (TTC = D / V_c) in seconds when physically valid.

    Returns None when closing speed is <= min_closing_speed_mps, inputs are
    invalid/stale, or trajectory is not relevant. Never returns negative TTC.
    """
    if not measurement_fresh or not trajectory_relevant:
        return None
    if distance_m is None or closing_speed_mps is None:
        return None
    if not (math.isfinite(distance_m) and math.isfinite(closing_speed_mps)):
        return None
    if distance_m < 0.0 or closing_speed_mps <= min_closing_speed_mps:
        return None
    return distance_m / closing_speed_mps


class RiskAssessmentEngine:
    """Rule-based heavy-vehicle blind-spot risk evaluator."""

    def __init__(self, config: Optional[RiskRuleConfig] = None) -> None:
        self.config = config if config is not None else RiskRuleConfig()
        self.config.validate()
        self._last_risk: Optional[RiskLevel] = None

    def reset(self) -> None:
        self._last_risk = None

    def _evaluate_target(
        self,
        zone_target: TargetZoneState,
        track: Optional[TrackedTarget],
        frame_fresh: bool,
    ) -> TargetRiskAssessment:
        cfg = self.config
        reasons: list[str] = []

        if not zone_target.in_any_supported_zone:
            return TargetRiskAssessment(
                track_id=zone_target.track_id,
                distance_m=zone_target.distance_m,
                closing_speed_mps=zone_target.closing_speed_mps,
                ttc_s=None,
                in_monitored_zone=False,
                occupied_zone_ids=[],
                risk_level=RiskLevel.SAFE,
                reasons=["Outside supported blind-spot zones"],
            )

        if zone_target.is_stale or not frame_fresh:
            return TargetRiskAssessment(
                track_id=zone_target.track_id,
                distance_m=zone_target.distance_m,
                closing_speed_mps=zone_target.closing_speed_mps,
                ttc_s=None,
                in_monitored_zone=True,
                occupied_zone_ids=list(zone_target.occupied_zone_ids),
                risk_level=RiskLevel.UNCERTAIN,
                reasons=["Target measurement is stale"],
            )

        low_persistence = (
            track is not None and track.hits < cfg.min_track_hits_for_confident
        )
        if low_persistence:
            reasons.append(f"low_track_persistence(hits={track.hits})")

        if (
            cfg.min_signal_quality is not None
            and track is not None
            and track.signal_quality is not None
            and track.signal_quality < cfg.min_signal_quality
        ):
            reasons.append(f"low_snr({track.signal_quality:.1f})")

        relevant = zone_target.in_any_supported_zone or (not cfg.require_zone_occupancy_for_ttc)
        ttc_s = compute_time_to_collision(
            distance_m=zone_target.distance_m,
            closing_speed_mps=zone_target.closing_speed_mps,
            measurement_fresh=True,
            trajectory_relevant=relevant,
            min_closing_speed_mps=cfg.min_closing_speed_mps,
        )

        d = zone_target.distance_m
        is_approaching = zone_target.closing_speed_mps > cfg.min_closing_speed_mps
        level = RiskLevel.LOW
        reasons.append(f"zone_occupied({','.join(zone_target.occupied_zone_ids)})")

        if d <= cfg.critical_distance_m or (
            is_approaching and ttc_s is not None and ttc_s <= cfg.critical_ttc_s
        ):
            level = RiskLevel.CRITICAL
            if d <= cfg.critical_distance_m:
                reasons.append(f"distance<={cfg.critical_distance_m:.1f}m")
            if ttc_s is not None and ttc_s <= cfg.critical_ttc_s:
                reasons.append(f"TTC={ttc_s:.2f}s<={cfg.critical_ttc_s:.1f}s")
        elif d <= cfg.high_distance_m or (
            is_approaching and ttc_s is not None and ttc_s <= cfg.high_ttc_s
        ):
            level = RiskLevel.HIGH
            if d <= cfg.high_distance_m:
                reasons.append(f"distance<={cfg.high_distance_m:.1f}m")
            if ttc_s is not None and ttc_s <= cfg.high_ttc_s:
                reasons.append(f"TTC={ttc_s:.2f}s<={cfg.high_ttc_s:.1f}s")
        elif d <= cfg.medium_distance_m or (
            is_approaching and ttc_s is not None and ttc_s <= cfg.medium_ttc_s
        ):
            level = RiskLevel.MEDIUM
            if d <= cfg.medium_distance_m:
                reasons.append(f"distance<={cfg.medium_distance_m:.1f}m")
            if ttc_s is not None and ttc_s <= cfg.medium_ttc_s:
                reasons.append(f"TTC={ttc_s:.2f}s<={cfg.medium_ttc_s:.1f}s")

        return TargetRiskAssessment(
            track_id=zone_target.track_id,
            distance_m=d,
            closing_speed_mps=zone_target.closing_speed_mps,
            ttc_s=ttc_s,
            in_monitored_zone=True,
            occupied_zone_ids=list(zone_target.occupied_zone_ids),
            risk_level=level,
            reasons=reasons,
            low_persistence=low_persistence,
        )

    def evaluate(
        self,
        blindspot_result: BlindSpotFrameResult,
        tracking_result: Optional[TrackingFrameResult] = None,
    ) -> FrameRiskAssessment:
        """Compute overall frame risk while preventing stale/invalid frames from becoming SAFE."""
        ts = blindspot_result.timestamp

        # Enforce fail-safe reliability checks BEFORE issuing physical risk estimates
        if blindspot_result.is_stale:
            assessment = FrameRiskAssessment(
                frame_id=blindspot_result.frame_id,
                timestamp=ts,
                source_mode=blindspot_result.source_mode,
                overall_risk=RiskLevel.UNCERTAIN,
                reliability_state=MeasurementReliabilityState.STALE_DATA,
                fault_reason=blindspot_result.fault_reason or "Measurement stream is stale",
                min_ttc_s=None,
                nearest_zone_distance_m=None,
                highest_risk_track_id=None,
                target_risks=[],
                explanation="UNCERTAIN: Stale radar data; cannot confirm SAFE.",
            )
            self._log_risk_change(assessment.overall_risk, assessment.explanation)
            return assessment

        if not blindspot_result.frame_valid:
            fault_txt = blindspot_result.fault_reason or "Invalid radar frame"
            rel_state = (
                MeasurementReliabilityState.SENSOR_FAULT
                if "disconnect" in fault_txt.lower() or "partial" in fault_txt.lower()
                else MeasurementReliabilityState.INVALID_MEASUREMENT
            )
            assessment = FrameRiskAssessment(
                frame_id=blindspot_result.frame_id,
                timestamp=ts,
                source_mode=blindspot_result.source_mode,
                overall_risk=RiskLevel.UNCERTAIN,
                reliability_state=rel_state,
                fault_reason=fault_txt,
                min_ttc_s=None,
                nearest_zone_distance_m=None,
                highest_risk_track_id=None,
                target_risks=[],
                explanation=f"UNCERTAIN: {fault_txt}",
            )
            self._log_risk_change(assessment.overall_risk, assessment.explanation)
            return assessment

        tracks_by_id: dict[int, TrackedTarget] = (
            {t.track_id: t for t in tracking_result.tracks}
            if tracking_result is not None
            else {}
        )

        target_risks = [
            self._evaluate_target(zt, tracks_by_id.get(zt.track_id), frame_fresh=True)
            for zt in blindspot_result.target_states
        ]

        if not any(tr.in_monitored_zone for tr in target_risks):
            overall = RiskLevel.SAFE
            explanation = "SAFE: No valid target detected in monitored blind-spot zones."
            highest_id = None
            min_ttc = None
            nearest_zone_dist = None
        else:
            # Highest severity across targets; break ties by shortest distance
            zone_risks = [tr for tr in target_risks if tr.in_monitored_zone]
            top = max(zone_risks, key=lambda tr: (int(tr.risk_level), -tr.distance_m))
            overall = top.risk_level
            highest_id = top.track_id
            ttcs = [tr.ttc_s for tr in zone_risks if tr.ttc_s is not None]
            min_ttc = min(ttcs) if ttcs else None
            nearest_zone_dist = min(tr.distance_m for tr in zone_risks)
            explanation = (
                f"{overall.name}: Track {highest_id} at {top.distance_m:.2f}m "
                f"({', '.join(top.reasons)})"
            )

        self._log_risk_change(overall, explanation)
        return FrameRiskAssessment(
            frame_id=blindspot_result.frame_id,
            timestamp=ts,
            source_mode=blindspot_result.source_mode,
            overall_risk=overall,
            reliability_state=MeasurementReliabilityState.CONFIDENT,
            fault_reason=None,
            min_ttc_s=min_ttc,
            nearest_zone_distance_m=nearest_zone_dist,
            highest_risk_track_id=highest_id,
            target_risks=target_risks,
            explanation=explanation,
        )

    def _log_risk_change(self, new_risk: RiskLevel, explanation: str) -> None:
        if self._last_risk != new_risk:
            logger.info("Risk changed: %s -> %s | %s", self._last_risk, new_risk.name, explanation)
            self._last_risk = new_risk

