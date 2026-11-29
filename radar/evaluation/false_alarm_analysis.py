"""False warning event grouping and False Alarm Rate (FAR/hr) analysis (Section 7.6)."""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Optional, Sequence

from blindspot.warning_engine import WarningDecision, WarningType
from evaluation.ground_truth import GroundTruthFrame


@dataclass
class WarningEpisode:
    """Contiguous grouped warning interval so repeated frames count as one event."""

    start_time_s: float
    end_time_s: float
    warning_types: list[str]
    is_false_alarm: bool


@dataclass
class FalseAlarmAnalysisResult:
    """Summary of grouped warning episodes and False Alarm Rate (events/hour)."""

    total_warning_episodes: int
    false_warning_events: int
    test_duration_s: float
    test_duration_hours: float
    false_alarm_rate_per_hour: Optional[float]
    episodes: list[WarningEpisode] = field(default_factory=list)


_HAZARD_WARNINGS = {
    WarningType.LOW_ADVISORY,
    WarningType.MEDIUM_CAUTION,
    WarningType.HIGH_WARNING,
    WarningType.EMERGENCY,
}


def analyze_false_alarms(
    warning_decisions: Sequence[WarningDecision],
    ground_truth_frames: Sequence[GroundTruthFrame],
    test_duration_s: float,
    event_merge_gap_s: float = 0.25,
    truth_match_margin_s: float = 0.2,
) -> FalseAlarmAnalysisResult:
    """Group continuous hazard warnings into discrete events and compute FAR/hour."""
    raw_active = [
        d for d in warning_decisions
        if d.warning_active and d.warning_type in _HAZARD_WARNINGS
    ]

    grouped_raw: list[tuple[float, float, list[str]]] = []
    for dec in raw_active:
        if not grouped_raw:
            grouped_raw.append((dec.timestamp, dec.timestamp, [dec.warning_type.value]))
            continue
        prev_start, prev_end, types = grouped_raw[-1]
        if (dec.timestamp - prev_end) <= event_merge_gap_s:
            if dec.warning_type.value not in types:
                types.append(dec.warning_type.value)
            grouped_raw[-1] = (prev_start, dec.timestamp, types)
        else:
            grouped_raw.append((dec.timestamp, dec.timestamp, [dec.warning_type.value]))

    truth_zone_times = [
        f.timestamp
        for f in ground_truth_frames
        if any(bool(t.in_blindspot_zone) for t in f.targets)
    ]

    episodes: list[WarningEpisode] = []
    false_count = 0
    for start_t, end_t, wtypes in grouped_raw:
        has_truth_in_zone = any(
            (start_t - truth_match_margin_s) <= gt_t <= (end_t + truth_match_margin_s)
            for gt_t in truth_zone_times
        )
        is_false = not has_truth_in_zone
        if is_false:
            false_count += 1
        episodes.append(
            WarningEpisode(
                start_time_s=start_t,
                end_time_s=end_t,
                warning_types=wtypes,
                is_false_alarm=is_false,
            )
        )

    duration_hours = test_duration_s / 3600.0 if test_duration_s > 0.0 else 0.0
    far = (false_count / duration_hours) if duration_hours > 0.0 else None

    return FalseAlarmAnalysisResult(
        total_warning_episodes=len(episodes),
        false_warning_events=false_count,
        test_duration_s=test_duration_s,
        test_duration_hours=duration_hours,
        false_alarm_rate_per_hour=far,
        episodes=episodes,
    )

