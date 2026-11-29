"""Detection latency analysis (t_warning - t_ground_truth_zone_entry in ms)."""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Optional, Sequence

from blindspot.warning_engine import WarningDecision, WarningType
from evaluation.ground_truth import GroundTruthFrame


_HAZARD_WARNINGS = {
    WarningType.LOW_ADVISORY,
    WarningType.MEDIUM_CAUTION,
    WarningType.HIGH_WARNING,
    WarningType.EMERGENCY,
}


@dataclass
class ZoneEntryLatencySample:
    """Latency record for one ground-truth blind-spot zone-entry event."""

    entry_timestamp_s: float
    exit_timestamp_s: float
    warning_timestamp_s: Optional[float]
    latency_ms: Optional[float]


@dataclass
class LatencyAnalysisResult:
    """Summary of detection latencies across ground-truth zone-entry events."""

    zone_entry_events: int
    detected_events: int
    missed_entry_events: int
    mean_latency_ms: Optional[float]
    max_latency_ms: Optional[float]
    min_latency_ms: Optional[float]
    samples: list[ZoneEntryLatencySample] = field(default_factory=list)


def compute_detection_latency(
    ground_truth_frames: Sequence[GroundTruthFrame],
    warning_decisions: Sequence[WarningDecision],
) -> LatencyAnalysisResult:
    """Compute Latency = (t_warning - t_ground_truth_zone_entry) * 1000 ms."""
    intervals: list[tuple[float, float]] = []
    in_interval = False
    start_t = 0.0
    last_t = 0.0

    for gt_frame in ground_truth_frames:
        occupied = any(bool(t.in_blindspot_zone) for t in gt_frame.targets)
        if occupied and not in_interval:
            in_interval = True
            start_t = gt_frame.timestamp
            last_t = gt_frame.timestamp
        elif occupied and in_interval:
            last_t = gt_frame.timestamp
        elif not occupied and in_interval:
            intervals.append((start_t, last_t))
            in_interval = False
    if in_interval:
        intervals.append((start_t, last_t))

    hazard_times = [
        d.timestamp
        for d in warning_decisions
        if d.warning_active and d.warning_type in _HAZARD_WARNINGS
    ]

    samples: list[ZoneEntryLatencySample] = []
    latencies: list[float] = []
    missed = 0

    for entry_t, exit_t in intervals:
        matching_warns = [t for t in hazard_times if entry_t <= t <= exit_t]
        if matching_warns:
            warn_t = matching_warns[0]
            lat_ms = (warn_t - entry_t) * 1000.0
            latencies.append(lat_ms)
            samples.append(
                ZoneEntryLatencySample(
                    entry_timestamp_s=entry_t,
                    exit_timestamp_s=exit_t,
                    warning_timestamp_s=warn_t,
                    latency_ms=lat_ms,
                )
            )
        else:
            missed += 1
            samples.append(
                ZoneEntryLatencySample(
                    entry_timestamp_s=entry_t,
                    exit_timestamp_s=exit_t,
                    warning_timestamp_s=None,
                    latency_ms=None,
                )
            )

    return LatencyAnalysisResult(
        zone_entry_events=len(intervals),
        detected_events=len(latencies),
        missed_entry_events=missed,
        mean_latency_ms=(sum(latencies) / len(latencies)) if latencies else None,
        max_latency_ms=max(latencies) if latencies else None,
        min_latency_ms=min(latencies) if latencies else None,
        samples=samples,
    )

