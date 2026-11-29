"""Multi-target association and track lifecycle management for BLINDSPOT AI.

Important Note (Section 8):
All track IDs generated here are software-assigned internal tracking identities.
They are NOT manufacturer/hardware target IDs from the HLK-LD2451 module.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
import logging
import math
from typing import Optional, Union

from processing.direction_analysis import classify_motion_direction
from processing.target_processing import ProcessedFrame, ProcessedTarget
from radar.radar_filter import (
    AlphaBetaConfig,
    AlphaBetaFilter,
    ConstantVelocityKalmanFilter,
    KalmanConfig,
)
from radar.radar_models import MotionDirection, SourceMode


logger = logging.getLogger("blindspot_ai.tracker")


class TrackStatus(str, Enum):
    """Lifecycle status of an internally managed radar track."""

    TENTATIVE = "TENTATIVE"
    CONFIRMED = "CONFIRMED"
    COASTING = "COASTING"
    DELETED = "DELETED"


@dataclass
class TrackerConfig:
    """Configurable parameters for target association and track lifecycle."""

    filter_type: str = "alpha_beta"
    alpha_beta: AlphaBetaConfig = field(default_factory=AlphaBetaConfig)
    kalman: KalmanConfig = field(default_factory=KalmanConfig)
    max_association_distance_m: float = 4.0
    max_association_velocity_diff_mps: Optional[float] = 6.0
    max_association_angle_diff_deg: Optional[float] = 12.0
    min_hits_to_confirm: int = 2
    max_missed_frames: int = 5
    track_timeout_s: float = 1.5

    def validate(self) -> None:
        if self.filter_type not in {"alpha_beta", "kalman"}:
            raise ValueError(f"Unsupported filter_type: {self.filter_type}")
        self.alpha_beta.validate()
        self.kalman.validate()
        if self.max_association_distance_m <= 0.0:
            raise ValueError("max_association_distance_m must be > 0")
        if self.min_hits_to_confirm <= 0:
            raise ValueError("min_hits_to_confirm must be > 0")
        if self.max_missed_frames < 0:
            raise ValueError("max_missed_frames must be >= 0")
        if self.track_timeout_s <= 0.0:
            raise ValueError("track_timeout_s must be > 0")


@dataclass
class TrackedTarget:
    """Public snapshot of a tracked target at a given frame timestamp."""

    track_id: int
    status: TrackStatus
    distance_m: float
    closing_speed_mps: float
    range_rate_mps: float
    direction: MotionDirection
    angle_deg: Optional[float]
    signal_quality: Optional[float]
    hits: int
    missed_frames: int
    age_frames: int
    created_timestamp: float
    last_update_timestamp: float
    last_seen_timestamp: float
    is_estimated: bool
    measurement_stale: bool
    source_mode: SourceMode
    id_origin: str = "SOFTWARE_ASSIGNED_TRACK_ID"


@dataclass
class TrackingFrameResult:
    """Result of running TargetTracker.update() on a ProcessedFrame."""

    frame_id: int
    timestamp: float
    source_mode: SourceMode
    frame_valid: bool
    is_stale: bool
    fault_reason: Optional[str]
    tracks: list[TrackedTarget] = field(default_factory=list)
    created_track_ids: list[int] = field(default_factory=list)
    deleted_track_ids: list[int] = field(default_factory=list)


class _InternalTrack:
    """Internal mutable state for an active track."""

    def __init__(
        self,
        track_id: int,
        target: ProcessedTarget,
        timestamp_s: float,
        source_mode: SourceMode,
        config: TrackerConfig,
    ) -> None:
        self.track_id = track_id
        self.source_mode = source_mode
        if config.filter_type == "kalman":
            self.state_filter: Union[AlphaBetaFilter, ConstantVelocityKalmanFilter] = (
                ConstantVelocityKalmanFilter(config.kalman)
            )
        else:
            self.state_filter = AlphaBetaFilter(config.alpha_beta)

        self.state_filter.initialize(
            distance_m=target.distance_m,
            timestamp_s=timestamp_s,
            closing_speed_mps=target.closing_speed_mps,
            angle_deg=target.angle_deg,
        )
        self.hits = 1
        self.missed_frames = 0
        self.age_frames = 1
        self.created_timestamp = timestamp_s
        self.last_update_timestamp = timestamp_s
        self.last_seen_timestamp = timestamp_s
        self.last_signal_quality = target.signal_quality
        self.status = (
            TrackStatus.CONFIRMED
            if config.min_hits_to_confirm <= 1
            else TrackStatus.TENTATIVE
        )

    def to_public(self, is_estimated: bool, measurement_stale: bool) -> TrackedTarget:
        closing = self.state_filter.closing_speed_mps
        return TrackedTarget(
            track_id=self.track_id,
            status=self.status,
            distance_m=self.state_filter.distance_m,
            closing_speed_mps=closing,
            range_rate_mps=self.state_filter.range_rate_mps,
            direction=classify_motion_direction(closing),
            angle_deg=self.state_filter.angle_deg,
            signal_quality=self.last_signal_quality,
            hits=self.hits,
            missed_frames=self.missed_frames,
            age_frames=self.age_frames,
            created_timestamp=self.created_timestamp,
            last_update_timestamp=self.last_update_timestamp,
            last_seen_timestamp=self.last_seen_timestamp,
            is_estimated=is_estimated,
            measurement_stale=measurement_stale,
            source_mode=self.source_mode,
        )


class TargetTracker:
    """Gated multi-target tracker with creation, coasting, and timeout deletion."""

    def __init__(self, config: Optional[TrackerConfig] = None) -> None:
        self.config = config if config is not None else TrackerConfig()
        self.config.validate()
        self._tracks: dict[int, _InternalTrack] = {}
        self._next_track_id = 1

    def reset(self) -> None:
        """Clear all active tracks and reset track ID counter."""
        self._tracks.clear()
        self._next_track_id = 1

    @property
    def active_track_count(self) -> int:
        return len(self._tracks)

    def _compute_association_cost(
        self,
        track: _InternalTrack,
        target: ProcessedTarget,
        timestamp_s: float,
    ) -> Optional[float]:
        pred_dist, pred_rate = track.state_filter.predict(timestamp_s)
        dist_diff = abs(target.distance_m - pred_dist)
        if dist_diff > self.config.max_association_distance_m:
            return None

        cost = dist_diff / self.config.max_association_distance_m

        if (
            self.config.max_association_velocity_diff_mps is not None
            and target.closing_speed_mps is not None
        ):
            pred_closing = -pred_rate
            vel_diff = abs(target.closing_speed_mps - pred_closing)
            if vel_diff > self.config.max_association_velocity_diff_mps:
                return None
            cost += 0.3 * (vel_diff / self.config.max_association_velocity_diff_mps)

        if (
            self.config.max_association_angle_diff_deg is not None
            and target.angle_deg is not None
            and track.state_filter.angle_deg is not None
        ):
            ang_diff = abs(target.angle_deg - track.state_filter.angle_deg)
            if ang_diff > self.config.max_association_angle_diff_deg:
                return None
            cost += 0.2 * (ang_diff / self.config.max_association_angle_diff_deg)

        return cost

    def _associate(
        self,
        tracks: list[_InternalTrack],
        detections: list[ProcessedTarget],
        timestamp_s: float,
    ) -> tuple[list[tuple[int, int]], set[int], set[int]]:
        """Return 1-to-1 matched (track_idx, det_idx) pairs and unmatched indices."""
        if not tracks or not detections:
            return [], set(range(len(tracks))), set(range(len(detections)))

        candidates: list[tuple[float, int, int]] = []
        for t_idx, trk in enumerate(tracks):
            for d_idx, det in enumerate(detections):
                cost = self._compute_association_cost(trk, det, timestamp_s)
                if cost is not None and math.isfinite(cost):
                    candidates.append((cost, t_idx, d_idx))

        # Global-nearest-neighbor sorted assignment guarantees deterministic 1-to-1 matching.
        candidates.sort(key=lambda item: item[0])
        matched_tracks: set[int] = set()
        matched_dets: set[int] = set()
        matches: list[tuple[int, int]] = []

        for _, t_idx, d_idx in candidates:
            if t_idx in matched_tracks or d_idx in matched_dets:
                continue
            matched_tracks.add(t_idx)
            matched_dets.add(d_idx)
            matches.append((t_idx, d_idx))

        unmatched_tracks = set(range(len(tracks))) - matched_tracks
        unmatched_dets = set(range(len(detections))) - matched_dets
        return matches, unmatched_tracks, unmatched_dets

    def update(self, frame: ProcessedFrame) -> TrackingFrameResult:
        """Associate detections, update filters, coast missing tracks, and prune expired."""
        ts = frame.timestamp
        created_ids: list[int] = []
        deleted_ids: list[int] = []
        tracks_list = list(self._tracks.values())

        # Invalid or stale frames must never create or update tracks with bad detections;
        # existing tracks coast with stale marker.
        if not frame.is_valid:
            public_tracks: list[TrackedTarget] = []
            for trk in tracks_list:
                trk.age_frames += 1
                trk.missed_frames += 1
                trk.state_filter.predict_only(ts)
                if trk.status == TrackStatus.CONFIRMED:
                    trk.status = TrackStatus.COASTING
                trk.last_update_timestamp = ts

                time_since_seen = ts - trk.last_seen_timestamp
                if (
                    trk.missed_frames > self.config.max_missed_frames
                    or time_since_seen > self.config.track_timeout_s
                ):
                    deleted_ids.append(trk.track_id)
                    del self._tracks[trk.track_id]
                    logger.info("Deleted track_id=%d during invalid/stale frame", trk.track_id)
                else:
                    public_tracks.append(
                        trk.to_public(is_estimated=True, measurement_stale=True)
                    )

            return TrackingFrameResult(
                frame_id=frame.frame_id,
                timestamp=ts,
                source_mode=frame.source_mode,
                frame_valid=False,
                is_stale=frame.is_stale,
                fault_reason=frame.fault_reason,
                tracks=public_tracks,
                created_track_ids=created_ids,
                deleted_track_ids=deleted_ids,
            )

        matches, unmatched_track_idxs, unmatched_det_idxs = self._associate(
            tracks_list, frame.targets, ts
        )
        estimated_flags: dict[int, bool] = {}

        # Update matched tracks
        for t_idx, d_idx in matches:
            trk = tracks_list[t_idx]
            det = frame.targets[d_idx]
            trk.state_filter.update(
                measured_distance_m=det.distance_m,
                timestamp_s=ts,
                measured_closing_speed_mps=det.closing_speed_mps,
                measured_angle_deg=det.angle_deg,
            )
            trk.hits += 1
            trk.missed_frames = 0
            trk.age_frames += 1
            trk.last_update_timestamp = ts
            trk.last_seen_timestamp = ts
            trk.last_signal_quality = det.signal_quality
            if trk.hits >= self.config.min_hits_to_confirm:
                trk.status = TrackStatus.CONFIRMED
            estimated_flags[trk.track_id] = False

        # Coast or delete unmatched tracks
        for t_idx in unmatched_track_idxs:
            trk = tracks_list[t_idx]
            trk.age_frames += 1
            trk.missed_frames += 1
            trk.state_filter.predict_only(ts)
            trk.last_update_timestamp = ts
            if trk.status == TrackStatus.CONFIRMED:
                trk.status = TrackStatus.COASTING

            time_since_seen = ts - trk.last_seen_timestamp
            if (
                trk.missed_frames > self.config.max_missed_frames
                or time_since_seen > self.config.track_timeout_s
            ):
                deleted_ids.append(trk.track_id)
                del self._tracks[trk.track_id]
                logger.info(
                    "Deleted track_id=%d (missed=%d, age_since_seen=%.2fs)",
                    trk.track_id,
                    trk.missed_frames,
                    time_since_seen,
                )
            else:
                estimated_flags[trk.track_id] = True

        # Create new tracks for unmatched detections
        for d_idx in sorted(unmatched_det_idxs):
            det = frame.targets[d_idx]
            new_id = self._next_track_id
            self._next_track_id += 1
            trk = _InternalTrack(
                track_id=new_id,
                target=det,
                timestamp_s=ts,
                source_mode=frame.source_mode,
                config=self.config,
            )
            self._tracks[new_id] = trk
            created_ids.append(new_id)
            estimated_flags[new_id] = False
            logger.info(
                "Created software track_id=%d at d=%.2fm",
                new_id,
                det.distance_m,
            )

        public_tracks = [
            trk.to_public(
                is_estimated=estimated_flags.get(trk.track_id, False),
                measurement_stale=False,
            )
            for trk in self._tracks.values()
        ]
        public_tracks.sort(key=lambda t: t.track_id)

        return TrackingFrameResult(
            frame_id=frame.frame_id,
            timestamp=ts,
            source_mode=frame.source_mode,
            frame_valid=True,
            is_stale=frame.is_stale,
            fault_reason=frame.fault_reason,
            tracks=public_tracks,
            created_track_ids=created_ids,
            deleted_track_ids=deleted_ids,
        )
