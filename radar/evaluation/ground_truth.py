"""Independent ground-truth representation and dataset split management."""

from __future__ import annotations

from dataclasses import dataclass, field
import json
from pathlib import Path
from typing import Any, Optional

import pandas as pd

from radar.radar_models import GroundTruthTarget, MotionDirection, RadarFrame


@dataclass
class GroundTruthFrame:
    """Ground-truth target states for a single timestamp / evaluation frame."""

    frame_id: int
    timestamp: float
    targets: list[GroundTruthTarget] = field(default_factory=list)
    is_negative_evaluation_unit: bool = False


@dataclass
class GroundTruthDataset:
    """Independently labeled ground-truth dataset with explicit split enforcement."""

    name: str
    dataset_split: str  # "TUNING" or "EVALUATION"
    frames: list[GroundTruthFrame]
    source_description: str = "SIMULATED_GROUND_TRUTH"

    def __post_init__(self) -> None:
        self.dataset_split = self.dataset_split.upper()
        if self.dataset_split not in {"TUNING", "EVALUATION"}:
            raise ValueError("dataset_split must be 'TUNING' or 'EVALUATION'")

    @classmethod
    def from_radar_frames(
        cls,
        name: str,
        dataset_split: str,
        frames: list[RadarFrame],
        mark_empty_as_negative_unit: bool = False,
    ) -> "GroundTruthDataset":
        """Extract ground truth cleanly from simulated RadarFrame records."""
        gt_frames: list[GroundTruthFrame] = []
        for frame in frames:
            targets = list(frame.simulated_ground_truth or [])
            is_neg = mark_empty_as_negative_unit and len(targets) == 0
            gt_frames.append(
                GroundTruthFrame(
                    frame_id=frame.frame_id,
                    timestamp=frame.timestamp,
                    targets=targets,
                    is_negative_evaluation_unit=is_neg,
                )
            )
        return cls(
            name=name,
            dataset_split=dataset_split,
            frames=gt_frames,
            source_description="SIMULATED_GROUND_TRUTH",
        )

    @classmethod
    def from_json_file(cls, path: str | Path) -> "GroundTruthDataset":
        """Load independently labeled ground truth from a JSON file."""
        p = Path(path)
        raw: dict[str, Any] = json.loads(p.read_text(encoding="utf-8"))
        gt_frames: list[GroundTruthFrame] = []
        for f_item in raw.get("frames", []):
            targets = [
                GroundTruthTarget(
                    true_target_id=int(t["true_target_id"]),
                    timestamp=float(t["timestamp"]),
                    distance_m=float(t["distance_m"]),
                    radial_velocity_mps=float(t["radial_velocity_mps"]),
                    direction=MotionDirection(str(t["direction"])),
                    angle_deg=float(t["angle_deg"]) if t.get("angle_deg") is not None else None,
                    in_blindspot_zone=t.get("in_blindspot_zone"),
                    label=str(t.get("label", "INDEPENDENT_GROUND_TRUTH")),
                )
                for t in f_item.get("targets", [])
            ]
            gt_frames.append(
                GroundTruthFrame(
                    frame_id=int(f_item["frame_id"]),
                    timestamp=float(f_item["timestamp"]),
                    targets=targets,
                    is_negative_evaluation_unit=bool(
                        f_item.get("is_negative_evaluation_unit", False)
                    ),
                )
            )
        return cls(
            name=str(raw["name"]),
            dataset_split=str(raw.get("dataset_split", "EVALUATION")),
            frames=gt_frames,
            source_description=str(raw.get("source_description", "INDEPENDENT_FILE")),
        )

    @classmethod
    def from_csv_file(
        cls,
        path: str | Path,
        name: str,
        dataset_split: str = "EVALUATION",
    ) -> "GroundTruthDataset":
        """Load tabular ground-truth observations from a CSV file."""
        df = pd.read_csv(path)
        grouped: dict[int, GroundTruthFrame] = {}
        for _, row in df.iterrows():
            fid = int(row["frame_id"])
            ts = float(row["timestamp"])
            if fid not in grouped:
                grouped[fid] = GroundTruthFrame(
                    frame_id=fid,
                    timestamp=ts,
                    targets=[],
                    is_negative_evaluation_unit=bool(row.get("is_negative_evaluation_unit", False)),
                )
            if pd.notna(row.get("true_target_id")) and pd.notna(row.get("distance_m")):
                vel = float(row["radial_velocity_mps"])
                direction = (
                    MotionDirection(str(row["direction"]))
                    if pd.notna(row.get("direction"))
                    else (
                        MotionDirection.APPROACHING
                        if vel > 0.15
                        else MotionDirection.RECEDING if vel < -0.15 else MotionDirection.STATIONARY
                    )
                )
                grouped[fid].targets.append(
                    GroundTruthTarget(
                        true_target_id=int(row["true_target_id"]),
                        timestamp=ts,
                        distance_m=float(row["distance_m"]),
                        radial_velocity_mps=vel,
                        direction=direction,
                        angle_deg=float(row["angle_deg"]) if pd.notna(row.get("angle_deg")) else None,
                        in_blindspot_zone=(
                            bool(row["in_blindspot_zone"])
                            if pd.notna(row.get("in_blindspot_zone"))
                            else None
                        ),
                        label="INDEPENDENT_GROUND_TRUTH",
                    )
                )
        frames = [grouped[k] for k in sorted(grouped.keys())]
        return cls(
            name=name,
            dataset_split=dataset_split,
            frames=frames,
            source_description=f"CSV:{Path(path).name}",
        )

