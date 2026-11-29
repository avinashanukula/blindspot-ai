"""CSV, JSON, and Markdown evaluation report serialization."""

from __future__ import annotations

from dataclasses import asdict, dataclass
import json
from pathlib import Path
from typing import Any, Optional, Sequence

import pandas as pd


@dataclass
class ScenarioEvaluationSummary:
    """Complete benchmark result record for one scenario run (Section 14)."""

    scenario_name: str
    timestamp_utc: str
    mode: str
    dataset_split: str
    random_seed: int
    ground_truth_targets: int
    detections: int
    tp: int
    fp: int
    fn: int
    tn: Optional[int]
    negative_units_evaluated: int
    precision: Optional[float]
    recall: Optional[float]
    f1_score: Optional[float]
    detection_probability: Optional[float]
    accuracy: Optional[float]
    pd_ci_95_low: Optional[float]
    pd_ci_95_high: Optional[float]
    precision_ci_95_low: Optional[float]
    precision_ci_95_high: Optional[float]
    range_mae_m: Optional[float]
    range_rmse_m: Optional[float]
    range_bias_m: Optional[float]
    velocity_mae_mps: Optional[float]
    velocity_rmse_mps: Optional[float]
    velocity_bias_mps: Optional[float]
    angle_mae_deg: Optional[float]
    false_warning_events: int
    false_alarm_rate_per_hour: Optional[float]
    test_duration_s: float
    mean_latency_ms: Optional[float]
    targets_met: Optional[bool]
    notes: str = "SIMULATED benchmark result — NOT physical HLK-LD2451 hardware performance"


def save_evaluation_reports(
    summaries: Sequence[ScenarioEvaluationSummary],
    output_dir: Optional[str | Path] = None,
    prefix: str = "benchmark_report",
    metadata: Optional[dict[str, Any]] = None,
) -> dict[str, Path]:
    """Save benchmark summaries as timestamped CSV and JSON files."""
    out_dir = (
        Path(output_dir)
        if output_dir is not None
        else Path(__file__).resolve().parent.parent / "data" / "evaluation_results"
    )
    out_dir.mkdir(parents=True, exist_ok=True)

    ts_tag = summaries[0].timestamp_utc.replace(":", "").replace("-", "") if summaries else "empty"
    csv_path = out_dir / f"{prefix}_{ts_tag}.csv"
    json_path = out_dir / f"{prefix}_{ts_tag}.json"

    rows = [asdict(s) for s in summaries]
    pd.DataFrame(rows).to_csv(csv_path, index=False)

    payload = {
        "metadata": metadata or {
            "disclaimer": (
                "Prototype benchmark outputs generated under SIMULATION mode unless "
                "explicitly tagged HARDWARE. Prototype targets are not regulatory limits."
            )
        },
        "scenarios": rows,
    }
    json_path.write_text(json.dumps(payload, indent=2), encoding="utf-8")
    return {"csv": csv_path, "json": json_path}

