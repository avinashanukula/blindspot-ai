"""Evaluation metric formatting and CSV/JSON data export helpers."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any, Optional

import pandas as pd


def load_latest_evaluation_summary(
    results_dir: Optional[str | Path] = None,
) -> Optional[dict[str, Any]]:
    """Load the newest JSON evaluation report from data/evaluation_results if present."""
    directory = (
        Path(results_dir)
        if results_dir is not None
        else Path(__file__).resolve().parent.parent / "data" / "evaluation_results"
    )
    if not directory.exists():
        return None
    json_files = sorted(directory.glob("*.json"), key=lambda p: p.stat().st_mtime, reverse=True)
    if not json_files:
        return None
    try:
        return json.loads(json_files[0].read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError):
        return None


def build_inline_simulation_preview_metrics(
    history_rows: list[dict[str, Any]],
) -> dict[str, Any]:
    """Compute lightweight inline error summary from SIMULATED ground-truth residuals.

    Note: Formal classification metrics (TP/FP/FN, Wilson CIs, FAR/hr, latency)
    are produced by Phase 8 evaluation modules and saved to data/evaluation_results/.
    """
    range_errors = [
        float(r["inline_range_error_m"])
        for r in history_rows
        if r.get("inline_range_error_m") is not None
    ]
    vel_errors = [
        float(r["inline_velocity_error_mps"])
        for r in history_rows
        if r.get("inline_velocity_error_mps") is not None
    ]

    def _mae_rmse(vals: list[float]) -> tuple[Optional[float], Optional[float]]:
        if not vals:
            return None, None
        mae = sum(abs(v) for v in vals) / len(vals)
        rmse = (sum(v * v for v in vals) / len(vals)) ** 0.5
        return mae, rmse

    r_mae, r_rmse = _mae_rmse(range_errors)
    v_mae, v_rmse = _mae_rmse(vel_errors)

    return {
        "sample_count": len(range_errors),
        "range_mae_m": r_mae,
        "range_rmse_m": r_rmse,
        "velocity_mae_mps": v_mae,
        "velocity_rmse_mps": v_rmse,
        "range_errors_m": range_errors,
    }


def export_records_to_csv_bytes(records: list[dict[str, Any]]) -> bytes:
    """Serialize run history records to UTF-8 CSV bytes."""
    df = pd.DataFrame(records)
    return df.to_csv(index=False).encode("utf-8")


def export_records_to_json_bytes(
    records: list[dict[str, Any]],
    metadata: Optional[dict[str, Any]] = None,
) -> bytes:
    """Serialize run history and metadata to formatted UTF-8 JSON bytes."""
    payload = {
        "metadata": metadata or {},
        "records": records,
    }
    return json.dumps(payload, indent=2).encode("utf-8")

