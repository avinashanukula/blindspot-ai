"""Tests for dashboard visualizations, target/warning formatters, and CSV/JSON exports (Phase 7)."""

from __future__ import annotations

import json
from pathlib import Path
import sys

PROJECT_ROOT = Path(__file__).resolve().parent.parent
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from dashboard.app import run_simulation_batch  # noqa: E402
from dashboard.performance_display import (  # noqa: E402
    build_inline_simulation_preview_metrics,
    export_records_to_csv_bytes,
    export_records_to_json_bytes,
)
from dashboard.radar_visualization import (  # noqa: E402
    build_error_distribution_chart,
    build_time_series_charts,
    build_top_view_figure,
)
from dashboard.target_display import format_target_rows  # noqa: E402
from dashboard.warning_display import (  # noqa: E402
    build_system_status_summary,
    format_warning_events,
    summarize_warning_banner,
)


def test_dashboard_end_to_end_simulation_batch_and_charts() -> None:
    bundle = run_simulation_batch(
        scenario="entering_blindspot",
        seed=42,
        num_steps=35,
        angle_supported=True,
    )
    assert len(bundle["history_rows"]) == 35
    assert bundle["latest_bs"] is not None
    assert bundle["latest_risk"] is not None
    assert bundle["latest_warning"] is not None

    top_fig = build_top_view_figure(bundle["zone_config"], bundle["latest_bs"])
    assert len(top_fig.data) >= 2

    charts = build_time_series_charts(bundle["history_rows"], velocity_unit="km/h")
    assert set(charts.keys()) == {"distance", "velocity", "counts_events", "risk"}

    rows = format_target_rows(
        bundle["latest_tracking"],
        bundle["latest_bs"],
        bundle["latest_risk"],
        velocity_unit="m/s",
    )
    assert len(rows) >= 1
    assert rows[0]["Source Mode"] == "SIMULATED"

    status = build_system_status_summary(bundle["health"], bundle["rate_hz"])
    assert status["source_mode"] == "SIMULATED"
    assert "SIMULATED" in status["mode_banner"]

    sev, banner = summarize_warning_banner(bundle["latest_warning"])
    assert sev in {"success", "warning", "error"}
    assert isinstance(banner, str)

    events = format_warning_events(bundle["warning_events"])
    assert isinstance(events, list)


def test_dashboard_range_only_schematic_and_exports() -> None:
    bundle = run_simulation_batch(
        scenario="single_approaching",
        seed=7,
        num_steps=15,
        angle_supported=False,
    )
    top_fig = build_top_view_figure(bundle["zone_config"], bundle["latest_bs"])
    assert any("Range-Only Arc" in (trace.name or "") for trace in top_fig.data)

    preview = build_inline_simulation_preview_metrics(bundle["history_rows"])
    assert preview["sample_count"] == 15
    assert preview["range_mae_m"] is not None

    err_fig = build_error_distribution_chart(preview["range_errors_m"])
    assert len(err_fig.data) == 1

    csv_bytes = export_records_to_csv_bytes(bundle["history_rows"])
    assert b"frame_id,timestamp,source_mode" in csv_bytes

    json_bytes = export_records_to_json_bytes(
        bundle["history_rows"],
        metadata={"source_mode": "SIMULATED"},
    )
    parsed = json.loads(json_bytes.decode("utf-8"))
    assert parsed["metadata"]["source_mode"] == "SIMULATED"
    assert len(parsed["records"]) == 15

