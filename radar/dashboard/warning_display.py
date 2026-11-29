"""System status, risk badge, and warning event display helpers."""

from __future__ import annotations

from typing import Any

from blindspot.safety_rules import RiskLevel
from blindspot.warning_engine import WarningDecision, WarningEvent
from radar.radar_models import SensorHealth, SourceMode


RISK_BADGE_STYLES: dict[RiskLevel, tuple[str, str]] = {
    RiskLevel.SAFE: ("#1b5e20", "#e8f5e9"),
    RiskLevel.LOW: ("#01579b", "#e1f5fe"),
    RiskLevel.MEDIUM: ("#f57f17", "#fffde7"),
    RiskLevel.HIGH: ("#e65100", "#fff3e0"),
    RiskLevel.CRITICAL: ("#b71c1c", "#ffebee"),
    RiskLevel.UNCERTAIN: ("#4a148c", "#f3e5f5"),
}


def build_system_status_summary(
    health: SensorHealth,
    configured_rate_hz: float,
    latest_fault: str | None = None,
) -> dict[str, Any]:
    """Assemble system status metrics for dashboard header cards."""
    if health.source_mode == SourceMode.SIMULATED:
        mode_banner = "SIMULATION MODE — Outputs are SIMULATED, not physical hardware"
    else:
        mode_banner = "HARDWARE MODE (HLK-LD2451) — Hardware-unverified until physical bench test"

    return {
        "connected": "CONNECTED" if health.connected else "DISCONNECTED",
        "source_mode": health.source_mode.value,
        "mode_banner": mode_banner,
        "freshness": "STALE" if health.is_stale else "FRESH",
        "measurement_age_s": (
            round(health.measurement_age_s, 3)
            if health.measurement_age_s is not None
            else None
        ),
        "update_frequency_hz": round(configured_rate_hz, 1),
        "fault_status": latest_fault or health.fault_message or "NOMINAL",
    }


def format_warning_events(events: list[WarningEvent]) -> list[dict[str, Any]]:
    """Convert WarningEvent history into tabular display records."""
    return [
        {
            "Time (s)": round(ev.timestamp, 2),
            "Action": ev.event_action,
            "Warning Type": ev.warning_type.value,
            "Source": ev.source_mode.value,
            "Details": ev.message,
        }
        for ev in events
    ]


def summarize_warning_banner(decision: WarningDecision) -> tuple[str, str]:
    """Return (severity_tag, human_readable_banner_text) for current WarningDecision."""
    if decision.emergency_active:
        return "error", f"EMERGENCY WARNING: {decision.message} (Buzzer: {decision.buzzer_pattern.value})"
    if decision.sensor_fault_warning:
        return "error", f"SENSOR FAULT: {decision.message}"
    if decision.stale_data_warning:
        return "warning", f"STALE SENSOR DATA: {decision.message}"
    if decision.warning_active:
        return "warning", f"{decision.warning_type.value}: {decision.message} (Buzzer: {decision.buzzer_pattern.value})"
    return "success", f"CLEAR ({decision.risk_level.name}): {decision.message}"

