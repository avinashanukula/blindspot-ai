"""Streamlit dashboard for BLINDSPOT AI — Standalone mmWave Radar Subsystem."""

from __future__ import annotations

from pathlib import Path
import sys
from typing import Any

import pandas as pd
import streamlit as st

PROJECT_ROOT = Path(__file__).resolve().parent.parent
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from blindspot.risk_assessment import RiskAssessmentEngine  # noqa: E402
from blindspot.safety_rules import RiskRuleConfig, WarningRuleConfig  # noqa: E402
from blindspot.warning_engine import SimulatedBuzzer, WarningEngine  # noqa: E402
from blindspot.zone_configuration import load_zone_config  # noqa: E402
from blindspot.zone_detection import ZoneOccupancyEngine  # noqa: E402
from dashboard.performance_display import (  # noqa: E402
    build_inline_simulation_preview_metrics,
    export_records_to_csv_bytes,
    export_records_to_json_bytes,
    load_latest_evaluation_summary,
)
from dashboard.radar_visualization import (  # noqa: E402
    build_error_distribution_chart,
    build_time_series_charts,
    build_top_view_figure,
)
from dashboard.target_display import format_target_rows  # noqa: E402
from dashboard.warning_display import (  # noqa: E402
    RISK_BADGE_STYLES,
    build_system_status_summary,
    format_warning_events,
    summarize_warning_banner,
)
from processing.target_processing import TargetProcessor  # noqa: E402
from radar.radar_config import SerialConfig, SimulationConfig, load_settings  # noqa: E402
from radar.radar_interface import RadarConnectionError  # noqa: E402
from radar.radar_models import SourceMode  # noqa: E402
from radar.radar_serial import HLKLD2451SerialDriver  # noqa: E402
from radar.radar_simulator import RadarSimulator, list_scenarios  # noqa: E402
from radar.radar_tracker import TargetTracker, TrackerConfig  # noqa: E402


def run_simulation_batch(
    scenario: str,
    seed: int,
    num_steps: int,
    angle_supported: bool = True,
    filter_type: str = "alpha_beta",
) -> dict[str, Any]:
    """Execute the full Phase 2-6 pipeline over a repeatable simulation batch."""
    sys_cfg = load_settings()
    zone_cfg = load_zone_config()
    zone_cfg.sensor_mount.angle_supported = angle_supported

    sim_cfg = SimulationConfig(
        update_rate_hz=sys_cfg.simulation.update_rate_hz,
        default_scenario=scenario,
        random_seed=seed,
        distance_noise_std_m=sys_cfg.simulation.distance_noise_std_m,
        velocity_noise_std_mps=sys_cfg.simulation.velocity_noise_std_mps,
        angle_noise_std_deg=sys_cfg.simulation.angle_noise_std_deg,
        emit_angle=angle_supported,
    )
    sim = RadarSimulator(config=sim_cfg, scenario=scenario, seed=seed)
    processor = TargetProcessor()
    tracker = TargetTracker(TrackerConfig(filter_type=filter_type))
    zone_engine = ZoneOccupancyEngine(zone_cfg)
    risk_engine = RiskAssessmentEngine(RiskRuleConfig())
    buzzer = SimulatedBuzzer()
    warning_engine = WarningEngine(WarningRuleConfig(), buzzer=buzzer)

    frames = sim.run_steps(num_steps)
    history_rows: list[dict[str, Any]] = []

    latest_tracking = None
    latest_bs = None
    latest_risk = None
    latest_warning = None

    for frame in frames:
        proc = processor.process_frame(frame)
        trk = tracker.update(proc)
        bs = zone_engine.evaluate(trk)
        risk = risk_engine.evaluate(bs, trk)
        warn = warning_engine.update(risk)

        latest_tracking = trk
        latest_bs = bs
        latest_risk = risk
        latest_warning = warn

        # Inline nearest-target residual preview when SIMULATED ground truth exists
        inline_range_err = None
        inline_vel_err = None
        if frame.simulated_ground_truth and trk.tracks:
            gt_nearest = min(frame.simulated_ground_truth, key=lambda g: g.distance_m)
            trk_nearest = min(trk.tracks, key=lambda t: t.distance_m)
            inline_range_err = trk_nearest.distance_m - gt_nearest.distance_m
            inline_vel_err = trk_nearest.closing_speed_mps - gt_nearest.radial_velocity_mps

        history_rows.append(
            {
                "frame_id": frame.frame_id,
                "timestamp": round(frame.timestamp, 3),
                "source_mode": frame.source_mode.value,
                "frame_status": frame.status.value,
                "target_count": len(trk.tracks),
                "nearest_distance_m": (
                    min(t.distance_m for t in trk.tracks) if trk.tracks else None
                ),
                "max_closing_speed_mps": (
                    max(t.closing_speed_mps for t in trk.tracks) if trk.tracks else None
                ),
                "any_zone_occupied": bs.any_zone_occupied,
                "risk_level": risk.overall_risk.name,
                "risk_numeric": int(risk.overall_risk),
                "warning_active": warn.warning_active,
                "warning_type": warn.warning_type.value,
                "inline_range_error_m": inline_range_err,
                "inline_velocity_error_mps": inline_vel_err,
            }
        )

    health = sim.get_health()
    sim.disconnect()

    return {
        "zone_config": zone_cfg,
        "health": health,
        "rate_hz": sim.config.update_rate_hz,
        "latest_tracking": latest_tracking,
        "latest_bs": latest_bs,
        "latest_risk": latest_risk,
        "latest_warning": latest_warning,
        "warning_events": warning_engine.event_log,
        "history_rows": history_rows,
    }


def main() -> None:
    """Render the Streamlit BLINDSPOT AI dashboard."""
    st.set_page_config(
        page_title="BLINDSPOT AI — mmWave Radar Subsystem",
        layout="wide",
    )
    st.title("BLINDSPOT AI — Standalone mmWave Radar Blind-Spot Subsystem")
    st.caption(
        "Sensor: Hi-Link HLK-LD2451 (24 GHz FMCW) | Heavy-Vehicle Prototype | "
        "No camera, YOLO, or vehicle actuation"
    )

    with st.sidebar:
        st.header("Radar Source & Controls")
        mode_choice = st.radio(
            "Operating Mode",
            [SourceMode.SIMULATED.value, SourceMode.HARDWARE.value],
            index=0,
        )
        velocity_unit = st.selectbox("Display Velocity Unit", ["m/s", "km/h"], index=0)
        angle_supported = st.checkbox(
            "Use Azimuth Angle (2D Vehicle Transform)",
            value=True,
            help="Uncheck to inspect range-only observability restrictions.",
        )
        filter_type = st.selectbox("Target Filter", ["alpha_beta", "kalman"], index=0)

        if mode_choice == SourceMode.SIMULATED.value:
            scenarios = list_scenarios()
            scenario_name = st.selectbox(
                "Simulation Scenario",
                list(scenarios.keys()),
                index=list(scenarios.keys()).index("entering_blindspot"),
            )
            st.caption(scenarios[scenario_name])
            seed = int(st.number_input("Random Seed", min_value=0, max_value=99999, value=42))
            num_steps = int(st.slider("Simulation Steps (10 Hz)", 10, 120, 45))
        else:
            serial_port = st.text_input("UART Port", value="COM3")
            baudrate = int(st.number_input("Baud Rate", value=115200, step=9600))

    if mode_choice == SourceMode.HARDWARE.value:
        st.warning(
            "HARDWARE MODE (HLK-LD2451): UART protocol integration is HARDWARE-UNVERIFIED "
            "until tested against a connected physical sensor."
        )
        serial_cfg = SerialConfig(port=serial_port, baudrate=baudrate)
        driver = HLKLD2451SerialDriver(serial_config=serial_cfg)
        try:
            driver.connect()
            frame = driver.read_frame()
            driver.disconnect()
            st.info(f"Received hardware frame: status={frame.status.value}, targets={len(frame.targets)}")
        except RadarConnectionError as exc:
            st.error(f"Hardware connection unavailable: {exc}")
        return

    # Mode A: SIMULATED execution
    bundle = run_simulation_batch(
        scenario=scenario_name,
        seed=seed,
        num_steps=num_steps,
        angle_supported=angle_supported,
        filter_type=filter_type,
    )

    health = bundle["health"]
    latest_risk = bundle["latest_risk"]
    latest_warning = bundle["latest_warning"]
    latest_bs = bundle["latest_bs"]
    latest_tracking = bundle["latest_tracking"]
    zone_cfg = bundle["zone_config"]
    history_rows = bundle["history_rows"]

    status_summary = build_system_status_summary(
        health=health,
        configured_rate_hz=bundle["rate_hz"],
        latest_fault=latest_risk.fault_reason if latest_risk is not None else None,
    )

    st.info(status_summary["mode_banner"])

    # System Status Row
    c1, c2, c3, c4, c5 = st.columns(5)
    c1.metric("Connection", status_summary["connected"])
    c2.metric("Mode", status_summary["source_mode"])
    c3.metric("Data Freshness", status_summary["freshness"])
    c4.metric("Update Rate", f"{status_summary['update_frequency_hz']} Hz")
    c5.metric("Fault Status", status_summary["fault_status"][:28])

    # Warning & Risk Banner
    if latest_warning is not None and latest_risk is not None:
        severity, banner_text = summarize_warning_banner(latest_warning)
        fg, bg = RISK_BADGE_STYLES[latest_risk.overall_risk]
        st.markdown(
            f"<div style='padding:10px 14px;border-radius:6px;background:{bg};"
            f"color:{fg};font-weight:700;margin-bottom:8px;'>"
            f"RISK LEVEL: {latest_risk.overall_risk.name} | "
            f"Reliability: {latest_risk.reliability_state.value}</div>",
            unsafe_allow_html=True,
        )
        getattr(st, severity)(banner_text)

    # Schematic + Target Table
    col_left, col_right = st.columns([1.25, 1.0])
    with col_left:
        st.plotly_chart(
            build_top_view_figure(zone_cfg, latest_bs),
            width="stretch",
        )
        if latest_bs is not None and latest_bs.unavailable_zones:
            with st.expander("Sensor Observability Limitations (Unavailable Zones)", expanded=True):
                for uz in latest_bs.unavailable_zones:
                    st.write(f"- **{uz.zone_id}** (`UNAVAILABLE`): {uz.reason}")

    with col_right:
        st.subheader(f"Active Targets ({len(latest_tracking.tracks) if latest_tracking else 0})")
        if latest_tracking is not None and latest_bs is not None and latest_risk is not None:
            target_rows = format_target_rows(
                latest_tracking, latest_bs, latest_risk, velocity_unit=velocity_unit
            )
            if target_rows:
                st.dataframe(pd.DataFrame(target_rows), width="stretch")
            else:
                st.write("No active tracked targets in current frame.")

        st.subheader("Warning Event Log")
        warn_rows = format_warning_events(bundle["warning_events"])
        if warn_rows:
            st.dataframe(pd.DataFrame(warn_rows), width="stretch", height=210)
        else:
            st.write("No warning state transitions logged in this run.")

    # Time-Series Charts
    st.subheader("Telemetry & Risk Time Series")
    charts = build_time_series_charts(history_rows, velocity_unit=velocity_unit)
    ch1, ch2 = st.columns(2)
    ch1.plotly_chart(charts["distance"], width="stretch")
    ch2.plotly_chart(charts["velocity"], width="stretch")
    ch3, ch4 = st.columns(2)
    ch3.plotly_chart(charts["counts_events"], width="stretch")
    ch4.plotly_chart(charts["risk"], width="stretch")

    # Evaluation & Export Section
    st.subheader("Performance Evaluation & Data Export")
    saved_eval = load_latest_evaluation_summary()
    inline_preview = build_inline_simulation_preview_metrics(history_rows)

    if saved_eval is not None and "scenarios" in saved_eval:
        st.caption(
            "Loaded latest formal evaluation benchmark from data/evaluation_results/ "
            "(SIMULATED unless explicitly tagged HARDWARE)."
        )
        eval_df = pd.DataFrame(saved_eval["scenarios"])
        matching_rows = eval_df[eval_df["scenario_name"] == scenario_name]
        focus_row = matching_rows.iloc[0] if not matching_rows.empty else eval_df.iloc[0]
        e1, e2, e3, e4, e5, e6 = st.columns(6)
        e1.metric(
            "Pd / Recall",
            f"{focus_row['detection_probability']:.3f}"
            if pd.notna(focus_row["detection_probability"])
            else "N/A",
        )
        e2.metric(
            "Precision",
            f"{focus_row['precision']:.3f}" if pd.notna(focus_row["precision"]) else "N/A",
        )
        e3.metric(
            "F1 Score",
            f"{focus_row['f1_score']:.3f}" if pd.notna(focus_row["f1_score"]) else "N/A",
        )
        e4.metric(
            "Accuracy",
            f"{focus_row['accuracy']:.3f}" if pd.notna(focus_row["accuracy"]) else "N/A",
        )
        e5.metric(
            "Latency (ms)",
            f"{focus_row['mean_latency_ms']:.1f}"
            if pd.notna(focus_row["mean_latency_ms"])
            else "N/A",
        )
        e6.metric(
            "FAR (/hr)",
            f"{focus_row['false_alarm_rate_per_hour']:.1f}"
            if pd.notna(focus_row["false_alarm_rate_per_hour"])
            else "N/A",
        )
        r1, r2, r3, r4 = st.columns(4)
        r1.metric(
            "Range MAE (m)",
            f"{focus_row['range_mae_m']:.3f}" if pd.notna(focus_row["range_mae_m"]) else "N/A",
        )
        r2.metric(
            "Range RMSE (m)",
            f"{focus_row['range_rmse_m']:.3f}" if pd.notna(focus_row["range_rmse_m"]) else "N/A",
        )
        r3.metric(
            "Vel MAE (m/s)",
            f"{focus_row['velocity_mae_mps']:.3f}"
            if pd.notna(focus_row["velocity_mae_mps"])
            else "N/A",
        )
        r4.metric(
            "Vel RMSE (m/s)",
            f"{focus_row['velocity_rmse_mps']:.3f}"
            if pd.notna(focus_row["velocity_rmse_mps"])
            else "N/A",
        )
        st.dataframe(eval_df, width="stretch")
    else:
        st.caption(
            "No saved Phase 8 benchmark report found in data/evaluation_results/. "
            "Showing inline SIMULATED residual preview below:"
        )
        m1, m2, m3, m4 = st.columns(4)
        m1.metric("Samples", inline_preview["sample_count"])
        m2.metric(
            "Range MAE (m)",
            f"{inline_preview['range_mae_m']:.3f}" if inline_preview["range_mae_m"] is not None else "N/A",
        )
        m3.metric(
            "Range RMSE (m)",
            f"{inline_preview['range_rmse_m']:.3f}" if inline_preview["range_rmse_m"] is not None else "N/A",
        )
        m4.metric(
            "Velocity MAE (m/s)",
            f"{inline_preview['velocity_mae_mps']:.3f}" if inline_preview["velocity_mae_mps"] is not None else "N/A",
        )

    st.plotly_chart(
        build_error_distribution_chart(inline_preview["range_errors_m"]),
        width="stretch",
    )

    exp1, exp2 = st.columns(2)
    exp1.download_button(
        label="Export Run Telemetry (CSV)",
        data=export_records_to_csv_bytes(history_rows),
        file_name=f"blindspot_sim_{scenario_name}_seed{seed}.csv",
        mime="text/csv",
    )
    exp2.download_button(
        label="Export Run Telemetry (JSON)",
        data=export_records_to_json_bytes(
            history_rows,
            metadata={"source_mode": "SIMULATED", "scenario": scenario_name, "seed": seed},
        ),
        file_name=f"blindspot_sim_{scenario_name}_seed{seed}.json",
        mime="application/json",
    )


if __name__ == "__main__":
    main()
