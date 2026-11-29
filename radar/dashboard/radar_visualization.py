"""Plotly visualizations for BLINDSPOT AI heavy-vehicle top-view and time series."""

from __future__ import annotations

import math
from typing import Any, Optional

import plotly.graph_objects as go

from blindspot.zone_configuration import BlindSpotZoneConfig
from blindspot.zone_detection import BlindSpotFrameResult
from radar.radar_models import SourceMode


_RISK_COLORS = {
    "SAFE": "#2e7d32",
    "LOW": "#0288d1",
    "MEDIUM": "#f9a825",
    "HIGH": "#ef6c00",
    "CRITICAL": "#c62828",
    "UNCERTAIN": "#6a1b9a",
}


def build_top_view_figure(
    zone_config: BlindSpotZoneConfig,
    blindspot_result: Optional[BlindSpotFrameResult] = None,
) -> go.Figure:
    """Create a 2D top-view heavy-vehicle blind-spot schematic using Plotly.

    Respects sensor observability strictly:
    - Unavailable zones are shaded muted gray with '(UNAVAILABLE)' labels.
    - When angle_supported is True and vehicle_x_m/vehicle_y_m exist, targets
      are plotted at transformed vehicle coordinates and clearly labeled
      SIMULATED vs HARDWARE.
    - In range-only mode, targets are plotted as radial range arcs along the
      mounted sensor boresight instead of fabricating lateral coordinates.
    """
    fig = go.Figure()
    veh = zone_config.vehicle
    mount = zone_config.sensor_mount

    # 1. Draw Heavy Vehicle Footprint
    fig.add_shape(
        type="rect",
        x0=veh.x_rear_m,
        x1=veh.x_front_m,
        y0=-veh.y_half_width_m,
        y1=veh.y_half_width_m,
        line=dict(color="#1f2937", width=2),
        fillcolor="rgba(55, 65, 81, 0.25)",
    )
    fig.add_annotation(
        x=(veh.x_rear_m + veh.x_front_m) / 2.0,
        y=0.0,
        text=f"{veh.name}<br>({veh.length_m:.1f}m x {veh.width_m:.1f}m)<br>FRONT ->",
        showarrow=False,
        font=dict(size=11, color="#111827"),
    )

    # 2. Draw Zones (distinguish available vs unavailable)
    avail_ids = (
        {z.zone_id for z in blindspot_result.available_zones}
        if blindspot_result is not None
        else set()
    )
    occupied_ids = (
        {
            zid
            for zid, zst in blindspot_result.zone_statuses.items()
            if zst.occupied
        }
        if blindspot_result is not None
        else set()
    )

    for zone in zone_config.zones:
        is_avail = (zone.zone_id in avail_ids) if blindspot_result is not None else zone.enabled
        is_occ = zone.zone_id in occupied_ids

        if not is_avail:
            line_style = dict(color="#9ca3af", width=1.5, dash="dot")
            fill = "rgba(156, 163, 175, 0.12)"
            label = f"{zone.zone_id} (UNAVAILABLE)"
        elif is_occ:
            line_style = dict(color="#dc2626", width=2.5)
            fill = "rgba(220, 38, 38, 0.25)"
            label = f"{zone.zone_id} (OCCUPIED)"
        else:
            line_style = dict(color="#0284c7", width=2, dash="dash")
            fill = "rgba(2, 132, 199, 0.12)"
            label = zone.zone_id

        fig.add_shape(
            type="rect",
            x0=zone.x_min_m,
            x1=zone.x_max_m,
            y0=zone.y_min_m,
            y1=zone.y_max_m,
            line=line_style,
            fillcolor=fill,
        )
        fig.add_annotation(
            x=(zone.x_min_m + zone.x_max_m) / 2.0,
            y=(zone.y_min_m + zone.y_max_m) / 2.0,
            text=label,
            showarrow=False,
            font=dict(size=10, color="#374151" if is_avail else "#6b7280"),
        )

    # 3. Draw Sensor Mounting Pose & FOV Wedge
    fov_range = min(mount.max_valid_range_m, 25.0)
    if mount.angle_supported:
        angles = [
            mount.yaw_deg - mount.horizontal_fov_half_deg + (2.0 * mount.horizontal_fov_half_deg) * i / 20.0
            for i in range(21)
        ]
        wedge_x = [mount.x_m] + [mount.x_m + fov_range * math.cos(math.radians(a)) for a in angles] + [mount.x_m]
        wedge_y = [mount.y_m] + [mount.y_m + fov_range * math.sin(math.radians(a)) for a in angles] + [mount.y_m]
        fig.add_trace(
            go.Scatter(
                x=wedge_x,
                y=wedge_y,
                fill="toself",
                fillcolor="rgba(16, 185, 129, 0.10)",
                line=dict(color="rgba(16, 185, 129, 0.6)", width=1),
                name=f"Sensor FOV (+/-{mount.horizontal_fov_half_deg:.0f} deg)",
                hoverinfo="skip",
            )
        )

    fig.add_trace(
        go.Scatter(
            x=[mount.x_m],
            y=[mount.y_m],
            mode="markers",
            marker=dict(size=10, color="#059669", symbol="triangle-up"),
            name=f"HLK-LD2451 ({mount.mount_id})",
        )
    )

    # 4. Plot Tracked Targets (strictly respecting observability)
    if blindspot_result is not None:
        sim_x, sim_y, sim_txt = [], [], []
        hw_x, hw_y, hw_txt = [], [], []
        range_only_radii: list[tuple[int, float, SourceMode]] = []

        for tgt in blindspot_result.target_states:
            if tgt.vehicle_x_m is not None and tgt.vehicle_y_m is not None:
                lbl = (
                    f"Track {tgt.track_id} [{tgt.source_mode.value}]<br>"
                    f"R={tgt.distance_m:.1f}m, Vc={tgt.closing_speed_mps:.1f}m/s"
                )
                if tgt.source_mode == SourceMode.SIMULATED:
                    sim_x.append(tgt.vehicle_x_m)
                    sim_y.append(tgt.vehicle_y_m)
                    sim_txt.append(lbl)
                else:
                    hw_x.append(tgt.vehicle_x_m)
                    hw_y.append(tgt.vehicle_y_m)
                    hw_txt.append(lbl)
            else:
                range_only_radii.append((tgt.track_id, tgt.distance_m, tgt.source_mode))

        if sim_x:
            fig.add_trace(
                go.Scatter(
                    x=sim_x,
                    y=sim_y,
                    mode="markers+text",
                    text=[f"T{t.track_id} (SIM)" for t in blindspot_result.target_states if t.vehicle_x_m is not None and t.source_mode == SourceMode.SIMULATED],
                    textposition="top center",
                    hovertext=sim_txt,
                    marker=dict(size=12, color="#d97706", symbol="diamond"),
                    name="SIMULATED Targets (2D Transform)",
                )
            )
        if hw_x:
            fig.add_trace(
                go.Scatter(
                    x=hw_x,
                    y=hw_y,
                    mode="markers+text",
                    text=[f"T{t.track_id} (HW)" for t in blindspot_result.target_states if t.vehicle_x_m is not None and t.source_mode == SourceMode.HARDWARE],
                    textposition="top center",
                    hovertext=hw_txt,
                    marker=dict(size=12, color="#2563eb", symbol="circle"),
                    name="HARDWARE Targets (2D Transform)",
                )
            )
        for tid, dist_m, mode in range_only_radii:
            arc_angles = [
                mount.yaw_deg - mount.horizontal_fov_half_deg + (2.0 * mount.horizontal_fov_half_deg) * i / 16.0
                for i in range(17)
            ]
            fig.add_trace(
                go.Scatter(
                    x=[mount.x_m + dist_m * math.cos(math.radians(a)) for a in arc_angles],
                    y=[mount.y_m + dist_m * math.sin(math.radians(a)) for a in arc_angles],
                    mode="lines",
                    line=dict(color="#dc2626", width=2, dash="dot"),
                    name=f"T{tid} Range-Only Arc ({dist_m:.1f}m, {mode.value})",
                )
            )

    fig.update_layout(
        title="Heavy-Vehicle Top-View Blind-Spot Schematic (Vehicle Frame, m)",
        xaxis_title="Longitudinal X (m, +Forward)",
        yaxis_title="Lateral Y (m, +Left / -Right)",
        yaxis=dict(scaleanchor="x", scaleratio=1, range=[-10.0, 8.0]),
        xaxis=dict(range=[-30.0, veh.x_front_m + 5.0]),
        height=440,
        margin=dict(l=40, r=20, t=50, b=40),
        legend=dict(orientation="h", yanchor="bottom", y=-0.3),
    )
    return fig


def build_time_series_charts(
    history_rows: list[dict[str, Any]],
    velocity_unit: str = "m/s",
) -> dict[str, go.Figure]:
    """Generate distance, velocity, target count, risk, and event charts."""
    timestamps = [row["timestamp"] for row in history_rows]
    nearest_dist = [row.get("nearest_distance_m") for row in history_rows]
    max_vel_mps = [row.get("max_closing_speed_mps") for row in history_rows]
    vel_scale = 3.6 if velocity_unit == "km/h" else 1.0
    scaled_vel = [
        (v * vel_scale) if v is not None else None for v in max_vel_mps
    ]
    target_counts = [row.get("target_count", 0) for row in history_rows]
    risk_scores = [row.get("risk_numeric", 0) for row in history_rows]
    risk_labels = [row.get("risk_level", "SAFE") for row in history_rows]
    warning_flags = [1 if row.get("warning_active") else 0 for row in history_rows]
    detection_flags = [1 if row.get("target_count", 0) > 0 else 0 for row in history_rows]

    fig_dist = go.Figure()
    fig_dist.add_trace(
        go.Scatter(
            x=timestamps,
            y=nearest_dist,
            mode="lines+markers",
            name="Nearest Track Distance (m)",
            line=dict(color="#0284c7"),
        )
    )
    fig_dist.update_layout(
        title="Nearest Target Distance vs Time",
        xaxis_title="Time (s)",
        yaxis_title="Distance (m)",
        height=300,
        margin=dict(l=40, r=20, t=40, b=40),
    )

    fig_vel = go.Figure()
    fig_vel.add_trace(
        go.Scatter(
            x=timestamps,
            y=scaled_vel,
            mode="lines+markers",
            name=f"Max Closing Speed ({velocity_unit})",
            line=dict(color="#ea580c"),
        )
    )
    fig_vel.update_layout(
        title=f"Max Closing Velocity vs Time ({velocity_unit})",
        xaxis_title="Time (s)",
        yaxis_title=f"Closing Speed ({velocity_unit})",
        height=300,
        margin=dict(l=40, r=20, t=40, b=40),
    )

    fig_counts = go.Figure()
    fig_counts.add_trace(
        go.Scatter(
            x=timestamps,
            y=target_counts,
            mode="lines+markers",
            name="Tracked Targets",
            line=dict(color="#16a34a"),
        )
    )
    fig_counts.add_trace(
        go.Scatter(
            x=timestamps,
            y=detection_flags,
            mode="lines",
            name="Detection Active (0/1)",
            line=dict(color="#64748b", dash="dot"),
        )
    )
    fig_counts.add_trace(
        go.Scatter(
            x=timestamps,
            y=warning_flags,
            mode="lines",
            name="Warning Active (0/1)",
            line=dict(color="#dc2626"),
        )
    )
    fig_counts.update_layout(
        title="Target Count, Detections & Warning Events vs Time",
        xaxis_title="Time (s)",
        yaxis_title="Count / Flag",
        height=300,
        margin=dict(l=40, r=20, t=40, b=40),
    )

    fig_risk = go.Figure()
    fig_risk.add_trace(
        go.Scatter(
            x=timestamps,
            y=risk_scores,
            mode="lines+markers",
            text=risk_labels,
            name="Risk Level",
            marker=dict(color=[_RISK_COLORS.get(lbl, "#374151") for lbl in risk_labels]),
            line=dict(color="#4b5563"),
        )
    )
    fig_risk.update_layout(
        title="Risk Level Over Time",
        xaxis_title="Time (s)",
        yaxis=dict(
            tickmode="array",
            tickvals=[0, 1, 2, 3, 4, 5],
            ticktext=["SAFE", "LOW", "MEDIUM", "HIGH", "CRITICAL", "UNCERTAIN"],
        ),
        height=300,
        margin=dict(l=40, r=20, t=40, b=40),
    )

    return {
        "distance": fig_dist,
        "velocity": fig_vel,
        "counts_events": fig_counts,
        "risk": fig_risk,
    }


def build_error_distribution_chart(errors_m: list[float]) -> go.Figure:
    """Plot range residual error distribution histogram when available."""
    fig = go.Figure()
    if errors_m:
        fig.add_trace(
            go.Histogram(
                x=errors_m,
                nbinsx=20,
                name="Range Error (m)",
                marker_color="#6366f1",
            )
        )
    fig.update_layout(
        title="Range Error Distribution (Measured - Ground Truth)",
        xaxis_title="Range Error (m)",
        yaxis_title="Sample Count",
        height=280,
        margin=dict(l=40, r=20, t=40, b=40),
    )
    return fig

