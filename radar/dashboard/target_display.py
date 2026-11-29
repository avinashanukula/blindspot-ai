"""Target table formatting and display unit conversion helpers."""

from __future__ import annotations

from typing import Any

from blindspot.risk_assessment import FrameRiskAssessment
from blindspot.zone_detection import BlindSpotFrameResult
from processing.velocity_analysis import mps_to_kmh
from radar.radar_tracker import TrackingFrameResult


def format_target_rows(
    tracking_result: TrackingFrameResult,
    blindspot_result: BlindSpotFrameResult,
    risk_result: FrameRiskAssessment,
    velocity_unit: str = "m/s",
) -> list[dict[str, Any]]:
    """Build display-ready target summary rows with explicit unit labels."""
    zone_by_id = {zt.track_id: zt for zt in blindspot_result.target_states}
    risk_by_id = {tr.track_id: tr for tr in risk_result.target_risks}
    vel_scale = 3.6 if velocity_unit == "km/h" else 1.0
    vel_col = f"Radial Velocity ({velocity_unit})"

    rows: list[dict[str, Any]] = []
    for trk in tracking_result.tracks:
        zt = zone_by_id.get(trk.track_id)
        rk = risk_by_id.get(trk.track_id)
        ttc_display = (
            f"{rk.ttc_s:.2f} s"
            if (rk is not None and rk.ttc_s is not None)
            else "N/A"
        )
        rows.append(
            {
                "Software Track ID": trk.track_id,
                "Source Mode": trk.source_mode.value,
                "Distance (m)": round(trk.distance_m, 2),
                vel_col: round(trk.closing_speed_mps * vel_scale, 2),
                "Speed (km/h)": round(mps_to_kmh(trk.closing_speed_mps), 1),
                "Direction": trk.direction.value,
                "Angle (deg)": round(trk.angle_deg, 1) if trk.angle_deg is not None else "N/A",
                "Signal Quality (SNR)": (
                    round(trk.signal_quality, 1) if trk.signal_quality is not None else "N/A"
                ),
                "Track Status": trk.status.value,
                "Occupied Zones": (
                    ", ".join(zt.occupied_zone_ids)
                    if (zt is not None and zt.occupied_zone_ids)
                    else "None"
                ),
                "TTC": ttc_display,
                "Target Risk": rk.risk_level.name if rk is not None else "SAFE",
            }
        )
    return rows

