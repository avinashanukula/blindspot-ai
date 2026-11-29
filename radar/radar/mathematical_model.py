"""Dedicated mathematical and radar engineering formulas module (Section 6).

Each function documents whether the HLK-LD2451 UART output provides the
required inputs:
- Wavelength (lambda = c / f_c): Applicable using documented 24-24.25 GHz band.
- FMCW range resolution (Delta_R = c / (2B)): Theoretical ONLY; exact B is
  NOT DOCUMENTED by HLK-LD2451 V1.03 manual (<200 MHz upper bound only).
- FMCW beat-frequency range (R = c * f_b / (2S)): Theoretical ONLY; HLK-LD2451
  does NOT expose raw beat frequency f_b or chirp slope S over UART.
- Doppler relation (v_r = lambda * f_D / 2): Theoretical RF relation; HLK-LD2451
  computes speed internally and outputs km/h over UART rather than raw f_D.
- Relative closing speed & TTC: Supported using HLK-LD2451 range and radial speed.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Optional


SPEED_OF_LIGHT_MPS = 299_792_458.0


@dataclass
class FormulaSupportInfo:
    """Metadata stating whether HLK-LD2451 hardware output supports a formula."""

    name: str
    supported_by_hlk_ld2451_uart: bool
    notes: str


FORMULA_SUPPORT_REGISTRY: dict[str, FormulaSupportInfo] = {
    "radar_wavelength": FormulaSupportInfo(
        name="Radar Wavelength",
        supported_by_hlk_ld2451_uart=True,
        notes="Computable from documented 24.00-24.25 GHz operating band.",
    ),
    "fmcw_range_resolution": FormulaSupportInfo(
        name="FMCW Theoretical Range Resolution",
        supported_by_hlk_ld2451_uart=False,
        notes="NOT computable for HLK-LD2451: manual gives only <200 MHz upper bound, not exact B.",
    ),
    "fmcw_beat_frequency_range": FormulaSupportInfo(
        name="FMCW Theoretical Range from Beat Frequency",
        supported_by_hlk_ld2451_uart=False,
        notes="NOT supported: HLK-LD2451 UART does not expose beat frequency f_b or chirp slope S.",
    ),
    "doppler_velocity": FormulaSupportInfo(
        name="Doppler Velocity Relationship",
        supported_by_hlk_ld2451_uart=False,
        notes="Theoretical RF relation; HLK-LD2451 outputs processed km/h rather than raw f_D.",
    ),
    "relative_velocity": FormulaSupportInfo(
        name="Relative Closing Velocity",
        supported_by_hlk_ld2451_uart=True,
        notes="Uses HLK-LD2451 radial velocity + direction directly (no invented ego/target speeds).",
    ),
    "time_to_collision": FormulaSupportInfo(
        name="Time to Collision (TTC)",
        supported_by_hlk_ld2451_uart=True,
        notes="Computable from HLK-LD2451 distance and positive closing speed when fresh & relevant.",
    ),
}


def compute_radar_wavelength_m(carrier_freq_hz: float = 24.125e9) -> float:
    """Compute radar wavelength lambda = c / f_c in metres."""
    if carrier_freq_hz <= 0.0 or not math.isfinite(carrier_freq_hz):
        raise ValueError("carrier_freq_hz must be finite and > 0")
    return SPEED_OF_LIGHT_MPS / carrier_freq_hz


def compute_fmcw_range_resolution_m(bandwidth_hz: float) -> float:
    """Compute theoretical FMCW range resolution Delta_R = c / (2 * B) in metres.

    NOTE: Do NOT claim this value as HLK-LD2451 specification without verified B.
    """
    if bandwidth_hz <= 0.0 or not math.isfinite(bandwidth_hz):
        raise ValueError("bandwidth_hz must be finite and > 0")
    return SPEED_OF_LIGHT_MPS / (2.0 * bandwidth_hz)


def compute_fmcw_range_from_beat_freq_m(
    beat_freq_hz: float,
    chirp_slope_hz_per_s: float,
) -> float:
    """Compute theoretical linear FMCW range R = (c * f_b) / (2 * S) in metres.

    NOTE: HLK-LD2451 UART does not expose beat frequency f_b or chirp slope S.
    """
    if beat_freq_hz < 0.0 or not math.isfinite(beat_freq_hz):
        raise ValueError("beat_freq_hz must be finite and >= 0")
    if chirp_slope_hz_per_s <= 0.0 or not math.isfinite(chirp_slope_hz_per_s):
        raise ValueError("chirp_slope_hz_per_s must be finite and > 0")
    return (SPEED_OF_LIGHT_MPS * beat_freq_hz) / (2.0 * chirp_slope_hz_per_s)


def compute_doppler_radial_velocity_mps(
    doppler_freq_hz: float,
    wavelength_m: Optional[float] = None,
    carrier_freq_hz: float = 24.125e9,
) -> float:
    """Compute radial velocity v_r = (lambda * f_D) / 2 in m/s."""
    lam = wavelength_m if wavelength_m is not None else compute_radar_wavelength_m(carrier_freq_hz)
    if lam <= 0.0 or not math.isfinite(lam):
        raise ValueError("wavelength_m must be finite and > 0")
    if not math.isfinite(doppler_freq_hz):
        raise ValueError("doppler_freq_hz must be finite")
    return (lam * doppler_freq_hz) / 2.0

