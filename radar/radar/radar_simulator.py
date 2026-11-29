"""Deterministic synthetic mmWave radar simulator for BLINDSPOT AI (Mode A).

Generates time-stamped RadarFrame objects in SI units with configurable noise,
missed detections, false alarms, delays, disconnections, and malformed/partial
frame faults. All outputs are explicitly tagged SourceMode.SIMULATED and must
never be presented as actual HLK-LD2451 hardware performance.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import logging
import math
from typing import Any, Optional

import numpy as np

from radar.radar_config import SimulationConfig
from radar.radar_interface import RadarConnectionError, RadarInterface
from radar.radar_models import (
    FrameStatus,
    GroundTruthTarget,
    MotionDirection,
    RadarFrame,
    RadarTargetMeasurement,
    SensorHealth,
    SourceMode,
)


logger = logging.getLogger("blindspot_ai.simulator")


@dataclass
class SimulatedTargetSpec:
    """Definition of a synthetic moving or stationary target trajectory."""

    target_id: int
    initial_distance_m: float
    initial_radial_velocity_mps: float
    acceleration_mps2: float = 0.0
    initial_angle_deg: float = 0.0
    angular_velocity_degps: float = 0.0
    base_signal_quality: float = 140.0
    dropout_windows: list[tuple[float, float]] = field(default_factory=list)
    trajectory_mode: str = "linear"
    sinusoid_amp_m: float = 0.0
    sinusoid_freq_hz: float = 0.2


@dataclass
class ScenarioDefinition:
    """Complete repeatable test scenario specification."""

    name: str
    description: str
    targets: list[SimulatedTargetSpec] = field(default_factory=list)
    config_overrides: dict[str, Any] = field(default_factory=dict)
    disconnection_windows: list[tuple[float, float]] = field(default_factory=list)
    stale_windows: list[tuple[float, float]] = field(default_factory=list)
    invalid_packet_steps: set[int] = field(default_factory=set)
    partial_frame_steps: set[int] = field(default_factory=set)
    invalid_measurement_steps: set[int] = field(default_factory=set)


def _classify_direction(radial_velocity_mps: float, deadband_mps: float = 0.15) -> MotionDirection:
    if radial_velocity_mps > deadband_mps:
        return MotionDirection.APPROACHING
    if radial_velocity_mps < -deadband_mps:
        return MotionDirection.RECEDING
    return MotionDirection.STATIONARY


def build_predefined_scenarios() -> dict[str, ScenarioDefinition]:
    """Return all 14 required predefined simulation scenarios."""
    return {
        "empty_road": ScenarioDefinition(
            name="empty_road",
            description="Empty road with no physical targets and zero false alarms.",
            targets=[],
            config_overrides={
                "missed_detection_prob": 0.0,
                "false_detection_prob": 0.0,
            },
        ),
        "single_approaching": ScenarioDefinition(
            name="single_approaching",
            description="Single vehicle approaching the heavy vehicle from behind/side.",
            targets=[
                SimulatedTargetSpec(
                    target_id=1,
                    initial_distance_m=32.0,
                    initial_radial_velocity_mps=5.5,
                    initial_angle_deg=4.0,
                )
            ],
        ),
        "single_departing": ScenarioDefinition(
            name="single_departing",
            description="Single vehicle receding away from the radar sensor.",
            targets=[
                SimulatedTargetSpec(
                    target_id=1,
                    initial_distance_m=8.0,
                    initial_radial_velocity_mps=-4.5,
                    initial_angle_deg=-3.0,
                )
            ],
        ),
        "entering_blindspot": ScenarioDefinition(
            name="entering_blindspot",
            description="Approaching vehicle starts outside blind spot (24 m) and enters <= 15 m.",
            targets=[
                SimulatedTargetSpec(
                    target_id=1,
                    initial_distance_m=24.0,
                    initial_radial_velocity_mps=4.0,
                    initial_angle_deg=3.0,
                )
            ],
        ),
        "leaving_blindspot": ScenarioDefinition(
            name="leaving_blindspot",
            description="Vehicle starts inside blind spot (6 m) and moves outside > 15 m.",
            targets=[
                SimulatedTargetSpec(
                    target_id=1,
                    initial_distance_m=6.0,
                    initial_radial_velocity_mps=-3.5,
                    initial_angle_deg=2.0,
                )
            ],
        ),
        "multiple_targets": ScenarioDefinition(
            name="multiple_targets",
            description="Multiple targets: fast approaching, slow receding, and a stationary roadside object.",
            targets=[
                SimulatedTargetSpec(
                    target_id=1,
                    initial_distance_m=30.0,
                    initial_radial_velocity_mps=6.0,
                    initial_angle_deg=6.0,
                    base_signal_quality=155.0,
                ),
                SimulatedTargetSpec(
                    target_id=2,
                    initial_distance_m=12.0,
                    initial_radial_velocity_mps=-2.5,
                    initial_angle_deg=-7.0,
                    base_signal_quality=130.0,
                ),
                SimulatedTargetSpec(
                    target_id=3,
                    initial_distance_m=18.0,
                    initial_radial_velocity_mps=0.0,
                    initial_angle_deg=11.0,
                    base_signal_quality=110.0,
                ),
            ],
        ),
        "temporary_disappearance": ScenarioDefinition(
            name="temporary_disappearance",
            description="Approaching target temporarily drops out between 1.5 s and 2.5 s.",
            targets=[
                SimulatedTargetSpec(
                    target_id=1,
                    initial_distance_m=22.0,
                    initial_radial_velocity_mps=3.0,
                    initial_angle_deg=2.0,
                    dropout_windows=[(1.5, 2.5)],
                )
            ],
        ),
        "noisy_measurements": ScenarioDefinition(
            name="noisy_measurements",
            description="Single approaching vehicle with elevated range, velocity, and angle noise.",
            targets=[
                SimulatedTargetSpec(
                    target_id=1,
                    initial_distance_m=25.0,
                    initial_radial_velocity_mps=3.5,
                    initial_angle_deg=-4.0,
                )
            ],
            config_overrides={
                "distance_noise_std_m": 1.25,
                "velocity_noise_std_mps": 1.4,
                "angle_noise_std_deg": 3.5,
            },
        ),
        "false_detections": ScenarioDefinition(
            name="false_detections",
            description="Empty/sparse road with frequent synthetic false clutter detections.",
            targets=[
                SimulatedTargetSpec(
                    target_id=1,
                    initial_distance_m=28.0,
                    initial_radial_velocity_mps=2.0,
                    initial_angle_deg=0.0,
                )
            ],
            config_overrides={
                "false_detection_prob": 0.65,
            },
        ),
        "sensor_disconnection": ScenarioDefinition(
            name="sensor_disconnection",
            description="Intermittent sensor disconnection between 1.0 s and 2.0 s, followed by recovery.",
            targets=[
                SimulatedTargetSpec(
                    target_id=1,
                    initial_distance_m=20.0,
                    initial_radial_velocity_mps=2.5,
                    initial_angle_deg=1.0,
                )
            ],
            disconnection_windows=[(1.0, 2.0)],
        ),
        "stale_measurement": ScenarioDefinition(
            name="stale_measurement",
            description="Measurement stream freezes / arrives past stale_threshold_s during 1.2 s..2.4 s.",
            targets=[
                SimulatedTargetSpec(
                    target_id=1,
                    initial_distance_m=18.0,
                    initial_radial_velocity_mps=3.0,
                    initial_angle_deg=-2.0,
                )
            ],
            stale_windows=[(1.2, 2.4)],
            config_overrides={
                "measurement_delay_s": 0.1,
            },
        ),
        "rapidly_changing_distance": ScenarioDefinition(
            name="rapidly_changing_distance",
            description="Rapidly accelerating closing target plus oscillating trajectory target.",
            targets=[
                SimulatedTargetSpec(
                    target_id=1,
                    initial_distance_m=45.0,
                    initial_radial_velocity_mps=5.0,
                    acceleration_mps2=4.5,
                    initial_angle_deg=2.0,
                ),
                SimulatedTargetSpec(
                    target_id=2,
                    initial_distance_m=20.0,
                    initial_radial_velocity_mps=0.0,
                    initial_angle_deg=-5.0,
                    trajectory_mode="sinusoidal",
                    sinusoid_amp_m=6.0,
                    sinusoid_freq_hz=0.4,
                ),
            ],
        ),
        "invalid_packet": ScenarioDefinition(
            name="invalid_packet",
            description="Injects malformed/invalid packets and invalid target measurements on specific steps.",
            targets=[
                SimulatedTargetSpec(
                    target_id=1,
                    initial_distance_m=19.0,
                    initial_radial_velocity_mps=3.0,
                    initial_angle_deg=1.5,
                )
            ],
            invalid_packet_steps={5, 12},
            invalid_measurement_steps={8},
        ),
        "partial_serial_frame": ScenarioDefinition(
            name="partial_serial_frame",
            description="Injects truncated/partial UART frame faults on specific steps.",
            targets=[
                SimulatedTargetSpec(
                    target_id=1,
                    initial_distance_m=16.0,
                    initial_radial_velocity_mps=2.5,
                    initial_angle_deg=-1.5,
                )
            ],
            partial_frame_steps={4, 10, 11},
        ),
    }


PREDEFINED_SCENARIOS = build_predefined_scenarios()


def list_scenarios() -> dict[str, str]:
    """Return mapping of predefined scenario names to descriptions."""
    return {name: sc.description for name, sc in PREDEFINED_SCENARIOS.items()}


class RadarSimulator(RadarInterface):
    """Repeatable synthetic radar source implementing RadarInterface (Mode A)."""

    def __init__(
        self,
        config: Optional[SimulationConfig] = None,
        scenario: Optional[str | ScenarioDefinition] = None,
        custom_targets: Optional[list[SimulatedTargetSpec]] = None,
        seed: Optional[int] = None,
    ) -> None:
        base_cfg = config if config is not None else SimulationConfig()
        base_cfg.validate()

        self._base_config = base_cfg
        self._scenario = self._resolve_scenario(scenario, base_cfg.default_scenario, custom_targets)
        self._effective_config = self._apply_overrides(base_cfg, self._scenario.config_overrides)
        self._seed = seed if seed is not None else self._effective_config.random_seed

        self._rng = np.random.Generator(np.random.PCG64(self._seed))
        self._connected = False
        self._step_index = 0
        self._last_valid_timestamp: Optional[float] = None
        self._frames_received = 0
        self._invalid_frames = 0
        self._partial_frames = 0
        self._reconnections = 0
        self._was_in_outage = False
        self._last_fault_message: Optional[str] = None

    @staticmethod
    def _resolve_scenario(
        scenario: Optional[str | ScenarioDefinition],
        default_name: str,
        custom_targets: Optional[list[SimulatedTargetSpec]],
    ) -> ScenarioDefinition:
        if isinstance(scenario, ScenarioDefinition):
            selected = scenario
        else:
            name = scenario if scenario is not None else default_name
            if name not in PREDEFINED_SCENARIOS:
                raise ValueError(
                    f"Unknown simulation scenario '{name}'. "
                    f"Available: {sorted(PREDEFINED_SCENARIOS)}"
                )
            selected = PREDEFINED_SCENARIOS[name]

        if custom_targets is not None:
            return ScenarioDefinition(
                name=f"{selected.name}_custom",
                description=selected.description,
                targets=list(custom_targets),
                config_overrides=dict(selected.config_overrides),
                disconnection_windows=list(selected.disconnection_windows),
                stale_windows=list(selected.stale_windows),
                invalid_packet_steps=set(selected.invalid_packet_steps),
                partial_frame_steps=set(selected.partial_frame_steps),
                invalid_measurement_steps=set(selected.invalid_measurement_steps),
            )
        return selected

    @staticmethod
    def _apply_overrides(
        base_cfg: SimulationConfig,
        overrides: dict[str, Any],
    ) -> SimulationConfig:
        if not overrides:
            return base_cfg
        params = {f: getattr(base_cfg, f) for f in SimulationConfig.__dataclass_fields__}
        params.update(overrides)
        updated = SimulationConfig(**params)
        updated.validate()
        return updated

    @property
    def scenario_name(self) -> str:
        """Return active scenario name."""
        return self._scenario.name

    @property
    def config(self) -> SimulationConfig:
        """Return effective SimulationConfig after scenario overrides."""
        return self._effective_config

    def connect(self) -> bool:
        """Connect/arm the simulator."""
        self._connected = True
        self._last_fault_message = None
        logger.info(
            "SIMULATED radar connected | scenario=%s | seed=%d | rate=%.2f Hz",
            self._scenario.name,
            self._seed,
            self._effective_config.update_rate_hz,
        )
        return True

    def disconnect(self) -> None:
        """Disconnect the simulator cleanly."""
        self._connected = False
        logger.info("SIMULATED radar disconnected | scenario=%s", self._scenario.name)

    def is_connected(self) -> bool:
        """Return True if simulator is currently connected and not in outage."""
        return self._connected and not self._was_in_outage

    def reset(self, seed: Optional[int] = None) -> None:
        """Reset simulation clock, counters, and RNG stream for repeatable runs."""
        if seed is not None:
            self._seed = seed
        self._rng = np.random.Generator(np.random.PCG64(self._seed))
        self._step_index = 0
        self._last_valid_timestamp = None
        self._frames_received = 0
        self._invalid_frames = 0
        self._partial_frames = 0
        self._reconnections = 0
        self._was_in_outage = False
        self._last_fault_message = None

    def get_source_mode(self) -> SourceMode:
        """Return SourceMode.SIMULATED."""
        return SourceMode.SIMULATED

    def get_health(self) -> SensorHealth:
        """Return diagnostic health snapshot for the simulator."""
        current_sim_time = self._step_index / self._effective_config.update_rate_hz
        age: Optional[float] = None
        is_stale = False
        if self._last_valid_timestamp is not None:
            age = max(0.0, current_sim_time - self._last_valid_timestamp)
            is_stale = age > self._effective_config.stale_threshold_s
        return SensorHealth(
            connected=self.is_connected(),
            source_mode=SourceMode.SIMULATED,
            last_frame_timestamp=self._last_valid_timestamp,
            measurement_age_s=age,
            is_stale=is_stale,
            frames_received=self._frames_received,
            invalid_frames=self._invalid_frames,
            partial_frames=self._partial_frames,
            reconnections=self._reconnections,
            fault_message=self._last_fault_message,
        )

    def run_steps(self, num_steps: int) -> list[RadarFrame]:
        """Generate a sequence of num_steps deterministic simulated frames."""
        if num_steps < 0:
            raise ValueError("num_steps must be >= 0")
        if not self._connected:
            self.connect()
        return [self.read_frame() for _ in range(num_steps)]

    def _compute_ground_truth(self, sim_time_s: float) -> list[GroundTruthTarget]:
        cfg = self._effective_config
        truths: list[GroundTruthTarget] = []
        for spec in self._scenario.targets:
            if spec.trajectory_mode == "sinusoidal":
                omega = 2.0 * math.pi * spec.sinusoid_freq_hz
                distance = (
                    spec.initial_distance_m
                    - (spec.initial_radial_velocity_mps * sim_time_s + 0.5 * spec.acceleration_mps2 * sim_time_s**2)
                    + spec.sinusoid_amp_m * math.sin(omega * sim_time_s)
                )
                radial_vel = (
                    spec.initial_radial_velocity_mps
                    + spec.acceleration_mps2 * sim_time_s
                    - spec.sinusoid_amp_m * omega * math.cos(omega * sim_time_s)
                )
            else:
                distance = spec.initial_distance_m - (
                    spec.initial_radial_velocity_mps * sim_time_s
                    + 0.5 * spec.acceleration_mps2 * sim_time_s**2
                )
                radial_vel = spec.initial_radial_velocity_mps + spec.acceleration_mps2 * sim_time_s

            if distance < cfg.min_range_m or distance > cfg.max_range_m:
                continue

            angle_deg = spec.initial_angle_deg + spec.angular_velocity_degps * sim_time_s
            in_zone = (
                cfg.blindspot_min_m <= distance <= cfg.blindspot_max_m
                and abs(angle_deg) <= cfg.blindspot_max_abs_angle_deg
            )
            truths.append(
                GroundTruthTarget(
                    true_target_id=spec.target_id,
                    timestamp=sim_time_s,
                    distance_m=distance,
                    radial_velocity_mps=radial_vel,
                    direction=_classify_direction(radial_vel),
                    angle_deg=angle_deg,
                    acceleration_mps2=spec.acceleration_mps2,
                    in_blindspot_zone=in_zone,
                )
            )
        return truths

    @staticmethod
    def _in_windows(sim_time_s: float, windows: list[tuple[float, float]]) -> bool:
        return any(start <= sim_time_s <= end for start, end in windows)

    def read_frame(self) -> RadarFrame:
        """Advance one simulation step and return a labeled SIMULATED RadarFrame."""
        if not self._connected:
            raise RadarConnectionError("Cannot read_frame() while RadarSimulator is disconnected")

        cfg = self._effective_config
        step = self._step_index
        sim_time_s = step / cfg.update_rate_hz
        self._step_index += 1
        self._frames_received += 1

        # 1. Check sensor disconnection window / random outage
        in_outage = self._in_windows(sim_time_s, self._scenario.disconnection_windows) or (
            cfg.temporary_outage_prob > 0.0 and float(self._rng.random()) < cfg.temporary_outage_prob
        )
        if in_outage:
            self._was_in_outage = True
            self._last_fault_message = "SIMULATED: Sensor disconnected during outage window"
            logger.warning("SIMULATED outage at step=%d t=%.2fs", step, sim_time_s)
            return RadarFrame(
                frame_id=step,
                timestamp=sim_time_s,
                source_mode=SourceMode.SIMULATED,
                targets=[],
                status=FrameStatus.DISCONNECTED,
                is_valid=False,
                fault_reason=self._last_fault_message,
                raw_packet_reference=f"SIMULATED:DISCONNECTED_STEP_{step}",
                simulated_ground_truth=self._compute_ground_truth(sim_time_s),
            )

        if self._was_in_outage:
            self._was_in_outage = False
            self._reconnections += 1
            self._last_fault_message = None
            logger.info("SIMULATED sensor reconnected at step=%d t=%.2fs", step, sim_time_s)

        ground_truth = self._compute_ground_truth(sim_time_s)

        # 2. Partial serial frame fault injection
        if step in self._scenario.partial_frame_steps:
            self._partial_frames += 1
            self._last_fault_message = "SIMULATED: Partial/truncated serial frame"
            logger.warning("SIMULATED partial frame at step=%d t=%.2fs", step, sim_time_s)
            return RadarFrame(
                frame_id=step,
                timestamp=sim_time_s,
                source_mode=SourceMode.SIMULATED,
                targets=[],
                status=FrameStatus.PARTIAL_FRAME,
                is_valid=False,
                fault_reason=self._last_fault_message,
                raw_packet_reference=f"SIMULATED:PARTIAL_FRAME_STEP_{step}",
                simulated_ground_truth=ground_truth,
            )

        # 3. Invalid packet fault injection
        if step in self._scenario.invalid_packet_steps:
            self._invalid_frames += 1
            self._last_fault_message = "SIMULATED: Malformed packet header/tail"
            logger.warning("SIMULATED invalid packet at step=%d t=%.2fs", step, sim_time_s)
            return RadarFrame(
                frame_id=step,
                timestamp=sim_time_s,
                source_mode=SourceMode.SIMULATED,
                targets=[],
                status=FrameStatus.INVALID_PACKET,
                is_valid=False,
                fault_reason=self._last_fault_message,
                raw_packet_reference=f"SIMULATED:INVALID_PACKET_STEP_{step}",
                simulated_ground_truth=ground_truth,
            )

        # 4. Measurement delay / stale detection
        delay_s = cfg.measurement_delay_s
        in_stale_window = self._in_windows(sim_time_s, self._scenario.stale_windows)
        if in_stale_window:
            delay_s = max(delay_s, cfg.stale_threshold_s + 0.75)

        measurement_ts = max(0.0, sim_time_s - delay_s)
        is_stale = delay_s > cfg.stale_threshold_s
        if is_stale:
            frame_status = FrameStatus.STALE
            frame_valid = False
            fault_reason = (
                f"SIMULATED: Stale measurement (delay={delay_s:.3f}s > "
                f"threshold={cfg.stale_threshold_s:.3f}s)"
            )
            self._last_fault_message = fault_reason
        elif delay_s > 0.0:
            frame_status = FrameStatus.DELAYED
            frame_valid = True
            fault_reason = None
            self._last_fault_message = None
            self._last_valid_timestamp = measurement_ts
        else:
            frame_status = FrameStatus.VALID
            frame_valid = True
            fault_reason = None
            self._last_fault_message = None
            self._last_valid_timestamp = measurement_ts

        # 5. Generate noisy synthetic detections for non-dropped targets
        targets: list[RadarTargetMeasurement] = []
        spec_by_id = {spec.target_id: spec for spec in self._scenario.targets}

        for gt in ground_truth:
            if len(targets) >= cfg.max_targets:
                break
            spec = spec_by_id[gt.true_target_id]
            if self._in_windows(sim_time_s, spec.dropout_windows):
                continue
            if cfg.missed_detection_prob > 0.0 and float(self._rng.random()) < cfg.missed_detection_prob:
                continue

            meas_dist = max(
                0.0,
                gt.distance_m + float(self._rng.normal(0.0, cfg.distance_noise_std_m)),
            )
            meas_vel = gt.radial_velocity_mps + float(
                self._rng.normal(0.0, cfg.velocity_noise_std_mps)
            )
            meas_angle: Optional[float] = None
            if cfg.emit_angle and gt.angle_deg is not None:
                meas_angle = gt.angle_deg + float(self._rng.normal(0.0, cfg.angle_noise_std_deg))

            snr: Optional[float] = None
            if cfg.emit_signal_quality:
                range_atten = max(0.0, (meas_dist - 10.0) * 1.2)
                raw_snr = spec.base_signal_quality - range_atten + float(self._rng.normal(0.0, 5.0))
                snr = float(np.clip(raw_snr, 1.0, 255.0))

            targets.append(
                RadarTargetMeasurement(
                    timestamp=measurement_ts,
                    target_id=None,  # Raw HLK-LD2451 packets do not carry persistent track IDs
                    distance_m=meas_dist,
                    radial_velocity_mps=meas_vel,
                    direction=_classify_direction(meas_vel),
                    angle_deg=meas_angle,
                    signal_quality=snr,
                    measurement_valid=True,
                    source_mode=SourceMode.SIMULATED,
                    raw_packet_reference=f"SIMULATED:FRAME_{step}_TGT",
                    simulated_metadata={
                        "label": "SIMULATED",
                        "is_false_alarm": False,
                        "true_target_id": gt.true_target_id,
                    },
                )
            )

        # 6. Inject false clutter detections (not added to ground_truth -> FP in evaluation)
        if (
            cfg.false_detection_prob > 0.0
            and len(targets) < cfg.max_targets
            and float(self._rng.random()) < cfg.false_detection_prob
        ):
            fa_dist = float(self._rng.uniform(cfg.min_range_m + 1.0, min(40.0, cfg.max_range_m)))
            fa_vel = float(self._rng.uniform(-6.0, 8.0))
            fa_angle = (
                float(self._rng.uniform(-cfg.blindspot_max_abs_angle_deg, cfg.blindspot_max_abs_angle_deg))
                if cfg.emit_angle
                else None
            )
            targets.append(
                RadarTargetMeasurement(
                    timestamp=measurement_ts,
                    target_id=None,
                    distance_m=fa_dist,
                    radial_velocity_mps=fa_vel,
                    direction=_classify_direction(fa_vel),
                    angle_deg=fa_angle,
                    signal_quality=float(self._rng.uniform(10.0, 45.0))
                    if cfg.emit_signal_quality
                    else None,
                    measurement_valid=True,
                    source_mode=SourceMode.SIMULATED,
                    raw_packet_reference=f"SIMULATED:FRAME_{step}_FALSE_ALARM",
                    simulated_metadata={
                        "label": "SIMULATED",
                        "is_false_alarm": True,
                        "true_target_id": None,
                    },
                )
            )

        # 7. Inject explicit invalid target measurement on configured steps
        if step in self._scenario.invalid_measurement_steps:
            targets.append(
                RadarTargetMeasurement(
                    timestamp=measurement_ts,
                    target_id=None,
                    distance_m=-5.0,
                    radial_velocity_mps=math.nan,
                    direction=MotionDirection.UNKNOWN,
                    angle_deg=None,
                    signal_quality=0.0,
                    measurement_valid=False,
                    source_mode=SourceMode.SIMULATED,
                    raw_packet_reference=f"SIMULATED:FRAME_{step}_INVALID_MEAS",
                    simulated_metadata={
                        "label": "SIMULATED",
                        "is_false_alarm": False,
                        "injected_invalid": True,
                    },
                )
            )

        return RadarFrame(
            frame_id=step,
            timestamp=measurement_ts,
            source_mode=SourceMode.SIMULATED,
            targets=targets,
            status=frame_status,
            is_valid=frame_valid,
            fault_reason=fault_reason,
            raw_packet_reference=f"SIMULATED:FRAME_{step}",
            measurement_delay_s=delay_s,
            simulated_ground_truth=ground_truth,
        )

