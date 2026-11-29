"""Configuration dataclasses, YAML loader, and structured logging setup."""

from __future__ import annotations

from dataclasses import dataclass, field
from datetime import datetime, timezone
import logging
from logging.handlers import RotatingFileHandler
from pathlib import Path
from typing import Any, Optional

import yaml

from radar.radar_interface import RadarConfigurationError
from radar.radar_models import SourceMode


DEFAULT_CONFIG_PATH = Path(__file__).resolve().parent.parent / "config" / "settings.yaml"


@dataclass
class LoggingConfig:
    """Configuration for rotating structured application logs."""

    level: str = "INFO"
    log_dir: str = "data/logs"
    max_bytes: int = 1_048_576
    backup_count: int = 5
    console_enabled: bool = True

    def validate(self) -> None:
        valid_levels = {"DEBUG", "INFO", "WARNING", "ERROR", "CRITICAL"}
        if self.level.upper() not in valid_levels:
            raise RadarConfigurationError(f"Unsupported logging level: {self.level}")
        if self.max_bytes <= 0:
            raise RadarConfigurationError("logging.max_bytes must be > 0")
        if self.backup_count < 0:
            raise RadarConfigurationError("logging.backup_count must be >= 0")


@dataclass
class SerialConfig:
    """UART configuration for HLK-LD2451 hardware mode (verified in Phase 4)."""

    port: str = "COM3"
    baudrate: int = 115200
    bytesize: int = 8
    parity: str = "N"
    stopbits: int = 1
    timeout_s: float = 0.2
    reconnect_interval_s: float = 1.0
    stale_threshold_s: float = 0.5
    hardware_protocol_verified: bool = False

    def validate(self) -> None:
        if not self.port:
            raise RadarConfigurationError("serial.port must not be empty")
        if self.baudrate <= 0:
            raise RadarConfigurationError("serial.baudrate must be > 0")
        if self.timeout_s <= 0:
            raise RadarConfigurationError("serial.timeout_s must be > 0")
        if self.reconnect_interval_s <= 0:
            raise RadarConfigurationError("serial.reconnect_interval_s must be > 0")
        if self.stale_threshold_s <= 0:
            raise RadarConfigurationError("serial.stale_threshold_s must be > 0")


@dataclass
class SimulationConfig:
    """Parameters governing synthetic radar simulation and fault injection."""

    update_rate_hz: float = 10.0
    default_scenario: str = "single_approaching"
    random_seed: int = 42
    distance_noise_std_m: float = 0.25
    velocity_noise_std_mps: float = 0.35
    angle_noise_std_deg: float = 1.0
    missed_detection_prob: float = 0.0
    false_detection_prob: float = 0.0
    measurement_delay_s: float = 0.0
    temporary_outage_prob: float = 0.0
    stale_threshold_s: float = 0.5
    min_range_m: float = 0.5
    max_range_m: float = 100.0
    max_targets: int = 8
    blindspot_min_m: float = 1.5
    blindspot_max_m: float = 15.0
    blindspot_max_abs_angle_deg: float = 15.0
    emit_angle: bool = True
    emit_signal_quality: bool = True

    def validate(self) -> None:
        if self.update_rate_hz <= 0:
            raise RadarConfigurationError("simulation.update_rate_hz must be > 0")
        for name in (
            "distance_noise_std_m",
            "velocity_noise_std_mps",
            "angle_noise_std_deg",
            "measurement_delay_s",
        ):
            if getattr(self, name) < 0:
                raise RadarConfigurationError(f"simulation.{name} must be >= 0")
        for name in (
            "missed_detection_prob",
            "false_detection_prob",
            "temporary_outage_prob",
        ):
            val = getattr(self, name)
            if not 0.0 <= val <= 1.0:
                raise RadarConfigurationError(
                    f"simulation.{name} must be within [0.0, 1.0], got {val}"
                )
        if self.stale_threshold_s <= 0:
            raise RadarConfigurationError("simulation.stale_threshold_s must be > 0")
        if self.min_range_m < 0 or self.max_range_m <= self.min_range_m:
            raise RadarConfigurationError(
                "simulation range bounds require 0 <= min_range_m < max_range_m"
            )
        if self.max_targets <= 0:
            raise RadarConfigurationError("simulation.max_targets must be > 0")
        if self.blindspot_min_m < 0 or self.blindspot_max_m <= self.blindspot_min_m:
            raise RadarConfigurationError(
                "simulation blindspot bounds require 0 <= blindspot_min_m < blindspot_max_m"
            )
        if self.blindspot_max_abs_angle_deg <= 0:
            raise RadarConfigurationError("simulation.blindspot_max_abs_angle_deg must be > 0")


@dataclass
class RadarSystemConfig:
    """Top-level configuration container for BLINDSPOT AI."""

    mode: SourceMode = SourceMode.SIMULATED
    simulation: SimulationConfig = field(default_factory=SimulationConfig)
    serial: SerialConfig = field(default_factory=SerialConfig)
    logging: LoggingConfig = field(default_factory=LoggingConfig)

    def validate(self) -> None:
        if not isinstance(self.mode, SourceMode):
            self.mode = SourceMode(self.mode)
        self.simulation.validate()
        self.serial.validate()
        self.logging.validate()


def _build_dataclass(cls: type[Any], data: Optional[dict[str, Any]]) -> Any:
    if not data:
        return cls()
    valid_keys = {f for f in cls.__dataclass_fields__}
    unknown = set(data.keys()) - valid_keys
    if unknown:
        raise RadarConfigurationError(
            f"Unknown configuration keys for {cls.__name__}: {sorted(unknown)}"
        )
    return cls(**data)


def load_settings(config_path: Optional[str | Path] = None) -> RadarSystemConfig:
    """Load and validate RadarSystemConfig from a YAML file.

    Args:
        config_path: Path to YAML settings file. Defaults to config/settings.yaml.

    Raises:
        RadarConfigurationError: If file cannot be read or contains invalid values.
    """
    path = Path(config_path) if config_path is not None else DEFAULT_CONFIG_PATH
    if not path.exists():
        raise RadarConfigurationError(f"Configuration file not found: {path}")

    try:
        with path.open("r", encoding="utf-8") as handle:
            raw = yaml.safe_load(handle) or {}
    except (OSError, yaml.YAMLError) as exc:
        raise RadarConfigurationError(f"Failed to parse configuration {path}: {exc}") from exc

    if not isinstance(raw, dict):
        raise RadarConfigurationError("Top-level YAML configuration must be a mapping")

    raw_mode = raw.get("mode", SourceMode.SIMULATED.value)
    try:
        mode = SourceMode(str(raw_mode).upper())
    except ValueError as exc:
        raise RadarConfigurationError(f"Invalid radar mode: {raw_mode}") from exc

    sim_cfg = _build_dataclass(SimulationConfig, raw.get("simulation"))
    serial_cfg = _build_dataclass(SerialConfig, raw.get("serial"))
    log_cfg = _build_dataclass(LoggingConfig, raw.get("logging"))

    cfg = RadarSystemConfig(
        mode=mode,
        simulation=sim_cfg,
        serial=serial_cfg,
        logging=log_cfg,
    )
    cfg.validate()
    return cfg


def configure_logging(
    logging_config: LoggingConfig,
    run_name: str = "blindspot_ai",
    base_dir: Optional[str | Path] = None,
) -> logging.Logger:
    """Configure structured rotating file and console logging.

    Args:
        logging_config: Validated LoggingConfig instance.
        run_name: Prefix for the timestamped log filename.
        base_dir: Optional workspace root used to resolve relative log_dir.

    Returns:
        Configured root package logger ('blindspot_ai').
    """
    logging_config.validate()
    root_dir = Path(base_dir) if base_dir is not None else Path(__file__).resolve().parent.parent
    log_dir = Path(logging_config.log_dir)
    if not log_dir.is_absolute():
        log_dir = root_dir / log_dir
    log_dir.mkdir(parents=True, exist_ok=True)

    timestamp = datetime.now(timezone.utc).strftime("%Y%m%d_%H%M%S")
    log_file = log_dir / f"{run_name}_{timestamp}.log"

    logger = logging.getLogger("blindspot_ai")
    logger.setLevel(getattr(logging, logging_config.level.upper()))
    logger.propagate = False

    # Clear existing handlers on explicit reconfiguration to avoid duplicates.
    for handler in list(logger.handlers):
        handler.close()
        logger.removeHandler(handler)

    formatter = logging.Formatter(
        fmt="%(asctime)s | %(levelname)s | %(name)s | %(message)s",
        datefmt="%Y-%m-%dT%H:%M:%S%z",
    )

    file_handler = RotatingFileHandler(
        log_file,
        maxBytes=logging_config.max_bytes,
        backupCount=logging_config.backup_count,
        encoding="utf-8",
    )
    file_handler.setFormatter(formatter)
    logger.addHandler(file_handler)

    if logging_config.console_enabled:
        stream_handler = logging.StreamHandler()
        stream_handler.setFormatter(formatter)
        logger.addHandler(stream_handler)

    return logger

