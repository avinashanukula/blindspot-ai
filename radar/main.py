"""CLI entry point for BLINDSPOT AI — Standalone mmWave Radar Subsystem."""

from __future__ import annotations

import argparse
from pathlib import Path
import subprocess
import sys

from blindspot.risk_assessment import RiskAssessmentEngine
from blindspot.warning_engine import SimulatedBuzzer, WarningEngine
from blindspot.zone_configuration import load_zone_config
from blindspot.zone_detection import ZoneOccupancyEngine
from evaluation.benchmark_runner import run_benchmark_suite
from processing.target_processing import TargetProcessor
from radar.esp32_bridge import ESP32JsonBridgeDriver
from radar.radar_config import configure_logging, load_settings
from radar.radar_interface import RadarConnectionError, RadarInterface
from radar.radar_serial import HLKLD2451SerialDriver
from radar.radar_simulator import RadarSimulator
from radar.radar_tracker import TargetTracker


def run_simulation_cli(scenario: str, seed: int, steps: int) -> int:
    """Run simulation pipeline in CLI and print per-step summary."""
    cfg = load_settings()
    configure_logging(cfg.logging, run_name="sim_cli")
    zone_cfg = load_zone_config()

    sim = RadarSimulator(config=cfg.simulation, scenario=scenario, seed=seed)
    processor = TargetProcessor()
    tracker = TargetTracker()
    zone_engine = ZoneOccupancyEngine(zone_cfg)
    risk_engine = RiskAssessmentEngine()
    warning_engine = WarningEngine(buzzer=SimulatedBuzzer())

    with sim:
        for _ in range(steps):
            frame = sim.read_frame()
            proc = processor.process_frame(frame)
            trk = tracker.update(proc)
            bs = zone_engine.evaluate(trk)
            risk = risk_engine.evaluate(bs, trk)
            warn = warning_engine.update(risk)
            print(
                f"[{frame.source_mode.value}] t={frame.timestamp:5.2f}s | "
                f"status={frame.status.value:14s} | tracks={len(trk.tracks)} | "
                f"risk={risk.overall_risk.name:9s} | warn={warn.warning_type.value}"
            )
    return 0


def run_hardware_cli(port: str, baudrate: int, steps: int, esp32_json: bool = False) -> int:
    """Attempt live HLK-LD2451 or ESP32 bridge acquisition (HARDWARE-UNVERIFIED)."""
    cfg = load_settings()
    cfg.serial.port = port
    cfg.serial.baudrate = baudrate
    configure_logging(cfg.logging, run_name="esp32_cli" if esp32_json else "hw_cli")

    driver: RadarInterface = (
        ESP32JsonBridgeDriver(serial_config=cfg.serial)
        if esp32_json
        else HLKLD2451SerialDriver(serial_config=cfg.serial)
    )
    try:
        driver.connect()
    except RadarConnectionError as exc:
        print(f"Hardware connection error: {exc}", file=sys.stderr)
        return 1

    try:
        for _ in range(steps):
            frame = driver.read_frame()
            print(
                f"[{frame.source_mode.value}] t={frame.timestamp:5.2f}s | "
                f"status={frame.status.value} | valid={frame.is_valid} | "
                f"targets={len(frame.targets)}"
            )
    finally:
        driver.disconnect()
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(
        description="BLINDSPOT AI — Standalone mmWave Radar Blind-Spot Subsystem"
    )
    parser.add_argument(
        "--mode",
        choices=["sim", "hardware", "esp32", "benchmark", "dashboard"],
        default="sim",
        help="Execution mode",
    )
    parser.add_argument("--scenario", default="entering_blindspot", help="Simulator scenario")
    parser.add_argument("--seed", type=int, default=42, help="Deterministic RNG seed")
    parser.add_argument("--steps", type=int, default=30, help="Number of frames to process")
    parser.add_argument("--port", default="COM3", help="UART port for hardware mode")
    parser.add_argument("--baudrate", type=int, default=115200, help="UART baudrate")
    parser.add_argument(
        "--split",
        choices=["EVALUATION", "TUNING"],
        default="EVALUATION",
        help="Dataset split for benchmark mode",
    )
    args = parser.parse_args()

    if args.mode == "sim":
        return run_simulation_cli(args.scenario, args.seed, args.steps)
    if args.mode == "hardware":
        return run_hardware_cli(args.port, args.baudrate, args.steps, esp32_json=False)
    if args.mode == "esp32":
        return run_hardware_cli(args.port, args.baudrate, args.steps, esp32_json=True)
    if args.mode == "benchmark":
        summaries, paths = run_benchmark_suite(dataset_split=args.split, save_reports=True)
        for s in summaries:
            print(
                f"{s.scenario_name:26s} | TP={s.tp:3d} FP={s.fp:3d} FN={s.fn:3d} | "
                f"Pd={s.detection_probability if s.detection_probability is not None else 'N/A'} | "
                f"F1={s.f1_score if s.f1_score is not None else 'N/A'} | "
                f"FAR/hr={s.false_alarm_rate_per_hour}"
            )
        print("Saved reports:", {k: str(v) for k, v in paths.items()})
        return 0

    app_path = Path(__file__).resolve().parent / "dashboard" / "app.py"
    return subprocess.call([sys.executable, "-m", "streamlit", "run", str(app_path)])


if __name__ == "__main__":
    raise SystemExit(main())

