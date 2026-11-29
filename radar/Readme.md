# 1. BLINDSPOT AI — Standalone mmWave Radar Subsystem

> **Build Status:** Phases 1–9 Complete (`SIMULATED` pipeline & evaluation verified; physical HLK-LD2451 integration **HARDWARE-UNVERIFIED** pending bench testing).  
> **Hardware Target:** Hi-Link HLK-LD2451 (24 GHz mmWave Radar Sensor)  
> **Strict Scope:** Standalone mmWave radar blind-spot detection prototype for heavy vehicles (trucks and buses). **Zero camera, YOLO, computer vision, or camera-radar fusion.**

---

## Implementation Status Matrix

| Subsystem / Feature | Status | Implementation |
| :--- | :--- | :--- |
| Architecture & documentation | **IMPLEMENTED** | [docs/system_architecture.md](docs/system_architecture.md), [docs/mathematical_model.md](docs/mathematical_model.md), [docs/radar_hardware_setup.md](docs/radar_hardware_setup.md), [docs/testing_methodology.md](docs/testing_methodology.md), [docs/limitations.md](docs/limitations.md) |
| Data models & configuration | **IMPLEMENTED** | `radar/radar_models.py`, `radar/radar_config.py`, `radar/radar_interface.py`, `config/settings.yaml` |
| Mode A: Synthetic simulator | **IMPLEMENTED / SIMULATED** | `radar/radar_simulator.py` (14 repeatable seeded scenarios) |
| Validation, processing, filtering & tracking | **IMPLEMENTED** | `processing/*.py`, `radar/radar_filter.py` (Alpha-Beta & Kalman), `radar/radar_tracker.py` |
| Mode B: HLK-LD2451 UART & decoder | **IMPLEMENTED / HARDWARE-UNVERIFIED** | `radar/radar_protocol.py`, `radar/radar_decoder.py`, `radar/radar_serial.py` (verified on V1.03 packets & mocked serial; live sensor bench test pending) |
| ESP32 firmware & JSON/binary bridge | **IMPLEMENTED / HARDWARE-UNVERIFIED** | `esp32/ld2451_blindspot_node/`, `radar/esp32_bridge.py`, [docs/esp32_integration.md](docs/esp32_integration.md) |
| Heavy-vehicle blind-spot zones | **IMPLEMENTED** | `config/radar_zones.yaml`, `blindspot/zone_configuration.py`, `blindspot/zone_detection.py` |
| Risk & warning engine | **IMPLEMENTED** | `blindspot/safety_rules.py`, `blindspot/risk_assessment.py`, `blindspot/warning_engine.py` |
| Streamlit dashboard & export | **IMPLEMENTED** | `dashboard/app.py`, `radar_visualization.py`, `target_display.py`, `warning_display.py`, `performance_display.py` |
| Evaluation & benchmarking | **IMPLEMENTED** | `radar/mathematical_model.py`, `evaluation/*.py`, `main.py` |

---

## 2. Project Overview

**BLINDSPOT AI** is a modular Python software subsystem for heavy-vehicle (truck and bus) blind-spot monitoring using the **Hi-Link HLK-LD2451** 24 GHz mmWave radar sensor. It decouples sensor acquisition from processing, zone detection, risk scoring, warning management, visualization, and formal ground-truth benchmarking behind a unified SI-unit `RadarInterface` supporting **Mode A (`SIMULATED`)** and **Mode B (`HARDWARE`)**.

## 3. Problem Statement

Heavy commercial vehicles suffer from large lateral and rear-side blind spots during lane changes, merges, and turns. Developing blind-spot software before hardware delivery requires a physically honest, repeatable simulator alongside a hardware UART driver that strictly respects what the chosen 24 GHz radar actually measures—without fabricating coordinates, raw ADC capabilities, or unverified safety claims.

## 4. Project Objectives

1. Provide a hardware-independent **Mode A (`SIMULATED`)** environment covering nominal motion, multi-target scenes, dropouts, clutter, delays, disconnections, and frame faults.
2. Provide a separated **Mode B (`HARDWARE`)** UART driver and stateful binary decoder aligned with the official HLK-LD2451 V1.03 documentation.
3. Enforce SI units internally, validated filtering/tracking, observability-restricted blind-spot zones, fail-safe risk/warning state machines, an interactive Streamlit dashboard, and rigorous ground-truth evaluation metrics.

## 5. Scope and Exclusions

- **Included:** Standalone 24 GHz mmWave radar acquisition, binary protocol decoding, SI validation, Alpha-Beta/Kalman filtering, multi-target tracking, heavy-vehicle blind-spot zone occupancy, TTC/rule-based risk scoring, driver-assistance warning logic, Streamlit telemetry dashboard, and automated benchmarking.
- **Strictly Excluded:** Camera software, YOLO, image/video processing, computer vision, camera-radar fusion, and vehicle actuation (braking, steering, or throttle control).

## 6. Hardware Information

- **Sensor:** Hi-Link **HLK-LD2451** 24.00–24.25 GHz FMCW vehicle status radar module
- **Primary Manual Verified:** `HLK-LD2451 车辆状态检测模组说明书 V1.03` (2024-08-21) — `https://h.hlktech.com/download/HLK-LD2451-24G/1/HLK-LD2451使用手册_V1.03%20.pdf`
- **Verified Specifications:** `DC 5 V` (`> 200 mA`, `107 mA` avg), `3.3 V` TTL UART (`115200 bps`, `8N1`, little-endian), `100 ms` active / `1 s` idle output period, max range `100 m`, horizontal FOV `±15°`, vertical FOV `±7°`, sweep bandwidth `< 200 MHz`.
- **Not Documented / Unavailable:** Exact bandwidth $B$, chirp slope $S$, measurement precision, max simultaneous target count (marked `UNKNOWN / NOT DOCUMENTED`); raw ADC/IQ samples, beat frequencies, and 3D point clouds are **NOT EXPOSED**.
- **Verification Status:** **HARDWARE-UNVERIFIED** until tested with a physical HLK-LD2451 module.

## 7. System Architecture

The software separates acquisition (`RadarSimulator` / `HLKLD2451SerialDriver` + `HLKLD2451Decoder`), kinematic processing (`TargetProcessor`), state estimation (`TargetTracker` + `AlphaBetaFilter`/`ConstantVelocityKalmanFilter`), spatial observability (`ZoneOccupancyEngine`), safety decisioning (`RiskAssessmentEngine` + `WarningEngine`), visualization (`dashboard/app.py`), and offline benchmarking (`evaluation/`). See [docs/system_architecture.md](docs/system_architecture.md).

## 8. Software Architecture Diagram

```mermaid
flowchart TB
    CLI["main.py (CLI / Launcher)"]
    CFG["radar_config.py + settings.yaml / radar_zones.yaml"]

    subgraph Acq["Acquisition Layer (RadarInterface)"]
        SIM["radar_simulator.py (Mode A: SIMULATED)"]
        SER["radar_serial.py (Mode B: UART)"]
        DEC["radar_decoder.py + radar_protocol.py"]
        SER --> DEC
    end

    subgraph Proc["Processing & Tracking Layer"]
        VAL["processing/ (validation, distance, velocity, direction)"]
        FLT["radar_filter.py (Alpha-Beta / Kalman)"]
        TRK["radar_tracker.py (Gated Association & Lifecycle)"]
        VAL --> FLT --> TRK
    end

    subgraph Decision["Blind-Spot & Warning Layer"]
        ZON["zone_configuration.py + zone_detection.py"]
        RSK["risk_assessment.py + safety_rules.py"]
        WRN["warning_engine.py (Hysteresis & BuzzerInterface)"]
        ZON --> RSK --> WRN
    end

    subgraph Out["Dashboard & Evaluation"]
        DSH["dashboard/app.py (Streamlit + Plotly + CSV/JSON)"]
        EVL["evaluation/ (1-to-1 Matching, Metrics, Wilson CI, Reports)"]
    end

    CLI --> Acq
    CFG --> Acq
    CFG --> Decision
    Acq --> VAL
    TRK --> ZON
    WRN --> DSH
    TRK --> EVL
    WRN --> EVL
```

## 9. Data Flow Diagram

```mermaid
flowchart LR
    RAW["UART Bytes or Synthetic Target Specs"] --> FRAME["RadarFrame (SI units, source_mode tag)"]
    FRAME --> PFRAME["ProcessedFrame (valid_targets, rejected_targets, stale/fault flags)"]
    PFRAME --> TFRAME["TrackingFrameResult (SOFTWARE_ASSIGNED_TRACK_IDs)"]
    TFRAME --> BFRAME["BlindSpotFrameResult (available/unavailable zones, 2D or range-only)"]
    BFRAME --> RFRAME["FrameRiskAssessment (SAFE..CRITICAL or UNCERTAIN)"]
    RFRAME --> WDEC["WarningDecision (Visual, BuzzerPattern, Event Log)"]
    WDEC --> UI["Streamlit Dashboard / CLI / CSV & JSON Export"]
```

## 10. Hardware and Software Requirements

- **Software:** Python 3.10+ (verified on Python 3.13.14), `numpy`, `pandas`, `scipy`, `PyYAML`, `pyserial`, `streamlit`, `plotly`, `pytest`.
- **Hardware (Optional — Mode B only):** Hi-Link HLK-LD2451 module, 5 V (`> 200 mA`) power source, 3.3 V TTL USB-UART adapter. Mode A runs without any physical hardware.

## 11. Repository Structure

```text
radar-software/
├── radar/                  # Models, interface, config, simulator, filter, tracker, protocol, decoder, serial, math
├── processing/             # Validation, distance, velocity, direction, target_processing
├── blindspot/              # Zone config, zone detection, safety rules, risk assessment, warning engine
├── evaluation/             # Ground truth, matching, accuracy, FAR, latency, Wilson CI, benchmark runner, reports
├── dashboard/              # Streamlit app, Plotly top-view & charts, target/warning/performance displays
├── tests/                  # 11 pytest suites (59 tests)
├── config/                 # settings.yaml, radar_zones.yaml
├── data/
│   ├── sample_data/        # sample_ground_truth_eval.csv
│   ├── logs/               # Rotating runtime logs
│   └── evaluation_results/ # Generated CSV/JSON benchmark reports
├── docs/                   # system_architecture, radar_hardware_setup, mathematical_model, testing_methodology, limitations
├── main.py                 # CLI entry point
├── requirements.txt
└── README.md
```

## 12. Installation Instructions

```powershell
git clone <repository-url>
cd "radar-software"
```

## 13. Virtual Environment Setup

```powershell
py -3.13 -m venv .venv
.\.venv\Scripts\Activate.ps1
```

## 14. Dependency Installation

```powershell
pip install -r requirements.txt
```

## 15. Running Simulation Mode

```powershell
py -3.13 main.py --mode sim --scenario entering_blindspot --steps 35 --seed 42
```

## 16. Running Hardware Mode

```powershell
py -3.13 main.py --mode hardware --port COM3 --baudrate 115200 --steps 20
```

> Note: Mode B is **HARDWARE-UNVERIFIED** until bench-tested on a live HLK-LD2451 sensor.

## 17. Radar Wiring and UART Configuration

Connect `VIN` → `5 V (>200 mA)`, `GND` → `GND`, `TX` → USB-UART `RX`, `RX` → USB-UART `TX` (**3.3 V TTL only**), baud `115200`, `8N1`. Full pinout and shielding guidelines are in [docs/radar_hardware_setup.md](docs/radar_hardware_setup.md).

## 18. Protocol Decoder Explanation

`radar/radar_protocol.py` defines HLK-LD2451 V1.03 binary constants (`F4 F3 F2 F1` header, 2-byte little-endian payload length, `F8 F7 F6 F5` tail, no CRC/checksum). `radar/radar_decoder.py` (`HLKLD2451Decoder`) consumes arbitrary UART byte chunks, skips leading garbage, waits for partial frames, rejects implausible payload lengths or invalid tails as `INVALID_PACKET`, converts `angle_raw - 0x80` deg and `speed_kmh / 3.6` m/s signed by direction (`0x01` approaching `+`, `0x00` receding `-`), and leaves `target_id=None`.

```mermaid
sequenceDiagram
    participant Sensor as HLK-LD2451 UART
    participant Serial as HLKLD2451SerialDriver
    participant Decoder as HLKLD2451Decoder
    participant Downstream as TargetProcessor

    Sensor->>Serial: Raw byte stream (115200 8N1)
    Serial->>Decoder: feed(chunk, timestamp_s)
    alt Valid Frame (F4F3F2F1 ... F8F7F6F5)
        Decoder-->>Serial: RadarFrame(VALID, HARDWARE, targets)
    else Incomplete Timeout
        Serial->>Decoder: flush_partial(timestamp_s)
        Decoder-->>Serial: RadarFrame(PARTIAL_FRAME, is_valid=False)
    else Corrupt Header/Length/Tail
        Decoder-->>Serial: RadarFrame(INVALID_PACKET, is_valid=False)
    else SerialException
        Serial-->>Downstream: RadarFrame(DISCONNECTED, is_valid=False)
    end
    Serial->>Downstream: RadarFrame (SI units)
```

## 19. Data Model Explanation

`radar/radar_models.py` standardizes `RadarTargetMeasurement` (`timestamp`, `target_id`, `distance_m`, `radial_velocity_mps`, `direction`, `angle_deg`, `signal_quality`, `measurement_valid`, `source_mode`, `raw_packet_reference`, `simulated_metadata`) and `RadarFrame` (`frame_id`, `timestamp`, `source_mode`, `targets`, `status`, `is_valid`, `fault_reason`, `simulated_ground_truth`). All internal units are SI (`m`, `m/s`, `s`, `deg`).

## 20. Target Filtering

`radar/radar_filter.py` implements a configurable `AlphaBetaFilter` (default $\alpha=0.45, \beta=0.15$) and an optional 2-state `ConstantVelocityKalmanFilter` over state $[R, \dot{R}]^T$, where $\dot{R} = -V_c$ so positive `closing_speed_mps` means approaching.

## 21. Target Tracking

`radar/radar_tracker.py` (`TargetTracker`) performs gated 1-to-1 nearest-neighbor association (`distance`, optional `velocity`, optional `angle`) and assigns **software-only** `track_id` values (`id_origin="SOFTWARE_ASSIGNED_TRACK_ID"`).

```mermaid
flowchart TD
    IN["ProcessedFrame"] --> CHK{"frame.is_valid?"}
    CHK -- No --> COASTALL["Coast all tracks + mark measurement_stale=True"]
    CHK -- Yes --> PRED["Predict active tracks to timestamp"]
    PRED --> ASSOC["Gated 1-to-1 Association"]
    ASSOC --> HIT["Matched: Filter update, hits++, status=CONFIRMED if hits>=min_hits"]
    ASSOC --> MISS["Unmatched track: predict_only, missed++, COASTING"]
    ASSOC --> NEW["Unmatched detection: Create TENTATIVE track"]
    COASTALL --> PRUNE["Delete tracks > max_missed_frames or track_timeout_s"]
    MISS --> PRUNE
```

## 22. Blind-Spot Zone Configuration

`config/radar_zones.yaml` defines heavy-vehicle dimensions (`12.0 m × 2.5 m`), sensor mount `(x_m, y_m, yaw_deg)`, and `LEFT_SIDE` / `RIGHT_SIDE` / `REAR_SIDE` / `CUSTOM` regions. `evaluate_zone_support()` checks physical FOV wedge overlap (`±15°`) and automatically marks unobservable regions `UNAVAILABLE`. When `angle_supported=False`, lateral $(x_v, y_v)$ transforms are disabled (`None`) and only mounted-side radial range checks run (`RANGE_ONLY_LIMITED`).

## 23. Risk Assessment

`blindspot/risk_assessment.py` (`RiskAssessmentEngine`) evaluates `SAFE`, `LOW`, `MEDIUM`, `HIGH`, `CRITICAL`, and `UNCERTAIN` using configurable prototype distance and TTC rules in `blindspot/safety_rules.py`. Invalid, disconnected, or stale measurements map strictly to `RiskLevel.UNCERTAIN` and never silently become `SAFE`.

## 24. Warning Engine

`blindspot/warning_engine.py` (`WarningEngine`) applies activation persistence (`0.3 s`), immediate emergency activation (`CRITICAL` → `EMERGENCY`), release hysteresis (`0.8 s`), prioritization, duplicate suppression, `STALE_DATA` / `SENSOR_FAULT` alerts, event logging, and an abstract `BuzzerInterface`.

```mermaid
flowchart TD
    R["FrameRiskAssessment"] --> REL{"Reliability == CONFIDENT?"}
    REL -- Stale --> WST["STALE_DATA Warning (FAULT_TONE)"]
    REL -- Fault/Invalid --> WFLT["SENSOR_FAULT Warning (FAULT_TONE)"]
    REL -- Confident --> LVL{"Risk Level"}
    LVL -- CRITICAL --> EM["Immediate EMERGENCY Warning"]
    LVL -- HIGH/MED/LOW --> PER{"Elapsed >= persistence_time_s?"}
    PER -- Yes --> ACT["Activate / Escalate Warning (Suppress Duplicates)"]
    PER -- No --> HOLD["Hold previous state"]
    LVL -- SAFE --> CLR{"Clear >= release_time_s?"}
    CLR -- Yes --> RELW["Release Warning -> CLEAR"]
    CLR -- No --> HOLD
```

## 25. Dashboard Usage

```powershell
py -3.13 -m streamlit run dashboard/app.py
```

The Streamlit UI displays system health cards, `SIMULATED` / `HARDWARE-UNVERIFIED` banners, top-view heavy-vehicle schematic (with active vs `UNAVAILABLE` zones and range-only arcs), active track table (`m/s` or `km/h`), warning log, telemetry charts, Phase 8 evaluation metrics, and CSV/JSON export buttons.

## 26. Simulator Scenarios

`RadarSimulator` supports 14 deterministic seeded scenarios: `empty_road`, `single_approaching`, `single_departing`, `entering_blindspot`, `leaving_blindspot`, `multiple_targets`, `temporary_disappearance`, `noisy_measurements`, `false_detections`, `sensor_disconnection`, `stale_measurement`, `rapidly_changing_distance`, `invalid_packet`, and `partial_serial_frame`.

## 27. Evaluation Methodology

`evaluation/` implements 1-to-1 `linear_sum_assignment` ground-truth matching, strict `TUNING` vs `EVALUATION` split separation, explicit negative evaluation unit checks for `TN`/`Accuracy`, range/velocity MAE/RMSE/Bias, grouped false warning episode `FAR/hr`, zone-entry `Latency (ms)`, and 95% Wilson confidence intervals. See [docs/testing_methodology.md](docs/testing_methodology.md).

```mermaid
flowchart LR
    GT["GroundTruthDataset (TUNING or EVALUATION)"] --> ALIGN["Frame Alignment"]
    SIM["Pipeline Outputs (Tracks & Warnings)"] --> ALIGN
    ALIGN --> MATCH["1-to-1 Gated Assignment (TP, FP, FN, valid TN)"]
    MATCH --> MET["Pd, Precision, F1, Accuracy, MAE, RMSE, Bias, Wilson 95% CI"]
    SIM --> EVT["Grouped False Alarms (FAR/hr) & Zone Entry Latency (ms)"]
    MET --> REP["CSV / JSON Reports (data/evaluation_results/)"]
    EVT --> REP
```

## 28. Testing Instructions

```powershell
py -3.13 -m pytest -v tests
```

## 29. Troubleshooting

- **`py` vs `python` on Windows:** Use `py -3.13` if `python` points to an inactive Windows Store alias.
- **Hardware port busy/missing:** Verify COM port in Device Manager and ensure 3.3 V TTL adapter drivers are installed; Mode B fails safely with `RadarConnectionError`.
- **Zone marked `UNAVAILABLE`:** Check `sensor_mount.yaw_deg`, `mounted_side`, and `angle_supported` in `config/radar_zones.yaml`.

## 30. Known Limitations

See [docs/limitations.md](docs/limitations.md): physical hardware integration is **HARDWARE-UNVERIFIED**, raw ADC/chirp data and report-frame checksums do not exist on HLK-LD2451, UART outputs are integer-quantized (`1 m`, `1 km/h`, `1°`), elevation is unobservable, and single-side mounting cannot cover opposite flanks.

## 31. Future Improvements

1. Bench-test and calibrate against a physical HLK-LD2451 unit and synchronized RTK-GPS ground truth.
2. Add multi-sensor fusion (left + right + rear HLK-LD2451 units) on separate UART ports.
3. Incorporate ego vehicle speed/turn-signal CAN read-only telemetry (no actuation) to refine zone activation.

## 32. Safety Disclaimer

**PROTOTYPE RESEARCH SOFTWARE ONLY.** This subsystem is not ISO 26262 / UNECE R151 certified, default thresholds are unvalidated prototype parameters, simulated results are never physical hardware performance, and the software must **never** be connected to braking, steering, or throttle actuators.

---

## Mathematical Reference Summary

Full derivations and all 9 documentation fields per formula are in [docs/mathematical_model.md](docs/mathematical_model.md).

- **A. General Radar Theory:** $\lambda = \frac{c}{f_c}$ ($\approx 0.01243\text{ m}$ at $24.125\text{ GHz}$); $v_r = \frac{\lambda f_D}{2}$.
- **B. Implemented Using Actual HLK-LD2451 Output:** $V_c = V_{\text{ego}} - V_{\text{target}}$ (or direct sensor closing speed); $TTC = \frac{D}{V_c}$ ($V_c > 0$, fresh, in-zone); Alpha-Beta filter ($\hat{x}_{k|k-1}=\hat{x}_{k-1}+\Delta t\hat{v}_{k-1}$, $r_k=z_k-\hat{x}_{k|k-1}$, $\hat{x}_k=\hat{x}_{k|k-1}+\alpha r_k$, $\hat{v}_k=\hat{v}_{k-1}+\frac{\beta}{\Delta t}r_k$); Linear Kalman filter; 2D polar-to-vehicle transform.
- **C. Simulation Only:** Constant-acceleration / sinusoidal target kinematics and Gaussian sensor noise.
- **D. Requiring Independent Ground Truth:** $e_i = R_{\text{meas},i} - R_{\text{act},i}$, $MAE$, $RMSE$, $Bias$, $P_d = \frac{TP}{TP+FN}$, $Precision = \frac{TP}{TP+FP}$, $Recall = \frac{TP}{TP+FN}$, $F1 = \frac{2PR}{P+R}$, $Accuracy = \frac{TP+TN}{TP+TN+FP+FN}$ (valid negative units only), $FAR = \frac{\text{False warning events}}{\text{Hours}}$, $\text{Latency} = (t_{\text{warning}} - t_{\text{entry}})\times 1000\text{ ms}$, Wilson 95% CI.
- **E. Not Supported by HLK-LD2451 Output:** $\Delta R = \frac{c}{2B}$ (exact $B$ undocumented) and $R = \frac{c f_b}{2S}$ ($f_b, S$ not exposed).

---

## Developer Guide

- **Module communication:** Every stage passes typed dataclasses (`RadarFrame` → `ProcessedFrame` → `TrackingFrameResult` → `BlindSpotFrameResult` → `FrameRiskAssessment` → `WarningDecision`).
- **Add a simulator scenario:** Register a new `ScenarioDefinition` in `build_predefined_scenarios()` inside `radar/radar_simulator.py`.
- **Add a new radar sensor / serial protocol:** Implement `RadarInterface` (`radar/radar_interface.py`) emitting SI `RadarFrame` objects, and isolate byte framing in a decoder module like `radar/radar_decoder.py`.
- **Add a detection zone / change risk thresholds:** Edit `config/radar_zones.yaml` or construct `RiskRuleConfig` / `WarningRuleConfig` in `blindspot/safety_rules.py`.
- **Run benchmarks & add real ground truth:** Load external CSV/JSON via `GroundTruthDataset.from_csv_file("data/sample_data/sample_ground_truth_eval.csv", "eval", "EVALUATION")` or run:
  ```powershell
  py -3.13 main.py --mode benchmark --split EVALUATION
  ```

---

## 33. References

1. **Hi-Link HLK-LD2451 Official User Manual (`V1.03`, 2024-08-21)** — Shenzhen Hi-Link Electronic Co., Ltd. — `https://h.hlktech.com/download/HLK-LD2451-24G/1/HLK-LD2451使用手册_V1.03%20.pdf` *(Supports: 24–24.25 GHz band, FMCW modulation, `<200 MHz` sweep limit, `115200 8N1` UART, 5 V / 3.3 V IO pinout, `100 m` max range, `±15°`/`±7°` FOV, mounting constraints).*
2. **The Fundamentals of Millimeter Wave Radar Sensors (`SPYY005A`)** — Texas Instruments — `https://www.ti.com/lit/wp/spyy005a/spyy005a.pdf` *(Supports: theoretical FMCW wavelength, range resolution $\Delta R = c/(2B)$, beat-frequency range equation, and Doppler velocity physics).*
3. **Radar Detection Generator (`radarDetectionGenerator`)** — MathWorks — `https://www.mathworks.com/help/driving/ref/radardetectiongenerator.html` *(Supports: synthetic radar measurement modeling, noise, missed detections, and false alarm simulation concepts).*
4. **Assessing Performance with the Tracker Operating Characteristic** — MathWorks — `https://www.mathworks.com/help/radar/ug/assessing-performance-with-the-tracker-operating-characteristic.html` *(Supports: detection/tracking evaluation concepts, precision/recall trade-offs, and false alarm evaluation).*
5. **Blind Spot Monitoring in Light Vehicles: System Performance (`DOT HS 812 045`)** — NHTSA — `https://www.nhtsa.gov/sites/nhtsa.gov/files/812045_Blind-Spot-Monitoring-in-Light-Vehicles-System-Performance.pdf` *(Supports: general blind-spot test scenario design concepts such as passing/entering maneuvers and warning timing analysis; explicitly applies to **light passenger vehicles** and is NOT used as evidence of heavy-truck performance).*

