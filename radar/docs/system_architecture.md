# BLINDSPOT AI — System Architecture Specification

> **Status:** Phases 1–9 Implemented (Simulation & evaluation verified; physical HLK-LD2451 bench test pending).  
> **Hardware Status:** Hardware integration is **IMPLEMENTED (Phase 4) / HARDWARE-UNVERIFIED** until tested with a physical HLK-LD2451 unit.  
> **Scope:** Standalone 24 GHz mmWave radar blind-spot detection subsystem for heavy vehicles (trucks, buses). **No camera, YOLO, computer vision, or camera-radar fusion is included.**

---

## 1. Architectural Principles

1. **Sensor-First Honesty:** Every measurement field, range limit, and coordinate frame is bounded by what the **Hi-Link HLK-LD2451** actually outputs over UART. Unverified or undocumented capabilities (raw ADC samples, FMCW chirp beat frequency, 3D point clouds) are never fabricated.
2. **Strict Separation of Acquisition and Processing:** Both `RadarSimulator` (Mode A) and `RadarSerial` + `RadarDecoder` (Mode B) implement the abstract `RadarInterface` and emit identical internal SI-unit data structures (`RadarFrame` / `RadarTargetMeasurement`) tagged with `source_mode` (`SIMULATED` or `HARDWARE`).
3. **Fail-Safe Data Handling:** Malformed frames, partial UART packets, stale measurements, and sensor disconnections propagate explicit fault/staleness states into the risk and warning engines. An invalid or stale measurement must **never** silently downgrade to `SAFE`.
4. **SI Units Internally:** Distance (`m`), velocity (`m/s`), acceleration (`m/s²`), time (`s`), and angle (`deg`, explicitly labeled) are used across all core modules. Unit conversions (e.g., `km/h` from hardware packets or display units in the dashboard) occur strictly at the protocol boundary or UI display layer.
5. **Prototype Decision Support Only:** No actuation interfaces to braking, steering, or throttle exist. All thresholds are configurable prototype parameters requiring empirical validation.

---

## 2. HLK-LD2451 Hardware Baseline & Verification Status

Primary reference URL designated for this project:  
`https://h.hlktech.com/download/HLK-LD2451-24G/1/HLK-LD2451使用手册_V1.03%20.pdf`

| Parameter | Current Findings (Secondary Technical References) | Verification Status |
| :--- | :--- | :--- |
| Carrier Frequency | 24 GHz – 24.25 GHz (ISM band) | Reported in datasheets; verify in V1.03 PDF in Phase 4 |
| Modulation | FMCW (processed internally by module MCU) | Reported; raw ADC/chirp data **NOT EXPOSED** |
| Electrical Interface | 5 V supply (>200 mA), 3.3 V TTL UART & GPIO | Reported; confirm pinout in V1.03 PDF before wiring |
| UART Parameters | 115200 bps, 8 data bits, No parity, 1 stop bit, little-endian | Reported; verify in V1.03 PDF in Phase 4 |
| Report Frame Framing | Header `F4 F3 F2 F1`, Length (2B LE), Payload, Tail `F8 F7 F6 F5` | Reported; **verify exact byte offsets in Phase 4** |
| Command Frame Framing | Header `FD FC FB FA` | Reported; verify full command set in Phase 4 |
| Target Payload Fields | Angle (`raw - 0x80` deg), Distance (`m`), Direction (`0x00`/`0x01`), Speed (`km/h`), SNR (`0–255`) | **Discrepancy noted** in secondary summaries regarding `[target_count]` vs `[alarm_state]` byte order and `0x00`/`0x01` direction polarity — **must be resolved against primary V1.03 PDF before Phase 4 coding** |
| Checksum in Report Frame | Not observed in secondary summaries | **UNKNOWN / NOT VERIFIED** — confirm in V1.03 PDF |
| Max Simultaneous Targets | Secondary examples show 3 targets | **UNKNOWN / NOT VERIFIED** — confirm firmware limit in V1.03 PDF |
| FMCW Bandwidth ($B$), Chirp Slope ($S$) | Not stated in summary sheets | **UNKNOWN / NOT DOCUMENTED** |
| Range / Velocity Precision & Angular Resolution | Not stated in summary sheets | **UNKNOWN / NOT DOCUMENTED** |

---

## 3. Target Software Pipeline & Module Map

```mermaid
flowchart LR
    subgraph ModeA["Mode A: Simulation (Phase 2)"]
        SIM["radar_simulator.py\n(SIMULATED)"]
    end

    subgraph ModeB["Mode B: Hardware (Phase 4 - Unverified until HW test)"]
        SER["radar_serial.py\n(UART Buffered Reader)"]
        DEC["radar_decoder.py\n& radar_protocol.py"]
        SER --> DEC
    end

    INT["radar_interface.py\n(Common RadarFrame / SI Model)"]
    SIM --> INT
    DEC --> INT

    subgraph Processing["Signal & Target Processing (Phase 3)"]
        VAL["measurement_validation.py\n& target_processing.py"]
        FLT["radar_filter.py\n(Alpha-Beta / Kalman)"]
        TRK["radar_tracker.py\n(Association & Track Lifecycle)"]
        VAL --> FLT --> TRK
    end

    subgraph BlindSpot["Blind-Spot & Warning (Phases 5-6)"]
        ZON["zone_configuration.py\n& zone_detection.py"]
        RSK["risk_assessment.py\n(TTC & Rule Engine)"]
        WRN["warning_engine.py\n& safety_rules.py"]
        ZON --> RSK --> WRN
    end

    subgraph Output["Presentation & Evaluation (Phases 7-8)"]
        DSH["dashboard/app.py\n(Streamlit UI & CSV/JSON Export)"]
        EVL["evaluation/\n(Ground-Truth Matching & Metrics)"]
    end

    INT --> VAL
    TRK --> ZON
    WRN --> DSH
    TRK --> EVL
    WRN --> EVL
```

### Planned Module Responsibilities by Phase

| Package | File | Responsibility | Target Phase |
| :--- | :--- | :--- | :--- |
| `radar/` | `radar_models.py` | Internal SI-unit dataclasses (`RadarTargetMeasurement`, `RadarFrame`, `SensorHealth`, `SourceMode`) | Phase 2 |
| `radar/` | `radar_config.py` | Typed YAML configuration loader (`settings.yaml`) | Phase 2 |
| `radar/` | `radar_interface.py` | Abstract base class / protocol shared by simulator and hardware driver | Phase 2 |
| `radar/` | `radar_simulator.py` | Deterministic seeded synthetic target & fault scenario generator | Phase 2 |
| `radar/` | `radar_filter.py` | Configurable Alpha-Beta (and optional documented Kalman) filter | Phase 3 |
| `radar/` | `radar_tracker.py` | Nearest-neighbor / gated association, track birth/coast/timeout/deletion | Phase 3 |
| `radar/` | `radar_protocol.py` | Verified HLK-LD2451 binary frame constants, parser rules, validation | Phase 4 |
| `radar/` | `radar_decoder.py` | Stateful stream framer & decoder (partial/corrupt frame handling) | Phase 4 |
| `radar/` | `radar_serial.py` | PySerial buffered UART reader, reconnect, heartbeat & stale detection | Phase 4 |
| `processing/` | `measurement_validation.py` | Range/velocity bounds, SNR gating, NaN/stale/invalid checks | Phase 3 |
| `processing/` | `distance_analysis.py` | Range rates, min-distance queries, longitudinal/radial projections | Phase 3 |
| `processing/` | `velocity_analysis.py` | Relative radial velocity, closing speed ($V_c$) sign normalization | Phase 3 |
| `processing/` | `direction_analysis.py` | Approaching vs receding classification & consistency checks | Phase 3 |
| `processing/` | `target_processing.py` | Orchestrates validation + kinematic analysis per frame | Phase 3 |
| `blindspot/` | `zone_configuration.py` | Heavy-vehicle dimensions, sensor mount pose, zone geometry, YAML loader | Phase 5 |
| `blindspot/` | `zone_detection.py` | Sensor-to-vehicle transform (where angle exists) & occupancy checks | Phase 5 |
| `blindspot/` | `safety_rules.py` | Configurable prototype thresholds, persistence/release timers | Phase 6 |
| `blindspot/` | `risk_assessment.py` | Validated TTC calculation & `SAFE`..`CRITICAL` + fault/stale states | Phase 6 |
| `blindspot/` | `warning_engine.py` | Hysteresis, alert priority, deduplication, fault/stale alerts, logger/buzzer hook | Phase 6 |
| `evaluation/` | `ground_truth.py` | Independent ground-truth loader and frame/time alignment | Phase 8 |
| `evaluation/` | `detection_metrics.py` | 1-to-1 matching, TP/FP/FN/TN, $P_d$, Precision, Recall, F1, Accuracy | Phase 8 |
| `evaluation/` | `range_accuracy.py` | Distance error, MAE, RMSE, Bias | Phase 8 |
| `evaluation/` | `velocity_accuracy.py` | Velocity error, MAE, RMSE, Bias | Phase 8 |
| `evaluation/` | `false_alarm_analysis.py` | Event grouping and False Alarm Rate (FAR per hour) | Phase 8 |
| `evaluation/` | `latency_analysis.py` | Zone-entry to warning activation latency (ms) | Phase 8 |
| `evaluation/` | `statistical_analysis.py` | Sample counts and Wilson score binomial confidence intervals | Phase 8 |
| `evaluation/` | `benchmark_runner.py` | Automated scenario suite runner (separate tuning vs eval datasets) | Phase 8 |
| `evaluation/` | `evaluation_report.py` | CSV/JSON/Markdown evaluation report generation | Phase 8 |
| `dashboard/` | `app.py`, `*_display.py`, `radar_visualization.py` | Streamlit live/replay dashboard, top-view heavy-vehicle schematic, charts, export | Phase 7 |
| `root` | `main.py` | CLI entry point for simulation, hardware, benchmark, and dashboard launch | Phases 2–8 |

---

## 4. Coordinate System & Heavy-Vehicle Zone Constraints

- **Vehicle Frame (Right-Handed ISO-aligned 2D top-view):**
  - Origin $(0, 0)$ at the center of the vehicle rear axle (or configurable reference point documented in `radar_zones.yaml`).
  - $+X$: forward along vehicle longitudinal axis (metres).
  - $+Y$: left lateral axis (metres); $-Y$: right lateral axis (metres).
  - Sensor mounting pose $(x_s, y_s, \psi_s)$ defines radar origin and boresight yaw $\psi_s$ relative to vehicle $+X$.
- **Hardware Observability Rule:**
  - A single HLK-LD2451 mounted on one side (e.g., right-side mirror/fender facing rearward-right) only observes targets within its physical beam coverage.
  - If angle data is available and verified in Phase 4, targets transform into 2D vehicle coordinates $(x_v, y_v)$ via $(x_s, y_s, \psi_s)$ using polar-to-Cartesian conversion, clearly noting that elevation ($Z$) is unobservable.
  - If a configuration lacks valid angle measurements (or uses range-only mode), lateral left/right discrimination is **disabled** and only 1D radial zones aligned with the configured mounting side are permitted.

---

## 5. Development Phase Roadmap

1. **Phase 1 (Current):** Repository inspection, folder scaffold, architecture design, initial README.
2. **Phase 2:** Internal SI data models, YAML config loader, `RadarInterface`, deterministic `RadarSimulator`, 14 scenarios, unit tests.
3. **Phase 3:** Measurement validation, kinematic analysis, Alpha-Beta filter, multi-target tracker, unit tests.
4. **Phase 4:** Primary V1.03 PDF verification, HLK-LD2451 UART driver & stateful binary decoder, malformed/partial packet tests.
5. **Phase 5:** Heavy-vehicle blind-spot zone engine & sensor-to-vehicle transforms, unit tests.
6. **Phase 6:** Validated TTC, risk assessment (`SAFE`–`CRITICAL`), warning state machine, fault/stale handling, unit tests.
7. **Phase 7:** Streamlit dashboard, vehicle schematic, time-series charts, CSV/JSON export.
8. **Phase 8:** Mathematical metrics, Wilson CIs, 1-to-1 ground-truth matcher, benchmark runner, numerical validation tests.
9. **Phase 9:** Full technical documentation (`mathematical_model.md`, `radar_hardware_setup.md`, `testing_methodology.md`, `limitations.md`, final `README.md`) and full verification run.

