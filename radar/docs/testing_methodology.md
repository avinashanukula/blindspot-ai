# Testing & Evaluation Methodology

## 1. Automated Unit & Fault-Handling Test Suite

All modules are verified using `pytest` under `tests/`:

| Test File | Scope |
| :--- | :--- |
| `tests/test_simulator.py` | Config/logging validation, `RadarInterface` lifecycle, seed repeatability, `SIMULATED` labeling, all 14 scenarios |
| `tests/test_processing.py` | Validation gating, range bands, closing speed sign conventions, direction conflict detection |
| `tests/test_filter.py` | Hand-calculated Alpha-Beta equations, coasting prediction, Kalman convergence |
| `tests/test_tracker.py` | 1-to-1 association, `TENTATIVE`→`CONFIRMED`→`COASTING`→`DELETED` lifecycle, stale/invalid frame coasting |
| `tests/test_protocol.py` | Verified HLK-LD2451 V1.03 constants, payload structural validation, frame/command builders |
| `tests/test_decoder.py` | Documented 3-target packet, real capture hex packets, empty frames, split chunks, corrupt tails/lengths, partial timeouts |
| `tests/test_fault_handling.py` | Mocked `FakeSerialPort` buffered reads, `SerialException` drops, auto-reconnection, stale timeouts, graceful shutdown |
| `tests/test_blindspot.py` | YAML zone config, polar-to-vehicle transforms, range-only restrictions, entry/remain/exit for all supported zone types |
| `tests/test_risk.py` | Validated TTC edge cases, `SAFE`–`CRITICAL` escalation, stale/invalid `UNCERTAIN` invariant, warning hysteresis & deduplication |
| `tests/test_dashboard.py` | End-to-end simulation batch rendering, Plotly top-view & time-series figures, range-only arcs, CSV/JSON export |
| `tests/test_metrics.py` | Hand-calculated physics & error formulas, 1-to-1 matching without double-match, TN rules, FAR grouping, latency, Wilson CIs, benchmark runner |

---

## 2. Dataset Separation Rule (Tuning vs. Final Evaluation)

To prevent overfitting thresholds or filter gains to test trajectories:
- `evaluation/benchmark_runner.py` enforces disjoint `(scenario_name, seed)` sets between `DEFAULT_TUNING_SPECS` (`seeds 101–103`) and `DEFAULT_EVALUATION_SPEEDS_SCENARIOS` (`seeds 1001–1009`) via `validate_disjoint_splits()`.
- Overlapping tuning and evaluation pairs raise `ValueError`.

---

## 3. True Negatives & Classification Integrity

- Arbitrary empty frames are **not** counted as True Negatives (`TN`) by default.
- `TN` and `Accuracy` are computed **only** when negative evaluation units are explicitly marked (`is_negative_evaluation_unit=True`, such as `empty_road` frames). Otherwise `tn=None` and `accuracy=None`.
- 1-to-1 optimal assignment (`scipy.optimize.linear_sum_assignment`) prevents a single ground-truth target from matching multiple radar detections.

---

## 4. Statistical Reporting & Prototype Targets

- Binomial proportions ($P_d$, Precision) report 95% **Wilson score confidence intervals** alongside sample counts.
- Configurable `PrototypePerformanceTargets` ($P_d \ge 0.90$, Precision $\ge 0.95$, F1 $\ge 0.92$) are project design targets for simulation prototyping—**not** verified HLK-LD2451 specifications or regulatory pass/fail limits.
- Trade-offs between `missed_detection_prob` / SNR gating and `FAR/hr` must be evaluated jointly using both `detection_probability` and `false_alarm_rate_per_hour`.

---

## 5. Adding Independent Ground Truth

1. Record synchronized external reference measurements (e.g., RTK-GPS, laser rangefinder, or surveyed track markers) into CSV matching `data/sample_data/sample_ground_truth_eval.csv`.
2. Load via `GroundTruthDataset.from_csv_file(path, name=..., dataset_split="EVALUATION")`.
3. Never claim 95% or 99% field accuracy from `SIMULATED` datasets.

