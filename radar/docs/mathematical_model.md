# BLINDSPOT AI — Mathematical & Radar Engineering Model

Every formula below documents: (1) Formula, (2) Explanation, (3) Variables, (4) Units, (5) Applicability, (6) Assumptions, (7) Limitations, (8) Worked numerical example, and (9) HLK-LD2451 UART support status.

---

## Classification Summary (Categories A–E)

| Category | Formulas |
| :--- | :--- |
| **A. General Radar Theory** | Radar wavelength ($\lambda = c/f_c$), Doppler velocity relation ($v_r = \lambda f_D / 2$) |
| **B. Implemented Using Actual HLK-LD2451 Output** | Relative closing velocity ($V_c$), Time to Collision ($TTC = D / V_c$), Alpha-Beta filtering, Linear Kalman filtering, 2D sensor-to-vehicle coordinate transform |
| **C. Used Only in Simulation** | Constant-acceleration / sinusoidal target kinematics $R(t), v_r(t)$, synthetic Gaussian sensor noise |
| **D. Requiring Independent Ground Truth** | Distance/velocity error ($e_i$), MAE, RMSE, Bias, TP/FP/FN/TN, $P_d$, Precision, Recall, F1, Accuracy, FAR/hr, Detection Latency, Wilson 95% CI |
| **E. Not Supported by HLK-LD2451 UART Output** | FMCW theoretical range resolution ($\Delta R = c / (2B)$ — exact $B$ undocumented), FMCW beat-frequency range ($R = c f_b / (2S)$ — raw $f_b, S$ not exposed) |

---

## 1. Radar Physics & Theory

### 1.1 Radar Wavelength (Category A / B)

1. **Formula:** $\lambda = \frac{c}{f_c}$
2. **Explanation:** Relates carrier frequency $f_c$ to electromagnetic wavelength $\lambda$.
3. **Variables:** $c = 299{,}792{,}458\text{ m/s}$ (speed of light), $f_c$ (carrier frequency), $\lambda$ (wavelength).
4. **Units:** $\lambda$ in $\text{m}$, $c$ in $\text{m/s}$, $f_c$ in $\text{Hz}$.
5. **Applicable When:** Characterizing RF wave properties across the documented 24.00–24.25 GHz ISM band.
6. **Assumptions:** Propagation in air/vacuum ($n \approx 1$).
7. **Limitations:** Exact center frequency inside 24.00–24.25 GHz varies by channel/temperature.
8. **Worked Example:** For $f_c = 24.125\text{ GHz} = 2.4125 \times 10^{10}\text{ Hz}$:
   $$\lambda = \frac{299{,}792{,}458}{2.4125 \times 10^{10}} \approx 0.012427\text{ m} \quad (12.43\text{ mm})$$
9. **HLK-LD2451 Output Support:** **YES** (`radar/mathematical_model.py`: `compute_radar_wavelength_m`), using documented 24.00–24.25 GHz band.

### 1.2 FMCW Theoretical Range Resolution (Category E — Not Supported)

1. **Formula:** $\Delta R = \frac{c}{2B}$
2. **Explanation:** Minimum theoretical range separation between two equal-RCS targets resolved by an FMCW sweep of bandwidth $B$.
3. **Variables:** $\Delta R$ (range resolution), $c$ (speed of light), $B$ (FMCW chirp sweep bandwidth).
4. **Units:** $\Delta R$ in $\text{m}$, $c$ in $\text{m/s}$, $B$ in $\text{Hz}$.
5. **Applicable When:** Exact chirp bandwidth $B$ is known and raw/range-FFT bin spacing is analyzed.
6. **Assumptions:** Rectangular window, unpadded FFT, linear sweep without distortion.
7. **Limitations:** Does not account for windowing sidelobes, SNR, or internal tracking/clustering quantization (HLK-LD2451 reports 1 m integer range steps).
8. **Worked Example (Theoretical only):** If $B = 150\text{ MHz} = 1.5 \times 10^8\text{ Hz}$:
   $$\Delta R = \frac{299{,}792{,}458}{2 \times 1.5 \times 10^8} \approx 0.9993\text{ m}$$
9. **HLK-LD2451 Output Support:** **NO (Category E).** Manual V1.03 specifies only `< 200 MHz`; exact $B$ is **NOT DOCUMENTED**, so HLK-LD2451 range resolution cannot be claimed from this formula.

### 1.3 FMCW Theoretical Range from Beat Frequency (Category E — Not Supported)

1. **Formula:** $R = \frac{c f_b}{2S}$
2. **Explanation:** Maps IF beat frequency $f_b$ of a stationary target to range $R$ given chirp slope $S = B / T_c$.
3. **Variables:** $R$ (range), $f_b$ (beat frequency), $S$ (chirp frequency slope).
4. **Units:** $R$ in $\text{m}$, $f_b$ in $\text{Hz}$, $S$ in $\text{Hz/s}$.
5. **Applicable When:** Raw ADC/IF beat frequency and chirp timing parameters are accessible.
6. **Assumptions:** Negligible Doppler shift relative to range beat frequency (or up/down chirp separation).
7. **Limitations:** Unavailable on modules that output only post-processed target tables.
8. **Worked Example (Theoretical only):** If $f_b = 100\text{ kHz}$ and $S = 5 \times 10^{11}\text{ Hz/s}$:
   $$R = \frac{299{,}792{,}458 \times 100{,}000}{2 \times 5 \times 10^{11}} \approx 29.98\text{ m}$$
9. **HLK-LD2451 Output Support:** **NO (Category E).** HLK-LD2451 UART does not expose $f_b$, raw ADC samples, or $S$.

### 1.4 Doppler Velocity Relationship (Category A / E)

1. **Formula:** $v_r = \frac{\lambda f_D}{2}$
2. **Explanation:** Relates Doppler frequency shift $f_D$ to target radial velocity $v_r$ along the radar line-of-sight.
3. **Variables:** $v_r$ (radial velocity), $\lambda$ (wavelength), $f_D$ (Doppler frequency shift).
4. **Units:** $v_r$ in $\text{m/s}$, $\lambda$ in $\text{m}$, $f_D$ in $\text{Hz}$.
5. **Applicable When:** Converting measured Doppler shift $f_D$ to radial line-of-sight velocity.
6. **Assumptions:** Monostatic radar ($2R$ round-trip path), non-relativistic speed ($v_r \ll c$).
7. **Limitations:** Measures **radial projection** $v \cos\theta$ only, NOT full 2D/3D ground velocity vector unless heading angle is known.
8. **Worked Example:** For $\lambda = 0.012427\text{ m}$ and $f_D = 1609.45\text{ Hz}$:
   $$v_r = \frac{0.012427 \times 1609.45}{2} \approx 10.00\text{ m/s} \quad (36.0\text{ km/h})$$
9. **HLK-LD2451 Output Support:** **THEORETICAL / INDIRECT.** The module computes speed internally and outputs quantized $\text{km/h}$ + direction over UART, not raw $f_D$.

---

## 2. Kinematic & Risk Formulas (Category B)

### 2.1 Relative Closing Velocity

1. **Formula:** $V_c = V_{\text{ego}} - V_{\text{target}}$ (1D collinear ego/target speeds) or $V_c = v_{r,\text{closing}}$ (direct sensor radial output)
2. **Explanation:** Positive $V_c > 0$ means separation distance $D$ is **decreasing** (approaching).
3. **Variables:** $V_c$ (closing speed), $V_{\text{ego}}, V_{\text{target}}$ (collinear speeds), $v_{r,\text{closing}}$ (signed closing radial velocity).
4. **Units:** $\text{m/s}$.
5. **Applicable When:** Either collinear ego/target speeds are known or relative radial speed is measured directly.
6. **Assumptions:** Sign convention: `+` = approaching radar (`direction = 0x01`), `-` = receding (`direction = 0x00`).
7. **Limitations:** HLK-LD2451 outputs relative speed directly without absolute ego speed; the software never invents ego/target speeds.
8. **Worked Example:** HLK-LD2451 reports `speed = 36 km/h`, `direction = APPROACHING`:
   $$V_c = \frac{36}{3.6} = +10.0\text{ m/s}$$
9. **HLK-LD2451 Output Support:** **YES** (`processing/velocity_analysis.py`).

### 2.2 Time to Collision (TTC)

1. **Formula:** $TTC = \frac{D}{V_c}$
2. **Explanation:** Instantaneous time until range reaches zero assuming constant closing speed $V_c$.
3. **Variables:** $D$ (separation distance), $V_c$ (positive closing speed).
4. **Units:** $TTC$ in $\text{s}$, $D$ in $\text{m}$, $V_c$ in $\text{m/s}$.
5. **Applicable When:** $V_c > V_{\min}$ (`0.15 m/s`), $D \ge 0$ is valid, measurement is fresh, and target trajectory lies in a monitored zone.
6. **Assumptions:** Zero relative acceleration; collinear radial closure.
7. **Limitations:** **TTC alone does not prove a collision** (passing vehicles in adjacent lanes also produce finite TTC). Returns `None` (undefined) if $V_c \le 0$, stale, or outside zone—never negative.
8. **Worked Example:** $D = 12.0\text{ m}$, $V_c = 4.0\text{ m/s} \implies TTC = \frac{12.0}{4.0} = 3.0\text{ s}$.
9. **HLK-LD2451 Output Support:** **YES** (`blindspot/risk_assessment.py`: `compute_time_to_collision`).

### 2.3 Sensor-to-Vehicle 2D Coordinate Transform

1. **Formula:**
   $$\phi_v = \text{rad}(\psi_s + s_{\text{ang}} \cdot \theta_s), \quad x_v = x_s + R\cos(\phi_v), \quad y_v = y_s + R\sin(\phi_v)$$
2. **Explanation:** Transforms sensor polar $(R, \theta_s)$ to rear-axle vehicle coordinates $(x_v, y_v)$.
3. **Variables:** $(x_s, y_s)$ mount position, $\psi_s$ mount yaw, $s_{\text{ang}} \in \{+1, -1\}$, $\theta_s$ radar azimuth, $R$ range.
4. **Units:** $x, y, R$ in $\text{m}$; $\psi_s, \theta_s$ in $\text{deg}$; $\phi_v$ in $\text{rad}$.
5. **Applicable When:** `angle_supported = True` and valid azimuth byte exists.
6. **Assumptions:** Planar horizontal world ($Z = 0$); rigid mounting.
7. **Limitations:** Elevation unobservable; disabled when `angle_supported = False` (returns `None`).
8. **Worked Example:** Mount $(0, -1.25)\text{ m}$, $\psi_s = -90^\circ$, $R = 10\text{ m}$, $\theta_s = 0^\circ \implies (x_v, y_v) = (0.0, -11.25)\text{ m}$.
9. **HLK-LD2451 Output Support:** **YES** when azimuth byte is enabled (`blindspot/zone_detection.py`).

---

## 3. Filtering Formulas (Category B)

### 3.1 Alpha-Beta Filter

1. **Formulas:**
   $$\hat{x}_{k|k-1} = \hat{x}_{k-1} + \Delta t\,\hat{v}_{k-1}, \quad r_k = z_k - \hat{x}_{k|k-1}, \quad \hat{x}_k = \hat{x}_{k|k-1} + \alpha r_k, \quad \hat{v}_k = \hat{v}_{k-1} + \frac{\beta}{\Delta t} r_k$$
2. **Explanation:** Fixed-gain recursive filter smoothing range $x$ and range rate $v = dR/dt$ (where $V_c = -v$).
3. **Variables:** $\hat{x}$ (range estimate), $\hat{v}$ (range rate $dR/dt$), $z_k$ (measured range), $\Delta t$ (time step), $\alpha, \beta \in (0, 1]$ (gains), $r_k$ (residual).
4. **Units:** $x, z, r$ in $\text{m}$; $v$ in $\text{m/s}$; $\Delta t$ in $\text{s}$.
5. **Applicable When:** Sequential frame updates for an associated target track.
6. **Assumptions:** Locally constant velocity over $\Delta t$.
7. **Limitations:** Lags during high acceleration maneuvers; requires $\Delta t > 0$.
8. **Worked Example:** $\hat{x}_0 = 30.0\text{ m}$, $\hat{v}_0 = -5.0\text{ m/s}$, $\Delta t = 0.1\text{ s}$, $\alpha = 0.5$, $\beta = 0.2$, $z_1 = 29.3\text{ m}$:
   $$\hat{x}_{1|0} = 30.0 + 0.1(-5.0) = 29.5\text{ m}, \quad r_1 = 29.3 - 29.5 = -0.2\text{ m}$$
   $$\hat{x}_1 = 29.5 + 0.5(-0.2) = 29.4\text{ m}, \quad \hat{v}_1 = -5.0 + \frac{0.2}{0.1}(-0.2) = -5.4\text{ m/s}\;(V_c = +5.4\text{ m/s})$$
9. **HLK-LD2451 Output Support:** **YES** (`radar/radar_filter.py`: `AlphaBetaFilter`).

### 3.2 Linear Constant-Velocity Kalman Filter

1. **Formulas:** State $\mathbf{x} = [R, \dot{R}]^T$, $F = \begin{bmatrix} 1 & \Delta t \\ 0 & 1 \end{bmatrix}$, $H = [1, 0]$, $Q = q \begin{bmatrix} \Delta t^4/4 & \Delta t^3/2 \\ \Delta t^3/2 & \Delta t^2 \end{bmatrix}$, $R_{\text{meas}} = [\sigma_z^2]$, standard predict/update equations.
2. **HLK-LD2451 Output Support:** **YES** (`radar/radar_filter.py`: `ConstantVelocityKalmanFilter`).

---

## 4. Simulator-Only Formulas (Category C)

- **Target Motion:** $R(t) = R_0 - (v_0 t + \frac{1}{2} a t^2)$ (and sinusoidal variant), $v_r(t) = v_0 + a t$, plus zero-mean Gaussian noise $\mathcal{N}(0, \sigma^2)$.
- **HLK-LD2451 Output Support:** **SIMULATION ONLY** (`radar/radar_simulator.py`). Never treated as real hardware dynamics.

---

## 5. Ground-Truth Evaluation Metrics (Category D)

| Metric | Formula | Units | Worked Example |
| :--- | :--- | :--- | :--- |
| Distance Error | $e_i = R_{\text{meas},i} - R_{\text{act},i}$ | $\text{m}$ | $11.0 - 10.0 = +1.0\text{ m}$ |
| MAE | $\frac{1}{N}\sum_{i=1}^N |e_i|$ | $\text{m}$ or $\text{m/s}$ | Errors `[1, -3, 2, 0]` $\implies \frac{6}{4} = 1.5$ |
| RMSE | $\sqrt{\frac{1}{N}\sum_{i=1}^N e_i^2}$ | $\text{m}$ or $\text{m/s}$ | Errors `[1, -3, 2, 0]` $\implies \sqrt{14/4} \approx 1.871$ |
| Bias | $\frac{1}{N}\sum_{i=1}^N e_i$ | $\text{m}$ or $\text{m/s}$ | Errors `[1, -3, 2, 0]` $\implies 0.0$ |
| $P_d$ / Recall | $\frac{TP}{TP + FN}$ | dimensionless | $TP=45, FN=5 \implies 0.90$ |
| Precision | $\frac{TP}{TP + FP}$ | dimensionless | $TP=45, FP=5 \implies 0.90$ |
| F1 Score | $2\frac{\text{Precision}\cdot\text{Recall}}{\text{Precision}+\text{Recall}}$ | dimensionless | $P=0.90, R=0.90 \implies 0.90$ |
| Accuracy | $\frac{TP + TN}{TP + TN + FP + FN}$ | dimensionless | Valid **only** when negative units define $TN$: $TP=1,TN=1,FP=1,FN=1 \implies 0.50$ |
| FAR | $\frac{\text{False warning events}}{\text{Duration (hr)}}$ | $\text{events/hr}$ | 1 grouped false event in $0.5\text{ hr} \implies 2.0\text{/hr}$ |
| Latency | $(t_{\text{warning}} - t_{\text{entry}}) \times 1000$ | $\text{ms}$ | $(1.4 - 1.0)\times 1000 = 400.0\text{ ms}$ |
| Wilson 95% CI | $\frac{\hat{p}+\frac{z^2}{2n} \pm z\sqrt{\frac{\hat{p}(1-\hat{p})}{n}+\frac{z^2}{4n^2}}}{1+\frac{z^2}{n}}$ | dimensionless | $90/100$ ($z=1.96$) $\implies [0.8256, 0.9448]$ |

