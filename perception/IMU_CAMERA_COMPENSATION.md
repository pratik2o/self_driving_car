# IMU-Assisted Camera Rotational Vibration Compensation

## 1. Executive Decision & Production Status

- **Production baseline remains unchanged**: In `config/bev_lane_params.yaml`, both `stabilization_enabled` (VidGear Kalman) and `imu_camera_compensation_enabled` remain **`false`** by default.
- **Why whole-frame VidGear Kalman is not enabled in production**: It introduces latency overhead (`mean=24.64 ms`, `p95=39.67 ms`, `CPU=196.2%` on recorded `drive_20261107_143057.mp4` full pipeline; `mean=41.10 ms`, `p95=103.55 ms` on `drive_20261107_133924.mp4`), fights genuine vehicle turns/road texture flow, and shifts the fixed IPM homography (`10.45 cm` mean / `90.01 cm` max lateral delta reported in prior benchmark). VidGear `0.3.8` (`perception/frame_stabilizer.py`) is preserved for A/B/C comparison experiments.
- **Why IMU camera compensation is implemented behind calibration/telemetry gates (`enabled: false`)**: The software module (`perception/imu_camera_compensation.py`), recorder/analyzer (`perception/record_camera_imu.py`), ROS 2 integration (`perception/bev_lane_node.py`), unit tests (`perception/test_imu_camera_compensation.py`), and offline benchmark (`perception/benchmark_imu_compensation.py`) are implemented and verified offline, **but physical deployment on the robocar is currently blocked by hardware/firmware/calibration gaps** documented in Section 3.

---

## 2. Verified Hardware, Firmware, and ROS 2 Bridge Audit

All facts below were verified directly from source files (`pico_firmware/main.py`, `bridge/bridge.py`, `calibration/ipm_calibration.json`, `perception/bev_lane_node.py`, `outputs/*.csv`):

| Component | Verified Finding in Current Repository | Impact on Visual-Inertial Compensation |
|---|---|---|
| **IMU Sensor Init** (`pico_firmware/main.py`, `ICM20948._init_sensor`) | Configures only Bank 0 (`PWR_MGMT_1=0x01`, `PWR_MGMT_2=0x00`, `INT_PIN_CFG=0x02`, mag `0x08`). **Bank 2 registers (`GYRO_SMPLRT_DIV`, `GYRO_CONFIG_1` DLPF, `ACCEL_*` DLPF) are never configured.** | Sensor internal digital low-pass filter bandwidth and hardware ODR are left at reset defaults; aliasing risk at low transmission rates. |
| **Scale & Quantization** (`ICM20948.read_accel_gyro`) | Accel ±2g converted to `m/s²` (`9.80665`), rounded to 3 decimals. Gyro ±250 dps converted to `rad/s`, rounded to 4 decimals (`0.0001 rad/s`). | ~`1e-4 rad/s` quantization is fine; ±250 dps (`4.36 rad/s`) handles chassis bumps. |
| **Pico Loop & TX Rate** (`pico_firmware/main.py`, `main()`) | `PID_INTERVAL_MS = 20` (50 Hz read ONLY when `pid_enabled == True`); `IMU_INTERVAL_MS = 50` (**20 Hz read when PID off, and ALWAYS 20 Hz USB JSON telemetry**). `pid_motor_enabled = False`, `servo_min_angle=60`, `servo_max_angle=120`, `PID_TIMEOUT_MS = 1500`. | **Nyquist frequency is 10.0 Hz** (`50 ms` IMU period > `40 ms` camera frame period). Cannot resolve motor/gear vibrations ≥10 Hz without firmware upgrade. |
| **Packet Schema** (`pico_firmware/main.py`) | `"type": "imu"` JSON contains `ax, ay, az, gx, gy, gz, mx, my, mz, yaw` (`imu_direction=-1` for heading tracker). **No Pico hardware timestamp field.** | Serial buffering / OS USB CDC scheduling jitter cannot be separated from physical sample time. |
| **ROS 2 Bridge** (`bridge/bridge.py`) | Reads 115200 baud serial line-by-line; assigns `now_stamp = self.get_clock().now().to_msg()` **at Linux serial read receipt**, publishes `/imu/data_raw` (`sensor_msgs/msg/Imu`, `orientation_covariance[0] = -1.0`, `frame_id = "imu_link"`) and `/imu/mag` (Tesla). | Receipt timestamp includes USB-serial transport latency; camera `cap.read()` timestamp uses `clock.now()` on receipt rather than V4L2 exposure midpoint. |
| **IPM Calibration** (`calibration/ipm_calibration.json`) | Contains 4-point ground homography (`640x480 -> 300x450`, `physical_scale = 0.0013333 m/px`). **Zero camera intrinsic matrix `K`, zero `dist_coeffs`, zero `R_camera_imu`.** | Cannot compute `H_rect = K @ R_vib @ inv(K)` from physical camera without checkerboard + camera-IMU extrinsic calibration. |
| **Existing Datasets** (`recordings/*.mp4`, `outputs/*.csv`) | Existing recordings and CSVs (`bev_lane_run.csv`, `camera_live_test.csv`, etc.) contain **vision/steering data only — zero synchronized IMU logs**. | Real vehicle IMU vs. camera performance cannot be benchmarked until live sessions are recorded with `record_camera_imu.py`. |

---

## 3. Blocking Gaps Before Live Deployment

1. **No Synchronized Dataset**: No ROS 2 bag or CSV log exists containing both `/imu/data_raw` and camera frames. Use `perception/record_camera_imu.py` first to measure actual vibration frequencies (FFT) and camera-to-IMU clock skew.
2. **Missing Camera Intrinsics (`K`, `dist_coeffs`) and Extrinsics (`R_camera_imu`)**: Without calibrated `K` and `R_camera_imu`, image-space de-rotation is geometry-invalid. Note also `perception/snapshot.jpg` shows part of the front bumper / L298N heatsink occupying the bottom region of the FOV, and mechanical rigidity of the C615 hinge mount vs chassis must be checked physically:
   - If vibration occurs primarily between chassis (`ICM-20948`) and ground (suspension/wheel bounce, rigid camera mount), chassis IMU rotation accurately tracks camera rotation.
   - If the Logitech C615 hinged clip wobbles independently relative to the chassis, chassis IMU cannot observe hinge flex; stiffening the mount or rigidly bracketing the camera is required.
3. **20 Hz IMU Sampling & Missing Pico Timestamps**: At 20 Hz, 4–6 Hz vibration has coarse phase steps (~50 ms interval) and >10 Hz motor/tire noise aliases into the passband unless filtered by Bank 2 DLPF. **No edits were made to `pico_firmware/main.py` or `bridge/bridge.py`** as part of this task; the proposed upgrade is specified in Section 4.

---

## 4. Proposed Firmware & Bridge Improvements (Not Applied)

> **Status: Proposed Future Work Only** — `pico_firmware/main.py` and `bridge/bridge.py` were inspected only and left unmodified to avoid touching embedded motor/PID/watchdog code without hardware testing.

1. **ICM-20948 Bank 2 DLPF Configuration**: Configure `GYRO_CONFIG_1` DLPF before decimation (e.g., ~51 Hz 3 dB bandwidth at 100–200 Hz ODR) to prevent high-frequency motor/brush noise from aliasing below Nyquist.
2. **Higher-Rate Binary/Compact IMU Framing with `time.ticks_us()`**: Transmit IMU packets at 100–200 Hz (at ~115200 baud, a compact line or binary frame takes ~2–4 ms) carrying monotonic `ticks_us` from Pico right after `read_accel_gyro()`.
3. **Bridge Clock Discipline**: In `bridge/bridge.py`, map `ticks_us` deltas onto ROS 2 monotonic/steady time using an offset estimator (e.g., minimum-delay FIFO or sliding linear regression against `get_clock().now()`) while rejecting stale serial bursts cleanly.
4. **Camera Timestamp Calibration**: Measure V4L2 USB UVC transfer + exposure midpoint latency (`CAP_PROP_POS_MSEC` / `CAP_PROP_BUFFERSIZE=1` flush) using a sharp physical step shake test logged via `record_camera_imu.py`.

---

## 5. Mathematical & Software Architecture (`perception/imu_camera_compensation.py`)

### 5.1 Rigid-Body Rotation & Yaw Axis Handling
Let IMU angular rate minus stationary bias be $\omega_{\text{imu}} = g_{\text{raw}} - b_g$. When chassis steering yaw compensation is disabled (`compensate_yaw=False`):
- If `yaw_axis_imu` is provided (e.g., `[0, 0, 1]` for a horizontal FLU chassis IMU), the yaw component is projected out **in the IMU frame** before transforming into camera optical coordinates:
  $$\omega_{\text{imu}}^{\perp} = \omega_{\text{imu}} - (\omega_{\text{imu}} \cdot \hat{u}_{\text{yaw}}) \hat{u}_{\text{yaw}}, \qquad \omega_{\text{cam}} = R_{\text{camera\_imu}} \, \omega_{\text{imu}}^{\perp}$$
  This is critical because the robocar camera is pitched downward (~22°): pure chassis roll (`X_flu`) projects $\sin(22^\circ) \approx 37.5\%$ onto camera optical `Y_cam`. Masking `Y_cam` directly corrupts roll stabilization on a tilted camera, whereas projecting out `yaw_axis_imu` removes horizontal vehicle steering cleanly while preserving 100% of pitch and roll vibration.
- If `yaw_axis_imu` is `None` and `compensate_yaw=False`, the compensator masks camera optical `Y_cam` directly (`[1, 0, 1]`).

### 5.2 SO(3) High-Pass Filter & Safety Bounds
- **Nyquist Gate**: Construction fails with `CalibrationError` unless `0 < highpass_cutoff_hz < 0.9 * (0.5 * expected_imu_hz)`.
- **SO(3) Leaky High-Pass Integration**:
  1. First-order low-pass estimates slow vehicle motion $\omega_{\text{body}}$ at cutoff $\omega_c = 2\pi f_c$ (initialized to zero to avoid initial-sample step transients).
  2. High-frequency vibration angular velocity $\omega_{\text{vib}} = \omega_{\text{cam}} - \omega_{\text{body}}$ is integrated with **trapezoidal midpoint increments** $\frac{1}{2}(\omega_{\text{vib}, k-1} + \omega_{\text{vib}, k}) \Delta t$ and a gentle leak factor $e^{-0.25 \omega_c \Delta t}$ on $\log_{SO(3)}(R_{\text{vib}})$ (avoiding the double phase lead caused by equal dual poles).
  3. Orthonormal projection onto $SO(3)$ via SVD + clamping to `max_correction_rad` (default `0.15 rad` ≈ `8.6°`).
  4. Non-monotonic timestamps (`dt <= 0`) are rejected; gaps `> max_gap_s` reset filter state cleanly.
- **Frame Query (`estimate_for_frame`)**: SLERP (`slerp_so3`) between bracketing IMU states in a bounded `deque(maxlen=buffer_size)`. Missing IMU or frame age exceeding `max_staleness_s` returns `applied=False` with diagnostic reason (`disabled`, `missing_imu`, `stale_imu`, `invalid_frame_timestamp`).

### 5.3 Single-Step IPM Composition
For nominal vs. vibrated camera coordinates satisfying $X_{\text{nom}} = R_{\text{vib}} X_{\text{vib}}$, the pixel de-rotation homography mapping vibrated camera pixels to nominal camera pixels is:
$$H_{\text{rect}} = K \, R_{\text{vib}} \, K^{-1}$$
In `perception/bev_lane_node.py`, instead of double-resampling the image (first `H_rect`, then IPM `H_base`), `IMUCameraCompensator.get_effective_ipm_homography` composes both into **one projective warp**:
$$H_{\text{eff}} = H_{\text{base}} \, H_{\text{rect}}, \qquad \text{BEV} = \text{warpPerspective}(I_{\text{undist}}, H_{\text{eff}})$$
When `dist_coeffs` is provided in the calibration JSON, `cv2.undistort` runs prior to `warpPerspective`.

---

## 6. Calibration & Synchronized Data Collection Workflow

### Step 1: Intrinsic Calibration (`K`, `dist_coeffs`)
Capture 15–25 multi-angle checkerboard frames on the Logitech C615 at the exact `640x480` runtime resolution using `cv2.findChessboardCorners` and `cv2.calibrateCamera`. Verify reprojection error `< 0.5 px`. Save `K` (3×3), `dist_coeffs` (`[k1, k2, p1, p2, k3]`), `image_width`, `image_height`.

### Step 2: Extrinsic Calibration (`R_camera_imu`) & Gyro Bias
1. Place the robocar motionless on a flat surface for ≥5 seconds and collect `/imu/data_raw` to estimate stationary gyro bias (`GyroBiasEstimator`) and verify accel norm $\approx 9.81\text{ m/s}^2$.
2. Measure mounting rotation `R_camera_imu` (IMU body frame to OpenCV camera optical frame `X=right, Y=down, Z=forward`), verified physically by:
   - Recording a pure manual pitch-up/down and roll-left/right calibration sequence with `record_camera_imu.py`.
   - Confirming with optical flow / chessboard tracking that `compute_derotation_homography(K, exp(R_camera_imu @ dtheta_imu))` moves projected image points **toward** nominal pixels (not double the error!).
3. Save the complete calibration JSON (matching `imu_camera_calibration_file` schema):
```json
{
  "image_width": 640,
  "image_height": 480,
  "camera_matrix": [[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]],
  "dist_coeffs": [k1, k2, p1, p2, k3],
  "R_camera_imu": [[r11, r12, r13], [r21, r22, r23], [r31, r32, r33]],
  "gyro_bias_rad_s": [bx, by, bz],
  "yaw_axis_imu": [0.0, 0.0, 1.0]
}
```

### Step 3: Record & Analyze Live Telemetry (`perception/record_camera_imu.py`)
```bash
# Terminal 1: Start Pico bridge (no motors needed)
ros2 run bridge bridge_node   # or python3 bridge/bridge.py

# Terminal 2: Record synchronized 15 s drive/vibration session
python3 perception/record_camera_imu.py --duration 15 --output-dir recordings/imu_session_01

# Offline timing & FFT vibration-spectrum analysis
python3 perception/record_camera_imu.py --analyze recordings/imu_session_01
```
Inspect the generated `analysis_summary.json` for:
- Measured `imu_rate_hz` and `nyquist_hz`
- `imu_gaps_gt_1p5x_dt` and `out_of_order_count`
- `camera_to_imu_nearest_skew_ms`
- `fft_top_peaks` across `gx, gy, gz, ax, ay, az` to verify vibration peaks vs. Nyquist.

---

## 7. Benchmark Methodology & Windows Validation Results

> **Environment Disclosure**: All timings below were measured on the **Windows 11 AMD64 development machine** (`Python 3.15.2`, `OpenCV 5.1.0`, `NumPy 2.5.5`, `vidgear==0.3.8`), **NOT** Raspberry Pi 5 hardware. Raspberry Pi 5 runtime latency and CPU load will differ and must be measured onboard.

### 7.1 Synthetic 3D Projective Validation (`--synthetic-validation`, 200 frames @ 25 fps, 100 Hz IMU)
Scene: calibrated pinhole camera (`K`, `+22°` downward pitch, `yaw_axis_imu=[0,0,1]`), textured scrolling asphalt ground plane, 0.35 m ground lanes, straight driving (0–4 s) followed by a genuine 0.18 Hz steering S-maneuver (4–8 s), overlaid with 7.2 Hz pitch (`±2.8°`) and 8.5 Hz roll (`±2.2°`) rotational vibration. Compared in isolated subprocesses against `clean_ref` (zero vibration):

| Condition | Valid Lanes | Mean Latency | P95 Latency | Peak RSS | CPU Util | BEV Inter-frame MAD | Lat RMSE vs Clean (Max) | Head RMSE vs Clean | Steer RMSE vs Clean |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `clean_ref` (zero shake) | 200/200 | 19.18 ms | 30.75 ms | 77.6 MB | 110.4% | 4.47 | — | — | — |
| `raw` (uncompensated) | 200/200 | 19.34 ms | 30.18 ms | 78.4 MB | 99.0% | 30.46 | 1.03 cm (2.00 cm) | 0.17° | 0.00431 |
| `vidgear_kalman` (optical flow) | 200/200 | 36.57 ms | 52.78 ms | 115.6 MB | 158.3% | 11.45 | 1.26 cm (3.71 cm) | 1.44° | 0.06862 |
| `imu_single_step` (`H_base @ H_rect`) | 200/200 | 21.58 ms | 32.04 ms | 79.3 MB | 120.9% | 7.84 | **0.21 cm (0.44 cm)** | **0.21°** | **0.00780** |

**Key findings**:
- Under genuine turning motion + 7–9 Hz vibration, **VidGear Kalman degraded lateral RMSE (`1.26 cm` vs `1.03 cm` raw), inflated heading RMSE 8.5× (`1.44°` vs `0.17°`), and inflated steering error ~16× (`0.06862` vs `0.00431`)**, while nearly doubling mean latency and adding +37.2 MB RSS.
- **Single-step IMU compensation reduced BEV jitter MAD by 74% (`30.46 -> 7.84`) and lateral offset RMSE by 80% (`1.03 cm -> 0.21 cm`)**, added only `+2.24 ms` mean latency (`+0.82 MB` RSS) over raw BEV, and preserved genuine S-turn trajectory (`head_RMSE = 0.21°`).

### 7.2 Real Recorded Driving Video (`--video recordings/drive_20261107_133924.mp4`, 218 frames)
Because `recordings/drive_20261107_133924.mp4` has no synchronized IMU telemetry or calibrated intrinsics `K` / `R_camera_imu`, Condition C was **explicitly skipped** (`skipped_missing_synchronized_imu_and_intrinsics`) rather than fabricated:
- `raw`: `FPS=38.7`, `mean=25.84 ms`, `p95=73.72 ms`, `CPU=104.6%`, `RSS=82.9 MB`, `valid=204/218`, `BEV_MAD=20.14`
- `vidgear_kalman`: `FPS=24.3`, `mean=41.10 ms`, `p95=103.55 ms`, `CPU=140.4%`, `RSS=116.4 MB`, `valid=201/218`, `BEV_MAD=20.30`
- `imu_single_step`: `skipped_missing_synchronized_imu_and_intrinsics`

---

## 8. ROS 2 Production Integration & Fail-Safe Behavior (`perception/bev_lane_node.py`)

- When `imu_camera_compensation_enabled: false` (production default):
  - `IMUCameraCompensator(enabled=False)` acts as a zero-overhead pass-through.
  - `/imu/data_raw` subscription is not created.
  - `IPMTransformer.transform()` runs unmodified.
- When `imu_camera_compensation_enabled: true`:
  - Node initialization validates `imu_camera_calibration_file`, resolution consistency (`image_width x image_height == width x height`), `R_camera_imu` orthogonality, positive finite `K`, and Nyquist margin (`highpass_cutoff_hz < 0.9 * 0.5 * expected_imu_hz`). Missing or invalid calibration raises `CalibrationError` and triggers fail-safe estop on startup.
  - Runtime `/imu/data_raw` callbacks ingest angular velocity under `self._imu_lock`.
  - If `estimate_for_frame(frame_ros_time_s)` returns `applied=False` (`missing_imu` or `stale_imu`), `BEVLaneNode` **does not publish steering**, increments `consecutive_lost_frames`, and triggers `/pico/estop` after 10 consecutive ticks.
  - Runtime remains **100% local and offline** (no cloud APIs, external servers, or runtime internet dependency).

---

## 9. Raspberry Pi 5 Deployment & Physical Verification Checklist

1. **Dependencies on Ubuntu 24.04 + ROS 2 Jazzy**:
   - Core IMU compensation (`imu_camera_compensation.py`) and recorder (`record_camera_imu.py`) use **only `numpy`, `opencv-python`/system `python3-opencv`, and ROS 2 `rclpy` / `sensor_msgs`** — zero new pip dependencies required!
   - If installing experimental `vidgear==0.3.8` for offline A/B/C benchmarks on Pi 5, install cleanly without overwriting apt's `python3-numpy 1.26.4` (`pip install --no-deps --break-system-packages vidgear==0.3.8` in an isolated step or virtualenv with `--system-site-packages`).
2. **Pre-Activation Hardware Checklist**:
   - [ ] Check Logitech C615 mount rigidity; brace or hard-mount if camera hinge flexes independently of chassis IMU.
   - [ ] Upgrade `pico_firmware/main.py` & `bridge/bridge.py` (separate task) for Bank 2 DLPF + ≥100 Hz IMU packets with Pico `ticks_us()`.
   - [ ] Calibrate camera `K` and `dist_coeffs` at `640x480` + calibrate `R_camera_imu` and static `gyro_bias_rad_s`.
   - [ ] Record live drive session with `perception/record_camera_imu.py` and verify `--analyze` shows ≥100 Hz rate, zero gaps, low skew, and clean FFT bands.
   - [ ] Re-run `python3 perception/benchmark_imu_compensation.py --session-dir <dir> --imu-calibration <calib.json>` **on Raspberry Pi 5** and verify Pi 5 CPU utilization and P95 latency remain `< 40 ms` (25 Hz budget).
   - [ ] Only after Pi 5 verification shows clear accuracy improvement within frame budget, enable `imu_camera_compensation_enabled: true` in `config/bev_lane_params.yaml` during bench/tethered testing.
