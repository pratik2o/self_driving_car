# VidGear Kalman Video Stabilization Integration

## 1. Overview & Architecture

This document describes the integration, verification, benchmarking, and calibration impact of VidGear (`vidgear==0.3.8`, `StabilizerMode.KALMAN`) within the autonomous vehicle perception subsystem.

### Pipeline Integration

The existing OpenCV V4L2 capture configuration (`cv2.CAP_V4L2`, MJPG, `CAP_PROP_BUFFERSIZE=1`, `640x480`, exposure/white-balance locking via `v4l2-ctl`) is preserved unchanged. VidGear is **not** used as a camera capture backend (`VideoGear`, `CamGear`, `PiGear` are unused). Instead, `perception/frame_stabilizer.py` wraps `vidgear.gears.stabilizer.Stabilizer(mode=StabilizerMode.KALMAN)` as an optional post-capture, pre-IPM frame processor:

```text
Logitech C615 (640x480)
    |
    v
OpenCV V4L2 Capture (bev_lane_node.py / lane_node.py)
    |
    v
Frame Validation (BGR uint8)
    |
    v
Resize (if != 640x480)
    |
    v
FrameStabilizer (perception/frame_stabilizer.py)
  ├─ stabilization_enabled=false (DEFAULT): Zero-copy pass-through (VidGear not imported)
  └─ stabilization_enabled=true: VidGear StabilizerMode.KALMAN + output validation
    |
    v
IPM / Bird's-Eye View (IPMTransformer, calibration/ipm_calibration.json)
    |
    v
Grayscale + Adaptive Threshold + Lane Detection (bev_lane.py)
    |
    v
Pure Pursuit Steering Controller (pure_pursuit.py)
    |
    v
ROS 2 Topics (/pico/steering_error, /pico/estop, /bev_lane/*)
```

---

## 2. How VidGear Kalman Stabilization Works

In `vidgear==0.3.8` (`vidgear/gears/stabilizer/kalman.py` and `base.py`), `KalmanStabilizer` executes the following sequence per incoming frame:

1. Converts BGR input to grayscale and applies CLAHE (`cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))`).
2. On frame `0`, skips motion estimation, warps by `(0, 0, 0)`, and detects up to `200` Good Features to Track (`cv2.goodFeaturesToTrack`).
3. On subsequent frames, tracks previous keypoints using Lucas-Kanade optical flow (`cv2.calcOpticalFlowPyrLK`) and fits a 4-DOF partial 2D affine transform `[dx, dy, da]` (`cv2.estimateAffinePartial2D`).
4. Accumulates `[dx, dy, da]` into a cumulative trajectory and filters each axis independently with a constant-position scalar Kalman filter (`X_pred = X`, `P_prior = P + process_noise`, `K = P_prior / (P_prior + measurement_noise)`).
5. Computes the compensation warp `X - trajectory` and applies `cv2.warpAffine` (`border_size=0`, `crop_n_zoom=False`, `border_type="black"`).

### Why `StabilizerMode.KALMAN` vs `StabilizerMode.ASW`

| Property | `StabilizerMode.KALMAN` | `StabilizerMode.ASW` |
| :--- | :--- | :--- |
| **Buffering / Warmup** | **Zero frame buffering** (emits immediately on frame 0) | Buffers `smoothing_radius` frames (default `25` frames = `1.0 s` at 25 Hz; returns `None` during warmup) |
| **Control Loop Latency** | Synchronous single-frame compute latency only | Multi-frame future lookahead delay (unacceptable for real-time closed-loop steering & 200 ms staleness guard) |
| **Support in `FrameStabilizer`** | **Supported** (`mode="kalman"`) | **Explicitly rejected** (`ValueError`) — never silently substituted |

---

## 3. Configuration Parameters

Stabilization is **disabled by default** in `config/bev_lane_params.yaml`, `perception/bev_lane_node.py`, and `perception/lane_node.py`:

| Parameter | Default | Type | Description |
| :--- | :--- | :--- | :--- |
| `stabilization_enabled` | `false` | `bool` | Master enable/disable switch. When `false`, `FrameStabilizer` is a zero-copy pass-through and does not import `vidgear`. |
| `stabilization_mode` | `"kalman"` | `str` | Stabilization backend. Only `"kalman"` is accepted (`"asw"` and unknown values raise `ValueError`). |
| `stabilization_process_noise` | `0.004` | `float` | Kalman process noise covariance `Q` (`> 0`). Initial experimental baseline, not proven optimal. |
| `stabilization_measurement_noise` | `0.25` | `float` | Kalman measurement noise covariance `R` (`> 0`). Initial experimental baseline, not proven optimal. |

### Enabling / Disabling Stabilization

Keep `stabilization_enabled: false` in `config/bev_lane_params.yaml` for autonomous driving until physical hardware validation proves safe geometry (see Section 5). To override temporarily from ROS 2 CLI for stationary or bench testing:

```bash
source /opt/ros/jazzy/setup.bash
./scripts/run_bev_lane.sh --ros-args -p stabilization_enabled:=true
```

---

## 4. Safety & Failure Handling

- **Startup failure (`enabled=true`)**: If `vidgear` is missing, `StabilizerMode.KALMAN` is unavailable, or parameters are invalid, `FrameStabilizer.__init__` raises immediately (`StabilizationError` / `ValueError`). `BEVLaneNode` logs the error, publishes `/pico/estop`, and shuts down rather than running unstabilized frames silently.
- **Runtime failure**: If an enabled stabilizer raises or returns an invalid/non-BGR/wrong-shape frame, `BEVLaneNode` increments `consecutive_lost_frames`, triggers `/pico/estop` after `> 10` consecutive invalid frames, logs `valid=0` to CSV, and **does not publish `/pico/steering_error` or stale steering values**.
- **Actuator safety unchanged**: `pico_firmware/main.py` and `bridge/bridge.py` were not modified; drive motors remain disabled by default.

---

## 5. CRITICAL: IPM Calibration Compatibility & Track-Recording Findings

> [!WARNING]
> **Stabilization is left DISABLED (`false`) by default.** Offline A/B testing on recorded vehicle runs shows that whole-frame `KalmanStabilizer` degrades fixed-homography BEV lane geometry during active driving.

### Why Fixed-Homography IPM + Whole-Frame Kalman Stabilization Conflict

1. **Constant-position tracking lag removes true steering/forward motion**:
   `KalmanStabilizer` uses a constant-position state model (`X_ = X`), not a constant-velocity model. When the car drives forward or steers around a curve, ground features sweep continuously across the image. A Type-0 Kalman filter lags linearly behind sustained optical flow (`steady-state lag = delta * (1 - K) / K`, where `K ≈ 0.119` for `Q=0.004, R=0.25`, yielding `~7.4x` per-frame motion lag).
   - On `recordings/drive_20261107_143057.mp4` (frame #390 right curve), the stabilizer shifted the image laterally by **>100 px**, adding a wide black left border and pushing the right lane line out of the calibrated BEV canvas.
   - Across 400 frames of `drive_20261107_143057.mp4`, Kalman stabilization caused a **mean lateral offset error of 10.45 cm** (`max = 90.01 cm` on a 35 cm lane), **mean heading error delta of 14.51°** (`max = 119.69°`), and **Pure Pursuit steering command delta of `0.1052` mean / `0.4421` max**.
2. **Calibration frame mismatch**:
   The existing homography `H` in `calibration/ipm_calibration.json` (`640x480 -> 300x450`, `scale = 0.001333 m/px`) assumes a rigid camera-to-ground extrinsic pose. Any uncompensated pre-IPM affine warp `(dx, dy, da)` shifts the camera principal point and ground plane alignment relative to `H`.
3. **Rigid vehicle parts inside the camera FOV**:
   In `recordings/drive_20261107_133924.mp4`, the front chassis, wheels, and L298N heatsink occupy the bottom ~30% of the frame and remain stationary relative to the camera while the track moves, polluting whole-frame GFTT + `estimateAffinePartial2D`.

### Preservation of Existing Calibration

`calibration/ipm_calibration.json` and its backups were **not modified**. Before ever deploying stabilization on a moving car, one of the following engineering improvements would be required:
- Mask out the stationary chassis/heatsink region (`y > ~330`) from feature tracking, **and**
- High-pass filter only high-frequency vibration (rather than constant-position lag against vehicle turns/forward travel) or compose the inverse stabilization transform with `H` (re-validating metric BEV accuracy on the physical track with `calibrate_bev_metric.py`).

---

## 6. Verification & Empirical Benchmark Results

> **Environment Distinction**: All VidGear Kalman execution metrics below were measured on **Windows 11 x86_64**. Pass-through mode, fail-fast behavior, ROS 2 Jazzy imports, and existing regression suites were verified offline on **Ubuntu 24.04 (WSL) + ROS 2 Jazzy**. **Physical Raspberry Pi 5 hardware has NOT yet been benchmarked.**

### 6.1 VidGear `0.3.8` API Verification (Windows 11)

- **Python**: `3.15.2` | **VidGear**: `0.3.8` | **OpenCV**: `5.1.0` | **NumPy**: `2.5.5`
- `from vidgear.gears.stabilizer import Stabilizer, StabilizerMode`: **Verified**
- `StabilizerMode.KALMAN`: **Present and implemented** (`KalmanStabilizer`)
- Immediate frame 0 return (zero buffering): **Verified** (`(480, 640, 3) uint8`)
- Sequential, featureless (`0`/`128`/`255`), and `clean()` lifecycle: **Verified**

### 6.2 Offline A/B Benchmark Results (Windows 11 x86_64, `Q=0.004, R=0.25`)

#### Dataset 1: `recordings/drive_20261107_133924.mp4` (`218` frames, `640x480`)

| Condition | Init (ms) | Avg FPS | Mean (ms) | P50 (ms) | P95 (ms) | Max (ms) | CPU Util | Peak RSS (MB) | Valid BEV |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `stabilize_only_orig` | 0.55 | 35050.5 | 0.03 | 0.03 | 0.05 | 0.09 | 0.0% | 70.0 | — |
| `stabilize_only_kalman` | 528.95 | 124.7 | 8.02 | 8.08 | 9.36 | 10.88 | 419.3% | 109.6 | — |
| `full_orig` | 0.02 | 45.1 | 22.15 | 16.05 | 62.71 | 100.44 | 103.9% | 79.9 | 204 / 218 |
| `full_kalman` | 557.99 | 28.3 | 35.33 | 28.72 | 86.50 | 111.16 | 156.2% | 115.9 | 201 / 218 |

- **BEV Geometry Impact**: Offset delta `mean = 2.07 cm`, `max = 79.23 cm`; Heading delta `mean = 3.48°`, `max = 105.08°`; Pure Pursuit delta `mean = 0.0472`, `max = 0.1741`.
- **Inter-frame MAD**: Camera (standalone) `18.902` vs `19.021`; BEV (full) `20.141` vs `20.297`.

#### Dataset 2: `recordings/drive_20261107_143057.mp4` (`400` frames, `640x480`)

| Condition | Init (ms) | Avg FPS | Mean (ms) | P50 (ms) | P95 (ms) | Max (ms) | CPU Util | Peak RSS (MB) | Valid BEV |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `stabilize_only_orig` | 0.05 | 41450.8 | 0.02 | 0.02 | 0.03 | 0.09 | 0.0% | 69.3 | — |
| `stabilize_only_kalman` | 857.42 | 140.7 | 7.10 | 7.01 | 8.03 | 13.03 | 390.4% | 110.1 | — |
| `full_orig` | 0.03 | 71.3 | 14.03 | 12.19 | 32.90 | 59.94 | 111.1% | 80.4 | 371 / 400 |
| `full_kalman` | 526.51 | 40.6 | 24.64 | 23.55 | 39.67 | 72.90 | 196.2% | 115.8 | 366 / 400 |

- **BEV Geometry Impact**: Offset delta `mean = 10.45 cm`, `max = 90.01 cm`; Heading delta `mean = 14.51°`, `max = 119.69°`; Pure Pursuit delta `mean = 0.1052`, `max = 0.4421`.
- **Inter-frame MAD**: Camera (standalone) `8.313` vs `7.621`; BEV (full) `7.975` vs `7.196`.

#### Real-Time Budget Assessment (20–25 Hz Target)

- The 25 Hz loop budget is **40.0 ms/frame** (50.0 ms at 20 Hz).
- On Windows x86_64, Kalman stabilization adds **~7.1–8.0 ms mean wall time** (`8.0–9.4 ms` P95) at **~390%–419% multi-core CPU utilization** (~32 ms CPU-core time per frame across OpenCV worker threads) and **~35–40 MB peak RSS** per process (VidGear imports + internal RGBA warp buffers). Even on desktop x86_64, `full_kalman` reaches `86.50 ms` P95 on `drive_20261107_133924.mp4`.
- On **Raspberry Pi 5 (4-core ARM Cortex-A76)**, `full_kalman` CPU timing has **not** yet been measured; because `KalmanStabilizer._apply_warp()` internally performs `copyMakeBorder` + `BGR2BGRA` + 4-channel `warpAffine` on every frame in addition to CLAHE + GFTT + LK flow, Pi 5 latency and CPU contention with `bridge.py` / ROS 2 DDS must be measured directly with `perception/benchmark_stabilization.py` before enabling at 25 Hz.

---

## 7. Running Tests & Benchmarks

### Run Unit & Regression Tests

```bash
# Windows (with VidGear 0.3.8 + opencv-python-headless + pytest)
py -m pytest perception/test_frame_stabilizer.py perception/test_bev_lane.py perception/test_pure_pursuit.py -v
py perception/test_ipm.py
py perception/test_video.py --source perception/sample/test.mp4
py teleop/test_logic.py

# Linux / Raspberry Pi 5 (after installing vidgear==0.3.8)
python3 -m pytest perception/test_frame_stabilizer.py perception/test_bev_lane.py perception/test_pure_pursuit.py -v
python3 perception/test_ipm.py
python3 teleop/test_logic.py
```

### Run Offline A/B Benchmark

```bash
python3 perception/benchmark_stabilization.py \
    --video recordings/drive_20261107_133924.mp4 \
    --calibration calibration/ipm_calibration.json \
    --output-dir outputs/stabilization_benchmark
```

Generated outputs:
- `outputs/stabilization_benchmark/benchmark_summary.csv`
- `outputs/stabilization_benchmark/benchmark_per_frame.csv`
- `outputs/stabilization_benchmark/benchmark_summary.txt`
- `outputs/stabilization_benchmark/samples/compare_cam_*.jpg` and `compare_bev_*.jpg`

---

## 8. Raspberry Pi 5 (Ubuntu 24.04 / ROS 2 Jazzy) Offline Deployment

### Dependency Compatibility Analysis (Verified in Ubuntu 24.04 + ROS 2 Jazzy)

On Ubuntu 24.04 (`Python 3.12.3`) with ROS 2 Jazzy:
- System apt packages provide `python3-opencv` (`4.6.0`) and `python3-numpy` (`1.26.4`).
- **CRITICAL WARNING**: Do **NOT** run `pip install opencv-python-headless` or `pip install -r perception/requirements.txt --break-system-packages` over the system ROS 2 environment. Because Debian's `python3-opencv` lacks pip `.dist-info`, pip tries to install `opencv-python-headless` (`5.1.0.95`), which pulls `numpy>=2` (`2.5.5`) and risks ABI incompatibility with ROS 2 Jazzy compiled Python extensions.
- Installing **`vidgear==0.3.8` alone** respects `/usr/lib/python3/dist-packages` `numpy==1.26.4`, `requests`, and `packaging`, only adding `Cython`, `colorlog`, `tqdm`, and `vidgear==0.3.8`.

### Step 1: Online Preparation (Before Going to Track / Offline)

On the Raspberry Pi 5 (while connected to internet during setup):

```bash
sudo apt update
sudo apt install -y python3-opencv python3-numpy python3-pytest v4l-utils
pip install --break-system-packages vidgear==0.3.8
```

Or prepare an **offline wheel bundle** (can be copied via USB/SCP to an offline Pi):

```bash
mkdir -p ~/vidgear_wheels
pip download --dest ~/vidgear_wheels vidgear==0.3.8
# Transfer ~/vidgear_wheels to the Pi, then install completely offline:
pip install --no-index --find-links ~/vidgear_wheels --break-system-packages vidgear==0.3.8
```

### Step 2: Offline Verification (Disconnected from Internet)

```bash
source /opt/ros/jazzy/setup.bash
python3 -c "import cv2, numpy, rclpy, vidgear; from vidgear.gears.stabilizer import Stabilizer, StabilizerMode; print('OK:', cv2.__version__, numpy.__version__, vidgear.__version__)"
python3 -m pytest perception/test_frame_stabilizer.py perception/test_bev_lane.py perception/test_pure_pursuit.py -v
python3 perception/benchmark_stabilization.py --video recordings/drive_20261107_133924.mp4 --output-dir outputs/stabilization_benchmark_pi5
```

Runtime operation requires **no internet connection, no cloud APIs, and no external laptop**.

---

## 9. Known Limitations & Troubleshooting

### Known Limitations
1. **Driving motion lag**: VidGear's `KalmanStabilizer` assumes stationary average camera pose (`X_ = X`), causing lag and black borders during forward driving and turns.
2. **Fixed IPM mismatch**: Stabilization warps are not accounted for in `calibration/ipm_calibration.json`.
3. **Static chassis in bottom FOV**: Visible front wheels / L298N heatsink bias whole-frame optical flow motion estimation.
4. **Pi 5 benchmarks pending**: ARM Cortex-A76 latency and CPU load have not yet been measured on physical Pi 5 hardware.

### Troubleshooting

- **`StabilizationError: Failed to initialize VidGear Kalman stabilizer ... No module named 'vidgear'`**:
  `stabilization_enabled` is `true` on a machine without `vidgear==0.3.8`. Either install `vidgear==0.3.8` using Section 8 or set `stabilization_enabled: false` in `config/bev_lane_params.yaml`.
- **`ValueError: Stabilization mode 'asw' is unsupported`**:
  ASW buffers future frames and adds latency unsafe for real-time steering. Use `stabilization_mode: "kalman"`.
- **`ValueError: Input frame shape ... does not match expected stream shape`**:
  Frame dimensions changed mid-stream after stabilizer initialization. Ensure consistent `width`/`height` before calling `FrameStabilizer.stabilize()`.
- **NumPy 2.x unexpectedly installed on Ubuntu 24.04**:
  Check `python3 -c "import numpy; print(numpy.__version__, numpy.__file__)"`. If `~/.local/lib/python3.12/site-packages/numpy` exists, remove the pip user NumPy/OpenCV packages (`pip uninstall -y numpy opencv-python opencv-python-headless`) so ROS 2 uses `/usr/lib/python3/dist-packages/numpy` (`1.26.4`).
