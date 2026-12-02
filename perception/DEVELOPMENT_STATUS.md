# Perception Subsystem: Development Status & Handoff Specification

> **Document Type**: Developer Handoff Document  
> **Author**: Perception Subsystem Lead  
> **Recipient**: Pratik (Vehicle Control, Firmware & Integration Lead)  
> **Project**: 1:10 Autonomous Vehicle Competition Platform  
> **Current Milestone**: Phase v0.2.0 (IPM / BEV Subsystem)  
> **Date**: 2026-11-06  
> **Target Hardware**: Raspberry Pi 5 (Ubuntu 24.04.5 LTS, ROS 2 Jazzy)

---

## 1. Executive Summary & Handoff Scope

This document provides a formal, self-contained handoff specification for the perception subsystem. It details what has been implemented, what has been empirically verified on the Raspberry Pi 5 hardware, what remains planned for future phases, and the immediate next steps required to transition from planar pixel warping to closed-loop autonomous navigation.

### Core Architecture Division of Responsibilities
* **Perception Subsystem (My Responsibility)**:
  * Camera drivers, V4L2 acquisition, and headless image capture (`Logitech C615`).
  * Classical Hough-based lane detection (`lane_detection.py`, `lane_node.py`).
  * Inverse Perspective Mapping (IPM) & Bird's-Eye View (BEV) generation (`create_ipm_calibration.py`, `ipm_headless.py`).
  * Automated testing and validation suites (`test_ipm.py`, `test_video.py`).
  * Future visual odometry, ground feature tracking, and visual pose estimation.
* **Vehicle Control & Embedded Platform (Pratik's Responsibility)**:
  * Raspberry Pi Pico 2 W firmware (`pico_firmware/main.py`), 50 Hz PID controller, and ICM-20948 IMU driver.
  * L298N motor driver PWM and RC steering servo calibration.
  * ROS 2 serial communication bridge (`bridge/bridge.py`).
  * Hardware power distribution and vehicle safety watchdogs.

> [!IMPORTANT]
> **Safety Boundary Notice**:  
> All perception nodes conform to a strict non-intervention safety rule: **the perception subsystem NEVER enables drive motors**. It only publishes steering corrections (`/pico/steering_error`) and emergency stop requests (`/pico/estop`). The existing lane-following pipeline and Pratik's vehicle control systems remain fully functional and must not be broken during perception updates.

---

## 2. Feature & Subsystem Status Matrix

| Module / Capability | File Path | Phase | Implementation Status | Verification Status | Operational Notes |
| :--- | :--- | :---: | :---: | :---: | :--- |
| **V4L2 Camera Capture** | `perception/camera_test.py` | v0.1.0 | **IMPLEMENTED** | **VERIFIED ON HARDWARE** | Opens index 0 (`/dev/video0`), captures $640 \times 480$, saves snapshot. |
| **Classical Lane Detection** | `perception/lane_detection.py` | v0.1.0 | **IMPLEMENTED** | **VERIFIED OFFLINE** | Upstream port; Hough transform + linear regression; fits road markings. |
| **ROS 2 Lane Node** | `perception/lane_node.py` | v0.1.0 | **IMPLEMENTED** | **VERIFIED IN ROS 2** | Publishes `/pico/steering_error` at 20 Hz; triggers `/pico/estop` on lost lane. |
| **Lane Test Harness** | `perception/test_video.py` | v0.1.0 | **IMPLEMENTED** | **VERIFIED OFFLINE** | Evaluates `sample/test.mp4` (590 frames, 67.1% valid lane detection). |
| **IPM Calibration Tool** | `perception/create_ipm_calibration.py` | v0.2.0 | **IMPLEMENTED** | **VERIFIED ON PI 5** | Generates homography from 4 points (TL, TR, BR, BL); validates convexity. |
| **Headless IPM Runtime** | `perception/ipm_headless.py` | v0.2.0 | **IMPLEMENTED** | **VERIFIED ON PI 5** | Warps images, videos, and live V4L2 streams to BEV without X11 display. |
| **IPM Regression Suite** | `perception/test_ipm.py` | v0.2.0 | **IMPLEMENTED** | **VERIFIED ON PI 5** | 5 unit tests pass (dimension checks, resolution guard, singular matrix, convex quad). |
| **Physical Ground Calibration** | `calibration/ipm_calibration.json` | v0.2.0 | **PARTIAL** | **UNVERIFIED ON TRACK** | Synthetic test calibration exists; physical ground-plane calibration is PENDING. |
| **Metric Scale Factor ($s_x, s_y$)**| N/A | v0.2.0 | **PENDING** | **UNVERIFIED** | Homography is pixel-to-pixel; meters-per-pixel ratio is unestablished. |
| **ROS 2 BEV Stream Publisher** | N/A | v0.2.0 | **PLANNED** | **NOT IMPLEMENTED** | No ROS 2 node currently publishes `/camera/bev/image_raw`. |
| **Visual Odometry (VO)** | N/A | v0.3.0 | **PLANNED** | **NOT IMPLEMENTED** | Ground feature tracking and frame-to-frame translation estimation. |
| **IMU Fusion & Pose (x, y, θ)**| N/A | v0.4.0 | **PLANNED** | **NOT IMPLEMENTED** | Fusing BEV translation with Pico ICM-20948 heading (`/imu/data_raw`). |
| **Spatial 2D Trajectory Map** | N/A | v0.5.0 | **PLANNED** | **NOT IMPLEMENTED** | Maintaining historical path and coordinate grid. |
| **Waypoint Record & Replay** | N/A | v0.5.0+ | **PLANNED** | **NOT IMPLEMENTED** | Recording manual drives and executing autonomous trajectory tracking. |

---

## 3. Verified Benchmark & Experimental Results

The following empirical results were executed, logged, and verified directly on the Raspberry Pi 5 deployment hardware:

### 3.1 Synthetic Homography Generation & Transformation
* **Input Resolution**: $640 \times 480$ pixels.
* **Selected Quadrilateral Points**:
  * Top-Left (TL): $(100.0, 80.0)$
  * Top-Right (TR): $(540.0, 80.0)$
  * Bottom-Right (BR): $(540.0, 430.0)$
  * Bottom-Left (BL): $(100.0, 430.0)$
* **Target BEV Dimensions**: $800 \times 600$ pixels.
* **Output Artifact**: Generated `calibration/ipm_calibration.json` successfully loaded by `IPMTransformer`.
* **Validation**: Output image verified at exactly $800 \times 600 \times 3$ with file size 32,745 bytes.

### 3.2 Automated Regression Suite (`test_ipm.py`)
Execution of the five-point test suite on the Pi:
```bash
python3 /home/pi/robo/perception/test_ipm.py
```
* **Results**:
  1. `test_valid_transformation_dimensions`: **PASSED** (Returns exactly $800 \times 600 \times 3$).
  2. `test_rejects_wrong_input_resolution`: **PASSED** (Rejects mismatched aspect ratios).
  3. `test_rejects_malformed_homography`: **PASSED** (Rejects non-$3 \times 3$ matrices).
  4. `test_rejects_singular_homography`: **PASSED** (Rejects matrices with zero determinant).
  5. `test_generator_rejects_invalid_quadrilateral`: **PASSED** (Rejects self-intersecting / bow-tie geometry).
* **Execution Duration**: $0.877\text{ seconds}$ across 5 tests.
* **Scope Limitation**: Passing these tests proves **mathematical consistency and runtime robustness**; it does not prove physical ground-plane accuracy.

### 3.3 Live Camera Benchmarking (`ipm_headless.py`)
Executed against the live Logitech C615 USB camera connected to `/dev/video0`:

| Benchmark Metric | Measured Result |
| :--- | :--- |
| **Requested Camera Resolution** | $640 \times 480$ |
| **Reported Camera Resolution** | $640 \times 480$ |
| **BEV Output Resolution** | $800 \times 600$ |
| **Frames Processed** | 200 frames |
| **Elapsed Wall-Clock Time** | $13.60\text{ seconds}$ |
| **Measured Processing Throughput** | **$14.70\text{ FPS}$** |
| **Recorded Video File** | MP4 format (valid, re-opened via `cv2.VideoCapture`) |
| **Periodic Snapshots** | 4 JPEG images written successfully |

> [!NOTE]
> The CLI flag `--fps 20` specifies the container playback rate for `cv2.VideoWriter`. The actual hardware processing throughput was **$14.70\text{ FPS}$**. On the single-threaded CPU implementation, camera frame capture latency and bilinear interpolation across an $800 \times 600$ canvas account for the timing.

### 3.4 Live Visual Snapshot Inspection
A live transformed snapshot was generated and retrieved. The image verified that:
* The perspective warping pipeline executes cleanly without segfaults or memory leaks.
* Visual artifacts observed: Lab equipment on the left, a wall on the right, floor cables, and chassis hardware were visible as stretched diagonal features.
* **Root Cause**: The calibration points used were synthetic test coordinates, not points measured on an active floor grid. This is a **calibration parameter limitation**, not a software or algorithmic fault.

---

## 4. Current Known Limitations & Technical Debt

1. **Legacy vs. Current Calibration Mismatch**:
   * An earlier calibration attempt existed for a $1920 \times 1080$ view with points `(912, 526)`, `(1160, 525)`, `(1498, 940)`, `(548, 924)`.
   * That calibration does **NOT** match the current camera mount, pitch angle, or $640 \times 480$ operational resolution. It must not be deployed for competition driving.
2. **Missing Physical Scale ($s_x, s_y$)**:
   * The BEV output is currently unscaled pixels. Physical distances ($X$ meters forward, $Y$ meters lateral) cannot yet be derived.
3. **Flat Ground Assumption**:
   * Vertical objects (walls, obstacles, human legs) violate the planar assumption ($Z=0$) and appear as long distorted radial streaks. The ground plane must remain obstacle-free for valid ground mapping.
4. **No ROS 2 BEV Topic**:
   * `ipm_headless.py` is currently a standalone offline/live testing script. It does not publish a ROS 2 `sensor_msgs/msg/Image` topic. `lane_node.py` still operates directly on raw perspective frames.
5. **Single-Threaded CPU Throughput**:
   * Processing 200 frames at $14.70\text{ FPS}$ is adequate for initial testing, but real-time visual odometry at high vehicle speeds ($> 1\text{ m/s}$) will require at least $20 - 30\text{ FPS}$.

---

## 5. Instructions for the Next Developer (Pratik)

Pratik, follow these instructions to inspect, verify, and extend the perception subsystem:

### 5.1 Environment Sanity Check
Confirm that the camera device is accessible by user `pi`:
```bash
ls -l /dev/video*
# If permission denied: sudo chmod 666 /dev/video* && sudo usermod -aG video $USER
```

Verify that OpenCV headless and NumPy are functional:
```bash
python3 -c "import cv2, numpy; print('OpenCV:', cv2.__version__, '| NumPy:', numpy.__version__)"
# Expected: OpenCV: 4.6.0 | NumPy: 1.26.4
```

### 5.2 Execute the Automated Regression Test Suite
Always run the unit tests before and after making changes:
```bash
cd /home/pi/robo
python3 perception/test_ipm.py
```
*Expected: 5 tests pass (`OK`).*

### 5.3 Test the Existing Lane-Following Pipeline (Perspective Mode)
Before modifying vision nodes, verify that the existing Hough lane detector functions on recorded video:
```bash
python3 perception/test_video.py --source perception/sample/test.mp4
```
*Expected: 590 frames processed, ~67% lane detection rate.*

To run the ROS 2 lane perception node against live camera input:
```bash
./scripts/run_lane.sh
```
*In another terminal:*
```bash
source /opt/ros/jazzy/setup.bash
ros2 topic echo /pico/steering_error
```

---

## 6. Immediate Next Tasks (Ranked Priority)

### Priority 1: Physical Ground Calibration on Competition Track
* **Task**: Place four high-contrast tape markers on the flat floor forming a known physical rectangle (e.g., $1.0\text{ m}$ forward $\times 0.5\text{ m}$ wide).
* **Action**:
  1. Position vehicle on the track.
  2. Run `python3 perception/camera_test.py` to capture `snapshot.jpg`.
  3. Extract the pixel coordinates $(u, v)$ of the four tape corners (TL, TR, BR, BL).
  4. Generate the competition calibration:
     ```bash
     python3 perception/create_ipm_calibration.py \
         --width 640 --height 480 \
         --points "TL_X,TL_Y;TR_X,TR_Y;BR_X,BR_Y;BL_X,BL_Y" \
         --output-width 800 --output-height 600 \
         --output calibration/competition_ipm.json
     ```
  5. Run `ipm_headless.py` to visually confirm that the tape rectangle warps into a true orthogonal rectangle.

### Priority 2: Establish Metric Scale Factor ($s_x, s_y$)
* **Task**: Calculate the physical resolution of the BEV canvas:
  $$s_x = \frac{\text{Physical Length (meters)}}{\text{BEV Height (pixels)}}, \quad s_y = \frac{\text{Physical Width (meters)}}{\text{BEV Width (pixels)}}$$
* **Action**: Update `calibration/competition_ipm.json` with the measured values:
  `"physical_scale": {"meters_per_pixel_x": sx, "meters_per_pixel_y": sy}`.

### Priority 3: Create ROS 2 BEV Wrapper Node (`bev_node.py`)
* **Task**: Implement a lightweight ROS 2 Jazzy node that subscribes to raw camera frames or captures via V4L2 and publishes:
  * `/camera/bev/image_raw` (`sensor_msgs/msg/Image`)
  * `/camera/bev/camera_info` (`sensor_msgs/msg/CameraInfo`)
* **Constraint**: Ensure `lane_node.py` continues to publish to `/pico/steering_error` without interruption.

### Priority 4: Performance Optimization for $\ge 25\text{ FPS}$
* **Task**: Test downsampled BEV canvas ($400 \times 300$) or implement precomputed `cv2.remap` coordinate tables to increase transformation throughput beyond the current $14.70\text{ FPS}$.

---

## 7. Open Technical Questions for Pratik

Before integrating BEV with the Pico vehicle controller, the following hardware interface parameters must be confirmed:

1. **Camera Mechanical Rigidity**:
   * Is the Logitech C615 camera mount completely rigid, or does it flex under motor vibration? If pitch varies during driving, dynamic IMU pitch compensation will be required.
2. **Camera Optical Center Alignment**:
   * Is the camera centered precisely along the vehicle longitudinal centerline, or is it offset laterally? An offset requires an extrinsic translation term $\Delta Y$.
3. **IMU Coordinate Frame Alignment**:
   * Does the ICM-20948 IMU yaw angle $\theta$ increase counter-clockwise (standard ROS REP-103) or clockwise on the Pico? (Currently `direction = -1` in `pico_firmware/main.py`).
4. **Motor Power Distribution**:
   * Confirm that the RC servo and L298N motor driver are powered from an external battery/BEC supply with common ground, and not from the Pico 2 W VBUS pin.

