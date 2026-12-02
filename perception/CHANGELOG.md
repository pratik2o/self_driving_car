# Perception Subsystem Changelog

All notable changes to the Camera Perception and Inverse Perspective Mapping (IPM) subsystem are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

---

## [Unreleased]

### Planned - v0.3.0 (Visual Odometry)
- Planar feature detection and optical flow tracking on the Bird's-Eye View ground plane.
- Frame-to-frame rigid body translation estimation $(\Delta X, \Delta Y)$.
- Metric ground calibration establishing physical meters-per-pixel ratio $(s_x, s_y)$.
- Outlier rejection and feature tracking quality scoring.

### Planned - v0.4.0 (IMU Fusion & Robot Pose)
- Ingestion of Pico 2 W SparkFun ICM-20948 sensor streams (`/imu/data_raw` and `/imu/mag`).
- Coordinate frame alignment conforming to ROS REP-103 conventions.
- Sensor time synchronization between camera frames and 20 Hz IMU packets.
- Extended Kalman Filter (EKF) or complementary filter fusing visual translation with gyro heading.
- Continuous estimation of robot pose $[X_w, Y_w, \theta]^T$.

### Planned - v0.5.0 (Spatial 2D Trajectory Mapping & Waypoint Recording)
- 2D trajectory visualizer and historical path logging.
- Manual driving waypoint recording mechanism (timestamp, coordinates, heading, speed).
- Waypoint serialization to disk (JSON / CSV route files).

### Planned - v0.6.0 (Autonomous Waypoint Replay)
- Pure pursuit or path-following controller consuming saved waypoints.
- Closed-loop steering and velocity command generation preserving Pratik's Pico PID controller.

---

## [0.2.0] - 2026-11-06

### Added
- **IPM Calibration Generator (`perception/create_ipm_calibration.py`)**:
  - Computes an 8-DOF planar projective homography $\mathbf{H} \in \mathbb{R}^{3 \times 3}$ using OpenCV `cv2.getPerspectiveTransform()`.
  - Accepts four user-specified source points ordered strictly as Top-Left (TL), Top-Right (TR), Bottom-Right (BR), and Bottom-Left (BL).
  - Enforces geometric quadrilateral convexity checks via `cv2.isContourConvex()`, minimum area threshold ($\ge 100\text{ px}^2$), and matrix non-singularity ($|\det(\mathbf{H})| \ge 10^{-12}$).
  - Exports a structured, reusable JSON specification (`calibration/ipm_calibration.json`).
  - Explicitly documents `physical_scale: null` and status indicating pixel calibration only.
- **Headless IPM Runtime (`perception/ipm_headless.py`)**:
  - Implements `IPMTransformer` class for headless inverse perspective warping using `cv2.warpPerspective()`.
  - Supports still images, recorded video files, and live V4L2 camera devices (e.g. index 0).
  - Enforces strict input resolution validation: raises `ValueError` if frame dimensions do not match calibration specifications.
  - Generates full-resolution Bird's-Eye View (BEV) MP4 video recordings and periodic JPEG snapshots.
  - Profiles real-time processing throughput and reports average FPS.
- **Automated Regression Suite (`perception/test_ipm.py`)**:
  - Five automated regression unit tests covering:
    1. Correct output transformation dimensions ($(480, 640) \to (600, 800)$).
    2. Rejection of incompatible input resolution ($(720, 1280)$ against $640 \times 480$ calibration).
    3. Rejection of malformed homography matrices (non-$3 \times 3$).
    4. Rejection of singular homography matrices ($|\det| < 10^{-12}$).
    5. Rejection of invalid, self-intersecting, or non-convex quadrilaterals.
  - All 5 regression tests executed and verified passing on Raspberry Pi 5.
- **Engineering Documentation**:
  - Detailed design architecture document (`perception/IPM_DESIGN.md`).
  - Subsystem status and developer handoff specification (`perception/DEVELOPMENT_STATUS.md`).

### Verified Benchmarks (Raspberry Pi 5)
- **Live Camera Capture**: Processed 200 consecutive frames from Logitech C615 ($640 \times 480 \to 800 \times 600$) in $13.60\text{ seconds}$.
- **Processing Throughput**: Average single-threaded CPU processing speed of **$14.70\text{ FPS}$**.
- **Transformation Correctness**: Verified with synthetic test quad $[(100, 80), (540, 80), (540, 430), (100, 430)]$ outputting $800 \times 600$ image.

### Known Limitations (Pending Resolution)
- Physical ground-plane calibration has not yet been collected on the competition track surface.
- Metric scale factor ($s_x, s_y$ in meters/pixel) is unestablished.
- ROS 2 BEV publisher node (`bev_node.py`) is not yet implemented; IPM currently runs as an offline/testing script.

---

## [0.1.0] - 2026-11-05

### Added
- **Classical Lane Detection (`perception/lane_detection.py`)**:
  - Ported and modularized classical lane detection pipeline from upstream `Kandarp-C/Lane_follow_kan`.
  - Configurable Canny edge detection, trapezoidal Region of Interest (ROI) mask, Hough line transform, and linear line regression.
  - Computes lateral error in pixels relative to camera optical center at a defined forward lookahead row.
- **ROS 2 Jazzy Perception Node (`perception/lane_node.py`)**:
  - Captures frames from V4L2 camera index 0 at $640 \times 480$ at $20\text{ Hz}$.
  - Computes normalized lateral steering error $[-1.0, +1.0]$ and publishes to `/pico/steering_error`.
  - Passive safety architecture: node never enables driving motors.
  - Lost-lane emergency stop: publishes active `/pico/estop` `Bool(True)` if lane is undetected for $> 0.4\text{ s}$.
  - IMU coordination: automatically sends `{"cmd":"pid_config","imu_mode":"off"}` to `/pico/pid/config` 2 seconds after launch.
- **Offline Validation Tool (`perception/test_video.py`)**:
  - Headless test harness evaluating detection accuracy on `sample/test.mp4`.
  - Verified: 590 frames, 67.1% valid lane detection rate, normalized error range $[-0.3986, +0.2344]$.
- **Hardware Integration Test (`perception/camera_test.py`)**:
  - Standalone script confirming V4L2 device availability and saving `snapshot.jpg`.

