# Camera Perception & Inverse Perspective Mapping (IPM) Subsystem

This directory contains the vision, lane perception, and Inverse Perspective Mapping (IPM) codebase for the 1:10-scale autonomous vehicle project.

---

## 1. Subsystem Overview & Purpose

The perception subsystem is responsible for processing optical video streams from an onboard forward-facing camera, detecting roadway boundaries, transforming perspective imagery into orthographic Bird's-Eye View (BEV) representations, and providing real-time guidance to the vehicle control system.

### Scope of Current Implementation (Phase v0.2.0)
* **Classical Lane Following**: Extracts lane boundaries from forward-facing video and publishes normalized steering errors to the Pico 2 W onboard 50 Hz PID controller.
* **Inverse Perspective Mapping (IPM / BEV)**: Projective geometric homography pipeline that removes perspective foreshortening and converts forward camera imagery into a planar Bird's-Eye View.
* **Testing & Calibration Tools**: Standalone scripts to calibrate planar homographies, transform still images or videos, benchmark live cameras, and execute automated regression unit tests.

### Planned Future Extensions
* **v0.3.0**: Ground-plane Visual Odometry (VO) tracking feature displacement across consecutive BEV frames.
* **v0.4.0**: Sensor fusion combining visual translation with Pico 2 W ICM-20948 IMU heading (`/imu/data_raw`) to estimate robot pose $(x, y, \theta)$.
* **v0.5.0 / v0.6.0**: 2D spatial trajectory mapping, waypoint recording during manual driving, and autonomous waypoint route replay.

---

## 2. Perception Architecture

### 2.1 Current System Architecture (v0.2.0)

```mermaid
flowchart TD
    subgraph HW["Physical Hardware"]
        CAM["Logitech C615 USB Webcam\n(/dev/video0, 640x480)"]
    end

    subgraph PERCEP["Perception Subsystem (Raspberry Pi 5)"]
        CAP["OpenCV V4L2 VideoCapture\n(cv2.CAP_V4L2, Buffer=1)"]
        LD["Classical Lane Detection\n(Canny + ROI + Hough Lines)"]
        LN["ROS 2 Lane Node\n(lane_node.py @ 20 Hz)"]
        
        CAL["Calibration JSON\n(ipm_calibration.json)"]
        IPM["Headless IPM Runtime\n(ipm_headless.py)"]
        BEV["Bird's-Eye View Output\n(800x600 MP4 / Snapshots)"]
    end

    subgraph VEHICLE["Vehicle Control Boundary (Pico 2 W)"]
        STEER["/pico/steering_error\n(Float32 [-1.0, 1.0])"]
        ESTOP["/pico/estop\n(Bool)"]
        PIDCFG["/pico/pid/config\n(String)"]
        PID["50 Hz Onboard PID\n(pico_firmware/main.py)"]
        SERVO["RC Steering Servo\n(GP18, PWM 50 Hz)"]
    end

    CAM --> CAP
    CAP --> LD
    LD --> LN
    LN -->|20 Hz Normalized Error| STEER
    LN -->|Emergency Stop on Lost Lane| ESTOP
    LN -->|imu_mode=off at startup| PIDCFG
    STEER --> PID
    PID --> SERVO

    CAM -.->|Offline / Live Test| IPM
    CAL -.-> IPM
    IPM -.-> BEV
```

### 2.2 Future Autonomous Architecture (v0.3.0 - v0.6.0)

```mermaid
flowchart TD
    subgraph SENSORS["Sensors"]
        CAM["Logitech C615 Camera"]
        IMU["SparkFun ICM-20948 IMU\n(Pico 2 W)"]
    end

    subgraph PHASE2["v0.2.0 (Current)"]
        BEV["IPM / BEV Engine\n(Ground Plane Projection)"]
    end

    subgraph PHASE3["v0.3.0 (Planned)"]
        VO["Visual Odometry\n(Planar Feature Tracking)"]
    end

    subgraph PHASE4["v0.4.0 (Planned)"]
        FUSION["Pose & Heading Estimator\n(Visual Translation + IMU Gyro)"]
    end

    subgraph PHASE5["v0.5.0 (Planned)"]
        MAP["2D Spatial Trajectory Map"]
        WP["Waypoint Recorder\n(Manual Route Capture)"]
    end

    subgraph PHASE6["v0.6.0 (Planned)"]
        REPLAY["Waypoint Replay Controller"]
    end

    subgraph CONTROL["Vehicle Control (Pratik)"]
        PID["Onboard Pico 50 Hz PID"]
        ACT["L298N Motors & Servo"]
    end

    CAM --> BEV
    BEV -.-> VO
    VO -.-> FUSION
    IMU -.->|/imu/data_raw| FUSION
    FUSION -.-> MAP
    MAP -.-> WP
    WP -.-> REPLAY
    REPLAY -.-> PID
    PID --> ACT
```

---

## 3. Directory Structure & File Manifest

```text
robo/perception/
├── CHANGELOG.md               # Version history and milestone tracking (v0.1.0, v0.2.0)
├── DEVELOPMENT_STATUS.md      # Engineering handoff document for Pratik
├── IPM_DESIGN.md              # Mathematical & architectural design document for IPM
├── LICENSE.lane_detection     # Upstream MIT License (Kandarp-C/Lane_follow_kan)
├── README.md                  # This master developer reference guide
├── requirements.txt           # Python package requirements
├── camera_test.py             # Hardware test: opens camera, reports resolution, saves snapshot
├── create_ipm_calibration.py  # Calibration CLI: computes homography from 4 points & outputs JSON
├── ipm_headless.py            # Runtime transformer: applies BEV to images, videos, and live camera
├── lane_detection.py          # Classical OpenCV lane detection algorithmic library
├── lane_node.py               # ROS 2 Jazzy perception node publishing steering errors
├── test_ipm.py                # Automated regression test suite (5 unit tests)
├── test_video.py              # Headless offline validator running process_frame on test.mp4
├── sample/
│   └── test.mp4               # Benchmark recorded lane tracking video (590 frames, 4.8 MB)
├── bev_lane_node.py           # Active ROS 2 Metric BEV + Pure Pursuit node
├── bev_lane.py                # BEV lane detection and polynomial fitting
├── pure_pursuit.py            # Pure Pursuit steering controller
├── frame_stabilizer.py              # Optional VidGear Kalman frame stabilization wrapper
├── test_frame_stabilizer.py         # Unit tests for frame_stabilizer.py
├── benchmark_stabilization.py       # Reproducible offline A/B stabilization benchmark
├── VIDGEAR_STABILIZATION.md         # VidGear Kalman stabilization guide, benchmarks & deployment
├── imu_camera_compensation.py       # Calibration-gated SO(3) IMU rotational vibration compensator
├── record_camera_imu.py             # Synchronized camera/IMU recorder & FFT timing analyzer
├── benchmark_imu_compensation.py    # Offline A/B/C benchmark (Raw vs VidGear vs IMU)
├── test_imu_camera_compensation.py  # Unit tests for IMU camera compensation & recorder
├── IMU_CAMERA_COMPENSATION.md       # IMU audit, calibration workflow, benchmarks & deployment
└── snapshot.jpg                     # Sample live capture image from camera test (640x480)
```

---

## 4. Hardware & Platform Assumptions

* **Host Computer**: Raspberry Pi 5 Model B (ARM Cortex-A76 quad-core @ 2.4 GHz, 8 GB RAM).
* **Operating System**: Ubuntu 24.04.5 LTS (Linux kernel `6.8.0-1065-raspi`, `aarch64`).
* **Camera Sensor**: Logitech HD Webcam C615.
  * Native sensor resolution: $1920 \times 1080$.
  * Operational resolution: **$640 \times 480$ pixels** (selected for processing throughput and consistency).
  * Video interface: Linux Video4Linux2 (`/dev/video0`).
  * Capture backend: OpenCV V4L2 backend (`cv2.CAP_V4L2`).
* **Microcontroller Interface**: Connected via USB CDC serial (`/dev/ttyACM0` at 115200 baud) to a Raspberry Pi Pico 2 W running MicroPython firmware.

---

## 5. Software Dependencies & Installation

The perception subsystem requires Python 3.12 with OpenCV headless and NumPy. No GUI or display server (X11 / Wayland) is required.

### 5.1 System Packages (Ubuntu 24.04)
```bash
sudo apt update
sudo apt install -y python3-opencv python3-numpy v4l-utils
```

### 5.2 Python Virtual / Pip Environment
> [!IMPORTANT]
> On Ubuntu 24.04 / ROS 2 Jazzy, **do not** run `pip install -r perception/requirements.txt --break-system-packages` over the system ROS 2 packages: `opencv-python-headless` wheels pull `numpy>=2`, which conflicts with `python3-numpy` (`1.26.4`) and ROS 2 Jazzy compiled extensions.

For Raspberry Pi 5 with system ROS 2 Jazzy packages already installed via Section 5.1:
```bash
pip install --break-system-packages vidgear==0.3.8
```
*(In isolated virtual environments without system OpenCV, `pip install -r /home/pi/robo/perception/requirements.txt` installs all standalone dependencies.)*

### 5.3 Camera Device Permissions
Ensure the non-root user `pi` belongs to the `video` group and has read/write permissions to video devices:
```bash
sudo usermod -aG video $USER
sudo chmod 666 /dev/video*
```

---

## 6. Existing Lane-Following Subsystem

The lane-following subsystem implements classical computer vision lane detection based on the upstream repository [Kandarp-C/Lane_follow_kan](https://github.com/Kandarp-C/Lane_follow_kan.git).

### 6.1 Vision Algorithm Pipeline (`lane_detection.py`)
1. **Grayscale & Gaussian Blur**: Reduces high-frequency noise.
2. **Canny Edge Detection**: Detects strong intensity gradients using lower (`canny_low=50`) and upper (`canny_high=150`) thresholds.
3. **Trapezoidal Region of Interest (ROI)**: Masks out the upper region of the scene, retaining the lower roadway surface (`roi_top=0.55` = bottom 45% of image).
4. **Hough Line Transform**: Detects line segments with accumulator threshold 25, minimum length 25 px, and maximum gap 60 px.
5. **Boundary Grouping & Linear Regression**: Splits line segments into left ($m < 0$) and right ($m > 0$) lane boundaries, applies linear regression (`np.polyfit(..., 1)`), and calculates the lane center at a forward lookahead row (`lookahead=0.75` = 75% down the image).
6. **Error Normalization**: Calculates the lateral error between the optical center ($X=320$) and the lane midpoint, normalized to $[-1.0, +1.0]$.

### 6.2 ROS 2 Lane Perception Node (`lane_node.py`)
* **Execution Frequency**: $20\text{ Hz}$.
* **Subscribed Camera**: Index 0 (`/dev/video0`) via V4L2.
* **Published ROS 2 Topics**:
  * `/pico/steering_error` (`std_msgs/msg/Float32`): Normalized steering error $[-1.0, +1.0]$.
  * `/pico/estop` (`std_msgs/msg/Bool`): Emergency stop trigger.
  * `/pico/pid/config` (`std_msgs/msg/String`): Sends `{"cmd":"pid_config","imu_mode":"off"}` 2 seconds after startup.
* **Safety Contract**:
  * **The perception node NEVER enables drive motors.** Motors are only enabled explicitly by the vehicle controller or user.
  * **Lost-Lane Timeout**: If both lane boundaries remain undetected for $> 0.4\text{ s}$ (`lost_timeout`), the node publishes an active emergency stop (`estop=True`) to `/pico/estop`.

### 6.3 Running the Lane Perception Node
```bash
cd /home/pi/robo
./scripts/run_lane.sh
```

---

## 7. Inverse Perspective Mapping (IPM) & BEV Architecture

Inverse Perspective Mapping rectifies the forward perspective distortion, producing a top-down, orthographic view of the ground plane.

### 7.1 Separation of Concerns
The IPM implementation cleanly separates calibration from runtime transformation:
1. **Calibration Phase (`create_ipm_calibration.py`)**: Computes the homography matrix $\mathbf{H} \in \mathbb{R}^{3 \times 3}$ from four source quadrilateral points and stores it in a standalone JSON file.
2. **Runtime Transformation (`ipm_headless.py`)**: Loads the precomputed JSON, validates frame dimensions against the calibration, and executes fast perspective warping without recomputing matrices.

---

## 8. IPM Calibration Workflow

To calibrate the Bird's-Eye View for the vehicle:

```
Step 1: Capture Floor Image ---> Step 2: Extract 4 Corners ---> Step 3: Run Calibration Tool ---> Step 4: Validate BEV
(camera_test.py)                 (TL, TR, BR, BL in px)         (create_ipm_calibration.py)       (ipm_headless.py)
```

### 8.1 Capturing a Reference Calibration Frame
Place the car on a flat floor where a known rectangular marker or grid is visible:
```bash
python3 /home/pi/robo/perception/camera_test.py
```
This saves `perception/snapshot.jpg` ($640 \times 480$).

### 8.2 Selecting the Four Source Quadrilateral Points
Identify the pixel coordinates $(u, v)$ of the four corners of a rectangular region on the road plane in strict clockwise/counter-clockwise order:
1. **Top-Left (TL)**: Far-left corner.
2. **Top-Right (TR)**: Far-right corner.
3. **Bottom-Right (BR)**: Near-right corner.
4. **Bottom-Left (BL)**: Near-left corner.

### 8.3 Generating the Calibration JSON
Run `create_ipm_calibration.py`:
```bash
python3 /home/pi/robo/perception/create_ipm_calibration.py \
    --width 640 \
    --height 480 \
    --points "100,80;540,80;540,430;100,430" \
    --output-width 800 \
    --output-height 600 \
    --output calibration/ipm_calibration.json
```

#### CLI Argument Reference (`create_ipm_calibration.py`):
| Argument | Type | Default | Description |
| :--- | :--- | :--- | :--- |
| `--width` | `int` | *Required* | Width of source image ($640$) |
| `--height` | `int` | *Required* | Height of source image ($480$) |
| `--points` | `str` | *Required* | Four pairs: `"TL_X,TL_Y;TR_X,TR_Y;BR_X,BR_Y;BL_X,BL_Y"` |
| `--output-width` | `int` | `800` | Output BEV raster width |
| `--output-height`| `int` | `600` | Output BEV raster height |
| `--output` | `str` | `calibration/ipm_calibration.json` | Path to output JSON |

---

## 9. Calibration JSON Specification

The generated calibration file defines the spatial contract for BEV warping:

```json
{
    "source_image_width": 640,
    "source_image_height": 480,
    "source_points_px": [
        [100.0, 80.0],
        [540.0, 80.0],
        [540.0, 430.0],
        [100.0, 430.0]
    ],
    "destination_width_px": 800,
    "destination_height_px": 600,
    "homography": [
        [1.8181818181818181, 0.0, -181.8181818181818],
        [0.0, 1.7114285714285714, -136.9142857142857],
        [0.0, 0.0, 1.0]
    ],
    "point_order": [
        "top_left",
        "top_right",
        "bottom_right",
        "bottom_left"
    ],
    "physical_scale": null,
    "status": "pixel-calibrated; physical scale not established"
}
```

* **`physical_scale: null`**: Explicitly indicates that metric scaling (meters per pixel) is unestablished in v0.2.0. The transformation is currently a pixel-to-pixel perspective projection.

---

## 10. How to Run IPM Transformation (`ipm_headless.py`)

`ipm_headless.py` provides an all-in-one headless runtime for transforming images, video files, or live V4L2 cameras.

### 10.1 Transforming a Single Still Image
```bash
python3 /home/pi/robo/perception/ipm_headless.py \
    --source perception/snapshot.jpg \
    --calibration calibration/ipm_calibration.json \
    --output /tmp/bev_output.jpg
```

### 10.2 Transforming a Recorded Video File
```bash
python3 /home/pi/robo/perception/ipm_headless.py \
    --source perception/sample/test.mp4 \
    --calibration calibration/ipm_calibration.json \
    --output /tmp/bev_video.mp4 \
    --max-frames 150 \
    --snapshot-every 50
```

### 10.3 Transforming a Live Camera Stream
```bash
python3 /home/pi/robo/perception/ipm_headless.py \
    --source 0 \
    --calibration calibration/ipm_calibration.json \
    --output /tmp/live_bev.mp4 \
    --camera-width 640 \
    --camera-height 480 \
    --max-frames 200 \
    --snapshot-every 50 \
    --fps 20
```

#### CLI Argument Reference (`ipm_headless.py`):
| Argument | Type | Default | Description |
| :--- | :--- | :--- | :--- |
| `--source` | `str` | *Required* | Image file path, video file path, or camera device index (e.g. `0`) |
| `--calibration` | `str` | *Required* | Path to input IPM calibration JSON file |
| `--output` | `str` | *Required* | Destination path for output image (`.jpg`/`.png`) or video (`.mp4`) |
| `--camera-width` | `int` | `640` | Requested V4L2 camera capture width |
| `--camera-height`| `int` | `480` | Requested V4L2 camera capture height |
| `--max-frames` | `int` | `0` | Number of frames to process ($0$ = continuous until end/interrupt) |
| `--snapshot-every`| `int`| `0` | Save periodic JPEG snapshot every $N$ frames ($0$ = disabled) |
| `--fps` | `float`| `20.0` | Output video container playback frame rate |
| `--fourcc` | `str` | `mp4v` | FourCC video codec identifier |

---

## 11. Automated Regression Unit Tests

The regression test suite validates that the transformation engine enforces dimensional integrity, mathematical invertibility, and input geometry.

### 11.1 Running the Test Suite
```bash
cd /home/pi/robo
python3 perception/test_ipm.py
python3 -m pytest perception/test_imu_camera_compensation.py perception/test_frame_stabilizer.py perception/test_bev_lane.py perception/test_pure_pursuit.py -v
```

For VidGear Kalman stabilization architecture, offline A/B benchmark results, IPM calibration findings, and Raspberry Pi 5 deployment instructions, see [`perception/VIDGEAR_STABILIZATION.md`](VIDGEAR_STABILIZATION.md).

For IMU-assisted rotational vibration compensation, synchronized data collection/FFT analysis, calibration requirements, and offline A/B/C validation results, see [`perception/IMU_CAMERA_COMPENSATION.md`](IMU_CAMERA_COMPENSATION.md).

### 11.2 Verified Test Coverage
1. `test_valid_transformation_dimensions`: Validates that a $640 \times 480$ frame is warped to exactly $800 \times 600 \times 3$.
2. `test_rejects_wrong_input_resolution`: Validates that passing a $1280 \times 720$ frame against a $640 \times 480$ calibration raises a descriptive `ValueError`.
3. `test_rejects_malformed_homography`: Validates that non-$3 \times 3$ matrices raise `ValueError`.
4. `test_rejects_singular_homography`: Validates that singular matrices ($|\det| < 10^{-12}$) raise `ValueError`.
5. `test_generator_rejects_invalid_quadrilateral`: Validates that self-intersecting or non-convex point sets are rejected by `validate_quadrilateral()`.

---

## 12. Headless Execution Constraints

Because the vehicle operates without an attached monitor over an SSH connection, all vision tools comply with headless operational rules:
* **No `cv2.imshow()` or `cv2.waitKey()` in core paths**: Direct display calls will crash with Qt/X11 connection errors under SSH.
* **Disk Output**: Visual outputs are saved as serialized image files (`.jpg`/`.png`), video files (`.mp4`), or published over ROS 2 topics (`/lane/debug_image`).
* **OpenCV Package**: Utilizes `opencv-python-headless` or system `python3-opencv` without X11 GUI dependencies.

---

## 13. Verified Performance Results on Raspberry Pi 5

Benchmarking performed on production hardware (Raspberry Pi 5, Broadcom BCM2712 Cortex-A76):

| Measurement | Benchmark Result | Notes |
| :--- | :--- | :--- |
| **Camera Configuration** | $640 \times 480$ @ V4L2 index 0 | Logitech C615 USB webcam |
| **BEV Resolution** | $800 \times 600$ pixels | Bilinear interpolation (`INTER_LINEAR`) |
| **Frames Processed** | 200 frames | Processed consecutively in headless mode |
| **Elapsed Wall-Clock Time** | $13.60\text{ seconds}$ | Includes V4L2 read, warping, MP4 encode |
| **Processing Throughput** | **$14.70\text{ FPS}$** | Average throughput across 200 frames |
| **Video Playback Flag (`--fps`)** | $20\text{ FPS}$ | Sets MP4 playback rate; does not dictate throughput |

---

## 14. Known Limitations & Constraints

1. **Synthetic vs. Physical Calibration**:
   * The current homography was generated using synthetic test coordinates $[(100, 80), (540, 80), (540, 430), (100, 430)]$.
   * A snapshot captured with this calibration will show warped floor features, but **it is not yet calibrated to the actual physical track dimensions**. Physical ground markers must be measured.
2. **Legacy Calibration Warning**:
   * An earlier calibration existed for $1920 \times 1080$ using points `(912, 526)`, `(1160, 525)`, `(1498, 940)`, `(548, 924)`. That calibration was captured with a different camera angle and **does not apply** to the current $640 \times 480$ deployment.
3. **Planar Assumption ($Z=0$)**:
   * Any object protruding vertically above the flat ground surface (such as walls, cones, or furniture) violates the homography assumption and appears stretched radially across the BEV output.
4. **Camera Pitch Sensitivity**:
   * Because camera orientation is baked into the homography, physical camera tilt changes or suspension pitch fluctuations will cause apparent shifts in the BEV plane. The camera mount must remain rigid.

---

## 15. Troubleshooting Guide

### Issue 1: `[ERROR] Failed to open camera index 0 (/dev/video0)!`
* **Root Cause**: Linux user permissions or busy device.
* **Resolution**:
  ```bash
  sudo chmod 666 /dev/video*
  sudo usermod -aG video $USER
  lsof /dev/video0  # Check if another process has the camera open
  ```

### Issue 2: `ValueError: Frame is 1280x720, but calibration expects 640x480`
* **Root Cause**: The calibration JSON was generated for a different camera resolution than the active stream.
* **Resolution**: Either pass matching `--camera-width` and `--camera-height` parameters, or re-run `create_ipm_calibration.py` with the resolution of your source.

### Issue 3: `ValueError: Points must form a convex quadrilateral in TL, TR, BR, BL order`
* **Root Cause**: The supplied coordinates self-intersect (bow-tie) or are ordered incorrectly.
* **Resolution**: Order points strictly as Top-Left, Top-Right, Bottom-Right, Bottom-Left.

---

## 16. Next Development Tasks for Pratik

1. **Physical Track Calibration**: Capture a snapshot on the competition track with four tape markers placed at known distances and generate `calibration/competition_ipm.json`.
2. **Metric Scale Factor**: Measure meters-per-pixel along $X$ and $Y$ and update the calibration JSON.
3. **ROS 2 BEV Node**: Implement `perception/bev_node.py` to stream `/camera/bev/image_raw`.
4. **Visual Odometry (VO)**: Implement planar feature tracking on BEV frames to estimate frame-to-frame vehicle translation $(\Delta X, \Delta Y)$.
