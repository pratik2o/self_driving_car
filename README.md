# Raspberry Pi & Pico 2 W ROS 2 Autonomous Robot Workspace

A complete robotics framework connecting a **Raspberry Pi 5** running **ROS 2 Jazzy (Ubuntu 24.04)** to a **Raspberry Pi Pico 2 W (RP2350)** running **MicroPython** over USB serial (`/dev/ttyACM0`).

The system integrates an onboard **50 Hz PID steering controller**, a **SparkFun ICM-20948 9-DOF IMU**, an **L298N dual motor driver**, an **RC steering servo**, and a **Logitech C615 USB camera** for lane perception and **Inverse Perspective Mapping (IPM / Bird's-Eye View)**, built on a **14.7 cm wheelbase** 1:10-scale chassis.

---

## 👥 Subsystem Division of Responsibilities

To facilitate modular development and collaborative handoff between engineering domains:

| Subsystem / Layer | Primary Owner | Module / Files | Responsibilities & Boundaries |
| :--- | :--- | :--- | :--- |
| **Perception & Vision** | **Vision Engineer** (Author) | [`perception/`](file:///home/pi/robo/perception/)<br>• [`README.md`](file:///home/pi/robo/perception/README.md)<br>• [`IPM_DESIGN.md`](file:///home/pi/robo/perception/IPM_DESIGN.md)<br>• [`DEVELOPMENT_STATUS.md`](file:///home/pi/robo/perception/DEVELOPMENT_STATUS.md)<br>• [`CHANGELOG.md`](file:///home/pi/robo/perception/CHANGELOG.md)<br>• [`create_ipm_calibration.py`](file:///home/pi/robo/perception/create_ipm_calibration.py)<br>• [`ipm_headless.py`](file:///home/pi/robo/perception/ipm_headless.py)<br>• [`test_ipm.py`](file:///home/pi/robo/perception/test_ipm.py)<br>• [`lane_node.py`](file:///home/pi/robo/perception/lane_node.py)<br>• [`lane_detection.py`](file:///home/pi/robo/perception/lane_detection.py) | • Logitech C615 camera driver and V4L2 streaming.<br>• Classical Hough lane detection & normalized steering error computation.<br>• Inverse Perspective Mapping (IPM) & Bird's-Eye View (BEV) pipeline.<br>• Headless image, video, and live camera BEV transformation.<br>• Calibration geometry validation & unit testing.<br>• *Future*: Ground-plane Visual Odometry, spatial mapping, and waypoint tracking. |
| **Vehicle Control & Firmware** | **Pratik** (Control & Embedded Eng.) | [`pico_firmware/`](file:///home/pi/robo/pico_firmware/)<br>• [`main.py`](file:///home/pi/robo/pico_firmware/main.py)<br>[`communication/`](file:///home/pi/robo/communication/)<br>• [`pico_tool.py`](file:///home/pi/robo/communication/pico_tool.py)<br>[`bridge/`](file:///home/pi/robo/bridge/)<br>• [`bridge.py`](file:///home/pi/robo/bridge/bridge.py)<br>[`scripts/`](file:///home/pi/robo/scripts/)<br>• [`teleop_wasd.py`](file:///home/pi/robo/scripts/teleop_wasd.py)<br>• [`tune_pid.py`](file:///home/pi/robo/scripts/tune_pid.py) | • Raspberry Pi Pico 2 W (RP2350) MicroPython firmware execution.<br>• 50 Hz real-time discrete PID steering controller ($K_p, K_i, K_d$).<br>• SparkFun ICM-20948 9-DOF IMU sampling & gyro heading integration.<br>• L298N H-Bridge dual motor driver control.<br>• RC steering servo PWM generation & firmware angle limiting ($50^\circ-130^\circ$).<br>• Safety watchdog timer (1.5 s comm-loss auto-stop).<br>• Serial JSON communication bridge and ROS 2 Jazzy message routing.<br>• Manual WASD teleoperation routines and hardware diagnostics. |

---

## 🏛️ System Architecture

### Diagram 1: Current Implementation Architecture (Phase v0.2.0)

```mermaid
flowchart TD
    subgraph SENSORS["Perception & Sensors (Raspberry Pi 5)"]
        CAM["Logitech C615 USB Webcam<br/>(640x480 @ 30 FPS, V4L2)"]
        LANE_NODE["lane_node.py<br/>(Classical Hough Lane Detection)"]
        IPM_TOOL["ipm_headless.py<br/>(Planar Homography / BEV Engine)"]
        CALIB_JSON["calibration.json<br/>(create_ipm_calibration.py)"]
    end

    subgraph ROS2["ROS 2 Jazzy Middleware"]
        TOPIC_STEER["/pico/steering_error<br/>(std_msgs/Float32, 20-30 Hz)"]
        TOPIC_CMD["/cmd_vel<br/>(geometry_msgs/Twist)"]
        TOPIC_TELEMETRY["/pico/telemetry<br/>(std_msgs/String, 1 Hz)"]
        TOPIC_IMU["/imu/data_raw & /imu/mag<br/>(sensor_msgs, 20 Hz)"]
        TOPIC_SERVO["/pico/servo & /pico/servo_angle"]
        TOPIC_ESTOP["/pico/estop & /pico/pid/config"]
    end

    subgraph BRIDGE_LAYER["Serial Bridge (Raspberry Pi 5)"]
        BRIDGE["bridge/bridge.py<br/>(Bidirectional JSON Serial Manager)"]
        TELEOP["scripts/teleop_wasd.py<br/>(Keyboard WASD Teleoperation)"]
    end

    subgraph PICO["Low-Level Control (Raspberry Pi Pico 2 W / RP2350)"]
        FW["pico_firmware/main.py<br/>(MicroPython Dual-Core Firmware)"]
        PID["50 Hz Discrete PID Controller<br/>(Anti-Windup, dt Clamping, Watchdog)"]
        IMU_DRV["SparkFun ICM-20948 Driver<br/>(9-DOF I2C0 @ 400 kHz)"]
        PWM_OUT["PWM & Direction Outputs"]
    end

    subgraph ACTUATORS["Physical Actuators & Chassis"]
        SERVO["RC Steering Servo<br/>(GP18 PWM, 50-130 deg safe limit)"]
        MOTORS["L298N Dual Motor Driver<br/>(Rear DC Drive Motors, 1 kHz PWM)"]
        CHASSIS["1:10 RC Vehicle Chassis<br/>(14.7 cm Wheelbase)"]
    end

    CAM -->|V4L2 Frames| LANE_NODE
    CAM -.->|Raw Frames| IPM_TOOL
    CALIB_JSON -.->|Homography H| IPM_TOOL
    IPM_TOOL -.->|Diagnostic Snapshots / MP4| BEV_FILES["BEV Snapshots & Video<br/>(Offline / Benchmarking)"]

    LANE_NODE -->|Publishes normalized error| TOPIC_STEER
    TELEOP -->|Publishes velocity commands| TOPIC_CMD
    TELEOP -.->|Direct fallback mode| BRIDGE

    TOPIC_STEER --> BRIDGE
    TOPIC_CMD --> BRIDGE
    TOPIC_ESTOP --> BRIDGE
    TOPIC_SERVO --> BRIDGE

    BRIDGE -->|USB Serial /dev/ttyACM0 @ 115200| FW
    FW -->|Telemetry & Sensor Streams| BRIDGE

    BRIDGE --> TOPIC_TELEMETRY
    BRIDGE --> TOPIC_IMU
    BRIDGE --> TOPIC_SERVO

    FW --> PID
    FW --> IMU_DRV
    PID --> PWM_OUT
    PWM_OUT --> SERVO
    PWM_OUT --> MOTORS
    SERVO --> CHASSIS
    MOTORS --> CHASSIS
```

### Diagram 2: Target Autonomous Navigation Roadmap (Phases v0.3.0 – v0.6.0)

```mermaid
flowchart TD
    subgraph INPUT["Sensing Layer"]
        CAM["Logitech C615 Camera<br/>(V4L2 640x480)"]
        IMU["SparkFun ICM-20948 9-DOF IMU<br/>(Gyro + Accelerometer @ 50 Hz)"]
    end

    subgraph PHASE2["Phase v0.2.0: Ground Perception (IMPLEMENTED)"]
        IPM["Inverse Perspective Mapping<br/>(Planar Homography Warp)"]
        BEV["Bird's-Eye View (BEV) Stream<br/>(Metric Ground Plane)"]
        CAM --> IPM --> BEV
    end

    subgraph PHASE3["Phase v0.3.0: Visual Odometry (PLANNED)"]
        VO["Ground-Plane Visual Odometry<br/>(Dense Optical Flow / Feature Tracking)"]
        TRANS["Planar Translation Delta (dx, dy)<br/>(Wheel-slip independent)"]
        BEV --> VO --> TRANS
    end

    subgraph PHASE4["Phase v0.4.0: Sensor Fusion (PLANNED)"]
        FUSION["Extended Kalman Filter (EKF)<br/>(VO Translation + IMU Yaw Fusion)"]
        POSE["Robust 2D Vehicle Pose [x, y, theta]<br/>(Drift-compensated state)"]
        TRANS --> FUSION
        IMU -->|Yaw rate & Heading| FUSION
        FUSION --> POSE
    end

    subgraph PHASE5["Phase v0.5.0: Mapping & Logging (PLANNED)"]
        MAP["Spatial Map & Trajectory Generator<br/>(Global metric coordinate frame)"]
        POSE --> MAP
    end

    subgraph PHASE6["Phase v0.6.0: Waypoint Navigation (PLANNED)"]
        REC["Waypoint Recorder<br/>(Capture poses during manual drive)"]
        REPLAY["Waypoint Follower & Pure Pursuit<br/>(Trajectory tracking controller)"]
        WAYPOINTS["Stored Route File (JSON/YAML)"]
        
        POSE -.->|Manual Teaching| REC
        REC --> WAYPOINTS
        WAYPOINTS --> REPLAY
        POSE -->|Closed-loop feedback| REPLAY
    end

    subgraph EXECUTION["Control Execution (Pico 2 W)"]
        CTRL["PID Steering & Throttle Controller<br/>(50 Hz Onboard Loop)"]
        ACT["Servo Steering & Drive Motors"]
        REPLAY -->|Normalized Steering Error & Speed| CTRL
        CTRL --> ACT
    end

    classDef implemented fill:#2e7d32,stroke:#1b5e20,stroke-width:2px,color:#ffffff;
    classDef planned fill:#1565c0,stroke:#0d47a1,stroke-width:2px,stroke-dasharray: 5 5,color:#ffffff;
    classDef hardware fill:#424242,stroke:#212121,stroke-width:2px,color:#ffffff;

    class CAM,IMU,ACT hardware;
    class IPM,BEV,CTRL implemented;
    class VO,TRANS,FUSION,POSE,MAP,REC,REPLAY,WAYPOINTS planned;
```

---

## 🛠️ What We Implemented & Built

### 1. Onboard Continuous 50 Hz PID Steering Controller (Runs on Pico 2 W)
* **Microcontroller-Level Architecture**: The entire PID control loop executes directly in MicroPython on the Pico 2 W's RP2350 chip at **50 Hz (20 ms period)** — offloading critical real-time control from the Raspberry Pi 5.
* **Exact Math with Elapsed Time ($\Delta t$)**:
  $$\Delta t = \frac{\text{ticks\_diff}(\text{now\_us}, \text{last\_time\_us})}{1{,}000{,}000.0}$$
  $$\text{output} = K_p \cdot \text{error} + K_i \cdot \int \text{error}\,dt + K_d \cdot \frac{d\,\text{error}}{dt}$$
  Uses high-precision microsecond hardware ticks (`time.ticks_us()`) for accurate derivative and integral math.
* **Anti-Windup Protection**: Clamps the integral accumulator to $[-\text{max\_integral}, +\text{max\_integral}]$ ($\pm 25.0$) to prevent phase lag and steady-state overshoot.
* **Continuous State Retention**: Retains the latest received steering error across all 50 Hz loop iterations, ensuring continuous smooth steering between serial packet arrivals.
* **Angle Mapping & Bounds**: Converts the correction into degrees centered at $90^\circ$ and strictly bounds output to the firmware-enforced `servo_min_angle`..`servo_max_angle` (default $50^\circ$–$130^\circ$).
* **Communication Loss Safety Watchdog**: If error packets cease for $> 1.5\text{ seconds}$, the Pico automatically halts driving motors, centers steering to $90^\circ$, and resets PID state.
* **Emergency Stop (`estop`)**: Instantly cuts motor power, centers the servo to $90^\circ$, and disables autonomous mode.
* **Safe Initial Mode**: Rear driving motors default to disabled (`pid_motor_enabled = False`, `speed = 0.0`) during steering tests.

### 2. ROS 2 Jazzy Bridge Integration
* Seamless bi-directional bridging over serial without breaking any existing topics.
* Publishes `/imu/data_raw`, `/imu/mag`, `/pico/servo_angle`, `/pico/pid/output`, `/pico/telemetry`, and `/pico/status`.
* Subscribes to `/pico/steering_error`, `/cmd_vel`, `/pico/servo`, `/pico/estop`, `/pico/pid/enable`, `/pico/pid/config`, and `/pico/led`.

### 3. Camera Lane-Following Perception Subsystem
* Classical OpenCV pipeline (`perception/lane_detection.py`) with Canny edge detection, Region of Interest (ROI) masking, and Hough Line Transforms.
* ROS 2 perception node (`perception/lane_node.py`) capturing Logitech C615 frames via V4L2 at 640×480.
* Publishes normalized steering error $e \in [-1.0, +1.0]$ over `/pico/steering_error` at 20–30 Hz.
* Lost-lane safety protocol: Publishes emergency stop if no lane lines are detected for $> 10$ consecutive frames.

### 4. Phase v0.2.0: Inverse Perspective Mapping (IPM / BEV) Engine & Testing Suite
* **Planar Homography Engine (`perception/ipm_headless.py`)**: Transforms prospective camera images into a top-down Bird's-Eye View (BEV) using backward mapping with bilinear interpolation (`cv2.warpPerspective`).
* **Headless Architecture**: Fully headless CLI tool operating seamlessly over SSH without X11 or Wayland dependencies. Supports image files, video files, and live V4L2 camera capture.
* **Calibration Generator (`perception/create_ipm_calibration.py`)**: Accepts 4 user-selected ground points ($TL, TR, BR, BL$), validates strict geometric convexity (`cv2.isContourConvex`), computes $\mathbf{H}_{3\times3}$, and exports a standardized JSON calibration file.
* **Automated Unit & Regression Suite (`perception/test_ipm.py`)**: 5 automated test cases validating output dimensions, resolution mismatch rejection, malformed matrix rejection, singular matrix rejection, and non-convex quadrilateral rejection (100% passing in 0.64s).
* **Empirical Benchmarks (Raspberry Pi 5)**: Tested on live Logitech C615 camera (200 frames @ 640×480 $\to$ 800×600 BEV). Processed in 13.60 s at **14.70 average FPS** single-threaded CPU throughput.
* Detailed engineering documents:
  - [`perception/README.md`](file:///home/pi/robo/perception/README.md): Subsystem developer guide, execution commands, and safety rules.
  - [`perception/IPM_DESIGN.md`](file:///home/pi/robo/perception/IPM_DESIGN.md): Deep mathematical specification, coordinate frames ($\mathcal{F}_c, \mathcal{F}_v, \mathcal{F}_{\text{bev}}$), and system design.
  - [`perception/DEVELOPMENT_STATUS.md`](file:///home/pi/robo/perception/DEVELOPMENT_STATUS.md): Engineering handoff specification, status matrix, and immediate next steps for Pratik.
  - [`perception/CHANGELOG.md`](file:///home/pi/robo/perception/CHANGELOG.md): Keep a Changelog document tracking all releases and future roadmaps.

### 5. Interactive Tuning & Automated Testing Tools
* **Interactive Tuner (`tune_pid.sh`)**: Real-time CLI to modify $K_p, K_i, K_d$, trigger step responses, toggle motors, and adjust speed on the fly.
* **Automated Test Suite (`test_pid.sh`)**: Validates the 5-point test sequence (`0.0`, `+0.2`, `-0.2`, `+0.5`, `-0.5`), watchdog timeout, and emergency stop.
* **Servo Direct Tool (`set_servo.sh`)**: Commands steering angles (firmware enforces `servo_min_angle`..`servo_max_angle`, default $50^\circ$–$130^\circ$) or activates software detach/relax mode.

---

## 🔌 Hardware Wiring & Pin Assignments

### 1. SparkFun ICM-20948 9-DOF IMU
| Sensor Pin | Pico 2 W Pin | Function |
| :--- | :--- | :--- |
| **SDA** | **GP4** (Pin 6) | I2C0 Data |
| **SCL** | **GP5** (Pin 7) | I2C0 Clock |
| **3V3** | **3V3(OUT)** (Pin 36) | 3.3V Clean Power |
| **GND** | **GND** (Pin 38) | Ground |

### 2. L298N Dual H-Bridge Motor Driver
| L298N Pin | Pico 2 W Pin | Function |
| :--- | :--- | :--- |
| **ENA** | **GP15** (Pin 20) | Left Motor PWM Speed (1 kHz) |
| **IN1** | **GP14** (Pin 19) | Left Motor Direction 1 |
| **IN2** | **GP13** (Pin 17) | Left Motor Direction 2 |
| **IN3** | **GP12** (Pin 16) | Right Motor Direction 1 |
| **IN4** | **GP11** (Pin 15) | Right Motor Direction 2 |
| **ENB** | **GP10** (Pin 14) | Right Motor PWM Speed (1 kHz) |
| **GND** | **GND** (Pin 38 / 18) | Common Ground |
| **VMS / 12V** | Battery Positive | External Motor Power |

### 3. RC Steering / Camera Servo
| Servo Wire | Pico 2 W Pin | Function |
| :--- | :--- | :--- |
| **Signal (Orange/Yellow)** | **GP18** (Pin 24) | 50 Hz PWM Control ($1000\ \mu\text{s} - 2000\ \mu\text{s}$, Safe limits: $[50^\circ, 130^\circ]$) |
| **Power (Red)** | **VBUS / 5V** (Pin 40) or Ext 5V | 5V Power Supply |
| **Ground (Brown/Black)** | **GND** (Pin 23 / Pin 38) | Common Ground |

* **Chassis Wheelbase**: **14.7 cm** (`WHEEL_BASE = 0.147` m)

---

## 📁 Directory Structure & File Manifest

```text
robo/
├── bridge/                     # ROS 2 Jazzy Bridge Subsystem
│   ├── bridge.py               # ROS 2 Bridge Node connecting topics to Pico serial
│   └── README.md               # ROS 2 topics, publication rates, and message definitions
│
├── communication/              # Low-Level Serial & MicroPython Flashing Tools
│   ├── pico_tool.py            # MicroPython uploader using built-in Raw REPL over serial
│   └── README.md               # Flasher CLI usage and commands
│
├── perception/                 # Camera Lane-Following & IPM Perception Subsystem
│   ├── CHANGELOG.md            # Subsystem version history and SemVer release notes
│   ├── DEVELOPMENT_STATUS.md   # Engineering status matrix and handoff spec for Pratik
│   ├── IPM_DESIGN.md           # Mathematical design & systems engineering specification
│   ├── README.md               # Primary developer guide, architecture, and workflows
│   ├── create_ipm_calibration.py # Headless 4-point planar homography calibration generator
│   ├── ipm_headless.py         # Production BEV transformation runtime (CLI / Video / Cam)
│   ├── test_ipm.py             # Automated unit & regression test suite (5 test cases)
│   ├── lane_node.py            # ROS 2 perception node publishing steering errors
│   ├── lane_detection.py       # Classical OpenCV lane detection pipeline (upstream)
│   ├── test_video.py           # Headless offline pipeline validation tool
│   ├── camera_test.py          # Standalone camera hardware diagnostic tool
│   ├── requirements.txt        # Perception Python dependencies
│   ├── sample/                 # Sample lane tracking test video (test.mp4)
│   └── snapshot.jpg            # Captured ground-plane diagnostic snapshot
│
├── pico_firmware/              # MicroPython Firmware running on Pico 2 W
│   ├── main.py                 # Core firmware: 50Hz PID, ICM-20948 IMU, L298N, Servo
│   └── README.md               # Firmware details, PID math, and JSON serial protocol
│
├── teleop/                     # RadioMaster Pocket / EdgeTX UDP Teleoperation Subsystem
│   ├── README.md               # Radio setup, channel mapping, failsafes, pre-flight checklist
│   ├── teleop_map.yaml         # Channel mapping configuration (sticks, switches, deadband)
│   ├── teleop_logic.py         # Pure safety logic engine (arming, timeout, discretization)
│   ├── teleop_node.py          # ROS 2 Jazzy node (UDP listener, /cmd_vel, /pico/estop publisher)
│   ├── test_logic.py           # Offline unit test suite (100% hardware-independent)
│   └── computer/               # Client-side PC scripts
│       ├── radio_sender.py     # USB HID joystick reader streaming raw UDP packets
│       └── requirements.txt    # PC dependencies (pygame)
│
├── scripts/                    # Helper Scripts & Workflows
│   ├── run_teleop.sh           # Sources ROS 2 Jazzy and starts radio teleop node
│   ├── run_lane.sh             # Sources ROS 2 Jazzy and starts lane perception node
│   ├── teleop.sh               # Interactive keyboard WASD teleoperation launcher
│   ├── teleop_wasd.py          # Real-time keyboard teleop (ROS 2 /cmd_vel + Serial fallback)
│   ├── upload_firmware.sh      # Uploads main.py to Pico flash via Raw REPL & resets
│   ├── run_bridge.sh           # Sources ROS 2 Jazzy and starts bridge node
│   ├── test_pid.sh             # Runs automated PID test (0.0, +0.2, -0.2, +0.5, -0.5)
│   ├── test_pid.py             # Python test suite verifying math, timeout & estop
│   ├── tune_pid.sh             # Interactive real-time PID tuning console
│   ├── tune_pid.py             # Live console backend (adjust Kp, Ki, Kd, speed on the fly)
│   ├── run_servo_calibration.sh # Runs stepped safe servo calibration on Pico
│   ├── servo_calibration.py    # MicroPython safe stepped servo calibration script
│   ├── set_servo.sh            # Set servo angle directly (50-130°, center, detach)
│   ├── test_servo.sh           # Standalone servo sweep test (90°->60°->90°->120°->90°)
│   ├── test_servo.py           # MicroPython standalone servo test script
│   ├── test_motors.sh          # Standalone motor ramp test (0 -> 100% forward & back)
│   └── test_motors.py          # MicroPython standalone motor test script
│
└── README.md                   # Master engineering documentation file
```

---

## ⚠️ Safety Notes

> [!WARNING]
> Review these critical precautions before operating the car:

1. **Serial Port Contention**:
   * **Do not run `bridge.py` (or `run_bridge.sh`) and `tune_pid.py` (or `tune_pid.sh`) together.** Both programs open `/dev/ttyACM0` exclusively. Stop the bridge before starting the interactive tuner, and vice versa.
2. **Elevate Chassis for Motor Tests**:
   * **`test_motors.sh` ramps motors to 100% forward and reverse.** Always elevate the car so that the drive wheels are completely off the ground before running motor tests or tuning scripts.
3. **Dedicated Servo Power Supply**:
   * **Power the steering servo from a separate 5V supply with common ground, not from Pico VBUS.** RC servos draw peak surge and stall currents that can brown out the Pico, causing USB disconnection and microcontroller resets.
4. **Watchdog Comm-Loss Motor Latch**:
   * **After a communication-loss timeout (> 1.5 s), motors stop and stay disabled until explicitly re-enabled.** Even when `/pico/steering_error` packets resume, drive motors remain locked out until re-enabled via `/pico/pid/config` (`motor_enable=1`) or via interactive tuning commands.

---

## 🚀 Quickstart Workflows

### 1. Verify Hardware Diagnostics (Standalone Tests)
Before running ROS 2 or autonomous routines, verify the physical hardware:

```bash
cd /home/pi/robo

# 1. Test Steering Servo Sweep (Centers to 90°, turns 60°, 120°, re-centers)
./scripts/test_servo.sh

# 2. Test Motors Ramp (0% -> 100% Forward & Reverse)
./scripts/test_motors.sh

# 3. Test Direct Angle Setting (e.g. 50°, 90°, 130°, or detach to stop humming)
./scripts/set_servo.sh 90
./scripts/set_servo.sh detach
```

### 2. Run the Automated 50 Hz PID Steering Test
Verifies that the onboard PID controller calculates accurate corrections, responds to steering errors, and enforces safety timeouts:

```bash
cd /home/pi/robo
./scripts/test_pid.sh
```
*Tests the error sequence ($0.0 \to +0.2 \to -0.2 \to +0.5 \to -0.5$), tests communication loss watchdog ($2.2\text{s}$ pause), and tests emergency stop (`estop`).*

### 3. Launch Interactive Real-Time PID Tuning Console
Adjust gains, toggle onboard IMU heading lock, and test drive in real time without flashing:

```bash
cd /home/pi/robo
./scripts/tune_pid.sh
```
* **Start Continuous Driving**: `motor on` (or `run`, `start`) - car runs forward continuously with active PID & IMU heading hold!
* **Stop Motors**: `motor off` (or `stop`, `off`) - halts motors immediately
* **Adjust Speed on the fly**: `speed 40` (sets driving speed from 0-100%)
* **Toggle IMU**: `imu on` (heading hold) / `imu off` (direct manual error)
* **Calibrate Gyro Bias**: `imu cal` (zeros stationary drift)
* **Check live yaw**: `heading` or `yaw`
* **Change gains**: `kp 45`, `kd 6`, `ki 0.05`
* **Test step error**: `step 0.3` (applies error for 1.5s then re-centers)
* **Emergency stop**: `stop` or `estop`

### 4. Upload Firmware to Pico 2 W
Whenever you modify `pico_firmware/main.py`:

```bash
cd /home/pi/robo
./scripts/upload_firmware.sh
```

### 5. Launch ROS 2 Jazzy Bridge
In Terminal 1:

```bash
cd /home/pi/robo
./scripts/run_bridge.sh
```

### 6. Interactive Keyboard Driving (WASD Teleop)
Control throttle and steering in real time with analog gradual WASD controls with full simultaneous drive and turn support (works seamlessly through ROS 2 `/cmd_vel` or directly via serial fallback):

```bash
cd /home/pi/robo
./scripts/teleop.sh
```
* **Analog Gradual WASD Controls**:
  * **HOLD `W`** or **`↑`**: **Smooth Forward Acceleration** (ramps from 0% smoothly up to 100%).
  * **HOLD `S`** or **`↓`**: **Smooth Reverse Acceleration** (ramps from 0% down to -100%).
  * **HOLD `A`** or **`←`**: **Gradual Left Steering** (slews smoothly from 90° straight down to 48° left lock).
  * **HOLD `D`** or **`→`**: **Gradual Right Steering** (slews smoothly from 90° straight up to 132° right lock).
  * **SIMULTANEOUS ANALOG DRIVE**: Holding `W` and `A` or `D` accelerates forward while progressively steering into the turn at the exact same time.
  * **RELEASE ALL**: Speed smoothly decelerates back to 0% and steering smoothly centers back to 90° straight.
  * **`X`**: Center steering target straight to 90°.
  * **`SPACE`**: Instant hard emergency stop (immediate motor cut + center).
  * **`+` / `-`**: Adjust maximum speed ceiling (±10%, default 100%).
  * **`[` / `]`**: Adjust release sensitivity (±20ms, default 240ms).
  * **`,` / `.`**: Fine-tune center steering trim (±1°).
  * **`T`**: Hardware servo sweep test (90° -> 48° -> 132° -> 90°).
  * **`Q`** or **`Ctrl+C`**: Clean exit and motor shutdown.

### 7. Run IPM / Bird's-Eye View (BEV) Tools & Test Suite
Validate the planar perspective transformation pipeline:

```bash
cd /home/pi/robo

# 1. Run automated IPM regression test suite (5 tests)
python3 perception/test_ipm.py

# 2. Generate an IPM calibration JSON from 4 ground points
python3 perception/create_ipm_calibration.py \
    --src-w 640 --src-h 480 \
    --dst-w 800 --dst-h 600 \
    --tl 100 80 --tr 540 80 --br 540 430 --bl 100 430 \
    --output perception/test_calib.json

# 3. Process a live camera stream to BEV video and snapshots
python3 perception/ipm_headless.py \
    --calib perception/test_calib.json \
    --camera 0 --width 640 --height 480 \
    --frames 200 --output perception/bev_live.mp4 \
    --snapshot-interval 50
```

---

## 📡 Live ROS 2 Topics Reference

In Terminal 2 (`source /opt/ros/jazzy/setup.bash`):

### 1. Send Steering Error to Pico PID Controller
Send a normalized lane tracking error (range: $-1.0$ to $+1.0$):
```bash
ros2 topic pub -r 20 /pico/steering_error std_msgs/msg/Float32 "{data: 0.2}"
```

### 2. Direct Servo Steering & Real-Time Position
Command direct steering angle via `/pico/servo` (firmware enforces `servo_min_angle`..`servo_max_angle`, default $50^\circ$–$130^\circ$, center $90^\circ$):
```bash
ros2 topic pub --once /pico/servo std_msgs/msg/Int32 "{data: 90}"
```
Read confirmed physical servo position (enforced within `servo_min_angle`..`servo_max_angle`, default $50^\circ$–$130^\circ$):
```bash
ros2 topic echo /pico/servo_angle
```

### 3. Read Real-Time PID Steering Output
Reads the computed PID correction output ($\Delta^\circ$ from center):
```bash
ros2 topic echo /pico/pid/output
```

### 4. Emergency Stop
Instantly halts drive motors, centers steering to $90^\circ$, and resets PID state:
```bash
ros2 topic pub --once /pico/estop std_msgs/msg/Bool "{data: true}"
```

### 5. Dynamically Tune PID Gains via ROS 2
```bash
# Update Kp and Kd live:
ros2 topic pub --once /pico/pid/config std_msgs/msg/String "{data: 'kp=45,kd=6.5'}"

# Enable motor driving speed in autonomous PID mode (e.g. 35% speed):
ros2 topic pub --once /pico/pid/config std_msgs/msg/String "{data: 'motor_enable=1,speed=35'}"
```

### 6. Read 9-DOF IMU Accelerometer & Gyroscope (20 Hz)
```bash
ros2 topic echo /imu/data_raw
```
* Linear acceleration ($x, y, z$) in **$\text{m/s}^2$**
* Angular velocity ($x, y, z$) in **$\text{rad/s}$**

### 7. Read 3-Axis Magnetometer (20 Hz)
```bash
ros2 topic echo /imu/mag
```
* Magnetic field ($x, y, z$) in **$\text{Tesla}$**

### 8. Manual Differential Drive Teleop (`/cmd_vel`)
```bash
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.5}, angular: {z: 0.0}}"
```

### 9. Toggle Onboard LED
```bash
ros2 topic pub --once /pico/led std_msgs/msg/Bool "{data: true}"
```

### 10. Read System Telemetry (1 Hz JSON)
```bash
ros2 topic echo /pico/telemetry
```

---

## 🎯 PID Tuning Quick Guide

> [!TIP]
> **RAM vs. Flash**: Tuning via `./scripts/tune_pid.sh` or `/pico/pid/config` updates gains in the Pico's **RAM** immediately without wearing out flash memory. Once you find optimal numbers, lock them permanently into the `PIDController(...)` initialization block in `pico_firmware/main.py`.

1. **Tune $K_p$ First ($K_i=0, K_d=0$)**:
   * Start with $K_p \approx 35.0 - 45.0$.
   * Increase until the car reacts briskly to off-center errors.
   * If it violently fish-tails / zig-zags down the lane, decrease $K_p$.
2. **Add $K_d$ to Eliminate Oscillations**:
   * Start with $K_d \approx 4.0 - 7.0$.
   * $K_d$ acts as a counter-steering damper. Increase it until fish-tailing stops and the wheels snap back smoothly to center $90^\circ$ without overshooting.
3. **Keep $K_i = 0.0$**:
   * In vehicle steering, integral gain creates phase lag and destabilizing wander. Only add a tiny amount ($0.02 - 0.05$) if mechanical chassis trim causes the car to consistently veer to one side on a straight road.

---

## 🧭 Sign Check (IMU Closed-Loop Feedback)

With wheels elevated completely off the ground, verify that the closed-loop heading feedback opposes vehicle rotation:

1. **Elevate Car**: Support the chassis so all drive wheels spin freely and front steering can turn unhindered.
2. **Enable PID in Heading Mode**:
   ```bash
   # Option A: In tune_pid.sh console
   ./scripts/tune_pid.sh
   # Command: imu on

   # Option B: Via ROS 2 topic
   ros2 topic pub --once /pico/pid/config std_msgs/msg/String "{data: 'imu_mode=heading'}"
   ros2 topic pub --once /pico/pid/enable std_msgs/msg/Bool "{data: true}"
   ```
3. **Rotate the Car by Hand**:
   * Turn the chassis to the **left** (counter-clockwise).
   * **Verification**: The servo **MUST steer to the right** (against the rotation) to counteract the yaw deviation.
   * Turn the chassis to the **right** (clockwise).
   * **Verification**: The servo **MUST steer to the left** (against the rotation).
4. **Correcting Inverted Feedback**:
   * If the servo steers *with* the rotation (amplifying the turn instead of correcting it), flip `direction` (e.g. `direction = -1`) or `imu_direction` (e.g. `imu_direction = -1`) in the `PIDController(...)` or `HeadingTracker(...)` initialization block in `pico_firmware/main.py`, or dynamically via `/pico/pid/config` (`direction=-1` or `imu_direction=-1`).
