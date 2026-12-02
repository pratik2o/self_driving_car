# Pico Firmware (`pico_firmware/`)

MicroPython firmware for the **Raspberry Pi Pico** with SparkFun ICM-20948 9-DOF IMU support.

## Wiring

### 1. SparkFun ICM-20948 IMU (I2C0)
- **SDA** -> **GP4** (Pin 6)
- **SCL** -> **GP5** (Pin 7)
- **3V3** -> **3V3(OUT)** (Pin 36)
- **GND** -> **GND** (Pin 38 or Pin 8)

### 2. L298N Dual H-Bridge Motor Driver
- **ENA** -> **GP15** (Left Motor PWM Speed)
- **IN1** -> **GP14** (Left Motor Direction 1)
- **IN2** -> **GP13** (Left Motor Direction 2)
- **IN3** -> **GP12** (Right Motor Direction 1)
- **IN4** -> **GP11** (Right Motor Direction 2)
- **ENB** -> **GP10** (Right Motor PWM Speed)
- **GND** -> Common Ground with Pico (Pin 38)
- **VMS/12V** -> Battery External Power for Motors

### 3. RC Steering / Camera Servo
- **Signal (Orange/Yellow)** -> **GP18** (Pin 24)
- **Power (Red)** -> **VBUS / 5V** (Pin 40) or external 5V supply
- **Ground (Brown/Black)** -> Common Ground (Pin 23 / 38)

## Features
- **SparkFun ICM-20948 9-DOF IMU (Only Sensor)**:
  - 3-axis Accelerometer ($\pm 2\text{g}$, converted to $m/s^2$)
  - 3-axis Gyroscope ($\pm 250\text{ dps}$, converted to $rad/s$)
  - 3-axis AK09916 Magnetometer ($\pm 4900\ \mu\text{T}$, converted to $\mu\text{T}$)
  - Streams IMU packets at 20 Hz
- **RC Servo Motor Control (GP18)**:
  - Standard 50Hz PWM signal (Calibrated safe range: $1000\ \mu\text{s}$ to $2000\ \mu\text{s}$)
  - Physical travel limits bounded to $[50^\circ, 130^\circ]$ (prevents mechanical linkage jamming)
  - Default $90^\circ$ (Center / Straight at $1500\ \mu\text{s}$) initialization on boot
  - Slew-rate limiter prevents sudden violent mechanical shock on steering linkages
  - Redundant PWM register write suppression eliminates holding jitter and electrical buzzing
  - Detach / relax mode (`servo_detach`) to save power and eliminate idle hum
  - Independently configurable pulse width limits (`min_pulse_us`, `max_pulse_us`) via JSON commands
- **Continuous PID Steering Controller (50 Hz Onboard)**:
  - Executes directly on Pico 2 W MicroPython at 50 Hz (20 ms period)
  - PID formula: $\text{output} = K_p \cdot \text{error} + K_i \cdot \int \text{error}\, dt + K_d \cdot \frac{d\,\text{error}}{dt}$
  - **IMU Heading Hold Mode**: Pico reads the ICM-20948 Gyro Z, integrates yaw angle $\theta$, and runs closed-loop PID to lock the car on a dead-straight heading line or follow reference heading
  - **Automatic Gyro Calibration**: Calibrates stationary gyro drift at boot or via `calibrate_gyro`
  - Uses high-resolution actual elapsed time $dt$ via `time.ticks_us()`
  - Anti-windup clamping on integral term
  - Converts correction into servo angle on GP18 (firmware enforces `servo_min_angle`..`servo_max_angle`, default $[50^\circ, 130^\circ]$)
  - Retains latest error across iterations (continuous control)
  - Communication loss watchdog (returns steering to $90^\circ$ and cuts motor power if error feed stops > 1.5s)
  - Emergency stop (`estop`) command resets PID state, zeroes heading, and halts immediately

> [!NOTE]
> **HEADING MODE = STRAIGHT-LINE HOLD. FOR CAMERA LANE FOLLOWING USE imu_mode=off**

- **ROS 2 Ackermann Drive Mapping (`cmd_vel`)**:
  - `linear.x` sets both drive motors at $\text{linear} \times 100\%$ speed (clamped to $[-100\%, +100\%]$).
  - `angular.z` maps to steering servo: $\text{angle} = 90^\circ + \text{clamp}(\text{angular} \times \text{CMD\_VEL\_STEER\_GAIN}, -40^\circ, +40^\circ)$, clamped within physical limits $[servo\_min\_angle, servo\_max\_angle]$.
  - `CMD_VEL_STEER_GAIN`: Configurable gain (default 30.0, settable via `pid_config` with `cmd_vel_steer_gain`).
- **Safety Motor Watchdog**: Cuts motor power if no `/cmd_vel` is received for > 1.5 seconds
- **Onboard LED**: Responds to `/pico/led`
- **Non-blocking Serial I/O**: Driven by `select.poll()` on `sys.stdin`

## JSON Command Protocol

| Command | Payload Example | Description |
| :--- | :--- | :--- |
| `pid_error` | `{"cmd": "pid_error", "error": 0.2}` | Feeds steering error to 50Hz PID loop |
| `pid_config` | `{"cmd": "pid_config", "kp": 50, "kd": 5, "cmd_vel_steer_gain": 30}` | Configure PID gains, bounds, IMU mode, cmd_vel steer gain |
| `reset_heading` | `{"cmd": "reset_heading", "target": 0.0}` | Resets current yaw to 0° and locks target heading |
| `calibrate_gyro` | `{"cmd": "calibrate_gyro"}` | Samples stationary gyro to eliminate drift |
| `pid_enable` | `{"cmd": "pid_enable", "enable": true}` | Enable or disable continuous PID steering |
| `estop` | `{"cmd": "estop"}` | Emergency stop: stops motors, centers servo |
| `servo` | `{"cmd": "servo", "angle": 90}` | Sets servo angle ($50^\circ$ to $130^\circ$) |
| `servo_config` | `{"cmd": "servo_config", "min_pulse_us": 1000, "max_pulse_us": 2000}` | Adjusts pulse bounds independently |
| `servo_detach` | `{"cmd": "servo_detach"}` | Disables PWM to relax servo (stop hum/buzz) |
| `cmd_vel` | `{"cmd": "cmd_vel", "linear": 0.3, "angular": 0.5}` | Ackermann drive: linear sets motors, angular sets servo angle |
| `motor` | `{"cmd": "motor", "left": 50, "right": 50}` | Direct motor speed control (-100 to 100) |
| `led` | `{"cmd": "led", "state": true}` | Toggle onboard LED |
| `ping` | `{"cmd": "ping"}` | Heartbeat check (responds with pong) |
| `telemetry` | `{"cmd": "telemetry"}` | Returns full system status JSON |
