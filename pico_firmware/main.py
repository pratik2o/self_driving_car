"""
pico_firmware/main.py - ROS 2 MicroPython Bridge Firmware for Raspberry Pi Pico 2 W.
Hardware:
- SparkFun ICM-20948 9-DOF IMU (I2C0 on GP4 SDA / GP5 SCL) - ONLY SENSOR
- L298N Dual H-Bridge Motor Driver:
    ENA: GP15 (PWM Motor A / Left)
    IN1: GP14 (Direction A1)
    IN2: GP13 (Direction A2)
    IN3: GP12 (Direction B1)
    IN4: GP11 (Direction B2)
    ENB: GP10 (PWM Motor B / Right)
- Steering / Camera Servo:
    Signal: GP18 (50Hz PWM, 90° center default)
"""

import sys
import select
import time
import gc
import machine
import ustruct
import ujson

# ======================== STATUS LED ========================
try:
    led = machine.Pin("LED", machine.Pin.OUT)
except (TypeError, ValueError, AttributeError):
    try:
        led = machine.Pin(25, machine.Pin.OUT)
    except Exception:
        led = None

# ======================== RC SERVO SETUP (GP18) ========================
DEFAULT_SERVO_ANGLE = 90
current_servo_angle = DEFAULT_SERVO_ANGLE
last_commanded_pulse_ns = 0

# Configurable PWM pulse widths (Conservative standard RC defaults: 1000 - 2000 µs)
servo_min_pulse_us = 1000.0  # Safe pulse corresponding to 0° logical
servo_max_pulse_us = 2000.0  # Safe pulse corresponding to 180° logical
servo_center_pulse_us = 1500.0 # Standard neutral center (90°)

# Configurable physical steering bounds (safe conservative limits: 60° to 120°)
servo_min_angle = 60  # Hard steering limit minimum (degrees) (full left)
servo_max_angle = 120 # Hard steering limit maximum (degrees) (full right)

# Slew rate limit to prevent sudden violent steering jumps (degrees per update tick)
servo_max_step_deg = 5

try:
    pwm_servo = machine.PWM(machine.Pin(18))
    pwm_servo.freq(50)
except Exception:
    pwm_servo = None

def angle_to_servo_pulse_us(deg):
    """
    Converts logical degrees (0 to 180) to pulse width in microseconds
    using calibrated min_pulse_us and max_pulse_us independent bounds.
    """
    clamped = max(0.0, min(180.0, float(deg)))
    return servo_min_pulse_us + (clamped / 180.0) * (servo_max_pulse_us - servo_min_pulse_us)

def set_servo_angle(degrees, smooth=False):
    """
    Sets servo angle safely:
    - Enforces physical steering limits [servo_min_angle, servo_max_angle].
    - Optional slew-rate limiting to prevent mechanical shock on linkages.
    - Avoids unnecessary PWM register updates if target pulse hasn't changed.
    """
    global current_servo_angle, last_commanded_pulse_ns
    if pwm_servo is None:
        return DEFAULT_SERVO_ANGLE

    try:
        target = int(round(float(degrees)))
    except (ValueError, TypeError):
        target = DEFAULT_SERVO_ANGLE

    # Clamp strictly within safe physical steering limits
    target = max(servo_min_angle, min(servo_max_angle, target))

    # Apply slew-rate limiter if smoothing enabled and transitioning from an active angle
    if smooth and current_servo_angle is not None:
        diff = target - current_servo_angle
        if abs(diff) > servo_max_step_deg:
            target = current_servo_angle + (servo_max_step_deg if diff > 0 else -servo_max_step_deg)

    pulse_us = angle_to_servo_pulse_us(target)
    pulse_ns = int(pulse_us * 1000)

    # Avoid unnecessary PWM updates if the pulse has not changed
    if pulse_ns != last_commanded_pulse_ns:
        pwm_servo.duty_ns(pulse_ns)
        last_commanded_pulse_ns = pulse_ns

    current_servo_angle = target
    return target

def detach_servo():
    """Disables PWM to release holding torque and eliminate servo buzz/jitter."""
    global last_commanded_pulse_ns
    if pwm_servo is not None:
        pwm_servo.duty_ns(0)
        last_commanded_pulse_ns = 0

# ======================== L298N MOTOR DRIVER SETUP ========================
# Motor A (Left)
pin_in1 = machine.Pin(14, machine.Pin.OUT)
pin_in2 = machine.Pin(13, machine.Pin.OUT)
pwm_ena = machine.PWM(machine.Pin(15))
pwm_ena.freq(1000)

# Motor B (Right)
pin_in3 = machine.Pin(12, machine.Pin.OUT)
pin_in4 = machine.Pin(11, machine.Pin.OUT)
pwm_enb = machine.PWM(machine.Pin(10))
pwm_enb.freq(1000)

# Robot Geometry
WHEEL_BASE = 0.147  # Distance between left and right wheels (meters - 14.7 cm)
MAX_SPEED = 100     # Maximum speed percent (0 to 100)
motors_stopped = True

def set_motors(left_speed, right_speed):
    """
    Control L298N Motors:
      left_speed:  -100 (full reverse) to +100 (full forward)
      right_speed: -100 (full reverse) to +100 (full forward)
    """
    global motors_stopped
    left_speed = max(-MAX_SPEED, min(MAX_SPEED, int(left_speed)))
    right_speed = max(-MAX_SPEED, min(MAX_SPEED, int(right_speed)))
    motors_stopped = (left_speed == 0 and right_speed == 0)

    # --- Left Motor (Motor A) ---
    if left_speed > 0:
        pin_in1.value(1)
        pin_in2.value(0)
        pwm_ena.duty_u16(int(left_speed / 100.0 * 65535))
    elif left_speed < 0:
        pin_in1.value(0)
        pin_in2.value(1)
        pwm_ena.duty_u16(int(abs(left_speed) / 100.0 * 65535))
    else:
        pin_in1.value(0)
        pin_in2.value(0)
        pwm_ena.duty_u16(0)

    # --- Right Motor (Motor B) ---
    if right_speed > 0:
        pin_in3.value(1)
        pin_in4.value(0)
        pwm_enb.duty_u16(int(right_speed / 100.0 * 65535))
    elif right_speed < 0:
        pin_in3.value(0)
        pin_in4.value(1)
        pwm_enb.duty_u16(int(abs(right_speed) / 100.0 * 65535))
    else:
        pin_in3.value(0)
        pin_in4.value(0)
        pwm_enb.duty_u16(0)

    return left_speed, right_speed


def stop_motors():
    global motors_stopped
    motors_stopped = True
    return set_motors(0, 0)


# ======================== ICM-20948 9-DOF IMU DRIVER ========================

class ICM20948:
    """MicroPython driver for SparkFun ICM-20948 9-DOF IMU via I2C."""

    def __init__(self, sda_pin=4, scl_pin=5, addr=0x69, i2c_bus=0):
        self.addr = addr
        self.mag_addr = 0x0C
        self.has_mag = False
        self.i2c = machine.I2C(
            i2c_bus,
            sda=machine.Pin(sda_pin),
            scl=machine.Pin(scl_pin),
            freq=400000
        )
        self._init_sensor()

    def _select_bank(self, bank):
        self.i2c.writeto_mem(self.addr, 0x7F, bytes([bank << 4]))

    def _init_sensor(self):
        self._select_bank(0)
        who = self.i2c.readfrom_mem(self.addr, 0x00, 1)[0]
        if who != 0xEA:
            raise RuntimeError(f"Unexpected ICM-20948 WHO_AM_I: {hex(who)}")

        # Reset device (PWR_MGMT_1)
        self.i2c.writeto_mem(self.addr, 0x06, b"\x80")
        time.sleep(0.05)

        # Wake up, auto clock select
        self.i2c.writeto_mem(self.addr, 0x06, b"\x01")
        # Enable Accel & Gyro in PWR_MGMT_2
        self.i2c.writeto_mem(self.addr, 0x07, b"\x00")
        time.sleep(0.02)

        # Configure Magnetometer Bypass Mode:
        # Disable I2C Master in USER_CTRL (0x03)
        self.i2c.writeto_mem(self.addr, 0x03, b"\x00")
        # Enable Bypass in INT_PIN_CFG (0x0F)
        self.i2c.writeto_mem(self.addr, 0x0F, b"\x02")
        time.sleep(0.02)

        # Verify AK09916 Magnetometer
        if self.mag_addr in self.i2c.scan():
            mag_id = self.i2c.readfrom_mem(self.mag_addr, 0x01, 1)[0]
            if mag_id == 0x09:
                self.has_mag = True
                # Set continuous measurement mode 4 (100 Hz)
                self.i2c.writeto_mem(self.mag_addr, 0x31, b"\x08")

    def read_accel_gyro(self):
        """Read 3-axis accel in m/s^2 and 3-axis gyro in rad/s."""
        self._select_bank(0)
        raw = self.i2c.readfrom_mem(self.addr, 0x2D, 12)
        ax, ay, az, gx, gy, gz = ustruct.unpack(">hhhhhh", raw)

        # +-2g sensitivity: 16384 LSB/g -> m/s^2 (g * 9.80665)
        # +-250dps sensitivity: 131 LSB/(deg/s) -> rad/s (deg/s * pi / 180)
        G_TO_MSS = 9.80665
        DEG_TO_RAD = 0.017453292519943295

        a_x = round((ax / 16384.0) * G_TO_MSS, 3)
        a_y = round((ay / 16384.0) * G_TO_MSS, 3)
        a_z = round((az / 16384.0) * G_TO_MSS, 3)
        g_x = round((gx / 131.0) * DEG_TO_RAD, 4)
        g_y = round((gy / 131.0) * DEG_TO_RAD, 4)
        g_z = round((gz / 131.0) * DEG_TO_RAD, 4)
        return a_x, a_y, a_z, g_x, g_y, g_z

    def read_mag(self):
        """Read 3-axis magnetic field in micro-Tesla (uT)."""
        if not self.has_mag:
            return 0.0, 0.0, 0.0
        # Read 6 data bytes + 1 byte ST2
        data = self.i2c.readfrom_mem(self.mag_addr, 0x11, 8)
        mx, my, mz = ustruct.unpack("<hhh", data[0:6])
        # AK09916: 0.15 uT per LSB
        return round(mx * 0.15, 1), round(my * 0.15, 1), round(mz * 0.15, 1)


# Initialize ICM-20948 (GP4 = SDA, GP5 = SCL) - ONLY SENSOR ON PICO
imu_sensor = None
try:
    imu_sensor = ICM20948(sda_pin=4, scl_pin=5, addr=0x69, i2c_bus=0)
except Exception:
    pass

# ======================== IMU HEADING TRACKER ========================

class IMUHeadingTracker:
    """
    Onboard IMU Heading & Yaw Tracking executing on Raspberry Pi Pico 2 W.
    Integrates gyro Z angular velocity to track heading angle (yaw) in degrees.
    Calculates heading error to keep vehicle driving dead-straight or following target heading.
    """

    def __init__(self, heading_scale=30.0, imu_direction=1):
        self.gz_bias = 0.0          # Gyro Z stationary zero-rate offset (rad/s)
        self.yaw_deg = 0.0          # Integrated yaw angle in degrees
        self.target_heading = 0.0   # Desired heading in degrees (0.0 = straight)
        self.heading_scale = float(heading_scale)  # Error scaling: 30 deg = 1.0 normalized error
        self.imu_direction = int(imu_direction)    # +1 normal, -1 inverted
        self.last_time_us = None
        self.is_calibrated = False

    def calibrate(self, sensor, samples=50):
        """Zero the stationary gyro drift by averaging samples while still."""
        if not sensor:
            return False
        total = 0.0
        valid = 0
        for _ in range(samples):
            try:
                _, _, _, _, _, gz = sensor.read_accel_gyro()
                total += gz
                valid += 1
            except Exception:
                pass
            time.sleep_ms(5)
        if valid > 0:
            self.gz_bias = total / valid
            self.is_calibrated = True
            return True
        return False

    def reset_heading(self, target=0.0):
        """Reset integrated yaw to 0.0 and set target heading."""
        self.yaw_deg = 0.0
        self.target_heading = float(target)
        self.last_time_us = time.ticks_us()

    def update(self, gz, now_us):
        """Update yaw integration using elapsed microseconds dt."""
        if self.last_time_us is None:
            self.last_time_us = now_us
            return self.yaw_deg

        dt = time.ticks_diff(now_us, self.last_time_us) / 1000000.0
        self.last_time_us = now_us

        if dt <= 0.0 or dt > 0.5:
            dt = 0.02

        gz_corrected = gz - self.gz_bias
        # Deadband threshold (~0.003 rad/s ~= 0.17 deg/s) to eliminate standstill jitter
        if abs(gz_corrected) < 0.003:
            gz_corrected = 0.0

        # Convert rad/s to deg/s: 180 / pi = 57.295779513
        yaw_rate_dps = gz_corrected * 57.295779513
        self.yaw_deg += yaw_rate_dps * dt
        return self.yaw_deg

    def get_error(self, external_steering_error=0.0):
        """
        Calculate normalized steering error for PID controller.
        If external_steering_error is provided (from camera / lane detector),
        it offsets the target heading.
        Returns: (normalized_error, current_yaw, heading_error_deg)
        """
        target = self.target_heading + (external_steering_error * self.heading_scale)
        err_deg = target - self.yaw_deg
        norm_err = err_deg / self.heading_scale
        if norm_err > 1.0:
            norm_err = 1.0
        elif norm_err < -1.0:
            norm_err = -1.0
        return (norm_err * self.imu_direction), self.yaw_deg, err_deg


# Initialize IMU Heading Tracker
heading_tracker = IMUHeadingTracker(heading_scale=30.0, imu_direction=-1)
imu_mode = "heading" if imu_sensor is not None else "off"

# ======================== PID STEERING CONTROLLER ========================

class PIDController:
    """
    Continuous PID Steering Controller executing on Raspberry Pi Pico 2 W.
    PID Formula:
      output = Kp * error + Ki * integral + Kd * derivative
    Uses actual elapsed time (dt in seconds) for integral and derivative calculations.
    Includes integral windup protection and configurable steering bounds.
    """

    def __init__(
        self,
        kp=50.0,
        ki=0.0,
        kd=5.0,
        center=90,
        min_angle=45,
        max_angle=135,
        max_integral=25.0,
        direction=1,
    ):
        self.kp = float(kp)
        self.ki = float(ki)
        self.kd = float(kd)
        self.center = int(center)
        self.min_angle = int(min_angle)
        self.max_angle = int(max_angle)
        self.max_integral = float(max_integral)
        self.direction = int(direction)  # +1 standard (+error -> +angle), -1 inverted

        self.integral = 0.0
        self.last_error = 0.0
        self.last_time_us = None

        self.last_p = 0.0
        self.last_i = 0.0
        self.last_d = 0.0
        self.last_output = 0.0

    def reset(self):
        """Reset internal integrator and derivative history."""
        self.integral = 0.0
        self.last_error = 0.0
        self.last_time_us = None
        self.last_p = 0.0
        self.last_i = 0.0
        self.last_d = 0.0
        self.last_output = 0.0

    def update(self, error, now_us):
        """
        Calculate PID steering correction using actual elapsed time dt.
        Returns: (target_servo_angle, output, p_term, i_term, d_term)
        """
        if self.last_time_us is None:
            dt = 0.02  # nominal 50 Hz interval on first tick
        else:
            diff_us = time.ticks_diff(now_us, self.last_time_us)
            dt = diff_us / 1000000.0
            if dt <= 0.0 or dt > 0.5:
                dt = 0.02
        self.last_time_us = now_us

        # 1. Proportional term
        self.last_p = self.kp * error

        # 2. Integral term with windup protection
        self.integral += error * dt
        if self.integral > self.max_integral:
            self.integral = self.max_integral
        elif self.integral < -self.max_integral:
            self.integral = -self.max_integral
        self.last_i = self.ki * self.integral

        # 3. Derivative term
        derivative = (error - self.last_error) / dt if dt > 0.0 else 0.0
        self.last_d = self.kd * derivative
        self.last_error = error

        # 4. Total PID output
        self.last_output = self.last_p + self.last_i + self.last_d

        # 5. Convert correction into servo angle within [min_angle, max_angle]
        angle = self.center + (self.last_output * self.direction)
        target_angle = max(self.min_angle, min(self.max_angle, int(round(angle))))

        return target_angle, self.last_output, self.last_p, self.last_i, self.last_d


# Initialize PID Controller (Center: 90 deg, Range: 30 to 150 deg)
pid = PIDController(
    kp=50.0,
    ki=0.0,
    kd=5.0,
    center=DEFAULT_SERVO_ANGLE,
    min_angle=servo_min_angle,
    max_angle=servo_max_angle,
    max_integral=25.0,
    direction=-1,
)

# PID runtime state
pid_enabled = False
pid_motor_enabled = False       # Motors disabled during initial PID testing
pid_motor_speed = 0.0           # Configurable forward motor speed (0-100%)
current_steering_error = 0.0    # Retained latest error for continuous 50 Hz loop
last_pid_msg_time = 0
pid_timed_out = False
PID_TIMEOUT_MS = 1500           # Safe timeout if communication is lost
PID_INTERVAL_MS = 20            # 50 Hz continuous loop rate (20 ms)
CMD_VEL_STEER_GAIN = 42.5       # Gain mapping cmd_vel angular.z to servo angle offset (+20° wider throw)

# ======================== COMMAND DISPATCHER ========================

last_cmd_vel_time = time.ticks_ms()
SAFETY_TIMEOUT_MS = 1500
motors_running = False

def handle_json_command(msg):
    global last_cmd_vel_time, motors_running
    global pid_enabled, pid_motor_enabled, pid_motor_speed, current_steering_error
    global last_pid_msg_time, pid_timed_out, imu_mode
    global servo_min_pulse_us, servo_max_pulse_us, servo_min_angle, servo_max_angle, servo_max_step_deg
    global CMD_VEL_STEER_GAIN
    cmd = msg.get("cmd", "").lower()

    if cmd == "cmd_vel":
        pid_enabled = False  # Manual teleop takes precedence
        linear = float(msg.get("linear", 0.0))
        angular = float(msg.get("angular", 0.0))

        # Drive motors: linear sets both motors at linear * 100% (clamped in set_motors)
        motor_speed = linear * 100.0
        l, r = set_motors(motor_speed, motor_speed)

        # Steering servo: angular maps to servo angle = 90 + clamp(angular * CMD_VEL_STEER_GAIN, -60, 60)
        # clamped to servo_min_angle / servo_max_angle
        steer_offset = max(-60.0, min(60.0, angular * CMD_VEL_STEER_GAIN))
        target_angle = 90.0 + steer_offset
        target_angle = max(float(servo_min_angle), min(float(servo_max_angle), target_angle))
        applied_angle = set_servo_angle(target_angle)

        last_cmd_vel_time = time.ticks_ms()
        motors_running = (l != 0 or r != 0)
        return {"status": "ok", "ack": "cmd_vel", "left": l, "right": r, "angle": applied_angle}

    elif cmd == "motor":
        pid_enabled = False
        l = msg.get("left", 0)
        r = msg.get("right", 0)
        l_out, r_out = set_motors(l, r)
        last_cmd_vel_time = time.ticks_ms()
        motors_running = (l_out != 0 or r_out != 0)
        return {"status": "ok", "ack": "motor", "left": l_out, "right": r_out}

    elif cmd == "servo" or cmd == "steering":
        pid_enabled = False  # Manual servo command takes precedence
        action = msg.get("action", "").lower()
        if action in ("detach", "disable") or msg.get("detach") is True:
            detach_servo()
            return {"status": "ok", "ack": "servo_detach"}
        if action == "center":
            applied = set_servo_angle(DEFAULT_SERVO_ANGLE)
            return {"status": "ok", "ack": "servo", "angle": applied}
        angle = msg.get("angle", DEFAULT_SERVO_ANGLE)
        applied = set_servo_angle(angle)
        return {"status": "ok", "ack": "servo", "angle": applied}

    elif cmd == "servo_detach":
        pid_enabled = False
        detach_servo()
        return {"status": "ok", "ack": "servo_detach"}

    elif cmd in ("servo_config", "calibrate_servo"):
        if "min_pulse_us" in msg:
            servo_min_pulse_us = max(800.0, float(msg["min_pulse_us"]))
        if "max_pulse_us" in msg:
            servo_max_pulse_us = min(2200.0, float(msg["max_pulse_us"]))
        if "min_angle" in msg:
            servo_min_angle = int(msg["min_angle"])
            pid.min_angle = servo_min_angle
        if "max_angle" in msg:
            servo_max_angle = int(msg["max_angle"])
            pid.max_angle = servo_max_angle
        if "max_step" in msg:
            servo_max_step_deg = int(msg["max_step"])
        return {
            "status": "ok",
            "ack": "servo_config",
            "min_pulse_us": servo_min_pulse_us,
            "max_pulse_us": servo_max_pulse_us,
            "min_angle": servo_min_angle,
            "max_angle": servo_max_angle,
            "max_step_deg": servo_max_step_deg,
            "current_angle": current_servo_angle,
        }

    elif cmd in ("pid_error", "steering_error"):
        try:
            current_steering_error = float(msg.get("error", 0.0))
        except (ValueError, TypeError):
            return {"status": "error", "message": "Invalid error float"}

        if "speed" in msg:
            pid_motor_speed = float(msg["speed"])
        if "motor_enable" in msg:
            pid_motor_enabled = bool(msg["motor_enable"])
            if not pid_motor_enabled:
                stop_motors()
        if "imu_mode" in msg:
            imu_mode = str(msg["imu_mode"]).lower()

        pid_enabled = True
        pid_timed_out = False
        last_pid_msg_time = time.ticks_ms()

        cur_yaw = heading_tracker.yaw_deg if imu_sensor else 0.0
        return {
            "status": "ok",
            "ack": "pid_error",
            "error": current_steering_error,
            "angle": current_servo_angle,
            "output": round(pid.last_output, 2),
            "p": round(pid.last_p, 2),
            "i": round(pid.last_i, 2),
            "d": round(pid.last_d, 2),
            "imu_mode": imu_mode,
            "yaw": round(cur_yaw, 2),
        }

    elif cmd in ("pid_config", "pid_tune"):
        if "kp" in msg:
            pid.kp = float(msg["kp"])
        if "ki" in msg:
            pid.ki = float(msg["ki"])
        if "kd" in msg:
            pid.kd = float(msg["kd"])
        if "speed" in msg:
            pid_motor_speed = float(msg["speed"])
        if "motor_enable" in msg:
            pid_motor_enabled = bool(msg["motor_enable"])
            if pid_motor_enabled:
                pid_enabled = True
                pid_timed_out = False
                last_pid_msg_time = time.ticks_ms()
            else:
                stop_motors()
        if "min_angle" in msg:
            pid.min_angle = int(msg["min_angle"])
            servo_min_angle = pid.min_angle
        if "max_angle" in msg:
            pid.max_angle = int(msg["max_angle"])
            servo_max_angle = pid.max_angle
        if "min_pulse_us" in msg:
            servo_min_pulse_us = max(800.0, float(msg["min_pulse_us"]))
        if "max_pulse_us" in msg:
            servo_max_pulse_us = min(2200.0, float(msg["max_pulse_us"]))
        if "max_step" in msg:
            servo_max_step_deg = int(msg["max_step"])
        if "center" in msg:
            pid.center = int(msg["center"])
        if "direction" in msg:
            pid.direction = int(msg["direction"])
        if "max_integral" in msg:
            pid.max_integral = float(msg["max_integral"])
        if "imu_mode" in msg:
            imu_mode = str(msg["imu_mode"]).lower()
        if "imu_direction" in msg:
            heading_tracker.imu_direction = int(msg["imu_direction"])
        if "heading_scale" in msg:
            heading_tracker.heading_scale = float(msg["heading_scale"])
        if "cmd_vel_steer_gain" in msg:
            CMD_VEL_STEER_GAIN = float(msg["cmd_vel_steer_gain"])

        return {
            "status": "ok",
            "ack": "pid_config",
            "kp": pid.kp,
            "ki": pid.ki,
            "kd": pid.kd,
            "speed": pid_motor_speed,
            "motor_enable": pid_motor_enabled,
            "center": pid.center,
            "min_angle": pid.min_angle,
            "max_angle": pid.max_angle,
            "min_pulse_us": servo_min_pulse_us,
            "max_pulse_us": servo_max_pulse_us,
            "max_step_deg": servo_max_step_deg,
            "cmd_vel_steer_gain": CMD_VEL_STEER_GAIN,
            "direction": pid.direction,
            "max_integral": pid.max_integral,
            "imu_mode": imu_mode,
            "imu_direction": heading_tracker.imu_direction,
            "heading_scale": heading_tracker.heading_scale,
            "yaw": round(heading_tracker.yaw_deg, 2),
        }

    elif cmd == "pid_enable":
        enable = bool(msg.get("enable", True))
        pid_enabled = enable
        if not enable:
            stop_motors()
            pid.reset()
            set_servo_angle(pid.center)
        else:
            pid_timed_out = False
            last_pid_msg_time = time.ticks_ms()
            if "speed" in msg:
                pid_motor_speed = float(msg["speed"])
            if "motor_enable" in msg:
                pid_motor_enabled = bool(msg["motor_enable"])
            if "imu_mode" in msg:
                imu_mode = str(msg["imu_mode"]).lower()
        return {"status": "ok", "ack": "pid_enable", "enabled": pid_enabled, "imu_mode": imu_mode}

    elif cmd in ("reset_heading", "zero_heading"):
        target = float(msg.get("target", 0.0))
        heading_tracker.reset_heading(target)
        return {
            "status": "ok",
            "ack": "reset_heading",
            "yaw": 0.0,
            "target": target,
        }

    elif cmd in ("calibrate_gyro", "cal_gyro"):
        if pid_motor_enabled or motors_running:
            return {
                "status": "error",
                "ack": "calibrate_gyro",
                "message": "MOTORS ACTIVE",
            }
        ok = heading_tracker.calibrate(imu_sensor, 50)
        return {
            "status": "ok" if ok else "error",
            "ack": "calibrate_gyro",
            "calibrated": ok,
            "gz_bias": round(heading_tracker.gz_bias, 6),
        }

    elif cmd in ("estop", "emergency_stop", "stop"):
        stop_motors()
        pid_enabled = False
        pid_motor_enabled = False
        pid_timed_out = False
        current_steering_error = 0.0
        pid.reset()
        heading_tracker.reset_heading(0.0)
        set_servo_angle(pid.center)
        return {
            "status": "ok",
            "ack": "estop",
            "motors": "stopped",
            "servo": pid.center,
            "message": "Emergency stop executed",
        }

    elif cmd == "led":
        if led:
            state = bool(msg.get("state", False))
            led.value(1 if state else 0)
            return {"status": "ok", "ack": "led", "state": led.value()}
        return {"status": "error", "message": "No LED hardware"}

    elif cmd == "ping":
        return {"status": "ok", "ack": "pong"}

    elif cmd == "telemetry" or cmd == "status":
        return {
            "type": "telemetry",
            "uptime_ms": time.ticks_ms(),
            "free_ram": gc.mem_free(),
            "led": led.value() if led else 0,
            "servo_angle": current_servo_angle,
            "servo_online": (pwm_servo is not None),
            "servo_min_pulse": servo_min_pulse_us,
            "servo_max_pulse": servo_max_pulse_us,
            "servo_min_angle": servo_min_angle,
            "servo_max_angle": servo_max_angle,
            "cmd_vel_steer_gain": CMD_VEL_STEER_GAIN,
            "imu_online": (imu_sensor is not None),
            "imu_mode": imu_mode,
            "yaw": round(heading_tracker.yaw_deg, 2),
            "heading_scale": heading_tracker.heading_scale,
            "gz_bias": round(heading_tracker.gz_bias, 5),
            "pid_enabled": pid_enabled,
            "pid_error": current_steering_error,
            "pid_output": round(pid.last_output, 2),
            "pid_kp": pid.kp,
            "pid_ki": pid.ki,
            "pid_kd": pid.kd,
            "pid_motor_speed": pid_motor_speed,
            "pid_motor_enabled": pid_motor_enabled,
            "pid_timed_out": pid_timed_out,
        }

    return {"status": "error", "message": f"Unknown command: {cmd}"}


# ======================== MAIN LOOP ========================

def main():
    global motors_running, pid_enabled, pid_timed_out, current_steering_error
    global last_pid_msg_time, last_cmd_vel_time, imu_mode, pid_motor_enabled
    global motors_stopped
    poll_obj = select.poll()
    poll_obj.register(sys.stdin, select.POLLIN)

    # Initial safety stop on motors
    stop_motors()

    # ALWAYS set servo to 90 degrees (Straight / Center) on boot
    set_servo_angle(DEFAULT_SERVO_ANGLE)

    # Calibrate IMU gyro stationary bias on boot
    if imu_sensor:
        heading_tracker.calibrate(imu_sensor, 200)

    # Startup blink
    if led:
        for _ in range(3):
            led.value(1)
            time.sleep(0.08)
            led.value(0)
            time.sleep(0.08)

    # Announce Ready
    print(ujson.dumps({
        "status": "ready",
        "device": "raspberry_pi_pico_2_w",
        "servo": f"GP18 (default {DEFAULT_SERVO_ANGLE} deg, {'online' if pwm_servo else 'offline'})",
        "pid": f"50Hz (Kp={pid.kp}, Ki={pid.ki}, Kd={pid.kd})",
        "imu": "ICM-20948" if imu_sensor else "none",
        "imu_mode": imu_mode,
        "motors": "L298N (ENA:15, IN1:14, IN2:13, IN3:12, IN4:11, ENB:10)"
    }))

    buffer = ""
    last_imu_time = time.ticks_ms()
    last_telemetry_time = time.ticks_ms()
    last_pid_run_ms = time.ticks_ms()
    latest_accel_gyro = None
    IMU_INTERVAL_MS = 50   # 20 Hz IMU rate

    while True:
        # 1. Non-blocking check for serial input from ROS 2
        events = poll_obj.poll(1)
        for fd, event in events:
            if event & select.POLLIN:
                while True:
                    char = sys.stdin.read(1)
                    if not char:
                        break
                    if char in ("\r", "\n"):
                        line = buffer.strip()
                        buffer = ""
                        if line:
                            if line.startswith("{"):
                                try:
                                    req = ujson.loads(line)
                                    resp = handle_json_command(req)
                                    print(ujson.dumps(resp))
                                except Exception as e:
                                    print(ujson.dumps({"status": "error", "message": str(e)}))
                        break
                    else:
                        buffer += char

                    # Check if more characters are immediately available
                    if not poll_obj.poll(0):
                        break

        now = time.ticks_ms()

        # 2. Safety Watchdog for manual /cmd_vel
        if motors_running and not pid_enabled and time.ticks_diff(now, last_cmd_vel_time) > SAFETY_TIMEOUT_MS:
            stop_motors()
            motors_running = False

        # 3. Continuous PID Steering Control Loop (~50 Hz)
        if pid_enabled:
            # Check communication timeout from Pi 5
            if time.ticks_diff(now, last_pid_msg_time) > PID_TIMEOUT_MS:
                if not pid_timed_out:
                    pid_timed_out = True
                    pid_motor_enabled = False
                    stop_motors()
                    set_servo_angle(pid.center)
                    pid.reset()
                    heading_tracker.reset_heading(0.0)
            else:
                # Execute PID step continuously at ~50 Hz (20 ms interval)
                if time.ticks_diff(now, last_pid_run_ms) >= PID_INTERVAL_MS:
                    last_pid_run_ms = now

                    # Read IMU at 50 Hz for heading tracker
                    if imu_sensor:
                        try:
                            ax, ay, az, gx, gy, gz = imu_sensor.read_accel_gyro()
                            latest_accel_gyro = (ax, ay, az, gx, gy, gz)
                            heading_tracker.update(gz, time.ticks_us())
                        except Exception:
                            pass

                    # Select error source based on imu_mode
                    if imu_mode == "heading" and imu_sensor:
                        err_for_pid, _, _ = heading_tracker.get_error(current_steering_error)
                    else:
                        err_for_pid = current_steering_error

                    target_angle, out, p, i, d = pid.update(err_for_pid, time.ticks_us())
                    set_servo_angle(target_angle, smooth=True)

                    # Manage motor speed in PID mode
                    if pid_motor_enabled and not pid_timed_out and pid_motor_speed != 0:
                        set_motors(pid_motor_speed, pid_motor_speed)
                    elif not motors_stopped:
                        stop_motors()

        # 4. Stream IMU at 20 Hz
        if imu_sensor and time.ticks_diff(now, last_imu_time) >= IMU_INTERVAL_MS:
            last_imu_time = now
            try:
                if latest_accel_gyro:
                    ax, ay, az, gx, gy, gz = latest_accel_gyro
                    latest_accel_gyro = None
                else:
                    ax, ay, az, gx, gy, gz = imu_sensor.read_accel_gyro()
                    heading_tracker.update(gz, time.ticks_us())

                mx, my, mz = imu_sensor.read_mag()
                imu_msg = {
                    "type": "imu",
                    "ax": ax, "ay": ay, "az": az,
                    "gx": gx, "gy": gy, "gz": gz,
                    "mx": mx, "my": my, "mz": mz,
                    "yaw": round(heading_tracker.yaw_deg, 2)
                }
                print(ujson.dumps(imu_msg))
            except Exception:
                pass

        # 5. Stream System Status at 1 Hz
        if time.ticks_diff(now, last_telemetry_time) >= 1000:
            last_telemetry_time = now
            telem = {
                "type": "telemetry",
                "uptime_ms": now,
                "free_ram": gc.mem_free(),
                "led": led.value() if led else 0,
                "servo_angle": current_servo_angle,
                "servo_online": (pwm_servo is not None),
                "servo_min_pulse": servo_min_pulse_us,
                "servo_max_pulse": servo_max_pulse_us,
                "servo_min_angle": servo_min_angle,
                "servo_max_angle": servo_max_angle,
                "imu_online": (imu_sensor is not None),
                "imu_mode": imu_mode,
                "yaw": round(heading_tracker.yaw_deg, 2),
                "pid_enabled": pid_enabled,
                "pid_error": current_steering_error,
                "pid_output": round(pid.last_output, 2),
                "pid_motor_enabled": pid_motor_enabled,
                "pid_timed_out": pid_timed_out
            }
            print(ujson.dumps(telem))


# Start firmware
main()
