#!/usr/bin/env python3
"""
bev_lane_node.py - ROS 2 Jazzy Perception Node for Metric Bird's-Eye View (BEV)
Lane Detection and Pure Pursuit Steering Control.

Safety Rules & Hard Constraints:
1. NEVER enables drive motors. Throttle is owned by human or teleop at a fixed low value.
2. Pico watchdog and estop stay working. Publishes /pico/estop on:
   - lost lane (> 10 consecutive frames)
   - stale camera frame (> 200 ms)
   - imu_mode not confirmed "off" after timeout or on conflict
   - any unhandled exception
3. Disables gyro heading hold on Pico (sets imu_mode=off) at startup and on bridge reconnect,
   and verifies through telemetry/config readback before publishing any steering error.
4. Does not run alongside lane_node.py or tune_pid.py.
"""

import csv
import glob
import json
import math
import subprocess
import sys
import threading
import time
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import cv2
import numpy as np

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Image, Imu
from std_msgs.msg import Bool, Float32, String

# Ensure perception directory is in sys.path
SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

from bev_lane import (
    _pixel_to_vehicle_full,
    calibrate_thresholds,
    detect_lanes,
)
from frame_stabilizer import FrameStabilizer, StabilizationError, validate_bgr_frame
from imu_camera_compensation import (
    CalibrationError,
    IMUCameraCompensator,
    IMUDataError,
    load_camera_imu_calibration,
)
from ipm_headless import IPMTransformer
from pure_pursuit import compute_steering_command


def auto_detect_camera_index(preferred_index: int = 0) -> int:
    """Find the device index for the USB webcam (e.g. Logitech C615)."""
    pref_file = Path(f"/sys/class/video4linux/video{preferred_index}/name")
    if pref_file.exists():
        name = pref_file.read_text().strip().lower()
        if any(k in name for k in ("c615", "webcam", "logitech")):
            return preferred_index
    for vdir in sorted(glob.glob("/sys/class/video4linux/video*")):
        name_file = Path(vdir) / "name"
        if name_file.exists():
            name = name_file.read_text().strip().lower()
            if any(k in name for k in ("c615", "webcam", "logitech")):
                try:
                    return int(Path(vdir).name.replace("video", ""))
                except ValueError:
                    pass
    return preferred_index


class BEVLaneNode(Node):
    """ROS 2 Node that warps camera frames to BEV, detects lanes, and executes pure pursuit."""

    def __init__(self):
        super().__init__("bev_lane_node")

        # Declare Core Parameters
        self.declare_parameter("camera_index", 0)
        self.declare_parameter("video_path", "")
        self.declare_parameter("width", 640)
        self.declare_parameter("height", 480)
        self.declare_parameter("rate_hz", 25.0)
        self.declare_parameter("calibration_file", "calibration/ipm_calibration.json")
        self.declare_parameter("lane_width_m", 0.35)
        self.declare_parameter("speed_mps", 0.3)
        self.declare_parameter("delta_max_rad", 0.5236)  # ~30 degrees
        self.declare_parameter("wheelbase", 0.147)
        self.declare_parameter("ld_min", 0.25)
        self.declare_parameter("ld_max", 0.40)
        self.declare_parameter("lookahead_k", 1.0)
        self.declare_parameter("max_rate", 2.0)
        self.declare_parameter("filter_alpha", 0.3)
        self.declare_parameter("steering_sign", -1.0)
        self.declare_parameter("servo_min_angle", 60)
        self.declare_parameter("servo_max_angle", 120)
        self.declare_parameter("pid_kp", 30.0)
        self.declare_parameter("pid_ki", 0.0)
        self.declare_parameter("pid_kd", 0.0)
        self.declare_parameter("auto_threshold_period", 30)
        self.declare_parameter("min_confidence", 0.3)
        self.declare_parameter("csv_log_path", "outputs/bev_lane_run.csv")
        self.declare_parameter("publish_debug", False)
        self.declare_parameter("lock_camera_exposure", True)
        self.declare_parameter("verify_imu", True)
        self.declare_parameter("imu_verify_timeout", 4.0)
        self.declare_parameter("stabilization_enabled", False)
        self.declare_parameter("stabilization_mode", "kalman")
        self.declare_parameter("stabilization_process_noise", 0.004)
        self.declare_parameter("stabilization_measurement_noise", 0.25)
        self.declare_parameter("imu_camera_compensation_enabled", False)
        self.declare_parameter("imu_camera_calibration_file", "")
        self.declare_parameter("imu_topic", "/imu/data_raw")
        self.declare_parameter("imu_expected_hz", 20.0)
        self.declare_parameter("imu_highpass_cutoff_hz", 2.0)
        self.declare_parameter("imu_compensate_yaw", False)
        self.declare_parameter("imu_max_correction_rad", 0.15)
        self.declare_parameter("imu_max_staleness_s", 0.075)

        # Retrieve Parameter Values
        self.camera_index = self.get_parameter("camera_index").get_parameter_value().integer_value
        self.video_path = self.get_parameter("video_path").get_parameter_value().string_value
        self.width = self.get_parameter("width").get_parameter_value().integer_value
        self.height = self.get_parameter("height").get_parameter_value().integer_value
        self.rate_hz = self.get_parameter("rate_hz").get_parameter_value().double_value
        cal_rel = self.get_parameter("calibration_file").get_parameter_value().string_value
        self.lane_width_m = self.get_parameter("lane_width_m").get_parameter_value().double_value
        self.speed_mps = self.get_parameter("speed_mps").get_parameter_value().double_value
        self.delta_max_rad = self.get_parameter("delta_max_rad").get_parameter_value().double_value
        self.wheelbase = self.get_parameter("wheelbase").get_parameter_value().double_value
        self.ld_min = self.get_parameter("ld_min").get_parameter_value().double_value
        self.ld_max = self.get_parameter("ld_max").get_parameter_value().double_value
        self.lookahead_k = self.get_parameter("lookahead_k").get_parameter_value().double_value
        self.max_rate = self.get_parameter("max_rate").get_parameter_value().double_value
        self.filter_alpha = self.get_parameter("filter_alpha").get_parameter_value().double_value
        self.steering_sign = self.get_parameter("steering_sign").get_parameter_value().double_value
        self.servo_min_angle = self.get_parameter("servo_min_angle").get_parameter_value().integer_value
        self.servo_max_angle = self.get_parameter("servo_max_angle").get_parameter_value().integer_value
        self.pid_kp = self.get_parameter("pid_kp").get_parameter_value().double_value
        self.pid_ki = self.get_parameter("pid_ki").get_parameter_value().double_value
        self.pid_kd = self.get_parameter("pid_kd").get_parameter_value().double_value
        self.auto_thresh_period = self.get_parameter("auto_threshold_period").get_parameter_value().integer_value
        self.min_confidence = self.get_parameter("min_confidence").get_parameter_value().double_value
        csv_rel = self.get_parameter("csv_log_path").get_parameter_value().string_value
        self.publish_debug = self.get_parameter("publish_debug").get_parameter_value().bool_value
        self.lock_camera_exp = self.get_parameter("lock_camera_exposure").get_parameter_value().bool_value
        self.verify_imu = self.get_parameter("verify_imu").get_parameter_value().bool_value
        self.imu_verify_timeout = self.get_parameter("imu_verify_timeout").get_parameter_value().double_value
        self.stabilization_enabled = (
            self.get_parameter("stabilization_enabled").get_parameter_value().bool_value
        )
        self.stabilization_mode = (
            self.get_parameter("stabilization_mode").get_parameter_value().string_value
        )
        self.stabilization_process_noise = (
            self.get_parameter("stabilization_process_noise").get_parameter_value().double_value
        )
        self.stabilization_measurement_noise = (
            self.get_parameter("stabilization_measurement_noise").get_parameter_value().double_value
        )
        self.imu_comp_enabled = (
            self.get_parameter("imu_camera_compensation_enabled").get_parameter_value().bool_value
        )
        imu_cal_rel = (
            self.get_parameter("imu_camera_calibration_file").get_parameter_value().string_value
        )
        self.imu_topic = self.get_parameter("imu_topic").get_parameter_value().string_value
        self.imu_expected_hz = (
            self.get_parameter("imu_expected_hz").get_parameter_value().double_value
        )
        self.imu_highpass_cutoff_hz = (
            self.get_parameter("imu_highpass_cutoff_hz").get_parameter_value().double_value
        )
        self.imu_compensate_yaw = (
            self.get_parameter("imu_compensate_yaw").get_parameter_value().bool_value
        )
        self.imu_max_correction_rad = (
            self.get_parameter("imu_max_correction_rad").get_parameter_value().double_value
        )
        self.imu_max_staleness_s = (
            self.get_parameter("imu_max_staleness_s").get_parameter_value().double_value
        )

        # Resolve paths
        workspace_root = SCRIPT_DIR.parent
        self.calibration_path = Path(cal_rel) if Path(cal_rel).is_absolute() else workspace_root / cal_rel
        self.csv_path = Path(csv_rel) if Path(csv_rel).is_absolute() else workspace_root / csv_rel
        if self.video_path:
            resolved_video = Path(self.video_path) if Path(self.video_path).is_absolute() else workspace_root / self.video_path
            self.video_path = str(resolved_video)

        # Load IPM Calibration
        if not self.calibration_path.exists():
            raise FileNotFoundError(f"IPM calibration file not found: {self.calibration_path}")

        with open(self.calibration_path, "r", encoding="utf-8") as f:
            cal_data = json.load(f)

        if not cal_data.get("physical_scale"):
            raise ValueError(f"Calibration at {self.calibration_path} lacks 'physical_scale'! Run calibrate_bev_metric.py first.")

        self.mpp_x = float(cal_data["physical_scale"]["meters_per_pixel_x"])
        self.mpp_y = float(cal_data["physical_scale"]["meters_per_pixel_y"])
        self.ipm = IPMTransformer(str(self.calibration_path))
        self.canvas_w = self.ipm.dst_w
        self.canvas_h = self.ipm.dst_h
        self.get_logger().info(
            f"Loaded metric IPM calibration: BEV={self.canvas_w}x{self.canvas_h}, "
            f"scale=({self.mpp_x:.6f}, {self.mpp_y:.6f}) m/px"
        )

        # Publishers
        self.pub_steering_error = self.create_publisher(Float32, "/pico/steering_error", 10)
        self.pub_estop = self.create_publisher(Bool, "/pico/estop", 10)
        self.pub_pid_config = self.create_publisher(String, "/pico/pid/config", 10)
        self.pub_offset = self.create_publisher(Float32, "/bev_lane/lateral_offset", 10)
        self.pub_alpha = self.create_publisher(Float32, "/bev_lane/alpha", 10)
        self.pub_confidence = self.create_publisher(Float32, "/bev_lane/confidence", 10)
        self.pub_heading_error = self.create_publisher(Float32, "/bev_lane/heading_error", 10)

        self.pub_debug_image = None
        if self.publish_debug:
            self.pub_debug_image = self.create_publisher(Image, "/bev_lane/debug_image", 2)

        # Subscribers for telemetry and bridge feedback
        self.sub_telemetry = self.create_subscription(
            String, "/pico/telemetry", self._telemetry_callback, 10
        )
        self.sub_status = self.create_subscription(
            String, "/pico/status", self._status_callback, 10
        )

        # State & Cleanup Variables (initialized early for safe error exits)
        self.timer = None
        self.cap = None
        self.stabilizer = None
        self.imu_compensator = IMUCameraCompensator(enabled=False)
        self._imu_lock = threading.Lock()
        self.sub_imu = None
        self.csv_file = None
        self.csv_writer = None
        self.imu_mode_confirmed = False
        self.last_imu_send_time = 0.0
        self.startup_time = time.time()
        self.consecutive_lost_frames = 0
        self.last_camera_frame_time = None
        self.prev_steering_error = 0.0
        self.smooth_center_coeffs = None
        self.last_steering_time = None
        self.estop_triggered = False
        self.frame_index = 0
        self.thresh_cfg = None

        # Initialize optional frame stabilizer (pass-through when disabled)
        try:
            self.stabilizer = FrameStabilizer(
                enabled=self.stabilization_enabled,
                mode=self.stabilization_mode,
                process_noise=self.stabilization_process_noise,
                measurement_noise=self.stabilization_measurement_noise,
            )
            if self.stabilization_enabled:
                self.get_logger().info(
                    f"Frame stabilization enabled: mode={self.stabilizer.mode}, "
                    f"Q={self.stabilizer.process_noise}, R={self.stabilizer.measurement_noise}"
                )
            else:
                self.get_logger().info("Frame stabilization disabled (pass-through).")
        except Exception as e:
            self.get_logger().error(f"Failed to initialize frame stabilizer: {e}")
            self._trigger_estop(f"Frame stabilizer initialization failed: {e}", fatal=False)
            raise

        # Initialize optional IMU camera vibration compensator (calibration-gated)
        if self.imu_comp_enabled:
            try:
                if not imu_cal_rel:
                    raise CalibrationError(
                        "imu_camera_compensation_enabled=true requires 'imu_camera_calibration_file' "
                        "containing calibrated camera_matrix K and R_camera_imu."
                    )
                imu_cal_path = (
                    Path(imu_cal_rel)
                    if Path(imu_cal_rel).is_absolute()
                    else workspace_root / imu_cal_rel
                )
                imu_cal = load_camera_imu_calibration(imu_cal_path)
                if (imu_cal["image_width"], imu_cal["image_height"]) != (self.width, self.height):
                    raise CalibrationError(
                        f"Camera-IMU calibration resolution {imu_cal['image_width']}x{imu_cal['image_height']} "
                        f"!= node resolution {self.width}x{self.height}."
                    )
                self.imu_compensator = IMUCameraCompensator(
                    enabled=True,
                    camera_matrix=imu_cal["camera_matrix"],
                    dist_coeffs=imu_cal["dist_coeffs"],
                    R_camera_imu=imu_cal["R_camera_imu"],
                    expected_imu_hz=self.imu_expected_hz,
                    highpass_cutoff_hz=self.imu_highpass_cutoff_hz,
                    gyro_bias_rad_s=imu_cal["gyro_bias_rad_s"],
                    compensate_yaw=self.imu_compensate_yaw,
                    yaw_axis_imu=imu_cal.get("yaw_axis_imu"),
                    max_correction_rad=self.imu_max_correction_rad,
                    max_staleness_s=self.imu_max_staleness_s,
                )
                self.sub_imu = self.create_subscription(
                    Imu, self.imu_topic, self._imu_callback, 50
                )
                self.get_logger().info(
                    f"IMU camera compensation enabled on {self.imu_topic}: "
                    f"expected_hz={self.imu_expected_hz}, cutoff_hz={self.imu_highpass_cutoff_hz}, "
                    f"compensate_yaw={self.imu_compensate_yaw}"
                )
            except Exception as e:
                self.get_logger().error(f"Failed to initialize IMU camera compensation: {e}")
                if self.stabilizer is not None:
                    self.stabilizer.clean()
                    self.stabilizer = None
                self._trigger_estop(f"IMU compensation init failed: {e}", fatal=False)
                raise
        else:
            self.get_logger().info("IMU camera compensation disabled (pass-through).")

        # Lock camera controls via v4l2-ctl if using live camera
        if not self.video_path and self.lock_camera_exp:
            self._lock_camera_v4l2(self.camera_index)

        # Open video capture device
        if self.video_path:
            self.get_logger().info(f"Using offline video source: {self.video_path}")
            self.cap = cv2.VideoCapture(self.video_path)
        else:
            cam_idx = auto_detect_camera_index(self.camera_index)
            self.get_logger().info(f"Opening camera index {cam_idx} (/dev/video{cam_idx}) via V4L2...")
            self.cap = cv2.VideoCapture(cam_idx, cv2.CAP_V4L2)
            if self.cap.isOpened():
                self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
                self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
                self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
                self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
                self.cap.set(cv2.CAP_PROP_FPS, 30.0)
                # Lock shutter to avoid low-FPS auto-exposure drops in indoor lighting
                self.cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 1)

        if not self.cap or not self.cap.isOpened():
            self.get_logger().error("Failed to open camera/video capture device!")
            if self.stabilizer is not None:
                self.stabilizer.clean()
                self.stabilizer = None
            self._trigger_estop("Camera capture device failed to open", fatal=True)

        # Initialize CSV logging
        self._init_csv()

        # Send imu_mode=off command immediately
        self._send_imu_off_command()

        # Main timer loop
        timer_period = 1.0 / max(1.0, self.rate_hz)
        self.timer = self.create_timer(timer_period, self._timer_callback)
        self.get_logger().info(f"BEV Lane Node initialized. Running at {self.rate_hz} Hz.")

    def _lock_camera_v4l2(self, dev_index: int):
        """Set manual exposure and manual white-balance via v4l2-ctl."""
        dev = f"/dev/video{dev_index}"
        cmd = ["v4l2-ctl", "-d", dev, "-c", "exposure_auto=1,white_balance_automatic=0"]
        try:
            res = subprocess.run(cmd, capture_output=True, text=True, check=False)
            if res.returncode == 0:
                self.get_logger().info(f"Locked exposure and white balance on {dev}")
            else:
                self.get_logger().warn(f"v4l2-ctl lock returned {res.returncode}: {res.stderr.strip()}")
        except FileNotFoundError:
            self.get_logger().warn("v4l2-ctl binary not found. Skipping camera control locking.")

    def _init_csv(self):
        try:
            self.csv_path.parent.mkdir(parents=True, exist_ok=True)
            self.csv_file = open(self.csv_path, "w", newline="", encoding="utf-8")
            self.csv_writer = csv.writer(self.csv_file)
            self.csv_writer.writerow([
                "timestamp", "frame_idx", "lateral_offset_m", "heading_error_rad",
                "alpha_rad", "steering_error", "confidence", "valid"
            ])
            self.csv_file.flush()
            self.get_logger().info(f"Logging telemetry to CSV: {self.csv_path}")
        except Exception as e:
            self.get_logger().error(f"Failed to initialize CSV log: {e}")

    def _send_imu_off_command(self):
        """Send imu_mode=off command to Pico over bridge."""
        if not self.verify_imu:
            self.imu_mode_confirmed = True
            return

        cmd_msg = String()
        cmd_msg.data = json.dumps({
            "cmd": "pid_config",
            "imu_mode": "off",
            "min_angle": self.servo_min_angle,
            "max_angle": self.servo_max_angle,
            "kp": self.pid_kp,
            "ki": self.pid_ki,
            "kd": self.pid_kd,
        })
        self.pub_pid_config.publish(cmd_msg)
        self.last_imu_send_time = time.time()
        self.get_logger().info(
            f'Sent pid_config (imu_mode=off, min_angle={self.servo_min_angle}, max_angle={self.servo_max_angle}, kp={self.pid_kp}, ki={self.pid_ki}, kd={self.pid_kd}) to /pico/pid/config'
        )

    def _telemetry_callback(self, msg: String):
        """Monitor /pico/telemetry to verify imu_mode is confirmed 'off'."""
        if not self.verify_imu:
            return
        try:
            data = json.loads(msg.data)
            mode = data.get("imu_mode")
            if mode is not None:
                if str(mode).lower() == "off":
                    if not self.imu_mode_confirmed:
                        self.get_logger().info("Confirmed imu_mode='off' from Pico telemetry!")
                        self.imu_mode_confirmed = True
                else:
                    self.get_logger().error(f"Unexpected imu_mode='{mode}' received! Expected 'off'.")
                    self.imu_mode_confirmed = False
                    self._trigger_estop(f"Pico reported conflicting imu_mode={mode}", fatal=True)
        except Exception:
            pass

    def _imu_callback(self, msg: Imu):
        """Ingest /imu/data_raw samples into bounded non-blocking compensator buffer."""
        if not self.imu_compensator.enabled:
            return
        ts = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
        if ts <= 0.0:
            ts = float(self.get_clock().now().nanoseconds) * 1e-9
        gyro = (
            float(msg.angular_velocity.x),
            float(msg.angular_velocity.y),
            float(msg.angular_velocity.z),
        )
        accel = (
            float(msg.linear_acceleration.x),
            float(msg.linear_acceleration.y),
            float(msg.linear_acceleration.z),
        )
        try:
            with self._imu_lock:
                self.imu_compensator.push_imu(ts, gyro, accel)
        except IMUDataError as e:
            self.get_logger().warn(f"Rejected invalid IMU sample: {e}")

    def _status_callback(self, msg: String):
        """Check raw status lines for pid_config acknowledgment."""
        if not self.verify_imu:
            return
        try:
            line = msg.data.strip()
            if line.startswith("{") and "imu_mode" in line:
                data = json.loads(line)
                if str(data.get("imu_mode", "")).lower() == "off":
                    if not self.imu_mode_confirmed:
                        self.get_logger().info("Confirmed imu_mode='off' from Pico status/ACK!")
                        self.imu_mode_confirmed = True
        except Exception:
            pass

    def _trigger_estop(self, reason: str, fatal: bool = False):
        """Publish emergency stop to /pico/estop, log error, and exit if fatal."""
        if not self.estop_triggered:
            self.estop_triggered = True
            if rclpy.ok():
                estop_msg = Bool()
                estop_msg.data = True
                try:
                    self.pub_estop.publish(estop_msg)
                except Exception:
                    pass
            self.get_logger().error(f"EMERGENCY STOP TRIGGERED: {reason}")
        if fatal:
            if getattr(self, "timer", None) is not None:
                self.timer.cancel()
                self.timer = None
            self.get_logger().error("Fatal estop condition. Shutting down node.")
            raise ExternalShutdownException()

    def _timer_callback(self):
        """Main processing step: frame capture, BEV transform, lane fit, pure pursuit, publish."""
        if not rclpy.ok():
            return
        try:
            now = time.time()

            # 1. Check if imu_mode=off is confirmed before anything else
            if not self.imu_mode_confirmed:
                elapsed_since_start = now - self.startup_time
                if elapsed_since_start > self.imu_verify_timeout:
                    self._trigger_estop(
                        f"imu_mode='off' not confirmed after {elapsed_since_start:.1f}s timeout! Exiting.",
                        fatal=True,
                    )
                    return
                # Retry sending command every 1.0s until confirmed
                if (now - self.last_imu_send_time) > 1.0:
                    self._send_imu_off_command()
                # Do not proceed until imu_mode is confirmed
                return

            # 2. Check camera device
            if not self.cap or not self.cap.isOpened():
                self._trigger_estop("Camera capture device is not open", fatal=True)
                return

            # 3. Read camera frame
            ret, frame = self.cap.read()
            now_read = time.time()
            frame_ros_time_s = float(self.get_clock().now().nanoseconds) * 1e-9

            # Check for stale camera frame (time elapsed since last successfully received frame > 200 ms)
            if self.last_camera_frame_time is not None:
                time_since_last_frame = now_read - self.last_camera_frame_time
                if time_since_last_frame > 0.200:
                    self._trigger_estop(f"Stale frame detected ({time_since_last_frame*1000:.1f} ms > 200 ms)")
                    self.last_camera_frame_time = now_read
                    return

            if not ret or frame is None:
                self.consecutive_lost_frames += 1
                if self.consecutive_lost_frames > 10:
                    self._trigger_estop("Camera returned no frames for >10 ticks")
                return

            # Validate captured frame format before accepting timestamp
            try:
                validate_bgr_frame(frame)
            except ValueError as e:
                self.get_logger().error(f"Invalid captured frame: {e}")
                self.consecutive_lost_frames += 1
                if self.consecutive_lost_frames > 10:
                    self._trigger_estop(f"Invalid camera frames for >10 ticks: {e}")
                return

            # Successfully captured new valid frame
            self.last_camera_frame_time = now_read
            self.frame_index += 1

            # Ensure correct resolution before stabilization & IPM
            if (frame.shape[1], frame.shape[0]) != (self.width, self.height):
                frame = cv2.resize(frame, (self.width, self.height))

            # Optional stabilization + output resolution check
            try:
                frame = self.stabilizer.stabilize(frame)
                if (frame.shape[1], frame.shape[0]) != (self.width, self.height):
                    raise StabilizationError(
                        f"Stabilized resolution {(frame.shape[1], frame.shape[0])} "
                        f"!= expected {(self.width, self.height)}"
                    )
            except (StabilizationError, ValueError) as e:
                self.get_logger().error(f"Frame stabilization failed: {e}")
                self.consecutive_lost_frames += 1
                if self.consecutive_lost_frames > 10:
                    self._trigger_estop(f"Frame stabilization failed for >10 ticks: {e}")
                self._record_csv(now, self.frame_index, 0.0, 0.0, 0.0, 0.0, 0.0, False)
                return

            # 4. Warp to BEV (with optional single-step IMU homography composition)
            if self.imu_compensator.enabled:
                with self._imu_lock:
                    imu_est = self.imu_compensator.estimate_for_frame(frame_ros_time_s)
                if not imu_est.applied:
                    self.get_logger().warn(
                        f"IMU compensation unavailable ({imu_est.reason}); skipping frame for safety."
                    )
                    self.consecutive_lost_frames += 1
                    if self.consecutive_lost_frames > 10:
                        self._trigger_estop(
                            f"IMU compensation unavailable for >10 ticks ({imu_est.reason})"
                        )
                    self._record_csv(now, self.frame_index, 0.0, 0.0, 0.0, 0.0, 0.0, False)
                    return
                src_for_ipm = frame
                if self.imu_compensator.dist_coeffs is not None and self.imu_compensator.K is not None:
                    src_for_ipm = cv2.undistort(
                        frame, self.imu_compensator.K, self.imu_compensator.dist_coeffs
                    )
                H_eff = self.imu_compensator.get_effective_ipm_homography(self.ipm.H, imu_est)
                bev = cv2.warpPerspective(
                    src_for_ipm,
                    H_eff,
                    (self.canvas_w, self.canvas_h),
                    flags=cv2.INTER_LINEAR,
                    borderMode=cv2.BORDER_CONSTANT,
                )
            else:
                bev = self.ipm.transform(frame)
            bev_gray = cv2.cvtColor(bev, cv2.COLOR_BGR2GRAY) if bev.ndim == 3 else bev

            # 5. Threshold estimation / update
            if self.thresh_cfg is None or (self.frame_index % self.auto_thresh_period == 0):
                self.thresh_cfg = calibrate_thresholds(bev_gray)

            # 6. Lane detection on BEV
            lane_res = detect_lanes(
                bev_gray,
                self.thresh_cfg,
                self.lane_width_m,
                self.mpp_x,
                self.mpp_y,
                min_confidence=self.min_confidence,
            )

            is_valid = lane_res["valid"]
            confidence = lane_res["confidence"]
            lateral_offset = lane_res["lateral_offset_m"]
            heading_error = lane_res["heading_error_rad"]

            # Safety: Lost lane check (>10 consecutive frames)
            if not is_valid:
                self.consecutive_lost_frames += 1
                if self.consecutive_lost_frames > 10:
                    self._trigger_estop(
                        f"Lane lost for {self.consecutive_lost_frames} consecutive frames (>10)"
                    )
                    return
                # Do not publish steering on lost frame (allows Pico watchdog / safety)
                # But record to CSV
                self._record_csv(now, self.frame_index, lateral_offset, heading_error, 0.0, 0.0, confidence, False)
                return

            # Lane is valid -> reset lost frame counter & re-arm estop
            self.consecutive_lost_frames = 0
            self.estop_triggered = False

            # Smooth centerline coefficients across frames to eliminate visual jerk
            raw_coeffs = lane_res["centerline_coeffs"]
            if raw_coeffs is not None:
                if self.smooth_center_coeffs is None:
                    self.smooth_center_coeffs = raw_coeffs
                else:
                    self.smooth_center_coeffs = tuple(
                        0.6 * n + 0.4 * p for n, p in zip(raw_coeffs, self.smooth_center_coeffs)
                    )
                a_s, b_s, c_s = self.smooth_center_coeffs
                y_pts = np.linspace(0, self.canvas_h - 1, 20)
                x_pts = a_s * y_pts**2 + b_s * y_pts + c_s
                centerline_px = [(int(round(x)), int(round(y))) for x, y in zip(x_pts, y_pts)]
            else:
                centerline_px = lane_res["centerline_points_px"]

            # 7. Convert centerline pixel points to vehicle frame (meters) ordered near -> far
            # centerline_px was evaluated with y from 0 (far) to H-1 (near).
            # Reverse to order near -> far
            pts_near_to_far = list(reversed(centerline_px))
            centerline_veh = [
                _pixel_to_vehicle_full(col, row, self.canvas_w, self.canvas_h, self.mpp_x, self.mpp_y)
                for col, row in pts_near_to_far
            ]

            # 8. Compute Pure Pursuit steering
            dt = 0.04
            if self.last_steering_time is not None:
                dt_meas = now - self.last_steering_time
                if dt_meas > 0.0:
                    dt = dt_meas
            self.last_steering_time = now

            pp_res = compute_steering_command(
                centerline_veh,
                self.speed_mps,
                self.prev_steering_error,
                dt,
                wheelbase=self.wheelbase,
                delta_max_rad=self.delta_max_rad,
                k=self.lookahead_k,
                ld_min=self.ld_min,
                ld_max=self.ld_max,
                max_rate=self.max_rate,
                filter_alpha=self.filter_alpha,
            )

            steering_error = pp_res["steering_error"]
            alpha_rad = pp_res["alpha_rad"]
            self.prev_steering_error = steering_error

            # Apply steering sign to match physical servo linkage orientation
            steer_command = float(steering_error * self.steering_sign)

            # 9. Publish normalized steering error to /pico/steering_error
            steer_msg = Float32()
            steer_msg.data = steer_command
            self.pub_steering_error.publish(steer_msg)

            # 10. Publish debug topics
            off_msg = Float32()
            off_msg.data = float(lateral_offset)
            self.pub_offset.publish(off_msg)

            alpha_msg = Float32()
            alpha_msg.data = float(alpha_rad)
            self.pub_alpha.publish(alpha_msg)

            conf_msg = Float32()
            conf_msg.data = float(confidence)
            self.pub_confidence.publish(conf_msg)

            head_msg = Float32()
            head_msg.data = float(heading_error)
            self.pub_heading_error.publish(head_msg)

            # 11. Optional debug image
            if self.publish_debug and self.pub_debug_image:
                self._publish_debug_bev(bev, lane_res, pp_res)

            # 12. Log to CSV
            self._record_csv(
                now, self.frame_index, lateral_offset, heading_error,
                alpha_rad, steer_command, confidence, True
            )

        except (KeyboardInterrupt, ExternalShutdownException):
            raise
        except Exception as e:
            if rclpy.ok():
                self._trigger_estop(f"Unhandled exception in perception loop: {e}")
                raise e

    def _publish_debug_bev(self, bev_img, lane_res, pp_res):
        """Publish debug BEV image with overlay."""
        try:
            debug = bev_img.copy() if bev_img.ndim == 3 else cv2.cvtColor(bev_img, cv2.COLOR_GRAY2BGR)
            pts = lane_res["centerline_points_px"]
            for i in range(len(pts) - 1):
                cv2.line(debug, pts[i], pts[i + 1], (0, 255, 0), 2)
            lp = pp_res.get("lookahead_point")
            if lp is not None:
                # Convert back to pixel
                # x_veh = (h - 1 - row) * mpp_y -> row = (h - 1) - x_veh / mpp_y
                # y_veh = -centred_col * mpp_x -> centred_col = -y_veh / mpp_x -> col = centred_col + (w-1)/2
                row = int(round((self.canvas_h - 1) - lp[0] / self.mpp_y))
                col = int(round(-lp[1] / self.mpp_x + (self.canvas_w - 1) / 2.0))
                if 0 <= col < self.canvas_w and 0 <= row < self.canvas_h:
                    cv2.circle(debug, (col, row), 6, (0, 0, 255), -1)

            img_msg = Image()
            img_msg.header.stamp = self.get_clock().now().to_msg()
            img_msg.header.frame_id = "camera_optical_frame"
            img_msg.height = debug.shape[0]
            img_msg.width = debug.shape[1]
            img_msg.encoding = "bgr8"
            img_msg.is_bigendian = 0
            img_msg.step = debug.shape[1] * 3
            img_msg.data = debug.tobytes()
            self.pub_debug_image.publish(img_msg)
        except Exception:
            pass

    def _record_csv(self, ts, f_idx, offset, heading, alpha, steer, conf, valid):
        if self.csv_writer:
            try:
                self.csv_writer.writerow([
                    f"{ts:.4f}", f_idx, f"{offset:.4f}", f"{heading:.4f}",
                    f"{alpha:.4f}", f"{steer:.4f}", f"{conf:.4f}", int(valid)
                ])
                if f_idx % 20 == 0 and self.csv_file:
                    self.csv_file.flush()
            except Exception:
                pass

    def destroy_node(self):
        """Cleanly close camera, timers and CSV on shutdown."""
        if self.timer is not None:
            self.timer.cancel()
            self.timer = None
        if self.cap and self.cap.isOpened():
            self.cap.release()
        if getattr(self, "stabilizer", None) is not None:
            self.stabilizer.clean()
            self.stabilizer = None
        if getattr(self, "imu_compensator", None) is not None:
            self.imu_compensator.reset()
        if self.csv_file and not self.csv_file.closed:
            try:
                self.csv_file.flush()
                self.csv_file.close()
            except Exception:
                pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    exit_code = 0
    try:
        node = BEVLaneNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception as e:
        exit_code = 1
        if rclpy.ok():
            try:
                if node is not None:
                    node.get_logger().error(f"Fatal exception: {e}")
                else:
                    print(f"[bev_lane_node] Fatal startup error: {e}", file=sys.stderr)
            except Exception:
                pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    if exit_code != 0:
        raise SystemExit(exit_code)


if __name__ == "__main__":
    main()
