#!/usr/bin/env python3
"""
lane_node.py - ROS 2 Jazzy Perception Node for Autonomous Camera Lane Following.
Wraps OpenCV classical lane detection (Kandarp-C/Lane_follow_kan) to compute
normalized steering errors and publish them to the Pico 2 W onboard 50Hz PID controller.

Safety Rules:
- The perception node NEVER enables motors.
- If lane is lost for > lost_timeout (default 0.4s), triggers emergency stop.
- Automatically disables Pico IMU heading hold (sets imu_mode=off) 2s after startup.
"""

import sys
import time
import json
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, Bool, String
from sensor_msgs.msg import Image

# Ensure perception directory is in sys.path to import lane_detection
SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

from frame_stabilizer import FrameStabilizer, StabilizationError, validate_bgr_frame
from lane_detection import process_frame


class LaneNode(Node):
    """ROS 2 Node that captures camera frames and publishes steering errors."""

    def __init__(self):
        super().__init__("lane_node")

        # Declare Core Parameters
        self.declare_parameter("camera_index", 0)
        self.declare_parameter("width", 640)
        self.declare_parameter("height", 480)
        self.declare_parameter("rate_hz", 20.0)
        self.declare_parameter("error_sign", 1.0)
        self.declare_parameter("lost_timeout", 0.4)
        self.declare_parameter("estop_on_lost", True)
        self.declare_parameter("set_imu_off", True)
        self.declare_parameter("publish_debug", False)
        self.declare_parameter("stabilization_enabled", False)
        self.declare_parameter("stabilization_mode", "kalman")
        self.declare_parameter("stabilization_process_noise", 0.004)
        self.declare_parameter("stabilization_measurement_noise", 0.25)

        # Declare 7 Vision Algorithm Parameters
        self.declare_parameter("canny_low", 50)
        self.declare_parameter("canny_high", 150)
        self.declare_parameter("hough_threshold", 25)
        self.declare_parameter("min_line_length", 25)
        self.declare_parameter("max_line_gap", 60)
        self.declare_parameter("roi_top", 0.55)
        self.declare_parameter("lookahead", 0.75)

        # Fetch Parameter Values
        self.camera_index = self.get_parameter("camera_index").get_parameter_value().integer_value
        self.width = self.get_parameter("width").get_parameter_value().integer_value
        self.height = self.get_parameter("height").get_parameter_value().integer_value
        self.rate_hz = self.get_parameter("rate_hz").get_parameter_value().double_value
        self.error_sign = self.get_parameter("error_sign").get_parameter_value().double_value
        self.lost_timeout = self.get_parameter("lost_timeout").get_parameter_value().double_value
        self.estop_on_lost = self.get_parameter("estop_on_lost").get_parameter_value().bool_value
        self.set_imu_off = self.get_parameter("set_imu_off").get_parameter_value().bool_value
        self.publish_debug = self.get_parameter("publish_debug").get_parameter_value().bool_value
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

        self.vision_args = SimpleNamespace(
            canny_low=self.get_parameter("canny_low").get_parameter_value().integer_value,
            canny_high=self.get_parameter("canny_high").get_parameter_value().integer_value,
            hough_threshold=self.get_parameter("hough_threshold").get_parameter_value().integer_value,
            min_line_length=self.get_parameter("min_line_length").get_parameter_value().integer_value,
            max_line_gap=self.get_parameter("max_line_gap").get_parameter_value().integer_value,
            roi_top=self.get_parameter("roi_top").get_parameter_value().double_value,
            lookahead=self.get_parameter("lookahead").get_parameter_value().double_value,
        )

        # ROS 2 Publishers
        self.pub_steering_error = self.create_publisher(Float32, "/pico/steering_error", 10)
        self.pub_estop = self.create_publisher(Bool, "/pico/estop", 10)
        self.pub_pid_config = self.create_publisher(String, "/pico/pid/config", 10)

        self.pub_debug_image = None
        if self.publish_debug:
            self.pub_debug_image = self.create_publisher(Image, "/lane/debug_image", 2)

        # Tracking State
        self.smoothed_error = None
        self.last_valid_time = time.time()
        self.estop_triggered = False
        self.stabilizer = None

        # Initialize optional frame stabilizer (pass-through when disabled)
        try:
            self.stabilizer = FrameStabilizer(
                enabled=self.stabilization_enabled,
                mode=self.stabilization_mode,
                process_noise=self.stabilization_process_noise,
                measurement_noise=self.stabilization_measurement_noise,
            )
        except Exception as e:
            self.get_logger().error(f"Failed to initialize frame stabilizer: {e}")
            raise

        # Open Camera via V4L2 with minimal buffering
        self.get_logger().info(f"Opening camera index {self.camera_index} (/dev/video{self.camera_index}) via V4L2...")
        self.cap = cv2.VideoCapture(self.camera_index, cv2.CAP_V4L2)
        if not self.cap.isOpened():
            self.get_logger().error(
                f"Failed to open camera index {self.camera_index} (/dev/video{self.camera_index})! "
                "Verify connection and user permissions (e.g. sudo chmod 666 /dev/video*)."
            )
        else:
            self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
            self.get_logger().info(f"Camera opened successfully ({self.width}x{self.height} @ {self.rate_hz} Hz).")

        # Timer: 2.0s one-shot to set imu_mode=off on Pico
        if self.set_imu_off:
            self.imu_timer = self.create_timer(2.0, self._imu_off_callback)
        else:
            self.imu_timer = None

        # Main Perception Loop Timer
        timer_period = 1.0 / max(1.0, self.rate_hz)
        self.timer = self.create_timer(timer_period, self._timer_callback)

    def _imu_off_callback(self):
        """Publish imu_mode=off to Pico to disable heading lock for lane tracking."""
        if self.imu_timer:
            self.imu_timer.cancel()
            self.imu_timer = None

        cfg_msg = String()
        cfg_msg.data = json.dumps({"cmd": "pid_config", "imu_mode": "off"})
        self.pub_pid_config.publish(cfg_msg)
        self.get_logger().info('Published {"cmd": "pid_config", "imu_mode": "off"} to /pico/pid/config')

    def _timer_callback(self):
        """Process one camera frame and publish steering error or emergency stop."""
        if not self.cap or not self.cap.isOpened():
            self._handle_invalid_lane()
            return

        ret, frame = self.cap.read()
        if not ret or frame is None:
            self.get_logger().warn("Failed to grab camera frame.", throttle_duration_sec=2.0)
            self._handle_invalid_lane()
            return

        # Validate frame format before resize & stabilization
        try:
            validate_bgr_frame(frame)
            if frame.shape[1] != self.width or frame.shape[0] != self.height:
                frame = cv2.resize(frame, (self.width, self.height))
            frame = self.stabilizer.stabilize(frame)
        except (StabilizationError, ValueError) as e:
            self.get_logger().error(f"Frame validation/stabilization failed: {e}")
            self.smoothed_error = None
            self._handle_invalid_lane()
            return

        # Refresh vision parameters
        self.vision_args.canny_low = self.get_parameter("canny_low").get_parameter_value().integer_value
        self.vision_args.canny_high = self.get_parameter("canny_high").get_parameter_value().integer_value
        self.vision_args.hough_threshold = self.get_parameter("hough_threshold").get_parameter_value().integer_value
        self.vision_args.min_line_length = self.get_parameter("min_line_length").get_parameter_value().integer_value
        self.vision_args.max_line_gap = self.get_parameter("max_line_gap").get_parameter_value().integer_value
        self.vision_args.roi_top = self.get_parameter("roi_top").get_parameter_value().double_value
        self.vision_args.lookahead = self.get_parameter("lookahead").get_parameter_value().double_value

        # Execute lane detection pipeline
        annotated_frame, roi_edges, self.smoothed_error, valid_error = process_frame(
            frame, self.vision_args, self.smoothed_error
        )

        now = time.time()
        if valid_error is not None:
            # Valid lane found -> reset lost tracking timer & re-arm estop
            self.last_valid_time = now
            self.estop_triggered = False

            # Normalize error: valid_error / (width / 2.0) * error_sign, clamped to [-1.0, +1.0]
            half_width = self.width / 2.0
            norm_error = (valid_error / half_width) * self.error_sign
            clamped_error = max(-1.0, min(1.0, float(norm_error)))

            err_msg = Float32()
            err_msg.data = clamped_error
            self.pub_steering_error.publish(err_msg)
        else:
            self._handle_invalid_lane()

        # Publish debug image if enabled (pure numpy to sensor_msgs/Image, no cv_bridge)
        if self.publish_debug and self.pub_debug_image:
            img_msg = Image()
            img_msg.header.stamp = self.get_clock().now().to_msg()
            img_msg.header.frame_id = "camera_optical_frame"
            img_msg.height = annotated_frame.shape[0]
            img_msg.width = annotated_frame.shape[1]
            img_msg.encoding = "bgr8"
            img_msg.is_bigendian = 0
            img_msg.step = annotated_frame.shape[1] * 3
            img_msg.data = annotated_frame.tobytes()
            self.pub_debug_image.publish(img_msg)

    def _handle_invalid_lane(self):
        """Handle lost or invalid lane detection: do not publish error, trigger estop on timeout."""
        now = time.time()
        elapsed = now - self.last_valid_time

        # Publish nothing to /pico/steering_error (Pico watchdog will stop motors after 1.5s)
        # If lane is lost longer than lost_timeout, publish emergency stop once
        if self.estop_on_lost and not self.estop_triggered:
            if elapsed > self.lost_timeout:
                self.estop_triggered = True
                estop_msg = Bool()
                estop_msg.data = True
                self.pub_estop.publish(estop_msg)
                self.get_logger().warn(
                    f"Lane lost for {elapsed:.2f}s > {self.lost_timeout:.2f}s! "
                    "Published emergency stop to /pico/estop."
                )

    def destroy_node(self):
        """Release camera hardware resource and stabilizer on shutdown."""
        if self.cap and self.cap.isOpened():
            self.get_logger().info("Releasing camera device...")
            self.cap.release()
        if getattr(self, "stabilizer", None) is not None:
            self.stabilizer.clean()
            self.stabilizer = None
        super().destroy_node()


from rclpy.executors import ExternalShutdownException

def main(args=None):
    rclpy.init(args=args)
    node = None
    exit_code = 0
    try:
        node = LaneNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception as e:
        exit_code = 1
        print(f"[lane_node] Fatal error: {e}", file=sys.stderr)
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    if exit_code != 0:
        raise SystemExit(exit_code)


if __name__ == "__main__":
    main()
