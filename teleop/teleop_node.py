#!/usr/bin/env python3
"""
teleop_node.py - ROS 2 Jazzy Teleoperation Node for RadioMaster Pocket over UDP.

Listens for UDP packets from radio_sender.py, executes a safety state machine,
and publishes commands to /cmd_vel, /pico/estop, and /pico/pid/config.
"""

import json
import os
import socket
import sys
import time

# Verify ROS 2 environment
try:
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import Twist
    from std_msgs.msg import Bool, String
except ImportError as err:
    sys.exit(
        f"Error: ROS 2 Jazzy environment not sourced or missing dependencies ({err}).\n"
        "Run:\n"
        "  source /opt/ros/jazzy/setup.bash\n"
        "Then run this script again."
    )

import yaml

# Import pure logic engine
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)
from teleop_logic import TeleopLogic


class TeleopNode(Node):
    def __init__(self):
        super().__init__("teleop_node")

        # Parameters
        self.declare_parameter("port", 5005)
        self.declare_parameter("map_file", os.path.join(SCRIPT_DIR, "teleop_map.yaml"))
        self.declare_parameter("max_linear_low", 0.25)
        self.declare_parameter("max_linear_med", 0.50)
        self.declare_parameter("max_linear_high", 1.00)
        self.declare_parameter("packet_timeout", 0.3)
        self.declare_parameter("auto_speed", 25.0)
        self.declare_parameter("publish_rate", 30.0)

        self.port = self.get_parameter("port").get_parameter_value().integer_value
        self.map_file = self.get_parameter("map_file").get_parameter_value().string_value
        self.max_linear_low = self.get_parameter("max_linear_low").get_parameter_value().double_value
        self.max_linear_med = self.get_parameter("max_linear_med").get_parameter_value().double_value
        self.max_linear_high = self.get_parameter("max_linear_high").get_parameter_value().double_value
        self.packet_timeout = self.get_parameter("packet_timeout").get_parameter_value().double_value
        self.auto_speed = self.get_parameter("auto_speed").get_parameter_value().double_value
        self.publish_rate = self.get_parameter("publish_rate").get_parameter_value().double_value

        # Load mapping configuration
        config = self._load_config(self.map_file)

        # Initialize logic engine
        logic_params = {
            "packet_timeout": self.packet_timeout,
            "max_linear_low": self.max_linear_low,
            "max_linear_med": self.max_linear_med,
            "max_linear_high": self.max_linear_high,
            "auto_speed": self.auto_speed,
        }
        self.logic = TeleopLogic(config, logic_params)

        # ROS 2 Publishers
        self.pub_cmd_vel = self.create_publisher(Twist, "/cmd_vel", 10)
        self.pub_estop = self.create_publisher(Bool, "/pico/estop", 10)
        self.pub_pid_config = self.create_publisher(String, "/pico/pid/config", 10)

        # UDP Socket (Non-blocking)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind(("0.0.0.0", self.port))
        self.sock.setblocking(False)

        # State tracking for rate-limited / repeated outputs
        self.last_estop_pub_time = 0.0
        self.estop_repeat_interval = 0.10  # 10 Hz repeat for E-Stop

        # Timer loop for processing UDP and publishing commands
        timer_period = 1.0 / max(1.0, min(100.0, self.publish_rate))
        self.timer = self.create_timer(timer_period, self._control_loop)

        self.get_logger().info(
            f"TeleopNode online on UDP port {self.port} @ {self.publish_rate:.0f} Hz\n"
            f"  Safety Settings: Starts DISARMED, packet timeout {self.packet_timeout}s\n"
            f"  Speed Ceilings : Low={self.max_linear_low*100:.0f}%, Med={self.max_linear_med*100:.0f}%, High={self.max_linear_high*100:.0f}%\n"
            f"  Auto Speed     : {self.auto_speed:.0f}%\n"
            f"  Mapping Config : {self.map_file}"
        )

    def _load_config(self, filepath: str) -> dict:
        if os.path.exists(filepath):
            try:
                with open(filepath, "r") as f:
                    data = yaml.safe_load(f)
                    if isinstance(data, dict):
                        self.get_logger().info(f"Loaded teleop mapping from: {filepath}")
                        return data
            except Exception as e:
                self.get_logger().warn(f"Failed to parse YAML config '{filepath}': {e}. Using defaults.")
        else:
            self.get_logger().warn(f"Config file '{filepath}' not found. Using defaults.")
        return {}

    def _publish_zero_cmd_vel(self):
        """Immediately transmit zero velocity to halt motors."""
        twist = Twist()
        twist.linear.x = 0.0
        twist.angular.z = 0.0
        self.pub_cmd_vel.publish(twist)

    def _publish_estop(self):
        """Transmit hardware E-Stop signal to Pico."""
        msg = Bool()
        msg.data = True
        self.pub_estop.publish(msg)

    def _publish_pid_config(self, cfg_dict: dict):
        """Publish JSON configuration string to /pico/pid/config."""
        msg = String()
        msg.data = json.dumps(cfg_dict)
        self.pub_pid_config.publish(msg)

    def _control_loop(self):
        now = time.time()

        # 1. Drain non-blocking UDP socket buffer to retrieve the latest datagram
        latest_packet = None
        while True:
            try:
                data, _ = self.sock.recvfrom(4096)
                try:
                    parsed = json.loads(data.decode("utf-8"))
                    if isinstance(parsed, dict) and "axes" in parsed and "buttons" in parsed:
                        latest_packet = parsed
                except Exception:
                    # Ignore malformed packets without crashing
                    pass
            except (BlockingIOError, InterruptedError):
                break
            except Exception as err:
                self.get_logger().warn(f"Socket read error: {err}")
                break

        # 2. Process latest packet if one arrived
        packet_res = None
        if latest_packet is not None:
            seq = int(latest_packet.get("seq", 0))
            axes = latest_packet.get("axes", [])
            buttons = latest_packet.get("buttons", [])
            packet_res = self.logic.process_packet(seq, axes, buttons, current_time=now)

            if packet_res.get("valid"):
                # Handle state change logging
                if packet_res.get("state_changed"):
                    if packet_res.get("recovered_from_timeout"):
                        self.get_logger().info("UDP telemetry stream recovered from timeout.")

                    old_armed = packet_res.get("old_armed")
                    new_armed = packet_res.get("armed")
                    if old_armed != new_armed:
                        self.get_logger().info(f"ARM STATE: {'ARMED' if new_armed else 'DISARMED'}")

                    old_mode = packet_res.get("old_mode")
                    new_mode = packet_res.get("mode")
                    if old_mode != new_mode:
                        self.get_logger().info(f"DRIVE MODE: {new_mode}")

                    old_spd = packet_res.get("old_speed_mode")
                    new_spd = packet_res.get("speed_mode")
                    if old_spd != new_spd:
                        pct = packet_res.get("speed_ceiling", 0.0) * 100.0
                        self.get_logger().info(f"SPEED LIMIT: {new_spd} ({pct:.0f}%)")

                # Handle PID stop on leaving AUTO
                if packet_res.get("publish_pid_stop"):
                    self.get_logger().info("Exiting AUTO mode: disabling onboard PID and zeroing /cmd_vel.")
                    self._publish_pid_config({"cmd": "pid_config", "motor_enable": 0})
                    self._publish_zero_cmd_vel()

                # Handle PID start on entering AUTO
                if packet_res.get("publish_pid_start"):
                    self.get_logger().info(f"Entering AUTO mode: configuring onboard PID (speed={self.auto_speed:.0f}%).")
                    self._publish_pid_config({
                        "cmd": "pid_config",
                        "imu_mode": "off",
                        "motor_enable": 1,
                        "speed": self.auto_speed
                    })

                # Handle E-Stop publication (e.g. switch held or button pressed)
                if packet_res.get("publish_estop"):
                    if now - self.last_estop_pub_time >= self.estop_repeat_interval:
                        self._publish_estop()
                        self._publish_zero_cmd_vel()
                        self.last_estop_pub_time = now

                # Handle Manual driving /cmd_vel
                if packet_res.get("publish_cmd_vel"):
                    twist = Twist()
                    twist.linear.x = float(packet_res.get("throttle", 0.0))
                    twist.angular.z = float(packet_res.get("steer", 0.0))
                    self.pub_cmd_vel.publish(twist)

        # 3. Check for timeout / failsafe
        timeout_res = self.logic.check_timeout(current_time=now)
        if timeout_res.get("timed_out"):
            if timeout_res.get("newly_timed_out"):
                self.get_logger().warn(
                    f"UDP packet timeout ({timeout_res.get('elapsed', 0.0):.2f}s > {self.packet_timeout}s)! Disarming and halting vehicle."
                )
                self._publish_zero_cmd_vel()
                self._publish_estop()
                self.last_estop_pub_time = now
            elif timeout_res.get("was_armed") is False:
                # Keep publishing zero cmd_vel and periodic E-Stop while timed out
                if now - self.last_estop_pub_time >= self.estop_repeat_interval:
                    self._publish_zero_cmd_vel()
                    self._publish_estop()
                    self.last_estop_pub_time = now

    def destroy_node(self):
        try:
            self._publish_zero_cmd_vel()
            self._publish_estop()
            self.sock.close()
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = TeleopNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
