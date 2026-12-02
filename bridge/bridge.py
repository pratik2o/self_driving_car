#!/usr/bin/env python3
"""
bridge.py - ROS 2 Jazzy Node bridging Raspberry Pi and Pico over USB Serial.
Supports SparkFun ICM-20948 9-DOF IMU (accelerometer, gyroscope, magnetometer).

ROS 2 Topics:
  Subscribes:
    - /cmd_vel              (geometry_msgs/msg/Twist)         : Ackermann movement (linear.x speed, angular.z steering)
    - /pico/servo           (std_msgs/msg/Int32)              : Direct steering servo angle command (degrees)
    - /pico/steering_error  (std_msgs/msg/Float32)            : Normalized lane tracking error (-1.0 to +1.0) for 50 Hz PID
    - /pico/estop           (std_msgs/msg/Bool)               : Emergency stop (cuts motors, centers servo, resets PID)
    - /pico/pid/enable      (std_msgs/msg/Bool)               : Enable or disable continuous PID steering loop
    - /pico/pid/config      (std_msgs/msg/String)             : Configure PID parameters (JSON or key=value string)
    - /pico/led             (std_msgs/msg/Bool)               : Turn onboard LED on/off
    - /pico/raw_cmd         (std_msgs/msg/String)             : Send raw command/JSON string to Pico

  Publishes:
    - /imu/data_raw         (sensor_msgs/msg/Imu)             : ICM-20948 Accel (m/s^2) & Gyro (rad/s)
    - /imu/mangle ag              (sensor_msgs/msg/MagneticField)   : AK09916 3-axis Magnetometer (Tesla)
    - /pico/servo_    (std_msgs/msg/Int32)              : Current confirmed servo position (degrees)
    - /pico/pid/output      (std_msgs/msg/Float32)            : Real-time PID steering output correction (delta deg)
    - /pico/telemetry       (std_msgs/msg/String)             : Full JSON telemetry packets
    - /pico/status          (std_msgs/msg/String)             : Raw incoming serial messages
"""

import sys
import glob
import time
import json
import threading

# Verify ROS 2 environment
try:
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import Twist
    from std_msgs.msg import String, Bool, Int32, Float32
    from sensor_msgs.msg import Imu, MagneticField
except ImportError as e:
    sys.exit(
        f"Error: ROS 2 Jazzy environment not sourced or missing dependencies ({e}).\n"
        "Run:\n"
        "  source /opt/ros/jazzy/setup.bash\n"
        "Then run this script again."
    )

try:
    import serial
except ImportError:
    sys.exit("Error: 'pyserial' is not installed. Run: sudo apt-get install python3-serial")


def auto_detect_port():
    """Detect Raspberry Pi Pico serial port (/dev/ttyACM* or /dev/ttyUSB*)."""
    ports = glob.glob("/dev/ttyACM*") + glob.glob("/dev/ttyUSB*")
    return ports[0] if ports else None


class PicoRos2Bridge(Node):
    """ROS 2 Jazzy node that interfaces with Raspberry Pi Pico via USB serial."""

    def __init__(self):
        super().__init__("pico_bridge_node")

        # Parameters
        self.declare_parameter("port", "")
        self.declare_parameter("baudrate", 115200)
        self.declare_parameter("imu_frame_id", "imu_link")

        param_port = self.get_parameter("port").get_parameter_value().string_value
        self.port = param_port if param_port else auto_detect_port()
        self.baudrate = self.get_parameter("baudrate").get_parameter_value().integer_value
        self.imu_frame_id = self.get_parameter("imu_frame_id").get_parameter_value().string_value

        self.get_logger().info(f"Target Pico Port: {self.port} at {self.baudrate} baud (IMU Frame: {self.imu_frame_id})")

        self.ser = None
        self.serial_lock = threading.Lock()
        self.is_running = True

        # ROS 2 Publishers (IMU Sensor + Status + Steering Feedback)
        self.pub_imu = self.create_publisher(Imu, "/imu/data_raw", 20)
        self.pub_mag = self.create_publisher(MagneticField, "/imu/mag", 20)
        self.pub_servo_angle = self.create_publisher(Int32, "/pico/servo_angle", 10)
        self.pub_pid_output = self.create_publisher(Float32, "/pico/pid/output", 10)
        self.pub_telemetry = self.create_publisher(String, "/pico/telemetry", 10)
        self.pub_status = self.create_publisher(String, "/pico/status", 10)

        # ROS 2 Subscribers (Vehicle Steering & Motor Control)
        self.sub_cmd_vel = self.create_subscription(
            Twist, "/cmd_vel", self.cmd_vel_callback, 10
        )
        self.sub_servo = self.create_subscription(
            Int32, "/pico/servo", self.servo_callback, 10
        )
        self.sub_steering_error = self.create_subscription(
            Float32, "/pico/steering_error", self.steering_error_callback, 10
        )
        self.sub_estop = self.create_subscription(
            Bool, "/pico/estop", self.estop_callback, 10
        )
        self.sub_pid_enable = self.create_subscription(
            Bool, "/pico/pid/enable", self.pid_enable_callback, 10
        )
        self.sub_pid_config = self.create_subscription(
            String, "/pico/pid/config", self.pid_config_callback, 10
        )
        self.sub_led = self.create_subscription(
            Bool, "/pico/led", self.led_callback, 10
        )
        self.sub_raw = self.create_subscription(
            String, "/pico/raw_cmd", self.raw_cmd_callback, 10
        )

        # Connect to Pico
        self.connect_serial()

        # Serial reader thread
        self.reader_thread = threading.Thread(target=self._serial_reader_loop, daemon=True)
        self.reader_thread.start()

        # Heartbeat timer (ping every 5 seconds)
        self.heartbeat_timer = self.create_timer(5.0, self.heartbeat_callback)

    def connect_serial(self):
        """Establish serial communication with Pico."""
        if not self.port:
            self.get_logger().error(
                "No Pico found! Connect Pico with USB cable (/dev/ttyACM0 or /dev/ttyUSB0)."
            )
            return False

        try:
            self.ser = serial.Serial(self.port, baudrate=self.baudrate, timeout=1.0)
            time.sleep(0.1)
            self.ser.reset_input_buffer()
            self.get_logger().info(f"Successfully opened serial port: {self.port}")
            return True
        except (PermissionError, serial.SerialException) as e:
            if "Permission denied" in str(e) or isinstance(e, PermissionError):
                self.get_logger().error(
                    f"Permission denied accessing {self.port}.\n"
                    "Grant permission by running:\n"
                    "  sudo usermod -a -G dialout $USER\n"
                    f"  sudo chmod 666 {self.port}"
                )
            else:
                self.get_logger().error(f"Failed to open port {self.port}: {e}")
            return False
        except Exception as e:
            self.get_logger().error(f"Unexpected error opening port {self.port}: {e}")
            return False

    def send_line(self, line):
        """Send a string line to Pico over serial (thread-safe)."""
        if not self.ser or not self.ser.is_open:
            return False

        if not line.endswith("\n"):
            line += "\n"

        with self.serial_lock:
            try:
                self.ser.write(line.encode("utf-8"))
                self.ser.flush()
                return True
            except Exception as e:
                self.get_logger().error(f"Error sending to serial: {e}")
                return False

    # ---------------- ROS 2 Callbacks ----------------

    def cmd_vel_callback(self, msg: Twist):
        """Forward /cmd_vel velocity commands to Pico."""
        cmd_dict = {
            "cmd": "cmd_vel",
            "linear": round(msg.linear.x, 3),
            "angular": round(msg.angular.z, 3),
        }
        self.send_line(json.dumps(cmd_dict))

    def servo_callback(self, msg: Int32):
        """Forward /pico/servo steering angle commands (degrees) to Pico."""
        self.send_line(json.dumps({"cmd": "servo", "angle": int(msg.data)}))

    def steering_error_callback(self, msg: Float32):
        """Forward /pico/steering_error normalized lane tracking error to Pico 50Hz PID loop."""
        self.send_line(json.dumps({"cmd": "pid_error", "error": round(float(msg.data), 4)}))

    def estop_callback(self, msg: Bool):
        """Execute emergency stop on Pico (cuts motors, centers servo, resets PID)."""
        if msg.data:
            self.send_line(json.dumps({"cmd": "estop"}))

    def pid_enable_callback(self, msg: Bool):
        """Enable or disable autonomous PID steering loop on Pico."""
        self.send_line(json.dumps({"cmd": "pid_enable", "enable": bool(msg.data)}))

    def pid_config_callback(self, msg: String):
        """Configure PID parameters or servo calibration on Pico."""
        raw = msg.data.strip()
        try:
            cfg = json.loads(raw)
            if isinstance(cfg, dict):
                if "cmd" not in cfg:
                    cfg["cmd"] = "pid_config"
                self.send_line(json.dumps(cfg))
                return
        except Exception:
            pass

        try:
            if not raw:
                raise ValueError("Empty configuration string")
            cfg = {"cmd": "pid_config"}
            for pair in raw.split(","):
                pair = pair.strip()
                if not pair:
                    continue
                if "=" not in pair:
                    raise ValueError(f"Missing '=' in pair: '{pair}'")
                k, v = pair.split("=", 1)
                k = k.strip()
                v = v.strip().strip("'\"")
                if not k:
                    raise ValueError(f"Empty key in pair: '{pair}'")
                v_lower = v.lower()
                if v_lower == "true":
                    val = True
                elif v_lower == "false":
                    val = False
                else:
                    try:
                        val = int(v)
                    except ValueError:
                        try:
                            val = float(v)
                        except ValueError:
                            val = v
                cfg[k] = val
            if len(cfg) <= 1:
                raise ValueError(f"No key=value pairs found in '{raw}'")
            self.send_line(json.dumps(cfg))
        except Exception as e:
            self.get_logger().warn(f"Failed to parse PID configuration '{raw}': {e}")

    def led_callback(self, msg: Bool):
        """Forward /pico/led commands to Pico."""
        cmd_dict = {
            "cmd": "led",
            "state": msg.data
        }
        self.send_line(json.dumps(cmd_dict))

    def raw_cmd_callback(self, msg: String):
        """Send raw command string to Pico."""
        self.send_line(msg.data)

    def heartbeat_callback(self):
        """Periodic ping to verify connection."""
        if self.ser and self.ser.is_open:
            self.send_line(json.dumps({"cmd": "ping"}))
        else:
            self.port = auto_detect_port()
            if self.port:
                self.connect_serial()

    # ---------------- Serial Reader Loop ----------------

    def _serial_reader_loop(self):
        """Background thread reading lines from Pico and publishing to ROS 2."""
        while self.is_running:
            if not self.ser or not self.ser.is_open:
                time.sleep(1.0)
                continue

            try:
                line = self.ser.readline().decode("utf-8", errors="replace").strip()
                if not line:
                    continue

                # Publish raw string to /pico/status
                status_msg = String()
                status_msg.data = line
                self.pub_status.publish(status_msg)

                # Parse JSON messages
                if line.startswith("{"):
                    try:
                        data = json.loads(line)
                        msg_type = data.get("type")

                        # 1. IMU Packet
                        if msg_type == "imu":
                            now_stamp = self.get_clock().now().to_msg()

                            # Publish /imu/data_raw
                            imu_msg = Imu()
                            imu_msg.header.stamp = now_stamp
                            imu_msg.header.frame_id = self.imu_frame_id

                            # Accelerometer (m/s^2)
                            imu_msg.linear_acceleration.x = float(data.get("ax", 0.0))
                            imu_msg.linear_acceleration.y = float(data.get("ay", 0.0))
                            imu_msg.linear_acceleration.z = float(data.get("az", 0.0))

                            # Gyroscope (rad/s)
                            imu_msg.angular_velocity.x = float(data.get("gx", 0.0))
                            imu_msg.angular_velocity.y = float(data.get("gy", 0.0))
                            imu_msg.angular_velocity.z = float(data.get("gz", 0.0))

                            # Orientation unknown in raw sensor data
                            imu_msg.orientation_covariance[0] = -1.0
                            self.pub_imu.publish(imu_msg)

                            # Publish /imu/mag (Convert uT to Tesla: 1 uT = 1e-6 T)
                            if "mx" in data:
                                mag_msg = MagneticField()
                                mag_msg.header.stamp = now_stamp
                                mag_msg.header.frame_id = self.imu_frame_id
                                mag_msg.magnetic_field.x = float(data.get("mx", 0.0)) * 1e-6
                                mag_msg.magnetic_field.y = float(data.get("my", 0.0)) * 1e-6
                                mag_msg.magnetic_field.z = float(data.get("mz", 0.0)) * 1e-6
                                self.pub_mag.publish(mag_msg)

                        # 2. Telemetry Packet
                        elif msg_type == "telemetry":
                            telem_msg = String()
                            telem_msg.data = line
                            self.pub_telemetry.publish(telem_msg)

                            if "servo_angle" in data:
                                angle_msg = Int32()
                                angle_msg.data = int(data["servo_angle"])
                                self.pub_servo_angle.publish(angle_msg)

                            if "pid_output" in data:
                                pid_out_msg = Float32()
                                pid_out_msg.data = float(data["pid_output"])
                                self.pub_pid_output.publish(pid_out_msg)

                        # 3. Servo / PID ACK Packets
                        elif data.get("ack") in ("servo", "pid_error"):
                            if "angle" in data:
                                angle_msg = Int32()
                                angle_msg.data = int(data["angle"])
                                self.pub_servo_angle.publish(angle_msg)

                            if "output" in data:
                                pid_out_msg = Float32()
                                pid_out_msg.data = float(data["output"])
                                self.pub_pid_output.publish(pid_out_msg)

                    except json.JSONDecodeError:
                        pass

            except serial.SerialException as e:
                self.get_logger().warn(f"Serial disconnected: {e}")
                time.sleep(1.0)
            except Exception as e:
                self.get_logger().error(f"Serial reader exception: {e}")
                time.sleep(0.1)

    def destroy_node(self):
        self.is_running = False
        if self.ser and self.ser.is_open:
            try:
                self.ser.write(b'{"cmd":"cmd_vel","linear":0,"angular":0}\n')
                time.sleep(0.05)
                self.ser.close()
            except Exception:
                pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    bridge_node = PicoRos2Bridge()
    try:
        bridge_node.get_logger().info("ROS 2 Pico IMU Bridge Node running. Spinning...")
        rclpy.spin(bridge_node)
    except KeyboardInterrupt:
        bridge_node.get_logger().info("Shutting down ROS 2 Pico Bridge...")
    finally:
        bridge_node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
