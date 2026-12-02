#!/usr/bin/env python3
"""
teleop_wasd.py - Low-Latency Analog Multi-Axis WASD Teleoperation for RC Car.

Optimized for minimal buffer bloat, fast bulk serial drainage, and throttled SSH traffic.

Controls:
  [HOLD W] / [↑] : Throttle Forward (Ramps smoothly from 0% -> 100%)
  [HOLD S] / [↓] : Throttle Reverse (Ramps smoothly from 0% -> -100%)
  [HOLD A] / [←] : Steer Left (Gradually slews from 90° -> 48°)
  [HOLD D] / [→] : Steer Right (Gradually slews from 90° -> 132°)

SIMULTANEOUS ANALOG DRIVING:
  Hold [W] and [A] or [D] -> Speed ramps up AND wheels turn together!
  Release keys            -> Speed smoothly decelerates to 0%, steering centers!

Other Controls:
  [X]            : Center Steering Straight (90°)
  [SPACE]        : Instant Emergency Stop (cuts motors + centers)
  [+] / [-]      : Adjust Max Speed Limit (±10%, current: 100%)
  [[] / []]      : Adjust Release Timeout / Sensitivity (±20ms, default: 240ms)
  [,] / [.]      : Fine-tune Center Steering Trim (±1°)
  [T]            : Test Physical Servo Sweep (90° -> 48° -> 132° -> 90°)
  [Q]            : Exit Teleop & Shutdown
"""

import sys
import glob
import time
import json
import select
import termios
import tty
import threading

# Check if ROS 2 is available
ROS2_AVAILABLE = False
try:
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import Twist
    from std_msgs.msg import Bool, String
    ROS2_AVAILABLE = True
except ImportError:
    pass

try:
    import serial
except ImportError:
    serial = None


def auto_detect_port():
    ports = glob.glob("/dev/ttyACM*") + glob.glob("/dev/ttyUSB*")
    return ports[0] if ports else None


class WASDTeleop:
    def __init__(self):
        self.running = True

        # Throttle & Steering state (Analog gradual control)
        self.current_throttle = 0.0     # Active speed [-1.0, 1.0]
        self.target_throttle = 0.0      # Target speed [-1.0, 1.0]
        self.current_angle = 90.0       # Active servo angle [48.0, 132.0]
        self.target_angle = 90.0        # Commanded servo target [48.0, 132.0]
        self.max_speed = 1.0            # Max throttle ceiling (1.0 = 100%)
        self.center_trim = 0.0          # Steering center trim offset (degrees)
        self.left_max_angle = 48.0      # Target angle for full left
        self.right_max_angle = 132.0    # Target angle for full right

        # Analog Ramping Rates (Per Second)
        self.accel_rate = 2.4           # Throttle acceleration rate (0% -> 100% in ~0.42s)
        self.decel_rate = 4.0           # Throttle braking/release rate (100% -> 0% in ~0.25s)
        self.steer_rate = 115.0         # Steering slew rate (90° -> 48° in ~0.36s)
        self.steer_return_rate = 135.0  # Steering centering rate (48° -> 90° in ~0.31s)

        # Hold & Release Timing
        self.hold_timeout = 0.24        # Hold-to-drive cutoff (240ms covers keyboard repeat)
        self.last_forward_time = 0.0
        self.last_reverse_time = 0.0
        self.last_left_time = 0.0
        self.last_right_time = 0.0

        # Transmission rate limiting & buffer control
        self.last_sent_time = 0.0
        self.last_sent_linear = 0.0
        self.last_sent_angular = 0.0
        self.min_tx_interval = 0.065    # Limit transmission to ~15 Hz to prevent serial buffer bloat
        self.last_hud_time = 0.0        # Throttle HUD prints to 10 Hz to prevent SSH buffer bloat

        # Communication
        self.mode = "none"
        self.ser = None
        self.ros_node = None
        self.pub_cmd_vel = None
        self.pub_estop = None
        self.pub_config = None
        self.state_lock = threading.Lock()
        self.serial_lock = threading.Lock()
        self.reader_thread = None

        self._init_connection()

    def _init_connection(self):
        # 1. First check if ROS 2 bridge node is currently running
        import subprocess
        bridge_active = False
        try:
            out = subprocess.check_output(["pgrep", "-f", "bridge/bridge.py"]).decode()
            if out.strip():
                bridge_active = True
        except Exception:
            bridge_active = False

        if bridge_active and ROS2_AVAILABLE:
            try:
                rclpy.init(args=None)
                self.ros_node = Node("wasd_teleop_node")
                self.pub_cmd_vel = self.ros_node.create_publisher(Twist, "/cmd_vel", 10)
                self.pub_estop = self.ros_node.create_publisher(Bool, "/pico/estop", 10)
                self.pub_config = self.ros_node.create_publisher(String, "/pico/pid/config", 10)
                self.mode = "ros2"
                print("[+] Mode: ROS 2 /cmd_vel (Bridge is active)")

                # Configure Pico servo physical limits and steer gain for +20° wider throw
                cfg_msg = String()
                cfg_msg.data = json.dumps({
                    "cmd": "pid_config",
                    "min_angle": 30,
                    "max_angle": 150,
                    "cmd_vel_steer_gain": 42.5
                })
                self.pub_config.publish(cfg_msg)
                return
            except Exception as e:
                print(f"[-] ROS 2 init failed: {e}")

        # 2. Otherwise connect directly to Pico over serial
        port = auto_detect_port()
        if port and serial:
            try:
                self.ser = serial.Serial(
                    port,
                    115200,
                    timeout=0.02,
                    write_timeout=0.10
                )
                time.sleep(0.08)
                self.ser.reset_input_buffer()
                self.ser.reset_output_buffer()
                self.mode = "serial"
                print(f"[+] Mode: Direct USB Serial ({port})")

                # Dedicated daemon thread for fast bulk drainage of incoming data (prevents buffer backlog)
                self.reader_thread = threading.Thread(target=self._reader_worker, daemon=True)
                self.reader_thread.start()

                # Configure Pico servo physical limits and steer gain for +20° wider throw
                time.sleep(0.05)
                cfg_cmd = json.dumps({
                    "cmd": "pid_config",
                    "min_angle": 30,
                    "max_angle": 150,
                    "cmd_vel_steer_gain": 42.5
                }) + "\n"
                with self.serial_lock:
                    try:
                        self.ser.write(cfg_cmd.encode("utf-8"))
                        self.ser.flush()
                    except Exception:
                        pass
                return
            except Exception as e:
                print(f"[-] Serial connection failed: {e}")

        sys.exit("[-] Error: Could not connect via ROS 2 bridge or direct USB serial.")

    def _reader_worker(self):
        """Fast bulk drainage of incoming serial data from Pico.
        Drains all pending bytes in a single kernel call to eliminate latency and buffer bloat."""
        while self.running:
            try:
                if self.ser and self.ser.is_open:
                    n = self.ser.in_waiting
                    if n > 0:
                        self.ser.read(n)
                    else:
                        time.sleep(0.01)
                else:
                    time.sleep(0.02)
            except Exception:
                time.sleep(0.01)

    def send_command(self, linear, angular):
        """Send compact linear and angular command to robot."""
        if self.mode == "ros2":
            twist = Twist()
            twist.linear.x = float(linear)
            twist.angular.z = float(angular)
            self.pub_cmd_vel.publish(twist)
        elif self.mode == "serial" and self.ser and self.ser.is_open:
            # Compact payload with 2 decimal places to minimize serial transmission time
            cmd = json.dumps({"cmd": "cmd_vel", "linear": round(linear, 2), "angular": round(angular, 2)}, separators=(',', ':')) + "\n"
            with self.serial_lock:
                try:
                    self.ser.write(cmd.encode("utf-8"))
                except Exception:
                    pass

    def stop_all(self):
        """Instantly stop motors, center steering, and clear all states."""
        with self.state_lock:
            self.current_throttle = 0.0
            self.target_throttle = 0.0
            self.current_angle = 90.0
            self.target_angle = 90.0
            self.last_forward_time = 0.0
            self.last_reverse_time = 0.0
            self.last_left_time = 0.0
            self.last_right_time = 0.0

        if self.mode == "ros2":
            twist = Twist()
            self.pub_cmd_vel.publish(twist)
            estop_msg = Bool()
            estop_msg.data = True
            self.pub_estop.publish(estop_msg)
        elif self.mode == "serial" and self.ser and self.ser.is_open:
            with self.serial_lock:
                try:
                    self.ser.write(b'{"cmd":"cmd_vel","linear":0,"angular":0}\n')
                    self.ser.write(b'{"cmd":"estop"}\n')
                except Exception:
                    pass
        self.last_sent_linear = 0.0
        self.last_sent_angular = 0.0
        self.last_sent_time = time.time()
        self.print_hud(force=True)

    def test_servo_sweep(self):
        """Hardware test: moves servo physically to confirm it has power & responds."""
        sys.stdout.write("\n\n[*] Running Live Servo Hardware Test (GP18)...\n")
        sys.stdout.flush()
        angles = [90, 48, 90, 132, 90]
        for a in angles:
            sys.stdout.write(f"  -> Moving servo to {a}°...\n")
            sys.stdout.flush()
            ang_val = round((a - 90.0) / 42.5, 2)
            self.send_command(0.0, ang_val)
            time.sleep(0.35)
        with self.state_lock:
            self.current_angle = 90.0
            self.target_angle = 90.0
        sys.stdout.write("[+] Servo test finished! Returned to 90°.\n\n")
        sys.stdout.flush()

    def _control_loop(self):
        """Continuous control loop running at 30 Hz for analog ramping with controlled data flow."""
        last_tick = time.time()
        while self.running:
            now = time.time()
            dt = max(0.01, min(0.1, now - last_tick))
            last_tick = now

            with self.state_lock:
                # 1. Check which keys are actively being held
                is_fwd = (now - self.last_forward_time) < self.hold_timeout
                is_rev = (now - self.last_reverse_time) < self.hold_timeout
                is_left = (now - self.last_left_time) < self.hold_timeout
                is_right = (now - self.last_right_time) < self.hold_timeout

                # 2. Determine target throttle
                if is_fwd and not is_rev:
                    self.target_throttle = self.max_speed
                elif is_rev and not is_fwd:
                    self.target_throttle = -self.max_speed
                else:
                    self.target_throttle = 0.0

                # 3. Smoothly ramp throttle towards target (Analog gradual speed)
                if self.current_throttle < self.target_throttle:
                    rate = self.accel_rate if self.target_throttle > 0 else self.decel_rate
                    self.current_throttle = min(self.target_throttle, self.current_throttle + rate * dt)
                elif self.current_throttle > self.target_throttle:
                    rate = self.accel_rate if self.target_throttle < 0 else self.decel_rate
                    self.current_throttle = max(self.target_throttle, self.current_throttle - rate * dt)

                if abs(self.current_throttle) < 0.02 and self.target_throttle == 0.0:
                    self.current_throttle = 0.0

                # 4. Determine target steering angle
                if is_left and not is_right:
                    self.target_angle = self.left_max_angle
                elif is_right and not is_left:
                    self.target_angle = self.right_max_angle
                else:
                    self.target_angle = 90.0

                # 5. Smoothly slew steering angle towards target (Analog gradual turning)
                if self.current_angle < self.target_angle:
                    rate = self.steer_rate if self.target_angle > 90.0 else self.steer_return_rate
                    self.current_angle = min(self.target_angle, self.current_angle + rate * dt)
                elif self.current_angle > self.target_angle:
                    rate = self.steer_rate if self.target_angle < 90.0 else self.steer_return_rate
                    self.current_angle = max(self.target_angle, self.current_angle - rate * dt)

                if abs(self.current_angle - 90.0) < 0.5 and self.target_angle == 90.0:
                    self.current_angle = 90.0

                # 6. Format command values
                linear = round(self.current_throttle, 2)
                steer_offset = (self.current_angle - 90.0) + self.center_trim
                angular = round(steer_offset / 42.5, 2)

            # Send update to robot (throttled to max ~15 Hz to keep buffers empty)
            time_since_tx = now - self.last_sent_time
            val_changed = (abs(linear - self.last_sent_linear) >= 0.03) or (abs(angular - self.last_sent_angular) >= 0.03)
            stopped_or_locked = (linear == 0.0 and self.last_sent_linear != 0.0) or (linear == self.target_throttle and self.last_sent_linear != linear)

            if time_since_tx >= self.min_tx_interval and (val_changed or stopped_or_locked or time_since_tx >= 0.12):
                self.send_command(linear, angular)
                self.last_sent_time = now
                self.last_sent_linear = linear
                self.last_sent_angular = angular

            # Throttle HUD prints to 10 Hz so SSH terminal buffers stay clear
            if now - self.last_hud_time >= 0.10:
                self.print_hud()
                self.last_hud_time = now

            time.sleep(0.033)  # ~30 Hz loop (plenty fast, zero CPU/buffer waste)

    def print_hud(self, force=False):
        pct = int(round(self.current_throttle * 100))
        if pct > 0:
            speed_str = f"\033[1;32mFWD {pct}%\033[0m"
        elif pct < 0:
            speed_str = f"\033[1;31mREV {abs(pct)}%\033[0m"
        else:
            speed_str = "\033[1;37mSTOP (0%)\033[0m"

        angle = int(round(self.current_angle))
        if angle < 85:
            steer_str = f"\033[1;36mLEFT ({angle}°)\033[0m"
        elif angle > 95:
            steer_str = f"\033[1;35mRIGHT ({angle}°)\033[0m"
        else:
            steer_str = f"\033[1;37mSTRAIGHT (90°)\033[0m"

        fwd_active = "\033[1;32m▲\033[0m" if (pct > 0) else "·"
        rev_active = "\033[1;31m▼\033[0m" if (pct < 0) else "·"
        left_active = "\033[1;36m◄\033[0m" if (angle < 85) else "·"
        right_active = "\033[1;35m►\033[0m" if (angle > 95) else "·"
        keys_str = f"[{left_active}{fwd_active}{rev_active}{right_active}]"

        max_pct = int(round(self.max_speed * 100))
        timeout_ms = int(round(self.hold_timeout * 1000))
        sys.stdout.write(f"\r  Throttle: [{speed_str: <18}]  Steering: [{steer_str: <18}]  {keys_str} (Max: {max_pct}% | Rel: {timeout_ms}ms)   ")
        sys.stdout.flush()

    def run(self):
        banner = """
=============================================================
         🚗 RC-CAR LEAN ANALOG WASD TELEOP
=============================================================
  [HOLD W] / [↑] : Throttle Forward (Ramps smoothly 0% -> 100%)
  [HOLD S] / [↓] : Throttle Reverse (Ramps smoothly 0% -> -100%)
  [HOLD A] / [←] : Steer Left (Gradually slews 90° -> 48°)
  [HOLD D] / [→] : Steer Right (Gradually slews 90° -> 132°)
  -----------------------------------------------------------
  * SIMULTANEOUS ANALOG DRIVING:
    Hold [W] and [A] or [D] -> Speed ramps up AND turns together!
    Release keys            -> Speed smoothly drops to 0%, centers!
  -----------------------------------------------------------
  [X]            : Center Steering Straight (90°)
  [SPACE]        : Instant Emergency Stop (cuts motors + centers)
  [+] / [-]      : Adjust Max Speed Limit (±10%, current: 100%)
  [[] / []]      : Adjust Release Sensitivity (±20ms, default: 240ms)
  [,] / [.]      : Fine-tune Center Steering Trim (±1°)
  [T]            : Test Physical Servo Sweep (Hardware check)
  [Q]            : Exit Teleop & Shutdown
=============================================================
"""
        print(banner)

        # Start continuous background control loop with throttled transmission
        ctrl_thread = threading.Thread(target=self._control_loop, daemon=True)
        ctrl_thread.start()

        # Switch terminal to raw mode if running interactively
        is_tty = sys.stdin.isatty()
        old_settings = termios.tcgetattr(sys.stdin) if is_tty else None
        try:
            if is_tty:
                tty.setcbreak(sys.stdin.fileno())

            while self.running:
                rlist, _, _ = select.select([sys.stdin], [], [], 0.02)
                if rlist:
                    ch = sys.stdin.read(1)
                    if not ch:
                        continue

                    # Handle arrow keys (ANSI escape sequences)
                    if ch == '\x1b':
                        seq_r, _, _ = select.select([sys.stdin], [], [], 0.02)
                        if seq_r:
                            seq = sys.stdin.read(2)
                            if seq == '[A':   # Up arrow -> Forward
                                ch = 'w'
                            elif seq == '[B': # Down arrow -> Reverse
                                ch = 's'
                            elif seq == '[D': # Left arrow -> Left
                                ch = 'a'
                            elif seq == '[C': # Right arrow -> Right
                                ch = 'd'

                    now = time.time()

                    # 1. FORWARD (W)
                    if ch in ('w', 'W'):
                        with self.state_lock:
                            self.last_forward_time = now
                            self.last_reverse_time = 0.0
                            # Cross-axis keepalive: if steering was active, keep steering alive with W!
                            if (now - self.last_left_time) < 0.8:
                                self.last_left_time = now
                            if (now - self.last_right_time) < 0.8:
                                self.last_right_time = now

                    # 2. REVERSE (S)
                    elif ch in ('s', 'S'):
                        with self.state_lock:
                            self.last_reverse_time = now
                            self.last_forward_time = 0.0
                            # Cross-axis keepalive: if steering was active, keep steering alive with S!
                            if (now - self.last_left_time) < 0.8:
                                self.last_left_time = now
                            if (now - self.last_right_time) < 0.8:
                                self.last_right_time = now

                    # 3. STEER LEFT (A)
                    elif ch in ('a', 'A'):
                        with self.state_lock:
                            self.last_left_time = now
                            self.last_right_time = 0.0
                            # Cross-axis keepalive: if forward drive was active, keep forward drive alive with A!
                            if (now - self.last_forward_time) < 0.8:
                                self.last_forward_time = now
                            if (now - self.last_reverse_time) < 0.8:
                                self.last_reverse_time = now

                    # 4. STEER RIGHT (D)
                    elif ch in ('d', 'D'):
                        with self.state_lock:
                            self.last_right_time = now
                            self.last_left_time = 0.0
                            # Cross-axis keepalive: if forward drive was active, keep forward drive alive with D!
                            if (now - self.last_forward_time) < 0.8:
                                self.last_forward_time = now
                            if (now - self.last_reverse_time) < 0.8:
                                self.last_reverse_time = now

                    # CENTER STEERING (X)
                    elif ch in ('x', 'X'):
                        with self.state_lock:
                            self.last_left_time = 0.0
                            self.last_right_time = 0.0
                            self.target_angle = 90.0

                    # SERVO HARDWARE TEST SWEEP (T)
                    elif ch in ('t', 'T'):
                        self.test_servo_sweep()

                    # INSTANT EMERGENCY STOP (SPACE)
                    elif ch == ' ':
                        self.stop_all()

                    # SPEED CEILING ADJUST (+ / -)
                    elif ch in ('+', '='):
                        with self.state_lock:
                            self.max_speed = min(1.0, round(self.max_speed + 0.1, 1))

                    elif ch in ('-', '_'):
                        with self.state_lock:
                            self.max_speed = max(0.2, round(self.max_speed - 0.1, 1))

                    # RELEASE SENSITIVITY ADJUST ([ / ])
                    elif ch in ('[', '{'):
                        with self.state_lock:
                            self.hold_timeout = max(0.12, round(self.hold_timeout - 0.02, 3))

                    elif ch in (']', '}'):
                        with self.state_lock:
                            self.hold_timeout = min(0.50, round(self.hold_timeout + 0.02, 3))

                    # STEERING TRIM (, / .)
                    elif ch in (',', '<'):
                        with self.state_lock:
                            self.center_trim = max(-25.0, round(self.center_trim - 1.0, 1))

                    elif ch in ('.', '>'):
                        with self.state_lock:
                            self.center_trim = min(25.0, round(self.center_trim + 1.0, 1))

                    # EXIT (Q or Ctrl+C)
                    elif ch in ('q', 'Q', '\x03'):
                        break

        except KeyboardInterrupt:
            pass
        finally:
            if is_tty and old_settings:
                termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_settings)
            self.running = False
            self.stop_all()
            time.sleep(0.05)
            if self.ser and self.ser.is_open:
                try:
                    self.ser.close()
                except Exception:
                    pass
            if self.ros_node and rclpy.ok():
                try:
                    self.ros_node.destroy_node()
                    rclpy.shutdown()
                except Exception:
                    pass
            print("\n\n[+] Teleop terminated cleanly. Motors stopped & centered.\n")


def main():
    teleop = WASDTeleop()
    teleop.run()


if __name__ == "__main__":
    main()
