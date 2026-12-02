#!/usr/bin/env python3
"""
tune_pid.py - Interactive Real-Time PID Tuning Console for Raspberry Pi Pico 2 W.
Allows dynamically adjusting Kp, Ki, Kd, motor speed, and steering error responses.
Whenever 'motor on' is enabled, the car runs continuously with active PID/heading lock!
"""

import sys
import glob
import time
import json
import argparse
import threading

try:
    import serial
except ImportError:
    sys.exit("Error: pyserial not installed. Install with: sudo apt-get install python3-serial")


def auto_detect_port():
    ports = glob.glob("/dev/ttyACM*") + glob.glob("/dev/ttyUSB*")
    return ports[0] if ports else None


class PIDTuner:
    def __init__(self, port, baudrate=115200):
        self.port = port
        self.baudrate = baudrate
        self.ser = None
        self.serial_lock = threading.Lock()
        self.running = True

        # Tuning Parameters
        self.kp = 50.0
        self.ki = 0.0
        self.kd = 5.0
        self.speed = 35.0          # Default non-zero forward driving speed (35%)
        self.motor_enable = False  # Start with motors paused for safety
        self.current_error = 0.0   # Current active steering error (-1.0 to +1.0)
        self.center = 90
        self.min_angle = 50
        self.max_angle = 130
        self.imu_mode = "heading"
        self.imu_direction = 1
        self.yaw = 0.0
        self.servo_angle = 90

        # Serial & Threading
        self.serial_lock = threading.Lock()
        self.response_lock = threading.Lock()
        self.pending_responses = {}

        # Background threads
        self.reader_thread = threading.Thread(target=self._reader_worker, daemon=True)
        self.drive_thread = threading.Thread(target=self._heartbeat_worker, daemon=True)

    def connect(self):
        try:
            self.ser = serial.Serial(self.port, self.baudrate, timeout=0.1)
            time.sleep(0.1)
            self.ser.reset_input_buffer()
            self.reader_thread.start()
            print(f"[+] Connected to Pico on {self.port}")
            self.query_telemetry()
            self.drive_thread.start()
            return True
        except Exception as e:
            print(f"[-] Connection failed: {e}")
            return False

    def _reader_worker(self):
        """Dedicated reader thread to continuously drain incoming serial packets and prevent USB buffer lockups."""
        while self.running:
            try:
                if self.ser and self.ser.is_open:
                    raw = self.ser.readline().decode("utf-8", errors="replace").strip()
                    if raw.startswith("{"):
                        try:
                            data = json.loads(raw)
                            ack = data.get("ack")
                            msg_type = data.get("type")
                            with self.response_lock:
                                if ack:
                                    self.pending_responses[ack] = data
                                if msg_type:
                                    self.pending_responses[msg_type] = data
                                    if msg_type == "telemetry":
                                        if "yaw" in data:
                                            self.yaw = float(data["yaw"])
                                        if "servo_angle" in data:
                                            self.servo_angle = int(data["servo_angle"])
                        except json.JSONDecodeError:
                            pass
                else:
                    time.sleep(0.02)
            except Exception:
                time.sleep(0.01)

    def send_cmd(self, cmd_dict, wait_ack=None, timeout=1.0):
        """Thread-safe JSON command transmission with non-blocking async ACK resolution."""
        if not self.ser or not self.ser.is_open:
            return None

        if wait_ack:
            with self.response_lock:
                self.pending_responses.pop(wait_ack, None)

        with self.serial_lock:
            try:
                line = json.dumps(cmd_dict) + "\n"
                self.ser.write(line.encode("utf-8"))
                self.ser.flush()
            except Exception:
                return None

        if not wait_ack:
            return None

        start = time.time()
        while time.time() - start < timeout:
            with self.response_lock:
                if wait_ack in self.pending_responses:
                    return self.pending_responses.pop(wait_ack)
            time.sleep(0.005)
        return None

    def query_telemetry(self):
        telem = self.send_cmd({"cmd": "telemetry"}, wait_ack="telemetry", timeout=0.5)
        if telem:
            self.kp = float(telem.get("pid_kp", self.kp))
            self.ki = float(telem.get("pid_ki", self.ki))
            self.kd = float(telem.get("pid_kd", self.kd))
            t_speed = float(telem.get("pid_motor_speed", self.speed))
            if t_speed > 0:
                self.speed = t_speed
            self.motor_enable = bool(telem.get("pid_motor_enabled", self.motor_enable))
            self.imu_mode = str(telem.get("imu_mode", self.imu_mode))
            self.yaw = float(telem.get("yaw", 0.0))
            print(f"[*] Pico State: Kp={self.kp}, Ki={self.ki}, Kd={self.kd} | IMU: {self.imu_mode.upper()} (yaw={self.yaw}°) | Motors: {'RUNNING' if self.motor_enable else 'STOPPED'} ({self.speed}%) | Servo: {telem.get('servo_angle', 90)}°")

    def sync_config(self):
        cfg = {
            "cmd": "pid_config",
            "kp": self.kp,
            "ki": self.ki,
            "kd": self.kd,
            "speed": self.speed,
            "motor_enable": self.motor_enable,
            "center": self.center,
            "min_angle": self.min_angle,
            "max_angle": self.max_angle,
            "imu_mode": self.imu_mode,
            "imu_direction": self.imu_direction
        }
        resp = self.send_cmd(cfg, wait_ack="pid_config", timeout=0.5)
        if resp:
            print(f"[+] Pico Config Updated: Kp={self.kp}, Ki={self.ki}, Kd={self.kd}, Speed={self.speed}%, IMU={self.imu_mode.upper()}, Motors={'RUNNING' if self.motor_enable else 'STOPPED'}")

    def start_motors(self):
        """Turns ON motors: Car runs continuously forward at self.speed with active steering."""
        if self.speed <= 0:
            self.speed = 35.0
            print(f"[*] Speed was 0%; set default forward speed to {self.speed}%.")

        self.motor_enable = True
        self.current_error = 0.0

        # Reset heading so car drives straight along current reference
        if self.imu_mode == "heading":
            self.send_cmd({"cmd": "reset_heading", "target": 0.0}, wait_ack="reset_heading", timeout=0.3)
            print("[*] 🧭 Locked heading at 0.0° (IMU Heading Hold ACTIVE)")

        # Enable PID and motors on Pico
        self.send_cmd({
            "cmd": "pid_enable",
            "enable": True,
            "motor_enable": True,
            "speed": self.speed,
            "imu_mode": self.imu_mode
        }, wait_ack="pid_enable", timeout=0.5)

        self.sync_config()
        print(f"[+] 🚗 MOTORS ON! Car is running forward at {self.speed}% speed.")
        print("    Type 'motor off' or 'stop' to halt.")

    def stop_motors(self):
        """Turns OFF motors: Car stops immediately."""
        self.motor_enable = False
        self.send_cmd({"cmd": "motor", "left": 0, "right": 0})
        self.send_cmd({"cmd": "pid_enable", "enable": False, "motor_enable": False}, wait_ack="pid_enable", timeout=0.3)
        self.sync_config()
        print("[+] 🛑 MOTORS OFF! Car stopped.")

    def direct_motor_test(self, speed=40.0, duration=1.0):
        """Direct 1-second pulse to test motor driver & battery without PID."""
        print(f"[*] Pulse testing motors directly at {speed}% for {duration:.1f}s...")
        self.send_cmd({"cmd": "motor", "left": speed, "right": speed}, wait_ack="motor", timeout=0.5)
        time.sleep(duration)
        self.send_cmd({"cmd": "motor", "left": 0, "right": 0}, wait_ack="motor", timeout=0.5)
        print("[+] Motor pulse complete.")

    def _heartbeat_worker(self):
        """
        Background loop executing at 10 Hz.
        When motors are ON, continuously streams error packets to refresh
        the Pico's 1.5s watchdog so the car runs continuously!
        """
        while self.running:
            if self.motor_enable and self.speed > 0:
                payload = {
                    "cmd": "pid_error",
                    "error": self.current_error,
                    "motor_enable": True,
                    "speed": self.speed,
                    "imu_mode": self.imu_mode
                }
                self.send_cmd(payload, wait_ack=None)
                time.sleep(0.1)  # 10 Hz is plenty to refresh 1.5s watchdog without flooding USB CDC
            else:
                time.sleep(0.05)

    def run_interactive(self):
        print("\n" + "=" * 65)
        print("          PICO 2 W INTERACTIVE PID TUNING CONSOLE")
        print("=" * 65)
        print("Motor Control:")
        print("  motor on / on / run : TURN ON MOTORS -> Car runs continuously!")
        print("  motor off / off     : TURN OFF MOTORS -> Car stops immediately")
        print("  speed <val>         : Set speed 0-100% (e.g. 'speed 40')")
        print("  stop / estop        : Emergency stop motors & center servo")
        print("  motor test [spd]    : 1-sec quick pulse test (e.g. 'motor test 40')")
        print("\nSteering & PID Control:")
        print("  e <err>             : Set steering error [-1.0 to +1.0] (e.g. 'e 0.2')")
        print("  step <err>          : Step error for 1.5s then return to 0 (e.g. 'step 0.3')")
        print("  center              : Center steering (0.0 error, servo 90°)")
        print("  kp <val>            : Set proportional gain (e.g. 'kp 55')")
        print("  ki <val>            : Set integral gain (e.g. 'ki 0.05')")
        print("  kd <val>            : Set derivative gain (e.g. 'kd 6')")
        print("  gains <p> <i> <d>   : Set all three gains (e.g. 'gains 50 0 5')")
        print("\nIMU Features:")
        print("  imu on / off        : Enable/disable onboard IMU heading lock")
        print("  imu cal             : Calibrate stationary gyro bias")
        print("  heading / yaw       : Display current IMU yaw angle")
        print("  status              : Print current telemetry state")
        print("  q / quit            : Exit console")
        print("=" * 65)

        while True:
            try:
                motor_status = f"RUNNING ({self.speed}%)" if self.motor_enable else "STOPPED"
                prompt_str = f"\n[Kp={self.kp} Kd={self.kd} Spd={self.speed}% Motors={motor_status} IMU={self.imu_mode.upper()}] > "
                line = input(prompt_str).strip()
                if not line:
                    continue

                parts = line.split()
                cmd = parts[0].lower()

                if cmd in ("q", "quit", "exit"):
                    print("[*] Stopping car, centering servo and exiting...")
                    self.stop_motors()
                    self.send_cmd({"cmd": "servo", "angle": 90})
                    break

                # --- Motor Driving Commands ---
                elif cmd in ("on", "run", "start") or (cmd == "motor" and len(parts) > 1 and parts[1].lower() in ("on", "1", "start", "run")):
                    self.start_motors()

                elif cmd in ("off",) or (cmd == "motor" and len(parts) > 1 and parts[1].lower() in ("off", "0", "stop")):
                    self.stop_motors()

                elif cmd == "motor" and len(parts) > 1 and parts[1].lower() == "test":
                    spd = float(parts[2]) if len(parts) > 2 else 40.0
                    self.direct_motor_test(speed=spd)

                elif cmd == "speed" and len(parts) > 1:
                    self.speed = max(0.0, min(100.0, float(parts[1])))
                    self.sync_config()
                    if self.motor_enable:
                        print(f"[*] Speed updated to {self.speed}%. Car running at new speed!")
                    else:
                        print(f"[*] Target speed set to {self.speed}%. Type 'motor on' to start driving!")

                # --- Steering / PID Error Commands ---
                elif cmd in ("e", "error") and len(parts) > 1:
                    self.current_error = float(parts[1])
                    print(f"[*] Steering error set to {self.current_error:+.2f}")

                elif cmd == "step" and len(parts) > 1:
                    err = float(parts[1])
                    print(f"[*] Applying step error {err:+.2f} for 1.5s...")
                    self.current_error = err
                    time.sleep(1.5)
                    self.current_error = 0.0
                    print("[*] Returned error to 0.0 (Center).")

                elif cmd == "center":
                    self.current_error = 0.0
                    self.send_cmd({"cmd": "servo", "angle": 90})
                    print("[+] Steering centered to 90°.")

                # --- PID Gain Tuning ---
                elif cmd == "kp" and len(parts) > 1:
                    self.kp = float(parts[1])
                    self.sync_config()

                elif cmd == "ki" and len(parts) > 1:
                    self.ki = float(parts[1])
                    self.sync_config()

                elif cmd == "kd" and len(parts) > 1:
                    self.kd = float(parts[1])
                    self.sync_config()

                elif cmd == "gains" and len(parts) >= 4:
                    self.kp = float(parts[1])
                    self.ki = float(parts[2])
                    self.kd = float(parts[3])
                    self.sync_config()

                # --- IMU Heading Commands ---
                elif cmd == "imu" and len(parts) > 1:
                    sub = parts[1].lower()
                    if sub in ("on", "heading", "1", "true"):
                        self.imu_mode = "heading"
                        self.sync_config()
                    elif sub in ("off", "0", "false"):
                        self.imu_mode = "off"
                        self.sync_config()
                    elif sub in ("cal", "calibrate"):
                        print("[*] Calibrating stationary gyro bias (keep car still for ~0.5s)...")
                        resp = self.send_cmd({"cmd": "calibrate_gyro"}, wait_ack="calibrate_gyro", timeout=2.0)
                        print(f"[+] Gyro calibration result: {resp}")
                    elif sub == "dir" and len(parts) > 2:
                        self.imu_direction = int(parts[2])
                        self.sync_config()

                elif cmd in ("heading", "yaw"):
                    resp = self.send_cmd({"cmd": "telemetry"}, wait_ack="telemetry", timeout=0.5)
                    if resp:
                        print(f"[*] IMU Mode: {resp.get('imu_mode')} | Current Yaw: {resp.get('yaw')}° | Gz Bias: {resp.get('gz_bias')} rad/s | Servo: {resp.get('servo_angle')}°")
                    else:
                        print("[-] Could not retrieve telemetry from Pico.")

                # --- Safety Stop ---
                elif cmd in ("stop", "estop"):
                    self.stop_motors()
                    resp = self.send_cmd({"cmd": "estop"}, wait_ack="estop", timeout=0.5)
                    print(f"[!] Emergency Stop executed: {resp}")

                elif cmd in ("status", "telemetry"):
                    self.query_telemetry()

                else:
                    print(f"[-] Unknown command '{line}'. Type 'motor on', 'motor off', 'speed <val>', 'kp <val>', etc.")

            except (ValueError, IndexError) as e:
                print(f"[-] Invalid parameter syntax: {e}")
            except KeyboardInterrupt:
                print("\n[*] Interrupted by user. Stopping motors...")
                self.stop_motors()
                break

        self.running = False
        if self.ser and self.ser.is_open:
            self.ser.close()


def main():
    parser = argparse.ArgumentParser(description="Interactive PID Tuner for Pico 2 W")
    parser.add_argument("-p", "--port", default=None, help="Pico serial port")
    parser.add_argument("-b", "--baud", default=115200, type=int, help="Baud rate")
    args = parser.parse_args()

    port = args.port or auto_detect_port()
    if not port:
        sys.exit("[-] No Pico found on /dev/ttyACM* or /dev/ttyUSB*.")

    tuner = PIDTuner(port, baudrate=args.baud)
    if tuner.connect():
        tuner.run_interactive()


if __name__ == "__main__":
    main()
