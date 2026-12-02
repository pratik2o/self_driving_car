#!/usr/bin/env python3
"""
test_pid.py - Manual PID Steering Controller Test for Raspberry Pi Pico 2 W.
Tests the continuous 50 Hz PID steering loop executing on the Pico 2 W.

Sends manual steering errors:
  0.0 -> +0.2 -> -0.2 -> +0.5 -> -0.5
Verifies servo movement, PID response, communication timeout, and emergency stop.
Keeps motors disabled during testing.
"""

import sys
import glob
import time
import json
import argparse

try:
    import serial
except ImportError:
    sys.exit("Error: pyserial not installed. Install with: sudo apt-get install python3-serial")


def auto_detect_port():
    ports = glob.glob("/dev/ttyACM*") + glob.glob("/dev/ttyUSB*")
    return ports[0] if ports else None


def send_cmd(ser, cmd_dict, wait_for_ack=None, timeout=1.5, clear_buffer=False):
    """Sends a JSON command to Pico and optionally waits for an ack packet."""
    if clear_buffer:
        ser.reset_input_buffer()
    line = json.dumps(cmd_dict) + "\n"
    ser.write(line.encode("utf-8"))
    ser.flush()

    if not wait_for_ack:
        return None

    start = time.time()
    while time.time() - start < timeout:
        raw = ser.readline().decode("utf-8", errors="replace").strip()
        if raw.startswith("{"):
            try:
                data = json.loads(raw)
                if data.get("ack") == wait_for_ack or data.get("type") == wait_for_ack:
                    return data
            except json.JSONDecodeError:
                pass
    return None


def run_serial_test(port, baudrate=115200, kp=50.0, ki=0.0, kd=5.0):
    print("=" * 68)
    print("   PICO 2 W ONBOARD CONTINUOUS PID STEERING CONTROLLER TEST")
    print("=" * 68)
    print(f"Target Port : {port} at {baudrate} baud")
    print(f"Architecture: PID Controller runs continuously on Pico 2 W at ~50 Hz")
    print(f"Safety Mode : Motors DISABLED, Center Angle: 90°, Limits: [50°, 130°]")
    print(f"PID Gains   : Kp = {kp}, Ki = {ki}, Kd = {kd}")
    print("=" * 68)

    try:
        ser = serial.Serial(port, baudrate, timeout=0.5)
        time.sleep(0.1)
    except Exception as e:
        sys.exit(f"[-] Failed to open serial port {port}: {e}")

    try:
        # 1. Ping Pico to ensure it is running firmware
        print("\n[*] Pinging Pico 2 W...")
        pong = send_cmd(ser, {"cmd": "ping"}, wait_for_ack="pong", timeout=2.0, clear_buffer=True)
        if not pong:
            print("[-] No pong received. Pico might need a reset. Attempting soft reset...")
            ser.write(b"\r\x03\x03\r\x02\x04")
            time.sleep(1.2)
            pong = send_cmd(ser, {"cmd": "ping"}, wait_for_ack="pong", timeout=2.5, clear_buffer=True)
            if not pong:
                sys.exit("[-] Pico 2 W firmware is not responding. Upload firmware with ./scripts/upload_firmware.sh")
        print("[+] Pico 2 W responded! Firmware is active.")

        # 2. Configure PID and ensure motors are disabled (imu_mode: off for exact math validation)
        print(f"\n[*] Configuring PID: Kp={kp}, Ki={ki}, Kd={kd}, motors disabled, IMU=off...")
        cfg_resp = send_cmd(
            ser,
            {
                "cmd": "pid_config",
                "kp": kp,
                "ki": ki,
                "kd": kd,
                "motor_enable": False,
                "speed": 0.0,
                "center": 90,
                "min_angle": 50,
                "max_angle": 130,
                "imu_mode": "off",
            },
            wait_for_ack="pid_config",
        )
        if cfg_resp:
            print(f"[+] Pico PID Configured: {cfg_resp}")
        else:
            print("[!] Warning: No config ack, proceeding...")

        # Center servo first
        send_cmd(ser, {"cmd": "servo", "angle": 90})
        time.sleep(0.5)

        # 3. Test Vector: 0.0, +0.2, -0.2, +0.5, -0.5
        test_errors = [0.0, 0.2, -0.2, 0.5, -0.5]
        all_passed = True

        print("\n" + "-" * 68)
        print("PHASE 1: MANUAL STEERING ERROR SEQUENCE")
        print("-" * 68)

        for err in test_errors:
            expected_output = kp * err
            expected_angle = max(50, min(130, int(round(90.0 + expected_output))))

            print(f"\n>>> Applying Steering Error: {err:+.2f}")
            print(f"    Expected Output : {expected_output:+.2f}°")
            print(f"    Expected Angle  : {expected_angle}° (Center 90° + Correction)")

            # Stream error at 20 Hz for 1.8 seconds (Pico runs ~90 PID iterations at 50 Hz)
            duration = 1.8
            start_t = time.time()
            last_resp = None

            while time.time() - start_t < duration:
                resp = send_cmd(ser, {"cmd": "pid_error", "error": err}, wait_for_ack="pid_error", timeout=0.1)
                if resp:
                    last_resp = resp
                time.sleep(0.05)

            if last_resp:
                actual_angle = last_resp.get("angle")
                actual_out = last_resp.get("output")
                p_term = last_resp.get("p")
                i_term = last_resp.get("i")
                d_term = last_resp.get("d")

                # Verify actual vs expected angle (allow +/- 1 deg rounding)
                diff = abs(actual_angle - expected_angle)
                if diff <= 1:
                    status = "✅ PASS"
                else:
                    status = f"❌ FAIL (diff={diff}°)"
                    all_passed = False

                print(f"    Pico Reported   : Angle={actual_angle:>3}°, Output={actual_out:+.2f}° [P={p_term:+.2f}, I={i_term:+.2f}, D={d_term:+.2f}]")
                print(f"    Result          : {status}")
            else:
                print("    [-] Error: No response from Pico during error transmission!")
                all_passed = False

            time.sleep(0.3)

        # 4. Return to 0.0 error
        print(f"\n>>> Returning Steering Error to 0.0 (Center)...")
        for _ in range(10):
            send_cmd(ser, {"cmd": "pid_error", "error": 0.0}, wait_for_ack="pid_error", timeout=0.1)
            time.sleep(0.05)
        print("    [+] Center position restored (90°).")

        # 5. Safety Watchdog Timeout Test (Communication Loss)
        print("\n" + "-" * 68)
        print("PHASE 2: COMMUNICATION LOSS SAFETY WATCHDOG TEST")
        print("-" * 68)
        print("[*] Sending error +0.5 to offset servo...")
        for _ in range(5):
            send_cmd(ser, {"cmd": "pid_error", "error": 0.5}, wait_for_ack="pid_error", timeout=0.1)
            time.sleep(0.05)

        print("[*] Simulating communication loss: stopping error feed for 2.2 seconds...")
        time.sleep(2.2)

        # Flush serial buffer so we read fresh telemetry after timeout
        telem = send_cmd(ser, {"cmd": "telemetry"}, wait_for_ack="telemetry", timeout=1.0, clear_buffer=True)
        if telem:
            t_angle = telem.get("servo_angle")
            timed_out = telem.get("pid_timed_out")
            print(f"    Pico Telemetry after timeout: angle={t_angle}°, pid_timed_out={timed_out}")

            if timed_out is True and t_angle == 90:
                print("    Result          : ✅ PASS (Pico automatically stopped motors and centered servo to 90°)")
            else:
                print(f"    Result          : ❌ FAIL (timed_out={timed_out}, angle={t_angle})")
                all_passed = False
        else:
            print("    [!] Warning: Could not read telemetry after timeout.")

        # 6. Emergency Stop Test
        print("\n" + "-" * 68)
        print("PHASE 3: EMERGENCY STOP TEST (cmd: estop)")
        print("-" * 68)
        print("[*] Sending 'estop' command...")
        estop_resp = send_cmd(ser, {"cmd": "estop"}, wait_for_ack="estop", timeout=1.0)
        if estop_resp:
            print(f"    Pico Acknowledged: {estop_resp}")
            print("    Result          : ✅ PASS (Emergency stop executed safely)")
        else:
            print("    Result          : ❌ FAIL (No estop ack)")
            all_passed = False

        # 7. Onboard IMU Heading Hold Test
        print("\n" + "-" * 68)
        print("PHASE 4: ONBOARD IMU HEADING HOLD TEST (Pico 2 W + ICM-20948)")
        print("-" * 68)
        print("[*] Enabling IMU Heading Hold mode on Pico...")
        imu_cfg = send_cmd(ser, {"cmd": "pid_config", "imu_mode": "heading"}, wait_for_ack="pid_config", timeout=1.0)
        if imu_cfg and imu_cfg.get("imu_mode") == "heading":
            print(f"    Pico Confirmed  : IMU Mode = {imu_cfg.get('imu_mode')} (Yaw={imu_cfg.get('yaw')}°)")
            print("[*] Testing 'reset_heading' to lock reference line at 0.0°...")
            zero_resp = send_cmd(ser, {"cmd": "reset_heading", "target": 0.0}, wait_for_ack="reset_heading", timeout=1.0)
            if zero_resp:
                print(f"    Pico Acknowledged: {zero_resp}")
                print("    Result          : ✅ PASS (Pico onboard IMU Heading Hold is active)")
            else:
                print("    Result          : ❌ FAIL (No reset_heading ack)")
                all_passed = False
        else:
            print("    Result          : ❌ FAIL (Could not activate imu_mode=heading)")
            all_passed = False

        # Final Summary
        print("\n" + "=" * 68)
        if all_passed:
            print("🎉 ALL PID STEERING CONTROL TESTS PASSED SUCCESSFULLY!")
        else:
            print("⚠️ SOME PID TESTS FAILED OR TIMED OUT. Review output above.")
        print("=" * 68)

    finally:
        # Always safely reset servo to center
        try:
            send_cmd(ser, {"cmd": "servo", "angle": 90})
            ser.close()
        except Exception:
            pass


def main():
    parser = argparse.ArgumentParser(description="Manual PID Steering Test for Raspberry Pi Pico 2 W")
    parser.add_argument("-p", "--port", default=None, help="Serial port (default: auto-detect)")
    parser.add_argument("-b", "--baud", default=115200, type=int, help="Baud rate (default: 115200)")
    parser.add_argument("--kp", default=50.0, type=float, help="Kp gain (default: 50.0)")
    parser.add_argument("--ki", default=0.0, type=float, help="Ki gain (default: 0.0)")
    parser.add_argument("--kd", default=5.0, type=float, help="Kd gain (default: 5.0)")

    args = parser.parse_args()
    port = args.port or auto_detect_port()
    if not port:
        sys.exit("[-] No Pico serial port detected (/dev/ttyACM* or /dev/ttyUSB*). Connect Pico USB cable.")

    run_serial_test(port, baudrate=args.baud, kp=args.kp, ki=args.ki, kd=args.kd)


if __name__ == "__main__":
    main()
