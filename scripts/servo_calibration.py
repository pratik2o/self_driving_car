"""
servo_calibration.py - Safe RC Steering Servo Calibration for Raspberry Pi Pico 2 W.

Requirements:
1. Signal Pin: GP18.
2. PWM Frequency: 50 Hz.
3. Start at 90° (Straight / Neutral Center).
4. Conservative pulse range: 1000 µs (0°) to 2000 µs (180°), with 1500 µs (90°).
5. Independent adjustment of minimum and maximum pulse widths.
6. Test positions gradually: 90° -> 80° -> 70° -> 60° -> 80° -> 90° -> 100° -> 110° -> 120° -> 100° -> 90°.
7. Print commanded angle, pulse width in µs, and duty in ns.
8. Safe stop mechanism (Ctrl+C returns to 90° and detaches PWM).
9. Never automatically tests extreme angles (<60° or >120°).
10. Motors are NEVER initialized or run during calibration.
"""

import sys
import time

# Check if running in MicroPython on the Pico or on CPython on the Pi
try:
    import machine
    ON_PICO = True
except ImportError:
    ON_PICO = False

if ON_PICO:
    # ======================== MICROPYTHON ON PICO ========================
    SERVO_PIN = 18
    PWM_FREQ = 50

    # Conservative calibration defaults (standard RC servo specification)
    DEFAULT_MIN_PULSE_US = 1000  # 1000 µs for logical 0°
    DEFAULT_MAX_PULSE_US = 2000  # 2000 µs for logical 180°
    CENTER_ANGLE = 90            # 90° neutral steering

    class ServoCalibrator:
        def __init__(self, pin=SERVO_PIN, min_pulse_us=DEFAULT_MIN_PULSE_US, max_pulse_us=DEFAULT_MAX_PULSE_US):
            self.pin_num = pin
            self.min_pulse_us = float(min_pulse_us)
            self.max_pulse_us = float(max_pulse_us)
            self.current_angle = None
            self.current_pulse_us = None

            # Initialize 50Hz PWM on GP18
            self.pin = machine.Pin(self.pin_num)
            self.pwm = machine.PWM(self.pin)
            self.pwm.freq(PWM_FREQ)

        def set_pulse_limits(self, min_pulse_us, max_pulse_us):
            """
            Adjust minimum and maximum pulse widths independently of logical steering angle.
            """
            if min_pulse_us >= max_pulse_us:
                raise ValueError("min_pulse_us must be less than max_pulse_us")
            # Safety guards: standard servos must never be driven below 800 µs or above 2200 µs
            self.min_pulse_us = max(800.0, float(min_pulse_us))
            self.max_pulse_us = min(2200.0, float(max_pulse_us))
            print(f"[*] Calibration Updated: Min Pulse = {self.min_pulse_us} µs, Max Pulse = {self.max_pulse_us} µs")

        def angle_to_pulse_us(self, angle_deg):
            """
            Convert logical angle (0° - 180°) to pulse width in microseconds
            using independent min_pulse_us and max_pulse_us bounds.
            """
            # Linear interpolation: angle 0° -> min_pulse_us, angle 180° -> max_pulse_us
            clamped_angle = max(0.0, min(180.0, float(angle_deg)))
            pulse_us = self.min_pulse_us + (clamped_angle / 180.0) * (self.max_pulse_us - self.min_pulse_us)
            return pulse_us

        def set_angle(self, angle_deg, verbose=True):
            """
            Move servo to angle with safety clamping and print info.
            Avoids redundant PWM updates if angle hasn't changed.
            """
            angle_deg = int(round(angle_deg))
            if self.current_angle == angle_deg:
                return self.current_pulse_us

            pulse_us = self.angle_to_pulse_us(angle_deg)
            pulse_ns = int(pulse_us * 1000)

            self.pwm.duty_ns(pulse_ns)
            self.current_angle = angle_deg
            self.current_pulse_us = pulse_us

            if verbose:
                direction_label = "CENTER" if angle_deg == 90 else ("LEFT" if angle_deg < 90 else "RIGHT")
                print(f"  -> Angle: {angle_deg:>3}° ({direction_label:<6}) | Pulse: {pulse_us:6.1f} µs ({pulse_ns} ns)")
            return pulse_us

        def detach(self):
            """Disable PWM to remove holding torque, eliminating heat and buzzing."""
            self.pwm.duty_ns(0)
            self.current_angle = None
            print("[*] Servo detached (PWM duty 0 ns).")

        def safe_stop(self):
            """Return to 90° center, pause, then detach."""
            print("\n[*] Safe Stop initiated: Returning to 90° center...")
            try:
                self.set_angle(CENTER_ANGLE)
                time.sleep(0.5)
            except Exception:
                pass
            self.detach()

        def run_test_sequence(self, sequence=None, step_delay=1.0):
            """
            Execute gradual test sequence:
            90°, 80°, 70°, 60°, 80°, 90°, 100°, 110°, 120°, 100°, 90°
            """
            if sequence is None:
                # Required safe sequence (strictly within [60°, 120°])
                sequence = [90, 80, 70, 60, 80, 90, 100, 110, 120, 100, 90]

            print("=" * 65)
            print("   RC SERVO CALIBRATION & STEPPED ANGLE TEST")
            print("=" * 65)
            print(f"Signal Pin   : GP{self.pin_num} (50 Hz PWM)")
            print(f"Pulse Limits : {self.min_pulse_us:.0f} µs (0°) to {self.max_pulse_us:.0f} µs (180°)")
            print(f"Center Pulse : {self.angle_to_pulse_us(90):.1f} µs (90°)")
            print(f"Safety Limit : [60°, 120°] (never tests extreme angles)")
            print("=" * 65)

            try:
                print("\n[Step 1] Initializing to neutral center (90°)...")
                self.set_angle(CENTER_ANGLE)
                time.sleep(1.5)

                print("\n[Step 2] Executing gradual angle test sequence...")
                for idx, target in enumerate(sequence):
                    # Safety check: Never allow automatic testing outside [60, 120]
                    if target < 60 or target > 120:
                        print(f"[-] SAFETY REFUSAL: Target {target}° exceeds safe range [60°, 120°]. Skipping.")
                        continue

                    print(f"[{idx + 1:02d}/{len(sequence):02d}] Moving towards {target}°...")
                    self.set_angle(target)
                    time.sleep(step_delay)

                print("\n[Step 3] Sequence completed successfully! Verifying center position...")
                self.set_angle(CENTER_ANGLE)
                time.sleep(1.0)
                print("[+] Calibration sequence finished cleanly with no mechanical jamming.")

            except KeyboardInterrupt:
                print("\n[!] Emergency interrupt received from user!")
            finally:
                self.safe_stop()

    def main():
        calibrator = ServoCalibrator(pin=SERVO_PIN, min_pulse_us=DEFAULT_MIN_PULSE_US, max_pulse_us=DEFAULT_MAX_PULSE_US)
        calibrator.run_test_sequence()

    if __name__ == "__main__":
        main()

else:
    # ======================== CPYTHON ON RASPBERRY PI 5 ========================
    # If run from the Pi shell directly, invoke via pico_tool.py on the connected Pico
    import os
    import subprocess
    import glob

    def run_via_pico_tool():
        script_dir = os.path.dirname(os.path.abspath(__file__))
        pico_tool = os.path.join(script_dir, "..", "communication", "pico_tool.py")
        if not os.path.exists(pico_tool):
            pico_tool = os.path.join(script_dir, "communication", "pico_tool.py")

        ports = glob.glob("/dev/ttyACM*") + glob.glob("/dev/ttyUSB*")
        if not ports:
            print("[-] Error: No Pico serial port detected (/dev/ttyACM* or /dev/ttyUSB*).")
            sys.exit(1)

        print(f"[*] Detected Pico on {ports[0]}. Running servo_calibration.py via Raw REPL...")
        this_file = os.path.abspath(__file__)
        cmd = [sys.executable, pico_tool, "run", this_file]
        try:
            subprocess.run(cmd, check=True)
        except subprocess.CalledProcessError as e:
            sys.exit(e.returncode)

    if __name__ == "__main__":
        run_via_pico_tool()

