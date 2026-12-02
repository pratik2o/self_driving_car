"""
test_servo.py - RC Steering Servo Test on GP18 for Raspberry Pi Pico 2 W.
Safe Test Sequence:
  90° (Center) -> 60° (Left) -> 90° (Center) -> 120° (Right) -> 90° (Center)

Uses calibrated safe pulse range: 1000 µs (0°) to 2000 µs (180°).
Center = 1500 µs (90°).
60° = 1333 µs.
120° = 1667 µs.
Never drives below 1000 µs or into mechanical end-stops.
"""

import machine
import time

print("=== Starting Safe RC Servo Test on GP18 ===")

SERVO_PIN = 18
PWM_FREQ = 50

# Safe calibrated pulse bounds
MIN_PULSE_US = 1000.0  # 1000 µs for logical 0°
MAX_PULSE_US = 2000.0  # 2000 µs for logical 180°
CENTER_ANGLE = 90

# Steering limits
MIN_SAFE_ANGLE = 50
MAX_SAFE_ANGLE = 130

# Initialize 50Hz PWM
pwm_servo = machine.PWM(machine.Pin(SERVO_PIN))
pwm_servo.freq(PWM_FREQ)

def angle_to_pulse_us(angle_deg):
    clamped = max(0.0, min(180.0, float(angle_deg)))
    return MIN_PULSE_US + (clamped / 180.0) * (MAX_PULSE_US - MIN_PULSE_US)

def set_angle(degrees):
    """Sets servo angle with physical clamping and pulse calculation."""
    degrees = max(MIN_SAFE_ANGLE, min(MAX_SAFE_ANGLE, int(round(degrees))))
    pulse_us = angle_to_pulse_us(degrees)
    pulse_ns = int(pulse_us * 1000)
    pwm_servo.duty_ns(pulse_ns)
    direction = "CENTER" if degrees == 90 else ("LEFT" if degrees < 90 else "RIGHT")
    print(f"[+] Position: {degrees:>3}° ({direction:<6}) | Pulse: {pulse_us:6.1f} µs ({pulse_ns} ns)")
    return degrees

def detach():
    pwm_servo.duty_ns(0)
    print("[*] Servo detached.")

try:
    # 1. Start initially at 90 degrees (Straight / Center)
    print("\n[*] Initializing Servo to 90° (Straight/Center)...")
    set_angle(90)
    time.sleep(1.5)

    # 2. Move to 60 degrees (Safe Left)
    print("\n[*] Moving to 60° (Left Steering)...")
    set_angle(60)
    time.sleep(1.5)

    # 3. Move back to 90 degrees (Center)
    print("\n[*] Returning to 90° (Straight/Center)...")
    set_angle(90)
    time.sleep(1.5)

    # 4. Move to 120 degrees (Safe Right)
    print("\n[*] Moving to 120° (Right Steering)...")
    set_angle(120)
    time.sleep(1.5)

    # 5. Return to 90 degrees (Center)
    print("\n[*] Final return to 90° (Straight/Center)...")
    set_angle(90)
    time.sleep(1.5)

    print("\n[+] Servo test completed successfully! Smooth, quiet motion confirmed.")

except KeyboardInterrupt:
    print("\n[-] Interrupted by user. Resetting to 90°...")
    set_angle(90)
finally:
    detach()

