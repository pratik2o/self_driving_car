"""
test_motors.py - Standalone L298N Motor Driver Test for Raspberry Pi Pico / Pico 2 W.
Wiring:
  ENA -> GP15 (PWM Motor A / Left)
  IN1 -> GP14 (Direction A1)
  IN2 -> GP13 (Direction A2)
  IN3 -> GP12 (Direction B1)
  IN4 -> GP11 (Direction B2)
  ENB -> GP10 (PWM Motor B / Right)
"""

import machine
import time

print("=== L298N Motor Driver Test Starting ===")

# Pin Setup
pin_in1 = machine.Pin(14, machine.Pin.OUT)
pin_in2 = machine.Pin(13, machine.Pin.OUT)
pwm_ena = machine.PWM(machine.Pin(15))
pwm_ena.freq(1000)

pin_in3 = machine.Pin(12, machine.Pin.OUT)
pin_in4 = machine.Pin(11, machine.Pin.OUT)
pwm_enb = machine.PWM(machine.Pin(10))
pwm_enb.freq(1000)

def stop():
    pwm_ena.duty_u16(0)
    pwm_enb.duty_u16(0)
    pin_in1.value(0)
    pin_in2.value(0)
    pin_in3.value(0)
    pin_in4.value(0)

def set_left(speed):
    # speed: -100 to +100
    if speed > 0:
        pin_in1.value(1)
        pin_in2.value(0)
        duty = int(min(100, speed) / 100.0 * 65535)
    elif speed < 0:
        pin_in1.value(0)
        pin_in2.value(1)
        duty = int(min(100, abs(speed)) / 100.0 * 65535)
    else:
        pin_in1.value(0)
        pin_in2.value(0)
        duty = 0
    pwm_ena.duty_u16(duty)

def set_right(speed):
    # speed: -100 to +100
    if speed > 0:
        pin_in3.value(1)
        pin_in4.value(0)
        duty = int(min(100, speed) / 100.0 * 65535)
    elif speed < 0:
        pin_in3.value(0)
        pin_in4.value(1)
        duty = int(min(100, abs(speed)) / 100.0 * 65535)
    else:
        pin_in3.value(0)
        pin_in4.value(0)
        duty = 0
    pwm_enb.duty_u16(duty)

try:
    stop()
    time.sleep(0.5)

    # 1. FORWARD: Ramp from 0 to 100%
    print("\n[+] Testing FORWARD: 0% -> 100%...")
    for spd in range(0, 105, 10):
        print(f"    Forward Speed: {spd}%")
        set_left(spd)
        set_right(spd)
        time.sleep(0.3)
    
    print("    Holding at 100% FORWARD for 1 second...")
    time.sleep(1.0)

    # Slow down to stop
    for spd in range(100, -1, -20):
        set_left(spd)
        set_right(spd)
        time.sleep(0.1)

    stop()
    print("[+] Motors stopped. Pausing 1 second...")
    time.sleep(1.0)

    # 2. BACKWARD: Ramp from 0 to 100%
    print("\n[+] Testing BACKWARD: 0% -> 100%...")
    for spd in range(0, 105, 10):
        print(f"    Backward Speed: {spd}%")
        set_left(-spd)
        set_right(-spd)
        time.sleep(0.3)

    print("    Holding at 100% BACKWARD for 1 second...")
    time.sleep(1.0)

    # Slow down to stop
    for spd in range(100, -1, -20):
        set_left(-spd)
        set_right(-spd)
        time.sleep(0.1)

    stop()
    print("\n[+] Motor test complete! Both motors stopped safely.")

except KeyboardInterrupt:
    print("\n[-] Interrupted by user.")
finally:
    stop()

