# RadioMaster Pocket / EdgeTX UDP Teleoperation Subsystem

Real-time, ultra-low latency analog teleoperation for the 1:10 autonomous vehicle using a **RadioMaster Pocket** (or any EdgeTX/OpenTX radio transmitter) connected via USB to a client computer, streaming high-rate raw stick and switch states over UDP to the Raspberry Pi 5.

```text
┌──────────────────────┐        USB HID        ┌─────────────────────────┐
│  RadioMaster Pocket  │ ────────────────────> │  radio_sender.py (PC)   │
│ (EdgeTX Joystick HID)│                       │ (Pygame Raw UDP Stream) │
└──────────────────────┘                       └────────────┬────────────┘
                                                            │ UDP Port 5005
                                                            │ (~30 Hz JSON)
                                                            ▼
                                               ┌─────────────────────────┐
                                               │ teleop_node.py (Pi 5)   │
                                               │ (rclpy Safety Node)     │
                                               └────────────┬────────────┘
                                                            │
                       ┌────────────────────────────────────┼───────────────────────────────────┐
                       ▼                                    ▼                                   ▼
             /cmd_vel (Twist)                       /pico/estop (Bool)              /pico/pid/config (String)
         [Manual Analog Driving]                  [Emergency Stop Latch]              [Auto PID Transition]
```

---

## 1. Radio Setup (EdgeTX USB Joystick HID Mode)

1. **Power on** your RadioMaster Pocket transmitter.
2. Plug a USB-C cable from the top USB-C port (data port) of the RadioMaster Pocket into your computer.
3. On the radio's screen popup, select **"USB Joystick (HID)"** (do NOT select USB Storage or Serial).
4. EdgeTX will now enumerate as a standard USB Game Controller / HID Joystick across Windows, macOS, and Linux without needing special drivers.

---

## 2. Channel Identification with `--print`

Because different EdgeTX model profiles, stick modes (Mode 1 vs Mode 2), and channel mixers assign switches to different axis or button numbers, **always verify your channels first before driving**:

On your computer:
```bash
cd robo/teleop/computer
pip install -r requirements.txt
python3 radio_sender.py --print
```

When you move sticks and flip switches, observe the console printout:
```text
[Seq 0142] Axes: [A0:+0.00 A1:-0.85 A2:+0.00 A3:+0.00 A4:+1.00 A5:-1.00 A6:-1.00] | Btns: [0000]
```
- Note down which axis responds to:
  - **Steering stick** (left/right) -> update `steer_axis` in `teleop_map.yaml`.
  - **Throttle stick** (up/down) -> update `throttle_axis` in `teleop_map.yaml`.
  - **SA Switch** (2-position arming) -> update `arm_switch.index`.
  - **SB Switch** (3-position drive mode) -> update `mode_switch.index`.
  - **SC Switch** (3-position speed ceiling) -> update `speed_switch.index`.

---

## 3. Switch Mapping Reference Table

| Switch / Stick | Function | Positions / Range | ROS 2 Output Action |
|---|---|---|---|
| **Right Stick (V)** | Throttle | `-1.0` (Rev) to `+1.0` (Fwd) | Scaled by speed limit into `/cmd_vel.linear.x` |
| **Left Stick (H)** | Steering | `-1.0` (Left) to `+1.0` (Right) | Mapped into `/cmd_vel.angular.z` |
| **SA (2-pos)** | Safety Arming | `Down/Off` = DISARMED<br/>`Up/On` = ARMED | Arms vehicle only if throttle is at zero and no E-Stop |
| **SB (3-pos)** | Drive Mode | `Pos 0 (Up)` = MANUAL<br/>`Pos 1 (Mid)` = AUTO<br/>`Pos 2 (Down)` = ESTOP | **MANUAL**: Publishes `/cmd_vel`<br/>**AUTO**: Enables onboard 50Hz PID (`motor_enable: 1`)<br/>**ESTOP**: Disarms & halts vehicle |
| **SC (3-pos)** | Speed Limit | `Pos 0 (Up)` = LOW (25%)<br/>`Pos 1 (Mid)` = MED (50%)<br/>`Pos 2 (Down)` = HIGH (100%) | Clamps maximum forward/reverse linear speed |
| **SE / Button 0** | Dedicated E-Stop | Pressed / Active | Immediate disarm, publishes `/pico/estop True` at 10 Hz |

---

## 4. Run Order (Step-by-Step)

### Step 1: Launch the ROS 2 Pico Bridge (on Raspberry Pi 5)
```bash
cd /home/pi/robo
./scripts/run_bridge.sh
```
*Confirms serial communication to Pico 2 W on `/dev/ttyACM0`.*

### Step 2: Launch the Teleop Node (on Raspberry Pi 5)
In a second terminal:
```bash
cd /home/pi/robo
./scripts/run_teleop.sh
```
*Node initializes in **DISARMED** state and begins listening on UDP port `5005`.*

### Step 3: Run the Radio Sender (on your Computer)
On your laptop / PC connected to the same Wi-Fi / Hotspot network:
```bash
cd robo/teleop/computer
python3 radio_sender.py --host 192.168.137.200 --port 5005 --print
```
*(Replace `192.168.137.200` with the actual IP address of your Raspberry Pi).*

---

## 5. Safety Failsafes & State Machine

1. **Starts DISARMED**: Motors will never activate immediately when the node starts.
2. **Zero-Throttle Arming Requirement**: Switching SA to ARMED while the throttle stick is held forward or backward will **reject arming**. The stick must be centered inside the deadband (`±0.05`) before the system arms.
3. **Latching E-Stop Lockout**: When an E-Stop is triggered (via switch SB, button, or comms loss), the system disarms immediately and enters a latched lockout. Releasing the E-Stop button **does NOT re-arm the car**. The arm switch (SA) **must be switched OFF and then ON again** while throttle is at zero to re-arm.
4. **Packet Loss Watchdog (300 ms)**: If Wi-Fi drops or `radio_sender.py` is closed, the node automatically disarms after `0.3s`, issues zero `/cmd_vel`, and repeatedly pulses `/pico/estop`.
5. **Auto Mode Isolation**: When entering `AUTO` mode, teleop never publishes `/cmd_vel` to avoid fighting autonomous lane tracking from `lane_node.py`. On exiting `AUTO`, onboard PID is disabled before `/cmd_vel` is restored.

---

## 6. First-Test Pre-Flight Checklist

- [ ] **Wheels off the ground**: Place the RC car chassis on a stand / block so the drive wheels can spin freely.
- [ ] **Radio plugged in**: Confirm EdgeTX displays the USB icon and "USB Joystick (HID)" is active.
- [ ] **Run with `--print`**: Check that stick neutral reads `0.00` and switches toggle cleanly.
- [ ] **Check Arming**: SA UP should report `ARM STATE: ARMED` in the Pi terminal.
- [ ] **Check Throttle**: Slowly push throttle forward; verify rear drive wheels spin forward and obey the 25% low speed ceiling.
- [ ] **Check Steering**: Move steering stick; verify front servo steers left and right smoothly without binding or buzzing.
- [ ] **Test Timeout Failsafe**: While holding slight throttle, unplug the USB cable or press `Ctrl+C` on `radio_sender.py`. Wheels must **stop spinning within 300 ms**, and the Pi terminal must log `packet timeout! Disarming and halting vehicle.`

---

## 7. Operating Limits & Wireless Considerations

- **Wi-Fi Latency**: Standard 2.4 GHz / 5 GHz Wi-Fi latency is typically 2–15 ms, which is well within the 33 ms period of 30 Hz control.
- **UDP Non-Blocking Queue**: The teleop node intentionally drains all incoming socket buffers every tick, processing only the freshest packet. This completely prevents buffer bloat and queued lag.
- **Out-of-Order Packet Dropping**: Sequence numbers are checked on every packet; out-of-order or duplicate UDP packets are safely discarded.

