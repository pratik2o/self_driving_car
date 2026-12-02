#!/usr/bin/env bash
# set_servo.sh - Set servo angle (0 to 180 degrees) via ROS 2 or directly over USB serial
set -e

DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
TARGET="${1:-90}"

if [ "$TARGET" = "-h" ] || [ "$TARGET" = "--help" ]; then
    echo "Usage: $0 [angle (0-180) | center | detach]"
    echo ""
    echo "Examples:"
    echo "  $0 90        # Center (90°)"
    echo "  $0 60        # Turn to 60°"
    echo "  $0 120       # Turn to 120°"
    echo "  $0 detach    # Relax / detach servo"
    exit 0
fi

# Check if ROS 2 bridge is currently running
if pgrep -f "bridge/bridge.py" > /dev/null; then
    if [ "$TARGET" = "detach" ]; then
        echo "[-] Detach is not mapped to ROS Int32; centering to 90°..."
        TARGET=90
    elif [ "$TARGET" = "center" ]; then
        TARGET=90
    fi
    echo "[*] ROS 2 Bridge is running. Publishing to /pico/servo..."
    if [ -f "/opt/ros/jazzy/setup.bash" ]; then
        source /opt/ros/jazzy/setup.bash
    fi
    ros2 topic pub --once /pico/servo std_msgs/msg/Int32 "{data: $TARGET}"
    exit 0
fi

# Otherwise, communicate directly via USB serial
python3 -c "
import sys, glob, json, time
try:
    import serial
except ImportError:
    sys.exit('Error: pyserial not installed')

target = '$TARGET'.strip().lower()
ports = glob.glob('/dev/ttyACM*') + glob.glob('/dev/ttyUSB*')
if not ports:
    sys.exit('[-] Error: No Pico serial port detected (/dev/ttyACM* or /dev/ttyUSB*)')

port = ports[0]
if target in ('detach', 'relax', 'off'):
    cmd = {'cmd': 'servo_detach'}
    desc = 'Detaching / relaxing servo'
elif target == 'center':
    cmd = {'cmd': 'servo', 'angle': 90}
    desc = 'Centering servo to 90°'
else:
    try:
        angle = int(float(target))
        angle = max(0, min(180, angle))
    except ValueError:
        sys.exit(f'[-] Invalid angle: {target}. Must be 0-180.')
    cmd = {'cmd': 'servo', 'angle': angle}
    desc = f'Setting servo angle to {angle}°'

print(f'[*] Connecting to Pico on {port}...')
s = serial.Serial(port, 115200, timeout=1.0)
time.sleep(0.05)
s.reset_input_buffer()

print(f'[*] {desc}...')
s.write((json.dumps(cmd) + '\n').encode('utf-8'))
s.flush()

start = time.time()
acked = False
while time.time() - start < 1.0:
    line = s.readline().decode('utf-8', errors='replace').strip()
    if line.startswith('{'):
        try:
            resp = json.loads(line)
            if resp.get('ack') in ('servo', 'servo_detach'):
                print(f'[+] Pico confirmed: {resp}')
                acked = True
                break
        except Exception:
            pass

if not acked:
    print('[+] Command sent!')
s.close()
"

