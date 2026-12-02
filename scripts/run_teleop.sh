#!/usr/bin/env bash
# run_teleop.sh - Launches the ROS 2 Jazzy UDP Teleoperation node for RadioMaster Pocket
set -e

DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

if [ -f "/opt/ros/jazzy/setup.bash" ]; then
    source /opt/ros/jazzy/setup.bash
else
    echo "[-] Error: /opt/ros/jazzy/setup.bash not found!"
    exit 1
fi

echo "[*] Sourced ROS 2 Jazzy."
echo "[*] Starting ROS 2 Radio Teleoperation Node..."
python3 "$DIR/teleop/teleop_node.py" "$@"

