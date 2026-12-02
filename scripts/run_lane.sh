#!/usr/bin/env bash
# run_lane.sh - Launches the ROS 2 Jazzy Camera Lane Following Perception Node
set -e

DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

if [ -f "/opt/ros/jazzy/setup.bash" ]; then
    source /opt/ros/jazzy/setup.bash
else
    echo "[-] Error: /opt/ros/jazzy/setup.bash not found!"
    exit 1
fi

echo "[*] Sourced ROS 2 Jazzy."
echo "[*] Starting ROS 2 Lane Perception Node..."
python3 "$DIR/perception/lane_node.py" "$@"

