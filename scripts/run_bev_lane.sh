#!/usr/bin/env bash
# run_bev_lane.sh - Launches the Metric BEV Lane Perception & Pure Pursuit Node
set -e

DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

# Hard safety check: Do not run lane_node.py and bev_lane_node.py together
if pgrep -f "lane_node.py" > /dev/null; then
    echo "[-] Error: lane_node.py is currently running! Only one perception node may run at a time."
    echo "    Stop lane_node.py first before running bev_lane_node.py."
    exit 1
fi

if [ -f "/opt/ros/jazzy/setup.bash" ]; then
    source /opt/ros/jazzy/setup.bash
else
    echo "[-] Error: /opt/ros/jazzy/setup.bash not found!"
    exit 1
fi

echo "[*] Sourced ROS 2 Jazzy."
echo "[*] Starting Metric BEV Lane Perception Node..."

CONFIG_FILE="$DIR/config/bev_lane_params.yaml"

if [ -f "$CONFIG_FILE" ]; then
    echo "[*] Using parameter file: $CONFIG_FILE"
    exec python3 "$DIR/perception/bev_lane_node.py" --ros-args --params-file "$CONFIG_FILE" "$@"
else
    exec python3 "$DIR/perception/bev_lane_node.py" "$@"
fi
