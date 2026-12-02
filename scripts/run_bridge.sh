#!/usr/bin/env bash
#!/usr/bin/env bash
# run_bridge.sh - Launches the ROS 2 Jazzy Pico Bridge node
set -e

DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

if [ -f "/opt/ros/jazzy/setup.bash" ]; then
    source /opt/ros/jazzy/setup.bash
else
    echo "[-] Error: /opt/ros/jazzy/setup.bash not found!"
    exit 1
fi

echo "[*] Sourced ROS 2 Jazzy."
echo "[*] Starting ROS 2 Pico Bridge Node..."
python3 "$DIR/bridge/bridge.py" "$@"

