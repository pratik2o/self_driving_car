#!/usr/bin/env bash
# teleop.sh - Launches interactive WASD keyboard control for RC Car
set -e

DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

if [ -f "/opt/ros/jazzy/setup.bash" ]; then
    source /opt/ros/jazzy/setup.bash
fi

python3 "$DIR/scripts/teleop_wasd.py" "$@"

