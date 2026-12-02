#!/usr/bin/env bash
# test_pid.sh - Runs the manual PID steering test on the Raspberry Pi Pico 2 W
set -e

DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

echo "[*] Launching Pico 2 W PID Steering Test..."
python3 "$DIR/scripts/test_pid.py" "$@"
