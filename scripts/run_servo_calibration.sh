#!/usr/bin/env bash
# run_servo_calibration.sh - Executes safe servo calibration on Pico GP18
set -e

DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

echo "[*] Launching Safe Servo Calibration on Pico 2 W (GP18)..."
python3 "$DIR/communication/pico_tool.py" run "$DIR/scripts/servo_calibration.py"

