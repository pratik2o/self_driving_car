#!/usr/bin/env bash
# test_servo.sh - Runs safe 90° -> 60° -> 90° -> 120° -> 90° servo test
set -e

DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

echo "[*] Running Safe RC Servo Test (90° -> 60° -> 90° -> 120° -> 90°)..."
python3 "$DIR/communication/pico_tool.py" run "$DIR/scripts/test_servo.py"

