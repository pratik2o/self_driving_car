#!/usr/bin/env bash
# test_motors.sh - Runs the 0-100% forward & backward ramp test on L298N motors
set -e

DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

echo "[*] Running L298N Motor Test (0 -> 100% Forward & Backward)..."
python3 "$DIR/communication/pico_tool.py" run "$DIR/scripts/test_motors.py"

echo "[*] Restoring Pico main firmware (soft reset)..."
python3 "$DIR/communication/pico_tool.py" reset
echo "[+] Motor test complete and Pico main firmware restored!"

