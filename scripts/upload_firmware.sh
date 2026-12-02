#!/usr/bin/env bash
# upload_firmware.sh - Uploads MicroPython firmware to Raspberry Pi Pico
set -e

DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
echo "[*] Uploading firmware to Pico..."
python3 "$DIR/communication/pico_tool.py" upload "$DIR/pico_firmware/main.py" main.py
echo "[*] Soft resetting Pico..."
python3 "$DIR/communication/pico_tool.py" reset
echo "[+] Firmware upload successful! Pico is running."

