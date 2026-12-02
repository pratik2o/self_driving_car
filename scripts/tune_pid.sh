#!/usr/bin/env bash
# tune_pid.sh - Interactive PID tuning console for Pico 2 W
set -e

DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
python3 "$DIR/scripts/tune_pid.py" "$@"

