#!/usr/bin/env python3
"""
test_video.py - Offline verification script for lane detection (No ROS, No Hardware).
Runs process_frame over a test video file, resizes to 640x480, runs headless,
and computes lane detection statistics.
"""

import argparse
import sys
from pathlib import Path
import cv2
import numpy as np

# Ensure perception directory is in sys.path
SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

from lane_detection import process_frame


def parse_args():
    parser = argparse.ArgumentParser(description="Offline test for lane detection on video.")
    default_video = str(SCRIPT_DIR / "sample" / "test.mp4")
    parser.add_argument("--source", type=str, default=default_video,
                        help=f"Path to input video file (default: {default_video})")
    parser.add_argument("--save-debug", type=str, default=None,
                        help="Optional directory to save every 30th annotated frame as PNG")
    parser.add_argument("--canny-low", type=int, default=50)
    parser.add_argument("--canny-high", type=int, default=150)
    parser.add_argument("--hough-threshold", type=int, default=25)
    parser.add_argument("--min-line-length", type=int, default=25)
    parser.add_argument("--max-line-gap", type=int, default=60)
    parser.add_argument("--roi-top", type=float, default=0.55)
    parser.add_argument("--lookahead", type=float, default=0.75)
    return parser.parse_args()


def main():
    args = parse_args()
    source_path = Path(args.source)
    if not source_path.exists():
        sys.exit(f"Error: Source video file not found: {source_path}")

    cap = cv2.VideoCapture(str(source_path))
    if not cap.isOpened():
        sys.exit(f"Error: Could not open video file: {source_path}")

    save_debug_dir = None
    if args.save_debug:
        save_debug_dir = Path(args.save_debug)
        save_debug_dir.mkdir(parents=True, exist_ok=True)
        print(f"[*] Saving every 30th debug frame to: {save_debug_dir}")

    total_frames = 0
    valid_frames = 0
    normalized_errors = []
    smoothed_error = None

    target_width = 640
    target_height = 480
    half_width = target_width / 2.0

    print(f"[*] Processing video: {source_path}")
    while True:
        ret, frame = cap.read()
        if not ret:
            break

        total_frames += 1
        frame_resized = cv2.resize(frame, (target_width, target_height))

        annotated, roi_edges, smoothed_error, valid_error = process_frame(
            frame_resized, args, smoothed_error
        )

        if valid_error is not None:
            valid_frames += 1
            norm_err = valid_error / half_width
            normalized_errors.append(norm_err)

        if save_debug_dir and (total_frames % 30 == 0):
            out_file = save_debug_dir / f"frame_{total_frames:04d}.png"
            cv2.imwrite(str(out_file), annotated)

    cap.release()

    if total_frames == 0:
        sys.exit("Error: No frames read from video.")

    valid_pct = (valid_frames / total_frames) * 100.0
    print("\n" + "=" * 50)
    print("           LANE DETECTION OFFLINE RESULTS")
    print("=" * 50)
    print(f"Total Frames        : {total_frames}")
    print(f"Valid Lane Frames   : {valid_frames} ({valid_pct:.1f}%)")

    if normalized_errors:
        min_err = min(normalized_errors)
        max_err = max(normalized_errors)
        mean_err = sum(normalized_errors) / len(normalized_errors)
        print(f"Min Normalized Error : {min_err:+.4f}")
        print(f"Max Normalized Error : {max_err:+.4f}")
        print(f"Mean Normalized Error: {mean_err:+.4f}")
    else:
        print("No valid lane frames detected.")
    print("=" * 50)


if __name__ == "__main__":
    main()

