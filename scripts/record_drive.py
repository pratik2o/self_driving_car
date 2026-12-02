#!/usr/bin/env python3
"""Record a drive video from the onboard camera. Headless — works over SSH.

Usage:
    python3 scripts/record_drive.py                     # default 640x480, saves to recordings/
    python3 scripts/record_drive.py --width 1280 --height 720
    python3 scripts/record_drive.py -o my_run.mp4       # custom output filename
    python3 scripts/record_drive.py --max-seconds 60    # auto-stop after 60s

Press Ctrl+C to stop recording.
"""

import argparse
import signal
import sys
import time
from datetime import datetime
from pathlib import Path

import cv2


def parse_args():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("-c", "--camera", type=int, default=0,
                   help="V4L2 camera index (default: 0)")
    p.add_argument("-W", "--width", type=int, default=640)
    p.add_argument("-H", "--height", type=int, default=480)
    p.add_argument("--fps", type=float, default=30.0,
                   help="Target recording FPS (default: 30)")
    p.add_argument("-o", "--output", type=str, default=None,
                   help="Output file path (default: recordings/<timestamp>.mp4)")
    p.add_argument("--max-seconds", type=float, default=0,
                   help="Auto-stop after N seconds (0 = unlimited)")
    p.add_argument("--fourcc", type=str, default="mp4v",
                   help="FourCC codec (default: mp4v)")
    return p.parse_args()


def main():
    args = parse_args()

    # Output path
    if args.output:
        out_path = Path(args.output)
    else:
        rec_dir = Path(__file__).resolve().parent.parent / "recordings"
        rec_dir.mkdir(exist_ok=True)
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        out_path = rec_dir / f"drive_{stamp}.mp4"

    out_path.parent.mkdir(parents=True, exist_ok=True)

    # Open camera
    cap = cv2.VideoCapture(args.camera, cv2.CAP_V4L2)
    if not cap.isOpened():
        sys.exit(f"ERROR: Cannot open camera index {args.camera}")

    cap.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

    actual_w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    actual_h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))

    # Measure actual camera FPS before recording
    print(f"📏 Measuring actual camera FPS... ", end="", flush=True)
    warmup_frames = 30
    warmup_start = time.monotonic()
    for _ in range(warmup_frames):
        cap.read()
    warmup_elapsed = time.monotonic() - warmup_start
    measured_fps = warmup_frames / warmup_elapsed if warmup_elapsed > 0 else args.fps
    record_fps = round(measured_fps, 2)
    print(f"{record_fps} FPS")

    # Writer — use measured FPS so playback matches real time
    fourcc = cv2.VideoWriter_fourcc(*args.fourcc)
    writer = cv2.VideoWriter(str(out_path), fourcc, record_fps, (actual_w, actual_h))
    if not writer.isOpened():
        cap.release()
        sys.exit(f"ERROR: Cannot create video writer for {out_path}")

    # Graceful shutdown on Ctrl+C
    stop = False

    def on_signal(sig, frame):
        nonlocal stop
        stop = True

    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)

    print(f"🎬 Recording: {out_path}")
    print(f"   Camera:    /dev/video{args.camera} ({actual_w}x{actual_h})")
    print(f"   FPS:       {record_fps} (measured from camera)")
    if args.max_seconds > 0:
        print(f"   Max time:  {args.max_seconds}s")
    print(f"   Press Ctrl+C to stop.\n")

    frames = 0
    start = time.monotonic()

    try:
        while not stop:
            ok, frame = cap.read()
            if not ok:
                print("WARNING: Dropped frame")
                continue

            writer.write(frame)
            frames += 1

            elapsed = time.monotonic() - start

            # Progress every ~2 seconds
            if frames % (max(1, int(record_fps)) * 2) == 0:
                actual_fps = frames / elapsed if elapsed > 0 else 0
                print(f"  ⏺  {elapsed:.1f}s | {frames} frames | {actual_fps:.1f} FPS")

            # Auto-stop
            if args.max_seconds > 0 and elapsed >= args.max_seconds:
                print(f"\n⏱  Reached {args.max_seconds}s limit.")
                break

    finally:
        writer.release()
        cap.release()

        elapsed = time.monotonic() - start
        size_mb = out_path.stat().st_size / (1024 * 1024) if out_path.exists() else 0

        print(f"\n✅ Saved: {out_path}")
        print(f"   Frames:   {frames}")
        print(f"   Duration: {elapsed:.1f}s")
        print(f"   Size:     {size_mb:.1f} MB")
        if frames > 0:
            print(f"   Avg FPS:  {frames / elapsed:.1f}")


if __name__ == "__main__":
    main()

