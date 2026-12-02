#!/usr/bin/env python3
"""Headless IPM/BEV transformer for images, videos and V4L2 cameras."""

import argparse
import json
import time
from pathlib import Path

import cv2
import numpy as np


class IPMTransformer:
    def __init__(self, calibration_file):
        with open(calibration_file, "r", encoding="utf-8") as f:
            cfg = json.load(f)

        self.src_w = int(cfg["source_image_width"])
        self.src_h = int(cfg["source_image_height"])
        self.dst_w = int(cfg["destination_width_px"])
        self.dst_h = int(cfg["destination_height_px"])
        self.H = np.asarray(cfg["homography"], dtype=np.float64)

        if min(self.src_w, self.src_h, self.dst_w, self.dst_h) <= 0:
            raise ValueError("Calibration dimensions must be positive")

        if self.H.shape != (3, 3) or not np.isfinite(self.H).all():
            raise ValueError("Homography must be a finite 3x3 matrix")

        if abs(np.linalg.det(self.H)) < 1e-12:
            raise ValueError("Homography matrix is singular")

    def transform(self, frame):
        if frame is None or frame.ndim < 2:
            raise ValueError("Invalid input frame")

        height, width = frame.shape[:2]

        if (width, height) != (self.src_w, self.src_h):
            raise ValueError(
                f"Frame is {width}x{height}, but calibration expects "
                f"{self.src_w}x{self.src_h}. Recalibrate or change camera resolution."
            )

        return cv2.warpPerspective(
            frame,
            self.H,
            (self.dst_w, self.dst_h),
            flags=cv2.INTER_LINEAR,
            borderMode=cv2.BORDER_CONSTANT
        )


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)

    parser.add_argument("--source", required=True,
                        help="Image/video path or camera index, e.g. 0")
    parser.add_argument("--calibration", required=True,
                        help="Path to IPM calibration JSON")
    parser.add_argument("--output", required=True,
                        help="Output image or video path")
    parser.add_argument("--camera-width", type=int, default=640)
    parser.add_argument("--camera-height", type=int, default=480)
    parser.add_argument("--fps", type=float, default=20.0)
    parser.add_argument("--max-frames", type=int, default=0,
                        help="Maximum frames; 0 means until stream ends")
    parser.add_argument("--snapshot-every", type=int, default=0,
                        help="Save an additional JPG every N frames")
    parser.add_argument("--fourcc", default="mp4v")

    return parser.parse_args()


def main():
    args = parse_args()

    if args.max_frames < 0 or args.snapshot_every < 0 or args.fps <= 0:
        raise ValueError("FPS must be positive; frame limits cannot be negative")

    ipm = IPMTransformer(args.calibration)
    source_path = Path(args.source)
    output_path = Path(args.output)
    output_path.parent.mkdir(parents=True, exist_ok=True)

    # Still image input
    if source_path.is_file():
        frame = cv2.imread(str(source_path))

        if frame is None:
            raise RuntimeError(f"Could not read image: {source_path}")

        bev = ipm.transform(frame)

        if not cv2.imwrite(str(output_path), bev):
            raise RuntimeError(f"Could not write output: {output_path}")

        print(f"Input: {source_path} ({frame.shape[1]}x{frame.shape[0]})")
        print(f"BEV:   {output_path} ({bev.shape[1]}x{bev.shape[0]})")
        return

    # Video or camera input
    source = int(args.source) if args.source.isdigit() else args.source

    if isinstance(source, int):
        cap = cv2.VideoCapture(source, cv2.CAP_V4L2)
    else:
        cap = cv2.VideoCapture(source)

    if not cap.isOpened():
        raise RuntimeError(f"Could not open source: {args.source}")

    writer = None
    frame_count = 0
    start = time.perf_counter()

    try:
        if isinstance(source, int):
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, args.camera_width)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, args.camera_height)

            actual_w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
            actual_h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
            print(f"Camera requested: {args.camera_width}x{args.camera_height}")
            print(f"Camera reported:  {actual_w}x{actual_h}")

        while args.max_frames == 0 or frame_count < args.max_frames:
            ok, frame = cap.read()

            if not ok:
                if frame_count == 0:
                    raise RuntimeError("Source opened but returned no frames")
                break

            bev = ipm.transform(frame)

            if writer is None:
                height, width = bev.shape[:2]
                writer = cv2.VideoWriter(
                    str(output_path),
                    cv2.VideoWriter_fourcc(*args.fourcc),
                    args.fps,
                    (width, height)
                )

                if not writer.isOpened():
                    raise RuntimeError(f"Could not create video: {output_path}")

                print(f"Input frame: {frame.shape[1]}x{frame.shape[0]}")
                print(f"BEV output:  {width}x{height}")
                print(f"Writing:     {output_path}")

            writer.write(bev)
            frame_count += 1

            if args.snapshot_every and frame_count % args.snapshot_every == 0:
                snapshot = output_path.parent / (
                    f"{output_path.stem}_{frame_count:06d}.jpg"
                )

                if not cv2.imwrite(str(snapshot), bev):
                    print(f"WARNING: Could not save {snapshot}")
                else:
                    print(f"Snapshot: {snapshot}")

            if frame_count % 50 == 0:
                elapsed = time.perf_counter() - start
                print(
                    f"Frames: {frame_count} | "
                    f"average processing FPS: {frame_count / elapsed:.2f}"
                )

    finally:
        cap.release()
        if writer is not None:
            writer.release()

    elapsed = time.perf_counter() - start
    print(f"\nProcessed frames: {frame_count}")
    print(f"Elapsed time: {elapsed:.2f}s")

    if frame_count:
        print(f"Average processing FPS: {frame_count / elapsed:.2f}")

    print(f"Output: {output_path}")


if __name__ == "__main__":
    main()
