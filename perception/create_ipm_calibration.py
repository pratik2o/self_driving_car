#!/usr/bin/env python3
"""Generate a reusable four-point IPM calibration JSON."""

import argparse
import json
from pathlib import Path

import cv2
import numpy as np


def parse_points(value):
    """Parse TL_X,TL_Y;TR_X,TR_Y;BR_X,BR_Y;BL_X,BL_Y."""
    try:
        points = [
            [float(coordinate) for coordinate in point.split(",")]
            for point in value.split(";")
        ]
    except ValueError as exc:
        raise argparse.ArgumentTypeError(
            "Coordinates must be numeric"
        ) from exc

    if len(points) != 4 or any(len(point) != 2 for point in points):
        raise argparse.ArgumentTypeError(
            "Exactly four x,y coordinate pairs are required"
        )

    points = np.asarray(points, dtype=np.float32)

    if not np.isfinite(points).all():
        raise argparse.ArgumentTypeError("Coordinates must be finite")

    return points


def validate_quadrilateral(points, width, height):
    if width <= 0 or height <= 0:
        raise ValueError("Source dimensions must be positive")

    if np.any(points[:, 0] < 0) or np.any(points[:, 0] >= width):
        raise ValueError("An X coordinate is outside the source image")

    if np.any(points[:, 1] < 0) or np.any(points[:, 1] >= height):
        raise ValueError("A Y coordinate is outside the source image")

    contour = points.reshape((-1, 1, 2))

    if not cv2.isContourConvex(contour):
        raise ValueError(
            "Points must form a convex quadrilateral in TL, TR, BR, BL order"
        )

    area = abs(cv2.contourArea(contour))

    if area < 100:
        raise ValueError("Selected quadrilateral is too small")


def generate_calibration(args):
    points = parse_points(args.points)

    validate_quadrilateral(
        points,
        args.width,
        args.height
    )

    destination = np.array(
        [
            [0, 0],
            [args.output_width - 1, 0],
            [args.output_width - 1, args.output_height - 1],
            [0, args.output_height - 1],
        ],
        dtype=np.float32
    )

    homography = cv2.getPerspectiveTransform(points, destination)

    if not np.isfinite(homography).all():
        raise ValueError("Generated homography contains invalid values")

    if abs(np.linalg.det(homography)) < 1e-12:
        raise ValueError("Generated homography is singular")

    config = {
        "source_image_width": args.width,
        "source_image_height": args.height,
        "source_points_px": points.tolist(),
        "destination_width_px": args.output_width,
        "destination_height_px": args.output_height,
        "homography": homography.tolist(),
        "point_order": [
            "top_left",
            "top_right",
            "bottom_right",
            "bottom_left"
        ],
        "physical_scale": None,
        "status": "pixel-calibrated; physical scale not established"
    }

    output = Path(args.output)
    output.parent.mkdir(parents=True, exist_ok=True)

    with output.open("w", encoding="utf-8") as f:
        json.dump(config, f, indent=4)

    print("IPM calibration generated successfully.")
    print(f"Source dimensions: {args.width}x{args.height}")
    print(f"BEV dimensions:    {args.output_width}x{args.output_height}")
    print(f"Calibration file:  {output}")
    print("\nSource points (TL, TR, BR, BL):")

    for name, point in zip(config["point_order"], points):
        print(f"  {name}: ({point[0]:.1f}, {point[1]:.1f})")

    print("\nPhysical scale: NOT established")


def main():
    parser = argparse.ArgumentParser(description=__doc__)

    parser.add_argument("--width", type=int, required=True,
                        help="Source image width")
    parser.add_argument("--height", type=int, required=True,
                        help="Source image height")
    parser.add_argument("--points", type=str, required=True,
                        help="Four pairs: TL;TR;BR;BL, each as x,y")
    parser.add_argument("--output-width", type=int, default=800)
    parser.add_argument("--output-height", type=int, default=600)
    parser.add_argument("--output", default="calibration/ipm_calibration.json")

    args = parser.parse_args()

    if args.output_width < 2 or args.output_height < 2:
        parser.error("Output dimensions must be at least 2x2")

    generate_calibration(args)


if __name__ == "__main__":
    main()
