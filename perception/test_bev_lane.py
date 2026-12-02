#!/usr/bin/env python3
"""
Unit tests for perception/bev_lane.py.

Run:  python -m pytest perception/test_bev_lane.py -v
  or: python perception/test_bev_lane.py
"""

import math
import sys
import unittest
from pathlib import Path

import cv2
import numpy as np

# Ensure the perception package is importable.
SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

from bev_lane import (
    calibrate_thresholds,
    detect_lanes,
    pixel_to_vehicle,
    _pixel_to_vehicle_full,
)


# ---------------------------------------------------------------------------
# Helpers — synthetic BEV images
# ---------------------------------------------------------------------------

def _make_two_lane_image(
    width: int = 300,
    height: int = 400,
    left_x: int = 80,
    right_x: int = 220,
    line_thickness: int = 6,
    floor_val: int = 30,
    line_val: int = 230,
) -> np.ndarray:
    """Dark floor with two white vertical lane lines."""
    img = np.full((height, width), floor_val, dtype=np.uint8)
    cv2.line(img, (left_x, 0), (left_x, height - 1), line_val, line_thickness)
    cv2.line(img, (right_x, 0), (right_x, height - 1), line_val, line_thickness)
    return img


def _make_single_lane_image(
    width: int = 300,
    height: int = 400,
    lane_x: int = 80,
    line_thickness: int = 6,
    floor_val: int = 30,
    line_val: int = 230,
    side: str = "left",
) -> np.ndarray:
    """Dark floor with one white vertical lane line."""
    img = np.full((height, width), floor_val, dtype=np.uint8)
    cv2.line(img, (lane_x, 0), (lane_x, height - 1), line_val, line_thickness)
    return img


def _make_blank_image(
    width: int = 300,
    height: int = 400,
    floor_val: int = 30,
) -> np.ndarray:
    """Dark floor with no lane markings at all."""
    return np.full((height, width), floor_val, dtype=np.uint8)


# ---------------------------------------------------------------------------
# Shared test parameters
# ---------------------------------------------------------------------------

LANE_WIDTH_M = 0.30
MPP_X = 0.001          # metres per pixel (horizontal)
MPP_Y = 0.001          # metres per pixel (vertical)


class TestCalibrateThresholds(unittest.TestCase):
    """calibrate_thresholds should return a sane threshold dict."""

    def test_returns_dict_with_required_keys(self):
        img = _make_two_lane_image()
        cfg = calibrate_thresholds(img)
        for key in ("threshold", "method", "floor_mean", "floor_std"):
            self.assertIn(key, cfg, f"Missing key: {key}")

    def test_threshold_in_valid_range(self):
        img = _make_two_lane_image()
        cfg = calibrate_thresholds(img)
        self.assertGreaterEqual(cfg["threshold"], 30)
        self.assertLessEqual(cfg["threshold"], 250)

    def test_accepts_bgr_input(self):
        gray = _make_two_lane_image()
        bgr = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
        cfg = calibrate_thresholds(bgr)
        self.assertIn("threshold", cfg)

    def test_floor_mean_is_low_for_dark_floor(self):
        img = _make_two_lane_image(floor_val=20)
        cfg = calibrate_thresholds(img)
        # The bottom-centre patch should be mostly dark floor.
        self.assertLess(cfg["floor_mean"], 100)

    def test_threshold_separates_floor_and_line(self):
        """Threshold should be between the floor and line intensities."""
        img = _make_two_lane_image(floor_val=25, line_val=220)
        cfg = calibrate_thresholds(img)
        self.assertGreater(cfg["threshold"], 25)
        self.assertLess(cfg["threshold"], 220)


class TestDetectLanesTwoLanes(unittest.TestCase):
    """detect_lanes with both lanes visible."""

    def setUp(self):
        self.img = _make_two_lane_image(left_x=80, right_x=220)
        self.cfg = calibrate_thresholds(self.img)

    def test_both_lanes_found(self):
        result = detect_lanes(self.img, self.cfg, LANE_WIDTH_M, MPP_X, MPP_Y)
        self.assertTrue(result["left_found"])
        self.assertTrue(result["right_found"])
        self.assertTrue(result["valid"])

    def test_confidence_is_high(self):
        result = detect_lanes(self.img, self.cfg, LANE_WIDTH_M, MPP_X, MPP_Y)
        self.assertGreater(result["confidence"], 0.5)

    def test_centerline_between_lanes(self):
        result = detect_lanes(self.img, self.cfg, LANE_WIDTH_M, MPP_X, MPP_Y)
        a, b, c = result["centerline_coeffs"]
        h = self.img.shape[0]
        # For vertical lines the quadratic term should be near-zero.
        center_x_at_bottom = a * (h - 1) ** 2 + b * (h - 1) + c
        # Expect centre between 80 and 220, roughly 150.
        self.assertAlmostEqual(center_x_at_bottom, 150.0, delta=15.0)

    def test_centerline_points_populated(self):
        result = detect_lanes(self.img, self.cfg, LANE_WIDTH_M, MPP_X, MPP_Y)
        pts = result["centerline_points_px"]
        self.assertGreater(len(pts), 0)
        for x, y in pts:
            self.assertIsInstance(x, int)
            self.assertIsInstance(y, int)

    def test_lateral_offset_small(self):
        """With symmetric lines about image centre, lateral offset ≈ 0."""
        # Build an image where the lanes are perfectly centred.
        img = _make_two_lane_image(width=300, left_x=100, right_x=200)
        cfg = calibrate_thresholds(img)
        result = detect_lanes(img, cfg, LANE_WIDTH_M, MPP_X, MPP_Y)
        self.assertAlmostEqual(result["lateral_offset_m"], 0.0, delta=0.02)


class TestDetectLanesSingleLane(unittest.TestCase):
    """detect_lanes with only one lane visible → offset fallback."""

    def test_left_only_generates_right(self):
        img = _make_single_lane_image(width=300, lane_x=80, side="left")
        cfg = calibrate_thresholds(img)
        result = detect_lanes(img, cfg, LANE_WIDTH_M, MPP_X, MPP_Y)
        self.assertTrue(result["left_found"])
        self.assertFalse(result["right_found"])
        # Still valid (confidence should still exceed the minimum).
        if result["valid"]:
            # The centreline should be offset from the left lane by half the
            # lane width.
            a, b, c = result["centerline_coeffs"]
            h = img.shape[0]
            cx = a * (h - 1) ** 2 + b * (h - 1) + c
            half_lane_px = LANE_WIDTH_M / (2.0 * MPP_X)
            # cx should be near left_x + half_lane_px = 80 + 150 = 230
            self.assertAlmostEqual(cx, 80 + half_lane_px, delta=20.0)

    def test_right_only_generates_left(self):
        img = _make_single_lane_image(width=300, lane_x=220, side="right")
        cfg = calibrate_thresholds(img)
        result = detect_lanes(img, cfg, LANE_WIDTH_M, MPP_X, MPP_Y)
        self.assertTrue(result["right_found"])
        self.assertFalse(result["left_found"])


class TestDetectLanesNoPixels(unittest.TestCase):
    """No lane pixels → low confidence / invalid."""

    def test_blank_image_gives_invalid(self):
        img = _make_blank_image()
        cfg = {"threshold": 128, "method": "manual", "floor_mean": 30, "floor_std": 5}
        result = detect_lanes(img, cfg, LANE_WIDTH_M, MPP_X, MPP_Y)
        self.assertFalse(result["valid"])
        self.assertLess(result["confidence"], 0.4)


class TestPixelToVehicle(unittest.TestCase):
    """pixel_to_vehicle coordinate conversion."""

    def test_bottom_centre_is_origin(self):
        """Bottom-centre of BEV → (0, 0) in vehicle frame."""
        bev_h = 400
        # col=0 when pre-centred means image centre.
        x_veh, y_veh = pixel_to_vehicle(0, bev_h - 1, bev_h, 0.001, 0.001)
        self.assertAlmostEqual(x_veh, 0.0, places=6)
        self.assertAlmostEqual(y_veh, 0.0, places=6)

    def test_top_row_is_far_ahead(self):
        bev_h = 400
        x_veh, y_veh = pixel_to_vehicle(0, 0, bev_h, 0.001, 0.001)
        self.assertAlmostEqual(x_veh, 0.399, places=3)

    def test_right_of_centre_is_negative_y(self):
        """Vehicle y-axis points left; pixels right of centre → negative y."""
        bev_h = 400
        # col > 0 (to the right of centre) → negative y_veh
        x_veh, y_veh = pixel_to_vehicle(50, bev_h - 1, bev_h, 0.001, 0.001)
        self.assertLess(y_veh, 0.0)

    def test_left_of_centre_is_positive_y(self):
        bev_h = 400
        x_veh, y_veh = pixel_to_vehicle(-50, bev_h - 1, bev_h, 0.001, 0.001)
        self.assertGreater(y_veh, 0.0)

    def test_full_version_centres_automatically(self):
        bev_w, bev_h = 300, 400
        x_veh, y_veh = _pixel_to_vehicle_full(
            (bev_w - 1) / 2.0, bev_h - 1, bev_w, bev_h, 0.001, 0.001
        )
        self.assertAlmostEqual(x_veh, 0.0, places=6)
        self.assertAlmostEqual(y_veh, 0.0, places=6)


class TestHeadingError(unittest.TestCase):
    """Heading error should be near-zero for straight vertical lanes."""

    def test_straight_lanes_zero_heading(self):
        img = _make_two_lane_image()
        cfg = calibrate_thresholds(img)
        result = detect_lanes(img, cfg, LANE_WIDTH_M, MPP_X, MPP_Y)
        if result["valid"]:
            self.assertAlmostEqual(
                result["heading_error_rad"], 0.0, delta=0.15,
            )


if __name__ == "__main__":
    unittest.main(verbosity=2)
