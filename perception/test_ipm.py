import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

import cv2
import numpy as np

from ipm_headless import IPMTransformer


ROOT = Path(__file__).resolve().parent


def make_calibration(path, homography=None):
    config = {
        "source_image_width": 640,
        "source_image_height": 480,
        "destination_width_px": 800,
        "destination_height_px": 600,
        "homography": (
            homography if homography is not None else np.eye(3).tolist()
        ),
    }

    path.write_text(json.dumps(config), encoding="utf-8")


class TestIPMTransformer(unittest.TestCase):

    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.directory = Path(self.temp.name)
        self.calibration = self.directory / "calibration.json"
        make_calibration(self.calibration)

    def tearDown(self):
        self.temp.cleanup()

    def test_valid_transformation_dimensions(self):
        ipm = IPMTransformer(self.calibration)
        frame = np.zeros((480, 640, 3), dtype=np.uint8)

        result = ipm.transform(frame)

        self.assertEqual(result.shape, (600, 800, 3))

    def test_rejects_wrong_input_resolution(self):
        ipm = IPMTransformer(self.calibration)
        frame = np.zeros((720, 1280, 3), dtype=np.uint8)

        with self.assertRaises(ValueError):
            ipm.transform(frame)

    def test_rejects_malformed_homography(self):
        self.calibration.write_text(
            json.dumps({
                "source_image_width": 640,
                "source_image_height": 480,
                "destination_width_px": 800,
                "destination_height_px": 600,
                "homography": [[1, 0], [0, 1]],
            }),
            encoding="utf-8"
        )

        with self.assertRaises(ValueError):
            IPMTransformer(self.calibration)

    def test_rejects_singular_homography(self):
        singular = [
            [1, 0, 0],
            [0, 0, 0],
            [0, 0, 1],
        ]

        make_calibration(self.calibration, singular)

        with self.assertRaises(ValueError):
            IPMTransformer(self.calibration)

    def test_generator_rejects_invalid_quadrilateral(self):
        result = subprocess.run(
            [
                sys.executable,
                str(ROOT / "create_ipm_calibration.py"),
                "--width", "640",
                "--height", "480",
                "--points", "100,100;500,400;500,100;100,400",
                "--output",
                str(self.directory / "invalid.json"),
            ],
            capture_output=True,
            text=True,
        )

        self.assertNotEqual(result.returncode, 0)
        self.assertFalse((self.directory / "invalid.json").exists())


class TestBEVMetricScale(unittest.TestCase):
    """Verify that the metric calibration pipeline produces a BEV whose
    pixel distances match real-world metres within 5 %."""

    # Real-world rectangle: 0.4 m wide × 0.6 m tall
    REAL_W = 0.4
    REAL_H = 0.6

    # Four source points in a 640×480 camera image (TL, TR, BR, BL)
    SRC_PTS = np.array(
        [
            [160, 100],
            [480, 100],
            [480, 380],
            [160, 380],
        ],
        dtype=np.float32,
    )

    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.directory = Path(self.temp.name)

        # Import helpers from the calibration script (same directory)
        from calibrate_bev_metric import (
            compute_canvas_size,
            compute_homography,
            compute_scale,
        )

        self.compute_canvas_size = compute_canvas_size
        self.compute_homography = compute_homography
        self.compute_scale = compute_scale

    def tearDown(self):
        self.temp.cleanup()

    # ── helpers ──────────────────────────────────────────────────────

    def _build_synthetic_image(self) -> np.ndarray:
        """Return a 640×480 black image with white dots at the 4 source
        points so we can track them through the warp."""
        img = np.zeros((480, 640), dtype=np.uint8)
        for x, y in self.SRC_PTS:
            cv2.circle(img, (int(x), int(y)), 4, 255, -1)
        return img

    @staticmethod
    def _find_blob_centres(warped: np.ndarray) -> np.ndarray:
        """Return (N, 2) array of blob centres in *warped* (grayscale)."""
        _, thresh = cv2.threshold(warped, 127, 255, cv2.THRESH_BINARY)
        contours, _ = cv2.findContours(
            thresh, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
        )
        centres = []
        for cnt in contours:
            M = cv2.moments(cnt)
            if M["m00"] > 0:
                cx = M["m10"] / M["m00"]
                cy = M["m01"] / M["m00"]
                centres.append([cx, cy])
        return np.array(sorted(centres, key=lambda p: (p[1], p[0])),
                        dtype=np.float64)

    # ── test ─────────────────────────────────────────────────────────

    def test_bev_metric_scale(self):
        """Create a known calibration, warp a synthetic image, measure
        pixel distances, and verify they match real size within 5 %."""

        canvas_w, canvas_h = self.compute_canvas_size(self.REAL_W, self.REAL_H)
        H = self.compute_homography(self.SRC_PTS, canvas_w, canvas_h)
        sx, sy = self.compute_scale(self.REAL_W, self.REAL_H, canvas_w, canvas_h)

        # Scale anisotropy must be ≤ 10 %
        aniso = abs(sx - sy) / max(sx, sy)
        self.assertLessEqual(aniso, 0.10, "Scale anisotropy exceeds 10%")

        # Build & warp the synthetic image
        img = self._build_synthetic_image()
        bev = cv2.warpPerspective(img, H, (canvas_w, canvas_h))

        # Find the warped blob centres
        centres = self._find_blob_centres(bev)
        self.assertEqual(
            len(centres), 4,
            f"Expected 4 blobs in warped image, found {len(centres)}",
        )

        # Sort into TL, TR, BL, BR (sorted by y then x gives TL, TR, BL, BR)
        # top two: smallest y → TL (smaller x), TR (larger x)
        # bottom two: largest y → BL (smaller x), BR (larger x)
        top = sorted(centres[:2], key=lambda p: p[0])
        bot = sorted(centres[2:], key=lambda p: p[0])
        tl, tr = top
        bl, br = bot

        # Expected pixel distances
        expected_w_px = canvas_w - 1
        expected_h_px = canvas_h - 1

        # Measured pixel distances
        top_w = np.linalg.norm(tr - tl)
        bot_w = np.linalg.norm(br - bl)
        left_h = np.linalg.norm(bl - tl)
        right_h = np.linalg.norm(br - tr)

        # All errors must be ≤ 5 %
        for label, measured, expected in [
            ("top width", top_w, expected_w_px),
            ("bottom width", bot_w, expected_w_px),
            ("left height", left_h, expected_h_px),
            ("right height", right_h, expected_h_px),
        ]:
            err = abs(measured - expected) / expected
            self.assertLessEqual(
                err, 0.05,
                f"{label}: {measured:.1f} px vs expected {expected} px "
                f"({err*100:.2f}% error)",
            )

        # Also verify real-world distances via scale factor
        top_m = top_w * sx
        left_m = left_h * sy
        self.assertAlmostEqual(top_m, self.REAL_W, delta=self.REAL_W * 0.05,
                               msg=f"Top width {top_m:.4f} m != {self.REAL_W} m")
        self.assertAlmostEqual(left_m, self.REAL_H, delta=self.REAL_H * 0.05,
                               msg=f"Left height {left_m:.4f} m != {self.REAL_H} m")


if __name__ == "__main__":
    unittest.main(verbosity=2)
