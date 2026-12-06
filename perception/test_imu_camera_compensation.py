#!/usr/bin/env python3
"""
Unit, projective-geometry, and safety-integration tests for:
  - perception/imu_camera_compensation.py
  - perception/record_camera_imu.py (offline analyzer)
  - perception/bev_lane_node.py (optional IMU compensation gating & fail-safe)

Runs 100% offline with synthetic data — no physical camera, Pico, or network needed.
"""

from __future__ import annotations

import csv
import importlib
import json
import math
import socket
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import MagicMock, patch

import cv2
import numpy as np

SCRIPT_DIR = Path(__file__).resolve().parent
REPO_ROOT = SCRIPT_DIR.parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

from bev_lane import calibrate_thresholds, detect_lanes
from imu_camera_compensation import (
    CalibrationError,
    GyroBiasEstimator,
    IMUCameraCompensator,
    IMUDataError,
    compose_ipm_homography,
    compute_derotation_homography,
    exp_so3,
    load_camera_imu_calibration,
    log_so3,
    slerp_so3,
    validate_camera_intrinsics,
    validate_rotation_matrix,
)
from record_camera_imu import analyze_session
from test_frame_stabilizer import _ros2_environment


# Standard ROS vehicle IMU frame (X fwd, Y left, Z up) -> camera optical frame (X right, Y down, Z fwd):
# X_cam = -Y_imu, Y_cam = -Z_imu, Z_cam = +X_imu  (det = +1)
R_CAM_OPTICAL_FROM_FLU = np.array(
    [
        [0.0, -1.0, 0.0],
        [0.0, 0.0, -1.0],
        [1.0, 0.0, 0.0],
    ],
    dtype=np.float64,
)

SYNTHETIC_K = np.array(
    [
        [520.0, 0.0, 320.0],
        [0.0, 520.0, 240.0],
        [0.0, 0.0, 1.0],
    ],
    dtype=np.float64,
)


def _render_pinhole_ground_lanes(
    K: np.ndarray,
    R_cam_world: np.ndarray,
    t_cam_in_world: np.ndarray,
    width: int = 640,
    height: int = 480,
    lane_half_width_m: float = 0.175,
) -> np.ndarray:
    """Render two parallel white ground lanes (Z_world=0) into a tilted pinhole camera.

    World frame: X=forward, Y=left, Z=up (ground plane at Z=0).
    R_cam_world maps world vectors into current camera optical frame: X_cam = R_cam_world @ (X_w - t_cam).
    """
    img = np.full((height, width, 3), 25, dtype=np.uint8)
    for y_line in (lane_half_width_m, -lane_half_width_m):
        pts_px = []
        for x_fwd in np.linspace(0.25, 1.80, 50):
            Pw = np.array([x_fwd, y_line, 0.0], dtype=np.float64)
            Pc = R_cam_world @ (Pw - t_cam_in_world)
            if Pc[2] <= 0.05:
                continue
            uvw = K @ Pc
            u = int(round(uvw[0] / uvw[2]))
            v = int(round(uvw[1] / uvw[2]))
            pts_px.append((u, v))
        for i in range(len(pts_px) - 1):
            cv2.line(img, pts_px[i], pts_px[i + 1], (235, 235, 235), 7)
    return img


def _compute_ground_ipm_homography(
    K: np.ndarray,
    R_nom_world: np.ndarray,
    t_cam_in_world: np.ndarray,
    dst_w: int = 300,
    dst_h: int = 450,
    mpp_x: float = 0.002,
    mpp_y: float = 0.002,
) -> np.ndarray:
    """Compute exact ground-plane homography mapping nominal camera pixels -> BEV."""
    # Bottom center of BEV = (x_fwd=0.25m, y=0); top = (x_fwd=0.25 + (dst_h-1)*mpp_y, y=0)
    src_pts = []
    dst_pts = []
    half_w_m = ((dst_w - 1) / 2.0) * mpp_x
    x_near = 0.48
    x_far = x_near + (dst_h - 1) * mpp_y
    world_corners = [
        (x_far, +half_w_m),   # BEV top-left (0, 0)
        (x_far, -half_w_m),   # BEV top-right (dst_w-1, 0)
        (x_near, -half_w_m),  # BEV bottom-right (dst_w-1, dst_h-1)
        (x_near, +half_w_m),  # BEV bottom-left (0, dst_h-1)
    ]
    bev_corners = [
        [0, 0],
        [dst_w - 1, 0],
        [dst_w - 1, dst_h - 1],
        [0, dst_h - 1],
    ]
    for (xw, yw), bc in zip(world_corners, bev_corners):
        Pc = R_nom_world @ (np.array([xw, yw, 0.0]) - t_cam_in_world)
        uvw = K @ Pc
        src_pts.append([uvw[0] / uvw[2], uvw[1] / uvw[2]])
        dst_pts.append(bc)
    return cv2.getPerspectiveTransform(
        np.asarray(src_pts, dtype=np.float32),
        np.asarray(dst_pts, dtype=np.float32),
    ).astype(np.float64)


class TestGyroBiasAndAxes(unittest.TestCase):
    """1, 2, 3, 13. Bias, R_camera_imu axis conversion, SO(3), and calibration validation."""

    def test_gyro_bias_estimation_and_motion_rejection(self):
        est = GyroBiasEstimator(max_std_rad_s=0.02)
        rng = np.random.default_rng(123)
        true_bias = np.array([0.015, -0.008, 0.022])
        for _ in range(50):
            est.add_sample(true_bias + rng.normal(0.0, 0.002, 3))
        mean, std = est.estimate(min_samples=30)
        np.testing.assert_allclose(mean, true_bias, atol=0.002)
        self.assertLess(float(np.max(std)), 0.01)

        # Excessive motion must fail stationary bias check
        est.reset()
        for i in range(30):
            est.add_sample([0.5 * math.sin(i), 0.0, 0.0])
        with self.assertRaises(IMUDataError):
            est.estimate(min_samples=20)

    def test_sensor_to_camera_axis_conversion_and_so3_roundtrip(self):
        # Verify R_CAM_OPTICAL_FROM_FLU maps +Z_imu (yaw left) -> -Y_cam (right-hand up/yaw)
        self.assertAlmostEqual(float(np.linalg.det(R_CAM_OPTICAL_FROM_FLU)), 1.0, places=9)
        omega_imu = np.array([0.1, 0.2, 0.3])  # roll, pitch, yaw in FLU
        omega_cam = R_CAM_OPTICAL_FROM_FLU @ omega_imu
        # In camera optical (X right, Y down, Z fwd):
        # pitch around Y_imu -> -X_cam; yaw around Z_imu -> -Y_cam; roll around X_imu -> +Z_cam
        np.testing.assert_allclose(omega_cam, [-0.2, -0.3, 0.1], atol=1e-9)

        # SO(3) exp/log/slerp validation
        rv = np.array([0.04, -0.02, 0.05])
        R = exp_so3(rv)
        self.assertAlmostEqual(float(np.linalg.det(R)), 1.0, places=9)
        np.testing.assert_allclose(R.T @ R, np.eye(3), atol=1e-9)
        np.testing.assert_allclose(log_so3(R), rv, atol=1e-8)

        R_mid = slerp_so3(np.eye(3), R, 0.5)
        np.testing.assert_allclose(log_so3(R_mid), 0.5 * rv, atol=1e-8)

    def test_calibration_validation_rejects_missing_or_invalid(self):
        with self.assertRaises(CalibrationError):
            validate_camera_intrinsics(None)
        with self.assertRaises(CalibrationError):
            validate_camera_intrinsics(np.zeros((3, 3)))
        with self.assertRaises(CalibrationError):
            validate_rotation_matrix(None)
        # Reflection matrix (det = -1) must be rejected
        reflection = np.diag([1.0, 1.0, -1.0])
        with self.assertRaises(CalibrationError):
            validate_rotation_matrix(reflection)

        # Enabling without calibration or exceeding Nyquist must fail clearly
        with self.assertRaises(CalibrationError):
            IMUCameraCompensator(enabled=True)
        with self.assertRaises(CalibrationError):
            IMUCameraCompensator(
                enabled=True,
                camera_matrix=SYNTHETIC_K,
                R_camera_imu=np.eye(3),
                expected_imu_hz=20.0,
                highpass_cutoff_hz=12.0,  # > 10 Hz Nyquist!
            )


class TestVibrationExtractionAndMotionPreservation(unittest.TestCase):
    """4, 5, 12. High-frequency vibration extraction vs. low-frequency turn preservation."""

    def test_high_frequency_pitch_extracted_and_low_frequency_preserved(self):
        # Use 100 Hz simulated IMU to cleanly separate 0.3 Hz vehicle pitch/turn from 8 Hz vibration
        comp = IMUCameraCompensator(
            enabled=True,
            camera_matrix=SYNTHETIC_K,
            R_camera_imu=np.eye(3),
            expected_imu_hz=100.0,
            highpass_cutoff_hz=2.0,
            compensate_yaw=False,
            max_correction_rad=0.15,
            max_staleness_s=0.05,
        )
        dt = 0.01
        amp_vib = 0.035  # ~2 deg pitch vibration
        f_vib = 8.0      # Hz (> 2 Hz cutoff)

        # 1. Pure steady turn (yaw rate around Y_cam) + slow pitch (0.15 Hz) -> should remain near zero
        for k in range(300):
            t = k * dt
            # Low-frequency vehicle turn in Y_cam + slow pitch in X_cam
            gx_slow = 0.05 * 2.0 * math.pi * 0.15 * math.cos(2.0 * math.pi * 0.15 * t)
            gy_turn = 0.6  # sustained 0.6 rad/s yaw turn
            comp.push_imu(t, [gx_slow, gy_turn, 0.0])

        est_turn = comp.estimate_for_frame(2.99)
        self.assertTrue(est_turn.applied)
        # Yaw is masked (0), slow pitch passes to body motion (< 0.008 rad residual)
        self.assertAlmostEqual(float(est_turn.rotvec_cam_rad[1]), 0.0, places=9)
        self.assertLess(abs(float(est_turn.rotvec_cam_rad[0])), 0.01)

        # 2. Inject 8 Hz sinusoidal pitch vibration on top of sustained 0.6 rad/s yaw turn
        comp.reset()
        peak_x_est = 0.0
        for k in range(250):
            t = k * dt
            gx_vib = amp_vib * 2.0 * math.pi * f_vib * math.cos(2.0 * math.pi * f_vib * t)
            comp.push_imu(t, [gx_vib, 0.6, 0.0])
            if k >= 100:
                est = comp.estimate_for_frame(t)
                peak_x_est = max(peak_x_est, abs(float(est.rotvec_cam_rad[0])))

        # Must extract most of the 0.035 rad 8 Hz pitch vibration while ignoring yaw
        self.assertGreater(peak_x_est, 0.025)
        self.assertLess(peak_x_est, 0.045)

    def test_bounded_correction_clamp(self):
        comp = IMUCameraCompensator(
            enabled=True,
            camera_matrix=SYNTHETIC_K,
            R_camera_imu=np.eye(3),
            expected_imu_hz=100.0,
            highpass_cutoff_hz=1.0,
            max_correction_rad=0.05,
        )
        # Large impulse angular rate
        comp.push_imu(0.0, [0.0, 0.0, 0.0])
        comp.push_imu(0.01, [20.0, 0.0, 0.0])  # ~0.20 rad step -> must clamp to 0.05
        est = comp.estimate_for_frame(0.01)
        self.assertTrue(est.applied)
        self.assertTrue(est.clamped)
        self.assertAlmostEqual(float(np.linalg.norm(est.rotvec_cam_rad)), 0.05, places=6)
        validate_rotation_matrix(est.R_vib, name="clamped_R")


class TestTimestampAlignmentAndSafety(unittest.TestCase):
    """6, 7, 8, 9, 10, 11, 17, 18. Interpolation, out-of-order, stale, invalid, reset, disabled, offline."""

    def _make_comp(self) -> IMUCameraCompensator:
        return IMUCameraCompensator(
            enabled=True,
            camera_matrix=SYNTHETIC_K,
            R_camera_imu=np.eye(3),
            expected_imu_hz=100.0,
            highpass_cutoff_hz=2.0,
            max_staleness_s=0.04,
            max_gap_s=0.20,
        )

    def test_timestamp_interpolation_out_of_order_stale_missing_and_reset(self):
        comp = self._make_comp()
        # Missing IMU
        est_missing = comp.estimate_for_frame(1.0)
        self.assertFalse(est_missing.applied)
        self.assertEqual(est_missing.reason, "missing_imu")

        comp.push_imu(1.00, [0.0, 0.0, 0.0])
        comp.push_imu(1.01, [1.0, 0.0, 0.0])
        # Out-of-order and duplicate timestamps rejected
        self.assertFalse(comp.push_imu(1.01, [5.0, 0.0, 0.0]))
        self.assertFalse(comp.push_imu(0.99, [5.0, 0.0, 0.0]))
        self.assertEqual(comp.samples_rejected_out_of_order, 2)

        # Interpolation at midpoint 1.005s
        est_mid = comp.estimate_for_frame(1.005)
        self.assertTrue(est_mid.applied)
        self.assertTrue(est_mid.interpolated)
        est_t1 = comp.estimate_for_frame(1.01)
        self.assertGreater(abs(float(est_t1.rotvec_cam_rad[0])), abs(float(est_mid.rotvec_cam_rad[0])))

        # Stale frame beyond max_staleness_s (0.04s)
        est_stale = comp.estimate_for_frame(1.10)
        self.assertFalse(est_stale.applied)
        self.assertEqual(est_stale.reason, "stale_imu")

        # Gap > max_gap_s triggers automatic clean state reset
        comp.push_imu(1.50, [0.0, 0.0, 0.0])
        self.assertEqual(comp.gap_resets, 1)
        est_after_gap = comp.estimate_for_frame(1.50)
        self.assertTrue(est_after_gap.applied)
        np.testing.assert_allclose(est_after_gap.R_vib, np.eye(3), atol=1e-9)

        # Explicit reset
        comp.reset()
        self.assertEqual(comp.diagnostics()["buffer_len"], 0)

    def test_invalid_sensor_values_rejected(self):
        comp = self._make_comp()
        for bad_ts in (-1.0, float("nan"), float("inf"), True):
            with self.assertRaises(IMUDataError):
                comp.push_imu(bad_ts, [0.0, 0.0, 0.0])  # type: ignore[arg-type]
        for bad_gyro in ([float("nan"), 0.0, 0.0], [0.0, float("inf"), 0.0]):
            with self.assertRaises(IMUDataError):
                comp.push_imu(1.0, bad_gyro)
        with self.assertRaises(IMUDataError):
            comp.push_imu(1.0, [0.0, 0.0, 0.0], [0.0, float("nan"), 0.0])

    def test_disabled_passthrough_and_zero_network_requirement(self):
        with patch.object(socket, "create_connection", side_effect=AssertionError("Network forbidden")):
            comp = IMUCameraCompensator(enabled=False)
            frame = np.full((480, 640, 3), 50, dtype=np.uint8)
            est = comp.estimate_for_frame(1.0)
            self.assertFalse(est.applied)
            self.assertEqual(est.reason, "disabled")
            out = comp.warp_frame(frame, est)
            self.assertIs(out, frame)


class TestProjectiveGeometryAndBEVPreservation(unittest.TestCase):
    """14, 15, 16. Verify exact H_rect direction and single-step H_base @ H_rect on 3D scenes."""

    def test_derotation_and_ipm_composition_restore_bev_geometry(self):
        # Nominal camera mounted at (x=0, y=0, z=0.25 m), pitched down 22 deg from horizontal
        # World X=fwd, Y=left, Z=up; +X_cam right, +Y_cam down => pitch down is +angle around X_cam
        pitch_down_rad = math.radians(22.0)
        R_pitch_down = exp_so3(np.array([+pitch_down_rad, 0.0, 0.0]))
        R_nom_world = R_pitch_down @ R_CAM_OPTICAL_FROM_FLU
        t_cam = np.array([0.0, 0.0, 0.25], dtype=np.float64)

        dst_w, dst_h = 300, 450
        mpp_x = mpp_y = 0.002
        H_base = _compute_ground_ipm_homography(
            SYNTHETIC_K, R_nom_world, t_cam, dst_w=dst_w, dst_h=dst_h, mpp_x=mpp_x, mpp_y=mpp_y
        )

        # Render nominal un-vibrated camera view & BEV
        img_nom = _render_pinhole_ground_lanes(SYNTHETIC_K, R_nom_world, t_cam)
        bev_nom = cv2.warpPerspective(img_nom, H_base, (dst_w, dst_h))
        gray_nom = cv2.cvtColor(bev_nom, cv2.COLOR_BGR2GRAY)
        res_nom = detect_lanes(
            gray_nom, calibrate_thresholds(gray_nom), 0.35, mpp_x, mpp_y, min_confidence=0.3
        )
        self.assertTrue(res_nom["valid"])
        self.assertAlmostEqual(res_nom["lateral_offset_m"], 0.0, delta=0.015)
        self.assertAlmostEqual(res_nom["heading_error_rad"], 0.0, delta=0.03)

        # Now apply known rotational vibration R_vib (pitch +4 deg, roll -3 deg in camera frame)
        theta_vib = np.array([math.radians(4.0), 0.0, math.radians(-3.0)])
        R_vib = exp_so3(theta_vib)
        # Vibrated camera orientation relative to world: X_vib = R_vib.T @ X_nom = (R_vib.T @ R_nom_world) @ (Pw - t_cam)
        R_vib_world = R_vib.T @ R_nom_world
        img_vib = _render_pinhole_ground_lanes(SYNTHETIC_K, R_vib_world, t_cam)

        # Uncompensated BEV shifts/rotates lanes away from true metric pose
        bev_uncomp = cv2.warpPerspective(img_vib, H_base, (dst_w, dst_h))
        gray_uncomp = cv2.cvtColor(bev_uncomp, cv2.COLOR_BGR2GRAY)
        res_uncomp = detect_lanes(
            gray_uncomp, calibrate_thresholds(gray_uncomp), 0.35, mpp_x, mpp_y, min_confidence=0.3
        )

        # Compensated via H_rect = K @ R_vib @ inv(K) and single-step H_eff = H_base @ H_rect
        H_rect = compute_derotation_homography(SYNTHETIC_K, R_vib)
        H_eff = compose_ipm_homography(H_base, H_rect)
        bev_comp = cv2.warpPerspective(img_vib, H_eff, (dst_w, dst_h))
        gray_comp = cv2.cvtColor(bev_comp, cv2.COLOR_BGR2GRAY)
        res_comp = detect_lanes(
            gray_comp, calibrate_thresholds(gray_comp), 0.35, mpp_x, mpp_y, min_confidence=0.3
        )

        self.assertTrue(res_comp["valid"])
        # Verify image-space de-rotation maps a vibrated 3D ground point back within < 0.5 px
        Pw_test = np.array([0.8, 0.175, 0.0])
        p_nom_h = SYNTHETIC_K @ (R_nom_world @ (Pw_test - t_cam))
        p_vib_h = SYNTHETIC_K @ (R_vib_world @ (Pw_test - t_cam))
        p_rec_h = H_rect @ (p_vib_h / p_vib_h[2])
        px_err = np.linalg.norm((p_nom_h[:2] / p_nom_h[2]) - (p_rec_h[:2] / p_rec_h[2]))
        self.assertLess(px_err, 1e-6)

        # Verify BEV lateral offset and heading error match nominal ground truth far better than uncompensated
        err_comp = abs(res_comp["lateral_offset_m"] - res_nom["lateral_offset_m"])
        head_comp = abs(res_comp["heading_error_rad"] - res_nom["heading_error_rad"])
        self.assertLess(err_comp, 0.015)
        self.assertLess(head_comp, 0.03)
        if res_uncomp["valid"]:
            err_uncomp = abs(res_uncomp["lateral_offset_m"] - res_nom["lateral_offset_m"])
            head_uncomp = abs(res_uncomp["heading_error_rad"] - res_nom["heading_error_rad"])
            self.assertLess(
                err_comp + head_comp,
                err_uncomp + head_uncomp,
                "Compensated BEV must be closer to nominal ground truth than uncompensated vibrated BEV",
            )


class TestRecorderAnalyzerAndNodeIntegration(unittest.TestCase):
    """Offline session analyzer & BEVLaneNode IMU fail-safe integration."""

    def test_offline_recorder_analyzer_recovers_rate_skew_and_fft(self):
        with tempfile.TemporaryDirectory() as tmp:
            sdir = Path(tmp)
            # 100 Hz synthetic IMU with 6 Hz pitch vibration, 25 Hz camera with ~4 ms offset
            with open(sdir / "imu_samples.csv", "w", newline="", encoding="utf-8") as f:
                w = csv.writer(f)
                w.writerow([
                    "sample_idx", "header_stamp_ns", "receipt_wall_ns", "receipt_monotonic_ns",
                    "header_to_receipt_ms", "frame_id", "gx", "gy", "gz", "ax", "ay", "az"
                ])
                t0_ns = 1_700_000_000_000_000_000
                for k in range(200):
                    ts_ns = t0_ns + k * 10_000_000
                    gx = 0.01 + 0.5 * math.sin(2.0 * math.pi * 6.0 * (k * 0.01))
                    w.writerow([
                        k + 1, ts_ns, ts_ns + 2_000_000, k * 10_000_000,
                        "2.0", "imu_link", f"{gx:.6f}", "0.0", "0.0", "0.0", "0.0", "9.806"
                    ])
            with open(sdir / "camera_frames.csv", "w", newline="", encoding="utf-8") as f:
                w = csv.writer(f)
                w.writerow([
                    "frame_idx", "capture_wall_ns", "capture_monotonic_ns",
                    "ros_stamp_ns", "read_duration_ms", "width", "height"
                ])
                for j in range(50):
                    ts_ns = t0_ns + j * 40_000_000 + 3_000_000
                    w.writerow([j + 1, ts_ns, j * 40_000_000 + 3_000_000, ts_ns, "2.0", 640, 480])

            summary = analyze_session(sdir)
            self.assertAlmostEqual(summary["imu_rate_hz"], 100.0, delta=1.0)
            self.assertAlmostEqual(summary["nyquist_hz"], 50.0, delta=0.5)
            self.assertAlmostEqual(summary["camera_fps"], 25.0, delta=1.0)
            self.assertLess(summary["camera_to_imu_nearest_skew_ms"]["max"], 5.0)
            self.assertAlmostEqual(summary["fft_top_peaks"]["gx"][0]["freq_hz"], 6.0, delta=0.6)

    def test_bev_lane_node_rejects_missing_imu_calibration_when_enabled(self):
        fake_cap = MagicMock()
        fake_cap.isOpened.return_value = True
        with _ros2_environment():
            import bev_lane_node as bln

            importlib.reload(bln)
            orig_get_param = bln.BEVLaneNode.get_parameter

            def fake_get_param(self, name):
                if name == "imu_camera_compensation_enabled":
                    return MagicMock(get_parameter_value=lambda: MagicMock(bool_value=True))
                return orig_get_param(self, name)

            with (
                patch.object(bln.cv2, "VideoCapture", return_value=fake_cap),
                patch.object(bln.BEVLaneNode, "_init_csv", lambda self: None),
                patch.object(bln.BEVLaneNode, "_lock_camera_v4l2", lambda self, idx: None),
                patch.object(bln.BEVLaneNode, "_send_imu_off_command", lambda self: None),
                patch.object(bln.BEVLaneNode, "get_parameter", fake_get_param),
            ):
                with self.assertRaises(CalibrationError):
                    bln.BEVLaneNode()

    def test_bev_lane_node_skips_steering_and_triggers_estop_when_imu_stale(self):
        with tempfile.TemporaryDirectory() as tmp:
            cal_path = Path(tmp) / "cam_imu.json"
            cal_path.write_text(
                json.dumps(
                    {
                        "image_width": 640,
                        "image_height": 480,
                        "camera_matrix": SYNTHETIC_K.tolist(),
                        "R_camera_imu": np.eye(3).tolist(),
                    }
                ),
                encoding="utf-8",
            )
            fake_frame = np.full((480, 640, 3), 40, dtype=np.uint8)
            fake_cap = MagicMock()
            fake_cap.isOpened.return_value = True
            fake_cap.read.return_value = (True, fake_frame)

            with _ros2_environment():
                import bev_lane_node as bln

                importlib.reload(bln)
                orig_get_param = bln.BEVLaneNode.get_parameter

                def fake_get_param(self, name):
                    if name == "imu_camera_compensation_enabled":
                        return MagicMock(get_parameter_value=lambda: MagicMock(bool_value=True))
                    elif name == "imu_camera_calibration_file":
                        return MagicMock(get_parameter_value=lambda: MagicMock(string_value=str(cal_path)))
                    elif name == "imu_expected_hz":
                        return MagicMock(get_parameter_value=lambda: MagicMock(double_value=100.0))
                    elif name == "imu_highpass_cutoff_hz":
                        return MagicMock(get_parameter_value=lambda: MagicMock(double_value=2.0))
                    return orig_get_param(self, name)

                with (
                    patch.object(bln.cv2, "VideoCapture", return_value=fake_cap),
                    patch.object(bln.BEVLaneNode, "_init_csv", lambda self: None),
                    patch.object(bln.BEVLaneNode, "_lock_camera_v4l2", lambda self, idx: None),
                    patch.object(bln.BEVLaneNode, "_send_imu_off_command", lambda self: None),
                    patch.object(bln.BEVLaneNode, "get_parameter", fake_get_param),
                ):
                    node = bln.BEVLaneNode()
                    try:
                        self.assertTrue(node.imu_compensator.enabled)
                        node.imu_mode_confirmed = True
                        steer_msgs = []
                        estop_msgs = []
                        node.pub_steering_error.publish = lambda m: steer_msgs.append(m.data)
                        node.pub_estop.publish = lambda m: estop_msgs.append(m.data)

                        # No IMU samples pushed -> missing_imu on 11 ticks -> estop, zero steering
                        for _ in range(11):
                            node._timer_callback()
                        self.assertEqual(steer_msgs, [])
                        self.assertEqual(estop_msgs, [True])
                    finally:
                        node.destroy_node()


if __name__ == "__main__":
    unittest.main(verbosity=2)
