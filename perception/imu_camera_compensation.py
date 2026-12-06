#!/usr/bin/env python3
"""
imu_camera_compensation.py - Calibration-gated IMU rotational vibration compensation.

Pure NumPy / OpenCV mathematical module with zero ROS 2, VidGear, or network dependencies.

Design principles:
  1. Never invent camera intrinsics (K), distortion, extrinsics (R_camera_imu),
     or unmeasured filter cutoffs: enabling active compensation requires explicit
     calibrated inputs.
  2. Extracts high-frequency rotational vibration on SO(3) while preserving low-frequency
     genuine vehicle turning, pitch, and yaw dynamics.
  3. Provides single-step projective homography composition:
         p_nom ~ H_rect * p_vib,   H_rect = K @ R_vib @ inv(K)
         p_bev ~ H_base * p_nom  =>  H_effective = H_base @ H_rect
     where R_vib represents the rotation of the vibrated camera frame relative to the
     nominal calibrated camera frame (so X_nom = R_vib @ X_vib).
"""

from __future__ import annotations

import json
import math
from collections import deque
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Deque, Dict, Optional, Sequence, Tuple

import cv2
import numpy as np


class CalibrationError(ValueError):
    """Raised when required camera intrinsics, extrinsics, or filter calibration are missing/invalid."""


class IMUDataError(ValueError):
    """Raised when an incoming IMU sample contains invalid or non-finite values."""


# ---------------------------------------------------------------------------
# SO(3) Lie group helpers
# ---------------------------------------------------------------------------

def skew(v: np.ndarray) -> np.ndarray:
    """Return 3x3 skew-symmetric matrix [v]_x for a 3-vector."""
    x, y, z = float(v[0]), float(v[1]), float(v[2])
    return np.array(
        [
            [0.0, -z, y],
            [z, 0.0, -x],
            [-y, x, 0.0],
        ],
        dtype=np.float64,
    )


def exp_so3(rotvec: np.ndarray) -> np.ndarray:
    """Exponential map so(3) -> SO(3) using exact Rodrigues formula."""
    rv = np.asarray(rotvec, dtype=np.float64).reshape(3)
    theta = float(np.linalg.norm(rv))
    if theta < 1e-8:
        # First-order + second-order Taylor expansion near theta = 0
        K = skew(rv)
        return np.eye(3, dtype=np.float64) + K + 0.5 * (K @ K)
    axis = rv / theta
    K = skew(axis)
    return (
        np.eye(3, dtype=np.float64)
        + math.sin(theta) * K
        + (1.0 - math.cos(theta)) * (K @ K)
    )


def log_so3(R: np.ndarray) -> np.ndarray:
    """Logarithm map SO(3) -> so(3) returning rotation vector (axis * angle_rad)."""
    R_arr = np.asarray(R, dtype=np.float64)
    trace = float(np.trace(R_arr))
    cos_theta = max(-1.0, min(1.0, 0.5 * (trace - 1.0)))
    theta = math.acos(cos_theta)
    vee = np.array(
        [
            R_arr[2, 1] - R_arr[1, 2],
            R_arr[0, 2] - R_arr[2, 0],
            R_arr[1, 0] - R_arr[0, 1],
        ],
        dtype=np.float64,
    )
    if theta < 1e-7:
        return 0.5 * vee
    if math.pi - theta < 1e-5:
        # Near pi: extract axis from symmetric part (R + I) / 2
        R_mat, _ = cv2.Rodrigues(R_arr)
        return R_mat.reshape(3).astype(np.float64)
    return (theta / (2.0 * math.sin(theta))) * vee


def slerp_so3(R0: np.ndarray, R1: np.ndarray, alpha: float) -> np.ndarray:
    """Geodesic interpolation on SO(3) from R0 (alpha=0) to R1 (alpha=1)."""
    a = max(0.0, min(1.0, float(alpha)))
    delta = log_so3(R0.T @ R1)
    return R0 @ exp_so3(a * delta)


def project_to_so3(R: np.ndarray) -> np.ndarray:
    """Re-orthonormalize a 3x3 matrix onto SO(3) via SVD."""
    U, _, Vt = np.linalg.svd(R)
    R_proj = U @ Vt
    if np.linalg.det(R_proj) < 0.0:
        U[:, -1] *= -1.0
        R_proj = U @ Vt
    return R_proj


# ---------------------------------------------------------------------------
# Calibration validation
# ---------------------------------------------------------------------------

def validate_camera_intrinsics(
    K: Any,
    dist_coeffs: Any = None,
) -> Tuple[np.ndarray, Optional[np.ndarray]]:
    """Validate 3x3 camera intrinsic matrix K and optional distortion vector."""
    if K is None:
        raise CalibrationError("Camera intrinsic matrix K is required and cannot be None.")
    K_arr = np.asarray(K, dtype=np.float64)
    if K_arr.shape != (3, 3) or not np.all(np.isfinite(K_arr)):
        raise CalibrationError(f"Camera matrix K must be finite 3x3, got shape {K_arr.shape}.")
    if K_arr[0, 0] <= 0.0 or K_arr[1, 1] <= 0.0:
        raise CalibrationError(
            f"Focal lengths K[0,0] and K[1,1] must be positive, got ({K_arr[0, 0]}, {K_arr[1, 1]})."
        )
    if abs(float(np.linalg.det(K_arr))) < 1e-9:
        raise CalibrationError("Camera matrix K is singular.")

    dist_arr: Optional[np.ndarray] = None
    if dist_coeffs is not None:
        dist_arr = np.asarray(dist_coeffs, dtype=np.float64).reshape(-1)
        if dist_arr.size not in (4, 5, 8, 12, 14) or not np.all(np.isfinite(dist_arr)):
            raise CalibrationError(
                f"Distortion coefficients must have 4, 5, 8, 12, or 14 finite entries, got size {dist_arr.size}."
            )
    return K_arr, dist_arr


def validate_rotation_matrix(R: Any, name: str = "R_camera_imu") -> np.ndarray:
    """Validate that R is a proper right-handed 3x3 rotation matrix in SO(3)."""
    if R is None:
        raise CalibrationError(f"Rotation matrix '{name}' is required and cannot be None.")
    R_arr = np.asarray(R, dtype=np.float64)
    if R_arr.shape != (3, 3) or not np.all(np.isfinite(R_arr)):
        raise CalibrationError(f"'{name}' must be a finite 3x3 matrix, got shape {R_arr.shape}.")
    ortho_err = float(np.max(np.abs(R_arr.T @ R_arr - np.eye(3))))
    if ortho_err > 1e-4:
        raise CalibrationError(f"'{name}' is not orthonormal (max |R^T R - I| = {ortho_err:.2e}).")
    det = float(np.linalg.det(R_arr))
    if abs(det - 1.0) > 1e-4:
        raise CalibrationError(
            f"'{name}' must be a proper right-handed rotation (det=+1), got det={det:.6f}."
        )
    return R_arr


def load_camera_imu_calibration(path: Path | str) -> Dict[str, Any]:
    """Load and validate camera intrinsics + camera-to-IMU extrinsic rotation from JSON."""
    cal_path = Path(path)
    if not cal_path.exists():
        raise CalibrationError(f"Camera-IMU calibration file not found: {cal_path}")
    with cal_path.open("r", encoding="utf-8") as f:
        data = json.load(f)

    K, dist = validate_camera_intrinsics(
        data.get("camera_matrix"), data.get("dist_coeffs")
    )
    R_cam_imu = validate_rotation_matrix(
        data.get("R_camera_imu"), name="R_camera_imu"
    )
    img_w = int(data["image_width"])
    img_h = int(data["image_height"])
    if img_w <= 0 or img_h <= 0:
        raise CalibrationError(f"Invalid calibrated image dimensions: {img_w}x{img_h}")

    return {
        "camera_matrix": K,
        "dist_coeffs": dist,
        "R_camera_imu": R_cam_imu,
        "image_width": img_w,
        "image_height": img_h,
        "gyro_bias_rad_s": (
            np.asarray(data["gyro_bias_rad_s"], dtype=np.float64).reshape(3)
            if data.get("gyro_bias_rad_s") is not None
            else None
        ),
        "yaw_axis_imu": (
            np.asarray(data["yaw_axis_imu"], dtype=np.float64).reshape(3)
            if data.get("yaw_axis_imu") is not None
            else None
        ),
    }


# ---------------------------------------------------------------------------
# Gyro bias estimation
# ---------------------------------------------------------------------------

class GyroBiasEstimator:
    """Estimate stationary 3-axis gyroscope bias while checking for excessive motion."""

    def __init__(self, max_std_rad_s: float = 0.05) -> None:
        if max_std_rad_s <= 0.0 or not math.isfinite(max_std_rad_s):
            raise ValueError("max_std_rad_s must be positive and finite.")
        self.max_std_rad_s = float(max_std_rad_s)
        self._samples: list[np.ndarray] = []

    def add_sample(self, gyro_rad_s: Sequence[float]) -> None:
        arr = np.asarray(gyro_rad_s, dtype=np.float64).reshape(3)
        if not np.all(np.isfinite(arr)):
            raise IMUDataError("Gyro sample contains non-finite values.")
        self._samples.append(arr)

    def estimate(self, min_samples: int = 20) -> Tuple[np.ndarray, np.ndarray]:
        """Return (bias_mean_rad_s, sample_std_rad_s) or raise if non-stationary/insufficient."""
        if len(self._samples) < min_samples:
            raise ValueError(
                f"Need at least {min_samples} stationary gyro samples, got {len(self._samples)}."
            )
        mat = np.vstack(self._samples)
        mean = np.mean(mat, axis=0)
        std = np.std(mat, axis=0)
        if float(np.max(std)) > self.max_std_rad_s:
            raise IMUDataError(
                f"Gyro samples not stationary (max std={np.max(std):.5f} > {self.max_std_rad_s} rad/s)."
            )
        return mean, std

    def reset(self) -> None:
        self._samples.clear()


# ---------------------------------------------------------------------------
# Homography helpers
# ---------------------------------------------------------------------------

def compute_derotation_homography(K: np.ndarray, R_vib: np.ndarray) -> np.ndarray:
    """Compute image-space de-rotation homography mapping vibrated -> nominal pixels.

    H_rect = K @ R_vib @ inv(K), normalized so H_rect[2, 2] == 1.
    """
    K_arr, _ = validate_camera_intrinsics(K)
    R_arr = validate_rotation_matrix(R_vib, name="R_vib")
    H = K_arr @ R_arr @ np.linalg.inv(K_arr)
    if abs(float(H[2, 2])) > 1e-12:
        H = H / float(H[2, 2])
    return H


def compose_ipm_homography(H_ipm_base: np.ndarray, H_rect: np.ndarray) -> np.ndarray:
    """Compose base nominal->BEV homography with vibrated->nominal rectification.

    p_bev ~ (H_ipm_base @ H_rect) * p_vib
    """
    H_base = np.asarray(H_ipm_base, dtype=np.float64)
    H_r = np.asarray(H_rect, dtype=np.float64)
    if H_base.shape != (3, 3) or H_r.shape != (3, 3):
        raise ValueError("Homographies must be 3x3 matrices.")
    if not np.all(np.isfinite(H_base)) or not np.all(np.isfinite(H_r)):
        raise ValueError("Homographies must be finite.")
    H_eff = H_base @ H_r
    if abs(float(H_eff[2, 2])) > 1e-12:
        H_eff = H_eff / float(H_eff[2, 2])
    return H_eff


# ---------------------------------------------------------------------------
# Stateful IMU Vibration Compensator
# ---------------------------------------------------------------------------

@dataclass(frozen=True)
class IMUSample:
    timestamp_s: float
    gyro_rad_s: np.ndarray
    accel_m_s2: Optional[np.ndarray] = None


@dataclass(frozen=True)
class CompensationEstimate:
    applied: bool
    reason: str
    frame_timestamp_s: float
    R_vib: np.ndarray
    rotvec_cam_rad: np.ndarray
    H_rect: Optional[np.ndarray]
    clamped: bool = False
    interpolated: bool = False
    imu_age_ms: Optional[float] = None


class IMUCameraCompensator:
    """Estimates bounded high-frequency rotational vibration from IMU angular velocity.

    When *enabled* is False, acts as an identity pass-through requiring no calibration.
    When *enabled* is True, requires calibrated camera intrinsics K, proper rotation
    matrix R_camera_imu, and a high-pass cutoff strictly below Nyquist of expected_imu_hz.
    """

    def __init__(
        self,
        *,
        enabled: bool = False,
        camera_matrix: Optional[np.ndarray] = None,
        dist_coeffs: Optional[np.ndarray] = None,
        R_camera_imu: Optional[np.ndarray] = None,
        expected_imu_hz: Optional[float] = None,
        highpass_cutoff_hz: Optional[float] = None,
        gyro_bias_rad_s: Optional[Sequence[float]] = None,
        compensate_yaw: bool = False,
        yaw_axis_imu: Optional[Sequence[float]] = None,
        max_correction_rad: float = 0.15,
        max_staleness_s: float = 0.075,
        max_gap_s: float = 0.25,
        buffer_size: int = 200,
    ) -> None:
        if not isinstance(enabled, bool):
            raise ValueError("enabled must be a bool.")
        if not isinstance(compensate_yaw, bool):
            raise ValueError("compensate_yaw must be a bool.")
        if buffer_size < 2:
            raise ValueError("buffer_size must be >= 2.")
        if max_correction_rad <= 0.0 or not math.isfinite(max_correction_rad):
            raise ValueError("max_correction_rad must be positive and finite.")
        if max_staleness_s <= 0.0 or not math.isfinite(max_staleness_s):
            raise ValueError("max_staleness_s must be positive and finite.")
        if max_gap_s <= 0.0 or not math.isfinite(max_gap_s):
            raise ValueError("max_gap_s must be positive and finite.")

        self.enabled = enabled
        self.compensate_yaw = compensate_yaw
        self.max_correction_rad = float(max_correction_rad)
        self.max_staleness_s = float(max_staleness_s)
        self.max_gap_s = float(max_gap_s)

        self.K: Optional[np.ndarray] = None
        self.K_inv: Optional[np.ndarray] = None
        self.dist_coeffs: Optional[np.ndarray] = None
        self.R_camera_imu: Optional[np.ndarray] = None
        self.expected_imu_hz: Optional[float] = None
        self.highpass_cutoff_hz: Optional[float] = None

        if gyro_bias_rad_s is not None:
            bias = np.asarray(gyro_bias_rad_s, dtype=np.float64).reshape(3)
            if not np.all(np.isfinite(bias)):
                raise CalibrationError("gyro_bias_rad_s must be finite.")
            self.gyro_bias = bias
        else:
            self.gyro_bias = np.zeros(3, dtype=np.float64)

        if self.enabled:
            self.K, self.dist_coeffs = validate_camera_intrinsics(camera_matrix, dist_coeffs)
            self.K_inv = np.linalg.inv(self.K)
            self.R_camera_imu = validate_rotation_matrix(R_camera_imu, name="R_camera_imu")

            if expected_imu_hz is None or not math.isfinite(expected_imu_hz) or expected_imu_hz <= 0.0:
                raise CalibrationError(
                    "expected_imu_hz must be explicitly provided and positive when compensation is enabled."
                )
            if highpass_cutoff_hz is None or not math.isfinite(highpass_cutoff_hz) or highpass_cutoff_hz <= 0.0:
                raise CalibrationError(
                    "highpass_cutoff_hz must be explicitly provided and positive when compensation is enabled."
                )
            nyquist_hz = 0.5 * float(expected_imu_hz)
            if float(highpass_cutoff_hz) >= 0.9 * nyquist_hz:
                raise CalibrationError(
                    f"highpass_cutoff_hz ({highpass_cutoff_hz} Hz) exceeds reliable Nyquist band "
                    f"for expected_imu_hz={expected_imu_hz} Hz (Nyquist={nyquist_hz:.2f} Hz)."
                )
            self.expected_imu_hz = float(expected_imu_hz)
            self.highpass_cutoff_hz = float(highpass_cutoff_hz)

        # Optional IMU-frame vertical/steering yaw axis (unit vector) used when compensate_yaw=False.
        # Projecting out yaw in the IMU frame prevents breaking roll/pitch on a pitched-down camera.
        self._yaw_axis_imu: Optional[np.ndarray] = None
        if yaw_axis_imu is not None:
            yaw_u = np.asarray(yaw_axis_imu, dtype=np.float64).reshape(3)
            norm_u = float(np.linalg.norm(yaw_u))
            if not np.all(np.isfinite(yaw_u)) or norm_u < 1e-6:
                raise CalibrationError("yaw_axis_imu must be a finite non-zero 3-vector.")
            self._yaw_axis_imu = yaw_u / norm_u

        # Camera optical frame fallback mask when yaw_axis_imu is not provided: X=pitch, Y=yaw, Z=roll
        self._axis_mask = np.array(
            [1.0, 1.0 if (self.compensate_yaw or self._yaw_axis_imu is not None) else 0.0, 1.0],
            dtype=np.float64,
        )

        # Bounded state history of (timestamp_s, R_vib, was_clamped)
        self._history: Deque[Tuple[float, np.ndarray, bool]] = deque(maxlen=buffer_size)
        self._last_ts: Optional[float] = None
        self._omega_body = np.zeros(3, dtype=np.float64)
        self._prev_omega_vib = np.zeros(3, dtype=np.float64)
        self._R_vib = np.eye(3, dtype=np.float64)

        # Diagnostics
        self.samples_accepted = 0
        self.samples_rejected_out_of_order = 0
        self.gap_resets = 0

    def reset(self) -> None:
        """Reset filter state and bounded IMU history."""
        self._history.clear()
        self._last_ts = None
        self._omega_body.fill(0.0)
        self._prev_omega_vib.fill(0.0)
        self._R_vib = np.eye(3, dtype=np.float64)

    def push_imu(
        self,
        timestamp_s: float,
        gyro_rad_s: Sequence[float],
        accel_m_s2: Optional[Sequence[float]] = None,
    ) -> bool:
        """Ingest one IMU sample, updating high-pass vibration rotation state.

        Returns True if accepted and integrated; False if rejected as out-of-order.
        """
        if isinstance(timestamp_s, bool) or not isinstance(timestamp_s, (int, float, np.floating)):
            raise IMUDataError(f"Invalid timestamp type: {type(timestamp_s).__name__}")
        ts = float(timestamp_s)
        if not math.isfinite(ts) or ts < 0.0:
            raise IMUDataError(f"Invalid IMU timestamp: {timestamp_s!r}")

        gyro = np.asarray(gyro_rad_s, dtype=np.float64).reshape(3)
        if not np.all(np.isfinite(gyro)):
            raise IMUDataError(f"Invalid non-finite gyro values: {gyro_rad_s!r}")

        if accel_m_s2 is not None:
            acc = np.asarray(accel_m_s2, dtype=np.float64).reshape(3)
            if not np.all(np.isfinite(acc)):
                raise IMUDataError(f"Invalid non-finite accel values: {accel_m_s2!r}")

        if not self.enabled:
            return True

        assert self.R_camera_imu is not None
        assert self.highpass_cutoff_hz is not None

        if self._last_ts is not None and ts <= self._last_ts:
            self.samples_rejected_out_of_order += 1
            return False

        # Map bias-corrected IMU angular rate to camera optical frame
        omega_imu = gyro - self.gyro_bias
        if not self.compensate_yaw and self._yaw_axis_imu is not None:
            omega_imu = omega_imu - float(np.dot(omega_imu, self._yaw_axis_imu)) * self._yaw_axis_imu
        omega_cam = self.R_camera_imu @ omega_imu
        omega_cam = omega_cam * self._axis_mask

        if self._last_ts is None:
            self._last_ts = ts
            self._omega_body.fill(0.0)
            self._prev_omega_vib = omega_cam.copy()
            self._R_vib = np.eye(3, dtype=np.float64)
            self._history.append((ts, self._R_vib.copy(), False))
            self.samples_accepted += 1
            return True

        dt = ts - self._last_ts
        if dt > self.max_gap_s:
            # Data interruption: reset filter cleanly instead of integrating huge dt
            self.reset()
            self.gap_resets += 1
            self._last_ts = ts
            self._omega_body.fill(0.0)
            self._prev_omega_vib = omega_cam.copy()
            self._R_vib = np.eye(3, dtype=np.float64)
            self._history.append((ts, self._R_vib.copy(), False))
            self.samples_accepted += 1
            return True

        # 1st-order body-motion low-pass -> residual high-frequency vibration rate
        wc = 2.0 * math.pi * self.highpass_cutoff_hz
        alpha_lp = (wc * dt) / (1.0 + wc * dt)
        self._omega_body = (1.0 - alpha_lp) * self._omega_body + alpha_lp * omega_cam
        omega_vib = omega_cam - self._omega_body

        # Trapezoidal integration + gentle orientation leak (0.25*wc avoids double phase lead)
        leak = math.exp(-0.25 * wc * dt)
        theta_decayed = log_so3(self._R_vib) * leak
        omega_step = 0.5 * (self._prev_omega_vib + omega_vib)
        self._prev_omega_vib = omega_vib
        R_next = exp_so3(theta_decayed) @ exp_so3(omega_step * dt)
        R_next = project_to_so3(R_next)

        # Bounded angular magnitude clamping
        rv = log_so3(R_next)
        mag = float(np.linalg.norm(rv))
        was_clamped = False
        if mag > self.max_correction_rad:
            rv = rv * (self.max_correction_rad / mag)
            R_next = exp_so3(rv)
            was_clamped = True

        self._R_vib = R_next
        self._last_ts = ts
        self._history.append((ts, self._R_vib.copy(), was_clamped))
        self.samples_accepted += 1
        return True

    def estimate_for_frame(self, frame_timestamp_s: float) -> CompensationEstimate:
        """Interpolate or align vibration rotation R_vib and H_rect for a camera frame."""
        if not self.enabled:
            return CompensationEstimate(
                applied=False,
                reason="disabled",
                frame_timestamp_s=float(frame_timestamp_s),
                R_vib=np.eye(3, dtype=np.float64),
                rotvec_cam_rad=np.zeros(3, dtype=np.float64),
                H_rect=None,
            )

        if not math.isfinite(frame_timestamp_s):
            return CompensationEstimate(
                applied=False,
                reason="invalid_frame_timestamp",
                frame_timestamp_s=float(frame_timestamp_s),
                R_vib=np.eye(3, dtype=np.float64),
                rotvec_cam_rad=np.zeros(3, dtype=np.float64),
                H_rect=None,
            )

        if not self._history:
            return CompensationEstimate(
                applied=False,
                reason="missing_imu",
                frame_timestamp_s=float(frame_timestamp_s),
                R_vib=np.eye(3, dtype=np.float64),
                rotvec_cam_rad=np.zeros(3, dtype=np.float64),
                H_rect=None,
            )

        t_req = float(frame_timestamp_s)
        t_first, R_first, c_first = self._history[0]
        t_last, R_last, c_last = self._history[-1]

        if t_req < t_first - self.max_staleness_s or t_req > t_last + self.max_staleness_s:
            age_ms = abs(t_req - t_last) * 1000.0
            return CompensationEstimate(
                applied=False,
                reason="stale_imu",
                frame_timestamp_s=t_req,
                R_vib=np.eye(3, dtype=np.float64),
                rotvec_cam_rad=np.zeros(3, dtype=np.float64),
                H_rect=None,
                imu_age_ms=age_ms,
            )

        interpolated = False
        clamped = False
        if t_req <= t_first:
            R_est = R_first
            clamped = c_first
            age_ms = (t_first - t_req) * 1000.0
        elif t_req >= t_last:
            R_est = R_last
            clamped = c_last
            age_ms = (t_req - t_last) * 1000.0
        else:
            # Find bracketing pair (t0 <= t_req <= t1)
            R_est = R_last
            clamped = c_last
            age_ms = 0.0
            hist_list = list(self._history)
            for i in range(len(hist_list) - 1):
                t0, R0, c0 = hist_list[i]
                t1, R1, c1 = hist_list[i + 1]
                if t0 <= t_req <= t1:
                    span = t1 - t0
                    if span <= self.max_gap_s and span > 1e-12:
                        alpha = (t_req - t0) / span
                        R_est = slerp_so3(R0, R1, alpha)
                        clamped = c0 or c1
                        interpolated = True
                        age_ms = min(t_req - t0, t1 - t_req) * 1000.0
                    elif span > self.max_gap_s:
                        return CompensationEstimate(
                            applied=False,
                            reason="imu_gap_at_frame_time",
                            frame_timestamp_s=t_req,
                            R_vib=np.eye(3, dtype=np.float64),
                            rotvec_cam_rad=np.zeros(3, dtype=np.float64),
                            H_rect=None,
                        )
                    break

        rv = log_so3(R_est)
        mag = float(np.linalg.norm(rv))
        if mag > self.max_correction_rad:
            rv = rv * (self.max_correction_rad / mag)
            R_est = exp_so3(rv)
            clamped = True

        assert self.K is not None and self.K_inv is not None
        H_rect = self.K @ R_est @ self.K_inv
        if abs(float(H_rect[2, 2])) > 1e-12:
            H_rect = H_rect / float(H_rect[2, 2])

        return CompensationEstimate(
            applied=True,
            reason="ok",
            frame_timestamp_s=t_req,
            R_vib=R_est,
            rotvec_cam_rad=rv,
            H_rect=H_rect,
            clamped=clamped,
            interpolated=interpolated,
            imu_age_ms=age_ms,
        )

    def warp_frame(
        self,
        frame: np.ndarray,
        estimate: CompensationEstimate,
        *,
        undistort: bool = False,
    ) -> np.ndarray:
        """Apply image-space de-rotation H_rect to *frame* if *estimate.applied* is True."""
        if not self.enabled or not estimate.applied or estimate.H_rect is None:
            return frame
        src = frame
        if undistort and self.dist_coeffs is not None and self.K is not None:
            src = cv2.undistort(frame, self.K, self.dist_coeffs)
        h, w = src.shape[:2]
        return cv2.warpPerspective(
            src,
            estimate.H_rect,
            (w, h),
            flags=cv2.INTER_LINEAR,
            borderMode=cv2.BORDER_CONSTANT,
        )

    def get_effective_ipm_homography(
        self,
        H_ipm_base: np.ndarray,
        estimate: CompensationEstimate,
    ) -> np.ndarray:
        """Return single-step vibrated->BEV homography (H_ipm_base @ H_rect) if applied."""
        if not self.enabled or not estimate.applied or estimate.H_rect is None:
            return np.asarray(H_ipm_base, dtype=np.float64)
        return compose_ipm_homography(H_ipm_base, estimate.H_rect)

    def diagnostics(self) -> Dict[str, Any]:
        return {
            "enabled": self.enabled,
            "samples_accepted": self.samples_accepted,
            "samples_rejected_out_of_order": self.samples_rejected_out_of_order,
            "gap_resets": self.gap_resets,
            "buffer_len": len(self._history),
        }
