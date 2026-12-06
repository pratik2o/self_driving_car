#!/usr/bin/env python3
"""
benchmark_imu_compensation.py - Reproducible offline A/B/C benchmark comparing:
  A) Raw baseline (Raw Frame -> IPM -> Lane Detection -> Pure Pursuit)
  B) VidGear Kalman (FrameStabilizer(KALMAN) -> IPM -> Lane Detection -> Pure Pursuit)
  C) IMU rotational compensation (single-step H_eff = H_base @ H_rect -> Lane Detection -> Pure Pursuit)

Supported modes:
  1. --synthetic-validation
       Generates a reproducible 3D projective road + lane scene with genuine
       low-frequency steering maneuvers plus high-frequency rotational vibration,
       calibrated pinhole K, R_camera_imu, and 100 Hz simulated IMU stream.
       Evaluates A, B, and C against zero-vibration ground-truth BEV and trajectory.
  2. --session-dir <dir> --imu-calibration <calib.json>
       Runs A, B, and C on a real synchronized dataset recorded by
       perception/record_camera_imu.py (video.mp4 + camera_frames.csv + imu_samples.csv).
  3. --video <path.mp4>
       Runs A and B on a video-only MP4 (e.g., recordings/drive_20261107_133924.mp4)
       and explicitly marks C as skipped when synchronized IMU logs and intrinsics
       are unavailable (never fabricates fake IMU data for real recordings).

Never touches live cameras, motors, ROS 2 hardware nodes, or network services.
"""

from __future__ import annotations

import argparse
import csv
import gc
import json
import math
import platform
import subprocess
import sys
import time
import tracemalloc
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import cv2
import numpy as np

SCRIPT_DIR = Path(__file__).resolve().parent
REPO_ROOT = SCRIPT_DIR.parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

from benchmark_stabilization import get_process_memory_mb
from bev_lane import _pixel_to_vehicle_full, calibrate_thresholds, detect_lanes
from frame_stabilizer import FrameStabilizer, StabilizationError, validate_bgr_frame
from imu_camera_compensation import (
    IMUCameraCompensator,
    IMUDataError,
    exp_so3,
    load_camera_imu_calibration,
    log_so3,
)
from ipm_headless import IPMTransformer
from pure_pursuit import compute_steering_command


def _latency_stats(latencies_ms: List[float]) -> Dict[str, float]:
    """Compute latency summary metrics in milliseconds."""
    if not latencies_ms:
        return {
            "total_time_s": 0.0,
            "avg_fps": 0.0,
            "mean_ms": 0.0,
            "p50_ms": 0.0,
            "p95_ms": 0.0,
            "max_ms": 0.0,
        }
    arr = np.asarray(latencies_ms, dtype=np.float64)
    total_s = float(np.sum(arr)) / 1000.0
    return {
        "total_time_s": total_s,
        "avg_fps": (len(latencies_ms) / total_s) if total_s > 0.0 else 0.0,
        "mean_ms": float(np.mean(arr)),
        "p50_ms": float(np.percentile(arr, 50.0)),
        "p95_ms": float(np.percentile(arr, 95.0)),
        "max_ms": float(np.max(arr)),
    }


def _border_black_fraction(bev_gray: np.ndarray) -> float:
    """Fraction of pixels equal to zero (out-of-bounds black border after warp)."""
    if bev_gray.size == 0:
        return 0.0
    return float(np.mean(bev_gray == 0))


# ---------------------------------------------------------------------------
# Reproducible 3D projective synthetic validation generator
# ---------------------------------------------------------------------------

def _build_road_texture(width_px: int = 800, height_px: int = 1600, seed: int = 42) -> np.ndarray:
    """Create a deterministic dark textured asphalt canvas without markings (lanes drawn per frame)."""
    rng = np.random.default_rng(seed)
    base = rng.normal(loc=42.0, scale=7.0, size=(height_px, width_px)).clip(18, 78).astype(np.uint8)
    # Add sparse subtle asphalt speckles for realistic optical-flow tracking texture
    for _ in range(1200):
        x = int(rng.integers(0, width_px))
        y = int(rng.integers(0, height_px))
        r = int(rng.integers(1, 3))
        shade = int(rng.integers(24, 72))
        cv2.circle(base, (x, y), r, shade, -1)
    return cv2.cvtColor(base, cv2.COLOR_GRAY2BGR)


def _render_ground_pinhole_frame(
    road_tex: np.ndarray,
    K_inv_rays: np.ndarray,
    R_cam_from_world: np.ndarray,
    t_cam_in_world: np.ndarray,
    x_scroll_m: float,
    lane_lat_shift_m: float,
    lane_yaw_rad: float,
    width: int = 640,
    height: int = 480,
    lane_half_width_m: float = 0.175,
) -> np.ndarray:
    """Render 3D ground plane Z=0 through a pinhole camera with zero horizon wraparound."""
    # Transform camera optical rays into vehicle-local ground coordinates
    rays_veh = (R_cam_from_world.T @ K_inv_rays).reshape(3, height, width)
    dz = rays_veh[2]
    hit_mask = dz < -1e-3

    img = np.full((height, width, 3), 22, dtype=np.uint8)
    scale = np.zeros((height, width), dtype=np.float32)
    scale[hit_mask] = (-t_cam_in_world[2] / dz[hit_mask]).astype(np.float32)

    xg = t_cam_in_world[0] + scale * rays_veh[0]
    yg = t_cam_in_world[1] + scale * rays_veh[1]
    in_range = hit_mask & (xg > 0.15) & (xg < 4.0) & (np.abs(yg) < 1.2)

    # Sample tiling asphalt texture moving with car motion
    tex_h, tex_w = road_tex.shape[:2]
    tex_scale_x = tex_h / 2.0  # 2.0 m longitudinal tile
    tex_scale_y = tex_w / 2.4  # +-1.2 m width
    map_x = ((1.2 - yg) * tex_scale_y).astype(np.float32)
    map_y = np.mod((xg + x_scroll_m) * tex_scale_x, float(tex_h - 1)).astype(np.float32)
    map_x[~in_range] = -1.0
    map_y[~in_range] = -1.0
    sampled = cv2.remap(
        road_tex,
        map_x,
        map_y,
        interpolation=cv2.INTER_LINEAR,
        borderMode=cv2.BORDER_CONSTANT,
        borderValue=(22, 22, 22),
    )
    img[in_range] = sampled[in_range]

    # Transform ground points into the road-lane frame (offset by car lateral/yaw pose)
    cos_p = math.cos(lane_yaw_rad)
    sin_p = math.sin(lane_yaw_rad)
    dx_w = xg
    dy_w = yg - lane_lat_shift_m
    _ = cos_p * dx_w - sin_p * dy_w
    y_road = sin_p * dx_w + cos_p * dy_w

    lane_mask = in_range & (
        (np.abs(y_road - lane_half_width_m) < 0.014)
        | (np.abs(y_road + lane_half_width_m) < 0.014)
    )
    img[lane_mask] = (235, 235, 235)
    return img


def _compute_ground_ipm_homography(
    K: np.ndarray,
    R_nom_cam_from_veh: np.ndarray,
    t_cam: np.ndarray,
    dst_w: int = 300,
    dst_h: int = 450,
    mpp_x: float = 0.002,
    mpp_y: float = 0.002,
    x_near_m: float = 0.48,
) -> np.ndarray:
    """Exact ground-plane homography mapping nominal camera pixels -> calibrated BEV."""
    half_w_m = ((dst_w - 1) / 2.0) * mpp_x
    x_far_m = x_near_m + (dst_h - 1) * mpp_y
    world_corners = [
        (x_far_m, +half_w_m),
        (x_far_m, -half_w_m),
        (x_near_m, -half_w_m),
        (x_near_m, +half_w_m),
    ]
    bev_corners = [
        [0, 0],
        [dst_w - 1, 0],
        [dst_w - 1, dst_h - 1],
        [0, dst_h - 1],
    ]
    src_pts = []
    for xw, yw in world_corners:
        Pc = R_nom_cam_from_veh @ (np.array([xw, yw, 0.0], dtype=np.float64) - t_cam)
        uvw = K @ Pc
        src_pts.append([uvw[0] / uvw[2], uvw[1] / uvw[2]])
    return cv2.getPerspectiveTransform(
        np.asarray(src_pts, dtype=np.float32),
        np.asarray(bev_corners, dtype=np.float32),
    ).astype(np.float64)


def generate_synthetic_session(
    session_dir: Path,
    *,
    num_frames: int = 250,
    cam_fps: float = 25.0,
    imu_hz: float = 100.0,
) -> Dict[str, Any]:
    """Generate a reproducible synchronized camera + 100 Hz IMU validation session."""
    session_dir.mkdir(parents=True, exist_ok=True)
    width, height = 640, 480
    dst_w, dst_h = 300, 450
    mpp_x = mpp_y = 0.002
    x_near_m = 0.48

    K = np.array(
        [[520.0, 0.0, 320.0], [0.0, 520.0, 240.0], [0.0, 0.0, 1.0]],
        dtype=np.float64,
    )
    # IMU mounted flat on chassis (FLU: X=fwd, Y=left, Z=up); camera pitched down +22 deg
    R_cam_optical_from_flu = np.array(
        [[0.0, -1.0, 0.0], [0.0, 0.0, -1.0], [1.0, 0.0, 0.0]],
        dtype=np.float64,
    )
    pitch_down_rad = math.radians(22.0)
    R_camera_imu = exp_so3(np.array([pitch_down_rad, 0.0, 0.0])) @ R_cam_optical_from_flu
    t_cam = np.array([0.0, 0.0, 0.25], dtype=np.float64)

    H_base = _compute_ground_ipm_homography(
        K, R_camera_imu, t_cam, dst_w=dst_w, dst_h=dst_h, mpp_x=mpp_x, mpp_y=mpp_y, x_near_m=x_near_m
    )

    # Save calibration files
    ipm_cal_path = session_dir / "ipm_calibration.json"
    with open(ipm_cal_path, "w", encoding="utf-8") as f:
        json.dump(
            {
                "version": "synthetic_validation_v1",
                "source_image_width": width,
                "source_image_height": height,
                "destination_width_px": dst_w,
                "destination_height_px": dst_h,
                "homography": H_base.tolist(),
                "physical_scale": {"meters_per_pixel_x": mpp_x, "meters_per_pixel_y": mpp_y},
            },
            f,
            indent=2,
        )

    imu_cal_path = session_dir / "imu_calibration.json"
    true_bias = np.array([0.008, -0.005, 0.004], dtype=np.float64)
    with open(imu_cal_path, "w", encoding="utf-8") as f:
        json.dump(
            {
                "camera_matrix": K.tolist(),
                "dist_coeffs": None,
                "R_camera_imu": R_camera_imu.tolist(),
                "image_width": width,
                "image_height": height,
                "gyro_bias_rad_s": true_bias.tolist(),
                "yaw_axis_imu": [0.0, 0.0, 1.0],
            },
            f,
            indent=2,
        )

    # Precompute inverse-K pixel grid for fast exact planar projection
    uu, vv = np.meshgrid(np.arange(width, dtype=np.float64), np.arange(height, dtype=np.float64))
    ones = np.ones_like(uu)
    pix_h = np.stack([uu, vv, ones], axis=0).reshape(3, -1)
    K_inv_rays = np.linalg.inv(K) @ pix_h
    road_tex = _build_road_texture()

    def _chassis_pose(t_s: float) -> Tuple[float, float, float, float]:
        """Return (x_scroll_m, lane_lat_shift_m, lane_yaw_rad, chassis_yaw_world_rad)."""
        x_scroll = 0.65 * t_s
        if t_s < 4.0:
            # Phase 1: Straight tracking with pure high-freq vibration (0s .. 4s)
            return x_scroll, 0.0, 0.0, 0.0
        # Phase 2: Smooth 0.18 Hz steering S-maneuver (4s .. end)
        tau = t_s - 4.0
        lane_lat = 0.045 * math.sin(2.0 * math.pi * 0.18 * tau)
        lane_yaw = math.radians(6.5) * math.sin(2.0 * math.pi * 0.18 * tau)
        chassis_yaw = -lane_yaw
        return x_scroll, lane_lat, lane_yaw, chassis_yaw

    def _vib_rotvec_imu(t_s: float) -> np.ndarray:
        """High-frequency rotational vibration in IMU/FLU frame (roll + pitch)."""
        # Ramp smoothly in first 0.2 s
        env = min(1.0, t_s / 0.2)
        roll_rad = env * math.radians(2.2) * math.sin(2.0 * math.pi * 8.5 * t_s)
        pitch_rad = env * math.radians(2.8) * math.sin(2.0 * math.pi * 7.2 * t_s + 0.4)
        return np.array([roll_rad, pitch_rad, 0.0], dtype=np.float64)

    def _R_world_from_imu(t_s: float) -> np.ndarray:
        _, _, _, psi = _chassis_pose(t_s)
        return exp_so3(np.array([0.0, 0.0, psi])) @ exp_so3(_vib_rotvec_imu(t_s))

    duration_s = (num_frames - 1) / cam_fps
    dt_imu = 1.0 / imu_hz
    t_epoch_ns = 1_700_000_000_000_000_000
    n_imu = int(round(duration_s * imu_hz)) + 2

    imu_csv = session_dir / "imu_samples.csv"
    with open(imu_csv, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow([
            "sample_idx", "header_stamp_ns", "receipt_wall_ns", "receipt_monotonic_ns",
            "header_to_receipt_ms", "frame_id", "gx", "gy", "gz", "ax", "ay", "az",
        ])
        for k in range(n_imu):
            t_s = k * dt_imu
            R0 = _R_world_from_imu(max(0.0, t_s - dt_imu))
            R1 = _R_world_from_imu(t_s)
            omega_true = log_so3(R0.T @ R1) / dt_imu if k > 0 else np.zeros(3)
            g_meas = omega_true + true_bias
            stamp_ns = t_epoch_ns + int(round(t_s * 1e9))
            w.writerow([
                k + 1,
                stamp_ns,
                stamp_ns + 1_000_000,
                int(round(t_s * 1e9)),
                "1.000",
                "imu_link",
                f"{g_meas[0]:.6f}",
                f"{g_meas[1]:.6f}",
                f"{g_meas[2]:.6f}",
                "0.0",
                "0.0",
                "9.80665",
            ])

    fourcc = cv2.VideoWriter_fourcc(*"mp4v")
    vib_video_path = session_dir / "video.mp4"
    clean_video_path = session_dir / "clean_video.mp4"
    writer_vib = cv2.VideoWriter(str(vib_video_path), fourcc, cam_fps, (width, height))
    writer_clean = cv2.VideoWriter(str(clean_video_path), fourcc, cam_fps, (width, height))
    if not writer_vib.isOpened() or not writer_clean.isOpened():
        raise RuntimeError("Failed to open synthetic MP4 writers")

    cam_csv = session_dir / "camera_frames.csv"
    gt_csv = session_dir / "ground_truth.csv"
    try:
        with open(cam_csv, "w", newline="", encoding="utf-8") as fc, open(
            gt_csv, "w", newline="", encoding="utf-8"
        ) as fg:
            wc = csv.writer(fc)
            wg = csv.writer(fg)
            wc.writerow(["frame_idx", "capture_wall_ns", "capture_monotonic_ns", "width", "height"])
            wg.writerow([
                "frame_idx", "time_s", "phase", "vib_pitch_deg", "vib_roll_deg",
                "lane_lat_shift_m", "lane_yaw_rad",
            ])
            for idx in range(num_frames):
                t_s = idx / cam_fps
                x_scroll, lane_lat, lane_yaw, _ = _chassis_pose(t_s)
                theta_vib = _vib_rotvec_imu(t_s)
                R_vib_world = R_camera_imu @ exp_so3(-theta_vib)
                R_nom_world = R_camera_imu

                frame_vib = _render_ground_pinhole_frame(
                    road_tex, K_inv_rays, R_vib_world, t_cam, x_scroll, lane_lat, lane_yaw
                )
                frame_clean = _render_ground_pinhole_frame(
                    road_tex, K_inv_rays, R_nom_world, t_cam, x_scroll, lane_lat, lane_yaw
                )
                writer_vib.write(frame_vib)
                writer_clean.write(frame_clean)

                stamp_ns = t_epoch_ns + int(round(t_s * 1e9))
                wc.writerow([idx + 1, stamp_ns, int(round(t_s * 1e9)), width, height])
                wg.writerow([
                    idx + 1,
                    f"{t_s:.4f}",
                    "straight" if t_s < 4.0 else "maneuver",
                    f"{math.degrees(theta_vib[1]):.4f}",
                    f"{math.degrees(theta_vib[0]):.4f}",
                    f"{lane_lat:.5f}",
                    f"{lane_yaw:.5f}",
                ])
    finally:
        writer_vib.release()
        writer_clean.release()

    return {
        "session_dir": str(session_dir),
        "video_path": str(vib_video_path),
        "clean_video_path": str(clean_video_path),
        "ipm_calibration": str(ipm_cal_path),
        "imu_calibration": str(imu_cal_path),
        "imu_hz": imu_hz,
        "cam_fps": cam_fps,
        "num_frames": num_frames,
    }


# ---------------------------------------------------------------------------
# Worker pass (isolated per condition for clean memory / CPU measurement)
# ---------------------------------------------------------------------------

def _load_session_csvs(
    session_dir: Path,
) -> Tuple[List[float], List[Tuple[float, List[float], List[float]]]]:
    """Load camera frame timestamps (s) and IMU samples (t_s, gyro, accel) in uniform seconds."""
    cam_csv = session_dir / "camera_frames.csv"
    imu_csv = session_dir / "imu_samples.csv"
    if not cam_csv.exists() or not imu_csv.exists():
        raise FileNotFoundError(f"Session dir missing CSVs: {session_dir}")

    cam_times_s: List[float] = []
    with open(cam_csv, "r", encoding="utf-8") as f:
        for row in csv.DictReader(f):
            cam_times_s.append(int(row["capture_wall_ns"]) * 1e-9)

    imu_samples: List[Tuple[float, List[float], List[float]]] = []
    with open(imu_csv, "r", encoding="utf-8") as f:
        for row in csv.DictReader(f):
            ts_ns = int(row["header_stamp_ns"])
            if ts_ns <= 0:
                ts_ns = int(row["receipt_wall_ns"])
            imu_samples.append(
                (
                    ts_ns * 1e-9,
                    [float(row["gx"]), float(row["gy"]), float(row["gz"])],
                    [float(row["ax"]), float(row["ay"]), float(row["az"])],
                )
            )
    return cam_times_s, imu_samples


def _run_condition_worker(
    *,
    condition: str,  # "clean_ref", "raw", "vidgear_kalman", "imu_single_step"
    video_path: Path,
    ipm_cal_path: Path,
    session_dir: Optional[Path] = None,
    imu_cal_path: Optional[Path] = None,
    expected_imu_hz: float = 100.0,
    highpass_cutoff_hz: float = 1.8,
    max_frames: int = 0,
    lane_width_m: float = 0.35,
    speed_mps: float = 0.65,
    process_noise: float = 0.004,
    measurement_noise: float = 0.25,
    sample_dir: Optional[Path] = None,
    sample_indices: Optional[set[int]] = None,
) -> Dict[str, Any]:
    """Execute one isolated benchmark condition."""
    gc.collect()
    rss_before_mb, _ = get_process_memory_mb()
    tracemalloc.start()

    with open(ipm_cal_path, "r", encoding="utf-8") as f:
        cal_data = json.load(f)
    mpp_x = float(cal_data["physical_scale"]["meters_per_pixel_x"])
    mpp_y = float(cal_data["physical_scale"]["meters_per_pixel_y"])
    ipm = IPMTransformer(str(ipm_cal_path))

    stabilizer: Optional[FrameStabilizer] = None
    compensator: Optional[IMUCameraCompensator] = None
    cam_times_s: List[float] = []
    imu_samples: List[Tuple[float, List[float], List[float]]] = []

    t_init0 = time.perf_counter()
    if condition == "vidgear_kalman":
        stabilizer = FrameStabilizer(
            enabled=True,
            mode="kalman",
            process_noise=process_noise,
            measurement_noise=measurement_noise,
        )
    elif condition == "imu_single_step":
        if session_dir is None or imu_cal_path is None:
            raise ValueError("imu_single_step requires --session-dir and --imu-calibration")
        cam_times_s, imu_samples = _load_session_csvs(session_dir)
        cal_imu = load_camera_imu_calibration(str(imu_cal_path))
        compensator = IMUCameraCompensator(
            enabled=True,
            camera_matrix=cal_imu["camera_matrix"],
            dist_coeffs=cal_imu["dist_coeffs"],
            R_camera_imu=cal_imu["R_camera_imu"],
            expected_imu_hz=expected_imu_hz,
            highpass_cutoff_hz=highpass_cutoff_hz,
            gyro_bias_rad_s=cal_imu["gyro_bias_rad_s"],
            compensate_yaw=False,
            yaw_axis_imu=cal_imu.get("yaw_axis_imu"),
        )
    init_time_ms = (time.perf_counter() - t_init0) * 1000.0

    cap = cv2.VideoCapture(str(video_path))
    if not cap.isOpened():
        raise RuntimeError(f"Could not open video: {video_path}")

    latencies_ms: List[float] = []
    per_frame: List[Dict[str, Any]] = []
    bev_mads: List[float] = []
    black_fracs: List[float] = []
    prev_bev_gray: Optional[np.ndarray] = None
    thresh_cfg: Optional[Dict[str, Any]] = None
    smooth_center_coeffs: Optional[Tuple[float, float, float]] = None
    prev_steering_error = 0.0

    frames_read = 0
    dropped = 0
    valid_lanes = 0
    imu_applied_count = 0
    imu_clamped_count = 0
    imu_cursor = 0
    cpu_time_s = 0.0

    try:
        while max_frames <= 0 or frames_read < max_frames:
            ok, frame = cap.read()
            if not ok:
                break
            frames_read += 1
            if frame is None:
                dropped += 1
                continue
            validate_bgr_frame(frame)
            if (frame.shape[1], frame.shape[0]) != (ipm.src_w, ipm.src_h):
                frame = cv2.resize(frame, (ipm.src_w, ipm.src_h))

            # Push up-to-frame IMU samples before frame timestamp (offline streaming order)
            frame_ts = (
                cam_times_s[frames_read - 1]
                if (compensator is not None and frames_read - 1 < len(cam_times_s))
                else 0.0
            )
            if compensator is not None:
                while imu_cursor < len(imu_samples) and imu_samples[imu_cursor][0] <= frame_ts + 1e-6:
                    ts, g, a = imu_samples[imu_cursor]
                    try:
                        compensator.push_imu(ts, g, a)
                    except IMUDataError:
                        pass
                    imu_cursor += 1

            t0 = time.perf_counter()
            cpu0 = time.process_time()

            if condition == "vidgear_kalman":
                assert stabilizer is not None
                try:
                    proc = stabilizer.stabilize(frame)
                    validate_bgr_frame(proc)
                except (StabilizationError, ValueError):
                    dropped += 1
                    continue
                bev = ipm.transform(proc)
            elif condition == "imu_single_step":
                assert compensator is not None
                est = compensator.estimate_for_frame(frame_ts)
                if est.applied:
                    imu_applied_count += 1
                if est.clamped:
                    imu_clamped_count += 1
                src_for_ipm = frame
                if compensator.dist_coeffs is not None and compensator.K is not None:
                    src_for_ipm = cv2.undistort(frame, compensator.K, compensator.dist_coeffs)
                H_eff = compensator.get_effective_ipm_homography(ipm.H, est)
                bev = cv2.warpPerspective(
                    src_for_ipm,
                    H_eff,
                    (ipm.dst_w, ipm.dst_h),
                    flags=cv2.INTER_LINEAR,
                    borderMode=cv2.BORDER_CONSTANT,
                )
                proc = None
            else:
                bev = ipm.transform(frame)
                proc = None

            bev_gray = cv2.cvtColor(bev, cv2.COLOR_BGR2GRAY) if bev.ndim == 3 else bev
            if thresh_cfg is None or (frames_read % 30 == 0):
                thresh_cfg = calibrate_thresholds(bev_gray)

            lane_res = detect_lanes(
                bev_gray,
                thresh_cfg,
                lane_width_m,
                mpp_x,
                mpp_y,
                min_confidence=0.3,
            )

            steering_error = 0.0
            if lane_res["valid"]:
                valid_lanes += 1
                raw_coeffs = lane_res["centerline_coeffs"]
                if raw_coeffs is not None:
                    if smooth_center_coeffs is None:
                        smooth_center_coeffs = raw_coeffs
                    else:
                        smooth_center_coeffs = tuple(
                            0.6 * n + 0.4 * p for n, p in zip(raw_coeffs, smooth_center_coeffs)
                        )
                    a_s, b_s, c_s = smooth_center_coeffs
                    y_pts = np.linspace(0, ipm.dst_h - 1, 20)
                    x_pts = a_s * y_pts**2 + b_s * y_pts + c_s
                    centerline_px = [(int(round(x)), int(round(y))) for x, y in zip(x_pts, y_pts)]
                else:
                    centerline_px = lane_res["centerline_points_px"]

                pts_near_to_far = list(reversed(centerline_px))
                centerline_veh = [
                    _pixel_to_vehicle_full(col, row, ipm.dst_w, ipm.dst_h, mpp_x, mpp_y)
                    for col, row in pts_near_to_far
                ]
                pp_res = compute_steering_command(centerline_veh, speed_mps, prev_steering_error, 0.04)
                steering_error = float(pp_res["steering_error"])
                prev_steering_error = steering_error

            cpu_time_s += time.process_time() - cpu0
            elapsed_ms = (time.perf_counter() - t0) * 1000.0
            latencies_ms.append(elapsed_ms)

            # Untimed diagnostics
            if prev_bev_gray is not None:
                bev_mads.append(float(np.mean(cv2.absdiff(prev_bev_gray, bev_gray))))
            prev_bev_gray = bev_gray
            black_fracs.append(_border_black_fraction(bev_gray))

            if sample_dir is not None and sample_indices and frames_read in sample_indices:
                sample_dir.mkdir(parents=True, exist_ok=True)
                cv2.imwrite(str(sample_dir / f"frame_{frames_read:04d}_{condition}_bev.jpg"), bev)
                if proc is not None:
                    cv2.imwrite(str(sample_dir / f"frame_{frames_read:04d}_{condition}_cam.jpg"), proc)
                elif condition == "raw":
                    cv2.imwrite(str(sample_dir / f"frame_{frames_read:04d}_{condition}_cam.jpg"), frame)

            per_frame.append({
                "frame_idx": frames_read,
                "latency_ms": elapsed_ms,
                "valid": int(lane_res["valid"]),
                "confidence": float(lane_res["confidence"]),
                "lateral_offset_m": float(lane_res["lateral_offset_m"]),
                "heading_error_rad": float(lane_res["heading_error_rad"]),
                "steering_error": steering_error,
                "black_border_frac": black_fracs[-1],
            })
    finally:
        cap.release()
        if stabilizer is not None:
            stabilizer.clean()
        if compensator is not None:
            compensator.reset()

    _, py_peak_bytes = tracemalloc.get_traced_memory()
    tracemalloc.stop()
    rss_after_mb, rss_peak_mb = get_process_memory_mb()

    stats = _latency_stats(latencies_ms)
    total_time_s = stats["total_time_s"]
    cpu_util_pct = (cpu_time_s / total_time_s * 100.0) if total_time_s > 0.0 else 0.0

    return {
        "condition": condition,
        "status": "ok",
        "init_time_ms": init_time_ms,
        "frames_processed": len(latencies_ms),
        "dropped": dropped,
        "valid_lanes": valid_lanes,
        "imu_applied_count": imu_applied_count,
        "imu_clamped_count": imu_clamped_count,
        **stats,
        "cpu_time_s": cpu_time_s,
        "cpu_util_pct": cpu_util_pct,
        "rss_before_mb": rss_before_mb,
        "rss_after_mb": rss_after_mb,
        "rss_peak_mb": rss_peak_mb,
        "py_peak_kb": py_peak_bytes / 1024.0,
        "mean_bev_interframe_mad": float(np.mean(bev_mads)) if bev_mads else 0.0,
        "mean_black_border_pct": float(np.mean(black_fracs) * 100.0) if black_fracs else 0.0,
        "per_frame": per_frame,
    }


def _invoke_subprocess_worker(
    *,
    condition: str,
    video_path: Path,
    ipm_cal_path: Path,
    session_dir: Optional[Path],
    imu_cal_path: Optional[Path],
    args: argparse.Namespace,
    sample_dir: Path,
    sample_indices: List[int],
) -> Dict[str, Any]:
    """Run one condition in an isolated subprocess for unbiased OS RSS peak measurement."""
    cmd = [
        sys.executable,
        str(Path(__file__).resolve()),
        "--worker-condition", condition,
        "--worker-video", str(video_path),
        "--calibration", str(ipm_cal_path),
        "--max-frames", str(args.max_frames),
        "--lane-width-m", str(args.lane_width_m),
        "--speed-mps", str(args.speed_mps),
        "--imu-hz", str(args.imu_hz),
        "--highpass-cutoff-hz", str(args.highpass_cutoff_hz),
        "--process-noise", str(args.process_noise),
        "--measurement-noise", str(args.measurement_noise),
        "--output-dir", str(sample_dir),
        "--sample-frames", ",".join(str(i) for i in sample_indices),
    ]
    if session_dir is not None:
        cmd.extend(["--session-dir", str(session_dir)])
    if imu_cal_path is not None:
        cmd.extend(["--imu-calibration", str(imu_cal_path)])
    proc = subprocess.run(cmd, capture_output=True, text=True, check=True)
    return json.loads(proc.stdout)


def _compute_gt_comparison(
    cond_res: Dict[str, Any],
    ref_res: Dict[str, Any],
) -> Dict[str, Optional[float]]:
    """Compare one condition's per-frame lane/steering outputs against unshaken reference."""
    ref_map = {r["frame_idx"]: r for r in ref_res["per_frame"]}
    lat_errs_cm: List[float] = []
    head_errs_deg: List[float] = []
    steer_errs: List[float] = []
    for r in cond_res["per_frame"]:
        ref = ref_map.get(r["frame_idx"])
        if ref is None or not (r["valid"] and ref["valid"]):
            continue
        lat_errs_cm.append((r["lateral_offset_m"] - ref["lateral_offset_m"]) * 100.0)
        head_errs_deg.append(math.degrees(r["heading_error_rad"] - ref["heading_error_rad"]))
        steer_errs.append(r["steering_error"] - ref["steering_error"])

    if not lat_errs_cm:
        return {
            "matched_valid_frames": 0,
            "lat_rmse_cm": None,
            "lat_max_cm": None,
            "head_rmse_deg": None,
            "steer_rmse": None,
        }
    return {
        "matched_valid_frames": len(lat_errs_cm),
        "lat_rmse_cm": float(np.sqrt(np.mean(np.square(lat_errs_cm)))),
        "lat_max_cm": float(np.max(np.abs(lat_errs_cm))),
        "head_rmse_deg": float(np.sqrt(np.mean(np.square(head_errs_deg)))),
        "steer_rmse": float(np.sqrt(np.mean(np.square(steer_errs)))),
    }


def _build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description="A/B/C benchmark: Raw vs VidGear Kalman vs IMU Camera Compensation"
    )
    p.add_argument("--synthetic-validation", action="store_true", help="Run reproducible 3D projective simulation (default if no --video/--session-dir).")
    p.add_argument("--session-dir", type=Path, default=None, help="Synchronized session directory from record_camera_imu.py.")
    p.add_argument("--imu-calibration", type=Path, default=None, help="Camera+IMU calibration JSON (K, dist_coeffs, R_camera_imu).")
    p.add_argument("--video", type=Path, default=None, help="Video-only MP4 file (runs A & B; skips C with diagnostic note).")
    p.add_argument("--calibration", type=Path, default=REPO_ROOT / "calibration" / "ipm_calibration.json", help="IPM calibration JSON.")
    p.add_argument("--output-dir", type=Path, default=REPO_ROOT / "outputs" / "imu_compensation_benchmark", help="Output directory for CSV/summary/samples.")
    p.add_argument("--max-frames", type=int, default=250, help="Max frames (0 = all).")
    p.add_argument("--imu-hz", type=float, default=100.0, help="Expected IMU sampling frequency (Hz).")
    p.add_argument("--highpass-cutoff-hz", type=float, default=1.0, help="SO(3) high-pass cutoff (Hz).")
    p.add_argument("--lane-width-m", type=float, default=0.35)
    p.add_argument("--speed-mps", type=float, default=0.65)
    p.add_argument("--process-noise", type=float, default=0.004)
    p.add_argument("--measurement-noise", type=float, default=0.25)
    p.add_argument("--sample-frames", type=str, default="45,150,210")
    # Internal worker args
    p.add_argument("--worker-condition", type=str, default=None)
    p.add_argument("--worker-video", type=Path, default=None)
    return p


def main(argv: Optional[List[str]] = None) -> int:
    args = _build_parser().parse_args(argv)
    sample_indices = [int(s) for s in args.sample_frames.split(",") if s.strip().isdigit()]

    if args.worker_condition is not None:
        res = _run_condition_worker(
            condition=args.worker_condition,
            video_path=args.worker_video,
            ipm_cal_path=args.calibration,
            session_dir=args.session_dir,
            imu_cal_path=args.imu_calibration,
            expected_imu_hz=args.imu_hz,
            highpass_cutoff_hz=args.highpass_cutoff_hz,
            max_frames=args.max_frames,
            lane_width_m=args.lane_width_m,
            speed_mps=args.speed_mps,
            process_noise=args.process_noise,
            measurement_noise=args.measurement_noise,
            sample_dir=args.output_dir,
            sample_indices=set(sample_indices),
        )
        print(json.dumps(res))
        return 0

    out_dir = args.output_dir
    out_dir.mkdir(parents=True, exist_ok=True)
    sample_dir = out_dir / "samples"
    sample_dir.mkdir(parents=True, exist_ok=True)

    run_mode = "synthetic_validation"
    clean_ref_res: Optional[Dict[str, Any]] = None
    cond_results: Dict[str, Dict[str, Any]] = {}
    session_dir = args.session_dir
    imu_cal = args.imu_calibration

    if args.session_dir is not None:
        run_mode = "synchronized_session"
        video_path = args.session_dir / "video.mp4"
        ipm_cal = args.calibration
        if not video_path.exists():
            raise FileNotFoundError(f"Missing {video_path}")
    elif args.video is not None:
        run_mode = "video_only"
        video_path = args.video
        ipm_cal = args.calibration
        if not video_path.exists():
            raise FileNotFoundError(f"Missing {video_path}")
    else:
        run_mode = "synthetic_validation"
        syn_dir = out_dir / "synthetic_session"
        syn_meta = generate_synthetic_session(
            syn_dir,
            num_frames=args.max_frames if args.max_frames > 0 else 250,
            imu_hz=args.imu_hz,
        )
        video_path = Path(syn_meta["video_path"])
        clean_video = Path(syn_meta["clean_video_path"])
        ipm_cal = Path(syn_meta["ipm_calibration"])
        imu_cal = Path(syn_meta["imu_calibration"])
        session_dir = syn_dir
        clean_ref_res = _invoke_subprocess_worker(
            condition="clean_ref",
            video_path=clean_video,
            ipm_cal_path=ipm_cal,
            session_dir=None,
            imu_cal_path=None,
            args=args,
            sample_dir=sample_dir,
            sample_indices=sample_indices,
        )

    # Condition A: Raw
    cond_results["raw"] = _invoke_subprocess_worker(
        condition="raw",
        video_path=video_path,
        ipm_cal_path=ipm_cal,
        session_dir=None,
        imu_cal_path=None,
        args=args,
        sample_dir=sample_dir,
        sample_indices=sample_indices,
    )

    # Condition B: VidGear Kalman (if vidgear is available)
    try:
        import vidgear  # noqa: F401

        cond_results["vidgear_kalman"] = _invoke_subprocess_worker(
            condition="vidgear_kalman",
            video_path=video_path,
            ipm_cal_path=ipm_cal,
            session_dir=None,
            imu_cal_path=None,
            args=args,
            sample_dir=sample_dir,
            sample_indices=sample_indices,
        )
    except Exception as exc:
        cond_results["vidgear_kalman"] = {
            "condition": "vidgear_kalman",
            "status": f"skipped ({type(exc).__name__}: {exc})",
        }

    # Condition C: IMU single-step (strictly gated on real/synthetic IMU CSV + calibration)
    if session_dir is not None and imu_cal is not None and (session_dir / "imu_samples.csv").exists():
        cond_results["imu_single_step"] = _invoke_subprocess_worker(
            condition="imu_single_step",
            video_path=video_path,
            ipm_cal_path=ipm_cal,
            session_dir=session_dir,
            imu_cal_path=imu_cal,
            args=args,
            sample_dir=sample_dir,
            sample_indices=sample_indices,
        )
    else:
        cond_results["imu_single_step"] = {
            "condition": "imu_single_step",
            "status": "skipped_missing_synchronized_imu_and_intrinsics",
        }

    # Compute ground-truth error comparison when clean reference exists (synthetic_validation)
    gt_metrics: Dict[str, Dict[str, Optional[float]]] = {}
    if clean_ref_res is not None:
        for name, res in cond_results.items():
            if res.get("status") == "ok":
                gt_metrics[name] = _compute_gt_comparison(res, clean_ref_res)

    # Write summary CSV
    summary_csv = out_dir / "benchmark_summary.csv"
    summary_fields = [
        "condition", "status", "frames_processed", "valid_lanes", "init_time_ms",
        "avg_fps", "mean_ms", "p50_ms", "p95_ms", "max_ms", "cpu_util_pct",
        "rss_peak_mb", "py_peak_kb", "mean_bev_interframe_mad", "mean_black_border_pct",
        "imu_applied_count", "imu_clamped_count",
        "lat_rmse_cm_vs_clean", "lat_max_cm_vs_clean", "head_rmse_deg_vs_clean", "steer_rmse_vs_clean",
    ]
    with open(summary_csv, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=summary_fields)
        w.writeheader()
        rows_for_write = []
        if clean_ref_res is not None:
            rows_for_write.append(clean_ref_res)
        for key in ("raw", "vidgear_kalman", "imu_single_step"):
            rows_for_write.append(cond_results[key])
        for row in rows_for_write:
            name = row["condition"]
            gt = gt_metrics.get(name, {})
            if row.get("status") != "ok":
                w.writerow({"condition": name, "status": row.get("status", "skipped")})
                continue
            w.writerow({
                "condition": name,
                "status": "ok",
                "frames_processed": row["frames_processed"],
                "valid_lanes": row["valid_lanes"],
                "init_time_ms": f"{row['init_time_ms']:.3f}",
                "avg_fps": f"{row['avg_fps']:.2f}",
                "mean_ms": f"{row['mean_ms']:.3f}",
                "p50_ms": f"{row['p50_ms']:.3f}",
                "p95_ms": f"{row['p95_ms']:.3f}",
                "max_ms": f"{row['max_ms']:.3f}",
                "cpu_util_pct": f"{row['cpu_util_pct']:.2f}",
                "rss_peak_mb": f"{row['rss_peak_mb']:.2f}" if row["rss_peak_mb"] is not None else "",
                "py_peak_kb": f"{row['py_peak_kb']:.2f}",
                "mean_bev_interframe_mad": f"{row['mean_bev_interframe_mad']:.4f}",
                "mean_black_border_pct": f"{row['mean_black_border_pct']:.3f}",
                "imu_applied_count": row.get("imu_applied_count", 0),
                "imu_clamped_count": row.get("imu_clamped_count", 0),
                "lat_rmse_cm_vs_clean": f"{gt['lat_rmse_cm']:.3f}" if gt.get("lat_rmse_cm") is not None else "",
                "lat_max_cm_vs_clean": f"{gt['lat_max_cm']:.3f}" if gt.get("lat_max_cm") is not None else "",
                "head_rmse_deg_vs_clean": f"{gt['head_rmse_deg']:.3f}" if gt.get("head_rmse_deg") is not None else "",
                "steer_rmse_vs_clean": f"{gt['steer_rmse']:.5f}" if gt.get("steer_rmse") is not None else "",
            })

    # Write per-frame CSV across available conditions
    per_frame_csv = out_dir / "per_frame_comparison.csv"
    ok_conds = [k for k in ("raw", "vidgear_kalman", "imu_single_step") if cond_results[k].get("status") == "ok"]
    per_maps = {k: {r["frame_idx"]: r for r in cond_results[k]["per_frame"]} for k in ok_conds}
    if clean_ref_res is not None:
        per_maps["clean_ref"] = {r["frame_idx"]: r for r in clean_ref_res["per_frame"]}
        cols_order = ["clean_ref"] + ok_conds
    else:
        cols_order = ok_conds
    all_frames = sorted({idx for m in per_maps.values() for idx in m})
    with open(per_frame_csv, "w", newline="", encoding="utf-8") as f:
        header = ["frame_idx"]
        for c in cols_order:
            header.extend([
                f"{c}_ms", f"{c}_valid", f"{c}_lat_m", f"{c}_head_rad", f"{c}_steer", f"{c}_border_pct"
            ])
        w = csv.writer(f)
        w.writerow(header)
        for idx in all_frames:
            row_out: List[Any] = [idx]
            for c in cols_order:
                r = per_maps[c].get(idx, {})
                row_out.extend([
                    f"{r.get('latency_ms', 0.0):.4f}",
                    r.get("valid", 0),
                    f"{r.get('lateral_offset_m', 0.0):.5f}",
                    f"{r.get('heading_error_rad', 0.0):.5f}",
                    f"{r.get('steering_error', 0.0):.5f}",
                    f"{r.get('black_border_frac', 0.0) * 100.0:.2f}",
                ])
            w.writerow(row_out)

    # Human-readable TXT summary
    lines = [
        "=" * 78,
        f"IMU CAMERA COMPENSATION A/B/C BENCHMARK ({run_mode})",
        "=" * 78,
        f"Platform : {platform.system()} {platform.release()} ({platform.machine()}) | "
        f"Python {sys.version.split()[0]} | OpenCV {cv2.__version__} | NumPy {np.__version__}",
        f"Video    : {video_path}",
        f"IPM Cal  : {ipm_cal}",
        f"IMU Cal  : {imu_cal if imu_cal else 'N/A (not provided)'}",
        "-" * 78,
    ]
    for key in (("clean_ref",) if clean_ref_res else ()) + ("raw", "vidgear_kalman", "imu_single_step"):
        row = clean_ref_res if key == "clean_ref" else cond_results[key]
        if row.get("status") != "ok":
            lines.append(f"{key:<18} | STATUS={row.get('status')}")
            continue
        rss_s = f"{row['rss_peak_mb']:.1f} MB" if row["rss_peak_mb"] is not None else "N/A"
        gt = gt_metrics.get(key, {})
        gt_str = ""
        if gt.get("lat_rmse_cm") is not None:
            gt_str = (
                f" | lat_RMSE={gt['lat_rmse_cm']:.2f}cm (max={gt['lat_max_cm']:.2f}cm)"
                f" | head_RMSE={gt['head_rmse_deg']:.2f}deg"
            )
        lines.append(
            f"{key:<18} | FPS={row['avg_fps']:6.1f} | mean={row['mean_ms']:5.2f}ms | "
            f"p95={row['p95_ms']:5.2f}ms | CPU={row['cpu_util_pct']:5.1f}% | "
            f"RSS={rss_s} | valid={row['valid_lanes']}/{row['frames_processed']} | "
            f"BEV_MAD={row['mean_bev_interframe_mad']:.2f} | "
            f"border={row['mean_black_border_pct']:.1f}%{gt_str}"
        )
    lines.extend([
        "-" * 78,
        f"Summary CSV : {summary_csv}",
        f"Per-Frame   : {per_frame_csv}",
        f"Samples Dir : {sample_dir}",
        "=" * 78,
    ])
    summary_txt = out_dir / "benchmark_summary.txt"
    text_out = "\n".join(lines)
    summary_txt.write_text(text_out + "\n", encoding="utf-8")
    print(text_out)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
