#!/usr/bin/env python3
"""
benchmark_stabilization.py - Reproducible offline A/B benchmark comparing:
  A) Original frames (stabilization disabled pass-through)
  B) VidGear Kalman stabilization (StabilizerMode.KALMAN)

Measures both standalone stabilization performance and full BEV perception
pipeline performance (Frame -> Stabilization -> IPM -> Lane Detection -> Pure Pursuit),
along with IPM geometric impact on recorded driving footage.

Never touches hardware, cameras, ROS 2 topics, or vehicle actuators.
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

from bev_lane import _pixel_to_vehicle_full, calibrate_thresholds, detect_lanes
from frame_stabilizer import FrameStabilizer, StabilizationError, validate_bgr_frame
from ipm_headless import IPMTransformer
from pure_pursuit import compute_steering_command


# ---------------------------------------------------------------------------
# Cross-platform RSS memory measurement (stdlib only, no psutil required)
# ---------------------------------------------------------------------------

def get_process_memory_mb() -> Tuple[Optional[float], Optional[float]]:
    """Return (current_rss_mb, peak_rss_mb) for the current process."""
    if sys.platform == "win32":
        try:
            import ctypes
            from ctypes import wintypes

            class PROCESS_MEMORY_COUNTERS(ctypes.Structure):
                _fields_ = [
                    ("cb", wintypes.DWORD),
                    ("PageFaultCount", wintypes.DWORD),
                    ("PeakWorkingSetSize", ctypes.c_size_t),
                    ("WorkingSetSize", ctypes.c_size_t),
                    ("QuotaPeakPagedPoolUsage", ctypes.c_size_t),
                    ("QuotaPagedPoolUsage", ctypes.c_size_t),
                    ("QuotaPeakNonPagedPoolUsage", ctypes.c_size_t),
                    ("QuotaNonPagedPoolUsage", ctypes.c_size_t),
                    ("PagefileUsage", ctypes.c_size_t),
                    ("PeakPagefileUsage", ctypes.c_size_t),
                ]

            kernel32 = ctypes.WinDLL("kernel32", use_last_error=True)
            GetCurrentProcess = kernel32.GetCurrentProcess
            GetCurrentProcess.restype = wintypes.HANDLE
            K32GetProcessMemoryInfo = kernel32.K32GetProcessMemoryInfo
            K32GetProcessMemoryInfo.argtypes = [
                wintypes.HANDLE,
                ctypes.POINTER(PROCESS_MEMORY_COUNTERS),
                wintypes.DWORD,
            ]
            K32GetProcessMemoryInfo.restype = wintypes.BOOL
            counters = PROCESS_MEMORY_COUNTERS()
            counters.cb = ctypes.sizeof(PROCESS_MEMORY_COUNTERS)
            ok = K32GetProcessMemoryInfo(
                GetCurrentProcess(), ctypes.byref(counters), counters.cb
            )
            if ok:
                mb = 1024.0 * 1024.0
                return counters.WorkingSetSize / mb, counters.PeakWorkingSetSize / mb
        except Exception:
            return None, None
        return None, None

    # Linux / POSIX
    curr_mb: Optional[float] = None
    peak_mb: Optional[float] = None
    status_path = Path("/proc/self/status")
    if status_path.exists():
        try:
            for line in status_path.read_text(encoding="utf-8").splitlines():
                if line.startswith("VmRSS:"):
                    curr_mb = float(line.split()[1]) / 1024.0
                elif line.startswith("VmHWM:"):
                    peak_mb = float(line.split()[1]) / 1024.0
        except Exception:
            pass
    if peak_mb is None:
        try:
            import resource

            ru = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
            # macOS reports bytes, Linux reports KiB
            peak_mb = (ru / (1024.0 * 1024.0)) if sys.platform == "darwin" else (ru / 1024.0)
        except Exception:
            pass
    return curr_mb, peak_mb


def _latency_stats(latencies_ms: List[float]) -> Dict[str, float]:
    """Compute summary latency statistics in milliseconds."""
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
    n = len(latencies_ms)
    return {
        "total_time_s": total_s,
        "avg_fps": (n / total_s) if total_s > 0.0 else 0.0,
        "mean_ms": float(np.mean(arr)),
        "p50_ms": float(np.percentile(arr, 50.0)),
        "p95_ms": float(np.percentile(arr, 95.0)),
        "max_ms": float(np.max(arr)),
    }


def _compute_interframe_mad(prev_gray: Optional[np.ndarray], gray: np.ndarray) -> float:
    """Mean absolute pixel difference (0..255) across consecutive frames."""
    if prev_gray is None:
        return 0.0
    return float(np.mean(cv2.absdiff(prev_gray, gray)))


def _run_worker(
    *,
    video_path: Path,
    calibration_path: Path,
    enabled: bool,
    mode: str,
    process_noise: float,
    measurement_noise: float,
    target_w: int,
    target_h: int,
    max_frames: int,
    pipeline_mode: str,
    lane_width_m: float,
    speed_mps: float,
    sample_dir: Optional[Path] = None,
    sample_indices: Optional[set[int]] = None,
) -> Dict[str, Any]:
    """Execute one isolated benchmark pass (stabilization-only or full pipeline)."""
    gc.collect()
    rss_before_mb, _ = get_process_memory_mb()
    tracemalloc.start()

    ipm: Optional[IPMTransformer] = None
    mpp_x = 0.0
    mpp_y = 0.0
    if pipeline_mode == "full":
        with open(calibration_path, "r", encoding="utf-8") as f:
            cal_data = json.load(f)
        if not cal_data.get("physical_scale"):
            raise ValueError(f"Calibration {calibration_path} missing physical_scale")
        mpp_x = float(cal_data["physical_scale"]["meters_per_pixel_x"])
        mpp_y = float(cal_data["physical_scale"]["meters_per_pixel_y"])
        ipm = IPMTransformer(str(calibration_path))

    t_init_start = time.perf_counter()
    stabilizer = FrameStabilizer(
        enabled=enabled,
        mode=mode,
        process_noise=process_noise,
        measurement_noise=measurement_noise,
    )
    init_time_ms = (time.perf_counter() - t_init_start) * 1000.0

    cap = cv2.VideoCapture(str(video_path))
    if not cap.isOpened():
        stabilizer.clean()
        tracemalloc.stop()
        raise RuntimeError(f"Could not open video: {video_path}")

    latencies_ms: List[float] = []
    per_frame_records: List[Dict[str, Any]] = []
    dropped_or_invalid = 0
    frames_read = 0
    input_dims = ""
    output_dims = ""
    prev_cam_gray: Optional[np.ndarray] = None
    interframe_mads: List[float] = []

    thresh_cfg = None
    prev_steering_error = 0.0
    smooth_center_coeffs = None
    valid_lanes = 0
    prev_bev_gray: Optional[np.ndarray] = None
    bev_interframe_mads: List[float] = []
    cpu_time_s = 0.0

    tag = "kalman" if enabled else "orig"

    try:
        while max_frames <= 0 or frames_read < max_frames:
            ok, raw_frame = cap.read()
            if not ok:
                break
            frames_read += 1

            if raw_frame is None:
                dropped_or_invalid += 1
                per_frame_records.append({"frame_idx": frames_read, "dropped": 1, "latency_ms": 0.0})
                continue

            try:
                validate_bgr_frame(raw_frame)
            except ValueError:
                dropped_or_invalid += 1
                per_frame_records.append({"frame_idx": frames_read, "dropped": 1, "latency_ms": 0.0})
                continue

            if (raw_frame.shape[1], raw_frame.shape[0]) != (target_w, target_h):
                frame = cv2.resize(raw_frame, (target_w, target_h))
            else:
                frame = raw_frame

            if not input_dims:
                input_dims = f"{frame.shape[1]}x{frame.shape[0]}"

            t0 = time.perf_counter()
            cpu0 = time.process_time()
            try:
                proc_frame = stabilizer.stabilize(frame)
                validate_bgr_frame(proc_frame)
            except (StabilizationError, ValueError):
                dropped_or_invalid += 1
                per_frame_records.append({"frame_idx": frames_read, "dropped": 1, "latency_ms": 0.0})
                continue

            if not output_dims:
                output_dims = f"{proc_frame.shape[1]}x{proc_frame.shape[0]}"

            rec: Dict[str, Any] = {"frame_idx": frames_read, "dropped": 0}
            bev = None
            bev_gray = None

            if pipeline_mode == "full":
                assert ipm is not None
                bev = ipm.transform(proc_frame)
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
                                0.6 * n + 0.4 * p
                                for n, p in zip(raw_coeffs, smooth_center_coeffs)
                            )
                        a_s, b_s, c_s = smooth_center_coeffs
                        y_pts = np.linspace(0, ipm.dst_h - 1, 20)
                        x_pts = a_s * y_pts**2 + b_s * y_pts + c_s
                        centerline_px = [
                            (int(round(x)), int(round(y))) for x, y in zip(x_pts, y_pts)
                        ]
                    else:
                        centerline_px = lane_res["centerline_points_px"]

                    pts_near_to_far = list(reversed(centerline_px))
                    centerline_veh = [
                        _pixel_to_vehicle_full(
                            col, row, ipm.dst_w, ipm.dst_h, mpp_x, mpp_y
                        )
                        for col, row in pts_near_to_far
                    ]
                    pp_res = compute_steering_command(
                        centerline_veh, speed_mps, prev_steering_error, 0.04
                    )
                    steering_error = float(pp_res["steering_error"])
                    prev_steering_error = steering_error

                rec.update(
                    {
                        "valid": int(lane_res["valid"]),
                        "confidence": float(lane_res["confidence"]),
                        "lateral_offset_m": float(lane_res["lateral_offset_m"]),
                        "heading_error_rad": float(lane_res["heading_error_rad"]),
                        "steering_error": float(steering_error),
                    }
                )

            cpu_time_s += time.process_time() - cpu0
            elapsed_ms = (time.perf_counter() - t0) * 1000.0
            latencies_ms.append(elapsed_ms)
            rec["latency_ms"] = elapsed_ms

            # Diagnostic sample writing and inter-frame MAD happen strictly outside timed block
            if (
                pipeline_mode == "full"
                and bev is not None
                and sample_dir is not None
                and sample_indices
                and frames_read in sample_indices
            ):
                cv2.imwrite(
                    str(sample_dir / f"frame_{frames_read:04d}_{tag}.jpg"),
                    proc_frame,
                )
                cv2.imwrite(
                    str(sample_dir / f"frame_{frames_read:04d}_{tag}_bev.jpg"),
                    bev,
                )

            if pipeline_mode == "stabilize_only":
                cur_gray = cv2.cvtColor(proc_frame, cv2.COLOR_BGR2GRAY)
                if prev_cam_gray is not None:
                    interframe_mads.append(_compute_interframe_mad(prev_cam_gray, cur_gray))
                prev_cam_gray = cur_gray
            elif bev_gray is not None:
                if prev_bev_gray is not None:
                    bev_interframe_mads.append(_compute_interframe_mad(prev_bev_gray, bev_gray))
                prev_bev_gray = bev_gray

            per_frame_records.append(rec)
    finally:
        cap.release()
        stabilizer.clean()

    _, py_peak_bytes = tracemalloc.get_traced_memory()
    tracemalloc.stop()
    rss_after_mb, rss_peak_mb = get_process_memory_mb()

    stats = _latency_stats(latencies_ms)
    total_time_s = stats["total_time_s"]
    cpu_util_pct = (cpu_time_s / total_time_s * 100.0) if total_time_s > 0.0 else 0.0
    mad_list = interframe_mads if pipeline_mode == "stabilize_only" else bev_interframe_mads
    return {
        "condition": f"{pipeline_mode}_{tag}",
        "enabled": enabled,
        "pipeline_mode": pipeline_mode,
        "mode": mode if enabled else "passthrough",
        "process_noise": process_noise if enabled else 0.0,
        "measurement_noise": measurement_noise if enabled else 0.0,
        "init_time_ms": init_time_ms,
        "frames_read": frames_read,
        "frames_processed": len(latencies_ms),
        "dropped_or_invalid": dropped_or_invalid,
        "input_dims": input_dims,
        "output_dims": output_dims,
        **stats,
        "cpu_time_s": cpu_time_s,
        "cpu_util_pct": cpu_util_pct,
        "rss_before_mb": rss_before_mb,
        "rss_after_mb": rss_after_mb,
        "rss_peak_mb": rss_peak_mb,
        "py_peak_kb": py_peak_bytes / 1024.0,
        "valid_lanes": valid_lanes,
        "mean_interframe_mad": float(np.mean(mad_list)) if mad_list else 0.0,
        "per_frame": per_frame_records,
    }


def _run_isolated_subprocess(args: argparse.Namespace, enabled: bool, pipeline_mode: str, sample_indices: List[int]) -> Dict[str, Any]:
    """Run one condition in a fresh subprocess so OS RSS/peak RSS is isolated."""
    cmd = [
        sys.executable,
        str(Path(__file__).resolve()),
        "--video", str(args.video),
        "--calibration", str(args.calibration),
        "--width", str(args.width),
        "--height", str(args.height),
        "--max-frames", str(args.max_frames),
        "--mode", args.mode,
        "--process-noise", str(args.process_noise),
        "--measurement-noise", str(args.measurement_noise),
        "--lane-width-m", str(args.lane_width_m),
        "--speed-mps", str(args.speed_mps),
        "--output-dir", str(args.output_dir),
        "--worker-pipeline", pipeline_mode,
        "--worker-enabled", "1" if enabled else "0",
        "--sample-frames", ",".join(str(i) for i in sample_indices),
    ]
    proc = subprocess.run(cmd, capture_output=True, text=True, check=True)
    return json.loads(proc.stdout)


def _create_side_by_side_comparisons(sample_dir: Path, sample_indices: List[int]) -> List[Path]:
    """Combine orig + kalman camera and BEV frames into labeled side-by-side JPEGs."""
    created: List[Path] = []
    for idx in sample_indices:
        orig_p = sample_dir / f"frame_{idx:04d}_orig.jpg"
        kalm_p = sample_dir / f"frame_{idx:04d}_kalman.jpg"
        orig_bev_p = sample_dir / f"frame_{idx:04d}_orig_bev.jpg"
        kalm_bev_p = sample_dir / f"frame_{idx:04d}_kalman_bev.jpg"
        if not (orig_p.exists() and kalm_p.exists()):
            continue

        orig = cv2.imread(str(orig_p))
        kalm = cv2.imread(str(kalm_p))
        if orig is None or kalm is None:
            continue

        cv2.putText(orig, f"Original #{idx}", (12, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.75, (0, 255, 0), 2)
        cv2.putText(kalm, f"Kalman Stabilized #{idx}", (12, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.75, (0, 200, 255), 2)
        cam_pair = np.hstack([orig, kalm])
        cam_out = sample_dir / f"compare_cam_{idx:04d}.jpg"
        cv2.imwrite(str(cam_out), cam_pair)
        created.append(cam_out)

        if orig_bev_p.exists() and kalm_bev_p.exists():
            ob = cv2.imread(str(orig_bev_p))
            kb = cv2.imread(str(kalm_bev_p))
            if ob is not None and kb is not None:
                cv2.putText(ob, f"Orig BEV #{idx}", (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
                cv2.putText(kb, f"Kalman BEV #{idx}", (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 200, 255), 2)
                bev_pair = np.hstack([ob, kb])
                bev_out = sample_dir / f"compare_bev_{idx:04d}.jpg"
                cv2.imwrite(str(bev_out), bev_pair)
                created.append(bev_out)
    return created


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--video",
        type=Path,
        default=REPO_ROOT / "recordings" / "drive_20261107_133924.mp4",
        help="Recorded video file for A/B benchmarking.",
    )
    parser.add_argument(
        "--calibration",
        type=Path,
        default=REPO_ROOT / "calibration" / "ipm_calibration.json",
        help="IPM calibration JSON file.",
    )
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=480)
    parser.add_argument("--max-frames", type=int, default=0, help="0 = full video")
    parser.add_argument("--mode", default="kalman")
    parser.add_argument("--process-noise", type=float, default=0.004)
    parser.add_argument("--measurement-noise", type=float, default=0.25)
    parser.add_argument("--lane-width-m", type=float, default=0.35)
    parser.add_argument("--speed-mps", type=float, default=0.3)
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=REPO_ROOT / "outputs" / "stabilization_benchmark",
    )
    # Internal worker flags for isolated RSS measurement
    parser.add_argument("--worker-pipeline", choices=("stabilize_only", "full"), default=None)
    parser.add_argument("--worker-enabled", choices=("0", "1"), default=None)
    parser.add_argument("--sample-frames", default="")
    return parser.parse_args()


def main() -> int:
    args = parse_args()

    if args.worker_pipeline is not None:
        sample_set = {int(s) for s in args.sample_frames.split(",") if s.strip()}
        sample_dir = args.output_dir / "samples" if args.worker_pipeline == "full" else None
        if sample_dir is not None:
            sample_dir.mkdir(parents=True, exist_ok=True)
        res = _run_worker(
            video_path=args.video,
            calibration_path=args.calibration,
            enabled=(args.worker_enabled == "1"),
            mode=args.mode,
            process_noise=args.process_noise,
            measurement_noise=args.measurement_noise,
            target_w=args.width,
            target_h=args.height,
            max_frames=args.max_frames,
            pipeline_mode=args.worker_pipeline,
            lane_width_m=args.lane_width_m,
            speed_mps=args.speed_mps,
            sample_dir=sample_dir,
            sample_indices=sample_set,
        )
        print(json.dumps(res))
        return 0

    if not args.video.exists():
        raise FileNotFoundError(f"Video not found: {args.video}")
    if not args.calibration.exists():
        raise FileNotFoundError(f"Calibration not found: {args.calibration}")

    cap = cv2.VideoCapture(str(args.video))
    total_video_frames = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
    cap.release()
    effective_frames = (
        min(total_video_frames, args.max_frames)
        if args.max_frames > 0 and total_video_frames > 0
        else total_video_frames
    )
    if effective_frames >= 3:
        sample_indices = sorted({1, effective_frames // 2, max(1, effective_frames - 10)})
    else:
        sample_indices = [1]

    args.output_dir.mkdir(parents=True, exist_ok=True)
    sample_dir = args.output_dir / "samples"
    sample_dir.mkdir(parents=True, exist_ok=True)

    # Run all 4 isolated benchmark passes (A/B standalone + A/B full pipeline)
    stab_orig = _run_isolated_subprocess(args, enabled=False, pipeline_mode="stabilize_only", sample_indices=[])
    stab_kalm = _run_isolated_subprocess(args, enabled=True, pipeline_mode="stabilize_only", sample_indices=[])
    full_orig = _run_isolated_subprocess(args, enabled=False, pipeline_mode="full", sample_indices=sample_indices)
    full_kalm = _run_isolated_subprocess(args, enabled=True, pipeline_mode="full", sample_indices=sample_indices)

    _create_side_by_side_comparisons(sample_dir, sample_indices)

    # Write summary CSV
    summary_rows = [stab_orig, stab_kalm, full_orig, full_kalm]
    summary_fields = [
        "condition",
        "enabled",
        "pipeline_mode",
        "mode",
        "process_noise",
        "measurement_noise",
        "init_time_ms",
        "frames_read",
        "frames_processed",
        "dropped_or_invalid",
        "input_dims",
        "output_dims",
        "total_time_s",
        "avg_fps",
        "mean_ms",
        "p50_ms",
        "p95_ms",
        "max_ms",
        "cpu_time_s",
        "cpu_util_pct",
        "rss_before_mb",
        "rss_after_mb",
        "rss_peak_mb",
        "py_peak_kb",
        "valid_lanes",
        "mean_interframe_mad",
    ]
    summary_csv = args.output_dir / "benchmark_summary.csv"
    with open(summary_csv, "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=summary_fields)
        writer.writeheader()
        for row in summary_rows:
            writer.writerow({k: row.get(k) for k in summary_fields})

    # Write per-frame CSV keyed strictly by frame_idx to avoid index desync on drops
    per_frame_csv = args.output_dir / "benchmark_per_frame.csv"
    so_by_idx = {r["frame_idx"]: r for r in stab_orig["per_frame"]}
    sk_by_idx = {r["frame_idx"]: r for r in stab_kalm["per_frame"]}
    fo_by_idx = {r["frame_idx"]: r for r in full_orig["per_frame"]}
    fk_by_idx = {r["frame_idx"]: r for r in full_kalm["per_frame"]}
    all_indices = sorted(set(so_by_idx) | set(sk_by_idx) | set(fo_by_idx) | set(fk_by_idx))
    offset_diffs_m: List[float] = []
    heading_diffs_deg: List[float] = []
    steer_diffs: List[float] = []

    with open(per_frame_csv, "w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow([
            "frame_idx",
            "stab_orig_ms",
            "stab_kalman_ms",
            "full_orig_ms",
            "full_kalman_ms",
            "orig_valid",
            "kalman_valid",
            "orig_conf",
            "kalman_conf",
            "orig_offset_m",
            "kalman_offset_m",
            "orig_heading_rad",
            "kalman_heading_rad",
            "orig_steer",
            "kalman_steer",
        ])
        for f_idx in all_indices:
            so = so_by_idx.get(f_idx, {})
            sk = sk_by_idx.get(f_idx, {})
            fo = fo_by_idx.get(f_idx, {})
            fk = fk_by_idx.get(f_idx, {})
            o_valid = int(fo.get("valid", 0)) if not fo.get("dropped", 1) else 0
            k_valid = int(fk.get("valid", 0)) if not fk.get("dropped", 1) else 0
            writer.writerow([
                f_idx,
                f"{so.get('latency_ms', 0.0):.4f}",
                f"{sk.get('latency_ms', 0.0):.4f}",
                f"{fo.get('latency_ms', 0.0):.4f}",
                f"{fk.get('latency_ms', 0.0):.4f}",
                o_valid,
                k_valid,
                f"{fo.get('confidence', 0.0):.4f}",
                f"{fk.get('confidence', 0.0):.4f}",
                f"{fo.get('lateral_offset_m', 0.0):.5f}",
                f"{fk.get('lateral_offset_m', 0.0):.5f}",
                f"{fo.get('heading_error_rad', 0.0):.5f}",
                f"{fk.get('heading_error_rad', 0.0):.5f}",
                f"{fo.get('steering_error', 0.0):.5f}",
                f"{fk.get('steering_error', 0.0):.5f}",
            ])
            if o_valid and k_valid:
                offset_diffs_m.append(abs(fk["lateral_offset_m"] - fo["lateral_offset_m"]))
                heading_diffs_deg.append(
                    abs(math.degrees(fk["heading_error_rad"] - fo["heading_error_rad"]))
                )
                steer_diffs.append(abs(fk["steering_error"] - fo["steering_error"]))

    # Print and save structured summary
    summary_lines = [
        "=" * 72,
        "VIDGEAR KALMAN STABILIZATION A/B BENCHMARK SUMMARY",
        "=" * 72,
        f"Platform          : {platform.system()} {platform.release()} ({platform.machine()})",
        f"Python            : {sys.version.split()[0]} | OpenCV: {cv2.__version__} | NumPy: {np.__version__}",
        f"Video             : {args.video} ({full_orig['frames_processed']} frames, {full_orig['input_dims']})",
        f"Kalman Config     : Q={args.process_noise}, R={args.measurement_noise}",
        "-" * 72,
    ]
    for row in summary_rows:
        rss_peak = f"{row['rss_peak_mb']:.1f} MB" if row["rss_peak_mb"] is not None else "N/A"
        summary_lines.append(
            f"{row['condition']:<24} | init={row['init_time_ms']:6.2f} ms | "
            f"FPS={row['avg_fps']:7.1f} | mean={row['mean_ms']:6.2f} ms | "
            f"p50={row['p50_ms']:6.2f} ms | p95={row['p95_ms']:6.2f} ms | "
            f"max={row['max_ms']:6.2f} ms | CPU={row['cpu_util_pct']:5.1f}% | "
            f"peak_RSS={rss_peak} | dropped={row['dropped_or_invalid']}"
        )
    summary_lines.extend([
        "-" * 72,
        f"Cam MAD (stab)    : Original={stab_orig['mean_interframe_mad']:.3f} | "
        f"Kalman={stab_kalm['mean_interframe_mad']:.3f}",
        f"BEV MAD (full)    : Original={full_orig['mean_interframe_mad']:.3f} | "
        f"Kalman={full_kalm['mean_interframe_mad']:.3f}",
        f"BEV Valid Lanes   : Original={full_orig['valid_lanes']}/{full_orig['frames_processed']} | "
        f"Kalman={full_kalm['valid_lanes']}/{full_kalm['frames_processed']}",
    ])
    if offset_diffs_m:
        summary_lines.extend([
            f"BEV Offset Delta  : mean={np.mean(offset_diffs_m)*100:.2f} cm | "
            f"max={np.max(offset_diffs_m)*100:.2f} cm",
            f"BEV Heading Delta : mean={np.mean(heading_diffs_deg):.2f} deg | "
            f"max={np.max(heading_diffs_deg):.2f} deg",
            f"Pure Pursuit Delta: mean={np.mean(steer_diffs):.4f} | "
            f"max={np.max(steer_diffs):.4f}",
        ])
    summary_txt = args.output_dir / "benchmark_summary.txt"
    summary_lines.extend([
        f"Summary CSV       : {summary_csv}",
        f"Per-frame CSV     : {per_frame_csv}",
        f"Summary TXT       : {summary_txt}",
        f"Sample frames dir : {sample_dir}",
        "=" * 72,
    ])
    summary_text = "\n".join(summary_lines)
    summary_txt.write_text(summary_text + "\n", encoding="utf-8")
    print(summary_text)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
