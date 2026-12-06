#!/usr/bin/env python3
"""
record_camera_imu.py - Synchronized Camera & IMU Recorder + Offline Timing/FFT Analyzer.

Operates completely locally without internet or cloud services.
Never enables motors or sends actuation commands to the Pico 2 W.

Modes:
  1. Live recording (Raspberry Pi 5 + ROS 2 Jazzy + Logitech C615 + bridge.py):
       python3 perception/record_camera_imu.py --duration 15 --output-dir recordings/imu_session_01
  2. Offline timing, synchronization, and vibration-spectrum analysis (no ROS/hardware):
       python3 perception/record_camera_imu.py --analyze recordings/imu_session_01
"""

from __future__ import annotations

import argparse
import csv
import glob
import json
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import cv2
import numpy as np

SCRIPT_DIR = Path(__file__).resolve().parent
REPO_ROOT = SCRIPT_DIR.parent


def auto_detect_camera_index(preferred_index: int = 0) -> int:
    """Find the Linux V4L2 device index for a connected USB webcam (Logitech C615)."""
    pref_file = Path(f"/sys/class/video4linux/video{preferred_index}/name")
    if pref_file.exists():
        name = pref_file.read_text(encoding="utf-8").strip().lower()
        if any(k in name for k in ("c615", "webcam", "logitech")):
            return preferred_index
    for vdir in sorted(glob.glob("/sys/class/video4linux/video*")):
        name_file = Path(vdir) / "name"
        if name_file.exists():
            name = name_file.read_text(encoding="utf-8").strip().lower()
            if any(k in name for k in ("c615", "webcam", "logitech")):
                try:
                    return int(Path(vdir).name.replace("video", ""))
                except ValueError:
                    pass
    return preferred_index


def _top_fft_peaks(
    timestamps_s: np.ndarray,
    signal_vals: np.ndarray,
    fs_hz: float,
    top_k: int = 3,
) -> List[Dict[str, float]]:
    """Compute detrended Hann-windowed FFT peaks up to Nyquist on a uniformly resampled grid."""
    if len(timestamps_s) < 16 or fs_hz <= 0.0:
        return []
    t0 = timestamps_s[0]
    t_end = timestamps_s[-1]
    if t_end <= t0:
        return []
    n_grid = len(timestamps_s)
    t_uniform = np.linspace(t0, t_end, n_grid)
    interp = np.interp(t_uniform, timestamps_s, signal_vals)
    detrended = interp - np.mean(interp)
    window = np.hanning(n_grid)
    spec = np.abs(np.fft.rfft(detrended * window))
    freqs = np.fft.rfftfreq(n_grid, d=1.0 / fs_hz)
    # Exclude DC bin (index 0)
    if len(spec) <= 1:
        return []
    mag = spec[1:]
    f_nz = freqs[1:]
    order = np.argsort(mag)[::-1][:top_k]
    return [
        {"freq_hz": float(f_nz[idx]), "amplitude": float(mag[idx])}
        for idx in order
    ]


def analyze_session(session_dir: Path) -> Dict[str, Any]:
    """Analyze recorded IMU & camera CSV logs for sampling rate, skew, bias, and spectrum."""
    imu_csv = session_dir / "imu_samples.csv"
    cam_csv = session_dir / "camera_frames.csv"
    if not imu_csv.exists():
        raise FileNotFoundError(f"Missing IMU CSV: {imu_csv}")
    if not cam_csv.exists():
        raise FileNotFoundError(f"Missing camera CSV: {cam_csv}")

    imu_rows: List[Dict[str, Any]] = []
    with open(imu_csv, "r", encoding="utf-8") as f:
        for row in csv.DictReader(f):
            imu_rows.append(row)

    cam_rows: List[Dict[str, Any]] = []
    with open(cam_csv, "r", encoding="utf-8") as f:
        for row in csv.DictReader(f):
            cam_rows.append(row)

    if len(imu_rows) < 2:
        raise ValueError(f"Insufficient IMU samples in {imu_csv} ({len(imu_rows)} rows).")
    if len(cam_rows) < 2:
        raise ValueError(f"Insufficient camera frames in {cam_csv} ({len(cam_rows)} rows).")

    hdr_s = np.array([int(r["header_stamp_ns"]) * 1e-9 for r in imu_rows], dtype=np.float64)
    rcpt_s = np.array([int(r["receipt_monotonic_ns"]) * 1e-9 for r in imu_rows], dtype=np.float64)
    rcpt_wall_s = np.array([int(r["receipt_wall_ns"]) * 1e-9 for r in imu_rows], dtype=np.float64)

    gx = np.array([float(r["gx"]) for r in imu_rows], dtype=np.float64)
    gy = np.array([float(r["gy"]) for r in imu_rows], dtype=np.float64)
    gz = np.array([float(r["gz"]) for r in imu_rows], dtype=np.float64)
    ax = np.array([float(r["ax"]) for r in imu_rows], dtype=np.float64)
    ay = np.array([float(r["ay"]) for r in imu_rows], dtype=np.float64)
    az = np.array([float(r["az"]) for r in imu_rows], dtype=np.float64)

    dt_hdr_ms = np.diff(hdr_s) * 1000.0
    dt_rcpt_ms = np.diff(rcpt_s) * 1000.0
    out_of_order_imu = int(np.sum(dt_hdr_ms <= 0.0))

    positive_dt = dt_hdr_ms[dt_hdr_ms > 0.0]
    median_dt_ms = float(np.median(positive_dt)) if len(positive_dt) else 0.0
    mean_dt_ms = float(np.mean(positive_dt)) if len(positive_dt) else 0.0
    imu_duration_s = float(rcpt_s[-1] - rcpt_s[0])
    imu_rate_hz = (len(imu_rows) - 1) / imu_duration_s if imu_duration_s > 0.0 else 0.0
    nyquist_hz = imu_rate_hz / 2.0
    gap_threshold_ms = 1.5 * median_dt_ms if median_dt_ms > 0.0 else float("inf")
    imu_gaps = int(np.sum(dt_hdr_ms > gap_threshold_ms))

    # Camera timing & camera-to-IMU nearest-sample skew
    cam_wall_s = np.array([int(r["capture_wall_ns"]) * 1e-9 for r in cam_rows], dtype=np.float64)
    cam_mono_s = np.array([int(r["capture_monotonic_ns"]) * 1e-9 for r in cam_rows], dtype=np.float64)
    cam_dur_s = float(cam_mono_s[-1] - cam_mono_s[0])
    cam_fps = (len(cam_rows) - 1) / cam_dur_s if cam_dur_s > 0.0 else 0.0

    # Compare camera wall timestamps against IMU ROS header_stamp_ns (or receipt_wall_ns)
    use_hdr_wall = bool(np.all(hdr_s > 1e8))
    imu_ref_wall = hdr_s if use_hdr_wall else rcpt_wall_s
    imu_sorted = np.sort(imu_ref_wall)
    idx_right = np.searchsorted(imu_sorted, cam_wall_s)
    nearest_err_ms = []
    for i, tc in enumerate(cam_wall_s):
        candidates = []
        r = int(idx_right[i])
        if r < len(imu_sorted):
            candidates.append(abs(imu_sorted[r] - tc))
        if r > 0:
            candidates.append(abs(tc - imu_sorted[r - 1]))
        if candidates:
            nearest_err_ms.append(min(candidates) * 1000.0)
    skew_arr = np.asarray(nearest_err_ms, dtype=np.float64)

    # Header-to-receipt offset
    hdr_rcpt_ms = (rcpt_wall_s - hdr_s) * 1000.0 if use_hdr_wall else np.array([0.0])

    # Gravity norm and stationary bias summary
    accel_norm = np.sqrt(ax**2 + ay**2 + az**2)
    frame_ids = sorted({r.get("frame_id", "") for r in imu_rows})

    fft_peaks = {
        "gx": _top_fft_peaks(rcpt_s, gx, imu_rate_hz),
        "gy": _top_fft_peaks(rcpt_s, gy, imu_rate_hz),
        "gz": _top_fft_peaks(rcpt_s, gz, imu_rate_hz),
        "ax": _top_fft_peaks(rcpt_s, ax, imu_rate_hz),
        "ay": _top_fft_peaks(rcpt_s, ay, imu_rate_hz),
        "az": _top_fft_peaks(rcpt_s, az, imu_rate_hz),
    }

    summary: Dict[str, Any] = {
        "session_dir": str(session_dir),
        "imu_samples": len(imu_rows),
        "camera_frames": len(cam_rows),
        "imu_frame_ids": frame_ids,
        "imu_duration_s": round(imu_duration_s, 4),
        "imu_rate_hz": round(imu_rate_hz, 3),
        "nyquist_hz": round(nyquist_hz, 3),
        "imu_dt_header_ms": {
            "min": float(np.min(dt_hdr_ms)),
            "mean": mean_dt_ms,
            "p50": float(np.percentile(dt_hdr_ms, 50.0)),
            "p95": float(np.percentile(dt_hdr_ms, 95.0)),
            "max": float(np.max(dt_hdr_ms)),
        },
        "imu_dt_receipt_ms": {
            "min": float(np.min(dt_rcpt_ms)),
            "mean": float(np.mean(dt_rcpt_ms)),
            "p95": float(np.percentile(dt_rcpt_ms, 95.0)),
            "max": float(np.max(dt_rcpt_ms)),
        },
        "imu_gaps_gt_1p5x_dt": imu_gaps,
        "imu_out_of_order": out_of_order_imu,
        "header_to_receipt_ms": {
            "mean": float(np.mean(hdr_rcpt_ms)),
            "p95": float(np.percentile(hdr_rcpt_ms, 95.0)),
            "max": float(np.max(hdr_rcpt_ms)),
        },
        "camera_fps": round(cam_fps, 3),
        "camera_to_imu_nearest_skew_ms": {
            "mean": float(np.mean(skew_arr)) if len(skew_arr) else 0.0,
            "p50": float(np.percentile(skew_arr, 50.0)) if len(skew_arr) else 0.0,
            "p95": float(np.percentile(skew_arr, 95.0)) if len(skew_arr) else 0.0,
            "max": float(np.max(skew_arr)) if len(skew_arr) else 0.0,
        },
        "gyro_stats_rad_s": {
            "mean": [float(np.mean(gx)), float(np.mean(gy)), float(np.mean(gz))],
            "std": [float(np.std(gx)), float(np.std(gy)), float(np.std(gz))],
        },
        "accel_stats_m_s2": {
            "mean": [float(np.mean(ax)), float(np.mean(ay)), float(np.mean(az))],
            "std": [float(np.std(ax)), float(np.std(ay)), float(np.std(az))],
            "mean_norm": float(np.mean(accel_norm)),
        },
        "fft_top_peaks": fft_peaks,
    }

    (session_dir / "analysis_summary.json").write_text(
        json.dumps(summary, indent=2) + "\n", encoding="utf-8"
    )
    lines = [
        "=" * 72,
        "CAMERA + IMU SYNCHRONIZATION & SPECTRUM ANALYSIS",
        "=" * 72,
        f"Session           : {session_dir}",
        f"IMU samples       : {summary['imu_samples']} ({summary['imu_rate_hz']:.2f} Hz, Nyquist={summary['nyquist_hz']:.2f} Hz)",
        f"IMU gaps (>1.5dt) : {summary['imu_gaps_gt_1p5x_dt']} | out-of-order={summary['imu_out_of_order']}",
        f"IMU dt_hdr (ms)   : mean={mean_dt_ms:.2f}, p95={summary['imu_dt_header_ms']['p95']:.2f}, max={summary['imu_dt_header_ms']['max']:.2f}",
        f"Camera frames     : {summary['camera_frames']} ({summary['camera_fps']:.2f} FPS)",
        f"Cam-IMU skew (ms) : mean={summary['camera_to_imu_nearest_skew_ms']['mean']:.2f}, p95={summary['camera_to_imu_nearest_skew_ms']['p95']:.2f}, max={summary['camera_to_imu_nearest_skew_ms']['max']:.2f}",
        f"Gyro mean (rad/s) : {[round(v, 5) for v in summary['gyro_stats_rad_s']['mean']]}",
        f"Gyro std  (rad/s) : {[round(v, 5) for v in summary['gyro_stats_rad_s']['std']]}",
        f"Accel mean (m/s2) : {[round(v, 3) for v in summary['accel_stats_m_s2']['mean']]} (|a|={summary['accel_stats_m_s2']['mean_norm']:.3f})",
        "Top Gyro FFT Peaks:",
    ]
    for axis in ("gx", "gy", "gz"):
        peaks_str = ", ".join(
            f"{p['freq_hz']:.2f}Hz(amp={p['amplitude']:.3f})" for p in fft_peaks[axis]
        )
        lines.append(f"  {axis}: {peaks_str or 'N/A'}")
    lines.append("=" * 72)
    report_txt = "\n".join(lines)
    (session_dir / "analysis_summary.txt").write_text(report_txt + "\n", encoding="utf-8")
    print(report_txt)
    return summary


def record_live_session(args: argparse.Namespace) -> int:
    """Capture Logitech C615 V4L2 frames and /imu/data_raw ROS 2 messages locally."""
    try:
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node
        from sensor_msgs.msg import Imu
        from std_msgs.msg import String
    except ImportError as exc:
        raise RuntimeError(
            "Live recording requires ROS 2 Jazzy (rclpy, sensor_msgs). "
            "Source /opt/ros/jazzy/setup.bash first or use --analyze for offline data."
        ) from exc

    out_dir = Path(args.output_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    imu_csv_file = open(out_dir / "imu_samples.csv", "w", newline="", encoding="utf-8")
    cam_csv_file = open(out_dir / "camera_frames.csv", "w", newline="", encoding="utf-8")
    imu_writer = csv.writer(imu_csv_file)
    cam_writer = csv.writer(cam_csv_file)

    imu_writer.writerow([
        "sample_idx",
        "header_stamp_ns",
        "receipt_wall_ns",
        "receipt_monotonic_ns",
        "header_to_receipt_ms",
        "frame_id",
        "gx",
        "gy",
        "gz",
        "ax",
        "ay",
        "az",
    ])
    cam_writer.writerow([
        "frame_idx",
        "capture_wall_ns",
        "capture_monotonic_ns",
        "ros_stamp_ns",
        "read_duration_ms",
        "width",
        "height",
    ])

    if args.lock_exposure:
        dev = f"/dev/video{args.camera}"
        try:
            subprocess.run(
                ["v4l2-ctl", "-d", dev, "-c", "exposure_auto=1,white_balance_automatic=0"],
                capture_output=True,
                text=True,
                check=False,
            )
        except FileNotFoundError:
            pass

    cam_idx = auto_detect_camera_index(args.camera)
    cap = cv2.VideoCapture(cam_idx, cv2.CAP_V4L2)
    if not cap.isOpened():
        imu_csv_file.close()
        cam_csv_file.close()
        raise RuntimeError(f"Failed to open V4L2 camera index {cam_idx}")

    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)
    cap.set(cv2.CAP_PROP_FPS, 30.0)
    cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 1)

    actual_w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)) or args.width
    actual_h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT)) or args.height

    video_writer = None
    if not args.no_video:
        video_writer = cv2.VideoWriter(
            str(out_dir / "video.mp4"),
            cv2.VideoWriter_fourcc(*"mp4v"),
            args.fps,
            (actual_w, actual_h),
        )
        if not video_writer.isOpened():
            cap.release()
            imu_csv_file.close()
            cam_csv_file.close()
            raise RuntimeError(f"Failed to open VideoWriter in {out_dir}")

    meta = {
        "camera_index": cam_idx,
        "requested_resolution": [args.width, args.height],
        "actual_resolution": [actual_w, actual_h],
        "imu_topic": args.imu_topic,
        "note": "Bridge assigns Imu.header.stamp upon USB serial receipt; Pico does not send hardware IMU timestamps.",
    }
    (out_dir / "session_meta.json").write_text(json.dumps(meta, indent=2) + "\n", encoding="utf-8")

    rclpy.init()
    stop_event = threading.Event()
    imu_lock = threading.Lock()
    state = {"imu_count": 0, "telem_last": ""}

    class RecorderNode(Node):
        def __init__(self) -> None:
            super().__init__("camera_imu_recorder")
            self.create_subscription(Imu, args.imu_topic, self._imu_cb, 50)
            self.create_subscription(String, "/pico/telemetry", self._telem_cb, 10)

        def _imu_cb(self, msg: Imu) -> None:
            rcpt_wall_ns = time.time_ns()
            rcpt_mono_ns = time.monotonic_ns()
            hdr_ns = int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)
            hdr_to_rcpt_ms = (rcpt_wall_ns - hdr_ns) * 1e-6 if hdr_ns > 0 else 0.0
            with imu_lock:
                state["imu_count"] += 1
                idx = state["imu_count"]
                imu_writer.writerow([
                    idx,
                    hdr_ns,
                    rcpt_wall_ns,
                    rcpt_mono_ns,
                    f"{hdr_to_rcpt_ms:.3f}",
                    msg.header.frame_id,
                    f"{msg.angular_velocity.x:.6f}",
                    f"{msg.angular_velocity.y:.6f}",
                    f"{msg.angular_velocity.z:.6f}",
                    f"{msg.linear_acceleration.x:.6f}",
                    f"{msg.linear_acceleration.y:.6f}",
                    f"{msg.linear_acceleration.z:.6f}",
                ])

        def _telem_cb(self, msg: String) -> None:
            state["telem_last"] = msg.data

    node = RecorderNode()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(
        target=lambda: _spin_until_stop(executor, stop_event, rclpy),
        daemon=True,
    )
    spin_thread.start()

    def _on_sig(signum, frame):
        stop_event.set()

    signal.signal(signal.SIGINT, _on_sig)
    signal.signal(signal.SIGTERM, _on_sig)

    frame_count = 0
    t_start = time.monotonic()
    try:
        while not stop_event.is_set():
            if args.duration > 0 and (time.monotonic() - t_start) >= args.duration:
                break
            t_r0 = time.perf_counter()
            ok, frame = cap.read()
            read_ms = (time.perf_counter() - t_r0) * 1000.0
            cap_wall_ns = time.time_ns()
            cap_mono_ns = time.monotonic_ns()
            ros_ns = int(node.get_clock().now().nanoseconds)
            if not ok or frame is None:
                continue
            frame_count += 1
            if (frame.shape[1], frame.shape[0]) != (actual_w, actual_h):
                frame = cv2.resize(frame, (actual_w, actual_h))
            if video_writer is not None:
                video_writer.write(frame)
            cam_writer.writerow([
                frame_count,
                cap_wall_ns,
                cap_mono_ns,
                ros_ns,
                f"{read_ms:.3f}",
                frame.shape[1],
                frame.shape[0],
            ])
    finally:
        stop_event.set()
        spin_thread.join(timeout=2.0)
        cap.release()
        if video_writer is not None:
            video_writer.release()
        imu_csv_file.flush()
        cam_csv_file.flush()
        imu_csv_file.close()
        cam_csv_file.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    if state["imu_count"] >= 2 and frame_count >= 2:
        analyze_session(out_dir)
    else:
        print(
            f"[record_camera_imu] Saved {frame_count} camera frames and "
            f"{state['imu_count']} IMU samples to {out_dir} (insufficient for full analysis)."
        )
    return 0


def _spin_until_stop(executor, stop_event: threading.Event, rclpy_mod) -> None:
    while not stop_event.is_set() and rclpy_mod.ok():
        executor.spin_once(timeout_sec=0.02)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--camera", type=int, default=0, help="V4L2 camera index")
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=480)
    parser.add_argument("--fps", type=float, default=25.0)
    parser.add_argument("--duration", type=float, default=15.0, help="Recording seconds (0=Ctrl+C)")
    parser.add_argument("--imu-topic", default="/imu/data_raw")
    parser.add_argument("--lock-exposure", action="store_true")
    parser.add_argument("--no-video", action="store_true", help="Log frame timestamps without encoding MP4")
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=REPO_ROOT / "recordings" / "imu_session",
    )
    parser.add_argument(
        "--analyze",
        type=Path,
        default=None,
        help="Offline mode: analyze an existing recorded session directory",
    )
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    if args.analyze is not None:
        analyze_session(args.analyze)
        return 0
    return record_live_session(args)


if __name__ == "__main__":
    raise SystemExit(main())

