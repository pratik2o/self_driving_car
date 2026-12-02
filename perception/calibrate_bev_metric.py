#!/usr/bin/env python3
"""Metric BEV calibration: compute a homography with known physical scale.

The user places 4 tape marks on a flat floor forming a rectangle of known
real-world dimensions, identifies their pixel coordinates in the camera
image, and this script produces a calibration JSON that maps camera pixels
to a bird's-eye-view (BEV) canvas whose pixel distances correspond to
metres.

Usage example
─────────────
  python calibrate_bev_metric.py \
      --points "180,120;460,120;460,340;180,340" \
      --real-width 0.4 --real-height 0.6 \
      --source 0 --lock-exposure
"""

import argparse
import datetime
import json
import shutil
import subprocess
import sys
import time
from pathlib import Path

import cv2
import numpy as np

# ── defaults ────────────────────────────────────────────────────────────
DEFAULT_CALIBRATION = Path(__file__).resolve().parent.parent / "calibration" / "ipm_calibration.json"
SOURCE_WIDTH = 640
SOURCE_HEIGHT = 480
TARGET_SHORT_SIDE = 300  # canvas ~300×400 (or aspect-corrected)


# ── helpers ─────────────────────────────────────────────────────────────

def parse_points(value: str) -> np.ndarray:
    """Parse ``"x1,y1;x2,y2;x3,y3;x4,y4"`` → (4, 2) float32 array.

    Point order: top-left, top-right, bottom-right, bottom-left.
    """
    try:
        pts = [
            [float(c) for c in pair.split(",")]
            for pair in value.split(";")
        ]
    except ValueError as exc:
        raise argparse.ArgumentTypeError("Coordinates must be numeric") from exc

    if len(pts) != 4 or any(len(p) != 2 for p in pts):
        raise argparse.ArgumentTypeError(
            "Exactly four x,y pairs required (TL;TR;BR;BL)"
        )

    pts = np.asarray(pts, dtype=np.float32)
    if not np.isfinite(pts).all():
        raise argparse.ArgumentTypeError("Coordinates must be finite")
    return pts


def compute_canvas_size(
    real_width: float,
    real_height: float,
    target_short: int = TARGET_SHORT_SIDE,
) -> tuple[int, int]:
    """Return (canvas_w, canvas_h) with uniform scale and ~target_short on
    the shorter side.  Ensures sx ≈ sy (within 10 %).
    """
    aspect = real_width / real_height  # w / h

    if aspect >= 1.0:
        # width is the long side
        canvas_h = target_short
        canvas_w = int(round(target_short * aspect))
    else:
        canvas_w = target_short
        canvas_h = int(round(target_short / aspect))

    # Guarantee at least 2 px per side
    canvas_w = max(canvas_w, 2)
    canvas_h = max(canvas_h, 2)
    return canvas_w, canvas_h


def compute_homography(
    src_pts: np.ndarray,
    canvas_w: int,
    canvas_h: int,
) -> np.ndarray:
    """Return 3×3 homography mapping *src_pts* (TL TR BR BL) to canvas
    corners.
    """
    dst_pts = np.array(
        [
            [0, 0],
            [canvas_w - 1, 0],
            [canvas_w - 1, canvas_h - 1],
            [0, canvas_h - 1],
        ],
        dtype=np.float32,
    )
    H = cv2.getPerspectiveTransform(src_pts, dst_pts)

    if not np.isfinite(H).all():
        raise ValueError("Generated homography contains non-finite values")
    if abs(np.linalg.det(H)) < 1e-12:
        raise ValueError("Generated homography is singular")
    return H


def compute_scale(
    real_width: float,
    real_height: float,
    canvas_w: int,
    canvas_h: int,
) -> tuple[float, float]:
    """Return (sx, sy) in metres-per-pixel.  Raises if anisotropy > 10 %."""
    sx = real_width / canvas_w
    sy = real_height / canvas_h
    anisotropy = abs(sx - sy) / max(sx, sy)
    if anisotropy > 0.10:
        raise ValueError(
            f"Anisotropic scale: sx={sx:.6f}, sy={sy:.6f} "
            f"({anisotropy*100:.1f}% difference > 10% threshold). "
            "Check your points and real-world dimensions."
        )
    return sx, sy


def backup_calibration(cal_path: Path) -> Path | None:
    """Back up *cal_path* if it exists.  Return the backup path or None."""
    if not cal_path.exists():
        return None

    simple_backup = cal_path.with_name("ipm_calibration.backup.json")
    if not simple_backup.exists():
        shutil.copy2(cal_path, simple_backup)
        return simple_backup

    # Simple backup already exists – use a timestamp suffix
    ts = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    ts_backup = cal_path.with_name(f"ipm_calibration.backup_{ts}.json")
    shutil.copy2(cal_path, ts_backup)
    return ts_backup


def save_calibration(
    cal_path: Path,
    src_pts: np.ndarray,
    canvas_w: int,
    canvas_h: int,
    H: np.ndarray,
    sx: float,
    sy: float,
) -> None:
    """Write a calibration JSON matching the existing schema."""
    config = {
        "source_image_width": SOURCE_WIDTH,
        "source_image_height": SOURCE_HEIGHT,
        "source_points_px": src_pts.tolist(),
        "destination_width_px": canvas_w,
        "destination_height_px": canvas_h,
        "homography": H.tolist(),
        "point_order": [
            "top_left",
            "top_right",
            "bottom_right",
            "bottom_left",
        ],
        "physical_scale": {
            "meters_per_pixel_x": sx,
            "meters_per_pixel_y": sy,
        },
        "status": "metric-calibrated",
    }

    cal_path.parent.mkdir(parents=True, exist_ok=True)
    with cal_path.open("w", encoding="utf-8") as f:
        json.dump(config, f, indent=4)
        f.write("\n")


def lock_exposure(device_index: int) -> None:
    """Set manual exposure and manual white-balance via v4l2-ctl."""
    dev = f"/dev/video{device_index}"
    cmd = [
        "v4l2-ctl", "-d", dev,
        "-c", "exposure_auto=1,white_balance_automatic=0",
    ]
    print(f"Locking camera exposure/WB: {' '.join(cmd)}")
    try:
        result = subprocess.run(cmd, capture_output=True, text=True, check=False)
        if result.returncode == 0:
            print(f"  ✓ exposure_auto=1 (manual), white_balance_automatic=0 set on {dev}")
        else:
            print(f"  ⚠ v4l2-ctl returned {result.returncode}: {result.stderr.strip()}")
    except FileNotFoundError:
        print("  ⚠ v4l2-ctl not found – install v4l-utils to lock exposure")


# ── validation ──────────────────────────────────────────────────────────

def validate_warp(
    source,
    H: np.ndarray,
    canvas_w: int,
    canvas_h: int,
    src_pts: np.ndarray,
    real_width: float,
    real_height: float,
) -> bool:
    """Warp one frame, measure pixel distances of the 4 warped corners,
    compare with expected real-world distances.

    Returns True if error ≤ 5 %.
    """
    # Acquire a frame
    if isinstance(source, int):
        cap = cv2.VideoCapture(source, cv2.CAP_V4L2)
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, SOURCE_WIDTH)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, SOURCE_HEIGHT)
    else:
        cap = cv2.VideoCapture(str(source))

    if not cap.isOpened():
        print(f"ERROR: cannot open source {source}")
        return False

    # For cameras, do a quick FPS measurement over a few frames
    is_camera = isinstance(source, int)
    frames_for_fps = 30 if is_camera else 1
    t0 = time.perf_counter()

    frame = None
    for _ in range(frames_for_fps):
        ok, frame = cap.read()
        if not ok:
            break

    elapsed = time.perf_counter() - t0
    cap.release()

    if frame is None:
        print("ERROR: could not read any frames")
        return False

    if is_camera and frames_for_fps > 1:
        fps = frames_for_fps / elapsed
        print(f"Camera capture FPS: {fps:.1f}")

    # Warp
    bev = cv2.warpPerspective(frame, H, (canvas_w, canvas_h))

    # Project the 4 source points through the homography
    ones = np.ones((4, 1), dtype=np.float64)
    pts_h = np.hstack([src_pts.astype(np.float64), ones])  # (4, 3)
    warped = (H @ pts_h.T).T  # (4, 3)
    warped = warped[:, :2] / warped[:, 2:3]  # dehomogenise

    # Draw the projected points on the BEV for visual inspection
    for i, (x, y) in enumerate(warped):
        cv2.circle(bev, (int(round(x)), int(round(y))), 5, (0, 0, 255), -1)
        cv2.putText(
            bev,
            ["TL", "TR", "BR", "BL"][i],
            (int(round(x)) + 8, int(round(y)) - 8),
            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 1,
        )

    # Save the annotated BEV
    out_path = Path("calibration") / "bev_validation.jpg"
    out_path.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(out_path), bev)
    print(f"Annotated BEV saved to {out_path}")

    # Measure pixel distances and compare to expected
    # Expected canvas distances (px)
    expected_w_px = canvas_w - 1  # TL→TR or BL→BR
    expected_h_px = canvas_h - 1  # TL→BL or TR→BR

    # Measured
    tl, tr, br, bl = warped
    top_w = np.linalg.norm(tr - tl)
    bot_w = np.linalg.norm(br - bl)
    left_h = np.linalg.norm(bl - tl)
    right_h = np.linalg.norm(br - tr)

    print("\nValidation distances (px):")
    print(f"  Top width:    {top_w:.1f}  (expected {expected_w_px})")
    print(f"  Bottom width: {bot_w:.1f}  (expected {expected_w_px})")
    print(f"  Left height:  {left_h:.1f}  (expected {expected_h_px})")
    print(f"  Right height: {right_h:.1f}  (expected {expected_h_px})")

    # Error as percentage
    errors = [
        abs(top_w - expected_w_px) / expected_w_px,
        abs(bot_w - expected_w_px) / expected_w_px,
        abs(left_h - expected_h_px) / expected_h_px,
        abs(right_h - expected_h_px) / expected_h_px,
    ]
    max_err = max(errors) * 100
    mean_err = sum(errors) / len(errors) * 100

    print(f"\n  Max error:  {max_err:.2f}%")
    print(f"  Mean error: {mean_err:.2f}%")

    if max_err > 5.0:
        print("FAIL: error exceeds 5% threshold")
        return False
    print("PASS: all errors within 5%")
    return True


# ── CLI ─────────────────────────────────────────────────────────────────

def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )

    parser.add_argument(
        "--points", required=True,
        help=(
            "Four pixel coordinates from the camera image, semicolon-separated "
            "in TL;TR;BR;BL order.  Example: '180,120;460,120;460,340;180,340'"
        ),
    )
    parser.add_argument(
        "--real-width", type=float, required=True,
        help="Real-world width of the rectangle in metres (e.g. 0.4)",
    )
    parser.add_argument(
        "--real-height", type=float, required=True,
        help="Real-world height of the rectangle in metres (e.g. 0.6)",
    )
    parser.add_argument(
        "--calibration", type=str, default=str(DEFAULT_CALIBRATION),
        help="Path to the calibration JSON to write "
             f"(default: {DEFAULT_CALIBRATION})",
    )
    parser.add_argument(
        "--source", default=None,
        help=(
            "Optional image path or V4L2 camera index (e.g. 0) for validation. "
            "If given, one frame is warped and distances are checked."
        ),
    )
    parser.add_argument(
        "--lock-exposure", action="store_true",
        help=(
            "When --source is a camera index, set manual exposure and "
            "manual white-balance via v4l2-ctl."
        ),
    )

    return parser


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)

    # ── 1. Parse & validate inputs ──────────────────────────────────
    src_pts = parse_points(args.points)
    real_w = args.real_width
    real_h = args.real_height

    if real_w <= 0 or real_h <= 0:
        parser.error("--real-width and --real-height must be positive")

    print("═" * 60)
    print("  Metric BEV Calibration")
    print("═" * 60)
    print(f"\nSource points (TL, TR, BR, BL):")
    for label, pt in zip(["TL", "TR", "BR", "BL"], src_pts):
        print(f"  {label}: ({pt[0]:.1f}, {pt[1]:.1f})")
    print(f"\nReal-world rectangle: {real_w:.3f} m × {real_h:.3f} m")

    # ── 2. Compute canvas size & homography ─────────────────────────
    canvas_w, canvas_h = compute_canvas_size(real_w, real_h)
    H = compute_homography(src_pts, canvas_w, canvas_h)

    print(f"\nBEV canvas: {canvas_w} × {canvas_h} px")
    print(f"Homography:\n{H}")

    # ── 3. Compute & verify scale ───────────────────────────────────
    sx, sy = compute_scale(real_w, real_h, canvas_w, canvas_h)
    print(f"\nMetres per pixel:")
    print(f"  sx = {sx:.6f}  sy = {sy:.6f}")
    print(f"  Anisotropy: {abs(sx - sy) / max(sx, sy) * 100:.2f}%")

    # ── 4. Back up existing calibration ─────────────────────────────
    cal_path = Path(args.calibration)
    bak = backup_calibration(cal_path)
    if bak:
        print(f"\nBacked up existing calibration → {bak}")

    # ── 5. Save new calibration ─────────────────────────────────────
    save_calibration(cal_path, src_pts, canvas_w, canvas_h, H, sx, sy)
    print(f"Saved metric calibration   → {cal_path}")

    # ── 6. Lock exposure (if requested) ─────────────────────────────
    source = args.source
    is_camera = False
    if source is not None and source.isdigit():
        is_camera = True
        source = int(source)

    if args.lock_exposure:
        if is_camera:
            lock_exposure(source)
        else:
            print("\n⚠ --lock-exposure ignored (source is not a camera index)")

    # ── 7. Validate (if source given) ───────────────────────────────
    if args.source is not None:
        print("\n── Validation ──")
        src = source if is_camera else args.source
        ok = validate_warp(src, H, canvas_w, canvas_h, src_pts, real_w, real_h)
        if not ok:
            print("\n✗ Calibration validation FAILED (error > 5%)")
            return 1

    print("\n✓ Metric BEV calibration complete")
    return 0


if __name__ == "__main__":
    sys.exit(main())
