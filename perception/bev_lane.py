#!/usr/bin/env python3
"""
BEV (Bird's-Eye View) lane detection with sliding-window polynomial fitting.

Pure-function module — no ROS imports, no hardware dependencies.
All public functions accept NumPy arrays and plain scalars, return plain dicts
or tuples, and are fully unit-testable.

Pipeline:
  BEV grayscale → adaptive threshold → sliding-window peak search
  → 2nd-degree polynomial fit (left / right) → centerline + lateral offset

Coordinate frames
  BEV image:   row 0 = far ahead, row H-1 = closest to car.
               col 0 = left,      col W-1 = right.
  Vehicle:     x = forward (metres), y = left (metres).
               Origin at bottom-centre of BEV image.
"""

from __future__ import annotations

import math
from typing import Any, Dict, List, Optional, Tuple

import cv2
import numpy as np

# ---------------------------------------------------------------------------
# Constants / defaults
# ---------------------------------------------------------------------------

_DEFAULT_NWINDOWS = 12          # sliding-window strips
_DEFAULT_WINDOW_MARGIN = 50     # half-width of each search window (pixels)
_DEFAULT_MIN_PIX_RECENTER = 30  # min white pixels to recenter window
_DEFAULT_MIN_CONFIDENCE = 0.3   # below this → result.valid = False


# ---------------------------------------------------------------------------
# 1. Auto-threshold calibration
# ---------------------------------------------------------------------------

def calibrate_thresholds(
    bev_frame: np.ndarray,
    *,
    floor_roi_frac: float = 0.15,
    percentile_low: float = 85.0,
    percentile_high: float = 99.0,
) -> Dict[str, Any]:
    """Sample floor and bright regions to find a threshold for white lines.

    Parameters
    ----------
    bev_frame : uint8 grayscale or BGR BEV image.
    floor_roi_frac : fraction of image height for the bottom-centre floor
        patch (used to estimate floor brightness).
    percentile_low / percentile_high : percentile range on the whole image
        used as a cross-check.

    Returns
    -------
    dict  with keys:
        threshold : int   — binary threshold value
        method    : str   — 'otsu' or 'percentile'
        floor_mean : float
        floor_std  : float
    """
    if bev_frame.ndim == 3:
        gray = cv2.cvtColor(bev_frame, cv2.COLOR_BGR2GRAY)
    else:
        gray = bev_frame

    h, w = gray.shape[:2]

    # --- floor patch: bottom-centre strip ---
    y_start = max(0, int(h * (1.0 - floor_roi_frac)))
    x_margin = int(w * 0.25)
    floor_patch = gray[y_start:h, x_margin:w - x_margin]

    floor_mean = float(np.mean(floor_patch))
    floor_std = float(np.std(floor_patch))

    # --- Otsu on the whole frame ---
    otsu_val, _ = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
    otsu_val = int(otsu_val)

    # --- percentile approach as a fallback / sanity-check ---
    pct_val = int(np.percentile(gray, percentile_low))

    # Choose the higher of (floor_mean + 3*floor_std) and otsu; clamp.
    adaptive_val = int(floor_mean + 3.0 * max(floor_std, 5.0))
    threshold = max(min(otsu_val, adaptive_val), pct_val)
    threshold = int(np.clip(threshold, 30, 250))

    method = "otsu" if threshold == otsu_val else "percentile"

    return {
        "threshold": threshold,
        "method": method,
        "floor_mean": floor_mean,
        "floor_std": floor_std,
    }


# ---------------------------------------------------------------------------
# 2. Sliding-window lane detection + polynomial fitting
# ---------------------------------------------------------------------------

def _histogram_peaks(
    binary: np.ndarray,
    min_peak_pixels: int = 4,
    border_margin: int = 8,
) -> Tuple[Optional[int], Optional[int]]:
    """Find left and right lane starting x positions via histogram peaks.

    Splits *binary* into left and right halves and returns the x coordinate with
    the most white pixels in each half. If the bottom half has no pixels, falls
    back to the full image. Ignores canvas border margins to avoid edge artifacts.
    """
    h, w = binary.shape[:2]
    bottom_half = binary[h // 2:, :]
    if np.sum(bottom_half > 0) < min_peak_pixels:
        bottom_half = binary
    histogram = np.sum(bottom_half, axis=0).astype(np.float64)

    mid = w // 2
    left_slice = histogram[border_margin:mid]
    right_slice = histogram[mid:w - border_margin]

    left_peak = None
    if len(left_slice) > 0 and np.max(left_slice) >= min_peak_pixels * 255.0:
        left_peak = int(np.argmax(left_slice)) + border_margin

    right_peak = None
    if len(right_slice) > 0 and np.max(right_slice) >= min_peak_pixels * 255.0:
        right_peak = int(np.argmax(right_slice)) + mid

    return left_peak, right_peak


def _sliding_window_search(
    binary: np.ndarray,
    start_x: int,
    nwindows: int = _DEFAULT_NWINDOWS,
    margin: int = _DEFAULT_WINDOW_MARGIN,
    min_pix: int = _DEFAULT_MIN_PIX_RECENTER,
) -> Tuple[np.ndarray, np.ndarray, int]:
    """Run a column of sliding windows from bottom to top.

    Returns
    -------
    xs, ys : 1-D arrays of white-pixel coordinates found inside the windows.
    total_pixels : total white pixels collected.
    """
    h, w = binary.shape[:2]
    window_h = h // nwindows

    cur_x = start_x
    all_x: List[int] = []
    all_y: List[int] = []

    for win_idx in range(nwindows):
        y_lo = h - (win_idx + 1) * window_h
        y_hi = h - win_idx * window_h
        x_lo = max(0, cur_x - margin)
        x_hi = min(w, cur_x + margin)

        window = binary[y_lo:y_hi, x_lo:x_hi]
        ys_local, xs_local = np.nonzero(window)

        if len(xs_local) > 0:
            xs_global = xs_local + x_lo
            ys_global = ys_local + y_lo
            all_x.extend(xs_global.tolist())
            all_y.extend(ys_global.tolist())

            if len(xs_local) >= min_pix:
                cur_x = int(np.mean(xs_global))

    xs = np.asarray(all_x, dtype=np.float64)
    ys = np.asarray(all_y, dtype=np.float64)
    return xs, ys, len(all_x)


def _fit_poly2(
    xs: np.ndarray,
    ys: np.ndarray,
    img_h: int,
    min_pixels: int = 40,
    min_yspan: float = 40.0,
) -> Tuple[Optional[Tuple[float, float, float]], float]:
    """Fit x = a*y² + b*y + c.  Returns (coeffs, residual_rms)."""
    if len(xs) < min_pixels:
        return None, float("inf")

    yspan = float(ys.max() - ys.min()) if len(ys) > 0 else 0.0
    if yspan < min_yspan:
        return None, float("inf")

    try:
        coeffs = np.polyfit(ys, xs, 2)  # a, b, c
    except (np.linalg.LinAlgError, ValueError):
        return None, float("inf")

    a, b, c = float(coeffs[0]), float(coeffs[1]), float(coeffs[2])

    # Guard against wild curvature extrapolation
    if abs(a) > 0.003:
        try:
            lin_coeffs = np.polyfit(ys, xs, 1)
            a, b, c = 0.0, float(lin_coeffs[0]), float(lin_coeffs[1])
        except Exception:
            return None, float("inf")

    fitted_x = a * ys**2 + b * ys + c
    residual = float(np.sqrt(np.mean((xs - fitted_x) ** 2)))
    return (a, b, c), residual


def _offset_poly(
    coeffs: Tuple[float, float, float],
    offset_px: float,
) -> Tuple[float, float, float]:
    """Shift a polynomial x = a*y² + b*y + c horizontally by *offset_px*."""
    a, b, c = coeffs
    return (a, b, c + offset_px)


def _poly_points(
    coeffs: Tuple[float, float, float],
    y_values: np.ndarray,
) -> List[Tuple[int, int]]:
    """Evaluate polynomial and return list of (x, y) pixel tuples."""
    xs = np.polyval(coeffs, y_values)
    return [(int(round(x)), int(round(y))) for x, y in zip(xs, y_values)]


# ---------------------------------------------------------------------------
# 3. Confidence computation
# ---------------------------------------------------------------------------

def _compute_confidence(
    left_pixels: int,
    right_pixels: int,
    left_residual: float,
    right_residual: float,
    left_found: bool,
    right_found: bool,
    img_h: int,
) -> float:
    """Heuristic confidence in [0, 1].

    Factors:
      • pixel count (more = better, saturates ~ 500 px per lane)
      • fit residual (lower = better)
      • both lanes found → bonus
    """
    # --- pixel score (0..1) ---
    pix_total = left_pixels + right_pixels
    pix_score = min(pix_total / 800.0, 1.0)

    # --- residual score (0..1) ---
    residuals = []
    if left_found and math.isfinite(left_residual):
        residuals.append(left_residual)
    if right_found and math.isfinite(right_residual):
        residuals.append(right_residual)
    if residuals:
        avg_res = sum(residuals) / len(residuals)
        # 0 residual → 1.0;  residual 20 px → ~0.5
        res_score = max(0.0, 1.0 - avg_res / 40.0)
    else:
        res_score = 0.0

    # --- lane-count bonus ---
    lane_bonus = 1.0 if (left_found and right_found) else 0.65

    confidence = pix_score * 0.4 + res_score * 0.3 + lane_bonus * 0.3
    return float(np.clip(confidence, 0.0, 1.0))


# ---------------------------------------------------------------------------
# 4. Coordinate conversion
# ---------------------------------------------------------------------------

def pixel_to_vehicle(
    x_px: float,
    y_px: float,
    bev_height: int,
    meters_per_pixel_x: float,
    meters_per_pixel_y: float,
) -> Tuple[float, float]:
    """Convert BEV pixel coordinates to the vehicle frame (metres).

    Vehicle frame
        x_veh = forward  (positive ahead)
        y_veh = left     (positive to the left of the car)
        Origin = bottom-centre of BEV image.

    BEV image
        row 0 = far ahead  →  large x_veh
        row H-1 = car      →  x_veh ≈ 0
        col 0 = left       →  positive y_veh
        col W-1 = right    →  negative y_veh
        centre column = y_veh = 0

    Parameters
    ----------
    x_px, y_px : pixel coordinates in BEV image (col, row).
    bev_height : image height in pixels.
    meters_per_pixel_x, meters_per_pixel_y : scale factors.
        _x corresponds to the horizontal (column) pixel dimension.
        _y corresponds to the vertical (row) pixel dimension.

    Returns
    -------
    (x_veh, y_veh) in metres.
    """
    # Need the image width to compute the centre column.  For generality we
    # accept only bev_height here (matches the spec); callers who know the
    # width should centre manually.  We compute the forward distance from row
    # only, so width is not needed for x_veh.
    #
    # However, since the spec says "origin at bottom-centre", we must know
    # the width to compute y_veh.  Rather than adding a parameter (which would
    # break the specified signature), we pass x_px as "column offset from
    # bottom-centre" when calling from detect_lanes.  For the standalone API
    # we document that callers should subtract W/2 themselves OR pass the
    # actual column, in which case we cannot determine W.  To keep the
    # function signature exactly as specified we accept x_px as-is and note
    # that callers should pre-centre it.  But for maximum convenience the
    # _internal_ wrapper below adds bev_width.

    # Forward distance: row (H-1) → 0 m, row 0 → (H-1)*mpp_y m.
    x_veh = (bev_height - 1 - y_px) * meters_per_pixel_y

    # Lateral: we cannot know W from just bev_height.  By convention, if the
    # caller passes the raw pixel column, treat it as already centred (i.e.
    # 0 = image centre).  detect_lanes uses _pixel_to_vehicle_full below.
    y_veh = -x_px * meters_per_pixel_x

    return (x_veh, y_veh)


def _pixel_to_vehicle_full(
    col_px: float,
    row_px: float,
    bev_width: int,
    bev_height: int,
    meters_per_pixel_x: float,
    meters_per_pixel_y: float,
) -> Tuple[float, float]:
    """Internal version that also takes bev_width for correct centring."""
    centred_col = col_px - (bev_width - 1) / 2.0
    return pixel_to_vehicle(
        centred_col, row_px, bev_height, meters_per_pixel_x, meters_per_pixel_y
    )


# ---------------------------------------------------------------------------
# 2 (continued). Main entry point — detect_lanes
# ---------------------------------------------------------------------------

def detect_lanes(
    bev_gray: np.ndarray,
    threshold_config: Dict[str, Any],
    lane_width_m: float,
    meters_per_pixel_x: float,
    meters_per_pixel_y: float,
    *,
    nwindows: int = _DEFAULT_NWINDOWS,
    margin: int = _DEFAULT_WINDOW_MARGIN,
    min_pix: int = _DEFAULT_MIN_PIX_RECENTER,
    min_confidence: float = _DEFAULT_MIN_CONFIDENCE,
    num_centerline_points: int = 20,
) -> Dict[str, Any]:
    """Detect left/right lanes and return centerline information.

    Parameters
    ----------
    bev_gray : uint8 single-channel BEV image.
    threshold_config : dict returned by ``calibrate_thresholds``.
    lane_width_m : physical lane width in metres.
    meters_per_pixel_x : m/px for image columns (horizontal).
    meters_per_pixel_y : m/px for image rows (vertical).

    Returns
    -------
    dict with keys documented in the project spec (see module docstring).
    """
    h, w = bev_gray.shape[:2]
    half_lane_px = lane_width_m / (2.0 * meters_per_pixel_x)

    # --- threshold ---
    thresh_val = threshold_config.get("threshold", 128)
    _, binary = cv2.threshold(bev_gray, thresh_val, 255, cv2.THRESH_BINARY)

    # Optional light morphological clean-up (remove salt noise, fill small gaps)
    kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3))
    binary = cv2.morphologyEx(binary, cv2.MORPH_OPEN, kernel, iterations=1)

    # --- histogram peaks ---
    left_start, right_start = _histogram_peaks(binary)

    # --- sliding-window search ---
    if left_start is not None:
        lx, ly, left_pix = _sliding_window_search(
            binary, left_start, nwindows, margin, min_pix
        )
    else:
        lx, ly, left_pix = np.array([]), np.array([]), 0

    if right_start is not None:
        rx, ry, right_pix = _sliding_window_search(
            binary, right_start, nwindows, margin, min_pix
        )
    else:
        rx, ry, right_pix = np.array([]), np.array([]), 0

    # --- polynomial fits ---
    left_coeffs, left_res = _fit_poly2(lx, ly, h)
    right_coeffs, right_res = _fit_poly2(rx, ry, h)

    left_found = left_coeffs is not None
    right_found = right_coeffs is not None

    # --- lane width & consistency check ---
    if left_found and right_found:
        y_car = float(h - 1)
        lx_car = left_coeffs[0] * y_car**2 + left_coeffs[1] * y_car + left_coeffs[2]
        rx_car = right_coeffs[0] * y_car**2 + right_coeffs[1] * y_car + right_coeffs[2]
        measured_width_px = rx_car - lx_car
        expected_width_px = lane_width_m / meters_per_pixel_x

        # --- lane width & consistency check ---
        width_ratio = measured_width_px / expected_width_px
        if width_ratio < 0.25 or width_ratio > 2.5:
            if left_pix >= right_pix:
                right_coeffs = None
                right_found = False
            else:
                left_coeffs = None
                left_found = False
        elif left_pix < 300 and right_pix > 4 * left_pix:
            left_coeffs = None
            left_found = False
        elif right_pix < 300 and left_pix > 4 * right_pix:
            right_coeffs = None
            right_found = False

    # --- single-lane offset fallback ---
    if left_found and not right_found:
        right_coeffs = _offset_poly(left_coeffs, 2.0 * half_lane_px)
        right_res = left_res  # assume similar quality
    elif right_found and not left_found:
        left_coeffs = _offset_poly(right_coeffs, -2.0 * half_lane_px)
        left_res = right_res

    # --- centerline ---
    if left_coeffs is not None and right_coeffs is not None:
        center_coeffs = tuple(
            (l + r) / 2.0 for l, r in zip(left_coeffs, right_coeffs)
        )
    else:
        center_coeffs = None

    # --- confidence ---
    confidence = _compute_confidence(
        left_pix, right_pix, left_res, right_res,
        left_found, right_found, h,
    )

    valid = confidence >= min_confidence and center_coeffs is not None

    # --- lateral offset & heading error (at the bottom row = car position) ---
    lateral_offset_m = 0.0
    heading_error_rad = 0.0
    centerline_points_px: List[Tuple[int, int]] = []

    if center_coeffs is not None:
        a, b, c = center_coeffs
        y_car = float(h - 1)

        # centre-line x at the car row
        cx_at_car = a * y_car**2 + b * y_car + c
        image_centre_x = (w - 1) / 2.0

        # positive offset → car is to the right of centre
        lateral_offset_m = (cx_at_car - image_centre_x) * meters_per_pixel_x
        # note: we negate because the vehicle y-axis points left
        lateral_offset_m = -lateral_offset_m

        # heading error: tangent of centreline at car row
        # dx/dy = 2*a*y + b   (in pixel space, y increasing downward)
        dxdy = 2.0 * a * y_car + b
        # In BEV image: dy points downward (toward the car), dx points right.
        # When moving forward (dy < 0, e.g. dy = -1), dx = -dxdy.
        # Heading error: angle between vehicle forward (+forward in BEV = -y)
        # and the tangent direction.
        heading_error_rad = math.atan2(
            -dxdy * meters_per_pixel_x, meters_per_pixel_y
        )

        # --- centreline sample points ---
        y_values = np.linspace(0, h - 1, num_centerline_points)
        centerline_points_px = _poly_points(center_coeffs, y_values)

    # Coerce center_coeffs to plain tuple of floats (or None)
    cc = tuple(float(v) for v in center_coeffs) if center_coeffs is not None else (0.0, 0.0, 0.0)

    return {
        "centerline_coeffs": cc,
        "lateral_offset_m": float(lateral_offset_m),
        "heading_error_rad": float(heading_error_rad),
        "confidence": float(confidence),
        "left_found": bool(left_found),
        "right_found": bool(right_found),
        "centerline_points_px": centerline_points_px,
        "valid": bool(valid),
    }
