"""Pure-pursuit lane-following steering — pure functions, no ROS deps.

Vehicle frame convention:
    x = forward, y = left
    positive delta (steering angle) = steer left

All angles in radians unless noted.
"""

from __future__ import annotations

import math
from typing import Optional


# ---------------------------------------------------------------------------
# 1. Adaptive lookahead distance
# ---------------------------------------------------------------------------

def compute_lookahead_distance(
    speed_mps: float,
    k: float = 1.0,
    ld_min: float = 0.25,
    ld_max: float = 0.40,
) -> float:
    """Ld = clamp(k * speed, ld_min, ld_max)."""
    return max(ld_min, min(k * speed_mps, ld_max))


# ---------------------------------------------------------------------------
# 2. Find lookahead point on the centerline
# ---------------------------------------------------------------------------

def find_lookahead_point(
    centerline_points: list[tuple[float, float]],
    ld: float,
) -> Optional[tuple[float, float]]:
    """Find the point on the polyline at distance *ld* from the origin.

    *centerline_points* are in vehicle frame ``(x_fwd, y_left)`` ordered
    near → far.  We walk segments and linearly interpolate the first
    crossing at distance *ld*.

    Returns ``(x, y)`` or ``None`` when the polyline never reaches *ld*.
    """
    if not centerline_points:
        return None

    prev = centerline_points[0]
    d_prev = math.hypot(prev[0], prev[1])

    # If the very first point is already beyond ld, return it.
    if d_prev >= ld:
        return prev

    for cur in centerline_points[1:]:
        d_cur = math.hypot(cur[0], cur[1])

        if d_cur >= ld:
            # Linear interpolation along the segment prev → cur.
            if d_cur == d_prev:          # degenerate zero-length segment
                return cur
            t = (ld - d_prev) / (d_cur - d_prev)
            x = prev[0] + t * (cur[0] - prev[0])
            y = prev[1] + t * (cur[1] - prev[1])
            return (x, y)

        prev = cur
        d_prev = d_cur

    return None  # polyline too short


# ---------------------------------------------------------------------------
# 3. Pure pursuit steering angle
# ---------------------------------------------------------------------------

def pure_pursuit_steering(
    lookahead_point: tuple[float, float],
    wheelbase: float = 0.147,
) -> float:
    """Compute steering angle δ via the pure-pursuit geometry.

    α  = atan2(y, x)         (heading error to lookahead point)
    Ld = √(x² + y²)
    δ  = atan(2 · L · sin(α) / Ld)

    Returns δ in radians (positive = steer left).
    """
    x, y = lookahead_point
    ld = math.hypot(x, y)
    if ld < 1e-9:
        return 0.0
    alpha = math.atan2(y, x)
    delta = math.atan(2.0 * wheelbase * math.sin(alpha) / ld)
    return delta


# ---------------------------------------------------------------------------
# 4. Normalised error for the Pico PID
# ---------------------------------------------------------------------------

def steering_to_normalized_error(
    delta_rad: float,
    delta_max_rad: float = 0.5236,
) -> float:
    """error = clamp(δ / δ_max, -1, 1)."""
    if delta_max_rad <= 0.0:
        return 0.0
    return max(-1.0, min(delta_rad / delta_max_rad, 1.0))


# ---------------------------------------------------------------------------
# 5. Rate limiter + low-pass filter
# ---------------------------------------------------------------------------

def apply_steering_filter(
    new_error: float,
    prev_error: float,
    dt: float,
    max_rate: float = 2.0,
    alpha: float = 0.3,
) -> float:
    """Rate-limit then low-pass-filter the normalised error.

    1. Rate limit: clamp Δerror to ±max_rate·dt
    2. Low-pass  : out = α · rate_limited + (1 − α) · prev
    """
    if dt <= 0.0:
        return prev_error

    # Rate limiting
    max_change = max_rate * dt
    change = new_error - prev_error
    change = max(-max_change, min(change, max_change))
    rate_limited = prev_error + change

    # Low-pass filter (exponential moving average)
    output = alpha * rate_limited + (1.0 - alpha) * prev_error
    return output


# ---------------------------------------------------------------------------
# 6. Full pipeline
# ---------------------------------------------------------------------------

def compute_steering_command(
    centerline_points: list[tuple[float, float]],
    speed_mps: float,
    prev_error: float,
    dt: float,
    wheelbase: float = 0.147,
    delta_max_rad: float = 0.5236,
    k: float = 1.0,
    ld_min: float = 0.25,
    ld_max: float = 0.40,
    max_rate: float = 2.0,
    filter_alpha: float = 0.3,
) -> dict:
    """Full pure-pursuit pipeline.

    Returns a dict with:
        steering_error  – normalised −1 … +1  (for /pico/steering_error)
        delta_rad       – raw steering angle (radians)
        alpha_rad       – angle to lookahead point (radians)
        lookahead_point – (x, y) in vehicle frame
        ld              – lookahead distance used
        valid           – False when no lookahead point was found
    """
    ld = compute_lookahead_distance(speed_mps, k, ld_min, ld_max)
    lp = find_lookahead_point(centerline_points, ld)

    if lp is None:
        # No lookahead point → hold previous error (filtered toward 0).
        filtered = apply_steering_filter(0.0, prev_error, dt, max_rate, filter_alpha)
        return {
            "steering_error": filtered,
            "delta_rad": 0.0,
            "alpha_rad": 0.0,
            "lookahead_point": None,
            "ld": ld,
            "valid": False,
        }

    alpha_rad = math.atan2(lp[1], lp[0])
    delta_rad = pure_pursuit_steering(lp, wheelbase)
    raw_error = steering_to_normalized_error(delta_rad, delta_max_rad)
    filtered_error = apply_steering_filter(raw_error, prev_error, dt, max_rate, filter_alpha)

    return {
        "steering_error": filtered_error,
        "delta_rad": delta_rad,
        "alpha_rad": alpha_rad,
        "lookahead_point": lp,
        "ld": ld,
        "valid": True,
    }
