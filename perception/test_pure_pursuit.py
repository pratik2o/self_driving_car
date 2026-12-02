"""Unit tests for pure_pursuit.py — no ROS deps required."""

from __future__ import annotations

import math
import pytest

from pure_pursuit import (
    apply_steering_filter,
    compute_lookahead_distance,
    compute_steering_command,
    find_lookahead_point,
    pure_pursuit_steering,
    steering_to_normalized_error,
)

# ── Helpers ──────────────────────────────────────────────────────────────

def _straight_line(n: int = 20, spacing: float = 0.05) -> list[tuple[float, float]]:
    """Centerline straight ahead along the x-axis."""
    return [(spacing * (i + 1), 0.0) for i in range(n)]


def _offset_line(offset_y: float, n: int = 20, spacing: float = 0.05) -> list[tuple[float, float]]:
    """Centerline straight ahead but shifted laterally by *offset_y*."""
    return [(spacing * (i + 1), offset_y) for i in range(n)]


# ── 1. Lookahead distance ───────────────────────────────────────────────

class TestLookaheadDistance:
    def test_zero_speed_gives_min(self):
        assert compute_lookahead_distance(0.0) == 0.25

    def test_very_high_speed_gives_max(self):
        assert compute_lookahead_distance(100.0) == 0.40

    def test_mid_speed(self):
        ld = compute_lookahead_distance(0.3)
        assert 0.25 <= ld <= 0.40
        assert ld == pytest.approx(0.3, abs=1e-6)

    def test_custom_k(self):
        ld = compute_lookahead_distance(0.2, k=2.0)
        assert ld == pytest.approx(0.40, abs=1e-6)


# ── 2. Find lookahead point ─────────────────────────────────────────────

class TestFindLookaheadPoint:
    def test_straight_line(self):
        pts = _straight_line()
        lp = find_lookahead_point(pts, 0.30)
        assert lp is not None
        assert math.hypot(lp[0], lp[1]) == pytest.approx(0.30, abs=0.01)

    def test_empty_points_returns_none(self):
        assert find_lookahead_point([], 0.3) is None

    def test_too_short_returns_none(self):
        pts = [(0.05, 0.0), (0.10, 0.0)]
        assert find_lookahead_point(pts, 0.5) is None

    def test_first_point_beyond_ld(self):
        pts = [(1.0, 0.0), (2.0, 0.0)]
        lp = find_lookahead_point(pts, 0.3)
        assert lp == (1.0, 0.0)

    def test_interpolation_accuracy(self):
        pts = [(0.0, 0.0), (1.0, 0.0)]
        lp = find_lookahead_point(pts, 0.5)
        assert lp is not None
        assert lp[0] == pytest.approx(0.5, abs=1e-6)
        assert lp[1] == pytest.approx(0.0, abs=1e-6)


# ── 3. Pure pursuit steering ────────────────────────────────────────────

class TestPurePursuitSteering:
    def test_straight_ahead_zero_steering(self):
        delta = pure_pursuit_steering((0.3, 0.0))
        assert delta == pytest.approx(0.0, abs=1e-6)

    def test_point_to_left_steers_left(self):
        # Point at (0.3, 0.1) — to the left ⇒ positive delta
        delta = pure_pursuit_steering((0.3, 0.1))
        assert delta > 0.0

    def test_point_to_right_steers_right(self):
        # Point at (0.3, -0.1) — to the right ⇒ negative delta
        delta = pure_pursuit_steering((0.3, -0.1))
        assert delta < 0.0

    def test_symmetry(self):
        d_left = pure_pursuit_steering((0.3, 0.1))
        d_right = pure_pursuit_steering((0.3, -0.1))
        assert d_left == pytest.approx(-d_right, abs=1e-9)

    def test_origin_returns_zero(self):
        assert pure_pursuit_steering((0.0, 0.0)) == 0.0


# ── 4. Normalised error ─────────────────────────────────────────────────

class TestNormalisedError:
    def test_zero_delta(self):
        assert steering_to_normalized_error(0.0) == pytest.approx(0.0)

    def test_max_delta_gives_one(self):
        assert steering_to_normalized_error(0.5236, 0.5236) == pytest.approx(1.0)

    def test_negative_max(self):
        assert steering_to_normalized_error(-0.5236, 0.5236) == pytest.approx(-1.0)

    def test_saturation_positive(self):
        assert steering_to_normalized_error(1.0, 0.5236) == pytest.approx(1.0)

    def test_saturation_negative(self):
        assert steering_to_normalized_error(-1.0, 0.5236) == pytest.approx(-1.0)

    def test_half_range(self):
        err = steering_to_normalized_error(0.2618, 0.5236)
        assert err == pytest.approx(0.5, abs=0.01)


# ── 5. Steering filter ──────────────────────────────────────────────────

class TestSteeringFilter:
    def test_no_change(self):
        out = apply_steering_filter(0.5, 0.5, 0.05)
        assert out == pytest.approx(0.5, abs=1e-6)

    def test_rate_limiting(self):
        # Jump from 0 to 1 in one step with max_rate=2.0, dt=0.05
        # max_change = 0.1 ⇒ rate_limited = 0.1
        # low-pass: 0.3*0.1 + 0.7*0.0 = 0.03
        out = apply_steering_filter(1.0, 0.0, 0.05, max_rate=2.0, alpha=0.3)
        assert out == pytest.approx(0.03, abs=1e-6)

    def test_rate_limiting_negative(self):
        out = apply_steering_filter(-1.0, 0.0, 0.05, max_rate=2.0, alpha=0.3)
        assert out == pytest.approx(-0.03, abs=1e-6)

    def test_filter_between_old_and_new(self):
        # With no rate limiting needed (small change)
        out = apply_steering_filter(0.1, 0.0, 1.0, max_rate=10.0, alpha=0.3)
        assert 0.0 <= out <= 0.1

    def test_zero_dt_keeps_prev(self):
        out = apply_steering_filter(1.0, 0.5, 0.0)
        assert out == pytest.approx(0.5)


# ── 6. Full pipeline ────────────────────────────────────────────────────

class TestFullPipeline:
    def test_straight_line_near_zero_error(self):
        pts = _straight_line()
        result = compute_steering_command(pts, speed_mps=0.3, prev_error=0.0, dt=0.05)
        assert result["valid"] is True
        assert abs(result["steering_error"]) < 0.01
        assert abs(result["delta_rad"]) < 0.01

    def test_left_offset_correction(self):
        # Centerline is to the LEFT (+y) ⇒ steer left (positive error)
        pts = _offset_line(0.10)
        result = compute_steering_command(pts, speed_mps=0.3, prev_error=0.0, dt=0.05)
        assert result["valid"] is True
        assert result["delta_rad"] > 0.0  # steer left

    def test_right_offset_correction(self):
        # Centerline is to the RIGHT (−y) ⇒ steer right (negative error)
        pts = _offset_line(-0.10)
        result = compute_steering_command(pts, speed_mps=0.3, prev_error=0.0, dt=0.05)
        assert result["valid"] is True
        assert result["delta_rad"] < 0.0

    def test_symmetry(self):
        r_left = compute_steering_command(
            _offset_line(0.10), speed_mps=0.3, prev_error=0.0, dt=0.05,
            filter_alpha=1.0, max_rate=100.0,  # disable filter for clean comparison
        )
        r_right = compute_steering_command(
            _offset_line(-0.10), speed_mps=0.3, prev_error=0.0, dt=0.05,
            filter_alpha=1.0, max_rate=100.0,
        )
        assert r_left["steering_error"] == pytest.approx(-r_right["steering_error"], abs=1e-6)

    def test_saturation(self):
        # Moderate lateral offset that produces steering beyond delta_max ⇒ clamped to ±1.
        # With y=0.5 the first point is at ~0.5 m (beyond ld=0.3), and the
        # pure-pursuit geometry at that angle exceeds 30° steering.
        pts = _offset_line(0.5)
        result = compute_steering_command(
            pts, speed_mps=0.3, prev_error=0.0, dt=0.05,
            filter_alpha=1.0, max_rate=100.0,
        )
        assert result["valid"] is True
        assert result["steering_error"] == pytest.approx(1.0, abs=0.01)

    def test_empty_centerline_invalid(self):
        result = compute_steering_command([], speed_mps=0.3, prev_error=0.0, dt=0.05)
        assert result["valid"] is False

    def test_lookahead_uses_min_at_zero_speed(self):
        pts = _straight_line()
        result = compute_steering_command(pts, speed_mps=0.0, prev_error=0.0, dt=0.05)
        assert result["ld"] == pytest.approx(0.25)

    def test_lookahead_uses_max_at_high_speed(self):
        pts = _straight_line()
        result = compute_steering_command(pts, speed_mps=10.0, prev_error=0.0, dt=0.05)
        assert result["ld"] == pytest.approx(0.40)
