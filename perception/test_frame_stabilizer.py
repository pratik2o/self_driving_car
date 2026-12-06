#!/usr/bin/env python3
"""
Unit and safety-integration tests for perception/frame_stabilizer.py and its
integration into bev_lane_node.py and lane_node.py.

Runs 100% offline with synthetic frames — no physical camera, Raspberry Pi,
ROS 2 hardware, or running vehicle required.

Run:
    python -m pytest perception/test_frame_stabilizer.py -v
    or:
    python perception/test_frame_stabilizer.py
"""

from __future__ import annotations

import builtins
import importlib
import py_compile
import sys
import types
import unittest
from contextlib import contextmanager
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock, patch

import cv2
import numpy as np

# Ensure the perception package is importable.
SCRIPT_DIR = Path(__file__).resolve().parent
REPO_ROOT = SCRIPT_DIR.parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

import frame_stabilizer as fs_mod
from frame_stabilizer import (
    FrameStabilizer,
    StabilizationError,
    validate_bgr_frame,
)
from ipm_headless import IPMTransformer


def _make_textured_frame(
    width: int = 640,
    height: int = 480,
    shift_x: int = 0,
    shift_y: int = 0,
) -> np.ndarray:
    """Create a synthetic BGR road/grid frame with rich GFTT features."""
    frame = np.full((height, width, 3), 35, dtype=np.uint8)
    cv2.line(
        frame,
        (180 + shift_x, 120 + shift_y),
        (120 + shift_x, height - 1),
        (240, 240, 240),
        8,
    )
    cv2.line(
        frame,
        (460 + shift_x, 120 + shift_y),
        (520 + shift_x, height - 1),
        (240, 240, 240),
        8,
    )
    for row in range(60, height - 40, 60):
        for col in range(60, width - 40, 80):
            x = col + shift_x
            y = row + shift_y
            if 10 <= x < width - 10 and 10 <= y < height - 10:
                cv2.rectangle(frame, (x - 6, y - 6), (x + 6, y + 6), (180, 200, 220), 2)
    return frame


@contextmanager
def _ros2_environment():
    """Provide real rclpy if installed, or lightweight offline stubs on Windows."""
    try:
        import rclpy  # noqa: F401
        has_real_ros = True
    except ImportError:
        has_real_ros = False

    if has_real_ros:
        import rclpy

        did_init = False
        if not rclpy.ok():
            rclpy.init(args=[])
            did_init = True
        try:
            yield True
        finally:
            if did_init and rclpy.ok():
                rclpy.shutdown()
        return

    # Minimal offline ROS 2 stubs for non-ROS dev machines (Windows)
    class _ParamValue:
        def __init__(self, val):
            self.bool_value = bool(val) if isinstance(val, bool) else False
            self.integer_value = int(val) if isinstance(val, int) and not isinstance(val, bool) else 0
            self.double_value = float(val) if isinstance(val, (int, float)) and not isinstance(val, bool) else 0.0
            self.string_value = str(val) if isinstance(val, str) else ""

    class _Param:
        def __init__(self, val):
            self._val = _ParamValue(val)

        def get_parameter_value(self):
            return self._val

    class _FakeLogger:
        def info(self, *a, **k):
            pass

        def warn(self, *a, **k):
            pass

        def error(self, *a, **k):
            pass

    class _FakeClock:
        def now(self):
            return SimpleNamespace(to_msg=lambda: None, nanoseconds=0)

    class _FakePublisher:
        def __init__(self):
            self.published = []

        def publish(self, msg):
            self.published.append(msg)

    class _FakeTimer:
        def cancel(self):
            pass

    class _FakeNode:
        def __init__(self, name):
            self._name = name
            self._params = {}
            self._logger = _FakeLogger()
            self._clock = _FakeClock()

        def declare_parameter(self, name, default):
            self._params[name] = default

        def get_parameter(self, name):
            return _Param(self._params[name])

        def create_publisher(self, msg_type, topic, qos):
            return _FakePublisher()

        def create_subscription(self, msg_type, topic, cb, qos):
            return SimpleNamespace()

        def create_timer(self, period, cb):
            return _FakeTimer()

        def get_logger(self):
            return self._logger

        def get_clock(self):
            return self._clock

        def destroy_node(self):
            pass

    class _ExternalShutdownException(Exception):
        pass

    class _Msg:
        def __init__(self):
            self.data = None
            self.header = SimpleNamespace(stamp=None, frame_id="")

    rclpy_mod = types.ModuleType("rclpy")
    rclpy_mod.ok = lambda: True
    rclpy_mod.init = lambda args=None: None
    rclpy_mod.spin = lambda node: None
    rclpy_mod.shutdown = lambda: None

    rclpy_exec = types.ModuleType("rclpy.executors")
    rclpy_exec.ExternalShutdownException = _ExternalShutdownException

    rclpy_node = types.ModuleType("rclpy.node")
    rclpy_node.Node = _FakeNode

    std_msgs = types.ModuleType("std_msgs")
    std_msgs_msg = types.ModuleType("std_msgs.msg")
    std_msgs_msg.Bool = _Msg
    std_msgs_msg.Float32 = _Msg
    std_msgs_msg.String = _Msg

    sensor_msgs = types.ModuleType("sensor_msgs")
    sensor_msgs_msg = types.ModuleType("sensor_msgs.msg")
    sensor_msgs_msg.Image = _Msg
    sensor_msgs_msg.Imu = _Msg

    stubs = {
        "rclpy": rclpy_mod,
        "rclpy.executors": rclpy_exec,
        "rclpy.node": rclpy_node,
        "std_msgs": std_msgs,
        "std_msgs.msg": std_msgs_msg,
        "sensor_msgs": sensor_msgs,
        "sensor_msgs.msg": sensor_msgs_msg,
    }
    with patch.dict(sys.modules, stubs):
        yield False


class TestDisabledPassThrough(unittest.TestCase):
    """1. Stabilization disabled pass-through without VidGear dependency."""

    def test_disabled_returns_exact_frame_identity(self):
        stab = FrameStabilizer(enabled=False)
        frame = _make_textured_frame()
        out = stab.stabilize(frame)
        self.assertIs(out, frame)
        self.assertEqual(stab.frames_processed, 1)
        self.assertFalse(stab.is_initialized)
        stab.clean()

    def test_disabled_does_not_require_vidgear(self):
        real_import = builtins.__import__

        def blocking_import(name, *args, **kwargs):
            if name == "vidgear" or name.startswith("vidgear."):
                raise ImportError("Simulated missing vidgear")
            return real_import(name, *args, **kwargs)

        with patch.object(builtins, "__import__", side_effect=blocking_import):
            stab = FrameStabilizer(enabled=False)
            frame = _make_textured_frame(320, 240)
            out = stab.stabilize(frame)
            self.assertIs(out, frame)
            stab.clean()


class TestInitializationAndValidation(unittest.TestCase):
    """2. Stabilizer initialization & configuration validation."""

    def test_single_kalman_instance_initialized_once_and_reused(self):
        calls = []
        real_factory = fs_mod._create_vidgear_kalman_stabilizer

        def spy_factory(*args, **kwargs):
            inst = real_factory(*args, **kwargs)
            calls.append(inst)
            return inst

        with patch.object(fs_mod, "_create_vidgear_kalman_stabilizer", side_effect=spy_factory):
            stab = FrameStabilizer(
                enabled=True,
                mode="kalman",
                process_noise=np.float32(0.004),
                measurement_noise=np.float64(0.25),
            )
            self.assertEqual(len(calls), 1)
            self.assertTrue(stab.is_initialized)
            f0 = _make_textured_frame()
            f1 = _make_textured_frame(shift_x=4)
            stab.stabilize(f0)
            stab.stabilize(f1)
            self.assertEqual(len(calls), 1)
            self.assertEqual(stab.frames_processed, 2)
            stab.clean()

    def test_rejects_asw_and_unknown_modes(self):
        for bad_mode in ("asw", "ASW", "optical_flow", "", "none"):
            with self.assertRaises(ValueError, msg=f"Should reject mode={bad_mode!r}"):
                FrameStabilizer(enabled=False, mode=bad_mode)

    def test_rejects_invalid_noise_and_flags(self):
        for bad_q in (0, 0.0, -0.01, float("nan"), float("inf"), True, "0.004"):
            with self.assertRaises(ValueError):
                FrameStabilizer(enabled=False, process_noise=bad_q)
        for bad_r in (0, 0.0, -1.0, float("nan"), float("inf"), False, "0.25"):
            with self.assertRaises(ValueError):
                FrameStabilizer(enabled=False, measurement_noise=bad_r)
        with self.assertRaises(ValueError):
            FrameStabilizer(enabled="yes")  # type: ignore[arg-type]
        with self.assertRaises(ValueError):
            FrameStabilizer(enabled=False, border_type="invalid_border")

    def test_enabled_fails_clearly_when_vidgear_missing_in_real_import(self):
        real_import = builtins.__import__

        def blocking_import(name, *args, **kwargs):
            if name == "vidgear" or name.startswith("vidgear."):
                raise ModuleNotFoundError("No module named 'vidgear'")
            return real_import(name, *args, **kwargs)

        with patch.object(builtins, "__import__", side_effect=blocking_import):
            with self.assertRaises(StabilizationError):
                FrameStabilizer(enabled=True)

    def test_enabled_fails_clearly_when_kalman_missing_or_not_implemented(self):
        fake_mode_enum = SimpleNamespace(ASW="asw")  # missing KALMAN attribute
        fake_stab_mod = types.ModuleType("vidgear.gears.stabilizer")
        fake_stab_mod.StabilizerMode = fake_mode_enum
        fake_stab_mod.Stabilizer = MagicMock()

        with patch.dict(sys.modules, {"vidgear.gears.stabilizer": fake_stab_mod}):
            with self.assertRaises(StabilizationError):
                FrameStabilizer(enabled=True)

        fake_mode_with_kalman = SimpleNamespace(KALMAN="kalman")
        fake_stab_mod2 = types.ModuleType("vidgear.gears.stabilizer")
        fake_stab_mod2.StabilizerMode = fake_mode_with_kalman
        fake_stab_mod2.Stabilizer = MagicMock(side_effect=NotImplementedError("KALMAN disabled"))

        with patch.dict(sys.modules, {"vidgear.gears.stabilizer": fake_stab_mod2}):
            with self.assertRaises(StabilizationError):
                FrameStabilizer(enabled=True)


class TestFrameProcessing(unittest.TestCase):
    """3, 4, 5, 10. Processing, shape preservation, motion compensation, zero-buffering."""

    def test_valid_frame_processing_compensation_and_zero_buffering(self):
        stab = FrameStabilizer(
            enabled=True,
            mode="kalman",
            process_noise=0.004,
            measurement_noise=0.25,
        )
        try:
            # Frame 0 must return immediately without buffering (zero-frame delay)
            ref = _make_textured_frame(640, 480, shift_x=0, shift_y=0)
            out0 = stab.stabilize(ref)
            self.assertIsNotNone(out0)
            self.assertEqual(out0.shape, (480, 640, 3))
            self.assertEqual(out0.dtype, np.uint8)
            self.assertGreater(int(np.sum(out0)), 0)

            # Warm Kalman covariance over alternating high-frequency jitter so gain settles
            raw_mads = []
            stab_mads = []
            for idx in range(1, 25):
                dx = 10 if idx % 2 == 1 else -10
                dy = 6 if idx % 2 == 1 else -6
                jittered = _make_textured_frame(640, 480, shift_x=dx, shift_y=dy)
                out = stab.stabilize(jittered)
                self.assertIsNotNone(out)
                self.assertEqual(out.shape, jittered.shape)
                self.assertEqual(out.dtype, np.uint8)
                self.assertEqual(stab.frames_processed, idx + 1)
                if idx >= 10:
                    raw_mads.append(float(np.mean(cv2.absdiff(jittered, ref))))
                    stab_mads.append(float(np.mean(cv2.absdiff(out, ref))))

            # Verify stabilizer actually compensates high-frequency vibration vs raw jitter
            self.assertLess(
                float(np.mean(stab_mads)),
                float(np.mean(raw_mads)) * 0.65,
                f"Expected Kalman stabilization to attenuate jitter: stab={np.mean(stab_mads):.2f}, raw={np.mean(raw_mads):.2f}",
            )
        finally:
            stab.clean()

    def test_preserves_custom_resolution_and_works_with_ipm(self):
        stab = FrameStabilizer(enabled=True, mode="kalman")
        try:
            frame = _make_textured_frame(320, 240)
            out = stab.stabilize(frame)
            self.assertEqual(out.shape, (240, 320, 3))
        finally:
            stab.clean()

        cal_path = REPO_ROOT / "calibration" / "ipm_calibration.json"
        ipm = IPMTransformer(str(cal_path))
        stab_bev = FrameStabilizer(enabled=True, mode="kalman")
        try:
            for s in (0, 5, -5):
                f = _make_textured_frame(640, 480, shift_x=s)
                stabilized = stab_bev.stabilize(f)
                bev = ipm.transform(stabilized)
                self.assertEqual(bev.shape, (ipm.dst_h, ipm.dst_w, 3))
                self.assertEqual(bev.dtype, np.uint8)
        finally:
            stab_bev.clean()

    def test_rejects_midstream_resolution_change(self):
        stab = FrameStabilizer(enabled=True, mode="kalman")
        try:
            stab.stabilize(_make_textured_frame(640, 480))
            with self.assertRaises(ValueError):
                stab.stabilize(_make_textured_frame(320, 240))
        finally:
            stab.clean()


class TestFeaturelessAndInvalidInputs(unittest.TestCase):
    """6 & 7. Featureless image handling and invalid input handling."""

    _INVALID_SAMPLES = (
        None,
        [[[1, 2, 3]]],
        np.zeros((480, 640), dtype=np.uint8),       # 2D grayscale
        np.zeros((480, 640, 4), dtype=np.uint8),    # 4-channel BGRA
        np.zeros((480, 640, 1), dtype=np.uint8),    # 1-channel
        np.zeros((0, 640, 3), dtype=np.uint8),      # empty height
        np.zeros((480, 0, 3), dtype=np.uint8),      # empty width
        np.zeros((480, 640, 3), dtype=np.float32),  # wrong dtype
    )

    def test_featureless_images_and_transitions(self):
        stab = FrameStabilizer(enabled=True, mode="kalman")
        try:
            black = np.zeros((480, 640, 3), dtype=np.uint8)
            gray = np.full((480, 640, 3), 128, dtype=np.uint8)
            white = np.full((480, 640, 3), 255, dtype=np.uint8)
            textured = _make_textured_frame(640, 480)

            for img in (black, gray, white, textured, black, textured):
                out = stab.stabilize(img)
                self.assertEqual(out.shape, (480, 640, 3))
                self.assertEqual(out.dtype, np.uint8)
        finally:
            stab.clean()

    def test_invalid_inputs_rejected_disabled(self):
        stab = FrameStabilizer(enabled=False)
        try:
            for bad in self._INVALID_SAMPLES:
                with self.assertRaises(ValueError):
                    stab.stabilize(bad)  # type: ignore[arg-type]
                with self.assertRaises(ValueError):
                    validate_bgr_frame(bad)
        finally:
            stab.clean()

    def test_invalid_inputs_rejected_enabled(self):
        stab = FrameStabilizer(enabled=True)
        try:
            for bad in self._INVALID_SAMPLES:
                with self.assertRaises(ValueError):
                    stab.stabilize(bad)  # type: ignore[arg-type]
        finally:
            stab.clean()


class TestExceptionHandlingAndCleanup(unittest.TestCase):
    """8 & 9. Stabilization exception handling and cleanup lifecycle."""

    def test_backend_exception_wrapped_as_stabilization_error(self):
        class BrokenBackend:
            def stabilize(self, frame):
                raise RuntimeError("optical flow failure")

            def clean(self):
                pass

        with patch.object(
            fs_mod, "_create_vidgear_kalman_stabilizer", return_value=BrokenBackend()
        ):
            stab = FrameStabilizer(enabled=True)
            with self.assertRaises(StabilizationError):
                stab.stabilize(_make_textured_frame())
            stab.clean()

    def test_backend_invalid_return_rejected(self):
        for bad_return in (
            None,
            np.zeros((240, 320, 3), dtype=np.uint8),    # wrong shape
            np.zeros((480, 640), dtype=np.uint8),       # wrong ndim
            np.zeros((480, 640, 3), dtype=np.float32),  # wrong dtype
        ):
            class BadReturnBackend:
                def __init__(self, ret):
                    self._ret = ret

                def stabilize(self, frame):
                    return self._ret

                def clean(self):
                    pass

            with patch.object(
                fs_mod,
                "_create_vidgear_kalman_stabilizer",
                return_value=BadReturnBackend(bad_return),
            ):
                stab = FrameStabilizer(enabled=True)
                with self.assertRaises(StabilizationError):
                    stab.stabilize(_make_textured_frame())
                stab.clean()

    def test_cleanup_idempotent_and_blocks_further_calls(self):
        with FrameStabilizer(enabled=True) as stab:
            out = stab.stabilize(_make_textured_frame())
            self.assertEqual(out.shape, (480, 640, 3))
            self.assertTrue(stab.is_initialized)

        self.assertFalse(stab.is_initialized)
        stab.clean()
        stab.close()

        with self.assertRaises(StabilizationError):
            stab.stabilize(_make_textured_frame())


class TestNodeIntegrationSafety(unittest.TestCase):
    """Behavioral safety tests for BEVLaneNode and LaneNode stabilization handling."""

    def test_bev_lane_node_never_publishes_stale_steering_on_stabilizer_failure(self):
        fake_frame = _make_textured_frame(640, 480)
        fake_cap = MagicMock()
        fake_cap.isOpened.return_value = True
        fake_cap.read.return_value = (True, fake_frame)

        with _ros2_environment():
            import bev_lane_node as bln

            importlib.reload(bln)
            with (
                patch.object(bln.cv2, "VideoCapture", return_value=fake_cap),
                patch.object(bln.BEVLaneNode, "_init_csv", lambda self: None),
                patch.object(bln.BEVLaneNode, "_lock_camera_v4l2", lambda self, idx: None),
                patch.object(bln.BEVLaneNode, "_send_imu_off_command", lambda self: None),
            ):
                node = bln.BEVLaneNode()
                try:
                    # Confirm disabled by default
                    self.assertFalse(node.stabilizer.enabled)
                    node.imu_mode_confirmed = True
                    node.prev_steering_error = 0.25

                    steer_msgs = []
                    estop_msgs = []
                    node.pub_steering_error.publish = lambda m: steer_msgs.append(m.data)
                    node.pub_estop.publish = lambda m: estop_msgs.append(m.data)

                    # Simulate enabled stabilizer failing on 11 consecutive ticks
                    node.stabilizer.stabilize = MagicMock(
                        side_effect=StabilizationError("simulated failure")
                    )
                    for _ in range(11):
                        node._timer_callback()

                    self.assertEqual(steer_msgs, [], "Must NOT publish steering on stabilization failure")
                    self.assertEqual(node.consecutive_lost_frames, 11)
                    self.assertEqual(estop_msgs, [True], "Must trigger /pico/estop after >10 failures")
                    self.assertEqual(node.prev_steering_error, 0.25)
                finally:
                    stab_ref = node.stabilizer
                    node.destroy_node()
                    self.assertIsNone(node.stabilizer)
                    self.assertTrue(stab_ref._cleaned)

    def test_lane_node_clears_smoothed_error_on_stabilizer_failure(self):
        fake_frame = _make_textured_frame(640, 480)
        fake_cap = MagicMock()
        fake_cap.isOpened.return_value = True
        fake_cap.read.return_value = (True, fake_frame)

        with _ros2_environment():
            import lane_node as ln

            importlib.reload(ln)
            with patch.object(ln.cv2, "VideoCapture", return_value=fake_cap):
                node = ln.LaneNode()
                try:
                    self.assertFalse(node.stabilizer.enabled)
                    node.smoothed_error = 42.0
                    steer_msgs = []
                    node.pub_steering_error.publish = lambda m: steer_msgs.append(m.data)

                    node.stabilizer.stabilize = MagicMock(
                        side_effect=StabilizationError("simulated failure")
                    )
                    node._timer_callback()

                    self.assertEqual(steer_msgs, [], "Must NOT publish steering on stabilization failure")
                    self.assertIsNone(node.smoothed_error, "Must clear stale smoothed_error")
                finally:
                    stab_ref = node.stabilizer
                    node.destroy_node()
                    self.assertIsNone(node.stabilizer)
                    self.assertTrue(stab_ref._cleaned)


class TestIntegrationArtifacts(unittest.TestCase):
    """Sanity checks on configuration defaults and node syntax."""

    def test_yaml_defaults_disabled_and_kalman(self):
        yaml_path = REPO_ROOT / "config" / "bev_lane_params.yaml"
        text = yaml_path.read_text(encoding="utf-8")
        self.assertIn("stabilization_enabled: false", text)
        self.assertIn('stabilization_mode: "kalman"', text)
        self.assertIn("stabilization_process_noise: 0.004", text)
        self.assertIn("stabilization_measurement_noise: 0.25", text)

    def test_perception_nodes_compile_cleanly(self):
        for node_name in ("frame_stabilizer.py", "bev_lane_node.py", "lane_node.py"):
            py_compile.compile(str(SCRIPT_DIR / node_name), doraise=True)


if __name__ == "__main__":
    unittest.main(verbosity=2)
