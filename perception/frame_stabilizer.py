#!/usr/bin/env python3
"""
frame_stabilizer.py - Reusable real-time video stabilization wrapper around VidGear.

Pure computer-vision / NumPy module with zero ROS 2 dependencies.
Supports pass-through mode when disabled (without requiring VidGear to be
installed) and VidGear's zero-latency Kalman stabilizer (`StabilizerMode.KALMAN`)
when enabled.
"""

from __future__ import annotations

import math
import numbers
from typing import Any, Optional, Tuple

import numpy as np

SUPPORTED_MODES = ("kalman",)
SUPPORTED_BORDER_TYPES = ("black", "reflect", "reflect_101", "replicate", "wrap")


class StabilizationError(RuntimeError):
    """Raised when stabilizer initialization or frame processing fails."""


def validate_bgr_frame(frame: Any) -> Tuple[int, int]:
    """Validate that *frame* is a non-empty 3-channel uint8 BGR NumPy array.

    Returns
    -------
    (height, width) of the validated frame.

    Raises
    ------
    ValueError
        If *frame* is None, not an ndarray, not 3-channel BGR, empty, or not uint8.
    """
    if frame is None:
        raise ValueError("Input frame is None.")
    if not isinstance(frame, np.ndarray):
        raise ValueError(
            f"Input frame must be a numpy.ndarray, got {type(frame).__name__}."
        )
    if frame.ndim != 3:
        raise ValueError(
            f"Input frame must be 3-dimensional (H, W, 3) BGR, got shape {frame.shape}."
        )
    height, width, channels = frame.shape
    if height <= 0 or width <= 0:
        raise ValueError(
            f"Input frame dimensions must be positive, got shape {frame.shape}."
        )
    if channels != 3:
        raise ValueError(
            f"Input frame must have 3 BGR channels, got {channels} channels (shape {frame.shape})."
        )
    if frame.dtype != np.uint8:
        raise ValueError(
            f"Input frame dtype must be uint8, got {frame.dtype}."
        )
    return height, width


def _validate_positive_float(name: str, value: Any) -> float:
    """Validate that *value* is a finite positive real number (excluding bool)."""
    if isinstance(value, bool) or not isinstance(value, numbers.Real):
        raise ValueError(
            f"Parameter '{name}' must be a positive finite number, got {value!r}."
        )
    val = float(value)
    if not math.isfinite(val) or val <= 0.0:
        raise ValueError(
            f"Parameter '{name}' must be a positive finite number, got {value!r}."
        )
    return val


def _create_vidgear_kalman_stabilizer(
    process_noise: float,
    measurement_noise: float,
    border_type: str,
    logging: bool,
):
    """Import VidGear and construct a zero-latency Kalman stabilizer."""
    from vidgear.gears.stabilizer import Stabilizer, StabilizerMode

    if not hasattr(StabilizerMode, "KALMAN"):
        raise StabilizationError(
            "Installed vidgear package does not expose StabilizerMode.KALMAN."
        )

    return Stabilizer(
        mode=StabilizerMode.KALMAN,
        process_noise=process_noise,
        measurement_noise=measurement_noise,
        border_type=border_type,
        border_size=0,
        crop_n_zoom=False,
        logging=logging,
    )


class FrameStabilizer:
    """Stateful single-instance wrapper for optional VidGear Kalman stabilization.

    When *enabled* is False, no VidGear imports occur and valid BGR frames are
    returned unchanged without copying. When *enabled* is True, a single
    ``StabilizerMode.KALMAN`` instance is created at initialization and reused
    across frames.
    """

    def __init__(
        self,
        enabled: bool = False,
        mode: str = "kalman",
        process_noise: float = 0.004,
        measurement_noise: float = 0.25,
        *,
        border_type: str = "black",
        logging: bool = False,
    ) -> None:
        if not isinstance(enabled, bool):
            raise ValueError(
                f"Parameter 'enabled' must be a bool, got {type(enabled).__name__}."
            )
        if not isinstance(mode, str):
            raise ValueError(
                f"Parameter 'mode' must be a string, got {type(mode).__name__}."
            )
        if not isinstance(border_type, str):
            raise ValueError(
                f"Parameter 'border_type' must be a string, got {type(border_type).__name__}."
            )
        if not isinstance(logging, bool):
            raise ValueError(
                f"Parameter 'logging' must be a bool, got {type(logging).__name__}."
            )

        normalized_mode = mode.strip().lower()
        if normalized_mode == "asw":
            raise ValueError(
                "Stabilization mode 'asw' is unsupported for real-time vehicle control: "
                "ASW buffers future frames and adds multi-frame latency. Use 'kalman'."
            )
        if normalized_mode not in SUPPORTED_MODES:
            raise ValueError(
                f"Unsupported stabilization mode {mode!r}. Supported modes: {SUPPORTED_MODES}."
            )

        normalized_border = border_type.strip().lower()
        if normalized_border not in SUPPORTED_BORDER_TYPES:
            raise ValueError(
                f"Unsupported border_type {border_type!r}. "
                f"Supported types: {SUPPORTED_BORDER_TYPES}."
            )

        self.enabled: bool = enabled
        self.mode: str = normalized_mode
        self.process_noise: float = _validate_positive_float("process_noise", process_noise)
        self.measurement_noise: float = _validate_positive_float(
            "measurement_noise", measurement_noise
        )
        self.border_type: str = normalized_border
        self.logging: bool = logging

        self._stabilizer: Any = None
        self._expected_shape: Optional[Tuple[int, int, int]] = None
        self._frames_processed: int = 0
        self._cleaned: bool = False

        if self.enabled:
            self._initialize_stabilizer()

    def _initialize_stabilizer(self) -> None:
        """Initialize the underlying VidGear Kalman stabilizer once."""
        if self._stabilizer is not None:
            return
        try:
            stabilizer = _create_vidgear_kalman_stabilizer(
                process_noise=self.process_noise,
                measurement_noise=self.measurement_noise,
                border_type=self.border_type,
                logging=self.logging,
            )
        except StabilizationError:
            raise
        except Exception as exc:
            raise StabilizationError(
                f"Failed to initialize VidGear Kalman stabilizer "
                f"(mode={self.mode!r}, process_noise={self.process_noise}, "
                f"measurement_noise={self.measurement_noise}): {exc}"
            ) from exc

        if stabilizer is None:
            raise StabilizationError(
                "VidGear stabilizer factory returned None during initialization."
            )
        self._stabilizer = stabilizer

    @property
    def frames_processed(self) -> int:
        """Number of frames successfully processed since initialization."""
        return self._frames_processed

    @property
    def is_initialized(self) -> bool:
        """True if stabilization is enabled and the backend instance is active."""
        return self._stabilizer is not None and not self._cleaned

    def stabilize(self, frame: np.ndarray) -> np.ndarray:
        """Process a single BGR frame and return a validated BGR frame.

        When stabilization is disabled, returns *frame* directly without copying.
        """
        if self._cleaned:
            raise StabilizationError(
                "FrameStabilizer has been cleaned up and cannot process frames."
            )

        validate_bgr_frame(frame)

        if self._expected_shape is None:
            self._expected_shape = frame.shape
        elif frame.shape != self._expected_shape:
            raise ValueError(
                f"Input frame shape {frame.shape} does not match expected "
                f"stream shape {self._expected_shape}."
            )

        if not self.enabled:
            self._frames_processed += 1
            return frame

        if self._stabilizer is None:
            raise StabilizationError(
                "FrameStabilizer is enabled but the backend stabilizer is not initialized."
            )

        try:
            stabilized = self._stabilizer.stabilize(frame)
        except Exception as exc:
            raise StabilizationError(
                f"VidGear Kalman stabilization failed on frame #{self._frames_processed + 1} "
                f"(shape={frame.shape}): {exc}"
            ) from exc

        if stabilized is None:
            raise StabilizationError(
                f"VidGear Kalman stabilizer returned None on frame #{self._frames_processed + 1}; "
                "refusing to drop or buffer frame silently."
            )

        try:
            validate_bgr_frame(stabilized)
        except ValueError as exc:
            raise StabilizationError(
                f"VidGear Kalman stabilizer returned invalid frame: {exc}"
            ) from exc

        if stabilized.shape != frame.shape:
            raise StabilizationError(
                f"Stabilized output shape {stabilized.shape} does not match "
                f"input frame shape {frame.shape}."
            )

        self._frames_processed += 1
        return stabilized

    def clean(self) -> None:
        """Release stabilizer resources cleanly. Safe to call multiple times."""
        if self._stabilizer is not None:
            try:
                self._stabilizer.clean()
            finally:
                self._stabilizer = None
        self._expected_shape = None
        self._cleaned = True

    def close(self) -> None:
        """Alias for :meth:`clean`."""
        self.clean()

    def __enter__(self) -> "FrameStabilizer":
        return self

    def __exit__(self, exc_type, exc_val, exc_tb) -> None:
        self.clean()
