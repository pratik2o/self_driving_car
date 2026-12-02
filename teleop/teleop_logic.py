"""
teleop_logic.py - Pure logic engine for RadioMaster / EdgeTX UDP teleoperation.

Decoupled from ROS 2 and hardware for 100% offline unit-testability.
Handles:
- Stick deadband filtering & scaling
- Axis & switch discretization
- Safety arming state machine (zero-throttle check, ESTOP lockout)
- Timeout detection & failsafe transitions
"""

import time
from typing import Any, Dict, List, Optional, Tuple


def apply_deadband(val: float, deadband: float = 0.05) -> float:
    """
    Applies deadband to a normalized axis value [-1.0, 1.0].
    Values within [-deadband, deadband] return 0.0.
    Values outside are smoothly rescaled to [0.0, 1.0] or [-1.0, 0.0].
    """
    if abs(val) <= deadband:
        return 0.0
    sign = 1.0 if val > 0 else -1.0
    scaled = (abs(val) - deadband) / (1.0 - deadband)
    return sign * max(0.0, min(1.0, scaled))


class TeleopLogic:
    def __init__(self, config: Dict[str, Any], params: Optional[Dict[str, Any]] = None):
        """
        Initialize the teleop logic engine.
        :param config: Mapping dict loaded from teleop_map.yaml.
        :param params: Optional parameters overriding defaults (timeouts, speed limits).
        """
        self.config = config or {}
        params = params or {}

        # Configurable parameters
        self.deadband = float(self.config.get("deadband", 0.05))
        self.packet_timeout = float(params.get("packet_timeout", 0.3))
        self.max_linear_low = float(params.get("max_linear_low", 0.25))
        self.max_linear_med = float(params.get("max_linear_med", 0.50))
        self.max_linear_high = float(params.get("max_linear_high", 1.00))
        self.auto_speed = float(params.get("auto_speed", 25.0))

        # Channel mapping settings
        self.steer_axis = int(self.config.get("steer_axis", 0))
        self.throttle_axis = int(self.config.get("throttle_axis", 1))
        self.invert_throttle = bool(self.config.get("invert_throttle", True))
        self.invert_steer = bool(self.config.get("invert_steer", False))

        self.thresh_low = float(self.config.get("switch_threshold_low", -0.33))
        self.thresh_high = float(self.config.get("switch_threshold_high", 0.33))

        self.arm_cfg = self.config.get("arm_switch", {"type": "axis", "index": 4})
        self.mode_cfg = self.config.get("mode_switch", {
            "type": "axis", "index": 5,
            "positions": {"pos0": "MANUAL", "pos1": "AUTO", "pos2": "ESTOP"}
        })
        self.speed_cfg = self.config.get("speed_switch", {
            "type": "axis", "index": 6,
            "positions": {"pos0": "LOW", "pos1": "MED", "pos2": "HIGH"}
        })
        self.estop_cfg = self.config.get("estop_switch", {"enabled": True, "type": "button", "index": 0})

        # Internal state
        self.is_armed = False
        self.estop_latched = False  # Set when ESTOP occurs; requires arm switch toggle to clear
        self.current_mode = "MANUAL"
        self.current_speed_mode = "LOW"
        self.last_packet_time = 0.0
        self.is_timed_out = False
        self.last_seq = -1

    def _read_axis(self, axes: List[float], index: int, invert: bool = False) -> float:
        if index < 0 or index >= len(axes):
            return 0.0
        val = max(-1.0, min(1.0, float(axes[index])))
        return -val if invert else val

    def _read_switch_2pos(self, axes: List[float], buttons: List[int], cfg: Dict[str, Any]) -> bool:
        stype = cfg.get("type", "axis").lower()
        idx = int(cfg.get("index", 0))
        invert = bool(cfg.get("invert", False))

        if stype == "button":
            if idx < 0 or idx >= len(buttons):
                raw = 0
            else:
                raw = buttons[idx]
            is_on = (raw != 0)
        else:
            val = self._read_axis(axes, idx, False)
            is_on = (val > 0.0)

        return not is_on if invert else is_on

    def _read_switch_3pos(self, axes: List[float], buttons: List[int], cfg: Dict[str, Any]) -> str:
        idx = int(cfg.get("index", 0))
        val = self._read_axis(axes, idx, False)
        positions = cfg.get("positions", {"pos0": "POS0", "pos1": "POS1", "pos2": "POS2"})

        if val <= self.thresh_low:
            return positions.get("pos0", "POS0")
        elif val >= self.thresh_high:
            return positions.get("pos2", "POS2")
        else:
            return positions.get("pos1", "POS1")

    def _read_dedicated_estop(self, axes: List[float], buttons: List[int]) -> bool:
        if not self.estop_cfg.get("enabled", False):
            return False
        stype = self.estop_cfg.get("type", "button").lower()
        idx = int(self.estop_cfg.get("index", 0))
        if stype == "axis":
            val = self._read_axis(axes, idx, False)
            return val > 0.0
        else:
            if idx < 0 or idx >= len(buttons):
                return False
            return buttons[idx] != 0

    def process_packet(
        self,
        seq: int,
        axes: List[float],
        buttons: List[int],
        current_time: Optional[float] = None
    ) -> Dict[str, Any]:
        """
        Process a validated incoming packet and update internal state.
        Returns a dict describing actions/commands.
        """
        if current_time is None:
            current_time = time.time()

        # Reject out-of-order sequence numbers (accounting for 32-bit wrap)
        if self.last_seq >= 0:
            diff = (seq - self.last_seq) & 0x7FFFFFFF
            if diff > 0x40000000 or diff == 0:
                # Duplicate or out of order
                return {"valid": False, "reason": "out_of_order"}

        self.last_seq = seq
        self.last_packet_time = current_time
        was_timed_out = self.is_timed_out
        self.is_timed_out = False

        # Read controls
        arm_sw = self._read_switch_2pos(axes, buttons, self.arm_cfg)
        mode_sw = self._read_switch_3pos(axes, buttons, self.mode_cfg)
        speed_sw = self._read_switch_3pos(axes, buttons, self.speed_cfg)
        btn_estop = self._read_dedicated_estop(axes, buttons)

        raw_throttle = self._read_axis(axes, self.throttle_axis, self.invert_throttle)
        raw_steer = self._read_axis(axes, self.steer_axis, self.invert_steer)

        throttle_in_deadband = (abs(raw_throttle) <= self.deadband)
        throttle_val = apply_deadband(raw_throttle, self.deadband)
        steer_val = apply_deadband(raw_steer, self.deadband)

        # Check ESTOP conditions
        estop_condition = (mode_sw == "ESTOP") or btn_estop

        # Track state transitions for logging
        old_armed = self.is_armed
        old_mode = self.current_mode
        old_speed_mode = self.current_speed_mode

        # If arm switch is switched OFF, release the latch lockout
        if not arm_sw:
            self.estop_latched = False

        if estop_condition:
            self.is_armed = False
            self.estop_latched = True
        elif not arm_sw:
            self.is_armed = False
        else:
            # Arm switch is ON. Can we arm?
            # Must not be latched by previous ESTOP, and throttle must be centered at zero
            if not self.is_armed:
                if not self.estop_latched and throttle_in_deadband:
                    self.is_armed = True

        self.current_mode = mode_sw
        self.current_speed_mode = speed_sw

        # Resolve speed ceiling
        if self.current_speed_mode == "LOW":
            speed_ceiling = self.max_linear_low
        elif self.current_speed_mode == "MED":
            speed_ceiling = self.max_linear_med
        else:
            speed_ceiling = self.max_linear_high

        # Compute output commands
        cmd_linear = 0.0
        cmd_angular = 0.0
        publish_cmd_vel = False
        publish_estop = False
        publish_pid_start = False
        publish_pid_stop = False

        if estop_condition:
            publish_estop = True

        if self.is_armed:
            if self.current_mode == "MANUAL":
                publish_cmd_vel = True
                cmd_linear = max(-1.0, min(1.0, throttle_val * speed_ceiling))
                cmd_angular = max(-1.0, min(1.0, steer_val))
            elif self.current_mode == "AUTO":
                publish_cmd_vel = False
                # If just transitioned into AUTO while armed, request PID start
                if old_mode != "AUTO" or not old_armed:
                    publish_pid_start = True
            elif self.current_mode == "ESTOP":
                publish_estop = True
        else:
            # When leaving AUTO or disarming from AUTO, request PID stop
            if old_armed and old_mode == "AUTO":
                publish_pid_stop = True

        # Check if leaving AUTO mode
        if old_mode == "AUTO" and self.current_mode != "AUTO":
            publish_pid_stop = True

        return {
            "valid": True,
            "armed": self.is_armed,
            "mode": self.current_mode,
            "speed_mode": self.current_speed_mode,
            "speed_ceiling": speed_ceiling,
            "throttle": round(cmd_linear, 4),
            "steer": round(cmd_angular, 4),
            "publish_cmd_vel": publish_cmd_vel,
            "publish_estop": publish_estop,
            "publish_pid_start": publish_pid_start,
            "publish_pid_stop": publish_pid_stop,
            "state_changed": (
                (self.is_armed != old_armed) or
                (self.current_mode != old_mode) or
                (self.current_speed_mode != old_speed_mode) or
                was_timed_out
            ),
            "old_armed": old_armed,
            "old_mode": old_mode,
            "old_speed_mode": old_speed_mode,
            "recovered_from_timeout": was_timed_out,
        }

    def check_timeout(self, current_time: Optional[float] = None) -> Dict[str, Any]:
        """
        Check if packets have timed out.
        Returns a dict indicating if a timeout event occurred.
        """
        if current_time is None:
            current_time = time.time()

        if self.last_packet_time == 0.0:
            return {"timed_out": False, "newly_timed_out": False}

        elapsed = current_time - self.last_packet_time
        if elapsed > self.packet_timeout:
            newly_timed_out = not self.is_timed_out
            was_armed = self.is_armed

            self.is_timed_out = True
            self.is_armed = False
            # Timeout forces ESTOP latch so radio must be cycled
            self.estop_latched = True

            return {
                "timed_out": True,
                "newly_timed_out": newly_timed_out,
                "was_armed": was_armed,
                "elapsed": elapsed,
            }

        return {"timed_out": False, "newly_timed_out": False}

