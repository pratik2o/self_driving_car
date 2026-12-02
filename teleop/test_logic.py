#!/usr/bin/env python3
"""
test_logic.py - Unit test suite for teleop_logic.py.

Runs 100% offline with zero dependencies on ROS 2 or hardware.
Tests:
1. Starts disarmed
2. Cannot arm with throttle not zero
3. Clean arming at zero throttle
4. Mode switching (MANUAL, AUTO, ESTOP)
5. ESTOP forces disarm and latches until arm switch toggled
6. Communication timeout disarms and sets failsafe
7. Speed ceiling clamp (LOW, MED, HIGH)
8. Deadband filtering and smooth rescaling
9. Sequence number out-of-order rejection
"""

import os
import sys
import unittest

# Ensure teleop directory is in Python path regardless of execution directory
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from teleop_logic import TeleopLogic, apply_deadband


class TestTeleopLogic(unittest.TestCase):
    def setUp(self):
        self.config = {
            "steer_axis": 0,
            "throttle_axis": 1,
            "invert_throttle": True,
            "invert_steer": False,
            "deadband": 0.05,
            "switch_threshold_low": -0.33,
            "switch_threshold_high": 0.33,
            "arm_switch": {"type": "axis", "index": 4, "invert": False},
            "mode_switch": {
                "type": "axis",
                "index": 5,
                "positions": {"pos0": "MANUAL", "pos1": "AUTO", "pos2": "ESTOP"},
            },
            "speed_switch": {
                "type": "axis",
                "index": 6,
                "positions": {"pos0": "LOW", "pos1": "MED", "pos2": "HIGH"},
            },
            "estop_switch": {"enabled": True, "type": "button", "index": 0},
        }
        self.params = {
            "packet_timeout": 0.3,
            "max_linear_low": 0.25,
            "max_linear_med": 0.50,
            "max_linear_high": 1.00,
            "auto_speed": 25.0,
        }
        self.logic = TeleopLogic(self.config, self.params)

    def test_starts_disarmed(self):
        """1. Verify system initializes in DISARMED state."""
        self.assertFalse(self.logic.is_armed)
        self.assertFalse(self.logic.estop_latched)

    def test_cannot_arm_with_throttle_not_zero(self):
        """2. Cannot arm if throttle is non-zero (outside deadband)."""
        # Axes: [steer=0, throttle=-0.5 (inverted -> +0.5), 0, 0, arm=1.0 (ON), mode=-1.0 (MANUAL), speed=-1.0 (LOW)]
        axes = [0.0, -0.5, 0.0, 0.0, 1.0, -1.0, -1.0]
        buttons = [0]

        res = self.logic.process_packet(seq=1, axes=axes, buttons=buttons, current_time=100.0)
        self.assertFalse(res["armed"], "Should NOT arm when throttle is non-zero!")
        self.assertFalse(self.logic.is_armed)

    def test_clean_arming_at_zero_throttle(self):
        """3. Arms successfully when throttle is zero and arm switch is ON."""
        # Throttle at 0.0 (inside deadband)
        axes = [0.0, 0.0, 0.0, 0.0, 1.0, -1.0, -1.0]
        buttons = [0]

        res = self.logic.process_packet(seq=1, axes=axes, buttons=buttons, current_time=100.0)
        self.assertTrue(res["armed"])
        self.assertTrue(self.logic.is_armed)
        self.assertEqual(res["mode"], "MANUAL")
        self.assertTrue(res["publish_cmd_vel"])

    def test_estop_forces_disarm_and_needs_toggle(self):
        """4. ESTOP forces instant disarm and requires arm switch toggle OFF then ON to re-arm."""
        # First arm safely
        axes_arm = [0.0, 0.0, 0.0, 0.0, 1.0, -1.0, -1.0]  # Arm ON, Manual, Low speed
        self.logic.process_packet(seq=1, axes=axes_arm, buttons=[0], current_time=100.0)
        self.assertTrue(self.logic.is_armed)

        # Trigger ESTOP button
        res_estop = self.logic.process_packet(seq=2, axes=axes_arm, buttons=[1], current_time=100.1)
        self.assertFalse(res_estop["armed"], "ESTOP button must immediately disarm!")
        self.assertTrue(res_estop["publish_estop"])
        self.assertFalse(self.logic.is_armed)
        self.assertTrue(self.logic.estop_latched)

        # Release ESTOP button, but keep arm switch ON: MUST REMAIN DISARMED
        res_released = self.logic.process_packet(seq=3, axes=axes_arm, buttons=[0], current_time=100.2)
        self.assertFalse(res_released["armed"], "Must NOT auto-rearm without arm switch toggle!")
        self.assertTrue(self.logic.estop_latched)

        # Toggle arm switch OFF
        axes_disarm_sw = [0.0, 0.0, 0.0, 0.0, -1.0, -1.0, -1.0]  # Arm OFF (axis 4 = -1.0)
        res_toggle_off = self.logic.process_packet(seq=4, axes=axes_disarm_sw, buttons=[0], current_time=100.3)
        self.assertFalse(res_toggle_off["armed"])
        self.assertFalse(self.logic.estop_latched, "Switching arm switch OFF clears ESTOP latch.")

        # Toggle arm switch back ON (with zero throttle): SHOULD NOW RE-ARM
        res_rearm = self.logic.process_packet(seq=5, axes=axes_arm, buttons=[0], current_time=100.4)
        self.assertTrue(res_rearm["armed"], "Should successfully re-arm after arm switch toggle!")
        self.assertTrue(self.logic.is_armed)

    def test_mode_switch_estop_position(self):
        """5. 3-position mode switch at ESTOP position forces disarm."""
        # Arm safely
        axes_arm = [0.0, 0.0, 0.0, 0.0, 1.0, -1.0, -1.0]
        self.logic.process_packet(seq=1, axes=axes_arm, buttons=[0], current_time=100.0)
        self.assertTrue(self.logic.is_armed)

        # Move mode switch to ESTOP position (axis 5 = +1.0)
        axes_mode_estop = [0.0, 0.0, 0.0, 0.0, 1.0, 1.0, -1.0]
        res = self.logic.process_packet(seq=2, axes=axes_mode_estop, buttons=[0], current_time=100.1)
        self.assertFalse(res["armed"])
        self.assertEqual(res["mode"], "ESTOP")
        self.assertTrue(res["publish_estop"])

    def test_auto_mode_transitions(self):
        """6. AUTO mode suppresses /cmd_vel and signals PID start/stop."""
        # Arm in MANUAL
        axes_man = [0.0, 0.0, 0.0, 0.0, 1.0, -1.0, -1.0]
        self.logic.process_packet(seq=1, axes=axes_man, buttons=[0], current_time=100.0)

        # Transition to AUTO (axis 5 = 0.0 -> pos1: AUTO)
        axes_auto = [0.0, 0.0, 0.0, 0.0, 1.0, 0.0, -1.0]
        res_auto = self.logic.process_packet(seq=2, axes=axes_auto, buttons=[0], current_time=100.1)
        self.assertTrue(res_auto["armed"])
        self.assertEqual(res_auto["mode"], "AUTO")
        self.assertFalse(res_auto["publish_cmd_vel"], "AUTO mode must NOT publish /cmd_vel!")
        self.assertTrue(res_auto["publish_pid_start"], "Must signal PID start on entry to AUTO!")

        # While remaining in AUTO, do not repeat publish_pid_start
        res_auto_steady = self.logic.process_packet(seq=3, axes=axes_auto, buttons=[0], current_time=100.2)
        self.assertFalse(res_auto_steady["publish_pid_start"])

        # Switch back to MANUAL
        res_back_man = self.logic.process_packet(seq=4, axes=axes_man, buttons=[0], current_time=100.3)
        self.assertEqual(res_back_man["mode"], "MANUAL")
        self.assertTrue(res_back_man["publish_pid_stop"], "Must signal PID stop when leaving AUTO!")
        self.assertTrue(res_back_man["publish_cmd_vel"])

    def test_timeout_disarms(self):
        """7. Communication timeout marks logic timed out and disarms."""
        axes_arm = [0.0, 0.0, 0.0, 0.0, 1.0, -1.0, -1.0]
        self.logic.process_packet(seq=1, axes=axes_arm, buttons=[0], current_time=100.0)
        self.assertTrue(self.logic.is_armed)

        # Check timeout after 0.1s (timeout is 0.3s)
        t_ok = self.logic.check_timeout(current_time=100.1)
        self.assertFalse(t_ok["timed_out"])
        self.assertTrue(self.logic.is_armed)

        # Check timeout after 0.35s elapsed
        t_fail = self.logic.check_timeout(current_time=100.35)
        self.assertTrue(t_fail["timed_out"])
        self.assertTrue(t_fail["newly_timed_out"])
        self.assertFalse(self.logic.is_armed, "Timeout must disarm vehicle!")

        # Check second time: newly_timed_out should be False (logging only once)
        t_again = self.logic.check_timeout(current_time=100.40)
        self.assertTrue(t_again["timed_out"])
        self.assertFalse(t_again["newly_timed_out"])

    def test_speed_clamp(self):
        """8. Speed ceilings clamp output properly based on 3-position speed switch."""
        # Arm
        axes_base = [0.0, 0.0, 0.0, 0.0, 1.0, -1.0, -1.0]
        self.logic.process_packet(seq=1, axes=axes_base, buttons=[0], current_time=100.0)

        # Full throttle forward: raw stick is -1.0 (inverted -> +1.0)
        # Position 0: LOW (0.25)
        axes_low = [0.0, -1.0, 0.0, 0.0, 1.0, -1.0, -1.0]
        res_low = self.logic.process_packet(seq=2, axes=axes_low, buttons=[0], current_time=100.1)
        self.assertAlmostEqual(res_low["throttle"], 0.25, places=2)

        # Position 1: MED (0.50, axis 6 = 0.0)
        axes_med = [0.0, -1.0, 0.0, 0.0, 1.0, -1.0, 0.0]
        res_med = self.logic.process_packet(seq=3, axes=axes_med, buttons=[0], current_time=100.2)
        self.assertAlmostEqual(res_med["throttle"], 0.50, places=2)

        # Position 2: HIGH (1.00, axis 6 = +1.0)
        axes_high = [0.0, -1.0, 0.0, 0.0, 1.0, -1.0, 1.0]
        res_high = self.logic.process_packet(seq=4, axes=axes_high, buttons=[0], current_time=100.3)
        self.assertAlmostEqual(res_high["throttle"], 1.00, places=2)

    def test_deadband(self):
        """9. Deadband zeroes small inputs and smoothly rescales outer values."""
        self.assertEqual(apply_deadband(0.02, deadband=0.05), 0.0)
        self.assertEqual(apply_deadband(-0.049, deadband=0.05), 0.0)
        self.assertEqual(apply_deadband(0.05, deadband=0.05), 0.0)

        # At max input (+1.0 and -1.0), output is exactly ±1.0
        self.assertAlmostEqual(apply_deadband(1.0, deadband=0.05), 1.0, places=4)
        self.assertAlmostEqual(apply_deadband(-1.0, deadband=0.05), -1.0, places=4)

        # Smooth scaling just above deadband
        res = apply_deadband(0.10, deadband=0.05)
        expected = (0.10 - 0.05) / (1.0 - 0.05)
        self.assertAlmostEqual(res, expected, places=4)

    def test_out_of_order_seq_rejected(self):
        """10. Out-of-order and duplicate packets are rejected."""
        axes = [0.0, 0.0, 0.0, 0.0, 1.0, -1.0, -1.0]
        res1 = self.logic.process_packet(seq=10, axes=axes, buttons=[0], current_time=100.0)
        self.assertTrue(res1["valid"])

        # Duplicate seq 10
        res_dup = self.logic.process_packet(seq=10, axes=axes, buttons=[0], current_time=100.1)
        self.assertFalse(res_dup["valid"])
        self.assertEqual(res_dup["reason"], "out_of_order")

        # Older seq 9
        res_old = self.logic.process_packet(seq=9, axes=axes, buttons=[0], current_time=100.2)
        self.assertFalse(res_old["valid"])
        self.assertEqual(res_old["reason"], "out_of_order")

        # Newer seq 11
        res_new = self.logic.process_packet(seq=11, axes=axes, buttons=[0], current_time=100.3)
        self.assertTrue(res_new["valid"])


if __name__ == "__main__":
    unittest.main()
