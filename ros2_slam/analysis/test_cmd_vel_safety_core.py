import importlib.util
import math
from pathlib import Path
import unittest


ROOT = Path(__file__).resolve().parents[1]
SPEC = importlib.util.spec_from_file_location(
    "cmd_vel_safety_core",
    str(ROOT / "local_nodes" / "cmd_vel_safety_core.py"))
CORE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(CORE)


def core(**overrides):
    values = {
        "max_linear": 0.4,
        "max_angular": 1.0,
        "linear_gain": 1.0,
        "angular_gain": 0.25,
        "command_timeout": 0.2,
        "health_timeout": 0.3,
        "left_polarity": 1,
        "right_polarity": 1,
    }
    values.update(overrides)
    return CORE.CommandSafetyCore(**values)


def healthy(value, stamp=1.0):
    for name in CORE.REQUIRED_HEALTH_STREAMS:
        value.update_health(name, stamp, True)


class CommandSafetyCoreTest(unittest.TestCase):
    def test_starts_disabled_and_requires_health(self):
        value = core()
        value.command(.2, 0.0, 1.0)
        self.assertEqual(value.evaluate(1.0)["reason"], "disabled")
        self.assertTrue(value.enable(1.0))
        result = value.evaluate(1.0)
        self.assertEqual(result["reason"], "unhealthy:odometry")
        self.assertEqual((result["left"], result["right"]), (0.0, 0.0))

    def test_straight_reverse_and_turn_mixing(self):
        value = core()
        healthy(value)
        self.assertTrue(value.enable(1.0))
        value.command(.2, 0.0, 1.0)
        forward = value.evaluate(1.0)
        self.assertAlmostEqual(forward["left"], .2)
        self.assertAlmostEqual(forward["right"], .2)
        value.command(-.2, 0.0, 1.01)
        reverse = value.evaluate(1.01)
        self.assertAlmostEqual(reverse["left"], -.2)
        self.assertAlmostEqual(reverse["right"], -.2)
        value.command(0.0, 1.0, 1.02)
        turn = value.evaluate(1.02)
        self.assertAlmostEqual(turn["left"], -.25)
        self.assertAlmostEqual(turn["right"], .25)

    def test_zero_right_turn_and_combined_curvature(self):
        value = core()
        healthy(value)
        value.enable(1.0)
        value.command(0.0, 0.0, 1.0)
        stopped = value.evaluate(1.0)
        self.assertEqual((stopped["left"], stopped["right"]), (0.0, 0.0))
        value.command(0.0, -1.0, 1.01)
        right_turn = value.evaluate(1.01)
        self.assertAlmostEqual(right_turn["left"], .25)
        self.assertAlmostEqual(right_turn["right"], -.25)
        value.command(.2, .4, 1.02)
        curve = value.evaluate(1.02)
        self.assertAlmostEqual(curve["left"], .1)
        self.assertAlmostEqual(curve["right"], .3)

    def test_polarity_gain_input_and_output_saturation(self):
        value = core(
            linear_gain=3.0, angular_gain=2.0,
            left_polarity=-1, right_polarity=1,
            left_gain=.5, right_gain=1.5, max_output=.7)
        healthy(value)
        value.enable(1.0)
        value.command(99.0, -99.0, 1.0)
        result = value.evaluate(1.0)
        self.assertAlmostEqual(result["left"], -.7)
        self.assertAlmostEqual(result["right"], -.7)

    def test_command_timeout_boundary_and_health_staleness(self):
        value = core()
        healthy(value)
        value.enable(1.0)
        value.command(.2, 0.0, 1.0)
        self.assertTrue(value.evaluate(1.2)["active"])
        self.assertEqual(value.evaluate(1.2000001)["reason"], "command_timeout")
        value.command(.2, 0.0, 1.25)
        self.assertEqual(value.evaluate(1.3000001)["reason"], "stale:odometry")

    def test_health_failure_stops_immediately_despite_rate_limit(self):
        value = core(max_output_delta_per_s=.5)
        healthy(value)
        value.enable(1.0)
        value.command(.4, 0.0, 1.0)
        moving = value.evaluate(1.1)
        self.assertGreater(moving["left"], 0.0)
        value.update_health("scan", 1.11, False)
        stopped = value.evaluate(1.11)
        self.assertEqual(stopped["reason"], "unhealthy:scan")
        self.assertEqual((stopped["left"], stopped["right"]), (0.0, 0.0))

    def test_emergency_stop_is_immediate_and_latched(self):
        value = core(max_output_delta_per_s=.1)
        healthy(value)
        value.enable(1.0)
        value.command(.4, 0.0, 1.0)
        value.evaluate(1.1)
        stopped = value.emergency_stop(1.11)
        self.assertEqual((stopped["left"], stopped["right"]), (0.0, 0.0))
        self.assertEqual(stopped["latched_fault"], "emergency_stop")
        self.assertFalse(value.enable(1.12))
        self.assertTrue(value.clear_fault(1.13))
        self.assertFalse(value.evaluate(1.13)["active"])

    def test_nonfinite_and_clock_regression_latch_faults(self):
        value = core()
        self.assertFalse(value.command(float("nan"), 0.0, 1.0))
        self.assertEqual(value.latched_fault, "invalid_command")
        self.assertTrue(value.clear_fault(2.0))
        self.assertTrue(value.enable(2.0))
        result = value.evaluate(1.9)
        self.assertEqual(result["latched_fault"], "clock_regression")

    def test_health_timestamp_regression_latches_fault(self):
        value = core()
        self.assertTrue(value.update_health("scan", 2.0, True))
        self.assertFalse(value.update_health("scan", 1.9, True))
        self.assertEqual(value.latched_fault, "health_time_regression:scan")
        self.assertFalse(value.enable(2.0))

    def test_rate_limit_and_disable(self):
        value = core(max_output_delta_per_s=.5)
        healthy(value)
        value.enable(1.0)
        value.command(.4, 0.0, 1.0)
        limited = value.evaluate(1.1)
        self.assertAlmostEqual(limited["left"], .05)
        self.assertAlmostEqual(limited["right"], .05)
        stopped = value.disable(1.11, "operator_stop")
        self.assertEqual(stopped["reason"], "operator_stop")
        self.assertEqual((stopped["left"], stopped["right"]), (0.0, 0.0))

    def test_future_health_and_command_stamps_stop(self):
        value = core()
        healthy(value, stamp=2.0)
        value.enable(1.0)
        value.command(.1, 0.0, 1.0)
        self.assertEqual(
            value.evaluate(1.0)["reason"], "future_health_stamp:odometry")
        value = core()
        healthy(value, stamp=1.0)
        value.enable(1.0)
        value.command(.1, 0.0, 2.0)
        self.assertEqual(
            value.evaluate(1.0)["latched_fault"], "future_command_stamp")

    def test_configuration_rejects_unbounded_values(self):
        with self.assertRaises(ValueError):
            core(command_timeout=0.0)
        with self.assertRaises(ValueError):
            core(max_linear=float("inf"))
        with self.assertRaises(ValueError):
            core(left_polarity=0)

    def test_unknown_or_invalid_health_is_rejected(self):
        value = core()
        with self.assertRaises(ValueError):
            value.update_health("camera", 1.0, True)
        self.assertFalse(value.update_health("scan", math.inf, True))
        self.assertEqual(value.latched_fault, "invalid_health_stamp:scan")


if __name__ == "__main__":
    unittest.main()
