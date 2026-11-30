import importlib.util
from pathlib import Path
import sys
import unittest


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "analysis"))
spec = importlib.util.spec_from_file_location(
    "analyze_wheel_velocity",
    str(ROOT / "analysis" / "analyze_wheel_velocity.py"))
analysis = importlib.util.module_from_spec(spec)
spec.loader.exec_module(analysis)


def frame(sequence, stamp, left, right):
    return {
        "version": 1,
        "sequence": sequence,
        "receipt_unix": stamp,
        "motor": {
            "left_velocity_ticks": left,
            "right_velocity_ticks": right,
        },
    }


def checkpoint(index, stamp):
    return {
        "index": index,
        "label": "checkpoint_{}".format(index),
        "time_unix": stamp,
    }


class WheelVelocityAnalysisTest(unittest.TestCase):
    def test_linear_integration_clips_checkpoint_boundaries(self):
        frames = [frame(1, 0.0, 0, 0), frame(2, 1.0, 10, 10),
                  frame(3, 2.0, 10, 10), frame(4, 3.0, 0, 0)]
        value, samples, gap = analysis.integrate_linear(
            frames, 0.5, 2.5,
            lambda row: row["motor"]["left_velocity_ticks"])
        self.assertAlmostEqual(value, 17.5)
        self.assertEqual(samples, 3)
        self.assertEqual(gap, 1.0)

    def test_segment_integration_and_scale_fit(self):
        frames = [frame(1, 0.0, 0, 0), frame(2, 1.0, -10, -10),
                  frame(3, 2.0, 0, 0), frame(4, 3.0, 10, 10),
                  frame(5, 4.0, 0, 0)]
        results = {"checkpoints": [checkpoint(0, 0.0),
                                    checkpoint(1, 2.0),
                                    checkpoint(2, 4.0)]}
        integrated = analysis.integrate_segments(results, frames)
        self.assertAlmostEqual(integrated["segments"][0]["mean_tick_seconds"], -10)
        self.assertAlmostEqual(integrated["segments"][1]["mean_tick_seconds"], 10)
        calibration = analysis.fit_scale(
            integrated["segments"], [0.0, 1.0, 0.0])
        self.assertAlmostEqual(
            calibration["meters_per_tick_second"], -0.1)
        self.assertAlmostEqual(
            calibration["directional_scale_estimates"]["positive"]
            ["meters_per_tick_second"], -0.1)
        self.assertAlmostEqual(
            calibration["directional_scale_estimates"]["negative"]
            ["meters_per_tick_second"], -0.1)
        self.assertEqual(len(calibration["leave_one_segment_out"]), 2)
        self.assertTrue(all(
            row["absolute_error_m"] == 0.0
            for row in calibration["leave_one_segment_out"]))
        qualification = analysis.evaluate(
            integrated, [0.0, 1.0, 0.0], -0.1)
        self.assertTrue(qualification["passed"])

    def test_validation_rejects_distance_and_wheel_disagreement(self):
        integrated = {
            "positions": [
                {"index": 0, "label": "start", "mean_tick_seconds": 0.0},
                {"index": 1, "label": "end", "mean_tick_seconds": -8.0},
            ],
            "segments": [{
                "from": "start", "to": "end", "duration_s": 1.0,
                "left_tick_seconds": -5.0, "right_tick_seconds": -11.0,
                "mean_tick_seconds": -8.0,
                "right_minus_left_tick_seconds": -6.0,
                "integration_intervals": 1, "maximum_receipt_gap_s": 0.02,
            }],
        }
        qualification = analysis.evaluate(
            integrated, [0.0, 1.0], -0.1,
            maximum_wheel_disagreement_m=0.05)
        self.assertFalse(qualification["position_passed"])
        self.assertFalse(qualification["wheel_agreement_passed"])
        self.assertFalse(qualification["passed"])


if __name__ == "__main__":
    unittest.main()
