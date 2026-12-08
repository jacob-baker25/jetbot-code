import unittest

from analyze_measured_wall import (
    line_fit, normalize_protocol_results, pass_summary)


class MeasuredWallAnalysisTest(unittest.TestCase):
    def test_line_fit_recovers_wall_angle_and_residual(self):
        points = [(value, -0.9 + 0.01 * value)
                  for value in (0.0, .5, 1.0, 1.5)]
        fit = line_fit(points)
        self.assertAlmostEqual(fit["slope"], .01, places=9)
        self.assertAlmostEqual(fit["rms_residual_m"], 0.0, places=9)

    def test_pass_summary_uses_per_stop_distances(self):
        rows = [{"wall_distance_m": value} for value in (.90, .92, .91)]
        result = pass_summary(rows, .9144)
        self.assertAlmostEqual(result["median_wall_distance_m"], .91)
        self.assertAlmostEqual(result["median_error_m"], -.0044)

    def test_valid_thirteen_checkpoint_protocol_needs_no_normalization(self):
        value = {"checkpoints": [{"label": str(index)}
                                  for index in range(13)]}
        normalized, evidence = normalize_protocol_results(value)
        self.assertIs(normalized, value)
        self.assertIsNone(evidence)


if __name__ == "__main__":
    unittest.main()
