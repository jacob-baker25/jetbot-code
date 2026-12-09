import pathlib
import unittest


ROOT = pathlib.Path(__file__).resolve().parents[1]


class YawZeroLRouteReplaysWrapperTest(unittest.TestCase):

    def setUp(self):
        self.source = (ROOT / "run_yaw0_lroute_replays.sh").read_text(
            encoding="utf-8")

    def test_pair_changes_only_deskew_policy(self):
        self.assertEqual(self.source.count("--scan-source-topic /scan_slam"), 2)
        self.assertEqual(self.source.count("--params-file \"$params\""), 2)
        self.assertEqual(self.source.count("--rate 0.5"), 2)
        self.assertEqual(self.source.count("--schedule-lead 8.0"), 2)
        # Two mapper replays and two endpoint projections all use zero yaw.
        self.assertEqual(self.source.count("--laser-yaw 0"), 4)
        self.assertEqual(self.source.count("--deskew-scans"), 1)

    def test_both_endpoint_projections_and_navigation_reports_are_generated(self):
        self.assertEqual(
            self.source.count("analysis/attribute_lidar_endpoints.py"), 3)
        self.assertIn("--raw-projection", self.source)
        self.assertEqual(
            self.source.count("analysis/analyze_map_navigation.py"), 3)
        self.assertIn("--robot-width 0.22", self.source)
        self.assertIn("--safety-margin 0.05", self.source)

    def test_failures_and_outputs_are_explicit(self):
        self.assertIn("STOP: required file missing:", self.source)
        self.assertIn("STOP: output already exists:", self.source)
        self.assertIn("STOP: wrong slam_toolbox prefix:", self.source)
        self.assertIn("raw_returncode=", self.source)
        self.assertIn("deskew_returncode=", self.source)
        self.assertIn("sha256sum", self.source)


if __name__ == "__main__":
    unittest.main()
