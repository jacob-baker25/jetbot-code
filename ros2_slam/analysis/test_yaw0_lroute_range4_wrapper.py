import pathlib
import unittest


ROOT = pathlib.Path(__file__).resolve().parents[1]


class YawZeroLRouteRange4WrapperTest(unittest.TestCase):

    def setUp(self):
        self.source = (ROOT / "run_yaw0_lroute_range4_replay.sh").read_text(
            encoding="utf-8")

    def test_replay_policy_is_frozen(self):
        self.assertEqual(self.source.count("--scan-source-topic /scan_slam"), 1)
        self.assertEqual(self.source.count("--deskew-scans"), 1)
        self.assertEqual(self.source.count("--rate 0.5"), 1)
        self.assertEqual(self.source.count("--schedule-lead 8.0"), 1)
        # One mapper replay and one endpoint projection use zero yaw.
        self.assertEqual(self.source.count("--laser-yaw 0"), 2)
        self.assertEqual(self.source.count("--maximum-range 4.0"), 1)
        self.assertIn(
            "mapper_params_online_sync_guarded_strict_range4.yaml",
            self.source)

    def test_navigation_uses_recorded_trajectory_and_production_clearance(self):
        self.assertIn("--trajectory \"$trajectory_csv\"", self.source)
        self.assertIn("--robot-width 0.22", self.source)
        self.assertIn("--robot-length 0.22", self.source)
        self.assertIn("--safety-margin 0.05", self.source)

    def test_failures_and_outputs_are_explicit(self):
        self.assertIn("STOP: required file missing:", self.source)
        self.assertIn("STOP: output already exists:", self.source)
        self.assertIn("STOP: wrong slam_toolbox prefix:", self.source)
        self.assertIn("range4_returncode=", self.source)
        self.assertIn("sha256sum", self.source)


if __name__ == "__main__":
    unittest.main()
