import pathlib
import unittest


ROOT = pathlib.Path(__file__).resolve().parents[1]


class StopScanWallWrapperTest(unittest.TestCase):

    def setUp(self):
        self.source = (ROOT / "run_stop_scan_wall_trial.sh").read_text(
            encoding="utf-8")

    def test_yaw_is_optional_and_defaults_to_validated_zero(self):
        self.assertIn('laser_yaw=${3:-0.0}', self.source)
        self.assertIn('[LASER_YAW_RAD]', self.source)

    def test_selected_yaw_and_scan_policy_reach_trial(self):
        self.assertIn('--laser-yaw "$laser_yaw"', self.source)
        self.assertIn('LiDAR yaw under test:', self.source)
        self.assertIn('scan_policy=${4:-raw}', self.source)
        self.assertIn('deskew_args=(--deskew-scans)', self.source)
        self.assertIn('"${deskew_args[@]}"', self.source)
        self.assertIn('Scan policy under test:', self.source)
        self.assertIn('--lidar-input-scans 0', self.source)

    def test_yaw_is_range_checked_before_hardware_starts(self):
        validation = self.source.index('LASER_YAW_RAD must be finite')
        hardware = self.source.index('source /opt/ros/eloquent/setup.bash')
        self.assertLess(validation, hardware)

    def test_scan_policy_is_validated_before_hardware_starts(self):
        validation = self.source.index('scan policy must be raw or deskew')
        hardware = self.source.index('source /opt/ros/eloquent/setup.bash')
        self.assertLess(validation, hardware)

    def test_preflight_failures_are_not_silent(self):
        self.assertIn("STOP: required file missing:", self.source)
        self.assertIn("STOP: output already exists:", self.source)
        self.assertIn("STOP: insufficient space at", self.source)
        self.assertIn("STOP: wrong slam_toolbox prefix:", self.source)


if __name__ == "__main__":
    unittest.main()
