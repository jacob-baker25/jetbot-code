import pathlib
import unittest


ROOT = pathlib.Path(__file__).resolve().parents[1]


class YawZeroLRouteWrapperTest(unittest.TestCase):

    def setUp(self):
        self.source = (ROOT / "run_yaw0_lroute_trial.sh").read_text(
            encoding="utf-8")

    def test_controlled_configuration_is_explicit(self):
        for expected in (
                "--odom wheel_imu_yaw",
                "--lidar-reader batched",
                "--lidar-resampling cartesian",
                "--lidar-stamp-model boundary_end",
                "--lidar-input-scans 0",
                "--matcher-profile guarded_strict",
                "--record-replay",
                "--laser-yaw 0",
                "--drive-speed 0.15",
                "--turn-speed 0.08"):
            self.assertIn(expected, self.source)
        self.assertNotIn("--deskew-scans", self.source)

    def test_safety_checks_precede_hardware_start(self):
        process_check = self.source.index("pgrep -af")
        hardware = self.source.index("source /opt/ros/eloquent/setup.bash")
        confirmation = self.source.index('Type RUN only after')
        trial = self.source.index('python3 "$script_root/run_hallway_trial.py"')
        self.assertLess(process_check, hardware)
        self.assertLess(confirmation, trial)

    def test_preflight_failures_are_not_silent(self):
        self.assertIn("STOP: required file missing:", self.source)
        self.assertIn("STOP: output already exists:", self.source)
        self.assertIn("STOP: insufficient space at", self.source)
        self.assertIn("STOP: wrong slam_toolbox prefix:", self.source)


if __name__ == "__main__":
    unittest.main()
