import math
from pathlib import Path
import sys
import unittest


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "local_nodes"))
sys.path.insert(0, str(ROOT / "analysis"))

from lidar_deskew import PoseTimeline
from wheel_imu_odometry_core import WheelIntegrationError, WheelYawIntegrator
from wheel_imu_pose import build_wheel_imu_pose_samples


class WheelYawIntegratorTest(unittest.TestCase):
    def test_integrates_straight_velocity_with_fixed_yaw(self):
        value = WheelYawIntegrator(-0.1, maximum_gap_s=1.1)
        value.update(0.0, -10, -10, 0.0)
        x, y, yaw = value.update(1.0, -10, -10, 0.0)
        self.assertAlmostEqual(x, 1.0)
        self.assertAlmostEqual(y, 0.0)
        self.assertAlmostEqual(yaw, 0.0)
        self.assertAlmostEqual(value.summary()["wheel_disagreement_m"], 0.0)

    def test_projects_translation_along_external_heading(self):
        value = WheelYawIntegrator(0.1, maximum_gap_s=1.1)
        value.update(0.0, 10, 10, 0.0)
        x, y, yaw = value.update(1.0, 10, 10, math.pi)
        self.assertAlmostEqual(x, 0.0, places=12)
        self.assertAlmostEqual(y, 1.0, places=12)
        self.assertAlmostEqual(yaw, math.pi)

    def test_rejects_transport_gap(self):
        value = WheelYawIntegrator(0.1, maximum_gap_s=0.1)
        value.update(0.0, 1, 1, 0.0)
        with self.assertRaises(WheelIntegrationError):
            value.update(0.2, 1, 1, 0.0)

    def test_builds_pose_samples_only_where_yaw_is_available(self):
        yaw = PoseTimeline([
            (1.0, 0.0, 0.0, 0.0),
            (2.0, 0.0, 0.0, 0.0),
            (3.0, 0.0, 0.0, 0.0),
        ])
        frames = [
            {"receipt_unix": 0.9, "left_velocity_ticks": 0,
             "right_velocity_ticks": 0},
            {"receipt_unix": 1.0, "left_velocity_ticks": 10,
             "right_velocity_ticks": 10},
            {"receipt_unix": 2.0, "left_velocity_ticks": 10,
             "right_velocity_ticks": 10},
            {"receipt_unix": 3.1, "left_velocity_ticks": 0,
             "right_velocity_ticks": 0},
        ]
        samples, summary = build_wheel_imu_pose_samples(
            frames, yaw, 0.1, maximum_gap_s=1.1)
        self.assertEqual(len(samples), 2)
        self.assertAlmostEqual(samples[-1][1], 1.0)
        self.assertEqual(summary["skipped_before_yaw"], 1)
        self.assertEqual(summary["skipped_after_yaw"], 1)


if __name__ == "__main__":
    unittest.main()
