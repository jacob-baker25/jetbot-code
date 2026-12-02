import importlib.util
import math
from pathlib import Path
import unittest


MODULE = (Path(__file__).resolve().parents[1] / "local_nodes" /
          "lidar_stamp_model.py")


def load_module():
    spec = importlib.util.spec_from_file_location("lidar_stamp_model", str(MODULE))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class LidarStampModelTest(unittest.TestCase):

    def setUp(self):
        self.module = load_module()

    def test_publish_model_preserves_existing_semantics(self):
        result = self.module.select_scan_timing(
            "publish", 10.25, 10.17, None, 360)
        self.assertEqual((result["sec"], result["nanosec"]),
                         (10, 250000000))
        self.assertAlmostEqual(result["scan_time_s"], 0.08)
        self.assertAlmostEqual(result["time_increment_s"], 0.08 / 360.0)

    def test_boundary_end_uses_physical_end_and_duration(self):
        result = self.module.select_scan_timing(
            "boundary_end", 10.25, 10.17,
            {"end_unix_s": 10.238, "duration_s": 0.074}, 360)
        self.assertEqual((result["sec"], result["nanosec"]),
                         (10, 238000000))
        self.assertAlmostEqual(result["scan_time_s"], 0.074)
        self.assertAlmostEqual(result["time_increment_s"], 0.074 / 360.0)

    def test_boundary_model_requires_measured_timing(self):
        with self.assertRaises(ValueError):
            self.module.select_scan_timing(
                "boundary_end", 1.0, 0.9, None, 360)

    def test_invalid_inputs_are_rejected(self):
        with self.assertRaises(ValueError):
            self.module.select_scan_timing("other", 1.0, 0.9, None, 360)
        with self.assertRaises(ValueError):
            self.module.select_scan_timing(
                "boundary_end", 1.0, 0.9,
                {"end_unix_s": math.nan, "duration_s": 0.1}, 360)


if __name__ == "__main__":
    unittest.main()
