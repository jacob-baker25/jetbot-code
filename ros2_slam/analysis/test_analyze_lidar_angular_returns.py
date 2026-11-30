import importlib.util
import json
import math
from pathlib import Path
import sqlite3
import tempfile
import unittest


MODULE = Path(__file__).resolve().parent / "analyze_lidar_angular_returns.py"


def load_module():
    spec = importlib.util.spec_from_file_location(
        "analyze_lidar_angular_returns", str(MODULE))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def scan(ranges):
    return {
        "angle_min": -math.pi,
        "angle_increment": math.pi / 2.0,
        "range_min": 0.15,
        "range_max": 12.0,
        "ranges": ranges,
    }


class AnalyzeLidarAngularReturnsTest(unittest.TestCase):
    def setUp(self):
        self.module = load_module()

    def test_persistent_short_bin_is_selected_but_changing_room_is_not(self):
        with tempfile.TemporaryDirectory() as directory:
            database = Path(directory) / "capture.sqlite3"
            connection = sqlite3.connect(str(database))
            connection.execute(
                "CREATE TABLE messages (sequence INTEGER, topic TEXT, payload TEXT)")
            for sequence in range(10):
                connection.execute(
                    "INSERT INTO messages VALUES (?, '/scan_slam', ?)",
                    (sequence, json.dumps(scan([
                        1.0 + 0.2 * sequence,
                        0.20 + 0.001 * sequence,
                        None,
                        2.0 + 0.1 * sequence,
                    ]))))
            connection.commit()
            connection.close()
            report = self.module.analyze(database)
        self.assertEqual(report["scan_count"], 10)
        self.assertEqual(report["persistent_near_candidate_bins"], 1)
        self.assertEqual(report["persistent_near_sectors"][0]["start_index"], 1)
        self.assertEqual(report["persistent_near_sectors"][0]["end_index"], 1)
        self.assertAlmostEqual(report["bins"][1]["median_m"], 0.2045)
        self.assertFalse(report["bins"][0]["persistent_near_candidate"])

    def test_wrapped_candidate_bins_form_one_sector(self):
        sectors = self.module.contiguous_sectors([0, 1, 6, 7], 8)
        self.assertEqual(sectors, [[6, 1]])


if __name__ == "__main__":
    unittest.main()
