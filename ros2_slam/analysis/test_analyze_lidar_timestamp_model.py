import importlib.util
import json
import math
from pathlib import Path
import sqlite3
import tempfile
import unittest


MODULE = Path(__file__).resolve().parent / "analyze_lidar_timestamp_model.py"


def load_module():
    spec = importlib.util.spec_from_file_location(
        "analyze_lidar_timestamp_model", str(MODULE))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def payload(stamp, scan_time):
    seconds = int(stamp)
    nanoseconds = int(round((stamp - seconds) * 1000000000))
    return json.dumps({
        "header": {"sec": seconds, "nanosec": nanoseconds},
        "scan_time": scan_time,
    })


class AnalyzeLidarTimestampModelTest(unittest.TestCase):
    def setUp(self):
        self.module = load_module()

    def test_reconstructs_relative_conversion_delay(self):
        scans = [
            {"stamp": 10.01, "scan_time": 0.1},
            {"stamp": 10.13, "scan_time": 0.1},
            {"stamp": 10.22, "scan_time": 0.1},
        ]
        delays, errors, shift = (
            self.module.reconstruct_conversion_lower_bounds(scans))
        self.assertAlmostEqual(errors[0], 0.02)
        self.assertAlmostEqual(errors[1], -0.01)
        self.assertAlmostEqual(shift, 0.0)
        for actual, expected in zip(delays, (0.0, 0.02, 0.01)):
            self.assertAlmostEqual(actual, expected)

    def test_database_audit_reports_conservative_delay(self):
        with tempfile.TemporaryDirectory() as directory:
            database = Path(directory) / "capture.sqlite3"
            connection = sqlite3.connect(str(database))
            connection.execute(
                "CREATE TABLE messages (sequence INTEGER, receipt_unix REAL, "
                "topic TEXT, payload TEXT)")
            rows = [
                (1, 10.02, "/scan", payload(10.01, 1.0)),
                (2, 10.14, "/scan", payload(10.13, 0.1)),
                (3, 10.23, "/scan", payload(10.22, 0.1)),
            ]
            connection.executemany(
                "INSERT INTO messages VALUES (?, ?, ?, ?)", rows)
            connection.commit()
            connection.close()
            report = self.module.analyze(database)
        self.assertEqual(report["scan_count"], 3)
        self.assertAlmostEqual(
            report["reconstructed_conversion_lower_bound_s"]["maximum"],
            0.02)
        self.assertAlmostEqual(
            report["recorder_receipt_minus_header_s"]["median"], 0.01)
        self.assertIn("error", report["pose_effect_of_lower_bound"])


if __name__ == "__main__":
    unittest.main()
