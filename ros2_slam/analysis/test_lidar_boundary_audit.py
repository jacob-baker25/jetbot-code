import importlib.util
import json
from pathlib import Path
import tempfile
import unittest


ROOT = Path(__file__).resolve().parent


def load_audit():
    spec = importlib.util.spec_from_file_location(
        "audit_lidar_boundaries", str(ROOT / "audit_lidar_boundaries.py"))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class LidarBoundaryAuditTest(unittest.TestCase):
    def test_boundary_delay_and_raw_order_are_measured(self):
        audit = load_audit()
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "capture.jsonl"
            rows = []
            for index in range(2):
                start = 10.0 + index * .1
                end = start + .1
                stamp_value = 1000.0 + end + .007
                stamp_sec = int(stamp_value)
                stamp_nanosec = int(round(
                    (stamp_value - stamp_sec) * 1000000000))
                rows.append({
                    "schema": 2,
                    "receipt_unix_s": 1000.0 + end + .002,
                    "stamp": {
                        "sec": stamp_sec,
                        "nanosec": stamp_nanosec,
                    },
                    "scan_boundary_timing": {
                        "model": "normal_packet_boundary_wire_estimate_v1",
                        "start_mono_s": start,
                        "start_unix_s": 1000.0 + start,
                        "end_mono_s": end,
                        "end_unix_s": 1000.0 + end,
                        "duration_s": .1,
                    },
                    "published_scan_time_s": .1,
                    "raw_clockwise_quality_angle_deg_distance_mm": [
                        [10, 0.5, 1000], [10, 1.5, 1000],
                        [10, 2.5, 1000],
                    ],
                })
            path.write_text("".join(
                json.dumps(row) + "\n" for row in rows), encoding="utf-8")
            result = audit.audit(path)
        self.assertEqual(result["rows"], 2)
        self.assertEqual(result["boundary_chain_errors"], 0)
        self.assertEqual(result["raw_points"], 6)
        self.assertEqual(result["raw_angle_order"]["positive_fraction"], 1.0)
        self.assertAlmostEqual(
            result["boundary_end_to_bridge_entry_s"]["median"], .002)
        self.assertAlmostEqual(
            result["boundary_end_to_publish_stamp_s"]["median"], .007)
        self.assertAlmostEqual(
            result["boundary_start_to_publish_stamp_s"]["median"], .107)
        self.assertEqual(
            result["published_duration_outliers_over_0_010_s"], [])


if __name__ == "__main__":
    unittest.main()
