import csv
import tempfile
import unittest
from pathlib import Path

from analyze_stop_scan_protocol import (
    evaluate, evaluate_paths,
    evaluate_with_duplicate_prefinal_normalization,
    normalize_duplicate_prefinal,
)


def checkpoint(index, projection, time_unix):
    return {
        "label": "start" if index == 0 else "final" if index == 12
                 else "checkpoint_{:02d}".format(index),
        "time_unix": time_unix,
        "rf2o": {"x": projection, "y": 0.01 * (index % 2), "yaw_deg": 1.0},
    }


class StopScanProtocolTest(unittest.TestCase):
    def valid_fixture(self):
        positions = [0, .25, .5, .75, 1., 1.25, 1.5,
                     1.25, 1., .75, .5, .25, 0]
        checkpoints = []
        trajectory = []
        for index, position in enumerate(positions):
            stamp = 100.0 + index * 6.0
            checkpoints.append(checkpoint(index, position, stamp))
            trajectory.append({"time_unix": stamp - 3.5, "moving": True})
            trajectory.extend(
                {"time_unix": stamp - offset, "moving": False}
                for offset in (3.0, 2.5, 2.0, 1.5, 1.0, .5, 0.0))
        return {"checkpoints": checkpoints}, trajectory

    def test_valid_out_and_back_passes(self):
        results, trajectory = self.valid_fixture()
        report = evaluate(results, trajectory)
        self.assertTrue(report["passed"], report["errors"])
        self.assertEqual(report["checkpoint_count"], 13)
        self.assertAlmostEqual(report["maximum_reach_m"], 1.5, places=9)
        self.assertAlmostEqual(report["position_closure_m"], 0.0, places=9)
        self.assertGreaterEqual(report["minimum_stationary_dwell_s"], 3.0)

    def test_short_dwell_and_heading_change_fail(self):
        results, trajectory = self.valid_fixture()
        trajectory[-2]["moving"] = True
        results["checkpoints"][5]["rf2o"]["yaw_deg"] = 8.0
        report = evaluate(results, trajectory)
        self.assertFalse(report["passed"])
        self.assertTrue(any("dwell" in error for error in report["errors"]))
        self.assertTrue(any("Heading change" in error for error in report["errors"]))

    def test_extra_checkpoint_fails_fixed_protocol(self):
        results, trajectory = self.valid_fixture()
        results["checkpoints"].insert(
            -1, checkpoint(11, .125, results["checkpoints"][-1]["time_unix"] - 3.0))
        report = evaluate(results, trajectory)
        self.assertFalse(report["passed"])
        self.assertTrue(any("exactly 13" in error for error in report["errors"]))

    def test_duplicate_prefinal_is_audited_and_normalized(self):
        results, trajectory = self.valid_fixture()
        duplicate = dict(results["checkpoints"][-1])
        duplicate["label"] = "checkpoint_12"
        duplicate["time_unix"] -= 1.0
        duplicate["rf2o"] = dict(duplicate["rf2o"])
        duplicate["rf2o"]["x"] += 0.005
        results["checkpoints"].insert(-1, duplicate)
        report = evaluate_with_duplicate_prefinal_normalization(
            results, trajectory)
        self.assertTrue(report["passed"], report)
        self.assertFalse(report["raw_protocol"]["passed"])
        self.assertTrue(report["normalization"]["applied"])
        self.assertEqual(report["normalization"]["removed_label"],
                         "checkpoint_12")
        self.assertEqual(
            report["normalized_protocol"]["checkpoint_count"], 13)

    def test_normalization_rejects_nonduplicate_extra_checkpoint(self):
        results, unused = self.valid_fixture()
        extra = checkpoint(11, .125,
                           results["checkpoints"][-1]["time_unix"] - 3.0)
        results["checkpoints"].insert(-1, extra)
        with self.assertRaisesRegex(ValueError, "position delta"):
            normalize_duplicate_prefinal(results)

    def test_file_interface_reads_csv(self):
        results, trajectory = self.valid_fixture()
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            results_path = root / "results.json"
            trajectory_path = root / "trajectory.csv"
            import json
            results_path.write_text(json.dumps(results), encoding="utf-8")
            with trajectory_path.open("w", newline="") as stream:
                writer = csv.DictWriter(stream, fieldnames=("time_unix", "moving"))
                writer.writeheader()
                for row in trajectory:
                    writer.writerow({
                        "time_unix": row["time_unix"],
                        "moving": "1" if row["moving"] else "0",
                    })
            report = evaluate_paths(results_path, trajectory_path)
        self.assertTrue(report["passed"], report["errors"])


if __name__ == "__main__":
    unittest.main()
