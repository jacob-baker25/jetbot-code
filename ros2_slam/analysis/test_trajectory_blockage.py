import tempfile
import unittest
from pathlib import Path

from analyze_trajectory_blockage import (
    classify_blocking,
    group_blocked_samples,
    read_karto_samples,
    summarize_group,
)


class TrajectoryBlockageTest(unittest.TestCase):
    def sample(self, index, checkpoint=None, moving=False):
        return {
            "cell": (index, 2),
            "x_m": index * 0.05,
            "y_m": 0.1,
            "time_unix": 100.0 + index,
            "last_time_unix": 100.5 + index,
            "elapsed_s": float(index),
            "last_elapsed_s": index + 0.5,
            "last_checkpoint": checkpoint,
            "moving": moving,
        }

    def test_groups_consecutive_blocked_samples(self):
        samples = [self.sample(index) for index in range(6)]
        groups = group_blocked_samples(
            samples, [False, True, True, False, True, False])
        self.assertEqual([[row["cell"][0] for row in group]
                          for group in groups], [[1, 2], [4]])

    def test_summary_preserves_context_and_duration(self):
        group = [
            self.sample(1, "start", False),
            self.sample(2, "checkpoint_01", True),
        ]
        result = summarize_group(group)
        self.assertEqual(result["cells"], 2)
        self.assertEqual(
            result["checkpoint_context"], ["start", "checkpoint_01"])
        self.assertTrue(result["moving_observed"])
        self.assertEqual(result["duration_s"], 1.5)

    def test_reads_replay_karto_final_states(self):
        class Grid(object):
            def world_to_cell(self, x_value, y_value):
                return (int(round(x_value * 10)), int(round(y_value * 10)))

            def in_bounds(self, cell):
                return cell[0] >= 0 and cell[1] >= 0

        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "slam.log"
            path.write_text(
                "noise\n"
                "KARTO_SCAN_FINAL state_id=0 pose=(0,0,-0.01)\n"
                "KARTO_SCAN_FINAL state_id=1 pose=(0.04,0,-0.01)\n"
                "KARTO_SCAN_FINAL state_id=2 pose=(0.20,0.10,1.2)\n",
                encoding="utf-8")
            samples = read_karto_samples(path, Grid())
        self.assertEqual(len(samples), 2)
        self.assertEqual(samples[0]["state_id"], 0)
        self.assertEqual(samples[0]["last_state_id"], 1)
        self.assertEqual(samples[1]["cell"], (2, 1))
        self.assertTrue(samples[1]["in_bounds"])

    def test_preserves_out_of_bounds_karto_states(self):
        class Grid(object):
            def world_to_cell(self, x_value, y_value):
                return (int(x_value), int(y_value))

            def in_bounds(self, cell):
                return False

        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "slam.log"
            path.write_text(
                "KARTO_SCAN_FINAL state_id=8 pose=(4,5,0)\n",
                encoding="utf-8")
            samples = read_karto_samples(path, Grid())
        self.assertEqual(len(samples), 1)
        self.assertFalse(samples[0]["in_bounds"])

    def test_karto_summary_uses_state_ids(self):
        group = [
            {
                "cell": (1, 2), "x_m": 0.1, "y_m": 0.2,
                "state_id": 4, "last_state_id": 4,
                "last_checkpoint": None, "moving": True,
            },
            {
                "cell": (2, 2), "x_m": 0.2, "y_m": 0.2,
                "state_id": 5, "last_state_id": 7,
                "last_checkpoint": None, "moving": True,
            },
        ]
        result = summarize_group(group)
        self.assertEqual(result["start_state_id"], 4)
        self.assertEqual(result["end_state_id"], 7)
        self.assertNotIn("duration_s", result)

    def test_mismatched_flags_fail(self):
        with self.assertRaises(ValueError):
            group_blocked_samples([self.sample(0)], [])

    def test_classifies_occupied_and_unknown_only_blocking(self):
        occupied, unknown_only = classify_blocking(
            [False, True, True, True], [False, True, False, True])
        self.assertEqual(occupied, 2)
        self.assertEqual(unknown_only, 1)

    def test_mismatched_blocking_sources_fail(self):
        with self.assertRaises(ValueError):
            classify_blocking([True], [])


if __name__ == "__main__":
    unittest.main()
