import contextlib
import importlib.util
import io
import math
from pathlib import Path
import sys
import unittest


LOCAL_NODES = Path(__file__).resolve().parents[1] / "local_nodes"


def load(name):
    sys.path.insert(0, str(LOCAL_NODES))
    try:
        path = LOCAL_NODES / (name + ".py")
        spec = importlib.util.spec_from_file_location(name, str(path))
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        return module
    finally:
        sys.path.pop(0)


class ScanDeskewRelayTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.core_module = load("scan_deskew_relay_core")
        cls.node_module = load("scan_deskew_relay")

    def scan(self, end=1.0, duration=1.0, count=8):
        return {
            "header": {"sec": int(end),
                       "nanosec": int((end - int(end)) * 1e9),
                       "frame_id": "laser_frame"},
            "angle_min": 0.0,
            "angle_max": 2.0 * math.pi,
            "angle_increment": 2.0 * math.pi / count,
            "time_increment": duration / count,
            "scan_time": duration,
            "range_min": 0.15,
            "range_max": 12.0,
            "ranges": [None] * count,
            "intensities": [0.0] * count,
        }

    def test_stationary_scan_is_corrected_without_geometry_change(self):
        core = self.core_module.DeskewRelayCore(laser_yaw=0.0)
        core.add_pose(0.0, 1.0, 2.0, 0.3)
        core.add_pose(1.0, 1.0, 2.0, 0.3)
        value = self.scan()
        value["ranges"] = [1.0] * 8
        result = core.correct(value)
        for actual, expected in zip(result["ranges"], value["ranges"]):
            self.assertAlmostEqual(actual, expected, places=12)
        self.assertEqual(core.summary()["scans_corrected"], 1)
        self.assertAlmostEqual(
            core.summary()["maximum_point_correction_m"], 0.0)

    def test_rotation_moves_early_beam_to_scan_end_frame(self):
        core = self.core_module.DeskewRelayCore(laser_yaw=0.0)
        core.add_pose(0.0, 0.0, 0.0, 0.0)
        core.add_pose(1.0, 0.0, 0.0, math.pi / 2.0)
        value = self.scan()
        value["ranges"][0] = 2.0
        result = core.correct(value)
        self.assertIsNone(result["ranges"][0])
        self.assertAlmostEqual(result["ranges"][6], 2.0)

    def test_missing_pose_coverage_falls_back_unchanged_and_is_counted(self):
        core = self.core_module.DeskewRelayCore()
        core.add_pose(0.5, 0.0, 0.0, 0.0)
        core.add_pose(1.0, 0.0, 0.0, 0.0)
        value = self.scan()
        self.assertIs(core.correct(value), value)
        self.assertEqual(core.summary()["scans_without_coverage"], 1)
        self.assertEqual(core.summary()["scans_corrected"], 0)

    def test_pose_history_rejects_duplicate_or_reversed_stamps(self):
        core = self.core_module.DeskewRelayCore()
        core.add_pose(1.0, 0.0, 0.0, 0.0)
        with self.assertRaises(self.core_module.DeskewRelayError):
            core.add_pose(1.0, 0.0, 0.0, 0.0)
        with self.assertRaises(self.core_module.DeskewRelayError):
            core.add_pose(0.9, 0.0, 0.0, 0.0)

    def test_coverage_policy_drops_only_before_first_corrected_scan(self):
        action = self.core_module.coverage_action
        self.assertEqual(action(False, False), "drop_startup")
        self.assertEqual(action(False, True), "correct")
        self.assertEqual(action(True, True), "correct")
        self.assertEqual(action(True, False), "fatal")

    def test_cli_bounds_delay_and_sources_remain_python36_compatible(self):
        self.assertAlmostEqual(
            self.node_module.parse_args(["--delay", "0.3"]).delay, 0.3)
        with contextlib.redirect_stderr(io.StringIO()):
            with self.assertRaises(SystemExit):
                self.node_module.parse_args(["--delay", "0.01"])
        for name in ("scan_deskew_relay_core.py", "scan_deskew_relay.py"):
            path = LOCAL_NODES / name
            source = path.read_text(encoding="utf-8")
            if sys.version_info >= (3, 8):
                compile(source, str(path), "exec", dont_inherit=True,
                        optimize=0)
            else:
                compile(source, str(path), "exec")


if __name__ == "__main__":
    unittest.main()
