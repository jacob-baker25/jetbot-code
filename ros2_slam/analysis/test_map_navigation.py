import importlib.util
import json
import math
from pathlib import Path
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[1]
SPEC = importlib.util.spec_from_file_location(
    "map_navigation", str(ROOT / "analysis" / "analyze_map_navigation.py"))
MAP = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MAP)


class MapNavigationTest(unittest.TestCase):
    def test_inflation_blocks_narrow_opening_and_preserves_wide_goal(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            # 9x7 map: black border, a vertical wall with one-cell and
            # three-cell openings. P2 keeps the fixture readable.
            rows = [
                [0] * 9,
                [0, 254, 254, 254, 0, 254, 254, 254, 0],
                [0, 254, 254, 254, 0, 254, 254, 254, 0],
                [0, 254, 254, 254, 254, 254, 254, 254, 0],
                [0, 254, 254, 254, 0, 254, 254, 254, 0],
                [0, 254, 254, 254, 0, 254, 254, 254, 0],
                [0] * 9,
            ]
            pgm = root / "map.pgm"
            pgm.write_text("P2\n9 7\n255\n" + "\n".join(
                " ".join(str(value) for value in row) for row in rows))
            yaml = root / "map.yaml"
            yaml.write_text(
                "image: map.pgm\nresolution: 0.1\norigin: [0, 0, 0]\n"
                "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n")
            grid = MAP.OccupancyMap(yaml)
            self.assertEqual((grid.width, grid.height), (9, 7))
            blocked, radius = MAP.inflated_blocked(grid, .09)
            self.assertEqual(radius, 1)
            start = (2, 3)
            reachable = MAP.reachable_cells(grid, blocked, start)
            self.assertNotIn((6, 3), reachable)
            report = MAP.analyze(yaml, .18, 0, start_world=(.25, .35),
                                 goals_world=[(.65, .35)])
            self.assertFalse(report["goals"][0]["reachable"])
            self.assertFalse(report["turning_clearance_evaluated"])
            self.assertEqual(
                report["occupied_geometry"]["component_count_8_connected"], 1)
            self.assertEqual(
                report["occupied_geometry"]["isolated_cell_count_8_connected"], 0)
            self.assertGreaterEqual(
                report["clearance_connectivity"]["component_count_4_connected"], 2)
            self.assertGreater(
                report["clearance_connectivity"]["largest_component_area_m2"], 0)
            json.dumps(report, allow_nan=False)

    def test_world_conversion_respects_pgm_vertical_axis(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / "map.pgm").write_text("P2\n2 2\n255\n254 254\n254 254\n")
            yaml = root / "map.yaml"
            yaml.write_text(
                "image: map.pgm\nresolution: 1\norigin: [0, 0, 0]\n"
                "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n")
            grid = MAP.OccupancyMap(yaml)
            self.assertEqual(grid.world_to_cell(.1, .1), (0, 1))
            self.assertEqual(grid.world_to_cell(.1, 1.1), (0, 0))
            for cell in ((0, 0), (1, 0), (0, 1), (1, 1)):
                self.assertEqual(grid.world_to_cell(*grid.cell_to_world(*cell)), cell)

    def test_orientation_aware_footprint_detects_wall_and_unknown(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            rows = [[254] * 8 for unused in range(8)]
            rows[3][5] = 0
            rows[4][2] = 205
            (root / "map.pgm").write_text(
                "P2\n8 8\n255\n" + "\n".join(
                    " ".join(str(value) for value in row) for row in rows))
            yaml = root / "map.yaml"
            yaml.write_text(
                "image: map.pgm\nresolution: 0.1\norigin: [0, 0, 0]\n"
                "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n")
            grid = MAP.OccupancyMap(yaml)
            free = MAP.footprint_collision(
                grid, (.35, .25, 0.0), .1, .2)
            self.assertFalse(free["collision"])
            wall = MAP.footprint_collision(
                grid, (.50, .45, 0.0), .1, .2)
            self.assertTrue(wall["collision"])
            self.assertTrue(wall["occupied_cells"])
            unknown = MAP.footprint_collision(
                grid, (.25, .35, 0.0), .05, .05)
            self.assertTrue(unknown["collision"])
            self.assertTrue(unknown["unknown_cells"])

    def test_rotated_rectangle_and_path_sampling_are_checked(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            rows = [[254] * 12 for unused in range(12)]
            rows[5][7] = 0
            (root / "map.pgm").write_text(
                "P2\n12 12\n255\n" + "\n".join(
                    " ".join(str(value) for value in row) for row in rows))
            yaml = root / "map.yaml"
            yaml.write_text(
                "image: map.pgm\nresolution: 0.1\norigin: [0, 0, 0]\n"
                "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n")
            grid = MAP.OccupancyMap(yaml)
            path = MAP.evaluate_footprint_path(
                grid,
                [(.2, .6, 0.0), (.8, .6, math.pi / 2.0)],
                robot_width=.1,
                robot_length=.2,
                maximum_step_m=.05)
            self.assertGreaterEqual(path["sample_count"], 13)
            self.assertFalse(path["collision_free"])
            self.assertIsNotNone(path["first_collision"])

    def test_in_place_rotation_samples_swept_footprint(self):
        samples = MAP.interpolate_pose_path(
            [(0.0, 0.0, 0.0), (0.0, 0.0, math.pi / 2.0)],
            maximum_step_m=.05,
            maximum_yaw_step_rad=math.radians(5.0))
        self.assertEqual(len(samples), 19)
        maximum_delta = max(
            abs(MAP.normalize_angle(second[2] - first[2]))
            for first, second in zip(samples, samples[1:]))
        self.assertLessEqual(maximum_delta, math.radians(5.0) + 1e-12)

    def test_out_of_bounds_footprint_fails_closed(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / "map.pgm").write_text(
                "P2\n4 4\n255\n" + "254 " * 16)
            yaml = root / "map.yaml"
            yaml.write_text(
                "image: map.pgm\nresolution: 0.1\norigin: [0, 0, 0]\n"
                "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n")
            grid = MAP.OccupancyMap(yaml)
            result = MAP.footprint_collision(
                grid, (.01, .01, 0.0), .22, .22)
            self.assertTrue(result["collision"])
            self.assertTrue(result["out_of_bounds"])

    def test_binary_pgm_is_read_without_losing_first_pixel(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "binary.pgm"
            path.write_bytes(b"P5\n# comment\n2 2\n255\n" + bytes([0, 1, 254, 255]))
            width, height, pixels, maximum = MAP.read_pgm(path)
            self.assertEqual((width, height, maximum), (2, 2, 255))
            self.assertEqual(list(pixels), [0, 1, 254, 255])


if __name__ == "__main__":
    unittest.main()
