import importlib.util
from pathlib import Path
import sys
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[1]
ANALYSIS = ROOT / "analysis"
sys.path.insert(0, str(ANALYSIS))
SPEC = importlib.util.spec_from_file_location(
    "navigation_map_candidate",
    str(ANALYSIS / "analyze_navigation_map_candidate.py"))
CANDIDATE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(CANDIDATE)


class NavigationMapCandidateTest(unittest.TestCase):
    def test_png_writer_emits_valid_dimensions(self):
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / "map.png"
            CANDIDATE.write_rgb_png(
                output, 2, 1,
                bytearray([255, 0, 0, 0, 255, 0]))
            value = output.read_bytes()
            self.assertEqual(value[:8], b"\x89PNG\r\n\x1a\n")
            self.assertEqual(value[12:16], b"IHDR")
            self.assertEqual(int.from_bytes(value[16:20], "big"), 2)
            self.assertEqual(int.from_bytes(value[20:24], "big"), 1)

    def test_nearest_enlargement_preserves_colors(self):
        pixels, width, height = CANDIDATE.enlarge_nearest(
            bytearray([1, 2, 3]), 1, 1, 3)
        self.assertEqual((width, height), (3, 3))
        self.assertEqual(list(pixels), [1, 2, 3] * 9)


if __name__ == "__main__":
    unittest.main()
