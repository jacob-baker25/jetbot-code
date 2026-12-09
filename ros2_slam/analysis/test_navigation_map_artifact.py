import hashlib
import importlib.util
import json
from pathlib import Path
import tarfile
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[1]
SPEC = importlib.util.spec_from_file_location(
    "navigation_map_artifact",
    str(ROOT / "analysis" / "validate_navigation_map_artifact.py"))
ARTIFACT = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(ARTIFACT)


class NavigationMapArtifactTest(unittest.TestCase):
    def fixture(self, root, width=2):
        member_root = "qualified"
        yaml_value = (
            "image: map.pgm\nresolution: 0.1\norigin: [1, 2, 0]\n"
            "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n"
        ).encode("utf-8")
        pgm_value = (
            "P2\n%d 2\n255\n" % width +
            " ".join(["254"] * (width * 2)) + "\n"
        ).encode("ascii")
        replay_value = json.dumps({
            "source_git_head": "abc123",
            "database_sha256": "database",
            "params_sha256": "params",
            "scan_source_topic": "/scan_slam",
            "deskew_scans": True,
            "laser_transform": {"x": 0.0, "y": 0.0, "z": 0.1778, "yaw": 0.0},
            "passed": True,
        }, sort_keys=True).encode("utf-8")
        members = {
            "map_yaml": ("map.yaml", yaml_value),
            "map_pgm": ("map.pgm", pgm_value),
            "replay_manifest": ("replay_trial_manifest.json", replay_value),
        }
        archive_path = root / "fixture.tar.gz"
        staging = root / member_root
        staging.mkdir()
        for unused, (name, value) in members.items():
            (staging / name).write_bytes(value)
        with tarfile.open(str(archive_path), "w:gz") as archive:
            archive.add(str(staging), arcname=member_root)
        manifest = {
            "schema_version": 1,
            "map_id": "fixture",
            "source_archive": {
                "filename": archive_path.name,
                "sha256": ARTIFACT.sha256_file(archive_path),
                "member_root": member_root,
            },
            "files": {
                label: {"member": name,
                        "sha256": hashlib.sha256(value).hexdigest()}
                for label, (name, value) in members.items()
            },
            "map": {
                "image": "map.pgm", "width_cells": width, "height_cells": 2,
                "resolution_m": 0.1, "origin": [1.0, 2.0, 0.0],
                "negate": 0, "occupied_thresh": 0.65, "free_thresh": 0.196,
            },
            "replay_expectations": json.loads(replay_value.decode("utf-8")),
            "navigation_geometry": {
                "physical_footprint_m": [
                    [-0.11, -0.11], [-0.11, 0.11],
                    [0.11, 0.11], [0.11, -0.11]],
                "requested_clearance_m_per_side": 0.05,
                "conservative_effective_square_side_m": 0.32,
                "unknown_space_allowed": False,
            },
            "correlated_route_fixtures": {
                "warning": "fixture",
                "start": [0.0, 0.0, 0.0],
                "goal": [0.1, 0.0, 0.0],
            },
            "correlated_route_pose_units": [
                "map_x_m", "map_y_m", "yaw_rad"],
            "correlated_route_order": ["start", "goal"],
        }
        manifest_path = root / "manifest.json"
        manifest_path.write_text(json.dumps(manifest), encoding="utf-8")
        return manifest_path, archive_path

    def test_valid_archive_passes_with_map_metadata(self):
        with tempfile.TemporaryDirectory() as directory:
            manifest, archive = self.fixture(Path(directory))
            report = ARTIFACT.validate(manifest, archive)
            self.assertTrue(report["passed"])
            self.assertEqual(report["map"]["width_cells"], 2)
            self.assertEqual(report["map"]["height_cells"], 2)
            self.assertEqual(report["source_git_head"], "abc123")
            self.assertEqual(report["correlated_route_fixture_count"], 2)
            self.assertAlmostEqual(
                report["navigation_geometry"]["effective_square_side_m"],
                0.32)

    def test_wrong_archive_hash_fails_closed(self):
        with tempfile.TemporaryDirectory() as directory:
            manifest, archive = self.fixture(Path(directory))
            value = json.loads(manifest.read_text(encoding="utf-8"))
            value["source_archive"]["sha256"] = "0" * 64
            manifest.write_text(json.dumps(value), encoding="utf-8")
            with self.assertRaisesRegex(
                    ARTIFACT.ValidationError, "Archive SHA-256 mismatch"):
                ARTIFACT.validate(manifest, archive)

    def test_map_metadata_mismatch_fails_closed(self):
        with tempfile.TemporaryDirectory() as directory:
            manifest, archive = self.fixture(Path(directory))
            value = json.loads(manifest.read_text(encoding="utf-8"))
            value["map"]["width_cells"] = 3
            manifest.write_text(json.dumps(value), encoding="utf-8")
            with self.assertRaisesRegex(
                    ARTIFACT.ValidationError, "Map width mismatch"):
                ARTIFACT.validate(manifest, archive)


if __name__ == "__main__":
    unittest.main()
