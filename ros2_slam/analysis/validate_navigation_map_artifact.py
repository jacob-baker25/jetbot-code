#!/usr/bin/env python3
"""Validate the frozen navigation-map archive against its committed manifest.

The validator reads archive members in place. It does not trust filenames alone,
extract unvalidated paths, or require ROS. It uses only the Python 3.6 standard
library so the same evidence check can run on the laptop or Jetson.
"""
from __future__ import print_function

import argparse
import hashlib
import io
import json
import math
from pathlib import Path
import tarfile


class ValidationError(RuntimeError):
    pass


def sha256_bytes(value):
    return hashlib.sha256(value).hexdigest()


def sha256_file(path):
    digest = hashlib.sha256()
    with Path(path).open("rb") as stream:
        while True:
            chunk = stream.read(1024 * 1024)
            if not chunk:
                break
            digest.update(chunk)
    return digest.hexdigest()


def require(condition, message):
    if not condition:
        raise ValidationError(message)


def parse_map_yaml(value):
    parsed = {}
    for raw in value.decode("utf-8").splitlines():
        line = raw.split("#", 1)[0].strip()
        if not line or ":" not in line:
            continue
        key, text = line.split(":", 1)
        parsed[key.strip()] = text.strip()
    required = (
        "image", "resolution", "origin", "negate",
        "occupied_thresh", "free_thresh")
    missing = [key for key in required if key not in parsed]
    require(not missing, "Map YAML missing: " + ", ".join(missing))
    origin_text = parsed["origin"]
    require(origin_text.startswith("[") and origin_text.endswith("]"),
            "Map origin must be a list")
    origin = [float(item.strip()) for item in origin_text[1:-1].split(",")]
    require(len(origin) == 3 and all(math.isfinite(item) for item in origin),
            "Map origin must contain three finite values")
    result = {
        "image": parsed["image"].strip("'\""),
        "resolution_m": float(parsed["resolution"]),
        "origin": origin,
        "negate": int(parsed["negate"]),
        "occupied_thresh": float(parsed["occupied_thresh"]),
        "free_thresh": float(parsed["free_thresh"]),
    }
    require(result["resolution_m"] > 0, "Map resolution must be positive")
    require(result["negate"] in (0, 1), "Map negate must be zero or one")
    return result


def pgm_tokens(stream):
    token = bytearray()
    while True:
        byte = stream.read(1)
        if not byte:
            if token:
                yield bytes(token)
            return
        if byte == b"#" and not token:
            stream.readline()
            continue
        if byte.isspace():
            if token:
                yield bytes(token)
                token = bytearray()
            continue
        token.extend(byte)


def parse_pgm(value):
    stream = io.BytesIO(value)
    tokens = pgm_tokens(stream)
    try:
        magic = next(tokens)
        width = int(next(tokens))
        height = int(next(tokens))
        maximum = int(next(tokens))
    except (StopIteration, ValueError):
        raise ValidationError("Invalid PGM header")
    require(magic in (b"P2", b"P5"), "Only P2/P5 PGM maps are supported")
    require(width > 0 and height > 0 and 0 < maximum <= 255,
            "Invalid PGM dimensions or maximum")
    if magic == b"P5":
        raster = stream.read()
        require(len(raster) == width * height, "Unexpected P5 raster size")
    else:
        try:
            pixels = [int(next(tokens)) for unused in range(width * height)]
        except (StopIteration, ValueError):
            raise ValidationError("Truncated or invalid P2 raster")
        require(all(0 <= item <= maximum for item in pixels),
                "P2 pixel outside declared range")
        try:
            next(tokens)
        except StopIteration:
            pass
        else:
            raise ValidationError("Unexpected extra P2 pixels")
    return {"magic": magic.decode("ascii"), "width": width,
            "height": height, "maximum": maximum}


def archive_member_bytes(archive, name):
    try:
        member = archive.getmember(name)
    except KeyError:
        raise ValidationError("Archive member missing: " + name)
    require(member.isfile(), "Archive member is not a regular file: " + name)
    stream = archive.extractfile(member)
    require(stream is not None, "Could not read archive member: " + name)
    return stream.read()


def equal_number(actual, expected, tolerance=1e-12):
    return (isinstance(actual, (int, float)) and
            math.isfinite(float(actual)) and
            abs(float(actual) - float(expected)) <= tolerance)


def validate(manifest_path, archive_path):
    manifest_path = Path(manifest_path)
    archive_path = Path(archive_path)
    manifest_bytes = manifest_path.read_bytes()
    manifest = json.loads(manifest_bytes.decode("utf-8"))
    require(manifest.get("schema_version") == 1,
            "Unsupported manifest schema")
    archive_hash = sha256_file(archive_path)
    expected_archive_hash = manifest["source_archive"]["sha256"]
    require(archive_hash == expected_archive_hash,
            "Archive SHA-256 mismatch")
    expected_filename = manifest["source_archive"]["filename"]
    require(archive_path.name == expected_filename,
            "Archive filename does not match manifest")
    member_root = manifest["source_archive"]["member_root"].rstrip("/")
    payloads = {}
    member_hashes = {}
    with tarfile.open(str(archive_path), "r:gz") as archive:
        for label, record in manifest["files"].items():
            member_name = member_root + "/" + record["member"].lstrip("/")
            value = archive_member_bytes(archive, member_name)
            digest = sha256_bytes(value)
            require(digest == record["sha256"],
                    label + " SHA-256 mismatch")
            payloads[label] = value
            member_hashes[label] = digest

    yaml_values = parse_map_yaml(payloads["map_yaml"])
    pgm_values = parse_pgm(payloads["map_pgm"])
    expected_map = manifest["map"]
    require(yaml_values["image"] == expected_map["image"],
            "Map image path mismatch")
    require(pgm_values["width"] == expected_map["width_cells"],
            "Map width mismatch")
    require(pgm_values["height"] == expected_map["height_cells"],
            "Map height mismatch")
    for key in ("resolution_m", "occupied_thresh", "free_thresh"):
        require(equal_number(yaml_values[key], expected_map[key]),
                "Map %s mismatch" % key)
    require(yaml_values["negate"] == expected_map["negate"],
            "Map negate mismatch")
    require(len(yaml_values["origin"]) == len(expected_map["origin"]) and
            all(equal_number(actual, expected)
                for actual, expected in zip(
                    yaml_values["origin"], expected_map["origin"])),
            "Map origin mismatch")

    replay = json.loads(payloads["replay_manifest"].decode("utf-8"))
    for key, expected in manifest["replay_expectations"].items():
        require(replay.get(key) == expected,
                "Replay manifest mismatch for " + key)

    geometry = manifest["navigation_geometry"]
    footprint = geometry["physical_footprint_m"]
    require(len(footprint) == 4 and
            all(len(point) == 2 for point in footprint),
            "Physical footprint must contain four XY points")
    flattened = [value for point in footprint for value in point]
    require(all(isinstance(value, (int, float)) and
                math.isfinite(float(value)) for value in flattened),
            "Physical footprint must be finite")
    physical_width = max(point[1] for point in footprint) - min(
        point[1] for point in footprint)
    physical_length = max(point[0] for point in footprint) - min(
        point[0] for point in footprint)
    clearance = geometry["requested_clearance_m_per_side"]
    require(equal_number(
        max(physical_width, physical_length) + 2.0 * clearance,
        geometry["conservative_effective_square_side_m"]),
        "Effective square does not match footprint and clearance")
    route_order = manifest["correlated_route_order"]
    fixtures = manifest["correlated_route_fixtures"]
    require(manifest["correlated_route_pose_units"] ==
            ["map_x_m", "map_y_m", "yaw_rad"],
            "Unsupported correlated route pose units")
    require(route_order and len(set(route_order)) == len(route_order),
            "Correlated route order must contain unique fixtures")
    for name in route_order:
        pose = fixtures.get(name)
        require(isinstance(pose, list) and len(pose) == 3 and
                all(isinstance(value, (int, float)) and
                    math.isfinite(float(value)) for value in pose),
                "Invalid correlated route fixture: " + name)

    return {
        "version": 1,
        "passed": True,
        "map_id": manifest["map_id"],
        "manifest": str(manifest_path.resolve()),
        "manifest_sha256": sha256_bytes(manifest_bytes),
        "archive": str(archive_path.resolve()),
        "archive_sha256": archive_hash,
        "member_sha256": member_hashes,
        "map": {
            "width_cells": pgm_values["width"],
            "height_cells": pgm_values["height"],
            "format": pgm_values["magic"],
            "resolution_m": yaml_values["resolution_m"],
            "origin": yaml_values["origin"],
            "negate": yaml_values["negate"],
            "occupied_thresh": yaml_values["occupied_thresh"],
            "free_thresh": yaml_values["free_thresh"],
        },
        "source_git_head": replay["source_git_head"],
        "database_sha256": replay["database_sha256"],
        "params_sha256": replay["params_sha256"],
        "navigation_geometry": {
            "physical_width_m": physical_width,
            "physical_length_m": physical_length,
            "clearance_m_per_side": clearance,
            "effective_square_side_m":
                geometry["conservative_effective_square_side_m"],
            "unknown_space_allowed": geometry["unknown_space_allowed"],
        },
        "correlated_route_fixture_count": len(route_order),
    }


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("manifest", type=Path)
    parser.add_argument("archive", type=Path)
    parser.add_argument("--output", type=Path)
    parsed = parser.parse_args(args)
    try:
        report = validate(parsed.manifest, parsed.archive)
    except (OSError, KeyError, ValueError, ValidationError, tarfile.TarError) as error:
        parser.exit(1, "NAVIGATION_MAP_ARTIFACT_FAIL %s\n" % error)
    encoded = json.dumps(
        report, indent=2, sort_keys=True, allow_nan=False) + "\n"
    if parsed.output:
        parsed.output.write_text(encoded, encoding="utf-8")
    print("NAVIGATION_MAP_ARTIFACT_PASS " + encoded.strip())


if __name__ == "__main__":
    main()
