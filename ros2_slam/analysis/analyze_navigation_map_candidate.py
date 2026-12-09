#!/usr/bin/env python3
"""Validate and render the frozen map with orientation-aware route geometry."""
from __future__ import print_function

import argparse
import binascii
import json
from pathlib import Path
import struct
import tarfile
import tempfile
import zlib

from analyze_map_navigation import (
    OccupancyMap,
    evaluate_footprint_path,
    footprint_cells,
    footprint_collision,
)
from validate_navigation_map_artifact import (
    archive_member_bytes,
    validate as validate_artifact,
)


COLORS = {
    "occupied": (25, 25, 25),
    "unknown": (185, 185, 185),
    "free": (248, 248, 248),
    "safe_path": (30, 105, 220),
    "collision_path": (220, 35, 35),
    "fixture_footprint": (120, 205, 145),
    "start": (20, 150, 60),
    "end": (235, 125, 20),
}


def png_chunk(kind, value):
    payload = kind + value
    return (struct.pack(">I", len(value)) + payload +
            struct.pack(">I", binascii.crc32(payload) & 0xffffffff))


def write_rgb_png(path, width, height, pixels):
    if len(pixels) != width * height * 3:
        raise ValueError("RGB raster size does not match dimensions")
    rows = []
    stride = width * 3
    for row in range(height):
        offset = row * stride
        rows.append(b"\x00" + bytes(pixels[offset:offset + stride]))
    header = struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0)
    value = (b"\x89PNG\r\n\x1a\n" +
             png_chunk(b"IHDR", header) +
             png_chunk(b"IDAT", zlib.compress(b"".join(rows), 9)) +
             png_chunk(b"IEND", b""))
    Path(path).write_bytes(value)


def paint_cell(pixels, width, height, cell, color):
    column, row = cell
    if 0 <= column < width and 0 <= row < height:
        offset = (row * width + column) * 3
        pixels[offset:offset + 3] = color


def enlarge_nearest(pixels, width, height, scale):
    result = bytearray(width * scale * height * scale * 3)
    output_width = width * scale
    for row in range(height):
        for column in range(width):
            source = (row * width + column) * 3
            color = pixels[source:source + 3]
            for output_row in range(row * scale, (row + 1) * scale):
                for output_column in range(
                        column * scale, (column + 1) * scale):
                    target = (output_row * output_width + output_column) * 3
                    result[target:target + 3] = color
    return result, output_width, height * scale


def render_candidate(grid, poses, path_result, robot_width, robot_length,
                     safety_margin, output_path, scale=4):
    pixels = bytearray(grid.width * grid.height * 3)
    state_colors = {
        grid.OCCUPIED: COLORS["occupied"],
        grid.UNKNOWN: COLORS["unknown"],
        grid.FREE: COLORS["free"],
    }
    for row in range(grid.height):
        for column in range(grid.width):
            paint_cell(
                pixels, grid.width, grid.height, (column, row),
                state_colors[grid.cells[grid.index(column, row)]])

    collision_indices = set(
        row["sample_index"] for row in path_result["collision_rows"])
    for index, pose in enumerate(path_result["samples"]):
        color = (COLORS["collision_path"] if index in collision_indices
                 else COLORS["safe_path"])
        paint_cell(
            pixels, grid.width, grid.height,
            grid.world_to_cell(pose[0], pose[1]), color)

    for pose in poses:
        cells, unused = footprint_cells(
            grid, pose, robot_width, robot_length, safety_margin)
        for cell in cells:
            state = grid.cells[grid.index(*cell)]
            if state == grid.FREE:
                paint_cell(
                    pixels, grid.width, grid.height, cell,
                    COLORS["fixture_footprint"])

    for pose, color in ((poses[0], COLORS["start"]),
                        (poses[-1], COLORS["end"])):
        center = grid.world_to_cell(pose[0], pose[1])
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                paint_cell(
                    pixels, grid.width, grid.height,
                    (center[0] + dx, center[1] + dy), color)

    enlarged, output_width, output_height = enlarge_nearest(
        pixels, grid.width, grid.height, scale)
    write_rgb_png(output_path, output_width, output_height, enlarged)
    return output_width, output_height


def negative_control(grid, state, robot_width, robot_length, safety_margin):
    for row in range(grid.height):
        for column in range(grid.width):
            if grid.cells[grid.index(column, row)] != state:
                continue
            world = grid.cell_to_world(column, row)
            result = footprint_collision(
                grid, (world[0], world[1], 0.0),
                robot_width, robot_length,
                safety_margin=safety_margin,
                unknown_blocked=True)
            if state == grid.OCCUPIED and result["occupied_cells"]:
                return result
            if state == grid.UNKNOWN and result["unknown_cells"]:
                return result
    raise ValueError("Could not construct map-state negative control")


def evaluate_candidate(manifest_path, archive_path, output_json, output_png):
    artifact_report = validate_artifact(manifest_path, archive_path)
    artifact_report["archive"] = Path(archive_path).name
    artifact_report["manifest"] = Path(manifest_path).as_posix()
    manifest = json.loads(Path(manifest_path).read_text(encoding="utf-8"))
    route_order = manifest["correlated_route_order"]
    fixtures = manifest["correlated_route_fixtures"]
    poses = [tuple(fixtures[name]) for name in route_order]
    geometry = manifest["navigation_geometry"]
    footprint = geometry["physical_footprint_m"]
    robot_length = max(point[0] for point in footprint) - min(
        point[0] for point in footprint)
    robot_width = max(point[1] for point in footprint) - min(
        point[1] for point in footprint)
    safety_margin = geometry["requested_clearance_m_per_side"]
    member_root = manifest["source_archive"]["member_root"].rstrip("/")
    files = manifest["files"]

    with tempfile.TemporaryDirectory() as directory:
        root = Path(directory)
        with tarfile.open(str(archive_path), "r:gz") as archive:
            for label in ("map_yaml", "map_pgm"):
                record = files[label]
                member = member_root + "/" + record["member"]
                (root / record["member"]).write_bytes(
                    archive_member_bytes(archive, member))
        grid = OccupancyMap(root / files["map_yaml"]["member"])
        path_result = evaluate_footprint_path(
            grid, poses, robot_width, robot_length,
            safety_margin=safety_margin,
            maximum_step_m=grid.config["resolution"] / 2.0,
            unknown_blocked=not geometry["unknown_space_allowed"])
        collision_rows = []
        for index, pose in enumerate(path_result["samples"]):
            collision = footprint_collision(
                grid, pose, robot_width, robot_length,
                safety_margin=safety_margin,
                unknown_blocked=not geometry["unknown_space_allowed"])
            if collision["collision"]:
                collision_rows.append({
                    "sample_index": index,
                    "pose": list(pose),
                    "out_of_bounds": collision["out_of_bounds"],
                    "occupied_cell_count": len(collision["occupied_cells"]),
                    "unknown_cell_count": len(collision["unknown_cells"]),
                })
        path_result["collision_rows"] = collision_rows
        occupied_control = negative_control(
            grid, grid.OCCUPIED, robot_width, robot_length, safety_margin)
        unknown_control = negative_control(
            grid, grid.UNKNOWN, robot_width, robot_length, safety_margin)
        outside_world = grid.local_to_world(
            -robot_length, -robot_width)
        outside_control = footprint_collision(
            grid, (outside_world[0], outside_world[1], 0.0),
            robot_width, robot_length,
            safety_margin=safety_margin,
            unknown_blocked=True)
        width, height = render_candidate(
            grid, poses, path_result, robot_width, robot_length,
            safety_margin, output_png)

    controls = {
        "occupied_rejected": bool(
            occupied_control["collision"] and
            occupied_control["occupied_cells"]),
        "unknown_rejected": bool(
            unknown_control["collision"] and
            unknown_control["unknown_cells"]),
        "outside_map_rejected": bool(
            outside_control["collision"] and
            outside_control["out_of_bounds"]),
    }
    controls["passed"] = all(controls.values())
    report = {
        "version": 1,
        "passed": path_result["collision_free"] and controls["passed"],
        "scope": "correlated_route_geometry_screening",
        "qualification_warning": fixtures["warning"],
        "artifact_validation": artifact_report,
        "route_order": route_order,
        "poses": [list(pose) for pose in poses],
        "geometry": {
            "physical_width_m": robot_width,
            "physical_length_m": robot_length,
            "clearance_m_per_side": safety_margin,
            "effective_width_m": robot_width + 2.0 * safety_margin,
            "effective_length_m": robot_length + 2.0 * safety_margin,
            "unknown_space_allowed": geometry["unknown_space_allowed"],
            "orientation_aware": True,
        },
        "path": {
            "pose_count": path_result["pose_count"],
            "sample_count": path_result["sample_count"],
            "maximum_sample_step_m": path_result["maximum_sample_step_m"],
            "maximum_yaw_step_rad": path_result["maximum_yaw_step_rad"],
            "collision_sample_count": path_result["collision_sample_count"],
            "collision_free": path_result["collision_free"],
            "first_collision": path_result["first_collision"],
        },
        "negative_controls": controls,
        "render": {
            "path": Path(output_png).name,
            "width_pixels": width,
            "height_pixels": height,
            "legend": COLORS,
        },
        "interpretation": (
            "This checks the mapping-route fixtures against the frozen map. "
            "It does not replace held-out localization or the installed Nav2 planner."
        ),
    }
    encoded = json.dumps(
        report, indent=2, sort_keys=True, allow_nan=False) + "\n"
    Path(output_json).write_text(encoded, encoding="utf-8")
    return report


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("manifest", type=Path)
    parser.add_argument("archive", type=Path)
    parser.add_argument("--output-json", type=Path, required=True)
    parser.add_argument("--output-png", type=Path, required=True)
    parsed = parser.parse_args(args)
    report = evaluate_candidate(
        parsed.manifest, parsed.archive,
        parsed.output_json, parsed.output_png)
    print("NAVIGATION_MAP_CANDIDATE " + json.dumps(
        {"passed": report["passed"],
         "collision_samples": report["path"]["collision_sample_count"],
         "samples": report["path"]["sample_count"],
         "output_json": str(parsed.output_json),
         "output_png": str(parsed.output_png)},
        sort_keys=True))
    if not report["passed"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
