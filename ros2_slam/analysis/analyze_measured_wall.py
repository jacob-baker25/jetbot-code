#!/usr/bin/env python3
"""Measure stop-aligned LiDAR wall repeatability from a captured replay bag."""
from __future__ import print_function

import argparse
import json
import math
from pathlib import Path
import sqlite3
import statistics
import sys


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "local_nodes"))
sys.path.insert(0, str(ROOT / "analysis"))

from analyze_stop_scan_protocol import (  # noqa: E402
    checkpoint_pose, normalize_duplicate_prefinal)
from lidar_deskew import (  # noqa: E402
    PoseTimeline, pose_samples_from_topics, stamp_seconds)
from stationary_scan_aggregation import (  # noqa: E402
    CheckpointMedianScanSelector)


class WallAnalysisError(RuntimeError):
    pass


def normalize_protocol_results(raw_results):
    """Accept a valid protocol directly or remove one known duplicate final."""
    if len(raw_results.get("checkpoints", [])) == 13:
        return raw_results, None
    return normalize_duplicate_prefinal(raw_results)


def percentile(values, fraction):
    ordered = sorted(values)
    if not ordered:
        return None
    return ordered[int(round((len(ordered) - 1) * fraction))]


def rotate(x, y, yaw):
    cosine = math.cos(yaw)
    sine = math.sin(yaw)
    return cosine * x - sine * y, sine * x + cosine * y


def world_endpoints(scan, pose, laser_yaw, maximum_range):
    points = []
    angle_min = float(scan["angle_min"])
    increment = float(scan["angle_increment"])
    minimum_range = float(scan.get("range_min", 0.0))
    for index, raw in enumerate(scan.get("ranges", [])):
        if raw is None:
            continue
        distance = float(raw)
        if (not math.isfinite(distance) or distance < minimum_range
                or distance > maximum_range):
            continue
        angle = pose[2] + laser_yaw + angle_min + index * increment
        points.append((pose[0] + distance * math.cos(angle),
                       pose[1] + distance * math.sin(angle)))
    return points


def line_fit(points):
    """Least-squares lateral = intercept + slope * longitudinal."""
    if len(points) < 2:
        raise WallAnalysisError("At least two wall points are required")
    mean_x = statistics.mean(item[0] for item in points)
    mean_y = statistics.mean(item[1] for item in points)
    variance = sum((item[0] - mean_x) ** 2 for item in points)
    if variance <= 0:
        raise WallAnalysisError("Wall points have no longitudinal span")
    slope = sum((item[0] - mean_x) * (item[1] - mean_y)
                for item in points) / variance
    intercept = mean_y - slope * mean_x
    residuals = [item[1] - (intercept + slope * item[0])
                 for item in points]
    return {
        "slope": slope,
        "angle_deg": math.degrees(math.atan(slope)),
        "intercept_m": intercept,
        "rms_residual_m": math.sqrt(statistics.mean(
            value * value for value in residuals)),
        "point_count": len(points),
    }


def pass_summary(rows, expected_distance):
    values = [row["wall_distance_m"] for row in rows]
    if not values:
        raise WallAnalysisError("Pass contains no wall observations")
    median = statistics.median(values)
    return {
        "stop_count": len(values),
        "median_wall_distance_m": median,
        "median_error_m": median - expected_distance,
        "minimum_wall_distance_m": min(values),
        "maximum_wall_distance_m": max(values),
        "p95_absolute_error_m": percentile(
            [abs(value - expected_distance) for value in values], .95),
    }


def open_read_only(path):
    path = Path(path).resolve()
    if not path.is_file():
        raise WallAnalysisError("Replay database does not exist")
    return sqlite3.connect(path.as_uri() + "?mode=ro", uri=True)


def analyze(database, results_path, wall_side, wall_distance,
            dwell_window=2.5, wall_band=0.25, maximum_range=4.0,
            laser_yaw=0.0):
    if wall_side not in ("left", "right"):
        raise WallAnalysisError("Wall side must be left or right")
    if any(not math.isfinite(value) or value <= 0 for value in (
            wall_distance, dwell_window, wall_band, maximum_range)):
        raise WallAnalysisError("Analysis distances must be positive")
    raw_results = json.loads(Path(results_path).read_text(encoding="utf-8"))
    normalized, normalization = normalize_protocol_results(raw_results)
    checkpoints = normalized["checkpoints"]
    poses = [checkpoint_pose(item) for item in checkpoints]
    start_x, start_y, unused = poses[0]
    radial = [math.hypot(x - start_x, y - start_y)
              for x, y, unused_yaw in poses]
    farthest_index = max(range(len(radial)), key=lambda index: radial[index])
    reach = radial[farthest_index]
    axis_x = (poses[farthest_index][0] - start_x) / reach
    axis_y = (poses[farthest_index][1] - start_y) / reach
    # Positive lateral points left of the outbound route axis.
    expected_lateral = wall_distance if wall_side == "left" else -wall_distance
    distance_sign = 1.0 if wall_side == "left" else -1.0

    connection = open_read_only(database)
    try:
        timeline = PoseTimeline(pose_samples_from_topics(connection))
        requested = [(item.get("label"), float(item["time_unix"]))
                     for item in checkpoints]
        selector = CheckpointMedianScanSelector.from_connection(
            connection, timeline, requested, dwell_window=dwell_window)
        by_sequence = {}
        for sequence, encoded in connection.execute(
                "SELECT sequence, payload FROM messages "
                "WHERE topic='/scan_slam' ORDER BY sequence"):
            if selector.payload_for(sequence) is not None:
                by_sequence[int(sequence)] = selector.payload_for(sequence)

        rows = []
        pass_points = {"outbound": [], "return": []}
        for index, selection in enumerate(selector.checkpoint_selections):
            scan = by_sequence[selection["published_sequence"]]
            end = stamp_seconds(scan["header"])
            pose = timeline.interpolate(end)
            candidates = []
            for point_x, point_y in world_endpoints(
                    scan, pose, laser_yaw, maximum_range):
                dx, dy = point_x - start_x, point_y - start_y
                longitudinal = dx * axis_x + dy * axis_y
                lateral = -axis_y * dx + axis_x * dy
                if (-0.50 <= longitudinal <= reach + 0.50
                        and abs(lateral - expected_lateral) <= wall_band):
                    candidates.append((longitudinal, lateral))
            if len(candidates) < 10:
                raise WallAnalysisError(
                    "Checkpoint {} has too few candidate wall points".format(
                        selection["label"]))
            lateral_values = [item[1] for item in candidates]
            distance = distance_sign * statistics.median(lateral_values)
            pass_name = "outbound" if index <= farthest_index else "return"
            pass_points[pass_name].extend(candidates)
            rows.append({
                "index": index,
                "label": selection["label"],
                "pass": pass_name,
                "wall_point_count": len(candidates),
                "wall_distance_m": distance,
                "wall_distance_error_m": distance - wall_distance,
                "scan_count_in_median": selection["scan_count"],
                "checkpoint_minus_scan_end_s": (
                    selection["checkpoint_minus_scan_end_s"]),
            })
    finally:
        connection.close()

    outbound = pass_summary(
        [row for row in rows if row["pass"] == "outbound"], wall_distance)
    returning = pass_summary(
        [row for row in rows if row["pass"] == "return"], wall_distance)
    difference = abs(outbound["median_wall_distance_m"]
                     - returning["median_wall_distance_m"])
    fits = {name: line_fit(points) for name, points in pass_points.items()}
    angle_difference = abs(
        fits["outbound"]["angle_deg"] - fits["return"]["angle_deg"])
    paired_stops = []
    for outbound_index in range(farthest_index):
        return_index = len(rows) - 1 - outbound_index
        difference_value = abs(
            rows[outbound_index]["wall_distance_m"]
            - rows[return_index]["wall_distance_m"])
        paired_stops.append({
            "outbound_label": rows[outbound_index]["label"],
            "return_label": rows[return_index]["label"],
            "absolute_distance_difference_m": difference_value,
        })
    maximum_pair_difference = max(
        item["absolute_distance_difference_m"] for item in paired_stops)
    errors = []
    if difference > 0.05:
        errors.append("Outbound/return wall distance differs by over 0.05 m")
    if abs(outbound["median_error_m"]) > 0.10:
        errors.append("Outbound wall distance differs from measurement")
    if abs(returning["median_error_m"]) > 0.10:
        errors.append("Return wall distance differs from measurement")
    if angle_difference > 2.0:
        errors.append("Outbound/return wall angles differ by over 2 degrees")
    if maximum_pair_difference > 0.02:
        errors.append("Matched outbound/return stops differ by over 0.02 m")
    return {
        "version": 1,
        "passed": not errors,
        "errors": errors,
        "normalization": normalization,
        "wall_side": wall_side,
        "measured_wall_distance_m": wall_distance,
        "laser_yaw_rad": laser_yaw,
        "laser_yaw_deg": math.degrees(laser_yaw),
        "maximum_route_reach_m": reach,
        "farthest_checkpoint_index": farthest_index,
        "checkpoint_median_selection": selector.summary(),
        "stops": rows,
        "outbound": outbound,
        "return": returning,
        "outbound_return_median_difference_m": difference,
        "wall_line_fit": fits,
        "outbound_return_angle_difference_deg": angle_difference,
        "matched_stop_pairs": paired_stops,
        "maximum_matched_stop_difference_m": maximum_pair_difference,
        "thresholds": {
            "maximum_pass_distance_difference_m": 0.05,
            "maximum_measured_distance_error_m": 0.10,
            "maximum_pass_angle_difference_deg": 2.0,
            "maximum_matched_stop_difference_m": 0.02,
            "candidate_wall_band_m": wall_band,
        },
    }


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--database", type=Path, required=True)
    parser.add_argument("--results", type=Path, required=True)
    parser.add_argument("--wall-side", choices=("left", "right"), required=True)
    parser.add_argument("--wall-distance", type=float, required=True)
    parser.add_argument("--laser-yaw-degrees", type=float, default=0.0)
    parser.add_argument("--output", type=Path)
    parsed = parser.parse_args(args)
    report = analyze(
        parsed.database, parsed.results, parsed.wall_side,
        parsed.wall_distance, laser_yaw=math.radians(
            parsed.laser_yaw_degrees))
    encoded = json.dumps(report, indent=2, sort_keys=True,
                         allow_nan=False) + "\n"
    if parsed.output:
        parsed.output.write_text(encoded, encoding="utf-8")
    else:
        print(encoded, end="")
    print("MEASURED_WALL_ANALYSIS {}".format(
        "PASS" if report["passed"] else "FAIL"), flush=True)
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
