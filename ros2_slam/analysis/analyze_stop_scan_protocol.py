#!/usr/bin/env python3
"""Validate the measured straight-wall stop-and-scan capture protocol."""
from __future__ import print_function

import argparse
import copy
import csv
import json
import math
from pathlib import Path


def wrapped_degrees(value):
    return math.degrees(math.atan2(
        math.sin(math.radians(value)), math.cos(math.radians(value))))


def read_trajectory(path):
    rows = []
    with Path(path).open(newline="", encoding="utf-8") as stream:
        for row in csv.DictReader(stream):
            try:
                rows.append({
                    "time_unix": float(row["time_unix"]),
                    "moving": str(row.get("moving", "0")).strip() == "1",
                })
            except (KeyError, TypeError, ValueError):
                continue
    return sorted(rows, key=lambda item: item["time_unix"])


def checkpoint_pose(checkpoint):
    pose = checkpoint.get("rf2o")
    if not pose:
        raise ValueError("Checkpoint is missing the working odometry pose")
    return float(pose["x"]), float(pose["y"]), float(pose["yaw_deg"])


def dwell_before(checkpoint_time, trajectory, maximum_gap=0.5):
    eligible = [row for row in trajectory if row["time_unix"] <= checkpoint_time]
    if not eligible or eligible[-1]["moving"]:
        return 0.0
    start = eligible[-1]["time_unix"]
    previous = start
    for row in reversed(eligible[:-1]):
        if row["moving"] or previous - row["time_unix"] > maximum_gap:
            break
        start = row["time_unix"]
        previous = start
    return max(0.0, checkpoint_time - start)


def evaluate(results, trajectory, expected_step=0.25,
             minimum_dwell=2.5, minimum_reach=1.4,
             maximum_cross_track=0.10, maximum_heading_change=5.0,
             maximum_closure=0.10):
    checkpoints = results.get("checkpoints", [])
    errors = []
    if len(checkpoints) != 13:
        errors.append("Need exactly 13 checkpoints including start and final")
    if len(checkpoints) < 2:
        return {
            "version": 1, "passed": False, "errors": errors,
            "checkpoint_count": len(checkpoints),
        }

    poses = [checkpoint_pose(item) for item in checkpoints]
    start_x, start_y, start_yaw = poses[0]
    radial = [math.hypot(x - start_x, y - start_y) for x, y, unused in poses]
    farthest_index = max(range(len(radial)), key=lambda index: radial[index])
    reach = radial[farthest_index]
    if reach < minimum_reach:
        errors.append("Maximum reach is below {:.2f} m".format(minimum_reach))
    if farthest_index == 0 or farthest_index == len(poses) - 1:
        errors.append("Could not identify outbound and return portions")

    if reach > 0:
        axis_x = (poses[farthest_index][0] - start_x) / reach
        axis_y = (poses[farthest_index][1] - start_y) / reach
    else:
        axis_x, axis_y = 1.0, 0.0
    projections = []
    cross_track = []
    heading_changes = []
    dwell_values = []
    checkpoint_rows = []
    for checkpoint, pose in zip(checkpoints, poses):
        dx, dy = pose[0] - start_x, pose[1] - start_y
        projection = dx * axis_x + dy * axis_y
        lateral = abs(-axis_y * dx + axis_x * dy)
        heading = abs(wrapped_degrees(pose[2] - start_yaw))
        dwell = dwell_before(float(checkpoint["time_unix"]), trajectory)
        projections.append(projection)
        cross_track.append(lateral)
        heading_changes.append(heading)
        dwell_values.append(dwell)
        checkpoint_rows.append({
            "label": checkpoint.get("label"),
            "time_unix": float(checkpoint["time_unix"]),
            "x_m": pose[0], "y_m": pose[1], "yaw_deg": pose[2],
            "projection_m": projection,
            "cross_track_m": lateral,
            "heading_change_deg": heading,
            "stationary_dwell_before_s": dwell,
        })

    segment_distances = [
        math.hypot(second[0] - first[0], second[1] - first[1])
        for first, second in zip(poses, poses[1:])]
    minimum_step = expected_step - 0.10
    maximum_step = expected_step + 0.10
    bad_steps = [
        index for index, distance in enumerate(segment_distances)
        if not minimum_step <= distance <= maximum_step]
    if bad_steps:
        errors.append("Checkpoint segments outside {:.2f}..{:.2f} m: {}".format(
            minimum_step, maximum_step,
            ", ".join(str(index + 1) for index in bad_steps)))

    short_dwells = [
        index for index, dwell in enumerate(dwell_values)
        if dwell < minimum_dwell]
    if short_dwells:
        errors.append("Checkpoint dwell below {:.1f} s: {}".format(
            minimum_dwell,
            ", ".join(str(index) for index in short_dwells)))
    if max(cross_track) > maximum_cross_track:
        errors.append("Cross-track deviation exceeds {:.2f} m".format(
            maximum_cross_track))
    if max(heading_changes) > maximum_heading_change:
        errors.append("Heading change exceeds {:.1f} degrees".format(
            maximum_heading_change))

    closure = math.hypot(poses[-1][0] - start_x, poses[-1][1] - start_y)
    heading_closure = abs(wrapped_degrees(poses[-1][2] - start_yaw))
    if closure > maximum_closure:
        errors.append("Position closure exceeds {:.2f} m".format(maximum_closure))
    if heading_closure > maximum_heading_change:
        errors.append("Heading closure exceeds {:.1f} degrees".format(
            maximum_heading_change))

    monotonic_tolerance = 0.05
    outbound = projections[:farthest_index + 1]
    returning = projections[farthest_index:]
    if any(second + monotonic_tolerance < first
           for first, second in zip(outbound, outbound[1:])):
        errors.append("Outbound checkpoint projections are not monotonic")
    if any(second > first + monotonic_tolerance
           for first, second in zip(returning, returning[1:])):
        errors.append("Return checkpoint projections are not monotonic")

    return {
        "version": 1,
        "passed": not errors,
        "errors": errors,
        "checkpoint_count": len(checkpoints),
        "farthest_checkpoint_index": farthest_index,
        "maximum_reach_m": reach,
        "position_closure_m": closure,
        "heading_closure_deg": heading_closure,
        "maximum_cross_track_m": max(cross_track),
        "maximum_heading_change_deg": max(heading_changes),
        "minimum_stationary_dwell_s": min(dwell_values),
        "segment_distances_m": segment_distances,
        "checkpoints": checkpoint_rows,
        "thresholds": {
            "expected_step_m": expected_step,
            "step_tolerance_m": 0.10,
            "minimum_dwell_s": minimum_dwell,
            "minimum_reach_m": minimum_reach,
            "maximum_cross_track_m": maximum_cross_track,
            "maximum_heading_change_deg": maximum_heading_change,
            "maximum_closure_m": maximum_closure,
        },
    }


def normalize_duplicate_prefinal(results, maximum_position_delta=0.02,
                                  maximum_heading_delta=1.0):
    """Remove only an accidental checkpoint immediately before ``final``.

    The raw capture remains unchanged.  Normalization is deliberately narrow:
    exactly one extra checkpoint must exist, it must immediately precede the
    final checkpoint, and both working-odometry poses must be effectively the
    same.  Arbitrary extra or misplaced checkpoints remain protocol failures.
    """
    checkpoints = results.get("checkpoints", [])
    if len(checkpoints) != 14:
        raise ValueError(
            "Duplicate-prefinal normalization requires exactly 14 checkpoints")
    previous = checkpoints[-2]
    final = checkpoints[-1]
    if final.get("label") != "final":
        raise ValueError("Last checkpoint is not labeled final")
    if previous.get("label") in (None, "start", "final"):
        raise ValueError("Penultimate checkpoint is not an ordinary checkpoint")
    previous_pose = checkpoint_pose(previous)
    final_pose = checkpoint_pose(final)
    position_delta = math.hypot(
        final_pose[0] - previous_pose[0],
        final_pose[1] - previous_pose[1])
    heading_delta = abs(wrapped_degrees(final_pose[2] - previous_pose[2]))
    time_delta = float(final["time_unix"]) - float(previous["time_unix"])
    if time_delta < 0:
        raise ValueError("Final checkpoint predates the penultimate checkpoint")
    if position_delta > maximum_position_delta:
        raise ValueError(
            "Penultimate/final position delta exceeds {:.3f} m".format(
                maximum_position_delta))
    if heading_delta > maximum_heading_delta:
        raise ValueError(
            "Penultimate/final heading delta exceeds {:.1f} degrees".format(
                maximum_heading_delta))

    normalized = copy.deepcopy(results)
    removed = normalized["checkpoints"].pop(-2)
    evidence = {
        "applied": True,
        "method": "remove_duplicate_checkpoint_immediately_before_final",
        "raw_checkpoint_count": len(checkpoints),
        "normalized_checkpoint_count": len(normalized["checkpoints"]),
        "removed_index": len(checkpoints) - 2,
        "removed_label": removed.get("label"),
        "retained_label": final.get("label"),
        "position_delta_m": position_delta,
        "heading_delta_deg": heading_delta,
        "time_delta_s": time_delta,
        "thresholds": {
            "maximum_position_delta_m": maximum_position_delta,
            "maximum_heading_delta_deg": maximum_heading_delta,
        },
    }
    return normalized, evidence


def evaluate_with_duplicate_prefinal_normalization(results, trajectory):
    raw = evaluate(results, trajectory)
    try:
        normalized_results, evidence = normalize_duplicate_prefinal(results)
        normalized = evaluate(normalized_results, trajectory)
        error = None
    except (KeyError, TypeError, ValueError) as exc:
        normalized = None
        evidence = {"applied": False}
        error = str(exc)
    return {
        "version": 1,
        "passed": bool(normalized and normalized["passed"]),
        "raw_protocol": raw,
        "normalization": evidence,
        "normalization_error": error,
        "normalized_protocol": normalized,
    }


def evaluate_paths(results_path, trajectory_path, normalize_duplicate=False):
    results = json.loads(Path(results_path).read_text(encoding="utf-8"))
    trajectory = read_trajectory(trajectory_path)
    if normalize_duplicate:
        return evaluate_with_duplicate_prefinal_normalization(
            results, trajectory)
    return evaluate(results, trajectory)


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("results", type=Path)
    parser.add_argument("--trajectory", type=Path, required=True)
    parser.add_argument("--output", type=Path)
    parser.add_argument(
        "--normalize-duplicate-prefinal", action="store_true",
        help="audit and remove one pose-identical checkpoint before final")
    parsed = parser.parse_args(args)
    report = evaluate_paths(
        parsed.results, parsed.trajectory,
        normalize_duplicate=parsed.normalize_duplicate_prefinal)
    encoded = json.dumps(report, indent=2, sort_keys=True, allow_nan=False) + "\n"
    if parsed.output:
        parsed.output.write_text(encoded, encoding="utf-8")
    else:
        print(encoded, end="")
    print("STOP_SCAN_PROTOCOL {}".format(
        "PASS" if report["passed"] else "FAIL"), flush=True)
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
