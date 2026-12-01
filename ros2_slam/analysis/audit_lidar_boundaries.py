#!/usr/bin/env python3
"""Audit passive RPLIDAR revolution boundaries and raw acquisition order."""
import argparse
import json
import math
from pathlib import Path


NANOSECONDS = 1000000000


def percentile(values, fraction):
    if not values:
        return 0.0
    ordered = sorted(values)
    index = int(math.ceil(fraction * len(ordered))) - 1
    return ordered[max(0, min(index, len(ordered) - 1))]


def distribution(values):
    if not values:
        return {"count": 0}
    return {
        "count": len(values),
        "minimum": min(values),
        "median": percentile(values, .50),
        "p95": percentile(values, .95),
        "p99": percentile(values, .99),
        "maximum": max(values),
    }


def stamp_seconds(stamp):
    return (int(stamp["sec"])
            + int(stamp["nanosec"]) / float(NANOSECONDS))


def signed_angle_step(current, previous):
    return (float(current) - float(previous) + 180.0) % 360.0 - 180.0


def audit(path):
    rows = []
    with Path(path).open() as stream:
        for line_number, line in enumerate(stream, 1):
            try:
                rows.append(json.loads(line))
            except Exception as exc:
                raise ValueError(
                    "Invalid JSON on line {}: {}".format(line_number, exc))
    if not rows:
        raise ValueError("LiDAR boundary capture is empty")

    durations = []
    published_durations = []
    stamp_delays = []
    delivery_delays = []
    conversion_delays = []
    first_ray_stamp_delays = []
    duration_differences = []
    published_duration_outliers = []
    angle_steps = []
    raw_points = 0
    boundary_chain_errors = 0
    previous_end = None

    for index, row in enumerate(rows):
        if row.get("schema") != 2 or not row.get("scan_boundary_timing"):
            raise ValueError(
                "Row {} lacks schema-2 boundary timing".format(index))
        timing = row["scan_boundary_timing"]
        start = float(timing["start_mono_s"])
        end = float(timing["end_mono_s"])
        duration = end - start
        if not math.isfinite(duration) or duration <= 0:
            raise ValueError("Row {} has invalid duration".format(index))
        if previous_end is not None and abs(start - previous_end) > 1e-6:
            boundary_chain_errors += 1
        previous_end = end
        durations.append(duration)

        published = float(row["published_scan_time_s"])
        published_durations.append(published)
        duration_differences.append(published - duration)
        if abs(published - duration) > .01:
            published_duration_outliers.append({
                "row": index,
                "published_scan_time_s": published,
                "boundary_duration_s": duration,
                "difference_s": published - duration,
            })
        boundary_end_unix = float(timing["end_unix_s"])
        boundary_start_unix = float(timing["start_unix_s"])
        bridge_entry = float(row["receipt_unix_s"])
        publish_stamp = stamp_seconds(row["stamp"])
        delivery_delays.append(bridge_entry - boundary_end_unix)
        conversion_delays.append(publish_stamp - bridge_entry)
        stamp_delays.append(publish_stamp - boundary_end_unix)
        first_ray_stamp_delays.append(publish_stamp - boundary_start_unix)

        points = row["raw_clockwise_quality_angle_deg_distance_mm"]
        raw_points += len(points)
        angles = [float(point[1]) for point in points]
        angle_steps.extend(
            signed_angle_step(current, previous)
            for previous, current in zip(angles, angles[1:]))

    positive_steps = sum(step > 0 for step in angle_steps)
    negative_steps = sum(step < 0 for step in angle_steps)
    result = {
        "version": 1,
        "capture": str(Path(path).resolve()),
        "rows": len(rows),
        "raw_points": raw_points,
        "boundary_chain_errors": boundary_chain_errors,
        "boundary_duration_s": distribution(durations),
        "published_scan_time_s": distribution(published_durations),
        "published_minus_boundary_duration_s": distribution(
            duration_differences),
        "published_duration_outliers_over_0_010_s": (
            published_duration_outliers),
        "boundary_end_to_bridge_entry_s": distribution(delivery_delays),
        "bridge_entry_to_publish_stamp_s": distribution(conversion_delays),
        "boundary_end_to_publish_stamp_s": distribution(stamp_delays),
        "boundary_start_to_publish_stamp_s": distribution(
            first_ray_stamp_delays),
        "raw_angle_order": {
            "steps": len(angle_steps),
            "positive_steps": positive_steps,
            "negative_steps": negative_steps,
            "positive_fraction": (
                positive_steps / float(len(angle_steps))
                if angle_steps else 0.0),
            "signed_step_deg": distribution(angle_steps),
        },
    }
    return result


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture", type=Path)
    parser.add_argument("--output", type=Path)
    parsed = parser.parse_args(args)
    result = audit(parsed.capture)
    encoded = json.dumps(result, indent=2, sort_keys=True, allow_nan=False)
    if parsed.output is not None:
        parsed.output.write_text(encoded + "\n", encoding="utf-8")
    print("LIDAR_BOUNDARY_AUDIT " + json.dumps(
        result, sort_keys=True, allow_nan=False))


if __name__ == "__main__":
    main()
