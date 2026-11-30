#!/usr/bin/env python3
"""Find persistent robot-fixed short returns in a recorded LaserScan stream.

The audit is read-only and does not run SLAM.  A physical obstruction attached
to the robot should occupy the same narrow scan-angle bins over most of a route,
remain close to the laser, and have a small range spread even while the room
geometry changes.  The report intentionally does not create a mask; it only
authorizes a later one-factor replay if the evidence is strong enough.
"""
from __future__ import print_function

import argparse
import csv
import json
import math
from pathlib import Path
import sqlite3


class AngularReturnError(RuntimeError):
    pass


def normalize_degrees(value):
    return (float(value) + 180.0) % 360.0 - 180.0


def percentile(sorted_values, fraction):
    if not sorted_values:
        return None
    position = fraction * (len(sorted_values) - 1)
    lower = int(math.floor(position))
    upper = int(math.ceil(position))
    if lower == upper:
        return sorted_values[lower]
    ratio = position - lower
    return (sorted_values[lower] * (1.0 - ratio)
            + sorted_values[upper] * ratio)


def open_read_only(path):
    path = Path(path).resolve()
    if not path.is_file():
        raise AngularReturnError(
            "Capture database does not exist: {}".format(path))
    return sqlite3.connect(path.as_uri() + "?mode=ro", uri=True)


def contiguous_sectors(indices, count):
    """Return inclusive contiguous index sectors, merging across bin zero."""
    selected = sorted(set(indices))
    if not selected:
        return []
    sectors = [[selected[0], selected[0]]]
    for index in selected[1:]:
        if index == sectors[-1][1] + 1:
            sectors[-1][1] = index
        else:
            sectors.append([index, index])
    if (len(sectors) > 1 and sectors[0][0] == 0
            and sectors[-1][1] == count - 1):
        sectors[0] = [sectors[-1][0], sectors[0][1]]
        sectors.pop()
    return sectors


def analyze(database, near_range=0.50, minimum_observation_fraction=0.75,
            minimum_near_fraction=0.70, maximum_iqr=0.05,
            laser_yaw=math.pi):
    connection = open_read_only(database)
    try:
        rows = connection.execute(
            "SELECT payload FROM messages WHERE topic='/scan_slam' "
            "ORDER BY sequence")
        samples = None
        angles = None
        scans = 0
        range_min = None
        range_max = None
        for encoded, in rows:
            scan = json.loads(encoded)
            ranges = scan.get("ranges", [])
            if samples is None:
                if len(ranges) < 2:
                    raise AngularReturnError(
                        "LaserScan must contain at least two bins")
                samples = [[] for unused in ranges]
                angle_min = float(scan["angle_min"])
                angle_increment = float(scan["angle_increment"])
                angles = [angle_min + index * angle_increment
                          for index in range(len(ranges))]
                range_min = float(scan["range_min"])
                range_max = float(scan["range_max"])
            elif len(ranges) != len(samples):
                raise AngularReturnError(
                    "LaserScan bin count changed during capture")
            scans += 1
            for index, value in enumerate(ranges):
                if value is None:
                    continue
                value = float(value)
                if math.isfinite(value) and range_min <= value <= range_max:
                    samples[index].append(value)
        if not scans or samples is None:
            raise AngularReturnError("Capture contains no /scan_slam messages")

        bins = []
        candidates = []
        for index, values in enumerate(samples):
            values.sort()
            observed = len(values)
            observation_fraction = observed / float(scans)
            near_count = sum(value <= near_range for value in values)
            near_fraction_all = near_count / float(scans)
            near_fraction_observed = (
                near_count / float(observed) if observed else 0.0)
            p25 = percentile(values, 0.25)
            median = percentile(values, 0.50)
            p75 = percentile(values, 0.75)
            iqr = p75 - p25 if p25 is not None else None
            candidate = bool(
                observation_fraction >= minimum_observation_fraction
                and near_fraction_all >= minimum_near_fraction
                and median is not None and median <= near_range
                and iqr is not None and iqr <= maximum_iqr)
            if candidate:
                candidates.append(index)
            bins.append({
                "index": index,
                "scan_angle_deg": normalize_degrees(math.degrees(angles[index])),
                "base_angle_deg": normalize_degrees(
                    math.degrees(angles[index] + laser_yaw)),
                "observations": observed,
                "observation_fraction": observation_fraction,
                "near_count": near_count,
                "near_fraction_all_scans": near_fraction_all,
                "near_fraction_observed": near_fraction_observed,
                "minimum_m": values[0] if values else None,
                "p25_m": p25,
                "median_m": median,
                "p75_m": p75,
                "maximum_m": values[-1] if values else None,
                "iqr_m": iqr,
                "persistent_near_candidate": candidate,
            })

        sectors = []
        for start, end in contiguous_sectors(candidates, len(samples)):
            sector_indices = (
                list(range(start, len(samples))) + list(range(0, end + 1))
                if start > end else list(range(start, end + 1)))
            sectors.append({
                "start_index": start,
                "end_index": end,
                "bins": len(sector_indices),
                "start_scan_angle_deg": bins[start]["scan_angle_deg"],
                "end_scan_angle_deg": bins[end]["scan_angle_deg"],
                "start_base_angle_deg": bins[start]["base_angle_deg"],
                "end_base_angle_deg": bins[end]["base_angle_deg"],
                "minimum_median_m": min(
                    bins[index]["median_m"] for index in sector_indices),
                "maximum_iqr_m": max(
                    bins[index]["iqr_m"] for index in sector_indices),
            })
        ranked = sorted(
            bins,
            key=lambda row: (
                -row["near_fraction_all_scans"],
                row["median_m"] if row["median_m"] is not None
                else float("inf")))
        return {
            "version": 1,
            "database": str(Path(database).resolve()),
            "scan_count": scans,
            "bin_count": len(samples),
            "range_min_m": range_min,
            "range_max_m": range_max,
            "laser_yaw_rad": laser_yaw,
            "criteria": {
                "near_range_m": near_range,
                "minimum_observation_fraction": minimum_observation_fraction,
                "minimum_near_fraction_all_scans": minimum_near_fraction,
                "maximum_iqr_m": maximum_iqr,
            },
            "persistent_near_candidate_bins": len(candidates),
            "persistent_near_sectors": sectors,
            "top_near_bins": ranked[:20],
            "bins": bins,
            "interpretation": (
                "A mask is justified only for a narrow persistent-near sector "
                "that agrees with measured robot geometry. No candidate is "
                "also a valid result and must not be converted into a mask."),
        }
    finally:
        connection.close()


def write_csv(path, rows):
    fields = list(rows[0]) if rows else []
    with Path(path).open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--database", type=Path, required=True)
    parser.add_argument("--output-json", type=Path, required=True)
    parser.add_argument("--output-csv", type=Path, required=True)
    parser.add_argument("--near-range", type=float, default=0.50)
    parser.add_argument("--minimum-observation-fraction", type=float,
                        default=0.75)
    parser.add_argument("--minimum-near-fraction", type=float, default=0.70)
    parser.add_argument("--maximum-iqr", type=float, default=0.05)
    parser.add_argument("--laser-yaw", type=float, default=math.pi)
    args = parser.parse_args(argv)
    if args.output_json.exists() or args.output_csv.exists():
        parser.error("output paths must not already exist")
    if args.near_range <= 0 or args.maximum_iqr < 0:
        parser.error("range must be positive and IQR must be nonnegative")
    for label, value in (
            ("minimum observation fraction", args.minimum_observation_fraction),
            ("minimum near fraction", args.minimum_near_fraction)):
        if not 0 <= value <= 1:
            parser.error(label + " must be in [0, 1]")
    report = analyze(
        args.database, near_range=args.near_range,
        minimum_observation_fraction=args.minimum_observation_fraction,
        minimum_near_fraction=args.minimum_near_fraction,
        maximum_iqr=args.maximum_iqr, laser_yaw=args.laser_yaw)
    args.output_json.write_text(
        json.dumps(report, indent=2, sort_keys=True, allow_nan=False) + "\n",
        encoding="utf-8")
    write_csv(args.output_csv, report["bins"])
    print("LIDAR_ANGULAR_RETURN_AUDIT " + json.dumps({
        "scan_count": report["scan_count"],
        "bin_count": report["bin_count"],
        "criteria": report["criteria"],
        "persistent_near_candidate_bins": report[
            "persistent_near_candidate_bins"],
        "persistent_near_sectors": report["persistent_near_sectors"],
        "top_near_bins": report["top_near_bins"],
    }, sort_keys=True), flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
