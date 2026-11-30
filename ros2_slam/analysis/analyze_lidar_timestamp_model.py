#!/usr/bin/env python3
"""Audit the legacy bridge's LaserScan timestamp model from a replay database.

The bridge measures ``scan_time`` at entry to ``publish_scan`` but stamps the
message after Cartesian conversion.  For scan i, therefore::

    header_interval_i - scan_time_i = conversion_i - conversion_(i-1)

Accumulating those differences reconstructs conversion delay up to one unknown
constant.  Shifting the minimum reconstructed delay to zero gives a conservative
lower bound without changing the capture or assuming a particular correction.
"""
from __future__ import print_function

import argparse
import json
import math
from pathlib import Path
import sqlite3
import sys


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "local_nodes"))

from lidar_deskew import (  # noqa: E402
    PoseTimeline, pose_samples_from_connection, stamp_seconds)


class TimestampAuditError(RuntimeError):
    pass


def percentile(values, fraction):
    if not values:
        return None
    ordered = sorted(values)
    position = fraction * (len(ordered) - 1)
    lower = int(math.floor(position))
    upper = int(math.ceil(position))
    if lower == upper:
        return ordered[lower]
    ratio = position - lower
    return ordered[lower] * (1.0 - ratio) + ordered[upper] * ratio


def distribution(values):
    return {
        "count": len(values),
        "minimum": min(values) if values else None,
        "median": percentile(values, 0.50),
        "p95": percentile(values, 0.95),
        "p99": percentile(values, 0.99),
        "maximum": max(values) if values else None,
        "mean": sum(values) / float(len(values)) if values else None,
    }


def open_read_only(path):
    path = Path(path).resolve()
    if not path.is_file():
        raise TimestampAuditError(
            "Capture database does not exist: {}".format(path))
    return sqlite3.connect(path.as_uri() + "?mode=ro", uri=True)


def load_scans(connection):
    scans = []
    for sequence, receipt_unix, encoded in connection.execute(
            "SELECT sequence, receipt_unix, payload FROM messages "
            "WHERE topic='/scan' ORDER BY sequence"):
        payload = json.loads(encoded)
        scans.append({
            "sequence": int(sequence),
            "receipt_unix": float(receipt_unix),
            "stamp": stamp_seconds(payload["header"]),
            "scan_time": float(payload["scan_time"]),
        })
    if len(scans) < 3:
        raise TimestampAuditError("At least three /scan messages are required")
    if any(current["stamp"] <= previous["stamp"]
           for previous, current in zip(scans, scans[1:])):
        raise TimestampAuditError("LaserScan stamps must increase")
    return scans


def reconstruct_conversion_lower_bounds(scans):
    relative = [0.0]
    interval_errors = []
    for previous, current in zip(scans, scans[1:]):
        header_interval = current["stamp"] - previous["stamp"]
        error = header_interval - current["scan_time"]
        interval_errors.append(error)
        relative.append(relative[-1] + error)
    shift = -min(relative)
    lower_bounds = [value + shift for value in relative]
    return lower_bounds, interval_errors, shift


def pose_effects(scans, delays, timeline):
    translations = []
    rotations = []
    uncovered = 0
    for scan, delay in zip(scans, delays):
        corrected_stamp = scan["stamp"] - delay
        if not timeline.covers(corrected_stamp, scan["stamp"]):
            uncovered += 1
            continue
        corrected = timeline.interpolate(corrected_stamp)
        stamped = timeline.interpolate(scan["stamp"])
        translations.append(math.hypot(
            stamped[0] - corrected[0], stamped[1] - corrected[1]))
        rotations.append(abs(math.degrees(stamped[2] - corrected[2])))
    return {
        "covered_scans": len(translations),
        "uncovered_scans": uncovered,
        "translation_m": distribution(translations),
        "rotation_deg": distribution(rotations),
    }


def analyze(database):
    connection = open_read_only(database)
    try:
        scans = load_scans(connection)
        lower_bounds, interval_errors, shift = (
            reconstruct_conversion_lower_bounds(scans))
        header_intervals = [
            current["stamp"] - previous["stamp"]
            for previous, current in zip(scans, scans[1:])]
        scan_times = [scan["scan_time"] for scan in scans[1:]]
        receipt_latencies = [
            scan["receipt_unix"] - scan["stamp"] for scan in scans]
        try:
            timeline = PoseTimeline(pose_samples_from_connection(connection))
            effects = pose_effects(scans, lower_bounds, timeline)
        except Exception as exc:
            effects = {"error": str(exc)}
        ranked = sorted(
            zip(scans, lower_bounds), key=lambda item: item[1], reverse=True)
        return {
            "version": 1,
            "database": str(Path(database).resolve()),
            "model": (
                "stamp_i=publish_entry_i+conversion_i; "
                "scan_time_i=publish_entry_i-publish_entry_(i-1)"),
            "scan_count": len(scans),
            "header_interval_s": distribution(header_intervals),
            "reported_scan_time_s": distribution(scan_times),
            "header_interval_minus_scan_time_s": distribution(
                interval_errors),
            "reconstructed_conversion_lower_bound_s": distribution(
                lower_bounds),
            "lower_bound_zero_shift_s": shift,
            "recorder_receipt_minus_header_s": distribution(
                receipt_latencies),
            "lower_bound_threshold_counts": {
                "above_0_005_s": sum(value > 0.005 for value in lower_bounds),
                "above_0_010_s": sum(value > 0.010 for value in lower_bounds),
                "above_0_020_s": sum(value > 0.020 for value in lower_bounds),
                "above_0_050_s": sum(value > 0.050 for value in lower_bounds),
                "above_0_100_s": sum(value > 0.100 for value in lower_bounds),
            },
            "pose_effect_of_lower_bound": effects,
            "largest_reconstructed_delays": [
                {
                    "sequence": scan["sequence"],
                    "stamp": scan["stamp"],
                    "scan_time_s": scan["scan_time"],
                    "conversion_lower_bound_s": delay,
                }
                for scan, delay in ranked[:20]
            ],
            "interpretation": (
                "The reconstructed delay is a lower bound because its unknown "
                "constant is chosen so the minimum is zero. A material pose "
                "effect authorizes an offline timestamp-corrected replay, not "
                "an immediate live timestamp change."),
        }
    finally:
        connection.close()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--database", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args(argv)
    if args.output.exists():
        parser.error("output path already exists")
    report = analyze(args.database)
    args.output.write_text(
        json.dumps(report, indent=2, sort_keys=True, allow_nan=False) + "\n",
        encoding="utf-8")
    print("LIDAR_TIMESTAMP_MODEL_AUDIT " + json.dumps({
        "scan_count": report["scan_count"],
        "reconstructed_conversion_lower_bound_s": report[
            "reconstructed_conversion_lower_bound_s"],
        "lower_bound_threshold_counts": report[
            "lower_bound_threshold_counts"],
        "recorder_receipt_minus_header_s": report[
            "recorder_receipt_minus_header_s"],
        "pose_effect_of_lower_bound": report[
            "pose_effect_of_lower_bound"],
    }, sort_keys=True), flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
