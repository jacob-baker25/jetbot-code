#!/usr/bin/env python3
"""Integrate raw Waveshare wheel velocities at mapping checkpoints."""
from __future__ import print_function

import argparse
import json
import math
from pathlib import Path
import statistics

from analyze_wheel_checkpoints import load_frames, qualify_transport


def integrate_linear(frames, start_unix, end_unix, value):
    if end_unix <= start_unix:
        raise ValueError("integration interval must be positive")
    if (frames[0]["receipt_unix"] > start_unix or
            frames[-1]["receipt_unix"] < end_unix):
        raise ValueError("encoder capture does not cover checkpoint interval")
    total = 0.0
    samples = 0
    maximum_gap = 0.0
    for first, second in zip(frames, frames[1:]):
        first_time = first["receipt_unix"]
        second_time = second["receipt_unix"]
        if second_time <= start_unix or first_time >= end_unix:
            continue
        duration = second_time - first_time
        if duration <= 0.0:
            raise ValueError("encoder receipt timestamps must increase")
        lower = max(first_time, start_unix)
        upper = min(second_time, end_unix)
        if upper <= lower:
            continue
        first_value = float(value(first))
        second_value = float(value(second))
        lower_fraction = (lower - first_time) / duration
        upper_fraction = (upper - first_time) / duration
        lower_value = first_value + (second_value - first_value) * lower_fraction
        upper_value = first_value + (second_value - first_value) * upper_fraction
        total += 0.5 * (lower_value + upper_value) * (upper - lower)
        samples += 1
        maximum_gap = max(maximum_gap, duration)
    if not samples:
        raise ValueError("no encoder samples overlap checkpoint interval")
    return total, samples, maximum_gap


def integrate_segments(results, frames):
    checkpoints = results.get("checkpoints", [])
    if len(checkpoints) < 2:
        raise ValueError("at least two checkpoints are required")
    segments = []
    cumulative = 0.0
    positions = [{
        "index": checkpoints[0]["index"],
        "label": checkpoints[0]["label"],
        "mean_tick_seconds": 0.0,
    }]
    for first, second in zip(checkpoints, checkpoints[1:]):
        start = first["time_unix"]
        end = second["time_unix"]
        left, left_samples, left_gap = integrate_linear(
            frames, start, end,
            lambda row: row["motor"]["left_velocity_ticks"])
        right, right_samples, right_gap = integrate_linear(
            frames, start, end,
            lambda row: row["motor"]["right_velocity_ticks"])
        mean = 0.5 * (left + right)
        cumulative += mean
        segments.append({
            "from": first["label"],
            "to": second["label"],
            "duration_s": end - start,
            "left_tick_seconds": left,
            "right_tick_seconds": right,
            "mean_tick_seconds": mean,
            "right_minus_left_tick_seconds": right - left,
            "integration_intervals": min(left_samples, right_samples),
            "maximum_receipt_gap_s": max(left_gap, right_gap),
        })
        positions.append({
            "index": second["index"],
            "label": second["label"],
            "mean_tick_seconds": cumulative,
        })
    return {"segments": segments, "positions": positions}


def fit_scale(segments, expected_positions_m):
    if len(expected_positions_m) != len(segments) + 1:
        raise ValueError("expected positions must match checkpoint count")
    observations = []
    for segment, first, second in zip(
            segments, expected_positions_m, expected_positions_m[1:]):
        expected_delta = second - first
        raw = segment["mean_tick_seconds"]
        if expected_delta != 0.0:
            if raw == 0.0:
                raise ValueError("moving segment has zero wheel velocity integral")
            observations.append((raw, expected_delta))
    if not observations:
        raise ValueError("no moving calibration segments")
    def fit(values):
        denominator = sum(raw * raw for raw, unused in values)
        return sum(raw * expected for raw, expected in values) / denominator

    scale = fit(observations)
    individual = [expected / raw for raw, expected in observations]
    leave_one_out = []
    if len(observations) > 1:
        for held_index, (held_raw, held_expected) in enumerate(observations):
            training = [row for index, row in enumerate(observations)
                        if index != held_index]
            held_scale = fit(training)
            predicted = held_raw * held_scale
            leave_one_out.append({
                "held_moving_segment": held_index,
                "fitted_scale": held_scale,
                "expected_delta_m": held_expected,
                "predicted_delta_m": predicted,
                "absolute_error_m": abs(predicted - held_expected),
            })
    directional = {}
    for label, predicate in (
            ("positive", lambda value: value > 0.0),
            ("negative", lambda value: value < 0.0)):
        selected = [row for row in observations if predicate(row[1])]
        if selected:
            directional[label] = {
                "moving_segments": len(selected),
                "meters_per_tick_second": fit(selected),
            }
    return {
        "meters_per_tick_second": scale,
        "moving_segments": len(observations),
        "individual_scale_estimates": individual,
        "individual_scale_mean": statistics.mean(individual),
        "individual_scale_stdev": (
            statistics.stdev(individual) if len(individual) > 1 else 0.0),
        "leave_one_segment_out": leave_one_out,
        "directional_scale_estimates": directional,
        "calibration_only": True,
    }


def evaluate(integrated, expected_positions_m, scale,
             error_per_meter=0.05, maximum_closure_m=0.05,
             maximum_wheel_disagreement_m=0.05):
    positions = integrated["positions"]
    if len(positions) != len(expected_positions_m):
        raise ValueError("expected positions must match checkpoint count")
    measurements = []
    for position, expected in zip(positions, expected_positions_m):
        measured = position["mean_tick_seconds"] * scale
        error = abs(measured - expected)
        allowed = abs(expected) * error_per_meter
        is_closure = expected == 0.0 and position is not positions[0]
        passed = (error <= maximum_closure_m if is_closure else
                  expected == 0.0 or error <= allowed)
        measurements.append({
            "index": position["index"],
            "label": position["label"],
            "expected_position_m": expected,
            "measured_position_m": measured,
            "absolute_error_m": error,
            "maximum_allowed_error_m": (
                maximum_closure_m if is_closure else allowed),
            "passed": passed,
        })
    segment_measurements = []
    for segment in integrated["segments"]:
        disagreement = abs(
            segment["right_minus_left_tick_seconds"] * scale)
        row = dict(segment)
        row.update({
            "estimated_distance_m": segment["mean_tick_seconds"] * scale,
            "wheel_disagreement_m": disagreement,
            "wheel_disagreement_passed": (
                disagreement <= maximum_wheel_disagreement_m),
        })
        segment_measurements.append(row)
    return {
        "velocity_scale_m_per_tick_second": scale,
        "distance_error_per_meter": error_per_meter,
        "maximum_closure_m": maximum_closure_m,
        "maximum_wheel_disagreement_m": maximum_wheel_disagreement_m,
        "measurements": measurements,
        "segments": segment_measurements,
        "position_passed": all(row["passed"] for row in measurements),
        "wheel_agreement_passed": all(
            row["wheel_disagreement_passed"] for row in segment_measurements),
        "passed": all(row["passed"] for row in measurements) and all(
            row["wheel_disagreement_passed"] for row in segment_measurements),
    }


def parse_distances(text):
    values = [float(value) for value in text.split(",")]
    if not values or any(not math.isfinite(value) for value in values):
        raise ValueError("expected positions must be finite")
    return values


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("results", type=Path)
    parser.add_argument("frames", type=Path)
    parser.add_argument("--summary", type=Path, required=True)
    parser.add_argument("--expected-positions", required=True)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--fit-scale", action="store_true")
    group.add_argument("--velocity-scale", type=float)
    parser.add_argument("--distance-error-per-meter", type=float, default=0.05)
    parser.add_argument("--maximum-closure", type=float, default=0.05)
    parser.add_argument("--maximum-wheel-disagreement", type=float, default=0.05)
    parser.add_argument("--minimum-rate", type=float, default=45.0)
    parser.add_argument("--maximum-gap", type=float, default=0.1)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args(argv)

    expected = parse_distances(args.expected_positions)
    results = json.loads(args.results.read_text())
    frames = load_frames(args.frames)
    integrated = integrate_segments(results, frames)
    if len(expected) != len(integrated["positions"]):
        parser.error("expected positions must match checkpoint count")
    calibration = fit_scale(integrated["segments"], expected) if args.fit_scale else None
    scale = (calibration["meters_per_tick_second"] if calibration else
             args.velocity_scale)
    if not math.isfinite(scale) or scale == 0.0:
        parser.error("velocity scale must be finite and nonzero")
    transport = qualify_transport(
        json.loads(args.summary.read_text()), args.minimum_rate, args.maximum_gap)
    qualification = evaluate(
        integrated, expected, scale, args.distance_error_per_meter,
        args.maximum_closure, args.maximum_wheel_disagreement)
    report = {
        "version": 1,
        "mode": "calibration" if calibration else "validation",
        "transport_qualification": transport,
        "calibration": calibration,
        "wheel_velocity_qualification": qualification,
        "passed": transport["passed"] and qualification["passed"] and
        calibration is None,
    }
    encoded = json.dumps(report, indent=2, allow_nan=False, sort_keys=True)
    if args.output:
        args.output.write_text(encoded + "\n")
    print("WHEEL_VELOCITY_ANALYSIS " + json.dumps(
        report, allow_nan=False, sort_keys=True))
    if calibration:
        print("WHEEL_VELOCITY_CALIBRATION_ONLY scale={:.12f}".format(scale))
        return 0 if transport["passed"] else 2
    return 0 if report["passed"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
