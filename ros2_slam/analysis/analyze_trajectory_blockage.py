#!/usr/bin/env python3
"""Locate consecutive trajectory sections blocked after footprint inflation."""
from __future__ import print_function

import argparse
import csv
import json
import math
import re
from pathlib import Path

from analyze_map_navigation import OccupancyMap, inflated_blocked


KARTO_FINAL_PATTERN = re.compile(
    r"KARTO_SCAN_FINAL\s+state_id=(\d+)\s+"
    r"pose=\(([-+0-9.eE]+),([-+0-9.eE]+),([-+0-9.eE]+)\)")


def read_trajectory_samples(path, grid):
    samples = []
    with Path(path).open(newline="", encoding="utf-8") as stream:
        for row in csv.DictReader(stream):
            try:
                x_value = float(row["slam_x_m"])
                y_value = float(row["slam_y_m"])
                time_unix = float(row["time_unix"])
            except (KeyError, TypeError, ValueError):
                continue
            cell = grid.world_to_cell(x_value, y_value)
            sample = {
                "cell": cell,
                "in_bounds": grid.in_bounds(cell),
                "x_m": x_value,
                "y_m": y_value,
                "time_unix": time_unix,
                "elapsed_s": float(row.get("elapsed_s") or 0.0),
                "last_checkpoint": row.get("last_checkpoint") or None,
                "moving": str(row.get("moving", "0")).strip() == "1",
            }
            if samples and samples[-1]["cell"] == cell:
                samples[-1]["last_time_unix"] = time_unix
                samples[-1]["last_elapsed_s"] = sample["elapsed_s"]
                samples[-1]["moving"] = (
                    samples[-1]["moving"] or sample["moving"])
                if sample["last_checkpoint"]:
                    samples[-1]["last_checkpoint"] = sample["last_checkpoint"]
            else:
                sample["last_time_unix"] = time_unix
                sample["last_elapsed_s"] = sample["elapsed_s"]
                samples.append(sample)
    return samples


def read_karto_samples(path, grid):
    samples = []
    with Path(path).open(encoding="utf-8", errors="replace") as stream:
        for line in stream:
            match = KARTO_FINAL_PATTERN.search(line)
            if not match:
                continue
            state_id = int(match.group(1))
            x_value = float(match.group(2))
            y_value = float(match.group(3))
            cell = grid.world_to_cell(x_value, y_value)
            sample = {
                "cell": cell,
                "in_bounds": grid.in_bounds(cell),
                "x_m": x_value,
                "y_m": y_value,
                "state_id": state_id,
                "last_checkpoint": None,
                "moving": True,
            }
            if samples and samples[-1]["cell"] == cell:
                samples[-1]["last_state_id"] = state_id
            else:
                sample["last_state_id"] = state_id
                samples.append(sample)
    return samples


def group_blocked_samples(samples, blocked_flags):
    if len(samples) != len(blocked_flags):
        raise ValueError("Blocked flags must match trajectory samples")
    groups = []
    current = []
    for sample, is_blocked in zip(samples, blocked_flags):
        if is_blocked:
            current.append(sample)
        elif current:
            groups.append(current)
            current = []
    if current:
        groups.append(current)
    return groups


def classify_blocking(blocked_flags, occupied_flags):
    if len(blocked_flags) != len(occupied_flags):
        raise ValueError("Blocking flag sequences must have equal length")
    occupied_count = sum(
        bool(blocked) and bool(occupied)
        for blocked, occupied in zip(blocked_flags, occupied_flags))
    unknown_only_count = sum(
        bool(blocked) and not bool(occupied)
        for blocked, occupied in zip(blocked_flags, occupied_flags))
    return occupied_count, unknown_only_count


def summarize_group(group):
    checkpoints = []
    for sample in group:
        label = sample["last_checkpoint"]
        if label and label not in checkpoints:
            checkpoints.append(label)
    result = {
        "cells": len(group),
        "start_cell": list(group[0]["cell"]),
        "end_cell": list(group[-1]["cell"]),
        "start_world_m": [group[0]["x_m"], group[0]["y_m"]],
        "end_world_m": [group[-1]["x_m"], group[-1]["y_m"]],
        "moving_observed": any(sample["moving"] for sample in group),
        "checkpoint_context": checkpoints,
    }

    if "time_unix" in group[0]:
        result.update({
            "start_time_unix": group[0]["time_unix"],
            "end_time_unix": group[-1]["last_time_unix"],
            "start_elapsed_s": group[0]["elapsed_s"],
            "end_elapsed_s": group[-1]["last_elapsed_s"],
            "duration_s": max(
                0.0,
                group[-1]["last_time_unix"] - group[0]["time_unix"]),
        })
    if "state_id" in group[0]:
        result.update({
            "start_state_id": group[0]["state_id"],
            "end_state_id": group[-1]["last_state_id"],
        })
    return result


def analyze(map_yaml, trajectory=None, karto_log=None,
            robot_width=0.22, safety_margin=0.05):
    if (trajectory is None) == (karto_log is None):
        raise ValueError("Provide exactly one path source")
    grid = OccupancyMap(Path(map_yaml))
    clearance = robot_width / 2.0 + safety_margin
    blocked, radius_cells = inflated_blocked(
        grid, clearance, unknown_blocked=True)
    occupied_blocked, _ = inflated_blocked(
        grid, clearance, unknown_blocked=False)
    if trajectory is not None:
        samples = read_trajectory_samples(trajectory, grid)
        path_source_type = "recorded_slam_trajectory"
        path_source = trajectory
    else:
        samples = read_karto_samples(karto_log, grid)
        path_source_type = "replay_karto_final_states"
        path_source = karto_log
    flags = [
        (not sample["in_bounds"]) or
        bool(blocked[grid.index(*sample["cell"])])
        for sample in samples]
    occupied_flags = [
        sample["in_bounds"] and
        bool(occupied_blocked[grid.index(*sample["cell"])])
        for sample in samples]
    groups = group_blocked_samples(samples, flags)
    blocked_count = sum(flags)
    occupied_count, unknown_only_count = classify_blocking(
        flags, occupied_flags)
    return {
        "version": 1,
        "map_yaml": str(Path(map_yaml).resolve()),
        "path_source_type": path_source_type,
        "path_source": str(Path(path_source).resolve()),
        "required_center_clearance_m": clearance,
        "inflation_radius_cells": radius_cells,
        "trajectory_cells": len(samples),
        "out_of_bounds_cells": sum(
            not sample["in_bounds"] for sample in samples),
        "blocked_cells": blocked_count,
        "blocked_due_to_occupied_cells": occupied_count,
        "blocked_due_to_unknown_only_cells": unknown_only_count,
        "blocked_fraction": (
            blocked_count / float(len(samples)) if samples else None),
        "blocked_run_count": len(groups),
        "blocked_runs": [summarize_group(group) for group in groups],
    }


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("map_yaml", type=Path)
    sources = parser.add_mutually_exclusive_group(required=True)
    sources.add_argument("--trajectory", type=Path)
    sources.add_argument("--karto-log", type=Path)
    parser.add_argument("--robot-width", type=float, default=0.22)
    parser.add_argument("--safety-margin", type=float, default=0.05)
    parser.add_argument("--output", type=Path)
    parsed = parser.parse_args(args)
    for value in (parsed.robot_width, parsed.safety_margin):
        if not math.isfinite(value) or value < 0:
            parser.error("Robot width and safety margin must be nonnegative")
    if parsed.robot_width == 0:
        parser.error("Robot width must be positive")
    result = analyze(
        parsed.map_yaml, parsed.trajectory, parsed.karto_log,
        robot_width=parsed.robot_width,
        safety_margin=parsed.safety_margin)
    encoded = json.dumps(result, indent=2, sort_keys=True, allow_nan=False) + "\n"
    if parsed.output:
        parsed.output.write_text(encoded, encoding="utf-8")
    else:
        print(encoded, end="")


if __name__ == "__main__":
    main()
