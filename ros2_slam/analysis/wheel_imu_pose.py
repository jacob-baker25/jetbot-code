#!/usr/bin/env python3
"""Build a wheel-translation/IMU-yaw pose timeline from recorded evidence."""
from __future__ import print_function

import json
import math
from pathlib import Path
import sys


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "local_nodes"))

from wheel_imu_odometry_core import (  # noqa: E402
    WheelIntegrationError, WheelYawIntegrator)


class WheelPoseError(RuntimeError):
    pass


def load_wheel_frames(path):
    frames = []
    try:
        with Path(path).open("r", encoding="utf-8") as stream:
            for line_number, line in enumerate(stream, 1):
                if not line.strip():
                    continue
                row = json.loads(line)
                motor = row["motor"]
                frame = {
                    "sequence": int(row["sequence"]),
                    "receipt_unix": float(row["receipt_unix"]),
                    "left_velocity_ticks": float(
                        motor["left_velocity_ticks"]),
                    "right_velocity_ticks": float(
                        motor["right_velocity_ticks"]),
                }
                if not all(math.isfinite(value) for value in (
                        frame["receipt_unix"],
                        frame["left_velocity_ticks"],
                        frame["right_velocity_ticks"])):
                    raise WheelPoseError(
                        "nonfinite wheel frame at line {}".format(line_number))
                frames.append(frame)
    except (OSError, ValueError, KeyError, TypeError) as exc:
        raise WheelPoseError("cannot read wheel frames: {}".format(exc))
    if len(frames) < 2:
        raise WheelPoseError("at least two wheel frames are required")
    if any(current["receipt_unix"] <= previous["receipt_unix"]
           for previous, current in zip(frames, frames[1:])):
        raise WheelPoseError("wheel receipt timestamps must increase")
    return frames


def build_wheel_imu_pose_samples(frames, yaw_timeline, velocity_scale,
                                 maximum_gap_s=0.10):
    """Return pose samples at encoder receipt times covered by IMU yaw."""
    integrator = WheelYawIntegrator(
        velocity_scale, maximum_gap_s=maximum_gap_s)
    samples = []
    skipped_before_yaw = 0
    skipped_after_yaw = 0
    for frame in frames:
        stamp = frame["receipt_unix"]
        if stamp < yaw_timeline.times[0]:
            skipped_before_yaw += 1
            continue
        if stamp > yaw_timeline.times[-1]:
            skipped_after_yaw += 1
            continue
        yaw = yaw_timeline.interpolate(stamp)[2]
        try:
            x, y, integrated_yaw = integrator.update(
                stamp,
                frame["left_velocity_ticks"],
                frame["right_velocity_ticks"],
                yaw)
        except WheelIntegrationError as exc:
            raise WheelPoseError(str(exc))
        samples.append((stamp, x, y, integrated_yaw))
    if len(samples) < 2:
        raise WheelPoseError(
            "IMU yaw covers fewer than two wheel frames")
    summary = integrator.summary()
    summary.update({
        "input_frames": len(frames),
        "pose_samples": len(samples),
        "skipped_before_yaw": skipped_before_yaw,
        "skipped_after_yaw": skipped_after_yaw,
        "first_pose_stamp_s": samples[0][0],
        "last_pose_stamp_s": samples[-1][0],
        "yaw_source": "recorded_imu_yaw_odometry",
        "translation_source": "waveshare_raw_wheel_velocity",
    })
    return samples, summary
