#!/usr/bin/env python3
"""Pure timestamp selection for the RPLIDAR bridge."""

import math


VALID_MODELS = ("publish", "boundary_end")


def split_unix_seconds(value):
    value = float(value)
    if not math.isfinite(value) or value < 0.0:
        raise ValueError("scan stamp must be finite and nonnegative")
    seconds = int(math.floor(value))
    nanoseconds = int(round((value - seconds) * 1000000000.0))
    if nanoseconds >= 1000000000:
        seconds += 1
        nanoseconds -= 1000000000
    return seconds, nanoseconds


def select_scan_timing(model, publish_unix_s, previous_publish_unix_s,
                       boundary, count):
    if model not in VALID_MODELS:
        raise ValueError("unknown LiDAR stamp model: " + str(model))
    if not isinstance(count, int) or count < 2:
        raise ValueError("LiDAR bin count must be at least two")
    publish_interval = float(publish_unix_s) - float(previous_publish_unix_s)
    if model == "publish":
        stamp = float(publish_unix_s)
        scan_time = publish_interval
    else:
        if boundary is None:
            raise ValueError("boundary-end stamping requires measured timing")
        stamp = float(boundary["end_unix_s"])
        scan_time = float(boundary["duration_s"])
    if (not math.isfinite(scan_time)) or scan_time <= 0.0:
        raise ValueError("scan duration must be finite and positive")
    seconds, nanoseconds = split_unix_seconds(stamp)
    return {
        "sec": seconds,
        "nanosec": nanoseconds,
        "scan_time_s": scan_time,
        "time_increment_s": scan_time / float(count),
    }
