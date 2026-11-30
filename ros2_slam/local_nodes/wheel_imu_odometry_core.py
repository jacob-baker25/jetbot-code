#!/usr/bin/env python3
"""Pure planar integration of calibrated wheel velocity with external yaw."""
from __future__ import print_function

import math


class WheelIntegrationError(RuntimeError):
    pass


class PeriodicPublishGate(object):
    """Bound output rate without dropping any samples from integration."""

    TIMESTAMP_EPSILON_S = 1e-9

    def __init__(self, rate_hz):
        if not math.isfinite(rate_hz) or rate_hz <= 0.0:
            raise ValueError("publish rate must be finite and positive")
        self.period_s = 1.0 / float(rate_hz)
        self.next_publish_s = None

    def ready(self, timestamp_s):
        if not math.isfinite(timestamp_s):
            raise ValueError("publish timestamp must be finite")
        if self.next_publish_s is None:
            self.next_publish_s = timestamp_s + self.period_s
            return True
        comparison_time_s = timestamp_s + self.TIMESTAMP_EPSILON_S
        if comparison_time_s >= self.next_publish_s:
            while self.next_publish_s <= comparison_time_s:
                self.next_publish_s += self.period_s
            return True
        return False


def wrapped_delta(first, second):
    return math.atan2(math.sin(second - first), math.cos(second - first))


class WheelYawIntegrator(object):
    """Integrate mean wheel velocity along an independently measured heading.

    Wheel values are the signed raw velocity fields from the Waveshare RP2040.
    ``velocity_scale`` converts one velocity tick sustained for one second to
    meters.  Yaw is supplied independently (the qualified Phidget yaw in this
    project), so differential wheel distance is retained only as a diagnostic.
    """

    def __init__(self, velocity_scale, maximum_gap_s=0.10):
        values = (velocity_scale, maximum_gap_s)
        if not all(math.isfinite(value) for value in values):
            raise ValueError("wheel integration parameters must be finite")
        if velocity_scale == 0.0:
            raise ValueError("wheel velocity scale must be nonzero")
        if maximum_gap_s <= 0.0:
            raise ValueError("maximum wheel gap must be positive")
        self.velocity_scale = float(velocity_scale)
        self.maximum_gap_s = float(maximum_gap_s)
        self.initialized = False
        self.last_timestamp_s = None
        self.last_left_ticks = None
        self.last_right_ticks = None
        self.last_yaw = None
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.left_distance_m = 0.0
        self.right_distance_m = 0.0
        self.maximum_gap_observed_s = 0.0
        self.intervals = 0

    def update(self, timestamp_s, left_ticks, right_ticks, yaw_rad):
        values = (timestamp_s, left_ticks, right_ticks, yaw_rad)
        if not all(math.isfinite(float(value)) for value in values):
            raise WheelIntegrationError("nonfinite wheel or yaw input")
        timestamp_s = float(timestamp_s)
        left_ticks = float(left_ticks)
        right_ticks = float(right_ticks)
        yaw_rad = float(yaw_rad)

        if not self.initialized:
            self.initialized = True
            self.last_timestamp_s = timestamp_s
            self.last_left_ticks = left_ticks
            self.last_right_ticks = right_ticks
            self.last_yaw = yaw_rad
            self.yaw = yaw_rad
            return self.pose()

        gap = timestamp_s - self.last_timestamp_s
        if gap <= 0.0:
            raise WheelIntegrationError(
                "wheel receipt timestamp did not increase")
        self.maximum_gap_observed_s = max(
            self.maximum_gap_observed_s, gap)
        if gap > self.maximum_gap_s:
            raise WheelIntegrationError(
                "wheel receipt gap {:.6f}s exceeds {:.6f}s".format(
                    gap, self.maximum_gap_s))

        left_distance = self.velocity_scale * 0.5 * (
            self.last_left_ticks + left_ticks) * gap
        right_distance = self.velocity_scale * 0.5 * (
            self.last_right_ticks + right_ticks) * gap
        distance = 0.5 * (left_distance + right_distance)
        yaw_change = wrapped_delta(self.last_yaw, yaw_rad)
        midpoint_yaw = self.last_yaw + 0.5 * yaw_change
        self.x += distance * math.cos(midpoint_yaw)
        self.y += distance * math.sin(midpoint_yaw)
        self.yaw = self.last_yaw + yaw_change
        self.left_distance_m += left_distance
        self.right_distance_m += right_distance
        self.intervals += 1
        self.last_timestamp_s = timestamp_s
        self.last_left_ticks = left_ticks
        self.last_right_ticks = right_ticks
        self.last_yaw = self.yaw
        return self.pose()

    def pose(self):
        return self.x, self.y, self.yaw

    def linear_velocity(self):
        if not self.initialized:
            return 0.0
        return self.velocity_scale * 0.5 * (
            self.last_left_ticks + self.last_right_ticks)

    def summary(self):
        return {
            "velocity_scale_m_per_tick_second": self.velocity_scale,
            "maximum_allowed_gap_s": self.maximum_gap_s,
            "maximum_observed_gap_s": self.maximum_gap_observed_s,
            "integration_intervals": self.intervals,
            "left_distance_m": self.left_distance_m,
            "right_distance_m": self.right_distance_m,
            "wheel_disagreement_m": abs(
                self.right_distance_m - self.left_distance_m),
            "final_pose": {
                "x_m": self.x,
                "y_m": self.y,
                "yaw_rad": self.yaw,
            },
        }
