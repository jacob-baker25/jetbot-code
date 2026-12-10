#!/usr/bin/env python3
"""Pure command-mixing and safety state machine; no ROS or motor imports.

All scale, polarity, timeout, and limit values are constructor requirements so
the core cannot silently claim hardware calibration. A later adapter may feed
it ROS messages, but only after wheels-up and low-speed lab qualification.
"""
from __future__ import print_function

import math


REQUIRED_HEALTH_STREAMS = ("odometry", "scan", "localization")


def finite(value):
    return isinstance(value, (int, float)) and math.isfinite(float(value))


def clamp(value, lower, upper):
    return max(lower, min(upper, value))


class CommandSafetyCore(object):
    def __init__(self, max_linear, max_angular, linear_gain, angular_gain,
                 command_timeout, health_timeout,
                 left_polarity, right_polarity,
                 left_gain=1.0, right_gain=1.0,
                 max_output=1.0, max_output_delta_per_s=None):
        positive = {
            "max_linear": max_linear,
            "max_angular": max_angular,
            "linear_gain": linear_gain,
            "angular_gain": angular_gain,
            "command_timeout": command_timeout,
            "health_timeout": health_timeout,
            "left_gain": left_gain,
            "right_gain": right_gain,
            "max_output": max_output,
        }
        if max_output_delta_per_s is not None:
            positive["max_output_delta_per_s"] = max_output_delta_per_s
        for name, value in positive.items():
            if not finite(value) or float(value) <= 0:
                raise ValueError(name + " must be finite and positive")
        for name, value in (("left_polarity", left_polarity),
                            ("right_polarity", right_polarity)):
            if value not in (-1, 1, -1.0, 1.0):
                raise ValueError(name + " must be -1 or +1")

        self.max_linear = float(max_linear)
        self.max_angular = float(max_angular)
        self.linear_gain = float(linear_gain)
        self.angular_gain = float(angular_gain)
        self.command_timeout = float(command_timeout)
        self.health_timeout = float(health_timeout)
        self.left_polarity = float(left_polarity)
        self.right_polarity = float(right_polarity)
        self.left_gain = float(left_gain)
        self.right_gain = float(right_gain)
        self.max_output = float(max_output)
        self.max_output_delta_per_s = (
            float(max_output_delta_per_s)
            if max_output_delta_per_s is not None else None)

        self.enabled = False
        self.latched_fault = None
        self.last_now = None
        self.last_output_time = None
        self.last_output = (0.0, 0.0)
        self.command_value = None
        self.command_stamp = None
        self.health = {
            name: {"stamp": None, "healthy": False}
            for name in REQUIRED_HEALTH_STREAMS
        }

    def _observe_time(self, now):
        if not finite(now):
            self._latch("invalid_time")
            return False
        now = float(now)
        if self.last_now is not None and now < self.last_now:
            self._latch("clock_regression")
            return False
        self.last_now = now
        return True

    def _latch(self, reason):
        self.latched_fault = reason
        self.enabled = False
        self.last_output = (0.0, 0.0)
        self.last_output_time = None

    def update_health(self, name, stamp, healthy=True):
        if name not in self.health:
            raise ValueError("Unknown health stream: " + str(name))
        if not finite(stamp):
            self._latch("invalid_health_stamp:" + name)
            return False
        previous_stamp = self.health[name]["stamp"]
        if previous_stamp is not None and float(stamp) < previous_stamp:
            self._latch("health_time_regression:" + name)
            return False
        self.health[name] = {
            "stamp": float(stamp),
            "healthy": bool(healthy),
        }
        return True

    def command(self, linear, angular, stamp):
        if not all(finite(value) for value in (linear, angular, stamp)):
            self._latch("invalid_command")
            return False
        stamp = float(stamp)
        if self.command_stamp is not None and stamp < self.command_stamp:
            self._latch("command_time_regression")
            return False
        self.command_value = (float(linear), float(angular))
        self.command_stamp = stamp
        return True

    def enable(self, now):
        if not self._observe_time(now):
            return False
        if self.latched_fault is not None:
            return False
        self.enabled = True
        self.last_output = (0.0, 0.0)
        self.last_output_time = float(now)
        return True

    def disable(self, now, reason="disabled"):
        self._observe_time(now)
        self.enabled = False
        self.last_output = (0.0, 0.0)
        self.last_output_time = None
        return self._result((0.0, 0.0), reason)

    def emergency_stop(self, now):
        self._observe_time(now)
        self._latch("emergency_stop")
        return self._result((0.0, 0.0), "emergency_stop")

    def clear_fault(self, now):
        if not finite(now):
            return False
        now = float(now)
        if self.last_now is not None and now < self.last_now:
            return False
        self.last_now = now
        self.latched_fault = None
        self.enabled = False
        self.command_value = None
        self.command_stamp = None
        self.last_output = (0.0, 0.0)
        self.last_output_time = None
        return True

    def _health_reason(self, now):
        for name in REQUIRED_HEALTH_STREAMS:
            state = self.health[name]
            if not state["healthy"]:
                return "unhealthy:" + name
            age = now - state["stamp"]
            if age < 0:
                return "future_health_stamp:" + name
            if age > self.health_timeout:
                return "stale:" + name
        return None

    def _mix(self, linear, angular):
        bounded_linear = clamp(linear, -self.max_linear, self.max_linear)
        bounded_angular = clamp(angular, -self.max_angular, self.max_angular)
        linear_output = bounded_linear * self.linear_gain
        angular_output = bounded_angular * self.angular_gain
        left = (linear_output - angular_output) * self.left_gain
        right = (linear_output + angular_output) * self.right_gain
        left = clamp(
            left * self.left_polarity, -self.max_output, self.max_output)
        right = clamp(
            right * self.right_polarity, -self.max_output, self.max_output)
        return left, right

    def _limit_rate(self, requested, now):
        if self.max_output_delta_per_s is None:
            return requested
        if self.last_output_time is None:
            return 0.0, 0.0
        elapsed = max(0.0, now - self.last_output_time)
        maximum_delta = self.max_output_delta_per_s * elapsed
        return tuple(
            previous + clamp(target - previous, -maximum_delta, maximum_delta)
            for previous, target in zip(self.last_output, requested))

    def _result(self, output, reason):
        return {
            "left": float(output[0]),
            "right": float(output[1]),
            "active": reason == "active",
            "reason": reason,
            "enabled": self.enabled,
            "latched_fault": self.latched_fault,
        }

    def evaluate(self, now):
        if not self._observe_time(now):
            return self._result((0.0, 0.0), self.latched_fault)
        now = float(now)
        if self.latched_fault is not None:
            return self._result((0.0, 0.0), self.latched_fault)
        if not self.enabled:
            return self._result((0.0, 0.0), "disabled")
        health_reason = self._health_reason(now)
        if health_reason is not None:
            self.last_output = (0.0, 0.0)
            self.last_output_time = now
            return self._result((0.0, 0.0), health_reason)
        if self.command_value is None or self.command_stamp is None:
            self.last_output = (0.0, 0.0)
            self.last_output_time = now
            return self._result((0.0, 0.0), "no_command")
        command_age = now - self.command_stamp
        if command_age < 0:
            self._latch("future_command_stamp")
            return self._result((0.0, 0.0), self.latched_fault)
        if command_age > self.command_timeout:
            self.last_output = (0.0, 0.0)
            self.last_output_time = now
            return self._result((0.0, 0.0), "command_timeout")
        requested = self._mix(*self.command_value)
        output = self._limit_rate(requested, now)
        self.last_output = output
        self.last_output_time = now
        return self._result(output, "active")
