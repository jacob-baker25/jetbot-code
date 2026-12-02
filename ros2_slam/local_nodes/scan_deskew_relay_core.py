#!/usr/bin/env python3
"""Pure state and conversion helpers for the live scan deskew relay."""
from __future__ import print_function

import math

from lidar_deskew import PoseTimeline, ScanDeskewer, stamp_seconds


class DeskewRelayError(RuntimeError):
    pass


def coverage_action(has_corrected_scan, has_coverage):
    """Choose a fail-closed action without mixing raw and corrected scans."""
    if has_coverage:
        return "correct"
    if has_corrected_scan:
        return "fatal"
    return "drop_startup"


class DeskewRelayCore(object):
    """Maintain a bounded independent pose history and correct scan payloads."""

    def __init__(self, laser_x=0.0, laser_y=0.0, laser_yaw=math.pi,
                 history_s=5.0):
        values = (laser_x, laser_y, laser_yaw, history_s)
        if not all(math.isfinite(float(value)) for value in values):
            raise ValueError("deskew relay parameters must be finite")
        if history_s <= 0.0:
            raise ValueError("pose history must be positive")
        self.laser_x = float(laser_x)
        self.laser_y = float(laser_y)
        self.laser_yaw = float(laser_yaw)
        self.history_s = float(history_s)
        self.samples = []
        self.scans_observed = 0
        self.scans_corrected = 0
        self.scans_without_coverage = 0
        self.input_points = 0
        self.output_points = 0
        self.rebin_collisions = 0
        self.maximum_scan_translation_m = 0.0
        self.maximum_scan_rotation_rad = 0.0
        self.maximum_point_correction_m = 0.0

    def add_pose(self, stamp, x, y, yaw):
        sample = tuple(float(value) for value in (stamp, x, y, yaw))
        if not all(math.isfinite(value) for value in sample):
            raise DeskewRelayError("nonfinite independent pose sample")
        if self.samples and sample[0] <= self.samples[-1][0]:
            raise DeskewRelayError(
                "independent pose stamps must increase: {:.9f} after {:.9f}".format(
                    sample[0], self.samples[-1][0]))
        self.samples.append(sample)
        oldest = sample[0] - self.history_s
        first = 0
        while first < len(self.samples) - 2 and self.samples[first][0] < oldest:
            first += 1
        if first:
            del self.samples[:first]

    def has_coverage(self, scan):
        if len(self.samples) < 2:
            return False
        end = stamp_seconds(scan["header"])
        start = end - float(scan["scan_time"])
        return self.samples[0][0] <= start <= end <= self.samples[-1][0]

    def correct(self, scan):
        self.scans_observed += 1
        if not self.has_coverage(scan):
            self.scans_without_coverage += 1
            return scan
        deskewer = ScanDeskewer(
            PoseTimeline(self.samples),
            laser_x=self.laser_x,
            laser_y=self.laser_y,
            laser_yaw=self.laser_yaw)
        result = deskewer.deskew(scan)
        summary = deskewer.summary()
        self.scans_corrected += summary["scans_corrected"]
        self.input_points += summary["input_points"]
        self.output_points += summary["output_points"]
        self.rebin_collisions += summary["rebin_collisions"]
        self.maximum_scan_translation_m = max(
            self.maximum_scan_translation_m,
            summary["maximum_scan_translation_m"])
        self.maximum_scan_rotation_rad = max(
            self.maximum_scan_rotation_rad,
            summary["maximum_scan_rotation_rad"])
        self.maximum_point_correction_m = max(
            self.maximum_point_correction_m,
            summary["maximum_point_correction_m"])
        return result

    def summary(self):
        return {
            "version": 1,
            "mode": "measured_boundary_zero_offset_se2",
            "pose_source": "wheel_translation_plus_phidget_yaw",
            "clock_offset_s": 0.0,
            "reference_pose": "scan_end",
            "scans_observed": self.scans_observed,
            "scans_corrected": self.scans_corrected,
            "scans_without_coverage": self.scans_without_coverage,
            "input_points": self.input_points,
            "output_points": self.output_points,
            "rebin_collisions": self.rebin_collisions,
            "maximum_scan_translation_m": self.maximum_scan_translation_m,
            "maximum_scan_rotation_rad": self.maximum_scan_rotation_rad,
            "maximum_scan_rotation_deg": math.degrees(
                self.maximum_scan_rotation_rad),
            "maximum_point_correction_m": self.maximum_point_correction_m,
        }

