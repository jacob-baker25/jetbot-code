#!/usr/bin/env python3
"""Delay and deskew /scan using independent wheel-plus-IMU odometry."""
from __future__ import print_function

import argparse
import copy
import json
import math
import time
from collections import deque

from scan_deskew_relay_core import (
    coverage_action,
    DeskewRelayCore,
    DeskewRelayError,
)


DELAY_SECONDS = 0.30


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--delay", type=float, default=DELAY_SECONDS)
    parser.add_argument("--laser-x", type=float, default=0.0)
    parser.add_argument("--laser-y", type=float, default=0.0)
    parser.add_argument("--laser-yaw", type=float, default=math.pi)
    parsed = parser.parse_args(argv)
    if not math.isfinite(parsed.delay) or not 0.10 <= parsed.delay <= 1.0:
        parser.error("--delay must be finite and within 0.10..1.0 seconds")
    for name in ("laser_x", "laser_y", "laser_yaw"):
        if not math.isfinite(getattr(parsed, name)):
            parser.error("--{} must be finite".format(name.replace("_", "-")))
    return parsed


def stamp_seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def quaternion_yaw(value):
    return math.atan2(
        2.0 * (value.w * value.z + value.x * value.y),
        1.0 - 2.0 * (value.y * value.y + value.z * value.z))


def scan_payload(message):
    return {
        "header": {
            "sec": int(message.header.stamp.sec),
            "nanosec": int(message.header.stamp.nanosec),
            "frame_id": message.header.frame_id,
        },
        "angle_min": float(message.angle_min),
        "angle_max": float(message.angle_max),
        "angle_increment": float(message.angle_increment),
        "time_increment": float(message.time_increment),
        "scan_time": float(message.scan_time),
        "range_min": float(message.range_min),
        "range_max": float(message.range_max),
        "ranges": [float(value) if math.isfinite(value) else None
                   for value in message.ranges],
        "intensities": [float(value) for value in message.intensities],
    }


def apply_payload(message, payload):
    result = copy.deepcopy(message)
    result.ranges = [
        float("inf") if value is None else float(value)
        for value in payload["ranges"]]
    if payload.get("intensities"):
        result.intensities = [
            0.0 if value is None else float(value)
            for value in payload["intensities"]]
    result.time_increment = float(payload["time_increment"])
    return result


def main(argv=None):
    args = parse_args(argv)
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan

    rclpy.init(args=[__file__])
    node = Node("scan_deskew_relay")
    publisher = node.create_publisher(
        LaserScan, "/scan_slam", qos_profile_sensor_data)
    core = DeskewRelayCore(
        laser_x=args.laser_x,
        laser_y=args.laser_y,
        laser_yaw=args.laser_yaw)
    queue = deque()
    state = {"fatal": None, "published": 0, "startup_drops": 0}

    def receive_odom(message):
        if state["fatal"]:
            return
        if message.header.frame_id != "odom" or message.child_frame_id != "base_link":
            state["fatal"] = "unexpected deskew odometry frames {} -> {}".format(
                message.header.frame_id, message.child_frame_id)
            return
        pose = message.pose.pose
        try:
            core.add_pose(
                stamp_seconds(message.header.stamp),
                pose.position.x, pose.position.y,
                quaternion_yaw(pose.orientation))
        except DeskewRelayError as exc:
            state["fatal"] = str(exc)

    def receive_scan(message):
        queue.append((time.monotonic(), message))

    def publish_ready():
        if state["fatal"]:
            return
        now = time.monotonic()
        while queue and now - queue[0][0] >= args.delay:
            unused_receipt, message = queue.popleft()
            try:
                payload = scan_payload(message)
                action = coverage_action(
                    bool(core.scans_corrected), core.has_coverage(payload))
                if action == "fatal":
                    state["fatal"] = (
                        "independent pose coverage lost after deskew readiness")
                    return
                if action == "drop_startup":
                    # Never mix corrected and uncorrected scans.  Initial scans
                    # can precede the independent odometry history and are
                    # deliberately dropped.  Losing coverage after correction
                    # begins is a fatal timing failure.
                    core.correct(payload)
                    state["startup_drops"] += 1
                    continue
                payload = core.correct(payload)
                publisher.publish(apply_payload(message, payload))
                state["published"] += 1
            except (DeskewRelayError, ValueError, KeyError) as exc:
                state["fatal"] = "scan deskew failed: {}".format(exc)
                return

    odom_subscription = node.create_subscription(
        Odometry, "/odom_rf2o", receive_odom, 100)
    scan_subscription = node.create_subscription(
        LaserScan, "/scan", receive_scan, qos_profile_sensor_data)
    timer = node.create_timer(0.005, publish_ready)
    unused = (odom_subscription, scan_subscription, timer)
    print(
        "SCAN_DESKEW_RELAY_READY version=1 mode=measured_boundary_zero_offset_se2 "
        "pose_source=wheel_translation_plus_phidget_yaw delay_s={:.3f}".format(
            args.delay), flush=True)
    try:
        while rclpy.ok() and not state["fatal"]:
            rclpy.spin_once(node, timeout_sec=0.05)
        if state["fatal"]:
            raise RuntimeError(state["fatal"])
    except KeyboardInterrupt:
        pass
    finally:
        summary = core.summary()
        summary["published_scans"] = state["published"]
        summary["startup_scans_dropped"] = state["startup_drops"]
        summary["queued_scans_at_shutdown"] = len(queue)
        print("SCAN_DESKEW_RELAY_SUMMARY " + json.dumps(
            summary, sort_keys=True), flush=True)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

