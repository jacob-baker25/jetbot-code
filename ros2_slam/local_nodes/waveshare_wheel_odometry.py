#!/usr/bin/env python3
"""Publish receive-only Waveshare wheel translation as planar ROS odometry."""
from __future__ import print_function

import argparse
import json
import math
import sys
import time

from waveshare_encoder_protocol import (
    FrameParser, TELEMETRY_FRAME_SIZE, TELEMETRY_FRAME_TYPE, decode_telemetry)
from wheel_imu_odometry_core import (
    PeriodicPublishGate, WheelIntegrationError, WheelYawIntegrator)


OUTPUT_TOPIC = "/odom_wheel_raw"
DEFAULT_PORT = (
    "/dev/serial/by-id/"
    "usb-TinyUSB_TinyUSB_Device_123456-if00")


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default=DEFAULT_PORT)
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--velocity-scale", type=float, required=True)
    parser.add_argument("--maximum-gap", type=float, default=0.10)
    parser.add_argument("--stale-timeout", type=float, default=0.20)
    parser.add_argument("--publish-rate", type=float, default=20.0)
    parsed = parser.parse_args(argv)
    if not math.isfinite(parsed.velocity_scale) or parsed.velocity_scale == 0:
        parser.error("velocity scale must be finite and nonzero")
    if (not math.isfinite(parsed.maximum_gap)
            or parsed.maximum_gap <= 0):
        parser.error("maximum gap must be finite and positive")
    if (not math.isfinite(parsed.stale_timeout)
            or parsed.stale_timeout <= parsed.maximum_gap):
        parser.error("stale timeout must be greater than maximum gap")
    if parsed.baud <= 0:
        parser.error("baud must be positive")
    if (not math.isfinite(parsed.publish_rate)
            or not 5.0 <= parsed.publish_rate <= 50.0):
        parser.error("publish rate must be within 5..50 Hz")
    return parsed


def set_stamp(message, nanoseconds):
    message.header.stamp.sec = int(nanoseconds // 1000000000)
    message.header.stamp.nanosec = int(nanoseconds % 1000000000)


def main(argv=None):
    args = parse_args(argv)
    try:
        import rclpy
        import serial
        from nav_msgs.msg import Odometry
        from rclpy.node import Node
    except ImportError as exc:
        print("WHEEL_RAW_ODOM_FATAL " + str(exc), file=sys.stderr)
        return 2

    rclpy.init(args=[sys.argv[0]])
    node = Node("waveshare_wheel_odometry")
    publisher = node.create_publisher(Odometry, OUTPUT_TOPIC, 100)
    parser = FrameParser()
    integrator = WheelYawIntegrator(
        args.velocity_scale, maximum_gap_s=args.maximum_gap)
    publish_gate = PeriodicPublishGate(args.publish_rate)
    started = time.monotonic()
    first_frame = None
    last_frame = None
    frames = 0
    published = 0
    decode_failures = 0
    ready = False
    fatal = None
    startup_parser_errors = None
    startup_decode_failures = None
    serial_port = None
    next_report = started + 5.0

    try:
        serial_port = serial.Serial(
            port=args.port, baudrate=args.baud, timeout=0.02)
        node.get_logger().info(
            "WHEEL_RAW_ODOM_START version=1 mode=receive_only "
            "port={} baud={} scale={} maximum_gap_s={} publish_rate_hz={}".format(
                args.port, args.baud, args.velocity_scale, args.maximum_gap,
                args.publish_rate))
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.0)
            first_byte = serial_port.read(1)
            if first_byte:
                waiting = min(getattr(serial_port, "in_waiting", 0), 4095)
                data = first_byte + (
                    serial_port.read(waiting) if waiting else b"")
                for frame in parser.feed(data):
                    if (len(frame) != TELEMETRY_FRAME_SIZE
                            or frame[3] != TELEMETRY_FRAME_TYPE):
                        continue
                    try:
                        decoded = decode_telemetry(frame)
                    except ValueError:
                        decode_failures += 1
                        continue
                    receipt = time.monotonic()
                    motor = decoded["motor"]
                    try:
                        x, y, unused_yaw = integrator.update(
                            receipt,
                            motor["left_velocity_ticks"],
                            motor["right_velocity_ticks"],
                            0.0)
                    except WheelIntegrationError as exc:
                        fatal = str(exc)
                        break
                    frames += 1
                    if first_frame is None:
                        first_frame = receipt
                        startup_parser_errors = {
                            key: parser.summary()[key]
                            for key in (
                                "checksum_failures", "invalid_sizes",
                                "discarded_bytes", "buffer_overflows")
                        }
                        startup_decode_failures = decode_failures
                    last_frame = receipt
                    if publish_gate.ready(receipt):
                        message = Odometry()
                        set_stamp(message, node.get_clock().now().nanoseconds)
                        message.header.frame_id = "odom"
                        message.child_frame_id = "base_link"
                        message.pose.pose.position.x = x
                        message.pose.pose.position.y = y
                        message.pose.pose.orientation.w = 1.0
                        message.twist.twist.linear.x = integrator.linear_velocity()
                        publisher.publish(message)
                        published += 1
                    if (not ready and frames >= 50
                            and receipt - first_frame >= 1.0):
                        ready = True
                        node.get_logger().info(
                            "WHEEL_RAW_ODOM_READY topic={} frames={} "
                            "rate_hz={:.3f}".format(
                                OUTPUT_TOPIC, frames,
                                frames / (receipt - first_frame)))
            if fatal:
                break
            # Opening a continuously streaming serial link can begin in the
            # middle of one frame. Preserve that bounded startup resync in the
            # summary, then reject any new parser/decoder error after the first
            # valid telemetry frame.
            if first_frame is not None:
                current_errors = parser.summary()
                runtime_parser_error = any(
                    current_errors[key] > startup_parser_errors[key]
                    for key in startup_parser_errors)
                if (runtime_parser_error
                        or decode_failures > startup_decode_failures):
                    fatal = (
                        "runtime serial parser or decoder error: {} "
                        "decode_failures={}").format(
                            current_errors, decode_failures)
                    break
            now = time.monotonic()
            if last_frame is None:
                if now - started > 10.0:
                    fatal = "no telemetry frames within startup timeout"
                    break
            elif now - last_frame > args.stale_timeout:
                fatal = "telemetry stale for {:.3f}s".format(now - last_frame)
                break
            if now >= next_report:
                elapsed = max(now - first_frame, 1e-9) if first_frame else 0.0
                node.get_logger().info(
                    "WHEEL_RAW_ODOM_STATUS frames={} rate_hz={:.3f} "
                    "published={} publish_rate_hz={} ready={} x={:.4f} "
                    "parser={}".format(
                        frames, frames / elapsed if elapsed else 0.0,
                        published, args.publish_rate, ready, integrator.x,
                        json.dumps(parser.summary(), sort_keys=True)))
                next_report = now + 5.0
    except KeyboardInterrupt:
        pass
    except Exception as exc:
        fatal = repr(exc)
    finally:
        if serial_port is not None:
            serial_port.close()
        summary = {
            "version": 1,
            "mode": "receive_only",
            "port": args.port,
            "baud": args.baud,
            "frames": frames,
            "published": published,
            "configured_publish_rate_hz": args.publish_rate,
            "decode_failures": decode_failures,
            "ready": ready,
            "fatal": fatal,
            "startup_parser_errors": startup_parser_errors,
            "startup_decode_failures": startup_decode_failures,
            "parser": parser.summary(),
            "integration": integrator.summary(),
        }
        node.get_logger().info(
            "WHEEL_RAW_ODOM_SUMMARY " + json.dumps(
                summary, allow_nan=False, sort_keys=True))
        if fatal:
            node.get_logger().error("WHEEL_RAW_ODOM_FATAL " + fatal)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 1 if fatal else 0


if __name__ == "__main__":
    raise SystemExit(main())
