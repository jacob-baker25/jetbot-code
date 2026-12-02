#!/usr/bin/env python3

import time
import json
import os
from collections import deque

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan

from rplidar import RPLidarException
from lidar_serial_reader import BoundedRPLidar, BatchedRPLidar
from lidar_input_capture import LidarInputCapture
from graceful_signals import install_sigterm_as_keyboard_interrupt
from lidar_stamp_model import VALID_MODELS, select_scan_timing

from lidar_scan_geometry import (
    NUM_BINS,
    laser_scan_angles,
    resample_cartesian_chords,
    ros_bin_for_hardware_angle,
)


PORT = '/dev/ttyUSB0'
BAUDRATE = 256000

RANGE_MIN_M = 0.15
RANGE_MAX_M = 12.0


class RPLidarBridge(Node):

    def __init__(self):
        super().__init__('rplidar_python_bridge')

        self.publisher = self.create_publisher(
            LaserScan,
            'scan',
            10
        )

        reader_mode = os.environ.get('JETBOT_LIDAR_READER', 'blocking')
        self.resampling_mode = os.environ.get('JETBOT_LIDAR_RESAMPLING', 'legacy')
        self.stamp_model = os.environ.get(
            'JETBOT_LIDAR_STAMP_MODEL', 'publish')
        if self.stamp_model not in VALID_MODELS:
            raise ValueError('Unknown LiDAR stamp model: ' + self.stamp_model)
        if self.resampling_mode not in ('legacy', 'cartesian'):
            raise ValueError('Unknown lidar resampling: '+self.resampling_mode)
        self.input_capture = LidarInputCapture(
            os.environ.get('JETBOT_LIDAR_INPUT_PATH'),
            int(os.environ.get('JETBOT_LIDAR_INPUT_SCANS', '0')))
        print('LIDAR_INPUT_CAPTURE version=1 limit={}'.format(self.input_capture.limit), flush=True)
        if reader_mode not in ('blocking', 'batched'):
            raise ValueError('Unknown lidar reader: '+reader_mode)
        reader = BatchedRPLidar if reader_mode == 'batched' else BoundedRPLidar
        self.lidar = reader(
            PORT,
            baudrate=BAUDRATE,
            timeout=2
        )
        print('LIDAR_ACQUISITION version=1 mode={} batch_bytes={} max_buffer_bytes=3000'.format(
            reader_mode, 200 if reader_mode == 'batched' else 5), flush=True)
        print('LIDAR_RESAMPLING version=1 mode={}'.format(self.resampling_mode), flush=True)
        print('LIDAR_STAMP_MODEL version=1 mode={}'.format(
            self.stamp_model), flush=True)

        self.recover_lidar_state()

        info = self.lidar.get_info()
        health = self.lidar.get_health()

        self.get_logger().info(
            'RPLidar connected: {}'.format(info)
        )
        self.get_logger().info(
            'RPLidar health: {}'.format(health)
        )
        self.get_logger().info(
            'Angle conversion: hardware clockwise -> ROS counterclockwise'
        )

        self.last_scan_time = time.time()
        self._shutdown_done = False
        self.scan_delivery_max_s = 0.0
        self.publish_max_s = 0.0
        self.scan_count = 0
        self.slow_events = deque(maxlen=32)

    def recover_lidar_state(self):
        self.get_logger().info('Resetting RPLidar to a clean state')

        try:
            self.lidar.stop()
        except Exception:
            pass

        try:
            self.lidar.stop_motor()
        except Exception:
            pass

        time.sleep(0.5)

        try:
            self.lidar.reset()
            time.sleep(1.0)
        except Exception as exc:
            self.get_logger().warn(
                'RPLidar reset warning: {}'.format(exc)
            )

        try:
            self.lidar.clean_input()
        except Exception as exc:
            self.get_logger().warn(
                'Could not clean RPLidar input buffer: {}'.format(exc)
            )

    def publish_scan(self, scan):
        now = time.time()
        scan_timing = scan.timing() if hasattr(scan, 'timing') else None
        stamp_model = getattr(self, 'stamp_model', 'publish')
        selected_timing = select_scan_timing(
            stamp_model, now, self.last_scan_time,
            scan_timing, NUM_BINS)
        self.last_scan_time = now

        if getattr(self, 'resampling_mode', 'legacy') == 'cartesian':
            ranges, intensities = resample_cartesian_chords(scan)
        else:
            ranges = [float('inf')] * NUM_BINS
            intensities = [0.0] * NUM_BINS

            for quality, angle_deg, distance_mm in scan:
                index = ros_bin_for_hardware_angle(angle_deg)
                distance_m = distance_mm / 1000.0

                if RANGE_MIN_M <= distance_m <= RANGE_MAX_M:
                    ranges[index] = distance_m
                    intensities[index] = float(quality)

        msg = LaserScan()

        ros_now = self.get_clock().now()
        stamp = ros_now.to_msg()
        if stamp_model == 'boundary_end':
            clock_delta_s = abs(ros_now.nanoseconds / 1000000000.0 - now)
            if clock_delta_s > 0.25:
                raise ValueError(
                    'Measured LiDAR stamps require ROS system time; '
                    'clock delta {:.3f}s'.format(clock_delta_s))
            stamp.sec = selected_timing['sec']
            stamp.nanosec = selected_timing['nanosec']
        msg.header.stamp = stamp
        msg.header.frame_id = 'laser_frame'

        angle_min, angle_max, angle_increment = laser_scan_angles()
        msg.angle_min = angle_min
        msg.angle_max = angle_max
        msg.angle_increment = angle_increment

        msg.scan_time = selected_timing['scan_time_s']
        msg.time_increment = selected_timing['time_increment_s']

        msg.range_min = RANGE_MIN_M
        msg.range_max = RANGE_MAX_M

        msg.ranges = ranges
        msg.intensities = intensities

        self.publisher.publish(msg)
        self.input_capture.record(
            scan, ranges, msg.header.stamp, angle_increment, now,
            scan_timing, msg.scan_time)

    def run(self):
        self.get_logger().info('Starting RPLidar scan loop')

        try:
            self.lidar.start_motor()
            time.sleep(1.5)

            self.lidar.clean_input()

            self.lidar.capture_active = True
            previous_scan = None
            for scan in self.lidar.iter_scans():
                if not rclpy.ok():
                    break
                received = time.monotonic()
                if previous_scan is not None:
                    gap = received - previous_scan
                    self.scan_delivery_max_s = max(self.scan_delivery_max_s, gap)
                    if gap > .35:
                        self.slow_events.append({"kind": "scan_delivery_gap", "seconds": gap,
                                                 "end_mono_s": received, "end_unix_s": time.time()})
                previous_scan = received
                self.publish_scan(scan)
                publish_s = time.monotonic() - received
                self.publish_max_s = max(self.publish_max_s, publish_s)
                self.scan_count += 1
                if publish_s > .1:
                    self.slow_events.append({"kind": "conversion_and_publish", "seconds": publish_s,
                                             "end_mono_s": time.monotonic(), "end_unix_s": time.time()})

        except RPLidarException as exc:
            self.get_logger().error(
                'RPLidar error: {}'.format(exc)
            )
            raise

        except Exception as exc:
            self.get_logger().error(
                'Unexpected error: {}'.format(exc)
            )
            raise

        finally:
            self.shutdown_lidar()

    def shutdown_lidar(self):
        if self._shutdown_done:
            return
        self._shutdown_done = True
        self.lidar.capture_active = False
        self.get_logger().info('Stopping RPLidar')

        try:
            self.lidar.stop()
        except Exception:
            pass

        try:
            self.lidar.stop_motor()
        except Exception:
            pass

        try:
            self.lidar.clean_input()
        except Exception:
            pass

        try:
            self.lidar.disconnect()
        except Exception:
            pass

        summary = self.lidar.timing_summary()
        # Motor is stopped and serial disconnected before any capture disk I/O.
        self.input_capture.save()
        summary['input_capture'] = self.input_capture.summary()
        summary['stamp_model'] = getattr(self, 'stamp_model', 'publish')
        summary.update(scan_count=self.scan_count, scan_delivery_max_s=self.scan_delivery_max_s,
                       conversion_publish_max_s=self.publish_max_s, slow_events=list(self.slow_events))
        print('LIDAR_TIMING_SUMMARY ' + json.dumps(summary, allow_nan=False), flush=True)


def main(args=None):
    install_sigterm_as_keyboard_interrupt()
    rclpy.init(args=args)

    node = None
    exit_code = 0

    try:
        node = RPLidarBridge()
        node.run()

    except KeyboardInterrupt:
        pass

    except Exception as exc:
        print('Fatal error: {}'.format(exc))
        exit_code = 1

    finally:
        if node is not None:
            try:
                node.shutdown_lidar()
            except Exception:
                pass

            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()
    return exit_code


if __name__ == '__main__':
    raise SystemExit(main())
