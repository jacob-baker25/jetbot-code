# Measured turn-timing validation

> **Status (2026-12-09): completed evidence runbook.** Its timing measurements
> informed live deskew; it is not the current next experiment.

This is a short sensor-calibration experiment, not a mapping run.  It validates
the external floor angle, integrated Phidget yaw, LiDAR before/after geometry,
measured scan boundaries, and actual keyboard/motor command history before any
timing candidate is enabled in SLAM.

## Physical setup

1. Use a rigid floor with two verifiably perpendicular tape lines, tile seams,
   or a carpenter's square.  Do not use a visual estimate alone.
2. Put the LiDAR center over the intersection if practical.  Translation is not
   part of this test; do not lift or manually reposition the robot after start.
3. Align one straight chassis edge to the starting line.  Photograph or mark
   the alignment so the final angle has an external record.
4. Keep people and movable objects outside the corner view for the whole run.

## Capture

After fetching and checking out the pinned candidate, source ROS and run:

```bash
bash ros2_slam/run_turn_timing_capture.sh lidar_turn_90_reference_01
```

Follow the printed instructions.  Wait five seconds before motion.  Tap `A`
repeatedly for a slow left turn; do not rely on terminal key auto-repeat.  Press
Space when the same chassis edge aligns to the perpendicular reference, wait
five more seconds, and press `Q`.

The script keeps the current publish-stamp behavior during capture, records raw
measured scan boundaries, records passive IMU and scan receipts, logs every
teleop key/motor/watchdog event, shuts the LiDAR down gracefully, audits the
capture, and creates `/dev/shm/lidar_turn_90_reference_01.tar.gz`.

For the direction-reversal control, pass the optional direction explicitly:

```bash
bash ros2_slam/run_turn_timing_capture.sh lidar_turn_90_right_reference_01 right
```

The printed instructions will then require `D` rather than `A`.  The default
remains `left` for compatibility with the earlier captures.

## Decision gate

- Capture transport: zero boundary-chain errors, overflows, recoveries, timeouts,
  and discarded partial scans.
- IMU versus stationary LiDAR alignment: within 2 degrees.
- Both sensor estimates versus the external 90-degree reference: within 5
  degrees.
- Timing correction must improve moving scans and leave stationary controls
  effectively unchanged.

If the angle gate fails, stop and resolve physical alignment, command history,
or IMU calibration.  If it passes, validate the opt-in `boundary_end` stamp
model on the same geometry before any map trial.  Per-point correction remains
the likely final candidate, but it is not enabled live by this runbook.
