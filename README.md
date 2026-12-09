# AutoChair 2.0 JetBot mapping and navigation work

## Start here

The mapping investigation is complete enough to freeze an indoor production
candidate. The robot now produces a clean, recognizable L-shaped hallway map
after correcting the LiDAR extrinsic yaw from the old 180-degree assumption to
the physically validated zero-degree transform.

Do not begin by repeating mapping parameter sweeps. Read these documents in
order:

1. [`ros2_slam/CURRENT_STATUS.md`](ros2_slam/CURRENT_STATUS.md) -- exact state,
   evidence, artifacts, limitations, and resumption checklist.
2. [`ros2_slam/INDOOR_NAVIGATION_HANDOFF.md`](ros2_slam/INDOOR_NAVIGATION_HANDOFF.md)
   -- saved-map localization, planning, and motor-safety gates.
3. [`ros2_slam/PROJECT_TIMELINE_2027.md`](ros2_slam/PROJECT_TIMELINE_2027.md) --
   optional winter work and a realistic spring-semester schedule.
4. [`ros2_slam/BREAK_OFFLINE_TESTING_PLAN.md`](ros2_slam/BREAK_OFFLINE_TESTING_PLAN.md)
   -- ordered winter work packages, evidence gates, and the optional final lab
   visit.
5. [`ros2_slam/DOCUMENTATION_INDEX.md`](ros2_slam/DOCUMENTATION_INDEX.md) --
   which runbooks are current, reference evidence, or historical.

## Qualified indoor mapping configuration

- LiDAR transform: `x=0`, `y=0`, `z=0.1778 m`, `yaw=0 rad`.
- Translation: Waveshare wheel telemetry.
- Heading: Phidget IMU.
- LiDAR input: batched reader, Cartesian resampling, measured boundary-end
  timestamps.
- Mapping scan: live planar SE(2) deskew.
- Matcher: `guarded_strict_range4`.
- Indoor range cap: 4.0 m; the 12 m profile remains a diagnostic baseline.
- Robot geometry: 0.22 m square footprint plus 0.05 m requested clearance per
  side.

The production-candidate profile and runner were introduced in commit
`55fc4422767896819657b4be6723afd93c0158a7` on
`analysis/map-quality-replay`. Later commits on that branch update the
navigation handoff and documentation.

## Current boundary

Completed:

- sensor-frame and timing instrumentation;
- independent wheel-motion validation;
- deterministic SQLite sensor replay;
- corrected LiDAR yaw;
- live deskew integration;
- qualified clean indoor occupancy map; and
- preliminary offline route-clearance analysis.

Not completed:

- localization against an unchanged saved map after restart;
- an actual Nav2 planner result with the square footprint;
- a calibrated, watchdog-protected `/cmd_vel` motor bridge;
- supervised autonomous route execution; or
- powered-wheelchair integration.

## Repository map

- `ros2_slam/run_hallway_trial.py`: live experiment entry point.
- `ros2_slam/run_yaw0_lroute_trial.sh`: controlled production-candidate map
  capture.
- `ros2_slam/local_nodes/`: sensor, odometry, replay, deskew, teleop, and
  session nodes.
- `ros2_slam/slam_toolbox/`: patched Eloquent SLAM Toolbox source and mapping
  profiles.
- `ros2_slam/analysis/`: deterministic replay and map/trajectory analysis.
- `ros2_slam/*RUNBOOK.md` and `*PLAN.md`: experiment records indexed by
  `DOCUMENTATION_INDEX.md`.

Large bundles and replay databases are intentionally stored outside Git. Their
known local locations and hashes are recorded in `CURRENT_STATUS.md`.

## Safe resumption rule

`/dev/shm` is erased whenever the Jetson reboots. Never assume a source clone,
replay database, or compiled overlay survived. On return, first verify Git
commit, disk/RAM space, ROS package inventory, required artifacts, and running
processes. Do not start motors during environment recovery or package
inventory.
