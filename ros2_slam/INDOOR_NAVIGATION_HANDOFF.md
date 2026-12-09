# Indoor mapping freeze and navigation handoff

> **Status (2026-12-09): active.** This is the current localization, planning,
> motor-safety, and lab-gate document.

## Decision

The yaw-zero, wheel/IMU, boundary-timed, live-deskewed, guarded-strict 4 m
configuration is the indoor production candidate. The December transfer replay
preserved the local L-shaped geometry, reduced unsupported distant structure,
improved connected free space, kept all 28 sequential matches accepted, and
changed the final Karto pose by only 9.6 mm and 0.4 degrees relative to the
12 m result. The operator's physical review also identified the remaining
short fragments as plausible untraversed hallway, occlusion, and pedestrian
returns rather than invented nearby walls.

The 12 m guarded-strict configuration remains available as an immutable
diagnostic baseline. Do not perform more matcher, range, deskew, or keyframe
sweeps unless a held-out localization or navigation test reveals a specific,
repeatable failure that those parameters could plausibly address.

## Frozen indoor stack

- LiDAR pose: `x=0`, `y=0`, `z=0.1778 m`, `yaw=0 rad`.
- Odometry: wheel translation plus Phidget IMU yaw.
- LiDAR transport: batched reader, Cartesian resampling, measured boundary-end
  timestamps.
- Mapping scan: live SE(2) deskewed `/scan_slam`; raw `/scan` retained in the
  replay database for audit.
- Matcher: named `guarded_strict_range4` profile, whose only difference from
  `guarded_strict` is `max_laser_range: 4.0`.
- Robot geometry: 0.22 m by 0.22 m square footprint with 0.05 m additional
  clearance per side. Do not replace the square with half-width as a turning
  radius.

## Next evidence gate

The next question is not whether another map looks slightly cleaner. It is
whether a frozen map can support localization and a collision-free path.

### Phase 0: choose a localization path without moving the robot

1. Inventory the actual Eloquent packages and executables on the Jetson. Do not
   infer that full Nav2 is installed merely because `nav2_map_server` exists.
2. Prefer the shortest supported route:
   - use AMCL with the qualified PGM/YAML map if `nav2_amcl` and its required
     lifecycle/costmap dependencies are installed; or
   - use SLAM Toolbox localization only if a serialized pose graph can be
     produced, loaded, and preserved with the map.
3. Launch the chosen map/localization stack with motors disabled and verify one
   authority for each TF edge before entering the hallway.
4. Keep the other backend as a fallback, not a simultaneous experiment.

The existing PGM/YAML map is sufficient to begin AMCL and plan-only work. It is
not sufficient by itself for SLAM Toolbox localization, which consumes a
serialized pose graph rather than only the occupancy image.

### Lab session 1: localize against the existing frozen map

Do not collect another map first. Use the qualified map to answer the higher
value question.

1. Restart the localization stack without modifying the map.
2. Place the robot at at least three marked poses: the original start, a point
   on the first leg, and a point after the corner. Include two headings at one
   position if time permits.
3. Seed the initial pose using the supported localization interface; do not
   describe this as global kidnapped-robot recognition.
4. Record physical position/heading, estimated pose, convergence time,
   covariance, and any false convergence. A live mapper that edits its map is
   not a localization test.
5. Use the current preliminary gates: position error no greater than 0.10 m,
   heading error no greater than 5 degrees, fresh transforms, and no false
   convergence. Record the actual distribution rather than only pass/fail.

If only one lab visit remains, this is the highest-value session. It determines
whether the map is usable by navigation and should take priority over mapping a
larger area.

### Lab session 2: plan first, then supervised motion

1. Configure the costmap with the measured square footprint and clearance.
2. Ask Nav2 for short plans while motors are disabled. Reject plans through
   unknown space, outside the validated map, or without footprint clearance.
3. Verify one TF authority for each edge of `map -> odom -> base_link`, fresh
   wheel/IMU odometry, and a command watchdog.
4. Only after plan-only checks pass, execute one short, low-speed hallway goal
   with a person at the emergency stop. Then test obstacle stop and lost-sensor
   stop before attempting the corner or multiple goals.

The existing keyboard teleop writes motor duty directly and is not a calibrated
ROS velocity controller. Before autonomous execution, add and bench-test a
`/cmd_vel` bridge with bounded linear/angular commands, a short command
watchdog, an unconditional stop path, and stale localization/odometry/sensor
inhibition. A successful plan is not authorization to connect planner output
directly to the motors.

## Larger-map rule

Expand the map only to cover a defined navigation route. Prefer several
overlapping loops through connected space over one long excursion. A larger
image is not progress by itself; a saved map that repeatedly localizes the
robot and supports a safe plan is.

Only schedule a larger-map run after localization succeeds on the current map.
At that point, map the exact connected route intended for the first wheelchair
demonstration and immediately repeat the saved-map localization gate.

## Winter work

Useful off-robot work includes a repeatable saved-map localization launcher,
Nav2/costmap configuration, square-footprint collision tests, plan-only
reporting, artifact persistence, and watchdog/fault handling. Safe JetBot work
at home can validate software and short controlled routes, but the final
clearance, obstacle, and wheelchair integration tests belong in the lab.

## Advancement criteria

Advance from mapping to supervised navigation only when:

- the same saved map localizes from the marked held-out poses without false
  convergence;
- measured pose errors and convergence times are recorded and acceptable for
  the available hallway clearance;
- a planner returns footprint-clear paths confined to known free space;
- stale odometry, lost localization, and stopped sensor streams inhibit motor
  commands; and
- the map, configuration, source commit, and hashes are preserved together.
