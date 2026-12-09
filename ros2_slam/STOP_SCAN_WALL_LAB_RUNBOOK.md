# Measured wall stop-and-scan lab runbook

> **Status (2026-12-09): completed.** This experiment exposed the zero-yaw
> extrinsic; see `LIDAR_EXTRINSIC_YAW_FINDING.md` for the decision.

This is the next evidence gate in `MAP_QUALITY_RECOVERY_PLAN.md`.  It tests
whether temporal-median LiDAR scans collected at dense, known stationary poses
can preserve a measured straight passage without the duplicated occupied
geometry seen in moving-scan maps.  It is not another matcher-parameter sweep.

## What this run must establish

The route is a 1.50 m straight out-and-back beside one long, flat wall.  The
LiDAR center stops every 0.25 m, producing stationary observations at all
seven physical marks in both directions.  There is no turn.  Raw LiDAR,
boundary timestamps, wheel/IMU odometry, TF and checkpoint
poses are recorded together so subsequent raw, offline-deskewed and stationary-median
replays use exactly the same physical motion.  RF2O is not a pose source for
this protocol and its optional comparison process is disabled: a LiDAR reader
recovery must not abort otherwise healthy wheel/IMU evidence.

The optional raw serial-input audit is disabled. The replay database preserves
all published scans needed for the comparisons, while disabling the audit
removes avoidable acquisition and filesystem load.

The automatic protocol gate requires:

- 13 checkpoints: automatic start; six outbound `L` checkpoints; five return
  `L` checkpoints; automatic final checkpoint from `Q`;
- at least 1.40 m total reach;
- each adjacent checkpoint 0.15--0.35 m apart in wheel/IMU odometry;
- at least 2.5 s stationary before every checkpoint;
- no more than 0.10 m cross-track deviation;
- no more than 5 degrees heading change; and
- final position within 0.10 m and heading within 5 degrees of the start.

Return code 10 means the physical-protocol gate failed.  The bundle and replay
archive are still intentionally retained and must still be copied for review.

## Course preparation

1. Use a level, hard floor beside a long flat wall.  Avoid glass, open doors,
   chair legs, people and movable objects within LiDAR view.
2. Establish a line parallel to the wall for the **LiDAR center**, not a wheel
   edge.  Mark 0.00, 0.25, 0.50, 0.75, 1.00, 1.25 and 1.50 m.
3. Measure the perpendicular wall-to-LiDAR-center offset at both the 0.00 m
   and 1.50 m marks.  Record both measurements, which side the wall is on when
   viewed from behind the robot, floor type, and any visible obstacles.
4. Align the robot forward at 0.00 m.  Its heading must remain unchanged for
   the entire out-and-back.  Do not use `A` or `D`.  If steering is required
   for safety or anyone enters the scene, abort with `Q` and use a new trial
   name.

## Cold-boot source and overlay preparation

After the JetBot reboots, `/dev/shm` is empty.  Clone the pinned candidate
shown in the command supplied with the finished implementation, then run:

```bash
cd /dev/shm/stop-scan-wall-CANDIDATE
bash ros2_slam/prepare_stop_scan_wall_lab.sh \
  /dev/shm/guarded-strict-0c2ff5b
```

The preflight is read-only with respect to sensors.  It runs all relevant
Python 3.6 tests, syntax-checks the trial wrapper, builds the strict SLAM
overlay when absent, verifies the installed prefix, and checks that LiDAR,
Phidget and Waveshare devices are present.  The first overlay build takes
roughly 15 minutes.  Do not continue unless it prints
`STOP-AND-SCAN LAB PREFLIGHT: PASS`.

## Run procedure

Use a fresh name if any prior attempt created output:

```bash
cd /dev/shm/stop-scan-wall-CANDIDATE
bash ros2_slam/run_stop_scan_wall_trial.sh \
  wall_stop_scan_CANDIDATE_01 \
  /dev/shm/guarded-strict-0c2ff5b \
  0 \
  raw
```

The final `0` explicitly records the zero-radian LiDAR yaw. Zero is also the
validated default, but keeping it explicit makes archived commands auditable.
Verify that the wrapper prints
`LiDAR yaw under test: 0.00000000 rad` before entering `RUN`.  The final
`raw` selects the unmodified scan baseline so this first live test isolates
the transform change from deskew.  Verify that the wrapper also prints
`Scan policy under test: raw`.

Type `RUN` only after the course is clear.  Wait for every stack, timing,
odometry and stationary preflight to pass and for the driving controls to
appear.  The initial checkpoint is automatic.

Before the `RUN` confirmation, the wrapper asks for wall side and both measured
offsets.  It rejects non-numeric values, offsets outside 0.20--4.00 m, or a
start/end difference over 0.05 m.  These values are stored in the immutable
trial manifest for the offline wall-fit test.

For each outbound mark 0.25 through 1.50 m:

1. Use `W` to approach the mark.
2. Press `SPACE` with the LiDAR center on the mark.
3. Wait at least three full seconds without touching the robot.
4. Press `L` once and wait for the checkpoint report.

At 1.50 m, do not turn.  Use `S` to travel backward.  At 1.25, 1.00, 0.75,
0.50 and 0.25 m, repeat `SPACE`, three-second wait, `L`.  At 0.00 m, press
`SPACE`, wait at least three seconds, and press `Q`; do **not** press `L` at
0.00 m because `Q` records the final checkpoint.

The starting speed is 0.15.  Brief repeated `W` or `S` commands are preferable
near marks.  Do not move the robot by hand at any time.

If the LiDAR stream becomes stale, the wall protocol immediately commands a
motor stop, rejects the current movement command and records a safety-pause
event.  It does not terminate the capture and it never restarts motion
automatically.  Wait until the LiDAR has recovered, then press `W` or `S`
again; a successful retry prints `MOTION DATA RECOVERED`.  Repeated pauses or
any failure to recover are grounds to finish with `Q` and preserve the data.

## Capture notes and artifact transfer

Immediately write down:

- measured wall offsets at 0.00 and 1.50 m;
- wall side (`left` or `right` viewed from behind);
- visible maximum lateral drift and final physical offset;
- whether any mark was overshot, disturbed or repeated; and
- whether anyone or anything entered the LiDAR scene.

Copy both the bundle and replay archive before rebooting.  The exact paths and
SHA-256 hashes print at the end of the run.  On the laptop, use unique
destinations and verify their hashes.

## Offline decision after capture

The first replay will publish only stationary temporal-median scans, use the
0.25 m insertion gate, the retained 4.0 m indoor range cap, and the strict
0.05 m correction guard.  It advances only if every planned stop produces a
valid median, outbound and return wall fits agree with each other and the two
physical wall-offset measurements within 0.05 m, and the 0.16 m-clearance
route remains connected.  Failure on this measured scene ends the
stationary-median branch and redirects work to pose/extrinsic calibration.

The replay pair is already fixed.  After extracting the replay archive, run:

```bash
cd /dev/shm/stop-scan-wall-CANDIDATE
bash ros2_slam/run_stop_scan_wall_replays.sh \
  /dev/shm/TRIAL_replay_bag/capture.sqlite3 \
  /dev/shm/guarded-strict-0c2ff5b \
  replay_TRIAL
```

This produces one dense deskewed 4.0 m baseline and one stationary-median,
0.25 m-gate candidate from the same `/scan_slam`, wheel/IMU and TF recording.
Both use 0.5x replay, an eight-second scheduling lead and the unchanged strict
matcher guard.  No settings may be adjusted after seeing either map.
