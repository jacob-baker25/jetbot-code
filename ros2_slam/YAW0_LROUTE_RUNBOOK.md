# Yaw-zero live L-route validation

> **Status (2026-12-09): active mapping fallback.** The configuration is
> qualified, but the next project gate is localization on the existing map, not
> another routine mapping run.

## Purpose

This is the controlled live validation for the promoted indoor mapping stack.
It uses the physically validated zero-radian LiDAR extrinsic, wheel translation
with Phidget yaw, measured scan-boundary timestamps, live SE(2) scan deskew,
the guarded-strict matcher, and a 4.0 m indoor LiDAR range cap. The optional raw
serial-input audit remains disabled to reduce acquisition load, while the
replay database still records raw `/scan` and corrected `/scan_slam` inputs.

The 12 m guarded-strict profile remains an immutable diagnostic baseline. Do
not resume matcher, range, deskew, or keyframe sweeps unless held-out
localization or navigation exposes a specific repeatable failure.

## Course

Use a quiet, level, hard-floor L-shaped hallway. One-foot floor tiles are an
appropriate reference.

1. Choose a clear turning point in the center of the corner/intersection with
   enough room for the complete chassis to rotate without touching anything.
2. Use tile seams or a tape to establish two perpendicular centerlines through
   the turning point.
3. On the first leg, mark the start 6 ft before the turning point and an
   intermediate point 3 ft from the start.
4. On the perpendicular leg, mark points 3 ft and 6 ft beyond the turning
   point.
5. Every mark refers to the LiDAR center, not the front edge, caster, or wheel.
6. Photograph or sketch the course and record whether the outbound corner turn
   is left or right.

Before launching, point the robot exactly along the first centerline and roll
it gently by hand only enough to leave the swivel caster aligned. Once the
program starts, do not reposition it manually.

## Motion sequence

The initial start checkpoint is automatic. At every listed checkpoint, press
`SPACE`, remain stationary for at least three seconds, then press `L` once.

1. Drive 3 ft along leg A; checkpoint.
2. Drive to the 6 ft turning point; checkpoint.
3. Make the planned 90-degree turn with brief repeated `A` or `D` presses;
   stop on the perpendicular centerline and checkpoint again at the same
   turning point.
4. Drive 3 ft along leg B; checkpoint.
5. Drive to 6 ft on leg B; checkpoint.
6. Make a controlled 180-degree turn; stop and checkpoint at the same endpoint.
7. Return to the 3 ft mark on leg B; checkpoint.
8. Return to the corner; checkpoint before turning.
9. Make the planned opposite 90-degree turn; stop and checkpoint again at the
   corner.
10. Return to the 3 ft mark on leg A; checkpoint.
11. Return to the start; press `SPACE`, wait at least three seconds, then press
    `Q`. Do not press `L` at the start because `Q` records the final checkpoint.

Use `A`/`D` only for the three planned turns. A small unavoidable straight-line
drift is evidence, not a reason to chase the centerline. Abort for collision
risk, manual handling, an unrecovered sensor fault, or a person remaining in
the scene. Write down any brief correction, obstruction, contact, or crossing.

## Run

From the pinned source checkout after the preflight passes:

```bash
bash ros2_slam/run_yaw0_lroute_trial.sh \
  yaw0_lroute_CANDIDATE_01 \
  /dev/shm/guarded-strict-0c2ff5b
```

Confirm the wrapper prints zero yaw, boundary-timed deskewed scans, the 4.0 m
indoor cap, disabled raw-input audit, and enabled replay recording. Type
uppercase `RUN` only after the course is clear.

## Required artifacts and decision

Copy both the bundle and replay archive and verify their printed SHA-256 hashes
before rebooting. The live run must have complete replay integrity and no
unrecovered sensor process failure. Physical closure and checkpoint distances
are evidence but are not silently used to tune SLAM.

The offline decision uses two replays from this database:

- raw `/scan_slam` with no scan policy; and
- the same `/scan_slam` deskewed from the recorded wheel/IMU trajectory.

Both use the same zero-yaw static transform, archived guarded-strict parameters,
0.5 replay rate, scheduling lead, and map metrics. Deskew advances only if it
improves occupied-boundary coherence and navigable connectivity without
creating timing failures or blocking the recorded trajectory.

Run the complete immutable comparison with:

```bash
bash ros2_slam/run_yaw0_lroute_replays.sh \
  /dev/shm/yaw0_lroute_CAPTURE_replay_bag/capture.sqlite3 \
  /dev/shm/yaw0_lroute_CAPTURE_RESULTS/results.json \
  /dev/shm/guarded-strict-0c2ff5b \
  yaw0_lroute_ab_CANDIDATE_01
```

The runner produces two replay archives, raw and deskew endpoint-attribution
archives, and navigation reports using the 0.22 m square footprint plus 0.05 m
clearance. Both mapper replays must return zero. Interpret pedestrian returns
from the pass/motion attribution rather than deleting scans from only one side
of the comparison.

## Range-4 transfer validation

The same-capture raw/deskew result showed that deskew modestly improves
keyframe agreement but does not remove the dominant long diagonal structures.
Do not repeat the rejected 0.25-radian heading or 0.25-metre moving-scan gate
experiments. Instead, validate whether the previously qualified 4.0 m indoor
range cap transfers to this corrected-yaw route while keeping the deskewed
baseline otherwise unchanged:

```bash
bash ros2_slam/run_yaw0_lroute_range4_replay.sh \
  /dev/shm/yaw0_lroute_CAPTURE_replay_bag/capture.sqlite3 \
  /dev/shm/yaw0_lroute_CAPTURE_RESULTS/results.json \
  /dev/shm/yaw0_lroute_CAPTURE_RESULTS/trajectory.csv \
  /dev/shm/guarded-strict-0c2ff5b \
  yaw0_lroute_range4_CANDIDATE_01
```

This is one transfer test, not a new range sweep. It advances only if replay
timing passes, the false outer geometry is materially reduced, endpoint-pass
agreement does not regress, and the recorded route remains traversable with
0.16 m centre clearance. Retain the 12 m deskew result as the immutable
comparison.
