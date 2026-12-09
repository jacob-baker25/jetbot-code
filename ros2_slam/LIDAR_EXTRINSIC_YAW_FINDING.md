# LiDAR extrinsic-yaw finding

> **Status (2026-12-09): qualified result.** Zero yaw is the production default.
> Any “next experiment” language below records the sequence at that time and is
> superseded by `CURRENT_STATUS.md`.

## Result

The measured right-wall stop-and-scan capture
`wall_stop_scan_ba6a585_04` strongly supports a zero-degree LiDAR yaw and
contradicts the previously retained 180-degree static yaw. This is an
extrinsic-frame finding, not a change to the already repaired clockwise to ROS
counterclockwise angle conversion.

The chassis direction is independently known: the route used `W` for outbound
forward motion and `S` for the reverse return. The wheel/IMU trajectory moved
1.488 m along positive route projection and closed within 9 mm.

## Physical-reference evidence

The wall was physically on the robot's right at a measured distance of
0.9144 m. Thirteen checkpoint-aligned temporal medians used 31--35 stationary
scans each.

With LiDAR yaw 0:

- outbound wall-distance median: 0.9073 m;
- return wall-distance median: 0.9072 m;
- difference between pass medians: 0.14 mm;
- maximum difference at matched outbound/return stops: 2.5 mm;
- fitted wall-angle disagreement between passes: 0.20 degrees.

With LiDAR yaw 180, the physical right wall cannot be selected on the right.
It instead appears in the mirrored left-wall band. That is the expected effect
of an unnecessary 180-degree extrinsic rotation.

## Controlled SLAM replay

The same database, `/scan_slam` messages, odometry, TF, guarded-strict range-4
parameters, SLAM binary, 0.5 replay rate, and 8-second scheduling lead were used
for both trials. Both had zero late messages. Only the static LiDAR yaw changed.

| Metric | Yaw 180 | Yaw 0 |
|---|---:|---:|
| Karto sequential decisions accepted | 1/4 | 4/4 |
| Translation-limit rejections | 3 | 0 |
| Occupied map cells | 406 | 253 |
| 8-connected occupied components | 38 | 18 |
| Occupied cells in measured right-wall band | 18 | 61 |
| Occupied cells in mirrored left-wall band | 92 | 0 |

The yaw-0 map has visibly more coherent parallel boundaries and substantially
less fragmented occupied geometry. The change in accepted matches is especially
important: the incorrect yaw made otherwise high-response scan matches demand
more translation than the safety guard permits.

## Held-out moving L-route replay

An earlier 248.112-second L-route capture was then used as a held-out test.  It
was not used to form the yaw hypothesis and contains translation, multiple
turns, and a return near the start.  The strict comparison used the same
database, exact archived parameter bytes, replay-runner hash, scan source,
0.5 rate, 1.0-second scheduling lead, and zero late messages.  Only the static
LiDAR yaw changed.

The raw `/scan` pair is the most independent comparison because it bypasses
the live deskew relay, which had itself been configured with the old pi-radian
extrinsic.

| Held-out raw-scan metric | Yaw 180 | Yaw 0 |
|---|---:|---:|
| Karto sequential decisions accepted | 14/29 | 29/29 |
| Translation-limit rejections | 14 | 0 |
| Low-response rejections | 1 | 0 |
| Minimum accepted response | 0.540 | 0.721 |
| Occupied map cells | 2,013 | 701 |
| 8-connected occupied components | 330 | 26 |
| Isolated occupied cells | 204 | 7 |
| Clearance-connected components | 29 | 4 |
| Clearance-safe cells reachable from start | 1,205 | 3,682 |
| Largest clearance-connected area | 3.01 m2 | 9.21 m2 |

The recorded live-deskew stream independently showed the same direction of
effect: accepted matches changed from 14/29 to 29/29, occupied components from
280 to 31, isolated cells from 157 to 10, and largest clearance-connected area
from 3.18 m2 to 9.29 m2.  The exact historical-parameter rerun reproduced the
yaw-0 map byte-for-byte.  Thus neither parameter drift, replay scheduling,
deskew, nor the measured-wall scene explains the improvement.

The yaw-0 raw and recorded-deskew maps are comparably coherent.  Deskew has not
yet shown enough incremental benefit to include it in the first live yaw gate;
use raw scans first so the transform remains the only mapping variable.

## Interpretation and limits

This result explains why earlier maps could still resemble rooms while showing
ghost walls and inconsistent corners. A stationary 360-degree scan remains
recognizable after a 180-degree rotation, but the rotated scan geometry is
inconsistent with forward wheel/IMU motion.

The wall result plus the held-out moving capture made yaw 0 the strongly
preferred candidate.  The subsequent live validation below completed the
remaining physical gate, so zero radians is now the production default.

## Live zero-yaw validation

`wall_yaw0_raw_4de47e1_02` used raw scans, zero yaw, a physical right wall at
0.9144 m, and 13 checkpoint-aligned medians of 33--34 scans each.  It found:

- outbound wall-distance median 0.8932 m;
- return wall-distance median 0.8925 m;
- pass-median difference 0.7 mm;
- maximum matched-stop difference 2.7 mm; and
- outbound/return fitted-angle difference 0.13 degrees.

The old 180-degree interpretation could not find enough right-wall points at
checkpoint 4.  One LiDAR recovery occurred while moving between checkpoints 3
and 4, but every checkpoint median had complete fresh coverage.  The physical
route narrowly missed its independent drift gate: observed and estimated
closure were both approximately 0.11 m.  That real chassis drift does not
weaken the stationary wall-side result.

## Decision and completed follow-on

The live, replay, and held-out evidence now justify changing every operational
LiDAR-yaw default to zero.  Historical 180-degree trials remain reproducible
only when their yaw is supplied explicitly.

That controlled live L-route and its same-capture replay comparison are now
complete. The zero-yaw route produced coherent local L-shaped geometry. Live
deskew preserved the corrected map, and the later 4.0 m indoor transfer removed
weak distant structure without changing the final mapped route materially.

Zero yaw, wheel translation, Phidget yaw, boundary-end stamps, live deskew, and
the guarded-strict 4 m profile are now the frozen indoor configuration. Do not
resume motion-filter or scan-keyframe tuning unless saved-map localization or
real planning exposes a specific repeatable map failure.
