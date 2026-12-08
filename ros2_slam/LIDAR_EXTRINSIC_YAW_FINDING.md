# LiDAR extrinsic-yaw finding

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

The wall result plus the held-out moving capture make yaw 0 the strongly
preferred candidate.  Do not silently change the production default until one
short live validation confirms that the correct side/distance and improved
matching survive outside replay.

## Next gate

1. Run a short measured-wall live session with yaw 0.  Pass `0` as the third
   argument and `raw` as the fourth argument to
   `run_stop_scan_wall_trial.sh`; the wrapper prints both selections before
   any motion.  It retains pi plus deskew only as its backward-compatible
   defaults.  The first live gate uses raw scans so yaw is the only changed
   mapping variable.
2. Confirm the wall is on the physical side and within 0.10 m of its measured
   distance.
3. Run one controlled 90-degree corner and check for a single corner rather
   than mirrored or doubled structure.
4. If both pass, repeat the L-route and then change the normal configuration.

Do not resume motion-filter or scan-keyframe tuning until this transform gate
is resolved; those changes would confound the much stronger extrinsic finding.
