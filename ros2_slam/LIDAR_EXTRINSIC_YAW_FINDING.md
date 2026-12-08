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

## Interpretation and limits

This result explains why earlier maps could still resemble rooms while showing
ghost walls and inconsistent corners. A stationary 360-degree scan remains
recognizable after a 180-degree rotation, but the rotated scan geometry is
inconsistent with forward wheel/IMU motion.

The evidence is strong enough to prioritize yaw 0, but not yet to silently
change the production default. One short live validation must confirm that the
correct side/distance and improved matching survive outside replay.

## Next gate

1. Run a short measured-wall live session with yaw 0.
2. Confirm the wall is on the physical side and within 0.10 m of its measured
   distance.
3. Run one controlled 90-degree corner and check for a single corner rather
   than mirrored or doubled structure.
4. If both pass, repeat the L-route and then change the normal configuration.

Do not resume motion-filter or scan-keyframe tuning until this transform gate
is resolved; those changes would confound the much stronger extrinsic finding.
