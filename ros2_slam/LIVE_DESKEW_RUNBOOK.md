# Live deskew candidate runbook

> **Status (2026-12-09): completed candidate runbook.** Deskew is integrated in
> the promoted indoor runner. Use this only to reproduce the original gate.

Pinned source commit:
`15d41db03fff483032f171a04742d6deb5c1e776`

This candidate tests one claim only: measured scan-boundary timing plus
zero-offset planar SE(2) correction can improve mapping when motion comes from
independent wheel translation and Phidget yaw.  It does not contain the
rejected fixed 25 ms correction.  It cannot be enabled with RF2O translation
or publish-time LiDAR stamps.

## Decision sequence

1. Run source-only tests.  No hardware is opened.
2. Run a stationary stack smoke test.  Do not drive the robot.
3. Only if both gates pass, record one controlled L-route with raw `/scan` and
   corrected `/scan_slam` captured together.
4. Replay the two scan streams from that one database to produce an exact
   same-motion baseline/candidate A/B.
5. Advance only if corner geometry, repeat-pass overlap, closure, and
   0.16 m-clearance connectivity improve without transport or timing failures.

## Gate 1: source-only preflight

Use a fresh RAM clone so stale bytecode and prior source trees cannot affect
the result:

```bash
(
set -eo pipefail

candidate=15d41db03fff483032f171a04742d6deb5c1e776
source_root=/dev/shm/live-deskew-15d41db

test ! -e "$source_root"

git clone \
  --depth 10 \
  --single-branch \
  --branch analysis/map-quality-replay \
  https://github.com/jacob-baker25/jetbot-code.git \
  "$source_root"

cd "$source_root"
git checkout --detach "$candidate"
test "$(git rev-parse HEAD)" = "$candidate"

python3 -m unittest discover \
  -s ros2_slam/analysis -p 'test_scan_deskew_relay.py'
python3 -m unittest discover \
  -s ros2_slam/analysis -p 'test_lidar_deskew.py'
python3 -m unittest discover \
  -s ros2_slam/analysis -p 'test_hallway_trial.py'
python3 -m unittest discover \
  -s ros2_slam/analysis -p 'test_replay_player.py'
python3 -m unittest discover \
  -s ros2_slam/analysis -p 'test_replay_trial.py'

source /opt/ros/eloquent/setup.bash
source "$HOME/autochair_ros2_ws/install/setup.bash"

python3 ros2_slam/local_nodes/scan_deskew_relay.py --help >/dev/null
python3 ros2_slam/local_nodes/replay_player.py --help >/dev/null

echo "LIVE DESKEW SOURCE PREFLIGHT: PASS"
)
```

Any failed test stops the candidate.  Fix it before starting sensors.

## Gate 2: stationary stack smoke

The strict SLAM overlay and the installed RF2O policy build must already be
present.  Place the robot on the floor with clear wheel and LiDAR space, connect
the Phidget IMU and Waveshare controller, and keep the robot stationary for the
entire trial.

```bash
(
set -eo pipefail

candidate=15d41db03fff483032f171a04742d6deb5c1e776
source_root=/dev/shm/live-deskew-15d41db
overlay_root=/dev/shm/guarded-strict-0c2ff5b
trial=wheel_imu_deskew_stationary_15d41db_01

test "$(git -C "$source_root" rev-parse HEAD)" = "$candidate"
test -f "$overlay_root/ws/install/slam_toolbox/share/slam_toolbox/local_setup.bash"

source /opt/ros/eloquent/setup.bash
source "$HOME/autochair_ros2_ws/install/setup.bash"
source "$overlay_root/ws/install/slam_toolbox/share/slam_toolbox/local_setup.bash"

test "$(ros2 pkg prefix slam_toolbox)" = \
  "$overlay_root/ws/install/slam_toolbox"

cd "$source_root"

python3 ros2_slam/run_hallway_trial.py "$trial" \
  --phase stationary \
  --odom wheel_imu_yaw \
  --rf2o-log-level warn \
  --rf2o-deadband off \
  --lidar-reader batched \
  --lidar-resampling cartesian \
  --lidar-stamp-model boundary_end \
  --lidar-input-scans 300 \
  --matcher-profile guarded_strict \
  --record-replay \
  --deskew-scans \
  --laser-x 0 \
  --laser-y 0 \
  --laser-z 0.1778 \
  --laser-yaw 0 \
  --source-git-head "$candidate"
)
```

Accept this gate only when the run reports PASS for odometry, scan/TF
synchronization, stationary preflight, measured boundary stamps, and scan
deskew policy.  The relay summary must report corrected scans.  Loss of pose
coverage after the first corrected scan is fatal by design.

## Gate 3: same-capture map A/B

Do not collect separate physical baseline and candidate routes.  The candidate
route records both topics.  Replay its raw `/scan` as the baseline and its
corrected `/scan_slam` as the candidate, with the same recorded odometry and TF
in both cases.  Use replay rate 0.5 if rate 1.0 reports any late burst.  Exact
commands are generated only after Gate 2 passes and the route database name is
known.

## Stop rules

- Stop on wheel/IMU timestamp failure, runtime pose-coverage loss, replay
  lateness, or missing scan-deskew markers.
- Do not tune matcher thresholds during this A/B.
- Do not infer success from map dimensions or appearance alone.
- Do not adopt live deskew unless map-level navigation metrics improve.
