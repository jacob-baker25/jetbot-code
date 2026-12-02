#!/usr/bin/env bash
set -eo pipefail

script_root=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
cd "$script_root/.."

source /opt/ros/eloquent/setup.bash
source "$HOME/autochair_ros2_ws/install/setup.bash"

python3 -m unittest discover \
  -s ros2_slam/analysis \
  -p 'test_lidar_stamp_model.py'

python3 -m unittest discover \
  -s ros2_slam/analysis \
  -p 'test_teleop_event_log.py'

python3 -m unittest discover \
  -s ros2_slam/analysis \
  -p 'test_lidar_serial_reader.py'

python3 -m unittest discover \
  -s ros2_slam/analysis \
  -p 'test_session_timing.py'

python3 -m unittest discover \
  -s ros2_slam/analysis \
  -p 'test_hallway_trial.py'

bash -n ros2_slam/run_turn_timing_capture.sh
python3 ros2_slam/local_nodes/lidar_serial_reader.py \
  --check-batched-driver

printf 'TURN TIMING CANDIDATE PREFLIGHT: PASS\ncommit=%s\n' \
  "$(git rev-parse HEAD)"
