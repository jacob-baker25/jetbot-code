#!/usr/bin/env bash
set -eo pipefail

if [ "$#" -ne 1 ]; then
  echo "usage: $0 STRICT_OVERLAY_ROOT" >&2
  exit 2
fi

overlay_root=$1
strict_commit=0c2ff5b0b378573bde45ac8519333a54ae24bf8f
script_root=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
repo_root=$(cd "$script_root/.." && pwd)

test -d "$repo_root/.git"
test -f "$script_root/run_stop_scan_wall_trial.sh"
test -f "$script_root/analysis/analyze_stop_scan_protocol.py"
test "$(df -Pk /dev/shm | awk 'NR == 2 {print $4}')" -ge 524288

if pgrep -af \
  '[r]plidar_python_bridge.py|[p]hidget_imu_publisher.py|[w]aveshare_wheel_odometry.py|[i]mu_yaw_odometry.py|[s]can_deskew_relay.py|[s]ync_slam_toolbox_node|[r]f2o_laser_odometry_node|[r]eplay_recorder.py'; then
  echo "STOP: a sensor, mapping, or recording process is already running" >&2
  exit 1
fi

cd "$repo_root"

PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover \
  -s ros2_slam/analysis -p 'test_stop_scan_protocol.py'
PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover \
  -s ros2_slam/analysis -p 'test_stop_scan_wall_wrapper.py'
PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover \
  -s ros2_slam/analysis -p 'test_yaw0_lroute_wrapper.py'
PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover \
  -s ros2_slam/analysis -p 'test_lidar_yaw_defaults.py'
PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover \
  -s ros2_slam/analysis -p 'test_analyze_measured_wall.py'
PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover \
  -s ros2_slam/analysis -p 'test_hallway_trial.py'
PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover \
  -s ros2_slam/analysis -p 'test_scan_deskew_relay.py'
PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover \
  -s ros2_slam/analysis -p 'test_lidar_deskew.py'
PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover \
  -s ros2_slam/analysis -p 'test_matcher_profiles.py'
PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover \
  -s ros2_slam/analysis -p 'test_replay_player.py'
PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover \
  -s ros2_slam/analysis -p 'test_replay_trial.py'
bash -n "$script_root/run_stop_scan_wall_trial.sh"
bash -n "$script_root/run_stop_scan_wall_replays.sh"
bash -n "$script_root/run_yaw0_lroute_trial.sh"

source /opt/ros/eloquent/setup.bash
source "$HOME/autochair_ros2_ws/install/setup.bash"

if [ ! -f "$overlay_root/ws/install/slam_toolbox/share/slam_toolbox/local_setup.bash" ]; then
  if [ -e "$overlay_root" ]; then
    echo "STOP: strict overlay exists but is incomplete: $overlay_root" >&2
    echo "Preserve it for inspection and rerun with a new empty RAM path." >&2
    exit 1
  fi

  git fetch --depth 1 origin \
    refs/heads/analysis/guarded-karto-strict-translation:refs/remotes/origin/analysis/guarded-karto-strict-translation
  git cat-file -e "${strict_commit}^{commit}"
  test "$(git rev-parse "${strict_commit}^{commit}")" = "$strict_commit"

  mkdir -p "$overlay_root/source" "$overlay_root/ws/src"
  git archive "$strict_commit" | tar -x -C "$overlay_root/source"
  ln -s \
    "$overlay_root/source/ros2_slam/slam_toolbox" \
    "$overlay_root/ws/src/slam_toolbox"

  cd "$overlay_root/ws"
  MAKEFLAGS=-j1 colcon build \
    --executor sequential \
    --packages-select slam_toolbox \
    --symlink-install \
    --cmake-args -DBUILD_TESTING=OFF
fi

source "$overlay_root/ws/install/slam_toolbox/share/slam_toolbox/local_setup.bash"
test "$(ros2 pkg prefix slam_toolbox)" = "$overlay_root/ws/install/slam_toolbox"

test -e /dev/ttyUSB0
test -e /dev/serial/by-id/usb-TinyUSB_TinyUSB_Device_123456-if00
lsusb | grep -q '06c2:008d'
lsusb | grep -q '10c4:ea60'

echo
echo "STOP-AND-SCAN LAB PREFLIGHT: PASS"
echo "source_commit=$(git -C "$repo_root" rev-parse HEAD)"
echo "source_root=$repo_root"
echo "overlay_root=$overlay_root"
echo
echo "Run only after measuring the wall course:"
echo "  bash ros2_slam/run_stop_scan_wall_trial.sh wall_yaw0_raw_01 $overlay_root 0 raw"
echo
echo "Run only after measuring and clearing the L route:"
echo "  bash ros2_slam/run_yaw0_lroute_trial.sh yaw0_lroute_01 $overlay_root"
