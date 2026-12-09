#!/usr/bin/env bash
set -eo pipefail

if [ "$#" -ne 2 ] ||
   ! [[ "$1" =~ ^[A-Za-z0-9][A-Za-z0-9_-]{0,70}$ ]]; then
  echo "usage: $0 SHORT_TRIAL_NAME STRICT_OVERLAY_ROOT" >&2
  exit 2
fi

trial=$1
overlay_root=$2
script_root=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
repo_root=$(cd "$script_root/.." && pwd)
candidate=$(git -C "$repo_root" rev-parse HEAD)
bundle="$HOME/autochair_ros2_ws/experiments/${trial}_bundle.tar.gz"
replay_archive="/dev/shm/${trial}_replay_bag.tar.gz"

require_file() {
  if [ ! -f "$1" ]; then
    echo "STOP: required file missing: $1" >&2
    exit 1
  fi
}
require_absent() {
  if [ -e "$1" ]; then
    echo "STOP: output already exists: $1" >&2
    exit 1
  fi
}
require_space_kb() {
  available=$(df -Pk "$1" | awk 'NR == 2 {print $4}')
  if [ "$available" -lt "$2" ]; then
    echo "STOP: insufficient space at $1: ${available} KB available; $2 KB required" >&2
    exit 1
  fi
}

require_file "$script_root/run_hallway_trial.py"
require_file "$overlay_root/ws/install/slam_toolbox/share/slam_toolbox/local_setup.bash"
require_absent "$bundle"
require_absent "${bundle}.partial"
require_absent "/dev/shm/${trial}_replay_bag"
require_absent "$replay_archive"
require_space_kb /dev/shm 524288
require_space_kb "$HOME/autochair_ros2_ws/experiments" 65536

dirty=$(git -C "$repo_root" status --porcelain --untracked-files=no |
  grep -v 'ros2_slam/local_nodes/__pycache__/.*\.pyc$' || true)
if [ -n "$dirty" ]; then
  printf '%s\n' "$dirty"
  echo "STOP: tracked source files changed" >&2
  exit 1
fi

if pgrep -af \
  '[r]plidar_python_bridge.py|[p]hidget_imu_publisher.py|[w]aveshare_wheel_odometry.py|[i]mu_yaw_odometry.py|[s]can_deskew_relay.py|[s]ync_slam_toolbox_node|[r]f2o_laser_odometry_node|[r]eplay_recorder.py'; then
  echo "STOP: a sensor, mapping, or recording process is already running" >&2
  exit 1
fi

source /opt/ros/eloquent/setup.bash
source "$HOME/autochair_ros2_ws/install/setup.bash"
source "$overlay_root/ws/install/slam_toolbox/share/slam_toolbox/local_setup.bash"
slam_prefix=$(ros2 pkg prefix slam_toolbox)
if [ "$slam_prefix" != "$overlay_root/ws/install/slam_toolbox" ]; then
  echo "STOP: wrong slam_toolbox prefix: $slam_prefix" >&2
  exit 1
fi

echo
echo "CONTROLLED YAW-ZERO L-ROUTE VALIDATION"
echo "  - LiDAR yaw: 0 rad (validated production default)"
echo "  - Live mapping input: boundary-timed, wheel/IMU-deskewed scans"
echo "  - Indoor LiDAR range cap: 4.0 m"
echo "  - Raw sensor-input audit: disabled to reduce acquisition load"
echo "  - Replay recording: enabled; raw /scan remains available for audit"
echo "  - Drive speed: 0.15; turn speed: 0.08"
echo
echo "Keep people and movable objects out of the course."
echo "Stop and press L at every marked checkpoint after at least 3 seconds."
echo "Use A/D for the planned turns only; record any correction or contact."
echo "At the starting point, stop, wait at least 3 seconds, then press Q."
echo
read -r -p "Type RUN only after the measured L course is ready: " answer
if [ "$answer" != "RUN" ]; then
  echo "STOP: operator did not confirm the course" >&2
  exit 1
fi

set +e
python3 "$script_root/run_hallway_trial.py" "$trial" \
  --phase route \
  --odom wheel_imu_yaw \
  --rf2o-log-level warn \
  --rf2o-deadband off \
  --lidar-reader batched \
  --lidar-resampling cartesian \
  --lidar-stamp-model boundary_end \
  --lidar-input-scans 0 \
  --matcher-profile guarded_strict_range4 \
  --record-replay \
  --deskew-scans \
  --laser-x 0 \
  --laser-y 0 \
  --laser-z 0.1778 \
  --laser-yaw 0 \
  --drive-speed 0.15 \
  --turn-speed 0.08 \
  --source-git-head "$candidate"
trial_rc=$?
set -e

echo
echo "TRIAL RETURN CODE: $trial_rc"
for artifact in "$bundle" "$replay_archive"; do
  if [ -f "$artifact" ]; then
    ls -lh "$artifact"
    sha256sum "$artifact"
  else
    echo "MISSING ARTIFACT: $artifact"
  fi
done
echo "Copy both artifacts before rebooting the JetBot."
exit "$trial_rc"
