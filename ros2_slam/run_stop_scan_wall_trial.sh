#!/usr/bin/env bash
set -eo pipefail

if { [ "$#" -lt 2 ] || [ "$#" -gt 4 ]; } ||
   ! [[ "$1" =~ ^[A-Za-z0-9][A-Za-z0-9_-]{0,70}$ ]]; then
  echo "usage: $0 SHORT_TRIAL_NAME STRICT_OVERLAY_ROOT [LASER_YAW_RAD] [raw|deskew]" >&2
  exit 2
fi

trial=$1
overlay_root=$2
laser_yaw=${3:-0.0}
scan_policy=${4:-raw}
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
require_file "$script_root/analysis/analyze_stop_scan_protocol.py"
require_file "$overlay_root/ws/install/slam_toolbox/share/slam_toolbox/local_setup.bash"
require_absent "$bundle"
require_absent "${bundle}.partial"
require_absent "/dev/shm/${trial}_replay_bag"
require_absent "$replay_archive"
require_space_kb /dev/shm 262144
require_space_kb "$HOME/autochair_ros2_ws/experiments" 65536

if ! python3 - "$laser_yaw" <<'PY'
import math
import sys
try:
    value = float(sys.argv[1])
except ValueError:
    raise SystemExit(1)
if not math.isfinite(value) or not -2.0 * math.pi <= value <= 2.0 * math.pi:
    raise SystemExit(1)
PY
then
  echo "STOP: LASER_YAW_RAD must be finite and within +/-2*pi" >&2
  exit 2
fi
if [ "$scan_policy" != "raw" ] && [ "$scan_policy" != "deskew" ]; then
  echo "STOP: scan policy must be raw or deskew" >&2
  exit 2
fi
deskew_args=()
if [ "$scan_policy" = "deskew" ]; then
  deskew_args=(--deskew-scans)
fi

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
echo "MEASURED WALL STOP-AND-SCAN TRIAL"
echo "  - LiDAR center path: parallel to a flat wall"
echo "  - Mark 0.00 through 1.50 m at 0.25 m intervals"
echo "  - Keep people and movable objects out of the scene"
echo "  - Do not use A or D; abort if steering is needed for safety"
printf '  - LiDAR yaw under test: %.8f rad\n' "$laser_yaw"
printf '  - Scan policy under test: %s\n' "$scan_policy"
echo
echo "At every mark: press SPACE, wait at least 3 seconds, then press L."
echo "At 1.50 m, reverse with S without turning."
echo "On return, stop at every 0.25 m mark and press L after the dwell."
echo "At the original point, press SPACE, wait at least 3 seconds, then Q."
echo "The runner starts at drive speed 0.15 and validates the protocol."
echo
read -r -p "Wall side viewed from behind (left/right): " wall_side
read -r -p "Wall-to-LiDAR-center distance at 0.00 m (metres): " wall_start
read -r -p "Wall-to-LiDAR-center distance at 1.50 m (metres): " wall_end
if ! python3 - "$wall_side" "$wall_start" "$wall_end" <<'PY'
import math
import sys
side = sys.argv[1]
try:
    values = [float(value) for value in sys.argv[2:]]
except ValueError:
    raise SystemExit(1)
if side not in ('left', 'right'):
    raise SystemExit(1)
if any(not math.isfinite(value) or not 0.20 <= value <= 4.0
       for value in values):
    raise SystemExit(1)
if abs(values[0] - values[1]) > 0.05:
    raise SystemExit(1)
PY
then
  echo "STOP: invalid wall measurements or offsets differ by more than 0.05 m" >&2
  exit 1
fi

read -r -p "Type RUN only after the measured course is ready: " answer
if [ "$answer" != "RUN" ]; then
  echo "STOP: operator did not confirm the course" >&2
  exit 1
fi

set +e
python3 "$script_root/run_hallway_trial.py" "$trial" \
  --phase route \
  --protocol wall_stop_scan \
  --odom wheel_imu_yaw \
  --rf2o-log-level warn \
  --rf2o-deadband off \
  --lidar-reader batched \
  --lidar-resampling cartesian \
  --lidar-stamp-model boundary_end \
  --lidar-input-scans 0 \
  --matcher-profile guarded_strict \
  --record-replay \
  "${deskew_args[@]}" \
  --laser-x 0 \
  --laser-y 0 \
  --laser-z 0.1778 \
  --laser-yaw "$laser_yaw" \
  --drive-speed 0.15 \
  --turn-speed 0.08 \
  --wall-side "$wall_side" \
  --wall-distance-start "$wall_start" \
  --wall-distance-end "$wall_end" \
  --source-git-head "$candidate"
trial_rc=$?
set -e

echo
echo "TRIAL RETURN CODE: $trial_rc"
ls -lh "$bundle" "$replay_archive"
sha256sum "$bundle" "$replay_archive"
echo "Copy both artifacts before rebooting the JetBot."
exit "$trial_rc"
