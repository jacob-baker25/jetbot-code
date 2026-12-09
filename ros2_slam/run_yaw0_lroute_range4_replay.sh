#!/usr/bin/env bash
set -eo pipefail

if [ "$#" -ne 5 ] ||
   ! [[ "$5" =~ ^[A-Za-z0-9][A-Za-z0-9_-]{0,45}$ ]]; then
  echo "usage: $0 CAPTURE_SQLITE3 RESULTS_JSON TRAJECTORY_CSV STRICT_OVERLAY_ROOT OUTPUT_PREFIX" >&2
  exit 2
fi

database=$1
results_json=$2
trajectory_csv=$3
overlay_root=$4
prefix=$5
script_root=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
repo_root=$(cd "$script_root/.." && pwd)
candidate=$(git -C "$repo_root" rev-parse HEAD)
params="$script_root/slam_toolbox/config/mapper_params_online_sync_guarded_strict_range4.yaml"

trial="${prefix}_deskew_range4"
attribution="${prefix}_deskew_range4_attribution"
navigation="/dev/shm/${prefix}_deskew_range4_navigation.json"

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

require_file "$database"
require_file "$results_json"
require_file "$trajectory_csv"
require_file "$params"
require_file "$script_root/run_replay_trial.py"
require_file "$script_root/analysis/attribute_lidar_endpoints.py"
require_file "$script_root/analysis/analyze_map_navigation.py"
require_file "$overlay_root/ws/install/slam_toolbox/share/slam_toolbox/local_setup.bash"

test "$(df -Pk /dev/shm | awk 'NR == 2 {print $4}')" -ge 262144 || {
  echo "STOP: at least 256 MiB free is required in /dev/shm" >&2
  exit 1
}

for path in \
  "/dev/shm/$trial" "/dev/shm/${trial}.tar.gz" \
  "/dev/shm/$attribution" "/dev/shm/${attribution}.tar.gz" \
  "$navigation"
do
  require_absent "$path"
done

dirty=$(git -C "$repo_root" status --porcelain --untracked-files=no |
  grep -v 'ros2_slam/local_nodes/__pycache__/.*\.pyc$' || true)
if [ -n "$dirty" ]; then
  printf '%s\n' "$dirty"
  echo "STOP: tracked source files changed" >&2
  exit 1
fi

if pgrep -af \
  '[r]un_replay_trial.py|[r]eplay_player.py|[s]ync_slam_toolbox_node|[o]nline_sync_launch.py|[s]tatic_transform_publisher'; then
  echo "STOP: a replay or mapping process is already running" >&2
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

cd "$repo_root"

echo "YAW-ZERO L-ROUTE RANGE-4 VALIDATION"
echo "  database:   $database"
echo "  results:    $results_json"
echo "  trajectory: $trajectory_csv"
echo "  params:     $params"
echo "  trial:      $trial"
echo "  fixed policy: /scan_slam, deskew, yaw=0 rad, 0.5x, 8 s lead"
echo "  only map-policy change from the existing deskew baseline: max range 12 m -> 4 m"

set +e
python3 ros2_slam/run_replay_trial.py "$trial" \
  --database "$database" \
  --scan-source-topic /scan_slam \
  --deskew-scans \
  --overlay-root "$overlay_root" \
  --params-file "$params" \
  --rate 0.5 \
  --schedule-lead 8.0 \
  --laser-yaw 0 \
  --source-git-head "$candidate"
replay_rc=$?
set -e

require_file "/dev/shm/$trial/map.yaml"
require_file "/dev/shm/$trial/map.pgm"

python3 ros2_slam/analysis/attribute_lidar_endpoints.py \
  --database "$database" \
  --results-json "$results_json" \
  --output "/dev/shm/$attribution" \
  --maximum-range 4.0 \
  --laser-yaw 0

python3 ros2_slam/analysis/analyze_map_navigation.py \
  "/dev/shm/$trial/map.yaml" \
  --robot-width 0.22 \
  --robot-length 0.22 \
  --safety-margin 0.05 \
  --trajectory "$trajectory_csv" \
  --output "$navigation"

tar -C /dev/shm -czf "/dev/shm/${attribution}.tar.gz" \
  "$attribution"

echo
echo "=== REPLAY RETURN CODE ==="
printf 'range4_returncode=%s\n' "$replay_rc"
echo "=== RANGE-4 MAP NAVIGATION ==="
cat "$navigation"

artifacts=(
  "/dev/shm/${trial}.tar.gz"
  "/dev/shm/${attribution}.tar.gz"
  "$navigation"
)
ls -lh "${artifacts[@]}"
sha256sum "${artifacts[@]}"

test "$replay_rc" -eq 0
echo "YAW-ZERO DESKEW RANGE-4 VALIDATION: PASS"
