#!/usr/bin/env bash
set -eo pipefail

if [ "$#" -ne 4 ] ||
   ! [[ "$4" =~ ^[A-Za-z0-9][A-Za-z0-9_-]{0,45}$ ]]; then
  echo "usage: $0 CAPTURE_SQLITE3 RESULTS_JSON STRICT_OVERLAY_ROOT OUTPUT_PREFIX" >&2
  exit 2
fi

database=$1
results_json=$2
overlay_root=$3
prefix=$4
script_root=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
repo_root=$(cd "$script_root/.." && pwd)
candidate=$(git -C "$repo_root" rev-parse HEAD)
params="$script_root/slam_toolbox/config/mapper_params_online_sync_guarded_strict.yaml"

raw_trial="${prefix}_raw"
deskew_trial="${prefix}_deskew"
raw_attribution="${prefix}_raw_attribution"
deskew_attribution="${prefix}_deskew_attribution"
raw_navigation="/dev/shm/${prefix}_raw_navigation.json"
deskew_navigation="/dev/shm/${prefix}_deskew_navigation.json"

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
require_file "$params"
require_file "$script_root/run_replay_trial.py"
require_file "$script_root/analysis/attribute_lidar_endpoints.py"
require_file "$script_root/analysis/analyze_map_navigation.py"
require_file "$overlay_root/ws/install/slam_toolbox/share/slam_toolbox/local_setup.bash"

test "$(df -Pk /dev/shm | awk 'NR == 2 {print $4}')" -ge 524288 || {
  echo "STOP: at least 512 MiB free is required in /dev/shm" >&2
  exit 1
}

for path in \
  "/dev/shm/$raw_trial" "/dev/shm/${raw_trial}.tar.gz" \
  "/dev/shm/$deskew_trial" "/dev/shm/${deskew_trial}.tar.gz" \
  "/dev/shm/$raw_attribution" "/dev/shm/${raw_attribution}.tar.gz" \
  "/dev/shm/$deskew_attribution" "/dev/shm/${deskew_attribution}.tar.gz" \
  "$raw_navigation" "$deskew_navigation"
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

echo "SAME-CAPTURE YAW-ZERO L-ROUTE ANALYSIS"
echo "  database: $database"
echo "  results:  $results_json"
echo "  params:   $params"
echo "  raw:      $raw_trial"
echo "  deskew:   $deskew_trial"
echo "  LiDAR yaw for both paths: 0 rad"

set +e
python3 ros2_slam/run_replay_trial.py "$raw_trial" \
  --database "$database" \
  --scan-source-topic /scan_slam \
  --overlay-root "$overlay_root" \
  --params-file "$params" \
  --rate 0.5 \
  --schedule-lead 8.0 \
  --laser-yaw 0 \
  --source-git-head "$candidate"
raw_rc=$?

python3 ros2_slam/run_replay_trial.py "$deskew_trial" \
  --database "$database" \
  --scan-source-topic /scan_slam \
  --deskew-scans \
  --overlay-root "$overlay_root" \
  --params-file "$params" \
  --rate 0.5 \
  --schedule-lead 8.0 \
  --laser-yaw 0 \
  --source-git-head "$candidate"
deskew_rc=$?
set -e

for trial in "$raw_trial" "$deskew_trial"; do
  require_file "/dev/shm/$trial/map.yaml"
  require_file "/dev/shm/$trial/map.pgm"
done

python3 ros2_slam/analysis/attribute_lidar_endpoints.py \
  --database "$database" \
  --results-json "$results_json" \
  --output "/dev/shm/$raw_attribution" \
  --laser-yaw 0 \
  --raw-projection

python3 ros2_slam/analysis/attribute_lidar_endpoints.py \
  --database "$database" \
  --results-json "$results_json" \
  --output "/dev/shm/$deskew_attribution" \
  --laser-yaw 0

python3 ros2_slam/analysis/analyze_map_navigation.py \
  "/dev/shm/$raw_trial/map.yaml" \
  --robot-width 0.22 \
  --robot-length 0.22 \
  --safety-margin 0.05 \
  --output "$raw_navigation"

python3 ros2_slam/analysis/analyze_map_navigation.py \
  "/dev/shm/$deskew_trial/map.yaml" \
  --robot-width 0.22 \
  --robot-length 0.22 \
  --safety-margin 0.05 \
  --output "$deskew_navigation"

tar -C /dev/shm -czf "/dev/shm/${raw_attribution}.tar.gz" \
  "$raw_attribution"
tar -C /dev/shm -czf "/dev/shm/${deskew_attribution}.tar.gz" \
  "$deskew_attribution"

echo
echo "=== REPLAY RETURN CODES ==="
printf 'raw_returncode=%s\n' "$raw_rc"
printf 'deskew_returncode=%s\n' "$deskew_rc"

echo "=== RAW MAP NAVIGATION ==="
cat "$raw_navigation"
echo "=== DESKEW MAP NAVIGATION ==="
cat "$deskew_navigation"

artifacts=(
  "/dev/shm/${raw_trial}.tar.gz"
  "/dev/shm/${deskew_trial}.tar.gz"
  "/dev/shm/${raw_attribution}.tar.gz"
  "/dev/shm/${deskew_attribution}.tar.gz"
  "$raw_navigation"
  "$deskew_navigation"
)
ls -lh "${artifacts[@]}"
sha256sum "${artifacts[@]}"

test "$raw_rc" -eq 0
test "$deskew_rc" -eq 0
echo "YAW-ZERO RAW/DESKEW ANALYSIS: PASS"
