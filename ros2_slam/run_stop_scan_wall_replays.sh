#!/usr/bin/env bash
set -eo pipefail

if [ "$#" -ne 3 ] ||
   ! [[ "$3" =~ ^[A-Za-z0-9][A-Za-z0-9_-]{0,50}$ ]]; then
  echo "usage: $0 CAPTURE_SQLITE3 STRICT_OVERLAY_ROOT OUTPUT_PREFIX" >&2
  exit 2
fi

database=$1
overlay_root=$2
prefix=$3
script_root=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
repo_root=$(cd "$script_root/.." && pwd)
candidate=$(git -C "$repo_root" rev-parse HEAD)
baseline="${prefix}_dense"
median="${prefix}_stationary_median025"
baseline_params="$script_root/slam_toolbox/config/mapper_params_online_sync_guarded_strict_range4.yaml"
median_params="$script_root/slam_toolbox/config/mapper_params_online_sync_guarded_strict_range4_distance025.yaml"

test -f "$database"
test -f "$baseline_params"
test -f "$median_params"
test -f "$overlay_root/ws/install/slam_toolbox/share/slam_toolbox/local_setup.bash"
test "$(df -Pk /dev/shm | awk 'NR == 2 {print $4}')" -ge 262144

for trial in "$baseline" "$median"; do
  test ! -e "/dev/shm/$trial"
  test ! -e "/dev/shm/${trial}.tar.gz"
done

if pgrep -af \
  '[r]un_replay_trial.py|[r]eplay_player.py|[s]ync_slam_toolbox_node|[o]nline_sync_launch.py|[s]tatic_transform_publisher'; then
  echo "STOP: a replay or mapping process is already running" >&2
  exit 1
fi

source /opt/ros/eloquent/setup.bash
source "$HOME/autochair_ros2_ws/install/setup.bash"
source "$overlay_root/ws/install/slam_toolbox/share/slam_toolbox/local_setup.bash"
test "$(ros2 pkg prefix slam_toolbox)" = "$overlay_root/ws/install/slam_toolbox"

cd "$repo_root"
set +e
python3 ros2_slam/run_replay_trial.py "$baseline" \
  --database "$database" \
  --scan-source-topic /scan_slam \
  --overlay-root "$overlay_root" \
  --params-file "$baseline_params" \
  --rate 0.5 \
  --schedule-lead 8.0 \
  --source-git-head "$candidate"
baseline_rc=$?

python3 ros2_slam/run_replay_trial.py "$median" \
  --database "$database" \
  --scan-source-topic /scan_slam \
  --stationary-median-scans \
  --overlay-root "$overlay_root" \
  --params-file "$median_params" \
  --rate 0.5 \
  --schedule-lead 8.0 \
  --source-git-head "$candidate"
median_rc=$?
set -e

echo
echo "STOP-AND-SCAN REPLAY RESULTS"
printf 'dense_returncode=%s\n' "$baseline_rc"
printf 'stationary_median025_returncode=%s\n' "$median_rc"
ls -lh "/dev/shm/${baseline}.tar.gz" "/dev/shm/${median}.tar.gz"
sha256sum "/dev/shm/${baseline}.tar.gz" "/dev/shm/${median}.tar.gz"

test "$baseline_rc" -eq 0
test "$median_rc" -eq 0
echo "BOTH STOP-AND-SCAN REPLAYS: PASS"
