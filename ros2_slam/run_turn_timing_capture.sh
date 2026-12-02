#!/usr/bin/env bash
set -eo pipefail

if [ "$#" -lt 1 ] || [ "$#" -gt 2 ] ||
   ! [[ "$1" =~ ^[A-Za-z0-9][A-Za-z0-9_-]{0,70}$ ]]; then
  echo "usage: $0 SHORT_TRIAL_NAME [left|right]" >&2
  exit 2
fi

trial=$1
direction=${2:-left}
case "$direction" in
  left) turn_key=A ;;
  right) turn_key=D ;;
  *)
    echo "STOP: direction must be left or right" >&2
    exit 2
    ;;
esac
script_root=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
local_nodes="$script_root/local_nodes"
output="/dev/shm/$trial"
archive="/dev/shm/${trial}.tar.gz"
capture="$output/lidar_input.jsonl"
imu_capture="$output/imu_observer.jsonl"
teleop_capture="$output/teleop_events.jsonl"
ready_file="$output/observer.ready.json"

test -f "$local_nodes/rplidar_python_bridge.py"
test -f "$local_nodes/phidget_imu_publisher.py"
test -f "$local_nodes/observe_imu_timing.py"
test -f "$local_nodes/keyboard_teleop.py"
test -f "$script_root/analysis/audit_lidar_boundaries.py"
test ! -e "$output"
test ! -e "$archive"
test "$(df -Pk /dev/shm | awk 'NR == 2 {print $4}')" -ge 262144

if pgrep -af \
  '[r]plidar_python_bridge.py|[p]hidget_imu_publisher.py|[o]bserve_imu_timing.py|[k]eyboard_teleop'; then
  echo "STOP: a capture process is already running" >&2
  exit 1
fi

source /opt/ros/eloquent/setup.bash
source "$HOME/autochair_ros2_ws/install/setup.bash"

mkdir -p "$output"
lidar_pid=
imu_pid=
observer_pid=

stop_one()
{
  local pid=$1
  if [ -n "$pid" ] && kill -0 "$pid" 2>/dev/null; then
    kill -TERM "$pid" 2>/dev/null || true
  fi
}

wait_one()
{
  local pid=$1
  if [ -n "$pid" ]; then
    wait "$pid" 2>/dev/null || true
  fi
}

alive()
{
  local pid=$1
  [ -n "$pid" ] && kill -0 "$pid" 2>/dev/null
}

require_alive()
{
  local name=$1
  local pid=$2
  if ! alive "$pid"; then
    echo "STOP: $name exited during the capture; inspect $output/$name.log" >&2
    return 1
  fi
}

cleanup()
{
  set +e
  stop_one "$observer_pid"
  stop_one "$imu_pid"
  stop_one "$lidar_pid"
  for unused_attempt in $(seq 1 100); do
    if ! alive "$observer_pid" && ! alive "$imu_pid" && ! alive "$lidar_pid"; then
      break
    fi
    sleep 0.1
  done
  for pid in "$observer_pid" "$imu_pid" "$lidar_pid"; do
    if alive "$pid"; then
      echo "WARNING: forcing capture process $pid to stop" >&2
      kill -KILL "$pid" 2>/dev/null || true
    fi
  done
  wait_one "$observer_pid"
  wait_one "$imu_pid"
  wait_one "$lidar_pid"
}
trap cleanup EXIT INT TERM

env \
  JETBOT_LIDAR_READER=batched \
  JETBOT_LIDAR_RESAMPLING=cartesian \
  JETBOT_LIDAR_STAMP_MODEL=publish \
  JETBOT_LIDAR_INPUT_SCANS=600 \
  JETBOT_LIDAR_INPUT_PATH="$capture" \
  python3 "$local_nodes/rplidar_python_bridge.py" \
  >"$output/lidar.log" 2>&1 &
lidar_pid=$!

python3 "$local_nodes/phidget_imu_publisher.py" \
  >"$output/imu.log" 2>&1 &
imu_pid=$!

python3 "$local_nodes/observe_imu_timing.py" \
  "$imu_capture" \
  --seconds 120 \
  --quiet-memory \
  --include-scan \
  --ready-file "$ready_file" \
  >"$output/observer.log" 2>&1 &
observer_pid=$!

ready=0
for unused_attempt in $(seq 1 40); do
  if ! kill -0 "$lidar_pid" 2>/dev/null ||
     ! kill -0 "$imu_pid" 2>/dev/null ||
     ! kill -0 "$observer_pid" 2>/dev/null; then
    break
  fi
  # The observer creates this file only after receiving both a real IMU
  # message and a real /scan message.  Do not gate on redirected log text:
  # Python logging may remain buffered until the bridge shuts down.
  if [ -s "$ready_file" ]; then
    ready=1
    break
  fi
  sleep 1
done

if [ "$ready" -ne 1 ]; then
  echo "STOP: capture processes did not become ready" >&2
  tail -n 40 "$output/lidar.log" >&2 || true
  tail -n 40 "$output/imu.log" >&2 || true
  tail -n 40 "$output/observer.log" >&2 || true
  exit 1
fi

echo
echo "CAPTURE READY"
echo "1. Keep the robot still for 5 seconds."
echo "2. Tap $turn_key repeatedly for a slow $direction turn; do not depend on holding it."
echo "3. Press SPACE when the chassis is aligned to the perpendicular reference."
echo "4. Keep the robot still for 5 seconds, then press Q."
echo

JETBOT_TELEOP_EVENT_PATH="$teleop_capture" \
PYTHONPATH="$local_nodes${PYTHONPATH:+:$PYTHONPATH}" \
python3 -c \
  'import keyboard_teleop; keyboard_teleop.TURN_SPEED = 0.08; keyboard_teleop.main()'

require_alive lidar "$lidar_pid"
require_alive imu "$imu_pid"
require_alive observer "$observer_pid"
sleep 2
require_alive lidar "$lidar_pid"
require_alive imu "$imu_pid"
require_alive observer "$observer_pid"
cleanup
trap - EXIT INT TERM

test -s "$capture"
test -s "$imu_capture"
test -s "$teleop_capture"
test -s "$ready_file"

python3 "$script_root/analysis/audit_lidar_boundaries.py" \
  "$capture" \
  --output "$output/boundary_audit.json"

tar -C /dev/shm -czf "$archive" "$trial"

echo
echo "TURN TIMING CAPTURE COMPLETE"
ls -lh "$capture" "$imu_capture" "$teleop_capture" \
  "$ready_file" "$output/boundary_audit.json" "$archive"
sha256sum "$archive"
