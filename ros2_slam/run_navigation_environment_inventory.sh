#!/usr/bin/env bash
set -euo pipefail

if [ "$#" -ne 1 ]; then
  echo "Usage: $0 OUTPUT.json" >&2
  exit 2
fi

output=$1
script_root=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)

test ! -e "$output"
test -f /opt/ros/eloquent/setup.bash

# shellcheck disable=SC1091
source /opt/ros/eloquent/setup.bash

workspace_setup="$HOME/autochair_ros2_ws/install/setup.bash"
if [ -f "$workspace_setup" ]; then
  # shellcheck disable=SC1090
  source "$workspace_setup"
fi

command -v ros2 >/dev/null
command -v python3 >/dev/null

echo "READ-ONLY NAVIGATION INVENTORY"
echo "No sensor port opened, no ROS node started, no motor API imported."

python3 "$script_root/analysis/inspect_navigation_environment.py" \
  --output "$output"

ls -lh "$output"
sha256sum "$output"

echo "NAVIGATION ENVIRONMENT INVENTORY: PASS"
