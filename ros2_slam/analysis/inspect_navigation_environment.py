#!/usr/bin/env python3
"""Inventory navigation dependencies without opening hardware or starting ROS nodes."""
from __future__ import print_function

import argparse
import json
import os
from pathlib import Path
import platform
import shutil
import subprocess
import sys
import time


PACKAGES = (
    ("nav2_map_server", "saved occupancy-map server"),
    ("nav2_amcl", "particle-filter localization"),
    ("nav2_lifecycle_manager", "managed Nav2 startup"),
    ("nav2_planner", "global planner server"),
    ("nav2_costmap_2d", "footprint and obstacle costmaps"),
    ("nav2_controller", "controller server; must remain disconnected initially"),
    ("nav2_bt_navigator", "behavior-tree navigation; not needed for plan-only gate"),
    ("nav2_util", "Nav2 utilities"),
    ("nav2_msgs", "Nav2 planner and lifecycle interfaces"),
    ("nav2_bringup", "reference Nav2 launch/configuration package"),
    ("slam_toolbox", "mapping and pose-graph localization fallback"),
    ("tf2_ros", "transform publication and inspection"),
    ("geometry_msgs", "pose and velocity interfaces"),
    ("nav_msgs", "map, odometry, and path interfaces"),
    ("sensor_msgs", "laser-scan interface"),
    ("lifecycle_msgs", "managed-node state interfaces"),
)

AMCL_LOCALIZATION_PACKAGES = (
    "nav2_map_server", "nav2_amcl", "nav2_lifecycle_manager",
    "tf2_ros", "geometry_msgs", "nav_msgs", "sensor_msgs",
    "lifecycle_msgs")
PLAN_ONLY_PACKAGES = AMCL_LOCALIZATION_PACKAGES + (
    "nav2_planner", "nav2_costmap_2d", "nav2_msgs")
EXPECTED_EXECUTABLES = {
    "nav2_map_server": ("map_server",),
    "nav2_amcl": ("amcl",),
    "nav2_lifecycle_manager": ("lifecycle_manager",),
    "nav2_planner": ("planner_server",),
}
MOTOR_PROCESS_MARKERS = (
    "keyboard_teleop.py",
    "run_hallway_trial.py",
    "cmd_vel_motor",
    "cmd_vel_bridge",
)


def run_command(command, timeout=15.0):
    try:
        completed = subprocess.run(
            command,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            universal_newlines=True,
            timeout=timeout,
            check=False)
    except (OSError, subprocess.TimeoutExpired) as error:
        return {
            "returncode": None,
            "stdout": "",
            "stderr": str(error),
        }
    return {
        "returncode": completed.returncode,
        "stdout": completed.stdout.strip(),
        "stderr": completed.stderr.strip(),
    }


def ros_package(package, runner=run_command):
    prefix_result = runner(["ros2", "pkg", "prefix", package])
    executable_result = runner(["ros2", "pkg", "executables", package])
    present = prefix_result["returncode"] == 0 and bool(
        prefix_result["stdout"])
    executables = []
    if executable_result["returncode"] == 0:
        for line in executable_result["stdout"].splitlines():
            fields = line.split()
            if len(fields) >= 2:
                executables.append(fields[-1])
    return {
        "present": present,
        "prefix": prefix_result["stdout"] if present else None,
        "executables": sorted(set(executables)),
        "prefix_error": prefix_result["stderr"] or None,
        "executables_error": executable_result["stderr"] or None,
    }


def process_inventory(runner=run_command):
    result = runner(["ps", "-eo", "pid=,args="])
    rows = []
    motor_capable = []
    if result["returncode"] == 0:
        for line in result["stdout"].splitlines():
            text = line.strip()
            if not text:
                continue
            rows.append(text)
            if any(marker in text for marker in MOTOR_PROCESS_MARKERS):
                motor_capable.append(text)
    return {
        "process_count": len(rows),
        "motor_capable_matches": motor_capable,
        "command_error": result["stderr"] or None,
    }


def package_gate(packages, required):
    missing = [name for name in required if not packages[name]["present"]]
    missing_executables = {}
    for name in required:
        expected = EXPECTED_EXECUTABLES.get(name, ())
        absent = [item for item in expected
                  if item not in packages[name]["executables"]]
        if absent:
            missing_executables[name] = absent
    return {
        "ready_by_static_inventory": not missing and not missing_executables,
        "ready_by_package_presence": not missing,
        "missing_packages": missing,
        "missing_executables": missing_executables,
        "runtime_status": "UNVERIFIED",
    }


def build_report(serialized_pose_graph=False, runner=run_command,
                 environment=None):
    if environment is None:
        environment = os.environ
    packages = {}
    roles = {}
    for name, role in PACKAGES:
        packages[name] = ros_package(name, runner=runner)
        roles[name] = role
    amcl = package_gate(packages, AMCL_LOCALIZATION_PACKAGES)
    plan_only = package_gate(packages, PLAN_ONLY_PACKAGES)
    slam_toolbox = {
        "package_present": packages["slam_toolbox"]["present"],
        "serialized_pose_graph_available": bool(serialized_pose_graph),
    }
    slam_toolbox["ready_by_prerequisite_presence"] = bool(
        slam_toolbox["package_present"] and serialized_pose_graph)
    if amcl["ready_by_static_inventory"]:
        backend = "AMCL_CANDIDATE"
        reason = "Required AMCL package set is present; runtime remains unverified."
    elif slam_toolbox["ready_by_prerequisite_presence"]:
        backend = "SLAM_TOOLBOX_LOCALIZATION_CANDIDATE"
        reason = "AMCL package set is incomplete and a pose graph is available."
    else:
        backend = "UNRESOLVED"
        reason = "No localization path has all required prerequisites."

    disk = {}
    for path in ("/", "/dev/shm"):
        try:
            total, used, free = shutil.disk_usage(path)
        except OSError as error:
            disk[path] = {"error": str(error)}
        else:
            disk[path] = {"total_bytes": total, "used_bytes": used,
                          "free_bytes": free}
    return {
        "version": 1,
        "read_only_inventory": True,
        "hardware_opened": False,
        "nodes_started": False,
        "time_unix": time.time(),
        "system": {
            "platform": platform.platform(),
            "python": platform.python_version(),
            "ros_distro": environment.get("ROS_DISTRO"),
            "ament_prefix_path": environment.get("AMENT_PREFIX_PATH"),
            "ros_version": environment.get("ROS_VERSION"),
        },
        "disk": disk,
        "package_roles": roles,
        "packages": packages,
        "interfaces": runner(["ros2", "interface", "list"]),
        "processes": process_inventory(runner=runner),
        "compatibility": {
            "amcl_localization": amcl,
            "plan_only": plan_only,
            "slam_toolbox_localization": slam_toolbox,
            "recommended_backend": backend,
            "recommendation_reason": reason,
            "warning": (
                "Package presence is not runtime qualification. Keep motors "
                "disabled until TF, lifecycle, map, and localization gates pass."
            ),
        },
    }


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument(
        "--serialized-pose-graph", action="store_true",
        help="Record that a compatible serialized pose graph is available")
    parsed = parser.parse_args(args)
    if parsed.output.exists():
        parser.error("Output already exists: " + str(parsed.output))
    if shutil.which("ros2") is None:
        parser.error("ros2 is not on PATH; source the intended ROS environment")
    report = build_report(parsed.serialized_pose_graph)
    parsed.output.parent.mkdir(parents=True, exist_ok=True)
    encoded = json.dumps(
        report, indent=2, sort_keys=True, allow_nan=False) + "\n"
    parsed.output.write_text(encoded, encoding="utf-8")
    summary = {
        "output": str(parsed.output),
        "ros_distro": report["system"]["ros_distro"],
        "recommended_backend": report["compatibility"]["recommended_backend"],
        "amcl_packages_ready": report["compatibility"]["amcl_localization"][
            "ready_by_static_inventory"],
        "plan_packages_ready": report["compatibility"]["plan_only"][
            "ready_by_static_inventory"],
        "motor_capable_process_matches": len(
            report["processes"]["motor_capable_matches"]),
    }
    print("NAVIGATION_ENVIRONMENT_INVENTORY " + json.dumps(
        summary, sort_keys=True))


if __name__ == "__main__":
    main()
