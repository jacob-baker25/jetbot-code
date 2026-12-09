import importlib.util
from pathlib import Path
import unittest


ROOT = Path(__file__).resolve().parents[1]
SPEC = importlib.util.spec_from_file_location(
    "navigation_environment",
    str(ROOT / "analysis" / "inspect_navigation_environment.py"))
INVENTORY = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(INVENTORY)


class Runner(object):
    def __init__(self, present=(), processes=""):
        self.present = set(present)
        self.processes = processes

    def __call__(self, command, timeout=15.0):
        if command[:3] == ["ros2", "pkg", "prefix"]:
            package = command[3]
            if package in self.present:
                return {"returncode": 0, "stdout": "/opt/ros/test/" + package,
                        "stderr": ""}
            return {"returncode": 1, "stdout": "", "stderr": "missing"}
        if command[:3] == ["ros2", "pkg", "executables"]:
            package = command[3]
            if package in self.present:
                expected = INVENTORY.EXPECTED_EXECUTABLES.get(
                    package, (package + "_node",))
                return {"returncode": 0,
                        "stdout": "\n".join(
                            package + " " + executable
                            for executable in expected),
                        "stderr": ""}
            return {"returncode": 1, "stdout": "", "stderr": "missing"}
        if command == ["ros2", "interface", "list"]:
            return {"returncode": 0, "stdout": "nav_msgs/msg/Path",
                    "stderr": ""}
        if command == ["ps", "-eo", "pid=,args="]:
            return {"returncode": 0, "stdout": self.processes, "stderr": ""}
        raise AssertionError("Unexpected command: " + repr(command))


class NavigationEnvironmentTest(unittest.TestCase):
    def test_complete_amcl_and_planner_package_sets_are_candidates(self):
        present = set(INVENTORY.PLAN_ONLY_PACKAGES)
        present.add("slam_toolbox")
        report = INVENTORY.build_report(
            runner=Runner(present),
            environment={"ROS_DISTRO": "eloquent", "ROS_VERSION": "2"})
        compatibility = report["compatibility"]
        self.assertTrue(
            compatibility["amcl_localization"]["ready_by_static_inventory"])
        self.assertTrue(
            compatibility["plan_only"]["ready_by_static_inventory"])
        self.assertEqual(
            compatibility["recommended_backend"], "AMCL_CANDIDATE")
        self.assertEqual(report["system"]["ros_distro"], "eloquent")
        self.assertFalse(report["hardware_opened"])

    def test_missing_amcl_remains_unresolved_without_pose_graph(self):
        present = set(INVENTORY.PLAN_ONLY_PACKAGES) - {"nav2_amcl"}
        present.add("slam_toolbox")
        report = INVENTORY.build_report(runner=Runner(present))
        self.assertEqual(
            report["compatibility"]["recommended_backend"], "UNRESOLVED")
        self.assertIn(
            "nav2_amcl",
            report["compatibility"]["amcl_localization"]["missing_packages"])

    def test_pose_graph_enables_slam_toolbox_fallback(self):
        report = INVENTORY.build_report(
            serialized_pose_graph=True,
            runner=Runner({"slam_toolbox"}))
        self.assertEqual(
            report["compatibility"]["recommended_backend"],
            "SLAM_TOOLBOX_LOCALIZATION_CANDIDATE")

    def test_missing_expected_executable_blocks_candidate(self):
        class MissingExecutableRunner(Runner):
            def __call__(self, command, timeout=15.0):
                if command == ["ros2", "pkg", "executables", "nav2_amcl"]:
                    return {"returncode": 0,
                            "stdout": "nav2_amcl wrong_name",
                            "stderr": ""}
                return super(MissingExecutableRunner, self).__call__(
                    command, timeout)

        report = INVENTORY.build_report(
            runner=MissingExecutableRunner(set(INVENTORY.PLAN_ONLY_PACKAGES)))
        amcl = report["compatibility"]["amcl_localization"]
        self.assertTrue(amcl["ready_by_package_presence"])
        self.assertFalse(amcl["ready_by_static_inventory"])
        self.assertEqual(amcl["missing_executables"], {"nav2_amcl": ["amcl"]})

    def test_motor_capable_process_is_reported_without_mutation(self):
        report = INVENTORY.build_report(
            runner=Runner((), "42 python3 keyboard_teleop.py\n43 sshd"))
        self.assertEqual(
            report["processes"]["motor_capable_matches"],
            ["42 python3 keyboard_teleop.py"])


if __name__ == "__main__":
    unittest.main()
