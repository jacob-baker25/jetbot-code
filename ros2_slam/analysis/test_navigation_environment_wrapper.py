from pathlib import Path
import unittest


ROOT = Path(__file__).resolve().parents[1]


class NavigationEnvironmentWrapperTest(unittest.TestCase):
    def test_wrapper_is_read_only_and_sources_eloquent(self):
        value = (ROOT / "run_navigation_environment_inventory.sh").read_text(
            encoding="utf-8")
        self.assertIn("source /opt/ros/eloquent/setup.bash", value)
        self.assertIn("inspect_navigation_environment.py", value)
        self.assertIn("test ! -e \"$output\"", value)
        for forbidden in (
                "rplidar_python_bridge.py", "keyboard_teleop.py",
                "jetbot.Robot", "ros2 run", "/dev/tty"):
            self.assertNotIn(forbidden, value)


if __name__ == "__main__":
    unittest.main()
