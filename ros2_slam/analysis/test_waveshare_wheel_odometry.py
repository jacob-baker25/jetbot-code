import ast
import importlib.util
from pathlib import Path
import sys
import unittest


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "local_nodes"))


def load(name, path):
    spec = importlib.util.spec_from_file_location(name, str(path))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


wheel = load(
    "waveshare_wheel_odometry",
    ROOT / "local_nodes" / "waveshare_wheel_odometry.py")
imu = load(
    "configurable_imu_yaw_odometry",
    ROOT / "local_nodes" / "imu_yaw_odometry.py")


class WheelOdometryArgumentsTest(unittest.TestCase):
    def test_requires_explicit_nonzero_scale(self):
        with self.assertRaises(SystemExit):
            wheel.parse_args([])
        with self.assertRaises(SystemExit):
            wheel.parse_args(["--velocity-scale", "0"])

    def test_wheel_transport_is_configurable_and_receive_only(self):
        parsed = wheel.parse_args([
            "--velocity-scale", "-0.0076", "--port", "/dev/test",
            "--maximum-gap", "0.08", "--stale-timeout", "0.2",
            "--publish-rate", "20"])
        self.assertEqual(parsed.port, "/dev/test")
        self.assertAlmostEqual(parsed.velocity_scale, -0.0076)
        self.assertAlmostEqual(parsed.publish_rate, 20.0)
        source = (ROOT / "local_nodes" /
                  "waveshare_wheel_odometry.py").read_text()
        self.assertIn("serial_port.read", source)
        self.assertNotIn("serial_port.write", source)

    def test_publish_gate_reduces_output_without_discarding_integration(self):
        gate = wheel.PeriodicPublishGate(20.0)
        integrator = wheel.WheelYawIntegrator(-0.01, maximum_gap_s=0.1)
        published = []
        for index in range(51):
            timestamp = index * 0.02
            pose = integrator.update(timestamp, -10, -10, 0.0)
            if gate.ready(timestamp):
                published.append(pose)
        self.assertGreaterEqual(len(published), 17)
        self.assertLessEqual(len(published), 21)
        self.assertAlmostEqual(integrator.x, 0.1, places=9)
        self.assertAlmostEqual(published[-1][0], 0.1, places=9)

    def test_fusion_topics_are_configurable_without_changing_defaults(self):
        defaults = imu.parse_args([])
        self.assertEqual(defaults.raw_odom_topic, "/odom_rf2o_raw")
        candidate = imu.parse_args([
            "--raw-odom-topic", "/odom_wheel_raw",
            "--node-name", "wheel_imu_odometry"])
        self.assertEqual(candidate.raw_odom_topic, "/odom_wheel_raw")
        self.assertEqual(candidate.output_odom_topic, "/odom_rf2o")

    def test_candidate_sources_remain_python36_compatible(self):
        for name in (
                "waveshare_wheel_odometry.py",
                "wheel_imu_odometry_core.py",
                "imu_yaw_odometry.py"):
            source = (ROOT / "local_nodes" / name).read_text(encoding="utf-8")
            if sys.version_info >= (3, 8):
                ast.parse(source, feature_version=(3, 6))
            else:
                # Python 3.6 validates its own grammar directly and does not
                # expose ast.parse(feature_version=...).
                ast.parse(source)


if __name__ == "__main__":
    unittest.main()
