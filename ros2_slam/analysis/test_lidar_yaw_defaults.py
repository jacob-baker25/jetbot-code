import pathlib
import unittest


ROOT = pathlib.Path(__file__).resolve().parents[1]


class LidarYawDefaultsTest(unittest.TestCase):

    def read(self, relative):
        return (ROOT / relative).read_text(encoding="utf-8")

    def test_live_and_replay_runners_default_to_zero(self):
        hallway = self.read("run_hallway_trial.py")
        replay = self.read("run_replay_trial.py")
        self.assertIn("--laser-yaw', type=float, default=0.0", hallway)
        self.assertIn('"--laser-yaw", type=float, default=0.0', replay)

    def test_mapping_and_deskew_defaults_are_consistent(self):
        mapping = self.read("local_nodes/mapping_session.py")
        relay = self.read("local_nodes/scan_deskew_relay.py")
        relay_core = self.read("local_nodes/scan_deskew_relay_core.py")
        replay = self.read("local_nodes/replay_player.py")
        self.assertIn("LASER_YAW = 0.0", mapping)
        self.assertIn('"--laser-yaw", type=float, default=0.0', relay)
        self.assertIn("laser_yaw=0.0", relay_core)
        self.assertIn('"--laser-yaw", type=float, default=0.0', replay)


if __name__ == "__main__":
    unittest.main()
