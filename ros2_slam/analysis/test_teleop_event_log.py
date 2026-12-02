import importlib.util
import json
from pathlib import Path
import tempfile
import unittest


MODULE = (Path(__file__).resolve().parents[1] / "local_nodes" /
          "teleop_event_log.py")


def load_module():
    spec = importlib.util.spec_from_file_location("teleop_event_log", str(MODULE))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class TeleopEventLogTest(unittest.TestCase):

    def test_disabled_log_does_not_write(self):
        logger = load_module().TeleopEventLog()
        logger.record("key", key="a")
        logger.close()

    def test_records_ordered_valid_json_and_refuses_overwrite(self):
        module = load_module()
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "events.jsonl"
            logger = module.TeleopEventLog(path)
            logger.record("key", key="a")
            logger.record("stop", reason="watchdog")
            logger.close()
            rows = [json.loads(line) for line in path.read_text().splitlines()]
            self.assertEqual(
                [row["event"] for row in rows],
                ["start", "key", "stop", "finish"])
            self.assertEqual(rows[1]["key"], "a")
            self.assertEqual(rows[2]["reason"], "watchdog")
            self.assertTrue(all("unix_s" in row for row in rows))
            with self.assertRaises(FileExistsError):
                module.TeleopEventLog(path)


if __name__ == "__main__":
    unittest.main()
