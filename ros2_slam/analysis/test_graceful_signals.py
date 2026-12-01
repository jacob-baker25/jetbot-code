#!/usr/bin/env python3

import importlib.util
from pathlib import Path
import signal
import unittest
from unittest import mock


ROOT = Path(__file__).resolve().parents[1]


def load_module():
    path = ROOT / "local_nodes" / "graceful_signals.py"
    spec = importlib.util.spec_from_file_location("graceful_signals_test", str(path))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class GracefulSignalsTest(unittest.TestCase):
    def test_sigterm_uses_existing_keyboard_interrupt_cleanup_path(self):
        module = load_module()
        with mock.patch.object(module.signal, "signal") as install:
            module.install_sigterm_as_keyboard_interrupt()
        install.assert_called_once_with(signal.SIGTERM,
                                        module._raise_keyboard_interrupt)
        with self.assertRaises(KeyboardInterrupt):
            module._raise_keyboard_interrupt(signal.SIGTERM, None)


if __name__ == "__main__":
    unittest.main()
