#!/usr/bin/env python3
"""Small process-level signal policy shared by hardware capture nodes."""

import signal


def _raise_keyboard_interrupt(signum, frame):
    del signum, frame
    raise KeyboardInterrupt


def install_sigterm_as_keyboard_interrupt():
    """Make supervisor SIGTERM follow each node's existing clean Ctrl-C path."""
    signal.signal(signal.SIGTERM, _raise_keyboard_interrupt)

