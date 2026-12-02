#!/usr/bin/env python3
"""Small, optional JSON-lines audit trail for manual motor commands."""

import json
import time
from pathlib import Path


class TeleopEventLog(object):

    def __init__(self, path=None):
        self.path = Path(path) if path else None
        self.stream = None
        if self.path is not None:
            self.stream = self.path.open("x")
            self.record("start", version=1)

    def record(self, event, **fields):
        if self.stream is None:
            return
        row = dict(event=str(event), monotonic_s=time.monotonic(),
                   unix_s=time.time())
        row.update(fields)
        self.stream.write(json.dumps(
            row, allow_nan=False, separators=(",", ":")) + "\n")
        self.stream.flush()

    def close(self):
        if self.stream is None:
            return
        self.record("finish")
        self.stream.close()
        self.stream = None
