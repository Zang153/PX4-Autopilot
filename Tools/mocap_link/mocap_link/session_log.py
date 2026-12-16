import dataclasses
import json
import math
import time
from datetime import datetime, timezone
from pathlib import Path


class SessionLog:
    def __init__(self, directory, wall_time_ns=None, monotonic_ns=None):
        self.directory = Path(directory).expanduser()
        self.directory.mkdir(parents=True, exist_ok=True)
        wall_time_ns = time.time_ns() if wall_time_ns is None else wall_time_ns
        monotonic_ns = time.monotonic_ns() if monotonic_ns is None else monotonic_ns
        stamp = datetime.fromtimestamp(wall_time_ns / 1e9, timezone.utc).strftime("%Y%m%d-%H%M%S")
        self.path = self.directory / f"mocap-link-{stamp}-{wall_time_ns % 1_000_000_000:09d}.jsonl"
        self._file = self.path.open("w", encoding="utf-8")
        self._closed = False
        self.write("session_start", wall_time_ns=wall_time_ns, monotonic_ns=monotonic_ns)

    def _safe(self, value):
        if dataclasses.is_dataclass(value):
            return self._safe(dataclasses.asdict(value))
        if isinstance(value, dict):
            return {str(key): self._safe(item) for key, item in value.items()}
        if isinstance(value, (list, tuple)):
            return [self._safe(item) for item in value]
        if isinstance(value, float) and not math.isfinite(value):
            return None
        if value is None or isinstance(value, (str, int, float, bool)):
            return value
        return str(value)

    def write(self, event, wall_time_ns=None, monotonic_ns=None, **fields):
        if self._closed:
            return
        record = {
            "event": event,
            "wall_time_ns": time.time_ns() if wall_time_ns is None else wall_time_ns,
            "monotonic_ns": time.monotonic_ns() if monotonic_ns is None else monotonic_ns,
            **fields,
        }
        self._file.write(json.dumps(self._safe(record), ensure_ascii=False, allow_nan=False) + "\n")
        self._file.flush()

    def close(self):
        if not self._closed:
            self._closed = True
            self._file.close()
