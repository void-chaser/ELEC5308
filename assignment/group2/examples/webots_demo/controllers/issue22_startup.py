"""Small standard-library-only startup handshake for Issue #22 Webots runs."""
from __future__ import annotations

import json
import os
import sys
import time
from datetime import UTC, datetime
from pathlib import Path


def record_controller_stage(controller_name: str, stage: str, **fields) -> None:
    log_root = os.environ.get("ISSUE22_STARTUP_LOG_DIR")
    if not log_root:
        return
    try:
        root = Path(log_root)
        root.mkdir(parents=True, exist_ok=True)
        path = root / f"{controller_name}_startup.jsonl"
        record = {
            "controller": controller_name,
            "stage": stage,
            "pid": os.getpid(),
            "parent_pid": os.getppid(),
            "executable": sys.executable,
            "version": sys.version,
            "wall_time_utc": datetime.now(UTC).isoformat(),
            "monotonic_time_s": time.monotonic(),
            **fields,
        }
        with path.open("a", encoding="utf-8", newline="\n") as stream:
            stream.write(json.dumps(record, separators=(",", ":"), default=str) + "\n")
            stream.flush()
    except OSError:
        # Startup logging is diagnostic and must not prevent simulation control.
        pass

