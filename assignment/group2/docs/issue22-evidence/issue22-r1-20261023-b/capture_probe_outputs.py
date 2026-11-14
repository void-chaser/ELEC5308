"""Capture the one-shot phase-A probes into UTF-8 no-BOM text files."""
from __future__ import annotations

import contextlib
import io
import runpy
from pathlib import Path

HERE = Path(__file__).resolve().parent
AUDIT = HERE.parent / "issue22-r1-20261023-a"
SCRIPTS = (
    "compute_corridor_exit.py",
    "probe_latency.py",
    "probe_normal_fl.py",
    "probe_completion.py",
    "probe_deny_row.py",
    "probe_first_packet.py",
    "inspect_c2b.py",
    "inspect_c2b_trace.py",
    "inspect_stages.py",
    "inspect_runs_meta.py",
    "inspect_adjacent_run.py",
)


def main():
    for name in SCRIPTS:
        buffer = io.StringIO()
        with contextlib.redirect_stdout(buffer):
            runpy.run_path(str(AUDIT / name), run_name="__main__")
        output = AUDIT / (Path(name).stem + ".txt")
        with output.open("w", encoding="utf-8", newline="\n") as stream:
            stream.write(buffer.getvalue())
        print(output.name, len(buffer.getvalue()))


if __name__ == "__main__":
    main()
