"""Create an opt-in 25 ms Webots city world without changing the reviewed demo.

The original city runs physics and steering at 100 Hz (basicTimeStep 10).
A 25 ms world runs at 40 Hz, retaining the 50 ms camera and LiDAR periods
(20 Hz) because both remain integer multiples of the physics step.

This is a PERFORMANCE EXPERIMENT, not a proven safe real-time configuration.
Validate lane control, braking, crosswalk stops and lane changes in Webots.
"""

from __future__ import annotations

import argparse
import re
from pathlib import Path

WORLD_DIR = Path(__file__).resolve().parents[1] / "worlds"
# Derived from the preserved authored grid world; the promoted demo world is a
# presentation artifact and is not a fast-mode source.
DEFAULT_SOURCE = WORLD_DIR / "group2_city_demo_baseline.wbt"
DEFAULT_OUTPUT = WORLD_DIR / "group2_city_fast_25ms.wbt"
ORIGINAL_BASIC_STEP_MS = 10
FAST_BASIC_STEP_MS = 25
SENSOR_SAMPLE_MS = 50


def make_fast_city_world(
    source: Path = DEFAULT_SOURCE,
    output: Path = DEFAULT_OUTPUT,
    *,
    overwrite: bool = False,
) -> Path:
    """Clone the entire scene changing only WorldInfo.basicTimeStep 10 -> 25."""
    source = Path(source)
    output = Path(output)
    if source.resolve() == output.resolve():
        raise ValueError("fast world output must not overwrite the original world")
    if SENSOR_SAMPLE_MS % FAST_BASIC_STEP_MS:
        raise ValueError("camera and lidar sampling must be multiples of basicTimeStep")
    # The file is read/written as bytes to preserve the multi-megabyte world
    # and its line endings, geometry, robots, routes and controller arguments.
    original = source.read_bytes()
    # Git checks out .wbt files with CRLF on some Windows workstations.
    # Accept LF or CRLF without changing the source file's line endings.
    pattern = rb"(?m)^([ \t]*basicTimeStep[ \t]+)10(?=[ \t]*(?:\#[^\r\n]*)?\r?$)"
    modified, count = re.subn(pattern, rb"\g<1>25", original)
    if count != 1:
        raise ValueError(
            f"expected exactly one WorldInfo basicTimeStep "
            f"{ORIGINAL_BASIC_STEP_MS} in {source}, found {count}"
        )
    if output.exists() and not overwrite:
        raise FileExistsError(f"{output} already exists; pass --force to regenerate")
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_bytes(modified)
    return output


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path, default=DEFAULT_SOURCE)
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT)
    parser.add_argument("--force", action="store_true", help="replace generated world")
    args = parser.parse_args()
    path = make_fast_city_world(args.source, args.output, overwrite=args.force)
    print(f"Generated: {path}")
    print("WorldInfo.basicTimeStep = 25 ms (40 Hz control)")
    print("Camera and LiDAR periods remain 50 ms (20 Hz).")
    print("This is a trial world. Check traffic lights, stopping and lane changes.")


if __name__ == "__main__":
    main()
