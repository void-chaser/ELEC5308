"""Minimal CARLA demonstration entry point for the Group 2 adapter."""

import importlib.util
import sys


def main() -> None:
    """Check CARLA availability before starting the simulator demo."""
    if importlib.util.find_spec("carla") is None:
        print(
            "CARLA Python package is not installed in this environment.\n"
            "Use a CARLA-supported Python environment and install CARLA "
            "before running this demo.\n"
            "The CarlaAdapter itself can still be unit-tested without CARLA."
        )
        return

    print("CARLA Python package detected.")
    print(
        "Real CARLA simulator execution is not configured on this machine yet."
    )


if __name__ == "__main__":
    sys.exit(main())