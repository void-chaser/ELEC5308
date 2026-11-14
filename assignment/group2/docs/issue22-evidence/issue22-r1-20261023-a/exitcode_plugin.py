"""Test-session hook that records pytest's own exit status before the process ends."""
from pathlib import Path

OUT = Path(__file__).resolve().parent / "pytest_exit.txt"


def pytest_sessionfinish(session, exitstatus):
    OUT.write_text(
        "command: python .pytest-workaround/run_pytest.py -q -p no:cacheprovider "
        "-p exitcode_plugin\n"
        f"pytest_session_exitstatus={exitstatus}\n",
        encoding="utf-8",
    )
