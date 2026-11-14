"""Record pytest exit status for the round-1b evidence directory."""
from pathlib import Path

OUT = Path(__file__).resolve().parent / "full_pytest_exit.txt"


def pytest_sessionfinish(session, exitstatus):
    command = ("python .pytest-workaround/run_pytest.py -q -p no:cacheprovider "
               "-p exitcode_plugin")
    OUT.write_text(f"command: {command}\npytest_session_exitstatus={exitstatus}\n",
                   encoding="utf-8")
