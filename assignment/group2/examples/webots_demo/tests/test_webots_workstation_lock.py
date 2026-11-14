"""Single-owner workstation guard for the shared Webots scenario runner."""
from __future__ import annotations

import json
import os
import subprocess
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
TOOLS = REPO / "examples" / "webots_demo" / "tools"
sys.path.insert(0, str(TOOLS))

import run_issue22_scenario as harness
import webots_workstation_lock as wl

MATRIX_PATH = REPO / "examples" / "webots_demo" / "scenarios" / "issue22_city_matrix.json"
SCRATCH = REPO / ".pytest-scratch-workstation-lock"


@pytest.fixture
def tmp_path(request):
    """Default-ACL scratch dir.

    pytest's tmp_path uses mode 0o700, which Python 3.12 on Windows maps to a
    restrictive ACL that sandboxed runners cannot list or clean up.
    """
    import shutil
    import uuid

    path = SCRATCH / f"{request.node.name[:40]}-{uuid.uuid4().hex[:8]}"
    path.mkdir(parents=True)
    yield path
    shutil.rmtree(path, ignore_errors=True)


def _lock(tmp_path, run_id="run-a", lister=list):
    return wl.WorkstationLock(issue=21, run_id=run_id, path=tmp_path / "ws.lock",
                              process_lister=lister)


def test_second_owner_fails_fast_and_live_lock_is_never_removed_by_age(tmp_path):
    first = _lock(tmp_path)
    owner = first.acquire()
    assert owner["pid"] == os.getpid() and owner["run_id"] == "run-a"
    os.utime(first.path, (1, 1))  # ancient mtime must not make it stale
    with pytest.raises(wl.WorkstationBusy) as busy:
        _lock(tmp_path, "run-b").acquire()
    assert busy.value.reason == "lock_held_by_live_owner"
    assert busy.value.as_record()["status"] == "WORKSTATION_BUSY"
    assert busy.value.detail["owner"]["run_id"] == "run-a"
    assert first.path.is_file()
    assert first.release() == "released"
    assert not first.path.exists()


def test_exited_owner_and_reused_pid_are_recovered_but_unreadable_lock_is_not(tmp_path):
    path = tmp_path / "ws.lock"
    child = subprocess.run([sys.executable, "-c", "import os; print(os.getpid())"],
                           capture_output=True, text=True, check=True)
    dead_pid = int(child.stdout)
    path.write_text(json.dumps({"run_id": "dead", "pid": dead_pid,
                                "process_start_token": "1"}), encoding="utf-8")
    recovered = _lock(tmp_path, "run-c")
    recovered.acquire()
    assert recovered.events[0]["event"] == "recovered_stale_lock"
    assert Path(recovered.events[0]["archived_as"]).is_file()
    recovered.release()

    # Same PID as a live process but a different start time: PID reuse.
    path.write_text(json.dumps({"run_id": "old", "pid": os.getpid(),
                                "process_start_token": "0"}), encoding="utf-8")
    reused = _lock(tmp_path, "run-d")
    reused.acquire()
    reused.release()

    path.write_text("{not json", encoding="utf-8")
    with pytest.raises(wl.WorkstationBusy) as busy:
        _lock(tmp_path, "run-e").acquire()
    assert busy.value.reason == "lock_owner_unverifiable"
    assert path.read_text(encoding="utf-8") == "{not json"


def test_foreign_webots_session_is_preserved_and_blocks_launch(tmp_path):
    foreign = [{"image": "webots-bin.exe", "pid": 4242}]
    guard = _lock(tmp_path, lister=lambda: foreign)
    with pytest.raises(wl.WorkstationBusy) as busy:
        guard.acquire()
    assert busy.value.reason == "foreign_webots_session_running"
    assert busy.value.detail["action"] == "preserved_not_terminated"
    assert not guard.path.exists()  # our own lock is not leaked
    failing = _lock(tmp_path, lister=lambda: (_ for _ in ()).throw(PermissionError("denied")))
    with pytest.raises(wl.WorkstationBusy):
        failing.acquire()  # probe failure is busy, not "nothing running"


def test_release_never_deletes_a_lock_that_is_not_ours(tmp_path):
    guard = _lock(tmp_path)
    guard.acquire()
    guard.owner = dict(guard.owner, run_id="someone-else")
    assert guard.release() == "not_owner_left_untouched"
    assert guard.path.is_file()


def _config():
    matrix, raw = harness._load_case(MATRIX_PATH, "open_lane_F_left")
    return {**raw, "scene": matrix["scene"]}


def _patch_runner(monkeypatch, tmp_path, popen):
    controllers = tmp_path / "controllers"
    for name in ("group2_demo", "lane_change_truth", "city_traffic_lights"):
        (controllers / name).mkdir(parents=True)
    (controllers / "group2_demo" / "runtime.ini").write_bytes(b"[python]\nCOMMAND = original\n")
    monkeypatch.setattr(harness, "CONTROLLER_PATH", controllers)
    monkeypatch.setattr(harness, "_preflight", lambda *_a, **_k: {
        "check_result": "CHECKED", "runtime_result": "NOT_RUN", "errors": []})
    monkeypatch.setattr(harness.subprocess, "Popen", popen)
    monkeypatch.setattr(harness.subprocess, "run", lambda *_a, **_k: type(
        "R", (), {"returncode": 0, "stdout": "", "stderr": ""})())
    monkeypatch.setattr(wl, "list_webots_processes", list)
    return controllers


def test_competing_runner_does_not_write_runtime_ini_or_launch(tmp_path, monkeypatch):
    launches = []
    controllers = _patch_runner(monkeypatch, tmp_path, lambda *a, **k: launches.append(a))
    holder = _lock(tmp_path, "holder")
    holder.acquire()
    ini = controllers / "group2_demo" / "runtime.ini"
    before = ini.read_bytes()
    code = harness.run_case(_config(), tmp_path / "out", check_only=False,
                            owner_issue=21, lock_path=holder.path)
    assert code == wl.BUSY_EXIT_CODE
    assert launches == []
    assert ini.read_bytes() == before
    assert not (controllers / "lane_change_truth" / "runtime.ini").exists()
    busy = json.loads((tmp_path / "out" / "workstation_busy.json").read_text(encoding="utf-8"))
    assert busy["status"] == "WORKSTATION_BUSY" and busy["runtime_ini_modified"] is False
    assert busy["owner"]["run_id"] == "holder"
    holder.release()


def test_launch_exception_restores_runtime_ini_and_releases_lock(tmp_path, monkeypatch):
    def boom(*_a, **_k):
        raise KeyboardInterrupt

    controllers = _patch_runner(monkeypatch, tmp_path, boom)
    ini = controllers / "group2_demo" / "runtime.ini"
    before = ini.read_bytes()
    lock_path = tmp_path / "ws.lock"
    with pytest.raises(KeyboardInterrupt):
        harness.run_case(_config(), tmp_path / "out", check_only=False, lock_path=lock_path)
    assert ini.read_bytes() == before
    assert not (controllers / "lane_change_truth" / "runtime.ini").exists()
    assert not lock_path.exists()


def test_timeout_terminates_only_owned_tree_then_restores_and_releases(tmp_path, monkeypatch):
    killed = []

    class Proc:
        pid = 31337
        returncode = None

        def wait(self, timeout=None):
            if self.returncode is None and not killed:
                raise subprocess.TimeoutExpired("webots", timeout)
            return self.returncode

        def poll(self):
            return self.returncode

    controllers = _patch_runner(monkeypatch, tmp_path, lambda *_a, **_k: Proc())

    def terminate(process):
        killed.append(process.pid)
        process.returncode = 1

    monkeypatch.setattr(harness, "_terminate_owned_tree", terminate)
    lock_path = tmp_path / "ws.lock"
    config = _config()
    config["limits"]["wall_time_s"] = 0.01
    harness.run_case(config, tmp_path / "out", check_only=False, lock_path=lock_path,
                     owner_issue=21)
    process = json.loads((tmp_path / "out" / "process.json").read_text(encoding="utf-8"))
    assert killed == [31337]
    assert process["timed_out"] is True
    assert process["workstation_lock"]["release"] == "released"
    assert process["workstation_lock"]["owner"]["issue"] == 21
    assert (controllers / "group2_demo" / "runtime.ini").read_bytes() == b"[python]\nCOMMAND = original\n"
    assert not lock_path.exists()


def _posix_probe_lock(tmp_path):
    """A lock whose foreign-process probe is the real POSIX ``ps`` path."""
    return wl.WorkstationLock(issue=21, run_id="run-a", path=tmp_path / "ws.lock",
                              process_lister=wl._list_posix_webots_processes)


def _simulate_posix_without_psutil(monkeypatch, run):
    """Make ``import psutil`` fail and route the probe to the mocked ``ps``."""
    monkeypatch.setitem(sys.modules, "psutil", None)
    monkeypatch.setattr(wl.subprocess, "run", run)


def test_posix_probe_failure_blocks_acquisition(tmp_path, monkeypatch):
    """A failing ps probe is busy, never "no Webots running"."""
    def unavailable(*_args, **_kwargs):
        raise FileNotFoundError("ps")

    _simulate_posix_without_psutil(monkeypatch, unavailable)
    guard = _posix_probe_lock(tmp_path)
    with pytest.raises(wl.WorkstationBusy) as busy:
        guard.acquire()
    assert busy.value.reason == "foreign_webots_session_running"
    assert "probe_error" in busy.value.detail["webots_processes"][0]
    assert not guard.path.exists()  # our own lock is not leaked


def test_posix_probe_failure_exit_status_blocks_acquisition(tmp_path, monkeypatch):
    """ps exiting non-zero is an unproven workstation, not an empty one."""
    def failing(argv, **_kwargs):
        return subprocess.CompletedProcess(argv, 1, "", "ps: not permitted")

    _simulate_posix_without_psutil(monkeypatch, failing)
    guard = _posix_probe_lock(tmp_path)
    with pytest.raises(wl.WorkstationBusy) as busy:
        guard.acquire()
    assert "not permitted" in busy.value.detail["webots_processes"][0]["probe_error"]


def test_posix_probe_rejects_a_running_webots_session(tmp_path, monkeypatch):
    """A Webots process found through ps blocks a managed launch."""
    seen = {}

    def running(argv, **_kwargs):
        seen["argv"] = argv
        return subprocess.CompletedProcess(
            argv, 0, "4242 /opt/webots/webots-bin\n17 bash\n", "")

    _simulate_posix_without_psutil(monkeypatch, running)
    guard = _posix_probe_lock(tmp_path)
    with pytest.raises(wl.WorkstationBusy) as busy:
        guard.acquire()
    assert seen["argv"] == ["ps", "-A", "-o", "pid=,comm="]
    assert busy.value.detail["webots_processes"] == [{"image": "webots-bin", "pid": 4242}]
    assert not guard.path.exists()


def test_posix_probe_without_webots_allows_acquisition(tmp_path, monkeypatch):
    """A successful probe that finds nothing must not block the launch."""
    def empty(argv, **_kwargs):
        return subprocess.CompletedProcess(argv, 0, "17 bash\n18 python3\n", "")

    _simulate_posix_without_psutil(monkeypatch, empty)
    guard = _posix_probe_lock(tmp_path)
    owner = guard.acquire()
    assert owner["preexisting_webots_processes"] == []
    assert guard.release() == "released"
