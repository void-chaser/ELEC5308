"""One-shot managed Webots probe run for issue #29 phase A1/A2.

Guarantees:
* holds the shared workstation lock, so only one managed Webots instance runs;
* never modifies the committed world or any committed runtime.ini (the probe
  world and controller are temporary files created and removed by this script);
* records wall clock time, exit code, hashes and the leftover-process check.

Outputs (under the evidence directory):
  probe/probe_record.json   measured extrinsics + ground truth geometry
  probe/camera_frame.png    rendered frame at the recorded stop pose
  probe/run.json            orchestrator record (hashes, timings, exit code)
"""
from __future__ import annotations

import hashlib
import json
import os
import shutil
import subprocess
import sys
import time
from pathlib import Path

def _repo_root(start: Path) -> Path:
    for candidate in (start, *start.parents):
        if (candidate / "pyproject.toml").is_file():
            return candidate
    raise SystemExit("repository root not found from %s" % start)


REPO = _repo_root(Path(__file__).resolve())
TOOLS = REPO / "examples" / "webots_demo" / "tools"
sys.path.insert(0, str(TOOLS))
import webots_workstation_lock  # noqa: E402

PYTHON = Path(r"C:\Users\ziyan\miniconda3\envs\elec5308\python.exe")
WEBOTS_HOME = Path(r"C:\Users\ziyan\AppData\Local\Programs\Webots")
WEBOTS_EXE = WEBOTS_HOME / "msys64" / "mingw64" / "bin" / "webots.exe"
PROJECT = REPO / "examples" / "webots_demo"
WORLD = PROJECT / "worlds" / "issue29_camera_probe.wbt"
CONTROLLER_DIR = PROJECT / "controllers" / "issue29_camera_probe"
PROBE_DIR = Path(__file__).resolve().parent
WALL_TIMEOUT_S = 150.0


def sha256(path: Path) -> str | None:
    if not path.is_file():
        return None
    return hashlib.sha256(path.read_bytes()).hexdigest()


def webots_processes() -> list[str]:
    result = subprocess.run(
        ["tasklist", "/FO", "CSV", "/NH"], capture_output=True, text=True, check=False
    )
    names = []
    for line in result.stdout.splitlines():
        if "webots" in line.lower():
            names.append(line.split(",")[0].strip('"'))
    return sorted(names)


def main() -> int:
    PROBE_DIR.mkdir(parents=True, exist_ok=True)
    record_path = PROBE_DIR / "probe_record.json"
    image_path = PROBE_DIR / "camera_frame.png"
    for stale in (record_path, image_path):
        stale.unlink(missing_ok=True)

    record = {
        "python": str(PYTHON),
        "webots_exe": str(WEBOTS_EXE),
        "world_source": str(PROJECT / "worlds" / "group2_city_demo.wbt"),
        "world_source_sha256": sha256(PROJECT / "worlds" / "group2_city_demo.wbt"),
        "started_utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
    }

    processes_before = webots_processes()
    record["webots_processes_before"] = processes_before
    if processes_before:
        record["result"] = "REFUSED_PREEXISTING_WEBOTS"
        (PROBE_DIR / "run.json").write_text(json.dumps(record, indent=2) + chr(10), encoding="utf-8")
        print(json.dumps(record, indent=2))
        return 75

    build = subprocess.run([str(PYTHON), str(PROBE_DIR / "make_probe_world.py")],
                           capture_output=True, text=True, check=False)
    record["make_world"] = {"exit": build.returncode, "stdout": build.stdout.strip(),
                            "stderr": build.stderr.strip()}
    if build.returncode != 0:
        record["result"] = "WORLD_BUILD_FAILED"
        (PROBE_DIR / "run.json").write_text(json.dumps(record, indent=2) + chr(10), encoding="utf-8")
        print(json.dumps(record, indent=2))
        return build.returncode
    record["world_probe_sha256"] = sha256(WORLD)

    exit_code = None
    timed_out = False
    env = dict(os.environ)
    env["WEBOTS_HOME"] = str(WEBOTS_HOME)
    env["PYTHONDONTWRITEBYTECODE"] = "1"
    env["ISSUE29_PROBE_OUT"] = str(record_path)
    env["ISSUE29_PROBE_IMAGE"] = str(image_path)
    env["ISSUE29_PROBE_STEPS"] = "25"
    env["ISSUE29_PROBE_LOG"] = str(PROBE_DIR / "probe.log")
    env["PATH"] = str(WEBOTS_HOME / "msys64" / "mingw64" / "bin") + os.pathsep + env["PATH"]

    lock = webots_workstation_lock.WorkstationLock(issue=29, run_id="issue29-camera-probe")
    try:
        lock.acquire()
    except webots_workstation_lock.WorkstationBusy as busy:
        record["result"] = "WORKSTATION_BUSY"
        record["lock"] = busy.as_record()
        (PROBE_DIR / "run.json").write_text(json.dumps(record, indent=2) + chr(10), encoding="utf-8")
        print(json.dumps(record, indent=2))
        return webots_workstation_lock.BUSY_EXIT_CODE

    CONTROLLER_DIR.mkdir(parents=True, exist_ok=True)
    try:
        shutil.copy2(PROBE_DIR / "issue29_camera_probe.py",
                     CONTROLLER_DIR / "issue29_camera_probe.py")
        (CONTROLLER_DIR / "runtime.ini").write_text(
            "[python]" + chr(10) + "COMMAND = " + PYTHON.as_posix() + chr(10), encoding="utf-8")
        command = [str(WEBOTS_EXE), "--mode=fast", "--batch", "--stdout", "--stderr",
                   "--heartbeat=1000", str(WORLD)]
        record["command"] = command
        record["cwd"] = str(PROJECT)
        started = time.time()
        stdout_path = PROBE_DIR / "webots_stdout.log"
        stderr_path = PROBE_DIR / "webots_stderr.log"
        with stdout_path.open("w", encoding="utf-8", errors="replace") as out, \
                stderr_path.open("w", encoding="utf-8", errors="replace") as err:
            process = subprocess.Popen(command, cwd=str(PROJECT), env=env, stdout=out, stderr=err,
                                       creationflags=getattr(subprocess, "CREATE_NEW_PROCESS_GROUP", 0))
            record["pid"] = process.pid
            try:
                exit_code = process.wait(timeout=WALL_TIMEOUT_S)
            except subprocess.TimeoutExpired:
                timed_out = True
                subprocess.run(["taskkill", "/PID", str(process.pid), "/T", "/F"],
                               capture_output=True, text=True, check=False)
                exit_code = process.wait(timeout=30)
        record["wall_time_s"] = round(time.time() - started, 2)
    finally:
        shutil.rmtree(CONTROLLER_DIR, ignore_errors=True)
        WORLD.unlink(missing_ok=True)
        release = lock.release()

    record["exit_code"] = exit_code
    record["timed_out"] = timed_out
    record["lock_release"] = release
    record["probe_record_sha256"] = sha256(record_path)
    record["image_sha256"] = sha256(image_path)
    record["webots_processes_after"] = webots_processes()
    record["temporary_world_removed"] = not WORLD.exists()
    record["temporary_controller_removed"] = not CONTROLLER_DIR.exists()
    record["result"] = "OK" if exit_code == 0 and record_path.is_file() else "FAILED"
    (PROBE_DIR / "run.json").write_text(json.dumps(record, indent=2) + chr(10), encoding="utf-8")
    print(json.dumps({k: record[k] for k in (
        "result", "exit_code", "timed_out", "wall_time_s", "probe_record_sha256",
        "image_sha256", "webots_processes_after", "temporary_world_removed",
        "temporary_controller_removed")}, indent=2))
    return 0 if record["result"] == "OK" else 1


if __name__ == "__main__":
    raise SystemExit(main())