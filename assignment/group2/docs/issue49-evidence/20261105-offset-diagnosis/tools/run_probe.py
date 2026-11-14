"""Run one diagnostic Webots world and stop after its marker files appear."""
from __future__ import annotations

import argparse
import hashlib
import json
import os
import subprocess
import sys
import time
from datetime import UTC, datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parents[4]
DEFAULT_WEBOTS = Path("D:/Apps/Webots/msys64/mingw64/bin/webots.exe")


def sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def kill_tree(process):
    if process.poll() is None:
        subprocess.run(["taskkill", "/PID", str(process.pid), "/T", "/F"], check=False,
                       capture_output=True, text=True)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--world", required=True, type=Path)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--markers", required=True,
                        help="comma-separated marker files relative to --out")
    parser.add_argument("--webots", default=str(DEFAULT_WEBOTS))
    parser.add_argument("--timeout-s", type=float, default=90.0)
    args = parser.parse_args(argv)
    out = args.out.resolve()
    if out.exists() and any(out.iterdir()):
        raise FileExistsError(f"{out} is not empty")
    out.mkdir(parents=True, exist_ok=True)
    markers = [out / name for name in args.markers.split(",")]
    world = args.world.resolve()
    env = os.environ.copy()
    env["PROBE_OUT"] = str(out)
    env["PYTHONPATH"] = os.pathsep.join([
        str(ROOT / "src"),
        str(ROOT / "examples/webots_demo/controllers"),
        env.get("PYTHONPATH", ""),
    ])
    record = {
        "schema": "probe_run_record/v1",
        "world": str(world.relative_to(ROOT)).replace("\\", "/"),
        "world_sha256": sha256(world),
        "webots": str(Path(args.webots)),
        "created_at_utc": datetime.now(UTC).isoformat(),
        "markers": [str(marker.relative_to(out)) for marker in markers],
    }
    (out / "run_record.json").write_text(json.dumps(record, indent=2) + "\n", encoding="utf-8")
    stdout = (out / "webots_stdout.txt").open("wb")
    stderr = (out / "webots_stderr.txt").open("wb")
    process = subprocess.Popen(
        [str(Path(args.webots)), "--batch", "--mode=fast", "--stdout", "--stderr", str(world)],
        cwd=ROOT, env=env, stdout=stdout, stderr=stderr)
    start = time.time()
    reason = "process exited"
    try:
        while True:
            if process.poll() is not None:
                reason = f"webots exited {process.returncode}"
                break
            if all(marker.is_file() for marker in markers):
                reason = "markers present"
                kill_tree(process)
                break
            if time.time() - start > args.timeout_s:
                reason = "timeout"
                kill_tree(process)
                break
            time.sleep(0.25)
    finally:
        try:
            process.wait(timeout=15)
        except subprocess.TimeoutExpired:
            kill_tree(process)
            process.wait(timeout=15)
        stdout.close()
        stderr.close()
    result = {
        "schema": "probe_run_result/v1",
        "exit_code": process.returncode,
        "reason": reason,
        "wall_s": round(time.time() - start, 3),
        "markers_present": {marker.name: marker.is_file() for marker in markers},
        "stdout_bytes": (out / "webots_stdout.txt").stat().st_size,
        "stderr_bytes": (out / "webots_stderr.txt").stat().st_size,
    }
    (out / "run_result.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(result, indent=2))
    return 0 if all(marker.is_file() for marker in markers) else 1


if __name__ == "__main__":
    raise SystemExit(main())
