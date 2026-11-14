"""Launch one road-only Webots verification run with a frozen, pre-run record.

The launcher writes run_record.json BEFORE Webots starts. The record ties the run to:

* the candidate commit, branch and a clean tracked tree;
* the SHA-256 of every controller, planner, pipeline, world and criteria file;
* the lane-model checkpoint hash;
* the actual interpreter from the controller runtime.ini, the Webots executable and version;
* the launch arguments, relevant environment, initial pose, simulation step and camera period.

It then starts Webots in fast batch mode and stops it after the declared hold is measured in
frames.jsonl. Nothing in the repository is edited while the run is in progress; the file hashes
are recomputed afterwards and recorded, and source_unchanged reports whether they still match.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
import re
import subprocess
import sys
import time
from datetime import UTC, datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
TOOLS = Path(__file__).resolve().parent
if str(TOOLS) not in sys.path:
    sys.path.insert(0, str(TOOLS))

from derive_road_only_world import EGO_HEADER, ROTATION_RE, TRANSLATION_RE

DEFAULT_WEBOTS = Path("D:/Apps/Webots/msys64/mingw64/bin/webots.exe")
HASHED_FILES = [
    "examples/webots_demo/controllers/group2_demo/group2_demo.py",
    "examples/webots_demo/controllers/group2_demo/road_only_config.py",
    "examples/webots_demo/controllers/group2_demo/road_only_faults.py",
    "examples/webots_demo/controllers/group2_demo/road_only_reference.py",
    "examples/webots_demo/controllers/group2_demo/road_only_calibration.py",
    "examples/webots_demo/controllers/group2_demo/demo_pipeline.py",
    "examples/webots_demo/controllers/group2_demo/camera_geometry.py",
    "examples/webots_demo/controllers/group2_demo/sensor_geometry.py",
    "src/group2_autonomy/planning/basic_planner.py",
    "src/group2_autonomy/control/basic_controller.py",
    "src/group2_autonomy/core/types.py",
    "src/group2_autonomy/perception/runtime.py",
]
CHECKPOINT = "checkpoints/road_perception/inference_fp32.pt"
KINDS = ("centred", "offset_left", "offset_right", "vision_loss")


def sha256_file(path: Path) -> str:
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def git(*arguments: str) -> str:
    return subprocess.run(["git", *arguments], cwd=ROOT, check=True,
                          capture_output=True, text=True).stdout.strip()


def file_record(relative: str) -> dict:
    path = ROOT / relative
    return {
        "path": relative.replace("\\", "/"),
        "sha256": sha256_file(path),
        "bytes": path.stat().st_size,
        "line_endings": "crlf" if b"\r\n" in path.read_bytes()[:4096] else "lf",
    }


def read_ego_pose(world_path: Path) -> dict:
    lines = world_path.read_text(encoding="utf-8").splitlines()
    starts = [index for index, line in enumerate(lines) if line.strip() == EGO_HEADER]
    if len(starts) != 1:
        raise ValueError(f"expected one ego block in {world_path}, found {len(starts)}")
    translation = rotation = None
    for index in range(starts[0] + 1, min(starts[0] + 40, len(lines))):
        if translation is None:
            match = TRANSLATION_RE.match(lines[index])
            if match:
                translation = [float(value) for value in match.group(2, 3, 4)]
                continue
        if rotation is None:
            match = ROTATION_RE.match(lines[index])
            if match:
                rotation = [float(value) for value in match.group(2, 3, 4, 5)]
    if translation is None or rotation is None:
        raise ValueError("ego translation or rotation not found")
    axis_x, axis_y, axis_z, angle = rotation
    if abs(axis_x) > 1e-9 or abs(axis_y) > 1e-9 or abs(abs(axis_z) - 1.0) > 1e-9:
        raise ValueError("ego rotation axis is not +/-Z; yaw is not a pure lane heading")
    yaw_deg = (angle if axis_z > 0.0 else -angle) * 180.0 / 3.141592653589793
    return {"translation": translation, "rotation_axis_angle": rotation, "yaw_deg": yaw_deg}


def read_world_step_ms(world_path: Path) -> float:
    match = re.search(r"^\s*basicTimeStep\s+([0-9.]+)", world_path.read_text(encoding="utf-8"),
                      re.MULTILINE)
    if not match:
        raise ValueError("basicTimeStep not found in the world")
    return float(match.group(1))


def read_camera_period_ms(controller_path: Path) -> int:
    match = re.search(r"^CAMERA_PERIOD_MS\s*=\s*(\d+)", controller_path.read_text(encoding="utf-8"),
                      re.MULTILINE)
    if not match:
        raise ValueError("CAMERA_PERIOD_MS not found in the controller")
    return int(match.group(1))


def controller_interpreter() -> str:
    runtime = ROOT / "examples/webots_demo/controllers/group2_demo/runtime.ini"
    match = re.search(r"^COMMAND\s*=\s*(.+)$", runtime.read_text(encoding="utf-8"), re.MULTILINE)
    if not match:
        raise ValueError("the controller runtime.ini has no COMMAND")
    return match.group(1).strip()


def webots_version(webots: Path) -> str:
    try:
        completed = subprocess.run([str(webots), "--version"], check=False, capture_output=True,
                                   text=True, timeout=60)
        text = (completed.stdout or completed.stderr).strip().splitlines()
        return text[0] if text else f"exit {completed.returncode}"
    except Exception as error:  # noqa: BLE001 - recorded, not fatal
        return f"unavailable: {error}"


def build_record(args) -> dict:
    criteria_path = Path(args.criteria).resolve()
    world_path = Path(args.world).resolve()
    criteria = json.loads(criteria_path.read_text(encoding="utf-8"))
    files = [file_record(relative) for relative in HASHED_FILES]
    world = file_record(os.path.relpath(world_path, ROOT))
    criteria_record = file_record(os.path.relpath(criteria_path, ROOT))
    pose = read_ego_pose(world_path)
    step_ms = read_world_step_ms(world_path)
    camera_ms = read_camera_period_ms(ROOT / HASHED_FILES[0])
    interpreter = controller_interpreter()
    if not Path(interpreter).is_file():
        raise FileNotFoundError(f"controller interpreter not found: {interpreter}")
    expected_lateral = {"centred": 0.0, "offset_left": 0.5, "offset_right": -0.5,
                        "vision_loss": 0.0}[args.kind]
    lane_centre = float(criteria.get("lane_centre_x_m", -1.75))
    world_lateral = lane_centre - float(pose["translation"][0])
    if abs(world_lateral - expected_lateral) > 1e-6:
        raise ValueError(
            f"world initial offset {world_lateral:+.6f} m does not match the declared "
            f"{args.kind} offset {expected_lateral:+.6f} m")
    if abs(abs(pose["yaw_deg"]) - 90.0) > 1e-6:
        raise ValueError(f"world ego yaw {pose['yaw_deg']} is not the test-lane heading")
    dirty = git("status", "--porcelain", "--untracked-files=no")
    record = {
        "schema": "road_only_run_record/v1",
        "run_id": args.run_id,
        "kind": args.kind,
        "candidate_commit": git("rev-parse", "HEAD"),
        "branch": git("rev-parse", "--abbrev-ref", "HEAD"),
        "source_clean": dirty == "",
        "dirty_paths": dirty.splitlines(),
        "created_at_utc": datetime.now(UTC).isoformat(),
        "files": files,
        "world": {**world, "ego_pose": pose, "expected_lateral_error_m": expected_lateral,
                  "location": "world"},
        "criteria": criteria_record,
        "model_checkpoint": file_record(CHECKPOINT),
        "interpreter": {
            "path": interpreter,
            "source": "examples/webots_demo/controllers/group2_demo/runtime.ini",
            "python_version": subprocess.run([interpreter, "--version"], check=False,
                                              capture_output=True, text=True).stdout.strip(),
        },
        "webots": {
            "path": str(Path(args.webots)),
            "version": webots_version(Path(args.webots)),
        },
        "runner_interpreter": {
            "path": sys.executable,
            "python_version": sys.version.split()[0],
        },
        "launch": {
            "argv": [str(Path(args.webots)), "--batch", "--mode=fast", "--stdout", "--stderr",
                     str(world_path)],
            "cwd": str(ROOT),
            "frames_path": str((Path(args.output) / "frames.jsonl").resolve()),
            "stdout_path": str((Path(args.output) / "webots_stdout.txt").resolve()),
            "stderr_path": str((Path(args.output) / "webots_stderr.txt").resolve()),
            "env_subset": {},
        },
        "sim": {
            "basic_timestep_ms": step_ms,
            "control_period_s": step_ms / 1000.0,
            "camera_period_ms": camera_ms,
            "speed_cap_mps": criteria.get("speed_cap_mps"),
        },
    }
    return record


def read_new_rows(handle, buffer: str) -> tuple[list[dict], str]:
    chunk = handle.read()
    if not chunk:
        return [], buffer
    buffer += chunk
    rows = []
    while "\n" in buffer:
        line, buffer = buffer.split("\n", 1)
        line = line.strip()
        if line:
            try:
                rows.append(json.loads(line))
            except ValueError:
                pass
    return rows, buffer


def stop_reached(rows, kind, criteria) -> tuple[bool, str]:
    if len(rows) < 2:
        return False, "no data"
    speeds = [row.get("speed_mps") for row in rows]
    if not all(isinstance(value, (int, float)) for value in speeds):
        return False, "speed missing"
    last = rows[-1]
    if float(last.get("t", 0.0)) < 8.0:
        return False, "early"
    if max(float(value) for value in speeds) < 4.5:
        return False, "not cruised"
    if float(last["speed_mps"]) > 0.05:
        return False, "moving"
    if kind == "vision_loss" and not any(row.get("vision_fault_active") is True for row in rows):
        return False, "fault not triggered"
    hold_start = 0
    for index, value in enumerate(speeds):
        if float(value) > 0.05:
            hold_start = index + 1
    hold = float(last["t"]) - float(rows[hold_start]["t"])
    groups = criteria.get("criteria", {})
    if kind == "vision_loss":
        needed = float(groups["visual_loss_stop"]["hold_min_s"]) + 1.0
    else:
        needed = float(groups["test_end_stop"]["hold_min_s"]) + 1.0
    if hold >= needed:
        return True, f"held {hold:.2f} s at rest"
    return False, f"holding {hold:.2f}/{needed:.2f} s"


def kill_tree(process: subprocess.Popen) -> None:
    if process.poll() is not None:
        return
    subprocess.run(["taskkill", "/PID", str(process.pid), "/T", "/F"], check=False,
                   capture_output=True, text=True)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--kind", required=True, choices=KINDS)
    parser.add_argument("--run-id", required=True)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--world", required=True, type=Path)
    parser.add_argument("--criteria", required=True, type=Path)
    parser.add_argument("--webots", default=str(DEFAULT_WEBOTS))
    parser.add_argument("--python", default=sys.executable,
                        help="runner interpreter; the controller interpreter comes from runtime.ini")
    parser.add_argument("--timeout-s", type=float, default=240.0)
    parser.add_argument("--max-sim-s", type=float, default=70.0)
    parser.add_argument("--poll-s", type=float, default=0.5)
    parser.add_argument("--no-monitor", action="store_true",
                        help="run to the wall timeout without the rest-based stop")
    parser.add_argument("--dry-run", action="store_true")
    args = parser.parse_args(argv)

    output = Path(args.output).resolve()
    frames_path = output / "frames.jsonl"
    if frames_path.exists() or (output / "run_record.json").exists():
        raise FileExistsError(f"{output} already holds a run; use a fresh run id and directory")
    output.mkdir(parents=True, exist_ok=True)

    record = build_record(args)
    env = os.environ.copy()
    env.update({
        "GROUP2_ROAD_ONLY_AUTHORISED": "1",
        "GROUP2_FRAME_TRACE": str(frames_path),
        "LANE_CHANGE_RUN_ID": args.run_id,
        "PYTHONPATH": os.pathsep.join(
            [str(ROOT / "src"), str(ROOT / "examples/webots_demo/controllers/group2_demo")]
            + ([env["PYTHONPATH"]] if env.get("PYTHONPATH") else [])),
    })
    if args.kind == "vision_loss":
        env.update({
            "GROUP2_ROAD_ONLY_VISION_LOSS": "1",
            "GROUP2_ROAD_ONLY_VISION_LOSS_ARM_AFTER_S": "9.0",
            "GROUP2_ROAD_ONLY_VISION_LOSS_MIN_SPEED_MPS": "4.5",
            "GROUP2_ROAD_ONLY_VISION_LOSS_MIN_FRONT_M": "40.0",
        })
    recorded_env = {key: value for key, value in env.items()
                    if key.startswith(("GROUP2_", "LANE_CHANGE_", "PYTHONPATH"))}
    record["launch"]["env_subset"] = recorded_env
    print(f"[run] {args.run_id} kind={args.kind} commit={record['candidate_commit'][:12]} "
          f"world={record['world']['path']} -> {output}", flush=True)
    if args.dry_run:
        print(json.dumps(record, indent=2))
        return 0
    if record["source_clean"] is not True:
        raise RuntimeError("tracked source is not clean; commit the candidate before running")
    (output / "run_record.json").write_text(json.dumps(record, indent=2) + "\n",
                                            encoding="utf-8")

    criteria = json.loads(Path(args.criteria).read_text(encoding="utf-8"))
    started = time.time()
    stdout_handle = (output / "webots_stdout.txt").open("wb")
    stderr_handle = (output / "webots_stderr.txt").open("wb")
    try:
        process = subprocess.Popen(record["launch"]["argv"], cwd=record["launch"]["cwd"],
                                   env=env, stdout=stdout_handle, stderr=stderr_handle)
    except Exception as error:  # noqa: BLE001 - recorded as a failed launch
        stdout_handle.close()
        stderr_handle.close()
        result = {"schema": "road_only_run_result/v1", "run_id": args.run_id,
                  "kind": args.kind, "exit_code": None, "monitor_reason": f"launch failed: {error}",
                  "records": 0, "frames_path": str(frames_path), "source_unchanged": True}
        (output / "run_result.json").write_text(json.dumps(result, indent=2) + "\n",
                                                encoding="utf-8")
        print(json.dumps(result, indent=2), flush=True)
        return 1
    monitor_reason = "process exited"
    rows: list[dict] = []
    buffer = ""
    deadline = time.time() + 60.0
    while not frames_path.exists():
        if process.poll() is not None or time.time() > deadline:
            break
        time.sleep(0.5)
    if not frames_path.exists():
        kill_tree(process)
        try:
            process.wait(timeout=20)
        except subprocess.TimeoutExpired:
            pass
        stdout_handle.close()
        stderr_handle.close()
        result = {"schema": "road_only_run_result/v1", "run_id": args.run_id,
                  "kind": args.kind, "exit_code": process.returncode,
                  "monitor_reason": "no frames.jsonl produced",
                  "records": 0, "frames_path": str(frames_path), "source_unchanged": True}
        (output / "run_result.json").write_text(json.dumps(result, indent=2) + "\n",
                                                encoding="utf-8")
        print(json.dumps(result, indent=2), flush=True)
        return 1
    try:
        with frames_path.open("r", encoding="utf-8", errors="replace") as handle:
            while True:
                if process.poll() is not None:
                    monitor_reason = f"webots exited {process.returncode}"
                    new_rows, buffer = read_new_rows(handle, buffer)
                    rows.extend(new_rows)
                    break
                time.sleep(args.poll_s)
                new_rows, buffer = read_new_rows(handle, buffer)
                rows.extend(new_rows)
                if time.time() - started > args.timeout_s:
                    monitor_reason = "wall timeout"
                    kill_tree(process)
                    break
                if rows and float(rows[-1].get("t", 0.0)) > args.max_sim_s:
                    monitor_reason = "sim time limit"
                    kill_tree(process)
                    break
                if not args.no_monitor:
                    done, reason = stop_reached(rows, args.kind, criteria)
                    if done:
                        monitor_reason = reason
                        kill_tree(process)
                        break
    finally:
        try:
            process.wait(timeout=20)
        except subprocess.TimeoutExpired:
            kill_tree(process)
            process.wait(timeout=20)
        stdout_handle.close()
        stderr_handle.close()

    time.sleep(0.5)
    final_rows: list[dict] = []
    with frames_path.open("r", encoding="utf-8", errors="replace") as handle:
        for line in handle:
            line = line.strip()
            if line:
                try:
                    final_rows.append(json.loads(line))
                except ValueError:
                    pass
    post_files = [file_record(item["path"]) for item in record["files"]]
    source_unchanged = all(before["sha256"] == after["sha256"]
                           for before, after in zip(record["files"], post_files))
    result = {
        "schema": "road_only_run_result/v1",
        "run_id": args.run_id,
        "kind": args.kind,
        "exit_code": process.returncode,
        "monitor_reason": monitor_reason,
        "wall_duration_s": round(time.time() - started, 3),
        "records": len(final_rows),
        "t_first": final_rows[0].get("t") if final_rows else None,
        "t_last": final_rows[-1].get("t") if final_rows else None,
        "frames_path": str(frames_path),
        "post_files": post_files,
        "source_unchanged": source_unchanged,
    }
    (output / "run_result.json").write_text(json.dumps(result, indent=2) + "\n",
                                            encoding="utf-8")
    print(json.dumps(result, indent=2), flush=True)
    return 0 if final_rows and source_unchanged else 1


if __name__ == "__main__":
    raise SystemExit(main())
