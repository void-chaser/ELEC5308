"""Launch one junction-mode Webots run with a frozen pre-run record.

The record is written BEFORE Webots starts and ties the run to the candidate commit, a clean
tracked tree, the SHA-256 of the controller/junction modules/planner/controller/graph/world/
criteria/checkpoint, the exact interpreter, the Webots version, the built route plan and the
initial world pose. The plan is rebuilt at launch and the world ego pose is checked against the
declared start lane, so a mismatched world cannot be used to drive a different route.

The monitor stops the run when the scenario's declared end state is reached (route-end rest, a
failure stop, or a STOP request followed by rest). File hashes are recomputed afterwards.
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
CONTROLLER_DIR = ROOT / "examples/webots_demo/controllers/group2_demo"
for _path in (TOOLS, CONTROLLER_DIR, ROOT / "src"):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

import junction_config
import junction_plan
from derive_junction_world import EGO_HEADER, ROTATION_RE, TRANSLATION_RE
from webots_workstation_lock import BUSY_EXIT_CODE, WorkstationBusy, WorkstationLock

DEFAULT_WEBOTS = Path("D:/Apps/Webots/msys64/mingw64/bin/webots.exe")
CHECKPOINT = "checkpoints/road_perception/inference_fp32.pt"
HASHED_FILES = [
    "examples/webots_demo/controllers/group2_demo/group2_demo.py",
    "examples/webots_demo/controllers/group2_demo/junction_config.py",
    "examples/webots_demo/controllers/group2_demo/junction_plan.py",
    "examples/webots_demo/controllers/group2_demo/junction_policy.py",
    "examples/webots_demo/controllers/group2_demo/junction_runtime.py",
    "examples/webots_demo/controllers/group2_demo/road_only_calibration.py",
    "examples/webots_demo/controllers/group2_demo/road_only_config.py",
    "examples/webots_demo/controllers/group2_demo/road_only_faults.py",
    "examples/webots_demo/controllers/group2_demo/demo_pipeline.py",
    "examples/webots_demo/controllers/group2_demo/camera_geometry.py",
    "examples/webots_demo/controllers/group2_demo/sensor_geometry.py",
    "examples/webots_demo/controllers/group2_demo/vision_road_route.py",
    "examples/webots_demo/controllers/group2_demo/navigation_route_planner.py",
    "src/group2_autonomy/planning/basic_planner.py",
    "src/group2_autonomy/control/basic_controller.py",
    "src/group2_autonomy/core/types.py",
    "src/group2_autonomy/perception/runtime.py",
    "examples/webots_demo/waypoints/group2_city_navigation_waypoints.json",
]
SCENARIOS = {
    "straight": "j-straight",
    "left": "j-left",
    "right": "j-right",
    "two_junction": "j-two-junction",
    "reacquire_failure": "j-left",
    "stop": "j-left",
}


def sha256_file(path: Path) -> str:
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def git(*arguments: str) -> str:
    return subprocess.run(["git", *arguments], cwd=ROOT, check=True,
                          capture_output=True, text=True).stdout.strip()


def file_record(relative: str) -> dict:
    path = ROOT / relative
    raw = path.read_bytes()
    return {
        "path": relative.replace("\\", "/"),
        "sha256": sha256_file(path),
        "bytes": path.stat().st_size,
        "line_endings": "crlf" if b"\r\n" in raw[:4096] else "lf",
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
        raise ValueError("ego rotation axis is not +/-Z")
    yaw = angle if axis_z > 0.0 else -angle
    return {"translation": translation, "rotation_axis_angle": rotation, "yaw_rad": yaw}


def read_world_step_ms(world_path: Path) -> float:
    match = re.search(r"^\s*basicTimeStep\s+([0-9.]+)",
                      world_path.read_text(encoding="utf-8"), re.MULTILINE)
    if not match:
        raise ValueError("basicTimeStep not found in the world")
    return float(match.group(1))


def controller_interpreter() -> str:
    runtime = CONTROLLER_DIR / "runtime.ini"
    match = re.search(r"^COMMAND\s*=\s*(.+)$", runtime.read_text(encoding="utf-8"),
                      re.MULTILINE)
    if not match:
        raise ValueError("the controller runtime.ini has no COMMAND")
    return match.group(1).strip()


def webots_version(webots: Path) -> str:
    try:
        completed = subprocess.run([str(webots), "--version"], check=False,
                                   capture_output=True, text=True, timeout=60)
        text = (completed.stdout or completed.stderr).strip().splitlines()
        return text[0] if text else f"exit {completed.returncode}"
    except Exception as error:  # noqa: BLE001 - recorded, not fatal
        return f"unavailable: {error}"


def build_record(args) -> dict:
    world_path = Path(args.world).resolve()
    criteria_path = Path(args.criteria).resolve()
    criteria = json.loads(criteria_path.read_text(encoding="utf-8"))
    graph, graph_source, graph_sha = junction_plan.load_graph()
    spec = junction_config.route_spec(args.route)
    plan = junction_plan.build_plan(graph, spec, route_epoch=1,
                                    graph_source=graph_source, graph_sha256=graph_sha)
    pose = read_ego_pose(world_path)
    projection = junction_plan.project_onto_route(plan, float(pose["translation"][0]),
                                                  float(pose["translation"][1]))
    if abs(projection["lateral_m"]) > 1.0:
        raise ValueError(
            f"world ego is {projection['lateral_m']:+.3f} m from the route start lane")
    if projection["station_m"] > 5.0:
        raise ValueError(
            f"world ego is {projection['station_m']:.2f} m past the declared route start")
    if abs(pose["yaw_rad"] - float(graph["waypoints"][spec.start_waypoint_id]["heading_rad"])) > 0.02:
        raise ValueError("world ego heading is not the declared start lane heading")
    dirty = git("status", "--porcelain", "--untracked-files=no")
    interpreter = controller_interpreter()
    if not Path(interpreter).is_file():
        raise FileNotFoundError(f"controller interpreter not found: {interpreter}")
    return {
        "schema": "junction_run_record/v1",
        "run_id": args.run_id,
        "scenario": args.scenario,
        "route_id": args.route,
        "candidate_commit": git("rev-parse", "HEAD"),
        "branch": git("rev-parse", "--abbrev-ref", "HEAD"),
        "source_clean": dirty == "",
        "dirty_paths": dirty.splitlines(),
        "created_at_utc": datetime.now(UTC).isoformat(),
        "files": [file_record(relative) for relative in HASHED_FILES],
        "world": {**file_record(os.path.relpath(world_path, ROOT)),
                  "ego_pose": pose, "start_projection": projection},
        "criteria": file_record(os.path.relpath(criteria_path, ROOT)),
        "model_checkpoint": file_record(CHECKPOINT),
        "plan": plan.as_record(),
        "plan_start_projection": projection,
        "interpreter": {
            "path": interpreter,
            "source": "examples/webots_demo/controllers/group2_demo/runtime.ini",
            "python_version": subprocess.run([interpreter, "--version"], check=False,
                                              capture_output=True, text=True).stdout.strip(),
        },
        "webots": {"path": str(Path(args.webots)),
                   "version": webots_version(Path(args.webots))},
        "launch": {
            "argv": [str(Path(args.webots)), "--batch", "--mode=fast", "--stdout",
                     "--stderr", str(world_path)],
            "cwd": str(ROOT),
            "frames_path": str((Path(args.output) / "frames.jsonl").resolve()),
            "request_path": (
                str((Path(args.output) / "junction_request.json").resolve())
                if args.scenario == "stop" else None),
        },
        "sim": {
            "basic_timestep_ms": read_world_step_ms(world_path),
            "speed_cap_mps": criteria.get("speed_cap_mps"),
        },
    }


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


def _rest_hold(rows: list[dict], hold_s: float) -> bool:
    if not rows:
        return False
    last_t = float(rows[-1].get("t", 0.0))
    rest_start = None
    for row in reversed(rows):
        if float(row.get("speed_mps", 1.0)) > 0.05:
            break
        rest_start = float(row.get("t", 0.0))
    if rest_start is None:
        return False
    return last_t - rest_start >= hold_s


def scenario_done(rows: list[dict], scenario: str, criteria: dict,
                  expected_connectors: tuple[str, ...]) -> tuple[bool, str]:
    if not rows:
        return False, "no data"
    last = rows[-1]
    last_t = float(last.get("t", 0.0))
    if last_t < 6.0:
        return False, "early"
    observed = {row.get("connector_id") for row in rows if row.get("connector_id")}
    hold = float(criteria["criteria"]["failure_hold_s"] if scenario == "reacquire_failure"
                 else criteria["criteria"]["stop_hold_s"])
    if scenario == "reacquire_failure":
        if not any(isinstance(row.get("failure"), dict) and row["failure"] for row in rows):
            return False, "failure not reached"
        if _rest_hold(rows, hold):
            return True, f"failure stop held {hold:.1f} s"
        return False, "failure not at rest"
    if scenario == "stop":
        if not any((row.get("request") or {}).get("action") == "stop" for row in rows):
            return False, "stop request not observed"
        if _rest_hold(rows, hold):
            return True, f"STOP held {hold:.1f} s"
        return False, "STOP not at rest"
    if not all(connector in observed for connector in expected_connectors):
        return False, "expected connector(s) not traversed"
    if last.get("driving_phase") == "STOP":
        return False, f"unexpected stop: {last.get('stop_reason')}"
    if not _rest_hold(rows, hold):
        return False, "not at rest"
    if float(last.get("planned_target_mps", 1.0)) > 0.01:
        return False, "target not zero"
    return True, f"route end rest held {hold:.1f} s"


def kill_tree(process: subprocess.Popen) -> None:
    if process.poll() is not None:
        return
    subprocess.run(["taskkill", "/PID", str(process.pid), "/T", "/F"], check=False,
                   capture_output=True, text=True)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenario", required=True, choices=sorted(SCENARIOS))
    parser.add_argument("--run-id", required=True)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--world", required=True, type=Path)
    parser.add_argument("--criteria", required=True, type=Path)
    parser.add_argument("--route", default=None,
                        help="overrides the scenario's route id")
    parser.add_argument("--webots", default=str(DEFAULT_WEBOTS))
    parser.add_argument("--timeout-s", type=float, default=420.0)
    parser.add_argument("--max-sim-s", type=float, default=140.0)
    parser.add_argument("--poll-s", type=float, default=0.4)
    parser.add_argument("--stop-request-at-s", type=float, default=7.0)
    parser.add_argument("--dry-run", action="store_true")
    args = parser.parse_args(argv)
    args.route = args.route or SCENARIOS[args.scenario]

    output = Path(args.output).resolve()
    if output.exists() and any(output.iterdir()):
        raise FileExistsError(f"{output} is not empty; use a fresh run directory")
    output.mkdir(parents=True, exist_ok=True)
    record = build_record(args)
    criteria = json.loads(Path(args.criteria).read_text(encoding="utf-8"))
    expected = tuple(segment[1] for segment in
                     junction_config.route_spec(args.route).expected_connectors)
    frames_path = Path(record["launch"]["frames_path"])
    request_path = Path(record["launch"]["request_path"]) if record["launch"]["request_path"] else None
    env = os.environ.copy()
    env.update({
        "GROUP2_JUNCTION_AUTHORISED": "1",
        "GROUP2_JUNCTION_ROUTE": args.route,
        "GROUP2_FRAME_TRACE": str(frames_path),
        "LANE_CHANGE_RUN_ID": args.run_id,
        "PYTHONPATH": os.pathsep.join(
            [str(ROOT / "src"), str(ROOT / "examples/webots_demo/controllers/group2_demo")]
            + ([env["PYTHONPATH"]] if env.get("PYTHONPATH") else [])),
    })
    if args.scenario == "reacquire_failure":
        env["GROUP2_JUNCTION_SUPPRESS_VISION_ON_REACQUIRE"] = "1"
    if request_path is not None:
        env["GROUP2_JUNCTION_REQUEST"] = str(request_path)
    record["launch"]["env_subset"] = {
        key: value for key, value in env.items()
        if key.startswith(("GROUP2_", "LANE_CHANGE_", "PYTHONPATH"))}
    print(f"[run] {args.run_id} scenario={args.scenario} route={args.route} "
          f"commit={record['candidate_commit'][:12]} -> {output}", flush=True)
    if args.dry_run:
        print(json.dumps(record, indent=2))
        return 0
    if record["source_clean"] is not True:
        raise RuntimeError("tracked source is not clean; commit the candidate before running")
    (output / "run_record.json").write_text(json.dumps(record, indent=2) + "\n",
                                            encoding="utf-8")

    # Shared workstation lock: one managed Webots session at a time. A competing owner or a
    # foreign Webots process refuses this run; nothing of another owner is ever terminated.
    lock = WorkstationLock(issue=49, run_id=args.run_id,
                           launcher="run_junction_verification")
    try:
        lock.acquire()
    except WorkstationBusy as error:
        result = {"schema": "junction_run_result/v1", "run_id": args.run_id,
                  "scenario": args.scenario, "exit_code": BUSY_EXIT_CODE,
                  "monitor_reason": "workstation busy", "lock": error.as_record(),
                  "records": 0, "source_unchanged": True}
        (output / "run_result.json").write_text(json.dumps(result, indent=2) + "\n",
                                                encoding="utf-8")
        print(json.dumps(result, indent=2))
        return BUSY_EXIT_CODE
    record["lock"] = {"owner": lock.owner, "events": lock.events}
    (output / "run_record.json").write_text(json.dumps(record, indent=2) + "\n",
                                            encoding="utf-8")

    started = time.time()
    stdout_handle = (output / "webots_stdout.txt").open("wb")
    stderr_handle = (output / "webots_stderr.txt").open("wb")
    request_written = False
    try:
        process = subprocess.Popen(record["launch"]["argv"], cwd=record["launch"]["cwd"],
                                   env=env, stdout=stdout_handle, stderr=stderr_handle)
    except Exception as error:  # noqa: BLE001
        stdout_handle.close()
        stderr_handle.close()
        lock.release()
        result = {"schema": "junction_run_result/v1", "run_id": args.run_id,
                  "scenario": args.scenario, "exit_code": None,
                  "monitor_reason": f"launch failed: {error}", "records": 0,
                  "source_unchanged": True}
        (output / "run_result.json").write_text(json.dumps(result, indent=2) + "\n",
                                                encoding="utf-8")
        print(json.dumps(result, indent=2))
        return 1
    monitor_reason = "process exited"
    rows: list[dict] = []
    buffer = ""
    deadline = time.time() + 90.0
    while not frames_path.exists():
        if process.poll() is not None or time.time() > deadline:
            break
        time.sleep(0.5)
    if not frames_path.exists():
        kill_tree(process)
        process.wait(timeout=20)
        stdout_handle.close()
        stderr_handle.close()
        lock.release()
        result = {"schema": "junction_run_result/v1", "run_id": args.run_id,
                  "scenario": args.scenario, "exit_code": process.returncode,
                  "monitor_reason": "no frames.jsonl produced", "records": 0,
                  "source_unchanged": True}
        (output / "run_result.json").write_text(json.dumps(result, indent=2) + "\n",
                                                encoding="utf-8")
        print(json.dumps(result, indent=2))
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
                if (request_path is not None and not request_written and rows
                        and float(rows[-1].get("t", 0.0)) >= args.stop_request_at_s):
                    request_path.write_text(json.dumps({
                        "request_id": "stop-1", "action": "stop",
                        "route_id": None, "route_epoch": None}) + "\n",
                        encoding="utf-8")
                    request_written = True
                    print("[run] STOP request written", flush=True)
                if time.time() - started > args.timeout_s:
                    monitor_reason = "wall timeout"
                    kill_tree(process)
                    break
                if rows and float(rows[-1].get("t", 0.0)) > args.max_sim_s:
                    monitor_reason = "sim time limit"
                    kill_tree(process)
                    break
                done, reason = scenario_done(rows, args.scenario, criteria, expected)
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
        lock.release()

    time.sleep(0.5)
    final_rows: list[dict] = []
    if frames_path.exists():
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
        "schema": "junction_run_result/v1",
        "run_id": args.run_id,
        "scenario": args.scenario,
        "route_id": args.route,
        "exit_code": process.returncode,
        "monitor_reason": monitor_reason,
        "wall_duration_s": round(time.time() - started, 3),
        "records": len(final_rows),
        "t_first": final_rows[0].get("t") if final_rows else None,
        "t_last": final_rows[-1].get("t") if final_rows else None,
        "request_written": request_written,
        "lock_events": lock.events,
        "frames_path": str(frames_path),
        "post_files": post_files,
        "source_unchanged": source_unchanged,
    }
    (output / "run_result.json").write_text(json.dumps(result, indent=2) + "\n",
                                            encoding="utf-8")
    print(json.dumps(result, indent=2))
    return 0 if final_rows and source_unchanged else 1


if __name__ == "__main__":
    raise SystemExit(main())
