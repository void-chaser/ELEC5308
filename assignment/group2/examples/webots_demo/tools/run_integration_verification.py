"""Launch one Issue #49 item-5 Webots run with a frozen pre-run record.

The record is written BEFORE Webots starts and ties the run to the candidate
commit, a clean tracked tree, the SHA-256 of every controller/planner/world/
criteria/schedule/checkpoint file, the exact interpreter, the Webots version,
the built route plan (junction scenarios) and the initial world pose. File
hashes are recomputed afterwards and source_unchanged reports the result.
"""
from __future__ import annotations

import argparse
import json
import os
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
from run_junction_verification import (
    DEFAULT_WEBOTS,
    _rest_hold,
    controller_interpreter,
    file_record,
    git,
    kill_tree,
    read_ego_pose,
    read_new_rows,
    read_world_step_ms,
    webots_version,
)
from webots_workstation_lock import BUSY_EXIT_CODE, WorkstationBusy, WorkstationLock

CHECKPOINT = "checkpoints/road_perception/inference_fp32.pt"
HASHED_FILES = [
    "examples/webots_demo/controllers/group2_demo/group2_demo.py",
    "examples/webots_demo/controllers/group2_demo/integration_config.py",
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
    "examples/webots_demo/controllers/group2_demo/traffic_light_map.py",
    "examples/webots_demo/controllers/city_traffic_lights/city_traffic_lights.py",
    "examples/webots_demo/controllers/city_traffic_lights/traffic_light_positions.json",
    "examples/webots_demo/controllers/integration_stimulus/integration_stimulus.py",
    "src/group2_autonomy/planning/basic_planner.py",
    "src/group2_autonomy/control/basic_controller.py",
    "src/group2_autonomy/core/types.py",
    "src/group2_autonomy/perception/runtime.py",
    "src/group2_autonomy/perception/pipeline.py",
    "src/group2_autonomy/perception/traffic_light.py",
    "examples/webots_demo/waypoints/group2_city_navigation_waypoints.json",
]
SCENARIOS = (
    "obstacle_path", "obstacle_adjacent", "obstacle_connector", "obstacle_release",
    "light_straight", "light_two_junction", "combined_single", "combined_two_junction",
)


def channel_environment(channels, schedule) -> dict:
    env = {
        "GROUP2_INTEGRATION_OBJECTS": "1" if "objects" in channels else "0",
        "GROUP2_INTEGRATION_LIDAR": "1" if "lidar" in channels else "0",
        "GROUP2_INTEGRATION_LIGHTS": "1" if "lights" in channels else "0",
        "GROUP2_INTEGRATION_SIGNS": "0",
    }
    if schedule:
        env["CITY_TRAFFIC_CONFIG"] = str((ROOT / schedule).resolve())
    return env


def build_record(args, spec, criteria) -> dict:
    world_path = Path(args.world).resolve()
    criteria_path = Path(args.criteria).resolve()
    world_meta_path = world_path.with_suffix(".meta.json")
    pose = read_ego_pose(world_path)
    plan = None
    if spec.get("route"):
        graph, graph_source, graph_sha = junction_plan.load_graph()
        route_spec = junction_config.route_spec(spec["route"])
        plan = junction_plan.build_plan(graph, route_spec, route_epoch=1,
                                        graph_source=graph_source, graph_sha256=graph_sha)
        projection = junction_plan.project_onto_route(
            plan, float(pose["translation"][0]), float(pose["translation"][1]))
        if abs(projection["lateral_m"]) > 1.0 or projection["station_m"] > 5.0:
            raise ValueError("world ego is not on the declared route start")
        plan_record = plan.as_record()
    else:
        projection = None
        plan_record = None
    dirty = git("status", "--porcelain", "--untracked-files=no")
    interpreter = controller_interpreter()
    if not Path(interpreter).is_file():
        raise FileNotFoundError(f"controller interpreter not found: {interpreter}")
    schedule = spec.get("traffic_schedule")
    record = {
        "schema": "integration_run_record/v1",
        "run_id": args.run_id,
        "scenario": args.scenario,
        "mode": spec["mode"],
        "route_id": spec.get("route"),
        "channels": list(spec["channels"]),
        "candidate_commit": git("rev-parse", "HEAD"),
        "branch": git("rev-parse", "--abbrev-ref", "HEAD"),
        "source_clean": dirty == "",
        "dirty_paths": dirty.splitlines(),
        "created_at_utc": datetime.now(UTC).isoformat(),
        "files": [file_record(relative) for relative in HASHED_FILES],
        "world": {**file_record(os.path.relpath(world_path, ROOT)),
                  "ego_pose": pose, "start_projection": projection},
        "world_meta": (
            json.loads(world_meta_path.read_text(encoding="utf-8"))
            if world_meta_path.is_file() else None),
        "criteria": file_record(os.path.relpath(criteria_path, ROOT)),
        "traffic_schedule": (
            file_record(os.path.relpath((ROOT / schedule).resolve(), ROOT))
            if schedule else None),
        "model_checkpoint": file_record(CHECKPOINT),
        "plan": plan_record,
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
        },
        "sim": {
            "basic_timestep_ms": read_world_step_ms(world_path),
            "speed_cap_mps": criteria.get("speed_cap_mps"),
        },
    }
    return record


def scenario_done(rows, scenario, criteria, spec):
    if not rows:
        return False, "no data"
    last = rows[-1]
    last_t = float(last.get("t", 0.0))
    if last_t < 6.0:
        return False, "early"
    hold = float(spec.get("hold_min_s", criteria["end_stop_hold_s"]))
    integration = last.get("integration") or {}
    hold_state = integration.get("hold") or {}
    if scenario == "obstacle_path":
        if not hold_state.get("obstacle"):
            return False, "obstacle hold not reached"
        if _rest_hold(rows, hold):
            return True, f"obstacle stop held {hold:.1f} s"
        return False, "obstacle stop not at rest"
    if scenario == "obstacle_adjacent":
        if float(last.get("y", -300.0)) > -240.0:
            return True, "passed the adjacent obstacle"
        return False, "not past the adjacent obstacle"
    if scenario == "obstacle_connector":
        runtime = last.get("legal_wait_total_s")
        latched = last.get("connector_id")
        if latched != "G_C2:C00073":
            return False, "connector not latched"
        if hold_state.get("obstacle") and _rest_hold(rows, hold):
            if runtime is None or float(runtime) < float(spec["min_legal_wait_s"]):
                return False, "legal wait still accumulating"
            return True, "connector obstacle stop held without failure"
        return False, "connector obstacle stop not reached"
    if scenario == "obstacle_release":
        release_at = float(spec["release_at_s"])
        if (_rest_hold(rows, hold) and last_t > release_at + 5.0
                and float(last.get("y", -300.0)) > -215.0):
            return True, "resumed and reached the test end"
        return False, "release not completed"
    if last.get("driving_phase") == "STOP":
        return False, f"unexpected stop: {last.get('stop_reason')}"
    # A legal red-light or obstacle hold is also "at rest". The route-end check
    # must therefore also require the route station to be at the declared goal,
    # otherwise a stopped-at-red cycle ends the run before the release.
    goal_station = spec.get("goal_station_m")
    if goal_station is not None:
        station = last.get("route_station_m")
        if station is None or float(station) < float(goal_station) - 6.0:
            return False, "route end not reached"
    if not _rest_hold(rows, criteria["end_stop_hold_s"]):
        return False, "route end not at rest"
    if float(last.get("final_target_mps", 1.0)) > 0.01:
        return False, "final target not zero"
    return True, "route end rest held"


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenario", required=True, choices=SCENARIOS)
    parser.add_argument("--run-id", required=True)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--world", required=True, type=Path)
    parser.add_argument("--criteria", required=True, type=Path)
    parser.add_argument("--route", default=None)
    parser.add_argument("--webots", default=str(DEFAULT_WEBOTS))
    parser.add_argument("--timeout-s", type=float, default=600.0)
    parser.add_argument("--max-sim-s", type=float, default=None)
    parser.add_argument("--poll-s", type=float, default=0.4)
    parser.add_argument("--dry-run", action="store_true")
    args = parser.parse_args(argv)

    criteria = json.loads(Path(args.criteria).read_text(encoding="utf-8"))
    spec = dict(criteria["scenarios"][args.scenario])
    if args.route:
        spec["route"] = args.route
    output = Path(args.output).resolve()
    if output.exists() and any(output.iterdir()):
        raise FileExistsError(f"{output} is not empty; use a fresh run directory")
    output.mkdir(parents=True, exist_ok=True)
    record = build_record(args, spec, criteria)
    if record.get("plan"):
        spec["goal_station_m"] = record["plan"]["goal_station_m"]
    frames_path = Path(record["launch"]["frames_path"])
    env = os.environ.copy()
    env.update({
        "GROUP2_FRAME_TRACE": str(frames_path),
        "LANE_CHANGE_RUN_ID": args.run_id,
        "PYTHONPATH": os.pathsep.join(
            [str(ROOT / "src"), str(ROOT / "examples/webots_demo/controllers/group2_demo")]
            + ([env["PYTHONPATH"]] if env.get("PYTHONPATH") else [])),
    })
    env.update(channel_environment(spec["channels"], spec.get("traffic_schedule")))
    if spec["mode"] == "junction_test":
        env["GROUP2_JUNCTION_AUTHORISED"] = "1"
        env["GROUP2_JUNCTION_ROUTE"] = spec["route"]
    else:
        env["GROUP2_ROAD_ONLY_AUTHORISED"] = "1"
    record["launch"]["env_subset"] = {
        key: value for key, value in env.items()
        if key.startswith(("GROUP2_", "CITY_", "LANE_CHANGE_", "PYTHONPATH"))}
    max_sim = args.max_sim_s or float(spec.get("max_sim_s", 120.0))
    print(f"[run] {args.run_id} scenario={args.scenario} mode={spec['mode']} "
          f"route={spec.get('route')} channels={spec['channels']} "
          f"commit={record['candidate_commit'][:12]} -> {output}", flush=True)
    if args.dry_run:
        print(json.dumps(record, indent=2))
        return 0
    if record["source_clean"] is not True:
        raise RuntimeError("tracked source is not clean; commit the candidate before running")
    (output / "run_record.json").write_text(json.dumps(record, indent=2) + "\n",
                                            encoding="utf-8")

    lock = WorkstationLock(issue=49, run_id=args.run_id,
                           launcher="run_integration_verification")
    try:
        lock.acquire()
    except WorkstationBusy as error:
        result = {"schema": "integration_run_result/v1", "run_id": args.run_id,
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
    try:
        process = subprocess.Popen(record["launch"]["argv"], cwd=record["launch"]["cwd"],
                                   env=env, stdout=stdout_handle, stderr=stderr_handle)
    except Exception as error:  # noqa: BLE001
        stdout_handle.close()
        stderr_handle.close()
        lock.release()
        result = {"schema": "integration_run_result/v1", "run_id": args.run_id,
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
    deadline = time.time() + 120.0
    while not frames_path.exists():
        if process.poll() is not None or time.time() > deadline:
            break
        time.sleep(0.5)
    if not frames_path.exists():
        kill_tree(process)
        process.wait(timeout=30)
        stdout_handle.close()
        stderr_handle.close()
        lock.release()
        result = {"schema": "integration_run_result/v1", "run_id": args.run_id,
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
                if time.time() - started > args.timeout_s:
                    monitor_reason = "wall timeout"
                    kill_tree(process)
                    break
                if rows and float(rows[-1].get("t", 0.0)) > max_sim:
                    monitor_reason = "sim time limit"
                    kill_tree(process)
                    break
                done, reason = scenario_done(rows, args.scenario, criteria, spec)
                if done:
                    monitor_reason = reason
                    kill_tree(process)
                    break
    finally:
        try:
            process.wait(timeout=30)
        except subprocess.TimeoutExpired:
            kill_tree(process)
            process.wait(timeout=30)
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
        "schema": "integration_run_result/v1",
        "run_id": args.run_id,
        "scenario": args.scenario,
        "mode": spec["mode"],
        "route_id": spec.get("route"),
        "channels": list(spec["channels"]),
        "exit_code": process.returncode,
        "monitor_reason": monitor_reason,
        "wall_duration_s": round(time.time() - started, 3),
        "records": len(final_rows),
        "t_first": final_rows[0].get("t") if final_rows else None,
        "t_last": final_rows[-1].get("t") if final_rows else None,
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
