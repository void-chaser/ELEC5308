"""Launch one end-to-end run of the normal vision-navigation demo entry.

The child environment is the launcher's clean normal-entry environment plus the
frame trace; the request file carries the same navigate/stop schema the Robot
Window sends and goes through the same handler. Nothing here writes a planned
path: the controller plans from the destination and the vehicle pose.

The pre-run record stores the candidate commit, the clean-tree result, every
relevant file hash, the world hash/meta, the criteria hash and the interpreter.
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

import launch_vision_navigation as launcher
from run_junction_verification import (
    DEFAULT_WEBOTS,
    controller_interpreter,
    file_record,
    git,
    kill_tree,
    read_new_rows,
    read_world_step_ms,
    webots_version,
)
from webots_workstation_lock import BUSY_EXIT_CODE, WorkstationBusy, WorkstationLock

CHECKPOINT = "checkpoints/road_perception/inference_fp32.pt"
HASHED_FILES = [
    "examples/webots_demo/controllers/group2_demo/group2_demo.py",
    "examples/webots_demo/controllers/group2_demo/vision_navigation_config.py",
    "examples/webots_demo/controllers/group2_demo/vision_navigation_runtime.py",
    "examples/webots_demo/controllers/group2_demo/destination_routes.py",
    "examples/webots_demo/controllers/group2_demo/parking_destinations.py",
    "examples/webots_demo/controllers/group2_demo/parking_policy.py",
    "examples/webots_demo/controllers/group2_demo/parking_observation.py",
    "examples/webots_demo/controllers/group2_demo/start_profiles.py",
    "examples/webots_demo/controllers/group2_demo/destination_coverage.py",
    "examples/webots_demo/controllers/group2_demo/junction_exit_graph.py",
    "examples/webots_demo/tools/junction_connection_rules.py",
    "examples/webots_demo/tools/generate_junction_exit_selection.py",
    "examples/webots_demo/tools/prepare_exit_probe_worlds.py",
    "examples/webots_demo/config/junction_exit_selection_v2.json",
    "examples/webots_demo/config/junction_exit_selection_release.json",
    "examples/webots_demo/waypoints/vision_navigation_coverage_v2.json",
    "examples/webots_demo/tools/build_destination_coverage.py",
    "examples/webots_demo/waypoints/vision_navigation_coverage.json",
    "examples/webots_demo/controllers/group2_demo/integration_config.py",
    "examples/webots_demo/controllers/group2_demo/sign_association.py",
    "examples/webots_demo/controllers/group2_demo/speed_control.py",
    "examples/webots_demo/tools/derive_vision_navigation_world.py",
    "examples/webots_demo/config/vision_navigation_signal_heads.json",
    "examples/webots_demo/controllers/group2_demo/junction_config.py",
    "examples/webots_demo/controllers/group2_demo/junction_plan.py",
    "examples/webots_demo/controllers/group2_demo/junction_policy.py",
    "examples/webots_demo/controllers/group2_demo/road_only_calibration.py",
    "examples/webots_demo/controllers/group2_demo/road_only_config.py",
    "examples/webots_demo/controllers/group2_demo/demo_pipeline.py",
    "examples/webots_demo/controllers/group2_demo/camera_geometry.py",
    "examples/webots_demo/controllers/group2_demo/sensor_geometry.py",
    "examples/webots_demo/controllers/group2_demo/vision_road_route.py",
    "examples/webots_demo/controllers/group2_demo/connector_geometry.py",
    "examples/webots_demo/controllers/group2_demo/navigation_route_planner.py",
    "examples/webots_demo/controllers/group2_demo/traffic_light_map.py",
    "examples/webots_demo/controllers/group2_demo/webots_map_bridge.py",
    "examples/webots_demo/controllers/city_traffic_lights/city_traffic_lights.py",
    "examples/webots_demo/controllers/city_traffic_lights/traffic_light_positions.json",
    "examples/webots_demo/tools/route_cost_model.py",
    "examples/webots_demo/tools/launch_vision_navigation.py",
    "src/group2_autonomy/planning/basic_planner.py",
    "src/group2_autonomy/control/basic_controller.py",
    "src/group2_autonomy/core/types.py",
    "src/group2_autonomy/perception/runtime.py",
    "src/group2_autonomy/perception/pipeline.py",
    "src/group2_autonomy/perception/traffic_light.py",
    "examples/webots_demo/waypoints/group2_city_navigation_waypoints.json",
]
SCENARIOS = ("idle", "single_junction", "two_junctions", "phase_shift",
             "detour", "stop", "reject", "parking", "parking_stop",
             "parking_reject", "parking_blocked", "c2_right",
             "original_exit_explore", "original_exit",
             "parking_clear", "parking_observation_missing",
             "parking_observation_lost", "parking_blocked_round2")


def _write_request(path: Path, request_id: str, action: str,
                   destination_id: str | None) -> None:
    path.write_text(json.dumps({
        "request_id": request_id, "action": action,
        "destination_id": destination_id}) + "\n", encoding="utf-8")


def build_record(args, spec) -> dict:
    world = Path(args.world).resolve()
    criteria_path = Path(args.criteria).resolve()
    criteria = json.loads(criteria_path.read_text(encoding="utf-8"))
    dirty = git("status", "--porcelain", "--untracked-files=no")
    interpreter = controller_interpreter()
    world_meta = json.loads(world.with_suffix(".meta.json").read_text(
        encoding="utf-8"))
    start_profile = str(world_meta.get("start_profile") or "vision_default")
    extra_files = []
    overrides = {}
    for label, value in (("traffic_light_layout", args.traffic_light_layout),
                         ("exit_selection_config", args.exit_selection_config)):
        if value is None:
            continue
        resolved = Path(value).resolve()
        relative = os.path.relpath(resolved, ROOT)
        extra_files.append(file_record(relative))
        overrides[label] = relative
    return {
        "schema": "vision_navigation_run_record/v1",
        "run_id": args.run_id,
        "scenario": args.scenario,
        "destination_id": spec.get("destination_id"),
        "candidate_commit": git("rev-parse", "HEAD"),
        "branch": git("rev-parse", "--abbrev-ref", "HEAD"),
        "source_clean": dirty == "",
        "dirty_paths": dirty.splitlines(),
        "created_at_utc": datetime.now(UTC).isoformat(),
        "files": [*[file_record(relative) for relative in HASHED_FILES],
                  *extra_files],
        "acceptance_overrides": overrides,
        "acceptance_bootstrap": ({
            "allow_plan_only": True,
            "test_faults": "1",
            "occupancy_fault": "none",
            "reason": "pre-coverage acceptance bootstrap; not available to the UI",
        } if args.allow_plan_only else {"allow_plan_only": False}),
        "world": {**file_record(os.path.relpath(world, ROOT)),
                  "meta": world_meta},
        "start_profile": start_profile,
        "coverage_matrix": file_record("examples/webots_demo/waypoints/vision_navigation_coverage.json"),
        "criteria": file_record(os.path.relpath(criteria_path, ROOT)),
        "model_checkpoint": file_record(CHECKPOINT),
        "mode": "vision_navigation",
        "channels": list(criteria["channels"]),
        "interpreter": {
            "path": interpreter,
            "python_version": subprocess.run([interpreter, "--version"], check=False,
                                             capture_output=True, text=True).stdout.strip(),
        },
        "webots": {"path": str(Path(args.webots)),
                   "version": webots_version(Path(args.webots))},
        "launch": {
            "argv": [str(Path(args.webots)), "--batch", "--mode=fast", "--stdout",
                     "--stderr", str(world)],
            "cwd": str(ROOT),
            "frames_path": str((Path(args.output) / "frames.jsonl").resolve()),
            "request_path": str((Path(args.output) / "vision_navigation_request.json").resolve()),
        },
        "sim": {"basic_timestep_ms": read_world_step_ms(world),
                "speed_cap_mps": criteria.get("speed_cap_mps")},
    }


def _state(row) -> dict:
    return row.get("vision_navigation") or {}


def _last_state_row(rows):
    """Return the last row that carries a vision-navigation state."""
    for row in reversed(rows):
        if _state(row).get("state"):
            return row
    return None


def run_id_mismatches(rows, run_id: str) -> list[dict]:
    """Rows that belong to another run must never be counted as this run."""
    return [row for row in rows
            if row.get("run_id") not in (None, run_id)]


def completion_evidence(rows, scenario, criteria, spec, requests_written):
    """Return (done, reason, simulation time, state) for the last real state.

    The last *state-bearing* row is used, not merely the last JSON line: a
    diagnostic row without vision_navigation must not hide a PARKED state.
    """
    if not rows:
        return False, "no data", None, None
    done, reason = scenario_done(rows, scenario, criteria, spec, requests_written)
    last = _last_state_row(rows) or rows[-1]
    return (done, reason, float(last.get("t", 0.0)),
            _state(last).get("state"))


def completion_is_success(scenario: str, reason: str | None) -> bool:
    """Map a completed scenario to its declared success outcome.

    A terminal ERROR/PARKING_FAILED stops the runner promptly but is not a
    pass for a parking matrix scenario.  Only PARKED is.  The blocked-bay
    regression deliberately expects the bounded failure stop.
    """
    if not reason:
        return False
    if scenario.startswith("parking_blocked"):
        return ("terminal state" in reason
                or reason == "held stationary outside the bay")
    if scenario.startswith(("parking", "original_exit")):
        return reason == "parked"
    if scenario in ("stop", "parking_stop"):
        return reason == "STOP latched and late GO refused"
    if scenario in ("reject", "parking_reject"):
        return reason == "destination rejected"
    if scenario == "idle":
        return reason == "held stationary without GO"
    return reason == "arrived"


def resolve_run_completion(final_rows, *, scenario, criteria, spec,
                           requests_written, run_id, monitor_reason,
                           source_unchanged, controller_crash) -> dict:
    """Resolve the final monitor verdict from the complete frame trace.

    Completion is checked before a monitor deadline is allowed to define the
    verdict.  A real PARKED/ARRIVED terminal state recorded before the declared
    simulation limit wins even when the polling loop hit its wall/sim guard in
    the same read.  A terminal state recorded *after* the declared simulation
    limit does not win.  A crashed controller, changed source or a row from a
    different run never passes.
    """
    mismatches = run_id_mismatches(final_rows, run_id)
    final_done, final_reason, final_t, final_state = completion_evidence(
        final_rows, scenario, criteria, spec, requests_written)
    max_sim_s = float(spec["max_sim_s"])
    terminal_reached = bool(
        final_done and final_t is not None and final_t <= max_sim_s + 1e-9)
    deadline_resolved = False
    if mismatches:
        monitor_reason = "run_id mismatch"
    elif terminal_reached:
        deadline_resolved = monitor_reason in ("wall timeout", "sim time limit")
        monitor_reason = final_reason
    elif final_done:
        monitor_reason = "sim time limit after terminal state"
    success = bool(terminal_reached
                   and completion_is_success(scenario, final_reason))
    passed = bool(
        final_rows and success and source_unchanged
        and not controller_crash and not mismatches)
    return {
        "monitor_reason": monitor_reason,
        "passed": passed,
        "completion": {
            "terminal_reached": terminal_reached,
            "reason": final_reason if final_done else None,
            "success_outcome": success,
            "state": final_state,
            "sim_time_s": None if final_t is None else round(final_t, 3),
            "max_sim_s": max_sim_s,
            "deadline_resolved_by_terminal": deadline_resolved,
            "run_id_mismatch_rows": len(mismatches),
        },
    }


def _stopped_after_terminal(rows, t, stopped, hold_s=2.0):
    """Allow the bounded stop to finish after a terminal parking failure."""
    terminal = [row for row in rows
                if _state(row).get("state") in ("PARKING_FAILED", "ERROR", "STOPPED")]
    if not terminal:
        return False
    first = float(terminal[0].get("t", t))
    if t - first < hold_s:
        return False
    window = [row for row in rows if t - float(row.get("t", 0.0)) <= 2.0]
    return bool(window) and all(
        float(row.get("speed_mps", 1.0)) <= stopped for row in window)


def scenario_done(rows, scenario, criteria, spec, requests_written) -> tuple[bool, str]:
    if not rows:
        return False, "no data"
    last = _last_state_row(rows) or rows[-1]
    t = float(last.get("t", 0.0))
    if t < 3.0:
        return False, "early"
    state = _state(last)
    stopped = criteria["stopped_speed_mps"]
    if scenario == "idle":
        if t < criteria["idle_seconds"]:
            return False, "idle window"
        speeds = [float(row.get("speed_mps", 0.0)) for row in rows]
        if max(speeds) <= stopped:
            return True, "held stationary without GO"
        return False, "moved without GO"
    if scenario in ("reject", "parking_reject"):
        if state.get("state") == "ERROR" and t > float(spec["request_at_s"]) + 3.0:
            return True, "destination rejected"
        return False, "no rejection yet"
    if scenario in ("stop", "parking_stop"):
        late_at = float(spec["late_go_at_s"])
        if t < late_at + 2.0:
            return False, "waiting for the late GO"
        # Only a GO *after* the STOP can be a late GO.  The initial GO that started
        # the run is also a navigate request, and counting it here made every STOP
        # run report "a late GO was accepted" and never complete.
        stop_at = float(spec.get("stop_at_s", late_at - 2.0))
        accepted_late = any(
            request.get("action") == "navigate" and request.get("accepted")
            and float(request.get("at_s") or 0.0) > stop_at
            for request in (state.get("requests") or []))
        if accepted_late:
            return False, "a late GO was accepted"
        if state.get("state") != "STOPPED":
            return False, "STOP did not latch"
        if float(last.get("speed_mps", 1.0)) > stopped:
            return False, "vehicle still moving after STOP"
        return True, "STOP latched and late GO refused"
    if scenario.startswith("parking_blocked"):
        if state.get("state") in ("PARKING_FAILED", "ERROR", "STOPPED") \
                and t > float(spec["request_at_s"]) + 3.0:
            if _stopped_after_terminal(rows, t, stopped):
                return True, f"terminal state {state.get('state')} and stopped"
            return False, "terminal state, waiting for the bounded stop"
        window = [row for row in rows if t - float(row.get("t", 0.0)) <= 8.0]
        if (t > float(spec["request_at_s"]) + 8.0 and window
                and all(float(row.get("speed_mps", 1.0)) <= stopped
                        for row in window)):
            return True, "held stationary outside the bay"
        return False, "parking/driving"
    if scenario.startswith(("parking", "original_exit")):
        if state.get("state") == "PARKED":
            return True, "parked"
        if state.get("state") in ("PARKING_FAILED", "ERROR", "STOPPED") \
                and t > float(spec["request_at_s"]) + 3.0:
            if _stopped_after_terminal(rows, t, stopped):
                return True, f"terminal state {state.get('state')} and stopped"
            return False, "terminal state, waiting for the bounded stop"
        return False, "parking/driving"
    if state.get("state") == "ARRIVED":
        return True, "arrived"
    if state.get("state") in ("ERROR", "STOPPED") and t > float(spec["request_at_s"]) + 3.0:
        return True, f"terminal state {state.get('state')}"
    return False, "driving"


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenario", required=True,
                        help="scenario key in the criteria file")
    parser.add_argument("--run-id", required=True)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--world", required=True, type=Path)
    parser.add_argument("--criteria", required=True, type=Path)
    parser.add_argument("--webots", default=str(DEFAULT_WEBOTS))
    parser.add_argument("--timeout-s", type=float, default=900.0)
    parser.add_argument("--poll-s", type=float, default=0.4)
    parser.add_argument("--traffic-light-layout", type=Path, default=None,
                        help="acceptance-only matcher layout for a derived world")
    parser.add_argument("--exit-selection-config", type=Path, default=None,
                        help="acceptance-only graph/start-profile configuration")
    parser.add_argument("--capture-dir", type=Path, default=None,
                        help="save real camera frames to this directory")
    parser.add_argument("--capture-interval-s", type=float, default=0.5)
    parser.add_argument("--allow-plan-only", action="store_true",
                        help="acceptance bootstrap: allow plan_executable coverage "
                             "targets; recorded and never used by the normal launcher")
    parser.add_argument("--dry-run", action="store_true")
    args = parser.parse_args(argv)
    criteria = json.loads(Path(args.criteria).read_text(encoding="utf-8"))
    if args.scenario not in criteria["scenarios"]:
        raise KeyError(f"scenario {args.scenario!r} is not in {args.criteria}")
    spec = criteria["scenarios"][args.scenario]
    output = Path(args.output).resolve()
    if output.exists() and any(output.iterdir()):
        raise FileExistsError(f"{output} is not empty; use a fresh run directory")
    output.mkdir(parents=True, exist_ok=True)
    record = build_record(args, spec)
    frames_path = Path(record["launch"]["frames_path"])
    request_path = Path(record["launch"]["request_path"])
    crash_log = output / "controller_crash.log"
    environment = launcher.build_environment()
    if args.traffic_light_layout is not None:
        environment["CITY_TRAFFIC_LAYOUT"] = str(
            Path(args.traffic_light_layout).resolve())
    else:
        # The derived world declares its matcher layout in its meta.  A run on the normal
        # demo world therefore uses the same heads the world actually contains, without a
        # hand-set override.
        world_layout = launcher.world_layout(Path(args.world).resolve())
        if world_layout is not None:
            environment["CITY_TRAFFIC_LAYOUT"] = str(world_layout)
    if args.exit_selection_config is not None:
        environment["GROUP2_EXIT_SELECTION_CONFIG"] = str(
            Path(args.exit_selection_config).resolve())
    if args.capture_dir is not None:
        environment["GROUP2_CAMERA_CAPTURE_DIR"] = str(
            Path(args.capture_dir).resolve())
        environment["GROUP2_CAMERA_CAPTURE_INTERVAL_S"] = str(
            float(args.capture_interval_s))
    if args.allow_plan_only:
        # The runtime requires both switches for the isolated plan-only
        # exploration path.  No occupancy fault is requested, so the other
        # test-only behaviour stays at its default.
        environment["GROUP2_VISION_NAV_TEST_FAULTS"] = "1"
        environment["GROUP2_VISION_NAV_ALLOW_PLAN_ONLY"] = "1"
    environment.update({
        "GROUP2_FRAME_TRACE": str(frames_path),
        "GROUP2_VISION_NAV_REQUEST": str(request_path),
        "GROUP2_CRASH_LOG": str(crash_log),
        "LANE_CHANGE_RUN_ID": args.run_id,
        "GROUP2_VISION_NAV_START_PROFILE": record["start_profile"],
    })
    # Explicit scenario faults (parking observation only).  The normal launcher
    # strips them; a scenario that requests one records it in env_subset.
    environment.update({str(key): str(value)
                        for key, value in (spec.get("faults") or {}).items()})
    record["launch"]["env_subset"] = {
        key: value for key, value in environment.items()
        if key.startswith(("GROUP2_", "LANE_CHANGE_", "CITY_"))}
    layout_env = environment.get("CITY_TRAFFIC_LAYOUT")
    record["signal_layout"] = (
        file_record(os.path.relpath(Path(layout_env).resolve(), ROOT))
        if layout_env else None)
    print(f"[run] {args.run_id} scenario={args.scenario} "
          f"destination={spec.get('destination_id')} "
          f"commit={record['candidate_commit'][:12]} -> {output}", flush=True)
    if args.dry_run:
        print(json.dumps(record, indent=2))
        return 0
    if record["source_clean"] is not True:
        raise RuntimeError("tracked source is not clean; commit the candidate before running")
    (output / "run_record.json").write_text(json.dumps(record, indent=2) + "\n",
                                            encoding="utf-8")
    lock = WorkstationLock(issue=49, run_id=args.run_id,
                           launcher="run_vision_navigation_acceptance")
    try:
        lock.acquire()
    except WorkstationBusy as error:
        result = {"schema": "vision_navigation_run_result/v1", "run_id": args.run_id,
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
    process = subprocess.Popen(record["launch"]["argv"], cwd=record["launch"]["cwd"],
                               env=environment, stdout=stdout_handle, stderr=stderr_handle)
    requests_written: list[str] = []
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
        result = {"schema": "vision_navigation_run_result/v1", "run_id": args.run_id,
                  "scenario": args.scenario, "exit_code": process.returncode,
                  "monitor_reason": "no frames.jsonl produced", "records": 0,
                  "source_unchanged": True}
        (output / "run_result.json").write_text(json.dumps(result, indent=2) + "\n",
                                                encoding="utf-8")
        print(json.dumps(result, indent=2))
        return 1
    action_plan = []
    if spec.get("request_at_s") is not None:
        action_plan.append((float(spec["request_at_s"]), "navigate",
                            spec.get("destination_id")))
    if args.scenario in ("stop", "parking_stop"):
        action_plan.append((float(spec["stop_at_s"]), "stop", None))
        action_plan.append((float(spec["late_go_at_s"]), "navigate", "C2_STRAIGHT"))
    try:
        with frames_path.open("r", encoding="utf-8", errors="replace") as handle:
            while True:
                if process.poll() is not None:
                    # Drain the last buffered rows before deciding why the
                    # process ended.  Webots can exit on the same poll in which
                    # the controller wrote PARKED; reporting a bare process
                    # exit there loses a real completion.
                    new_rows, buffer = read_new_rows(handle, buffer)
                    rows.extend(new_rows)
                    done, reason, _t, _state_name = completion_evidence(
                        rows, args.scenario, criteria, spec, requests_written)
                    monitor_reason = (reason if done
                                      else f"webots exited {process.returncode}")
                    break
                time.sleep(args.poll_s)
                new_rows, buffer = read_new_rows(handle, buffer)
                rows.extend(new_rows)
                if rows:
                    now = float(rows[-1].get("t", 0.0))
                    while action_plan and now >= action_plan[0][0]:
                        _at, action, destination = action_plan.pop(0)
                        request_id = f"{args.run_id}-{action}-{len(requests_written) + 1}"
                        _write_request(request_path, request_id, action, destination)
                        requests_written.append(request_id)
                        print(f"[run] request {action} {destination} at {now:.2f} s",
                              flush=True)
                # The terminal state wins over the wall/sim guards: a run that
                # reached PARKED on this sample is a parked run even if the same
                # read also crossed the wall or sim limit.
                done, reason = scenario_done(rows, args.scenario, criteria, spec,
                                             requests_written)
                if done:
                    monitor_reason = reason
                    kill_tree(process)
                    break
                if time.time() - started > args.timeout_s:
                    monitor_reason = "wall timeout"
                    kill_tree(process)
                    break
                if rows and float(rows[-1].get("t", 0.0)) > float(spec["max_sim_s"]):
                    monitor_reason = "sim time limit"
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
    controller_crash = crash_log.is_file()
    resolved = resolve_run_completion(
        final_rows, scenario=args.scenario, criteria=criteria, spec=spec,
        requests_written=requests_written, run_id=args.run_id,
        monitor_reason=monitor_reason, source_unchanged=source_unchanged,
        controller_crash=controller_crash)
    monitor_reason = resolved["monitor_reason"]
    passed = resolved["passed"]
    completion = resolved["completion"]
    result = {
        "schema": "vision_navigation_run_result/v1",
        "run_id": args.run_id,
        "scenario": args.scenario,
        "destination_id": spec.get("destination_id"),
        "exit_code": process.returncode,
        "monitor_reason": monitor_reason,
        "wall_duration_s": round(time.time() - started, 3),
        "records": len(final_rows),
        "t_first": final_rows[0].get("t") if final_rows else None,
        "t_last": final_rows[-1].get("t") if final_rows else None,
        "requests_written": requests_written,
        "controller_crash": controller_crash,
        "lock_events": lock.events,
        "frames_path": str(frames_path),
        "post_files": post_files,
        "source_unchanged": source_unchanged,
        "completion": completion,
        "passed": passed,
    }
    (output / "run_result.json").write_text(json.dumps(result, indent=2) + "\n",
                                            encoding="utf-8")
    print(json.dumps(result, indent=2))
    return 0 if passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
