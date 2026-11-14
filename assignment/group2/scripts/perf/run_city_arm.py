"""Run one production city RTF arm and keep everything needed to trust it.

One run = one Webots batch launch of a private copy of
examples/webots_demo/worlds/group2_city_demo.wbt with the ego moved to the
normal_F_left start pose. Nothing in the repository is modified and no test
switch is set: LANE_CHANGE_TEST_MODE is explicitly removed, so the run uses the
production wiring the demonstration uses.

The child environment is built from an operating-system allowlist and from the
arm's own switches, so a variable left over in the caller's shell cannot make
one arm faster than the other. The same script runs both arms; the only thing
that differs is which commit the repository is checked out at.

Measurement: every controller step is timed by the project's own step profiler
(GROUP2_PROFILE_STEPS=1), which flushes a window summary every 25 steps with the
simulated interval it covers and the wall time it took. Because a control step
blocks inside driver.step(), its wall time includes the simulator's physics and
render work, so a window's sim_time_end - sim_time_start over its wall total is
the real throughput of that interval. The interval RTF used by the A/B is
computed from two windows, never as a mean of per-window ratios.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import subprocess
import sys
import threading
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
WEBOTS_HOME = Path("D:/Apps/Webots")
WEBOTS_EXE = WEBOTS_HOME / "msys64" / "mingw64" / "bin" / "webots.exe"
PYTHON = Path(r"C:\Users\ziyan\miniforge3\envs\elec5308\python.exe")

# The lane-change performance arm needs the authored grid world (the truth
# supervisor and the navigation_guidance mode); that map is preserved under
# worlds/legacy. The promoted worlds/group2_city_demo.wbt is the demo entry.
CITY_WORLD_REL = Path("examples/webots_demo/worlds/group2_city_demo_baseline.wbt")
TEXTURE_DIR_REL = Path("examples/webots_demo/textures")
DESTINATION_ID = "EXIT_G_V_B_4_5"

#: The start pose of the authoritative normal_F_left acceptance case
#: (verify_issue21_scenario._run_case(normal_F_left).start). It is reproduced in
#: the private world copy so both arms drive the same road from the same place.
NORMAL_F_LEFT_START = {
    "x_m": -151.75,
    "y_m": -121.0571,
    "z_m": 0.65,
    "heading_rad": 1.570796,
}

#: Files whose bytes decide what the run measured.
CONTROLLER_RELS = (
    Path("examples/webots_demo/controllers/group2_demo/group2_demo.py"),
    Path("examples/webots_demo/controllers/lane_change_truth/lane_change_truth.py"),
    Path("examples/webots_demo/controllers/city_traffic_lights/city_traffic_lights.py"),
    Path("src/group2_autonomy/perception/multitask_road.py"),
    Path("src/group2_autonomy/perception/lane_backend.py"),
)
WEIGHT_RELS = (
    Path("checkpoints/road_perception/inference_fp32.pt"),
    Path("checkpoints/lane_segmentation/best_model.pt"),
    Path("data/gtsrb/traffic_sign_cnn.pt"),
    Path("yolo26n.pt"),
)

#: Operating-system variables a child needs; nothing with an experiment prefix.
OS_ENV_ALLOWLIST = (
    "SystemRoot", "SystemDrive", "windir", "COMSPEC", "PATHEXT", "PATH",
    "TEMP", "TMP", "USERPROFILE", "HOMEDRIVE", "HOMEPATH", "APPDATA",
    "LOCALAPPDATA", "PROGRAMDATA", "PROGRAMFILES", "PROGRAMFILES(X86)",
    "NUMBER_OF_PROCESSORS", "PROCESSOR_ARCHITECTURE", "PROCESSOR_IDENTIFIER",
    "USERNAME", "USERDOMAIN", "COMPUTERNAME", "OS", "PUBLIC",
)

PROFILE_LABEL = "group2_demo"
PROFILE_STEM = "profile_" + PROFILE_LABEL + "_steps.jsonl"


class RunError(RuntimeError):
    """A run that cannot be started or cannot be trusted."""


def _webots_version() -> str | None:
    """Return the release string shipped with the installed Webots, if any."""
    for candidate in (WEBOTS_HOME / "release.txt", WEBOTS_HOME / "resources" / "release.txt"):
        try:
            text = candidate.read_text(encoding="utf-8", errors="replace").strip()
        except OSError:
            continue
        if text:
            return text.splitlines()[0]
    return None


def host_snapshot() -> dict:
    """Record what else was running: the A/B is only valid on a quiet host."""
    try:
        completed = subprocess.run(
            ["tasklist", "/FO", "CSV", "/NH"], capture_output=True, text=True,
            encoding="utf-8", errors="replace", check=False,
        )
        rows = [line for line in completed.stdout.splitlines() if line.strip()]
    except OSError:
        rows = []
    busy = []
    for row in rows:
        parts = row.split('","')
        if len(parts) < 5:
            continue
        name = parts[0].strip('"')
        if name.lower() in ("python.exe", "webots-bin.exe", "webots.exe") or "python" in name.lower():
            busy.append(name)
    return {
        "logical_cpus": os.cpu_count(),
        "python_like_processes": sorted(busy),
        "webots_processes": [name for name in busy if "webots" in name.lower()],
    }


def sha256_file(path: Path) -> str:
    """Return the SHA-256 of one file, or a marker when it is absent."""
    digest = hashlib.sha256()
    try:
        with path.open("rb") as handle:
            for block in iter(lambda: handle.read(1 << 20), b""):
                digest.update(block)
    except OSError as error:
        return "unavailable: " + type(error).__name__
    return digest.hexdigest()


def git_state(repo: Path) -> dict:
    """Return the commit, branch and tracked modifications of the tree."""
    def run(*args: str) -> str:
        completed = subprocess.run(
            ["git", *args], cwd=str(repo), capture_output=True, text=True,
            encoding="utf-8", errors="replace", check=False,
        )
        return completed.stdout.strip()

    dirty = [line for line in run("status", "--porcelain", "--untracked-files=no").splitlines()
             if line.strip()]
    return {
        "head": run("rev-parse", "HEAD"),
        "branch": run("rev-parse", "--abbrev-ref", "HEAD"),
        "describe": run("describe", "--always", "--dirty"),
        "tracked_modifications": dirty,
        "clean_tracked_tree": not dirty,
    }


def _replace_ego_pose(lines: list[str]) -> tuple[list[str], list[dict]]:
    """Move the ego to the shared start pose inside a private world copy."""
    start = next((index for index, line in enumerate(lines)
                  if line.startswith("DEF EGO_GROUP2_RED_CAR ")), None)
    if start is None:
        raise RunError("ego DEF not found in the city world")
    translation_index = next((index for index in range(start, len(lines))
                              if lines[index].startswith("  translation ")), None)
    rotation_index = next((index for index in range(start, len(lines))
                           if lines[index].startswith("  rotation ")), None)
    if translation_index is None or rotation_index is None:
        raise RunError("ego pose fields not found in the city world")
    edits = []
    replacements = {
        translation_index: (
            "  translation " + " ".join(repr(NORMAL_F_LEFT_START[key])
                                        for key in ("x_m", "y_m", "z_m")) + "\n"
        ),
        rotation_index: (
            "  rotation 0 0 1 " + repr(NORMAL_F_LEFT_START["heading_rad"]) + "\n"
        ),
    }
    for index, replacement in replacements.items():
        edits.append({"line": index + 1, "before": lines[index].rstrip("\n"),
                      "after": replacement.rstrip("\n")})
        lines[index] = replacement
    return lines, edits


def _link_directory(link: Path, target: Path) -> str:
    """Expose one repository directory inside the run project.

    Webots resolves a world's controllers from the directory that contains the
    world's worlds folder, so the private world copy needs a project around it.
    The controller code computes its own repository paths from __file__ with
    Path.resolve(), and a junction resolves to the real repository path, so the
    controllers run exactly the files this commit tracks. Nothing is copied and
    nothing can drift between the two arms.
    """
    if link.exists():
        return "kept"
    completed = subprocess.run(["cmd", "/c", "mklink", "/J", str(link), str(target)],
                               capture_output=True, text=True, check=False)
    if completed.returncode != 0:
        raise RunError("cannot expose " + str(target) + " as " + str(link) + ": "
                       + completed.stderr.strip())
    return "junction -> " + str(target)


def prepare_project(repo: Path, run_dir: Path) -> tuple[dict, dict]:
    """Write the private world copy and build the project around it."""
    source = repo / CITY_WORLD_REL
    text = source.read_text(encoding="utf-8")
    lines, edits = _replace_ego_pose(text.splitlines(keepends=True))
    worlds = run_dir / "worlds"
    worlds.mkdir(parents=True, exist_ok=True)
    target = worlds / source.name
    target.write_text("".join(lines), encoding="utf-8", newline="\n")

    demo = repo / "examples" / "webots_demo"
    links = {}
    for name in ("controllers", "plugins", "textures"):
        origin = demo / name
        if origin.is_dir():
            links[name] = _link_directory(run_dir / name, origin)
    textures = []
    for match in sorted({line.split('"')[1] for line in lines
                          if '"../textures/' in line}):
        relative = match.replace("../textures/", "")
        origin = demo / "textures" / relative
        if not origin.is_file():
            raise RunError("world references a missing texture: " + str(relative))
        textures.append({"file": relative, "sha256": sha256_file(origin)})
    world = {
        "source": str(source.relative_to(repo)),
        "source_sha256": sha256_file(source),
        "copy": str(target),
        "copy_sha256": sha256_file(target),
        "edits": edits,
        "textures": textures,
        "project_links": links,
        "start_pose": dict(NORMAL_F_LEFT_START),
    }
    return world, links


def arm_environment(repo: Path, run_dir: Path, *, arm: str, lane_amp: int,
                    sim_seconds: float, lane_trace: bool = False) -> dict:
    """Build the child environment from the allowlist plus this arm's switches."""
    env = {name: os.environ[name] for name in OS_ENV_ALLOWLIST if name in os.environ}
    env["WEBOTS_HOME"] = str(WEBOTS_HOME)
    env["PYTHONPATH"] = str(repo / "src")
    env["GROUP2_ACCELERATOR"] = "auto"
    env["GROUP2_TRAFFIC_DEBUG"] = "0"
    env["GROUP2_PROFILE_STEPS"] = "1"
    env["GROUP2_PROFILE_DIR"] = str(run_dir)
    # One window is 25 control steps = 0.25 s of simulated time at 10 ms.
    env["GROUP2_PROFILE_WINDOW"] = "25"
    env["LANE_CHANGE_NAV_RUNTIME_DIR"] = str(run_dir / "navigation")
    env["LANE_CHANGE_RUN_ID"] = run_dir.name
    env["LANE_CHANGE_SCENARIO_ID"] = "perf-" + arm
    # The only per-step telemetry this project offers in a production run; it is
    # identical in both arms and is what the speed and mileage checks read.
    env["ELEC5308_SCORING_TRACE"] = str(run_dir / "ego_telemetry.jsonl")
    # An absolute model path: the controller working directory is not the repo.
    env["ELEC5308_YOLO_MODEL"] = str((repo / "yolo26n.pt").resolve())
    if lane_amp:
        env["GROUP2_LANE_AMP"] = "1"
    if lane_trace:
        # Per-step lane-change trace: it carries packet_age_s, which is the only
        # observable form of the 0.15 s truth freshness contract. Only behaviour
        # runs enable it; every RTF run keeps it off.
        env["LANE_CHANGE_TRACE_PATH"] = str(run_dir / "lane_change_trace.jsonl")
    else:
        env.pop("LANE_CHANGE_TRACE_PATH", None)
    # Everything below must NOT exist in either arm.
    for name in ("LANE_CHANGE_TEST_MODE", "LANE_CHANGE_SCENARIO_CONFIG",
                 "LANE_CHANGE_TEST_FAULT_CONFIG", "LANE_CHANGE_TEST_SPEED_MPS",
                 "GROUP2_TRUTH_MONITOR",
                 "ELEC5308_RECORD_DIR", "GROUP2_LANE_PRECISION", "GROUP2_YOLO_HALF",
                 "GROUP2_INFERENCE_THREADS", "GROUP2_PREVIEW",
                 "ELEC5308_YOLO_MODEL"):
        env.pop(name, None)
    return env


def _last_window(profile_path: Path) -> dict | None:
    """Return the most recent complete window record, or None."""
    try:
        text = profile_path.read_text(encoding="utf-8", errors="replace")
    except OSError:
        return None
    for line in reversed(text.splitlines()):
        line = line.strip()
        if not line:
            continue
        try:
            record = json.loads(line)
        except ValueError:
            continue
        if isinstance(record, dict):
            return record
    return None


def _running_webots() -> list[str]:
    """Return any running Webots processes: a second instance would skew a run."""
    try:
        completed = subprocess.run(
            ["tasklist", "/FI", "IMAGENAME eq webots.exe", "/NH"],
            capture_output=True, text=True, encoding="utf-8", errors="replace",
            check=False,
        )
    except OSError:
        return []
    return [line for line in completed.stdout.splitlines() if "webots" in line.lower()]


def _kill_tree(process: subprocess.Popen) -> None:
    """Kill the launcher and the Webots process it started, on Windows."""
    subprocess.run(["taskkill", "/PID", str(process.pid), "/T", "/F"],
                   capture_output=True, text=True, check=False)
    try:
        process.kill()
    except OSError:
        pass


def _write_request(navigation_dir: Path, request: dict) -> None:
    navigation_dir.mkdir(parents=True, exist_ok=True)
    target = navigation_dir / "navigation_request.json"
    temporary = navigation_dir / ("." + target.name + ".tmp")
    temporary.write_text(json.dumps(request, indent=2), encoding="utf-8")
    temporary.replace(target)


class GpuClockSampler:
    """Sample the CUDA SM clock while a run is in flight."""

    def __init__(self, interval_s: float = 1.0) -> None:
        self.interval_s = interval_s
        self.samples: list[int] = []
        self.errors: list[str] = []
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._loop, daemon=True)

    def _sample(self) -> None:
        try:
            completed = subprocess.run(
                ["nvidia-smi", "--query-gpu=clocks.sm", "--format=csv,noheader,nounits"],
                capture_output=True, text=True, timeout=10, check=False,
            )
        except (OSError, subprocess.TimeoutExpired) as error:
            self.errors.append(type(error).__name__)
            return
        for line in completed.stdout.splitlines():
            line = line.strip()
            if line.isdigit():
                self.samples.append(int(line))

    def _loop(self) -> None:
        while not self._stop.is_set():
            self._sample()
            self._stop.wait(self.interval_s)

    def start(self) -> None:
        self._thread.start()

    def stop(self) -> dict:
        self._stop.set()
        self._thread.join(timeout=5.0)
        ordered = sorted(self.samples)
        if not ordered:
            return {"samples": [], "median_mhz": None, "min_mhz": None,
                    "max_mhz": None, "errors": self.errors}
        middle = len(ordered) // 2
        median = (ordered[middle] if len(ordered) % 2
                  else (ordered[middle - 1] + ordered[middle]) / 2)
        return {"samples": ordered, "median_mhz": median,
                "min_mhz": ordered[0], "max_mhz": ordered[-1], "errors": self.errors}


def interval_rtf(profile_path: Path, *, start_s: float, stop_s: float) -> dict | None:
    """Return the interval RTF between the two named simulated windows.

    t1 is the first window whose simulated interval reaches start_s and t2 is
    the last window that starts before stop_s. The ratio is one interval, not a
    mean of per-window ratios: simulated time spanned over wall time spent.
    """
    try:
        text = profile_path.read_text(encoding="utf-8", errors="replace")
    except OSError:
        return None
    windows = []
    for line in text.splitlines():
        line = line.strip()
        if not line:
            continue
        try:
            record = json.loads(line)
        except ValueError:
            continue
        if not isinstance(record, dict):
            continue
        start = record.get("sim_time_start_s")
        end = record.get("sim_time_end_s")
        wall = record.get("wall_total_s")
        if not all(isinstance(value, (int, float)) and math.isfinite(value)
                   for value in (start, end, wall)):
            continue
        if wall <= 0.0:
            continue
        windows.append((float(start), float(end), float(wall), int(record.get("window_index", -1))))
    first = next((index for index, window in enumerate(windows)
                  if window[1] >= start_s), None)
    last = None
    for index in range(len(windows) - 1, -1, -1):
        if windows[index][0] <= stop_s:
            last = index
            break
    if first is None or last is None or last <= first:
        return None
    span_sim = windows[last][1] - windows[first][0]
    span_wall = sum(window[2] for window in windows[first:last + 1])
    if span_wall <= 0.0:
        return None
    return {
        "rtf": span_sim / span_wall,
        "sim_span_s": span_sim,
        "wall_span_s": span_wall,
        "first_window_index": windows[first][3],
        "last_window_index": windows[last][3],
        "windows": last - first + 1,
        "t1_sim_end_s": windows[first][1],
        "t2_sim_start_s": windows[last][0],
        "t2_sim_end_s": windows[last][1],
    }


def _telemetry_summary(path: Path) -> dict:
    """Read the per-step ego trace: speed share, mileage and hard stops."""
    rows = []
    try:
        with path.open("r", encoding="utf-8", errors="replace") as handle:
            for line in handle:
                line = line.strip()
                if not line:
                    continue
                try:
                    rows.append(json.loads(line))
                except ValueError:
                    continue
    except OSError:
        return {"available": False}
    if not rows:
        return {"available": False, "rows": 0}
    first = rows[0].get("timestamp")
    samples = [row for row in rows
               if isinstance(row.get("speed_mps"), (int, float))
               and isinstance(row.get("position_m"), list)]
    if not samples:
        return {"available": False, "rows": len(rows)}
    mileage = 0.0
    previous = samples[0]["position_m"]
    for row in samples[1:]:
        here = row["position_m"]
        mileage += ((here[0] - previous[0]) ** 2 + (here[1] - previous[1]) ** 2) ** 0.5
        previous = here
    # 1 Hz diagnostic: one sample per whole simulated second.
    hourly = {}
    for row in samples:
        bucket = int(float(row["timestamp"]))
        hourly[bucket] = row
    ordered = [hourly[key] for key in sorted(hourly)]
    moving = [row for row in ordered if float(row["speed_mps"]) > 1.0]
    hard_stops = sum(1 for row in ordered
                     if float(row["speed_mps"]) < 0.2 and float(row.get("target_speed_mps", 1.0)) > 1.0)
    start_moving = moving[0]["timestamp"] if moving else None
    window = [row for row in ordered
              if start_moving is not None and float(row["timestamp"]) >= float(start_moving)]
    share = (sum(1 for row in window if float(row["speed_mps"]) > 1.0) / len(window)
             if window else 0.0)
    # The moving share is also reported over the driving window alone (first to
    # last 1 Hz sample above 1 m/s), because a finished route ends parked.
    moving_samples = [float(row['timestamp']) for row in ordered
                      if float(row['speed_mps']) > 1.0]
    driving_share = None
    if moving_samples:
        first_moving, last_moving = moving_samples[0], moving_samples[-1]
        driving = [row for row in ordered
                   if first_moving <= float(row['timestamp']) <= last_moving]
        driving_share = (sum(1 for row in driving if float(row['speed_mps']) > 1.0)
                         / len(driving) if driving else None)
    last = samples[-1]
    return {
        "available": True,
        "rows": len(rows),
        "samples_1hz": len(ordered),
        "first_timestamp_s": float(first) if isinstance(first, (int, float)) else None,
        "last_timestamp_s": float(last["timestamp"]),
        "mileage_m": mileage,
        "speed_above_1mps_share": share,
        "driving_moving_share": driving_share,
        "one_hz_samples_after_start": len(window),
        "hard_stop_samples": hard_stops,
        "max_speed_mps": max(float(row["speed_mps"]) for row in samples),
        "final_speed_mps": float(last["speed_mps"]),
        "final_target_speed_mps": (float(last["target_speed_mps"])
                                   if isinstance(last.get("target_speed_mps"), (int, float))
                                   else None),
        "final_position_m": last.get("position_m"),
    }


def run_arm(args: argparse.Namespace) -> dict:
    """Execute one arm and write its evidence into the run directory."""
    repo = Path(args.repo).resolve() if args.repo else REPO
    run_dir = Path(args.run_dir).resolve()
    if run_dir.exists():
        raise RunError("refusing to reuse an existing run directory: " + str(run_dir))
    if not WEBOTS_EXE.is_file():
        raise RunError("missing Webots executable: " + str(WEBOTS_EXE))
    if not PYTHON.is_file():
        raise RunError("missing interpreter: " + str(PYTHON))
    running = _running_webots()
    if running and not args.allow_running_webots:
        raise RunError("close every Webots instance first: " + "; ".join(running))

    run_dir.mkdir(parents=True)
    started_at = time.time()
    git_before = git_state(repo)
    world, _links = prepare_project(repo, run_dir)
    env = arm_environment(repo, run_dir, arm=args.arm, lane_amp=args.lane_amp,
                          sim_seconds=args.sim_seconds, lane_trace=args.lane_trace)
    meta = {
        "schema": 1,
        "arm": args.arm,
        "lane_amp": bool(args.lane_amp),
        "run_id": run_dir.name,
        "repo": str(repo),
        "git": git_before,
        "world": world,
        "controllers": {str(path): sha256_file(repo / path) for path in CONTROLLER_RELS},
        "weights": {str(path): sha256_file(repo / path) for path in WEIGHT_RELS},
        "webots_home": str(WEBOTS_HOME),
        "webots_exe": str(WEBOTS_EXE),
        "webots_version": _webots_version(),
        "python": str(PYTHON),
        "sim_seconds": args.sim_seconds,
        "destination_id": DESTINATION_ID,
        "environment": dict(sorted(env.items())),
        "started_at_unix": started_at,
        "host": host_snapshot(),
    }
    (run_dir / "meta.json").write_text(json.dumps(meta, indent=2), encoding="utf-8")

    command = [str(WEBOTS_EXE), "--batch", "--mode=fast", "--stdout", "--stderr",
               str(run_dir / "worlds" / Path(CITY_WORLD_REL).name)]
    clock = GpuClockSampler()
    clock.start()
    stdout_path = run_dir / "webots.stdout.log"
    stderr_path = run_dir / "webots.stderr.log"
    profile_path = run_dir / PROFILE_STEM
    route_path = run_dir / "navigation" / "current_route.json"
    request = {
        "request_id": "perf-" + run_dir.name,
        "action": "navigate",
        "destination_id": DESTINATION_ID,
    }
    events = []
    phases = {"request_written": False, "route_accepted": False,
              "stopped_by": None, "attempts": 0}
    started = time.perf_counter()
    exit_code = None
    with stdout_path.open("wb") as out, stderr_path.open("wb") as err:
        process = subprocess.Popen(command, cwd=str(run_dir), env=env,
                                   stdout=out, stderr=err)
        try:
            # Wait for the driver's first profiled window: that proves the
            # control loop is running, and therefore that the navigation advisor
            # already exists. A request that appears earlier would be marked as
            # seen and never executed.
            deadline = time.monotonic() + args.startup_timeout_s
            while time.monotonic() < deadline:
                if _last_window(profile_path) is not None:
                    break
                if process.poll() is not None:
                    raise RunError("Webots exited before the driver's first window")
                time.sleep(0.2)
            else:
                raise RunError("the driver never produced a profiled window")
            phases["request_written"] = True
            for attempt in range(1, 4):
                phases["attempts"] = attempt
                request["request_id"] = f"perf-{run_dir.name}-r{attempt}"
                _write_request(run_dir / "navigation", request)
                events.append({"event": "request_written", "attempt": attempt,
                               "request_id": request["request_id"],
                               "at_s": time.perf_counter() - started})
                route_deadline = time.monotonic() + args.route_timeout_s
                while time.monotonic() < route_deadline:
                    if route_path.is_file():
                        phases["route_accepted"] = True
                        break
                    if process.poll() is not None:
                        break
                    time.sleep(0.2)
                if phases["route_accepted"] or process.poll() is not None:
                    break
                # A newer request id is accepted even though the previous one
                # was consumed, so a lost first attempt is retryable.
            events.append({"event": "route_accepted" if phases["route_accepted"]
                           else "route_not_accepted",
                           "at_s": time.perf_counter() - started})

            wall_deadline = time.monotonic() + args.wall_timeout_s
            while process.poll() is None:
                window = _last_window(profile_path)
                if window is not None:
                    sim = window.get("sim_time_end_s")
                    if isinstance(sim, (int, float)) and float(sim) >= args.sim_seconds:
                        phases["stopped_by"] = "sim_time"
                        break
                if time.monotonic() > wall_deadline:
                    phases["stopped_by"] = "wall_timeout"
                    break
                time.sleep(0.25)
        finally:
            if phases["stopped_by"] is None and process.poll() is None:
                phases["stopped_by"] = "exception"
            _kill_tree(process)
            try:
                exit_code = process.wait(timeout=60)
            except subprocess.TimeoutExpired:
                exit_code = None
    wall_s = time.perf_counter() - started
    clocks = clock.stop()
    finished_at = time.time()

    report = {
        "schema": 1,
        "arm": args.arm,
        "lane_amp": bool(args.lane_amp),
        "run_id": run_dir.name,
        "command": command,
        "exit_code": exit_code,
        "killed_after_target_sim_time": (phases["stopped_by"] == "sim_time"),
        "phases": phases,
        "events": events,
        "wall_s": wall_s,
        "sim_seconds_target": args.sim_seconds,
        "request": request,
        "profile": str(profile_path),
        "rtf": interval_rtf(profile_path, start_s=args.rtf_start_s,
                            stop_s=args.rtf_stop_s),
        "telemetry": _telemetry_summary(run_dir / "ego_telemetry.jsonl"),
        "gpu_clock": clocks,
        "git_after": git_state(repo),
        "started_at_unix": started_at,
        "finished_at_unix": finished_at,
    }
    report["problems"] = validate(report, repo, git_before, world)
    (run_dir / "run.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
    meta["finished_at_unix"] = finished_at
    meta["wall_s"] = wall_s
    meta["gpu_clock"] = clocks
    (run_dir / "meta.json").write_text(json.dumps(meta, indent=2), encoding="utf-8")
    return report


def validate(report: dict, repo: Path, git_before: dict, world: dict) -> list[str]:
    """Return every reason this run cannot be trusted."""
    problems = []
    rtf = report["rtf"]
    if rtf is None:
        problems.append("no usable profile window in the measurement interval")
    if not report["phases"]["route_accepted"]:
        problems.append("the navigation route was never accepted")
    if report["phases"]["stopped_by"] != "sim_time":
        problems.append(
            f"stopped by {report['phases']['stopped_by']} instead of simulated time"
        )
    if report["git_after"]["head"] != git_before["head"]:
        problems.append("git HEAD changed during the run")
    if not git_before["clean_tracked_tree"]:
        problems.append("tracked files were modified before the run")
    if sha256_file(repo / CITY_WORLD_REL) != world["source_sha256"]:
        problems.append("the repository world changed during the run")
    telemetry = report["telemetry"]
    if not telemetry.get("available"):
        problems.append("the per-step ego telemetry is missing")
    return problems


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--arm", required=True,
                        choices=("BASE", "OPT", "OPT_AMP", "P1", "P2"))
    parser.add_argument("--run-dir", required=True)
    parser.add_argument("--repo", default=None)
    parser.add_argument("--sim-seconds", type=float, default=70.0)
    parser.add_argument("--rtf-start-s", type=float, default=8.0)
    parser.add_argument("--rtf-stop-s", type=float, default=68.0)
    parser.add_argument("--startup-timeout-s", type=float, default=900.0)
    parser.add_argument("--route-timeout-s", type=float, default=30.0)
    parser.add_argument("--wall-timeout-s", type=float, default=1200.0)
    parser.add_argument("--lane-amp", type=int, choices=(0, 1), default=0)
    parser.add_argument("--lane-trace", action="store_true",
                        help="write the per-step lane-change trace (behaviour runs only)")
    parser.add_argument("--allow-running-webots", action="store_true")
    args = parser.parse_args(argv)
    if args.arm == "OPT_AMP":
        args.lane_amp = 1
    try:
        report = run_arm(args)
    except RunError as error:
        print("run failed: " + str(error), file=sys.stderr)
        return 2
    summary = {
        "arm": report["arm"],
        "run_id": report["run_id"],
        "rtf": report["rtf"]["rtf"] if report["rtf"] else None,
        "wall_s": round(report["wall_s"], 1),
        "problems": report["problems"],
        "stopped_by": report["phases"]["stopped_by"],
    }
    print(json.dumps(summary, indent=2))
    return 0 if not report["problems"] else 5


if __name__ == "__main__":
    raise SystemExit(main())
