"""Phase 2 oracle: A1-A4 from the run's own trace, plus the gap/speed plot.

Adapted from docs/issue29-evidence/issue29-round4-20261023-d1/approach_oracle.py.
Truth is the ego pose of every trace row and the actor pose of the scenario,
cross-checked against the Supervisor truth stream. The actor is a
physics_solid_stationary body, so its collidable rear face is 2.1 m behind the
node origin and the ego front overhang is 3.6775 m.

Criteria are the ones pre-registered in PHASE2_PREREGISTRATION.md:

A1  some cycle with ego speed >= 7.0 m/s and true bumper gap >= 15.0 m
A2  minimum bumper gap > 0 (no contact)
A3  after >= 1 s of speed < 0.05 m/s, the bumper gap >= 2.0 m and no restart
A4  every cycle with bumper gap <= 40.0 m has curvature_mps >= 8.0
"""
from __future__ import annotations

import argparse
import json
import math
import pathlib
import re
import sys

ROOT = pathlib.Path(__file__).resolve().parents[3]
WORLD = ROOT / "examples" / "webots_demo" / "worlds" / "group2_city_demo.wbt"
DEF_PATTERN = re.compile(r"DEF (GRID_PARKED_\d+) (\w+) \{")

FOOTPRINTS = {
    "ToyotaPriusSimple": (-0.70, 3.50, 0.90),
    "TeslaModel3Simple": (-0.88, 3.62, 0.90),
    "LincolnMKZSimple": (-1.024, 3.904, 0.90),
    "RangeRoverSportSVRSimple": (-1.008, 3.508, 0.90),
    "CitroenCZeroSimple": (-0.40, 2.90, 0.70),
}
PHYSICS_SOLID_FOOTPRINT = (-2.1, 2.1, 0.9)
FRONT_OVERHANG_M = 3.6775
STOP_GAP_MIN_M = 2.0
A1_SPEED_MPS = 7.0
A1_GAP_M = 15.0
A3_SPEED_MPS = 0.05
A3_HOLD_S = 1.0
A4_WINDOW_GAP_M = 40.0
A4_CURVATURE_MPS = 8.0


def actor_proto(actor_id: str) -> str:
    text = WORLD.read_text(encoding="utf-8", errors="replace")
    for match in DEF_PATTERN.finditer(text):
        if match.group(1) == actor_id:
            return match.group(2)
    raise SystemExit(f"{actor_id} is not a DEF node of the world")


def bumper_gap(row, actor_xy, footprint) -> dict:
    rear, _front, _half = footprint
    heading = float(row["ego_heading_rad"])
    dx = actor_xy[0] - float(row["ego_position_xy_m"][0])
    dy = actor_xy[1] - float(row["ego_position_xy_m"][1])
    c, s = math.cos(heading), math.sin(heading)
    forward = dx * c + dy * s
    lateral = -dx * s + dy * c
    return {
        "along_to_actor_origin_m": forward,
        "lateral_m": lateral,
        "rear_face_m": forward + rear,
        "bumper_gap_m": forward + rear - FRONT_OVERHANG_M,
        "ego_heading_rad": heading,
    }


def read_actor_truth(packets_path, actor_id):
    first = last = None
    count = 0
    with pathlib.Path(packets_path).open(encoding="utf-8") as handle:
        for line in handle:
            line = line.strip()
            if not line:
                continue
            packet = json.loads(line)
            payload = packet.get("payload") or {}
            entry = next((item for item in payload.get("actors", ())
                          if item.get("def") == actor_id), None)
            if entry is None:
                continue
            pose = {"time_s": float(packet["simulation_time_s"]),
                    "x_m": float(entry["x_m"]), "y_m": float(entry["y_m"]),
                    "yaw_rad": float(entry["yaw_rad"])}
            if first is None:
                first = pose
            last = pose
            count += 1
    if first is None:
        return None
    return {"samples": count, "first": first, "last": last,
            "position_drift_m": math.hypot(last["x_m"] - first["x_m"],
                                           last["y_m"] - first["y_m"])}


def evaluate(trace_path, scenario_path, packets_path=None) -> dict:
    scenario = json.loads(pathlib.Path(scenario_path).read_text(encoding="utf-8"))
    actor = scenario["actors"][0]
    actor_xy = (float(actor["position"]["x_m"]), float(actor["position"]["y_m"]))
    proto = actor_proto(actor["def"])
    control_mode = actor.get("control_mode", "parked_proto")
    if control_mode.startswith("physics_solid"):
        footprint = PHYSICS_SOLID_FOOTPRINT
        footprint_source = "imported 4.2 x 1.8 m physics Solid box"
    else:
        footprint = FOOTPRINTS[proto]
        footprint_source = "parked PROTO collision box"

    samples = []
    with pathlib.Path(trace_path).open(encoding="utf-8") as handle:
        for line in handle:
            line = line.strip()
            if not line:
                continue
            row = json.loads(line)
            geometry = bumper_gap(row, actor_xy, footprint)
            sources = row.get("speed_limit_sources") or {}
            samples.append({
                "simulation_time_s": float(row["simulation_time_s"]),
                "obstacles_mps": sources.get("obstacles_mps"),
                "curvature_mps": sources.get("curvature_mps"),
                "target_speed_mps": float(row.get("target_speed_mps") or 0.0),
                "ego_speed_mps": float(row.get("ego_speed_mps") or 0.0),
                "final_gate_result": row.get("final_gate_result"),
                "completion_feedback": row.get("completion_feedback"),
                "lane_change_phase": row.get("lane_change_phase"),
                **geometry,
            })

    minimum = min(samples, key=lambda item: item["bumper_gap_m"])
    a1_cycles = [item for item in samples
                 if item["ego_speed_mps"] >= A1_SPEED_MPS
                 and item["bumper_gap_m"] >= A1_GAP_M]
    approach = [item for item in samples if item["bumper_gap_m"] <= A4_WINDOW_GAP_M]
    curvature_missing = [item for item in approach if item["curvature_mps"] is None]
    curvature_low = [item for item in approach
                     if item["curvature_mps"] is not None
                     and float(item["curvature_mps"]) < A4_CURVATURE_MPS]

    standstill = None
    for index, item in enumerate(samples):
        if item["ego_speed_mps"] >= A3_SPEED_MPS:
            continue
        window = [later for later in samples[index:]
                  if later["simulation_time_s"] - item["simulation_time_s"] >= A3_HOLD_S]
        if not window:
            break
        if all(later["ego_speed_mps"] < A3_SPEED_MPS for later in window):
            standstill = item
            break
    restart = (None if standstill is None else
               max(samples[samples.index(standstill):],
                   key=lambda later: later["ego_speed_mps"]))
    tail = samples[-20:]
    final_gap = sum(item["bumper_gap_m"] for item in tail) / len(tail)

    verdicts = {
        "A1_speed_at_gap": bool(a1_cycles),
        "A2_no_contact": minimum["bumper_gap_m"] > 0.0,
        "A3_stopped_gap_and_no_restart": (
            standstill is not None
            and final_gap >= STOP_GAP_MIN_M
            and restart is not None
            and restart["ego_speed_mps"] < A3_SPEED_MPS),
        "A4_curvature_in_approach": (
            bool(approach) and not curvature_missing and not curvature_low),
    }
    report = {
        "trace": str(trace_path),
        "scenario": str(scenario_path),
        "actor": {
            "id": actor["def"], "proto": proto, "control_mode": actor["control_mode"],
            "truth_xy_m": list(actor_xy),
            "footprint_m": {"rear": footprint[0], "front": footprint[1],
                            "half_width": footprint[2]},
            "footprint_source": footprint_source,
        },
        "cycles": len(samples),
        "last_time_s": samples[-1]["simulation_time_s"],
        "minimum_bumper_gap_m": minimum["bumper_gap_m"],
        "minimum_gap_at_s": minimum["simulation_time_s"],
        "final_gap_m": final_gap,
        "standstill_at_s": None if standstill is None else standstill["simulation_time_s"],
        "max_speed_after_standstill_mps": None if restart is None else restart["ego_speed_mps"],
        "max_ego_speed_mps": max(item["ego_speed_mps"] for item in samples),
        "a1_cycle_count": len(a1_cycles),
        "a1_best": max(a1_cycles, key=lambda item: item["bumper_gap_m"]) if a1_cycles else None,
        "approach_cycles": len(approach),
        "curvature_min_mps": None if not approach else min(
            (float(item["curvature_mps"]) for item in approach
             if item["curvature_mps"] is not None), default=None),
        "curvature_missing_cycles": len(curvature_missing),
        "curvature_low_cycles": len(curvature_low),
        "verdicts": verdicts,
        "all_verdicts_pass": all(verdicts.values()),
        "samples": samples,
    }
    if packets_path:
        report["actor_truth"] = read_actor_truth(packets_path, actor["def"])
    return report


def plot(report, out_path) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    samples = report["samples"]
    times = [item["simulation_time_s"] for item in samples]
    gaps = [item["bumper_gap_m"] for item in samples]
    speeds = [item["ego_speed_mps"] for item in samples]
    obstacles = [float("nan") if item["obstacles_mps"] is None else item["obstacles_mps"]
                 for item in samples]

    figure, (top, bottom) = plt.subplots(2, 1, figsize=(10, 7), sharex=True)
    top.plot(times, gaps, label="true bumper gap", color="#1f77b4")
    top.axhline(0.0, color="#d62728", linewidth=1, label="contact")
    top.axhline(STOP_GAP_MIN_M, color="#ff7f0e", linewidth=1, linestyle="--",
                label="A3 floor (2.0 m)")
    top.set_ylabel("bumper gap [m]")
    top.grid(True, alpha=0.3)

    bottom.plot(times, speeds, label="ego speed", color="#2ca02c")
    bottom.plot(times, obstacles, label="obstacles_mps", color="#9467bd", alpha=0.7)
    bottom.axhline(A1_SPEED_MPS, color="#17becf", linewidth=1, linestyle=":",
                   label="A1 speed (7.0 m/s)")
    bottom.set_ylabel("speed [m/s]")
    bottom.set_xlabel("simulation time [s]")
    bottom.grid(True, alpha=0.3)

    top.legend(loc="upper right", fontsize=8)
    bottom.legend(loc="upper right", fontsize=8)
    top.set_title("issue31 round 2 - straight 8 m/s approach")
    figure.tight_layout()
    figure.savefig(out_path, dpi=130)
    plt.close(figure)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--trace", required=True)
    parser.add_argument("--scenario", required=True)
    parser.add_argument("--packets", default=None)
    parser.add_argument("--out", required=True)
    parser.add_argument("--plot", default=None)
    args = parser.parse_args(argv)
    report = evaluate(args.trace, args.scenario, args.packets)
    pathlib.Path(args.out).write_text(json.dumps(report, indent=1) + "\n",
                                      encoding="utf-8", newline="\n")
    if args.plot:
        plot(report, args.plot)
    print(json.dumps({key: value for key, value in report.items() if key != "samples"},
                     indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
