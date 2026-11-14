"""Round-4 approach oracle: A1-A4 from the run's own trace, plus the plot.

Judgement (pre-registered in ROUND4_ANALYSIS.md, written before the runs):

* A1 minimum bumper gap > 0                     (no contact)
* A2 final standstill gap >= 2.0 m
* A3 no release after the stop until the end    (the actor is stationary)
* A4 whether the lane change completed before the stop; recorded, not judged.

Truth is the ego pose of every trace row (position + per-row heading, the same
convention as round 3) and the actor pose from the scenario, cross-checked
against the Supervisor truth stream (publisher_packets.jsonl): the actor is a
physics_solid_stationary body, and its first/last packets are compared to prove
it did not move.

The footprint is the proto collision box from the round-3 oracle (Prius and
Tesla are both in the table); the ego front overhang is 3.6775 m.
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

#: The scenario runtime REPLACES a physics-backed actor with an imported Solid
#: whose collision Box is 4.2 x 1.8 x 1.25 m centred on the node origin
#: (lane_change_scenario_runtime._physics_solid_export). For a
#: physics_solid_stationary / _constant_velocity actor the collidable rear face
#: is therefore 2.1 m behind the pose, not the parked PROTO's 0.70 m.
PHYSICS_SOLID_FOOTPRINT = (-2.1, 2.1, 0.9)
FRONT_OVERHANG_M = 3.6775
STOP_GAP_MIN_M = 2.0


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
    rear_face = forward + rear
    return {
        "along_to_actor_origin_m": forward,
        "lateral_m": lateral,
        "rear_face_m": rear_face,
        "bumper_gap_m": rear_face - FRONT_OVERHANG_M,
        "ego_heading_rad": heading,
    }


def read_actor_truth(packets_path, actor_id):
    """First and last Supervisor pose of the actor, streamed from the packets."""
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
                "target_speed_mps": float(row.get("target_speed_mps") or 0.0),
                "ego_speed_mps": float(row.get("ego_speed_mps") or 0.0),
                "planner_state": row.get("planner_state"),
                "final_gate_result": row.get("final_gate_result"),
                "completion_feedback": row.get("completion_feedback"),
                "lidar_skipped_reason": (sources.get("range_fusion") or {}).get(
                    "skipped_reason"),
                **geometry,
            })

    minimum = min(samples, key=lambda item: item["bumper_gap_m"])
    stop = next((item for item in samples if item["obstacles_mps"] == 0.0), None)
    release = None
    if stop is not None:
        release = next((item for item in samples
                        if item["simulation_time_s"] > stop["simulation_time_s"]
                        and item["obstacles_mps"] is not None
                        and item["obstacles_mps"] > 0.0), None)
    completion = next((item for item in samples if item["completion_feedback"]), None)
    tail = samples[-20:]
    final_gap = sum(item["bumper_gap_m"] for item in tail) / len(tail)
    after_completion = [item for item in samples
                        if completion is None or item["simulation_time_s"] >= completion["simulation_time_s"]]
    before_stop = [item for item in after_completion
                   if stop is None or item["simulation_time_s"] <= stop["simulation_time_s"]]
    approach_peak = max((item["ego_speed_mps"] for item in before_stop), default=0.0)
    verdicts = {
        "A1_no_contact": minimum["bumper_gap_m"] > 0.0,
        "A2_final_gap_at_least_2m": final_gap >= STOP_GAP_MIN_M,
        "A3_stop_not_released": stop is not None and release is None,
    }
    report = {
        "trace": str(trace_path),
        "scenario": str(scenario_path),
        "actor": {
            "id": actor["def"],
            "proto": proto,
            "control_mode": actor["control_mode"],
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
        "first_stop": stop,
        "released_after_stop": release,
        "completion": completion,
        "A4_completed_before_stop": (completion is not None and stop is not None
                                     and completion["simulation_time_s"]
                                     <= stop["simulation_time_s"]),
        "approach_peak_speed_mps": approach_peak,
        "max_ego_speed_mps": max(item["ego_speed_mps"] for item in samples),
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
                label="A2 floor (2.0 m)")
    top.set_ylabel("bumper gap [m]")
    top.grid(True, alpha=0.3)

    bottom.plot(times, speeds, label="ego speed", color="#2ca02c")
    bottom.plot(times, obstacles, label="obstacles_mps", color="#9467bd", alpha=0.7)
    bottom.set_ylabel("speed [m/s]")
    bottom.set_xlabel("simulation time [s]")
    bottom.grid(True, alpha=0.3)

    completion = report.get("completion")
    if completion:
        for axis in (top, bottom):
            axis.axvline(completion["simulation_time_s"], color="#17becf",
                         linestyle=":", label="lane change completed")
    stop = report.get("first_stop")
    if stop:
        for axis in (top, bottom):
            axis.axvline(stop["simulation_time_s"], color="#7f7f7f",
                         linestyle="-.", label="first obstacles_mps == 0")
    top.legend(loc="upper right", fontsize=8)
    bottom.legend(loc="upper right", fontsize=8)
    top.set_title(f"issue29 round 4 approach - {pathlib.Path(out_path).stem}")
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
    summary = {key: value for key, value in report.items() if key != "samples"}
    print(json.dumps(summary, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
