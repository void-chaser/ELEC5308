"""Near-field oracle for the issue #29 round-3 N1 negative control.

N1 keeps the round-2 scenario (a stationary ToyotaPriusSimple 8.0 m ahead on
the source lane) but judges it with this oracle instead of the issue #22
verifier:

* the true bumper gap of every cycle comes from the trace's own ego poses and
  the scenario's actor pose (Supervisor truth is not needed: the actor never
  moves in this scenario);
* the decision comes from the trace (obstacles_mps);
* the verdicts are: no contact at all, the stop happens with a gap of at least
  2.0 m, and the stop is never released.

The actor footprint is read from the world's DEF/proto and from the Webots
vehicle protos (the same numbers as the collision-box geometry).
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

#: Full collision-box footprint of each parked proto: (rear, front, half width)
#: in metres along/around the actor's own x axis.
FOOTPRINTS = {
    "ToyotaPriusSimple": (-0.70, 3.50, 0.90),
    "LincolnMKZSimple": (-1.024, 3.904, 0.90),
    "TeslaModel3Simple": (-0.88, 3.62, 0.90),
    "RangeRoverSportSVRSimple": (-1.008, 3.508, 0.90),
    "CitroenCZeroSimple": (-0.40, 2.90, 0.70),
}
FRONT_OVERHANG_M = 3.6775


def actor_proto(actor_id: str) -> str:
    text = WORLD.read_text(encoding="utf-8", errors="replace")
    for match in DEF_PATTERN.finditer(text):
        if match.group(1) == actor_id:
            return match.group(2)
    raise SystemExit(f"{actor_id} is not a DEF node of the world")


def ego_relative(ego_xy, heading, point):
    dx = point[0] - ego_xy[0]
    dy = point[1] - ego_xy[1]
    c, s = math.cos(heading), math.sin(heading)
    return dx * c + dy * s, -dx * s + dy * c


def bumper_gap(row, actor_xy, actor_heading, footprint):
    """Projected gap from the ego front bumper to the actor's rear face."""
    rear, front, half_width = footprint
    forward, lateral = ego_relative(row["ego_position_xy_m"], row["ego_heading_rad"],
                                    actor_xy)
    # Distance along the ego heading from the rear axle to the actor's rear face,
    # projected on the ego axis. The lateral term only matters when the actor is
    # not straight ahead, and this scenario keeps it below 0.5 m.
    # The rear face is `rear` metres from the actor origin along its own axis,
    # and `rear` is negative for every parked proto, so the rear face sits
    # |rear| metres closer to the ego than the actor origin.
    rear_face_forward = forward + rear
    gap = rear_face_forward - FRONT_OVERHANG_M
    return {
        "along_to_actor_origin_m": forward,
        "lateral_m": lateral,
        "rear_face_m": rear_face_forward,
        "bumper_gap_m": gap,
        "corridor_clearance_m": math.hypot(rear_face_forward, lateral) - FRONT_OVERHANG_M,
    }


def evaluate(trace_path, scenario_path):
    scenario = json.loads(pathlib.Path(scenario_path).read_text(encoding="utf-8"))
    actor = scenario["actors"][0]
    actor_xy = (float(actor["position"]["x_m"]), float(actor["position"]["y_m"]))
    actor_heading = float(actor["position"]["heading_rad"])
    proto = actor_proto(actor["def"])
    footprint = FOOTPRINTS[proto]

    rows = []
    with pathlib.Path(trace_path).open(encoding="utf-8") as handle:
        for line in handle:
            line = line.strip()
            if line:
                rows.append(json.loads(line))

    samples = []
    for row in rows:
        geometry = bumper_gap(row, actor_xy, actor_heading, footprint)
        speed = (row.get("speed_limit_sources") or {}).get("obstacles_mps")
        samples.append({
            "simulation_time_s": float(row["simulation_time_s"]),
            "obstacles_mps": speed,
            "ego_speed_mps": float(row.get("ego_speed_mps") or 0.0),
            **geometry,
        })

    minimum = min(samples, key=lambda item: item["bumper_gap_m"])
    stop = next((sample for sample in samples if sample["obstacles_mps"] == 0.0), None)
    release = None
    if stop is not None:
        release = next(
            (sample for sample in samples
             if sample["simulation_time_s"] > stop["simulation_time_s"]
             and sample["obstacles_mps"] is not None
             and sample["obstacles_mps"] > 0.0),
            None,
        )
    return {
        "trace": str(trace_path),
        "actor": actor["def"],
        "proto": proto,
        "footprint": {"rear": footprint[0], "front": footprint[1],
                      "half_width": footprint[2]},
        "cycles": len(samples),
        "last_time_s": samples[-1]["simulation_time_s"] if samples else None,
        "minimum_bumper_gap_m": minimum["bumper_gap_m"],
        "minimum_gap_at_s": minimum["simulation_time_s"],
        "first_stop": stop,
        "released_after_stop": release,
        "verdicts": {
            "no_contact": minimum["bumper_gap_m"] > 0.0,
            "stop_gap_at_least_2m": (stop is not None
                                     and stop["bumper_gap_m"] >= 2.0),
            "stop_not_released": release is None,
        },
    }


def main(argv=None) -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--trace", required=True)
    parser.add_argument("--scenario", required=True)
    parser.add_argument("--out", required=True)
    args = parser.parse_args(argv)
    report = evaluate(args.trace, args.scenario)
    pathlib.Path(args.out).write_text(json.dumps(report, indent=1) + "\n",
                                      encoding="utf-8", newline="\n")
    print(json.dumps(report, indent=2))
    return 0 if all(report["verdicts"].values()) else 1


if __name__ == "__main__":
    sys.exit(main())
