"""Longitudinal closed-loop model of the approach cases (pre-Webots prediction).

The model is deliberately the production decision path, not a re-derivation:

* the speed target comes from BasicPlanner._speed_from_obstacles, driven by a
  single lidar detection whose distance is the true bumper gap + front
  overhang (ToyotaPriusSimple is a single collision box, so the cockpit section
  the planar lidar sees IS the rear face: no optimism, no pessimism);
* the throttle/brake command comes from BasicController._compute_speed_control
  with the demo's speed_gain = 0.5;
* the longitudinal acceleration is the calibrated linear law from
  calibrate_longitudinal.py;
* the scan is refreshed every 50 ms (the lidar period) and the 10 ms control
  loop reuses the last measurement, exactly like the demo.

What it does NOT model is the camera lane-perception path, so the demo's
curvature speed cap (which oscillates between 1 and 25 m/s on this route) is
absent. The prediction is therefore an upper bound on the approach speed and a
lower bound on the stopping gap. That difference is measured and reported in
ROUND4_ANALYSIS.md.

Run: python approach_model.py --out approach_model.json [--envelope 2.5]
"""
from __future__ import annotations

import argparse
import json
import math
import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parents[3]
HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / "src"))

from group2_autonomy.core import (  # noqa: E402
    ControlCommand,
    Detection,
    PerceptionResult,
    PlannedPath,
    VehicleState,
)
from group2_autonomy.control import BasicController  # noqa: E402
from group2_autonomy.planning.basic_planner import BasicPlanner  # noqa: E402

CONTROL_DT_S = 0.01
SCAN_PERIOD_S = 0.05
SIM_TIME_S = 30.0
FRONT_OVERHANG_M = 3.6775
STOP_DISTANCE_M = 5.0
#: Calibrated from the round-3 normal_F_left trace (see
#: longitudinal_calibration.json): 2.32 m/s^2 per unit throttle, 5.38 m/s^2 per
#: unit brake, both measured on cycles with the command above 0.7 and speed
#: below 5 m/s. The S2 full-brake sample of round 3 (4.17 m/s^2 at brake 0.8,
#: i.e. 5.2 per unit) agrees within 4 %.
ACCEL_PER_THROTTLE_MPS2 = 2.32
DECEL_PER_BRAKE_MPS2 = 5.38
MAX_LONGITUDINAL_COMMAND = 0.8


def load_geometry() -> dict:
    return json.loads((HERE / "approach_geometry.json").read_text(encoding="utf-8"))


def run_case(*, cruise_cap_mps: float, envelope_decel_mps2: float | None,
             geometry: dict, actor_rear_m: float = 0.70) -> dict:
    stations = geometry["stations_m"]
    ego_start_s = float(stations["ego_start"])
    actor_s = float(stations["actor"])
    actor_face_s = actor_s - actor_rear_m

    planner = BasicPlanner(
        cruise_speed_mps=25.0,
        minimum_speed_mps=1.0,
        slow_distance_m=10.0,
        obstacle_lane_margin_m=0.35,
        front_overhang_m=FRONT_OVERHANG_M,
        max_perception_age_s=0.30,
        obstacle_envelope_decel_mps2=envelope_decel_mps2,
    )
    controller = BasicController(speed_gain=0.5)
    path = PlannedPath(waypoints=((0.0, 0.0), (30.0, 0.0)), target_speed_mps=cruise_cap_mps,
                       timestamp=0.0)

    station = ego_start_s
    speed = 0.0
    time_s = 0.0
    last_scan_s = -SCAN_PERIOD_S
    detection = None
    samples = []
    first_zero = None
    while time_s <= SIM_TIME_S + 1e-9:
        gap = actor_face_s - (station + FRONT_OVERHANG_M)
        if time_s - last_scan_s >= SCAN_PERIOD_S - 1e-9:
            last_scan_s = time_s
            detection = Detection(
                bounding_box=(0.0, 0.0, 0.0, 0.0),
                class_name="lidar_obstacle",
                confidence=1.0,
                distance_m=max(0.0, gap) + FRONT_OVERHANG_M,
                lateral_bounds_m=(-0.9, 0.9),
                observed_at=time_s,
                corridor_confirmed=True,
                geometry_source="lidar",
            )
        perception = PerceptionResult(timestamp=time_s, detections=(detection,),
                                      hazard_detections=(detection,), is_fresh=True)
        obstacle_speed = float(planner._speed_from_obstacles(perception, None))
        target = min(obstacle_speed, cruise_cap_mps)
        state = VehicleState(speed_mps=speed, position=(0.0, station), heading_rad=0.0,
                             yaw_rate_rad_s=0.0, timestamp=time_s)
        path.target_speed_mps = target
        path.timestamp = time_s
        command: ControlCommand = controller.compute(state, path)
        acceleration = (ACCEL_PER_THROTTLE_MPS2 * command.throttle
                        - DECEL_PER_BRAKE_MPS2 * command.brake)
        speed = max(0.0, speed + acceleration * CONTROL_DT_S)
        station += speed * CONTROL_DT_S
        time_s = round(time_s + CONTROL_DT_S, 6)
        gap_after = actor_face_s - (station + FRONT_OVERHANG_M)
        if obstacle_speed == 0.0 and first_zero is None:
            first_zero = {"time_s": time_s, "gap_m": gap_after, "speed_mps": speed}
        samples.append({
            "time_s": time_s,
            "station_m": station,
            "speed_mps": speed,
            "gap_m": gap_after,
            "obstacle_speed_mps": obstacle_speed,
            "target_mps": target,
            "throttle": command.throttle,
            "brake": command.brake,
        })

    stopped_at = next((index for index, sample in enumerate(samples)
                       if sample["time_s"] > 1.0 and sample["speed_mps"] <= 1e-6), None)
    stopped_tail = [] if stopped_at is None else samples[stopped_at:]
    final_gap = samples[-1]["gap_m"]
    minimum_gap = min(sample["gap_m"] for sample in samples)
    return {
        "cruise_cap_mps": cruise_cap_mps,
        "envelope_decel_mps2": envelope_decel_mps2,
        "first_zero_speed": first_zero,
        "final_gap_m": final_gap,
        "minimum_gap_m": minimum_gap,
        "max_speed_mps": max(sample["speed_mps"] for sample in samples),
        "speed_at_30s_mps": samples[-1]["speed_mps"],
        "station_at_30s_m": samples[-1]["station_m"],
        "A1_min_gap_gt_0": minimum_gap > 0.0,
        "A2_final_gap_ge_2": final_gap >= 2.0,
        "A3_stationary_after_stop": bool(stopped_tail) and all(
            sample["speed_mps"] <= 1e-6 for sample in stopped_tail),
        "stopped_at_s": None if stopped_at is None else samples[stopped_at]["time_s"],
        "samples": samples,
    }


def main(argv=None) -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--out", required=True)
    parser.add_argument("--envelope", type=float, default=None)
    parser.add_argument("--speeds", default="5,8")
    parser.add_argument("--actor-rear-m", type=float, default=0.70,
                        help="rear face offset of the actor body (parked PROTO 0.70, "
                             "physics Solid 2.1)")
    args = parser.parse_args(argv)
    geometry = load_geometry()
    cases = []
    for speed in (float(item) for item in args.speeds.split(",")):
        cases.append(run_case(cruise_cap_mps=speed,
                              envelope_decel_mps2=args.envelope, geometry=geometry,
                              actor_rear_m=args.actor_rear_m))
    report = {
        "model": {
            "control_dt_s": CONTROL_DT_S,
            "scan_period_s": SCAN_PERIOD_S,
            "accel_per_throttle_mps2": ACCEL_PER_THROTTLE_MPS2,
            "decel_per_brake_mps2": DECEL_PER_BRAKE_MPS2,
            "speed_gain": 0.5,
            "front_overhang_m": FRONT_OVERHANG_M,
            "stop_distance_m": STOP_DISTANCE_M,
            "envelope_decel_mps2": args.envelope,
            "actor_rear_m": args.actor_rear_m,
        },
        "geometry": {
            "ego_start_s_m": geometry["stations_m"]["ego_start"],
            "actor_s_m": geometry["stations_m"]["actor"],
            "completion_s_m": geometry["stations_m"]["completion"],
        },
        "cases": cases,
    }
    pathlib.Path(args.out).write_text(json.dumps(report, indent=1) + "\n",
                                      encoding="utf-8", newline="\n")
    print(json.dumps({
        "envelope_decel_mps2": args.envelope,
        "cases": [{key: value for key, value in case.items() if key != "samples"}
                  for case in cases],
    }, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
