"""Straight 8 m/s approach model (issue 31 item B, pre-registration).

Copied from docs/issue29-evidence/issue29-round4-20261023-d1/approach_model.py
and reduced to the straight case: the speed target comes from
BasicPlanner._speed_from_obstacles driven by one lidar detection whose distance
is the true bumper gap plus the front overhang, the throttle/brake command comes
from BasicController with the demo's speed_gain, and the longitudinal
acceleration is the calibrated linear law from round 4.

Two initial conditions are reported, because the Webots run reaches the straight
lane after a 25 m lane change:

* rest_start   -- from standstill with a 40 m bumper gap (the ideal straight);
* entry_5mps   -- entering the straight at 5 m/s with the same 40 m gap, which
                  is the lane-change exit speed measured in round 4.

The model does not contain the camera lane path, so it predicts the best case:
an upper bound on speed and a lower bound on the stopping gap.
"""
from __future__ import annotations

import argparse
import json
import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "src"))

from group2_autonomy.core import (  # noqa: E402
    ControlCommand, Detection, PerceptionResult, PlannedPath, VehicleState,
)
from group2_autonomy.control import BasicController  # noqa: E402
from group2_autonomy.planning.basic_planner import BasicPlanner  # noqa: E402

CONTROL_DT_S = 0.01
SCAN_PERIOD_S = 0.05
SIM_TIME_S = 25.0
FRONT_OVERHANG_M = 3.6775
STOP_DISTANCE_M = 5.0
ACCEL_PER_THROTTLE_MPS2 = 2.32
DECEL_PER_BRAKE_MPS2 = 5.38
CRUISE_CAP_MPS = 8.0
ENVELOPE_DECEL_MPS2 = 2.5


def run_case(initial_speed_mps: float, initial_gap_m: float) -> dict:
    planner = BasicPlanner(
        cruise_speed_mps=25.0,
        minimum_speed_mps=1.0,
        slow_distance_m=10.0,
        obstacle_lane_margin_m=0.35,
        front_overhang_m=FRONT_OVERHANG_M,
        max_perception_age_s=0.30,
        obstacle_envelope_decel_mps2=ENVELOPE_DECEL_MPS2,
    )
    controller = BasicController(speed_gain=0.5)
    path = PlannedPath(waypoints=((0.0, 0.0), (30.0, 0.0)), target_speed_mps=CRUISE_CAP_MPS,
                       timestamp=0.0)

    travelled = 0.0
    speed = float(initial_speed_mps)
    time_s = 0.0
    last_scan_s = -SCAN_PERIOD_S
    detection = None
    samples = []
    brake_onset = None
    while time_s <= SIM_TIME_S + 1e-9:
        gap = initial_gap_m - travelled
        if time_s - last_scan_s >= SCAN_PERIOD_S - 1e-9:
            last_scan_s = time_s
            detection = Detection(
                bounding_box=(0.0, 0.0, 0.0, 0.0), class_name="lidar_obstacle",
                confidence=1.0, distance_m=max(0.0, gap) + FRONT_OVERHANG_M,
                lateral_bounds_m=(-0.9, 0.9), observed_at=time_s,
                corridor_confirmed=True, geometry_source="lidar",
            )
        perception = PerceptionResult(timestamp=time_s, detections=(detection,),
                                      hazard_detections=(detection,), is_fresh=True)
        obstacle_speed = float(planner._speed_from_obstacles(perception, None))
        target = min(obstacle_speed, CRUISE_CAP_MPS)
        if brake_onset is None and obstacle_speed < CRUISE_CAP_MPS:
            brake_onset = {"time_s": round(time_s, 3), "gap_m": round(gap, 3),
                           "speed_mps": round(speed, 3)}
        state = VehicleState(speed_mps=speed, position=(0.0, travelled), heading_rad=0.0,
                             yaw_rate_rad_s=0.0, timestamp=time_s)
        path.target_speed_mps = target
        path.timestamp = time_s
        command: ControlCommand = controller.compute(state, path)
        acceleration = (ACCEL_PER_THROTTLE_MPS2 * command.throttle
                        - DECEL_PER_BRAKE_MPS2 * command.brake)
        speed = max(0.0, speed + acceleration * CONTROL_DT_S)
        travelled += speed * CONTROL_DT_S
        time_s = round(time_s + CONTROL_DT_S, 6)
        samples.append({"time_s": time_s, "speed_mps": speed, "gap_m": gap,
                        "obstacle_speed_mps": obstacle_speed, "target_mps": target,
                        "throttle": command.throttle, "brake": command.brake})

    stopped = next((index for index, sample in enumerate(samples)
                    if sample["time_s"] > 1.0 and sample["speed_mps"] <= 1e-6), None)
    tail = [] if stopped is None else samples[stopped:]
    return {
        "initial_speed_mps": initial_speed_mps,
        "initial_gap_m": initial_gap_m,
        "max_speed_mps": round(max(sample["speed_mps"] for sample in samples), 4),
        "brake_onset": brake_onset,
        "final_gap_m": round(samples[-1]["gap_m"], 4),
        "minimum_gap_m": round(min(sample["gap_m"] for sample in samples), 4),
        "stopped_at_s": None if stopped is None else samples[stopped]["time_s"],
        "stationary_after_stop": bool(tail) and all(
            sample["speed_mps"] <= 1e-6 for sample in tail),
        "gap_at_7mps_m": next((round(sample["gap_m"], 3) for sample in samples
                               if sample["speed_mps"] >= 7.0), None),
        "samples": samples,
    }


def main(argv=None) -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--out", required=True)
    parser.add_argument("--gap", type=float, default=40.0)
    args = parser.parse_args(argv)
    cases = [run_case(0.0, args.gap), run_case(5.0, args.gap)]
    report = {
        "model": {"control_dt_s": CONTROL_DT_S, "scan_period_s": SCAN_PERIOD_S,
                  "accel_per_throttle_mps2": ACCEL_PER_THROTTLE_MPS2,
                  "decel_per_brake_mps2": DECEL_PER_BRAKE_MPS2,
                  "speed_gain": 0.5, "front_overhang_m": FRONT_OVERHANG_M,
                  "stop_distance_m": STOP_DISTANCE_M,
                  "envelope_decel_mps2": ENVELOPE_DECEL_MPS2,
                  "cruise_cap_mps": CRUISE_CAP_MPS},
        "cases": cases,
    }
    out = pathlib.Path(args.out)
    out.write_text(json.dumps(report, indent=1) + "\n", encoding="utf-8", newline="\n")
    print(json.dumps([{key: value for key, value in case.items() if key != "samples"}
                      for case in cases], indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
