"""Calibrate the longitudinal model used by approach_model.py.

Method: every 10 ms cycle of the round-3 phase-4 normal_F_left run records
egospeed, throttle and brake. The one-step acceleration is
    a = (v[i+1] - v[i]) / 0.01
and the script fits a linear model
    a = A * throttle - B * brake + C0 + C1 * v
by least squares over the whole run. A is the acceleration at full throttle,
B the deceleration at full brake; both are reported with the residual so the
model in approach_model.py is not a guess.

Cross-check: the round-3 S2 (adjacent_lane_actor) trace braked 3.36 -> 0.02 m/s
in 0.8 s, i.e. 4.17 m/s^2 at brake ~0.8 (B ~ 5.2), and the normal_F_left trace
accelerated 1.02 -> 2.49 m/s in 1 s at throttle 0.8 (A ~ 1.9).
"""
from __future__ import annotations

import argparse
import json
import pathlib
import sys

import numpy as np

ROOT = pathlib.Path(__file__).resolve().parents[3]


def read_rows(path):
    rows = []
    with pathlib.Path(path).open(encoding="utf-8") as handle:
        for line in handle:
            line = line.strip()
            if line:
                rows.append(json.loads(line))
    return rows


def main(argv=None) -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--trace", required=True)
    parser.add_argument("--s2-trace", default=None)
    parser.add_argument("--out", required=True)
    args = parser.parse_args(argv)
    rows = read_rows(args.trace)
    design = []
    target = []
    for first, second in zip(rows, rows[1:]):
        dt = float(second["simulation_time_s"]) - float(first["simulation_time_s"])
        if abs(dt - 0.01) > 1e-6:
            continue
        a = (float(second["ego_speed_mps"]) - float(first["ego_speed_mps"])) / dt
        design.append([float(first["throttle"]), -float(first["brake"]), 1.0,
                       float(first["ego_speed_mps"])])
        target.append(a)
    design = np.asarray(design, dtype=float)
    target = np.asarray(target, dtype=float)
    coefficients, *_ = np.linalg.lstsq(design, target, rcond=None)
    prediction = design @ coefficients
    residual = target - prediction
    report = {
        "trace": args.trace,
        "cycles": int(design.shape[0]),
        "model": "a = A*throttle - B*brake + C0 + C1*v",
        "A_throttle_mps2": float(coefficients[0]),
        "B_brake_mps2": float(coefficients[1]),
        "C0_mps2": float(coefficients[2]),
        "C1_per_s": float(coefficients[3]),
        "residual_rms_mps2": float(np.sqrt(np.mean(residual ** 2))),
        "residual_p95_mps2": float(np.percentile(np.abs(residual), 95)),
        "full_brake_at_3mps_mps2": float(coefficients[1] * 0.8),
    }
    if args.s2_trace:
        s2 = read_rows(args.s2_trace)
        decel = []
        for first, second in zip(s2, s2[1:]):
            if float(second["simulation_time_s"]) < 3.0:
                continue
            dt = float(second["simulation_time_s"]) - float(first["simulation_time_s"])
            if abs(dt - 0.01) > 1e-6 or float(first["ego_speed_mps"]) < 0.5:
                continue
            decel.append((float(second["ego_speed_mps"]) - float(first["ego_speed_mps"])) / dt)
        if decel:
            report["s2_full_brake_deceleration_mps2"] = float(np.median(decel))
            report["s2_full_brake_samples"] = len(decel)
    pathlib.Path(args.out).write_text(json.dumps(report, indent=1) + "\n",
                                      encoding="utf-8", newline="\n")
    print(json.dumps(report, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
