"""Validate the fixed corridor-bias calibration on the static poses.

The calibration poses (centre/left/right at y=-300 and y=-280) produced the fitted bias. The
held-out poses (x=-2.0, -1.5 and centre at y=-260) were never used in the fit. This script
reports the raw and calibrated nearest lateral error against the declared map lane for both
groups; it does not refit anything.
"""
from __future__ import annotations

import json
import statistics
from pathlib import Path

ROOT = Path(__file__).resolve().parents[4]
BASE = ROOT / "docs/issue49-evidence/20261105-offset-diagnosis"
BIAS_M = 0.099206

data = json.loads((BASE / "static_analysis.json").read_text(encoding="utf-8"))
rows = []
for pose in data["poses"]:
    name = pose["pose_dir"].split("/")[-1]
    true_lateral = pose["pose"]["x_m"] + 1.75
    model_lateral = pose["summary"]["lateral_offset_m_mean"]
    calibrated = model_lateral - BIAS_M
    rows.append({
        "pose": name,
        "group": "validation" if "val_" in name else "calibration",
        "true_lateral_m": true_lateral,
        "model_lateral_m": model_lateral,
        "raw_error_m": model_lateral - true_lateral,
        "calibrated_lateral_m": calibrated,
        "calibrated_error_m": calibrated - true_lateral,
    })
report = {
    "schema": "corridor_calibration_validation/v1",
    "bias_m": BIAS_M,
    "source": "static_perception_20261105_6cal_3validation",
    "rows": rows,
}
for group in ("calibration", "validation"):
    values = [abs(row["calibrated_error_m"]) for row in rows if row["group"] == group]
    raw = [abs(row["raw_error_m"]) for row in rows if row["group"] == group]
    report[f"{group}_summary"] = {
        "poses": len(values),
        "max_raw_error_m": max(raw),
        "max_calibrated_error_m": max(values),
        "mean_calibrated_error_m": statistics.mean(values),
    }
out = BASE / "calibration_validation.json"
out.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
print(json.dumps({key: report[key] for key in ("calibration_summary", "validation_summary")},
                 indent=2))
for row in rows:
    print(f"{row['group']:11s} {row['pose']:28s} true {row['true_lateral_m']:+.3f} "
          f"raw {row['raw_error_m']:+.4f} calibrated {row['calibrated_error_m']:+.4f}")
