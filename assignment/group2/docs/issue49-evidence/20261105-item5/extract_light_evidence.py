"""Extract the key traffic-light images and their evidence from a capture run.

Reads the PerceptionRecorder manifest (one JPEG per fresh camera frame) and the
run's per-cycle frame trace, and copies the frames nearest the latched red and
the release, with the mapped condition, logical id, physical head and
confirmation state that were recorded at those timestamps.
"""
from __future__ import annotations

import argparse
import json
import shutil
from pathlib import Path


def load_jsonl(path: Path) -> list[dict]:
    if not path.is_file():
        return []
    rows = []
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        line = line.strip()
        if line:
            try:
                rows.append(json.loads(line))
            except ValueError:
                continue
    return rows


def nearest(manifest, timestamp):
    if not manifest:
        return None
    return min(manifest, key=lambda item: abs(float(item["timestamp"]) - timestamp))


def row_at(rows, timestamp):
    return min(rows, key=lambda row: abs(float(row["t"]) - timestamp)) if rows else None


def evidence(row):
    if row is None:
        return {}
    integration = row.get("integration") or {}
    return {
        "t": row.get("t"),
        "y": row.get("y"),
        "speed_mps": row.get("speed_mps"),
        "final_target_mps": row.get("final_target_mps"),
        "path_source": row.get("path_source"),
        "driving_phase": row.get("driving_phase"),
        "traffic_conditions": integration.get("traffic_conditions"),
        "red_light": integration.get("red_light"),
        "green_confirmation": integration.get("green_confirmation"),
        "perception_age_s": (integration.get("perception") or {}).get("age_s"),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run-dir", required=True, type=Path)
    parser.add_argument("--frames-dir", required=True, type=Path)
    parser.add_argument("--out", required=True, type=Path)
    args = parser.parse_args()
    run_dir = args.run_dir.resolve()
    rows = load_jsonl(run_dir / "frames.jsonl")
    manifest = load_jsonl(args.frames_dir / "manifest.jsonl")
    args.out.mkdir(parents=True, exist_ok=True)
    release_row = next((row for row in rows
                        if (row.get("integration") or {}).get("red_light", {}).get("release")),
                       None)
    latch_row = next((row for row in rows
                      if (row.get("integration") or {}).get("red_light", {}).get("latched")),
                     None)
    release_t = float(release_row["t"]) if release_row else float(rows[-1]["t"])
    latch_t = float(latch_row["t"]) if latch_row else release_t - 10.0
    picks = {
        "red_latched": latch_t,
        "before_release": release_t - 2.0,
        "release": release_t,
        "after_release": release_t + 2.0,
    }
    record = {"run_dir": str(run_dir), "picks": {}}
    for name, timestamp in picks.items():
        frame = nearest(manifest, timestamp)
        if frame is None:
            record["picks"][name] = {"timestamp": timestamp, "image": None,
                                     "error": "no captured frames"}
            continue
        source = args.frames_dir / frame["image"]
        target = args.out / f"{name}{source.suffix}"
        shutil.copyfile(source, target)
        record["picks"][name] = {
            "requested_timestamp_s": timestamp,
            "image": target.name,
            "image_timestamp_s": frame["timestamp"],
            "evidence": evidence(row_at(rows, float(frame["timestamp"]))),
        }
    (args.out / "release_evidence.json").write_text(
        json.dumps(record, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({name: {"image": value.get("image"),
                             "t": value.get("image_timestamp_s")}
                      for name, value in record["picks"].items()}, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
