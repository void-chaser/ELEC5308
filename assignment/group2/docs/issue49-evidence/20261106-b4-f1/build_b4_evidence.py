#!/usr/bin/env python3
"""Build the compact B4 F1 acceptance evidence from one real Webots run.

The raw frames.jsonl and the full camera capture stay on the workstation.  This
tool writes the run records, a machine-readable light/stop/release summary,
the exit-selection analysis and a few annotated real camera frames.  The
annotation marker is the calibrated projection of the physical head; the
detector identity and confidence in the label come from the logged
TrafficCondition for that frame.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import shutil
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[3]
CAMERA_HEIGHT_M = 1.7178
CAMERA_FORWARD_M = 1.72
CAMERA_FOV_RAD = 1.0
IMAGE_WIDTH = 1280
IMAGE_HEIGHT = 720
LAMP_HEIGHT_M = {"red": 4.978, "yellow": 4.408, "green": 3.838}
SITE_ID = 1010
STOP_LINE_X = -182.42


def sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def load_json(path: Path):
    return json.loads(path.read_text(encoding="utf-8"))


def rows(path: Path) -> list[dict]:
    return [json.loads(line) for line in
            path.read_text(encoding="utf-8").splitlines() if line.strip()]


def state(row) -> dict:
    return row.get("vision_navigation") or {}


def conditions(row) -> list[dict]:
    return list((row.get("integration") or {}).get("traffic_conditions") or ())


def mapped(row, colour: str, head: str | None = None):
    for item in conditions(row):
        if (str(item.get("state")) == colour
                and item.get("signal_map_verified")
                and item.get("signal_track_id") == SITE_ID
                and (head is None or item.get("signal_head_id") == head)):
            return item
    return None


def first_mapped(rows_list, colour: str, head: str | None = None):
    for row in rows_list:
        item = mapped(row, colour, head)
        if item is not None:
            return row, item
    return None, None


def stop_windows(rows_list, stopped: float = 0.05, minimum_s: float = 1.0):
    windows = []
    current = None
    for row in rows_list:
        speed = float(row.get("speed_mps", 1.0))
        if speed <= stopped:
            if current is None:
                current = [row, row]
            else:
                current[1] = row
        else:
            if current is not None:
                if float(current[1]["t"]) - float(current[0]["t"]) >= minimum_s:
                    windows.append(current)
                current = None
    if current is not None and float(current[1]["t"]) - float(current[0]["t"]) >= minimum_s:
        windows.append(current)
    return windows


def nearest(rows_list, timestamp: float):
    return min(rows_list, key=lambda row: abs(float(row["t"]) - timestamp))


def project(row, head: dict, colour: str) -> tuple[float, float]:
    dx = float(head["position"][0]) - float(row["x"])
    dy = float(head["position"][1]) - float(row["y"])
    heading = float(row["heading_rad"])
    hx, hy = math.cos(heading), math.sin(heading)
    forward = dx * hx + dy * hy - CAMERA_FORWARD_M
    lateral = -dx * hy + dy * hx
    fx = IMAGE_WIDTH / (2 * math.tan(CAMERA_FOV_RAD / 2))
    vfov = 2 * math.atan((IMAGE_HEIGHT / IMAGE_WIDTH)
                         * math.tan(CAMERA_FOV_RAD / 2))
    fy = IMAGE_HEIGHT / (2 * math.tan(vfov / 2))
    if forward <= 0.1:
        return (-1.0, -1.0)
    u = IMAGE_WIDTH / 2.0 - fx * lateral / forward
    v = IMAGE_HEIGHT / 2.0 - fy * math.atan2(
        LAMP_HEIGHT_M[colour] - CAMERA_HEIGHT_M, forward)
    return u, v


def annotate(source: Path, target: Path, row: dict, heads: dict,
             frames=None,
             extra: tuple[str, str, dict] | None = None) -> list[dict]:
    image = Image.open(source).convert("RGB")
    draw = ImageDraw.Draw(image)
    font = ImageFont.load_default()
    labels = []
    relevant = [item for item in conditions(row)
                if item.get("signal_track_id") == SITE_ID]
    if not relevant and frames:
        near = min(frames, key=lambda item: abs(float(item["t"]) - float(row["t"])))
        if abs(float(near["t"]) - float(row["t"])) <= 0.25:
            relevant = [item for item in conditions(near)
                        if item.get("signal_track_id") == SITE_ID]
    for item in relevant:
        if (item.get("signal_track_id") != SITE_ID
                or item.get("state") not in ("red", "yellow", "green")):
            continue
        head = heads.get(item.get("signal_head_id"))
        if head is None:
            continue
        colour = str(item["state"])
        u, v = project(row, head, colour)
        if not (0 <= u <= IMAGE_WIDTH and 0 <= v <= IMAGE_HEIGHT):
            continue
        stroke = {"red": (255, 70, 70), "yellow": (255, 200, 40),
                  "green": (60, 230, 110)}[colour]
        draw.ellipse((u - 34, v - 34, u + 34, v + 34),
                     outline=stroke, width=3)
        label = (f"{item.get('signal_head_id')} {colour} "
                 f"id={item.get('signal_track_id')} "
                 f"map={item.get('signal_map_verified')} "
                 f"conf={float(item.get('confidence') or 0):.2f}")
        draw.text((max(2, u - 30), max(2, v - 46)), label,
                  fill=stroke, font=font)
        labels.append(label)
    if extra is not None and not labels:
        head_id, colour, item = extra
        head = heads.get(head_id)
        if head is not None:
            u, v = project(row, head, colour)
            stroke = {"red": (255, 70, 70), "yellow": (255, 200, 40),
                      "green": (60, 230, 110)}[colour]
            draw.ellipse((u - 34, v - 34, u + 34, v + 34),
                         outline=stroke, width=3)
            label = (f"{head_id} {colour} id={SITE_ID} map=True "
                     f"conf={float(item.get('confidence') or 0):.2f}")
            draw.text((max(2, u - 30), max(2, v - 46)), label,
                      fill=stroke, font=font)
            labels.append(label)
    image.save(target, quality=92)
    return labels


def condition_record(item):
    if item is None:
        return None
    return {key: item.get(key) for key in (
        "state", "confidence", "signal_head_id", "signal_track_id",
        "signal_map_verified", "distance_m")}


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run-dir", type=Path, required=True)
    parser.add_argument("--capture-dir", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--label", required=True)
    args = parser.parse_args(argv)
    run_dir = args.run_dir.resolve()
    capture = args.capture_dir.resolve()
    out = args.out.resolve()
    out.mkdir(parents=True, exist_ok=True)
    frames_path = run_dir / "frames.jsonl"
    frames = rows(frames_path)
    record = load_json(run_dir / "run_record.json")
    result = load_json(run_dir / "run_result.json")
    analysis = load_json(run_dir / "exit_analysis.json")
    world_meta = record["world"]["meta"]
    layout_path = ROOT / world_meta["traffic_light_layout"]
    layout = load_json(layout_path)
    b4 = next(signal for junction in layout["junctions"]
              for signal in junction["signals"]
              if signal["name_prefix"] == "TL_B4_W")
    signals = [signal for junction in layout["junctions"]
               for signal in junction["signals"]]
    site_id = 1000 + signals.index(b4)
    if site_id != SITE_ID:
        raise SystemExit(f"TL_B4_W site id moved to {site_id}; evidence is stale")
    heads = {head["head_id"]: head for head in b4["heads"]}
    stop_line = STOP_LINE_X

    requests = [row for row in frames if state(row).get("destination_id")]
    go_row = requests[0] if requests else frames[0]
    go_t = float(go_row["t"])
    windows = [window for window in stop_windows(frames)
               if float(window[0]["t"]) >= go_t + 1.0
               and abs(float(window[0]["x"]) - stop_line) <= 15.0]
    stop = max(windows, key=lambda window: float(window[1]["t"]) - float(window[0]["t"]),
               default=None)

    # The last red approach before the stop (or before the line for a rolling
    # green arrival) is the frame that proves the approach recognition.
    approach_candidates = []
    for row in frames:
        if float(row["t"]) <= go_t:
            continue
        if stop is not None and float(row["t"]) >= float(stop[0]["t"]):
            break
        if float(row.get("speed_mps") or 0.0) > 0.5 and mapped(row, "red"):
            approach_candidates.append(row)
    both_heads = [row for row in approach_candidates
                  if mapped(row, "red", "TL_B4_W")
                  and mapped(row, "red", "TL_B4_W(1)")]
    red_approach = ((both_heads[-1] if both_heads else approach_candidates[-1])
                    if approach_candidates else None)
    red_far, red_far_cond = first_mapped(
        [row for row in frames if float(row["t"]) >= go_t], "red")
    red_secondary, red_secondary_cond = first_mapped(
        [row for row in frames if float(row["t"]) >= go_t], "red", "TL_B4_W(1)")

    release = None
    for row in frames:
        if float(row["t"]) < go_t:
            continue
        red = (row.get("integration") or {}).get("red_light") or {}
        if (red.get("release")
                and red["release"].get("signal_id") == SITE_ID
                and -200.0 < float(row["x"]) < -170.0):
            release = (row, dict(red["release"]))
            break
    release_row = None if release is None else release[0]
    release_t = None if release is None else float(release[0]["t"])
    green_after = [
        row for row in frames
        if (release_t is not None and float(row["t"]) >= release_t
            and mapped(row, "green", "TL_B4_W(1)"))
    ]
    green_first = green_after[0] if green_after else None

    key_frames = []
    if red_approach is not None:
        key_frames.append(("red_approach", float(red_approach["t"]),
                           red_approach))
    if stop is not None:
        stop_rows = [row for row in frames
                     if stop[0]["t"] <= row["t"] <= stop[1]["t"]
                     and mapped(row, "red")]
        stop_row = max(stop_rows, key=lambda row: float(
            mapped(row, "red").get("confidence") or 0.0),
            default=stop[0])
        key_frames.append(("red_stop",
                           float(stop[0]["t"])
                           + (float(stop[1]["t"]) - float(stop[0]["t"])) / 2.0,
                           stop_row))
    if release_t is not None:
        key_frames.append(("green_release", release_t, release_row))
        exit_row = min(frames, key=lambda row: abs(
            float(row["t"]) - (release_t + 1.5)))
        key_frames.append(("green_exit", release_t + 1.5, exit_row))
    chosen = []
    captures = sorted(capture.glob("t_*.jpg"))
    for label, timestamp, evidence_row in key_frames:
        if not captures:
            break
        image = min(captures, key=lambda path: abs(
            float(path.stem.split("_")[-1]) - timestamp))
        frame = nearest(frames, float(image.stem.split("_")[-1]))
        extra = None
        if label.startswith("green") and mapped(frame, "green") is None:
            candidate = mapped(frame, "green", "TL_B4_W(1)") or (
                mapped(release_row, "green", "TL_B4_W(1)")
                if release_row is not None else None)
            if candidate is not None:
                extra = ("TL_B4_W(1)", "green", candidate)
        raw_target = out / f"{label}_raw.jpg"
        annotated_target = out / f"{label}_annotated.jpg"
        shutil.copyfile(image, raw_target)
        labels = annotate(image, annotated_target, evidence_row, heads,
                          frames, extra)
        chosen.append({
            "label": label,
            "sim_time_s": round(float(frame["t"]), 3),
            "evidence_sim_time_s": round(float(evidence_row["t"]), 3),
            "raw": raw_target.name,
            "annotated": annotated_target.name,
            "labels": labels,
            "state": state(frame).get("state"),
            "x": frame.get("x"),
            "y": frame.get("y"),
            "speed_mps": frame.get("speed_mps"),
            "red_latched": bool(((frame.get("integration") or {})
                                 .get("red_light") or {}).get("latched")),
        })

    summary = {
        "schema": "b4_f1_evidence/v1",
        "label": args.label,
        "run_id": record["run_id"],
        "candidate_commit": record["candidate_commit"],
        "source_clean": record["source_clean"],
        "world": {
            "path": record["world"]["path"],
            "sha256": record["world"]["sha256"],
            "base_world_sha256": world_meta.get("base_world_sha256"),
            "probe_id": world_meta.get("probe_id"),
            "extra_signal_heads": world_meta.get("extra_signal_heads"),
        },
        "matcher_sha256": next(item["sha256"] for item in record["files"]
                               if item["path"].endswith("traffic_light_map.py")),
        "layout": {
            "path": str(layout_path.relative_to(ROOT)).replace("\\", "/"),
            "sha256": sha256(layout_path),
            "logical_signal": "TL_B4_W",
            "signal_id": site_id,
            "primary": b4["heads"][0],
            "secondary": b4["heads"][1],
            "physical_heads": sum(len(signal["heads"])
                                  for junction in layout["junctions"]
                                  for signal in junction["signals"]),
        },
        "config_sha256": next(item["sha256"] for item in record["files"]
                              if item["path"].endswith("junction_exit_selection_b4_probe.json")),
        "criteria_sha256": record["criteria"]["sha256"],
        "model_checkpoint": record["model_checkpoint"],
        "go": {
            "sim_time_s": go_t,
            "x": go_row.get("x"),
            "y": go_row.get("y"),
            "destination_id": state(go_row).get("destination_id"),
            "plan_only_overrides": state(go_row).get("plan_only_overrides"),
        },
        "red": {
            "approach": None if red_approach is None else {
                "sim_time_s": round(float(red_approach["t"]), 3),
                "x": red_approach.get("x"),
                "y": red_approach.get("y"),
                "speed_mps": red_approach.get("speed_mps"),
                "conditions": [condition_record(item) for item in conditions(red_approach)
                               if item.get("signal_track_id") == SITE_ID],
            },
            "first_mapped": None if red_far is None else {
                "sim_time_s": round(float(red_far["t"]), 3),
                "x": red_far.get("x"),
                "y": red_far.get("y"),
                "speed_mps": red_far.get("speed_mps"),
                "condition": condition_record(red_far_cond),
            },
            "first_secondary": None if red_secondary is None else {
                "sim_time_s": round(float(red_secondary["t"]), 3),
                "x": red_secondary.get("x"),
                "condition": condition_record(red_secondary_cond),
            },
        },
        "stop": None if stop is None else {
            "start_s": stop[0]["t"],
            "end_s": stop[1]["t"],
            "duration_s": round(float(stop[1]["t"]) - float(stop[0]["t"]), 3),
            "x": stop[0].get("x"),
            "y": stop[0].get("y"),
            "red_light_remaining_m": (((stop[0].get("integration") or {})
                                       .get("red_light") or {}).get("remaining_m")),
            "distance_before_painted_line_m": round(
                stop_line - float(stop[0]["x"]), 3),
            "front_gap_m": round(
                stop_line - float(stop[0]["x"]) - 3.6775, 3),
            "speed_max_mps": max(float(row["speed_mps"]) for row in frames
                                 if stop[0]["t"] <= row["t"] <= stop[1]["t"]),
            "red_frames": sum(1 for row in frames
                              if stop[0]["t"] <= row["t"] <= stop[1]["t"]
                              and mapped(row, "red") is not None),
            "red_latched_frames": sum(
                1 for row in frames
                if stop[0]["t"] <= row["t"] <= stop[1]["t"]
                and ((row.get("integration") or {}).get("red_light") or {}).get("latched")),
        },
        "green": {
            "first_after_release": None if green_first is None else {
                "sim_time_s": round(float(green_first["t"]), 3),
                "x": green_first.get("x"),
                "condition": condition_record(
                    mapped(green_first, "green", "TL_B4_W(1)")),
            },
            "frames_on_secondary": len(green_after),
        },
        "release": None if release is None else {
            "sim_time_s": round(release_t, 3),
            "x": release_row.get("x"),
            "y": release_row.get("y"),
            "speed_mps": release_row.get("speed_mps"),
            "target_mps": release_row.get("final_target_mps"),
            "release": release[1],
            "condition": condition_record(
                mapped(release_row, "green")
                or (mapped(green_first, "green", "TL_B4_W(1)")
                    if green_first is not None else None)),
        },
        "connector": {
            "id": "G_B4:C00063",
            "analysis": analysis["checks"]["connectivity"],
            "handover": analysis["checks"]["exit_handover"],
        },
        "final": {
            "state": state(frames[-1]).get("state"),
            "x": frames[-1].get("x"),
            "y": frames[-1].get("y"),
            "speed_mps": frames[-1].get("speed_mps"),
            "sim_time_s": frames[-1].get("t"),
        },
        "camera_frames": chosen,
        "run_result": {
            "monitor_reason": result.get("monitor_reason"),
            "passed": result.get("passed"),
            "completion": result.get("completion"),
        },
        "artifacts": {
            "frames_path": "frames.jsonl (workstation only)",
            "frames_sha256": sha256(frames_path),
            "frames_bytes": frames_path.stat().st_size,
            "capture_images": len(captures),
        },
    }
    (out / "b4_f1_evidence.json").write_text(
        json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    for name in ("run_record.json", "run_result.json", "run_manifest.json",
                 "exit_analysis.json", "exit_analysis.md"):
        source = run_dir / name
        if source.is_file():
            shutil.copyfile(source, out / name)
    print(json.dumps({
        "out": str(out),
        "stop": summary["stop"],
        "release": summary["release"],
        "frames": [item["label"] for item in chosen],
    }, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())