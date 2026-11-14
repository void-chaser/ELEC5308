"""Labelled-frame detection, tracking and hazard evaluation without simulator coupling."""

import json
from collections import defaultdict
from dataclasses import asdict
from pathlib import Path

import cv2
import numpy as np

from group2_autonomy.core.types import PerceptionResult

from .sign_tracking import TrafficSignTracker


def result_record(result: PerceptionResult, *, latency_ms: float) -> dict:
    """Serialize raw/debug outputs and the independently selected hazard subset."""
    return {
        "timestamp": result.timestamp,
        "stop_line_distance_m": result.stop_line_distance_m,
        "latency_ms": latency_ms,
        "detections": [asdict(d) for d in result.detections],
        "hazard_detections": [asdict(d) for d in result.hazard_detections or ()],
        "traffic_conditions": [asdict(c) for c in result.traffic_conditions],
    }


def match_boxes(
    predictions: list[dict], truth: list[dict], *, iou_threshold=0.5, label_key="class_name"
) -> list[tuple[int, int]]:
    """One-to-one, same-class descending-IoU association."""
    pairs = sorted(
        (
            (TrafficSignTracker._iou(p["bounding_box"], t["bounding_box"]), i, j)
            for i, p in enumerate(predictions)
            for j, t in enumerate(truth)
            if p.get(label_key) == t.get(label_key)
        ),
        reverse=True,
    )
    matched_p, matched_t, matches = set(), set(), []
    for score, i, j in pairs:
        if score >= iou_threshold and i not in matched_p and j not in matched_t:
            matched_p.add(i)
            matched_t.add(j)
            matches.append((i, j))
    return matches


class PerceptionEvaluator:
    """Separate unlabelled timing from measured accuracy; never invent ground truth."""

    def __init__(self, *, iou_threshold: float = 0.5):
        if not 0 < iou_threshold <= 1:
            raise ValueError("iou_threshold must be in (0, 1]")
        self.iou_threshold = iou_threshold
        self.counts = defaultdict(lambda: {"tp": 0, "fp": 0, "fn": 0})
        self.latencies = []
        self.frames = 0
        self.labelled_frames = 0
        self.hazard_labelled_frames = 0
        self.traffic_labelled_frames = 0
        self.hazard_counts = {"tp": 0, "fp": 0, "fn": 0}
        self.traffic_counts = {
            "correct_state": 0,
            "wrong_state": 0,
            "unknown_state": 0,
            "missed": 0,
            "false_positive": 0,
        }
        self.previous_ids = {}
        self._last_timestamp = None
        self.id_switches = 0
        self.tracked_matches = 0

    def update(self, record: dict, annotations: dict | None = None) -> None:
        if self._last_timestamp is not None and record["timestamp"] < self._last_timestamp:
            self.previous_ids.clear()
        self._last_timestamp = record["timestamp"]
        self.frames += 1
        self.latencies.append(record["latency_ms"])
        if annotations is None:
            return
        self.labelled_frames += 1
        if "detections" in annotations:
            truth = annotations["detections"]
            predicted = record["detections"]
            matches = match_boxes(predicted, truth, iou_threshold=self.iou_threshold)
            matched_p, matched_t = {i for i, _ in matches}, {j for _, j in matches}
            for i, prediction in enumerate(predicted):
                self.counts[prediction["class_name"]]["tp" if i in matched_p else "fp"] += 1
            for j, target in enumerate(truth):
                if j not in matched_t:
                    self.counts[target["class_name"]]["fn"] += 1
            for i, j in matches:
                target_id = truth[j].get("object_id")
                predicted_id = predicted[i].get("tracking_id")
                if target_id is not None and predicted_id is not None:
                    self.tracked_matches += 1
                    if (
                        target_id in self.previous_ids
                        and self.previous_ids[target_id] != predicted_id
                    ):
                        self.id_switches += 1
                    self.previous_ids[target_id] = predicted_id
            # Hazard labels are required on every road-user truth object;
            # otherwise hazard accuracy for this frame is deliberately skipped.
            road_users = [d for d in truth if d["class_name"] in {"vehicle", "pedestrian"}]
            if all("hazard" in d for d in road_users):
                self.hazard_labelled_frames += 1
                hazards = [d for d in road_users if d["hazard"]]
                selected = record["hazard_detections"]
                matches = match_boxes(selected, hazards, iou_threshold=self.iou_threshold)
                self.hazard_counts["tp"] += len(matches)
                self.hazard_counts["fp"] += len(selected) - len(matches)
                self.hazard_counts["fn"] += len(hazards) - len(matches)
        if "traffic_conditions" in annotations:
            self.traffic_labelled_frames += 1
            truth = annotations["traffic_conditions"]
            predicted = record["traffic_conditions"]
            # Associate by location first: an unknown sign or wrong class still
            # counts as a failed recognition rather than disappearing from metrics.
            neutral_p = [{**p, "object": "traffic"} for p in predicted]
            neutral_t = [{**t, "object": "traffic"} for t in truth]
            matches = match_boxes(
                neutral_p, neutral_t, iou_threshold=self.iou_threshold, label_key="object"
            )
            for i, j in matches:
                p, t = predicted[i], truth[j]
                if p["state"] == "unknown" or p["condition_type"] == "unknown_sign":
                    self.traffic_counts["unknown_state"] += 1
                elif (p["condition_type"], p["state"]) == (t["condition_type"], t["state"]):
                    self.traffic_counts["correct_state"] += 1
                else:
                    self.traffic_counts["wrong_state"] += 1
            self.traffic_counts["missed"] += len(truth) - len(matches)
            self.traffic_counts["false_positive"] += len(predicted) - len(matches)

    @staticmethod
    def _metrics(counts: dict) -> dict:
        tp, fp, fn = counts["tp"], counts["fp"], counts["fn"]
        return {
            **counts,
            "precision": tp / (tp + fp) if tp + fp else None,
            "recall": tp / (tp + fn) if tp + fn else None,
        }

    def report(self) -> dict:
        values = np.asarray(self.latencies)
        return {
            "frames": self.frames,
            "labelled_frames": self.labelled_frames,
            "hazard_labelled_frames": self.hazard_labelled_frames,
            "traffic_labelled_frames": self.traffic_labelled_frames,
            "iou_threshold": self.iou_threshold,
            "mean_latency_ms": float(values.mean()) if len(values) else None,
            "p95_latency_ms": float(np.percentile(values, 95)) if len(values) else None,
            "processing_fps": 1000 / float(values.mean())
            if len(values) and values.mean() > 0
            else None,
            "per_class": {name: self._metrics(counts) for name, counts in self.counts.items()},
            "hazards": self._metrics(self.hazard_counts),
            "traffic": self.traffic_counts,
            "tracked_matches": self.tracked_matches,
            "id_switches": self.id_switches,
            "note": "Accuracy requires labelled frames. Timing excludes rendering and file writes.",
        }


def draw_perception(image_rgb: np.ndarray, record: dict) -> np.ndarray:
    """BGR overlay: grey raw detections, orange hazards, cyan traffic states."""
    image = cv2.cvtColor(image_rgb, cv2.COLOR_RGB2BGR)
    for key, colour in (
        ("detections", (160, 160, 160)),
        ("hazard_detections", (0, 165, 255)),
        ("traffic_conditions", (255, 255, 0)),
    ):
        for item in record[key]:
            if (
                key == "traffic_conditions"
                and item.get("condition_type") == "unknown_sign"
                and item["confidence"] == 0
            ):
                continue  # Rejected colour candidates remain available in JSON.
            if item.get("bounding_box") is None:
                continue
            x1, y1, x2, y2 = map(round, item["bounding_box"])
            cv2.rectangle(image, (x1, y1), (x2, y2), colour, 2)
            label = item.get("class_name", item.get("condition_type", ""))
            if "state" in item:
                label += ":" + item["state"]
            if item.get("tracking_id") is not None:
                label += f" id={item['tracking_id']}"
            cv2.putText(
                image,
                label,
                (max(0, x1), max(15, y1 - 4)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.45,
                colour,
                1,
            )
    return image


class PerceptionRecorder:
    """Record frames and metadata for offline replay; recording is opt-in."""

    def __init__(self, directory: Path):
        self.directory = Path(directory)
        self.directory.mkdir(parents=True, exist_ok=True)
        if (self.directory / "manifest.jsonl").exists():
            raise FileExistsError("Choose a new recording directory to preserve previous frames")
        self.index = 0

    def record(self, frame, result: PerceptionResult, *, latency_ms: float = 0.0) -> None:
        filename = f"frame_{self.index:06d}.jpg"
        path = self.directory / filename
        if not cv2.imwrite(str(path), cv2.cvtColor(frame.image, cv2.COLOR_RGB2BGR)):
            raise OSError(f"Could not write {path}")
        item = {
            "image": filename,
            "timestamp": frame.timestamp,
            "camera_info": dict(frame.camera_info) if frame.camera_info else None,
        }
        if result.lane_result is not None:
            item["lane_result"] = asdict(result.lane_result)
        with (self.directory / "manifest.jsonl").open("a", encoding="utf-8") as file:
            file.write(json.dumps(item) + "\n")
        with (self.directory / "predictions.jsonl").open("a", encoding="utf-8") as file:
            file.write(json.dumps(result_record(result, latency_ms=latency_ms)) + "\n")
        self.index += 1
