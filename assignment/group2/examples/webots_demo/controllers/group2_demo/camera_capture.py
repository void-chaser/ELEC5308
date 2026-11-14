"""Optional real-camera image capture for an acceptance run.

The normal demo never writes images.  When GROUP2_CAMERA_CAPTURE_DIR is set by
an acceptance runner, this helper saves the current Webots Camera frame at a
fixed simulation-time interval and appends one JSON line to capture_index.jsonl.
The image is produced by Camera.saveImage, i.e. the same buffer the perception
pipeline reads; it is not a re-render or a map overlay.  The normal launcher
strips the environment variables, so this path cannot be inherited by the UI.
"""
from __future__ import annotations

import json
import os
from pathlib import Path

CAPTURE_ENV = "GROUP2_CAMERA_CAPTURE_DIR"
INTERVAL_ENV = "GROUP2_CAMERA_CAPTURE_INTERVAL_S"
DEFAULT_INTERVAL_S = 0.5
MAX_FRAMES = 600


class CameraCapture:
    """Save real camera frames on a simulation-time cadence."""

    def __init__(self, directory: Path, *, interval_s: float = DEFAULT_INTERVAL_S,
                 quality: int = 85) -> None:
        self.directory = Path(directory)
        self.interval_s = max(0.05, float(interval_s))
        self.quality = int(quality)
        self._last_t = None
        self._frames = 0
        self._failed = False
        self.directory.mkdir(parents=True, exist_ok=True)
        self.index_path = self.directory / "capture_index.jsonl"

    @classmethod
    def from_env(cls) -> CameraCapture | None:
        raw = str(os.environ.get(CAPTURE_ENV) or "").strip()
        if not raw:
            return None
        try:
            interval = float(os.environ.get(INTERVAL_ENV) or DEFAULT_INTERVAL_S)
        except (TypeError, ValueError):
            interval = DEFAULT_INTERVAL_S
        return cls(Path(raw), interval_s=interval)

    def maybe_save(self, camera, sim_time: float, *, state=None,
                   planner=None, vision_state=None) -> str | None:
        """Save one frame when the interval elapsed; return its path or None."""
        if self._failed or self._frames >= MAX_FRAMES:
            return None
        now = float(sim_time)
        if self._last_t is not None and now - self._last_t < self.interval_s:
            return None
        path = self.directory / f"t_{now:09.3f}.jpg"
        try:
            status = camera.saveImage(str(path), self.quality)
        except Exception as error:  # noqa: BLE001 - Webots API boundary
            print("[camera-capture] disabled:", repr(error), flush=True)
            self._failed = True
            return None
        if status != 0:
            print("[camera-capture] saveImage status", status, flush=True)
            self._failed = True
            return None
        self._last_t = now
        self._frames += 1
        try:
            release = getattr(planner, "last_red_light_release", None)
            record = {
                "sim_time_s": round(now, 3),
                "image": path.name,
                "state": getattr(vision_state, "state", None),
                "speed_mps": round(float(getattr(state, "speed_mps", 0.0)), 3),
                "red_light_latched": bool(getattr(
                    planner, "_red_light_world_position", None) is not None),
                "red_light_signal_id": getattr(
                    planner, "_red_light_signal_track_id", None),
                "red_light_map_verified": bool(getattr(
                    planner, "_red_light_map_verified", False)),
                "release": release,
            }
            with self.index_path.open("a", encoding="utf-8") as handle:
                handle.write(json.dumps(record, separators=(",", ":"),
                                        allow_nan=False) + "\n")
        except (OSError, TypeError, ValueError):
            # The image is still valid evidence; the index is best effort.
            pass
        return str(path)
