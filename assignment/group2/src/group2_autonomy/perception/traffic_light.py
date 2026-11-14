"""Traffic-light crop colour recognition and independent temporal confirmation."""

import math
from dataclasses import replace
from typing import ClassVar

import cv2
import numpy as np

from group2_autonomy.core.types import Detection, TrafficCondition

from .sign_tracking import TrafficSignTracker


class TrafficLightRecognizer:
    """Recognise illuminated red/yellow/green pixels inside a detected lamp.

    A small or ambiguous crop remains unknown. This is a configurable HSV
    baseline, not an assignment of the signal to the ego road or stop line.
    """

    def __init__(
        self,
        *,
        min_color_pixels: int = 4,
        min_color_fraction: float = 0.01,
        dominance_ratio: float = 1.5,
        min_saturation: int = 100,
        min_value: int = 150,
    ):
        if (
            isinstance(min_color_pixels, bool)
            or not isinstance(min_color_pixels, int)
            or min_color_pixels < 1
        ):
            raise ValueError("min_color_pixels must be positive")
        if not 0 < min_color_fraction <= 1:
            raise ValueError("min_color_fraction must be in (0, 1]")
        if not math.isfinite(dominance_ratio) or dominance_ratio <= 1:
            raise ValueError("dominance_ratio must exceed one")
        if not 0 <= min_saturation <= 255 or not 0 <= min_value <= 255:
            raise ValueError("HSV thresholds must be in [0, 255]")
        self.min_color_pixels = min_color_pixels
        self.min_color_fraction = min_color_fraction
        self.dominance_ratio = dominance_ratio
        self.min_saturation = min_saturation
        self.min_value = min_value

    def recognize(self, image: np.ndarray, detection: Detection) -> TrafficCondition:
        condition = TrafficCondition(
            "traffic_light", "unknown", 0.0, bounding_box=detection.bounding_box
        )
        x1, y1, x2, y2 = detection.bounding_box
        if not all(math.isfinite(v) for v in (x1, y1, x2, y2)):
            return condition
        h, w = image.shape[:2]
        left, top = max(0, int(x1)), max(0, int(y1))
        right, bottom = min(w, math.ceil(x2)), min(h, math.ceil(y2))
        if left >= right or top >= bottom:
            return condition
        crop = image[top:bottom, left:right]
        hsv = cv2.cvtColor(crop, cv2.COLOR_RGB2HSV)
        hue, saturation, value = cv2.split(hsv)
        bright = (saturation >= self.min_saturation) & (value >= self.min_value)
        masks = {
            "red": bright & ((hue <= 10) | (hue >= 170)),
            "yellow": bright & (hue >= 15) & (hue <= 35),
            "green": bright & (hue >= 40) & (hue <= 90),
        }
        # Count only the largest connected luminous blob per colour.
        # Summing all coloured pixels used to let dispersed reflections,
        # overlays and the pixels of a second lamp outweigh the real bulb,
        # and the all-pixel median shifted its estimated physical position.
        # Do NOT morphologically open the mask: distant Webots bulbs can be
        # only a few pixels across.
        blobs = []
        for state, mask in masks.items():
            n_labels, _, stats, centers = cv2.connectedComponentsWithStats(
                mask.astype(np.uint8), connectivity=8
            )
            if n_labels < 2:
                continue
            largest = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
            area = int(stats[largest, cv2.CC_STAT_AREA])
            cx, cy = centers[largest]
            blobs.append((area, state, float(cx), float(cy)))
        if not blobs:
            return condition
        blobs.sort(reverse=True)
        area, state, cx, cy = blobs[0]
        runner_up = blobs[1][0] if len(blobs) > 1 else 0
        required = max(
            self.min_color_pixels, crop.shape[0] * crop.shape[1] * self.min_color_fraction
        )
        if area < required or area < self.dominance_ratio * max(1, runner_up):
            return condition
        # A crop containing two similarly sized bulbs of the *same* colour
        # is also ambiguous; neither bulb may borrow the other's map ID.
        labels_count, _, stats, _ = cv2.connectedComponentsWithStats(
            masks[state].astype(np.uint8), connectivity=8
        )
        same_colour_areas = sorted(
            (int(stats[i, cv2.CC_STAT_AREA]) for i in range(1, labels_count)),
            reverse=True,
        )
        if (
            len(same_colour_areas) > 1
            and same_colour_areas[1] >= required
            and same_colour_areas[1] * self.dominance_ratio > area
        ):
            return condition
        purity = area / max(1, sum(blob[0] for blob in blobs))
        return replace(
            condition,
            state=state,
            confidence=min(detection.confidence, purity),
            signal_lit_pixel=(left + cx + 0.5, top + cy + 0.5),
        )


    def diagnostic_votes(
        self, image: np.ndarray, detection: Detection,
    ) -> tuple[dict[str, int], float]:
        """Inspect the same HSV thresholds without altering recognition.

        Called only by the Webots diagnostic sampler, never by the planner.
        It distinguishes missing lit pixels from temporal confirmation loss.
        """
        counts = {"red": 0, "yellow": 0, "green": 0}
        x1, y1, x2, y2 = detection.bounding_box
        h, w = image.shape[:2]
        left, top = max(0, int(x1)), max(0, int(y1))
        right, bottom = min(w, math.ceil(x2)), min(h, math.ceil(y2))
        if left >= right or top >= bottom:
            return counts, float(self.min_color_pixels)
        crop = image[top:bottom, left:right]
        hsv = cv2.cvtColor(crop, cv2.COLOR_RGB2HSV)
        hue, sat, value = cv2.split(hsv)
        bright = (sat >= self.min_saturation) & (value >= self.min_value)
        counts["red"] = int(np.count_nonzero(bright & ((hue <= 10) | (hue >= 170))))
        counts["yellow"] = int(np.count_nonzero(bright & (hue >= 15) & (hue <= 35)))
        counts["green"] = int(np.count_nonzero(bright & (hue >= 40) & (hue <= 90)))
        required = max(self.min_color_pixels, crop.shape[0] * crop.shape[1] * self.min_color_fraction)
        return counts, float(required)

class TrafficLightProcessor:
    """Use fresh detections only; each light has independent state history."""

    def __init__(
        self,
        recognizer: TrafficLightRecognizer | None = None,
        tracker: TrafficSignTracker | None = None,
    ):
        self.recognizer = recognizer or TrafficLightRecognizer()
        self.tracker = tracker or TrafficSignTracker(
            min_confidence=0.3, unknown_condition_type="traffic_light"
        )
        # Opt-in diagnostics in Webots; no extra HSV passes in normal runtime.
        self.debug = False
        self._debug_updates = 0

    def process(
        self, image: np.ndarray, detections: tuple[Detection, ...]
    ) -> tuple[TrafficCondition, ...]:
        light_detections = tuple(
            detection for detection in detections
            if detection.class_name == "traffic_light"
        )
        conditions = tuple(
            self.recognizer.recognize(image, detection)
            for detection in light_detections
        )
        confirmed = self.tracker.update(conditions)
        # Emit the stable one-to-one IoU identity of the *physical detection*
        # across red->yellow->green. The planner must never clear a cached red
        # merely because an unrelated green is at a similar apparent distance.
        match_ids = getattr(self.tracker, "last_match_ids", ())
        if len(match_ids) != len(conditions):
            match_ids = (None,) * len(conditions)
        result = tuple(
            replace(
                c if c.state == raw.state else replace(c, state="unknown"),
                signal_track_id=track_id,
                signal_lit_pixel=raw.signal_lit_pixel
                if c.state == raw.state else None,
            )
            for c, raw, track_id in zip(confirmed, conditions, match_ids, strict=True)
        )

        # The overlay cannot show which step lost a light. Sample the *raw*
        # RGB frame prior to any boxes/text being drawn, at ~1.5 s intervals
        # (20 Hz camera). Do not flood the console or alter the prediction.
        if self.debug and light_detections:
            self._debug_updates += 1
            if self._debug_updates <= 3 or self._debug_updates % 30 == 0:
                for detection, raw, tracked, visible in zip(
                    light_detections, conditions, confirmed, result, strict=True
                ):
                    votes, required = self.recognizer.diagnostic_votes(image, detection)
                    bbox = tuple(round(float(v), 1) for v in detection.bounding_box)
                    print(
                        "[traffic-light-debug] "
                        f"box={bbox} det_conf={detection.confidence:.2f} "
                        f"pixels={votes} required={required:.1f} "
                        f"raw={raw.state}/{raw.confidence:.2f} "
                        f"tracked={tracked.state}/{tracked.confidence:.2f} "
                        f"output={visible.state}/{visible.confidence:.2f}"
                    )
        return result

    def reset(self) -> None:
        self.tracker.reset()
        self._debug_updates = 0

class ElevatedTrafficLightDistanceEstimator:
    """Webots-only lamp-height projection to a pre-crosswalk stopping reference.

    The city/test worlds place bulb centres at heights of 4.978 m (red),
    4.408 m (yellow), and 3.838 m (green) above the road: pole base 0.158 m
    + housing centre 4.25 m +/- 0.57 m.  Use the *lit bulb pixels* rather than
    the box bottom (which would incorrectly assume a ground-level object).
    Only the Webots demo opts into this known-world geometry.

    The returned condition distance is from the ego vehicle origin to a
    virtual stopping line 8 m *before* the signal pole. BasicPlanner removes
    the front overhang and applies its existing 1 m stand-off. In the B3 world
    the near edges of the crosswalks are 5.6-7.56 m before the pole.
    """

    BULB_HEIGHTS_M: ClassVar[dict[str, float]] = {"red": 4.978, "yellow": 4.408, "green": 3.838}

    def __init__(
        self,
        *,
        lamp_to_crosswalk_m: float = 8.0,
        max_lateral_offset_m: float = 10.0,
        max_lamp_range_m: float = 120.0,
    ) -> None:
        for name, value in (
            ("lamp_to_crosswalk_m", lamp_to_crosswalk_m),
            ("max_lateral_offset_m", max_lateral_offset_m),
            ("max_lamp_range_m", max_lamp_range_m),
        ):
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(f"{name} must be positive and finite")
        self.lamp_to_crosswalk_m = float(lamp_to_crosswalk_m)
        self.max_lateral_offset_m = float(max_lateral_offset_m)
        self.max_lamp_range_m = float(max_lamp_range_m)

    def estimate(
        self,
        image: np.ndarray,
        condition: TrafficCondition,
        camera_info: dict | None,
    ) -> TrafficCondition:
        """Keep distance unknown when projection or signal association is unsafe."""
        state = condition.state.lower()
        if (
            state not in self.BULB_HEIGHTS_M
            or condition.bounding_box is None
            or camera_info is None
            or camera_info.get("projection_model") != "perspective"
        ):
            return condition

        try:
            height_m = float(camera_info["camera_height_m"])
            pitch = float(camera_info["camera_pitch_rad"])
            hfov = float(camera_info["horizontal_fov_rad"])
            vfov = float(camera_info["vertical_fov_rad"])
            forward_offset = float(camera_info.get("camera_forward_offset_m", 0.0))
            x1, y1, x2, y2 = map(float, condition.bounding_box)
        except (KeyError, TypeError, ValueError, OverflowError):
            return condition

        if (
            not all(math.isfinite(v) for v in (
                height_m, pitch, hfov, vfov, forward_offset, x1, y1, x2, y2
            ))
            or height_m >= self.BULB_HEIGHTS_M[state]
            or not 0.0 < hfov < math.pi
            or not 0.0 < vfov < math.pi
            or forward_offset < 0.0
        ):
            return condition

        h, w = image.shape[:2]
        left, top = max(0, int(x1)), max(0, int(y1))
        right, bottom = min(w, math.ceil(x2)), min(h, math.ceil(y2))
        if right <= left or bottom <= top:
            return condition

        # Match the HSV ranges used by TrafficLightRecognizer. Reject a crop
        # without enough illuminated pixels instead of inventing a distance.
        hsv = cv2.cvtColor(image[top:bottom, left:right], cv2.COLOR_RGB2HSV)
        hue, saturation, value = cv2.split(hsv)
        bright = (saturation >= 100) & (value >= 150)
        if state == "red":
            mask = bright & ((hue <= 10) | (hue >= 170))
        elif state == "yellow":
            mask = bright & (hue >= 15) & (hue <= 35)
        else:
            mask = bright & (hue >= 40) & (hue <= 90)
        ys, xs = np.nonzero(mask)
        if len(xs) < 4:
            return condition

        lamp_x = left + float(np.median(xs)) + 0.5
        lamp_y = top + float(np.median(ys)) + 0.5
        fx = w / (2.0 * math.tan(hfov / 2.0))
        fy = h / (2.0 * math.tan(vfov / 2.0))
        # Positive camera_pitch_rad points down; an elevated lamp must
        # project *above* the camera horizon after pitch compensation.
        elevation = math.atan((h / 2.0 - lamp_y) / fy) - pitch
        if elevation <= 0.005 or elevation >= math.pi / 2.0:
            return condition

        pole_from_camera_m = (
            self.BULB_HEIGHTS_M[state] - height_m
        ) / math.tan(elevation)
        if not 0.0 < pole_from_camera_m <= self.max_lamp_range_m:
            return condition

        # Ignore far-off sideways signals, which may govern the other road.
        lateral_m = (w / 2.0 - lamp_x) * pole_from_camera_m / fx
        if abs(lateral_m) > self.max_lateral_offset_m:
            return condition

        virtual_line_m = max(
            0.0,
            pole_from_camera_m + forward_offset - self.lamp_to_crosswalk_m,
        )
        return replace(condition, distance_m=virtual_line_m)

