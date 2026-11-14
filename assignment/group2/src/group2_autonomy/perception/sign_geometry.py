"""Conservative shape gate for colour-only supported sign candidates."""

import cv2
import numpy as np

from group2_autonomy.core.types import TrafficCondition

from .traffic_sign import TrafficSignCandidate


class ColorSignGeometryValidator:
    """Supported circular signs and octagonal stop signs need a round/convex outline.

    This gate is used only for colour fallback. YOLO sign boxes retain their
    model evidence. Partial, rectangular or ambiguous coloured objects remain
    unknown instead of acquiring control authority from classifier confidence.
    """

    def accepts(self, image: np.ndarray, candidate: TrafficSignCandidate) -> bool:
        x1, y1, x2, y2 = map(int, candidate.bounding_box)
        h, w = image.shape[:2]
        crop = image[max(0, y1) : min(h, y2), max(0, x1) : min(w, x2)]
        if not crop.size:
            return False
        hsv = cv2.cvtColor(crop, cv2.COLOR_RGB2HSV)
        hue, saturation, value = cv2.split(hsv)
        if candidate.dominant_color == "red":
            colour = (hue <= 10) | (hue >= 170)
        else:
            colour = (hue >= 90) & (hue <= 135)
        mask = (colour & (saturation >= 80) & (value >= 60)).astype(np.uint8) * 255
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            return False
        contour = max(contours, key=cv2.contourArea)
        perimeter = cv2.arcLength(contour, True)
        area = cv2.contourArea(contour)
        if not perimeter or not area:
            return False
        polygon = cv2.approxPolyDP(contour, 0.025 * perimeter, True)
        circularity = 4 * np.pi * area / perimeter**2
        return len(polygon) >= 5 and cv2.isContourConvex(polygon) and circularity >= 0.5

    def accepts_label(
        self, image: np.ndarray, candidate: TrafficSignCandidate, condition: TrafficCondition
    ) -> bool:
        """Reject colour/layout evidence inconsistent with supported sign families.

        A red lit disk alone must not be promoted to a stop sign by the CNN.
        White lettering/digits are required on colour-fallback signs.
        """
        kind = condition.condition_type
        if kind == "unknown_sign":
            return True
        expected = "blue" if kind == "mandatory_direction" else "red"
        if candidate.dominant_color != expected:
            return False
        x1, y1, x2, y2 = map(int, candidate.bounding_box)
        h, w = image.shape[:2]
        crop = image[max(0, y1) : min(h, y2), max(0, x1) : min(w, x2)]
        if not crop.size:
            return False
        hsv = cv2.cvtColor(crop, cv2.COLOR_RGB2HSV)
        hue, saturation, value = cv2.split(hsv)
        colour = ((hue <= 10) | (hue >= 170)) if expected == "red" else ((hue >= 90) & (hue <= 135))
        mask = (colour & (saturation >= 80) & (value >= 60)).astype(np.uint8) * 255
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            return False
        silhouette = np.zeros_like(mask)
        cv2.drawContours(silhouette, [max(contours, key=cv2.contourArea)], -1, 255, -1)
        inside = silhouette > 0
        area = max(1, np.count_nonzero(inside))
        white = inside & (saturation < 70) & (value > 150)
        white_fraction = np.count_nonzero(white) / area
        if kind == "speed_limit":
            return white_fraction >= 0.1 and np.count_nonzero(inside & (value < 90)) / area >= 0.01
        if kind == "stop_sign":
            _, _, stats, _ = cv2.connectedComponentsWithStats(white.astype(np.uint8), 8)
            letters = sum(stat[cv2.CC_STAT_AREA] >= max(2, area * 0.002) for stat in stats[1:])
            return white_fraction >= 0.05 and letters >= 2
        return white_fraction >= 0.05
