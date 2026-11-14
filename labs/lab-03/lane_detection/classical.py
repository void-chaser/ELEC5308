"""
lane_detection/classical.py
----------------------------
Classical (non-deep-learning) lane detection pipeline.

Pipeline stages
---------------
1. HSV colour thresholding  – isolate white and yellow lane markings.
2. Canny edge detection     – find sharp intensity gradients.
3. ROI masking              – discard pixels outside the driving trapezoid.
4. Probabilistic Hough      – aggregate edge pixels into line segments.
5. Lane line fitting        – separate left / right and fit polynomials.
6. Inverse Perspective Mapping (IPM / BEV) – warp to bird's-eye view.

All functions operate on OpenCV-style BGR images (numpy uint8 arrays).

University of Sydney – ELEC5308 Intelligent Information Engineering Practice
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

import cv2
import numpy as np


# ---------------------------------------------------------------------------
# Configuration dataclass
# ---------------------------------------------------------------------------

@dataclass
class ClassicalConfig:
    """
    Tunable parameters for the classical lane detection pipeline.

    All threshold and fraction values can be adjusted in the notebook
    to explore their effect on detection quality.
    """

    # ── HSV thresholds ──────────────────────────────────────────────────
    # White lane markings (low saturation, high value)
    white_lower: Tuple[int, int, int] = (0,   0,   200)
    white_upper: Tuple[int, int, int] = (180, 30,  255)

    # Yellow lane markings
    yellow_lower: Tuple[int, int, int] = (15,  80,  100)
    yellow_upper: Tuple[int, int, int] = (35, 255,  255)

    # ── Canny parameters ────────────────────────────────────────────────
    blur_ksize: int  = 5     # Gaussian blur kernel size (must be odd)
    canny_low:  int  = 50    # lower hysteresis threshold
    canny_high: int  = 150   # upper hysteresis threshold

    # ── ROI (trapezoid, relative to image H × W) ────────────────────────
    roi_top_fraction:       float = 0.60   # y-position of trapezoid top
    roi_top_width_fraction: float = 0.45   # width ratio at trapezoid top

    # ── Probabilistic Hough transform ───────────────────────────────────
    hough_rho:             float = 1.0
    hough_theta:           float = np.pi / 180
    hough_threshold:       int   = 30
    hough_min_line_length: int   = 30
    hough_max_line_gap:    int   = 200

    # ── Lane-slope filter ───────────────────────────────────────────────
    min_slope: float = 0.3   # ignore near-horizontal segments

    # ── IPM source trapezoid (relative fractions) ───────────────────────
    ipm_src_top_fraction:       float = 0.62
    ipm_src_top_width_fraction: float = 0.46
    ipm_dst_margin:             float = 0.25   # left/right margin in BEV


# ---------------------------------------------------------------------------
# Stage 1 – HSV colour thresholding
# ---------------------------------------------------------------------------

def hsv_threshold(
    image_bgr: np.ndarray,
    cfg: ClassicalConfig,
) -> np.ndarray:
    """
    Isolate lane-coloured pixels via HSV thresholding.

    HSV separates hue (colour identity) from saturation and value (brightness),
    making it far more robust to changing illumination than raw RGB.

    Returns
    -------
    mask : np.ndarray  shape (H, W) dtype uint8  — 255 inside lane colours.
    """
    hsv = cv2.cvtColor(image_bgr, cv2.COLOR_BGR2HSV)

    white_mask  = cv2.inRange(
        hsv,
        np.array(cfg.white_lower,  dtype=np.uint8),
        np.array(cfg.white_upper,  dtype=np.uint8),
    )
    yellow_mask = cv2.inRange(
        hsv,
        np.array(cfg.yellow_lower, dtype=np.uint8),
        np.array(cfg.yellow_upper, dtype=np.uint8),
    )
    return cv2.bitwise_or(white_mask, yellow_mask)


# ---------------------------------------------------------------------------
# Stage 2 – Canny edge detection
# ---------------------------------------------------------------------------

def canny_edges(
    image_bgr:    np.ndarray,
    cfg:          ClassicalConfig,
    colour_mask:  Optional[np.ndarray] = None,
) -> np.ndarray:
    """
    Greyscale conversion → Gaussian blur → Canny edge detector.

    If ``colour_mask`` is provided, the blurred image is masked before
    Canny so that only lane-coloured regions are searched for edges.

    Returns
    -------
    edges : np.ndarray  shape (H, W) dtype uint8 — 255 at edge pixels.
    """
    grey    = cv2.cvtColor(image_bgr, cv2.COLOR_BGR2GRAY)
    blurred = cv2.GaussianBlur(
        grey, (cfg.blur_ksize, cfg.blur_ksize), 0
    )
    if colour_mask is not None:
        blurred = cv2.bitwise_and(blurred, blurred, mask=colour_mask)

    return cv2.Canny(blurred, cfg.canny_low, cfg.canny_high)


# ---------------------------------------------------------------------------
# Stage 3 – Region of Interest masking
# ---------------------------------------------------------------------------

def make_roi_mask(
    image_shape: Tuple[int, int],
    cfg:         ClassicalConfig,
) -> np.ndarray:
    """
    Build a trapezoid binary mask covering the expected lane area.

    The vehicle is moving forward, so the lane is most likely to appear
    in the lower-centre of the image.  Everything outside this region is
    noise for the purpose of lane detection.

    Parameters
    ----------
    image_shape : (H, W) or (H, W, C) — only H and W are used.
    cfg         : ClassicalConfig

    Returns
    -------
    mask : np.ndarray  shape (H, W) dtype uint8 — 255 inside the ROI.
    """
    H, W = image_shape[:2]
    mask = np.zeros((H, W), dtype=np.uint8)

    top_y    = int(H * cfg.roi_top_fraction)
    x_offset = int(W * (0.5 - cfg.roi_top_width_fraction / 2))

    pts = np.array([
        [0,             H      ],   # bottom-left
        [W,             H      ],   # bottom-right
        [W - x_offset,  top_y  ],   # top-right
        [x_offset,      top_y  ],   # top-left
    ], dtype=np.int32)

    cv2.fillPoly(mask, [pts], 255)
    return mask


def apply_roi(
    edges:    np.ndarray,
    roi_mask: np.ndarray,
) -> np.ndarray:
    """Retain only edge pixels inside the ROI trapezoid."""
    return cv2.bitwise_and(edges, edges, mask=roi_mask)


# ---------------------------------------------------------------------------
# Stage 4 – Hough transform
# ---------------------------------------------------------------------------

def hough_lines(
    masked_edges: np.ndarray,
    cfg:          ClassicalConfig,
) -> Optional[np.ndarray]:
    """
    Run the probabilistic Hough line transform.

    Each detected segment is represented as (x1, y1, x2, y2).

    Returns
    -------
    lines : np.ndarray shape (N, 1, 4) or (N, 4) depending on OpenCV build,
            or None if no lines found.
    """
    return cv2.HoughLinesP(
        masked_edges,
        rho=cfg.hough_rho,
        theta=cfg.hough_theta,
        threshold=cfg.hough_threshold,
        minLineLength=cfg.hough_min_line_length,
        maxLineGap=cfg.hough_max_line_gap,
    )


def _unpack_segment(seg: np.ndarray) -> Tuple[int, int, int, int]:
    """
    Safely unpack a Hough segment regardless of its shape.

    ``cv2.HoughLinesP`` returns either shape (1, 4) or (4,) depending on
    the OpenCV / NumPy version.  Using ``seg.flatten()`` normalises both.
    """
    x1, y1, x2, y2 = seg.flatten()[:4]
    return int(x1), int(y1), int(x2), int(y2)


def separate_lanes(
    lines:       Optional[np.ndarray],
    image_shape: Tuple[int, int],
    cfg:         ClassicalConfig,
) -> Tuple[List[Tuple[int, int]], List[Tuple[int, int]]]:
    """
    Separate Hough segments into left-lane and right-lane point clouds.

    Discrimination logic
    --------------------
    * Negative slope + left of image centre  → left lane.
    * Positive slope + right of image centre → right lane.
    * |slope| < min_slope                   → discarded (near-horizontal).

    Returns
    -------
    left_pts, right_pts : lists of (x, y) tuples.
    """
    H, W   = image_shape[:2]
    mid_x  = W / 2
    left_pts, right_pts = [], []

    if lines is None:
        return left_pts, right_pts

    for seg in lines:
        # Works for both (1, 4) and (4,) segment shapes across OpenCV builds
        x1, y1, x2, y2 = _unpack_segment(seg)
        if x2 == x1:
            continue                          # vertical — undefined slope
        slope = (y2 - y1) / (x2 - x1)
        if abs(slope) < cfg.min_slope:
            continue
        if slope < 0 and x1 < mid_x and x2 < mid_x:
            left_pts.extend([(x1, y1), (x2, y2)])
        elif slope > 0 and x1 > mid_x and x2 > mid_x:
            right_pts.extend([(x1, y1), (x2, y2)])

    return left_pts, right_pts


def fit_lane_line(
    pts:   List[Tuple[int, int]],
    H:     int,
    y_top: int,
) -> Optional[Tuple[int, int, int, int]]:
    """
    Fit a single line through a point cloud using least squares.

    Fits ``x = m·y + b`` (y is the independent variable because lane lines
    are closer to vertical than horizontal).

    Returns
    -------
    (x_bottom, y_bottom, x_top, y_top) or None if fitting is not possible.
    """
    if len(pts) < 2:
        return None
    xs, ys = zip(*pts)
    try:
        m, b = np.polyfit(ys, xs, 1)    # x = m*y + b
    except np.linalg.LinAlgError:
        return None

    x_bottom = int(m * H     + b)
    x_top    = int(m * y_top + b)
    return (x_bottom, H, x_top, y_top)


def draw_lanes(
    image_bgr:  np.ndarray,
    left_line:  Optional[Tuple],
    right_line: Optional[Tuple],
    colour:     Tuple[int, int, int] = (0, 255, 0),
    thickness:  int = 4,
) -> np.ndarray:
    """Draw fitted left and right lane lines on a copy of the image."""
    out = image_bgr.copy()
    for line in (left_line, right_line):
        if line is not None:
            x1, y1, x2, y2 = line
            cv2.line(out, (x1, y1), (x2, y2), colour, thickness)
    return out


# ---------------------------------------------------------------------------
# Stage 5 – Inverse Perspective Mapping (IPM / Bird's-Eye View)
# ---------------------------------------------------------------------------

def compute_ipm_matrix(
    image_shape: Tuple[int, int],
    cfg:         ClassicalConfig,
    dst_size:    Optional[Tuple[int, int]] = None,
) -> Tuple[np.ndarray, np.ndarray, Tuple[int, int]]:
    """
    Compute the homography matrices for Inverse Perspective Mapping.

    The trapezoid region in perspective space is mapped to a rectangle
    in bird's-eye-view space so that parallel lane lines appear as
    parallel vertical lines.

    Parameters
    ----------
    image_shape : (H, W) of the source image.
    cfg         : ClassicalConfig.
    dst_size    : (out_H, out_W) of the BEV image; defaults to image_shape.

    Returns
    -------
    M       : 3×3 perspective → BEV homography.
    M_inv   : 3×3 BEV → perspective (inverse) homography.
    dst_size: (out_H, out_W).
    """
    H, W = image_shape[:2]
    if dst_size is None:
        dst_size = (H, W)
    out_H, out_W = dst_size

    top_y  = int(H * cfg.ipm_src_top_fraction)
    x_off  = int(W * (0.5 - cfg.ipm_src_top_width_fraction / 2))

    src = np.float32([
        [x_off,       top_y],   # top-left
        [W - x_off,   top_y],   # top-right
        [W,           H    ],   # bottom-right
        [0,           H    ],   # bottom-left
    ])

    margin = int(out_W * cfg.ipm_dst_margin)
    dst = np.float32([
        [margin,        0     ],   # top-left
        [out_W - margin, 0    ],   # top-right
        [out_W - margin, out_H],   # bottom-right
        [margin,        out_H ],   # bottom-left
    ])

    M     = cv2.getPerspectiveTransform(src, dst)
    M_inv = cv2.getPerspectiveTransform(dst, src)
    return M, M_inv, dst_size


def apply_ipm(
    image_bgr: np.ndarray,
    M:         np.ndarray,
    dst_size:  Tuple[int, int],
) -> np.ndarray:
    """
    Warp an image (or single-channel mask) to bird's-eye view.

    Parameters
    ----------
    image_bgr : Input image (H×W×3) or mask (H×W).
    M         : Homography from ``compute_ipm_matrix``.
    dst_size  : (out_H, out_W).
    """
    out_H, out_W = dst_size
    return cv2.warpPerspective(image_bgr, M, (out_W, out_H))


def apply_ipm_to_mask(
    mask:     np.ndarray,
    M:        np.ndarray,
    dst_size: Tuple[int, int],
) -> np.ndarray:
    """
    Warp a segmentation mask (integer labels) to BEV using NEAREST
    interpolation to preserve class indices.
    """
    out_H, out_W = dst_size
    return cv2.warpPerspective(
        mask.astype(np.uint8), M, (out_W, out_H),
        flags=cv2.INTER_NEAREST,
    )


# ---------------------------------------------------------------------------
# Full pipeline convenience function
# ---------------------------------------------------------------------------

def run_classical_pipeline(
    image_bgr: np.ndarray,
    cfg:       Optional[ClassicalConfig] = None,
) -> Dict:
    """
    Execute the complete classical lane detection pipeline end-to-end.

    Parameters
    ----------
    image_bgr : BGR image (H × W × 3, uint8) — e.g. loaded with cv2.imread.
    cfg       : ClassicalConfig (defaults used if None).

    Returns
    -------
    results : dict with intermediate results at every stage.
    """
    if cfg is None:
        cfg = ClassicalConfig()

    H, W = image_bgr.shape[:2]

    # ── Stage 1: HSV thresholding ────────────────────────────────────
    hsv_mask = hsv_threshold(image_bgr, cfg)

    # ── Stage 2: Canny edge detection ───────────────────────────────
    edges = canny_edges(image_bgr, cfg, colour_mask=hsv_mask)

    # ── Stage 3: ROI masking ─────────────────────────────────────────
    roi_mask     = make_roi_mask((H, W), cfg)
    masked_edges = apply_roi(edges, roi_mask)

    # ── Stage 4: Hough transform + lane fitting ──────────────────────
    lines = hough_lines(masked_edges, cfg)
    y_top = int(H * cfg.roi_top_fraction)

    left_pts,  right_pts  = separate_lanes(lines, (H, W), cfg)
    left_line  = fit_lane_line(left_pts,  H, y_top)
    right_line = fit_lane_line(right_pts, H, y_top)
    lane_overlay = draw_lanes(image_bgr, left_line, right_line)

    # ── Stage 5: IPM / BEV ───────────────────────────────────────────
    M, M_inv, dst_size = compute_ipm_matrix((H, W), cfg)
    bev_image = apply_ipm(image_bgr, M, dst_size)
    bev_edges = apply_ipm(masked_edges, M, dst_size)

    return {
        "image_bgr":      image_bgr,
        "hsv_mask":       hsv_mask,
        "edges":          edges,
        "roi_mask":       roi_mask,
        "masked_edges":   masked_edges,
        "lines":          lines,
        "left_line":      left_line,
        "right_line":     right_line,
        "lane_overlay":   lane_overlay,
        "bev_image":      bev_image,
        "bev_edges":      bev_edges,
        "ipm_matrix":     M,
        "ipm_matrix_inv": M_inv,
        "ipm_dst_size":   dst_size,
    }
