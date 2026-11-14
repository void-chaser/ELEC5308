"""ELEC5308 Week-6 Submission — Object Tracking"""
import numpy as np
from scipy.optimize import linear_sum_assignment
from elec5308_tracking import match_tracks_to_gt, generate_synthetic_sequence

def compute_iou(box1: list, box2: list) -> float:
    """
    Compute Intersection over Union between two bounding boxes.

    Parameters
    ----------
    box1, box2 : list [x1, y1, x2, y2]

    Returns
    -------
    float in [0, 1]
    """
    # ── TODO: implement IoU ──────────────────────────────────
    # Hint: intersection top-left = max(x1s), max(y1s)
    #       intersection bottom-right = min(x2s), min(y2s)

    # Intersection rectangle coordinates
    inter_x1 = max(box1[0], box2[0])
    inter_y1 = max(box1[1], box2[1])
    inter_x2 = min(box1[2], box2[2])
    inter_y2 = min(box1[3], box2[3])

    # Intersection dimensions
    inter_width = max(0, inter_x2 - inter_x1)
    inter_height = max(0, inter_y2 - inter_y1)

    intersection_area = inter_width * inter_height

    # Areas of the two bounding boxes
    area1 = max(0, box1[2] - box1[0]) * max(0, box1[3] - box1[1])
    area2 = max(0, box2[2] - box2[0]) * max(0, box2[3] - box2[1])

    # Union: A + B - overlapping area
    union_area = area1 + area2 - intersection_area

    # Avoid division by zero
    if union_area <= 0:
        return 0.0

    return intersection_area / union_area
    # raise NotImplementedError("Implement compute_iou")
    # ─────────────────────────────────────────────────────────


def build_cost_matrix(track_boxes: list, det_boxes: list) -> np.ndarray:
    """
    Build a cost matrix C where C[i, j] = 1 - IoU(track_boxes[i], det_boxes[j]).

    Parameters
    ----------
    track_boxes : list of [x1,y1,x2,y2]   – predicted box per track
    det_boxes   : list of [x1,y1,x2,y2]   – raw detector boxes this frame

    Returns
    -------
    np.ndarray  shape (n_tracks, n_detections)
    """
    # ── TODO: implement build_cost_matrix ───────────────────
    tracks = len(track_boxes)
    detections = len(det_boxes)

    cost_matrix = np.zeros((tracks, detections), dtype = float)

    for track_index in range(tracks):
        for detection_index in range(detections):
            iou = compute_iou(track_boxes[track_index], det_boxes[detection_index])
            cost_matrix[track_index, detection_index] = 1 - iou

    return cost_matrix

    # raise NotImplementedError("Implement build_cost_matrix")
    # ─────────────────────────────────────────────────────────


def associate_detections(cost_matrix: np.ndarray, threshold: float = 0.3):
    """
    Run the Hungarian algorithm on cost_matrix and filter by IoU threshold.

    Parameters
    ----------
    cost_matrix : np.ndarray  shape (n_tracks, n_dets)
                  cost[i,j] = 1 - IoU(track_i, det_j)
    threshold   : float  – minimum acceptable IoU (pairs below this are unmatched)

    Returns
    -------
    matched         : list of [track_idx, det_idx]
    unmatched_tracks: list of track indices with no match
    unmatched_dets  : list of detection indices with no match
    """
    # Edge case: empty inputs
    if cost_matrix.shape[0] == 0:
        return [], [], list(range(cost_matrix.shape[1]))
    if cost_matrix.shape[1] == 0:
        return [], list(range(cost_matrix.shape[0])), []

    # ── TODO: implement associate_detections ─────────────────
    # Steps:
    # 1. Call linear_sum_assignment(cost_matrix) to get row_ind, col_ind
    row_ind, col_ind = linear_sum_assignment(cost_matrix)
    # 2. For each (r, c) pair: accept if cost_matrix[r, c] <= 1 - threshold
    matched = []
    unmatched_tracks = list(range(cost_matrix.shape[0]))
    unmatched_dets = list(range(cost_matrix.shape[1]))

    for row, col in zip(row_ind, col_ind):
        if cost_matrix[row, col] <= 1 - threshold:
            matched.append([row, col])
            unmatched_tracks.remove(row)
            unmatched_dets.remove(col)

    # 3. Collect unmatched_tracks (rows not in any accepted pair)
    # 4. Collect unmatched_dets (cols not in any accepted pair)
    # 5. Return matched (list of [r, c] lists), unmatched_tracks, unmatched_dets
    return matched, unmatched_tracks, unmatched_dets


    # raise NotImplementedError("Implement associate_detections")
    # ─────────────────────────────────────────────────────────


def compute_mota(gt_sequence: list, pred_sequence: list,
                 iou_threshold: float = 0.5) -> float:
    """
    Compute Multiple Object Tracking Accuracy (MOTA).

    Parameters
    ----------
    gt_sequence   : list[dict]  – {track_id: [x1,y1,x2,y2]} per frame
    pred_sequence : list[dict]  – {track_id: [x1,y1,x2,y2]} per frame
    iou_threshold : float       – minimum IoU to count as a match

    Returns
    -------
    float  – MOTA score (can be negative; 1.0 is perfect)
    """
    total_fp = 0
    total_fn = 0
    total_idsw = 0
    total_gt = 0
    gt_to_last_pred = {}   # gt_id → last matched pred_id (for ID-switch detection)

    for gt_frame, pred_frame in zip(gt_sequence, pred_sequence):
        total_gt += len(gt_frame)

        # Library helper: match_tracks_to_gt(gt_frame, pred_frame, iou_fn, threshold)
        # Returns: (matched, fp_ids, fn_ids)
        # 'matched' is a list of (pred_id, gt_id) tuples.
        # ── TODO: implement compute_mota ────────────────────────────────────
        matched, fp_ids, fn_ids = match_tracks_to_gt(gt_frame, pred_frame, compute_iou, iou_threshold)

        total_fp += len(fp_ids)
        total_fn += len(fn_ids)

        for pred_id, gt_id in matched:
            if (gt_id in gt_to_last_pred and gt_to_last_pred[gt_id] != pred_id):
                total_idsw += 1

            gt_to_last_pred[gt_id] = pred_id


        # raise NotImplementedError("Implement compute_mota")
        # ────────────────────────────────────────────────────────────────────

    return 1.0 - (total_fn + total_fp + total_idsw) / max(total_gt, 1)

