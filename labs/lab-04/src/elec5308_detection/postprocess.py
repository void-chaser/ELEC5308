"""Detection post-processing functions.

Students complete only :func:`non_max_suppression` for the mandatory task.
"""

from __future__ import annotations
from dataclasses import dataclass
import numpy as np

from .geometry import box_iou


@dataclass(frozen=True)
class DetectionResult:
    """Indices and arrays retained after post-processing."""

    indices: np.ndarray
    boxes: np.ndarray
    scores: np.ndarray


def _validate_inputs(boxes, scores) -> tuple[np.ndarray, np.ndarray]:
    boxes_arr = np.asarray(boxes, dtype=float)
    scores_arr = np.asarray(scores, dtype=float)

    if boxes_arr.ndim != 2 or boxes_arr.shape[1] != 4:
        raise ValueError("boxes must have shape (N, 4)")
    if scores_arr.ndim != 1:
        raise ValueError("scores must have shape (N,)")
    if len(boxes_arr) != len(scores_arr):
        raise ValueError("boxes and scores must contain the same number of detections")
    return boxes_arr, scores_arr


def non_max_suppression(
    boxes,
    scores,
    confidence_threshold: float = 0.50,
    iou_threshold: float = 0.50,
) -> DetectionResult:
    """Filter low-confidence boxes and suppress overlapping duplicates.

    Parameters
    ----------
    boxes:
        Array-like of shape ``(N, 4)`` in ``[x1, y1, x2, y2]`` format.
    scores:
        Confidence scores of shape ``(N,)``.
    confidence_threshold:
        Discard predictions with scores strictly below this value.
    iou_threshold:
        After choosing the highest-scoring box, suppress any remaining box
        whose IoU with it is strictly greater than this value.

    Returns
    -------
    DetectionResult
        Kept original indices, boxes, and scores, all ordered by descending
        confidence. For tied scores, preserve the lower original index first.

    Mandatory task
    --------------
    Replace ``NotImplementedError`` with a clear NumPy/Python implementation.
    You may call the supplied :func:`box_iou` function. Do not use an NMS
    implementation from torchvision, OpenCV, TensorFlow, or another library.
    """
    boxes_arr, scores_arr = _validate_inputs(boxes, scores)

    

    candidate_index = get_confidence(confidence_threshold, scores_arr)

    if candidate_index is not None:
        candidate_index = sorted(candidate_index, key=lambda i: (-scores_arr[i], i))

    kept_index = []
    candidate_index = get_nms(kept_index, candidate_index, boxes_arr, iou_threshold)

    kept_index = np.asarray(kept_index, dtype=int)
    return DetectionResult(kept_index, boxes_arr[kept_index], scores_arr[kept_index])


    # # TODO: Mandatory task. Implement confidence filtering followed by NMS.
    # raise NotImplementedError("Complete non_max_suppression in postprocess.py")

def get_confidence(confidence_threshold, scores_arr):
    candidate_index = []
    for i in range(len(scores_arr)):
        if scores_arr[i] >= confidence_threshold:
            candidate_index.append(i)

    return candidate_index

def get_nms(kept_index, candidate_index, boxes_arr, iou_threshold):
    while candidate_index:
        current_index = candidate_index.pop(0)

        kept_index.append(current_index)

        remaining_index = []

        for i in candidate_index:
            iou = box_iou(boxes_arr[current_index], boxes_arr[i])
            if iou <= iou_threshold:
                remaining_index.append(i)

        candidate_index = remaining_index

    return kept_index
            

def merge_sort(a:list):
    if len(a) <= 1:
        return a

    mid_index = len(a) // 2

    left = merge_sort(a[0 : mid_index])
    right = merge_sort(a[mid_index : len(a)])

    return merge(left, right)

def merge(left:list, right:list):
    result = []
    i = 0
    j = 0


    while i < len(left) and j < len(right):
        if left[i] <= right[j]:
            result.append(left[i])
            i += 1
        else:
            result.append(right[j])
            j += 1

    result.extend(left[i:])
    result.extend(right[j:])

    return result