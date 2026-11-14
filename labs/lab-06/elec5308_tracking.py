"""
ELEC5308 – Intelligent Information Engineering Practice
Week 6 Lab: Object Tracking — Helper Library

DO NOT MODIFY THIS FILE.
All student implementations belong in the lab notebook.

Contents
--------
1.  KalmanBoxTracker          – Fully-implemented 8-D Kalman filter track
2.  Synthetic data generators – generate_synthetic_sequence, generate_occlusion_sequence,
                                generate_bytetrack_sequence
3.  Visualisation             – visualize_frame, visualize_sequence, plot_trajectories
4.  Evaluation metrics        – match_tracks_to_gt, compute_mota_ref, compute_idf1
5.  Greedy matching           – greedy_match  (used in Optional Task A)
6.  Appearance helpers        – generate_appearance_embeddings  (Optional Task B)
7.  Regression test suite     – run_regression_suite
8.  Utility converters        – bbox helpers
"""

import numpy as np
from scipy.optimize import linear_sum_assignment
import matplotlib
# matplotlib.use('Agg') # Enable only if running in Headless server or using it for Assignment 1
import matplotlib.pyplot as plt
import matplotlib.patches as patches
from matplotlib.lines import Line2D
from collections import defaultdict


# ═══════════════════════════════════════════════════════════════
#  1.  KALMAN BOX TRACKER
# ═══════════════════════════════════════════════════════════════

class KalmanBoxTracker:
    """
    Represents one tracked object as an 8-D Kalman filter state.

    State vector  x = [cx, cy, w, h,  vcx, vcy, vw, vh]
    Observation   z = [cx, cy, w, h]

    Motion model: constant velocity (position += velocity each frame).
    Noise matrices are tuned for typical object-tracking scenarios.

    You do NOT need to understand the Kalman equations in detail.
    Use the public API:
        predict()  → predicted bbox [x1, y1, x2, y2]
        update(bbox) → absorb a matched detection
        get_state()  → current bbox estimate [x1, y1, x2, y2]
        get_velocity() → [vcx, vcy, vw, vh]
    """

    _count: int = 0  # class-level ID counter

    @classmethod
    def reset_count(cls) -> None:
        """Reset the global track ID counter (call at the start of each sequence)."""
        cls._count = 0

    # ── Construction ──────────────────────────────────────────────────────────

    def __init__(self, bbox: list):
        """
        Initialise from a bounding box [x1, y1, x2, y2].
        """
        KalmanBoxTracker._count += 1
        self.id: int = KalmanBoxTracker._count
        self.hits: int = 1           # total matched frames
        self.hit_streak: int = 1     # consecutive matched frames
        self.age: int = 0            # frames since creation
        self.time_since_update: int = 0  # frames since last match
        self.history: list = []      # predicted bboxes when unmatched

        cx, cy, w, h = self._to_center(bbox)

        # ── State transition F (8×8) – constant velocity ──────────────────
        self.F = np.eye(8, dtype=float)
        for i in range(4):
            self.F[i, i + 4] = 1.0

        # ── Observation matrix H (4×8) ─────────────────────────────────────
        self.H = np.zeros((4, 8), dtype=float)
        self.H[:4, :4] = np.eye(4)

        # ── Noise covariances ──────────────────────────────────────────────
        self.Q = np.diag([1., 1., 1., 1., 0.01, 0.01, 0.001, 0.001])
        self.R = np.diag([1., 1., 10., 10.])
        self.P = np.diag([10., 10., 10., 10., 1e4, 1e4, 1e4, 1e4])

        # ── State vector x (8×1) ──────────────────────────────────────────
        self.x = np.zeros((8, 1), dtype=float)
        self.x[:4, 0] = [cx, cy, w, h]

    # ── Public API ────────────────────────────────────────────────────────────

    def predict(self) -> list:
        """
        Advance by one frame using the motion model.
        Returns predicted bounding box [x1, y1, x2, y2].
        """
        self.age += 1
        if self.time_since_update > 0:
            self.hit_streak = 0
        self.time_since_update += 1

        self.x = self.F @ self.x
        self.P = self.F @ self.P @ self.F.T + self.Q

        cx, cy, w, h = self.x[:4, 0]
        pred_bbox = self._to_xyxy(cx, cy, w, h)
        self.history.append(pred_bbox)
        return pred_bbox

    def update(self, bbox: list) -> None:
        """
        Correct the state with a matched detection [x1, y1, x2, y2].
        """
        self.time_since_update = 0
        self.hits += 1
        self.hit_streak += 1
        self.history = []

        cx, cy, w, h = self._to_center(bbox)
        z = np.array([[cx], [cy], [w], [h]], dtype=float)

        y = z - self.H @ self.x                      # innovation
        S = self.H @ self.P @ self.H.T + self.R      # innovation covariance
        K = self.P @ self.H.T @ np.linalg.inv(S)     # Kalman gain
        self.x = self.x + K @ y                       # updated state
        self.P = (np.eye(8) - K @ self.H) @ self.P  # updated covariance

    def get_state(self) -> list:
        """Return current bounding-box estimate [x1, y1, x2, y2]."""
        cx, cy, w, h = self.x[:4, 0]
        return self._to_xyxy(cx, cy, w, h)

    def get_velocity(self) -> list:
        """Return current velocity estimate [vcx, vcy, vw, vh]."""
        return self.x[4:, 0].tolist()

    # ── Conversion helpers ────────────────────────────────────────────────────

    @staticmethod
    def _to_center(bbox):
        x1, y1, x2, y2 = bbox[:4]
        return (x1 + x2) / 2, (y1 + y2) / 2, x2 - x1, y2 - y1

    @staticmethod
    def _to_xyxy(cx, cy, w, h):
        return [cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2]


# ═══════════════════════════════════════════════════════════════
#  2.  SYNTHETIC DATA GENERATORS
# ═══════════════════════════════════════════════════════════════

def generate_synthetic_sequence(
    n_frames: int = 30,
    n_objects: int = 3,
    noise_std: float = 3.0,
    image_size: tuple = (640, 480),
    seed: int = 42,
):
    """
    Generate a multi-object tracking sequence with linear trajectories.

    Returns
    -------
    gt_sequence : list[dict]   – {track_id: [x1,y1,x2,y2]} per frame
    det_sequence: list[dict]   – {det_idx: [x1,y1,x2,y2,conf]} per frame
    """
    rng = np.random.default_rng(seed)
    W, H = image_size

    init_cx = rng.integers(80, 250, size=n_objects).astype(float)
    init_cy = rng.integers(80, 200, size=n_objects).astype(float)
    vx = rng.uniform(-4, 4, size=n_objects)
    vy = rng.uniform(-3, 3, size=n_objects)
    box_w = rng.integers(40, 70, size=n_objects).astype(float)
    box_h = rng.integers(40, 70, size=n_objects).astype(float)

    gt_sequence, det_sequence = [], []

    for frame in range(n_frames):
        gt_frame, det_frame = {}, {}
        det_idx = 0

        for obj_id in range(n_objects):
            cx = init_cx[obj_id] + vx[obj_id] * frame
            cy = init_cy[obj_id] + vy[obj_id] * frame
            bw, bh = box_w[obj_id], box_h[obj_id]

            x1 = max(0.0, cx - bw / 2)
            y1 = max(0.0, cy - bh / 2)
            x2 = min(float(W), cx + bw / 2)
            y2 = min(float(H), cy + bh / 2)

            if x2 <= x1 or y2 <= y1:
                continue

            gt_frame[obj_id + 1] = [x1, y1, x2, y2]

            if rng.random() < 0.90:   # 10 % miss rate
                dx = rng.normal(0, noise_std, 4)
                conf = float(rng.uniform(0.55, 0.98))
                det_frame[det_idx] = [
                    x1 + dx[0], y1 + dx[1], x2 + dx[2], y2 + dx[3], conf
                ]
                det_idx += 1

        gt_sequence.append(gt_frame)
        det_sequence.append(det_frame)

    return gt_sequence, det_sequence


def generate_occlusion_sequence(n_frames: int = 40, seed: int = 7):
    """
    Two pedestrians crossing on a city street — designed to expose
    SORT's ID-switch failure and motivate DeepSORT's appearance features.

    Returns gt_sequence, det_sequence.
    """
    rng = np.random.default_rng(seed)
    W, H = 640, 480
    gt_sequence, det_sequence = [], []

    for frame in range(n_frames):
        gt_frame, det_frame = {}, {}

        # Object 1 moves right; Object 2 moves left — they cross at frame≈20
        cx1 = 80 + frame * 11.5
        cx2 = 560 - frame * 11.5
        cy = 240.0

        for obj_id, cx in enumerate([cx1, cx2], start=1):
            bw, bh = 55, 90
            x1 = cx - bw / 2
            y1 = cy - bh / 2
            x2 = cx + bw / 2
            y2 = cy + bh / 2

            if 0 <= x1 and x2 <= W:
                gt_frame[obj_id] = [x1, y1, x2, y2]
                dx = rng.normal(0, 2, 4)
                conf = float(rng.uniform(0.65, 0.97))
                det_frame[obj_id - 1] = [
                    x1 + dx[0], y1 + dx[1], x2 + dx[2], y2 + dx[3], conf
                ]

        gt_sequence.append(gt_frame)
        det_sequence.append(det_frame)

    return gt_sequence, det_sequence


def generate_bytetrack_sequence(n_frames: int = 30, seed: int = 99):
    """
    Sequence with intentionally mixed confidence scores:
    some detections (representing occluded objects) are below 0.5.
    Used in Optional Task C (ByteTrack).

    Returns gt_sequence, det_sequence.
    Each detection dict value: [x1, y1, x2, y2, confidence].
    """
    rng = np.random.default_rng(seed)
    W, H = 640, 480
    n_objects = 4

    init_cx = np.array([100., 200., 350., 500.], dtype=float)
    init_cy = np.array([100., 300., 200., 350.], dtype=float)
    vx = np.array([6., -5., 4., -3.], dtype=float)
    vy = np.array([3., 2., -2., 3.], dtype=float)
    bw = np.array([60., 50., 65., 55.], dtype=float)
    bh = np.array([80., 70., 75., 85.], dtype=float)

    gt_sequence, det_sequence = [], []

    for frame in range(n_frames):
        gt_frame, det_frame = {}, {}
        det_idx = 0

        for i in range(n_objects):
            cx = init_cx[i] + vx[i] * frame
            cy = init_cy[i] + vy[i] * frame
            x1 = max(0., cx - bw[i] / 2)
            y1 = max(0., cy - bh[i] / 2)
            x2 = min(float(W), cx + bw[i] / 2)
            y2 = min(float(H), cy + bh[i] / 2)

            if x2 <= x1 or y2 <= y1:
                continue

            gt_frame[i + 1] = [x1, y1, x2, y2]

            # Frames 10-18: objects 2 and 3 are partially occluded → low conf
            dx = rng.normal(0, 3, 4)
            if 10 <= frame <= 18 and i in (1, 2):
                conf = float(rng.uniform(0.15, 0.45))   # below threshold
            else:
                conf = float(rng.uniform(0.60, 0.97))

            det_frame[det_idx] = [
                x1 + dx[0], y1 + dx[1], x2 + dx[2], y2 + dx[3], conf
            ]
            det_idx += 1

        gt_sequence.append(gt_frame)
        det_sequence.append(det_frame)

    return gt_sequence, det_sequence


# ═══════════════════════════════════════════════════════════════
#  3.  VISUALISATION
# ═══════════════════════════════════════════════════════════════

_PALETTE = [
    '#e6194b', '#3cb44b', '#4363d8', '#f58231', '#911eb4',
    '#42d4f4', '#f032e6', '#bfef45', '#fabed4', '#469990',
]


def _color(track_id: int) -> str:
    return _PALETTE[(track_id - 1) % len(_PALETTE)]


def visualize_frame(frame_idx, gt_frame, det_frame, pred_frame,
                    ax=None, image_size=(640, 480)):
    """
    Draw one frame: green dashed = GT, grey dotted = raw detection,
    coloured solid = tracker output.
    """
    if ax is None:
        _, ax = plt.subplots(figsize=(8, 5))

    W, H = image_size
    ax.set_xlim(0, W)
    ax.set_ylim(H, 0)   # image-style: y increases downward
    ax.set_aspect('equal')
    ax.set_title(f'Frame {frame_idx}', fontsize=10)
    ax.set_facecolor('#1a1a2e')

    for tid, bb in gt_frame.items():
        x1, y1, x2, y2 = bb
        rect = patches.Rectangle((x1, y1), x2 - x1, y2 - y1,
                                  lw=1.5, edgecolor='#00ff88',
                                  facecolor='none', ls='--')
        ax.add_patch(rect)

    for _, det in det_frame.items():
        x1, y1, x2, y2 = det[:4]
        rect = patches.Rectangle((x1, y1), x2 - x1, y2 - y1,
                                  lw=1, edgecolor='#888888',
                                  facecolor='none', ls=':')
        ax.add_patch(rect)

    for tid, bb in pred_frame.items():
        x1, y1, x2, y2 = bb
        col = _color(tid)
        rect = patches.Rectangle((x1, y1), x2 - x1, y2 - y1,
                                  lw=2, edgecolor=col, facecolor='none')
        ax.add_patch(rect)
        ax.text(x1 + 2, y1 + 12, f'ID {tid}',
                color=col, fontsize=7, fontweight='bold')

    legend = [
        Line2D([0], [0], color='#00ff88', ls='--', lw=1.5, label='Ground truth'),
        Line2D([0], [0], color='#888888', ls=':', lw=1, label='Detection'),
        Line2D([0], [0], color='white', lw=2, label='Tracker output'),
    ]
    ax.legend(handles=legend, loc='upper right', fontsize=6,
              facecolor='#2a2a3e', labelcolor='white')
    return ax


def visualize_sequence(gt_seq, det_seq, pred_seq, frames=None, n_cols=5):
    """
    Grid of frames. Pass frames=[0,5,10,...] to select specific frames.
    """
    if frames is None:
        frames = list(range(len(gt_seq)))
    n = len(frames)
    n_cols = min(n_cols, n)
    n_rows = (n + n_cols - 1) // n_cols

    fig, axes = plt.subplots(n_rows, n_cols, figsize=(3.5 * n_cols, 3 * n_rows),
                              facecolor='#0d0d1a')
    axes = np.array(axes).flatten()

    for k, f_idx in enumerate(frames):
        visualize_frame(
            f_idx,
            gt_seq[f_idx],
            det_seq[f_idx],
            pred_seq[f_idx] if pred_seq else {},
            ax=axes[k]
        )

    for j in range(n, len(axes)):
        axes[j].axis('off')

    plt.tight_layout()
    return fig


def plot_trajectories(gt_seq, pred_seq, title='Track Trajectories',
                      image_size=(640, 480)):
    """Side-by-side ground-truth and tracker trajectory plots."""
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(14, 6),
                                    facecolor='#0d0d1a')
    W, H = image_size

    for ax, seq, label in [(ax1, gt_seq, 'Ground Truth'),
                            (ax2, pred_seq, 'Tracker Output')]:
        trajs = defaultdict(list)
        for fd in seq:
            for tid, bb in fd.items():
                cx = (bb[0] + bb[2]) / 2
                cy = (bb[1] + bb[3]) / 2
                trajs[tid].append((cx, cy))

        for tid, pts in trajs.items():
            xs, ys = zip(*pts)
            col = _color(tid)
            ax.plot(xs, ys, '-o', color=col, markersize=3, lw=1.5)
            ax.annotate(f' ID{tid}', (xs[0], ys[0]), color=col, fontsize=8)

        ax.set_xlim(0, W)
        ax.set_ylim(H, 0)
        ax.set_facecolor('#1a1a2e')
        ax.set_title(label, color='white', fontsize=11)
        ax.tick_params(colors='white')
        ax.set_xlabel('x  (pixels)', color='white')
        ax.set_ylabel('y  (pixels)', color='white')
        for spine in ax.spines.values():
            spine.set_color('#444')

    fig.suptitle(title, color='white', fontsize=13)
    plt.tight_layout()
    return fig


# ═══════════════════════════════════════════════════════════════
#  4.  EVALUATION METRICS  (reference implementations)
# ═══════════════════════════════════════════════════════════════

def _ref_iou(box1, box2):
    """Reference IoU used internally by the library."""
    x1 = max(box1[0], box2[0])
    y1 = max(box1[1], box2[1])
    x2 = min(box1[2], box2[2])
    y2 = min(box1[3], box2[3])
    inter = max(0., x2 - x1) * max(0., y2 - y1)
    a1 = (box1[2] - box1[0]) * (box1[3] - box1[1])
    a2 = (box2[2] - box2[0]) * (box2[3] - box2[1])
    union = a1 + a2 - inter
    return inter / union if union > 0 else 0.0


def match_tracks_to_gt(gt_frame, pred_frame, iou_fn, iou_threshold=0.5):
    """
    Match tracker outputs to ground truth using IoU + Hungarian algorithm.

    Returns
    -------
    matched      : list of (pred_id, gt_id) tuples
    fp_ids       : list of pred_ids with no GT match   (False Positives)
    fn_ids       : list of gt_ids  with no pred match  (False Negatives)
    """
    if not gt_frame or not pred_frame:
        return [], list(pred_frame.keys()), list(gt_frame.keys())

    gt_ids   = list(gt_frame.keys())
    pred_ids = list(pred_frame.keys())

    cost = np.zeros((len(pred_ids), len(gt_ids)))
    for i, pid in enumerate(pred_ids):
        for j, gid in enumerate(gt_ids):
            cost[i, j] = 1.0 - iou_fn(pred_frame[pid], gt_frame[gid])

    rows, cols = linear_sum_assignment(cost)

    matched, mp, mg = [], set(), set()
    for r, c in zip(rows, cols):
        if cost[r, c] <= 1.0 - iou_threshold:
            matched.append((pred_ids[r], gt_ids[c]))
            mp.add(pred_ids[r])
            mg.add(gt_ids[c])

    fp_ids = [p for p in pred_ids if p not in mp]
    fn_ids = [g for g in gt_ids  if g not in mg]
    return matched, fp_ids, fn_ids


def compute_mota_ref(gt_sequence, pred_sequence, iou_threshold=0.5):
    """
    Reference MOTA implementation (uses internal IoU).

    Returns dict: mota, fp, fn, id_switches, total_gt
    """
    total_fp = total_fn = total_idsw = total_gt = 0
    gt_to_last_pred = {}

    for gt_f, pred_f in zip(gt_sequence, pred_sequence):
        total_gt += len(gt_f)
        matched, fp_ids, fn_ids = match_tracks_to_gt(
            gt_f, pred_f, _ref_iou, iou_threshold)
        total_fp += len(fp_ids)
        total_fn += len(fn_ids)
        for pred_id, gt_id in matched:
            if gt_id in gt_to_last_pred and gt_to_last_pred[gt_id] != pred_id:
                total_idsw += 1
            gt_to_last_pred[gt_id] = pred_id

    mota = 1.0 - (total_fn + total_fp + total_idsw) / max(total_gt, 1)
    return dict(mota=mota, fp=total_fp, fn=total_fn,
                id_switches=total_idsw, total_gt=total_gt)


def compute_idf1(gt_sequence, pred_sequence, iou_threshold=0.5):
    """
    Compute IDF1: identity-preserving F1 score.

    IDF1 = 2·IDTP / (2·IDTP + IDFP + IDFN)
    """
    match_counts = defaultdict(lambda: defaultdict(int))
    for gt_f, pred_f in zip(gt_sequence, pred_sequence):
        matched, _, _ = match_tracks_to_gt(gt_f, pred_f, _ref_iou, iou_threshold)
        for pred_id, gt_id in matched:
            match_counts[gt_id][pred_id] += 1

    gt_to_best = {g: max(counts, key=counts.get)
                  for g, counts in match_counts.items()}

    idtp = idfp = idfn = 0
    for gt_f, pred_f in zip(gt_sequence, pred_sequence):
        matched, fp_ids, fn_ids = match_tracks_to_gt(
            gt_f, pred_f, _ref_iou, iou_threshold)
        for pred_id, gt_id in matched:
            if gt_to_best.get(gt_id) == pred_id:
                idtp += 1
            else:
                idfp += 1
        idfp += len(fp_ids)
        idfn += len(fn_ids)

    denom = 2 * idtp + idfp + idfn
    return dict(idf1=2 * idtp / denom if denom else 0.0,
                idtp=idtp, idfp=idfp, idfn=idfn)


def print_metrics(metrics_dict: dict, title: str = 'Tracking Metrics') -> None:
    """Pretty-print a metrics dictionary."""
    width = 46
    print('┌' + '─' * width + '┐')
    print(f'│  {title:<{width-2}}│')
    print('├' + '─' * width + '┤')
    for k, v in metrics_dict.items():
        if isinstance(v, float):
            print(f'│  {k:<20}  {v:>10.4f}           │')
        else:
            print(f'│  {k:<20}  {v:>10}           │')
    print('└' + '─' * width + '┘')


# ═══════════════════════════════════════════════════════════════
#  5.  GREEDY MATCHING  (Optional Task A)
# ═══════════════════════════════════════════════════════════════

def greedy_match(cost_matrix: np.ndarray, threshold: float = 0.5):
    """
    Greedy (row-by-row) assignment on a cost matrix.
    Sort all entries by cost and accept pairs greedily.

    Returns
    -------
    matched         : list of (row_idx, col_idx)
    unmatched_rows  : list of unmatched row indices
    unmatched_cols  : list of unmatched col indices
    """
    if cost_matrix.size == 0:
        return [], list(range(cost_matrix.shape[0])), list(range(cost_matrix.shape[1]))

    matched, used_r, used_c = [], set(), set()
    flat_idx = np.argsort(cost_matrix, axis=None)
    rows, cols = np.unravel_index(flat_idx, cost_matrix.shape)

    for r, c in zip(rows, cols):
        if r in used_r or c in used_c:
            continue
        if cost_matrix[r, c] > threshold:
            break
        matched.append((int(r), int(c)))
        used_r.add(r)
        used_c.add(c)

    unmatched_rows = [r for r in range(cost_matrix.shape[0]) if r not in used_r]
    unmatched_cols = [c for c in range(cost_matrix.shape[1]) if c not in used_c]
    return matched, unmatched_rows, unmatched_cols


# ═══════════════════════════════════════════════════════════════
#  6.  APPEARANCE EMBEDDINGS  (Optional Task B – DeepSORT)
# ═══════════════════════════════════════════════════════════════

def generate_appearance_embeddings(gt_sequence, seed: int = 42) -> dict:
    """
    Simulate 128-D CNN appearance embeddings for each (frame, track_id) pair.

    Real DeepSORT uses a Re-ID CNN.  Here we generate consistent embeddings
    per object identity so that cosine distance is low for the same identity
    and high across different identities.  This lets you experiment with the
    dual-cost formula without a real neural network.

    Returns
    -------
    embeddings : dict { (frame_idx, track_id): np.ndarray shape (128,) }
    """
    rng = np.random.default_rng(seed)
    dim = 128

    # One base embedding per unique track_id
    all_ids = set()
    for gf in gt_sequence:
        all_ids.update(gf.keys())
    base = {tid: rng.standard_normal(dim) for tid in all_ids}
    for tid in base:
        base[tid] /= np.linalg.norm(base[tid])

    embeddings = {}
    for frame_idx, gf in enumerate(gt_sequence):
        for tid in gf:
            noise = rng.standard_normal(dim) * 0.05
            emb = base[tid] + noise
            emb /= np.linalg.norm(emb)
            embeddings[(frame_idx, tid)] = emb

    return embeddings


# ═══════════════════════════════════════════════════════════════
#  7.  REGRESSION TEST SUITE
# ═══════════════════════════════════════════════════════════════

# ── Pre-computed reference values ────────────────────────────────────────────

_IoU_CASES = [
    # (box1, box2,  expected_iou,        description)
    ([0, 0, 10, 10], [0, 0, 10, 10],  1.0,                 "perfect_overlap"),
    ([0, 0, 10, 10], [10, 0, 20, 10], 0.0,                 "no_overlap_touching"),
    ([0, 0, 10, 10], [20, 0, 30, 10], 0.0,                 "no_overlap_separated"),
    ([0, 0, 10, 10], [5, 0, 15, 10],  1 / 3,               "half_horizontal_overlap"),
    ([0, 0, 10, 10], [0, 5, 10, 15],  1 / 3,               "half_vertical_overlap"),
    ([0, 0, 4, 4],   [2, 2, 6, 6],    4 / 28,              "corner_overlap"),
    ([0, 0, 10, 10], [1, 1, 9, 9],    64 / 100,            "inner_box"),
]

_COST_MATRIX_CASE = dict(
    tracks=[
        [0, 0, 10, 10],    # Track 0 – matches Det 0 well
        [20, 20, 30, 30],  # Track 1 – matches Det 1 well
    ],
    detections=[
        [1, 1, 11, 11],    # Det 0 – close to Track 0
        [21, 21, 31, 31],  # Det 1 – close to Track 1
        [200, 200, 220, 220],  # Det 2 – no match for anyone
    ],
    expected_shape=(2, 3),
    # cost[0,0] and cost[1,1] must be the lowest in their respective rows
)

_ASSOC_CASE = dict(
    cost_matrix=np.array([
        [0.05, 0.95, 0.90],
        [0.92, 0.04, 0.91],
        [0.88, 0.89, 0.06],
    ], dtype=float),
    threshold=0.5,
    expected_matched={(0, 0), (1, 1), (2, 2)},
)


def run_regression_suite(
    student_iou_fn,
    student_cost_fn,
    student_assoc_fn,
    student_mota_fn,
    verbose: bool = True,
) -> dict:
    """
    Run the Week-6 regression test suite against four student functions.

    Parameters
    ----------
    student_iou_fn   : compute_iou(box1, box2)  -> float
    student_cost_fn  : build_cost_matrix(tracks, dets) -> np.ndarray
    student_assoc_fn : associate_detections(cost_matrix, threshold) -> (matched, ...)
    student_mota_fn  : compute_mota(gt_seq, pred_seq, iou_threshold) -> float
    verbose          : print coloured pass/fail per test

    Returns
    -------
    results : dict { test_name: bool }
    """
    results = {}
    sep = '─' * 55

    def _pass(name):
        results[name] = True
        if verbose:
            print(f'  ✅  {name}')

    def _fail(name, reason=''):
        results[name] = False
        if verbose:
            print(f'  ❌  {name}' + (f'  →  {reason}' if reason else ''))

    if verbose:
        print(f'\n{sep}')
        print('  ELEC5308 Week-6  Regression Suite')
        print(sep)

    # ── IoU tests ────────────────────────────────────────────────────────────
    if verbose:
        print('\n  [1/4]  compute_iou')

    for box1, box2, expected, desc in _IoU_CASES:
        name = f'iou::{desc}'
        try:
            got = float(student_iou_fn(box1, box2))
            if abs(got - expected) < 1e-4:
                _pass(name)
            else:
                _fail(name, f'expected {expected:.5f}, got {got:.5f}')
        except Exception as exc:
            _fail(name, str(exc))

    # ── Cost matrix test ──────────────────────────────────────────────────────
    if verbose:
        print('\n  [2/4]  build_cost_matrix')

    cc = _COST_MATRIX_CASE
    name = 'cost_matrix::shape'
    try:
        mat = student_cost_fn(cc['tracks'], cc['detections'])
        if mat.shape == cc['expected_shape']:
            _pass(name)
        else:
            _fail(name, f'expected {cc["expected_shape"]}, got {mat.shape}')
    except Exception as exc:
        _fail(name, str(exc))
        mat = None

    name = 'cost_matrix::diagonal_is_cheapest'
    try:
        ok = (mat[0, 0] < mat[0, 1]) and (mat[0, 0] < mat[0, 2]) and \
             (mat[1, 1] < mat[1, 0]) and (mat[1, 1] < mat[1, 2])
        _pass(name) if ok else _fail(name, 'matched pairs not cheapest')
    except Exception as exc:
        _fail(name, str(exc))

    name = 'cost_matrix::range_0_to_1'
    try:
        if mat is not None and np.all(mat >= -1e-6) and np.all(mat <= 1 + 1e-6):
            _pass(name)
        else:
            _fail(name, 'values outside [0,1]')
    except Exception as exc:
        _fail(name, str(exc))

    # ── Association test ──────────────────────────────────────────────────────
    if verbose:
        print('\n  [3/4]  associate_detections')

    ac = _ASSOC_CASE
    name = 'association::optimal_hungarian'
    try:
        matched, unmatched_t, unmatched_d = student_assoc_fn(
            ac['cost_matrix'].copy(), ac['threshold'])
        got_set = {tuple(m) for m in matched}
        if got_set == ac['expected_matched']:
            _pass(name)
        else:
            _fail(name, f'expected {ac["expected_matched"]}, got {got_set}')
    except Exception as exc:
        _fail(name, str(exc))

    name = 'association::no_empty_returned_when_none'
    try:
        empty_cost = np.zeros((0, 3))
        m, ut, ud = student_assoc_fn(empty_cost, 0.5)
        ok = len(m) == 0 and len(ud) == 3
        _pass(name) if ok else _fail(name, f'ut={ut}, ud={ud}')
    except Exception as exc:
        _fail(name, str(exc))

    name = 'association::threshold_respected'
    try:
        high_cost = np.array([[0.9, 0.85], [0.92, 0.88]])
        m, ut, ud = student_assoc_fn(high_cost, 0.5)
        ok = len(m) == 0  # nothing should match above threshold
        _pass(name) if ok else _fail(name, f'expected no matches, got {m}')
    except Exception as exc:
        _fail(name, str(exc))

    # ── MOTA test ─────────────────────────────────────────────────────────────
    if verbose:
        print('\n  [4/4]  compute_mota')

    gt_seq, _ = generate_synthetic_sequence(n_frames=20, n_objects=2, seed=42)
    # Perfect predictions = ground truth itself
    perfect_pred = [{tid: bb for tid, bb in gf.items()} for gf in gt_seq]

    name = 'mota::perfect_tracker_gives_1'
    try:
        mota = float(student_mota_fn(gt_seq, perfect_pred, 0.5))
        if abs(mota - 1.0) < 1e-4:
            _pass(name)
        else:
            _fail(name, f'expected 1.0, got {mota:.4f}')
    except Exception as exc:
        _fail(name, str(exc))

    name = 'mota::empty_predictions_give_negative_or_zero'
    try:
        empty_pred = [{} for _ in gt_seq]
        mota_empty = float(student_mota_fn(gt_seq, empty_pred, 0.5))
        ok = mota_empty <= 0.0
        _pass(name) if ok else _fail(name, f'expected ≤0, got {mota_empty:.4f}')
    except Exception as exc:
        _fail(name, str(exc))

    name = 'mota::range_sanity'
    try:
        gt_seq2, _ = generate_synthetic_sequence(n_frames=15, n_objects=2, seed=7)
        perfect_pred2 = [{tid: bb for tid, bb in gf.items()} for gf in gt_seq2]
        mota2 = float(student_mota_fn(gt_seq2, perfect_pred2, 0.5))
        ok = 0.0 <= mota2 <= 1.0
        _pass(name) if ok else _fail(name, f'MOTA={mota2:.4f} outside valid range')
    except Exception as exc:
        _fail(name, str(exc))

    # ── Summary ────────────────────────────────────────────────────────────────
    n_pass = sum(results.values())
    n_total = len(results)
    if verbose:
        print(f'\n{sep}')
        print(f'  Result:  {n_pass}/{n_total} tests passed')
        if n_pass == n_total:
            print('  🎉  All regression tests passed — safe to submit!')
        else:
            print('  ⚠️   Fix the failing tests before submitting.')
        print(sep + '\n')

    return results


# ═══════════════════════════════════════════════════════════════
#  8.  UTILITY HELPERS
# ═══════════════════════════════════════════════════════════════

def detections_to_list(det_frame: dict) -> list:
    """Convert a detection frame dict → list of [x1,y1,x2,y2,conf]."""
    return [v for v in det_frame.values()]


def tracker_outputs_to_frame_dict(active_tracks: list) -> dict:
    """KalmanBoxTracker list → {track_id: [x1,y1,x2,y2]}."""
    return {t.id: t.get_state() for t in active_tracks}


def summarise_sequence(pred_sequence: list) -> dict:
    """Quick statistics about a predicted tracking sequence."""
    all_ids = set()
    for fd in pred_sequence:
        all_ids.update(fd.keys())
    frames_active = defaultdict(int)
    for fd in pred_sequence:
        for tid in fd:
            frames_active[tid] += 1
    return dict(
        n_frames=len(pred_sequence),
        n_unique_tracks=len(all_ids),
        track_ids=sorted(all_ids),
        avg_track_length=np.mean(list(frames_active.values())) if frames_active else 0,
    )
