"""Small visualisation helper supplied to students."""

from __future__ import annotations
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
import numpy as np


def draw_detections(image, boxes, scores=None, labels=None, ax=None, colour="tab:red"):
    """Draw ``[x1, y1, x2, y2]`` boxes on an image and return the axes."""
    if ax is None:
        _, ax = plt.subplots(figsize=(8, 5))
    ax.imshow(image)
    boxes = np.asarray(boxes, dtype=float)
    scores = None if scores is None else np.asarray(scores, dtype=float)
    labels = None if labels is None else np.asarray(labels)
    for i, (x1, y1, x2, y2) in enumerate(boxes):
        ax.add_patch(Rectangle((x1, y1), x2-x1, y2-y1, fill=False, lw=2, ec=colour))
        parts = []
        if labels is not None:
            parts.append(str(labels[i]))
        if scores is not None:
            parts.append(f"{scores[i]:.2f}")
        if parts:
            ax.text(x1, max(0, y1-3), " ".join(parts), color="white",
                    bbox={"facecolor": colour, "alpha": 0.85, "pad": 2})
    ax.axis("off")
    return ax
