"""Coordinate maths for running a detector at a fixed input size, as the
Hailo AI HAT's compiled YOLO models do.

Pure NumPy, no Hailo or ML dependency, so it can be unit-tested anywhere.
The HAT's model takes a fixed square-ish input (640x640 for the YOLOv8
models). A camera frame is letterboxed into that (resized to fit, padded
with grey, aspect ratio kept, the way Ultralytics does it), and the boxes
the model returns have to be mapped back to the original frame's pixels.

The model's on-chip post-processing returns, per class, rows of
`[y_min, x_min, y_max, x_max, score]`, with coordinates normalised 0-1
relative to the model input.
"""

import numpy as np

PAD_VALUE = 114  # the grey Ultralytics pads letterboxed images with


def letterbox_params(orig_w, orig_h, in_w, in_h):
    """How an (orig_w x orig_h) frame fits into the (in_w x in_h) input.

    Returns (scale, pad_x, pad_y, new_w, new_h): the resize factor, the
    left/top padding in input pixels, and the resized size.
    """
    scale = min(in_w / orig_w, in_h / orig_h)
    new_w, new_h = round(orig_w * scale), round(orig_h * scale)
    pad_x, pad_y = (in_w - new_w) // 2, (in_h - new_h) // 2
    return scale, pad_x, pad_y, new_w, new_h


def nms_output_to_boxes(per_class, in_w, in_h, scale, pad_x, pad_y, orig_w, orig_h, conf_floor=0.0):
    """Turn the model's per-class output into boxes in the ORIGINAL frame.

    per_class: a sequence with one entry per class; each entry is an array of
        shape (n, 5) (or empty) of [y_min, x_min, y_max, x_max, score].
    Returns a list of (class_id, score, (x1, y1, x2, y2)), highest score first.
    """
    boxes = []
    for class_id, rows in enumerate(per_class):
        rows = np.asarray(rows, dtype=float)
        if rows.size == 0:
            continue
        rows = rows.reshape(-1, 5)
        for y_min, x_min, y_max, x_max, score in rows:
            if score < conf_floor:
                continue
            # Normalised to the model input; tolerate a build that returns input pixels instead.
            if max(x_max, y_max) <= 1.5:
                x_min, x_max, y_min, y_max = x_min * in_w, x_max * in_w, y_min * in_h, y_max * in_h
            x1 = float(np.clip((x_min - pad_x) / scale, 0, orig_w))
            x2 = float(np.clip((x_max - pad_x) / scale, 0, orig_w))
            y1 = float(np.clip((y_min - pad_y) / scale, 0, orig_h))
            y2 = float(np.clip((y_max - pad_y) / scale, 0, orig_h))
            if x2 > x1 and y2 > y1:
                boxes.append((class_id, float(score), (x1, y1, x2, y2)))
    boxes.sort(key=lambda b: -b[1])
    return boxes


def iou(a, b):
    """Intersection over union of two (x1, y1, x2, y2) boxes."""
    ix1, iy1, ix2, iy2 = max(a[0], b[0]), max(a[1], b[1]), min(a[2], b[2]), min(a[3], b[3])
    inter = max(0.0, ix2 - ix1) * max(0.0, iy2 - iy1)
    union = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / union if union > 0 else 0.0


def agreement(reference, candidate, min_conf=0.5, iou_threshold=0.5):
    """How well a candidate detector agrees with a reference on one photo.

    Both are lists of (label, confidence, (x1, y1, x2, y2)). Counts the
    reference's confident detections that the candidate also found (same
    label, boxes overlapping), and the confident candidate detections the
    reference did not have. Returns (matched, total, extra).
    """
    confident_ref = [d for d in reference if d[1] >= min_conf]
    confident_cand = [d for d in candidate if d[1] >= min_conf]

    def found(det, others):
        return any(o[0] == det[0] and iou(o[2], det[2]) >= iou_threshold for o in others)

    matched = sum(found(d, candidate) for d in confident_ref)
    extra = sum(not found(d, reference) for d in confident_cand)
    return matched, len(confident_ref), extra
