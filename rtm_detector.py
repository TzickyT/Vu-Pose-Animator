"""Optional RTMPose refinement for Photo to Pose.

RTMPose (through the small ``rtmlib`` package) finds 2-D joint positions more
accurately than MediaPipe on many hard poses, but it gives no depth.  So it is
used only to *improve x/y*; MediaPipe's depth values and world landmarks are
kept when they exist.  If rtmlib/onnxruntime are not installed, or anything
goes wrong, Photo to Pose silently keeps the MediaPipe result.

Index convention: MediaPipe's 33 landmarks are what the rest of the program
expects, so RTMPose output is converted into that layout here.
"""
from __future__ import annotations

import importlib.util
import math
from types import SimpleNamespace

# MediaPipe landmark index -> keypoint index in the RTMPose output.
# Indices 0-16 are identical in COCO-17 and Halpe-26, so they work for both.
_BODY = {0: 0, 2: 1, 5: 2, 7: 3, 8: 4, 11: 5, 12: 6, 13: 7, 14: 8, 15: 9, 16: 10,
         23: 11, 24: 12, 25: 13, 26: 14, 27: 15, 28: 16}
# Only the 26-point (body-with-feet) model has these: heels and big toes.
_FEET = {29: 24, 30: 25, 31: 20, 32: 21}
# Points RTMPose does not provide: copy them from a neighbour so drawing stays tidy.
_FILL = {1: 2, 3: 2, 4: 2, 6: 5, 9: 0, 10: 0, 17: 15, 19: 15, 21: 15, 18: 16, 20: 16, 22: 16,
         29: 27, 30: 28, 31: 27, 32: 28}
# Joints that must be present for a refinement to be worth using.
_CORE = (11, 12, 13, 14, 15, 16, 23, 24, 25, 26, 27, 28)

_model = None


def available():
    """True when rtmlib and onnxruntime can be imported."""
    try:
        return all(importlib.util.find_spec(name) is not None for name in ("rtmlib", "onnxruntime"))
    except (ImportError, ValueError):
        return False


def _load():
    global _model
    if _model is None:
        import rtmlib
        solution = getattr(rtmlib, "BodyWithFeet", None) or rtmlib.Body
        try:
            _model = solution(mode="performance", backend="onnxruntime", device="cpu")
        except TypeError:
            _model = solution(mode="performance")
    return _model


def detect(image):
    """Run RTMPose on a PIL RGB image. Returns (keypoints_px, scores) for the
    most prominent person, or None when nobody is found."""
    import numpy as np
    rgb = np.asarray(image)
    bgr = rgb[:, :, ::-1].copy()              # rtmlib expects OpenCV (BGR) images
    keypoints, scores = _load()(bgr)
    keypoints, scores = np.asarray(keypoints, dtype=float), np.asarray(scores, dtype=float)
    if keypoints.ndim == 2:                   # single person -> add a person axis
        keypoints, scores = keypoints[None], scores[None]
    if not len(keypoints):
        return None

    def prominence(i):                        # big, confident people win over background ones
        seen = keypoints[i][scores[i] > .3]
        if len(seen) < 3:
            return 0.0
        spread = seen.max(axis=0) - seen.min(axis=0)
        return float(spread[0] * spread[1]) * float(scores[i].mean())

    best = max(range(len(keypoints)), key=prominence)
    return (keypoints[best], scores[best]) if prominence(best) > 0 else None


def _copy(p):
    return SimpleNamespace(x=float(p.x), y=float(p.y), z=float(getattr(p, "z", 0.0)),
                           visibility=float(getattr(p, "visibility", 1) or 0),
                           excluded=bool(getattr(p, "excluded", False)))


def merge_landmarks(base, keypoints, scores, width, height, min_score=.3, max_shift=.20):
    """Combine RTMPose joint positions with an optional MediaPipe result.

    base       -- 33 MediaPipe landmarks (or None when MediaPipe found nothing)
    keypoints  -- RTMPose (K, 2) pixel positions;  scores -- (K,) confidences
    A refined joint is ignored if it lands implausibly far from MediaPipe's
    guess (more than ``max_shift`` of the image diagonal), which protects
    against a wrong person or a left/right mix-up.

    Returns (landmarks, number_of_joints_taken_from_RTMPose).  When too few
    core joints are usable the original ``base`` is returned unchanged.
    """
    if width <= 0 or height <= 0:
        return base, 0
    out = [_copy(p) for p in base] if base else [
        SimpleNamespace(x=.5, y=.5, z=0.0, visibility=0.0, excluded=False) for _ in range(33)]
    diagonal = math.hypot(width, height)
    mapping = dict(_BODY)
    if len(keypoints) >= 26:
        mapping.update(_FEET)
    taken = set()
    for mp_index, source in mapping.items():
        if source >= len(keypoints) or source >= len(scores) or scores[source] < min_score:
            continue
        x, y = float(keypoints[source][0]) / width, float(keypoints[source][1]) / height
        if not (math.isfinite(x) and math.isfinite(y)):
            continue
        x, y = min(1.0, max(0.0, x)), min(1.0, max(0.0, y))
        if base and math.hypot((x - out[mp_index].x) * width, (y - out[mp_index].y) * height) > max_shift * diagonal:
            continue
        out[mp_index].x, out[mp_index].y = x, y
        out[mp_index].visibility = max(out[mp_index].visibility, float(scores[source]))
        taken.add(mp_index)
    if sum(1 for j in _CORE if j in taken) < 8:
        return base, 0
    if not base:                              # nothing from MediaPipe: tidy up the gaps
        for target, parent in _FILL.items():
            if target not in taken:
                out[target].x, out[target].y = out[parent].x, out[parent].y
    return out, len(taken)
