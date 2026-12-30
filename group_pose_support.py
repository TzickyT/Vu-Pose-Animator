"""Additive multi-avatar workspace support for Pose Animator.

This module is intentionally separate from the existing single-avatar editor.
The editor remains the source of truth for one avatar; group mode stores up to
ten independent snapshots and swaps one snapshot into the existing editor when
that character becomes active.

"""
from __future__ import annotations

from copy import deepcopy

MAX_CHARACTERS = 10

# Scene-only placement. Character 1 remains at the existing origin. Additional
# characters never spawn on top of it and default to a 180-degree facing mirror.
DEFAULT_PLACEMENTS = (
    ([0.0, 0.0, 0.0], 0.0),
    ([350.0, 0.0, 0.0], 180.0),
    ([-350.0, 0.0, 0.0], 180.0),
    ([0.0, 350.0, 0.0], 180.0),
    ([0.0, -350.0, 0.0], 180.0),
    ([350.0, 350.0, 0.0], 180.0),
    ([-350.0, 350.0, 0.0], 180.0),
    ([350.0, -350.0, 0.0], 180.0),
    ([-350.0, -350.0, 0.0], 180.0),
    ([700.0, 0.0, 0.0], 180.0),
)

def clone(value):
    return deepcopy(value)
