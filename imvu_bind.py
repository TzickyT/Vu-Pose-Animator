"""Bind transforms of the IMVU avatar skeleton, read from the user's own XSF.

See skeleton_data.py for where the skeleton file comes from.
"""
from skeleton_data import load_default_skeleton

_SKELETON = load_default_skeleton()
BIND_ROTATIONS = [list(b.rotation) for b in _SKELETON]
PELVIS_TRANSLATION = list(_SKELETON[1].translation)
