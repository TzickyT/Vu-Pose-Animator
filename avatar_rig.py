"""Static IMVU avatar rig (bone ids, names, parents, local translations).

Read from the user's own IMVU skeleton file; see skeleton_data.py.
"""
from skeleton_data import load_default_skeleton

BONE_SPECS = tuple((b.id, b.name, max(b.parent, 0), tuple(b.translation)) for b in load_default_skeleton())


def make_bones(bone_class):
    """Return a fresh 87-bone rig for the editor."""
    return [bone_class(bid, name, parent, list(translation)) for bid, name, parent, translation in BONE_SPECS]
