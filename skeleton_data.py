"""Load the IMVU avatar skeleton (.xsf) that the user supplies.

The skeleton is IMVU's own file (``Female04_Anime01_SkeletonMASTER.xsf``), which
IMVU distributes to creators with its avatar animation files:
https://create.imvu.com/articles/classic/avatar-animation-files/

It is deliberately NOT bundled with this project.  Download it from IMVU and
put it in a ``skeleton`` folder next to the program (or point the
``POSE_ANIMATOR_XSF`` environment variable at it).
"""
from __future__ import annotations

import math
import os
import sys
import warnings
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path

SKELETON_FILENAME = "Female04_Anime01_SkeletonMASTER.xsf"
ENV_VAR = "POSE_ANIMATOR_XSF"
EXPECTED_BONES = 87
_APP_DIR = Path(__file__).resolve().parent


class SkeletonFileMissing(FileNotFoundError):
    pass


@dataclass(frozen=True)
class SkeletonBone:
    id: int
    name: str
    parent: int
    translation: tuple
    rotation: tuple
    local_rotation: tuple | None = None


def candidate_paths():
    env = os.environ.get(ENV_VAR)
    if env:
        yield Path(env)
    if getattr(sys, "frozen", False):
        yield Path(sys.executable).parent / "skeleton" / SKELETON_FILENAME
    for base in (_APP_DIR / "skeleton", _APP_DIR, Path.cwd() / "skeleton", Path.cwd()):
        yield base / SKELETON_FILENAME


def _missing_message(tried):
    return (
        f"The IMVU avatar skeleton file '{SKELETON_FILENAME}' was not found.\n"
        "Download IMVU's avatar animation ZIP from\n"
        "  https://create.imvu.com/articles/classic/avatar-animation-files/\n"
        f"and place {SKELETON_FILENAME} in the 'skeleton' folder next to the program,\n"
        f"or set the {ENV_VAR} environment variable to its full path.\n"
        "Looked in:\n  " + "\n  ".join(str(p) for p in tried)
    )


def find_skeleton_file():
    tried = list(candidate_paths())
    for p in tried:
        if p.is_file():
            return p
    raise SkeletonFileMissing(_missing_message(tried))


def _floats(text, count):
    values = [float(x) for x in (text or "").split()]
    if len(values) < count:
        raise ValueError(f"expected {count} numbers, got {text!r}")
    return tuple(values[:count])


def parse_skeleton_file(path):
    """Parse an XSF into a list of SkeletonBone sorted by id (ids must be 0..n-1)."""
    raw = Path(path).read_text(encoding="utf-8-sig", errors="replace")
    start = raw.find("<SKELETON")
    if start < 0:
        raise ValueError(f"{path} does not look like an XSF skeleton file.")
    root = ET.fromstring(raw[start:])
    bones = []
    for i, node in enumerate(root.iter("BONE")):
        local = node.findtext("LOCALROTATION")
        bones.append(SkeletonBone(
            id=int(node.get("ID", i)),
            name=node.get("NAME", f"Bone{i}"),
            parent=int((node.findtext("PARENTID") or "-1").strip()),
            translation=_floats(node.findtext("TRANSLATION"), 3),
            rotation=_floats(node.findtext("ROTATION"), 4),
            local_rotation=_floats(local, 4) if local else None,
        ))
    if not bones:
        raise ValueError(f"No BONE records were found in {path}.")
    bones.sort(key=lambda b: b.id)
    if [b.id for b in bones] != list(range(len(bones))):
        raise ValueError("Skeleton bone ids must run 0..n-1 without gaps.")
    return bones


def _qmul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw*bx + ax*bw + ay*bz - az*by,
            aw*by - ax*bz + ay*bw + az*bx,
            aw*bz + ax*by - ay*bx + az*bw,
            aw*bw - ax*bx - ay*by - az*bz)


def _same_rotation(a, b, tol=2e-3):
    return min(max(abs(x - y) for x, y in zip(a, b)),
               max(abs(x + y) for x, y in zip(a, b))) <= tol


def check_bind_consistency(bones):
    """Self-check: do ROTATION (relative) and LOCALROTATION (inverse absolute) agree?

    Returns a short description of the matching convention, or None when the file
    has no LOCALROTATION data or none of the usual conventions match.
    """
    if any(b.local_rotation is None for b in bones):
        return None

    def absolute(order):
        cache = {}

        def get(i):
            if i in cache:
                return cache[i]
            b = bones[i]
            if b.parent < 0 or b.parent == i:
                cache[i] = b.rotation
            else:
                p = get(b.parent)
                cache[i] = _qmul(p, b.rotation) if order == "parent*child" else _qmul(b.rotation, p)
            return cache[i]
        return [get(i) for i in range(len(bones))]

    for order in ("parent*child", "child*parent"):
        absolute_rot = absolute(order)
        if all(_same_rotation((-q[0], -q[1], -q[2], q[3]), b.local_rotation)
               for q, b in zip(absolute_rot, bones)):
            return f"LOCALROTATION is the inverse of the accumulated ROTATION ({order})"
    return None


@lru_cache(maxsize=1)
def load_default_skeleton():
    path = find_skeleton_file()
    bones = parse_skeleton_file(path)
    if len(bones) != EXPECTED_BONES:
        raise ValueError(
            f"{path} has {len(bones)} bones; this program expects the {EXPECTED_BONES}-bone "
            f"IMVU avatar skeleton ({SKELETON_FILENAME}).")
    if check_bind_consistency(bones) is None and all(b.local_rotation for b in bones):
        warnings.warn(
            "Skeleton ROTATION and LOCALROTATION do not agree under any known convention; "
            "bind rotations may be interpreted incorrectly.", RuntimeWarning)
    return tuple(bones)
