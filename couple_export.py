"""Couple-pose skeleton (XSF) and floor-mesh (XMF) writers.

Both files use the public Cal3D XML layout that IMVU also uses:

* XSF: ``<SKELETON>`` containing ``<BONE>`` records.  Each bone has a
  ``TRANSLATION``/``ROTATION`` relative to its parent, an inverse-bind
  ``LOCALTRANSLATION``/``LOCALROTATION``, a ``PARENTID`` and ``CHILDID`` list.
* XMF: ``<MESH>`` containing ``<SUBMESH>`` records with vertices and faces.

Everything here is generated from parameters; no third-party templates or
captured file contents are embedded.  The node *names* (Catcher, Handle,
Pitcher, Seat) are the identifiers IMVU couple poses look for, so they are
kept for compatibility.

IMPORTANT: the default node offsets are neutral (all zero).  They have not been
verified against IMVU itself.  If a couple pose loads with the avatars in the
wrong place, adjust ``CoupleLayout`` rather than editing the writer.
"""
from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

FORMAT_VERSION = 919
HANDLE_ANCHORS = ("Head", "Heart", "Pelvis", "Floor")
SEAT_COLOURS = ("Red", "Blue")
IDENTITY_QUAT = (0.0, 0.0, 0.0, 1.0)
ROOT_NAME = "Root"


def _num(value):
    """Compact decimal text with no negative zero and no float noise."""
    value = float(value)
    if abs(value) < 5e-13:
        value = 0.0
    return format(value, ".9g")


def _vec(values):
    return " ".join(_num(v) for v in values)


def _neg(values):
    return tuple(-float(v) for v in values)


@dataclass(frozen=True)
class CoupleLayout:
    """Offsets of the helper nodes relative to each avatar's handle."""
    catcher_offset: tuple = (0.0, 0.0, 0.0)
    pitcher_offset: tuple = (0.0, 0.0, 0.0)
    seat_offset: tuple = (0.0, 0.0, 0.0)


@dataclass
class _Bone:
    name: str
    translation: tuple
    parent: int
    rotation: tuple = IDENTITY_QUAT
    children: tuple = ()


def _avatar_bones(index, handle, layout, first_id):
    """Four helper bones for one avatar, parented to the root (id 0)."""
    tag = f"{index:02d}"
    colour = SEAT_COLOURS[(index - 1) % len(SEAT_COLOURS)]
    return [
        _Bone(f"Catcher{tag}.Standing", tuple(layout.catcher_offset), 0),
        _Bone(f"Handle{tag}", tuple(handle), 0),
        _Bone(f"Pitcher{tag}.Standing", tuple(layout.pitcher_offset), 0),
        _Bone(f"Seat{tag}.{colour}", tuple(layout.seat_offset), 0),
    ]


def couple_skeleton(handles, layout=None):
    """Return the bone list (root first) for any number of avatars."""
    layout = layout or CoupleLayout()
    bones = []
    for i, handle in enumerate(handles, start=1):
        if len(handle) < 3:
            raise ValueError("each handle needs x, y, z")
        bones.extend(_avatar_bones(i, handle, layout, len(bones) + 1))
    root = _Bone(ROOT_NAME, (0.0, 0.0, 0.0), -1, children=tuple(range(1, len(bones) + 1)))
    return [root] + bones


def _bone_xml(bone_id, bone):
    # Bones sit under an unrotated, unscaled root, so the inverse-bind
    # translation is simply the negated translation.
    parts = [
        f'<BONE NAME="{bone.name}" NUMCHILDS="{len(bone.children)}" ID="{bone_id}">',
        f"<TRANSLATION>{_vec(bone.translation)}</TRANSLATION>",
        f"<ROTATION>{_vec(bone.rotation)}</ROTATION>",
        f"<LOCALTRANSLATION>{_vec(_neg(bone.translation))}</LOCALTRANSLATION>",
        f"<LOCALROTATION>{_vec(IDENTITY_QUAT)}</LOCALROTATION>",
        f"<PARENTID>{bone.parent}</PARENTID>",
    ]
    parts.extend(f"<CHILDID>{c}</CHILDID>" for c in bone.children)
    parts.append("</BONE>")
    return "".join(parts)


def build_couple_xsf(handles, layout=None):
    bones = couple_skeleton(handles, layout)
    body = "".join(_bone_xml(i, b) for i, b in enumerate(bones))
    return (
        f'<HEADER MAGIC="XSF" VERSION="{FORMAT_VERSION}" />\r\n'
        f'<SKELETON NUMBONES="{len(bones)}" SCENEAMBIENTCOLOR="0.5 0.5 0.5">{body}</SKELETON>'
    )


def build_floor_xmf(half_extent=300.0, height=0.5, material=0):
    """A single textured quad lying flat on the floor plane (Z is up).

    The quad is centred on the origin, faces +Z and carries one UV set.
    """
    h = float(half_extent)
    z = float(height)
    corners = ((-h, -h, 0, 0), (h, -h, 1, 0), (-h, h, 0, 1), (h, h, 1, 1))
    verts = "".join(
        f'<VERTEX NUMINFLUENCES="1" ID="{i}"><POS>{_vec((x, y, z))}</POS>'
        f"<NORM>0 0 1</NORM><COLOR>1 1 1</COLOR><TEXCOORD>{_num(u)} {_num(v)}</TEXCOORD>"
        f'<INFLUENCE ID="0">1</INFLUENCE></VERTEX>'
        for i, (x, y, u, v) in enumerate(corners)
    )
    faces = '<FACE VERTEXID="0 1 2" /><FACE VERTEXID="3 2 1" />'
    return (
        f'<HEADER MAGIC="XMF" VERSION="{FORMAT_VERSION}" />\r\n'
        f'<MESH NUMSUBMESH="1"><SUBMESH NUMVERTICES="4" NUMFACES="2" NUMLODSTEPS="0" '
        f'NUMSPRINGS="0" NUMMORPHS="0" NUMTEXCOORDS="1" MATERIAL="{int(material)}">'
        f"{verts}{faces}</SUBMESH></MESH>"
    )


def save_couple_xsf(path, handles, layout=None):
    Path(path).write_bytes(build_couple_xsf(handles, layout).encode("utf-8"))


def save_floor_xmf(path, **kwargs):
    Path(path).write_bytes(build_floor_xmf(**kwargs).encode("utf-8"))
