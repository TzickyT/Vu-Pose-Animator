from __future__ import annotations
if __name__ == "__main__":
    from skeleton_setup import ensure_skeleton
    if not ensure_skeleton():
        raise SystemExit
    from body_setup import ensure_body
    if not ensure_body():
        raise SystemExit
from low_poly import mannequin_faces
from limb_ik import CHAINS as IK_CHAINS, capture as capture_lock, solve as solve_locks
from mirror_pose import partner as mirror_partner, mirrored
from keyframe_editor import KeyframeEditor, edit_key

import json
import traceback
from avatar_rig import make_bones
import os
import tempfile
from project_validation import validate_project
import math
import sys
import time
import tkinter as tk
from multi_keys import copy_keys, change as change_keys
from dataclasses import dataclass, field, asdict
from pathlib import Path
from pose_math import (iaf_matrix_from_xaf, xaf_transform_from_iaf, quat_from_rotation_rows,
                       normalize_quat, xaf_to_editor_quat, editor_to_xaf_quat)
from couple_export import save_floor_xmf, save_couple_xsf, HANDLE_ANCHORS
from tkinter import filedialog, messagebox, ttk
import xml.etree.ElementTree as ET
from imvu_bind import BIND_ROTATIONS, PELVIS_TRANSLATION
from group_pose_support import MAX_CHARACTERS, DEFAULT_PLACEMENTS, clone
from rig_preview import (HEAD_EDGES, HEAD_VERTICES, JOINT_TYPES, bone_length,
                           rig_to_editor_world, identity as rig_identity,
                           multiply as rig_multiply, rigid_inverse,
                           row12_to_col16, transform as rig_transform)
from rig_preview import point_segment_distance
try:
    from glb_model import GLBModel
except ImportError:
    GLBModel = None

APP_NAME = "Pose Animator"
VERSION = "1.24.3 One app"

BODY_COLORS = {
    "Ocean teal": (55, 165, 163), "Sky blue": (82, 148, 209),
    "Lavender": (153, 122, 199), "Rose": (206, 119, 146),
    "Warm clay": (195, 136, 104), "Soft gold": (205, 170, 89),
    "Slate": (109, 134, 157), "Pearl": (218, 224, 222),
}

BONE_GROUPS = (
    ("Root & Pelvis", range(0, 2)), ("Left Leg", range(2, 8)),
    ("Right Leg", range(8, 14)), ("Spine & Head", range(14, 24)),
    ("Left Arm", range(24, 30)), ("Left Hand & Fingers", range(30, 55)),
    ("Right Arm", range(55, 61)), ("Right Hand & Fingers", range(61, 86)),
    ("Helpers", range(86, 87)),
)
TORSO_GUIDE_BONES=(25,56,9,3)  # left shoulder, right shoulder, right hip, left hip


def visible_skeleton_edges(bones,screen_bones):
    """Only connect bones for which both rendered endpoints exist."""
    return [(bone.parent,bone.id) for bone in bones
            if bone.parent in screen_bones and bone.id in screen_bones]

def bone_group_name(bone_id):
    for name, ids in BONE_GROUPS:
        if bone_id in ids:return name
    return "Other"

def axis_drag_angle(start_angle, horizontal_pixels, sensitivity=.5):
    return max(-360.0,min(360.0,float(start_angle)+float(horizontal_pixels)*float(sensitivity)))

def free_drag_rotation(rotation, dx, dy, allowed="XYZ"):
    """Trackball-style rotation; hinge joints retain their locked components."""
    if set(allowed) == set("XYZ"):
        delta = quat_from_euler(dy * .5, dx * .5, 0)
        return euler_from_quat(quat_mul(delta, quat_from_euler(*rotation)))
    result = list(rotation)
    for axis, pixels in (("X", dy), ("Y", dx), ("Z", dx)):
        if axis in allowed:
            i = "XYZ".index(axis)
            result[i] = max(-180, min(180, rotation[i] + pixels * .5))
    return result

def continuous_euler(q, reference):
    """Choose the equivalent Euler branch closest to the previous displayed pose."""
    def wrap(v):return (v+180)%360-180
    primary=euler_from_quat(normalize_quat(q))
    if abs(abs(primary[1])-90)<1e-5:
        # At gimbal lock X and Z are coupled; keep X rather than jumping it.
        x=reference[0];y=primary[1]
        residual=quat_mul(q,quat_inverse(quat_from_euler(x,y,0)))
        return [wrap(x),y,wrap(math.degrees(2*math.atan2(residual[2],residual[3])))]
    alternative=[primary[0]+180,180-primary[1],primary[2]+180]
    candidates=[[wrap(v) for v in r] for r in (primary,alternative)]
    return min(candidates,key=lambda r:sum(wrap(v-old)**2 for v,old in zip(r,reference)))


def trackball_rotation(rotation, previous, current, center, radius=100):
    """Unbounded incremental turning, with circular motion providing twist."""
    dx=current[0]-previous[0];dy=current[1]-previous[1]
    ax=previous[0]-center[0];ay=previous[1]-center[1]
    bx=current[0]-center[0];by=current[1]-center[1]
    roll=0;blend=0
    if math.hypot(ax,ay)>=radius and math.hypot(bx,by)>=radius:
        roll=-math.degrees(math.atan2(ax*by-ay*bx,ax*bx+ay*by))
        # Radial motion keeps turning even far outside the original sphere.
        radial=abs(math.hypot(bx,by)-math.hypot(ax,ay))
        travel=math.hypot(dx,dy)
        blend=max(0,1-radial/travel) if travel else 0
    delta=quat_from_euler(dy*.5*(1-blend),dx*.5*(1-blend),roll*blend)
    return continuous_euler(quat_mul(delta,quat_from_euler(*rotation)),rotation)

@dataclass
class ReferenceProp:
    name:str
    vertices:list
    faces:list
    position:list=field(default_factory=lambda:[0.0,0.0,0.0])
    rotation:list=field(default_factory=lambda:[0.0,0.0,0.0])
    scale:float=1.0
    solid:bool=True

def load_obj_prop(path):
    vertices=[];faces=[]
    for raw in Path(path).read_text(encoding="utf-8",errors="ignore").splitlines():
        line=raw.strip()
        if line.startswith("v "):
            values=line.split()[1:4]
            if len(values)==3:vertices.append([float(x) for x in values])
        elif line.startswith("f "):
            ids=[]
            for item in line.split()[1:]:
                index=int(item.split("/")[0]);ids.append(index-1 if index>0 else len(vertices)+index)
            for i in range(1,len(ids)-1):faces.append([ids[0],ids[i],ids[i+1]])
    if not vertices or not faces:raise ValueError("The OBJ file contains no usable mesh")
    mins=[min(v[i] for v in vertices) for i in range(3)];maxs=[max(v[i] for v in vertices) for i in range(3)]
    center=[(mins[i]+maxs[i])/2 for i in range(3)];size=max(maxs[i]-mins[i] for i in range(3)) or 1
    factor=250.0/size
    vertices=[[(v[0]-center[0])*factor,(v[1]-center[1])*factor,(v[2]-mins[2])*factor] for v in vertices]
    return ReferenceProp(Path(path).stem,vertices,faces)

def prop_vertices(prop):
    rx,ry,rz=[math.radians(x) for x in prop.rotation];cx,sx=math.cos(rx),math.sin(rx);cy,sy=math.cos(ry),math.sin(ry);cz,sz=math.cos(rz),math.sin(rz)
    out=[]
    for source in prop.vertices:
        x,y,z=[value*prop.scale for value in source]
        y,z=y*cx-z*sx,y*sx+z*cx;x,z=x*cy+z*sy,-x*sy+z*cy;x,y=x*cz-y*sz,x*sz+y*cz
        out.append([x+prop.position[0],y+prop.position[1],z-650+prop.position[2]])
    return out

def _box_mesh(vertices,faces,center,size):
    start=len(vertices);cx,cy,cz=center;sx,sy,sz=[v/2 for v in size]
    vertices.extend([[cx+x*sx,cy+y*sy,cz+z*sz] for x,y,z in ((-1,-1,-1),(1,-1,-1),(1,1,-1),(-1,1,-1),(-1,-1,1),(1,-1,1),(1,1,1),(-1,1,1))])
    for a,b,c,d in ((0,1,2,3),(4,7,6,5),(0,4,5,1),(1,5,6,2),(2,6,7,3),(4,0,3,7)):
        faces.extend([[start+a,start+b,start+c],[start+a,start+c,start+d]])

def built_in_prop(kind):
    vertices=[];faces=[];kind=kind.lower()
    if kind=="cube":_box_mesh(vertices,faces,[0,0,125],[250,250,250])
    elif kind=="wall":_box_mesh(vertices,faces,[0,0,250],[500,30,500])
    elif kind=="platform":_box_mesh(vertices,faces,[0,0,25],[500,500,50])
    elif kind=="chair":
        _box_mesh(vertices,faces,[0,0,220],[300,300,35]);_box_mesh(vertices,faces,[0,135,420],[300,35,400])
        for x in (-125,125):
            for y in (-125,125):_box_mesh(vertices,faces,[x,y,100],[35,35,200])
    else:raise ValueError(f"Unknown built-in prop: {kind}")
    return ReferenceProp(kind.title(),vertices,faces)

def xaf_number(value):
    """Write ordinary decimal XAF numbers and remove floating-point dust."""
    value=float(value)
    if abs(value)<1e-8:value=0.0
    result=f"{value:.10f}".rstrip("0").rstrip(".")
    return "0" if result in ("", "-0") else result

def xaf_translation_number(value):
    """XAF position values use at most three decimal places."""
    value=round(float(value),3)
    if value==0:value=0.0
    result=f"{value:.3f}".rstrip("0").rstrip(".")
    return "0" if result in ("", "-0") else result

def append_xaf_transform(keyframe, rotation, translation=None):
    """Write TRANSLATION before ROTATION, the element order IMVU's XAF loader expects."""
    if translation is not None:
        ET.SubElement(keyframe,"TRANSLATION").text=" ".join(xaf_translation_number(x) for x in translation)
    ET.SubElement(keyframe,"ROTATION").text=" ".join(xaf_number(x) for x in rotation)

def xaf_pelvis_translation(root_offset):
    """Build bone-1 translation without GLB bind-position residue."""
    z=max(XAF_PELVIS_Z_MIN,min(XAF_PELVIS_Z_MAX,float(PELVIS_TRANSLATION[2])+float(root_offset[2])))
    return [float(root_offset[0]),float(root_offset[1]),z]
XAF_PELVIS_Z_MIN = 0.0
XAF_PELVIS_Z_MAX = 4999.0
OLD_SITTING_PELVIS_Z = PELVIS_TRANSLATION[2] - 298.0

# Standing uses the same neutral, arms-down bicep values as Sitting. This is a
# practical editing baseline (arms hanging down).
RIG_STANDING_ROTATIONS = {26:[-32.0,-2.5,-53.5],57:[26.25,1.75,-53.75]}
SITTING_LEG_ROTATIONS = {
    3:[89.95488368,-5.60600989,-2.39456972],
    4:[0.53409995,4.64841870,-89.88269205],
    9:[-89.93712599,6.13886609,-2.34841577],
    10:[-1.76407500,-2.12129166,-89.93411801],
}

def apply_default_arms(bones):
    """Reset all bones to the neutral standing edit (arms down)."""
    for bone in bones:bone.rotation=list(RIG_STANDING_ROTATIONS.get(bone.id,[0,0,0]))
    return bones
def grounded_root_height(floor_height, lowest_mesh_y):
    return float(floor_height)-float(lowest_mesh_y)

FOOT_CONTACT_BONES = (5,6,7,11,12,13)

def lowest_foot_bone_y(positions):
    available=[positions[i][1] for i in FOOT_CONTACT_BONES if i in positions]
    if not available:raise ValueError("Foot/toe skeleton nodes are unavailable")
    return min(available)

def body_offset_for_bone(bone_id, avatar_offset):
    """MasterRoot is fixed; PelvisNode and the complete body move."""
    return [0.0,0.0,0.0] if bone_id==0 else list(avatar_offset)

def pelvis_distance_from_offset(offset_z):
    """Absolute XAF distance from fixed MasterRoot to the shared hip chain."""
    return float(PELVIS_TRANSLATION[2])+float(offset_z)

def pelvis_offset_from_distance(distance):
    return float(distance)-float(PELVIS_TRANSLATION[2])


def iaf_translation_for_bone(bone_id, local_translation, root_offset):
    """Only PelvisNode carries root motion in a loadable old-animator IAF."""
    if bone_id==1:return [float(local_translation[i])+float(root_offset[i]) for i in range(3)]
    return list(local_translation)



def parse_iaf(path):
    """Read IAF matrices (the older animator format) as bone animation tracks."""
    root=ET.parse(path).getroot();settings=root.find("settings")
    duration=valid_duration(float(settings.findtext("duration","2")) if settings is not None else 2)
    tracks={}
    skeletal=root.find("skeletalAnimation")
    if skeletal is None:raise ValueError("This IAF contains no skeletalAnimation section")
    for sk in skeletal.findall("skel"):
        bid=int(sk.get("bone","-1"));frame=float(sk.get("frame","0"));values=[]
        for row in range(1,4):
            for col in range(1,5):values.append(float(sk.findtext(f"n{row}{col}","0")))
        translation,q=xaf_transform_from_iaf(values)
        tracks.setdefault(bid,[]).append({"time":frame/30.0,"translation":translation,"quaternion":q})
    if not tracks:raise ValueError("This IAF contains no bone frames")
    return duration,tracks



def rig_pose_matrices(bones, rotations=None, root_offset=None):
    """Build the editor matrices written to an IAF file."""
    bone_map={bone.id:bone for bone in bones};rotations=rotations or {}
    root_offset=list(root_offset or [0,0,0]);world={0:rig_identity()}
    for bid in range(1,86):
        bone=bone_map[bid];rotation=list(rotations.get(bid,bone.rotation))
        q=export_rotation(bid,rotation)
        translation=list(PELVIS_TRANSLATION if bid==1 else bone.translation)
        translation=iaf_translation_for_bone(bid,translation,root_offset)
        local=row12_to_col16(iaf_matrix_from_xaf(q,translation))
        world[bid]=rig_multiply(world.get(bone.parent,rig_identity()),local)
    return world

def rig_pose_positions(bones, rotations=None, root_offset=None):
    world=rig_pose_matrices(bones,rotations,root_offset)
    return {bid:rig_to_editor_world(rig_transform(matrix,[0,0,0])) for bid,matrix in world.items()}


def floats(text, count=None):
    values = [float(x) for x in (text or "").replace(",", " ").split()]
    return values if count is None else (values + [0.0] * count)[:count]

def valid_duration(value, fallback=2.0):
    """Return a finite positive timeline duration safe for Tk and XAF."""
    try:value=float(value)
    except (TypeError,ValueError):return float(fallback)
    return value if math.isfinite(value) and value>0 else float(fallback)


def quat_from_euler(rx, ry, rz):
    x, y, z = map(lambda v: math.radians(v) / 2, (rx, ry, rz))
    cx, sx, cy, sy, cz, sz = math.cos(x), math.sin(x), math.cos(y), math.sin(y), math.cos(z), math.sin(z)
    return [
        sx * cy * cz - cx * sy * sz,
        cx * sy * cz + sx * cy * sz,
        cx * cy * sz - sx * sy * cz,
        cx * cy * cz + sx * sy * sz,
    ]


def quat_mul(a, b):
    ax, ay, az, aw = a; bx, by, bz, bw = b
    return [
        aw*bx + ax*bw + ay*bz - az*by,
        aw*by - ax*bz + ay*bw + az*bx,
        aw*bz + ax*by - ay*bx + az*bw,
        aw*bw - ax*bx - ay*by - az*bz,
    ]


def quat_inverse(q):
    x,y,z,w=q; n=x*x+y*y+z*z+w*w
    return [-x/n,-y/n,-z/n,w/n] if n else [0,0,0,1]








def export_rotation(bone_id, editor_rotation):
    """XAF quaternion for a bone: editor delta (global axes) * local bind rotation."""
    bind_pv=xaf_to_editor_quat(BIND_ROTATIONS[bone_id])
    delta_pv=quat_from_euler(*editor_rotation)
    return editor_to_xaf_quat(quat_mul(delta_pv,bind_pv))


def editor_rotation(bone_id, xaf_quaternion):
    """Inverse of export_rotation: editor delta from an absolute XAF quaternion."""
    actual_pv=xaf_to_editor_quat(xaf_quaternion)
    bind_pv=xaf_to_editor_quat(BIND_ROTATIONS[bone_id])
    return euler_from_quat(quat_mul(actual_pv,quat_inverse(bind_pv)))


def euler_from_quat(q):
    x, y, z, w = (q + [0.0] * 4)[:4]
    sinr = 2 * (w * x + y * z); cosr = 1 - 2 * (x * x + y * y)
    rx = math.atan2(sinr, cosr)
    sinp = 2 * (w * y - z * x)
    ry = math.copysign(math.pi / 2, sinp) if abs(sinp) >= 1 else math.asin(sinp)
    siny = 2 * (w * z + x * y); cosy = 1 - 2 * (y * y + z * z)
    return [math.degrees(rx), math.degrees(ry), math.degrees(math.atan2(siny, cosy))]


def euler_matrix(r):
    x, y, z = map(math.radians, r)
    cx, sx, cy, sy, cz, sz = math.cos(x), math.sin(x), math.cos(y), math.sin(y), math.cos(z), math.sin(z)
    return (
        (cy * cz, cz * sx * sy - cx * sz, sx * sz + cx * cz * sy),
        (cy * sz, cx * cz + sx * sy * sz, cx * sy * sz - cz * sx),
        (-sy, cy * sx, cx * cy),
    )


def mat_vec(m, v):
    return [sum(m[i][j] * v[j] for j in range(3)) for i in range(3)]


def mat_mul(a, b):
    return tuple(tuple(sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)) for i in range(3))


def xml_fragment(path):
    text = Path(path).read_text(encoding="utf-8-sig", errors="replace")
    if text.lstrip().startswith("<?xml"):
        text = text[text.find("?>") + 2:]
    try:
        return ET.fromstring(text)
    except ET.ParseError:
        return ET.fromstring(f"<IMVU_FILE>{text}</IMVU_FILE>")


@dataclass
class Bone:
    id: int
    name: str
    parent: int = -1
    translation: list[float] = field(default_factory=lambda: [0.0, 0.0, 0.0])
    rotation: list[float] = field(default_factory=lambda: [0.0, 0.0, 0.0])


@dataclass
class Mesh:
    vertices: list[list[float]] = field(default_factory=list)
    faces: list[list[int]] = field(default_factory=list)


def built_in_model():
    specs = [
        (0, "Pelvis", -1, (0, 0, 0)), (1, "Spine01", 0, (0, 0, 45)),
        (2, "Spine02", 1, (0, 0, 45)), (3, "Neck", 2, (0, 0, 40)),
        (4, "Head", 3, (0, 0, 32)), (5, "lfClavicle", 2, (-24, 0, 25)),
        (6, "lfShoulder", 5, (-38, 0, 0)), (7, "lfElbow", 6, (-58, 0, 0)),
        (8, "lfWrist", 7, (-50, 0, 0)), (9, "rtClavicle", 2, (24, 0, 25)),
        (10, "rtShoulder", 9, (38, 0, 0)), (11, "rtElbow", 10, (58, 0, 0)),
        (12, "rtWrist", 11, (50, 0, 0)), (13, "lfThigh", 0, (-22, 0, -48)),
        (14, "lfKnee", 13, (0, 0, -78)), (15, "lfAnkle", 14, (0, 0, -74)),
        (16, "lfFoot", 15, (0, -28, -6)), (17, "rtThigh", 0, (22, 0, -48)),
        (18, "rtKnee", 17, (0, 0, -78)), (19, "rtAnkle", 18, (0, 0, -74)),
        (20, "rtFoot", 19, (0, -28, -6)),
    ]
    return [Bone(i, n, p, list(t)) for i, n, p, t in specs]


def parse_skeleton(path):
    root = xml_fragment(path)
    nodes = root.findall(".//BONE")
    bones = []
    for i, node in enumerate(nodes):
        bid = int(node.get("ID", i)); name = node.get("NAME", f"Bone{bid}")
        parent = int((node.findtext("PARENTID") or "-1").strip())
        trans = floats(node.findtext("TRANSLATION"), 3)
        bones.append(Bone(bid, name, parent, trans))
    if not bones:
        raise ValueError("No BONE records were found in this XSF file.")
    return sorted(bones, key=lambda b: b.id)


def parse_xmf(path):
    root = xml_fragment(path); mesh = Mesh()
    for sub in root.findall(".//SUBMESH"):
        offset = len(mesh.vertices)
        verts = sub.findall("VERTEX")
        local = {}
        for i, node in enumerate(verts):
            vid = int(node.get("ID", i)); local[vid] = offset + len(local)
            mesh.vertices.append(floats(node.findtext("POS"), 3))
        for face in sub.findall("FACE"):
            raw = face.get("VERTEXID") or face.findtext("VERTEXID") or (face.text or "")
            ids = [int(x) for x in raw.split()]
            if len(ids) >= 3 and all(x in local for x in ids[:3]):
                mesh.faces.append([local[x] for x in ids[:3]])
    if not mesh.vertices:
        raise ValueError("No vertices were found in this XMF file.")
    return mesh


def parse_animation(path):
    root = xml_fragment(path); tracks = {}; animation=root.find(".//ANIMATION")
    duration = valid_duration(animation.get("DURATION", "2") if animation is not None else 2)
    for track in root.findall(".//TRACK"):
        key = track.get("BONEID") or track.get("MORPHNAME") or "unknown"
        frames = []
        for k in track.findall("KEYFRAME"):
            item = {"time": float(k.get("TIME", "0"))}
            if k.find("ROTATION") is not None: item["quaternion"] = floats(k.findtext("ROTATION"), 4)
            if k.find("TRANSLATION") is not None: item["translation"] = floats(k.findtext("TRANSLATION"), 3)
            if k.find("WEIGHT") is not None: item["weight"] = float(k.findtext("WEIGHT", "0"))
            frames.append(item)
        tracks[str(key)] = frames
    return duration, tracks


class AnimatorApp(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title(f"{APP_NAME} {VERSION}"); self.geometry("1480x900"); self.minsize(1000, 700)
        self.configure(bg="#111827")
        self.glb = None
        model_path = Path(__file__).with_name("Female04 (poses).glb")
        if GLBModel and model_path.exists():
            try:self.glb=GLBModel(model_path)
            except Exception as e:messagebox.showwarning(APP_NAME,f"Female04 could not be loaded:\n{e}")
        self.bones = self.glb.bone_records(Bone) if self.glb else make_bones(Bone); apply_default_arms(self.bones); self.mesh = Mesh(); self.selected = 1
        self.keyframes = {}; self.root_keyframes={}; self.morph_tracks = {}; self.duration = 2.0; self.current_time = 0.0
        self.playing = False; self.play_started = 0.0; self.view = "perspective"; self.zoom = 1.0
        self.cam_yaw=-25.0; self.cam_pitch=-14.0; self.cam_pan=[0.0,0.0]; self._camera_drag=None; self._camera_render_job=None
        self._orbit_moving=False;self._orbit_idle_job=None
        self.avatar_offset=[0.0,0.0,0.0];self.position_vars=[tk.DoubleVar(value=0) for _ in range(3)];self.hip_distance_var=tk.DoubleVar(value=PELVIS_TRANSLATION[2]);self.floor_height=0.0;self.floor_height_var=tk.DoubleVar(value=0);self.floor_size_var=tk.DoubleVar(value=1);self.floor_solid_var=tk.BooleanVar(value=True);self.position_window=None
        self.body_color_var=tk.StringVar(value="Ocean teal")
        self.keyframe_editor=None
        self.disabled_tracks=set();self.ik_locks={}
        self.mirror_limbs=tk.BooleanVar(value=False);self._mirror_edit_start=None
        self.playback_body_var=tk.BooleanVar(value=False)
        self.reference_props=[];self.prop_window=None;self.prop_index_var=tk.IntVar(value=0);self.prop_position_vars=[tk.DoubleVar(value=0) for _ in range(3)];self.prop_rotation_vars=[tk.DoubleVar(value=0) for _ in range(3)];self.prop_scale_var=tk.DoubleVar(value=1);self.prop_solid_var=tk.BooleanVar(value=True)
        self.show_body = tk.BooleanVar(value=True); self.show_skeleton = tk.BooleanVar(value=False); self.rig_overlay=tk.BooleanVar(value=False);self.free_joints=tk.BooleanVar(value=False);self.show_torso_guide=tk.BooleanVar(value=False); self.show_gizmo = tk.BooleanVar(value=True); self.show_floor=tk.BooleanVar(value=True); self.show_body_during_camera=tk.BooleanVar(value=False)
        self.rotation_vars = [tk.DoubleVar(value=0) for _ in range(3)]
        self.rotation_entry_vars=[tk.StringVar(value="0.000") for _ in range(3)]
        self._rotation_editing=None;self._rotation_fields_synced=(0.0,0.0,0.0)
        self.drag_axis=None;self._axis_drag_start=None;self._gizmo_axis_temporary=False
        self.free_drag=True;self._free_drag_start=None;self._restore_free_drag=False
        self.bone_undo={};self.bone_redo={};self._bone_edit_start=None;self.timeline_undo=[];self.timeline_redo=[]
        self.status_var = tk.StringVar(value="Ready — Female04 avatar loaded" if self.glb else "Ready — fallback mannequin loaded")
        # Group mode is additive: Character 1 is the unchanged editor state.
        self.group_characters=[]; self.group_active=0; self.group_window=None; self.group_enabled=False; self.group_yaw=0.0
        # Separate GLB skin instances for non-active group members.  The normal
        # self.glb object remains untouched as the active/single-avatar model.
        self.group_glbs={}
        self._make_style(); self._make_menu(); self._make_ui(); self._refresh_bones(); self._render(); self.after(30, self._tick)
        self._mark_project_saved();self.protocol("WM_DELETE_WINDOW",self.close_project)

    def _make_style(self):
        s=ttk.Style(self);s.theme_use("clam")
        s.configure(".",font=("Segoe UI",10),background="#111827",foreground="#e5edf6")
        s.configure("TFrame",background="#111827")
        s.configure("Panel.TFrame",background="#182235")
        s.configure("TLabel",background="#111827",foreground="#a8bacd")
        s.configure("Panel.TLabel",background="#182235",foreground="#a8bacd")
        s.configure("Title.TLabel",font=("Segoe UI",17,"bold"),foreground="#eff7ff")
        s.configure("TButton",padding=(10,7),background="#293b52",foreground="#dce8f4",borderwidth=0)
        s.map("TButton",background=[("active","#37536d"),("disabled","#1c293b")],foreground=[("disabled","#71849c")])
        s.configure("Controls.TButton",padding=(7,3))
        s.configure("Controls.TEntry",padding=3)
        s.configure("Accent.TButton",background="#247f79",foreground="#eaf2fa")
        s.map("Accent.TButton",background=[("active","#196a66")],foreground=[("disabled","#b6d3ce")])
        s.configure("TCheckbutton",background="#111827",foreground="#b7c9db",padding=(4,5))
        s.configure("TEntry",fieldbackground="#101a2a",foreground="#e5edf6",padding=5)
        s.configure("TSpinbox",fieldbackground="#101a2a",foreground="#e5edf6",padding=4)
        s.configure("TCombobox",fieldbackground="#101a2a",background="#293b52",foreground="#e5edf6",arrowcolor="#b7c9db")
        s.map("TCombobox",fieldbackground=[("readonly","#101a2a")],foreground=[("readonly","#e5edf6")])
        s.configure("Horizontal.TScale",background="#182235",troughcolor="#304158",borderwidth=0)
        s.configure("Treeview",background="#182235",fieldbackground="#182235",foreground="#c4d3e2",rowheight=27,borderwidth=0)
        s.map("Treeview",background=[("selected","#294f60")],foreground=[("selected","#9ae0d1")])
        s.configure("Treeview.Heading",background="#111827",foreground="#a8bacd")

    def _make_menu(self):
        bar = tk.Menu(self); filem = tk.Menu(bar, tearoff=False)
        filem.add_command(label="New project", command=self.new_project)
        filem.add_separator(); filem.add_command(label="Load mesh (XMF)…", command=self.load_xmf)
        filem.add_command(label="Load skeleton (XSF)…", command=self.load_xsf)
        filem.add_command(label="Load animation (XAF/XPF)…", command=self.load_animation)
        filem.add_command(label="Load old Animator project (IAF)…", command=self.load_iaf)
        filem.add_separator(); filem.add_command(label="Open project…", command=self.open_project)
        filem.add_command(label="Save project…", command=self.save_project)
        filem.add_command(label="Add avatar model (GLB)…", command=self.add_avatar_model)
        filem.add_separator(); filem.add_command(label="Export mesh (XMF)…", command=self.export_xmf)
        filem.add_command(label="Export skeleton (XSF)…", command=self.export_xsf)
        filem.add_separator(); filem.add_command(label="Export skeletal animation (XAF)…", command=self.export_xaf)
        filem.add_command(label="Export ALL AVIs (XAF)…", command=self.export_all_xaf)
        filem.add_command(label="Export old Animator project (IAF)…", command=self.export_iaf)
        filem.add_command(label="Export ALL AVIs (IAF)…", command=self.export_all_iaf)
        filem.add_command(label="Export morph animation (XPF)…", command=self.export_xpf)
        filem.add_command(label="Export ALL AVIs (XPF)…", command=self.export_all_xpf)
        filem.add_separator(); filem.add_command(label="Exit", command=self.close_project)
        bar.add_cascade(label="File", menu=filem)
        toolsm = tk.Menu(bar, tearoff=False)
        toolsm.add_command(label="Photo to Pose…", command=self.launch_photo_pose_tool)
        toolsm.add_command(label="IAF n24 Analyzer…", command=self.launch_n24_analyzer)
        bar.add_cascade(label="Tools", menu=toolsm)
        helpm = tk.Menu(bar, tearoff=False); helpm.add_command(label="About", command=lambda: messagebox.showinfo("About", f"{APP_NAME} {VERSION}\nFlash-free IMVU pose and animation editor."))
        bar.add_cascade(label="Help", menu=helpm); self.config(menu=bar)

    def _make_ui(self):
        header=ttk.Frame(self);header.pack(fill="x",padx=16,pady=(12,6))
        ttk.Label(header,text="Pose Animator",style="Title.TLabel").pack(side="left")
        ttk.Label(header,text="STUDIO  /  Pose · animate · export").pack(side="left",padx=18)
        ttk.Button(header,text="Save project",style="Accent.TButton",command=self.save_project).pack(side="right")
        top=ttk.Frame(self);top.pack(fill="x",padx=14,pady=(0,8))
        for label,view in [("Perspective","perspective"),("Front","front"),("Back","back"),("Left","left"),("Right","right"),("Top","top"),("Bottom","bottom")]:
            ttk.Button(top,text=label,command=lambda v=view:self.set_view(v)).pack(side="left",padx=2)
        ttk.Button(top,text="Fit scene",command=self.frame_scene).pack(side="left",padx=(12,2))
        ttk.Button(top,text="Reset view",command=self.reset_camera).pack(side="left",padx=2)
        for label,variable in (("Body",self.show_body),("Skeleton",self.show_skeleton),("Handles",self.show_gizmo),("Ground",self.show_floor)):
            ttk.Checkbutton(top,text=label,variable=variable,command=self._render).pack(side="right",padx=3)

        ttk.Checkbutton(top,text="Mirror limbs",variable=self.mirror_limbs,command=self._mirror_toggle).pack(side="right",padx=3)
        ttk.Checkbutton(top,text="Free joints",variable=self.free_joints,command=self._rig_mode_changed).pack(side="right",padx=3)

        main = ttk.Panedwindow(self, orient="horizontal"); main.pack(fill="both", expand=True, padx=10)
        left = ttk.Frame(main, style="Panel.TFrame", width=240); center = ttk.Frame(main); right_host = ttk.Frame(main, style="Panel.TFrame", width=330)
        main.add(left, weight=0); main.add(center, weight=1); main.add(right_host, weight=0)
        controls=tk.Canvas(right_host,width=330,bg="#182235",highlightthickness=0)
        controls_scroll=ttk.Scrollbar(right_host,orient="vertical",command=controls.yview)
        controls.configure(yscrollcommand=controls_scroll.set)
        right_host.rowconfigure(0,weight=1);right_host.columnconfigure(0,weight=1)
        controls.grid(row=0,column=0,sticky="nsew")
        controls_scroll.grid(row=0,column=1,sticky="ns");controls_scroll.grid_remove()
        right=ttk.Frame(controls,style="Panel.TFrame")
        controls_window=controls.create_window(0,0,window=right,anchor="nw")
        def layout_controls(event=None):
            width=max(1,controls.winfo_width());height=max(1,controls.winfo_height())
            controls.itemconfigure(controls_window,width=width)
            content_height=right.winfo_reqheight()
            overflow=content_height>height
            if overflow:controls_scroll.grid()
            else:
                controls_scroll.grid_remove();controls.yview_moveto(0)
            controls.configure(scrollregion=(0,0,width,max(height,content_height)))
        right.bind("<Configure>",layout_controls)
        controls.bind("<Configure>",layout_controls)
        def scroll_controls(event):
            widget=event.widget
            while widget is not None:
                if widget==right_host:
                    if right.winfo_reqheight()>controls.winfo_height():
                        controls.yview_scroll(-int(event.delta/120),"units")
                    return "break"
                widget=getattr(widget,"master",None)
        self.bind_all("<MouseWheel>",scroll_controls,add="+")
        ttk.Label(left, text="BODY PARTS", style="Panel.TLabel", font=("Segoe UI",11,"bold")).pack(anchor="w", padx=10, pady=(10,5))
        search=ttk.Frame(left,style="Panel.TFrame");search.pack(fill="x",padx=8,pady=(0,7))
        self.bone_search_var=tk.StringVar();self.bone_search_entry=ttk.Entry(search,textvariable=self.bone_search_var)
        self.bone_search_entry.pack(side="left",fill="x",expand=True);self.bone_search_entry.bind("<Return>",lambda _e:self._refresh_bones())
        ttk.Button(search,text="Search",command=self._refresh_bones).pack(side="left",padx=(4,0))
        ttk.Button(search,text="×",width=3,command=self.clear_bone_search).pack(side="left",padx=(4,0))
        self.bone_tree = ttk.Treeview(left, columns=("id",), show="tree", selectmode="browse"); self.bone_tree.pack(fill="both", expand=True, padx=8, pady=(0,8)); self.bone_tree.bind("<<TreeviewSelect>>", self._bone_selected)
        self.canvas = tk.Canvas(center, bg="#0b1423", highlightthickness=0); self.canvas.pack(fill="both", expand=True)
        self.canvas.bind("<Configure>", lambda e:self._render()); self.canvas.bind("<Button-1>", self._canvas_left_press);self.canvas.bind("<B1-Motion>",self._axis_drag_motion);self.canvas.bind("<ButtonRelease-1>",self._axis_drag_end); self.canvas.bind("<Double-Button-1>", lambda e:self.frame_scene()); self.canvas.bind("<MouseWheel>", self._wheel)
        self.canvas.bind("<ButtonPress-3>", self._right_start); self.canvas.bind("<B3-Motion>", self._right_drag); self.canvas.bind("<ButtonRelease-3>", self._camera_end)
        # Explicit modified bindings are required on Windows, where Ctrl is
        # not always present in the state reported by a generic button event.
        self.canvas.bind("<Control-ButtonPress-3>", self._ctrl_right_start)
        self.canvas.bind("<Control-B3-Motion>", self._ctrl_right_drag)
        self.canvas.bind("<Control-ButtonRelease-3>", self._camera_end)
        self.canvas.bind("<ButtonPress-2>", self._pan_start); self.canvas.bind("<B2-Motion>", self._pan_drag); self.canvas.bind("<ButtonRelease-2>", self._camera_end)
        self.bind_all("<KeyPress-x>",lambda e:self._axis_key(e,0));self.bind_all("<KeyPress-X>",lambda e:self._axis_key(e,0))
        self.bind_all("<KeyPress-y>",lambda e:self._axis_key(e,1));self.bind_all("<KeyPress-Y>",lambda e:self._axis_key(e,1))
        self.bind_all("<KeyPress-z>",lambda e:self._axis_key(e,2));self.bind_all("<KeyPress-Z>",lambda e:self._axis_key(e,2))
        self.bind_all("<Escape>",lambda _e:self.set_drag_axis(None))
        self.bind_all("<Control-z>",lambda e:self.undo_selected_bone());self.bind_all("<Control-Z>",lambda e:self.undo_selected_bone())
        self.bind_all("<Control-y>",lambda e:self.redo_selected_bone());self.bind_all("<Control-Y>",lambda e:self.redo_selected_bone())

        transform_header=ttk.Frame(right,style="Panel.TFrame");transform_header.pack(fill="x",padx=12,pady=(6,4))
        ttk.Label(transform_header, text="Controls", style="Panel.TLabel", font=("Segoe UI",11,"bold")).pack(side="left")
        self.transform_avi_label=ttk.Label(transform_header,text="AVI 1",style="Panel.TLabel");self.transform_avi_label.pack(side="left",padx=6)
        self.selected_label=ttk.Label(transform_header,text="PelvisNode",style="Panel.TLabel");self.selected_label.pack(side="left")
        material_row=ttk.Frame(right,style="Panel.TFrame");material_row.pack(fill="x",padx=10,pady=(0,2))
        ttk.Label(material_row,text="Body color",style="Panel.TLabel").pack(side="left")
        material=ttk.Combobox(material_row,textvariable=self.body_color_var,values=list(BODY_COLORS),state="readonly",width=15)
        material.pack(side="right");material.bind("<<ComboboxSelected>>",lambda e:self._render())
        ttk.Button(right,style="Controls.TButton",text="Move whole avatar…",command=self.open_position_window).pack(fill="x",padx=10,pady=(0,2))
        self.props_button=ttk.Button(right,style="Controls.TButton",text="Reference props (0 / 2)…",command=self.open_props_window);self.props_button.pack(fill="x",padx=10,pady=(0,2))
        ttk.Button(right,style="Controls.TButton",text="Photo to Pose",command=self.launch_photo_pose_tool).pack(fill="x",padx=10,pady=(0,2))
        self.position_label=ttk.Label(right,text="Position  X 0   Y 0   Z 0",style="Panel.TLabel")
        root_row=ttk.Frame(right,style="Panel.TFrame");root_row.pack(fill="x",padx=10,pady=(0,5))
        ttk.Button(root_row,style="Controls.TButton",text="Select Pelvis",command=self.select_center_root).pack(side="left",padx=(0,5))
        ttk.Label(root_row,text="Pelvis height",style="Panel.TLabel").pack(side="left")
        ttk.Scale(root_row,from_=XAF_PELVIS_Z_MIN,to=XAF_PELVIS_Z_MAX,variable=self.hip_distance_var,command=lambda _v:self._hip_distance_changed()).pack(side="left",fill="x",expand=True,padx=5)
        root_height_entry=ttk.Entry(root_row,textvariable=self.hip_distance_var,width=7);root_height_entry.pack(side="right");root_height_entry.bind("<Return>",lambda e:self._hip_distance_changed());root_height_entry.bind("<FocusOut>",lambda e:self._hip_distance_changed())
        self.xaf_root_label=ttk.Label(right,text=f"XAF PelvisNode Z  {PELVIS_TRANSLATION[2]:.3f}",style="Panel.TLabel")
        axis_row=ttk.Frame(right,style="Panel.TFrame");axis_row.pack(fill="x",padx=10,pady=(2,3))
        ttk.Label(axis_row,text="Drag axis",style="Panel.TLabel").pack(side="left",padx=(0,5))
        locks=ttk.Frame(right,style="Panel.TFrame");locks.pack(fill="x",padx=10,pady=3)
        for name in IK_CHAINS:
            ttk.Button(locks,text=name,style="Controls.TButton",command=lambda n=name:self.toggle_limb_lock(n)).pack(side="left",fill="x",expand=True,padx=1)
        self.lock_status=ttk.Label(right,text="Locks: none",style="Panel.TLabel");self.lock_status.pack(anchor="w",padx=12)
        self.axis_buttons=[];self.rotation_controls=[]
        for i,axis in enumerate("XYZ"):
            button=ttk.Button(axis_row,style="Controls.TButton",text=axis,width=4,command=lambda j=i:self.set_drag_axis(j));button.pack(side="left",padx=2);self.axis_buttons.append(button)
        ttk.Label(axis_row,text="Drag always on",style="Panel.TLabel").pack(side="right")
        for i, axis in enumerate("XYZ"):
            row=ttk.Frame(right,style="Panel.TFrame");row.pack(fill="x",padx=10,pady=2)
            ttk.Label(row,text=f"Rotate {axis}",style="Panel.TLabel",width=9).pack(side="left")
            sc=ttk.Scale(row,from_=-180,to=180,variable=self.rotation_vars[i],command=lambda _v,j=i:self._rotation_changed(j));sc.pack(side="left",fill="x",expand=True)
            sc.bind("<ButtonPress-1>",self._begin_bone_edit);sc.bind("<ButtonRelease-1>",self._end_bone_edit)
            entry=ttk.Entry(row,style="Controls.TEntry",textvariable=self.rotation_entry_vars[i],width=8)
            self.rotation_controls.append((sc,entry))
            entry.pack(side="right",padx=(6,0))
            entry.bind("<FocusIn>",lambda e,j=i:self._focus_rotation(e,j))
            entry.bind("<Return>",self._rotation_entry_changed)
            entry.bind("<FocusOut>",self._rotation_entry_changed)
        edit_buttons=ttk.Frame(right,style="Panel.TFrame");edit_buttons.pack(fill="x",padx=10,pady=(4,2))
        ttk.Button(edit_buttons,style="Controls.TButton",text="Reset",command=self.reset_selected).pack(side="left",fill="x",expand=True,padx=(0,2))
        self.bone_undo_button=ttk.Button(edit_buttons,style="Controls.TButton",text="↶ Undo",command=self.undo_selected_bone);self.bone_undo_button.pack(side="left",fill="x",expand=True,padx=2)
        self.bone_redo_button=ttk.Button(edit_buttons,style="Controls.TButton",text="↷ Redo",command=self.redo_selected_bone);self.bone_redo_button.pack(side="left",fill="x",expand=True,padx=(2,0))
        ttk.Button(right,style="Controls.TButton",text="Reset all rotations (preview)",command=self.reset_all).pack(fill="x",padx=10,pady=3)
        ttk.Label(right,text="STARTING POSE",style="Panel.TLabel",font=("Segoe UI",10,"bold")).pack(anchor="w",padx=12,pady=(6,2))
        pose_row=ttk.Frame(right,style="Panel.TFrame");pose_row.pack(fill="x",padx=10)
        ttk.Button(pose_row,style="Controls.TButton",text="Standing",command=lambda:self.apply_pose_preset("standing")).pack(side="left",fill="x",expand=True,padx=(0,2))
        ttk.Button(pose_row,style="Controls.TButton",text="Sitting",command=lambda:self.apply_pose_preset("sitting")).pack(side="left",fill="x",expand=True,padx=(2,0))

        # Group Pose lives directly in the main window so no separate workspace
        # is required.  It stays deliberately compact to preserve viewport space.
        ttk.Label(right,text="GROUP POSE",style="Panel.TLabel",font=("Segoe UI",10,"bold")).pack(anchor="w",padx=12,pady=(6,2))
        group_actions=ttk.Frame(right,style="Panel.TFrame");group_actions.pack(fill="x",padx=10,pady=(0,3))
        self.group_add_button=ttk.Button(group_actions,style="Controls.TButton",text="+ Add Character",command=self.add_group_character)
        self.group_add_button.pack(side="left",fill="x",expand=True,padx=(0,2))
        self.group_remove_button=ttk.Button(group_actions,style="Controls.TButton",text="Remove Active",command=self.remove_group_character,state="disabled")
        self.group_remove_button.pack(side="left",fill="x",expand=True,padx=(2,0))

        self.group_inline_button_frame=ttk.Frame(right,style="Panel.TFrame")
        self.group_inline_button_frame.pack(fill="x",padx=10,pady=(0,3))

        facing_row=ttk.Frame(right,style="Panel.TFrame");facing_row.pack(fill="x",padx=10,pady=(0,3))
        ttk.Label(facing_row,text="Facing",style="Panel.TLabel",width=7).pack(side="left")
        for label,value in [("-90°",-90),("0°",0),("90°",90),("180°",180)]:
            ttk.Button(facing_row,style="Controls.TButton",text=label,width=5,command=lambda v=value:self._set_group_yaw_inline(v)).pack(side="left",fill="x",expand=True,padx=1)
        self.group_inline_info=ttk.Label(right,text="Avi 1 active",style="Panel.TLabel")
        self.group_inline_info.pack(anchor="w",padx=12,pady=(0,2))
        self._refresh_group_controls()

        timeline=ttk.Frame(self,style="Panel.TFrame");timeline.pack(fill="x",padx=10,pady=(6,0))
        time_row=ttk.Frame(timeline,style="Panel.TFrame");time_row.pack(fill="x",padx=10,pady=(7,3))
        ttk.Label(time_row,text="TIMELINE",style="Panel.TLabel",font=("Segoe UI",10,"bold")).pack(side="left",padx=(0,6))
        self.timeline_avi_label=ttk.Label(time_row,text="AVI 1",style="Panel.TLabel",font=("Segoe UI",10,"bold"));self.timeline_avi_label.pack(side="left",padx=(0,10))
        self.time_var=tk.DoubleVar(value=0); self.time_scale=ttk.Scale(time_row,from_=0,to=self.duration,variable=self.time_var,command=self._time_changed);self.time_scale.pack(side="left",fill="x",expand=True)
        self.time_label=ttk.Label(time_row,text="0.00s",style="Panel.TLabel",width=7);self.time_label.pack(side="left",padx=(6,8))
        ttk.Label(time_row,text="Go to",style="Panel.TLabel").pack(side="left",padx=(0,4))
        self.goto_time_var=tk.StringVar(value="0.00")
        goto_entry=ttk.Entry(time_row,textvariable=self.goto_time_var,width=9,justify="center");goto_entry.pack(side="left")
        goto_entry.bind("<Return>",self._go_to_time)
        ttk.Label(time_row,text="s",style="Panel.TLabel").pack(side="left",padx=(3,4))
        ttk.Button(time_row,text="Go",width=4,command=self._go_to_time).pack(side="right")
        ttk.Button(time_row,text="Previous key",command=lambda:self._jump_key(-1)).pack(side="left",padx=2)
        ttk.Button(time_row,text="Next key",command=lambda:self._jump_key(1)).pack(side="left",padx=2)
        self.motion_bar=tk.Canvas(timeline,height=36,bg="#101c2e",highlightthickness=1,highlightbackground="#30445e",cursor="hand2")
        self.motion_bar.pack(fill="x",padx=10,pady=(0,4));self.motion_bar.bind("<Configure>",lambda e:self._draw_motion_bar());self.motion_bar.bind("<Button-1>",self._motion_bar_click);self.motion_bar.bind("<B1-Motion>",self._motion_bar_drag);self.motion_bar.bind("<ButtonRelease-1>",self._motion_bar_release)
        self.bind_all("<Control-c>",lambda e:(self.copy_keyframe(),"break")[1]);self.bind_all("<Control-v>",lambda e:(self.paste_keyframe(),"break")[1])
        key_row=ttk.Frame(timeline,style="Panel.TFrame");key_row.pack(fill="x",padx=10,pady=(0,7))
        ttk.Label(key_row,text="Duration",style="Panel.TLabel").pack(side="left")
        self.duration_var=tk.DoubleVar(value=self.duration);duration_entry=ttk.Spinbox(key_row,from_=0.1,to=300,increment=.1,textvariable=self.duration_var,width=7,command=self._duration_changed);duration_entry.pack(side="left",padx=(5,10));duration_entry.bind("<Return>",lambda e:self._duration_changed());duration_entry.bind("<FocusOut>",lambda e:self._duration_changed())
        ttk.Button(key_row,text="▶ Play",command=self.play).pack(side="left",padx=2);ttk.Button(key_row,text="■ Stop",command=self.stop).pack(side="left",padx=(2,12))
        ttk.Button(key_row,text="Copy keyframe",command=self.copy_keyframe).pack(side="left",fill="x",expand=True,padx=2)
        ttk.Button(key_row,text="Save bones + position",command=self.save_full_pose_keyframe).pack(side="left",fill="x",expand=True,padx=2)
        ttk.Button(key_row,text="Paste keyframe",command=self.paste_keyframe).pack(side="left",fill="x",expand=True,padx=2)
        ttk.Button(key_row,text="Delete bones + position",command=self.delete_full_pose_keyframe).pack(side="left",fill="x",expand=True,padx=(2,0))

        history_row=ttk.Frame(timeline,style="Panel.TFrame");history_row.pack(fill="x",padx=10,pady=(0,6))
        self.timeline_undo_button=ttk.Button(history_row,text="Undo timeline",command=self.undo_timeline);self.timeline_undo_button.pack(side="left")
        self.timeline_redo_button=ttk.Button(history_row,text="Redo timeline",command=self.redo_timeline);self.timeline_redo_button.pack(side="left",padx=5)
        ttk.Label(history_row,text="Teal: selected part / position. Grey: other keys.",style="Panel.TLabel").pack(side="left",padx=8)
        bone_tools_row=history_row
        bone_tools=ttk.Frame(bone_tools_row,style="Panel.TFrame");bone_tools.pack(side="right")
        ttk.Button(bone_tools,style="Controls.TButton",text="Bone keyframe editor…",command=self.open_keyframe_editor).pack(side="left",padx=(6,2))
        bone_keys=ttk.Frame(bone_tools,style="Panel.TFrame");bone_keys.pack(side="left",padx=2)
        ttk.Button(bone_keys,style="Controls.TButton",text="Save bone key",command=lambda:self.edit_current_bone_key("add")).pack(side="left",fill="x",expand=True,padx=(0,2))
        ttk.Button(bone_keys,style="Controls.TButton",text="Delete bone key",command=lambda:self.edit_current_bone_key("delete")).pack(side="left",fill="x",expand=True,padx=(2,0))

        bottom=ttk.Frame(self);bottom.pack(fill="x",padx=10,pady=(6,10));ttk.Label(bottom,textvariable=self.status_var).pack(side="left")

    def open_keyframe_editor(self):
        if self.keyframe_editor is None:self.keyframe_editor=KeyframeEditor(self)
        else:self.keyframe_editor.window.deiconify();self.keyframe_editor.window.lift()
    def edit_current_bone_key(self,action):
        try:
            edit_key(self,self.selected,action,self.time_var.get())
            self.status_var.set(f"{self.bone_map()[self.selected].name}: bone key {'saved' if action=='add' else 'deleted'} at {float(self.time_var.get()):.4f}s")
        except (ValueError,tk.TclError) as error:self.status_var.set(str(error))

    def bone_map(self): return {b.id:b for b in self.bones}

    # ---- Additive Group Pose workspace (up to ten characters) ----
    def _snapshot_current_character(self):
        return {
            "bones": clone(self.bones), "keyframes": clone(self.keyframes),
            "ik_locks":clone(self.ik_locks),"disabled_tracks":sorted(self.disabled_tracks), "root_keyframes": clone(self.root_keyframes), "morph_tracks": clone(self.morph_tracks),
            "avatar_offset": list(self.avatar_offset), "yaw": float(getattr(self,"group_yaw",0.0)),
            "selected": int(self.selected),
            "bone_undo": self.bone_undo, "bone_redo": self.bone_redo,
            "timeline_undo": self.timeline_undo, "timeline_redo": self.timeline_redo,
        }

    def _load_character_snapshot(self,state):
        self.disabled_tracks=set(state.get("disabled_tracks",[]));self.ik_locks=clone(state.get("ik_locks",{}))
        self.bone_undo={int(k):v for k,v in state.get("bone_undo",{}).items()}; self.bone_redo={int(k):v for k,v in state.get("bone_redo",{}).items()}
        self.timeline_undo=state.get("timeline_undo",[]);self.timeline_redo=state.get("timeline_redo",[]);self._bone_edit_start=None
        self.bones=clone(state["bones"]); self.keyframes=clone(state.get("keyframes",{}))
        self.root_keyframes=clone(state.get("root_keyframes",{})); self.morph_tracks=clone(state.get("morph_tracks",{}))
        self.avatar_offset=list(state.get("avatar_offset",[0,0,0])); self.group_yaw=float(state.get("yaw",0.0))
        self.selected=int(state.get("selected",1)); [v.set(x) for v,x in zip(self.position_vars,self.avatar_offset)]
        if hasattr(self,"hip_distance_var"):self.hip_distance_var.set(round(pelvis_distance_from_offset(self.avatar_offset[2]),3))
        if hasattr(self,"position_label"):self.position_label.config(text=f"Position  X {self.avatar_offset[0]:g}   Y {self.avatar_offset[1]:g}   Z {self.avatar_offset[2]:g}")
        self._refresh_bones(); self.select_bone(self.selected)

    def _ensure_group_started(self):
        if self.group_characters:return
        first=self._snapshot_current_character(); first["yaw"]=0.0
        self.group_characters=[first]; self.group_active=0; self.group_enabled=True

    def _save_active_group_character(self):
        if self.group_enabled and self.group_characters and 0<=self.group_active<len(self.group_characters):
            self.group_characters[self.group_active]=self._snapshot_current_character()

    def add_group_character(self):
        self._ensure_group_started(); self._save_active_group_character()
        if len(self.group_characters)>=MAX_CHARACTERS:
            self.status_var.set("Group Pose already has the maximum of 10 characters"); return
        idx=len(self.group_characters); state=clone({k:v for k,v in self.group_characters[0].items() if k not in ("bone_undo","bone_redo","timeline_undo","timeline_redo")})
        offset,yaw=DEFAULT_PLACEMENTS[idx]; state["avatar_offset"]=list(offset); state["yaw"]=float(yaw)
        # A new person starts from Character 1's current visible pose, but owns
        # a completely independent timeline from the moment it is created.
        state["ik_locks"]={};state["disabled_tracks"]=[];state["keyframes"]={}; state["root_keyframes"]={}; state["morph_tracks"]={}
        state["bone_undo"]={};state["bone_redo"]={};state["timeline_undo"]=[];state["timeline_redo"]=[]
        self.group_characters.append(state); self.switch_group_character(idx)
        self.status_var.set(f"Added Character {idx+1} — mirrored and offset from Character 1")
        self._refresh_group_window(); self._refresh_group_controls()

    def switch_group_character(self,index):
        self._ensure_group_started(); index=int(index)
        if not 0<=index<len(self.group_characters):return
        self._save_active_group_character(); self.group_active=index; self.group_enabled=True
        self._load_character_snapshot(self.group_characters[index]); self._refresh_group_window(); self._refresh_group_controls(); self._draw_motion_bar(); self._render()

    def remove_group_character(self):
        self._ensure_group_started()
        if self.group_active==0:
            self.status_var.set("Character 1 is the reference character and cannot be removed"); return
        removed=self.group_active
        self.group_characters.pop(self.group_active); self.group_glbs.pop(removed,None)
        # Re-index cached preview models after removing a middle character.
        self.group_glbs={((i-1) if i>removed else i):m for i,m in self.group_glbs.items()}
        self.group_active=max(0,min(self.group_active-1,len(self.group_characters)-1))
        self._load_character_snapshot(self.group_characters[self.group_active]); self._refresh_group_window(); self._render()

    def disable_group_mode(self):
        if self.group_characters:self._save_active_group_character(); self.switch_group_character(0)
        self.group_enabled=False; self.group_yaw=0.0; self.group_characters=[]; self.group_active=0; self.group_glbs.clear()
        if self.group_window and self.group_window.winfo_exists():self.group_window.destroy()
        self.group_window=None; self.status_var.set("Single-avatar mode — original editor behavior")
        self._refresh_group_controls(); self._render()

    def _set_group_yaw(self,value=None):
        if not self.group_enabled:return
        try:self.group_yaw=float(self.group_yaw_var.get() if value is None else value)
        except (ValueError,tk.TclError):return
        self._save_active_group_character(); self._render()

    def _set_group_yaw_inline(self,value):
        self.playing=False
        self._ensure_group_started()
        self.group_yaw=float(value)
        self._save_active_group_character()
        self._refresh_group_controls()
        self._render()

    def _refresh_group_controls(self):
        frame=getattr(self,"group_inline_button_frame",None)
        if frame is None:return
        for child in frame.winfo_children():child.destroy()
        count=len(self.group_characters) if self.group_characters else 1
        active=self.group_active if self.group_characters else 0
        # Two compact rows of five at the ten-avatar maximum.
        for i in range(count):
            text=f"Avi {i+1}" + (" •" if i==active else "")
            btn=ttk.Button(frame,text=text,width=6,command=lambda n=i:self.switch_group_character(n))
            btn.grid(row=i//5,column=i%5,padx=1,pady=1,sticky="ew")
        for col in range(5):frame.columnconfigure(col,weight=1)
        if hasattr(self,"group_remove_button"):
            self.group_remove_button.configure(state=("disabled" if active==0 else "normal"))
        if hasattr(self,"group_add_button"):
            self.group_add_button.configure(state=("disabled" if count>=MAX_CHARACTERS else "normal"))
        if hasattr(self,"group_inline_info"):
            yaw=self.group_yaw if self.group_characters else 0.0
            self.group_inline_info.config(text=f"Avi {active+1} active  •  Facing {yaw:g}°  •  {count}/{MAX_CHARACTERS}")
        if hasattr(self,"transform_avi_label"):
            self.transform_avi_label.config(text=f"AVI {active+1}")
        if hasattr(self,"timeline_avi_label"):
            self.timeline_avi_label.config(text=f"AVI {active+1}")


    def _refresh_group_window(self):
        self._refresh_group_controls()
        if not (self.group_window and self.group_window.winfo_exists()):return
        for child in self.group_button_frame.winfo_children():child.destroy()
        for i in range(len(self.group_characters)):
            text=f"Character {i+1}"+("  ACTIVE" if i==self.group_active else "")
            btn=ttk.Button(self.group_button_frame,text=text,command=lambda n=i:self.switch_group_character(n))
            btn.grid(row=i//5,column=i%5,padx=2,pady=2,sticky="ew")
        for col in range(5):
            self.group_button_frame.columnconfigure(col,weight=1)
        self.group_info_label.config(text=f"{len(self.group_characters)} / {MAX_CHARACTERS} characters  •  Active: Character {self.group_active+1}")
        if hasattr(self,"group_yaw_var"):self.group_yaw_var.set(self.group_yaw)

    @staticmethod
    def _rotate_group_point(point,pivot,yaw):
        if not yaw:return list(point)
        a=math.radians(float(yaw)); ca,sa=math.cos(a),math.sin(a)
        x=point[0]-pivot[0]; y=point[1]-pivot[1]
        return [pivot[0]+ca*x-sa*y,pivot[1]+sa*x+ca*y,point[2]]

    def _studio_pose(self,model,bones):
        current=rig_pose_matrices(bones,{b.id:b.rotation for b in bones},[0,0,0])
        rest_key=tuple((b.id,b.parent,tuple(b.translation)) for b in bones)
        if getattr(model,"_studio_rest_key",None)!=rest_key:
            model._studio_rest=rig_pose_matrices(bones,{bid:list(RIG_STANDING_ROTATIONS.get(bid,[0,0,0])) for bid in range(86)},[0,0,0])
            model._studio_rest_key=rest_key
        return current,model._studio_rest

    def _skin_joint_positions(self,model,bones,state):
        current,rest=self._studio_pose(model,bones)
        return {bid:self._group_editor_vertex(v,state)
                for bid,v in model.positions_from_rig(current,rest).items()}

    def _group_positions_for_state(self,state):
        bones=state["bones"]; offset=state.get("avatar_offset",[0,0,0])
        index=next((i for i,c in enumerate(self.group_characters) if c is state),None)
        model=self._group_glb_for(index) if index is not None and self.glb else None
        if model is not None:
            return self._skin_joint_positions(model,bones,state)
        positions=rig_pose_positions(bones,{b.id:b.rotation for b in bones},offset) if all(any(b.id==bid for b in bones) for bid in range(1,86)) else {}
        yaw=float(state.get("yaw",0.0)); pivot=[offset[0],offset[1],0]
        return {bid:self._rotate_group_point(p,pivot,yaw) for bid,p in positions.items()}

    def _group_glb_for(self,index):
        """Return a dedicated preview skin for a non-active group character."""
        if index in self.group_glbs:return self.group_glbs[index]
        if GLBModel is None:return None
        model_path=Path(__file__).with_name("Female04 (poses).glb")
        if not model_path.exists():return None
        try:
            model=GLBModel(model_path); self.group_glbs[index]=model; return model
        except Exception:
            return None

    def _group_editor_vertex(self,v,state):
        """Convert one skinned GLB vertex to group/editor space incl. yaw."""
        off=state.get("avatar_offset",[0,0,0])
        point=[v[0]+off[0],-v[2]+off[1],v[1]-650+off[2]]
        yaw=float(state.get("yaw",0.0))
        return self._rotate_group_point(point,[off[0],off[1],0],yaw) if yaw else point



    def world_positions(self):
        # Visual style is independent from animation math. Both the modern and
        # red rig renderers use the exact matrices written to IAF.
        if all(bid in self.bone_map() for bid in range(1,86)):
            self.rig_world=rig_pose_matrices(self.bones,{b.id:b.rotation for b in self.bones},self.avatar_offset)
            if self.glb:
                state={"avatar_offset":self.avatar_offset,"yaw":self.group_yaw if self.group_enabled else 0}
                out=self._skin_joint_positions(self.glb,self.bones,state)
                self._display_joints=out
                return out
            out={bid:rig_to_editor_world(rig_transform(matrix,[0,0,0])) for bid,matrix in self.rig_world.items()}
            if self.group_enabled and self.group_yaw:
                pivot=[self.avatar_offset[0],self.avatar_offset[1],0]
                out={bid:self._rotate_group_point(p,pivot,self.group_yaw) for bid,p in out.items()}
            return out
        bm=self.bone_map(); cache={}
        def calc(bid):
            if bid in cache:return cache[bid]
            b=bm[bid]
            if b.parent not in bm: pos=list(b.translation); rot=euler_matrix(b.rotation)
            else:
                pp,pr=calc(b.parent); rel=mat_vec(pr,b.translation);pos=[pp[i]+rel[i] for i in range(3)]
                # Good visual approximation for the editor; exported rotations remain exact.
                rot=mat_mul(pr,euler_matrix(b.rotation))
            cache[bid]=(pos,rot);return cache[bid]
        for b in self.bones:calc(b.id)
        return {k:[v[0][i]+body_offset_for_bone(k,self.avatar_offset)[i] for i in range(3)] for k,v in cache.items()}

    def _view_coordinates(self,p):
        x,y,z=p;z+=120.0
        if self.view=="front":return x,z,y
        if self.view=="back":return -x,z,-y
        if self.view=="left":return y,z,-x
        if self.view=="right":return -y,z,x
        if self.view=="top":return x,-y,-z
        if self.view=="bottom":return x,y,z
        yaw=math.radians(self.cam_yaw);pitch=math.radians(self.cam_pitch)
        a=math.cos(yaw)*x-math.sin(yaw)*y
        depth=math.sin(yaw)*x+math.cos(yaw)*y
        return a,math.cos(pitch)*z-math.sin(pitch)*depth,math.sin(pitch)*z+math.cos(pitch)*depth

    def frame_scene(self):
        self.zoom=1.0;self.cam_pan=[0.0,0.0]
        points=list(self.world_positions().values())
        if self.group_enabled:
            for i,state in enumerate(self.group_characters):
                if i!=self.group_active:points.extend(self._group_positions_for_state(state).values())
        if not points:return
        # The mesh extends beyond its joints, especially above the head.
        lo=[min(p[i] for p in points) for i in range(3)];hi=[max(p[i] for p in points) for i in range(3)]
        points.extend(([lo[0]-45,lo[1],lo[2]-30],[hi[0]+45,hi[1],hi[2]+130]))
        pts=[self.project(p) for p in points];xs,ys=zip(*pts)
        w=max(1,self.canvas.winfo_width());h=max(1,self.canvas.winfo_height())
        self.zoom=max(.15,min(8,min(max(1,w-180)/max(1,max(xs)-min(xs)),max(1,h-180)/max(1,max(ys)-min(ys)))))
        pts=[self.project(p) for p in points];xs,ys=zip(*pts)
        self.cam_pan=[w/2-(max(xs)+min(xs))/2,h/2-(max(ys)+min(ys))/2]
        self._render();self.status_var.set("Scene fitted to view")

    def _studio_material_color(self,normal,active=True,base=None):
        base=base or BODY_COLORS.get(self.body_color_var.get(),BODY_COLORS["Ocean teal"])
        length=math.sqrt(sum(v*v for v in normal)) or 1.0
        light=min(1.0,abs(sum(normal[i]*(-.35,-.45,.82)[i] for i in range(3))/length))
        # Cooler shadows and warm highlights give the matte surface more depth.
        shadow=tuple(.35*v+.65*c for v,c in zip(base,(36,57,88)))
        diffuse=light**.75
        rgb=[shadow[i]*(1-diffuse)+base[i]*diffuse for i in range(3)]
        highlight=.42*light**5
        rgb=[v*(1-highlight)+warm*highlight for v,warm in zip(rgb,(255,239,213))]
        if not active:rgb=[.65*v+.35*grey for v,grey in zip(rgb,(149,165,179))]
        return "#"+"".join(f"{max(0,min(255,round(v))):02x}" for v in rgb)

    def _studio_body_faces(self,model,state,active):
        faces=[]
        for vertices,indices,_color in model.last_vertices:
            points=[self._group_editor_vertex(v,state) for v in vertices]
            screens=[self.project(v) for v in points]
            depths=[self._view_coordinates(v)[2] for v in points]
            normals=[[0.0,0.0,0.0] for _ in points];triangles=[]
            # Every triangle is retained. Skipping triangles creates holes.
            for k in range(0,len(indices)-2,3):
                ids=indices[k:k+3]
                if any(i<0 or i>=len(points) for i in ids):continue
                a,b,c=(points[i] for i in ids)
                u=[b[i]-a[i] for i in range(3)];v=[c[i]-a[i] for i in range(3)]
                n=[u[1]*v[2]-u[2]*v[1],u[2]*v[0]-u[0]*v[2],u[0]*v[1]-u[1]*v[0]]
                for index in ids:
                    for axis in range(3):normals[index][axis]+=n[axis]
                triangles.append(ids)
            for ids in triangles:
                n=[sum(normals[index][axis] for index in ids) for axis in range(3)]
                fill=self._studio_material_color(n,active)
                faces.append((sum(depths[i] for i in ids)/3,[screens[i] for i in ids],fill))
        return faces

    def _studio_bodies(self):
        if self.playing and not self.playback_body_var.get():
            self._playback_bodies();return
        faces=[]
        states=[(self.group_active,{"bones":self.bones,"avatar_offset":self.avatar_offset,"yaw":self.group_yaw},True)]
        if self.group_enabled:
            states.extend((i,c,False) for i,c in enumerate(self.group_characters) if i!=self.group_active)
        for index,state,active in states:
            model=self.glb if active else self._group_glb_for(index)
            if model is None:continue
            bones=state["bones"]
            if not all(any(b.id==bid for b in bones) for bid in range(1,86)):continue
            current,rest=self._studio_pose(model,bones)
            model.update_from_rig(current,rest)
            faces.extend(self._studio_body_faces(model,state,active))
        # Sort the whole group together in camera space, not separately by AVI.
        for _depth,points,fill in sorted(faces,key=lambda f:f[0],reverse=True):
            self.canvas.create_polygon(*points,fill=fill,outline=fill,width=0)

    def _playback_bodies(self):
        states=[(self.world_positions(),True)]
        if self.group_enabled:
            states.extend((self._group_positions_for_state(state),False) for i,state in enumerate(self.group_characters) if i!=self.group_active)
        faces=[]
        for positions,active in states:
            for points in mannequin_faces(positions):
                a,b,c=points[:3];u=[b[i]-a[i] for i in range(3)];v=[c[i]-a[i] for i in range(3)]
                normal=[u[1]*v[2]-u[2]*v[1],u[2]*v[0]-u[0]*v[2],u[0]*v[1]-u[1]*v[0]]
                faces.append((sum(self._view_coordinates(p)[2] for p in points)/len(points),[self.project(p) for p in points],self._studio_material_color(normal,active)))
        for _,points,color in sorted(faces,key=lambda f:f[0],reverse=True):self.canvas.create_polygon(*points,fill=color,outline=color,width=0)

    def _studio_shadows(self):
        offsets=[self.avatar_offset]
        if self.group_enabled:offsets.extend(c["avatar_offset"] for i,c in enumerate(self.group_characters) if i!=self.group_active)
        for offset in offsets:
            for radius,color in ((145,"#122033"),(115,"#101b2b"),(82,"#0c1726")):
                points=[self.project([offset[0]+radius*math.cos(i*math.pi/16),offset[1]+radius*.65*math.sin(i*math.pi/16),-649+self.floor_height]) for i in range(32)]
                self.canvas.create_polygon(*points,fill=color,outline="",smooth=True)

    def _studio_compass(self):
        c=self.canvas;cx=c.winfo_width()-55;cy=c.winfo_height()-56
        c.create_oval(cx-36,cy-36,cx+36,cy+36,fill="#182235",outline="#34506a")
        origin=self._view_coordinates([0,0,0])
        for label,p,color in (("X",[29,0,0],"#d67468"),("Y",[0,29,0],"#389789"),("Z",[0,0,29],"#558ab6")):
            end=self._view_coordinates(p);dx=end[0]-origin[0];dy=-(end[1]-origin[1])
            c.create_line(cx,cy,cx+dx,cy+dy,fill=color,width=2,arrow="last")
            c.create_text(cx+dx*1.2,cy+dy*1.2,text=label,fill=color,font=("Segoe UI",8,"bold"))

    def project(self,p):
        a,vertical,depth=self._view_coordinates(p)
        perspective=max(.5,min(2.0,1/(1+depth/3200))) if self.view=="perspective" else 1.0
        scale=min(max(self.canvas.winfo_width(),1),max(self.canvas.winfo_height(),1))/1400*self.zoom
        return (self.canvas.winfo_width()/2+a*perspective*scale+self.cam_pan[0],
                self.canvas.winfo_height()/2-vertical*perspective*scale+self.cam_pan[1])

    def _render(self):
        if not hasattr(self,"canvas"):return
        if not self.playing:self._solve_live_locks()
        c=self.canvas;c.delete("all");w=max(c.winfo_width(),1);h=max(c.winfo_height(),1)
        # A calm studio backdrop, with depth supplied by the world grid.
        for y in range(0,h,24):
            f=y/max(1,h);rgb=[int(a+(b-a)*f) for a,b in zip((9,17,30),(20,35,54))]
            c.create_rectangle(0,y,w,y+24,fill="#"+"".join(f"{v:02x}" for v in rgb),outline="")
        pos=self.world_positions();self.screen_bones={bid:self.project(p) for bid,p in pos.items()}
        self.rig_bone_segments={};self.rig_gizmo_segments={}
        if self.group_enabled and not self.playing:self._save_active_group_character()
        if self.show_floor.get():self._render_floor();self._studio_shadows()
        self._render_props()
        if self.show_body.get() and not getattr(self,"_orbit_moving",False):
            if self.glb:self._studio_bodies()
            elif self.mesh.vertices:
                faces=[];screen=[self.project(v) for v in self.mesh.vertices]
                for face in self.mesh.faces:
                    if len(face)>=3 and all(0<=i<len(screen) for i in face):
                        faces.append((sum(self._view_coordinates(self.mesh.vertices[i])[2] for i in face)/len(face),face))
                for _,face in sorted(faces,reverse=True):c.create_polygon(*(screen[i] for i in face),fill="#97bdb9",outline="#81a9a7")
            elif len(self.bones)>=86:self._playback_bodies()
            else:self._render_builtin_body()
        if self.group_enabled:
            for i,state in enumerate(self.group_characters):
                if i==self.group_active:continue
                screen={bid:self.project(p) for bid,p in self._group_positions_for_state(state).items()}
                if self.show_skeleton.get():
                    for parent,bid in visible_skeleton_edges(state["bones"],screen):c.create_line(*screen[parent],*screen[bid],fill="#7296b1",width=2)
                if 1 in screen:
                    x,y=screen[1];c.create_text(x+15,y,text=f"AVI {i+1}",fill="#a6bad1",font=("Segoe UI",9,"bold"),anchor="w")
        if self.show_skeleton.get():
            for parent,bid in visible_skeleton_edges(self.bones,self.screen_bones):
                c.create_line(*self.screen_bones[parent],*self.screen_bones[bid],fill="#70b5c1",width=2)
            for bid,(x,y) in self.screen_bones.items():
                r=3 if bid!=self.selected else 5
                c.create_oval(x-r,y-r,x+r,y+r,fill="#b7e9ed",outline="#609fae",width=1)
        if self.selected in self.screen_bones:
            x,y=self.screen_bones[self.selected]
            c.create_oval(x-8,y-8,x+8,y+8,outline="#24877c",width=2)
            c.create_oval(x-3,y-3,x+3,y+3,fill="#24877c",outline="")
        if self.show_gizmo.get():self._render_rig_gizmo()
        c.create_text(22,20,anchor="nw",text=self.view.upper(),fill="#d9e9fa",font=("Segoe UI",10,"bold"))
        c.create_text(22,41,anchor="nw",text=f"AVI {self.group_active+1}  ·  {self.bone_map().get(self.selected,Bone(0,'')).name}",fill="#93abc3",font=("Segoe UI",9))
        c.create_text(22,h-22,anchor="sw",text="Right-drag orbit   ·   Middle-drag pan   ·   Scroll zoom   ·   Double-click fit",fill="#91aac4",font=("Segoe UI",9))
        self._studio_compass()


    def _render_rig_gizmo(self):
        # The established rig matrices drive modern, conventional axis handles.
        c=self.canvas;matrix=getattr(self,"rig_world",{}).get(self.selected)
        self.rig_gizmo_segments={}
        if matrix is None:return
        joint="XYZ" if self.free_joints.get() else (JOINT_TYPES[self.selected] if self.selected<len(JOINT_TYPES) else "")
        def point(local):
            p=rig_to_editor_world(rig_transform(matrix,local))
            if self.group_enabled and self.group_yaw:p=self._rotate_group_point(p,[self.avatar_offset[0],self.avatar_offset[1],0],self.group_yaw)
            return self.project(p)
        if self.glb and self.selected in getattr(self,"_display_joints",{}):
            pivot=rig_to_editor_world(rig_transform(matrix,[0,0,0]))
            if self.group_enabled and self.group_yaw:
                pivot=self._rotate_group_point(pivot,[self.avatar_offset[0],self.avatar_offset[1],0],self.group_yaw)
            delta=[a-b for a,b in zip(self._display_joints[self.selected],pivot)]
            original_point=point
            def point(local):
                # Translate the gizmo to the displayed skin joint.
                screen=original_point(local)
                base=self.project(pivot)
                moved=self.project([pivot[i]+delta[i] for i in range(3)])
                return [screen[i]+moved[i]-base[i] for i in range(2)]
        origin=point([0,0,0])
        for label,local,color in (("X",[130,0,0],"#d87568"),("Y",[0,130,0],"#319c82"),("Z",[0,0,130],"#558bc2")):
            if label not in joint:continue
            end=point(local);self.rig_gizmo_segments[label]=(origin,end)
            c.create_line(*origin,*end,fill=color,width=3,arrow="last",arrowshape=(9,11,4))
            c.create_text(*end,text=label,fill=color,font=("Segoe UI",9,"bold"),anchor="sw")

    def _rig_mode_changed(self):
        self._axis_drag_end();self.set_drag_axis(None)
        self._refresh_axis_buttons();self._render()

    def _refresh_axis_buttons(self):
        if not hasattr(self,"axis_buttons"):return
        joint="XYZ" if self.free_joints.get() else (JOINT_TYPES[self.selected] if self.selected<len(JOINT_TYPES) else "")
        for axis,button in zip("XYZ",self.axis_buttons):
            if axis not in joint:button.state(["disabled"])
            else:button.state(["!disabled"])
        for axis,widgets in zip("XYZ",self.rotation_controls):
            for widget in widgets:widget.state(["!disabled"] if axis in joint else ["disabled"])
        if self.drag_axis is not None and "XYZ"[self.drag_axis] not in joint:
            self.drag_axis=None;self._axis_drag_start=None

    def _render_floor(self):
        z=-650+self.floor_height;extent=int(700*max(1,min(5,float(self.floor_size_var.get()))));c=self.canvas
        corners=[self.project([x,y,z]) for x,y in ((-extent,-extent),(extent,-extent),(extent,extent),(-extent,extent))]
        c.create_polygon(*corners,fill="#142238" if self.floor_solid_var.get() else "",outline="#324c65",width=1)
        for i in range(-extent,extent+1,100):
            color="#36566f" if i==0 else "#233951"
            c.create_line(*self.project([i,-extent,z]),*self.project([i,extent,z]),fill=color,width=1)
            c.create_line(*self.project([-extent,i,z]),*self.project([extent,i,z]),fill=color,width=1)

    def _render_props(self):
        c=self.canvas
        for pi,prop in enumerate(self.reference_props):
            verts=prop_vertices(prop);screen=[self.project(v) for v in verts];color="#d6a85f" if pi==self.prop_index_var.get() else "#778da8"
            fill=("#443a2e" if pi==self.prop_index_var.get() else "#263140") if prop.solid else ""
            # Draw farther faces first so a solid prop reads as one closed object instead of a stack of random triangles.
            faces=[]
            for face in prop.faces[:2500]:
                try:
                    depth=sum(verts[i][1] for i in face)/len(face)
                    faces.append((depth,face))
                except (IndexError,ZeroDivisionError):
                    pass
            for _depth,face in sorted(faces,reverse=True):
                c.create_polygon(*(screen[i] for i in face),fill=fill,outline=color,width=1)


    def _render_builtin_body(self):
        """Draw a solid poseable mannequin around the built-in skeleton."""
        c=self.canvas; p=self.screen_bones
        if not all(i in p for i in range(21)): return
        scale=min(max(c.winfo_width(),1),max(c.winfo_height(),1))/1400*self.zoom
        skin="#97bdb9"; shade="#78a39f"; torso="#8ab5b1"; outline="#6a9693"
        def limb(a,b,width,color=skin):
            c.create_line(*p[a],*p[b],fill=outline,width=max(3,int(width*scale+4)),capstyle=tk.ROUND)
            c.create_line(*p[a],*p[b],fill=color,width=max(2,int(width*scale)),capstyle=tk.ROUND)
        def joint(i,r,color=skin):
            x,y=p[i]; rr=max(3,r*scale); c.create_oval(x-rr,y-rr,x+rr,y+rr,fill=color,outline=shade,width=1)
        # Legs and arms are drawn first so the torso overlaps their roots.
        for a,b,w in [(13,14,18),(14,15,14),(17,18,18),(18,19,14)]: limb(a,b,w)
        for a,b,w in [(5,6,15),(6,7,14),(7,8,11),(9,10,15),(10,11,14),(11,12,11)]: limb(a,b,w)
        # Feet and hands.
        for i in (8,12): joint(i,8)
        limb(15,16,13); limb(19,20,13)
        for i in (16,20): joint(i,9)
        # Hips and torso form a filled body instead of another thick line.
        lhip,rhip=p[13],p[17]; lshoulder,rshoulder=p[6],p[10]
        c.create_polygon(lhip,rhip,rshoulder,lshoulder,fill=torso,outline=outline,width=2,smooth=True)
        limb(0,1,27,torso); limb(1,2,31,torso); limb(2,3,13,skin)
        # Head, with a small orientation mark so turns remain visible.
        hx,hy=p[4]; hr=max(10,20*scale); vr=max(13,27*scale)
        c.create_oval(hx-hr,hy-vr,hx+hr,hy+vr,fill=skin,outline=shade,width=2)
        c.create_arc(hx-hr*.45,hy-vr*.05,hx+hr*.45,hy+vr*.55,start=200,extent=140,style="arc",outline=shade,width=1)

    def _refresh_bones(self):
        selected=self.selected;query=self.bone_search_var.get().strip().lower() if hasattr(self,"bone_search_var") else ""
        self.bone_tree.delete(*self.bone_tree.get_children())
        grouped={name:[] for name,_ids in BONE_GROUPS};grouped["Other"]=[]
        for b in self.bones:
            if query and query not in b.name.lower() and query != str(b.id):continue
            grouped[bone_group_name(b.id)].append(b)
        for index,(group,bones) in enumerate(grouped.items()):
            if not bones:continue
            parent=self.bone_tree.insert("","end",iid=f"group_{index}",text=f"{group}  ({len(bones)})",open=bool(query) or group in ("Root & Pelvis","Spine & Head"))
            for b in bones:self.bone_tree.insert(parent,"end",iid=str(b.id),text=f"{b.name}   [{b.id}]")
        if self.bone_tree.exists(str(selected)):self.select_bone(selected)
        elif query:
            matches=[b.id for b in self.bones if self.bone_tree.exists(str(b.id))]
            if matches:self.select_bone(matches[0])

    def clear_bone_search(self):
        self.bone_search_var.set("");self._refresh_bones();self.bone_search_entry.focus_set()

    def select_bone(self,bid):
        if bid not in self.bone_map():return
        self.selected=bid;b=self.bone_map()[bid];self.selected_label.config(text=b.name)
        self._sync_rotation_fields(b.rotation)
        # Do not re-select an already selected row. On Windows/Tk this emits
        # <<TreeviewSelect>> again and previously caused an endless callback loop.
        if self.bone_tree.exists(str(bid)):
            if self.bone_tree.selection() != (str(bid),):
                self.bone_tree.selection_set(str(bid))
            self.bone_tree.see(str(bid))
        self._refresh_axis_buttons()
        if hasattr(self,"time_var"):self._draw_motion_bar()
        self._render()

    def _bone_selected(self,_=None):
        s=self.bone_tree.selection()
        if s and s[0].isdigit():self.select_bone(int(s[0]))
    def _axis_key(self,event,axis):
        if isinstance(event.widget,(tk.Entry,ttk.Entry,ttk.Spinbox)):return
        self.set_drag_axis(axis)
    def set_drag_axis(self,axis):
        if axis is not None:
            joint="XYZ" if self.free_joints.get() else (JOINT_TYPES[self.selected] if self.selected<len(JOINT_TYPES) else "")
            if "XYZ"[axis] not in joint:
                self.status_var.set(f"The rig restricts {self.bone_map()[self.selected].name} to {joint or 'no'} rotation axes");return
        if self._free_drag_start is not None:self._axis_drag_end()
        self.drag_axis=axis;self._axis_drag_start=None
        if "axis_buttons" in self.__dict__:
            for i,button in enumerate(self.axis_buttons):button.state(["pressed"] if i==axis else ["!pressed"])
        if axis is None:self.status_var.set("Drag always on — Free joints unlocks all directions")
        else:self.status_var.set(f"{'XYZ'[axis]} for the next drag; release returns to normal joint dragging")

    def _canvas_left_press(self,event):
        self.canvas.focus_set()
        if self.drag_axis is None:
            points=getattr(self,"screen_bones",{})
            bid=min(points,key=lambda k:(points[k][0]-event.x)**2+(points[k][1]-event.y)**2) if points else None
            # Joint centers take precedence over the overlapping handle origins.
            if bid is not None and (points[bid][0]-event.x)**2+(points[bid][1]-event.y)**2 < 144:
                self.select_bone(bid)
            bid=self.selected
            if bid not in self.bone_map():return
            self._begin_bone_edit()
            self._free_drag_start=(event.x,event.y,bid)
            self._free_drag_center=points.get(bid,(event.x,event.y))
            return
        if self.selected not in self.bone_map():return
        self._begin_bone_edit();self._axis_drag_start=(event.x,float(self.rotation_vars[self.drag_axis].get()))
    def _axis_drag_motion(self,event):
        start=getattr(self,"_free_drag_start",None)
        if start is not None:
            x,y,bid=start
            if bid!=self.selected:
                self._axis_drag_end();return
            allowed="XYZ" if self.free_joints.get() else (JOINT_TYPES[bid] if bid<len(JOINT_TYPES) else "")
            if set(allowed)==set("XYZ"):
                values=trackball_rotation(self.bone_map()[bid].rotation,(x,y),(event.x,event.y),self._free_drag_center)
            else:
                values=free_drag_rotation(self.bone_map()[bid].rotation,event.x-x,event.y-y,allowed)
            for var,value in zip(self.rotation_vars,values):var.set(value)
            self._free_drag_start=(event.x,event.y,bid)
            self._rotation_changed()
            return
        if self.drag_axis is None or self._axis_drag_start is None:return
        start_x,start_angle=self._axis_drag_start
        self.rotation_vars[self.drag_axis].set(round(axis_drag_angle(start_angle,event.x-start_x),3));self._rotation_changed()
    def _axis_drag_end(self,_event=None):
        if getattr(self,"_free_drag_start",None) is not None:
            self._free_drag_start=None;self._end_bone_edit()
        if self._axis_drag_start is not None:
            self._axis_drag_start=None;self._end_bone_edit()
            self.set_drag_axis(None)

    def toggle_limb_lock(self,name):
        if not self._rotation_entry_changed():return
        self._remember_timeline()
        if name in self.ik_locks:del self.ik_locks[name]
        else:self.ik_locks[name]=capture_lock(self.bones,self.avatar_offset,name,self.group_yaw)
        self._save_active_group_character();self._render()
        self.status_var.set(f"{name} {'locked at its current position' if name in self.ik_locks else 'unlocked'}")
    def _solve_live_locks(self):
        unreachable=solve_locks(self.bones,self.avatar_offset,self.ik_locks,self.group_yaw)
        if 'lock_status' in self.__dict__:self.lock_status.configure(text='Locks: '+(', '.join(self.ik_locks) or 'none')+(' · reach limit' if unreachable else ''))
        return unreachable
    def _baked_ik_tracks(self):
        count=int(math.ceil(self.duration*30))
        if count>60000:raise ValueError("Animation is too long to bake limb locks at 30 fps")
        source=self._snapshot_current_character();tracks={str(b.id):{} for b in self.bones if 1<=b.id<=85};roots={}
        for t in [min(i/30,self.duration) for i in range(count+1)]:
            state=clone(source);self._apply_time_to_character_state(state,t)
            for b in state['bones']:
                if str(b.id) in tracks:tracks[str(b.id)][str(t)]=list(b.rotation)
            roots[str(t)]=list(state['avatar_offset'])
        return tracks,roots

    def _mirror_toggle(self):
        self._end_bone_edit()
        self.status_var.set("Mirror limbs on: edits and saved bone keys affect both sides" if self.mirror_limbs.get() else "Mirror limbs off")
    def _mirror_selected(self):
        if self.mirror_limbs.get():
            result=mirrored(self,self.selected,self.bone_map()[self.selected].rotation)
            if result is not None:
                target,rotation=result;self.bone_map()[target].rotation=rotation
    def _bone_history_record(self,bid,rotation):
        other=mirror_partner(self.bones,bid) if self.mirror_limbs.get() else None
        return {"rotation":list(rotation),"paired":{str(other):list(self.bone_map()[other].rotation)}} if other is not None else list(rotation)
    def _restore_bone_record(self,bid,record):
        self.bone_map()[bid].rotation=list(record["rotation"] if isinstance(record,dict) else record)
        if isinstance(record,dict):
            for key,value in record.get("paired",{}).items():
                if int(key) in self.bone_map():self.bone_map()[int(key)].rotation=list(value)
    def _opposite_record(self,bid,record):
        if not isinstance(record,dict):return list(self.bone_map()[bid].rotation)
        return {"rotation":list(self.bone_map()[bid].rotation),"paired":{key:list(self.bone_map()[int(key)].rotation) for key in record.get("paired",{}) if int(key) in self.bone_map()}}

    def _sync_rotation_fields(self,values):
        for var,text,value in zip(self.rotation_vars,self.rotation_entry_vars,values):
            angle=(float(value)+180)%360-180 if not -180<=float(value)<=180 else float(value)
            var.set(angle);text.set(f"{angle:.3f}")
        self._rotation_fields_synced=tuple(v.get() for v in self.rotation_vars)
    def _focus_rotation(self,event,index):
        self._begin_bone_edit();self._rotation_editing=index
        event.widget.selection_range(0,"end");event.widget.icursor("end")
    def _rotation_changed(self,_=None):
        self.playing=False
        if self.selected in self.bone_map():
            values=[max(-180,min(180,float(v.get()))) for v in self.rotation_vars]
            self.bone_map()[self.selected].rotation=values
            self._mirror_selected()
            self._sync_rotation_fields(values)
            if self.group_enabled:self._save_active_group_character()
            self._render()
    def _rotation_entry_changed(self,_=None):
        try:
            values=[float(v.get()) for v in self.rotation_vars]
            unchanged=tuple(values)==self._rotation_fields_synced and all(text.get()==f"{value:.3f}" for text,value in zip(self.rotation_entry_vars,values))
            if unchanged:
                self._end_bone_edit();return True
            if self._rotation_editing is not None:
                values[self._rotation_editing]=float(self.rotation_entry_vars[self._rotation_editing].get())
            if not all(math.isfinite(v) for v in values):raise ValueError()
            for var,value in zip(self.rotation_vars,values):var.set(max(-180,min(180,value)))
            self._rotation_changed();self._end_bone_edit()
            return True
        except (tk.TclError,ValueError,OverflowError):
            self.status_var.set("Invalid rotation: enter finite numbers before saving")
            return False
    def _begin_bone_edit(self,_=None):
        self.playing=False
        if self.selected in self.bone_map() and self._bone_edit_start is None:
            self._bone_edit_start=(self.selected,list(self.bone_map()[self.selected].rotation))
            self._mirror_edit_start=self._bone_history_record(self.selected,self.bone_map()[self.selected].rotation)
    def _end_bone_edit(self,_=None):
        if self._bone_edit_start:
            bid,old=self._bone_edit_start;self._bone_edit_start=None
            if bid in self.bone_map() and old!=self.bone_map()[bid].rotation:
                self.bone_undo.setdefault(bid,[]).append(self._mirror_edit_start if isinstance(self._mirror_edit_start,dict) else old);self.bone_undo[bid]=self.bone_undo[bid][-30:]
                # A fresh edit creates a new history branch, so old redo states are no longer valid.
                self.bone_redo[bid]=[]
        self._refresh_history_buttons()
    def _remember_bone(self,bid):
        if bid in self.bone_map():
            self.bone_undo.setdefault(bid,[]).append(self._bone_history_record(bid,self.bone_map()[bid].rotation));self.bone_undo[bid]=self.bone_undo[bid][-30:]
            self.bone_redo[bid]=[]
    def undo_selected_bone(self):
        self.playing=False
        if self.selected not in self.bone_map():return
        history=self.bone_undo.get(self.selected,[])
        if not history:self.status_var.set("Nothing to undo for this bone");return
        current=self._opposite_record(self.selected,history[-1])
        self.bone_redo.setdefault(self.selected,[]).append(current);self.bone_redo[self.selected]=self.bone_redo[self.selected][-30:]
        self._restore_bone_record(self.selected,history.pop());self.select_bone(self.selected);self.status_var.set(f"Undid last change to {self.bone_map()[self.selected].name}")
    def redo_selected_bone(self):
        self.playing=False
        if self.selected not in self.bone_map():return
        history=self.bone_redo.get(self.selected,[])
        if not history:self.status_var.set("Nothing to redo for this bone");return
        current=self._opposite_record(self.selected,history[-1])
        self.bone_undo.setdefault(self.selected,[]).append(current);self.bone_undo[self.selected]=self.bone_undo[self.selected][-30:]
        self._restore_bone_record(self.selected,history.pop());self.select_bone(self.selected);self.status_var.set(f"Redid change to {self.bone_map()[self.selected].name}")
    def reset_selected(self):
        self.playing=False
        self._remember_bone(self.selected);self.bone_map()[self.selected].rotation=[0,0,0];self._mirror_selected();self.select_bone(self.selected)
    def reset_all(self):
        self.playing=False
        self._remember_timeline()
        for b in self.bones:b.rotation=[0,0,0]
        self.select_bone(self.selected);self.status_var.set("All bone rotations reset")
    def open_position_window(self):
        if self.position_window and self.position_window.winfo_exists():self.position_window.lift();return
        w=tk.Toplevel(self);self.position_window=w;w.title("Move avatar and floor");w.geometry("470x430");w.resizable(False,False);w.configure(bg="#182235");w.transient(self)
        ttk.Label(w,text="WHOLE AVATAR POSITION",style="Panel.TLabel",font=("Segoe UI",11,"bold")).pack(anchor="w",padx=14,pady=(14,8))
        labels=("X — Left / Right","Y — Forward / Back","Z — Lower / Higher")
        for i,label in enumerate(labels):
            row=ttk.Frame(w,style="Panel.TFrame");row.pack(fill="x",padx=14,pady=5)
            ttk.Label(row,text=label,style="Panel.TLabel",width=20).pack(side="left")
            ttk.Scale(row,from_=-600,to=600,variable=self.position_vars[i],command=lambda _v:self._position_changed()).pack(side="left",fill="x",expand=True,padx=6)
            entry=ttk.Entry(row,textvariable=self.position_vars[i],width=9);entry.pack(side="right");entry.bind("<Return>",lambda e:self._position_changed());entry.bind("<FocusOut>",lambda e:self._position_changed())
        ttk.Button(w,text="Reset Position",command=self.reset_avatar_position).pack(fill="x",padx=14,pady=(12,4))
        floor=ttk.Frame(w,style="Panel.TFrame");floor.pack(fill="x",padx=14,pady=(10,5))
        ttk.Label(floor,text="Floor height",style="Panel.TLabel",width=20).pack(side="left")
        ttk.Scale(floor,from_=-600,to=600,variable=self.floor_height_var,command=lambda _v:self._floor_height_changed()).pack(side="left",fill="x",expand=True,padx=6)
        floor_entry=ttk.Entry(floor,textvariable=self.floor_height_var,width=9);floor_entry.pack(side="right");floor_entry.bind("<Return>",lambda e:self._floor_height_changed());floor_entry.bind("<FocusOut>",lambda e:self._floor_height_changed())
        ttk.Button(w,text="Reset Floor Height",command=self.reset_floor_height).pack(fill="x",padx=14,pady=4)
        size=ttk.Frame(w,style="Panel.TFrame");size.pack(fill="x",padx=14,pady=5)
        ttk.Label(size,text="Floor size",style="Panel.TLabel",width=20).pack(side="left")
        ttk.Scale(size,from_=1,to=5,variable=self.floor_size_var,command=lambda _v:self._render()).pack(side="left",fill="x",expand=True,padx=6)
        ttk.Label(size,textvariable=self.floor_size_var,style="Panel.TLabel",width=5).pack(side="right")
        ttk.Checkbutton(w,text="Solid floor",variable=self.floor_solid_var,command=self._render).pack(anchor="w",padx=14,pady=5)
        ttk.Label(w,text="Floor size supports 1× through 5×. The floor remains fixed.",style="Panel.TLabel").pack(anchor="w",padx=14,pady=4)

    def open_props_window(self):
        if self.prop_window and self.prop_window.winfo_exists():self.prop_window.lift();return
        w=tk.Toplevel(self);self.prop_window=w;w.title("Reference props — preview only");w.geometry("500x510");w.resizable(False,False);w.configure(bg="#182235");w.transient(self)
        ttk.Label(w,text="REFERENCE PROPS",style="Panel.TLabel",font=("Segoe UI",11,"bold")).pack(anchor="w",padx=14,pady=(14,3))
        ttk.Label(w,text="Maximum 2 OBJ props. Props are never saved or exported.",style="Panel.TLabel").pack(anchor="w",padx=14,pady=(0,8))
        actions=ttk.Frame(w,style="Panel.TFrame");actions.pack(fill="x",padx=14,pady=4)
        ttk.Button(actions,text="Add OBJ…",command=self.add_reference_prop).pack(side="left",fill="x",expand=True,padx=(0,2))
        ttk.Button(actions,text="Remove selected",command=self.remove_reference_prop).pack(side="left",fill="x",expand=True,padx=(2,0))
        builtins=ttk.Frame(w,style="Panel.TFrame");builtins.pack(fill="x",padx=14,pady=4)
        ttk.Label(builtins,text="Built in:",style="Panel.TLabel").pack(side="left",padx=(0,5))
        for name in ("Chair","Cube","Wall","Platform"):ttk.Button(builtins,text=name,command=lambda n=name:self.add_built_in_prop(n)).pack(side="left",fill="x",expand=True,padx=2)
        select=ttk.Frame(w,style="Panel.TFrame");select.pack(fill="x",padx=14,pady=5)
        ttk.Label(select,text="Selected prop",style="Panel.TLabel",width=18).pack(side="left")
        self.prop_combo=ttk.Combobox(select,state="readonly");self.prop_combo.pack(side="left",fill="x",expand=True);self.prop_combo.bind("<<ComboboxSelected>>",self._prop_selected)
        ttk.Label(w,text="POSITION",style="Panel.TLabel",font=("Segoe UI",10,"bold")).pack(anchor="w",padx=14,pady=(10,2))
        for i,label in enumerate(("X — Left / Right","Y — Forward / Back","Z — Lower / Higher")):
            row=ttk.Frame(w,style="Panel.TFrame");row.pack(fill="x",padx=14,pady=3);ttk.Label(row,text=label,style="Panel.TLabel",width=20).pack(side="left")
            ttk.Scale(row,from_=-1500,to=1500,variable=self.prop_position_vars[i],command=lambda _v:self._prop_changed()).pack(side="left",fill="x",expand=True,padx=5)
            entry=ttk.Entry(row,textvariable=self.prop_position_vars[i],width=8);entry.pack(side="right");entry.bind("<Return>",lambda _e:self._prop_changed())
        ttk.Label(w,text="ROTATION",style="Panel.TLabel",font=("Segoe UI",10,"bold")).pack(anchor="w",padx=14,pady=(8,2))
        for i,axis in enumerate("XYZ"):
            row=ttk.Frame(w,style="Panel.TFrame");row.pack(fill="x",padx=14,pady=3);ttk.Label(row,text=axis,style="Panel.TLabel",width=20).pack(side="left")
            ttk.Scale(row,from_=-360,to=360,variable=self.prop_rotation_vars[i],command=lambda _v:self._prop_changed()).pack(side="left",fill="x",expand=True,padx=5)
            ttk.Entry(row,textvariable=self.prop_rotation_vars[i],width=8).pack(side="right")
        scale=ttk.Frame(w,style="Panel.TFrame");scale.pack(fill="x",padx=14,pady=(8,3));ttk.Label(scale,text="Scale",style="Panel.TLabel",width=20).pack(side="left")
        ttk.Scale(scale,from_=.05,to=10,variable=self.prop_scale_var,command=lambda _v:self._prop_changed()).pack(side="left",fill="x",expand=True,padx=5)
        ttk.Entry(scale,textvariable=self.prop_scale_var,width=8).pack(side="right")
        solidrow=ttk.Frame(w,style="Panel.TFrame");solidrow.pack(fill="x",padx=14,pady=(8,3))
        ttk.Checkbutton(solidrow,text="Solid prop",variable=self.prop_solid_var,command=self._prop_solid_changed).pack(side="left")
        ttk.Label(solidrow,text="Filled / opaque preview",style="Panel.TLabel").pack(side="left",padx=(10,0))
        self._refresh_prop_controls()

    def add_reference_prop(self):
        if len(self.reference_props)>=2:messagebox.showinfo("Reference props","Only two reference props can be added at once.");return
        path=filedialog.askopenfilename(filetypes=[("Wavefront OBJ","*.obj")])
        if not path:return
        try:self.reference_props.append(load_obj_prop(path));self.prop_index_var.set(len(self.reference_props)-1);self._refresh_prop_controls();self._render();self.status_var.set(f"Reference prop added: {Path(path).name}")
        except Exception as error:messagebox.showerror("Reference prop",str(error))
    def add_built_in_prop(self,name):
        if len(self.reference_props)>=2:messagebox.showinfo("Reference props","Only two reference props can be added at once.");return
        self.reference_props.append(built_in_prop(name));self.prop_index_var.set(len(self.reference_props)-1);self._refresh_prop_controls();self._render();self.status_var.set(f"Built-in {name.lower()} added as a preview-only prop")
    def remove_reference_prop(self):
        if not self.reference_props:return
        self.reference_props.pop(max(0,min(self.prop_index_var.get(),len(self.reference_props)-1)));self.prop_index_var.set(max(0,len(self.reference_props)-1));self._refresh_prop_controls();self._render()
    def _prop_selected(self,_event=None):
        if hasattr(self,"prop_combo"):self.prop_index_var.set(max(0,self.prop_combo.current()))
        self._refresh_prop_controls();self._render()
    def _refresh_prop_controls(self):
        if hasattr(self,"props_button"):self.props_button.config(text=f"Reference props ({len(self.reference_props)} / 2)…")
        if not hasattr(self,"prop_combo"):return
        self.prop_combo["values"]=[p.name for p in self.reference_props]
        if not self.reference_props:
            self.prop_combo.set("");return
        index=max(0,min(self.prop_index_var.get(),len(self.reference_props)-1));self.prop_index_var.set(index);self.prop_combo.current(index);prop=self.reference_props[index]
        for var,value in zip(self.prop_position_vars,prop.position):var.set(value)
        for var,value in zip(self.prop_rotation_vars,prop.rotation):var.set(value)
        self.prop_scale_var.set(prop.scale);self.prop_solid_var.set(bool(getattr(prop,"solid",True)))
    def _prop_solid_changed(self):
        if not self.reference_props:return
        prop=self.reference_props[max(0,min(self.prop_index_var.get(),len(self.reference_props)-1))]
        prop.solid=bool(self.prop_solid_var.get());self._render()
    def _prop_changed(self):
        if not self.reference_props:return
        try:
            prop=self.reference_props[max(0,min(self.prop_index_var.get(),len(self.reference_props)-1))]
            prop.position=[float(v.get()) for v in self.prop_position_vars];prop.rotation=[float(v.get()) for v in self.prop_rotation_vars];prop.scale=float(self.prop_scale_var.get());self._render()
        except (ValueError,tk.TclError):pass

    def launch_photo_pose_tool(self):
        from photo_dependencies import ensure_photo_dependencies
        if not ensure_photo_dependencies(self):return
        # Photo to Pose is part of the Animator now: open it as a child window
        # in the same process instead of launching a second Python/CMD process.
        try:
            existing=getattr(self,"_photo_pose_window",None)
            if existing is not None and existing.winfo_exists():
                existing.deiconify();existing.lift();existing.focus_force();return
            from pose_photo_to_iaf import PhotoPoseApp
            self._photo_pose_window=PhotoPoseApp(self)
            self._photo_pose_window.transient(self)
            self._photo_pose_window.lift();self._photo_pose_window.focus_force()
            self.status_var.set("Photo to Pose opened")
        except Exception as error:
            messagebox.showerror("Photo to Pose",str(error))
    def launch_n24_analyzer(self):
        # Diagnostic tool, now a child window of the Animator (no separate program).
        try:
            existing=getattr(self,"_n24_window",None)
            if existing is not None and existing.winfo_exists():
                existing.deiconify();existing.lift();existing.focus_force();return
            from iaf_n24_analyzer import Analyzer
            self._n24_window=Analyzer(self)
            self._n24_window.lift();self._n24_window.focus_force()
        except Exception as error:
            messagebox.showerror("IAF n24 Analyzer",str(error))
    def _position_changed(self):
        self.playing=False
        try:self.avatar_offset=[float(v.get()) for v in self.position_vars]
        except (ValueError,tk.TclError):return
        pelvis_z=max(XAF_PELVIS_Z_MIN,min(XAF_PELVIS_Z_MAX,pelvis_distance_from_offset(self.avatar_offset[2])))
        self.avatar_offset[2]=pelvis_offset_from_distance(pelvis_z)
        self.position_vars[2].set(round(self.avatar_offset[2],3))
        self.position_label.config(text=f"Position  X {self.avatar_offset[0]:g}   Y {self.avatar_offset[1]:g}   Z {self.avatar_offset[2]:g}")
        if hasattr(self,"hip_distance_var"):self.hip_distance_var.set(round(pelvis_distance_from_offset(self.avatar_offset[2]),3))
        if hasattr(self,"xaf_root_label"):self.xaf_root_label.config(text=f"XAF PelvisNode Z  {pelvis_distance_from_offset(self.avatar_offset[2]):.3f}")
        if self.group_enabled:self._save_active_group_character()
        self._render()
    def _hip_distance_changed(self):
        self.playing=False
        try:distance=float(self.hip_distance_var.get())
        except (ValueError,tk.TclError):return
        distance=max(XAF_PELVIS_Z_MIN,min(XAF_PELVIS_Z_MAX,distance))
        if hasattr(self,"time_var") and abs(distance-pelvis_distance_from_offset(self.avatar_offset[2]))<.0005:return
        if hasattr(self,"time_var"):self._remember_timeline()
        self.hip_distance_var.set(round(distance,3))
        # The older animator attached its translation arrows (gizmoBone)
        # to PelvisNode, not to the stationary Female03MasterRoot.
        if 1 in self.bone_map() and self.selected!=1:self.select_bone(1)
        self.avatar_offset[2]=pelvis_offset_from_distance(distance)
        self.position_vars[2].set(round(self.avatar_offset[2],3))
        self.position_label.config(text=f"Position  X {self.avatar_offset[0]:g}   Y {self.avatar_offset[1]:g}   Z {self.avatar_offset[2]:g}")
        self.xaf_root_label.config(text=f"XAF PelvisNode Z  {distance:.3f}")
        # This field is the literal third TRANSLATION value of XAF bone 1.
        # Store it immediately at the current frame so export cannot fall back
        # to an older root keyframe or the 663.894 standing bind height.
        if hasattr(self,"time_var"):
            t=str(round(float(self.time_var.get()),4));self.root_keyframes[t]=list(self.avatar_offset)
            if hasattr(self,"motion_bar"):self._draw_motion_bar()
        self._render()
    def reset_avatar_position(self):
        self.avatar_offset=[0.0,0.0,0.0]
        for v in self.position_vars:v.set(0)
        self._position_changed();self.status_var.set("Whole-avatar position reset")
    def select_center_root(self):
        self.cam_pan=[0.0,0.0];self.select_bone(1 if 1 in self.bone_map() else 0);self.status_var.set("PelvisNode selected — XAF Pelvis Z directly controls bone 1 TRANSLATION Z")
    def _floor_height_changed(self):
        try:self.floor_height=float(self.floor_height_var.get())
        except (ValueError,tk.TclError):return
        self._render()
    def reset_floor_height(self):
        self.floor_height=0.0;self.floor_height_var.set(0);self._render();self.status_var.set("Floor height reset")
    def apply_pose_preset(self,name):
        if (self.keyframes or self.root_keyframes) and not messagebox.askyesno("Replace timeline?","This starting pose clears the active AVI timeline. Continue? Timeline Undo can restore it."):return
        self._remember_timeline()
        for b in self.bones:b.rotation=[0,0,0]
        if name=="sitting" and len(self.bones)>=61:
            # Values used by the comparison pose. Mirrored thighs
            # move into depth and both -Y calf edits project to the same side,
            # matching the rig display.
            for bid,rotation in SITTING_LEG_ROTATIONS.items():self.bone_map()[bid].rotation=list(rotation)
            self.avatar_offset=[0,0,pelvis_offset_from_distance(OLD_SITTING_PELVIS_Z)]
        else:
            for bid,rotation in RIG_STANDING_ROTATIONS.items():self.bone_map()[bid].rotation=list(rotation)
            self.avatar_offset=[0,0,0]
        for v,x in zip(self.position_vars,self.avatar_offset):v.set(x)
        self._position_changed()
        self.keyframes={};self.root_keyframes={};self.time_var.set(0);self.current_time=0
        if hasattr(self,"goto_time_var"):self.goto_time_var.set("0.00")
        self._draw_motion_bar();self.select_bone(self.selected);self.status_var.set(f"{name.title()} starting pose applied — timeline cleared")
    def set_view(self,v):
        self.view=v;self.frame_scene()
    def change_zoom(self,n):self.zoom=max(.15,min(8,self.zoom*n));self._render()
    def _wheel(self,e):self.change_zoom(1.1 if e.delta>0 else 1/1.1)
    def reset_camera(self):
        self.cam_yaw=-25.0;self.cam_pitch=-14.0;self.cam_pan=[0.0,0.0];self.zoom=1.0;self.view="perspective"
        self.frame_scene();self.status_var.set("Studio perspective reset")
    def _right_start(self,e):
        # Windows/Tk uses state bit 0x0004 for the Control modifier.
        self._right_drag_mode="pan" if e.state & 0x0004 else "orbit"
        (self._pan_start if self._right_drag_mode=="pan" else self._orbit_start)(e)
    def _right_drag(self,e):
        (self._pan_drag if getattr(self,"_right_drag_mode","orbit")=="pan" else self._orbit_drag)(e)
    def _ctrl_right_start(self,e):
        self._right_drag_mode="pan";self._pan_start(e);return "break"
    def _ctrl_right_drag(self,e):
        self._right_drag_mode="pan";self._pan_drag(e);return "break"
    def _orbit_start(self,e):
        if self.view!="perspective":
            self.cam_yaw,self.cam_pitch={"front":(0,0),"back":(180,0),"left":(-90,0),"right":(90,0),"top":(0,90),"bottom":(0,-90)}[self.view]
            self.view="perspective"
        self._camera_drag=(e.x,e.y,self.cam_yaw,self.cam_pitch)
    def _orbit_drag(self,e):
        if self.view!="perspective" or not self._camera_drag:return
        x,y,yaw,pitch=self._camera_drag;self.cam_yaw=yaw+(e.x-x)*.45;self.cam_pitch=pitch+(e.y-y)*.35;self._orbit_moving=True;self._request_camera_render()
        if self._orbit_idle_job is not None:self.after_cancel(self._orbit_idle_job)
        self._orbit_idle_job=self.after(180,self._orbit_idle)
    def _orbit_idle(self):
        self._orbit_idle_job=None;self._orbit_moving=False;self._render()
    def _pan_start(self,e):
        self._camera_drag=(e.x,e.y,self.cam_pan[0],self.cam_pan[1])
    def _pan_drag(self,e):
        if not self._camera_drag:return
        x,y,px,py=self._camera_drag;self.cam_pan=[px+e.x-x,py+e.y-y];self._request_camera_render()
    def _request_camera_render(self):
        if self._camera_render_job is None:
            def draw():self._camera_render_job=None;self._render()
            self._camera_render_job=self.after(16,draw)
    def _camera_end(self,_=None):
        if self._orbit_idle_job is not None:self.after_cancel(self._orbit_idle_job);self._orbit_idle_job=None
        self._orbit_moving=False
        self._camera_drag=None
        self._right_drag_mode=None
        if self._camera_render_job is not None:
            self.after_cancel(self._camera_render_job);self._camera_render_job=None
        self._render()
    def _refresh_history_buttons(self):
        for name,available in (("bone_undo_button",self.bone_undo.get(self.selected)),
                               ("bone_redo_button",self.bone_redo.get(self.selected)),
                               ("timeline_undo_button",self.timeline_undo),
                               ("timeline_redo_button",self.timeline_redo)):
            if hasattr(self,name):getattr(self,name).configure(state="normal" if available else "disabled")

    def _jump_key(self,direction):
        now=round(float(self.time_var.get()),4)
        keys=[t for t in self._keyframe_times() if (round(t,4)>now if direction>0 else round(t,4)<now)]
        if keys:self._seek(min(keys) if direction>0 else max(keys))
        else:self.status_var.set("No more keys in that direction")

    def _set_time_display(self,t):
        # Updating the cursor must not evaluate or replace a saved live pose.
        self.current_time=float(t);self.time_var.set(t)
        self.time_label.config(text=f"{t:.4f}s");self.goto_time_var.set(f"{t:.4f}")

    def _sync_pose_controls(self):
        for v,x in zip(self.position_vars,self.avatar_offset):v.set(x)
        z=pelvis_distance_from_offset(self.avatar_offset[2])
        self.hip_distance_var.set(z)
        self.position_label.config(text=f"Position  X {self.avatar_offset[0]:g}   Y {self.avatar_offset[1]:g}   Z {self.avatar_offset[2]:g}")
        self.xaf_root_label.config(text=f"XAF PelvisNode Z  {z:.3f}")
        self._refresh_bones();self.select_bone(self.selected)
        self._refresh_group_controls();self._draw_motion_bar();self._render()

    def _project_settings(self):
        return {"view":self.view,"zoom":self.zoom,
                "camera":{"yaw":self.cam_yaw,"pitch":self.cam_pitch,"pan":list(self.cam_pan),"body_while_rotating":False},
                "display":{"body_color":self.body_color_var.get(),"floor":bool(self.show_floor.get()),"floor_height":self.floor_height,
                           "floor_size":self.floor_size_var.get(),"floor_solid":bool(self.floor_solid_var.get()),
                           "torso_guide":False,"rig_rig":False,
                           "free_joints":bool(self.free_joints.get())}}

    def _apply_project_document(self,d):
        # Only normalized, validated documents are passed here.
        self.playing=False;self._bone_edit_start=None
        self.bone_undo={};self.bone_redo={};self.timeline_undo=[];self.timeline_redo=[]
        self.mesh=Mesh(**d["mesh"]);self.duration=d["duration"]
        self.duration_var.set(self.duration);self.time_scale.configure(to=self.duration)
        self.view=d["view"];self.zoom=d["zoom"]
        cam=d["camera"];self.cam_yaw=cam["yaw"];self.cam_pitch=cam["pitch"];self.cam_pan=list(cam["pan"])
        self.show_body_during_camera.set(False)
        display=d["display"];self.body_color_var.set(display.get("body_color","Ocean teal"));self.floor_height=display["floor_height"];self.floor_height_var.set(self.floor_height)
        for var,key in ((self.show_floor,"floor"),(self.free_joints,"free_joints"),
                        (self.floor_size_var,"floor_size"),(self.floor_solid_var,"floor_solid")):
            var.set(display[key])
        self.rig_overlay.set(False);self.show_torso_guide.set(False)
        self.group_glbs.clear();self.reference_props=[];self._refresh_prop_controls()
        gp=d.get("group_pose")
        if gp:
            self.group_characters=[{**clone(c),"bones":[Bone(**b) for b in c["bones"]]} for c in gp["characters"]]
            self.group_active=gp["active"];self.group_enabled=True
            self._load_character_snapshot(self.group_characters[self.group_active])
        else:
            self.group_characters=[];self.group_active=0;self.group_enabled=False;self.group_yaw=0.0
            self.bones=[Bone(**b) for b in d["bones"]];self.keyframes=clone(d["keyframes"])
            self.ik_locks=clone(d.get("ik_locks",{}));self.disabled_tracks=set(d.get("disabled_tracks",[]));self.root_keyframes=clone(d["root_keyframes"]);self.morph_tracks=clone(d["morph_tracks"])
            self.avatar_offset=list(d["avatar_position"]);self.selected=d["selected"]
        self._set_time_display(d["current_time"]);self._sync_pose_controls()

    def _install_project_document(self,d,label,mark_saved=False,glb_override=False):
        # Keep a rollback copy even though document errors are rejected earlier.
        backup=validate_project(self.project_data(),MAX_CHARACTERS)
        history=clone((self.bone_undo,self.bone_redo,self.timeline_undo,self.timeline_redo))
        groups=clone(self.group_characters);props=clone(self.reference_props)
        cached=self.group_glbs.copy();old_glb=self.glb;fingerprint=self._saved_fingerprint
        try:
            if glb_override:self.glb=None
            self._apply_project_document(d)
            if not mark_saved:
                # Importing into one avatar must not discard reference props or
                # unrelated avatars' editing history.
                self.reference_props=props;self._refresh_prop_controls()
                for i,character in enumerate(self.group_characters):
                    if i!=self.group_active and i<len(groups):
                        for key in ("bone_undo","bone_redo","timeline_undo","timeline_redo"):
                            if key in groups[i]:character[key]=groups[i][key]
            if mark_saved:self._mark_project_saved()
            self.status_var.set(label)
            return True
        except Exception as error:
            self.glb=old_glb
            self._apply_project_document(backup)
            self.bone_undo,self.bone_redo,self.timeline_undo,self.timeline_redo=history
            self.group_characters=groups;self.reference_props=props;self.group_glbs=cached
            self._saved_fingerprint=fingerprint;self._sync_pose_controls()
            messagebox.showerror(APP_NAME,f"Could not load the file; your previous project was restored.\n{error}")
            return False

    def _animation_import_document(self,duration,tracks,is_iaf=False,is_morph=False):
        d=self.project_data();d["duration"]=max(float(duration),float(d["duration"])) if d.get("group_pose") else float(duration)
        d["current_time"]=0.0
        target=d["group_pose"]["characters"][d["group_pose"]["active"]] if d.get("group_pose") else d
        if is_morph:
            target["morph_tracks"]=clone(tracks)
        else:
            keys={};roots={};ids={b["id"] for b in target["bones"]}
            for sid,frames in tracks.items():
                bid=int(sid)
                if bid not in ids or (is_iaf and not 1<=bid<=85):continue
                editor_bid=bid if self.glb and bid<len(BIND_ROTATIONS) else bid
                keys[str(editor_bid)]={}
                for frame in frames:
                    t=float(frame["time"]);q=frame.get("quaternion",[0,0,0,1])
                    if len(q)!=4 or not all(math.isfinite(float(v)) for v in q):raise ValueError("Invalid imported rotation")
                    r=editor_rotation(bid,q) if self.glb and bid<len(BIND_ROTATIONS) else euler_from_quat(q)
                    keys[str(editor_bid)][str(t)]=r
                    if bid==1 and "translation" in frame:
                        trans=frame["translation"]
                        if len(trans)!=3:raise ValueError("Invalid imported position")
                        roots[str(t)]=[trans[i]-PELVIS_TRANSLATION[i] for i in range(3)]
            target["keyframes"]=keys;target["root_keyframes"]=roots
        # Validate first, then evaluate the staged avatars at the import start.
        # Preserve the duration needed by tracks not replaced by this import.
        chars=d.get("group_pose",{}).get("characters",[d])
        last=max([d["duration"]]+[float(t) for c in chars for track in c.get("keyframes",{}).values() for t in track]+[float(t) for c in chars for t in c.get("root_keyframes",{})]+[float(f["time"]) for c in chars for frames in c.get("morph_tracks",{}).values() for f in frames])
        d["duration"]=last
        d=validate_project(d,MAX_CHARACTERS)
        chars=d.get("group_pose",{}).get("characters",[d])
        for c in chars:
            staged={**c,"bones":[Bone(**b) for b in c["bones"]],"avatar_offset":list(c.get("avatar_offset",c.get("avatar_position",[0,0,0])))}
            self._apply_time_to_character_state(staged,0.0)
            c["bones"]=[asdict(b) for b in staged["bones"]]
            c["avatar_offset" if "avatar_offset" in c else "avatar_position"]=staged["avatar_offset"]
        if d.get("group_pose"):
            active=d["group_pose"]["characters"][d["group_pose"]["active"]]
            for key in ("bones","keyframes","root_keyframes","morph_tracks","selected"):d[key]=clone(active[key])
            d["avatar_position"]=list(active["avatar_offset"])
        return validate_project(d,MAX_CHARACTERS)

    def _project_fingerprint(self):
        # Ignore navigation, undo stacks and interpolated values for keyed bones.
        self._save_active_group_character()
        states=self.group_characters if self.group_enabled and self.group_characters else [self._snapshot_current_character()]
        chars=[]
        for state in states:
            tracks=state.get("keyframes",{});bones=[]
            for bone in state["bones"]:
                b=asdict(bone)
                if tracks.get(str(bone.id)):
                    expected=self._interpolate_track_dict(tracks[str(bone.id)],min(map(float,tracks[str(bone.id)])) if str(bone.id) in state.get("disabled_tracks",[]) else float(self.time_var.get()),bone.rotation)
                    b.pop("rotation",None)
                    if any(abs(x-y)>.001 for x,y in zip(bone.rotation,expected)):
                        b["unsaved_rotation"]=list(bone.rotation)
                bones.append(b)
            roots=state.get("root_keyframes",{})
            offset=state.get("avatar_offset")
            if roots:
                expected=self._interpolate_track_dict(roots,min(map(float,roots)) if "position" in state.get("disabled_tracks",[]) else float(self.time_var.get()),offset)
                if all(abs(x-y)<=.001 for x,y in zip(offset,expected)):offset=None
            chars.append({"bones":bones,"keys":tracks,"roots":roots,
                          "morphs":state.get("morph_tracks",{}),"yaw":state.get("yaw",0),
                          "ik_locks":state.get("ik_locks",{}),"offset":offset,"disabled_tracks":state.get("disabled_tracks",[])})
        return json.dumps({"characters":chars,"duration":self.duration,"mesh":asdict(self.mesh),"settings":self._project_settings()},sort_keys=True)

    def _mark_project_saved(self):
        self._saved_fingerprint=self._project_fingerprint()

    def _confirm_replace_project(self):
        self.playing=False
        if not self._prepare_animation_export():return False
        if self._project_fingerprint()==getattr(self,"_saved_fingerprint",None):return True
        answer=messagebox.askyesnocancel("Unsaved changes","Save your project before continuing?")
        if answer is None:return False
        if answer:return bool(self.save_project())
        return True

    def close_project(self):
        if self._confirm_replace_project():self.destroy()

    def _timeline_state(self):
        return clone({"ik_locks":self.ik_locks,"disabled_tracks":sorted(self.disabled_tracks),"keyframes":self.keyframes,"root_keyframes":self.root_keyframes,
                      "rotations":{str(b.id):b.rotation for b in self.bones},
                      "avatar_offset":self.avatar_offset,"time":float(self.time_var.get()),"duration":self.duration,"selected":self.selected})

    def _remember_timeline(self):
        self.playing=False
        self.timeline_undo.append(self._timeline_state())
        self.timeline_undo=self.timeline_undo[-30:];self.timeline_redo=[]

    def _restore_timeline(self,state):
        self.disabled_tracks=set(state.get("disabled_tracks",[]));self.ik_locks=clone(state.get("ik_locks",{}))
        self.playing=False
        self.keyframes=clone(state["keyframes"]);self.root_keyframes=clone(state["root_keyframes"])
        self.avatar_offset=list(state["avatar_offset"])
        for b in self.bones:b.rotation=list(state["rotations"].get(str(b.id),b.rotation))
        self.selected=state.get("selected",self.selected)
        self.duration=state.get("duration",self.duration);self.duration_var.set(self.duration);self.time_scale.configure(to=self.duration)
        t=state.get("time",float(self.time_var.get()))
        if self.group_enabled:
            for i,character in enumerate(self.group_characters):
                if i!=self.group_active:self._apply_time_to_character_state(character,t)
        self._save_active_group_character()
        self._set_time_display(t);self._sync_pose_controls()
        self._refresh_history_buttons()

    def undo_timeline(self):
        if not self.timeline_undo:return
        self.timeline_redo.append(self._timeline_state());self._restore_timeline(self.timeline_undo.pop())
        self.status_var.set("Timeline change undone")

    def redo_timeline(self):
        if not self.timeline_redo:return
        self.timeline_undo.append(self._timeline_state());self._restore_timeline(self.timeline_redo.pop())
        self.status_var.set("Timeline change redone")

    def _edit_time(self):
        self.playing=False
        return round(float(self.time_var.get()),4)

    @staticmethod
    def _put_key(track,t,value):
        for key in list(track):
            if round(float(key),4)==t:del track[key]
        track[str(t)]=list(value)

    @staticmethod
    def _remove_key(track,t):
        found=False
        for key in list(track):
            if round(float(key),4)==t:del track[key];found=True
        return found

    def _seek(self,t):
        self.playing=False
        t=round(max(0.0,min(self.duration,float(t))),4)
        self.time_var.set(t);self.current_time=t;self.time_label.config(text=f"{t:.4f}s");self.goto_time_var.set(f"{t:.4f}")
        if self.group_enabled and self.group_characters:self.apply_group_time(t)
        else:self.apply_time(t)
        self._draw_motion_bar()

    def _duration_changed(self):
        try:
            duration=max(.1,valid_duration(self.duration_var.get(),self.duration))
            self._save_active_group_character()
            states=self.group_characters if self.group_enabled and self.group_characters else [self._snapshot_current_character()]
            last=max([0.0]+[float(t) for state in states for track in state.get("keyframes",{}).values() for t in track]+[float(t) for state in states for t in state.get("root_keyframes",{})]+[float(f.get("time",0)) for state in states for frames in state.get("morph_tracks",{}).values() for f in frames])
            self.duration=max(duration,last);self.duration_var.set(self.duration);self.time_scale.configure(to=self.duration)
            if duration<last:self.status_var.set("Duration kept at the last keyframe; delete later keys to shorten it")
            if float(self.time_var.get())>self.duration:self._seek(self.duration)
            self._draw_motion_bar()
        except (ValueError,tk.TclError):self.duration_var.set(self.duration)
    def _time_changed(self,_=None):
        self._seek(self.time_var.get())
    def _go_to_time(self,_=None):
        try:
            t=float(str(self.goto_time_var.get()).strip().replace(",","."))
            if not math.isfinite(t):raise ValueError()
        except (ValueError,tk.TclError):
            self.status_var.set("Enter a valid timeline time in seconds");return
        self._seek(t)
    def add_keyframe(self):
        if self.mirror_limbs.get() and mirror_partner(self.bones,self.selected) is not None:return self.edit_current_bone_key("add")
        t=self._edit_time()
        if not self._rotation_entry_changed():return False
        self._remember_timeline()
        b=self.bone_map()[self.selected];self._put_key(self.keyframes.setdefault(str(b.id),{}),t,b.rotation)
        if b.id==1:self._put_key(self.root_keyframes,t,self.avatar_offset)
        self._save_active_group_character();self._draw_motion_bar();self.status_var.set(f"Saved {b.name} at {t:.4f}s" + (" including position" if b.id==1 else ""))
    def copy_keyframe(self):
        try:
            t=self._edit_time()
            self.keyframe_clipboard=copy_keys(self,{(self.selected,t)})
            self.status_var.set(f"Copied selected keyframe at {t:.4f}s. Move the playhead and click Paste keyframe.")
        except (ValueError,TypeError,tk.TclError) as error:self.status_var.set(str(error))
    def paste_keyframe(self):
        try:
            if not getattr(self,"keyframe_clipboard",None):raise ValueError("Copy a keyframe first.")
            clipboard=[(name,0.0,list(value)) for name,_,value in self.keyframe_clipboard]
            change_keys(self,set(),"paste",clipboard=clipboard)
            self._draw_motion_bar();self.status_var.set(f"Pasted keyframe at {self._edit_time():.4f}s")
        except (ValueError,TypeError,tk.TclError) as error:self.status_var.set(str(error))
    def save_full_pose_keyframe(self):
        t=self._edit_time()
        if not self._rotation_entry_changed():return False
        self._remember_timeline()
        for b in self.bones:self._put_key(self.keyframes.setdefault(str(b.id),{}),t,b.rotation)
        self._put_key(self.root_keyframes,t,self.avatar_offset)
        self._save_active_group_character();self._draw_motion_bar();self.status_var.set(f"Avi {self.group_active+1}: saved bones and position at {t:.4f}s")
    def delete_keyframe(self):
        if self.mirror_limbs.get() and mirror_partner(self.bones,self.selected) is not None:return self.edit_current_bone_key("delete")
        t=self._edit_time()
        tracks=[self.keyframes.get(str(self.selected),{})]
        if self.selected==1:tracks.append(self.root_keyframes)
        if not any(round(float(k),4)==t for track in tracks for k in track):
            self.status_var.set("No key at this time for the selected target");return
        self._remember_timeline()
        for track in tracks:self._remove_key(track,t)
        self._save_active_group_character();self._seek(t)
        self.status_var.set("Key deleted; remaining tracks reevaluated. Unkeyed bones keep their current pose.")
    def delete_full_pose_keyframe(self):
        t=self._edit_time()
        tracks=list(self.keyframes.values())
        tracks.append(self.root_keyframes)
        if not any(round(float(k),4)==t for track in tracks for k in track):
            self.status_var.set("No key at this time for the selected target");return
        self._remember_timeline()
        for track in tracks:self._remove_key(track,t)
        self._save_active_group_character();self._seek(t)
        self.status_var.set("Key deleted; remaining tracks reevaluated. Unkeyed bones keep their current pose.")
    def _keyframe_times(self):
        return sorted({float(t) for track in self.keyframes.values() for t in track}|{float(t) for t in self.root_keyframes})
    def _interpolate_root(self,t):
        if not self.root_keyframes:return list(self.avatar_offset)
        frames=sorted((float(k),v) for k,v in self.root_keyframes.items())
        if "position" in self.disabled_tracks:return list(frames[0][1])
        if t<=frames[0][0]:return list(frames[0][1])
        if t>=frames[-1][0]:return list(frames[-1][1])
        for (ta,a),(tb,b) in zip(frames,frames[1:]):
            if ta<=t<=tb:
                f=(t-ta)/(tb-ta);return [a[i]+(b[i]-a[i])*f for i in range(3)]
        return list(self.avatar_offset)
    def _interpolate_bone(self,bid,t):
        track=self.keyframes.get(str(bid),{})
        if not track:return list(self.bone_map()[bid].rotation)
        frames=sorted((float(k),v) for k,v in track.items())
        if str(bid) in self.disabled_tracks:return list(frames[0][1])
        if t<=frames[0][0]:return list(frames[0][1])
        if t>=frames[-1][0]:return list(frames[-1][1])
        for (ta,a),(tb,b) in zip(frames,frames[1:]):
            if ta<=t<=tb:
                f=(t-ta)/(tb-ta);return [a[i]+(b[i]-a[i])*f for i in range(3)]
        return list(self.bone_map()[bid].rotation)
    def _timeline_slot_time(self,x):
        w=max(self.motion_bar.winfo_width(),20)
        return round(max(0.0,min(self.duration,(x-10)/max(1,w-20)*self.duration)),4)
    def _draw_motion_bar(self):
        self._refresh_history_buttons()
        if not hasattr(self,"motion_bar"):return
        c=self.motion_bar;c.delete("all");w=max(c.winfo_width(),20);left,right=10,w-10
        top,bottom=6,30;span=max(1,right-left)
        # Draw the timeline as clickable blocks. Up to 500 individual 0.01s
        # blocks are shown; for long animations the display groups them while
        # clicks still snap exactly to 0.01 seconds.
        hundredths=max(1,int(round(self.duration*100)))
        visual_slots=min(hundredths,500)
        slot_w=span/visual_slots
        for i in range(visual_slots):
            x0=left+i*slot_w;x1=left+(i+1)*slot_w
            c.create_rectangle(x0,top,x1,bottom,fill="#1b2b40",outline="#2d4058",width=1)
        # Saved full/partial keyframe times are solid orange blocks.
        key_times=self._keyframe_times()
        selected_times={round(float(t),4) for t in self.keyframes.get(str(self.selected),{})}
        if self.selected==1:selected_times.update(round(float(t),4) for t in self.root_keyframes)
        for t in key_times:
            center=left+span*max(0,min(1,t/max(self.duration,.001)))
            half=max(3.0,slot_w*.48)
            c.create_rectangle(center-half,top+1,center+half,bottom-1,fill="#24877c" if round(t,4) in selected_times else "#91a5b6",outline="#eaf2fa",width=1)
        self._draw_playhead()
    def _draw_playhead(self):
        c=self.motion_bar;c.delete("playhead")
        w=max(c.winfo_width(),20);left=10;span=max(1,w-20)
        slot_w=span/min(max(1,int(round(self.duration*100))),500)
        now=left+span*max(0,min(1,float(self.time_var.get())/max(self.duration,.001)))
        half=max(3.0,slot_w*.48)
        c.create_rectangle(now-half,4,now+half,32,outline="#7fddc5",width=2,tags="playhead")
        c.create_line(now,2,now,34,fill="#7fddc5",width=2,tags="playhead")
    def _motion_bar_click(self,e):
        self._motion_drag_start=None
        self._motion_drag_active=False
        self.motion_bar.focus_set()
        t=self._timeline_slot_time(e.x);times=self._keyframe_times()
        near=min(times,key=lambda x:abs(x-t)) if times else None
        threshold=max(.005,self.duration*5/max(1,self.motion_bar.winfo_width()-20))
        self._seek(near if near is not None and abs(near-t)<=threshold else t)
        time=self._edit_time()
        if near is not None and abs(near-t)<=threshold and any(round(float(k),4)==time for k in self.keyframes.get(str(self.selected),{})):
            self._motion_drag_start=(e.x,time,self.selected,self.group_active)
    def _motion_bar_drag(self,e):
        start=getattr(self,"_motion_drag_start",None)
        if start is None:return
        if abs(e.x-start[0])<4 and not self._motion_drag_active:return
        self._motion_drag_active=True
        delta=(e.x-start[0])/max(1,self.motion_bar.winfo_width()-20)*self.duration
        self.status_var.set(f"Move selected keyframe by {delta:+.4f}s; release to apply")
    def _motion_bar_release(self,e):
        start=getattr(self,"_motion_drag_start",None);self._motion_drag_start=None
        active=getattr(self,"_motion_drag_active",False);self._motion_drag_active=False
        if not start or not active or abs(e.x-start[0])<4:return
        if self.group_active!=start[3]:return
        delta=round((e.x-start[0])/max(1,self.motion_bar.winfo_width()-20)*self.duration,4)
        if abs(delta)<.00005:return
        try:
            change_keys(self,{(start[2],start[1])},"move",delta)
            self._seek(round(start[1]+delta,4))
            self._draw_motion_bar();self.status_var.set(f"Moved selected keyframe by {delta:+.4f}s")
        except (ValueError,TypeError,tk.TclError) as error:self.status_var.set(str(error))
    def _interpolate_track_dict(self, track, t, fallback=None):
        if not track:return clone(fallback) if fallback is not None else None
        frames=sorted((float(k),v) for k,v in track.items())
        if t<=frames[0][0]:return clone(frames[0][1])
        if t>=frames[-1][0]:return clone(frames[-1][1])
        for (ta,a),(tb,b) in zip(frames,frames[1:]):
            if ta<=t<=tb:
                f=(t-ta)/(tb-ta) if tb!=ta else 0.0
                return [a[i]+(b[i]-a[i])*f for i in range(min(len(a),len(b)))]
        return clone(fallback) if fallback is not None else None

    def _apply_time_to_character_state(self,state,t):
        bones=state.get("bones",[])
        bm={b.id:b for b in bones}
        for sid,track in state.get("keyframes",{}).items():
            try:bid=int(sid)
            except (TypeError,ValueError):continue
            if bid not in bm or not track:continue
            r=self._interpolate_track_dict(track,min(map(float,track)) if str(bid) in state.get("disabled_tracks",[]) else t,bm[bid].rotation)
            if r is not None:bm[bid].rotation=list(r)
        roots=state.get("root_keyframes",{})
        if roots:
            off=self._interpolate_track_dict(roots,min(map(float,roots)) if "position" in state.get("disabled_tracks",[]) else t,state.get("avatar_offset",[0,0,0]))
            if off is not None:
                pelvis_z=max(XAF_PELVIS_Z_MIN,min(XAF_PELVIS_Z_MAX,pelvis_distance_from_offset(off[2])))
                off[2]=pelvis_offset_from_distance(pelvis_z)
                state["avatar_offset"]=list(off)
        solve_locks(bones,state.get("avatar_offset",[0,0,0]),state.get("ik_locks",{}),state.get("yaw",0))
        return state

    def apply_group_time(self,t):
        self._ensure_group_started()
        if not self.playing:self._save_active_group_character()
        for state in self.group_characters:self._apply_time_to_character_state(state,t)
        active=self.group_characters[self.group_active]
        # Update the live pose without rebuilding the tree, copying tracks, or
        # triggering select_bone's extra renders on every animation frame.
        rotations={b.id:b.rotation for b in active["bones"]}
        for bone in self.bones:
            if bone.id in rotations:bone.rotation=list(rotations[bone.id])
        self.avatar_offset=list(active.get("avatar_offset",[0,0,0]))
        for var,value in zip(self.position_vars,self.avatar_offset):var.set(value)
        self.hip_distance_var.set(round(pelvis_distance_from_offset(self.avatar_offset[2]),3))
        self.position_label.config(text=f"Position  X {self.avatar_offset[0]:g}   Y {self.avatar_offset[1]:g}   Z {self.avatar_offset[2]:g}")
        if self.selected in rotations:self._sync_rotation_fields(rotations[self.selected])
        if self.playing:self._draw_playhead()
        else:self._draw_motion_bar()
        self._render()

    def apply_time(self,t):
        for sid,track in self.keyframes.items():
            if not track or int(sid) not in self.bone_map():continue
            frames=sorted((float(k),v) for k,v in track.items())
            if str(sid) in self.disabled_tracks or t<=frames[0][0]:r=frames[0][1]
            elif t>=frames[-1][0]:r=frames[-1][1]
            else:
                for (ta,a),(tb,b) in zip(frames,frames[1:]):
                    if ta<=t<=tb:
                        f=(t-ta)/(tb-ta);r=[a[i]+(b[i]-a[i])*f for i in range(3)];break
            self.bone_map()[int(sid)].rotation=list(r)
        if self.root_keyframes:
            self.avatar_offset=self._interpolate_root(min(map(float,self.root_keyframes)) if "position" in self.disabled_tracks else t)
            pelvis_z=max(XAF_PELVIS_Z_MIN,min(XAF_PELVIS_Z_MAX,pelvis_distance_from_offset(self.avatar_offset[2])))
            self.avatar_offset[2]=pelvis_offset_from_distance(pelvis_z)
            for v,x in zip(self.position_vars,self.avatar_offset):v.set(round(x,3))
            self.position_label.config(text=f"Position  X {self.avatar_offset[0]:g}   Y {self.avatar_offset[1]:g}   Z {self.avatar_offset[2]:g}")
            if hasattr(self,"hip_distance_var"):self.hip_distance_var.set(round(pelvis_z,3))
            if hasattr(self,"xaf_root_label"):self.xaf_root_label.config(text=f"XAF PelvisNode Z  {pelvis_distance_from_offset(self.avatar_offset[2]):.3f}")
        if self.selected in self.bone_map():
            self._sync_rotation_fields(self.bone_map()[self.selected].rotation)
        self._render()
    def play(self):
        if not self._rotation_entry_changed():return False
        self._duration_changed();self._ensure_group_started();self._save_active_group_character()
        self.play_started=time.monotonic()-float(self.time_var.get());self.playing=True
        self.status_var.set(f"Playing all {len(self.group_characters)} Avi timelines together")
        return True
    def stop(self):
        self.playing=False;self._save_active_group_character();self.status_var.set("Animation stopped");self._render()
    def _tick(self):
        started=time.monotonic()
        try:
            if self.playing:
                t=(started-self.play_started)%max(.1,self.duration)
                self.time_var.set(t);self.current_time=t;self.time_label.config(text=f"{t:.3f}s");self.goto_time_var.set(f"{t:.3f}")
                self.apply_group_time(t)
        except Exception as error:
            self.playing=False;self.status_var.set(f"Playback stopped: {error}")
            try:self._render()
            except Exception:pass
        finally:
            # Rendering time is part of the frame budget, not an additional wait.
            elapsed=(time.monotonic()-started)*1000
            self.after(max(1,round(33-elapsed)) if self.playing else 30,self._tick)

    def new_project(self):
        if not self._confirm_replace_project():return
        self.playing=False;self.group_characters=[];self.group_enabled=False;self.group_active=0;self.group_yaw=0.0;self.group_glbs.clear();self.timeline_undo=[];self.timeline_redo=[];self.time_var.set(0);self.current_time=0
        self._refresh_group_controls()
        self.bones=self.glb.bone_records(Bone) if self.glb else make_bones(Bone);apply_default_arms(self.bones);self.mesh=Mesh();self.ik_locks={};self.disabled_tracks=set();self.keyframes={};self.root_keyframes={};self.bone_undo={};self.bone_redo={};self.morph_tracks={};self.duration=2;self.duration_var.set(2);self.time_scale.configure(to=2);self.avatar_offset=[0,0,0];[v.set(0) for v in self.position_vars];self.floor_height=0;self.floor_height_var.set(0);self.reference_props=[];self._refresh_prop_controls();self._position_changed();self._draw_motion_bar();self._refresh_bones();self.status_var.set("New Female04 project" if self.glb else "New project")
        self._mark_project_saved()
    def load_xmf(self):
        p=filedialog.askopenfilename(filetypes=[("IMVU mesh","*.xmf"),("All files","*.*")])
        if not p:return False
        try:
            mesh=parse_xmf(p);d=self.project_data();d["mesh"]=asdict(mesh);d=validate_project(d,MAX_CHARACTERS)
        except (OSError,TypeError,ValueError,KeyError,ET.ParseError) as error:
            messagebox.showerror(APP_NAME,f"Mesh not imported; your current work is unchanged.\n{error}");return False
        if not self._confirm_replace_project():return False
        return self._install_project_document(d,f"Loaded mesh: {Path(p).name}",glb_override=True)
    def load_xsf(self):
        p=filedialog.askopenfilename(filetypes=[("IMVU skeleton","*.xsf"),("All files","*.*")])
        if not p:return False
        try:
            bones=parse_skeleton(p);d=self.project_data()
            target=d["group_pose"]["characters"][d["group_pose"]["active"]] if d.get("group_pose") else d
            target["bones"]=[asdict(b) for b in bones];target["keyframes"]={};target["root_keyframes"]={};target["selected"]=bones[0].id
            if d.get("group_pose"):
                for key in ("bones","keyframes","root_keyframes","selected"):d[key]=clone(target[key])
            d=validate_project(d,MAX_CHARACTERS)
        except (OSError,TypeError,ValueError,KeyError,ET.ParseError) as error:
            messagebox.showerror(APP_NAME,f"Skeleton not imported; your current work is unchanged.\n{error}");return False
        if not self._confirm_replace_project():return False
        return self._install_project_document(d,f"Loaded skeleton: {Path(p).name}")
    def load_animation(self):
        p=filedialog.askopenfilename(filetypes=[("IMVU animation","*.xaf *.xpf"),("All files","*.*")])
        if not p:return False
        try:
            duration,tracks=parse_animation(p)
            if not tracks:raise ValueError("The file contains no animation tracks")
            # Parse and validate without changing the active character.
            d=self._animation_import_document(duration,tracks,is_morph=Path(p).suffix.lower()==".xpf")
        except (OSError,TypeError,ValueError,KeyError,ET.ParseError) as error:
            messagebox.showerror(APP_NAME,f"Animation not imported; your current work is unchanged.\n{error}");return False
        if not self._confirm_replace_project():return False
        return self._install_project_document(d,f"Loaded animation: {Path(p).name}")
    def load_iaf(self):
        p=filedialog.askopenfilename(filetypes=[("IAF animation (older animators)","*.iaf"),("All files","*.*")])
        if not p:return False
        try:
            duration,tracks=parse_iaf(p)
            if not tracks:raise ValueError("The file contains no animation tracks")
            d=self._animation_import_document(duration,tracks,is_iaf=True)
        except (OSError,TypeError,ValueError,KeyError,ET.ParseError) as error:
            messagebox.showerror(APP_NAME,f"IAF not imported; your current work is unchanged.\n{error}");return False
        if not self._confirm_replace_project():return False
        return self._install_project_document(d,f"Loaded IAF: {Path(p).name}")
    def _safe(self,fn,success):
        try:fn();self.status_var.set(success);self._render()
        except Exception as e:messagebox.showerror(APP_NAME,str(e))

    def project_data(self):
        self._save_active_group_character()
        data={"format":"Pose Animator Project","version":4,"duration":self.duration,
              "current_time":float(self.time_var.get()),"selected":self.selected,
              **self._project_settings(),"avatar_position":list(self.avatar_offset),
              "bones":[asdict(b) for b in self.bones],"mesh":asdict(self.mesh),
              "ik_locks":clone(self.ik_locks),"disabled_tracks":sorted(self.disabled_tracks),"keyframes":clone(self.keyframes),"root_keyframes":clone(self.root_keyframes),"morph_tracks":clone(self.morph_tracks)}
        if self.group_enabled and self.group_characters:
            data["group_pose"]={"active":self.group_active,"characters":[{**{k:clone(v) for k,v in c.items() if k not in ("bones","bone_undo","bone_redo","timeline_undo","timeline_redo")},"bones":[asdict(b) for b in c["bones"]]} for c in self.group_characters]}
        return data
    def save_project(self):
        if not self._prepare_animation_export():return False
        try:
            data=self.project_data();validate_project(data,MAX_CHARACTERS)
            payload=json.dumps(data,indent=2,allow_nan=False)
        except (TypeError,ValueError,KeyError) as error:
            messagebox.showerror(APP_NAME,f"Project could not be saved: {error}");return False
        p=filedialog.asksaveasfilename(defaultextension=".poseanim.json",filetypes=[("Animator project","*.poseanim.json"),("JSON","*.json")])
        if not p:return False
        temporary=None
        try:
            destination=Path(p)
            with tempfile.NamedTemporaryFile(dir=destination.parent,prefix=".pose-save-",suffix=".tmp",delete=False) as f:temporary=Path(f.name)
            temporary.write_text(payload,encoding="utf-8")
            os.replace(temporary,destination)
        except (OSError,ValueError) as error:
            messagebox.showerror(APP_NAME,f"Project could not be saved: {error}");return False
        finally:
            if temporary is not None:temporary.unlink(missing_ok=True)
        self._mark_project_saved();self.status_var.set(f"Project saved: {Path(p).name}");return True
    def open_project(self):
        p=filedialog.askopenfilename(filetypes=[("Animator project","*.poseanim.json *.imvuanim.json *.json"),("All files","*.*")])
        if not p:return False
        try:
            d=validate_project(json.loads(Path(p).read_text(encoding="utf-8-sig")),MAX_CHARACTERS)
        except (OSError,TypeError,ValueError,KeyError) as error:
            messagebox.showerror(APP_NAME,f"Project not opened; your current work is unchanged.\n{error}");return False
        if not self._confirm_replace_project():return False
        return self._install_project_document(d,f"Project opened: {Path(p).name}",mark_saved=True)
    def _couple_handle_point(self, state, mode):
        """Return the couple-pose handle TRANSLATION for one avatar.

        The anchor (Head / Heart / Pelvis / Floor) is written directly into the
        Handle01/Handle02 TRANSLATION.  Editor display axes are converted back
        to rig coordinates.
        """
        bones=state.get("bones",self.bones)
        offset=state.get("avatar_offset",self.avatar_offset)
        pos=self._group_positions_for_state(state) if state is not None else self.world_positions()
        # Original Female04 IDs: PelvisNode=1, Spine04=17, Head=22.
        bid={"Pelvis":1,"Heart":17,"Head":22}.get(mode)
        if mode=="Floor":
            ep=[float(offset[0]),float(offset[1]),float(self.floor_height)]
        else:
            ep=list(pos.get(bid,pos.get(1,[float(offset[0]),float(offset[1]),float(offset[2])])))
        # Inverse of rig_to_editor_world(): [x,z,y-650] -> [x,y+650,z]
        return [ep[0],ep[2]+650.0,ep[1]]

    def _ask_handle_anchor(self):
        """Small modal asking which anchor point the handles should use."""
        result={"value":None}
        w=tk.Toplevel(self);w.title("Export XSF");w.transient(self);w.grab_set();w.resizable(False,False)
        ttk.Label(w,text="Where would you like the handles?",style="Panel.TLabel").pack(padx=18,pady=(16,10))
        row=ttk.Frame(w,style="Panel.TFrame");row.pack(padx=14,pady=(0,14))
        def choose(v):result["value"]=v;w.destroy()
        for name in HANDLE_ANCHORS:ttk.Button(row,text=name,command=lambda v=name:choose(v)).pack(side="left",padx=3)
        ttk.Button(row,text="Cancel",command=w.destroy).pack(side="left",padx=3)
        w.protocol("WM_DELETE_WINDOW",w.destroy);w.wait_window();return result["value"]

    def export_xsf(self):
        """Save a couple-pose skeleton (XSF) with one handle per avatar."""
        mode=self._ask_handle_anchor()
        if not mode:return
        p=filedialog.asksaveasfilename(defaultextension=".xsf",initialfile="skeleton.xsf",filetypes=[("IMVU skeleton","*.xsf")])
        if not p:return
        if self.group_enabled and self.group_characters:
            self._save_active_group_character()
            s1=self.group_characters[0]
            s2=self.group_characters[1] if len(self.group_characters)>1 else self.group_characters[0]
        else:
            s1=self._snapshot_current_character();s2=s1
        h1=self._couple_handle_point(s1,mode);h2=self._couple_handle_point(s2,mode)
        save_couple_xsf(p,[h1,h2])
        self.status_var.set(f"Exported couple XSF ({mode} handles): {Path(p).name}")

    def export_xmf(self):
        """Save a flat floor quad (XMF) for couple poses."""
        p=filedialog.asksaveasfilename(defaultextension=".xmf",initialfile="floorMesh.xmf",filetypes=[("IMVU mesh","*.xmf")])
        if not p:return
        save_floor_xmf(p)
        self.status_var.set(f"Exported floor XMF: {Path(p).name}")

    def _prepare_animation_export(self):
        self.playing=False
        if not self._rotation_entry_changed():return False
        try:
            height=float(self.hip_distance_var.get())
            if not math.isfinite(height):raise ValueError()
        except (ValueError,tk.TclError,OverflowError):
            self.status_var.set("Invalid pelvis height: export cancelled");return False
        self._hip_distance_changed()
        self._duration_changed()
        return True

    def _write_xaf(self, p):
        """Write the currently loaded Avi to *p* without opening a dialog."""
        if not self._prepare_animation_export():return False
        bm=self.bone_map()
        tracks={str(b.id):dict(self.keyframes.get(str(b.id),{})) or {"0.0":list(b.rotation)} for b in self.bones if 1<=b.id<=85}
        export_roots=None
        if self.ik_locks:tracks,export_roots=self._baked_ik_tracks()
        else:
            for sid in self.disabled_tracks:
                if sid in tracks:tracks[sid]={"0.0":list(tracks[sid][min(tracks[sid],key=float)])}
        if "1" in tracks and export_roots is None:
            root_times=sorted({float(t) for t in tracks["1"]}|{float(t) for t in self.root_keyframes})
            tracks["1"]={str(t):self._interpolate_bone(1,t) for t in root_times}
        output_tracks=[]
        for sid,track in tracks.items():
            source_bid=int(sid);target_bid=source_bid if self.glb else source_bid
            output_tracks.append((target_bid,source_bid,track))
        root=ET.Element("ANIMATION",NUMTRACKS=str(len(output_tracks)),DURATION=f"{self.duration:g}"); anim=root
        for target_bid,source_bid,track in sorted(output_tracks,key=lambda x:x[0]):
            tr=ET.SubElement(anim,"TRACK",BONEID=str(target_bid),NUMKEYFRAMES=str(len(track)))
            for ts,rot in sorted(track.items(),key=lambda x:float(x[0])):
                k=ET.SubElement(tr,"KEYFRAME",TIME=f"{float(ts):g}")
                if self.glb or len(self.bones)>=86:trans,q=list(PELVIS_TRANSLATION if target_bid==1 else [0,0,0]),export_rotation(target_bid,rot)
                else:trans,q=bm.get(source_bid,Bone(0,"x")).translation,quat_from_euler(*rot)
                if target_bid==1:
                    root_offset=export_roots[ts] if export_roots is not None else (self._interpolate_root(float(ts)) if self.root_keyframes else self.avatar_offset)
                    trans=xaf_pelvis_translation(root_offset)
                    append_xaf_transform(k,q,trans)
                else:
                    append_xaf_transform(k,q)
        ET.indent(root); body=ET.tostring(root,encoding="unicode");Path(p).write_text(f'<HEADER MAGIC="XAF" VERSION="919" />\n{body}\n',encoding="utf-8")

    def add_avatar_model(self):
        """Copy the person's avatar model next to the program so it loads on the next start."""
        chosen=filedialog.askopenfilename(title="Choose your Female04 avatar model",filetypes=[("Avatar model","*.glb")])
        if not chosen:return
        base=Path(sys.executable).parent if getattr(sys,"frozen",False) else Path(__file__).resolve().parent
        target=base/"Female04 (poses).glb"
        GLBModel(Path(chosen))
        if Path(chosen).resolve()!=target.resolve():target.write_bytes(Path(chosen).read_bytes())
        messagebox.showinfo("Avatar model added","Close the program and open it again to see the avatar.")

    def report_callback_exception(self,kind,error,trace):
        """Show failures, such as a file that cannot be saved, instead of hiding them."""
        traceback.print_exception(kind,error,trace)
        messagebox.showerror("Something went wrong",f"{kind.__name__}: {error}")

    def export_xaf(self):
        p=filedialog.asksaveasfilename(defaultextension=".xaf",initialfile="SkeletalAnimation.xaf",filetypes=[("IMVU skeletal animation","*.xaf")])
        if not p:return
        if self._write_xaf(p) is False:return
        self.status_var.set(f"Exported XAF: {Path(p).name}")

    def _write_iaf(self, p):
        """Write the currently loaded Avi to *p* without opening a dialog."""
        if not self._prepare_animation_export():return False
        if any(b not in self.bone_map() for b in range(1,86)):
            messagebox.showerror("Export IAF","IAF export needs the full avatar skeleton. Start a new project or load the full IMVU skeleton.");return False
        root=ET.Element("imvu");settings=ET.SubElement(root,"settings")
        for name,value in (("bodyMesh","false"),("hideBody","false"),("gizmo","false"),("centerBone","false"),("zoom","false"),("freeJoints","false"),("idle","0"),("play","0"),("duration",f"{self.duration:g}")):
            ET.SubElement(settings,name).text=value
        skeletal=ET.SubElement(root,"skeletalAnimation");bm=self.bone_map()
        baked,baked_roots=self._baked_ik_tracks() if self.ik_locks else (None,None)
        frame_times={}
        for t in (map(float,baked_roots) if baked_roots is not None else (self._keyframe_times() or [0.0])):frame_times[int(math.floor(float(t)*30+.5))]=t
        for frame_number,t in sorted(frame_times.items()):
            frame=str(frame_number)
            root_offset=baked_roots[str(t)] if baked_roots is not None else (self._interpolate_root(float(t)) if self.root_keyframes else self.avatar_offset)
            for target_bid in range(1,86):
                source_bid=target_bid if self.glb else target_bid
                rot=baked[str(source_bid)][str(t)] if baked is not None else self._interpolate_bone(source_bid,float(t))
                if self.glb or len(self.bones)>=86:base_trans,q=list(PELVIS_TRANSLATION if target_bid==1 else [0,0,0]),export_rotation(target_bid,rot)
                else:base_trans,q=bm[target_bid].translation,quat_from_euler(*rot)
                local_trans=list(base_trans if target_bid==1 else bm[target_bid].translation)
                local_trans=iaf_translation_for_bone(target_bid,local_trans,root_offset)
                values=iaf_matrix_from_xaf(q,local_trans)
                sk=ET.SubElement(skeletal,"skel",frame=frame,bone=str(target_bid))
                for i,value in enumerate(values):ET.SubElement(sk,f"n{i//4+1}{i%4+1}").text=f"{value:.15g}"
        ET.SubElement(root,"morphAnimation")
        ET.indent(root);Path(p).write_text(ET.tostring(root,encoding="unicode"),encoding="utf-8")

    def export_iaf(self):
        p=filedialog.asksaveasfilename(defaultextension=".iaf",initialfile="Animation.iaf",filetypes=[("IAF animation (older animators)","*.iaf")])
        if not p:return
        if self._write_iaf(p) is False:return
        self.status_var.set(f"Exported 30-fps IAF: {Path(p).name} (keys sharing a frame use the latest pose)")

    @staticmethod
    def _avi_export_path(chosen_path, avi_number, extension):
        """Append _Avi1 ... _Avi10 to the selected save name."""
        p=Path(chosen_path)
        ext=extension if extension.startswith(".") else "."+extension
        # asksaveasfilename normally supplies the right extension.  Strip only
        # that final extension so the AVI tag is always at the end of the name.
        stem=p.stem if p.suffix.lower()==ext.lower() else p.name
        return p.with_name(f"{stem}_Avi{avi_number}{ext}")

    def _export_all_avis(self, chosen_path, extension, writer, label):
        """Export every existing group Avi while preserving the active Avi."""
        if not self._prepare_animation_export():return False
        self._ensure_group_started();self._save_active_group_character()
        original_active=self.group_active
        count=min(len(self.group_characters),MAX_CHARACTERS)
        written=[]
        try:
            for i in range(count):
                self.group_active=i
                self._load_character_snapshot(self.group_characters[i])
                out=self._avi_export_path(chosen_path,i+1,extension)
                if writer(out) is False:return False
                written.append(out)
        finally:
            self.group_active=original_active
            self._load_character_snapshot(self.group_characters[original_active])
            self._refresh_group_controls();self._draw_motion_bar();self._render()
        self.status_var.set(f"Exported {count} Avi {label} files: {written[0].parent if written else Path(chosen_path).parent}")
        return written

    def export_all_xaf(self):
        p=filedialog.asksaveasfilename(defaultextension=".xaf",initialfile="SkeletalAnimation.xaf",filetypes=[("IMVU skeletal animation","*.xaf")],title="Export ALL AVIs as XAF")
        if not p:return
        self._export_all_avis(p,".xaf",self._write_xaf,"XAF")

    def export_all_iaf(self):
        p=filedialog.asksaveasfilename(defaultextension=".iaf",initialfile="Animation.iaf",filetypes=[("IAF animation (older animators)","*.iaf")],title="Export ALL AVIs as IAF")
        if not p:return
        self._export_all_avis(p,".iaf",self._write_iaf,"IAF")

    def _write_xpf(self, p):
        """Write the currently loaded Avi's morph animation to *p*."""
        self._duration_changed()
        root=ET.Element("ANIMATION",NUMTRACKS=str(len(self.morph_tracks)),DURATION=f"{self.duration:g}");anim=root
        for name,frames in self.morph_tracks.items():
            tr=ET.SubElement(anim,"TRACK",MORPHNAME=name,NUMKEYFRAMES=str(len(frames)))
            for f in frames:
                k=ET.SubElement(tr,"KEYFRAME",TIME=f"{float(f.get('time',0)):g}")
                ET.SubElement(k,"WEIGHT").text=f"{float(f.get('weight',0)):g}"
        ET.indent(root);body=ET.tostring(root,encoding="unicode")
        Path(p).write_text(f'<HEADER MAGIC="XPF" VERSION="919" />\n{body}\n',encoding="utf-8")

    def export_xpf(self):
        p=filedialog.asksaveasfilename(defaultextension=".xpf",initialfile="MorphAnimation.xpf",filetypes=[("IMVU morph animation","*.xpf")])
        if not p:return
        self._write_xpf(p)
        self.status_var.set(f"Exported XPF: {Path(p).name}")

    def export_all_xpf(self):
        p=filedialog.asksaveasfilename(defaultextension=".xpf",initialfile="MorphAnimation.xpf",filetypes=[("IMVU morph animation","*.xpf")],title="Export ALL AVIs as XPF")
        if not p:return
        self._export_all_avis(p,".xpf",self._write_xpf,"XPF")


if __name__ == "__main__":
    AnimatorApp().mainloop()
