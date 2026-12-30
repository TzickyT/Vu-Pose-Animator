"""Validate project documents completely before they reach the live editor."""
from copy import deepcopy
import math


def number(value, label):
    if isinstance(value, bool):
        raise ValueError(f"{label} must be a number")
    result = float(value)
    if not math.isfinite(result):
        raise ValueError(f"{label} must be finite")
    return result


def vector(value, size, label):
    if not isinstance(value, (list, tuple)) or len(value) != size:
        raise ValueError(f"{label} must contain {size} numbers")
    return [number(x, label) for x in value]


def integer(value, label):
    n = number(value, label)
    if n != int(n):
        raise ValueError(f"{label} must be an integer")
    return int(n)


def mapping(value, label):
    if not isinstance(value, dict):
        raise ValueError(f"{label} must be an object")
    return value


def bones(value):
    if not isinstance(value, list) or not value:
        raise ValueError("The project must contain bones")
    result = []
    for raw in value:
        b = mapping(raw, "Bone")
        result.append({"id": integer(b["id"], "Bone ID"),
                       "name": str(b["name"]),
                       "parent": integer(b.get("parent", -1), "Parent ID"),
                       "translation": vector(b.get("translation", [0, 0, 0]), 3, "Bone position"),
                       "rotation": vector(b.get("rotation", [0, 0, 0]), 3, "Bone rotation")})
    parents = {b["id"]: b["parent"] for b in result}
    if len(parents) != len(result) or any(bid < 0 for bid in parents):
        raise ValueError("Bone IDs must be unique and nonnegative")
    # Female04's GLB represents its master root as self-parented bone 0.
    if parents.get(0) == 0:
        parents[0] = -1
    for bid, parent in parents.items():
        if parent != -1 and parent not in parents:
            raise ValueError("A bone references a missing parent")
        seen = set()
        while bid != -1:
            if bid in seen:
                raise ValueError("The bone hierarchy contains a cycle")
            seen.add(bid)
            bid = parents[bid]
    return result


def track(value, duration, label):
    result = {}
    for key, pose in mapping(value, label).items():
        t = number(key, "Key time")
        if t < 0 or t > duration + 1e-7:
            raise ValueError("Key time lies outside the project duration")
        result[str(key)] = vector(pose, 3, label)
    return result


def character(raw, duration):
    raw = mapping(raw, "Character")
    result = {"bones": bones(raw["bones"])}
    ids = {b["id"] for b in result["bones"]}
    disabled=raw.get("disabled_tracks",[])
    if not isinstance(disabled,list) or any(not isinstance(k,str) or k not in {str(i) for i in ids}|{"position"} for k in disabled):raise ValueError("Invalid disabled tracks")
    result["ik_locks"]={}
    for name,lock in mapping(raw.get("ik_locks",{}),"Limb locks").items():
        if name not in ("Left foot","Right foot","Left hand","Right hand"):raise ValueError("Unknown limb lock")
        lock=mapping(lock,"Limb lock")
        result["ik_locks"][name]={"target":vector(lock.get("target"),3,"Lock target"),"orientation":vector(lock.get("orientation"),4,"Lock orientation")}
    result["disabled_tracks"]=sorted(set(disabled))
    result["keyframes"] = {}
    for bid, keys in mapping(raw.get("keyframes", {}), "Bone tracks").items():
        bid = integer(bid, "Track bone ID")
        if bid not in ids:
            raise ValueError("An animation track references a missing bone")
        result["keyframes"][str(bid)] = track(keys, duration, "Bone key")
    result["root_keyframes"] = track(raw.get("root_keyframes", {}), duration, "Position key")
    result["morph_tracks"] = {}
    for name, frames in mapping(raw.get("morph_tracks", {}), "Morph tracks").items():
        if not isinstance(frames, list):
            raise ValueError("Morph keys must be a list")
        result["morph_tracks"][str(name)] = []
        for frame in frames:
            f = mapping(frame, "Morph key")
            t = number(f.get("time", 0), "Morph time")
            if t < 0 or t > duration + 1e-7:
                raise ValueError("Morph key lies outside the project duration")
            result["morph_tracks"][str(name)].append({"time": t, "weight": number(f.get("weight", 0), "Morph weight")})
    result["avatar_offset"] = vector(raw.get("avatar_offset", [0, 0, 0]), 3, "Avatar position")
    result["yaw"] = number(raw.get("yaw", 0), "Facing")
    selected = integer(raw.get("selected", 1), "Selected bone")
    result["selected"] = selected if selected in ids else result["bones"][0]["id"]
    return result


def validate_project(raw, max_characters=10):
    raw = mapping(raw, "Project")
    d = deepcopy(raw)
    d["duration"] = number(d.get("duration", 2), "Duration")
    if d["duration"] <= 0:
        raise ValueError("Duration must be positive")
    d["current_time"] = number(d.get("current_time", 0), "Current time")
    if not 0 <= d["current_time"] <= d["duration"]:
        raise ValueError("Current time lies outside the project duration")
    top = character({**d, "avatar_offset": d.get("avatar_position", [0, 0, 0])}, d["duration"])
    for key in ("bones", "keyframes", "root_keyframes", "morph_tracks", "selected", "disabled_tracks", "ik_locks"):
        d[key] = top[key]
    d["avatar_position"] = top["avatar_offset"]
    gp = d.get("group_pose")
    if gp is not None:
        gp = mapping(gp, "Group")
        chars = gp.get("characters")
        if not isinstance(chars, list) or not 1 <= len(chars) <= max_characters:
            raise ValueError("Invalid number of group characters")
        active = integer(gp.get("active", 0), "Active character")
        if not 0 <= active < len(chars):
            raise ValueError("Active character does not exist")
        d["group_pose"] = {"active": active, "characters": [character(c, d["duration"]) for c in chars]}
    mesh = mapping(d.get("mesh", {}), "Mesh")
    vertices = [vector(v, 3, "Mesh vertex") for v in mesh.get("vertices", [])]
    faces = []
    for face in mesh.get("faces", []):
        if not isinstance(face, list) or len(face) < 3:
            raise ValueError("Invalid mesh face")
        f = [integer(i, "Vertex index") for i in face]
        if any(i < 0 or i >= len(vertices) for i in f):
            raise ValueError("Mesh face references a missing vertex")
        faces.append(f)
    d["mesh"] = {"vertices": vertices, "faces": faces}
    camera = mapping(d.get("camera", {}), "Camera")
    d["camera"] = {"yaw": number(camera.get("yaw", -32), "Camera yaw"),
                   "pitch": number(camera.get("pitch", 10), "Camera pitch"),
                   "pan": vector(camera.get("pan", [0, 0]), 2, "Camera pan"),
                   "body_while_rotating": False}
    d["zoom"] = number(d.get("zoom", 1), "Zoom")
    if d["zoom"] <= 0:
        raise ValueError("Zoom must be positive")
    d["view"] = d.get("view", "perspective")
    if d["view"] not in ("perspective", "front", "back", "left", "right", "top", "bottom"):
        raise ValueError("Unknown camera view")
    display = mapping(d.get("display", {}), "Display")
    defaults = {"floor": True, "floor_solid": False, "torso_guide": False,
                "rig_rig": False, "free_joints": False}
    color=display.get("body_color","Ocean teal")
    if color not in ("Ocean teal","Sky blue","Lavender","Rose","Warm clay","Soft gold","Slate","Pearl"):
        raise ValueError("Unknown body color")
    d["display"] = {"body_color":color}
    for key, default in defaults.items():
        v = display.get(key, default)
        if not isinstance(v, bool):
            raise ValueError(f"{key} must be true or false")
        d["display"][key] = v
    d["display"]["floor_height"] = number(display.get("floor_height", 0), "Floor height")
    d["display"]["floor_size"] = number(display.get("floor_size", 1), "Floor size")
    if d["display"]["floor_size"] <= 0:
        raise ValueError("Floor size must be positive")
    return d
