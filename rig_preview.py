"""Skeleton-preview helpers: joint limits, a simple head shape and 2D/3D transforms."""
import math

from avatar_rig import BONE_SPECS

# Joint drag rules, keyed by bone name.  Letters are the axes a joint may rotate on:
#   "XYZ"  all axes, dragged with a free trackball
#   "XYZ+" all axes, but dragged one axis at a time (spine, neck, head, clavicles)
#   "X" / "Y" / "Z" / "YZ"  hinge or twist joints;  ""  not directly editable
def joint_type_for(name):
    n=name.lower()
    if n in ("female03masterroot","pelvisnode"):return "XYZ"
    if n=="head" or n.startswith(("spine0","neck0")) and n!="spine01":return "XYZ+"
    if n=="spine01":return "XYZ"
    if n.startswith("xtip") or n.endswith("hip") or "metacarpal" in n or n=="zhead":return ""
    if "clavicle" in n:return "XYZ+"
    if "shoulder" in n or "thigh" in n:return "XYZ"
    if "calf" in n or "toes" in n:return "Z"
    if "foot" in n or n.endswith("hand"):return "YZ"
    if "bicep" in n or "wrist" in n:return "X"
    if "elbow" in n:return "Y"
    if "finger" in n or "thumb" in n:return "YZ" if n.rstrip("d").endswith("01") else "Z"
    return ""

JOINT_TYPES = tuple(joint_type_for(name) for _id, name, _parent, _t in BONE_SPECS)

def point_segment_distance(px, py, start, end):
    """Return the 2D distance from a point to a rendered bone/axis."""
    x1,y1=start;x2,y2=end;dx=x2-x1;dy=y2-y1
    length2=dx*dx+dy*dy
    if not length2:return math.hypot(px-x1,py-y1)
    t=max(0.0,min(1.0,((px-x1)*dx+(py-y1)*dy)/length2))
    return math.hypot(px-(x1+t*dx),py-(y1+t*dy))

def make_head(center=(0.0,1046.0,17.0),radii=(82.0,98.0,89.0),segments=14,rings=9):
    """Low-poly ellipsoid used as a stand-in head in the skeleton preview.

    Returns (vertices, triangles).  Y is up; the long axis runs pole to pole.
    """
    cx,cy,cz=center;rx,ry,rz=radii
    vertices=[[cx,cy+ry,cz]]
    for r in range(1,rings):
        phi=math.pi*r/rings;ring_y=math.cos(phi);ring_r=math.sin(phi)
        for s in range(segments):
            theta=2*math.pi*s/segments
            vertices.append([cx+rx*ring_r*math.cos(theta),cy+ry*ring_y,cz+rz*ring_r*math.sin(theta)])
    vertices.append([cx,cy-ry,cz])
    last=len(vertices)-1;faces=[]
    for s in range(segments):
        faces.append([0,1+s,1+(s+1)%segments])
    for r in range(rings-2):
        a=1+r*segments;b=a+segments
        for s in range(segments):
            s2=(s+1)%segments
            faces.append([a+s,b+s,b+s2]);faces.append([a+s,b+s2,a+s2])
    base=1+(rings-2)*segments
    for s in range(segments):
        faces.append([base+(s+1)%segments,base+s,last])
    return vertices,faces

HEAD_VERTICES,HEAD_FACES=make_head()
HEAD_EDGES = tuple(sorted({tuple(sorted((face[i], face[(i + 1) % 3])))
                           for face in HEAD_FACES for i in range(3)}))

def identity():
    return [1.0,0,0,0, 0,1.0,0,0, 0,0,1.0,0, 0,0,0,1.0]

def row12_to_col16(values):
    v=list(values)
    return [v[0],v[4],v[8],0, v[1],v[5],v[9],0,
            v[2],v[6],v[10],0, v[3],v[7],v[11],1]

def multiply(a,b):
    return [sum(a[k*4+r]*b[c*4+k] for k in range(4))
            for c in range(4) for r in range(4)]

def transform(matrix,point):
    x,y,z=point
    return [matrix[0]*x+matrix[4]*y+matrix[8]*z+matrix[12],
            matrix[1]*x+matrix[5]*y+matrix[9]*z+matrix[13],
            matrix[2]*x+matrix[6]*y+matrix[10]*z+matrix[14]]

def rigid_inverse(matrix):
    m=matrix
    out=[m[0],m[4],m[8],0, m[1],m[5],m[9],0,
         m[2],m[6],m[10],0, 0,0,0,1]
    t=[m[12],m[13],m[14]]
    out[12]=-(out[0]*t[0]+out[4]*t[1]+out[8]*t[2])
    out[13]=-(out[1]*t[0]+out[5]*t[1]+out[9]*t[2])
    out[14]=-(out[2]*t[0]+out[6]*t[1]+out[10]*t[2])
    return out

def rig_to_editor_world(point):
    """editor X/Y-up/Z-depth to modern X/Y-depth/Z-up."""
    return [point[0],point[2],point[1]-650.0]

def bone_length(translation):
    return math.sqrt(sum(float(v)*float(v) for v in translation))
