"""Retarget landmark directions using the same bind transforms as IAF export."""
import math
from pose_animator import (rig_pose_positions, rig_pose_matrices, quat_from_euler,
    quat_mul, quat_inverse, normalize_quat, euler_from_quat, quat_from_rotation_rows)

def sub(a,b):return [x-y for x,y in zip(a,b)]
def unit(v):
    n=math.sqrt(sum(x*x for x in v))
    return [x/n for x in v] if n>1e-8 else None

def cross(a,b):return [a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]]
def mid(a,b):return [(x+y)/2 for x,y in zip(a,b)]
def pv(v):return [v[0],v[2],v[1]]
def frame(side,up):
    x=unit(side)
    if x is None:return None
    z=unit(cross(x,up))
    if z is None:return None
    y=cross(z,x)
    return quat_from_rotation_rows([[x[i],y[i],z[i]] for i in range(3)])

def align(bones,rot,bid,child,target):
    world=rig_pose_matrices(bones,rot,[0,0,0]);pos=rig_pose_positions(bones,rot,[0,0,0])
    parent=next(b.parent for b in bones if b.id==bid);m=world[parent]
    def local(v):
        v=pv(v)
        return [sum(m[i*4+j]*v[j] for j in range(3)) for i in range(3)]
    a,b=unit(local(sub(pos[child],pos[bid]))),unit(local(target))
    if a is None or b is None:return
    dot=sum(x*y for x,y in zip(a,b))
    if dot<-.999999:
        axis=unit(cross(a,[1,0,0])) or unit(cross(a,[0,1,0]));q=axis+[0]
    else:q=normalize_quat(cross(a,b)+[1+dot])
    rot[bid]=euler_from_quat(quat_mul(q,quat_from_euler(*rot[bid])))

def fit_pose(bones,points,world=None,aspect=1,include_head_feet=True):
    # Image x/y preserve the photographed silhouette; metric depth supplies
    # foreshortening instead of clamping every limb to a nearly flat plane.
    p=[[v.x*aspect,-getattr(v,'z',0)*aspect,-v.y] for v in points]
    if world is not None and len(world)==len(points):
        scale2=math.dist(p[11][::2],p[12][::2])+math.dist(p[23][::2],p[24][::2])
        scale3=math.hypot(world[11].x-world[12].x,world[11].y-world[12].y)+math.hypot(world[23].x-world[24].x,world[23].y-world[24].y)
        if scale3>1e-5:
            for i,v in enumerate(world):p[i][1]=-v.z*scale2/scale3
    if not all(math.isfinite(x) for v in p for x in v):raise ValueError('Invalid detected landmarks')
    return retarget_points(bones,p,include_head_feet)

def retarget_points(bones,p,include_head_feet=True,weak=()):
    rot={b.id:[0.,0.,0.] for b in bones}
    pos=rig_pose_positions(bones,rot,[0,0,0])
    source=frame(pv(sub(pos[3],pos[9])),pv(sub(mid(pos[26],pos[57]),mid(pos[3],pos[9]))))
    target=frame(pv(sub(p[23],p[24])),pv(sub(mid(p[11],p[12]),mid(p[23],p[24]))))
    if source and target:rot[1]=euler_from_quat(quat_mul(target,quat_inverse(source)))
    # Fit parent before child: later bends cannot spoil earlier limb directions.
    for bid,child,a,b in ((26,27,11,13),(27,28,13,15),(57,58,12,14),(58,59,14,16),
                          (3,4,23,25),(4,5,25,27),(9,10,24,26),(10,11,26,28)):
        align(bones,rot,bid,child,sub(p[b],p[a]))
    if include_head_feet:
        for bid,child,a,b in ((5,6,27,31),(11,12,28,32)):
            if a not in weak and b not in weak:align(bones,rot,bid,child,sub(p[b],p[a]))
        if not set((7,8,11,12)).intersection(weak):
            align(bones,rot,22,23,sub(mid(p[7],p[8]),mid(p[11],p[12])))
    return rot
