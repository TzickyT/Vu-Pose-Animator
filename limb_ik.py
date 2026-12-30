"""Two-segment position locks for the built-in IMVU skeleton."""
import math

CHAINS={'Left foot':(3,4,5),'Right foot':(9,10,11),
        'Left hand':(26,27,29),'Right hand':(57,58,60)}

def sub(a,b):return [x-y for x,y in zip(a,b)]
def dot(a,b):return sum(x*y for x,y in zip(a,b))
def cross(a,b):return [a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]]
def norm(a):return math.sqrt(dot(a,a))
def unit(a):
    n=norm(a)
    return [x/n for x in a] if n>1e-9 else [1,0,0]
def matrix_q(m,mat):return m.quat_from_rotation_rows([[mat[c*4+r] for c in range(3)] for r in range(3)])
def between(a,b):
    a=unit(a);b=unit(b);d=max(-1,min(1,dot(a,b)))
    if d<-.999999:
        axis=unit(cross(a,[1,0,0] if abs(a[0])<.8 else [0,1,0]));return axis+[0]
    q=cross(a,b)+[1+d];n=math.sqrt(dot(q,q));return [v/n for v in q]

def capture(bones,offset,name,yaw):
    import pose_animator as m
    end=CHAINS[name][2];world=m.rig_pose_matrices(bones,root_offset=offset)
    point=m.rig_to_editor_world([world[end][12],world[end][13],world[end][14]])
    point=m.AnimatorApp._rotate_group_point(point,[offset[0],offset[1],0],yaw)
    return {'target':point,'orientation':m.quat_mul(m.quat_from_euler(0,-yaw,0),matrix_q(m,world[end]))}

def solve(bones,offset,locks,yaw=0):
    if not locks:return []
    import pose_animator as m
    bm={b.id:b for b in bones};unreachable=[]
    def world():return m.rig_pose_matrices(bones,root_offset=offset)
    def pos(mat,bid):return mat[bid][12:15]
    def set_world_rotation(bid,q,mat):
        parent=matrix_q(m,mat.get(bm[bid].parent,m.rig_identity()))
        local=m.quat_mul(m.quat_inverse(parent),q)
        bm[bid].rotation=m.editor_rotation(bid,m.editor_to_xaf_quat(local))
    for name,lock in locks.items():
        if name not in CHAINS:continue
        root,mid,end=CHAINS[name]
        if not all(i in bm for i in (root,mid,end)):continue
        target=m.AnimatorApp._rotate_group_point(lock['target'],[offset[0],offset[1],0],-yaw)
        target=[target[0],target[2]+650,target[1]]
        mat=world();a,b,c=(pos(mat,i) for i in (root,mid,end))
        upper=norm(sub(b,a));lower=norm(sub(c,b));distance=norm(sub(target,a))
        if min(upper,lower)<1e-6:continue
        reach=max(abs(upper-lower)+1e-5,min(upper+lower-1e-5,distance))
        if abs(reach-distance)>.01:unreachable.append(name)
        direction=unit(sub(target,a));pole=sub(b,a);pole=[pole[i]-dot(sub(b,a),direction)*direction[i] for i in range(3)]
        if norm(pole)<1e-6:pole=cross(direction,[1,0,0] if abs(direction[0])<.8 else [0,1,0])
        pole=unit(pole);along=(upper*upper-lower*lower+reach*reach)/(2*reach)
        height=math.sqrt(max(0,upper*upper-along*along))
        bend=[a[i]+along*direction[i]+height*pole[i] for i in range(3)]
        endgoal=[a[i]+reach*direction[i] for i in range(3)]
        q=m.quat_mul(between(sub(b,a),sub(bend,a)),matrix_q(m,mat[root]));set_world_rotation(root,q,mat)
        mat=world();b,c=pos(mat,mid),pos(mat,end)
        q=m.quat_mul(between(sub(c,b),sub(endgoal,b)),matrix_q(m,mat[mid]));set_world_rotation(mid,q,mat)
        if 'orientation' in lock:
            mat=world();orientation=m.quat_mul(m.quat_from_euler(0,yaw,0),lock['orientation']);set_world_rotation(end,orientation,mat)
    return unreachable
