"""Small dependency-free GLB 2.0 skinned-mesh reader for Female04."""
import json, math, struct
from pathlib import Path
from imvu_bind import BIND_ROTATIONS, PELVIS_TRANSLATION

IMVU_BONES = """Female03MasterRoot PelvisNode lfHip lfThigh lfCalf lfFoot lfToes xTipBone86 rtHip rtThigh rtCalf rtFoot rtToes xTipBone38 Spine01 Spine02 Spine03 Spine04 Neck01 Neck02 Neck03 Neck04 Head xTipBone33 lfClavicle lfShoulder lfBicep lfElbow lfWrist lfHand lfmetaCarpal03 lfFingerMiddle01 lfFingerMiddle02 lfFingerMiddle03 xTipBone87 lfmetaCarpal01 lfThumb01d lfThumb02 lfThumb03 xTipBone88 lfmetaCarpal05 lfFingerPinky01 lfFingerPinky02 lfFingerPinky03 xTiprtFingerne83 lfmetaCarpal02 lfFingerIndex01 lfFingerIndex02 lfFingerIndex03 xTipBone89 lfmetaCarpal04 lfFingerRing01 lfFingerRing02 lfFingerRing03 xTipBone90 rtClavicle rtShoulder rtBicep rtElbow rtWrist rtHand rtmetaCarpal03 rtFingerMiddle01 rtFingerMiddle02 rtFingerMiddle03 xTipBone74 rtmetaCarpal01 rtThumb01 rtThumb02 rtThumb03 xTipBone66 rtmetaCarpal05 rtFingerPinky01 rtFingerPinky02 rtFingerPinky03 xTiprtFingerne82 rtmetaCarpal02 rtFingerIndex01 rtFingerIndex02 rtFingerIndex03 xTipBone70 rtmetaCarpal04 rtFingerRing01 rtFingerRing02 rtFingerRing03 xTipBone78 zHead""".split()
ID_BY_NAME = {n:i for i,n in enumerate(IMVU_BONES)}

# Female04's GLB biceps need this small rest-frame correction to make the
# upper-arm segments horizontal like the standard T-pose.  User
# rotations remain in the exact editor/IMVU editor axes.
BICEP_TPOSE_GLB_Y = {26:-23.84914, 57:-24.05170}

def preview_rotation(bid, rotation):
    """Convert IMVU Z-up editor axes into GLB Y-up preview axes."""
    r=list(rotation)
    if bid in (26,57):
        # The bicep Z edit is the GLB's mirrored local Y motion.
        # At zero edit the avatar is in a horizontal T-pose;
        # Z=-90 then lowers the arm exactly.
        return [r[0],BICEP_TPOSE_GLB_Y[bid]-r[2],-r[1]]
    if bid==3:  # lfThigh: IMVU +X bends forward on GLB -Y.
        return [r[2],-r[0],-r[1]]
    if bid==9:  # rtThigh is the mirrored local frame.
        return [r[2],r[0],-r[1]]
    # IMVU (X,Y,Z) -> GLB (X,Z,-Y), preserving handedness.
    return [r[0],r[2],-r[1]] if 1<=bid<=85 else r

def ident(): return [1.,0,0,0, 0,1.,0,0, 0,0,1.,0, 0,0,0,1.]
def mul(a,b):
    return [sum(a[k*4+r]*b[c*4+k] for k in range(4)) for c in range(4) for r in range(4)]
def transform(m,v):
    x,y,z=v; return [m[0]*x+m[4]*y+m[8]*z+m[12],m[1]*x+m[5]*y+m[9]*z+m[13],m[2]*x+m[6]*y+m[10]*z+m[14]]
def rigid_inverse(m):
    out=[m[0],m[4],m[8],0, m[1],m[5],m[9],0, m[2],m[6],m[10],0, 0,0,0,1]
    t=[m[12],m[13],m[14]]
    out[12]=-(out[0]*t[0]+out[4]*t[1]+out[8]*t[2])
    out[13]=-(out[1]*t[0]+out[5]*t[1]+out[9]*t[2])
    out[14]=-(out[2]*t[0]+out[6]*t[1]+out[10]*t[2])
    return out
def rig_delta_to_glb(matrix):
    """Change a editor world matrix into the GLB coordinate basis."""
    reflection=[1.,0,0,0, 0,1.,0,0, 0,0,-1.,0, 0,0,0,1.]
    return mul(reflection,mul(matrix,reflection))
def rotation_only(matrix):
    out=list(matrix);out[12]=out[13]=out[14]=0.;return out
def qmul(a,b):
    ax,ay,az,aw=a; bx,by,bz,bw=b
    return [aw*bx+ax*bw+ay*bz-az*by,aw*by-ax*bz+ay*bw+az*bx,aw*bz+ax*by-ay*bx+az*bw,aw*bw-ax*bx-ay*by-az*bz]
def qinv(q):
    x,y,z,w=q; n=x*x+y*y+z*z+w*w
    return [-x/n,-y/n,-z/n,w/n] if n else [0,0,0,1]
def qeuler(r):
    x,y,z=[math.radians(a)/2 for a in r];cx,sx=math.cos(x),math.sin(x);cy,sy=math.cos(y),math.sin(y);cz,sz=math.cos(z),math.sin(z)
    return [sx*cy*cz-cx*sy*sz,cx*sy*cz+sx*cy*sz,cx*cy*sz-sx*sy*cz,cx*cy*cz+sx*sy*sz]
def trs(t,q,s):
    x,y,z,w=q; xx,yy,zz=x*x,y*y,z*z;xy,xz,yz=x*y,x*z,y*z;wx,wy,wz=w*x,w*y,w*z
    m=[(1-2*(yy+zz))*s[0],(2*(xy+wz))*s[0],(2*(xz-wy))*s[0],0,
       (2*(xy-wz))*s[1],(1-2*(xx+zz))*s[1],(2*(yz+wx))*s[1],0,
       (2*(xz+wy))*s[2],(2*(yz-wx))*s[2],(1-2*(xx+yy))*s[2],0,
       t[0],t[1],t[2],1]
    return m

class GLBModel:
    def __init__(self,path):
        raw=Path(path).read_bytes(); magic,ver,total=struct.unpack_from('<4sII',raw,0)
        if magic!=b'glTF' or ver!=2 or total!=len(raw): raise ValueError('Invalid GLB 2.0 file')
        off=12; chunks={}
        while off<len(raw):
            n,t=struct.unpack_from('<II',raw,off);off+=8;chunks[t]=raw[off:off+n];off+=n
        self.doc=json.loads(chunks[0x4E4F534A].rstrip(b' \0'));self.bin=chunks[0x004E4942]
        self.nodes=self.doc['nodes'];self.parents={}
        for i,n in enumerate(self.nodes):
            for ch in n.get('children',[]):self.parents[ch]=i
        self.skin=self.doc['skins'][1];self.joints=self.skin['joints'];self.joint_index={n:i for i,n in enumerate(self.joints)}
        self.inverse=self.accessor(self.skin['inverseBindMatrices'])
        self.parts=[]
        for ni,n in enumerate(self.nodes):
            if n.get('skin')!=1 or 'mesh' not in n:continue
            mesh=self.doc['meshes'][n['mesh']]
            for p in mesh['primitives']:
                a=p['attributes']; positions=self.accessor(a['POSITION']); joints=self.accessor(a['JOINTS_0']);weights=self.accessor(a['WEIGHTS_0']);inds=[x[0] for x in self.accessor(p['indices'])]
                mat=self.doc.get('materials',[{}])[p.get('material',0)];color=mat.get('pbrMetallicRoughness',{}).get('baseColorFactor',[.72,.58,.50,1])[:3]
                self.parts.append((positions,joints,weights,inds,color))
        self.last_vertices=[];self.last_globals=[];self._rotation_key=None;self.update({})

    def accessor(self,index):
        a=self.doc['accessors'][index];v=self.doc['bufferViews'][a['bufferView']];comp=a['componentType'];fmt={5120:'b',5121:'B',5122:'h',5123:'H',5125:'I',5126:'f'}[comp];size=struct.calcsize('<'+fmt);count={'SCALAR':1,'VEC2':2,'VEC3':3,'VEC4':4,'MAT4':16}[a['type']]
        stride=v.get('byteStride',size*count);start=v.get('byteOffset',0)+a.get('byteOffset',0);out=[]
        for i in range(a['count']):out.append(struct.unpack_from('<'+fmt*count,self.bin,start+i*stride))
        return out

    def globals(self,rotations):
        cache={}
        def get(i):
            if i in cache:return cache[i]
            n=self.nodes[i]
            if 'matrix' in n:local=list(n['matrix'])
            else:
                q=n.get('rotation',[0,0,0,1]);name=n.get('name','');bid=ID_BY_NAME.get(name)
                if bid is not None:q=qmul(q,qeuler(preview_rotation(bid,rotations.get(bid,[0,0,0]))))
                local=trs(n.get('translation',[0,0,0]),q,n.get('scale',[1,1,1]))
            cache[i]=mul(get(self.parents[i]),local) if i in self.parents else local
            return cache[i]
        for i in range(len(self.nodes)):get(i)
        return cache

    def update(self,rotations):
        key=tuple((i,round(v[0],5),round(v[1],5),round(v[2],5)) for i,v in sorted(rotations.items()))
        if key==self._rotation_key:return
        self._rotation_key=key
        g=self.globals(rotations);self._skin(g)

    def _skin(self,g):
        mats=[mul(g[n],list(self.inverse[i])) for i,n in enumerate(self.joints)];allparts=[]
        for positions,joints,weights,inds,color in self.parts:
            verts=[]
            for pos,js,ws in zip(positions,joints,weights):
                v=[0.,0.,0.]
                for ji,w in zip(js,ws):
                    if w:
                        z=transform(mats[int(ji)],pos);v=[v[k]+z[k]*w for k in range(3)]
                verts.append(v)
            allparts.append((verts,inds,color))
        self.last_vertices=allparts;self.last_globals=g

    def rig_globals(self,current_rig,rest_rig):
        """Joint transforms shared by the skin and the bone overlay."""
        baseline=self.globals({26:[0,0,-90],57:[0,0,-90]})
        posed=dict(baseline)
        for node in self.joints:
            bid=ID_BY_NAME.get(self.nodes[node].get('name',''))
            if bid not in current_rig or bid not in rest_rig:continue
            rest_target=rig_delta_to_glb(rest_rig[bid])
            current_target=rig_delta_to_glb(current_rig[bid])
            posed[node]=mul(mul(current_target,rigid_inverse(rest_target)),baseline[node])
        return posed

    def positions_from_rig(self,current_rig,rest_rig):
        posed=self.rig_globals(current_rig,rest_rig)
        return {ID_BY_NAME[self.nodes[n]['name']]:list(posed[n][12:15])
                for n in self.joints if self.nodes[n].get('name') in ID_BY_NAME}

    def update_from_rig(self,current_rig,rest_rig):
        key=('rig',tuple((bid,tuple(round(v,5) for v in current_rig[bid]))
                         for bid in sorted(current_rig)),
             tuple((bid,tuple(round(v,5) for v in rest_rig[bid])) for bid in sorted(rest_rig)))
        if key==self._rotation_key:return
        self._rotation_key=key
        self._skin(self.rig_globals(current_rig,rest_rig))

    def bone_positions(self):
        out={}
        for name,bid in ID_BY_NAME.items():
            matches=[i for i in self.joints if self.nodes[i].get('name')==name]
            if matches:
                m=self.last_globals[matches[0]];out[bid]=[m[12],m[13],m[14]]
        return out

    def bone_positions_for(self,rotations):
        """Return posed joint locations without skinning the full mesh."""
        g=self.globals(rotations);out={}
        for name,bid in ID_BY_NAME.items():
            matches=[i for i in self.joints if self.nodes[i].get('name')==name]
            if matches:
                m=g[matches[0]];out[bid]=[m[12],m[13],m[14]]
        return out

    def bone_records(self,Bone):
        node_by_name={self.nodes[i].get('name'):i for i in self.joints};out=[]
        for bid,name in enumerate(IMVU_BONES):
            ni=node_by_name.get(name);parent=-1
            if ni is not None:
                pi=self.parents.get(ni);pname=self.nodes[pi].get('name') if pi is not None else None;parent=ID_BY_NAME.get(pname,-1)
                t=list(self.nodes[ni].get('translation',[0,0,0]))
            else:t=[0,0,0]
            out.append(Bone(bid,name,parent,t))
        return out

    def export_transform(self,bid,rotation):
        # Retained for callers that only need a GLB-side approximation. The
        # animator's XAF writer uses export_rotation().
        return list(PELVIS_TRANSLATION if bid==1 else [0,0,0]),qmul(BIND_ROTATIONS[bid],qeuler(rotation))
