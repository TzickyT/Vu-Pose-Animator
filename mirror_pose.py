"""Mirror local edits through the avatar's rest-frame sagittal plane."""
def partner(bones,bid):
    byid={b.id:b for b in bones};bone=byid.get(bid)
    if bone is None:return None
    name=bone.name
    if not name.startswith(('lf','rt')):return None
    other=('rt' if name.startswith('lf') else 'lf')+name[2:]
    if other=='rtThumb01d':other='rtThumb01'
    if other=='lfThumb01':other='lfThumb01d'
    return next((b.id for b in bones if b.name==other),None)

def mirrored(app,bid,rotation):
    import pose_animator as m
    target=partner(app.bones,bid)
    if target is None:return None
    key=tuple((b.id,b.parent,tuple(b.translation)) for b in app.bones)
    if app.__dict__.get('_mirror_rest_key')!=key:
        app._mirror_rest=m.rig_pose_matrices(app.bones,{b.id:[0,0,0] for b in app.bones},[0,0,0]);app._mirror_rest_key=key
    bm=app.bone_map()
    def parent_q(i):
        mat=app._mirror_rest.get(bm[i].parent,m.rig_identity())
        return m.quat_from_rotation_rows([[mat[c*4+r] for c in range(3)] for r in range(3)])
    a=parent_q(bid);b=parent_q(target)
    world=m.quat_mul(m.quat_mul(a,m.quat_from_euler(*rotation)),m.quat_inverse(a))
    reflected=[world[0],-world[1],-world[2],world[3]]
    local=m.quat_mul(m.quat_mul(m.quat_inverse(b),reflected),b)
    return target,m.euler_from_quat(local)

def whole_pose(bones,rotations):
    """Reflect all edits, including the torso, without modifying the source pose."""
    import pose_animator as m
    rest=m.rig_pose_matrices(bones,{b.id:[0,0,0] for b in bones},[0,0,0])
    bm={b.id:b for b in bones};result={}
    def parent_q(bid):
        mat=rest.get(bm[bid].parent,m.rig_identity())
        return m.quat_from_rotation_rows([[mat[c*4+r] for c in range(3)] for r in range(3)])
    for bid,rotation in rotations.items():
        target=partner(bones,bid)
        if target is None:target=bid
        a,b=parent_q(bid),parent_q(target)
        world=m.quat_mul(m.quat_mul(a,m.quat_from_euler(*rotation)),m.quat_inverse(a))
        reflected=[world[0],-world[1],-world[2],world[3]]
        local=m.quat_mul(m.quat_mul(m.quat_inverse(b),reflected),b)
        result[target]=m.euler_from_quat(local)
    return result
