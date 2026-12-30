"""Shared-pose reconstruction for user-labelled, approximately orthographic views.

Camera directions are supplied, never inferred from the name of a photo.
Image scale/translation are fitted; perspective and lens distortion are not.
"""
import math
import numpy as np

PRESETS = {"Front": (0,0), "Back": (180,0), "Left": (90,0),
           "Right": (-90,0), "Top": (0,90), "Bottom": (0,-90)}
CORE = (11,12,13,14,15,16,23,24,25,26,27,28)
NAMES = {11:"left shoulder",12:"right shoulder",13:"left elbow",14:"right elbow",
         15:"left wrist",16:"right wrist",23:"left hip",24:"right hip",
         25:"left knee",26:"right knee",27:"left ankle",28:"right ankle"}

def camera_rows(yaw=0, elevation=0, roll=0):
    yaw,elevation,roll=map(math.radians,(yaw,elevation,roll))
    right=np.array([math.cos(yaw),math.sin(yaw),0.])
    up=np.array([-math.sin(yaw)*math.sin(elevation),math.cos(yaw)*math.sin(elevation),math.cos(elevation)])
    return np.array([math.cos(roll)*right+math.sin(roll)*up,
                     -math.sin(roll)*right+math.cos(roll)*up])

def observations(view):
    pts=view['points'];aspect=float(view['width'])/float(view['height'])
    xy=np.array([[p['x']*aspect,-p['y']] for p in pts],float)
    if view.get('mirrored'):xy[:,0]=aspect-xy[:,0]
    w=np.array([p.get('visibility',1.) if not p.get('excluded',False) else 0. for p in pts],float)
    w[w<.35]=0
    w*=float(view.get('weight',1.))
    if xy.shape!=(33,2) or not np.isfinite(xy).all() or not np.isfinite(w).all():
        raise ValueError('Each view needs 33 finite landmark positions.')
    if (w<0).any() or w.max()<=0:raise ValueError('This view has no usable joints.')
    return xy,w

def reconstruct(views):
    views=[v for v in views if v.get('enabled',True)]
    if len(views)<2:raise ValueError('Add and detect at least two different views, ideally Front and Left or Right.')
    if any(v.get('projection') is not None for v in views):
        if not all(v.get('projection') is not None for v in views):
            raise ValueError('For calibrated fitting, load a camera matrix for every enabled photo, or clear all calibrations.')
        return reconstruct_calibrated(views)
    rows=[camera_rows(*[float(v.get(k,0)) for k in ('yaw','elevation','roll')]) for v in views]
    data=[observations(v) for v in views]
    missing=[]
    for j in CORE:
        a=np.vstack([r for r,(_,w) in zip(rows,data) if w[j]>0]) if any(w[j]>0 for _,w in data) else np.zeros((0,3))
        singular=np.linalg.svd(a,compute_uv=False)
        if len(singular)<3 or singular[-1]<.12:missing.append(NAMES[j])
    if missing:
        raise ValueError('Insufficient different viewing angles for: '+', '.join(missing)+'. Add a side view or correct/enable those points. Front + Back alone cannot resolve depth.')
    # One scale fixes the arbitrary world unit. Other views fit their own zoom.
    centers=[];scales=[]
    for xy,w in data:
        valid=w>0;center=np.average(xy[valid],axis=0,weights=w[valid])
        centers.append(center)
        scales.append(max(.001,np.sqrt(np.average(np.sum((xy[valid]-center)**2,axis=1),weights=w[valid]))))
    scales=np.array(scales)/scales[0]
    points=np.zeros((33,3));weak=set()
    for iteration in range(160):
        old=points.copy()
        for j in range(33):
            a=[];b=[]
            for i,(r,(xy,w)) in enumerate(zip(rows,data)):
                if w[j]>0:
                    root=math.sqrt(w[j]);a.extend(r*scales[i]*root);b.extend((xy[j]-centers[i])*root)
            if not a:weak.add(j);continue
            a=np.array(a);b=np.array(b)
            if np.linalg.matrix_rank(a)<3:weak.add(j)
            points[j]=np.linalg.lstsq(a,b,rcond=None)[0]
        for i,(r,(xy,w)) in enumerate(zip(rows,data)):
            valid=w>0;pred=points@r.T
            pc=np.average(pred[valid],axis=0,weights=w[valid]);oc=np.average(xy[valid],axis=0,weights=w[valid])
            if i:
                numerator=np.sum(w[:,None]*(pred-pc)*(xy-oc))
                denominator=np.sum(w[:,None]*(pred-pc)**2)
                scales[i]=max(.01,min(100,numerator/max(denominator,1e-12)))
            centers[i]=oc-scales[i]*pc
        if iteration>10 and np.max(np.abs(points-old))<1e-8:break
    errors=[]
    for i,(r,(xy,w)) in enumerate(zip(rows,data)):
        errors.append(float(np.sqrt(np.sum(w*np.sum((scales[i]*(points@r.T)+centers[i]-xy)**2,axis=1))/w.sum())))
    # Errors are fractions of image height, not a claim of anatomical accuracy.
    return {'points':points.tolist(),'scales':scales.tolist(),'centers':[c.tolist() for c in centers],
            'errors':errors,'weak':sorted(weak),'iterations':iteration+1}

def reconstruct_calibrated(views):
    """Weighted DLT with supplied cameras in the same world coordinate system."""
    cameras=[];data=[]
    for v in views:
        p=np.asarray(v['projection'],float)
        if p.shape!=(3,4) or not np.isfinite(p).all() or np.linalg.matrix_rank(p)<3:
            raise ValueError('Camera projection must be a finite, rank-3, 3 by 4 matrix.')
        cameras.append(p/np.linalg.norm(p))
        xy,w=observations(v);xy[:,0]*=v['height'];xy[:,1]*=-v['height'];data.append((xy,w))
    points=[];weak=[]
    for j in range(33):
        a=[]
        for p,(xy,w) in zip(cameras,data):
            if w[j]>0:
                a.extend([(xy[j,0]*p[2]-p[0])*math.sqrt(w[j]),(xy[j,1]*p[2]-p[1])*math.sqrt(w[j])])
        if len(a)<4:
            if j in CORE:raise ValueError('Need two visible calibrated observations for '+NAMES[j])
            weak.append(j);points.append([0.,0.,0.]);continue
        _,singular,vt=np.linalg.svd(a)
        if len(singular)<3 or singular[-2]<1e-7 or abs(vt[-1,3])<1e-9:
            raise ValueError('Degenerate camera geometry. Use cameras at different positions.')
        points.append((vt[-1,:3]/vt[-1,3]).tolist())
    points=np.asarray(points);errors=[]
    for p,(xy,w),v in zip(cameras,data,views):
        q=np.c_[points,np.ones(33)]@p.T
        valid=(w>0);valid[weak]=False
        if (q[valid,2]<=1e-9).any():raise ValueError('Some joints are behind a camera. Check calibration and left/right landmark labels.')
        projected=q[valid,:2]/q[valid,2,None]
        errors.append(float(np.sqrt(np.average(np.sum((projected-xy[valid])**2,axis=1),weights=w[valid]))/v['height']))
    return {'points':points.tolist(),'errors':errors,'weak':weak,'calibrated':True}
