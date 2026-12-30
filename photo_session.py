"""Versioned photo sets contain data only; loading never runs file content."""
import copy
import json
import math
import os
from pathlib import Path
from PIL import Image,ImageOps
import numpy as np
from photo_multiview import observations

def save_session(path,views,mode,include_head_feet,floor_on_save=False,mirror_output=False):
    path=Path(path);views=copy.deepcopy(views)
    for v in views:
        try:v['path']=os.path.relpath(v['path'],path.parent)
        except ValueError:pass  # Different Windows drive: retain absolute path.
    data=dict(format='pose-photo-set',version=1,mode=mode,include_head_feet=include_head_feet,floor_on_save=floor_on_save,mirror_output=mirror_output,views=views)
    path.write_text(json.dumps(data,indent=2,allow_nan=False),encoding='utf-8')

def load_session(path):
    path=Path(path);d=json.loads(path.read_text(encoding='utf-8'))
    if d.get('format')!='pose-photo-set' or d.get('version')!=1:raise ValueError('Unsupported photo set.')
    if d.get('mode') not in ('Single photo','Multiple views'):raise ValueError('Unknown photo mode.')
    views=d.get('views')
    if not isinstance(views,list) or not 1<=len(views)<=20:raise ValueError('Photo sets must have 1–20 photos.')
    for v in views:
        v['path']=str((path.parent/Path(v['path'])).resolve())
        with Image.open(v['path']) as im:
            if ImageOps.exif_transpose(im).size!=(v['width'],v['height']):raise ValueError('Photo size changed: '+v['path'])
        v.setdefault('name','Front');v.setdefault('enabled',True);v.setdefault('mirrored',False)
        for k in ('yaw','elevation','roll'):
            value=float(v.get(k,0))
            if not math.isfinite(value) or abs(value)>360:raise ValueError('Invalid camera angles.')
            v[k]=value
        if v.get('points') is not None:
            observations(v)
            for p in v['points']:
                if not math.isfinite(float(p.get('z',0))):raise ValueError('Invalid landmark depth.')
                p.setdefault('z',0)
        if v.get('world') is not None:
            if len(v['world'])!=33 or not all(math.isfinite(float(p[k])) for p in v['world'] for k in ('x','y','z')):
                raise ValueError('Invalid world landmarks.')
        if v.get('projection') is not None:
            p=np.asarray(v['projection'],float)
            if p.shape!=(3,4) or not np.isfinite(p).all() or np.linalg.matrix_rank(p)!=3:raise ValueError('Invalid camera matrix.')
    return d
