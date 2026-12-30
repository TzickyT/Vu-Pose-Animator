"""Portable bone tracks, validated before any project changes."""
import copy
import math

def bundle(app, selected):
    rows=[]
    for bid in selected:
        key='position' if bid is None else str(bid)
        rows.append({'name':None if bid is None else app.bone_map()[bid].name,
                     'kind':'position' if bid is None else 'bone',
                     'keys':copy.deepcopy(app.root_keyframes if bid is None else app.keyframes.get(key,{})),
                     'animate':key not in app.disabled_tracks})
    if not rows:raise ValueError('Check the rows you want to save first.')
    return {'format':'pose-animator-bone-rows','version':1,'duration':app.duration,'rows':rows}

def stage(app,data):
    if not isinstance(data,dict) or data.get('format')!='pose-animator-bone-rows' or data.get('version')!=1:raise ValueError('Not a supported bone-row file.')
    if not isinstance(data.get('rows'),list) or not data['rows']:raise ValueError('The file has no rows.')
    names={}
    for b in app.bones:names.setdefault(b.name,[]).append(b.id)
    rows=[];seen=set();last=app.duration
    for row in data['rows']:
        if not isinstance(row,dict):raise ValueError('Invalid row.')
        if row.get('kind')=='position':key='position'
        elif row.get('kind')=='bone' and isinstance(row.get('name'),str) and len(names.get(row['name'],[]))==1:key=str(names[row['name']][0])
        else:raise ValueError(f"Missing or ambiguous bone: {row.get('name')}")
        if key in seen:raise ValueError('Duplicate bone row.')
        seen.add(key);keys={}
        if not isinstance(row.get('keys'),dict) or not isinstance(row.get('animate',True),bool):raise ValueError('Invalid row values.')
        for raw,pose in row['keys'].items():
            t=float(raw)
            if not math.isfinite(t) or not 0<=t<=86400:raise ValueError('Invalid key time.')
            if not isinstance(pose,list) or len(pose)!=3:raise ValueError('Keys require three numbers.')
            values=[float(v) for v in pose]
            if not all(math.isfinite(v) for v in values):raise ValueError('Invalid key values.')
            if str(round(t,4)) in keys:raise ValueError('Duplicate key time.')
            keys[str(round(t,4))]=values;last=max(last,t)
        rows.append((key,keys,row.get('animate',True)))
    return rows,last

def install(app,prepared):
    rows,duration=prepared
    if not app._rotation_entry_changed():raise ValueError('Finish editing the rotation first.')
    app._remember_timeline()
    for key,keys,animate in rows:
        if key=='position':app.root_keyframes=copy.deepcopy(keys)
        else:app.keyframes[key]=copy.deepcopy(keys)
        app.disabled_tracks.discard(key)
        if not animate:app.disabled_tracks.add(key)
    app.duration=duration;app.duration_var.set(duration);app.time_scale.configure(to=duration)
    app._save_active_group_character();app._seek(app.time_var.get())

def toggle(app,bid):
    if not app._rotation_entry_changed():return
    app._remember_timeline();key='position' if bid is None else str(bid)
    if key in app.disabled_tracks:app.disabled_tracks.remove(key)
    else:app.disabled_tracks.add(key)
    app._save_active_group_character();app._seek(app.time_var.get())
