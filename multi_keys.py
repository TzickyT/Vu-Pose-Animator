"""Atomic multi-key editing. No mutation occurs until collision checks pass."""
import copy
import math

def track(app,bid):return app.root_keyframes if bid is None else app.keyframes.get(str(bid),{})
def selected_values(app,selection):
    values=[]
    for bid,time in selection:
        keys=track(app,bid);found=next((k for k in keys if round(float(k),4)==round(time,4)),None)
        if found is None:raise ValueError('A selected key no longer exists. Select it again.')
        values.append((bid,float(found),list(keys[found])))
    if not values:raise ValueError('Select one or more filled key cells first (Ctrl-click adds keys).')
    return values

def copy_keys(app,selection):
    values=selected_values(app,selection);start=min(t for _,t,_ in values)
    return [(None if bid is None else app.bone_map()[bid].name,t-start,pose) for bid,t,pose in values]

def change(app,selection,action,delta=0,clipboard=None):
    if not app._rotation_entry_changed():raise ValueError('Finish the rotation entry first.')
    writes=[];removes=[]
    if action=='paste':
        if not clipboard:raise ValueError('Copy some keys first.')
        names={}
        for bone in app.bones:names.setdefault(bone.name,[]).append(bone.id)
        for name,t,value in clipboard:
            if name is not None and len(names.get(name,[]))!=1:raise ValueError(f'Missing or ambiguous bone: {name}')
            writes.append((None if name is None else names[name][0],round(float(app.time_var.get())+t,4),list(value)))
    else:
        values=selected_values(app,selection)
        if action not in ('move','delete'):raise ValueError('Unknown key action')
        removes=[(bid,round(t,4)) for bid,t,_ in values]
        if action=='move':
            delta=float(delta)
            if not math.isfinite(delta):raise ValueError('Enter a finite time offset.')
            if abs(delta)<.00005:return set(selection)
            writes=[(bid,round(t+delta,4),value) for bid,t,value in values]
    destinations=set()
    for bid,t,value in writes:
        if not math.isfinite(t) or not 0<=t<=app.duration:raise ValueError('Keys must stay within the animation duration.')
        if (bid,t) in destinations:raise ValueError('Selected keys would overlap.')
        destinations.add((bid,t))
        if any(round(float(k),4)==t for k in track(app,bid)) and (bid,t) not in removes:raise ValueError('A destination already has a key. Nothing was replaced.')
    app._remember_timeline()
    for bid,t in removes:app._remove_key(track(app,bid),t)
    for bid,t,value in writes:
        target=app.root_keyframes if bid is None else app.keyframes.setdefault(str(bid),{})
        app._put_key(target,t,copy.deepcopy(value))
    app._save_active_group_character();app._seek(app.time_var.get())
    return destinations
