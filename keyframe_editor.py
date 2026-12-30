"""Per-bone timeline UI using the application's existing project and undo data."""
import math
from mirror_pose import partner, mirrored
import tkinter as tk
from tkinter import ttk, filedialog, messagebox
import json, os, tempfile
from pathlib import Path
from track_library import bundle, stage, install, toggle
from multi_keys import change as change_keys, copy_keys


def edit_key(app, bone, action, time, destination=None):
    time=round(float(time),4)
    if not math.isfinite(time) or not 0<=time<=app.duration:raise ValueError('Time must be within the animation duration.')
    if bone is not None and bone not in app.bone_map():raise ValueError('Select an existing bone.')
    track=app.root_keyframes if bone is None else app.keyframes.get(str(bone),{})
    matches=[k for k in track if round(float(k),4)==time]
    if action not in ('add','delete','move'):raise ValueError('Unknown action.')
    if action!='add' and not matches:raise ValueError('Select an existing keyframe first.')
    if action=='move':
        destination=round(float(destination),4)
        if not math.isfinite(destination) or not 0<=destination<=app.duration:raise ValueError('New time must be within the animation duration.')
        if destination==time:return
        if any(round(float(k),4)==destination for k in track):raise ValueError('A key already exists at that time. It has not been replaced.')
    other=partner(app.bones,bone) if bone is not None and app.mirror_limbs.get() else None
    paired=app.keyframes.get(str(other),{}) if other is not None else {}
    paired_matches=[k for k in paired if round(float(k),4)==time]
    if action=='move' and paired_matches and any(round(float(k),4)==destination for k in paired):raise ValueError('The opposite bone already has a key at that time.')
    if not app._rotation_entry_changed():raise ValueError('Finish the rotation entry first.')
    app._remember_timeline()
    if bone is not None:track=app.keyframes.setdefault(str(bone),{})
    if action=='add':app._put_key(track,time,app.avatar_offset if bone is None else app.bone_map()[bone].rotation)
    elif action=='delete':app._remove_key(track,time)
    else:
        value=list(track[matches[0]]);app._remove_key(track,time);app._put_key(track,destination,value)
    if other is not None:
        if action=='add':
            _,rotation=mirrored(app,bone,app.bone_map()[bone].rotation)
            app.bone_map()[other].rotation=rotation
            app._put_key(app.keyframes.setdefault(str(other),{}),time,rotation)
        elif action=='delete':app._remove_key(paired,time)
        elif paired_matches:
            value=list(paired[paired_matches[0]]);app._remove_key(paired,time);app._put_key(paired,destination,value)
    app._save_active_group_character()
    app._seek(destination if action=='move' else time)


class KeyframeEditor:
    LEFT=280
    ROW=40
    TOP=30

    def __init__(self,app):
        self.app=app;self.target=app.selected;self.signature=None;self.job=None;self.rows=[];self.picked={app.selected};self.selected_keys=set();self.clipboard=[];self.drag_start=None
        self.window=tk.Toplevel(app);self.window.title('Bone keyframes');self.window.geometry('1100x650');self.window.minsize(760,420)
        self.window.configure(bg='#111827');self.window.protocol('WM_DELETE_WINDOW',self.close)
        top=ttk.Frame(self.window);top.pack(fill='x',padx=10,pady=8)
        self.heading=ttk.Label(top,text='');self.heading.pack(side='left')
        self.search=tk.StringVar();ttk.Entry(top,textvariable=self.search,width=24).pack(side='right')
        ttk.Label(top,text='Find bone').pack(side='right',padx=5)
        self.search.trace_add('write',lambda *args:self.refresh(True))
        toolbar=ttk.Frame(self.window);toolbar.pack(fill='x',padx=10,pady=(0,6))
        for text,command in [('Add / replace key',lambda:self.action('add')),('Delete key',lambda:self.action('delete')),('Undo',lambda:self.history(False)),('Redo',lambda:self.history(True))]:
            ttk.Button(toolbar,text=text,command=command).pack(side='left',padx=2)
        library=ttk.Frame(self.window);library.pack(fill='x',padx=10,pady=(0,6))
        ttk.Label(library,text='Left box: include in saved file   |   Right box: animate').pack(anchor='w')
        library_actions=ttk.Frame(library);library_actions.pack(fill='x')
        ttk.Button(library_actions,text='Save bone rows to file…',command=self.save_rows).pack(side='left',padx=2)
        ttk.Button(library_actions,text='Load bone rows from file…',command=self.import_rows).pack(side='left',padx=2)
        ttk.Button(library_actions,text='Check visible rows',command=self.pick_visible).pack(side='left',padx=2)
        ttk.Button(library_actions,text='How to reuse rows',command=self.show_help).pack(side='left',padx=5)
        multiple=ttk.Frame(self.window);multiple.pack(fill='x',padx=10,pady=(0,6))
        ttk.Label(multiple,text='Keys: Ctrl-click to select several; drag a selected key to move the selection.').pack(anchor='w',padx=3)
        multiple_actions=ttk.Frame(multiple);multiple_actions.pack(fill='x')
        for label,command in [('Copy',self.copy_selected),('Paste at playhead',lambda:self.batch('paste')),('Delete selected keys',lambda:self.batch('delete')),('Select checked rows’ keys',self.select_row_keys)]:
            ttk.Button(multiple_actions,text=label,command=command).pack(side='left',padx=2)
        shift_row=ttk.Frame(multiple);shift_row.pack(fill='x',pady=3)
        self.offset=tk.StringVar(value='0.1000')
        ttk.Entry(shift_row,textvariable=self.offset,width=8).pack(side='left',padx=4)
        ttk.Button(shift_row,text='Shift selected (seconds)',command=lambda:self.batch('move',self.offset.get())).pack(side='left')
        self.new_time=tk.StringVar(value='0.0000')
        ttk.Entry(toolbar,textvariable=self.new_time,width=10).pack(side='left',padx=(12,2))
        ttk.Button(toolbar,text='Move key to time',command=lambda:self.action('move')).pack(side='left')
        self.zoom=tk.DoubleVar(value=1)
        ttk.Scale(toolbar,from_=1,to=8,variable=self.zoom,command=lambda value:self.refresh(True)).pack(side='right',fill='x',expand=True,padx=8)
        ttk.Label(toolbar,text='Zoom').pack(side='right')
        frame=ttk.Frame(self.window);frame.pack(fill='both',expand=True,padx=10)
        frame.rowconfigure(0,weight=1);frame.columnconfigure(0,weight=1)
        self.canvas=tk.Canvas(frame,bg='#101a2a',highlightthickness=0)
        vertical=ttk.Scrollbar(frame,orient='vertical',command=self.canvas.yview)
        horizontal=ttk.Scrollbar(frame,orient='horizontal',command=self.canvas.xview)
        self.canvas.configure(yscrollcommand=vertical.set,xscrollcommand=horizontal.set)
        self.canvas.grid(row=0,column=0,sticky='nsew');vertical.grid(row=0,column=1,sticky='ns');horizontal.grid(row=1,column=0,sticky='ew')
        self.canvas.bind('<Configure>',lambda e:self.refresh(True));self.canvas.bind('<Button-1>',self.click);self.canvas.bind('<B1-Motion>',self.drag);self.canvas.bind('<ButtonRelease-1>',self.release)
        self.canvas.bind_all('<Control-c>',lambda e:(self.copy_selected(),'break')[1]);self.canvas.bind_all('<Control-v>',lambda e:(self.batch('paste'),'break')[1])
        self.canvas.bind('<MouseWheel>',lambda e:self.canvas.yview_scroll(-int(e.delta/120),'units'))
        self.status=tk.StringVar(value='Click a row to select a bone and time. Filled cells are saved keys. Each row is edited independently.')
        ttk.Label(self.window,textvariable=self.status,wraplength=1000).pack(fill='x',padx=10,pady=8)
        self.poll()

    def close(self):
        if self.job is not None:self.window.after_cancel(self.job)
        self.app.keyframe_editor=None;self.window.destroy()

    def track(self,bone):return self.app.root_keyframes if bone is None else self.app.keyframes.get(str(bone),{})

    def refresh(self,force=False):
        a=self.app
        signature=(a.group_active,a.duration,a.selected,tuple((b.id,b.name) for b in a.bones),tuple((bid,tuple(sorted(track))) for bid,track in a.keyframes.items()),tuple(sorted(a.root_keyframes)),self.search.get(),tuple(sorted(a.disabled_tracks)))
        if signature!=self.signature or force:
            if self.signature is not None and self.signature[0]!=a.group_active:self.picked={a.selected};self.selected_keys.clear()
            if self.signature is not None and (self.signature[0]!=a.group_active or self.signature[2]!=a.selected):self.target=a.selected
            self.picked.intersection_update({b.id for b in a.bones}|{None})
            self.signature=signature
            query=self.search.get().strip().lower()
            self.rows=[(b.id,f'{b.name} [{b.id}]') for b in a.bones if not query or query in b.name.lower() or query==str(b.id)]
            if not query or query in 'pelvis position':self.rows.append((None,'Pelvis position'))
            self.span=max(400,self.canvas.winfo_width()-self.LEFT-20)*float(self.zoom.get())
            c=self.canvas;c.delete('all');height=self.TOP+len(self.rows)*self.ROW
            c.configure(scrollregion=(0,0,self.LEFT+self.span+20,max(height,c.winfo_height())))
            for i in range(11):
                x=self.LEFT+self.span*i/10
                c.create_line(x,self.TOP,x,height,fill='#2d4058')
                c.create_text(x,15,text=f'{a.duration*i/10:.3f}',fill='#b7c9db')
            slots=min(max(1,int(round(a.duration*100))),max(1,int(self.span/5)))
            self.cell_width=self.span/slots
            for row,(bid,name) in enumerate(self.rows):
                y=self.TOP+row*self.ROW
                c.create_rectangle(0,y,self.LEFT-8,y+self.ROW,fill='#254855' if bid==self.target else '#182235',outline='#243247')
                key='position' if bid is None else str(bid)
                held=key in a.disabled_tracks
                for x,checked in ((8,bid in self.picked),(32,not held)):
                    c.create_rectangle(x,y+13,x+14,y+27,outline='#91a5b6',fill='#24877c' if checked else '#101a2a')
                    if checked:c.create_text(x+7,y+20,text='✓',fill='#eaf2fa')
                c.create_text(54,y+self.ROW/2,text=name+(' · HOLD' if held else ''),anchor='w',fill='#91a5b6' if held else '#d9e7ee')
                c.create_rectangle(self.LEFT-5,y+2,self.LEFT+self.span+5,y+self.ROW-2,fill='#101a2a',outline='#40536b')
                top,bottom=y+8,y+self.ROW-8
                c.create_rectangle(self.LEFT,top,self.LEFT+self.span,bottom,fill='#1b2b40',outline='#2d4058')
                # One connected grid path per row avoids thousands of canvas objects.
                grid=[]
                for i in range(slots+1):
                    x=self.LEFT+i*self.cell_width
                    grid.extend((x,top,x,bottom) if i%2==0 else (x,bottom,x,top))
                c.create_line(*grid,fill='#2d4058',width=1)
                track=self.track(bid)
                keys=[min(track,key=float)] if held and track else track
                for key in keys:
                    x=self.LEFT+self.span*float(key)/max(.001,a.duration)
                    half=max(2,self.cell_width*.48)
                    c.create_rectangle(x-half,top+1,x+half,bottom-1,fill='#f0c978' if (bid,round(float(key),4)) in self.selected_keys else ('#24877c' if bid==self.target else '#91a5b6'),outline='#c2dfdf')
            self.heading.configure(text=f'AVI {a.group_active+1} · Bone keyframes · {len(a.bones)} bones')
        self.canvas.delete('playhead')
        x=self.LEFT+self.span*float(a.time_var.get())/max(.001,a.duration)
        half=max(2,self.cell_width*.48)
        for row in range(len(self.rows)):
            y=self.TOP+row*self.ROW
            self.canvas.create_rectangle(x-half,y+5,x+half,y+self.ROW-5,outline='#7fddc5',width=1,tags='playhead')
            self.canvas.create_line(x,y+4,x,y+self.ROW-4,fill='#7fddc5',width=1,tags='playhead')

    def poll(self):
        self.refresh();self.job=self.window.after(150,self.poll)

    def click(self,event):
        self.drag_start=None
        self.canvas.focus_set()
        a=self.app
        if not a._rotation_entry_changed():return
        x=self.canvas.canvasx(event.x);row=int((self.canvas.canvasy(event.y)-self.TOP)//self.ROW)
        if not 0<=row<len(self.rows):return
        bid,name=self.rows[row]
        if x>=self.LEFT:
            keys=[float(k) for k in self.track(bid)]
            if ('position' if bid is None else str(bid)) in a.disabled_tracks and keys:keys=[min(keys)]
            t=max(0,min(a.duration,(x-self.LEFT)/self.span*a.duration))
            nearest=min(keys,key=lambda k:abs(k-t)) if keys else None
            if nearest is not None and abs(nearest-t)*self.span/max(a.duration,.001)<=8:
                key=(bid,round(nearest,4))
                if event.state & 0x0004:
                    if key in self.selected_keys:self.selected_keys.remove(key)
                    else:self.selected_keys.add(key)
                    self.refresh(True);return
                if key not in self.selected_keys:self.selected_keys={key}
                self.drag_start=(event.x,0.0)
            elif not event.state & 0x0004:self.selected_keys.clear()
        if 8<=x<=24:
            if bid in self.picked:self.picked.remove(bid)
            else:self.picked.add(bid)
            self.refresh(True);return
        if 32<=x<=48:toggle(a,bid);self.refresh(True);return
        self.target=bid
        if bid is not None:a.select_bone(bid)
        if x>=self.LEFT:
            t=max(0,min(a.duration,(x-self.LEFT)/self.span*a.duration))
            keys=[float(k) for k in self.track(bid)]
            nearest=min(keys,key=lambda k:abs(k-t)) if keys else None
            if nearest is not None and abs(nearest-t)*self.span/max(a.duration,.001)<=8:t=nearest
            a._seek(t)
        else:a.stop()
        self.new_time.set(f'{float(a.time_var.get()):.4f}');self.status.set(f'{name} · {float(a.time_var.get()):.4f} s');self.refresh(True)

    def action(self,action):
        try:
            edit_key(self.app,self.target,action,self.app.time_var.get(),self.new_time.get() if action=='move' else None)
            self.status.set(f'{action.title()} completed for selected row.');self.refresh(True)
        except (ValueError,tk.TclError) as error:self.status.set(str(error))

    def history(self,redo):
        (self.app.redo_timeline if redo else self.app.undo_timeline)();self.refresh(True)

    def pick_visible(self):
        self.picked={bid for bid,_ in self.rows};self.refresh(True)

    def save_rows(self):
        try:
            if not self.app._rotation_entry_changed():return
            data=bundle(self.app,self.picked)
            filename=filedialog.asksaveasfilename(parent=self.window,defaultextension='.bonerows.json',filetypes=[('Bone row library','*.bonerows.json')])
            if not filename:return
            path=Path(filename)
            with tempfile.NamedTemporaryFile(mode='w',encoding='utf-8',dir=path.parent,delete=False) as f:
                temporary=f.name;json.dump(data,f,indent=2)
            try:os.replace(temporary,path)
            finally:
                if os.path.exists(temporary):os.unlink(temporary)
            self.status.set(f'Saved {len(data["rows"])} rows. Original key times are preserved.')
        except (ValueError,TypeError,OSError) as error:self.status.set(str(error))

    def import_rows(self):
        filename=filedialog.askopenfilename(parent=self.window,filetypes=[('Bone row library','*.bonerows.json'),('JSON','*.json')])
        if not filename:return
        try:
            data=json.loads(Path(filename).read_text(encoding='utf-8'));prepared=stage(self.app,data)
            names=[('Pelvis position' if key=='position' else self.app.bone_map()[int(key)].name) for key,_,_ in prepared[0]]
            if not messagebox.askyesno('Import bone rows',f'AVI {self.app.group_active+1}: replace these rows at their original times?\n'+', '.join(names)+'\nOther rows stay unchanged. Timeline Undo can restore them.',parent=self.window):return
            install(self.app,prepared);self.refresh(True);self.status.set(f'Imported {len(names)} rows.')
        except (ValueError,TypeError,KeyError,OSError,OverflowError) as error:self.status.set(str(error))

    def show_help(self):
        messagebox.showinfo('Reuse bone animation',
            '1. Check the LEFT box beside each bone row you want to reuse.\n'
            '2. Click Save bone rows to file and choose a filename.\n'
            '3. Open the destination project and its Bone keyframe editor.\n'
            '4. Click Load bone rows from file and choose the saved file.\n'
            '5. Review the matching bone names, then confirm.\n\n'
            'Only those rows are replaced on the active AVI, at their original times. Timeline Undo restores the old rows.\n'
            'The RIGHT checkbox controls animation; it is separate from selecting rows to save.',parent=self.window)

    def select_row_keys(self):
        self.selected_keys={(bid,round(float(t),4)) for bid in self.picked for t in self.track(bid)};self.refresh(True)
    def copy_selected(self):
        try:
            self.clipboard=copy_keys(self.app,self.selected_keys);self.status.set(f'Copied {len(self.clipboard)} keys. Move the playhead and paste.')
        except ValueError as error:self.status.set(str(error))
    def batch(self,action,delta=0):
        try:
            self.selected_keys=change_keys(self.app,self.selected_keys,action,delta,self.clipboard)
            self.status.set(f'{action.title()} completed. Timeline Undo is available.');self.refresh(True)
        except (ValueError,TypeError,tk.TclError) as error:self.status.set(str(error))
    def drag(self,event):
        if self.drag_start is None:return
        start,_=self.drag_start
        if abs(event.x-start)<4:
            self.drag_start=(start,0.0);return
        delta=round((event.x-start)/self.span*self.app.duration,4)
        self.drag_start=(start,delta);self.status.set(f'Move {len(self.selected_keys)} keys by {delta:+.4f} s; release to apply.')
    def release(self,event):
        if self.drag_start is None:return
        _,delta=self.drag_start;self.drag_start=None
        if abs(delta)>=.00005:self.batch('move',delta)
