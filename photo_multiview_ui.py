"""Photo-set workflow, separate from pose detection and numerical fitting."""
import json
import math
from pathlib import Path
from types import SimpleNamespace
import tkinter as tk
from tkinter import ttk, filedialog, messagebox
from photo_multiview import PRESETS, CORE, NAMES, camera_rows, reconstruct
from photo_fit import retarget_points
from photo_slots import PhotoSlotBar,slot_index,next_empty_slot,photo_record

def point_dict(p):
    return dict(x=float(p.x),y=float(p.y),z=float(p.z),
                visibility=float(getattr(p,'visibility',1) or 0),excluded=bool(getattr(p,'excluded',False)))

def make_photo_app(Base):
    class PhotoPoseApp(Base):
        def __init__(self,parent):
            self.views=[];self.active=-1;self.shared=None;self.shared_rotations=None;self.ready=False
            super().__init__(parent)
            self.title('Photo to Pose 3.3')
            self.geometry('1150x850');self.minsize(950,720)
            self.mode=tk.StringVar(value='Single photo')
            self.mirror_output=tk.BooleanVar(value=False)
            for label,value in (('Single mode','Single photo'),('Multiple mode','Multiple views')):
                ttk.Radiobutton(self.action_bar,text=label,value=value,variable=self.mode,command=self.mode_changed).pack(side='left',padx=5)
            tools=ttk.Frame(self);tools.pack(before=self.canvas,fill='x',padx=12,pady=4)
            ttk.Button(tools,text='Fit all views',command=self.fit_all).pack(side='left',padx=(0,4))
            ttk.Button(tools,text='3D preview',command=self.preview_3d).pack(side='left',padx=3)
            ttk.Checkbutton(tools,text='Mirror pose',variable=self.mirror_output,command=self.mirror_changed).pack(side='left',padx=6)
            ttk.Button(tools,text='Save photo set',command=self.save_set).pack(side='left',padx=3)
            ttk.Button(tools,text='Load photo set',command=self.load_set).pack(side='left',padx=3)
            ttk.Button(tools,text='Edit points…',command=self.toggle_edits).pack(side='left',padx=3)
            ttk.Button(tools,text='Help',command=self.guide).pack(side='right')
            self.floor_on_save=tk.BooleanVar(value=False)
            ttk.Checkbutton(tools,text='Feet to floor',variable=self.floor_on_save).pack(side='right',padx=6)
            self.slots=PhotoSlotBar(self,self.upload_slot,self.select_slot)
            self.edit_frame=ttk.Frame(self)
            row=ttk.Frame(self.edit_frame);row.pack(fill='x',pady=3)
            self.photo_row=row
            ttk.Label(row,text='Photo').pack(side='left')
            self.photo_choice=ttk.Combobox(row,state='readonly',width=28)
            self.photo_choice.pack(side='left',padx=5);self.photo_choice.bind('<<ComboboxSelected>>',self.choose_photo)
            ttk.Button(row,text='Add photo',command=self.open_photo).pack(side='left')
            ttk.Button(row,text='Remove',command=self.remove_photo).pack(side='left',padx=4)
            self.enabled=tk.BooleanVar(value=True);self.mirrored=tk.BooleanVar(value=False)
            ttk.Checkbutton(row,text='Use in fit',variable=self.enabled,command=self.settings_changed).pack(side='left')
            ttk.Checkbutton(row,text='Input photo is mirrored',variable=self.mirrored,command=self.settings_changed).pack(side='left')
            ttk.Button(row,text='Swap detection L/R',command=self.swap_labels).pack(side='right')
            # Camera values remain part of imported sets; named upload slots set them automatically.
            self.view_name=tk.StringVar(value='Front')
            self.angles=[tk.StringVar(value='0') for _ in range(3)]
            row=ttk.Frame(self.edit_frame);row.pack(fill='x',pady=3)
            ttk.Button(row,text='Manual points',command=self.manual_points).pack(side='left')
            self.place_point=tk.BooleanVar(value=False)
            ttk.Checkbutton(row,text='Click to place point',variable=self.place_point).pack(side='left',padx=4)
            names={0:'nose',7:'left ear',8:'right ear',29:'left heel',30:'right heel',31:'left toes',32:'right toes',**NAMES}
            self.point_ids=list(names)
            self.point_choice=ttk.Combobox(row,state='readonly',width=20,values=[names[j] for j in self.point_ids]);self.point_choice.pack(side='left',padx=4);self.point_choice.current(0)
            ttk.Label(row,text='Right-click a point to exclude/include it.').pack(side='left',padx=8)
            self.notice=tk.StringVar()
            ttk.Label(self,textvariable=self.notice,wraplength=1050).pack(before=self.canvas,fill='x',padx=12,pady=4)
            self.canvas.bind('<Button-3>',self.exclude_point)
            self.ready=True;self.mode_changed()

        def toggle_edits(self):
            if self.edit_frame.winfo_manager():
                self.place_point.set(False);self.edit_frame.pack_forget()
            else:self.edit_frame.pack(before=self.canvas,fill='x',padx=12,pady=3)

        def output_rotations(self):
            if self.rotations is None:return None
            if self.mirror_output.get():
                from mirror_pose import whole_pose
                return whole_pose(self.bones,self.rotations)
            return {bid:list(r) for bid,r in self.rotations.items()}

        def mirror_changed(self):
            self.status.set('Mirror pose ON — 3D preview and IAF swap left/right.' if self.mirror_output.get() else 'Original pose — mirror off.')
            preview=self.__dict__.get('_preview_redraw')
            if preview:preview()

        def mode_changed(self):
            if self.mode.get()=='Single photo':
                self.slots.pack_forget()
                self.notice.set('Single photo: depth is estimated.')
                self.rotations=self.fit_current() if self.landmarks else None
            else:
                self.slots.pack(before=self.canvas,fill='x',padx=9,pady=4)
                self.slots.update_views(self.views,self.active)
                self.notice.set('Upload → Detect each photo → Fit all views.')
                self.rotations=self.shared_rotations
            self.draw()

        def fit_current(self):
            if self.landmarks and any(getattr(self.landmarks[j],'excluded',False) for j in CORE):
                if self.ready:self.notice.set('Place or include every shoulder, elbow, wrist, hip, knee and ankle before fitting the single photo.')
                return None
            return super().fit_current()

        def _set_detected_status(self):
            if self.rotations is None:self.status.set('Points stored. Complete the annotations or fit the photo set.');return
            super()._set_detected_status()

        def stash(self):
            if self.active<0:return
            v=self.views[self.active]
            v['points']=[point_dict(p) for p in self.landmarks] if self.landmarks else None
            v['world']=[point_dict(p) for p in self.world_landmarks] if self.world_landmarks else None
            if self.ready:self.slots.update_views(self.views,self.active)

        def invalidate(self):
            self.shared=None;self.shared_rotations=None;self.rotations=None
            self.fit_details=''
            redraw=self.__dict__.get('_preview_redraw')
            if redraw:redraw()
            if self.ready and self.mode.get()=='Multiple views':
                self.rotations=None;self.notice.set('Views changed — click Fit all views.')

        def refresh_choices(self):
            self.photo_choice['values']=[f"{i+1}. {v['name']} — {Path(v['path']).name}" for i,v in enumerate(self.views)]
            if self.active>=0:self.photo_choice.current(self.active)
            else:self.photo_choice.set('')
            self.slots.update_views(self.views,self.active)

        def status_var_for_drop(self,text):
            self.status.set(text)

        def select_slot(self,name):
            idx=slot_index(self.views,name)
            if idx is None:return self.upload_slot(name)
            self.stash();self.activate(idx)

        def upload_slot(self,name,path=None):
            idx=slot_index(self.views,name)
            if idx is None and len(self.views)>=20:
                messagebox.showinfo('Photo set full','Remove an unused photo first.');return False
            if path is None:
                path=filedialog.askopenfilename(title='Upload '+name+' photo',filetypes=[('Images','*.png *.jpg *.jpeg *.webp *.bmp')])
            if not path:return False
            try:
                from PIL import Image,ImageOps
                with Image.open(path) as source:image=ImageOps.exif_transpose(source).convert('RGB')
                view=photo_record(path,name,image)
            except Exception as error:
                messagebox.showerror('Could not open photo',str(error));return False
            # Validate first, then replace only the explicitly selected slot.
            self.stash()
            if idx is None:self.views.append(view);idx=len(self.views)-1
            else:self.views[idx]=view
            self.mode.set('Multiple views');self.invalidate()
            self.active=idx;self.path=view['path'];self.image=image
            self.landmarks=None;self.world_landmarks=None;self._drag_point=None
            self.restore_settings();self.refresh_choices();self.mode_changed()
            following=next_empty_slot(self.views)
            self.status.set(name+' photo loaded — click Detect pose.'+(' Next upload: '+following+'.' if following else ' All four slots are filled.'))
            return True

        def open_photo(self):
            if self.mode.get()=='Multiple views':
                name=next_empty_slot(self.views)
                if name is not None:return self.upload_slot(name)
            if len(self.views)>=20:
                messagebox.showinfo('Photo set full','Use up to 20 photos per set. Remove an unused photo first.');return
            self.stash()
            if not super().open_photo():return
            name=next((n for n in PRESETS if slot_index(self.views,n) is None),'Front') if self.mode.get()=='Multiple views' else 'Front'
            self.views.append(photo_record(self.path,name,self.image))
            self.active=len(self.views)-1;self.invalidate();self.restore_settings();self.refresh_choices()

        def restore_settings(self):
            v=self.views[self.active];self.view_name.set(v['name']);self.enabled.set(v.get('enabled',True));self.mirrored.set(v.get('mirrored',False))
            for key,var in zip(('yaw','elevation','roll'),self.angles):var.set(str(v.get(key,0)))

        def choose_photo(self,_=None):
            index=self.photo_choice.current()
            if index<0:return
            self.stash();self.activate(index)

        def activate(self,index):
            from PIL import Image,ImageOps
            v=self.views[index]
            try:image=ImageOps.exif_transpose(Image.open(v['path'])).convert('RGB')
            except Exception as error:
                messagebox.showerror('Photo unavailable',str(error));return
            self.active=index;self.image=image;self.path=v['path']
            self.landmarks=[SimpleNamespace(**p) for p in v['points']] if v.get('points') else None
            self.world_landmarks=[SimpleNamespace(**p) for p in v['world']] if v.get('world') else None
            self.restore_settings();self.refresh_choices()
            self.rotations=self.shared_rotations if self.mode.get()=='Multiple views' else (self.fit_current() if self.landmarks else None)
            self.draw()

        def remove_photo(self):
            if self.active<0:return
            self.views.pop(self.active);self.active=-1;self.invalidate()
            if self.views:self.activate(0)
            else:
                self.path=None;self.image=None;self.landmarks=None;self.world_landmarks=None;self.rotations=None;self.refresh_choices();self.draw()

        def settings_changed(self,_=None):
            if self.active<0:return False
            try:
                values=[float(v.get()) for v in self.angles]
                if not all(math.isfinite(v) and -360<=v<=360 for v in values):raise ValueError()
            except ValueError:
                self.notice.set('Camera angles must be numbers between -360 and 360.');return False
            v=self.views[self.active];new=dict(zip(('yaw','elevation','roll'),values))
            new.update(enabled=self.enabled.get(),mirrored=self.mirrored.get(),name=self.view_name.get())
            if any(v.get(k)!=value for k,value in new.items()):v.update(new);self.invalidate();self.refresh_choices();self.draw()
            return True

        def preset_changed(self,_=None):
            yaw,pitch=PRESETS[self.view_name.get()]
            for var,value in zip(self.angles,(yaw,pitch,0)):var.set(str(value))
            self.settings_changed()

        def detect(self):
            self.invalidate();super().detect();self.stash()
            if self.landmarks:self.landmarks=[SimpleNamespace(**point_dict(p)) for p in self.landmarks]
            if self.world_landmarks:self.world_landmarks=[SimpleNamespace(**point_dict(p)) for p in self.world_landmarks]
            if self.mode.get()=='Multiple views':
                self.rotations=None;self.draw()
                self.notice.set('Points ready. Detect the other photos, then Fit all views.')

        def point_start(self,event):
            if self.place_point.get() and self.landmarks:
                j=self.point_ids[self.point_choice.current()]
                self._drag_point=j;self.point_motion(event)
                self.status.set('Placing '+self.point_choice.get());return
            super().point_start(event)
            if self._drag_point is not None:
                self.status.set('Editing '+NAMES.get(self._drag_point,f'landmark {self._drag_point}')+' — anatomical left/right, not screen left/right')

        def manual_points(self):
            if self.image is None:return
            if not self.landmarks:
                self.landmarks=[SimpleNamespace(x=.5,y=.5,z=0.,visibility=0.,excluded=True) for _ in range(33)]
                self.world_landmarks=None
            self.place_point.set(True);self.invalidate();self.draw()
            self.notice.set('Choose a joint, then click its location. Place both shoulders, elbows, wrists, hips, knees and ankles in at least two different views. These are your annotations, not automatic detections.')

        def point_motion(self,event):
            if self._drag_point is not None:self.invalidate()
            super().point_motion(event)

        def point_end(self,event):
            if self._drag_point is None:return
            if self.mode.get()=='Single photo':super().point_end(event)
            else:self._drag_point=None;self.rotations=None;self.draw()
            self.stash()

        def option_changed(self):
            if not self.ready:return
            self.invalidate()
            if self.mode.get()=='Single photo':super().option_changed()
            else:self.draw()

        def exclude_point(self,event):
            if self.mode.get()=='Single photo':
                self.notice.set('Single photo: drag points to correct them. Excluding observations is available in Multiple views.');return
            if not self.landmarks:return
            ox,oy,w,h=self._image_rect
            j=min(range(33),key=lambda i:(ox+self.landmarks[i].x*w-event.x)**2+(oy+self.landmarks[i].y*h-event.y)**2)
            p=self.landmarks[j]
            if (ox+p.x*w-event.x)**2+(oy+p.y*h-event.y)**2>225:return
            self.landmarks=[SimpleNamespace(**point_dict(p)) for p in self.landmarks]
            p=self.landmarks[j];p.excluded=not p.excluded
            if not p.excluded:p.visibility=1.
            self.invalidate();self.stash();self.draw()
            self.status.set(NAMES.get(j,f'Point {j}')+(' excluded' if p.excluded else ' included'))

        def swap_labels(self):
            if not self.landmarks:return
            for a,b in ((1,4),(2,5),(3,6),(7,8),(9,10),(11,12),(13,14),(15,16),(17,18),(19,20),(21,22),(23,24),(25,26),(27,28),(29,30),(31,32)):
                self.landmarks[a],self.landmarks[b]=self.landmarks[b],self.landmarks[a]
                if self.world_landmarks:self.world_landmarks[a],self.world_landmarks[b]=self.world_landmarks[b],self.world_landmarks[a]
            self.invalidate();self.stash();self.draw()

        def fit_all(self):
            if not self.settings_changed():return
            self.stash();self.mode.set('Multiple views');self.mode_changed();self.invalidate()
            views=[v for v in self.views if v.get('enabled',True)]
            if any(not v.get('points') for v in views):
                self.notice.set('Detect every enabled photo first, or uncheck Use in fit for unused photos.');return
            try:
                self.status.set('Fitting one shared pose…');self.update_idletasks()
                self.shared=reconstruct(views)
                self.shared_rotations=retarget_points(self.bones,self.shared['points'],self.include_head_feet.get(),self.shared['weak'])
                self.rotations=self.shared_rotations
                errors='; '.join(f"{v['name']}: {100*error:.2f}%" for v,error in zip(views,self.shared['errors']))
                weak=len(self.shared['weak'])
                caution=' Large disagreement: check pose consistency, camera settings and joint labels.' if max(self.shared['errors'])>.025 else ''
                self.fit_details='Image-fit errors: '+errors+f'. {weak} optional points lack full depth. This measures image agreement, not anatomical accuracy.'+caution
                self.notice.set('Pose ready — check 3D preview.' if not caution else 'Pose ready — views disagree. See Help for details.')
                self.status.set('Shared pose ready. Review each photo before saving IAF.');self.draw()
            except Exception as error:
                self.shared=None;self.shared_rotations=None;self.rotations=None;self.notice.set(str(error));self.draw()

        def load_camera(self):
            if self.active<0:return
            path=filedialog.askopenfilename(filetypes=[('Camera JSON','*.json')])
            if not path:return
            try:
                import numpy as np
                d=json.loads(Path(path).read_text(encoding='utf-8'));p=np.asarray(d['projection'],float)
                if p.shape!=(3,4) or not np.isfinite(p).all() or np.linalg.matrix_rank(p)!=3:raise ValueError('Expected a finite 3 × 4 projection matrix.')
                v=self.views[self.active]
                if d.get('width')!=v['width'] or d.get('height')!=v['height']:raise ValueError('Calibration image dimensions must match this photo exactly.')
                if d.get('coordinates')!='x-right_y-depth_z-up':raise ValueError('Camera JSON must declare coordinates: x-right_y-depth_z-up')
                v['projection']=p.tolist();self.invalidate();self.restore_settings()
            except Exception as error:messagebox.showerror('Camera file',str(error))

        def clear_camera(self):
            if self.active<0:return
            self.views[self.active].pop('projection',None);self.invalidate();self.restore_settings()

        def save(self):
            if not self.settings_changed():return
            if self.mode.get()=='Multiple views' and self.shared_rotations is None:
                messagebox.showinfo('Fit needed','Click Fit all views and resolve any warnings before saving.');return
            if self.mode.get()=='Single photo' and self.landmarks:self.rotations=self.fit_current()
            if self.rotations is None:
                messagebox.showinfo('Photo pose','Detect a pose first.');return
            from pose_photo_to_iaf import write_iaf
            from pose_animator import rig_pose_positions
            output=self.output_rotations()
            offset=[0,0,0]
            if self.floor_on_save.get():
                pos=rig_pose_positions(self.bones,output)
                offset[2]=-650-min(pos[i][2] for i in (5,6,7,11,12,13))
            path=filedialog.asksaveasfilename(defaultextension='.iaf',initialfile='FittedPose.iaf',filetypes=[('IAF animation file','*.iaf')])
            if path:
                try:write_iaf(path,self.bones,output,offset);self.status.set('Saved '+Path(path).name)
                except Exception as error:messagebox.showerror('Save pose',str(error))

        def preview_3d(self):
            if self.rotations is None:
                messagebox.showinfo('3D preview','Detect the single photo or Fit all views first.');return
            from pose_animator import rig_pose_positions
            previous=self.__dict__.get('_preview_window')
            if previous is not None and previous.winfo_exists():previous.destroy()
            positions=rig_pose_positions(self.bones,self.output_rotations())
            window=tk.Toplevel(self);window.title('Fitted pose — 3D skeleton');window.geometry('650x650')
            self._preview_window=window
            canvas=tk.Canvas(window,bg='#0c1727',highlightthickness=0);canvas.pack(fill='both',expand=True)
            yaw=tk.DoubleVar(value=0);pitch=tk.DoubleVar(value=0)
            def draw(_=None):
                import numpy as np
                if not window.winfo_exists():return
                current=self.output_rotations()
                if current is None:
                    canvas.delete('all');canvas.create_text(180,40,text='Fit the pose first.',fill='#c8efff');return
                positions=rig_pose_positions(self.bones,current)
                window.title('Mirrored pose — 3D skeleton' if self.mirror_output.get() else 'Original pose — 3D skeleton')
                canvas.delete('all');r=camera_rows(yaw.get(),pitch.get())
                points={i:r@np.array(p) for i,p in positions.items() if i!=0}
                values=np.array(list(points.values()));lo=values.min(0);hi=values.max(0);center=(lo+hi)/2
                w=max(1,canvas.winfo_width());h=max(1,canvas.winfo_height())
                scale=min((w-40)/max(1,hi[0]-lo[0]),(h-40)/max(1,hi[1]-lo[1]))
                def xy(i):return (w/2+(points[i][0]-center[0])*scale,h/2-(points[i][1]-center[1])*scale)
                for b in self.bones:
                    if b.id in points and b.parent in points:canvas.create_line(*xy(b.parent),*xy(b.id),fill='#63c7d1',width=2)
                for i in points:
                    x,y=xy(i);canvas.create_oval(x-2,y-2,x+2,y+2,fill='#c8efff',outline='')
            buttons=ttk.Frame(window);buttons.pack(fill='x')
            def choose_view(name):
                y,p=PRESETS[name];yaw.set(y);pitch.set(p);draw()
            for name in ('Front','Back','Left','Right'):
                ttk.Button(buttons,text=name,command=lambda n=name:choose_view(n)).pack(side='left',expand=True,fill='x')
            self._preview_redraw=draw
            def close_preview():
                self._preview_redraw=None;window.destroy()
            window.protocol('WM_DELETE_WINDOW',close_preview)
            for label,var,low,high in (('Turn',yaw,-180,180),('Tilt',pitch,-89,89)):
                row=ttk.Frame(window);row.pack(fill='x');ttk.Label(row,text=label).pack(side='left')
                value_label=ttk.Label(row,width=7);value_label.pack(side='right')
                def update_value(*_,v=var,label=value_label):label.config(text=f'{v.get():.1f}°')
                var.trace_add('write',update_value);update_value()
                ttk.Scale(row,from_=low,to=high,variable=var,command=draw).pack(side='left',fill='x',expand=True)
            ttk.Label(window,text='Fingers and hidden limb twist still need manual posing.').pack()
            canvas.bind('<Configure>',draw)

        def save_set(self):
            if not self.settings_changed():return
            self.stash()
            path=filedialog.asksaveasfilename(defaultextension='.json',initialfile='PhotoPoseSet.json',filetypes=[('Photo pose set','*.json')])
            if not path:return
            from photo_session import save_session
            try:save_session(path,self.views,self.mode.get(),self.include_head_feet.get(),self.floor_on_save.get(),self.mirror_output.get());self.status.set('Photo set saved.')
            except Exception as error:messagebox.showerror('Save photo set',str(error))

        def load_set(self):
            path=filedialog.askopenfilename(filetypes=[('Photo pose set','*.json')])
            if not path:return
            try:
                from photo_session import load_session
                d=load_session(path);views=d['views']
                self.views=views;self.active=-1;self.mode.set(d.get('mode','Single photo'));self.include_head_feet.set(bool(d.get('include_head_feet',True)))
                self.floor_on_save.set(bool(d.get('floor_on_save',False)))
                self.mirror_output.set(bool(d.get('mirror_output',False)))
                self.invalidate();self.activate(0);self.mode_changed();self.status.set('Photo set loaded. Refit to regenerate the shared pose.')
            except Exception as error:messagebox.showerror('Load photo set',str(error))

        def draw(self):
            if not self.ready:return super().draw()
            shared=self.mode.get()=='Multiple views' and self.shared is not None
            rotation=self.rotations
            if self.mode.get()=='Multiple views':self.rotations=None
            super().draw();self.rotations=rotation
            if not self.landmarks:return
            ox,oy,w,h=self._image_rect
            for j,p in enumerate(self.landmarks):
                if getattr(p,'excluded',False):
                    x=ox+p.x*w;y=oy+p.y*h
                    self.canvas.create_line(x-5,y-5,x+5,y+5,fill='#ef6666',width=2);self.canvas.create_line(x-5,y+5,x+5,y-5,fill='#ef6666',width=2)
            if not shared or self.active<0:return
            import numpy as np
            from pose_animator import rig_pose_positions
            views=[v for v in self.views if v.get('enabled',True)]
            active=self.views[self.active]
            if active not in views:return
            idx=next(i for i,v in enumerate(views) if v is active)
            raw=rig_pose_positions(self.bones,rotation)
            mapping={11:26,12:57,13:27,14:58,15:28,16:59,23:3,24:9,25:4,26:10,27:5,28:11}
            source=np.array([raw[mapping[j]] for j in CORE]);target=np.array([self.shared['points'][j] for j in CORE])
            sc=source.mean(axis=0);tc=target.mean(axis=0)
            scale=max(1e-8,float(np.sum((source-sc)*(target-tc))/np.sum((source-sc)**2)))
            fitted={bid:(np.array(p)-sc)*scale+tc for bid,p in raw.items()}
            def xy(point):
                if self.shared.get('calibrated'):
                    q=np.asarray(active['projection'])@np.r_[point,1]
                    if q[2]<=1e-9:return None
                    x,y=q[:2]/q[2];x/=active['width'];y/=active['height']
                else:
                    q=camera_rows(active['yaw'],active['elevation'],active['roll'])@point
                    q=q*self.shared['scales'][idx]+self.shared['centers'][idx]
                    x=q[0]*active['height']/active['width'];y=-q[1]
                if active.get('mirrored'):x=1-x
                return (ox+x*w,oy+y*h)
            for a,b in ((3,9),(26,57),(1,18),(26,27),(27,28),(57,58),(58,59),(3,4),(4,5),(9,10),(10,11),(5,6),(11,12)):
                pa,pb=xy(fitted[a]),xy(fitted[b])
                if pa and pb:self.canvas.create_line(*pa,*pb,fill='#58baff',width=2,dash=(5,3))

        def guide(self):
            detail=getattr(self,'fit_details','')
            messagebox.showinfo('Photo pose help',
                '1. Upload photos. 2. Detect each photo. 3. Fit all views. 4. Preview and save IAF.\n\n'
                'Mirror pose swaps the actual left/right pose in 3D preview and the saved IAF. The photo overlay stays original for checking the fit. Turn Mirror pose off to restore the original result.\n\n'
                'Single mode estimates depth. Multiple mode needs the same pose from front and a side, with additional views if available. Fixed camera directions are assigned by the upload boxes. Close-up/perspective photos may not match those assumptions.\n\n'
                'Edit points contains manual correction, excluded points and detection-label tools. Imported photo-set camera settings are preserved.\n\n'
                'For file drops, run install_photo_drag_drop.bat and reopen. Upload buttons work without it.\n\n'
                'Fingers, hidden twist and different body proportions may need manual posing.\n\n'+detail)

    return PhotoPoseApp
