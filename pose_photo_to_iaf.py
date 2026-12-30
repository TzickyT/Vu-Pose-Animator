"""Photo-to-Pose using the same avatar rig as the main animator."""
import math
import sys
import tkinter as tk
import urllib.request
import rtm_detector
import xml.etree.ElementTree as ET
from pathlib import Path
from tkinter import filedialog, messagebox, ttk

MODEL_URL="https://storage.googleapis.com/mediapipe-models/pose_landmarker/pose_landmarker_full/float16/1/pose_landmarker_full.task"

def _pose_model_path():
    # In the standalone EXE the fallback Tasks model is bundled inside the
    # PyInstaller image.  Prefer that read-only copy so Photo to Pose never
    # needs to download or install anything on the receiving PC.
    if getattr(sys,"frozen",False):
        bundled=Path(getattr(sys,"_MEIPASS",Path(sys.executable).parent))/"pose_landmarker_full.task"
        if bundled.exists():
            return bundled
        # Safety fallback for an older/incomplete package.
        base=Path(__import__("os").environ.get("LOCALAPPDATA",Path.home()))/"Pose Animator"
        base.mkdir(parents=True,exist_ok=True)
        return base/"pose_landmarker_full.task"
    return Path(__file__).with_name("pose_landmarker_full.task")

MODEL=_pose_model_path()

from pose_animator import (Bone, apply_default_arms, export_rotation, rig_pose_positions,
                           iaf_matrix_from_xaf, iaf_translation_for_bone)
from avatar_rig import make_bones
from imvu_bind import PELVIS_TRANSLATION

try:from PIL import Image, ImageTk
except ImportError:Image=ImageTk=None
try:
    import mediapipe as mp
    try:from mediapipe.python.solutions import pose as mp_pose
    except ImportError:mp_pose=getattr(getattr(mp,"solutions",None),"pose",None)
except ImportError:mp=mp_pose=None
try:
    from mediapipe.tasks import python as mp_python
    from mediapipe.tasks.python import vision as mp_vision
except (ImportError,AttributeError):mp_python=mp_vision=None

APP="Photo to Pose"
NOSE,LEFT_EYE,RIGHT_EYE,LEFT_EAR,RIGHT_EAR=0,2,5,7,8
LEFT_SHOULDER,RIGHT_SHOULDER,LEFT_ELBOW,RIGHT_ELBOW,LEFT_WRIST,RIGHT_WRIST=11,12,13,14,15,16
LEFT_HIP,RIGHT_HIP,LEFT_KNEE,RIGHT_KNEE,LEFT_ANKLE,RIGHT_ANKLE=23,24,25,26,27,28
LEFT_HEEL,RIGHT_HEEL,LEFT_FOOT_INDEX,RIGHT_FOOT_INDEX=29,30,31,32
POSE_CONNECTIONS=((11,12),(11,13),(13,15),(12,14),(14,16),(11,23),(12,24),(23,24),
                  (23,25),(25,27),(27,29),(29,31),(24,26),(26,28),(28,30),(30,32),
                  (15,17),(15,19),(15,21),(17,19),(16,18),(16,20),(16,22),(18,20))

def angle_from_down(a,b):
    return math.degrees(math.atan2(b.x-a.x,b.y-a.y))

def joint_bend(a,b,c):
    ab=(a.x-b.x,a.y-b.y);cb=(c.x-b.x,c.y-b.y)
    dot=ab[0]*cb[0]+ab[1]*cb[1];length=math.hypot(*ab)*math.hypot(*cb)
    return 0 if not length else 180-math.degrees(math.acos(max(-1,min(1,dot/length))))

def clamp(value,low,high):
    return max(low,min(high,value))

def detected_head_rotation(points):
    """Return Female04 head yaw and visible 2-D tilt from MediaPipe's face points."""
    left,right,nose=points[LEFT_EAR],points[RIGHT_EAR],points[NOSE]
    ear_width=abs(right.x-left.x)
    if ear_width < .005:
        return [0.0,0.0,0.0]
    ear_mid=(left.x+right.x)/2
    # On Female04 the Head bone's local X is its vertical/twist axis. Moving
    # the nose away from the ear midpoint therefore becomes local X yaw.
    yaw=clamp((nose.x-ear_mid)/(ear_width*.5),-1,1)*55
    # Use the eye line for visible tilt. An ear line becomes steep when a face
    # turns sideways and previously made ordinary head turns look like a large
    # sideways bend.
    eye_left,eye_right=points[LEFT_EYE],points[RIGHT_EYE]
    tilt=-math.degrees(math.atan2(eye_right.y-eye_left.y,eye_right.x-eye_left.x))
    return [yaw,0.0,clamp(tilt,-35,35)]

def _rig_positions(bones, rotations):
    """Pose the same avatar skeleton used by the main animator."""
    return rig_pose_positions(bones, rotations, [0.0, 0.0, 0.0])

def _rig_segment_angle(bones,rotations,parent,child):
    positions=_rig_positions(bones,rotations);a,b=positions[parent],positions[child]
    # Animator Front view is editor X horizontally and -Z vertically.
    return math.degrees(math.atan2(b[0]-a[0],-(b[2]-a[2])))

def _rig_segment_depth_angle(bones,rotations,parent,child):
    positions=_rig_positions(bones,rotations);a,b=positions[parent],positions[child]
    # Editor Y is the editor depth axis.
    return math.degrees(math.atan2(b[1]-a[1],math.hypot(b[0]-a[0],b[2]-a[2])))

def _photo_depth_hint(a,b):
    """Return a deliberately restrained front/behind hint from MediaPipe Z."""
    visible=math.hypot(b.x-a.x,b.y-a.y)
    if visible<.005:return 0.0
    # MediaPipe uses smaller Z for points nearer the camera. Keep only 60% of
    # that estimate: one photograph cannot establish depth exactly, but a
    # modest offset is much more useful than a completely flat mannequin.
    return clamp(math.degrees(math.atan2(-(b.z-a.z),visible))*.6,-28,28)

def _angle_error(a,b):
    return abs((a-b+180)%360-180)

def fit_visible_axis(bones,rotations,bone,axis,parent,child,target):
    """Fit one local axis until a Female04 segment matches a photo direction."""
    best=rotations[bone][axis];best_error=1e9
    for value in range(-180,181,4):
        rotations[bone][axis]=float(value)
        error=_angle_error(_rig_segment_angle(bones,rotations,parent,child),target)
        if error<best_error:best,best_error=float(value),error
    for step in (-4,-3.5,-3,-2.5,-2,-1.5,-1,-.5,0,.5,1,1.5,2,2.5,3,3.5,4):
        value=best+step;rotations[bone][axis]=value
        error=_angle_error(_rig_segment_angle(bones,rotations,parent,child),target)
        if error<best_error:best,best_error=value,error
    rotations[bone][axis]=best

def fit_depth_axis(bones,rotations,bone,axis,parent,child,hint):
    """Add a small depth change without pretending a photo supplies true 3-D."""
    if abs(hint)<.25:return
    start=rotations[bone][axis]
    baseline=_rig_segment_depth_angle(bones,rotations,parent,child)
    target=baseline+hint;best=start;best_error=1e9
    for offset in range(-45,46,3):
        rotations[bone][axis]=start+offset
        error=abs(_rig_segment_depth_angle(bones,rotations,parent,child)-target)+abs(offset)*.015
        if error<best_error:best,best_error=start+offset,error
    rotations[bone][axis]=best

def fit_visible_limbs(bones,rotations,points,include_head_feet=True):
    """Match visible limbs; optionally include feet and detected head tilt."""
    chains=(
        # Preview frames: bicep Z lowers/raises the arms;
        # calf Y controls the visible side projection after the fix.
        (26,2,1,26,27,LEFT_SHOULDER,LEFT_ELBOW),(27,2,0,27,28,LEFT_ELBOW,LEFT_WRIST),
        (57,2,1,57,58,RIGHT_SHOULDER,RIGHT_ELBOW),(58,2,0,58,59,RIGHT_ELBOW,RIGHT_WRIST),
        (3,1,0,3,4,LEFT_HIP,LEFT_KNEE),(4,1,2,4,5,LEFT_KNEE,LEFT_ANKLE),
        (9,1,0,9,10,RIGHT_HIP,RIGHT_KNEE),(10,1,2,10,11,RIGHT_KNEE,RIGHT_ANKLE),
    )
    for bone,axis,_depth_axis,parent,child,a,b in chains:
        fit_visible_axis(bones,rotations,bone,axis,parent,child,angle_from_down(points[a],points[b]))
    for bone,axis,depth_axis,parent,child,a,b in chains:
        fit_depth_axis(bones,rotations,bone,depth_axis,parent,child,_photo_depth_hint(points[a],points[b]))
        # Depth axes are not perfectly orthogonal in this rig. Refit
        # the visible angle so the useful 2-D match remains the priority.
        fit_visible_axis(bones,rotations,bone,axis,parent,child,angle_from_down(points[a],points[b]))
    if include_head_feet:
        feet=((5,1,0,5,6,LEFT_ANKLE,LEFT_FOOT_INDEX),
              (11,1,0,11,12,RIGHT_ANKLE,RIGHT_FOOT_INDEX))
        for bone,axis,depth_axis,parent,child,a,b in feet:
            fit_visible_axis(bones,rotations,bone,axis,parent,child,angle_from_down(points[a],points[b]))
            fit_depth_axis(bones,rotations,bone,depth_axis,parent,child,_photo_depth_hint(points[a],points[b]))
            fit_visible_axis(bones,rotations,bone,axis,parent,child,angle_from_down(points[a],points[b]))
        rotations[22]=detected_head_rotation(points)
    else:
        rotations[5]=[0.0,0.0,0.0]
        rotations[11]=[0.0,0.0,0.0]
        rotations[22]=[0.0,0.0,0.0]
    return rotations

def rotations_from_landmarks(points,bones=None,include_head_feet=True):
    """Approximate a front-view photograph in the Female04 editor axes."""
    rotations={i:[0.0,0.0,0.0] for i in range(87)}
    rotations[26]=[0,60+angle_from_down(points[LEFT_SHOULDER],points[LEFT_ELBOW]),0]
    rotations[57]=[0,60-angle_from_down(points[RIGHT_SHOULDER],points[RIGHT_ELBOW]),0]
    # In the calibrated Female04 preview, positive local Z bends both
    # forearms inward. The former negative lfElbow workaround made the
    # detected left wrist point away from the torso.
    rotations[27]=[0,0,joint_bend(points[LEFT_SHOULDER],points[LEFT_ELBOW],points[LEFT_WRIST])]
    rotations[58]=[0,0,joint_bend(points[RIGHT_SHOULDER],points[RIGHT_ELBOW],points[RIGHT_WRIST])]
    # The former code wrote the photograph's sideways leg angle to thigh Z.
    # On Female04 that axis twists the thigh without moving the knee sideways.
    # Thigh Y is the calibrated front-view left/right axis. Calf Z then matches
    # the lower leg's direction relative to its thigh instead of inventing a
    # depth bend from a flat photograph.
    left_upper=angle_from_down(points[LEFT_HIP],points[LEFT_KNEE])
    right_upper=angle_from_down(points[RIGHT_HIP],points[RIGHT_KNEE])
    left_lower=angle_from_down(points[LEFT_KNEE],points[LEFT_ANKLE])
    right_lower=angle_from_down(points[RIGHT_KNEE],points[RIGHT_ANKLE])
    rotations[3]=[0,-left_upper,0]
    rotations[9]=[0,-right_upper,0]
    rotations[4]=[0,0,left_lower-left_upper]
    rotations[10]=[0,0,right_lower-right_upper]
    shoulders=((points[LEFT_SHOULDER].x+points[RIGHT_SHOULDER].x)/2,(points[LEFT_SHOULDER].y+points[RIGHT_SHOULDER].y)/2)
    hips=((points[LEFT_HIP].x+points[RIGHT_HIP].x)/2,(points[LEFT_HIP].y+points[RIGHT_HIP].y)/2)
    lean=math.degrees(math.atan2(shoulders[0]-hips[0],hips[1]-shoulders[1]));rotations[15]=[0,0,lean]
    # Head/feet can be included when wanted. Keeping them optional is useful
    # because a single photograph can make face and foot direction noisy.
    rotations[22]=detected_head_rotation(points) if include_head_feet else [0.0,0.0,0.0]
    if bones is not None:fit_visible_limbs(bones,rotations,points,include_head_feet=include_head_feet)
    elif not include_head_feet:
        rotations[5]=[0.0,0.0,0.0];rotations[11]=[0.0,0.0,0.0]
    return rotations

def write_iaf(path,bones,rotations,root_offset=None):
    root=ET.Element("imvu");settings=ET.SubElement(root,"settings")
    for name,value in (("bodyMesh","false"),("hideBody","false"),("gizmo","false"),("centerBone","false"),("zoom","false"),("freeJoints","false"),("idle","0"),("play","0"),("duration","2")):
        ET.SubElement(settings,name).text=value
    skeletal=ET.SubElement(root,"skeletalAnimation");bone_map={b.id:b for b in bones}
    for bid in range(1,86):
        # Use the same transform path as the main
        # animator. The former GLB approximation encoded a different rotation
        # order, so Photo Pose IAFs changed shape when the animator loaded them.
        q=export_rotation(bid,rotations[bid])
        translation=list(PELVIS_TRANSLATION if bid==1 else bone_map[bid].translation)
        values=iaf_matrix_from_xaf(q,iaf_translation_for_bone(bid,translation,root_offset or [0,0,0]));sk=ET.SubElement(skeletal,"skel",frame="0",bone=str(bid))
        for i,value in enumerate(values):ET.SubElement(sk,f"n{i//4+1}{i%4+1}").text=f"{value:.15g}"
    ET.SubElement(root,"morphAnimation");ET.indent(root);Path(path).write_text(ET.tostring(root,encoding="unicode"),encoding="utf-8")

class SinglePhotoApp(tk.Toplevel):
    def __init__(self, parent):
        super().__init__(parent);self.title(f"{APP} 3.0");self.geometry("900x680");self.minsize(720,540);self.configure(bg="#111827")
        style=ttk.Style(self);style.theme_use("clam");style.configure("TFrame",background="#111827");style.configure("TLabel",background="#111827",foreground="#e5e7eb");style.configure("TButton",padding=8)
        top=ttk.Frame(self);self.action_bar=top;top.pack(fill="x",padx=12,pady=10);ttk.Button(top,text="Open pose photo…",command=self.open_photo).pack(side="left");ttk.Button(top,text="Detect pose",command=self.detect).pack(side="left",padx=6);ttk.Button(top,text="Save pose IAF…",command=self.save).pack(side="left")
        self.include_head_feet=tk.BooleanVar(value=True)
        ttk.Checkbutton(top,text="Include head tilt + feet",variable=self.include_head_feet,command=self.option_changed).pack(side="left",padx=(12,0))
        self.use_rtm=tk.BooleanVar(value=True);self._detector_note=""
        if rtm_detector.available():ttk.Checkbutton(top,text="RTMPose refine",variable=self.use_rtm).pack(side="left",padx=(12,0))
        self.status=tk.StringVar(value="Open a clear full-body photo. Detection runs locally on this computer.");ttk.Label(self,textvariable=self.status).pack(fill="x",padx=12)
        self.canvas=tk.Canvas(self,bg="#080d16",highlightthickness=0);self.canvas.pack(fill="both",expand=True,padx=12,pady=10);self.canvas.bind("<Configure>",lambda _e:self.draw())
        ttk.Label(self,text="Green: detected points · Blue: photo fit · Drag orange points to correct.",anchor="center",justify="center").pack(fill="x",padx=12,pady=(0,10))
        self.canvas.bind("<Button-1>",self.point_start)
        self.canvas.bind("<B1-Motion>",self.point_motion)
        self.canvas.bind("<ButtonRelease-1>",self.point_end)
        self.path=None;self.image=None;self.photo=None;self.landmarks=None;self.rotations=None;self.world_landmarks=None;self._drag_point=None
        self.bones=apply_default_arms(make_bones(Bone))
        if mp_pose is None and mp_vision is None:
            self.status.set("Detector missing. Run install_pose_detector.bat once, then reopen Photo to Pose.")
        elif mp_pose is None and mp_vision is not None and not MODEL.exists():
            self.status.set("Pose detector ready — the fallback model will be fetched only if needed.")
    def fit_current(self):
        from photo_fit import fit_pose
        return fit_pose(self.bones,self.landmarks,self.world_landmarks,self.image.width/self.image.height,self.include_head_feet.get())
    def point_start(self,event):
        if not self.landmarks:return
        ox,oy,w,h=self._image_rect
        i=min(range(len(self.landmarks)),key=lambda i:(ox+self.landmarks[i].x*w-event.x)**2+(oy+self.landmarks[i].y*h-event.y)**2)
        if (ox+self.landmarks[i].x*w-event.x)**2+(oy+self.landmarks[i].y*h-event.y)**2<225:self._drag_point=i
    def point_motion(self,event):
        if self._drag_point is None:return
        from types import SimpleNamespace
        ox,oy,w,h=self._image_rect
        self.landmarks=[SimpleNamespace(x=p.x,y=p.y,z=p.z,visibility=getattr(p,"visibility",1),excluded=getattr(p,"excluded",False)) for p in self.landmarks]
        p=self.landmarks[self._drag_point];p.visibility=1.;p.excluded=False;p.x=clamp((event.x-ox)/w,0,1);p.y=clamp((event.y-oy)/h,0,1)
        self.rotations=None;self.draw()
    def point_end(self,event):
        if self._drag_point is None:return
        self._drag_point=None;self.rotations=self.fit_current();self.draw();self._set_detected_status()
    def open_photo(self):
        path=filedialog.askopenfilename(filetypes=[("Images","*.png *.jpg *.jpeg *.webp *.bmp")])
        if not path:return
        if Image is None:messagebox.showerror(APP,"Photo Pose could not load Pillow. Close and reopen Photo Pose to retry automatic setup.");return
        try:
            from PIL import ImageOps
            image=ImageOps.exif_transpose(Image.open(path)).convert("RGB")
        except Exception as error:messagebox.showerror(APP,str(error));return
        self.path=path;self.image=image;self.landmarks=None;self.world_landmarks=None;self.rotations=None;self.draw();self.status.set("Photo loaded — click Detect pose")
        return True
    def detect(self):
        if not self.image:return
        use_rtm=rtm_detector.available() and self.use_rtm.get()
        mp_ok=not(mp_pose is None and mp_vision is None)
        if not mp_ok and not use_rtm:
            messagebox.showerror(APP,"MediaPipe pose detection is unavailable. Run install_pose_detector.bat, then reopen Photo to Pose.");return
        if mp_ok and mp_pose is None and not MODEL.exists():
            try:
                self.status.set("Preparing pose detector model…");self.update_idletasks()
                urllib.request.urlretrieve(MODEL_URL,MODEL)
            except Exception as error:
                messagebox.showerror(APP,f"The fallback pose model is unavailable:\n\n{error}");return
        self.status.set("Detecting pose…");self.update_idletasks()
        try:
            import numpy as np
            self.landmarks=None;self.world_landmarks=None;self._detector_note="MediaPipe"
            if not mp_ok:pass
            elif mp_pose is not None:
                with mp_pose.Pose(static_image_mode=True,model_complexity=2,min_detection_confidence=.35) as detector:result=detector.process(np.asarray(self.image))
                self.landmarks=result.pose_landmarks.landmark if result.pose_landmarks else None
                self.world_landmarks=result.pose_world_landmarks.landmark if result.pose_world_landmarks else None
            else:
                options=mp_vision.PoseLandmarkerOptions(base_options=mp_python.BaseOptions(model_asset_path=str(MODEL)),num_poses=1,min_pose_detection_confidence=.35,min_pose_presence_confidence=.35,min_tracking_confidence=.35)
                source=mp.Image(image_format=mp.ImageFormat.SRGB,data=np.asarray(self.image))
                with mp_vision.PoseLandmarker.create_from_options(options) as detector:result=detector.detect(source)
                self.landmarks=result.pose_landmarks[0] if result.pose_landmarks else None
                self.world_landmarks=result.pose_world_landmarks[0] if result.pose_world_landmarks else None
            if use_rtm:self._refine_with_rtm()
            if not self.landmarks:self.status.set("No pose detected. Try a clearer image with the complete person visible.");return
            self.rotations=self.fit_current();self.draw();self._set_detected_status()
        except Exception as error:
            self.status.set("Detection failed — see the error message")
            messagebox.showerror(APP,f"Pose detection failed:\n\n{error}\n\nClose and reopen Photo Pose to retry automatic detector setup.")
    def _refine_with_rtm(self):
        """Use RTMPose for joint x/y; keep MediaPipe's depth. Never raises."""
        try:
            self.status.set("Refining joints with RTMPose (the first run downloads its model)…");self.update_idletasks()
            found=rtm_detector.detect(self.image)
            if found is None:
                self._detector_note="MediaPipe (RTMPose found no person)" if self.landmarks else "";return
            merged,used=rtm_detector.merge_landmarks(self.landmarks,found[0],found[1],self.image.width,self.image.height)
            if used:
                self.landmarks=merged
                self._detector_note="RTMPose joints + MediaPipe depth" if self.world_landmarks else "RTMPose joints (no depth)"
            elif self.landmarks:self._detector_note="MediaPipe (RTMPose result not usable)"
        except Exception as error:
            self._detector_note=f"MediaPipe (RTMPose unavailable: {error.__class__.__name__})" if self.landmarks else ""
    def _set_detected_status(self):
        extra="head tilt + feet included" if self.include_head_feet.get() else "head tilt + feet omitted"
        note=f" · {self._detector_note}" if getattr(self,"_detector_note","") else ""
        self.status.set(f"Pose fitted — {extra}{note}. Orange points can be dragged to correct detection.")
    def option_changed(self):
        if self.landmarks is None:return
        self.rotations=self.fit_current()
        self._set_detected_status();self.draw()
    def draw(self):
        self.canvas.delete("all")
        if not self.image:return
        w=max(1,self.canvas.winfo_width());h=max(1,self.canvas.winfo_height());scale=min(w/self.image.width,h/self.image.height);size=(max(1,int(self.image.width*scale)),max(1,int(self.image.height*scale)))
        shown=self.image.resize(size);self.photo=ImageTk.PhotoImage(shown);ox=(w-size[0])//2;oy=(h-size[1])//2;self.canvas.create_image(ox,oy,anchor="nw",image=self.photo)
        self._image_rect=(ox,oy,*size)
        if self.landmarks:
            for a,b in POSE_CONNECTIONS:self.canvas.create_line(ox+self.landmarks[a].x*size[0],oy+self.landmarks[a].y*size[1],ox+self.landmarks[b].x*size[0],oy+self.landmarks[b].y*size[1],fill="#62d58b",width=3)
            for p in self.landmarks:self.canvas.create_oval(ox+p.x*size[0]-3,oy+p.y*size[1]-3,ox+p.x*size[0]+3,oy+p.y*size[1]+3,fill="#ffb454",outline="")
        if self.rotations is not None:
            positions=_rig_positions(self.bones,self.rotations)
            hip=[(positions[3][i]+positions[9][i])/2 for i in range(3)]
            shoulder=[(positions[26][i]+positions[57][i])/2 for i in range(3)]
            ph=[(self.landmarks[23].x+self.landmarks[24].x)*size[0]/2,(self.landmarks[23].y+self.landmarks[24].y)*size[1]/2]
            ps=[(self.landmarks[11].x+self.landmarks[12].x)*size[0]/2,(self.landmarks[11].y+self.landmarks[12].y)*size[1]/2]
            scale=math.dist(ph,ps)/max(1e-5,math.hypot(shoulder[0]-hip[0],shoulder[2]-hip[2]))
            def xy(b):return (ox+ph[0]+(positions[b][0]-hip[0])*scale,oy+ph[1]-(positions[b][2]-hip[2])*scale)
            for a,b in ((3,9),(26,57),(1,18),(26,27),(27,28),(57,58),(58,59),(3,4),(4,5),(9,10),(10,11),(5,6),(11,12)):
                self.canvas.create_line(*xy(a),*xy(b),fill="#58baff",width=2,dash=(5,3))
    def save(self):
        if self.rotations is None:messagebox.showinfo(APP,"Detect a pose first.");return
        path=filedialog.asksaveasfilename(defaultextension=".iaf",initialfile="DetectedPose.iaf",filetypes=[("IAF animation file","*.iaf")])
        if path:write_iaf(path,self.bones,self.rotations);self.status.set(f"Saved {Path(path).name}")

from photo_multiview_ui import make_photo_app
PhotoPoseApp=make_photo_app(SinglePhotoApp)
