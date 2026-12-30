"""Named photo slots and optional native file drops for an existing Tk window."""
from pathlib import Path
import tkinter as tk
from tkinter import ttk
from photo_multiview import PRESETS

SLOT_ORDER=('Front','Back','Left','Right')

def slot_index(views,name):
    return next((i for i,v in enumerate(views) if v.get('name')==name),None)

def next_empty_slot(views):
    return next((name for name in SLOT_ORDER if slot_index(views,name) is None),None)

def photo_record(path,name,image):
    yaw,elevation=PRESETS[name]
    return dict(path=str(Path(path).resolve()),width=image.width,height=image.height,
                name=name,yaw=float(yaw),elevation=float(elevation),roll=0.,
                enabled=True,mirrored=False,points=None,world=None)

def enable_file_drops(owner,targets,callback):
    """Never replace the running Tk interpreter to enable drag-and-drop."""
    try:
        from tkinterdnd2 import TkinterDnD,DND_FILES
        require=getattr(TkinterDnD,'require',None) or getattr(TkinterDnD,'_require')
        require(owner)
        for widget,name in targets:
            widget.drop_target_register(DND_FILES)
            def drop(event,slot=name):
                paths=owner.tk.splitlist(event.data)
                if len(paths)!=1:
                    owner.status_var_for_drop('Drop one image onto each named slot.');return 'refuse_drop'
                return 'copy' if callback(slot,paths[0]) else 'refuse_drop'
            widget.dnd_bind('<<Drop>>',drop)
        return True
    except (ImportError,AttributeError,RuntimeError,tk.TclError,OSError):
        return False

class PhotoSlotBar(ttk.Frame):
    def __init__(self,owner,upload,select):
        super().__init__(owner)
        self.cards={};self.images={};self._keys={}
        targets=[]
        for col,name in enumerate(SLOT_ORDER):
            self.columnconfigure(col,weight=1,uniform='photo-slot')
            frame=ttk.Frame(self,padding=5,relief='solid',borderwidth=1)
            frame.grid(row=0,column=col,sticky='nsew',padx=3)
            title=ttk.Label(frame,text=name,anchor='center');title.pack(fill='x')
            thumb=tk.Canvas(frame,height=64,width=100,bg='#142238',highlightthickness=1,highlightbackground='#31465f')
            thumb.pack(fill='x',pady=3)
            thumb.bind('<Button-1>',lambda e,n=name:select(n))
            caption=ttk.Label(frame,text='No photo',anchor='center',width=18);caption.pack(fill='x')
            ttk.Button(frame,text='Upload '+name,command=lambda n=name:upload(n)).pack(fill='x',pady=(3,0))
            self.cards[name]=(title,thumb,caption)
            for widget in (frame,title,thumb,caption):targets.append((widget,name))
        self.drop_ready=enable_file_drops(owner,targets,upload)
        self.hint=ttk.Label(self,text=('Drop or upload a photo.' if self.drop_ready else 'Upload photos here. Drag-and-drop setup is in Help.'))
        self.hint.grid(row=1,column=0,columnspan=4,sticky='w',padx=4,pady=(2,0))
        self.bind('<Configure>',lambda _:self.redraw())

    def update_views(self,views,active):
        from PIL import Image,ImageOps,ImageTk
        for name,(title,thumb,caption) in self.cards.items():
            idx=slot_index(views,name);v=views[idx] if idx is not None else None
            key=(v['path'],v['width'],v['height']) if v else None
            if self._keys.get(name)!=key:
                self._keys[name]=key;self.images.pop(name,None)
                if v:
                    try:
                        with Image.open(v['path']) as source:
                            image=ImageOps.exif_transpose(source).convert('RGB');image.thumbnail((160,62))
                            self.images[name]=ImageTk.PhotoImage(image,master=self)
                    except (OSError,ValueError):pass
            title.config(text=name+(' • selected' if idx is not None and idx==active else ''))
            caption.config(text=('No photo' if v is None else ('Not used' if not v.get('enabled',True) else 'Points ready' if v.get('points') else 'Needs detection')))
        self.redraw()

    def redraw(self):
        for name,(_,canvas,_) in self.cards.items():
            canvas.delete('all');x=max(100,canvas.winfo_width())/2
            if name in self.images:canvas.create_image(x,32,image=self.images[name])
            else:canvas.create_text(x,32,text='Drop photo here' if self.drop_ready else 'Click to upload',fill='#a6bacb')
