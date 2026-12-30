from __future__ import annotations

import tkinter as tk
import xml.etree.ElementTree as ET
from pathlib import Path
from tkinter import filedialog, messagebox, ttk

from glb_model import IMVU_BONES


def read_n24(path):
    root = ET.fromstring(Path(path).read_text(encoding="utf-8-sig"))
    if root.tag != "imvu":
        raise ValueError("This is not an IAF animation file")
    values = {}
    for skel in root.findall("./skeletalAnimation/skel"):
        bone = int(skel.get("bone", "-1"))
        frame = int(float(skel.get("frame", "0")))
        node = skel.find("n24")
        if node is not None and node.text is not None:
            values[(bone, frame)] = float(node.text)
    return root, values


def bone_name(bone):
    return IMVU_BONES[bone] if 0 <= bone < len(IMVU_BONES) else f"Unknown bone {bone}"


def compare_n24(baseline, changed, tolerance=1e-9):
    _root_a, a = read_n24(baseline)
    _root_b, b = read_n24(changed)
    rows = []
    for bone, frame in sorted(set(a) | set(b)):
        old, new = a.get((bone, frame)), b.get((bone, frame))
        if old is None or new is None or abs(new - old) > tolerance:
            rows.append((bone, bone_name(bone), frame, old, new, None if old is None or new is None else new-old))
    return rows


def make_test_set(source, destination, delta=200.0):
    root, values = read_n24(source)
    destination = Path(destination); destination.mkdir(parents=True, exist_ok=True)
    made = []
    for bone in sorted({bone for bone, _frame in values if 0 <= bone <= 85}):
        clone = ET.fromstring(ET.tostring(root, encoding="utf-8"))
        changed = False
        for skel in clone.findall("./skeletalAnimation/skel"):
            if int(skel.get("bone", "-1")) == bone:
                node = skel.find("n24")
                if node is not None:
                    node.text = f"{float(node.text or 0)+delta:.15g}"; changed = True
        if changed:
            safe = "".join(c if c.isalnum() else "_" for c in bone_name(bone))
            out = destination / f"N24_Test_Bone_{bone:02d}_{safe}.iaf"
            ET.indent(clone); out.write_text(ET.tostring(clone, encoding="unicode"), encoding="utf-8")
            made.append(out)
    return made


class Analyzer(tk.Toplevel):
    """IAF n24 diagnostic window. Opened from the main app (Tools menu)."""
    def __init__(self, master):
        super().__init__(master)
        self.title("IAF n24 Analyzer 1.0")
        self.geometry("980x650"); self.minsize(760, 480)
        self.baseline = tk.StringVar(); self.changed = tk.StringVar(); self.delta = tk.DoubleVar(value=200)
        self._ui()

    def _ui(self):
        box = ttk.Frame(self, padding=12); box.pack(fill="both", expand=True)
        ttk.Label(box, text="IAF n24 Analyzer", font=("Segoe UI", 16, "bold")).pack(anchor="w")
        ttk.Label(box, text="Compare two IAF files to identify exactly which bone's vertical n24 value changed.").pack(anchor="w", pady=(2,12))
        for label, var, command in (("Baseline IAF", self.baseline, self.pick_baseline), ("Changed IAF", self.changed, self.pick_changed)):
            row=ttk.Frame(box);row.pack(fill="x",pady=4);ttk.Label(row,text=label,width=14).pack(side="left")
            ttk.Entry(row,textvariable=var).pack(side="left",fill="x",expand=True,padx=6);ttk.Button(row,text="Browse…",command=command).pack(side="right")
        actions=ttk.Frame(box);actions.pack(fill="x",pady=10)
        ttk.Button(actions,text="Compare n24",command=self.compare).pack(side="left",padx=(0,6))
        ttk.Button(actions,text="Inspect changed file",command=self.inspect).pack(side="left",padx=6)
        ttk.Label(actions,text="Test delta").pack(side="left",padx=(20,4));ttk.Entry(actions,textvariable=self.delta,width=8).pack(side="left")
        ttk.Button(actions,text="Generate bone test set…",command=self.generate).pack(side="left",padx=6)
        cols=("bone","name","frame","old","new","delta")
        self.tree=ttk.Treeview(box,columns=cols,show="headings")
        widths=(65,210,65,150,150,150)
        for c,w in zip(cols,widths):self.tree.heading(c,text=c.title());self.tree.column(c,width=w,anchor="center" if c!="name" else "w")
        self.tree.pack(fill="both",expand=True,pady=(4,0))
        self.status=tk.StringVar(value="Choose an IAF file to begin.");ttk.Label(box,textvariable=self.status).pack(anchor="w",pady=(7,0))

    def pick_baseline(self):
        p=filedialog.askopenfilename(filetypes=[("IAF animation file","*.iaf"),("All files","*.*")])
        if p:self.baseline.set(p)

    def pick_changed(self):
        p=filedialog.askopenfilename(filetypes=[("IAF animation file","*.iaf"),("All files","*.*")])
        if p:self.changed.set(p)

    def show(self, rows):
        self.tree.delete(*self.tree.get_children())
        def fmt(v):return "missing" if v is None else f"{v:.12g}"
        for bone,name,frame,old,new,delta in rows:self.tree.insert("", "end", values=(bone,name,frame,fmt(old),fmt(new),fmt(delta)))

    def compare(self):
        try:rows=compare_n24(self.baseline.get(),self.changed.get());self.show(rows);self.status.set(f"Found {len(rows)} changed n24 record(s)." if rows else "No n24 values changed; the files use identical vertical bone positions.")
        except Exception as e:messagebox.showerror("IAF n24 Analyzer",str(e))

    def inspect(self):
        try:
            _root,values=read_n24(self.changed.get() or self.baseline.get());rows=[(b,bone_name(b),f,None,v,None) for (b,f),v in sorted(values.items())]
            self.show(rows);self.status.set(f"Showing {len(rows)} n24 record(s).")
        except Exception as e:messagebox.showerror("IAF n24 Analyzer",str(e))

    def generate(self):
        source=self.changed.get() or self.baseline.get()
        if not source:messagebox.showinfo("IAF n24 Analyzer","Choose an IAF file first.");return
        folder=filedialog.askdirectory(title="Choose a folder for the n24 test files")
        if not folder:return
        try:
            made=make_test_set(source,folder,float(self.delta.get()));self.status.set(f"Created {len(made)} test IAF files in {folder}")
            messagebox.showinfo("Test set created",f"Created {len(made)} files. Each file changes n24 on one bone only.")
        except Exception as e:messagebox.showerror("IAF n24 Analyzer",str(e))

