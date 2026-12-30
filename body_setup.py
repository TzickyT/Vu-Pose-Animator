"""First-start setup for a locally supplied Female04 avatar model."""
import shutil
import sys
import tkinter as tk
import webbrowser
from pathlib import Path
from tkinter import filedialog, messagebox

MODEL_NAME = "Female04 (poses).glb"
STARTER_URL = "https://static-akm.imvu.com/imvufiles/blender/Blender-Avatar-Files.zip"
INFO_URL = "https://create.imvu.com/articles/classic/animation-blender-avatar-files/"


def target_path():
    base = Path(sys.executable).parent if getattr(sys, "frozen", False) else Path(__file__).resolve().parent
    return base / MODEL_NAME


def install(source, target=None):
    from glb_model import GLBModel
    source, target = Path(source), Path(target or target_path())
    GLBModel(source)
    if source.resolve() == target.resolve():
        return target
    target.parent.mkdir(parents=True, exist_ok=True)
    temp = target.with_suffix(".tmp")
    try:
        shutil.copyfile(source, temp)
        temp.replace(target)
    finally:
        temp.unlink(missing_ok=True)
    return target


def ensure_body():
    if target_path().is_file():
        return True
    root = tk.Tk()
    root.title("Pose Animator - avatar body setup")
    root.resizable(False, False)
    done = {"continue": False}
    tk.Label(root, justify="left", padx=20, pady=16, wraplength=420,
             text="Add the Female04 avatar body to see the full model.\n\n"
                  "1. Download IMVU's Blender pose starter files or obtain a compatible Female04 GLB.\n"
                  "The starter ZIP contains Blender files. It is not a ready-to-use GLB.\n"
                  "2. If you already have the compatible GLB, choose it below to save it here.").pack()

    def choose():
        chosen = filedialog.askopenfilename(parent=root, title="Choose Female04 avatar model",
                                             filetypes=[("GLB avatar model", "*.glb")])
        if not chosen:
            return
        try:
            install(chosen)
        except Exception as error:
            messagebox.showerror("Could not add avatar", str(error), parent=root)
            return
        done["continue"] = True
        root.destroy()

    def skip():
        done["continue"] = True
        root.destroy()

    row = tk.Frame(root, pady=14)
    row.pack()
    tk.Button(row, text="Download Blender ZIP", command=lambda: webbrowser.open(STARTER_URL)).pack(side="left", padx=5)
    tk.Button(row, text="Choose GLB...", command=choose).pack(side="left", padx=5)
    tk.Button(row, text="Skip for now", command=skip).pack(side="left", padx=5)
    tk.Button(root, text="IMVU download instructions", command=lambda: webbrowser.open(INFO_URL)).pack(pady=(0, 12))
    root.mainloop()
    return done["continue"]
