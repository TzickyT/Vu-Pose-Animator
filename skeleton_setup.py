"""First-start window that helps the person add IMVU's skeleton file."""
import shutil
import sys
import tkinter as tk
import webbrowser
import zipfile
from pathlib import Path
from tkinter import filedialog, messagebox

import skeleton_data as sd

URL = "https://create.imvu.com/?p=170"


def target_path():
    base = Path(sys.executable).parent if getattr(sys, "frozen", False) else Path(__file__).resolve().parent
    return base / "skeleton" / sd.SKELETON_FILENAME


def have_skeleton():
    if target_path().is_file():
        return True
    return any(p.is_file() for p in sd.candidate_paths())


def install(source, target=None):
    """Check the chosen .xsf or IMVU .zip, then copy the skeleton into place."""
    source, target = Path(source), Path(target or target_path())
    target.parent.mkdir(parents=True, exist_ok=True)
    temp = target.with_suffix(".tmp")
    try:
        if source.suffix.lower() == ".zip":
            with zipfile.ZipFile(source) as archive:
                names = [n for n in archive.namelist() if Path(n).name.lower() == sd.SKELETON_FILENAME.lower()]
                if not names:
                    raise ValueError(f"{sd.SKELETON_FILENAME} is not in this ZIP. Try another IMVU ZIP.")
                temp.write_bytes(archive.read(names[0]))
        else:
            shutil.copyfile(source, temp)
        if len(sd.parse_skeleton_file(temp)) != sd.EXPECTED_BONES:
            raise ValueError(f"This is not the {sd.EXPECTED_BONES}-bone IMVU avatar skeleton.")
        temp.replace(target)
    finally:
        temp.unlink(missing_ok=True)
    return target


def ensure_skeleton():
    """Return True once the skeleton is available, False if the window was closed."""
    if have_skeleton():
        return True
    done = {"ok": False}
    root = tk.Tk()
    root.title("Pose Animator - one file needed")
    root.resizable(False, False)
    text = (f"Pose Animator needs IMVU's avatar skeleton file:\n{sd.SKELETON_FILENAME}\n\n"
            "1. Open IMVU's download page and download one of the avatar ZIP files.\n"
            "2. Click 'Choose file' and select the ZIP or the .xsf file.")
    tk.Label(root, text=text, justify="left", padx=20, pady=16).pack()
    link = tk.Label(root, text=URL, fg="blue", cursor="hand2")
    link.pack()
    link.bind("<Button-1>", lambda _event: webbrowser.open(URL))

    def choose():
        chosen = filedialog.askopenfilename(
            parent=root, title="Choose the IMVU skeleton or ZIP",
            filetypes=[("IMVU skeleton or ZIP", "*.xsf *.zip"), ("All files", "*.*")])
        if not chosen:
            return
        try:
            install(chosen)
        except Exception as error:
            messagebox.showerror("That file did not work", str(error), parent=root)
            return
        done["ok"] = True
        root.destroy()

    row = tk.Frame(root, pady=14)
    row.pack()
    tk.Button(row, text="Open download page", command=lambda: webbrowser.open(URL)).pack(side="left", padx=5)
    tk.Button(row, text="Choose file...", command=choose).pack(side="left", padx=5)
    tk.Button(row, text="Close", command=root.destroy).pack(side="left", padx=5)
    root.mainloop()
    return done["ok"]
