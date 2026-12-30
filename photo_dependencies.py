"""Offer to install Photo to Pose dependencies in the running Python."""
import importlib.util
import subprocess
import sys
from pathlib import Path
from tkinter import messagebox


def ensure_photo_dependencies(parent):
    missing = [name for name in ("numpy", "PIL", "mediapipe")
               if importlib.util.find_spec(name) is None]
    if not missing:
        return True
    if getattr(sys, "frozen", False):
        messagebox.showerror("Photo to Pose", "This build is missing photo dependencies. Rebuild the executable with build_windows_exe.bat.", parent=parent)
        return False
    requirements = Path(__file__).with_name("requirements.txt")
    if not messagebox.askyesno(
        "Set up Photo to Pose",
        "Photo to Pose needs additional Python packages. Install them now?\n\n"
        "An internet connection is required. Restart Pose Animator after installation.",
        parent=parent):
        return False
    try:
        flags = getattr(subprocess, "CREATE_NEW_CONSOLE", 0)
        process = subprocess.Popen([sys.executable, "-m", "pip", "install", "-r", str(requirements)],
                                   creationflags=flags)
    except OSError as error:
        messagebox.showerror("Photo to Pose", str(error), parent=parent)
        return False

    def check():
        result = process.poll()
        if result is None:
            parent.after(1000, check)
        elif result == 0:
            messagebox.showinfo("Photo to Pose", "Installation finished. Close and reopen Pose Animator, then select Photo to Pose.", parent=parent)
        else:
            messagebox.showerror("Photo to Pose", "Installation failed. Check the pip output and run install_dependencies.bat to retry.", parent=parent)
    parent.after(1000, check)
    return False
