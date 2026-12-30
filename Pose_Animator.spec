# -*- mode: python ; coding: utf-8 -*-
# Pose Animator FINAL standalone Windows build.
# Built with Python 3.12 because MediaPipe 0.10.21 does not provide a
# compatible wheel for Python 3.13.  The batch builder creates an isolated
# Python 3.12 environment automatically.

from pathlib import Path
from PyInstaller.utils.hooks import collect_all, collect_submodules

mp_datas, mp_binaries, mp_hidden = collect_all('mediapipe')
dnd_datas, dnd_binaries, dnd_hidden = collect_all('tkinterdnd2')
# Optional RTMPose refinement (Photo to Pose). Skipped cleanly if not installed.
rtm_datas, rtm_binaries, rtm_hidden = [], [], []
for _pkg in ('rtmlib', 'onnxruntime'):
    try:
        _d, _b, _h = collect_all(_pkg)
        rtm_datas += _d; rtm_binaries += _b; rtm_hidden += _h
    except Exception as _error:
        print('Pose Animator spec: optional package not bundled:', _pkg, _error)
# MediaPipe loads many modules dynamically. Collect the complete package,
# including Tasks, Solutions and generated framework modules.
mp_hidden += collect_submodules('mediapipe')
mp_hidden = list(dict.fromkeys(mp_hidden))

hiddenimports = [
    'rtm_detector', 'iaf_n24_analyzer',
    'pose_photo_to_iaf', 'photo_multiview_ui', 'photo_multiview', 'photo_fit', 'photo_session', 'photo_slots',
    'PIL', 'PIL.Image', 'PIL.ImageTk',
    'numpy',
    'google.protobuf',
    'absl',
] + mp_hidden + dnd_hidden + rtm_hidden

import os
# IMVU's own files are bundled only if present locally; they are not part of this repository.
datas = [(f, '.') for f in ('Female04 (poses).glb',) if os.path.exists(f)]
if os.path.isdir('skeleton'): datas.append(('skeleton', 'skeleton'))
datas += mp_datas + dnd_datas + rtm_datas
model = Path('pose_landmarker_full.task')
if model.exists():
    datas.append((str(model), '.'))

a = Analysis(
    ['pose_animator.py'],
    pathex=[],
    binaries=mp_binaries+dnd_binaries+rtm_binaries,
    datas=datas,
    hiddenimports=hiddenimports,
    hookspath=[],
    hooksconfig={},
    runtime_hooks=[],
    excludes=[],
    noarchive=False,
    optimize=0,
)
pyz = PYZ(a.pure)

exe = EXE(
    pyz,
    a.scripts,
    a.binaries,
    a.datas,
    [],
    name='Pose Animator',
    debug=False,
    bootloader_ignore_signals=False,
    strip=False,
    upx=True,
    upx_exclude=[],
    runtime_tmpdir=None,
    console=False,
    disable_windowed_traceback=False,
    argv_emulation=False,
    target_arch=None,
    codesign_identity=None,
    entitlements_file=None,
)
