# Pose Animator — full source and body preview

This package contains the editable Python source, Windows launch and build scripts,
tests, and the local Female04 body preview. Extract the entire ZIP, install Python
3.12 with the Python launcher, then double-click `run.bat`.
The body is shown by default. The skeleton can still be enabled in the viewer.
On first launch, setup asks for the skeleton and then the body GLB if missing.
Choose your own compatible GLB in the second window to install it automatically.
For Photo to Pose and other optional features, run `install_dependencies.bat` first.

The custom `Female04 (poses).glb` preview is included in both packages.
The `.gitignore` excludes the IMVU skeleton from Git. The local package includes
it for local use. The GitHub package asks users to install the skeleton on first
launch. Check that you have permission to publish any underlying third-party
mesh data included in your custom GLB.
GitHub web uploads do not automatically apply `.gitignore`.

---

## Features

- Select and rotate bones with the mouse, sliders or numeric fields
- Per-bone keyframes, timeline playback, undo/redo
- Group posing for up to 10 avatars
- Load IMVU `XMF` meshes, `XSF` skeletons, `XAF` animations, `XPF` morphs
- Export `XAF`, `XPF`, `IAF`, and couple-pose `XSF` / floor `XMF`
- Photo to Pose (MediaPipe, optional RTMPose refinement) with single or multi-view input
- Save and reopen projects as `.poseanim.json`

See `PHOTO_POSE_GUIDE.md` for Photo to Pose and `FREE_DRAG.md` for drag controls.

## Couple-pose export

`couple_export.py` writes a skeleton with Catcher / Handle / Pitcher / Seat nodes for two avatars and a flat floor
mesh, using the public Cal3D XML layout. The default node offsets are neutral and have not been verified inside IMVU;
adjust `CoupleLayout` if avatars land in the wrong place.

## Tests

With the skeleton file in place:

    python -m unittest discover -p "test_*.py"

## Optional Windows EXE

Run `build_windows_exe.bat`. It bundles the skeleton folder and the GLB if they are present on your machine.
Do not publish an EXE that contains IMVU's files.

## License and credits

Add your own license here. The pose-detection model `pose_landmarker_full.task` is Google MediaPipe's
(Apache-2.0); keep its attribution if you redistribute it.

## Credits

This is an upgrade from the Deliverance sticker program.
