# Photo to Pose 3.3

Open it from the Animator: Tools > Photo to Pose (or the Photo to Pose button). It is part of the same program.

Optional: if "RTMPose refine" appears next to Detect pose, joint positions are refined with RTMPose while MediaPipe still supplies depth. Install it once with install_pose_detector.bat. The first use downloads its model; if anything fails, MediaPipe's result is used.

1. Choose Single mode or Multiple mode on the top row.
2. Upload a photo, or fill Front / Back / Left / Right.
3. Detect each photo. For multiple photos, click Fit all views.
4. Check 3D preview, then Save pose IAF and open it in Animator.

Mirror pose swaps the actual left/right pose in 3D preview and the exported IAF. Turn it off to return to the original. The photo overlay stays original for checking the fit. The toggle is saved with your photo set.

The 3D preview opens facing Front. Front, Back, Left and Right buttons and visible angle values let you choose the view directly.

Edit points opens additional correction tools. You can drag detected points without opening this panel. It also contains photo selection/removal, manual point placement, excluding views, and correcting reversed detection labels. These detection corrections are separate from Mirror pose.

Camera directions are assigned by the upload slots. The front/yaw/elevation/roll and camera-file controls have been removed. Previously saved photo-set camera data remains intact when loaded. New uploads use the named preset directions.

Use the SAME unchanged pose in each view. Single-photo depth is estimated. Real photos with strong perspective may fit poorly with the preset camera directions. Detailed fit errors are available in Help. Fingers and hidden twist still need manual posing.

Feet to floor places the lowest foot/toe on the floor when saving; leave it off when the feet are elevated on furniture.

For drag-and-drop, run install_photo_drag_drop.bat once, then restart. Upload buttons work without it. If detection is missing, run install_pose_detector.bat and reopen.

Save photo set keeps corrections, settings and paths to your images. Keep those images in the same folder arrangement. IAF keeps the resulting avatar pose.

Demo: Load photo set → examples/Multi_view_demo/Demo_photo_set.json → Fit all views → 3D preview. It is a synthetic reconstruction example, not a real-photo accuracy benchmark.

Validation: 151 targeted automated checks passed, including reversible full-pose mirroring, left/right leg swapping, IAF export, and retaining the mirror setting in photo sets. Live Windows layout and interaction remain unverified in this development environment.
