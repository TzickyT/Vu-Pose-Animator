# Always-on joint dragging — 1.23.4

Extract the full ZIP and run run_windows.bat.

Dragging is enabled from startup. Click and drag a joint, or drag elsewhere to rotate the selected joint.
Free joints unchecked: only that joint's permitted axes rotate.
Free joints checked: full trackball rotation. Drag across the joint to turn; circle around it to twist.
The Free drag and Off buttons have been removed.
X/Y/Z buttons select a precise axis for one drag. Releasing returns to normal dragging.
Escape clears an axis choice; dragging stays enabled.
Save bone key stores the resulting pose on the timeline. One drag is one undo step.

130 automated checks passed. Live Windows interaction and layout have not been verified here.

Full-range update: straight dragging continues outside the old trackball radius. Angles follow the nearest equivalent representation through +/-90 degrees. At +/-180 degrees they wrap to the other end, allowing continued rotation. Circular dragging still twists.
