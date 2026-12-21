# Camera scripts

OpenCV / RealSense scripts you attach to a Camera object from the GUI are copied here.
Examples to start from are in `docs/examples/cam_scripts/`.

Scripts can set `primary_target = [x, y, z]` and `targets = [[x, y, z], ...]` (pixel x, pixel y, depth in metres by default; see "Script targets" in the main README). They show in the 3D view and in the Tracked Points list.

Clicking the camera pane calls the script's `set_target(u, v)`; dragging a rectangle calls `set_box(x0, y0, x1, y1)` (image pixels). `docs/examples/cam_scripts/orbbec_box_track.py` tracks the boxed object with an Orbbec depth camera and publishes it as the primary target.

The camera runs the copy here, not the example it came from: attach the example again (or copy it over) after it is updated. A changed script is reloaded on its own (its `close()` runs first, if it has one).

`orbbec_face_track.py` (with `face_detection_yunet_2023mar.onnx` beside it) follows human faces with an Orbbec Gemini 335 (or another Orbbec depth camera): the followed face is the primary target, the others are targets, and a click on a face follows that one. Choose the camera with Device on the Camera object (Auto = the Orbbec); the script gets it as `camera_index`. Needs `pip install pyorbbecsdk2`. `paths/Face track home.arcspath` uses it.
