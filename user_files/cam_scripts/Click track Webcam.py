"""Follows the object you click (or drag a box around) with any webcam. Type how far it is; when the arm carries the
camera, the script sees the object from several places and works the distance out better by itself.
"""
from tracking.base import standalone
from tracking.clicks import ClickTrack

inputs = {
    "Distance (m)": 1.0,             # how far the object is when it is clicked
    "Field of view (deg)": 70,       # how wide the picture is, from the camera's data sheet
}

# read by the app
primary_target, targets, target_space, last_error, ask = None, [], "camera", "", None

_track = ClickTrack("webcam", globals())
get_frame, set_target, set_box, close = _track.get_frame, _track.set_target, _track.set_box, _track.close

if __name__ == "__main__":
    standalone(globals())
