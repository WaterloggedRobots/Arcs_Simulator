"""Follows the object you click (or drag a box around) with any webcam. Type how far it is; when the arm carries the
camera, the script sees the object from several places and works the distance out better by itself.
"""
from tracking.base import standalone
from tracking.clicks import ClickTrack

inputs = {
    "Distance (m)": 1.0,             # how far the object is when it is clicked
}

# the picture's field of view in degrees, from the camera's data sheet; VFOV follows HFOV
HFOV, VFOV = 70, 43

# read by the app; a target is [x px, y px, depth m]
primary_target, targets, target_space, target_time, last_error, ask = None, [], "pixel", None, "", None

_track = ClickTrack("webcam", globals())
get_frame, set_target, set_box, close = _track.get_frame, _track.set_target, _track.set_box, _track.close

if __name__ == "__main__":
    standalone(globals())
