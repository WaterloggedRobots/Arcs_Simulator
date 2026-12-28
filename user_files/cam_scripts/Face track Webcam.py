"""Follows faces with any webcam. The distance is worked out from the face's size: type "Real distance (m)" once
while you stand at a known distance to make it exact. Click a face to follow that one.
"""
from tracking.base import standalone
from tracking.faces import FaceTrack

inputs = {
    "Face width (cm)": 16,           # its distance comes from its size in the picture
    "Real distance (m)": None,       # type how far the face is now: the face width above is worked out from it
}

# the picture's field of view in degrees, from the camera's data sheet; VFOV follows HFOV
HFOV, VFOV = 70, 43

# read by the app; a target is [x px, y px, depth m]
primary_target, targets, target_space, target_time, last_error, ask = None, [], "pixel", None, "", None

_track = FaceTrack("webcam", globals())
get_frame, set_target, set_box, close = _track.get_frame, _track.set_target, _track.set_box, _track.close

if __name__ == "__main__":
    standalone(globals())
