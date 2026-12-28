"""Follows faces with any webcam. The distance is worked out from the face's size: type "Real distance (m)" once
while you stand at a known distance to make it exact. Click a face to follow that one.
"""
from tracking.base import standalone
from tracking.faces import FaceTrack

inputs = {
    "Field of view (deg)": 70,       # how wide the picture is, from the camera's data sheet
    "Face width (cm)": 16,           # its distance comes from its size in the picture
    "Real distance (m)": None,       # type how far the face is now: the face width above is worked out from it
}

# read by the app
primary_target, targets, target_space, last_error, ask = None, [], "camera", "", None

_track = FaceTrack("webcam", globals())
get_frame, set_target, set_box, close = _track.get_frame, _track.set_target, _track.set_box, _track.close

if __name__ == "__main__":
    standalone(globals())
