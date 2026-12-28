"""Follows faces with an Orbbec Gemini 330 (335, 336...; also Gemini 2, Femto, Astra), distance from its depth picture.
Click a face to follow that one.
"""
from tracking.base import standalone
from tracking.faces import FaceTrack

inputs = {}

# read by the app
primary_target, targets, target_space, last_error, ask = None, [], "camera", "", None

_track = FaceTrack("orbbec", globals())
get_frame, set_target, set_box, close = _track.get_frame, _track.set_target, _track.set_box, _track.close

if __name__ == "__main__":
    standalone(globals())
