"""Follows faces with an Intel RealSense D435i (other D400 cameras open too), distance from its depth picture.
Click a face to follow that one.
"""
from tracking.base import standalone
from tracking.faces import FaceTrack

inputs = {}

# the D435i's field of view in degrees (colour picture, 16:9; data sheet), until the open camera tells its own
HFOV, VFOV = 69.4, 42.5

# read by the app; a target is [x px, y px, depth m]
primary_target, targets, target_space, target_time, last_error, ask = None, [], "pixel", None, "", None

_track = FaceTrack("realsense", globals())
get_frame, set_target, set_box, close = _track.get_frame, _track.set_target, _track.set_box, _track.close

if __name__ == "__main__":
    standalone(globals())
