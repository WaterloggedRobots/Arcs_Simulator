"""Follows the object you click (or drag a box around) with an Orbbec Gemini 335 (others open too: 330 series, Gemini 2, Femto,
Astra), distance from its depth picture.
"""
from tracking.base import standalone
from tracking.clicks import ClickTrack

inputs = {}

# the Gemini 335's field of view in degrees (colour picture, 16:9; data sheet), until the open camera tells its own
HFOV, VFOV = 86, 55

# read by the app; a target is [x px, y px, depth m]
primary_target, targets, target_space, target_time, last_error, ask = None, [], "pixel", None, "", None

_track = ClickTrack("orbbec", globals())
get_frame, set_target, set_box, close = _track.get_frame, _track.set_target, _track.set_box, _track.close

if __name__ == "__main__":
    standalone(globals())
