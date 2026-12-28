"""Follows the object you click (or drag a box around) with an Orbbec Gemini 330 (335, 336...; also Gemini 2, Femto,
Astra), distance from its depth picture.
"""
from tracking.base import standalone
from tracking.clicks import ClickTrack

inputs = {}

# read by the app
primary_target, targets, target_space, last_error, ask = None, [], "camera", "", None

_track = ClickTrack("orbbec", globals())
get_frame, set_target, set_box, close = _track.get_frame, _track.set_target, _track.set_box, _track.close

if __name__ == "__main__":
    standalone(globals())
