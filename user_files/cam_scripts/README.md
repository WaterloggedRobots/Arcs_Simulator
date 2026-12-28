# Camera scripts

Scripts for a Camera object with *Use OpenCV script* ticked. Everything ending in `.py` here is in its *Script* list.

"Face track ..." and "Click track ..." are the app's own and are updated by `build.bat` when newer ones come, together with
the `tracking/` folder they share. To change one, save it under another name. The app's README says what they do.

## Writing a script

```python
inputs = {"Distance (m)": 1.0, "Colour": "red"}    # fields in the Camera component, with their defaults
primary_target = None                              # [x, y, z] or None
targets = []                                       # more of them
target_space = "world"                             # or "camera": metres, x right, y down, z forward
app = None                                         # filled by the app

def get_frame():                                   # called over and over; returns the picture (BGR) or None
    ...
def set_target(u, v): ...                          # a click in the picture (the last one comes again every time)
def set_box(x0, y0, x1, y1): ...                   # a dragged box
def close(): ...                                   # let go of the camera
```

Only `get_frame` is needed. More names the app reads: `last_error` (a text shown under the script). It sets `camera_index`
(Device, -1 = Auto; also in `ARCS_CAM_INDEX` while the script loads). A changed script is loaded again on its own.

**inputs**: what is typed comes into the same dict: `12` is a number, `cup` a text, `'12'` a text, `[1, 2]` a list. An empty
field has the default. The script may change a value; the field follows. `ask = "Distance (m)"` (or a list of names) opens
those fields in a pop-up once.

**app**: a new dict about 30 times a second.

| | |
|---|---|
| `time` | when this was so, as `time.time()` |
| `camera` | the Camera object's place: 4 x 4 matrix from the camera's frame (z forward, y down) to the world, metres |
| `camera_moving` | it moved in the last quarter of a second |
| `sim`, `real` | `{"joints": [six angles in rad], "moving": True}`; `real` is None without the robot |
| `playing`, `playhead` | whether something plays, and the time on the timeline in seconds |

A point `p` in the camera's frame is at `m[:3, :3] @ p + m[:3, 3]` in the world, with `m = np.array(app["camera"])`.
