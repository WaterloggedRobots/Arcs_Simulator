# OpenCV camera script: follow human faces with an Orbbec Gemini 335 (any
# Orbbec depth camera that pyorbbecsdk opens: Gemini 2 / 330 series, Femto, Astra).
# Attach on a Camera object: Type = OpenCV, Script = this file.
#
# Every frame the faces are found (OpenCV YuNet, else a Haar cascade) and each
# is placed in 3D from the depth image. The face followed is the primary target
# (the big red sphere, "Primary target" in Look At); the others are listed as
# plain targets. The face followed stays the same face while it is in view;
# when it is lost for LOST_AFTER_S the biggest face in view takes over. Click a
# face in the camera pane to follow that one instead; a click away from every
# face goes back to "biggest face".
#
# Position: the median depth over the middle of the face box, turned into
# metres in the camera frame (x right, y down, z forward) with the colour
# camera's own intrinsics, so the Camera object's hfov / vfov don't matter.
# The Camera object must sit where the Orbbec's colour lens is (pose it in the
# scene): the target is placed from its pose. Without depth the distance is
# guessed from the face's size (FACE_WIDTH_M), so it still aims well.
#
# Needs: pip install pyorbbecsdk2 opencv-python numpy
# (Orbbec SDK v2 on PyPI is "pyorbbecsdk2", imported as pyorbbecsdk.)
# The YuNet model (face_detection_yunet_2023mar.onnx, 230 KB) is looked for
# next to this script and downloaded there once if missing; without it (or
# with an OpenCV older than 4.8) the Haar cascade that ships with OpenCV is used.
#
# Orbbec cameras open with OpenCV's own Orbbec backend first (CAP_OBSENSOR,
# OpenCV 4.10+, no SDK needed), then pyorbbecsdk if that fails (USE_ORBBEC_SDK).
#
# Which camera: pick it on the Camera object (Properties > Device, the cameras
# Windows lists, or type its number in Index). The script gets that number:
#   - an Orbbec / Gemini device: opened with pyorbbecsdk (colour + depth); with
#     several Orbbecs, the nth Orbbec in the list is the nth the SDK finds;
#   - any other device: opened as a webcam (colour only, distance from the
#     face size), with the same numbering as the list (DirectShow on Windows).
# Device "Auto" (Index -1): the Orbbec through pyorbbecsdk, else the first
# camera whose name says Orbbec / Gemini, else camera 0. The camera pane shows
# which one is open; the console lists them all when the script starts.
# Without pyorbbecsdk an Orbbec is opened with OpenCV's own Orbbec backend
# (CAP_OBSENSOR, OpenCV 4.10+: colour + depth), else as a plain webcam (colour
# only; formats are tried until one gives a picture that isn't black).
#
# Standalone (no sandbox):  python orbbec_face_track.py   (click a face, q quits)

import os
import sys
import time

import numpy as np

# --- settings ---------------------------------------------------------------
COLOR_SIZE = (1280, 720)     # wanted colour resolution (the nearest the camera has)
FPS = 30
DETECT_WIDTH = 640           # faces are found in a copy scaled to this width (speed)
SCORE_MIN = 0.7              # YuNet confidence needed
MIN_FACE_PX = 24             # smaller faces (in the full image) are ignored
DEPTH_CORE = 0.5             # depth from the middle 50 % of the face box
DEPTH_RANGE_M = (0.2, 6.0)   # depth readings outside this are ignored
FACE_WIDTH_M = 0.16          # face width used to guess the distance without depth
STICK_PX = 0.6               # the followed face may move this many face widths a frame
NO_FRAME_S = 2.0             # this long without a frame: show why in the pane
LOST_AFTER_S = 0.7           # the followed face missing this long: pick again
CLICK_PICK_PX = 40           # a click this close to a face box picks that face
WEBCAM_INDEX = -1            # standalone runs: camera number in the list, -1 = auto
ORBBEC_NAMES = ("orbbec", "gemini", "femto", "astra")   # names that mean an Orbbec device
USE_ORBBEC_SDK = True        # fall back to pyorbbecsdk when OpenCV's Orbbec backend can't open the camera
SDK_CALLBACK = False         # pyorbbecsdk frames by callback (False: wait_for_frames in the reader thread)
SCRIPT_VERSION = "2026-12-21 e (OpenCV Orbbec backend first)"
YUNET_FILE = "face_detection_yunet_2023mar.onnx"
YUNET_URL = ("https://github.com/opencv/opencv_zoo/raw/main/models/"
             "face_detection_yunet/face_detection_yunet_2023mar.onnx")

# --- read by the sandbox ----------------------------------------------------
primary_target = None        # [x, y, z] of the face followed (see target_space)
targets = []                 # the other faces
target_space = "pixel"       # "camera" once the intrinsics are known
last_error = ""

print("orbbec_face_track.py version " + SCRIPT_VERSION)

# The camera picked on the Camera object (set by the sandbox; -1 = auto).
try:
    camera_index = int(os.environ.get("ARCS_CAM_INDEX", "-1"))
except ValueError:
    camera_index = -1

# --- state ------------------------------------------------------------------
_device = ""                 # "1: Orbbec Gemini 335 RGB (pyorbbecsdk)", shown in the pane
_got_at = time.time()        # last frame received
_why = ""                    # why there is no frame (shown on the card)
_empty_n = 0                 # SDK frame sets in a row without a colour frame
_names = None                # Windows' camera names, listed once
_opener = None               # the thread that opens the camera and then reads it (it alone touches the device)
_stop_cap = False            # asks that thread to stop
_lock = None                 # guards _latest
_latest = None               # newest (bgr, depth_m) read, for the script's main thread
_latest_n = 0                # frames read so far
_taken_n = 0                 # frames the main thread has taken
_rstep = ""                  # what the reader is doing (shown when frames stop)
_sdk_frames = None           # newest frame set from the Orbbec SDK's callback
_sdk_n = 0                   # frame sets the callback has delivered
_sdk_mode = ""               # "callback" | "wait"
_open_step = ""              # what it is doing now
_dark = ""                   # note drawn when the picture is all black
_pipe = None
_align = None
_cap = None
_mode = None                 # "orbbec" | "webcam"
_intr = None                 # (fx, fy, cx, cy) of the colour image
_fail_n = 0
_fail_at = 0.0               # last failed open: retried after RETRY_S
RETRY_S = 2.0
_det = None                  # (kind, detector): ("yunet", FaceDetectorYN) | ("haar", CascadeClassifier)
_det_size = None
_follow = None               # (cx, cy, w) of the face followed, full-image pixels
_follow_at = 0.0
_pick = None                 # (u, v) a click waiting to pick a face
_last_click = None
_faces = []                  # [(x, y, w, h, score, z or None)]
_status = "looking for faces"


# ---------------------------------------------------------------------------
# called by the sandbox
# ---------------------------------------------------------------------------
def set_target(u, v):
    """A click in the camera pane picks the face there. The sandbox repeats the
    last click on every frame: only a new click counts."""
    global _pick, _last_click
    u, v = float(u), float(v)
    if _last_click is not None and abs(u - _last_click[0]) < 0.5 and abs(v - _last_click[1]) < 0.5:
        return
    _last_click = (u, v)
    _pick = (u, v)


def set_box(x0, y0, x1, y1):
    """A dragged box picks the face nearest its centre."""
    set_target((float(x0) + float(x1)) / 2.0, (float(y0) + float(y1)) / 2.0)


def clear_target():
    global _follow, _pick, _last_click, primary_target
    _follow, _pick, _last_click, primary_target = None, None, None, None


def get_frame():
    """BGR frame for the camera pane; updates primary_target and targets.
    Without a frame for NO_FRAME_S, a grey card saying why (never a silent black pane)."""
    global last_error, _got_at
    grabbed = _grab()
    now = time.time()
    if grabbed is None:
        if now - _got_at < NO_FRAME_S and not _open_step:
            return None
        return _card()
    _got_at = now
    _ms("frame taken")
    bgr, depth_m = grabbed
    global _dark
    _dark = "black picture: pick the RGB entry, or install pyorbbecsdk2" if int(bgr.max()) < 12 else ""
    if not last_error.startswith("face detector"):
        last_error = ""
    try:
        _ms("finding faces")
        _track(bgr, depth_m)
    except Exception as e:
        last_error = "face tracking: %s" % e
    _ms("drawing")
    out = _draw(bgr)
    _ms("frame sent")
    return out


_ms_seen = set()


def _ms(step):
    """The main loop's steps, printed the first time each happens (a hang shows where in the console)."""
    if step not in _ms_seen:
        _ms_seen.add(step)
        print("face script: " + step)


# ---------------------------------------------------------------------------
# face detection
# ---------------------------------------------------------------------------
def _model_path():
    here = os.path.dirname(os.path.abspath(__file__))
    for p in (os.path.join(here, YUNET_FILE), os.path.join(here, "models", YUNET_FILE)):
        if os.path.isfile(p):
            return p
    dest = os.path.join(here, YUNET_FILE)
    try:
        import urllib.request
        print("face: downloading the YuNet model to", dest)
        tmp = dest + ".part"
        with urllib.request.urlopen(YUNET_URL, timeout=20) as r, open(tmp, "wb") as f:
            f.write(r.read())
        if os.path.getsize(tmp) > 100000:
            os.replace(tmp, dest)
            return dest
        os.remove(tmp)
    except Exception as e:
        print("face: YuNet download failed:", e)
    return None


def _detector():
    global _det, last_error
    if _det is not None:
        return _det
    import cv2
    if hasattr(cv2, "FaceDetectorYN"):
        p = _model_path()
        if p:
            # loaded in a helper thread: if it hangs (a DLL clash, a slow disk), the Haar cascade takes over
            import threading
            box = {}

            def load():
                try:
                    box["det"] = cv2.FaceDetectorYN.create(p, "", (320, 320), SCORE_MIN, 0.3, 50)
                except Exception as e:
                    box["err"] = e
            print("face: loading YuNet", p)
            t = threading.Thread(target=load, daemon=True)
            t.start()
            t.join(15.0)
            if "det" in box:
                _det = ("yunet", box["det"])
                print("face: YuNet ready")
                return _det
            print("face: YuNet %s" % ("failed to load: %s" % box["err"] if "err" in box else "took over 15 s to load"))
    xml = os.path.join(getattr(getattr(cv2, "data", None), "haarcascades", ""), "haarcascade_frontalface_default.xml")
    casc = cv2.CascadeClassifier(xml) if os.path.isfile(xml) else None
    if casc is None or casc.empty():
        last_error = "face detector: no YuNet model and no Haar cascade"
        _det = ("none", None)
    else:
        _det = ("haar", casc)
        print("face: Haar cascade (YuNet not available)")
    return _det


def _detect(bgr):
    """[(x, y, w, h, score)] in full-image pixels."""
    global _det_size
    import cv2
    kind, det = _detector()
    if det is None:
        return []
    h, w = bgr.shape[:2]
    s = min(1.0, DETECT_WIDTH / float(w))
    small = cv2.resize(bgr, (int(w * s), int(h * s))) if s < 1.0 else bgr
    sh, sw = small.shape[:2]
    out = []
    if kind == "yunet":
        if _det_size != (sw, sh):
            det.setInputSize((sw, sh))
            _det_size = (sw, sh)
        _n, faces = det.detect(small)
        for f in (faces if faces is not None else []):
            x, y, fw, fh, score = float(f[0]), float(f[1]), float(f[2]), float(f[3]), float(f[-1])
            out.append((x / s, y / s, fw / s, fh / s, score))
    else:
        gray = cv2.equalizeHist(cv2.cvtColor(small, cv2.COLOR_BGR2GRAY))
        for (x, y, fw, fh) in det.detectMultiScale(gray, 1.1, 5, minSize=(int(MIN_FACE_PX * s), int(MIN_FACE_PX * s))):
            out.append((x / s, y / s, fw / s, fh / s, 1.0))
    return [f for f in out if f[2] >= MIN_FACE_PX and f[3] >= MIN_FACE_PX]


# ---------------------------------------------------------------------------
# tracking
# ---------------------------------------------------------------------------
def _track(bgr, depth_m):
    global _faces, _follow, _follow_at, _pick, primary_target, targets, _status
    h, w = bgr.shape[:2]
    found = _detect(bgr)
    faces = []
    for (x, y, fw, fh, sc) in found:
        z = _box_depth(depth_m, (x, y, fw, fh), (w, h))
        faces.append((x, y, fw, fh, sc, z))
    _faces = faces
    now = time.time()
    centre = lambda f: (f[0] + f[2] / 2.0, f[1] + f[3] / 2.0)
    pick = None
    if _pick is not None:
        u, v = _pick
        _pick = None
        near = [f for f in faces if f[0] - CLICK_PICK_PX <= u <= f[0] + f[2] + CLICK_PICK_PX
                and f[1] - CLICK_PICK_PX <= v <= f[1] + f[3] + CLICK_PICK_PX]
        if near:
            pick = min(near, key=lambda f: (centre(f)[0] - u) ** 2 + (centre(f)[1] - v) ** 2)
        else:
            _follow = None  # clicked away from every face: back to the biggest face
    if pick is None and _follow is not None and faces:
        fx, fy, fw = _follow
        best = min(faces, key=lambda f: (centre(f)[0] - fx) ** 2 + (centre(f)[1] - fy) ** 2)
        cx, cy = centre(best)
        if ((cx - fx) ** 2 + (cy - fy) ** 2) ** 0.5 <= STICK_PX * max(fw, best[2]) + 20:
            pick = best
    if pick is None and (_follow is None or now - _follow_at > LOST_AFTER_S) and faces:
        pick = max(faces, key=lambda f: f[2] * f[3])
    if pick is not None:
        cx, cy = centre(pick)
        _follow, _follow_at = (cx, cy, pick[2]), now
    elif _follow is not None and now - _follow_at > LOST_AFTER_S:
        _follow = None
    if pick is None:
        primary_target = None  # the sandbox keeps aiming at the last place seen
        targets = [_to_target(f, w) for f in faces]
        _status = "looking for faces" if not faces else "%d face(s)" % len(faces)
        return
    primary_target = _to_target(pick, w)
    targets = [_to_target(f, w) for f in faces if f is not pick]
    _status = "following a face (%d in view)" % len(faces)


def _box_depth(depth_m, box, size):
    """Median valid depth (m) in the middle of the box, or None."""
    if depth_m is None:
        return None
    x, y, bw, bh = box
    w, h = size
    dh, dw = depth_m.shape[:2]
    sx, sy = dw / float(w), dh / float(h)  # depth may be another resolution
    m = (1.0 - DEPTH_CORE) / 2.0
    xa, xb = int((x + bw * m) * sx), int((x + bw * (1 - m)) * sx) + 1
    ya, yb = int((y + bh * m) * sy), int((y + bh * (1 - m)) * sy) + 1
    patch = depth_m[max(0, ya):min(dh, yb), max(0, xa):min(dw, xb)]
    vals = patch[(patch > DEPTH_RANGE_M[0]) & (patch < DEPTH_RANGE_M[1])]
    if vals.size < 5:
        return None
    return float(np.median(vals))


def _to_target(face, img_w):
    """[x, y, z] for the sandbox: metres in the camera frame when the colour
    intrinsics are known (z from depth, else from the face size), else
    [x_px, y_px, depth_m]."""
    global target_space
    x, y, fw, fh, _sc, z = face
    u, v = x + fw / 2.0, y + fh / 2.0
    if _intr is not None:
        fx, fy, cx, cy = _intr
        if z is None:
            z = FACE_WIDTH_M * fx / max(1.0, fw)
        target_space = "camera"
        return [(u - cx) * z / fx, (v - cy) * z / fy, z]
    if z is None:
        # no intrinsics either: guess from a ~70° wide lens
        z = FACE_WIDTH_M * (img_w / 1.4) / max(1.0, fw)
    target_space = "pixel"
    return [u, v, z]


def _sdk_installed():
    """Whether pyorbbecsdk is installed, without loading it (loading starts the SDK)."""
    import importlib.util
    return importlib.util.find_spec("pyorbbecsdk") is not None


def _have_sdk():
    try:
        import pyorbbecsdk  # noqa: F401
        return True
    except Exception:
        return False


def _card():
    """A grey 640x360 picture with the camera state, for the pane while no frame comes."""
    import cv2
    img = np.full((360, 640, 3), 48, np.uint8)
    lines = [("%s ..." % _open_step) if _open_step else "no picture from the camera for %.0f s" % (time.time() - _got_at),
             _device or "no camera open", last_error or _why or ("" if _open_step else "waiting for frames"),
             ("reader at: " + _rstep) if _rstep and not _open_step else "",
             "pyorbbecsdk: " + ("installed" if _sdk_installed() else "not installed"),
             "python: " + sys.executable]
    y = 60
    for ln in lines:
        for k in range(0, max(1, len(ln)), 58):
            cv2.putText(img, ln[k:k + 58], (16, y), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (235, 235, 235), 1, cv2.LINE_AA)
            y += 30
        y += 10
    return img


def _draw(bgr):
    import cv2
    vis = bgr.copy() if not bgr.flags.writeable else bgr
    fol = _follow
    for f in _faces:
        x, y, fw, fh, sc, z = f
        cx, cy = x + fw / 2.0, y + fh / 2.0
        is_pri = fol is not None and abs(cx - fol[0]) < 1 and abs(cy - fol[1]) < 1
        col = (0, 0, 255) if is_pri else (0, 220, 0)
        cv2.rectangle(vis, (int(x), int(y)), (int(x + fw), int(y + fh)), col, 3 if is_pri else 2)
        label = ("%.2f m" % z) if z is not None else "no depth"
        cv2.putText(vis, label, (int(x), max(12, int(y) - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.55, col, 2, cv2.LINE_AA)
        if is_pri:
            cv2.drawMarker(vis, (int(cx), int(cy)), col, cv2.MARKER_CROSS, 18, 2)
    txt = _dark or _status
    if primary_target is not None and not _dark:
        txt += "  z %.2f m" % float(primary_target[2])
    # Centred at the top: the camera pane crops the image's sides to fill the pane.
    (tw, _th), _b = cv2.getTextSize(txt, cv2.FONT_HERSHEY_SIMPLEX, 0.6, 1)
    org = (max(4, (vis.shape[1] - tw) // 2), 22)
    cv2.putText(vis, txt, org, cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 3, cv2.LINE_AA)
    cv2.putText(vis, txt, org, cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1, cv2.LINE_AA)
    if _device:
        (dw, _dh), _b = cv2.getTextSize(_device, cv2.FONT_HERSHEY_SIMPLEX, 0.5, 1)
        org = (max(4, (vis.shape[1] - dw) // 2), vis.shape[0] - 10)
        cv2.putText(vis, _device, org, cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(vis, _device, org, cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA)
    return vis


# ---------------------------------------------------------------------------
# camera (as orbbec_box_track.py)
# ---------------------------------------------------------------------------
def _close():
    global _pipe, _align, _cap, _mode
    try:
        if _pipe is not None:
            _pipe.stop()
    except Exception:
        pass
    try:
        if _cap is not None:
            _cap.release()
    except Exception:
        pass
    _pipe, _align, _cap, _mode = None, None, None, None


def close():
    """Release the camera (the sandbox calls it before reloading a changed script)."""
    global _stop_cap
    _stop_cap = True
    if _opener is not None and _opener.is_alive():
        _opener.join(1.5)
    _close()


def _any_format():
    from pyorbbecsdk import OBFormat
    return getattr(OBFormat, "UNKNOWN_FORMAT", getattr(OBFormat, "ANY", 0))


def _pick_profile(plist, width):
    """The profile nearest `width` at FPS, else the default."""
    try:
        return plist.get_video_stream_profile(width, 0, _any_format(), FPS)
    except Exception:
        pass
    return plist.get_default_video_stream_profile()


def _intrinsics(pipe, color_profile):
    """(fx, fy, cx, cy) of the colour stream, or None (SDK v2, then v1)."""
    try:
        i = color_profile.get_intrinsic()
        return float(i.fx), float(i.fy), float(i.cx), float(i.cy)
    except Exception:
        pass
    try:
        i = pipe.get_camera_param().rgb_intrinsic
        return float(i.fx), float(i.fy), float(i.cx), float(i.cy)
    except Exception:
        return None


def _device_names():
    """Windows' camera names in index order (DirectShow, as the app's Device list), [] elsewhere."""
    if os.name != "nt":
        return []
    try:
        from pygrabber.dshow_graph import FilterGraph
        return [str(n) for n in (FilterGraph().get_input_devices() or [])]
    except Exception:
        pass
    try:
        import re
        import subprocess
        r = subprocess.run(["ffmpeg", "-hide_banner", "-list_devices", "true", "-f", "dshow", "-i", "dummy"],
                           stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=8)
        return re.findall(r'"([^"]+)"\s*\(video\)', (r.stdout or b"").decode("utf-8", "replace"))
    except Exception:
        return []


def _is_orbbec(name):
    n = (name or "").lower()
    return any(k in n for k in ORBBEC_NAMES)


def _choose(names, have_sdk):
    """("orbbec", nth Orbbec, label) or ("webcam", index, label) for the camera picked."""
    idx = camera_index if camera_index is not None and camera_index >= 0 else WEBCAM_INDEX
    if idx is not None and idx >= 0:
        name = names[idx] if idx < len(names) else ""
        label = "%d: %s" % (idx, name or "camera %d" % idx)
        if _is_orbbec(name) and have_sdk:
            # each Orbbec lists several entries (RGB, Depth): the nth with this same name is the nth device
            nth = sum(1 for n in names[:idx] if n == name)
            return "orbbec", nth, label
        return "webcam", idx, label
    if have_sdk:
        return "orbbec", 0, "auto: Orbbec"
    orb = [i for i, n in enumerate(names) if _is_orbbec(n)]
    rgb = [i for i in orb if any(k in names[i].lower() for k in ("rgb", "color", "colour"))]
    i = (rgb or orb or [0])[0]
    return "webcam", i, "auto %d: %s" % (i, names[i] if i < len(names) else "camera %d" % i)


def _open_orbbec(nth=0):
    global _pipe, _align, _mode, _intr
    from pyorbbecsdk import Config, OBSensorType, Pipeline
    pipe = None
    if nth > 0:
        try:
            from pyorbbecsdk import Context
            devs = Context().query_devices()
            if nth < devs.get_count():
                pipe = Pipeline(devs.get_device_by_index(nth))
            else:
                print("orbbec: only %d Orbbec device(s), opening the first" % devs.get_count())
        except Exception as e:
            print("orbbec: device %d failed (%s), opening the first" % (nth, e))
    pipe = pipe or Pipeline()
    cfg = Config()
    cprof = _pick_profile(pipe.get_stream_profile_list(OBSensorType.COLOR_SENSOR), COLOR_SIZE[0])
    cfg.enable_stream(cprof)
    has_depth = False
    try:
        # Gemini 335: depth at 848x480 (its native), aligned to colour below
        cfg.enable_stream(_pick_profile(pipe.get_stream_profile_list(OBSensorType.DEPTH_SENSOR), 848))
        has_depth = True
    except Exception as e:
        print("orbbec: no depth stream:", e)
    align = None
    if has_depth:
        try:  # SDK v2: depth aligned to colour by a filter
            from pyorbbecsdk import AlignFilter, OBStreamType
            align = AlignFilter(align_to_stream=OBStreamType.COLOR_STREAM)
        except Exception:
            try:  # SDK v1: aligned in the pipeline
                from pyorbbecsdk import OBAlignMode
                cfg.set_align_mode(OBAlignMode.SW_MODE)
            except Exception:
                pass
    def on_frames(frames):
        # the SDK's own thread hands each frame set over: no blocking wait_for_frames
        global _sdk_frames, _sdk_n
        if frames is not None:
            _sdk_frames = frames
            _sdk_n += 1
    try:
        if not SDK_CALLBACK:
            raise TypeError
        pipe.start(cfg, on_frames)
        mode = "callback"
    except TypeError:
        pipe.start(cfg)
        mode = "wait"
    global _sdk_mode
    _sdk_mode = mode
    print("orbbec: streaming (%s)" % mode)
    _pipe, _align, _mode = pipe, align, "orbbec"
    _intr = _intrinsics(pipe, cprof)
    print("orbbec: started, intrinsics", _intr)


def _lit(f):
    """A real picture, not an empty / all-black one."""
    return f is not None and getattr(f, "size", 0) > 0 and int(f.max()) >= 12


def _first_lit(cap, tries=15, max_s=4.0):
    """The first non-black frame in `tries` reads or `max_s` (cameras start dark for a few frames), or None."""
    t0 = time.time()
    for _ in range(tries):
        ok, f = cap.read()
        if ok and _lit(f):
            return f
        if time.time() - t0 > max_s:
            break
    return None


def _open_obsensor(nth=0):
    """OpenCV's own Orbbec backend (no Orbbec SDK needed): colour + depth in mm, aligned to colour."""
    global _cap, _mode, _intr
    import cv2
    if not hasattr(cv2, "CAP_OBSENSOR"):
        raise RuntimeError("this OpenCV has no Orbbec backend")
    cap = cv2.VideoCapture(nth, cv2.CAP_OBSENSOR)
    if not cap.isOpened():
        cap.release()
        raise RuntimeError("OpenCV's Orbbec backend did not open device %d" % nth)
    t0 = time.time()
    while time.time() - t0 < 3.0:
        if cap.grab():
            ok, bgr = cap.retrieve(None, cv2.CAP_OBSENSOR_BGR_IMAGE)
            if ok and _lit(bgr):
                break
        time.sleep(0.02)
    else:
        cap.release()
        raise RuntimeError("OpenCV's Orbbec backend gave no colour picture")
    intr = None
    try:
        fx, fy = cap.get(cv2.CAP_PROP_OBSENSOR_INTRINSIC_FX), cap.get(cv2.CAP_PROP_OBSENSOR_INTRINSIC_FY)
        cx, cy = cap.get(cv2.CAP_PROP_OBSENSOR_INTRINSIC_CX), cap.get(cv2.CAP_PROP_OBSENSOR_INTRINSIC_CY)
        if fx > 1 and fy > 1:
            intr = (float(fx), float(fy), float(cx), float(cy))
    except Exception:
        pass
    _cap, _mode, _intr = cap, "obsensor", intr
    print("orbbec: OpenCV backend, intrinsics", intr)


def _open_webcam(index):
    """A plain camera, colour only. Tries formats until one gives a real (not black) picture:
    some devices (the Orbbec's RGB entry among them) send black frames in some formats."""
    global _cap, _mode, _intr
    import cv2
    backends = [cv2.CAP_DSHOW, cv2.CAP_MSMF] if os.name == "nt" else [cv2.CAP_ANY]
    trials = [("MJPG", COLOR_SIZE), ("YUY2", COLOR_SIZE), ("NV12", COLOR_SIZE), (None, (640, 480)), (None, None)]
    opened = False
    for be in backends:  # DirectShow first: the same numbering as the Device list
        for fourcc, size in trials:
            _step("trying camera %d: %s, %s, %s" % (index, "DirectShow" if be == getattr(cv2, "CAP_DSHOW", -1) else "Media Foundation" if be == getattr(cv2, "CAP_MSMF", -2) else "default",
                                                     fourcc or "default format", "%dx%d" % size if size else "default size"))
            cap = cv2.VideoCapture(index, be)
            if not cap.isOpened():
                cap.release()
                break  # this backend can't open it at all
            opened = True
            if fourcc:
                cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*fourcc))
            if size:
                cap.set(cv2.CAP_PROP_FRAME_WIDTH, size[0])
                cap.set(cv2.CAP_PROP_FRAME_HEIGHT, size[1])
            if _first_lit(cap) is not None:
                _cap, _mode, _intr = cap, "webcam", None
                print("webcam %d: picture with %s %s" % (index, fourcc or "default format", size or "default size"))
                return
            cap.release()
    if not opened:
        raise RuntimeError("no camera at index %d" % index)
    raise RuntimeError("camera %d opens but gives only black frames in every format" % index)


def _step(text):
    """What the camera opener is doing now (shown on the card, and in the console)."""
    global _open_step
    _open_step = text
    if text:
        print("camera: " + text)


def _ensure():
    """True while a camera is open and being read. One thread of its own opens the camera and then
    reads it (an SDK load, a driver or a read that waits can take seconds, and some SDKs want one
    thread for a device): the script's main thread only takes its newest frame, so the pane always
    answers, with the opener's progress or why frames stopped."""
    global _opener, _names, _lock, _stop_cap
    if _opener is not None and _opener.is_alive():
        if _mode is None:
            time.sleep(0.03)
        return _mode is not None
    if time.time() - _fail_at < RETRY_S:
        time.sleep(0.05)
        return False
    _detector()  # the face model first, before any camera SDK is loaded
    if _names is None:
        # listed here, in the script's main thread: the DirectShow list needs COM, set up for this thread
        _names = _device_names()
        print("cameras: " + (" | ".join("%d %s" % (i, n) for i, n in enumerate(_names)) or "(no list on this system)"))
    import threading
    _lock = _lock or threading.Lock()
    _stop_cap = False
    _opener = threading.Thread(target=_capture, args=(list(_names),), daemon=True)
    _opener.start()
    time.sleep(0.03)
    return False


def _rs(step):
    """The reader's current step (printed the first time, so a hang shows where in the app's console)."""
    global _rstep
    if step != _rstep and step not in _rsteps_seen:
        _rsteps_seen.add(step)
        print("camera reader: " + step)
    _rstep = step


_rsteps_seen = set()


def _capture(names):
    """Open the camera, then read it until close() or it stops giving frames (then it is opened again)."""
    global _latest, _latest_n, _fail_at, last_error
    _open_camera(names)
    if _mode is None:
        return
    try:
        while not _stop_cap and _mode is not None:
            r = _read_once()
            if r is None:
                time.sleep(0.005)
                continue
            with _lock:
                _latest = r
                _latest_n += 1
    except Exception as e:
        last_error = "camera read failed: %s" % e
        print(last_error)
        _fail_at = time.time()
    finally:
        _close()


def _open_camera(names):
    global last_error, _fail_n, _fail_at, _device
    try:
        idx = camera_index if camera_index is not None and camera_index >= 0 else WEBCAM_INDEX
        auto = idx is None or idx < 0
        kind, which, label = _choose(names, False)
        orbbec = _is_orbbec(label) or (auto and not names)
        opened = False
        if orbbec:
            # 1. OpenCV's own Orbbec backend: colour + depth, no SDK in the process
            nth = sum(1 for n in names[:which] if n == names[which]) if which < len(names) else 0
            try:
                _step("opening %s with OpenCV's Orbbec backend" % label)
                _open_obsensor(nth)
                _device = label + " (OpenCV Orbbec backend, depth)"
                opened = True
            except Exception as e:
                print("orbbec: %s" % e)
            # 2. the Orbbec SDK (pyorbbecsdk), if installed and allowed
            if not opened and USE_ORBBEC_SDK:
                _step("loading pyorbbecsdk")
                if _have_sdk():
                    try:
                        _step("opening %s with the Orbbec SDK" % label)
                        _open_orbbec(nth)
                        _device = label + " (Orbbec SDK, depth)"
                        opened = True
                    except Exception as e:
                        _close()
                        print("orbbec SDK: %s" % e)
            # 3. its RGB entry as a plain webcam (colour only)
            if not opened and "depth" in label.lower():
                rgb = [i for i, n in enumerate(names) if _is_orbbec(n) and any(k in n.lower() for k in ("rgb", "color", "colour"))]
                if rgb:
                    which, label = rgb[0], "%d: %s" % (rgb[0], names[rgb[0]])
        if not opened:
            _step("opening %s as a webcam" % label)
            _open_webcam(which)
            _device = label + " (colour only)"
        print("camera opened: " + _device)
        last_error = ""
        _fail_n = 0
        _step("")
    except Exception as e:
        _close()
        last_error = "camera start failed: %s" % e
        print(last_error)
        _fail_n += 1
        # trying every format takes a while: a camera that only gives black frames is tried again after 30 s
        _fail_at = time.time() + (28.0 if "black" in str(e) else 0.0)
        _step("")


def _color_to_bgr(frame):
    """An Orbbec colour frame as a BGR image (formats by name)."""
    import cv2
    w, h = frame.get_width(), frame.get_height()
    fmt = frame.get_format()
    name = str(getattr(fmt, "name", fmt)).split(".")[-1].upper()
    data = np.asanyarray(frame.get_data()).reshape(-1)
    n = data.size

    def img(ch):
        if n < w * h * ch:
            raise RuntimeError("colour frame %s: %d bytes for %dx%d" % (name, n, w, h))
        return data[:w * h * ch].reshape(h, w, ch) if ch > 1 else data[:w * h].reshape(h, w)

    if name == "RGB":
        return cv2.cvtColor(img(3), cv2.COLOR_RGB2BGR)
    if name == "BGR":
        return img(3).copy()
    if name == "BGRA":
        return cv2.cvtColor(img(4), cv2.COLOR_BGRA2BGR)
    if name == "RGBA":
        return cv2.cvtColor(img(4), cv2.COLOR_RGBA2BGR)
    if name in ("MJPG", "MJPEG"):
        out = cv2.imdecode(data, cv2.IMREAD_COLOR)
        if out is None:
            raise RuntimeError("colour frame: MJPG decode failed")
        return out
    if name in ("YUYV", "YUY2"):
        return cv2.cvtColor(img(2), cv2.COLOR_YUV2BGR_YUY2)
    if name == "UYVY":
        return cv2.cvtColor(img(2), cv2.COLOR_YUV2BGR_UYVY)
    if name in ("NV12", "NV21", "I420", "YV12"):
        code = {"NV12": cv2.COLOR_YUV2BGR_NV12, "NV21": cv2.COLOR_YUV2BGR_NV21,
                "I420": cv2.COLOR_YUV2BGR_I420, "YV12": cv2.COLOR_YUV2BGR_YV12}[name]
        return cv2.cvtColor(data[:w * h * 3 // 2].reshape(h * 3 // 2, w), code)
    if name in ("Y8", "GRAY", "GREY"):
        return cv2.cvtColor(img(1), cv2.COLOR_GRAY2BGR)
    if n == w * h * 4:
        return cv2.cvtColor(img(4), cv2.COLOR_BGRA2BGR)
    if n == w * h * 3:
        return img(3).copy()
    out = cv2.imdecode(data, cv2.IMREAD_COLOR)
    if out is not None:
        return out
    raise RuntimeError("colour format %s not handled" % name)


def _grab():
    """The newest (bgr, depth in metres or None) the reader thread has, or None without a new one."""
    global _taken_n
    if not _ensure():
        return None
    with _lock:
        if _latest_n == _taken_n or _latest is None:
            return None
        _taken_n = _latest_n
        return _latest


def _read_once():
    """One frame from the open camera (in the reader thread): (bgr, depth in metres or None), or None."""
    global last_error, _why, _empty_n, _align, _sdk_frames
    if _mode == "obsensor":
        import cv2
        _rs("grab (OpenCV Orbbec backend)")
        if not _cap.grab():
            _why = "Orbbec (OpenCV backend): no frame"
            if time.time() - _got_at > 5.0:
                _close()
            return None
        ok, bgr = _cap.retrieve(None, cv2.CAP_OBSENSOR_BGR_IMAGE)
        if not ok or bgr is None:
            _why = "Orbbec (OpenCV backend): no colour frame"
            return None
        okd, dep = _cap.retrieve(None, cv2.CAP_OBSENSOR_DEPTH_MAP)
        depth_m = dep.astype(np.float32) * 0.001 if okd and dep is not None and dep.size else None
        return bgr, depth_m
    if _mode == "webcam":
        _rs("read (webcam)")
        ok, bgr = _cap.read()
        if not ok or bgr is None:
            last_error = "webcam: no frame (in use by another program or another Camera object?)"
            if time.time() - _got_at > 5.0:
                _close()  # open it again
            return None
        return bgr, None
    try:
        if _sdk_n > 0 or _sdk_frames is not None:
            frames, _sdk_frames = _sdk_frames, None   # newest from the SDK's callback
        else:
            _rs("wait_for_frames (Orbbec SDK)")
            frames = _pipe.wait_for_frames(100) if _sdk_n == 0 and _callback_off() else None
        if frames is None:
            _why = "Orbbec: no frame set from the SDK yet (%d so far)" % _sdk_n
            if _sdk_n == 0 and time.time() - _got_at > 8.0:
                _why += "; on Windows, run Orbbec's obsensor_metadata_win10.ps1 once (as admin) and plug the camera in again"
            time.sleep(0.01)
            return None
        raw = frames
        if _align is not None:
            _rs("align (Orbbec SDK)")
            frames = _align.process(frames)
            frames = frames.as_frame_set() if frames is not None and hasattr(frames, "as_frame_set") else frames
            if frames is None:
                frames = raw
        color = frames.get_color_frame() or raw.get_color_frame()
        if color is None:
            _empty_n += 1
            _why = "Orbbec: frame sets without a colour frame (%d)" % _empty_n
            if _empty_n == 30 and _align is not None:
                print("orbbec: no colour frames with depth alignment on: turning alignment off")
                _align = None
            return None
        _empty_n = 0
        _rs("colour convert (Orbbec SDK)")
        bgr = _color_to_bgr(color)
        depth_m = None
        depth = frames.get_depth_frame()
        if depth is not None:
            dw, dh = depth.get_width(), depth.get_height()
            raw = np.frombuffer(depth.get_data(), dtype=np.uint16).reshape(dh, dw)
            depth_m = raw.astype(np.float32) * float(depth.get_depth_scale()) / 1000.0
        _rs("frame ready")
        return bgr, depth_m
    except Exception as e:
        last_error = "Orbbec frame: %s" % e
        time.sleep(0.05)
        return None


def _callback_off():
    """True when the SDK took no callback (pipe.start(cfg) only): frames come from wait_for_frames."""
    return _sdk_mode == "wait"


# ---------------------------------------------------------------------------
# standalone test: click a face to follow it
# ---------------------------------------------------------------------------
if __name__ == "__main__":
    import cv2

    def _mouse(ev, x, y, flags, _):
        if ev == cv2.EVENT_LBUTTONUP:
            set_target(x, y)

    cv2.namedWindow("orbbec_face_track")
    cv2.setMouseCallback("orbbec_face_track", _mouse)
    shown = ""
    try:
        while True:
            img = get_frame()
            msg = "%s  target=%s (%s)" % (_status, primary_target, target_space) if img is not None else last_error
            if msg != shown:
                print(msg)
                shown = msg
            if img is not None:
                cv2.imshow("orbbec_face_track", img)
            if (cv2.waitKey(1) & 0xFF) in (ord("q"), 27):
                break
    finally:
        _close()
        cv2.destroyAllWindows()
