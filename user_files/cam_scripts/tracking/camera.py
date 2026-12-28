"""The camera of a tracking script: opens a webcam, an Orbbec or a RealSense and hands out its newest picture.

    camera.KIND = "webcam" | "orbbec" | "realsense"     before the first grab()
    camera.grab()   -> (picture, depth in metres or None, time it was taken) or None without a new one
    camera.card()   -> a grey picture saying why no picture comes
    camera.lens     -> (fx, fy, cx, cy) in pixels, or None when the camera doesn't tell (webcams)

Which one: Properties > Device on the Camera object (camera_index). "Auto" (-1) takes the first Orbbec / RealSense, or
webcam 0. An Orbbec is opened with OpenCV's own Orbbec backend first (CAP_OBSENSOR, OpenCV 4.10+), then with pyorbbecsdk,
then as a plain webcam; a RealSense with pyrealsense2.
"""
import os
import sys
import time

import numpy as np

KIND = "webcam"
COLOR_SIZE = (1280, 720)     # wanted colour resolution (the nearest the camera has)
FPS = 30
NO_FRAME_S = 2.0             # this long without a frame: show why in the pane
RETRY_S = 2.0                # a camera that didn't open is tried again after this
ORBBEC_NAMES = ("orbbec", "gemini", "femto", "astra")   # names that mean an Orbbec device
USE_ORBBEC_SDK = True        # fall back to pyorbbecsdk when OpenCV's Orbbec backend can't open the camera
SDK_CALLBACK = False         # pyorbbecsdk frames by callback (False: wait_for_frames in the reader thread)

lens = None                  # (fx, fy, cx, cy) of the colour image
last_error = ""
before_open = None           # called once before the first camera SDK is loaded (the face model loads first)

# The camera picked on the Camera object (set by the app; -1 = auto).
try:
    camera_index = int(os.environ.get("ARCS_CAM_INDEX", "-1"))
except ValueError:
    camera_index = -1

# --- state ------------------------------------------------------------------
device = ""                  # "1: Orbbec Gemini 335 RGB (Orbbec SDK, depth)", shown in the pane
_got_at = time.time()        # last frame received
_why = ""                    # why there is no frame (shown on the card)
_empty_n = 0                 # SDK frame sets in a row without a colour frame
_names = None                # Windows' camera names, listed once
_opener = None               # the thread that opens the camera and then reads it (it alone touches the device)
_stop_cap = False            # asks that thread to stop
_lock = None                 # guards _latest
_latest = None               # newest (bgr, depth_m, time) read, for the script's main thread
_latest_n = 0                # frames read so far
_taken_n = 0                 # frames the main thread has taken
_rstep = ""                  # what the reader is doing (shown when frames stop)
_sdk_frames = None           # newest frame set from the Orbbec SDK's callback
_sdk_n = 0                   # frame sets the callback has delivered
_sdk_mode = ""               # "callback" | "wait"
_open_step = ""              # what it is doing now
_pipe = None
_align = None
_cap = None
_mode = None                 # "orbbec" | "obsensor" | "realsense" | "webcam"
_depth_scale = 0.001         # RealSense: metres per depth unit
_fail_at = 0.0               # last failed open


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


def card():
    """A grey 640x360 picture with the camera state, for the pane while no frame comes."""
    import cv2
    img = np.full((360, 640, 3), 48, np.uint8)
    lines = [("%s ..." % _open_step) if _open_step else "no picture from the camera for %.0f s" % (time.time() - _got_at),
             device or "no camera open", last_error or _why or ("" if _open_step else "waiting for frames"),
             ("reader at: " + _rstep) if _rstep and not _open_step else "",
             "pyorbbecsdk: " + ("installed" if _sdk_installed() else "not installed") if KIND == "orbbec" else "",
             "python: " + sys.executable]
    y = 60
    for ln in lines:
        for k in range(0, max(1, len(ln)), 58):
            cv2.putText(img, ln[k:k + 58], (16, y), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (235, 235, 235), 1, cv2.LINE_AA)
            y += 30
        y += 10
    return img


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


def _choose(names):
    """(index, label) of the camera picked."""
    i = camera_index
    if i >= 0:
        return i, "%d: %s" % (i, names[i] if i < len(names) else "camera %d" % i)
    orb = [i for i, n in enumerate(names) if _is_orbbec(n)] if KIND == "orbbec" else []
    rgb = [i for i in orb if any(k in names[i].lower() for k in ("rgb", "color", "colour"))]
    i = (rgb or orb or [0])[0]
    return i, "auto %d: %s" % (i, names[i] if i < len(names) else "camera %d" % i)


def _open_orbbec(nth=0):
    global _pipe, _align, _mode, lens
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
    lens = _intrinsics(pipe, cprof)
    print("orbbec: started, intrinsics", lens)


def _open_realsense(nth=0):
    """Colour and depth of the nth RealSense, depth aligned to colour. Returns its name."""
    global _pipe, _align, _mode, lens, _depth_scale
    try:
        import pyrealsense2 as rs
    except ImportError as e:
        raise RuntimeError("pyrealsense2 is not installed (%s)" % e)
    devices = list(rs.context().query_devices())
    if not devices:
        raise RuntimeError("no RealSense camera found")
    dev = devices[min(nth, len(devices) - 1)]
    name, serial = dev.get_info(rs.camera_info.name), dev.get_info(rs.camera_info.serial_number)
    why = None
    # the last ones are for USB 2
    for (cw, ch), (dw, dh), fps in ((COLOR_SIZE, (848, 480), FPS), ((640, 480), (640, 480), FPS), ((640, 480), (640, 480), 15), ((424, 240), (480, 270), 15)):
        pipe, cfg = rs.pipeline(), rs.config()
        cfg.enable_device(serial)
        cfg.enable_stream(rs.stream.color, cw, ch, rs.format.bgr8, fps)
        cfg.enable_stream(rs.stream.depth, dw, dh, rs.format.z16, fps)
        try:
            profile = pipe.start(cfg)
        except RuntimeError as e:
            why = e
            continue
        i = profile.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
        lens = (float(i.fx), float(i.fy), float(i.ppx), float(i.ppy))
        _depth_scale = float(profile.get_device().first_depth_sensor().get_depth_scale())
        _pipe, _align, _mode = pipe, rs.align(rs.stream.color), "realsense"
        print("realsense: %s, colour %dx%d, depth %dx%d, %d fps, lens %s" % (name, cw, ch, dw, dh, fps, lens))
        return name
    raise RuntimeError("%s did not start: %s" % (name, why))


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
    global _cap, _mode, lens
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
    _cap, _mode, lens = cap, "obsensor", intr
    print("orbbec: OpenCV backend, intrinsics", intr)


def _open_webcam(index):
    """A plain camera, colour only. Tries formats until one gives a real (not black) picture:
    some devices (the Orbbec's RGB entry among them) send black frames in some formats."""
    global _cap, _mode, lens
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
                _cap, _mode, lens = cap, "webcam", None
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
    if _names is None and before_open is not None:
        before_open()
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
            at = time.time()
            if r is None:
                time.sleep(0.005)
                continue
            with _lock:
                _latest = r + (at,)
                _latest_n += 1
    except Exception as e:
        last_error = "camera read failed: %s" % e
        print(last_error)
        _fail_at = time.time()
    finally:
        _close()


def _open_camera(names):
    global last_error, _fail_at, device
    try:
        which, label = _choose(names)
        orbbec = KIND == "orbbec" and (_is_orbbec(label) or (camera_index < 0 and not names))
        opened = False
        if KIND == "realsense":
            # its entries (Depth, RGB...) carry different names, but the nth of one name is the nth device
            nth = sum(1 for n in names[:which] if n == names[which]) if 0 <= camera_index < len(names) else 0
            _step("opening RealSense %d" % nth)
            device = "%s (depth)" % _open_realsense(nth)
            opened = True
        if orbbec:
            # 1. OpenCV's own Orbbec backend: colour + depth, no SDK in the process
            nth = sum(1 for n in names[:which] if n == names[which]) if which < len(names) else 0
            try:
                _step("opening %s with OpenCV's Orbbec backend" % label)
                _open_obsensor(nth)
                device = label + " (OpenCV Orbbec backend, depth)"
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
                        device = label + " (Orbbec SDK, depth)"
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
            device = label + " (colour only)"
        print("camera opened: " + device)
        last_error = ""
        _step("")
    except Exception as e:
        _close()
        last_error = "camera start failed: %s" % e
        print(last_error)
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


def waiting():
    """No picture for a while, or still opening: time to show card()."""
    return bool(_open_step) or time.time() - _got_at >= NO_FRAME_S


def grab():
    """The newest (picture, depth in metres or None, time) the reader thread has, or None without a new one."""
    global _taken_n, _got_at
    if not _ensure():
        return None
    with _lock:
        if _latest_n == _taken_n or _latest is None:
            return None
        _taken_n = _latest_n
        _got_at = time.time()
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
    if _mode == "realsense":
        _rs("read (RealSense)")
        ok, frames = _pipe.try_wait_for_frames(200)
        if not ok:
            _why = "RealSense: no frames (unplugged, or a USB 2 cable or port?)"
            if time.time() - _got_at > 5.0:
                _close()  # open it again
            return None
        frames = _align.process(frames)
        color, depth = frames.get_color_frame(), frames.get_depth_frame()
        if not color:
            return None
        depth_m = np.asanyarray(depth.get_data()).astype(np.float32) * _depth_scale if depth else None
        return np.asanyarray(color.get_data()).copy(), depth_m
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
