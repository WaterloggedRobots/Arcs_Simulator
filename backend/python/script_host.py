"""Python side of the C# edition's script bridge.

The C# app keeps user scripts in Python (OpenCV camera scripts, gimbal
driver scripts) and runs each in its own process through this host, so a
script that blocks or crashes cannot hold up the app (the Python app already
moved webcams into processes for that reason).

    python script_host.py camera <script.py> [device index]
    python script_host.py gimbal <script.py>

stdin:  one JSON object per line (commands from the app)
stdout: binary messages, 1 type byte + 4-byte big-endian length + payload
        F  JPEG frame (camera)
        T  JSON: targets / size / error after each frame (camera)
        R  JSON: reply to a call {id, ok, result | error} (gimbal)
        L  text: a log line for the app's console
        E  text: fatal error (the host exits after it)
        I  JSON: the script's input fields {inputs: [{name, text}], set: {name: text}} (camera): once when it is
           loaded, and again with "set" when the script changed one of them itself
        A  JSON: the names of inputs the script asks for now, in a pop-up (camera)
Anything the script prints goes to stderr, never into the message stream.
"""
import ast
import importlib.util
import json
import os
import struct
import sys
import threading
import time
import traceback

_out = sys.stdout.buffer
_out_lock = threading.Lock()
sys.stdout = sys.stderr  # script prints must not corrupt the message stream


def send(kind, payload):
    if isinstance(payload, str):
        payload = payload.encode("utf-8", "replace")
    with _out_lock:
        _out.write(kind + struct.pack(">I", len(payload)) + payload)
        _out.flush()


def log(text):
    send(b"L", str(text))


def load(path):
    spec = importlib.util.spec_from_file_location("user_script", path)
    mod = importlib.util.module_from_spec(spec)
    sys.path.insert(0, os.path.dirname(os.path.abspath(path)))
    spec.loader.exec_module(mod)
    return mod


def _point(p):
    try:
        if p is None:
            return None
        v = [float(x) for x in list(p)[:3]]
        return v if len(v) == 3 else None
    except Exception:
        return None


def _points(ps):
    out = []
    for p in ps or []:
        v = _point(p)
        if v is not None:
            out.append(v)
    return out


def _jsonable(v):
    try:
        json.dumps(v)
        return v
    except Exception:
        pass
    try:
        import numpy as np
        if isinstance(v, np.ndarray):
            return v.tolist()
        if isinstance(v, np.generic):
            return v.item()
    except Exception:
        pass
    if isinstance(v, (list, tuple)):
        return [_jsonable(x) for x in v]
    if isinstance(v, dict):
        return {str(k): _jsonable(x) for k, x in v.items()}
    return str(v)


def _text(v):
    """An input's value as it is typed: numbers and lists as they are, a text without quotes unless it would read as
    something else."""
    if v is None:
        return ""
    if not isinstance(v, str):
        return repr(v)
    try:
        ast.literal_eval(v.strip())
        return repr(v)
    except Exception:
        return v if v.strip() == v and v else repr(v)


class Inputs:
    """The script's `inputs = {"Distance (m)": 1.0}`: fields the app shows in the Camera component. What is typed there
    comes into the same dict; the script may change it too (then the field changes)."""

    def __init__(self, mod):
        self.mod = mod
        self.default = dict(getattr(mod, "inputs", None) or {})
        self.known = dict(self.default)
        self.tell()

    def tell(self, **more):
        fields = [{"name": str(k), "text": _text(v)} for k, v in self.default.items()]
        send(b"I", json.dumps(dict({"inputs": fields}, **more)))

    def typed(self, values):
        """{name: a Python value as text}; fields left out have their default."""
        if not self.default:
            return
        for k, v in self.default.items():
            if k in values:
                try:
                    v = ast.literal_eval(values[k])
                except Exception:
                    v = values[k]
            self.mod.inputs[k] = self.known[k] = v

    def look(self):
        """Tell the app what the script changed, and what it asks for."""
        now = {k: self.mod.inputs.get(k) for k in self.default} if self.default else {}
        new = {k: _text(v) for k, v in now.items() if _text(v) != _text(self.known[k])}
        if new:
            self.known = now
            self.tell(set=new)
        ask = getattr(self.mod, "ask", None)
        if ask:
            self.mod.ask = None
            names = [n for n in ([ask] if isinstance(ask, str) else ask) if n in self.default]
            if names:
                send(b"A", json.dumps(names))


def run_camera(path, index=-1):
    log("python %s, loading OpenCV" % sys.version.split()[0])
    import cv2
    import numpy as np
    log("OpenCV %s, numpy %s; loading %s (device index %s)" % (cv2.__version__, np.__version__, os.path.basename(path), index))
    # The Device / Index picked on the Camera object (its index in Windows' camera list, -1 = not picked):
    # ARCS_CAM_INDEX while the script loads, and camera_index on the script afterwards.
    os.environ["ARCS_CAM_INDEX"] = str(index)
    mod = load(path)
    mod.camera_index = index
    inputs = Inputs(mod)
    log("script loaded, asking it for frames")
    cmds = []
    stop = threading.Event()

    def reader():
        for line in sys.stdin:
            try:
                cmds.append(json.loads(line))
            except Exception:
                pass
        stop.set()  # the app went away

    threading.Thread(target=reader, daemon=True).start()
    last_click = None
    sent_any = False
    while not stop.is_set():
        t0 = time.time()
        while cmds:
            c = cmds.pop(0)
            k = c.get("cmd")
            try:
                if k == "box":
                    b = c.get("box") or []
                    if hasattr(mod, "set_box"):
                        mod.set_box(*b[:4])
                    else:
                        last_click = [(b[0] + b[2]) / 2.0, (b[1] + b[3]) / 2.0]
                elif k == "click":
                    last_click = [float(c.get("u")), float(c.get("v"))]
                elif k == "clear_click":
                    last_click = None
                elif k == "inputs":
                    inputs.typed(c.get("values") or {})
                elif k == "app":
                    mod.app = c.get("app")
                elif k == "close":
                    stop.set()
            except Exception as e:
                log("camera command %s failed: %s" % (k, e))
        frame = None
        err = ""
        try:
            if last_click is not None:
                # Re-sent every pass, like the Python app: scripts ignore a repeated point.
                if hasattr(mod, "set_target"):
                    mod.set_target(last_click[0], last_click[1])
                else:
                    mod.target_uv = (last_click[0], last_click[1])
            if hasattr(mod, "get_frame"):
                frame = mod.get_frame()
        except Exception as e:
            err = "get_frame failed: %s" % e
        inputs.look()
        w, h = 640, 480
        if frame is not None:
            try:
                arr = np.asarray(frame)
                if arr.ndim == 2:
                    arr = np.stack([arr, arr, arr], axis=-1)
                if not sent_any:
                    log("first frame from the script (%s), encoding" % (arr.shape,))
                ok, buf = cv2.imencode(".jpg", arr, [int(cv2.IMWRITE_JPEG_QUALITY), 70])
                if ok:
                    send(b"F", bytes(buf))
                    if not sent_any:
                        sent_any = True
                        log("first frame sent to the app")
                h, w = int(arr.shape[0]), int(arr.shape[1])
            except Exception as e:
                err = "jpeg failed: %s" % e
        err = str(getattr(mod, "last_error", "") or err or "")
        if hasattr(mod, "targets"):
            targets = _points(getattr(mod, "targets", None))
        else:
            targets = _points(getattr(mod, "tracked_cam_pos", None))
        send(b"T", json.dumps({
            "primary": _point(getattr(mod, "primary_target", None)),
            "targets": targets,
            "space": getattr(mod, "target_space", None),
            "size": [w, h],
            "error": err,
        }))
        time.sleep(max(0.01, 0.01 - (time.time() - t0)))
    for fn in ("close", "_close"):
        if callable(getattr(mod, fn, None)):
            try:
                getattr(mod, fn)()
            except Exception:
                pass
            break


def run_gimbal(path):
    mod = load(path)
    for line in sys.stdin:
        try:
            req = json.loads(line)
        except Exception:
            continue
        rid = req.get("id")
        fn = req.get("fn")
        if fn == "__has__":
            names = req.get("args") or []
            send(b"R", json.dumps({"id": rid, "ok": True,
                                   "result": {n: callable(getattr(mod, n, None)) for n in names}}))
            continue
        f = getattr(mod, str(fn), None)
        if not callable(f):
            send(b"R", json.dumps({"id": rid, "ok": False, "error": "no function %s" % fn, "missing": True}))
            continue
        try:
            res = f(*(req.get("args") or []), **(req.get("kwargs") or {}))
            send(b"R", json.dumps({"id": rid, "ok": True, "result": _jsonable(res)}))
        except Exception as e:
            send(b"R", json.dumps({"id": rid, "ok": False, "error": "%s: %s" % (type(e).__name__, e)}))
    if callable(getattr(mod, "close", None)):
        try:
            mod.close()
        except Exception:
            pass


def main():
    if len(sys.argv) < 3:
        send(b"E", "usage: script_host.py camera|gimbal <script.py>")
        return
    kind, path = sys.argv[1], sys.argv[2]
    try:
        if kind == "camera":
            try:
                index = int(sys.argv[3]) if len(sys.argv) > 3 else -1
            except ValueError:
                index = -1
            run_camera(path, index)
        elif kind == "gimbal":
            run_gimbal(path)
        else:
            send(b"E", "unknown kind %s" % kind)
    except Exception as e:
        traceback.print_exc()
        send(b"E", "%s: %s" % (type(e).__name__, e))


if __name__ == "__main__":
    main()
