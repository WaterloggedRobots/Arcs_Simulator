"""One Sony camera's USB live view, read in its own process (the C# app's SonyHost).

`python sony_proc.py <opencv index or -1>`: grabs live-view JPEGs through
sony_liveview.grab_jpeg (PTP over USB first, then Sony's control.exe) and
writes messages to stdout, each a type byte, a 4-byte big-endian length and the
payload: b"F" + JPEG (a frame), b"E" + UTF-8 text (an error), b"S" + JSON
(sony_liveview.status() plus "recording", about once a second).
Commands come in on stdin as JSON lines: {"cmd": "rec", "on": true} starts /
stops the in-camera movie recording (PTP DPC_MOVIE_REC), {"cmd": "close"} ends it.
"""
from __future__ import annotations

import json
import os
import struct
import sys
import threading
import time

MAX_FPS = 20.0

_out_lock = threading.Lock()
_bin = sys.stdout.buffer   # frames go here; sony_liveview's prints go to stderr


def _out(kind, payload):
    with _out_lock:
        _bin.write(kind + struct.pack(">I", len(payload)) + payload)
        _bin.flush()


def main():
    idx = None
    if len(sys.argv) > 1:
        try:
            idx = int(sys.argv[1])
        except ValueError:
            idx = None
    if idx is not None and idx >= 0:
        os.environ["SONY_OPENCV_INDEX"] = str(idx)
    else:
        idx = None
    # sony_liveview prints progress: keep stdout for frames only
    sys.stdout = sys.stderr
    # libusb from the libusb-package wheel when none is placed by hand (LIBUSB_PATH / next to the module)
    if not (os.environ.get("LIBUSB_PATH") or os.environ.get("LIBUSB_DIR")):
        try:
            import libusb_package
            lib = libusb_package.get_library_path()
            if lib:
                os.environ["LIBUSB_PATH"] = str(lib)
        except Exception:
            pass
    import sony_liveview as sl

    state = {"stop": False, "rec": None, "recording": False}
    lock = threading.Lock()

    def read_cmds():
        for line in sys.stdin:
            try:
                msg = json.loads(line)
            except Exception:
                continue
            cmd = msg.get("cmd")
            if cmd == "close":
                break
            if cmd == "rec":
                with lock:
                    state["rec"] = bool(msg.get("on"))
        state["stop"] = True

    threading.Thread(target=read_cmds, daemon=True).start()
    last_status = 0.0
    last_err = None
    while not state["stop"]:
        t0 = time.time()
        with lock:
            want = state["rec"]
            state["rec"] = None
        if want is not None and want != state["recording"]:
            try:
                if sl.set_recording(want):
                    state["recording"] = want
            except Exception as e:
                _out(b"E", ("movie rec: %s" % e).encode("utf-8", "replace"))
        blob = None
        try:
            blob = sl.grab_jpeg(index=idx)
        except Exception as e:
            sl._last_err = str(e)
        if blob:
            _out(b"F", blob)
            last_err = None
        else:
            err = getattr(sl, "_last_err", "") or "no live view"
            if err != last_err:
                _out(b"E", str(err).encode("utf-8", "replace"))
                last_err = err
            time.sleep(0.5)
        if t0 - last_status > 1.0:
            last_status = t0
            try:
                st = dict(sl.status())
            except Exception:
                st = {}
            st["recording"] = state["recording"]
            _out(b"S", json.dumps(st).encode("utf-8"))
        dt = time.time() - t0
        if dt < 1.0 / MAX_FPS:
            time.sleep(1.0 / MAX_FPS - dt)
    try:
        if state["recording"]:
            sl.set_recording(False)
        sl.close_session()
        sl.release_opencv()
    except Exception:
        pass


if __name__ == "__main__":
    main()
