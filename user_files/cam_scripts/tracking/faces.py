"""Faces: found with OpenCV's YuNet (else a Haar cascade), one of them followed.

The face followed is the primary target, the others are targets. It stays the same face while it is in view; when it is gone
for LOST_AFTER_S the biggest one takes over. A click on a face follows that one, a click beside them the biggest again.
The distance comes from the depth picture; without one, from the face's size.
"""
import os

from . import camera, place, view
from .base import Tracker

DETECT_WIDTH = 640           # faces are found in a copy scaled to this width (speed)
SCORE_MIN = 0.7              # YuNet confidence needed
MIN_FACE_PX = 24             # smaller faces (in the full image) are ignored
FACE_WIDTH_CM = 16.0         # a face box's width, for the distance without depth
STICK_PX = 0.6               # the followed face may move this many face widths a frame
LOST_AFTER_S = 0.7           # the followed face missing this long: pick again
CLICK_PICK_PX = 40           # a click this close to a face box picks that face
YUNET_FILE = "face_detection_yunet_2023mar.onnx"
YUNET_URL = ("https://github.com/opencv/opencv_zoo/raw/main/models/"
             "face_detection_yunet/face_detection_yunet_2023mar.onnx")

error = ""
_det = None                  # (kind, detector): ("yunet", FaceDetectorYN) | ("haar", CascadeClassifier)
_det_size = None


def _model_path():
    dest = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), YUNET_FILE)   # beside the scripts
    if os.path.isfile(dest):
        return dest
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
    global _det, error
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
        error = "face detector: no YuNet model and no Haar cascade"
        _det = ("none", None)
    else:
        _det = ("haar", casc)
        print("face: Haar cascade (YuNet not available)")
    return _det


def detect(bgr):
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


class FaceTrack(Tracker):
    def __init__(self, kind, script):
        super().__init__(kind, script)
        camera.before_open = _detector       # the face model first, before any camera SDK is loaded
        self.faces = []                      # [(x, y, w, h, score, depth or None)]
        self.follow = None                   # the face followed, as in faces
        self.seen_at = 0.0
        self.pick = None                     # a click waiting for the next picture
        self.words = "looking for faces"

    def click(self, u, v):
        self.pick = (u, v)

    def set_box(self, x0, y0, x1, y1):
        """A dragged box picks the face nearest its middle."""
        self.click((x0 + x1) / 2.0, (y0 + y1) / 2.0)

    def track(self, img, depth, now):
        self.faces = faces = [f + (place.median_depth(depth, f[:4], self.size, near=0.2, far=6.0),) for f in detect(img)]
        self.script["last_error"] = error

        def far(f, u, v):
            return ((f[0] + f[2] / 2.0 - u) ** 2 + (f[1] + f[3] / 2.0 - v) ** 2) ** 0.5
        got, (pick, self.pick) = None, (self.pick, None)
        if pick is not None:
            near = [f for f in faces if -CLICK_PICK_PX <= pick[0] - f[0] <= f[2] + CLICK_PICK_PX and -CLICK_PICK_PX <= pick[1] - f[1] <= f[3] + CLICK_PICK_PX]
            if near:
                got = min(near, key=lambda f: far(f, *pick))
            else:
                self.follow = None
        old = self.follow
        if got is None and old is not None and faces:
            u, v = old[0] + old[2] / 2.0, old[1] + old[3] / 2.0
            best = min(faces, key=lambda f: far(f, u, v))
            if far(best, u, v) <= STICK_PX * max(old[2], best[2]) + 20:
                got = best
        if got is None and faces and (old is None or now - self.seen_at > LOST_AFTER_S):
            got = max(faces, key=lambda f: f[2] * f[3])
        if got is not None:
            self.follow, self.seen_at = got, now
            self._calibrate(got)
        elif old is not None and now - self.seen_at > LOST_AFTER_S:
            self.follow = None
        self.shown = got
        self.give(None if got is None else self._place(got), [self._place(f) for f in faces if f is not got])
        self.words = "%d face%s" % (len(faces), "" if len(faces) == 1 else "s") if faces else "looking for faces"
        if got is not None:
            self.words = "following a face  %.2f m" % self._z(got)

    def _z(self, f):
        """Its distance in metres: measured, else from its size."""
        if f[5] is not None:
            return f[5]
        return self.input("Face width (cm)", FACE_WIDTH_CM, 5.0, 40.0) / 100.0 * self.lens[0] / max(1.0, f[2])

    def _place(self, f):
        return place.along(self.lens, f[0] + f[2] / 2.0, f[1] + f[3] / 2.0, self._z(f))

    def _calibrate(self, f):
        """"Real distance (m)" typed while a face is in view: the face width that gives this distance is worked out."""
        real = self.script["inputs"].get("Real distance (m)")
        if real is None:
            return
        self.script["inputs"]["Real distance (m)"] = None
        real = place.number(real, 0.0, 0.0, 20.0)
        if real > 0.1:
            self.script["inputs"]["Face width (cm)"] = round(min(40.0, max(5.0, real * f[2] / self.lens[0] * 100.0)), 1)

    def draw(self, img):
        for f in self.faces:
            mine = f is self.shown
            view.box(img, f[:4], view.RED if mine else view.GREEN, "%.2f m" % self._z(f), mine)
        dark = "black picture: pick another Device" if int(img.max()) < 12 else ""
        view.status(img, dark or self.words, camera.device)
