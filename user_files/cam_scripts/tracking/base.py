"""The part "Face track" and "Click track" share: a picture comes in, targets go out."""
from . import camera, place


class Tracker:
    """`script` is the camera script's globals(): the app reads primary_target, targets, target_time, HFOV, VFOV,
    last_error and ask there, and writes inputs, app and the field of view that was typed. Targets are pixels and depth: the
    app knows where the camera was at target_time and places them in the scene."""

    def __init__(self, kind, script):
        self.script = script
        self.poses = place.Poses()
        self.lens = None
        self.pose = None
        camera.KIND = kind

    def input(self, name, default, low, high):
        return place.number(self.script["inputs"].get(name), default, low, high)

    def set_target(self, u, v):
        """The app passes the last click on every frame: only a new one counts."""
        if (u, v) != getattr(self, "_clicked", None):
            self._clicked = (u, v)
            self.click(float(u), float(v))

    def get_frame(self):
        s = self.script
        app = s.get("app")
        self.poses.add(app)
        got = camera.grab()
        if got is None:
            s["last_error"] = camera.last_error
            if camera.waiting():
                s["primary_target"], s["targets"] = None, []
                return camera.card()
            return None
        img, depth, taken = got
        self.size = (img.shape[1], img.shape[0])
        s["target_time"] = taken
        if camera.lens:                      # it tells its lens itself
            self.lens = camera.lens
            s["HFOV"], s["VFOV"] = place.view_of(self.size, camera.lens)
        else:
            self.lens = place.lens_from_view(self.size, s["HFOV"], s["VFOV"])
            if camera.KIND == "webcam":      # a typed VFOV comes back before the next picture
                s["VFOV"] = place.other_view(s["HFOV"], self.size[0], self.size[1])
        self.pose = self.poses.at(taken)
        s["last_error"] = ""
        try:
            self.track(img, depth, taken)
        except Exception as e:
            s["last_error"] = "tracking: %s: %s" % (type(e).__name__, e)
        self.draw(img)
        return img

    def give(self, primary, others=()):
        """Hand over targets (points in the camera's frame) as [x px, y px, depth m]. The app takes the picture's middle for the
        lens's: the few pixels between them are taken off here."""
        w, h = self.size
        fx, fy = self.lens[:2]

        def pixel(p):
            return [float(p[0] / p[2] * fx + w / 2.0), float(p[1] / p[2] * fy + h / 2.0), float(p[2])]
        self.script["primary_target"] = None if primary is None else pixel(primary)
        self.script["targets"] = [pixel(p) for p in others]

    def close(self):
        camera.close()


def standalone(script):
    """Without the app: python "Click track Webcam.py" (click or drag in the picture, q quits)."""
    import cv2
    drag = {}

    def mouse(ev, x, y, _flags, _):
        if ev == cv2.EVENT_LBUTTONDOWN:
            drag["a"] = (x, y)
        elif ev == cv2.EVENT_LBUTTONUP and "a" in drag:
            ax, ay = drag.pop("a")
            script["set_target"](x, y) if abs(x - ax) + abs(y - ay) < 12 else script["set_box"](ax, ay, x, y)

    cv2.namedWindow("tracking")
    cv2.setMouseCallback("tracking", mouse)
    try:
        while (cv2.waitKey(5) & 0xFF) not in (ord("q"), 27):
            img = script["get_frame"]()
            if img is not None:
                cv2.imshow("tracking", img)
    finally:
        script["close"]()
