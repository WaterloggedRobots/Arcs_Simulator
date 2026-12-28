"""The part "Face track" and "Click track" share: a picture comes in, targets go out."""
from . import camera, place


class Tracker:
    """`script` is the camera script's globals(): the app reads primary_target, targets, target_space, last_error and ask
    there, and writes inputs and app."""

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
        self.lens = camera.lens or place.lens_from_view(self.size, self.input("Field of view (deg)", 70.0, 20.0, 170.0))
        self.pose = self.poses.at(taken)
        s["last_error"] = ""
        try:
            self.track(img, depth, taken)
        except Exception as e:
            s["last_error"] = "tracking: %s: %s" % (type(e).__name__, e)
        self.draw(img)
        return img

    def give(self, primary, others=()):
        """Hand over targets (camera's frame): in the world where the app says where the camera was, else as they are."""
        def there(p):
            return [float(x) for x in (p if self.pose is None else self.pose[0][:3, :3] @ p + self.pose[0][:3, 3])]
        s = self.script
        s["target_space"] = "camera" if self.pose is None else "world"
        s["primary_target"] = None if primary is None else there(primary)
        s["targets"] = [there(p) for p in others]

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
