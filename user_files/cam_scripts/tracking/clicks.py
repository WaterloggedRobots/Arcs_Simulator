"""Click track: follows whatever was clicked (or dragged a box around) from picture to picture.

Corners inside the box are followed with optical flow, which also tells how the box grows; the picture of the box as it was
clicked keeps it from sliding off, and finds the thing again after it was hidden or out of view.
"""
import cv2
import numpy as np

from . import camera, place, view
from .base import Tracker

CLICK_BOX = 1 / 12.0         # a click tracks a square this share of the picture's width
WORK_WIDTH = 640             # tracked in a copy scaled to this width (speed)
SAME, FOUND = 0.55, 0.78     # how alike it must look (1 = the same) to stay on it / to be found again
LOST_AFTER = 8               # pictures in a row that don't look like it


def _around(b, share):
    x, y, w, h = b
    return x - w * share, y - h * share, w * (1 + 2 * share), h * (1 + 2 * share)


class Follow:
    """One thing in grey pictures; boxes are (x, y, w, h)."""

    def __init__(self, grey, b):
        self.box = tuple(float(v) for v in b)
        self.first = self.last = self._patch(grey, self.box)     # how it looked when clicked / lately
        self.side = (self.box[2], self.box[3])                   # its size when clicked
        self.grey, self.points = grey, None
        self.bad, self.lost = 0, False
        self.like, self._n = 1.0, 0
        self._corners(grey)

    @staticmethod
    def _patch(grey, b):
        x, y, w, h = b
        return cv2.getRectSubPix(grey, (max(8, int(round(w))), max(8, int(round(h)))), (x + w / 2.0, y + h / 2.0))

    def _corners(self, grey):
        x, y, w, h = _around(self.box, -0.05)
        mask = np.zeros(grey.shape, np.uint8)
        mask[max(0, int(y)):max(0, int(y + h) + 1), max(0, int(x)):max(0, int(x + w) + 1)] = 255
        p = cv2.goodFeaturesToTrack(grey, 60, 0.02, 3, mask=mask)
        self.points = p if p is not None and len(p) >= 6 else None

    def update(self, grey):
        """True while it is in view."""
        old, self.grey = self.grey, grey
        if self.lost:
            return self._find(grey)
        if self.points is not None:
            self._flow(old, grey)
        ok = self._fit(grey, self.box)
        x, y, w, h = self.box
        inside = -w / 2 < x < grey.shape[1] - w / 2 and -h / 2 < y < grey.shape[0] - h / 2
        self.bad = 0 if ok and inside else self.bad + 1
        if not inside or self.bad >= LOST_AFTER:
            self.lost, self.points = True, None
            return False
        self._n += 1
        if ok and (self.points is None or len(self.points) < 20 or self._n % 15 == 0):
            self._corners(grey)
        if ok and self.like > 0.8 and self._n % 10 == 0:
            self.last = self._patch(grey, self.box)
        return True

    def _flow(self, old, grey):
        lk = dict(winSize=(17, 17), maxLevel=3)
        p1, st, _ = cv2.calcOpticalFlowPyrLK(old, grey, self.points, None, **lk)
        p0, st2, _ = cv2.calcOpticalFlowPyrLK(grey, old, p1, None, **lk)
        good = (st.ravel() == 1) & (st2.ravel() == 1) & (np.abs(p0 - self.points).reshape(-1, 2).max(1) < 1.0)
        if good.sum() < 5:
            self.points = None
            return
        a, b = self.points[good], p1[good]
        m, inl = cv2.estimateAffinePartial2D(a, b, method=cv2.RANSAC, ransacReprojThreshold=1.5)
        if m is None or inl.sum() < 5:
            self.points = None
            return
        self.points = b[inl.ravel() == 1]
        x, y, w, h = self.box
        c = m @ np.array([x + w / 2.0, y + h / 2.0, 1.0])
        s = min(1.15, max(0.87, float(np.hypot(m[0, 0], m[1, 0]))))
        self.box = (c[0] - w * s / 2.0, c[1] - h * s / 2.0, w * s, h * s)

    def _best(self, area, patch, size):
        """(likeness, place of its middle) of a remembered picture at this size."""
        w, h = max(8, int(round(size[0]))), max(8, int(round(size[1])))
        if area.shape[0] < h or area.shape[1] < w:
            return -1.0, None
        r = cv2.matchTemplate(area, cv2.resize(patch, (w, h), interpolation=cv2.INTER_AREA), cv2.TM_CCOEFF_NORMED)
        _, best, _, at = cv2.minMaxLoc(r)
        return best, (at[0] + w / 2.0, at[1] + h / 2.0)

    def _fit(self, grey, b):
        """Compare with the remembered pictures close by, and pull the box back onto the thing."""
        x, y, w, h = _around(b, 0.15 if self.points is not None else 0.6)
        x0, y0 = max(0, int(x)), max(0, int(y))
        area = grey[y0:max(0, int(y + h) + 1), x0:max(0, int(x + w) + 1)]
        tries = [(self._best(area, p, (b[2] * k, b[3] * k)), k, i) for i, p in enumerate((self.first, self.last)) for k in (0.95, 1.0, 1.05)]
        (self.like, at), k, which = max(tries, key=lambda t: t[0][0] + (0.05 if t[2] == 0 else 0.0))
        if at is None or self.like < SAME:
            return False
        # with corners, only the picture from the click corrects them (the newer one has slid along with them)
        if self.points is None:
            pull, grow = 1.0, 0.3
        else:
            pull, grow = (0.5, 0.3) if which == 0 else (0.0, 0.0)
        k = 1.0 + (k - 1.0) * grow
        cx, cy = b[0] + b[2] / 2.0, b[1] + b[3] / 2.0
        cx, cy = cx + (x0 + at[0] - cx) * pull, cy + (y0 + at[1] - cy) * pull
        self.box = (cx - b[2] * k / 2.0, cy - b[3] * k / 2.0, b[2] * k, b[3] * k)
        return True

    def _find(self, grey):
        """Look for it everywhere, in a small copy, a few sizes each time."""
        self._n += 1
        small = cv2.resize(grey, None, fx=0.5, fy=0.5, interpolation=cv2.INTER_AREA)
        base = self.box[2] / self.side[0]
        best = None
        for k in ((0.75, 1.0, 1.33), (0.6, 0.87, 1.15), (0.5, 1.0, 1.7))[self._n % 3]:
            size = (self.side[0] * base * k, self.side[1] * base * k)
            for p in (self.first, self.last):
                like, at = self._best(small, p, (size[0] / 2.0, size[1] / 2.0))
                if at is not None and (best is None or like > best[0]):
                    best = like, at, size
        if best is None or best[0] < FOUND:
            return False
        self.like, (u, v), (w, h) = best
        self.box = (u * 2.0 - w / 2.0, v * 2.0 - h / 2.0, w, h)
        self.lost, self.bad = False, 0
        self._corners(grey)
        return True


class ClickTrack(Tracker):
    ASK = "Distance (m)"

    def __init__(self, kind, script):
        super().__init__(kind, script)
        self.want = None                     # a box waiting for the next picture
        self.on = None                       # Follow
        self.shown = None                    # its box in the picture
        self.seen = False
        self.dist = None                     # place.Distance, where there is no depth
        self.typed = None
        self.z = self.z_size = None          # the last depth measured, and its size then
        self.words = "click an object"

    def click(self, u, v):
        half = CLICK_BOX / 2.0
        self.want = lambda w, h: (u - half * w, v - half * w, u + half * w, v + half * w)

    def set_box(self, x0, y0, x1, y1):
        if abs(x1 - x0) < 8 or abs(y1 - y0) < 8:
            return self.click((x0 + x1) / 2.0, (y0 + y1) / 2.0)
        self.want = lambda w, h: (min(x0, x1), min(y0, y1), max(x0, x1), max(y0, y1))

    def track(self, img, depth, now):
        w, h = self.size
        k = min(1.0, WORK_WIDTH / float(w))
        grey = cv2.cvtColor(cv2.resize(img, None, fx=k, fy=k, interpolation=cv2.INTER_AREA) if k < 1 else img, cv2.COLOR_BGR2GRAY)
        if self.want is not None:
            x0, y0, x1, y1 = self.want(w, h)
            self.want = None
            x0, y0, x1, y1 = max(0.0, x0), max(0.0, y0), min(w - 1.0, x1), min(h - 1.0, y1)
            if x1 - x0 < 8 or y1 - y0 < 8:
                return self.give(None)
            self.on = Follow(grey, (x0 * k, y0 * k, (x1 - x0) * k, (y1 - y0) * k))
            self.dist = self.z = None
            self.seen = True
            if self.ASK in self.script["inputs"]:
                self.script["ask"] = self.ASK
        elif self.on is not None:
            self.seen = self.on.update(grey)
        if self.on is None:
            return self.give(None)
        b = self.shown = tuple(v / k for v in self.on.box)
        if not self.seen:
            self.words = "lost: show it again or click another"
            return self.give(None)               # the app keeps aiming at the last place seen
        u, v, wide = b[0] + b[2] / 2.0, b[1] + b[3] / 2.0, (b[2] * b[3]) ** 0.5
        z = place.median_depth(depth, b, self.size, core=0.4)
        if z is not None:
            self.z, self.z_size = z, wide
        elif depth is not None:                  # too near, shiny or black: carry on from the last depth and the size
            if self.z is None:
                self.words = "no depth on this object"
                return self.give(None)
            z = self.z * self.z_size / max(1.0, wide)
        else:
            z = self._far(u, v, wide)
        self.words = "tracking  %.2f m" % z
        self.give(place.along(self.lens, u, v, z))

    def _far(self, u, v, wide):
        typed = self.input(self.ASK, 1.0, 0.05, 50.0)
        if self.dist is None or typed != self.typed:         # another distance typed: start again from it
            self.dist, self.typed = place.Distance(typed), typed
        ray = place.along(self.lens, u, v, 1.0)
        return self.dist.update(self.pose, ray, wide) / np.linalg.norm(ray)

    def draw(self, img):
        if self.shown is not None:
            view.box(img, self.shown, view.RED if self.seen else view.GREY, cross=self.seen)
        dark = "black picture: pick another Device" if int(img.max()) < 12 else ""
        view.status(img, dark or self.words, camera.device)
