"""The camera's lens, where it was when a picture was taken, and how far a clicked thing is.

The app tells every script where the camera is (`app`, see README.md): a webcam's distances come out better with it.
"""
import math
import time
from collections import deque

import numpy as np

CAMERA_DELAY_S = 0.06        # a picture reaches the script about this long after it was taken


def number(v, default, low, high):
    """An input as a number inside its limits; anything else gives the default."""
    if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v):
        return default
    return min(high, max(low, float(v)))


def lens_from_view(size, hfov, vfov):
    """(fx, fy, cx, cy) in pixels of a camera whose picture is this many degrees wide and high."""
    w, h = size
    return w / 2.0 / math.tan(math.radians(hfov) / 2.0), h / 2.0 / math.tan(math.radians(vfov) / 2.0), w / 2.0, h / 2.0


def view_of(size, lens):
    """(HFOV, VFOV) in degrees of a lens (fx, fy, cx, cy)."""
    return tuple(math.degrees(2.0 * math.atan(s / 2.0 / f)) for s, f in zip(size, lens))


def other_view(degrees, along_it, other):
    """The field of view the other way, for square pixels: other_view(HFOV, width, height) is VFOV."""
    return math.degrees(2.0 * math.atan(math.tan(math.radians(degrees) / 2.0) * other / along_it))


def along(lens, u, v, z):
    """A pixel at this depth, in the camera's frame (x right, y down, z forward)."""
    fx, fy, cx, cy = lens
    return np.array([(u - cx) * z / fx, (v - cy) * z / fy, z])


class Poses:
    """The camera's poses of the last second, from the app."""

    def __init__(self):
        self._all = deque(maxlen=60)

    def add(self, app):
        if app and app.get("camera") and (not self._all or app["time"] > self._all[-1][0]):
            self._all.append((app["time"], np.array(app["camera"], float), bool(app.get("camera_moving"))))

    def at(self, taken):
        """(matrix, moving) when a picture was taken, or None without the app."""
        if not self._all or time.time() - self._all[-1][0] > 1.0:
            return None
        return min(self._all, key=lambda p: abs(p[0] - (taken - CAMERA_DELAY_S)))[1:]


def median_depth(depth, box, size, core=0.5, near=0.15, far=8.0):
    """The median depth (m) in the middle of a box (x, y, w, h), or None."""
    if depth is None:
        return None
    x, y, bw, bh = box
    dh, dw = depth.shape[:2]
    sx, sy, m = dw / float(size[0]), dh / float(size[1]), (1.0 - core) / 2.0     # depth may have another size
    patch = depth[max(0, int((y + bh * m) * sy)):min(dh, int((y + bh * (1 - m)) * sy) + 1),
                  max(0, int((x + bw * m) * sx)):min(dw, int((x + bw * (1 - m)) * sx) + 1)]
    vals = patch[(patch > near) & (patch < far)]
    return float(np.median(vals)) if vals.size >= 5 else None


class Distance:
    """How far a tracked thing is, for a camera without depth.

    It starts with a typed distance. When the arm carries the camera and the thing stands still, it is seen from several
    places: the lines of sight cross where it is. When it moves on its own, its size in the picture tells how much nearer or
    farther it went. Everything in metres and in the world's frame.
    """
    NEW_PLACE_M = 0.015      # the camera went at least this far: another line of sight
    START_ERROR = 0.35       # the typed distance may be this much off (a share of it)
    STILL_DEG, MOVING_DEG = 0.35, 1.5    # how exact a line of sight is, with the camera still / moving
    MOVED_DEG = 1.2          # seen this far from where it was, with the camera still: it moved itself

    def __init__(self, start):
        self.start = float(start)
        self.lines = []      # (camera place, direction, error in degrees)
        self.point = None    # where it is
        self.size = None     # its size in the picture at `at`
        self.at = float(start)

    @property
    def views(self):
        return len(self.lines)

    def update(self, pose, ray, size):
        """The distance along `ray` (camera's frame, any length) for a thing `size` pixels wide."""
        ray = np.asarray(ray, float) / np.linalg.norm(ray)
        if self.size is None:
            self.size = size
        by_size = self.at * self.size / max(1e-6, size)
        if pose is None:                             # nobody tells where the camera is
            return by_size
        m, moving = pose
        c, d = m[:3, 3], m[:3, :3] @ ray
        if not self.lines:
            self._restart(c, d, by_size, size)
            return self.at
        away = np.linalg.norm(c - self.lines[-1][0])
        angle = self._angle(c, d)
        if away < 0.004 and not moving:
            if angle > self.MOVED_DEG or abs(math.log(self.at / by_size)) > 0.12:
                self._restart(c, d, by_size, size)
        elif angle > (4 if moving else 2.5) * self.MOVED_DEG + math.degrees(math.atan2(away * self.START_ERROR, self.at)) / math.sqrt(self.views):
            self._restart(c, d, by_size, size)       # not where it can be if it had stood still
        elif all(np.linalg.norm(c - l[0]) >= self.NEW_PLACE_M for l in self.lines):
            self.lines.append((c.copy(), d, self.MOVING_DEG if moving else self.STILL_DEG))
            if len(self.lines) > 60:
                del self.lines[1]
            self._cross()
            self.at, self.size = float(np.linalg.norm(self.point - c)), size
        # the nearest place on today's line of sight to where it is
        return max(0.05, float(np.dot(self.point - c, d)))

    def _angle(self, c, d):
        to = self.point - c
        return math.degrees(math.acos(min(1.0, max(-1.0, float(np.dot(to, d) / max(1e-9, np.linalg.norm(to)))))))

    def _restart(self, c, d, dist, size):
        self.at, self.size, self.start = dist, size, dist
        self.lines = [(c.copy(), d, self.STILL_DEG)]
        self.point = c + d * dist

    def _cross(self):
        """The place nearest to all lines of sight, held by the start distance until they tell more."""
        c0, d0, _ = self.lines[0]
        for _ in range(3):
            along0 = np.outer(d0, d0) / (self.START_ERROR * self.start) ** 2
            a, b = along0.copy(), along0 @ (c0 + d0 * self.start)
            for c, d, err in self.lines:
                off = (np.eye(3) - np.outer(d, d)) / (math.radians(err) * max(0.05, np.linalg.norm(self.point - c))) ** 2
                a += off
                b += off @ c
            self.point = np.linalg.solve(a, b)
