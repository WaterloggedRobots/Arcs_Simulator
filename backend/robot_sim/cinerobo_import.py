"""CineRobo paths (WaterloggedRobots/CineRobo) opened as sandbox waypoints.

Three CineRobo JSON documents are recognised (File > Open or Import):

- "trajectory" (version 2): dense camera (CMOS) positions in CineRobo's world
  frame at a fixed `delta_t`, already timed by its jerk-limited path timing.
- "trajpoints" (version 2): a few camera positions, no timing (CineRobo fits a
  spline through them); timed here at `TRAJPOINTS_MPS` along the straight hops.
- its joint command export (`TimedRoute.to_command_document`): `points[].pose`
  are J1-J6 in radians (not a Cartesian pose), every `resampled.interval` s.

Positions become waypoints every `KEY_S` seconds of the source timing (the
points in between are passed as samples, so the waypoints' Bezier handles are
fitted to them); a trajpoints document keeps each of its points as a waypoint.
The camera aim follows CineRobo's contract (src/ik/coordinates.md):

- robot coordinates = world + O_w_r, O_w_r = (0, camera y at the initial pose
  J (0, 0, 90, 0, 90, 0) deg, 0);
- the camera is fixed to the tip (wrist3_Link, the sandbox's flange), pointing
  along world +x with +z up at that pose (zero CMOS offset: camera at the tip);
- metadata `object_position_world` (aim at it, `camera_up_world` up, default
  +z), else `camera_forward_world` (a fixed direction), else "free" (the
  initial tip rotation is kept).

The sandbox then bakes it its own way (arc-spaced samples, span timing).
"""

import numpy as np
from scipy.spatial.transform import Rotation as R

import robot_runtime as rr

INITIAL_Q = np.radians([0.0, 0.0, 90.0, 0.0, 90.0, 0.0])
KEY_S = 1.0             # a waypoint every this many seconds of a timed source
TRAJPOINTS_MPS = 0.2    # speed used to time an untimed trajpoints document
UP_DEFAULT = (0.0, 0.0, 1.0)
FORWARD_DEFAULT = (1.0, 0.0, 0.0)


def kind(data):
    """'trajectory' / 'trajpoints' / 'joints' for a CineRobo document, else None."""
    if not isinstance(data, dict):
        return None
    t = data.get("type")
    if t in ("trajectory", "trajpoints") and isinstance(data.get("waypoints"), (list, dict)):
        return t
    units = str(data.get("units") or "").lower()
    pts = data.get("points")
    if isinstance(pts, list) and "joint space" in units and pts and isinstance(pts[0], dict) and "pose" in pts[0]:
        return "joints"
    return None


def _forward_up(forward, up):
    """CineRobo's rotation_from_forward_up: local +z forward, +y up."""
    f = np.asarray(forward, dtype=float)
    f = f / np.linalg.norm(f)
    u = np.asarray(up, dtype=float)
    if np.linalg.norm(np.cross(f, u)) < 1e-8:
        u = np.array([0.0, 1.0, 0.0])
    u = u - np.dot(u, f) * f
    u = u / np.linalg.norm(u)
    return np.column_stack((np.cross(u, f), u, f))


def _fk_base(q):
    """Flange pose relative to the arm base for joints q (the hidden IK model)."""
    with rr._ik_lock:
        m = rr.robot_ik
        old = np.asarray(m.angle_vector(), dtype=float).copy()
        try:
            m.angle_vector(np.asarray(q, dtype=float))
            lnk = rr._ee_link(m)
            pos = np.asarray(lnk.worldpos(), dtype=float).reshape(3)
            Rm = np.asarray(lnk.worldrot(), dtype=float)
        finally:
            m.angle_vector(old)
    base_p, _ = rr.arm_base_pose()
    rb = rr._base_rot()
    return rb.inv().apply(pos - base_p), (rb.inv() * R.from_matrix(Rm)).as_matrix()


def _frame():
    """(world origin in robot coordinates, camera-from-tip rotation)."""
    tip_p, tip_R = _fk_base(INITIAL_Q)
    cam_R = _forward_up(FORWARD_DEFAULT, UP_DEFAULT)
    tip_from_cam = tip_R.T @ cam_R
    return np.array([0.0, tip_p[1], 0.0]), tip_from_cam


def _to_world(p_base, R_base):
    base_p, _ = rr.arm_base_pose()
    rb = rr._base_rot()
    return base_p + rb.apply(p_base), (rb * R.from_matrix(R_base))


def _cursor(p_base, R_base):
    """Sandbox waypoint (cursor) pose from a flange pose relative to the base."""
    pw, rw = _to_world(p_base, R_base)
    pos = pw + rw.apply(rr.CURSOR_POS_OFFSET["sim"])
    xyzw = rw.as_quat()
    return [float(v) for v in pos], [float(xyzw[3]), float(xyzw[0]), float(xyzw[1]), float(xyzw[2])]


def _positions(data):
    w = data.get("waypoints")
    if isinstance(w, dict):
        return np.column_stack([np.asarray(w[k], dtype=float) for k in ("x", "y", "z")])
    return np.asarray(w, dtype=float).reshape(-1, 3)


def _key_indices(times):
    keys = [0]
    for i in range(1, len(times) - 1):
        if times[i] - times[keys[-1]] >= KEY_S - 1e-9:
            keys.append(i)
    if len(times) > 1:
        if len(keys) > 1 and times[-1] - times[keys[-1]] < 0.35 * KEY_S:
            keys[-1] = len(times) - 1
        else:
            keys.append(len(times) - 1)
    return keys


def _cartesian_points(data, k):
    meta = data.get("metadata") or {}
    pos_w = _positions(data)
    if len(pos_w) < 2:
        raise ValueError("CineRobo %s: needs at least 2 points" % k)
    if k == "trajectory":
        dt = float(data.get("delta_t") or 0.0)
        if dt <= 0:
            raise ValueError("CineRobo trajectory: delta_t missing")
        times = np.arange(len(pos_w)) * dt
        keys = _key_indices(times)
    else:
        hops = np.linalg.norm(np.diff(pos_w, axis=0), axis=1)
        times = np.r_[0.0, np.cumsum(hops)] / TRAJPOINTS_MPS
        keys = list(range(len(pos_w)))
    origin, tip_from_cam = _frame()
    target = meta.get("object_position_world")
    up = meta.get("camera_up_world") or UP_DEFAULT
    fixed = meta.get("camera_forward_world")
    mode = meta.get("view_mode") or ("point" if target is not None else ("direction" if fixed is not None else "free"))
    _, tip_R0 = _fk_base(INITIAL_Q)
    keyset = set(keys)
    out = []
    for i, p in enumerate(pos_w):
        if mode == "point" and target is not None and np.linalg.norm(np.asarray(target, dtype=float) - p) > 1e-6:
            cam_R = _forward_up(np.asarray(target, dtype=float) - p, up)
            tip_R = cam_R @ tip_from_cam.T
        elif mode == "direction":
            tip_R = _forward_up(fixed or FORWARD_DEFAULT, up) @ tip_from_cam.T
        else:
            tip_R = tip_R0
        pos, wxyz = _cursor(p + origin, tip_R)
        rec = {"name": "p%03d" % i, "pos": pos, "wxyz": wxyz, "t": round(float(times[i]), 6),
               "is_waypoint": i in keyset}
        out.append(rec)
    return out


def _joint_points(data):
    pts = data.get("points") or []
    dt = float(((data.get("resampled") or {}).get("interval")) or 0.0)
    if dt <= 0:
        lap = float(data.get("estimated_seconds_per_lap") or 0.0)
        dt = lap / max(1, len(pts) - 1) if lap > 0 else 0.01
    times = np.arange(len(pts)) * dt
    keys = set(_key_indices(times))
    out = []
    for i, p in enumerate(pts):
        q = [float(v) for v in (p.get("pose") or p.get("joints"))[:6]]
        out.append({"name": str(p.get("name") or "p%03d" % i), "joints": q,
                    "t": round(float(times[i]), 6), "is_waypoint": i in keys})
    return out


def to_doc(data):
    """A sandbox motion document (points tagged is_waypoint, with times)."""
    k = kind(data)
    if k is None:
        raise ValueError("not a CineRobo document")
    if k == "joints":
        pts = _joint_points(data)
    else:
        pts = _cartesian_points(data, k)
    label = (data.get("metadata") or {}).get("label") or data.get("name") or k
    n_wp = sum(1 for p in pts if p["is_waypoint"])
    print("CineRobo %s %r: %d points -> %d waypoints, %.2f s" % (k, label, len(pts), n_wp, pts[-1]["t"]))
    return {"points": pts, "total_pts": len(pts), "cinerobo": k}
