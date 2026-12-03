# version: beta_091701
# prior bake timing: 0916 (diamond ±1e-4 clamp; see project memory)
"""
Bake preview samples + IK along editor waypoints.
Samples are NOT editor waypoints.

Future motion fields (unused now, reserved):
  sample["t"], sample["speed"], sample["accel"]
  path["defaults"a]["speed"], path["defaults"]["accel"]
"""
import json
import math
import threading
import time
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation as R
from scipy.spatial.transform import Slerp

import app_paths
import arms
import waypoints as wp
import robot_runtime as rr

SPACING_DEFAULT = 0.05
JOINT_JUMP_MAX = 0.5

COLOR_PENDING = (255, 160, 40)
COLOR_OK = (80, 220, 80)
COLOR_FAIL = (220, 60, 60)
COLOR_FK = (74, 163, 255)

spacing = SPACING_DEFAULT
import_raw_json = False
segments = []          # list of segment dicts, index i = wp i → i+1
sample_handles = []
_bake_generation = 0

# Export is manual via File > Export. Bake does not write files.
export_path = False
EXPORT_NAME = "export.json"
SAVE_NAME = "path.arcspath"
DEFAULT_ACC = 0.2
baked_hops = []
baked_points = []
_speed_valid = False
LINEAR_C1 = [1.0 / 3.0, 1.0 / 3.0]
LINEAR_C2 = [2.0 / 3.0, 2.0 / 3.0]
custom_curves = {}
clipboard = None
DEFAULT_BLEND = 0.0
DEFAULT_SPEED = 0.05
FORMAT_VERSION = "beta.0904"
BAKE_SEED_DEG = [0.0, 0.0, 90.0, 90.0, 0.0, 0.0]
_tl_cache = None


def _as3(x, default=(0.0, 0.0, 0.0)):
    if x is None:
        return np.array(default, dtype=float)
    flat = []

    def walk(v):
        if v is None:
            return
        if isinstance(v, (list, tuple)):
            for y in v:
                walk(y)
            return
        if isinstance(v, np.ndarray):
            if v.dtype == object:
                for y in v.reshape(-1):
                    walk(y)
            else:
                for y in np.asarray(v, dtype=float).reshape(-1):
                    flat.append(float(y))
            return
        try:
            flat.append(float(v))
        except Exception:
            pass

    walk(x)
    if len(flat) < 3:
        print("path_bake bad xyz", type(x), getattr(x, "shape", None), x)
        return np.array(default, dtype=float)
    return np.array(flat[:3], dtype=float)


def _as4(x, default=(1.0, 0.0, 0.0, 0.0)):
    if x is None:
        return np.array(default, dtype=float)
    arr = np.asarray(x, dtype=object)
    flat = []
    try:
        flat = [float(v) for v in np.asarray(x, dtype=float).reshape(-1)]
    except Exception:
        if arr.dtype == object:
            for v in arr.reshape(-1):
                try:
                    flat.extend(np.asarray(v, dtype=float).reshape(-1).tolist())
                except Exception:
                    pass
    if len(flat) < 4:
        return np.array(default, dtype=float)
    return np.array(flat[:4], dtype=float)


def _wxyz_to_xyzw(wxyz):
    w, x, y, z = _as4(wxyz)
    return np.array([x, y, z, w], dtype=float)


def _xyzw_to_wxyz(xyzw):
    x, y, z, w = np.asarray(xyzw, dtype=float).reshape(4)
    return np.array([w, x, y, z], dtype=float)


def _slerp_wxyz(w0, w1, u):
    r0 = R.from_quat(_wxyz_to_xyzw(w0))
    r1 = R.from_quat(_wxyz_to_xyzw(w1))
    slerp = Slerp([0.0, 1.0], R.concatenate([r0, r1]))
    return _xyzw_to_wxyz(slerp([float(np.clip(u, 0.0, 1.0))]).as_quat()[0])


# ---------------------------------------------------------------------------
# Rotation between keyframes. Each span used to blend straight from one
# keyframe's rotation to the next (slerp by distance): the camera turned at a
# constant rate inside a span and changed rate at once at every keyframe, the
# biggest acceleration spikes on the arm (CineRobo's figure-eight: turning-rate
# changes 438 deg/s^2 within 0.1 s of a keyframe, 47 mid-span). Now each span
# is a cubic Bezier on rotations (De Casteljau with world-frame slerps) whose
# end turning rates are shared with the neighbouring spans, so the turning rate
# carries on through each keyframe (C1 in distance). A keyframe next to a span
# that doesn't turn (or a dwell, a Force FK span, a span under 1 mm) gets rate
# 0, so still stretches stay still; the path's ends keep the span's own rate.
SMOOTH_ROTATION = True
_ROT_STILL = np.radians(0.05)


def _rot_of(i):
    return R.from_quat(_wxyz_to_xyzw(_as4(wp.waypoints[i].get("wxyz"))))


def _span_len(j):
    if j < 0 or j + 1 >= len(wp.waypoints):
        return None
    try:
        pts = np.asarray(_segment_curve_pts(j), dtype=float).reshape(-1, 3)
        return float(np.sum(np.linalg.norm(np.diff(pts, axis=0), axis=1))) if len(pts) >= 2 else 0.0
    except Exception:
        return None


def _span_turn(j):
    """(world rotation vector of the span's turn, length) or None (no span);
    the vector is None when the span is still (no turn, dwell, Force FK, short)."""
    L = _span_len(j)
    if L is None:
        return None
    a, b = wp.waypoints[j], wp.waypoints[j + 1]
    if L < 1e-3 or _seg_force_fk(j) or _same_pose(a, b):
        return (None, L)
    d = (_rot_of(j + 1) * _rot_of(j).inv()).as_rotvec()
    if np.linalg.norm(d) < _ROT_STILL:
        return (None, L)
    return (d, L)


def _kf_rate(k):
    """World turning rate (rad per metre of path) at keyframe k."""
    left, right = _span_turn(k - 1), _span_turn(k)
    if left is None and right is None:
        return np.zeros(3)
    if left is None:
        return np.zeros(3) if right[0] is None else right[0] / right[1]
    if right is None:
        return np.zeros(3) if left[0] is None else left[0] / left[1]
    if left[0] is None or right[0] is None:
        return np.zeros(3)
    dl, Ll = left[0] / left[1], left[1]
    dr, Lr = right[0] / right[1], right[1]
    return (dl * Lr + dr * Ll) / (Ll + Lr)


def _rot_ctx(i):
    """What span i's rotations depend on besides its own sig: the keyframes either side."""
    out = []
    for j in (i - 1, i + 2):
        if 0 <= j < len(wp.waypoints):
            w = wp.waypoints[j]
            out.append((tuple(np.round(_as3(w.get("pos")), 5)), tuple(np.round(_as4(w.get("wxyz")), 5)),
                        bool(w.get("force_fk"))))
        else:
            out.append(None)
    if i - 1 >= 0:
        out.append(_wp_sig(i - 1))
    if i + 1 < len(wp.waypoints) - 1:
        out.append(_wp_sig(i + 1))
    return (bool(SMOOTH_ROTATION), tuple(out))


def _wslerp(a, b, t):
    return R.from_rotvec(float(t) * (b * a.inv()).as_rotvec()) * a


def _span_rotations(i, us):
    """wxyz at arc fractions us along span i."""
    a, b = wp.waypoints[i], wp.waypoints[i + 1]
    w0, w1 = _as4(a.get("wxyz")), _as4(b.get("wxyz", a.get("wxyz")))
    turn = _span_turn(i) if SMOOTH_ROTATION else None
    if turn is None or turn[0] is None:
        return [_slerp_wxyz(w0, w1, u) for u in us]
    L = turn[1]
    r0, r3 = _rot_of(i), _rot_of(i + 1)
    r1 = R.from_rotvec(_kf_rate(i) * L / 3.0) * r0
    r2 = R.from_rotvec(-_kf_rate(i + 1) * L / 3.0) * r3
    out = []
    for u in us:
        u = float(np.clip(u, 0.0, 1.0))
        p01, p12, p23 = _wslerp(r0, r1, u), _wslerp(r1, r2, u), _wslerp(r2, r3, u)
        q = _wslerp(_wslerp(p01, p12, u), _wslerp(p12, p23, u), u)
        out.append(_xyzw_to_wxyz(q.as_quat()))
    out[0], out[-1] = _as4(w0), _as4(w1)
    return out


def _wp_sig(i):
    w = wp.waypoints[i]
    nxt = wp.waypoints[i + 1] if i + 1 < len(wp.waypoints) else None
    return (
        tuple(np.round(_as3(w.get("pos")), 5)),
        tuple(np.round(_as4(w.get("wxyz")), 5)),
        tuple(np.round(_as3(w.get("out_ctrl_pos")), 5)) if w.get("out_ctrl_pos") is not None else None,
        tuple(np.round(_as3(nxt.get("in_ctrl_pos")), 5)) if nxt is not None and nxt.get("in_ctrl_pos") is not None else None,
        bool(w.get("force_fk")),
        bool(w.get("q_dirty")),
    )


def _dense_cubic(p1, p2, c1, c2, n=80):
    if hasattr(wp, "make_arc_with_controls"):
        return np.asarray(wp.make_arc_with_controls(p1, p2, c1, c2, num_points=n), dtype=float)
    t = np.linspace(0, 1, n).reshape(-1, 1)
    p1, p2, c1, c2 = map(_as3, (p1, p2, c1, c2))
    return (
        (1 - t) ** 3 * p1
        + 3 * (1 - t) ** 2 * t * c1
        + 3 * (1 - t) * t ** 2 * c2
        + t ** 3 * p2
    )


def _polyline_samples(pts, spacing_m):
    pts = np.asarray(pts, dtype=float)
    if pts.ndim == 1:
        if pts.size % 3 == 0:
            pts = pts.reshape(-1, 3)
        else:
            pts = _as3(pts).reshape(1, 3)
    elif pts.ndim >= 2:
        pts = pts.reshape(-1, pts.shape[-1])[:, :3]
    if len(pts) < 2:
        return pts.copy(), np.array([0.0])
    seg = np.linalg.norm(np.diff(pts, axis=0), axis=1)
    s = np.concatenate([[0.0], np.cumsum(seg)])
    total = float(s[-1])
    if total < 1e-9:
        return pts[:1].copy(), np.array([0.0])
    out_s = [0.0]
    d = spacing_m
    # Interiors only while a full spacing step still fits. Endpoints always kept,
    # so a short span (or huge spacing) bakes as waypoint-to-waypoint with 0 ticks.
    while d < total - 0.55 * spacing_m:
        out_s.append(d)
        d += spacing_m
    if out_s[-1] < total - 1e-9:
        out_s.append(total)
    out_s = np.array(out_s, dtype=float)
    xyz = np.empty((len(out_s), 3), dtype=float)
    for k, sk in enumerate(out_s):
        j = int(np.searchsorted(s, sk, side="right") - 1)
        j = max(0, min(j, len(seg) - 1))
        span = seg[j] if seg[j] > 1e-12 else 1.0
        u = (sk - s[j]) / span
        xyz[k] = pts[j] * (1 - u) + pts[j + 1] * u
    return xyz, out_s / total


def _point_seg_dist(p, a, b):
    a = np.asarray(a, dtype=float).reshape(3)
    b = np.asarray(b, dtype=float).reshape(3)
    p = np.asarray(p, dtype=float).reshape(3)
    ab = b - a
    den = float(np.dot(ab, ab))
    if den < 1e-18:
        return float(np.linalg.norm(p - a))
    u = max(0.0, min(1.0, float(np.dot(p - a, ab)) / den))
    return float(np.linalg.norm(p - (a + u * ab)))


def _rdp_indices(pts, eps):
    """Ramer–Douglas–Peucker vertex set. Min points for chord error ≤ eps."""
    pts = np.asarray(pts, dtype=float).reshape(-1, 3)
    n = len(pts)
    if n <= 2:
        return list(range(n))
    keep = {0, n - 1}

    def rec(i0, i1):
        if i1 - i0 < 2:
            return
        maxd, maxi = -1.0, i0
        a, b = pts[i0], pts[i1]
        for i in range(i0 + 1, i1):
            d = _point_seg_dist(pts[i], a, b)
            if d > maxd:
                maxd, maxi = d, i
        if maxd > eps:
            keep.add(maxi)
            rec(i0, maxi)
            rec(maxi, i1)

    rec(0, n - 1)
    return sorted(keep)


def _curvature_min_count(pts, spacing_m):
    """Min samples from local radius / sagitta, capped by spacing count.

    For radius R and allowed chord error ε:
        θ = 2 acos(clamp(1 - ε/R, -1, 1))
        Δs ≈ R θ
    Flat spans (R → ∞) need only the two endpoints.
    """
    pts = np.asarray(pts, dtype=float).reshape(-1, 3)
    if len(pts) < 2:
        return 2
    seg = np.linalg.norm(np.diff(pts, axis=0), axis=1)
    length = float(np.sum(seg))
    spacing_m = max(1e-4, float(spacing_m))
    n_cap = len(_polyline_samples(pts, spacing_m)[0])
    n_cap = max(2, int(n_cap))
    eps = max(0.002, min(0.5 * spacing_m, 0.02))
    n_rdp = max(2, len(_rdp_indices(pts, eps)))
    # Also estimate from discrete curvature: n ≈ 1 + Σ ds / (2 √(2 R ε))
    extra = 0.0
    for i in range(1, len(pts) - 1):
        v0 = pts[i] - pts[i - 1]
        v1 = pts[i + 1] - pts[i]
        l0 = float(np.linalg.norm(v0))
        l1 = float(np.linalg.norm(v1))
        if l0 < 1e-9 or l1 < 1e-9:
            continue
        cross = np.cross(v0, v1)
        sin_a = float(np.linalg.norm(cross)) / (l0 * l1)
        sin_a = min(1.0, max(0.0, sin_a))
        if sin_a < 1e-6:
            continue
        # R ≈ ds / θ, θ ≈ sin_a for small angles
        ds = 0.5 * (l0 + l1)
        radius = ds / max(sin_a, 1e-6)
        if radius < 1e-4:
            extra += 1.0
            continue
        if eps >= radius:
            extra += 1.0
            continue
        theta = 2.0 * math.acos(max(-1.0, min(1.0, 1.0 - eps / radius)))
        step = max(radius * theta, 1e-4)
        extra += ds / step
    n_curve = 2 + int(math.ceil(extra))
    n_min = max(2, min(n_cap, max(n_rdp, n_curve if extra > 0.35 else n_rdp)))
    if length < 0.5 * spacing_m:
        return 2
    return n_min


def _arc_length_samples(pts, n):
    pts = np.asarray(pts, dtype=float).reshape(-1, 3)
    n = max(2, int(n))
    if len(pts) < 2:
        p = pts[0] if len(pts) else np.zeros(3)
        return np.vstack([p, p]), np.array([0.0, 1.0])
    seg = np.linalg.norm(np.diff(pts, axis=0), axis=1)
    s = np.concatenate([[0.0], np.cumsum(seg)])
    total = float(s[-1])
    if total < 1e-9:
        return np.vstack([pts[0], pts[-1]]), np.array([0.0, 1.0])
    out_s = np.linspace(0.0, total, n)
    xyz = np.empty((n, 3), dtype=float)
    for k, sk in enumerate(out_s):
        j = int(np.searchsorted(s, sk, side="right") - 1)
        j = max(0, min(j, len(seg) - 1))
        span = seg[j] if seg[j] > 1e-12 else 1.0
        u = (sk - s[j]) / span
        xyz[k] = pts[j] * (1 - u) + pts[j + 1] * u
    return xyz, out_s / total


def _fill_segment_n(i, n):
    """Rebuild samples for segment i with exactly n points (including ends)."""
    a = wp.waypoints[i]
    b = wp.waypoints[i + 1]
    if _same_pose(a, b):
        segments[i] = _build_segment(i)
        return segments[i]
    pts = _segment_curve_pts(i)
    n = max(2, int(n))
    xyz, u = _arc_length_samples(pts, n)
    w0 = _as4(a.get("wxyz"))
    w1 = _as4(b.get("wxyz", w0))
    pts = np.asarray(pts, dtype=float).reshape(-1, 3)
    length = float(np.sum(np.linalg.norm(np.diff(pts, axis=0), axis=1))) if len(pts) >= 2 else 0.0
    s_abs = np.asarray(u, dtype=float).reshape(-1) * max(length, 1e-9)
    old = segments[i] if i < len(segments) else {}
    rots = _span_rotations(i, u)
    samples = [_empty_sample(xyz[k], rots[k], u[k], s_abs[k]) for k in range(len(xyz))]
    segments[i] = {
        "i0": i,
        "i1": i + 1,
        "status": "pending",
        "spacing": float(spacing),
        "sig": (_wp_sig(i), _wp_sig(i + 1)),
        "samples": samples,
        "fail_index": None,
        "speed": None,
        "accel": None,
        "dwell": False,
        "length": float(length),
        "transition": old.get("transition") if old else None,
        "rot_ctx": _rot_ctx(i),
    }
    _aim_samples_at_track(i, samples)
    segments[i]["samples"] = samples
    return segments[i]


def _segment_curve_pts(i):
    a = wp.waypoints[i]
    b = wp.waypoints[i + 1]
    p1 = _as3(a.get("pos"))
    p2 = _as3(b.get("pos"))
    ca = str(a.get("clip_id") or "")
    cb = str(b.get("clip_id") or "")
    if ca != cb:
        return np.stack([p1, p2], axis=0)
    c1 = a.get("out_ctrl_pos")
    c2 = b.get("in_ctrl_pos")
    if c1 is None or c2 is None:
        return np.stack([p1, p2], axis=0)
    return _dense_cubic(p1, p2, c1, c2)


def _track_on(rec):
    return bool(rec and rec.get("on") and rec.get("name"))


def _same_track(a, b):
    if str(a.get("name") or "").strip().lower() != str(b.get("name") or "").strip().lower():
        return False
    for key in ("offset", "pos_offset"):
        va = np.asarray(a.get(key) or [0.0, 0.0, 0.0], dtype=float).reshape(-1)[:3]
        vb = np.asarray(b.get(key) or [0.0, 0.0, 0.0], dtype=float).reshape(-1)[:3]
        if not np.allclose(va, vb, atol=1e-6):
            return False
    return True


def _track_spec_for_seg(i):
    """Look At for span i, only when both of its waypoints aim at the same
    target with the same offsets; any other span keeps its normal rotation."""
    wps = wp.waypoints
    if not (0 <= i and i + 1 < len(wps)):
        return None
    a = wps[i].get("track_object") or {}
    b = wps[i + 1].get("track_object") or {}
    if _track_on(a) and _track_on(b) and _same_track(a, b):
        return a
    return None


def _quat_angle(q1, q2):
    q1 = np.asarray(q1, dtype=float).reshape(4)
    q2 = np.asarray(q2, dtype=float).reshape(4)
    n = np.linalg.norm(q1) * np.linalg.norm(q2)
    if n < 1e-12:
        return np.pi
    return 2.0 * np.arccos(min(1.0, abs(float(np.dot(q1, q2))) / n))


_INFER_TOL = np.radians(1.0)


def _infer_track(w, offsets):
    """Target name whose Look At reproduces the waypoint's saved rotation."""
    if w.get("pos") is None or w.get("wxyz") is None:
        return None
    best = None
    for obj in getattr(wp, "scene_objects", None) or []:
        name = obj.get("name")
        if not name:
            continue
        for off, pos_off in offsets:
            aim = rr.look_at_wxyz_offset(w["pos"], name, off, pos_off)
            if aim is None:
                continue
            ang = _quat_angle(aim, w["wxyz"])
            if ang < _INFER_TOL and (best is None or ang < best[0]):
                best = (ang, name, off, pos_off)
    return best


def _fill_missing_track_records():
    """Rebuild Look At for waypoints that never saved it (added before it was
    stored per waypoint) from their own rotation: a waypoint whose rotation
    is exactly the Look At aim at some object gets that object as its target.
    Records that point at the wrong object for the saved rotation, while it
    matches another object exactly, are corrected the same way."""
    if not hasattr(rr, "look_at_wxyz_offset"):
        return
    cur = rr.track_status() if hasattr(rr, "track_status") else {}
    cur_off = (list((cur or {}).get("offset") or [0.0, 0.0, 0.0]),
               list((cur or {}).get("pos_offset") or [0.0, 0.0, 0.0]))
    for w in wp.waypoints:
        rec = w.get("track_object")
        if rec is not None and not _track_on(rec):
            continue
        offsets = [cur_off]
        if rec and rec.get("name") and hasattr(rr, "_track_target_pos") and rr._track_target_pos(rec.get("name")) is not None:
            continue  # its own target and offsets are trusted (_reaim_waypoints turns it to match)
        if rec:
            own = (list(rec.get("offset") or [0.0, 0.0, 0.0]), list(rec.get("pos_offset") or [0.0, 0.0, 0.0]))
            aim = rr.look_at_wxyz_offset(w.get("pos"), rec.get("name"), own[0], own[1]) if w.get("pos") is not None else None
            if aim is not None and w.get("wxyz") is not None and _quat_angle(aim, w["wxyz"]) < _INFER_TOL:
                continue
            offsets = [own, cur_off]
        hit = _infer_track(w, offsets)
        if hit is None:
            continue
        _, name, off, pos_off = hit
        w["track_object"] = {"on": True, "added": True, "name": name,
                             "offset": list(off), "pos_offset": list(pos_off)}


_REAIM_TOL = np.radians(1.0)


def _reaim_waypoints():
    """A waypoint whose Look At (its own target and offsets) no longer gives
    its saved rotation (the offset was changed after it was placed) is turned
    to its aim, with new joints. Its span's samples were aimed while its
    joints kept the old rotation, and the IK of the next sample failed."""
    if not hasattr(rr, "look_at_wxyz_offset"):
        return 0
    n = 0
    for idx, w in enumerate(list(wp.waypoints)):
        rec = w.get("track_object") or {}
        if not _track_on(rec) or w.get("pos") is None or w.get("wxyz") is None:
            continue
        aim = rr.look_at_wxyz_offset(w["pos"], rec.get("name"), rec.get("offset"), rec.get("pos_offset"), t=w.get("t"))
        if aim is None or _quat_angle(aim, w["wxyz"]) < _REAIM_TOL:
            continue
        q = None
        try:
            ee_pos, ee_wxyz = rr._ee_from_cursor(w["pos"], aim, "sim")
            q = rr._ik_to_pose(ee_pos, ee_wxyz, seed=w.get("q"))
        except Exception as e:
            print("re-aim waypoint", idx, "IK failed:", e)
        print("bake: waypoint %d turned %.0f deg to its Look At" % (idx, np.degrees(_quat_angle(aim, w["wxyz"]))))
        wp.move_waypoint(idx, w["pos"], wxyz=np.asarray(aim, dtype=np.float32), q=q)
        if q is None:
            w["q"] = None
            w["q_dirty"] = True
        n += 1
    return n


def _aim_samples_at_track(i, samples):
    spec = _track_spec_for_seg(i)
    if not spec or not hasattr(rr, "look_at_wxyz_offset"):
        return
    animated = _seg_anim_name(i) is not None
    t0 = t1 = None
    if animated:
        t0 = float(wp.waypoints[i].get("t") or 0.0)
        t1 = float(wp.waypoints[i + 1].get("t") or t0)
    for sm in samples or []:
        if sm.get("pos") is None:
            continue
        t = None
        if animated:
            # An animated target: where it is at the sample's time (its frame's
            # time, else its place along the span; _reaim_animated_spans puts
            # it right once the times are set).
            t = sm.get("t")
            if t is None:
                t = t0 + float(sm.get("u") or 0.0) * (t1 - t0)
        wxyz = rr.look_at_wxyz_offset(sm["pos"], spec.get("name"), spec.get("offset"), spec.get("pos_offset"), t=t)
        if wxyz is not None:
            sm["wxyz"] = np.asarray(wxyz, dtype=float).reshape(4)


def _animate():
    try:
        import animate
        return animate
    except Exception:
        return None


def _seg_anim_name(i):
    """The Look At target of span i when it is an object with an animation, else None."""
    spec = _track_spec_for_seg(i)
    an = _animate()
    if not spec or an is None:
        return None
    name = spec.get("name")
    return name if an.is_animated_name(name) else None


def _anim_sig(i):
    name = _seg_anim_name(i)
    an = _animate()
    return None if name is None or an is None else an.signature_name(name)


def _reaim_animated_spans():
    """After the sample times are set: samples of a span aimed at an animated
    target are aimed where the target is at their time (the times may differ
    from the estimate the IK used), with new IK where the aim changed.
    Returns the index of a span that then failed, else None."""
    for i, seg in enumerate(segments):
        if seg.get("status") != "ok" or _seg_anim_name(i) is None:
            continue
        spec = _track_spec_for_seg(i)
        sms = seg.get("samples") or []
        seed = None
        for k, sm in enumerate(sms):
            if sm.get("q") is None:
                continue
            if k == 0 or k == len(sms) - 1 or sm.get("pos") is None or sm.get("t") is None:
                seed = sm["q"]
                continue  # the waypoints: aimed at their own times by _reaim_waypoints
            aim = rr.look_at_wxyz_offset(sm["pos"], spec.get("name"), spec.get("offset"), spec.get("pos_offset"), t=sm["t"])
            if aim is None or _quat_angle(aim, sm.get("wxyz")) < np.radians(0.1):
                seed = sm["q"]
                continue
            sm["wxyz"] = np.asarray(aim, dtype=float).reshape(4)
            q = _ik_sample(sm, seed if seed is not None else sm["q"], allow_jump=False, fresh=False)
            if q is None or _over_limit(q) is not None:
                print("bake fail seg", i, "sample", k, "re-aimed at the animated target")
                seg["status"] = "fail"
                seg["fail_index"] = k
                return i
            sm["q"] = q
            seed = q
    return None


def _look_bar(t0, t1, spec, single=False):
    return {
        "t0": float(t0),
        "t1": float(t1),
        "name": str(spec.get("name") or ""),
        "tool": str(spec.get("tool") or ""),
        "offset": [float(v) for v in list(spec.get("offset") or [0.0, 0.0, 0.0])[:3]],
        "pos_offset": [float(v) for v in list(spec.get("pos_offset") or [0.0, 0.0, 0.0])[:3]],
        "single": bool(single),
    }


def update_look_bars():
    """Look At timeline bars, rebuilt on bake only: one bar per run of spans
    aimed at the same target with the same offset (same rule the bake uses to
    aim samples). A waypoint with Look At on that shares it with neither
    neighbour still gets a thin "single" bar at its time."""
    bars = []
    wps = wp.waypoints
    covered = set()
    last_spec = None
    for i in range(max(0, len(wps) - 1)):
        spec = _track_spec_for_seg(i)
        if not spec:
            continue
        t0, t1 = wps[i].get("t"), wps[i + 1].get("t")
        if t0 is None or t1 is None:
            continue
        covered.update((i, i + 1))
        t0, t1 = float(min(t0, t1)), float(max(t0, t1))
        if bars and last_spec is not None and _same_track(last_spec, spec) and abs(bars[-1]["t1"] - t0) < 1e-6:
            bars[-1]["t1"] = t1
        else:
            bars.append(_look_bar(t0, t1, spec))
        last_spec = spec
    for i, w in enumerate(wps):
        rec = w.get("track_object") or {}
        if i in covered or not _track_on(rec) or w.get("t") is None:
            continue
        t = float(w.get("t"))
        bars.append(_look_bar(t, t, rec, single=True))
    bars.sort(key=lambda b: (b["t0"], b["t1"]))
    wp.look_bars = bars
    return bars


def _empty_sample(pos, wxyz, u, s_abs):
    return {
        "pos": _as3(pos),
        "wxyz": _as4(wxyz),
        "u": float(u),
        "s": float(s_abs),
        "q": None,
        "t": None,
        "speed": None,
        "accel": None,
    }


def _same_pose(a, b, pos_eps=1e-4, quat_eps=1e-3):
    pa = _as3(a.get("pos"))
    pb = _as3(b.get("pos"))
    if float(np.linalg.norm(pa - pb)) > pos_eps:
        return False
    qa = np.asarray(_as4(a.get("wxyz")), dtype=float)
    qb = np.asarray(_as4(b.get("wxyz")), dtype=float)
    if qa[0] < 0:
        qa = -qa
    if qb[0] < 0:
        qb = -qb
    return float(np.linalg.norm(qa - qb)) <= quat_eps


def _seg_force_fk(i):
    return bool(i < len(wp.waypoints) and wp.waypoints[i].get("force_fk"))


def _home_q():
    try:
        return np.deg2rad(np.array(rr.HOME_Q_DEG, dtype=float)).reshape(-1)[:6]
    except Exception:
        return bake_seed_q()


def _usable_wp_q(w):
    if not w or w.get("q") is None or w.get("q_dirty"):
        return None
    return np.asarray(w.get("q"), dtype=float).reshape(-1)[:6]


def _prev_knot_q(i, seed=None):
    if i > 0 and i - 1 < len(segments):
        sms = segments[i - 1].get("samples") or []
        for sm in reversed(sms):
            if sm.get("q") is not None:
                return np.asarray(sm["q"], dtype=float).reshape(-1)[:6]
    if i > 0 and i - 1 < len(wp.waypoints):
        q = _usable_wp_q(wp.waypoints[i - 1])
        if q is not None:
            return q
    return None if seed is None else np.asarray(seed, dtype=float).reshape(-1)[:6]


def _build_segment(i):
    a = wp.waypoints[i]
    b = wp.waypoints[i + 1]
    if _seg_force_fk(i):
        w0 = _as4(a.get("wxyz"))
        samples = [
            _empty_sample(_as3(a.get("pos")), w0, 0.0, 0.0),
            _empty_sample(_as3(b.get("pos")), _as4(b.get("wxyz", w0)), 1.0, 0.0),
        ]
        qa = a.get("q")
        qb = b.get("q")
        if qa is not None and not a.get("q_dirty"):
            samples[0]["q"] = np.asarray(qa, dtype=float).reshape(-1)[:6]
        if qb is not None and not b.get("q_dirty"):
            samples[-1]["q"] = np.asarray(qb, dtype=float).reshape(-1)[:6]
        _aim_samples_at_track(i, samples)
        ready = samples[0].get("q") is not None and samples[-1].get("q") is not None
        return {
            "i0": i,
            "i1": i + 1,
            "status": "pending",
            "spacing": float(spacing),
            "sig": (_wp_sig(i), _wp_sig(i + 1)),
            "samples": samples,
            "fail_index": None,
            "speed": None,
            "accel": None,
            "dwell": False,
            "force_fk": True,
            "length": float(np.linalg.norm(_as3(b.get("pos")) - _as3(a.get("pos")))),
            "transition": a.get("transition") or None,
        }
    if _same_pose(a, b):
        w0 = _as4(a.get("wxyz"))
        p0 = _as3(a.get("pos"))
        samples = [
            _empty_sample(p0, w0, 0.0, 0.0),
            _empty_sample(_as3(b.get("pos")), _as4(b.get("wxyz", w0)), 1.0, 0.0),
        ]
        _aim_samples_at_track(i, samples)
        return {
            "i0": i,
            "i1": i + 1,
            "status": "pending",
            "spacing": float(spacing),
            "sig": (_wp_sig(i), _wp_sig(i + 1)),
            "samples": samples,
            "fail_index": None,
            "speed": None,
            "accel": None,
            "dwell": True,
            "length": 0.0,
            "transition": "linear",
        }
    pts = _segment_curve_pts(i)
    xyz, u = _polyline_samples(pts, spacing)
    w0 = _as4(a.get("wxyz"))
    w1 = _as4(b.get("wxyz", w0))
    pts = np.asarray(pts, dtype=float).reshape(-1, 3)
    chord = float(np.linalg.norm(pts[-1] - pts[0])) if len(pts) else 0.0
    if len(pts) >= 2:
        length = float(np.sum(np.linalg.norm(np.diff(pts, axis=0), axis=1)))
    else:
        length = chord
    s_abs = np.asarray(u, dtype=float).reshape(-1) * max(chord, length, 1e-9)
    rots = _span_rotations(i, u)
    samples = [_empty_sample(xyz[k], rots[k], u[k], s_abs[k]) for k in range(len(xyz))]
    if len(samples) < 2:
        samples = [
            _empty_sample(_as3(a.get("pos")), w0, 0.0, 0.0),
            _empty_sample(_as3(b.get("pos")), w1, 1.0, float(length)),
        ]
    _aim_samples_at_track(i, samples)
    return {
        "i0": i,
        "i1": i + 1,
        "status": "pending",
        "spacing": float(spacing),
        "sig": (_wp_sig(i), _wp_sig(i + 1)),
        "samples": samples,
        "fail_index": None,
        "speed": None,
        "accel": None,
        "dwell": False,
        "length": float(length),
        "transition": None,
        "rot_ctx": _rot_ctx(i),
    }


show_viewer_samples = True
show_tl_samples = True


def clear_bake():
    """Drop IK/speed bake and timeline sample nodes. Keep waypoints."""
    global baked_hops, baked_points, _speed_valid, segments, _tl_cache, _bake_generation
    baked_hops = []
    baked_points = []
    _speed_valid = False
    _tl_cache = None
    _bake_generation += 1
    _sync_segment_count()
    for i in range(len(segments)):
        segments[i] = _build_segment(i)
        segments[i]["status"] = "pending"
        segments[i]["timing"] = None
        segments[i]["micro"] = []
        segments[i]["fail_index"] = None
        for sm in segments[i].get("samples") or []:
            sm["q"] = None
            sm["t"] = None
            sm["timing"] = None
            sm["speed"] = None
    clear_sample_dots()
    if hasattr(wp, "draw_path"):
        wp.draw_path()
    _tl_cache = None
    return {"ok": True, "segments": len(segments), "bake": status_dict()}


# Dots are redrawn from the viewer thread (path window follow) and from
# request threads (bake, edits). Unlocked, two redraws could each clear the
# other's list and leave dots in the scene that no list owns.
_dots_lock = threading.RLock()
_dots_high = 0


def clear_sample_dots():
    global sample_handles
    with _dots_lock:
        for h in sample_handles:
            try:
                h.remove()
            except Exception:
                pass
        sample_handles = []


def _draw_sample_dots():
    global _dots_high
    with _dots_lock:
        _draw_sample_dots_locked()
        n = len(sample_handles)
        srv = getattr(wp, "server", None)
        if srv is not None:
            # Names below n were just redrawn (a name replaces its node); drop
            # any higher name an earlier draw left behind.
            for k in range(n, _dots_high):
                try:
                    srv.scene.remove_by_name(f"/bake_pt{arms.ns()}/{k}")
                except Exception:
                    pass
        _dots_high = n


def _draw_sample_dots_locked():
    """Dots only on calculated segments: green if solved, red if IK failed.
    Pending (not yet baked) segments stay empty. Need 2+ waypoints."""
    clear_sample_dots()
    if not show_viewer_samples:
        return
    if wp.server is None or len(getattr(wp, "waypoints", [])) < 2:
        return
    k = 0
    for seg in segments:
        st = seg.get("status")
        if st not in ("ok", "fail"):
            continue
        samples = seg.get("samples") or []
        fail_i = seg.get("fail_index")
        for si, sm in enumerate(samples):
            if si == 0 or si == len(samples) - 1:
                continue
            if wp.in_path_window(sm.get("t")):
                continue
            if fail_i is not None and si == fail_i:
                continue
            if st == "ok" or sm.get("q") is not None:
                color = COLOR_OK
            else:
                color = COLOR_FAIL
            try:
                h = wp.server.scene.add_icosphere(
                    name=f"/bake_pt{arms.ns()}/{k}",
                    radius=0.006,
                    color=color,
                    position=tuple(float(v) for v in sm["pos"]),
                )
                sample_handles.append(h)
                k += 1
            except Exception:
                pass
        if st == "fail" and fail_i is not None and 0 <= fail_i < len(samples):
            sm = samples[fail_i]
            try:
                h = wp.server.scene.add_icosphere(
                    name=f"/bake_pt{arms.ns()}/{k}",
                    radius=0.009,
                    color=COLOR_FAIL,
                    position=tuple(float(v) for v in sm["pos"]),
                )
                sample_handles.append(h)
                k += 1
            except Exception:
                pass


def _solve_force_fk_segment(i, seg, seed=None):
    """IK only the two diamonds. Skip interior sample generation.

    Start seed: previous knot/sample q.
    End seed: start q, then home, then sim pose at bake time.
    Already-tested endpoints (q present, not dirty) are not re-solved.
    """
    seg["force_fk"] = True
    if i + 1 >= len(wp.waypoints):
        seg["status"] = "fail"
        return None
    a = wp.waypoints[i]
    b = wp.waypoints[i + 1]
    sms = seg.get("samples") or []
    if len(sms) != 2:
        sms = [
            _empty_sample(_as3(a.get("pos")), _as4(a.get("wxyz")), 0.0, 0.0),
            _empty_sample(_as3(b.get("pos")), _as4(b.get("wxyz")), 1.0, 0.0),
        ]
        seg["samples"] = sms
    else:
        sms[0]["pos"] = _as3(a.get("pos"))
        sms[0]["wxyz"] = _as4(a.get("wxyz"))
        sms[-1]["pos"] = _as3(b.get("pos"))
        sms[-1]["wxyz"] = _as4(b.get("wxyz"))
    qa = None if a.get("q_dirty") else (sms[0].get("q") if sms[0].get("q") is not None else _usable_wp_q(a))
    if qa is None:
        qa = _ik_sample(sms[0], _prev_knot_q(i, seed), allow_jump=True)
    if qa is None:
        seg["status"] = "fail"
        seg["fail_index"] = 0
        return None
    qa = np.asarray(qa, dtype=float).reshape(-1)[:6]
    sms[0]["q"] = qa
    a["q"] = qa
    a["q_dirty"] = False
    qb = None if b.get("q_dirty") else (sms[-1].get("q") if sms[-1].get("q") is not None else _usable_wp_q(b))
    if qb is None:
        sim_q = None
        if seed is not None:
            sim_q = np.asarray(seed, dtype=float).reshape(-1)[:6]
        elif rr.robot_sim is not None:
            try:
                sim_q = np.asarray(rr.robot_sim.angle_vector(), dtype=float).reshape(-1)[:6]
            except Exception:
                sim_q = None
        for s in (qa, _home_q(), sim_q):
            if s is None:
                continue
            q = _ik_sample(sms[-1], s, allow_jump=True)
            if q is not None:
                qb = q
                break
    if qb is None:
        seg["status"] = "fail"
        seg["fail_index"] = 1
        return None
    qb = np.asarray(qb, dtype=float).reshape(-1)[:6]
    sms[-1]["q"] = qb
    b["q"] = qb
    b["q_dirty"] = False
    seg["status"] = "ok"
    seg["fail_index"] = None
    return qb


def segment_color(i):
    if _seg_force_fk(i):
        if i < len(segments) and segments[i].get("status") == "fail":
            return COLOR_FAIL
        if i < len(segments) and segments[i].get("timing") == "too_fast":
            return COLOR_PENDING
        return COLOR_FK
    if i >= len(segments):
        return COLOR_PENDING
    st = segments[i]["status"]
    if st == "ok":
        return COLOR_OK
    if st == "fail":
        return COLOR_FAIL
    return COLOR_PENDING


def set_spacing(value):
    global spacing
    try:
        value = float(value)
    except Exception:
        value = SPACING_DEFAULT
    value = max(0.005, min(1.0, value))
    if abs(value - spacing) > 1e-9:
        spacing = value
        invalidate_from(0, drop_all=True, keep_times=True)
    return spacing


def clear_sample_time_locks(from_seg=0):
    for j, seg in enumerate(segments):
        if j < from_seg:
            continue
        for sm in seg.get("samples") or []:
            sm.pop("t_lock", None)


selected_sample = None


def _segment_sig_matches(j):
    if j < 0 or j >= len(segments) or j + 1 >= len(wp.waypoints):
        return False
    return segments[j].get("sig") == (_wp_sig(j), _wp_sig(j + 1))


def invalidate_from(idx, drop_all=False, keep_times=None):
    """idx = waypoint index that changed. Dirties segment idx-1 and all after.

    keep_times (default: not drop_all) carries existing sample frames into the
    rebuilt spans. New-document resets pass drop_all and start clean.
    """
    if keep_times is None:
        keep_times = not drop_all
    global baked_hops, baked_points, _bake_generation, _tl_cache, _speed_valid
    start = 0 if drop_all else max(0, idx - 1)
    if not drop_all and segments:
        changed = False
        n = min(len(segments), max(0, len(wp.waypoints) - 1))
        if n != len(segments):
            changed = True
        else:
            for j in range(start, n):
                if not _segment_sig_matches(j):
                    changed = True
                    break
        if not changed:
            return
    _bake_generation += 1
    _tl_cache = None
    if not segments:
        _sync_segment_count()
        _draw_sample_dots()
        if hasattr(wp, "draw_path"):
            wp.draw_path()
        return
    baked_hops = []
    baked_points = []
    _speed_valid = False
    # Every old span, matched to the new ones by their end times: an insert
    # shifts the indices, so matching by index dropped untouched spans' frames.
    old_list = [dict(segments[j]) for j in range(len(segments))] if keep_times else []
    imported = [] if drop_all else [dict(segments[j]) for j in range(start, len(segments)) if segments[j].get("imported")]
    for j in range(start, len(segments)):
        segments[j]["status"] = "pending"
        segments[j]["samples"] = []
        segments[j]["fail_index"] = None
        segments[j]["sig"] = None
        segments[j]["micro"] = []
        segments[j]["timing"] = None
    _sync_segment_count()
    # The span before also turns through the changed keyframe (_span_rotations).
    j = start - 1
    if 0 <= j < len(segments) and not segments[j].get("imported") and not segments[j].get("dwell") \
            and segments[j].get("rot_ctx") is not None and segments[j].get("rot_ctx") != _rot_ctx(j):
        prev_old = dict(segments[j])
        segments[j] = _build_segment(j)
        if prev_old.get("transition"):
            segments[j]["transition"] = prev_old.get("transition")
        _carry_sample_times(prev_old, segments[j], j)
    for j in range(start, len(segments)):
        segments[j] = _build_segment(j)
        if old_list:
            _carry_from(old_list, segments[j], j)
        for old in imported:
            if old.get("samples") and old.get("sig") == segments[j]["sig"]:
                cand = dict(old)
                cand["status"] = "ok"
                if _imported_ok(j, cand):
                    segments[j] = cand
                    break
    _draw_sample_dots()
    if hasattr(wp, "draw_path"):
        wp.draw_path()


def on_waypoint_moved(idx):
    """A waypoint or a handle moved (a spatial edit): its spans lose their
    sample frames (_same_curve), later spans are unbaked and keep theirs."""
    if idx is None:
        return
    try:
        idx = int(idx)
    except Exception:
        return
    if hasattr(wp, "unfold_collapsed_ctrls"):
        wp.unfold_collapsed_ctrls(idx)
    invalidate_from(idx)


def _sync_segment_count():
    global segments
    n = max(0, len(wp.waypoints) - 1)
    if len(segments) > n:
        segments = segments[:n]
    while len(segments) < n:
        segments.append(_build_segment(len(segments)))


def rebuild_preview():
    global _bake_generation, _tl_cache
    _bake_generation += 1
    _tl_cache = None
    _sync_segment_count()
    for i in range(len(segments)):
        sig = (_wp_sig(i), _wp_sig(i + 1))
        if segments[i].get("imported") and segments[i].get("sig") == sig and segments[i].get("samples"):
            segments[i]["spacing"] = spacing
            continue
        rot_stale = (not segments[i].get("dwell") and not segments[i].get("force_fk")
                     and segments[i].get("rot_ctx") != _rot_ctx(i))
        if segments[i].get("sig") != sig or rot_stale or not segments[i].get("samples") or segments[i].get("spacing") != spacing:
            old = segments[i]
            old_tr = old.get("transition")
            segments[i] = _build_segment(i)
            if old_tr:
                segments[i]["transition"] = old_tr
            if _carry_sample_times(old, segments[i], i):
                segments[i]["kept_times"] = _shown(old)
    _draw_sample_dots()
    if hasattr(wp, "draw_path"):
        wp.draw_path()


def _span_times(seg):
    sms = (seg or {}).get("samples") or []
    if len(sms) < 2 or sms[0].get("t") is None or sms[-1].get("t") is None:
        return None
    return float(sms[0]["t"]), float(sms[-1]["t"])


def _carry_from(olds, new, i):
    """Keep the sample frames of the old span with the same end times; for a
    span split or merged (a waypoint added or deleted), the old frames inside it
    (their timing resampled). new["kept_times"] marks frames kept from a baked
    (or kept) span: the timeline shows them while unbaked."""
    if i + 1 >= len(wp.waypoints):
        return False
    t0 = float(wp.waypoints[i].get("t") or 0.0)
    t1 = float(wp.waypoints[i + 1].get("t") or t0)
    eps = 1e-6
    for old in olds:
        se = _span_times(old)
        if se and abs(se[0] - t0) <= eps and abs(se[1] - t1) <= eps:
            if _carry_sample_times(old, new, i):
                new["kept_times"] = _shown(old)
                return True
            return False
    news = new.get("samples") or []
    if len(news) < 3 or t1 <= t0 + eps:
        return False
    # A span split by a new waypoint, or merged by a deleted one: the frames of
    # the old spans that fall inside it (a deleted waypoint's time included),
    # their timing resampled onto the new samples.
    inner, used = set(), []
    for old in olds:
        se = _span_times(old)
        if not se or se[1] <= t0 + eps or se[0] >= t1 - eps:
            continue
        used.append(old)
        for sm in old.get("samples") or []:
            if sm.get("t") is not None and t0 + eps < float(sm["t"]) < t1 - eps:
                inner.add(round(float(sm["t"]), 6))
    if not inner:
        return False
    ts = [t0] + sorted(inner) + [t1]
    tn = np.interp(np.linspace(0.0, 1.0, len(news)), np.linspace(0.0, 1.0, len(ts)), ts)
    for k in range(1, len(news) - 1):
        news[k]["t"] = float(tn[k])
    new["kept_times"] = any(_shown(o) for o in used)
    return True


def snapshot_spans():
    """Copies of the spans (their sample frames), for carry_spans after a rebuild."""
    out = []
    for seg in segments:
        c = dict(seg)
        c["samples"] = [dict(sm) for sm in (seg.get("samples") or [])]
        out.append(c)
    return out


def carry_spans(olds, mirror_axis=None):
    """After the waypoints were rebuilt (the timeline Mirror): every span keeps
    the frames of the old span with the same end times; with mirror_axis, a span
    that is an old one mirrored in time about it takes that span's frames,
    mirrored (t -> 2 axis - t, in reverse order). The spans stay unbaked; the
    timeline shows the kept frames. (The rebuild added the waypoints one by one,
    and every span lost its frames.)"""
    n = 0
    eps = 1e-6
    for j, seg in enumerate(segments):
        if j + 1 >= len(wp.waypoints):
            break
        t0 = float(wp.waypoints[j].get("t") or 0.0)
        t1 = float(wp.waypoints[j + 1].get("t") or t0)
        news = seg.get("samples") or []
        if len(news) < 3:
            continue
        done = False
        for old in olds:
            se = _span_times(old)
            if se and abs(se[0] - t0) <= eps and abs(se[1] - t1) <= eps:
                if _carry_sample_times(old, seg, j):
                    seg["kept_times"] = _shown(old)
                    n += 1
                done = True
                break
        if done or mirror_axis is None:
            continue
        a = float(mirror_axis)
        for old in olds:
            se = _span_times(old)
            if not (se and abs((2 * a - se[1]) - t0) <= 1e-3 and abs((2 * a - se[0]) - t1) <= 1e-3):
                continue
            ts = [sm.get("t") for sm in (old.get("samples") or [])]
            if len(ts) < 3 or any(t is None for t in ts):
                break
            ms = [2 * a - float(t) for t in reversed(ts)]
            if len(ms) == len(news):
                tn = ms
            else:
                tn = np.interp(np.linspace(0.0, 1.0, len(news)), np.linspace(0.0, 1.0, len(ms)), ms)
            for k in range(1, len(news) - 1):
                news[k]["t"] = float(tn[k])
                news[k].pop("t_lock", None)
            seg["kept_times"] = _shown(old)
            n += 1
            break
    global _tl_cache
    _tl_cache = None
    _draw_sample_dots()
    return n


def _curve_of(seg):
    """The span's curve from its sig: its ends' poses and its two handles."""
    sig = (seg or {}).get("sig")
    if not sig or len(sig) != 2 or sig[0] is None or sig[1] is None:
        return None
    return tuple(sig[0][:4]) + tuple(sig[1][:2])


def _same_curve(old, new):
    a, b = _curve_of(old), _curve_of(new)
    return a is None or b is None or a == b


def out_of_span():
    """[(span, sample index, t)] of sample frames outside their span's
    waypoint times (a waypoint dragged past them): red on the timeline, and
    the path can't be baked or run until they are back inside."""
    out = []
    for i, seg in enumerate(segments):
        if i + 1 >= len(wp.waypoints):
            break
        ta, tb = wp.waypoints[i].get("t"), wp.waypoints[i + 1].get("t")
        if ta is None or tb is None:
            continue
        sms = seg.get("samples") or []
        for k, sm in enumerate(sms[1:-1], start=1):
            t = sm.get("t")
            if t is not None and not (float(ta) - 1e-6 <= float(t) <= float(tb) + 1e-6):
                out.append((i, k, float(t)))
    return out


def out_of_span_text(out=None):
    out = out_of_span() if out is None else out
    if not out:
        return ""
    spans = sorted({i for i, _k, _t in out})
    return ("bake failed: %d sample frame%s outside the waypoint times of span%s %s (drag %s, or the "
            "waypoint, back so %s between the span's waypoints)" % (
                len(out), "" if len(out) == 1 else "s", "" if len(spans) == 1 else "s",
                ", ".join("%d-%d" % (i + 1, i + 2) for i in spans),
                "it" if len(out) == 1 else "them", "it is" if len(out) == 1 else "they are"))


def _shown(seg):
    """The span's sample frames were on the timeline (baked, or kept from a bake)."""
    return bool(seg.get("status") == "ok" or seg.get("kept_times"))


def _carry_sample_times(old, new, i):
    """Keep the sample frames a span already had.

    Same sample count: frames are matched by index and kept (with any t_lock)
    while they stay in order inside the span. Different count (the span got
    longer or shorter): the old frames no longer line up by index, so the old
    timing shape is resampled at the new samples' index fractions. Evenly
    spaced frames stay evenly spaced; a hand-shaped span keeps its shape.
    """
    olds = (old or {}).get("samples") or []
    news = new.get("samples") or []
    if len(olds) < 3 or len(news) < 3 or i + 1 >= len(wp.waypoints):
        return False
    if not _same_curve(old, new):
        return False  # the span's curve was edited: its frames go (only timing edits keep them)
    t0 = float(wp.waypoints[i].get("t") or 0.0)
    t1 = float(wp.waypoints[i + 1].get("t") or t0)
    # Same span only: after an insert or delete, index i is a different span.
    ta, tb = olds[0].get("t"), olds[-1].get("t")
    if ta is None or tb is None or abs(float(ta) - t0) > 1e-6 or abs(float(tb) - t1) > 1e-6:
        return False
    if len(olds) != len(news):
        ts = [sm.get("t") for sm in olds]
        if any(t is None for t in ts):
            return False
        ts = [float(t) for t in ts]
        if any(b <= a for a, b in zip(ts, ts[1:])):
            return False
        fo = np.linspace(0.0, 1.0, len(ts))
        fn = np.linspace(0.0, 1.0, len(news))
        tn = np.interp(fn, fo, ts)
        for k in range(1, len(news) - 1):
            news[k]["t"] = float(tn[k])
        for key in ("decel_set", "accel_set", "ramp_start"):
            new[key] = old.get(key)
        return True
    last = t0
    for k in range(1, len(news) - 1):
        t = olds[k].get("t")
        if t is None or not (last < float(t) < t1):
            break
        news[k]["t"] = float(t)
        if olds[k].get("t_lock") is not None:
            news[k]["t_lock"] = olds[k]["t_lock"]
        last = float(t)
    for key in ("decel_set", "accel_set", "ramp_start"):
        new[key] = old.get(key)
    return True


def _fill_missing_times(samples):
    """Equal spacing for interior samples with no time, between their timed neighbours."""
    k = 1
    n = len(samples)
    while k < n - 1:
        if samples[k].get("t") is not None:
            k += 1
            continue
        a = k - 1
        b = k
        while b < n - 1 and samples[b].get("t") is None:
            b += 1
        ta = float(samples[a]["t"])
        tb = float(samples[b]["t"])
        for j in range(a + 1, b):
            samples[j]["t"] = ta + (tb - ta) * float(j - a) / float(b - a)
        k = b


def bake_seed_q():
    return np.deg2rad(np.array(BAKE_SEED_DEG, dtype=float))


def _joint_ranges():
    try:
        return rr._joint_ranges()
    except Exception:
        return [(-3.05, 3.05)] * 6


def _unwrap_toward(q, ref, limits=True):
    """q with each joint turned by whole turns to the value nearest ref that
    is inside the joint's limits (limits=False: nearest ref, any value).
    Nearest alone took J6 out of range: the path's first sample was turned
    toward wherever the sim arm was (-91 became +268), and the joint blend
    between two waypoints went the short way past -175 (+111 as -249)."""
    q = np.asarray(q, dtype=float).reshape(-1)[:6]
    if ref is None:
        return q
    ref = np.asarray(ref, dtype=float).reshape(-1)[:6]
    out = q.copy()
    ranges = _joint_ranges() if limits else None
    for j in range(min(out.size, ref.size)):
        d = out[j] - ref[j]
        near = out[j] - 2.0 * np.pi * np.round(d / (2.0 * np.pi))
        if ranges is None:
            out[j] = near
            continue
        lo, hi = ranges[j]
        cands = [near + k * 2.0 * np.pi for k in (-2, -1, 0, 1, 2)]
        inside = [v for v in cands if lo - 1e-9 <= v <= hi + 1e-9]
        out[j] = min(inside or [near], key=lambda v: abs(v - ref[j]))
    return out


def _lerp_q(qa, qb, u):
    qa = np.asarray(qa, dtype=float).reshape(-1)[:6]
    qb = _unwrap_toward(qb, qa)
    u = max(0.0, min(1.0, float(u)))
    return qa * (1.0 - u) + qb * u


def _wrap_pi(q):
    q = np.asarray(q, dtype=float).reshape(-1)[:6]
    return ((q + np.pi) % (2.0 * np.pi)) - np.pi


def _ik_score(q):
    q = np.asarray(q, dtype=float).reshape(-1)[:6]
    in_pi = int(np.sum(np.abs(q) <= np.pi + 1e-6))
    return (in_pi, -float(np.sum(np.abs(q))))


def _fk_pos(q):
    q = np.asarray(q, dtype=float).reshape(-1)[:6]
    try:
        model = getattr(rr, "robot_sim", None)
        if model is None:
            return None
        hold = np.asarray(model.angle_vector(), dtype=float).reshape(-1)[:6]
        model.angle_vector(q)
        if hasattr(rr, "_cursor_pose_from_ee"):
            p, _ = rr._cursor_pose_from_ee(model, "sim")
        else:
            ee = rr._ee_link(model)
            p = np.asarray(ee.worldpos(), dtype=float).reshape(3)
        model.angle_vector(hold)
        return np.asarray(p, dtype=float).reshape(3)
    except Exception:
        return None


def _q_matches_pos(q, pos, tol=0.025):
    if q is None or pos is None:
        return False
    fk = _fk_pos(q)
    if fk is None:
        return False
    return float(np.linalg.norm(fk - np.asarray(pos, dtype=float).reshape(3))) <= float(tol)


def _q_same(a, b, tol=0.012):
    if a is None or b is None:
        return False
    a = np.asarray(a, dtype=float).reshape(-1)[:6]
    b = np.asarray(b, dtype=float).reshape(-1)[:6]
    return float(np.max(np.abs(_unwrap_toward(a, b, limits=False) - b))) <= tol


def _ik_try(sm, seed=None):
    pos = sm["pos"]
    wxyz = sm["wxyz"]
    if hasattr(rr, "_ee_from_cursor"):
        pos, wxyz = rr._ee_from_cursor(pos, wxyz, "sim")

    def _solve(sd):
        q = None
        ik = sm.get("ik")
        if ik is not None and hasattr(rr, "_ik_to_xyzrpy"):
            q = rr._ik_to_xyzrpy(ik, seed=sd)
        if q is None:
            q = rr._ik_to_pose(pos, wxyz, seed=sd) if sd is not None else rr._ik_to_pose(pos, wxyz)
        if q is None and hasattr(rr, "sim_ik"):
            try:
                q = rr.sim_ik(pos, wxyz, seed=sd)
            except Exception:
                q = None
        return None if q is None else np.asarray(q, dtype=float).reshape(-1)[:6]

    q = _solve(seed)
    if q is not None and seed is not None and _q_same(q, seed):
        q2 = _solve(None)
        if q2 is not None and not _q_same(q2, seed):
            q = q2
        else:
            q = None
    return q


def _ik_sample(sm, seed, allow_jump=False, first=False, fresh=False):
    """Chain IK from previous q. Original unseeded solve is fallback.
    fresh=True: path start or first diamond after a force-FK span."""
    seed_q = None
    if seed is not None:
        seed_q = np.asarray(seed, dtype=float).reshape(-1)[:6]
        if seed_q.size < 6:
            seed_q = None

    def _ok(q):
        if q is None:
            return None
        q = np.asarray(q, dtype=float).reshape(-1)[:6]
        if seed_q is not None:
            q = _unwrap_toward(q, seed_q)
            if not allow_jump:
                jump = float(np.max(np.abs(q - seed_q[:6])))
                if jump > JOINT_JUMP_MAX:
                    print("bake jump", jump)
                    return None
        return q

    seed_for_ik = _wrap_pi(seed_q) if seed_q is not None else None
    if not fresh and seed_for_ik is not None:
        q = _ok(_ik_try(sm, seed_for_ik))
        if q is not None:
            return q
    q = _ok(_ik_try(sm, None))
    if q is not None:
        return q
    if seed_for_ik is not None:
        q = _ok(_ik_try(sm, seed_for_ik))
        if q is not None:
            return q
    return None


_baking = False


def is_baking():
    return bool(_baking)


def _limit_text(i):
    """Why span i failed on a joint limit, for the status line; None otherwise."""
    if i is None or not (0 <= i < len(segments)):
        return None
    lf = segments[i].get("limit_fail")
    if not lf:
        return None
    lo, hi = _joint_ranges()[lf["joint"]]
    t = lf.get("t")
    return ("bake failed: span %d-%d needs J%d at %.0f deg%s, past its limit (%.0f to %.0f deg), in either "
            "arm configuration: move a waypoint or turn its rotation so the joint stays in range" % (
                i + 1, i + 2, lf["joint"] + 1, np.degrees(lf["value"]),
                "" if t is None else " at %.2f s" % float(t), np.degrees(lo), np.degrees(hi)))


def bake_note():
    """The status line's bake hint: frames out of their span, or a span past a joint limit."""
    txt = out_of_span_text()
    if txt:
        return txt
    for i, seg in enumerate(segments):
        if seg.get("status") == "fail" and seg.get("limit_fail"):
            return _limit_text(i) or ""
    return ""


def _over_limit(q, tol=1e-3):
    """(joint index, value) of the first joint outside its limits, or None."""
    for j, (lo, hi) in enumerate(_joint_ranges()[:len(q)]):
        if not (lo - tol <= float(q[j]) <= hi + tol):
            return j, float(q[j])
    return None


def _standard_config_q(w):
    """The waypoint's joints solved from the arm's standard pose (home), the
    configuration with the shoulder facing the target; None if IK fails."""
    if w.get("pos") is None or w.get("wxyz") is None:
        return None
    try:
        home = np.deg2rad(np.array(rr.HOME_Q_DEG, dtype=float))
        ee_pos, ee_wxyz = rr._ee_from_cursor(w["pos"], w["wxyz"], "sim")
        q = rr._ik_to_pose(ee_pos, ee_wxyz, seed=home)
        return None if q is None else np.asarray(q, dtype=float).reshape(-1)[:6]
    except Exception as e:
        print("standard configuration IK failed:", e)
        return None


def _retry_in_standard_config(res):
    """A span that failed on a joint limit: its waypoints' joints solved again
    from the standard pose (a waypoint with the shoulder turned back over the
    base made J1 pass 180 deg on a move that fits the other way round), and
    the bake run again. Kept only if it then bakes; else put back."""
    i = res.get("failed_at")
    if i is None or not (0 <= i < len(segments)) or not segments[i].get("limit_fail"):
        return None
    saved, changed = {}, False
    for idx in (i, i + 1):
        if idx >= len(wp.waypoints):
            continue
        w = wp.waypoints[idx]
        q_new = _standard_config_q(w)
        q_old = w.get("q")
        saved[idx] = (None if q_old is None else np.array(q_old, dtype=float), w.get("q_dirty"))
        if q_new is None or _over_limit(q_new) is not None:
            continue
        if q_old is not None and float(np.max(np.abs(np.asarray(q_old, dtype=float)[:6] - q_new))) < 0.5:
            continue  # the same configuration
        w["q"], w["q_dirty"], changed = q_new, False, True
    if not changed:
        return None

    def _rebake():
        for j in range(max(0, i - 1), len(segments)):
            segments[j]["status"] = "pending"
            segments[j].pop("limit_fail", None)
        return _run_bake_body(None)

    print("bake: span %d-%d hit a joint limit; trying the waypoints in the standard arm configuration" % (i + 1, i + 2))
    again = _rebake()
    if again.get("ok"):
        again["note"] = ("span %d-%d hit a joint limit, so its waypoints were given the other arm "
                         "configuration (shoulder facing the target)" % (i + 1, i + 2))
        print("bake:", again["note"])
        return again
    for idx, (q_old, dirty) in saved.items():
        wp.waypoints[idx]["q"], wp.waypoints[idx]["q_dirty"] = q_old, dirty
    back = _rebake()
    back["error"] = back.get("error") or res.get("error")
    return back


def run_bake(spacing_m=None):
    global _speed_valid, _baking
    if _baking:
        return {"ok": False, "error": "bake in progress", "baked": 0, "total": len(segments)}
    _baking = True
    try:
        res = _run_bake_body(spacing_m)
        if not res.get("ok"):
            res = _retry_in_standard_config(res) or res
        return res
    finally:
        _baking = False


def _run_bake_body(spacing_m=None):
    global _speed_valid
    if spacing_m is not None:
        set_spacing(spacing_m)
    if len(wp.waypoints) < 2:
        return {"ok": False, "error": "need at least 2 waypoints", "baked": 0, "total": 0}

    if hasattr(rr, "refresh_tool_offsets"):
        rr.refresh_tool_offsets()  # tools moved on the cursor since: aim from where they are now
    _fill_missing_track_records()
    _reaim_waypoints()
    rebuild_preview()
    t_bake = time.time()
    _progress(stage="IK", span=0, spans=len(segments), done=0, t0=t_bake, note="",
              total=sum(len(sg.get("samples") or []) for sg in segments))
    print("bake start: %d spans, %d samples, spacing %.3f m" % (
        len(segments), bake_progress["total"], float(spacing)))
    seed = None
    if rr.robot_sim is not None:
        try:
            seed = np.array(rr.robot_sim.angle_vector(), dtype=float).reshape(-1)[:6]
        except Exception:
            seed = None
    if getattr(rr, "_last_good_q", None) is not None:
        seed = np.array(rr._last_good_q, dtype=float).reshape(-1)[:6]
    baked = 0
    failed_at = None
    prev_force_fk = False
    # Re-bake from the first hole so a pending first span cannot sit
    # in front of leftover "ok" spans from an older waypoint order.
    hole = 0
    out = out_of_span()
    out_segs = {i for i, _k, _t in out}
    for i, seg in enumerate(segments):
        sig = (_wp_sig(i), _wp_sig(i + 1))
        qs = [sm for sm in (seg.get("samples") or []) if sm.get("q") is not None]
        good = (
            seg.get("status") == "ok"
            and seg.get("sig") == sig
            and seg.get("spacing") == spacing
            and len(qs) >= 2
            and i not in out_segs
            and seg.get("anim_sig") == _anim_sig(i)
        )
        if not good:
            hole = i
            break
    else:
        hole = len(segments)
    if hole:
        print("bake: spans 0-%d unchanged, kept (IK from span %d)" % (hole - 1, hole))
    for i, seg in enumerate(segments):
        _progress(span=i + 1)
        if i < hole:
            if seg["samples"] and seg["samples"][-1].get("q") is not None:
                seed = seg["samples"][-1]["q"]
            baked += 1
            bake_progress["done"] += len(seg.get("samples") or [])
            continue
        if failed_at is not None:
            break
        if _imported_ok(i, seg):
            # The file's own joints, kept as they are (no IK).
            seed = seg["samples"][-1]["q"]
            baked += 1
            bake_progress["done"] += len(seg.get("samples") or [])
            print("bake span %d: imported joints kept (%d samples)" % (i, len(seg.get("samples") or [])))
            continue
        t_span = time.time()
        seg.pop("limit_fail", None)
        seg["fail_index"] = None
        if i in out_segs:
            # Sample frames outside the span: it fails (red on the timeline).
            seg["status"] = "fail"
            seg["fail_index"] = next(k for j, k, _t in out if j == i)
            failed_at = i
            print("bake fail seg", i, "sample frames outside the span")
            break
        ok = True
        if _seg_force_fk(i) or seg.get("force_fk"):
            q_end = _solve_force_fk_segment(i, seg, seed)
            if q_end is not None:
                seed = q_end
                baked += 1
                prev_force_fk = True
                continue
            failed_at = i
            print("bake fail fk seg", i)
            break
        if seg.get("dwell") and (seg.get("samples") or []):
            qa = wp.waypoints[i].get("q")
            if qa is None:
                qa = seed
            if qa is None:
                qa = wp.waypoints[i + 1].get("q")
            q_hold = None if qa is None else np.asarray(qa, dtype=float).reshape(-1)[:6]
            if q_hold is not None:
                for sm in seg["samples"]:
                    sm["q"] = q_hold.copy()
                try:
                    wp.waypoints[i + 1]["q"] = q_hold.copy()
                    wp.waypoints[i + 1]["q_dirty"] = False
                except Exception:
                    pass
            if seg["samples"][0].get("q") is not None and seg["samples"][-1].get("q") is not None:
                seed = seg["samples"][-1]["q"]
                seg["status"] = "ok"
                baked += 1
                continue
        sms = seg.get("samples") or []
        if _seg_anim_name(i) is not None:
            _aim_samples_at_track(i, sms)  # the target's animation may have changed since
        qa_wp = wp.waypoints[i].get("q") if i < len(wp.waypoints) else None
        qb_wp = wp.waypoints[i + 1].get("q") if i + 1 < len(wp.waypoints) else None
        if qa_wp is not None and wp.waypoints[i].get("q_dirty"):
            qa_wp = None
        if qb_wp is not None and wp.waypoints[i + 1].get("q_dirty"):
            qb_wp = None
        if qa_wp is not None and not _q_matches_pos(qa_wp, wp.waypoints[i].get("pos")):
            qa_wp = None
        if qb_wp is not None and not _q_matches_pos(qb_wp, wp.waypoints[i + 1].get("pos")):
            qb_wp = None
        if qa_wp is not None and qb_wp is not None and _q_same(qa_wp, qb_wp):
            qb_wp = None
        nsm = len(sms)
        skipped = 0
        skip_run = 0
        prev_kept = None

        def _skip(k, why):
            # An interior sample that won't solve is left out (the curve joins its
            # neighbours) while few are: a little smoothness for a path that runs.
            nonlocal_skip = (0 < k < nsm - 1 and skipped + 1 <= SKIP_IK_SHARE * nsm and skip_run + 1 <= SKIP_IK_RUN)
            if nonlocal_skip:
                print("bake span %d sample %d: %s, skipped" % (i, k, why))
            return nonlocal_skip
        for k, sm in enumerate(sms):
            sm.pop("skip", None)
            fresh = bool(k == 0 and (i == 0 or prev_force_fk))
            q = None
            try:
                u = float(sm["u"])
            except (KeyError, TypeError, ValueError):
                u = 0.0 if k == 0 else (1.0 if k == nsm - 1 else (k / max(1, nsm - 1)))
            if k == 0 and qa_wp is not None:
                q = _unwrap_toward(qa_wp, seed)
            elif k == nsm - 1 and qb_wp is not None:
                q = _unwrap_toward(qb_wp, seed if seed is not None else qa_wp)
            elif qa_wp is not None and qb_wp is not None:
                q_lerp = _lerp_q(qa_wp, qb_wp, u)
                q_ik = _ik_sample(sm, q_lerp, allow_jump=False, fresh=False)
                if q_ik is not None and float(np.max(np.abs(_unwrap_toward(q_ik, q_lerp) - q_lerp))) <= JOINT_JUMP_MAX:
                    q = q_ik
                else:
                    q = _ik_sample(sm, seed, allow_jump=False, fresh=False)
                    if q is None:
                        print("bake fail no IK (refused joint lerp) seg", i, "sample", k)
            else:
                q = _ik_sample(sm, seed, allow_jump=fresh, fresh=fresh)
            if q is None:
                if _skip(k, "no IK"):
                    sm["skip"] = True
                    skipped += 1
                    skip_run += 1
                    continue
                ok = False
                seg["fail_index"] = k
                break
            over = _over_limit(q)
            if over is not None:
                # Past a joint limit (the sim arm stops there and the real arm
                # refuses it): this arm configuration can't make the move.
                print("bake fail joint limit seg", i, "sample", k, "J%d %.1f deg" % (over[0] + 1, np.degrees(over[1])))
                seg["limit_fail"] = {"joint": over[0], "value": float(over[1]), "t": sm.get("t")}
                ok = False
                seg["fail_index"] = k
                break
            if k > 0:
                prev_sm = prev_kept if prev_kept is not None else sms[k - 1]
                try:
                    p0 = np.asarray(prev_sm.get("pos"), dtype=float).reshape(3)
                    p1 = np.asarray(sm.get("pos"), dtype=float).reshape(3)
                    moved = float(np.linalg.norm(p1 - p0)) > 0.008
                except Exception:
                    moved = True
                if moved and _q_same(q, prev_sm.get("q")):
                    if _skip(k, "same joints as the sample before for a different pose"):
                        sm["skip"] = True
                        skipped += 1
                        skip_run += 1
                        continue
                    print("bake fail same-q different pose seg", i, "sample", k)
                    ok = False
                    seg["fail_index"] = k
                    break
            sm["q"] = q
            seed = q
            prev_kept = sm
            skip_run = 0
            if k == 0 and i < len(wp.waypoints):
                wp.waypoints[i]["q"] = _wrap_pi(q)
                wp.waypoints[i]["q_dirty"] = False
            if k == nsm - 1 and i + 1 < len(wp.waypoints):
                wp.waypoints[i + 1]["q"] = _wrap_pi(q)
                wp.waypoints[i + 1]["q_dirty"] = False
        prev_force_fk = False
        if ok and skipped:
            seg["samples"] = [sm for sm in sms if not sm.get("skip")]
        seg["skipped"] = skipped if ok else 0
        bake_progress["done"] += nsm
        _progress()
        print("bake span %d: %d samples, IK %s in %.0f ms%s" % (
            i, nsm, "ok" if ok else "failed at sample %s" % seg.get("fail_index"), 1000.0 * (time.time() - t_span),
            (", %d skipped" % skipped) if ok and skipped else ""))
        if ok:
            seg["status"] = "ok"
            seg["anim_sig"] = _anim_sig(i)
            baked += 1
            # Speed is scored once after every segment has IK.
        else:
            seg["status"] = "fail"
            failed_at = i
            print("bake fail seg", i, "sample", seg.get("fail_index"))
            break

    if failed_at is not None:
        for j in range(failed_at + 1, len(segments)):
            segments[j]["status"] = "pending"
            segments[j]["timing"] = None
            segments[j]["micro"] = []

    if hasattr(wp, "draw_path"):
        wp.draw_path()
    assign_sample_times()
    _end_decel_last_span()
    _start_accel_first_span()
    late = _reaim_animated_spans()
    if late is not None and (failed_at is None or late < failed_at):
        failed_at = late
        baked = min(baked, late)
        for j in range(late + 1, len(segments)):
            segments[j]["status"] = "pending"
            segments[j]["timing"] = None
            segments[j]["micro"] = []
    evaluate_timing(force=True)
    _speed_valid = True
    store_bake_motion()
    update_look_bars()
    if hasattr(wp, "refresh_stale_marks"):
        wp.refresh_stale_marks()
    dense = None
    if failed_at is None:
        try:
            dense = run_dense_pass()
        except Exception as e:
            import traceback
            traceback.print_exc()
            print("dense IK failed:", e)
    _last_dense[0] = dense
    print("bake took %.1f s" % (time.time() - float(bake_progress.get("t0") or time.time())))
    print(
        "bake done",
        "ok", baked, "/", len(segments),
        "samples", sum(len(s.get("samples") or []) for s in segments),
        "hops", len(baked_hops),
        "timing", [s.get("timing") for s in segments],
    )
    try:
        write_overspeed_report()
    except Exception as e:
        print("overspeed report failed:", e)
    _draw_sample_dots()

    return {
        "ok": failed_at is None,
        "baked": baked,
        "total": len(segments),
        "failed_at": failed_at,
        "spacing": spacing,
        "dense": dense,
        "skipped": sum(int(sg.get("skipped") or 0) for sg in segments),
        "error": (out_of_span_text(out) if failed_at is not None and failed_at in out_segs
                  else _limit_text(failed_at)),
    }


def _bake_seed():
    seed = None
    if rr.robot_sim is not None:
        try:
            seed = np.array(rr.robot_sim.angle_vector(), dtype=float).reshape(-1)[:6]
        except Exception:
            seed = None
    if getattr(rr, "_last_good_q", None) is not None:
        seed = np.array(rr._last_good_q, dtype=float).reshape(-1)[:6]
    return seed


def _ik_segment(seg, seed):
    ok = True
    for k, sm in enumerate(seg.get("samples") or []):
        q = _ik_sample(sm, seed, allow_jump=(k == 0))
        if q is None:
            seg["fail_index"] = k
            return False, seed
        sm["q"] = q
        seed = q
    if ok:
        seg["status"] = "ok"
        seg["fail_index"] = None
    return True, seed


def _finish_bake(baked, failed_at):
    global _speed_valid
    if hasattr(wp, "draw_path"):
        wp.draw_path()
    assign_sample_times()
    _end_decel_last_span()
    _start_accel_first_span()
    evaluate_timing(force=True)
    _speed_valid = True
    store_bake_motion()
    update_look_bars()
    if hasattr(wp, "refresh_stale_marks"):
        wp.refresh_stale_marks()
    dense = None
    if failed_at is None:
        try:
            dense = run_dense_pass()
        except Exception as e:
            import traceback
            traceback.print_exc()
            print("dense IK failed:", e)
    _last_dense[0] = dense
    print("bake took %.1f s" % (time.time() - float(bake_progress.get("t0") or time.time())))
    print(
        "bake done",
        "ok", baked, "/", len(segments),
        "samples", sum(len(s.get("samples") or []) for s in segments),
        "hops", len(baked_hops),
        "timing", [s.get("timing") for s in segments],
    )
    try:
        write_overspeed_report()
    except Exception as e:
        print("overspeed report failed:", e)
    _draw_sample_dots()
    return {
        "ok": failed_at is None,
        "baked": baked,
        "total": len(segments),
        "failed_at": failed_at,
        "spacing": spacing,
    }


def run_optomise(spacing_m=None):
    """Bake each span with the fewest samples that still IK.

    Start from curvature / RDP minimum. If IK fails, add one sample and
    retry until the count matches the spacing-box preset, then fail.
    """
    global _baking
    if _baking:
        return {"ok": False, "error": "bake in progress", "baked": 0, "total": len(segments)}
    _baking = True
    try:
        if import_raw_json:
            return _run_bake_body(spacing_m)
        return _run_optomise_body(spacing_m)
    finally:
        _baking = False


def _run_optomise_body(spacing_m=None):
    _progress(stage="IK", span=0, spans=len(segments), done=0, t0=time.time(), note="",
              total=sum(len(sg.get("samples") or []) for sg in segments))
    if spacing_m is not None:
        set_spacing(spacing_m)
    if len(wp.waypoints) < 2:
        return {"ok": False, "error": "need at least 2 waypoints", "baked": 0, "total": 0}
    if hasattr(rr, "refresh_tool_offsets"):
        rr.refresh_tool_offsets()  # tools moved on the cursor since: aim from where they are now
    _fill_missing_track_records()
    _reaim_waypoints()
    rebuild_preview()
    seed = _bake_seed()
    baked = 0
    failed_at = None
    used = []
    for i, seg in enumerate(segments):
        if failed_at is not None:
            seg["status"] = "pending"
            seg["timing"] = None
            seg["micro"] = []
            continue
        if seg.get("dwell"):
            ok, seed = True, seed
            qa = wp.waypoints[i].get("q")
            if qa is None:
                qa = seed
            if qa is None:
                qa = wp.waypoints[i + 1].get("q")
            q_hold = None if qa is None else np.asarray(qa, dtype=float).reshape(-1)[:6]
            if q_hold is not None:
                for sm in (seg.get("samples") or []):
                    sm["q"] = q_hold.copy()
                try:
                    wp.waypoints[i + 1]["q"] = q_hold.copy()
                    wp.waypoints[i + 1]["q_dirty"] = False
                except Exception:
                    pass
            if (seg.get("samples") or []) and seg["samples"][0].get("q") is not None and seg["samples"][-1].get("q") is not None:
                seed = seg["samples"][-1]["q"]
                seg["status"] = "ok"
                baked += 1
                used.append({"seg": i, "n": 2, "n_max": 2, "n_min": 2})
                continue
        pts = _segment_curve_pts(i)
        n_max = max(2, len(_polyline_samples(pts, spacing)[0]))
        n_min = _curvature_min_count(pts, spacing)
        n_min = max(2, min(n_min, n_max))
        ok = False
        n_used = n_min
        for n in range(n_min, n_max + 1):
            _fill_segment_n(i, n)
            seg = segments[i]
            ok, seed_try = _ik_segment(seg, seed)
            if ok:
                seed = seed_try
                n_used = n
                baked += 1
                break
        used.append({"seg": i, "n": n_used, "n_min": n_min, "n_max": n_max, "ok": ok})
        if not ok:
            segments[i]["status"] = "fail"
            failed_at = i
            print("optomise fail seg", i, "n", n_max)
            break
        else:
            print("optomise seg", i, "n", n_used, "of", n_max, "min", n_min)
    result = _finish_bake(baked, failed_at)
    result["optomise"] = used
    return result


bake = run_bake


def _sample_xyzrpy(sm):
    pos = sm.get("pos")
    wxyz = sm.get("wxyz")
    if pos is None or wxyz is None:
        return None
    if hasattr(rr, "_ee_from_cursor"):
        pos, wxyz = rr._ee_from_cursor(pos, wxyz, "sim")
    if hasattr(rr, "aubo_pose_from_viewer"):
        xyzrpy = rr.aubo_pose_from_viewer(pos, wxyz)
    else:
        p = np.asarray(pos, dtype=float).reshape(-1)[:3]
        xyzrpy = [float(p[0]), float(p[1]), float(p[2]), 0.0, 0.0, 0.0]
    return [float(v) for v in xyzrpy[:6]]


def solved_pose_arrays():
    """Waypoint + sample poses from fully solved (ok) segments only."""
    out = {"x": [], "y": [], "z": [], "rx": [], "ry": [], "rz": []}
    last = None
    for seg in segments:
        if seg.get("status") != "ok":
            break
        for sm in seg.get("samples") or []:
            if sm.get("q") is None:
                continue
            pose = _sample_xyzrpy(sm)
            if pose is None:
                continue
            if last is not None and all(abs(a - b) < 1e-6 for a, b in zip(pose, last)):
                continue
            out["x"].append(pose[0])
            out["y"].append(pose[1])
            out["z"].append(pose[2])
            out["rx"].append(pose[3])
            out["ry"].append(pose[4])
            out["rz"].append(pose[5])
            last = pose
    return out


def _iter_motion_samples():
    """Ordered baked samples (and waypoint ends) with t, q, pos, waypoint flag."""
    assign_sample_times()
    out = []
    wps = wp.waypoints
    for i, seg in enumerate(segments):
        if seg.get("status") != "ok":
            break
        sms = seg.get("samples") or []
        for k, sm in enumerate(sms):
            q = sm.get("q")
            if q is None:
                continue
            is_wp = (k == 0) or (k == len(sms) - 1)
            rec = {
                "t": float(sm.get("t") or 0.0),
                "q": [float(v) for v in np.asarray(q, dtype=float).reshape(-1)[:6]],
                "pos": [float(v) for v in np.asarray(sm.get("pos", [0, 0, 0])).reshape(-1)[:3]],
                "wxyz": [float(v) for v in np.asarray(sm.get("wxyz", [1, 0, 0, 0])).reshape(-1)[:4]],
                "is_waypoint": bool(is_wp),
                "wp_index": i if k == 0 else (i + 1 if k == len(sms) - 1 else None),
            }
            same_t = out and abs(out[-1]["t"] - rec["t"]) < 1e-6
            if same_t:
                out[-1]["is_waypoint"] = bool(out[-1]["is_waypoint"] or rec["is_waypoint"])
                if rec.get("wp_index") is not None:
                    out[-1]["wp_index"] = rec["wp_index"]
                out[-1]["q"] = rec["q"]
                out[-1]["pos"] = rec["pos"]
                out[-1]["wxyz"] = rec["wxyz"]
            else:
                out.append(rec)
    if not out and wps:
        for i, w in enumerate(wps):
            q = w.get("q")
            if q is None:
                continue
            out.append({
                "t": float(w.get("t") or 0.0),
                "q": [float(v) for v in np.asarray(q).reshape(-1)[:6]],
                "pos": [float(v) for v in np.asarray(w.get("pos", [0, 0, 0])).reshape(-1)[:3]],
                "wxyz": [float(v) for v in np.asarray(w.get("wxyz", [1, 0, 0, 0])).reshape(-1)[:4]],
                "is_waypoint": True,
                "wp_index": i,
            })
    return out


def _fit_cubic_controls(p0, p3, mids):
    """Least-squares cubic Bézier handles so the curve passes near mids [(u,xyz),...]."""
    p0 = np.asarray(p0, dtype=float).reshape(3)
    p3 = np.asarray(p3, dtype=float).reshape(3)
    if not mids:
        d = p3 - p0
        return p0 + d / 3.0, p0 + 2.0 * d / 3.0
    A = []
    B = []
    for u, p in mids:
        u = min(0.999, max(0.001, float(u)))
        p = np.asarray(p, dtype=float).reshape(3)
        a1 = 3.0 * (1 - u) ** 2 * u
        a2 = 3.0 * (1 - u) * u ** 2
        rhs = p - ((1 - u) ** 3 * p0 + u ** 3 * p3)
        A.append([a1, a2])
        B.append(rhs)
    A = np.asarray(A, dtype=float)
    B = np.asarray(B, dtype=float)
    try:
        x, _, _, _ = np.linalg.lstsq(A, B, rcond=None)
        c1, c2 = x[0], x[1]
    except Exception:
        d = p3 - p0
        c1, c2 = p0 + d / 3.0, p0 + 2.0 * d / 3.0
    return c1.reshape(3), c2.reshape(3)


def _as6(x):
    if x is None:
        return None
    try:
        a = [float(v) for v in np.asarray(x, dtype=float).reshape(-1)]
    except Exception:
        return None
    if len(a) < 6:
        return None
    return a[:6]


def _ik_from_pos_wxyz(pos, wxyz):
    try:
        if hasattr(rr, "aubo_pose_from_viewer") and pos is not None and wxyz is not None:
            return [round(float(v), 6) for v in rr.aubo_pose_from_viewer(pos, wxyz)]
    except Exception:
        pass
    try:
        p = [float(v) for v in np.asarray(pos, dtype=float).reshape(-1)[:3]]
        return p + [0.0, 0.0, 0.0]
    except Exception:
        return None


def _pos_wxyz_from_ik(ik):
    ik = _as6(ik)
    if ik is None:
        return None, None
    if hasattr(rr, "viewer_pose_from_aubo"):
        try:
            return rr.viewer_pose_from_aubo(ik)
        except Exception:
            pass
    pos = np.array(ik[:3], dtype=float)
    try:
        quat_xyzw = R.from_euler("xyz", ik[3:6], degrees=False).as_quat()
        wxyz = np.array([quat_xyzw[3], quat_xyzw[0], quat_xyzw[1], quat_xyzw[2]], dtype=float)
        return pos, wxyz
    except Exception:
        return pos, np.array([1.0, 0.0, 0.0, 0.0], dtype=float)


def _pos_wxyz_from_pose_q(q):
    q = _as6(q)
    if q is None:
        return None, None
    try:
        if hasattr(wp, "_pose_from_q"):
            return wp._pose_from_q(q)
    except Exception:
        pass
    return None, None


def write_export_json(*a, **k):
    import file_manage as fm
    return fm.write_export_json(*a, **k)


def write_save_file(*a, **k):
    import file_manage as fm
    return fm.write_save_file(*a, **k)


def apply_loaded_doc(*a, **k):
    import file_manage as fm
    return fm.apply_loaded_doc(*a, **k)


def joint_path():
    """Ordered unique joint samples from green segments, stop at first non-ok."""
    qs = []
    for seg in segments:
        if seg.get("status") != "ok":
            break
        for sm in seg.get("samples") or []:
            q = sm.get("q")
            if q is None:
                continue
            q = np.asarray(q, dtype=float).reshape(-1)[:6]
            if q.size < 6:
                continue
            if qs and np.allclose(qs[-1], q, atol=1e-5):
                continue
            qs.append(q)
    return qs


def joint_path_all():
    """Every solved sample, including after a pending hole (status / timeline)."""
    qs = []
    for seg in segments:
        if seg.get("status") != "ok":
            continue
        for sm in seg.get("samples") or []:
            q = sm.get("q")
            if q is None:
                continue
            q = np.asarray(q, dtype=float).reshape(-1)[:6]
            if q.size < 6:
                continue
            qs.append(q)
    return qs


def _sample_step_m(a, b):
    try:
        pa = np.asarray(a.get("pos"), dtype=float).reshape(-1)[:3]
        pb = np.asarray(b.get("pos"), dtype=float).reshape(-1)[:3]
        return float(np.linalg.norm(pb - pa))
    except Exception:
        return 0.0


def _eat_segment_remainders(seg):
    """Drop a short first/last interior sample so the leftover scrap is not a hop."""
    if seg.get("dwell") or seg.get("force_fk"):
        return
    sms = seg.get("samples") or []
    if len(sms) < 4:
        return
    steps = [_sample_step_m(sms[k], sms[k + 1]) for k in range(len(sms) - 1)]
    typ = float(np.median([s for s in steps if s > 1e-6]) or 0.0)
    if typ < 1e-6:
        return
    changed = False
    if steps[0] < 0.75 * typ:
        sms.pop(1)
        changed = True
        steps = [_sample_step_m(sms[k], sms[k + 1]) for k in range(len(sms) - 1)]
        typ = float(np.median([s for s in steps if s > 1e-6]) or typ)
    if len(sms) >= 4 and steps[-1] < 0.75 * typ:
        sms.pop(-2)
        changed = True
    if changed:
        n = max(1, len(sms) - 1)
        s0 = float(sms[0].get("s") or 0.0)
        s1 = float(sms[-1].get("s") or s0)
        slen = max(1e-9, s1 - s0)
        t0 = float(sms[0].get("t") or 0.0)
        t1 = float(sms[-1].get("t") or t0)
        span = max(0.0, t1 - t0)
        for k in range(1, len(sms) - 1):
            s = sms[k].get("s")
            frac = (float(s) - s0) / slen if s is not None else float(k) / float(n)
            sms[k]["t"] = t0 + span * max(0.0, min(1.0, frac))


def _seg_length_m(sms, seg=None):
    length = 0.0
    if sms and len(sms) >= 2:
        length = sum(_sample_step_m(sms[k], sms[k + 1]) for k in range(len(sms) - 1))
    if length < 1e-6 and seg is not None:
        length = float(seg.get("length") or 0.0)
    if length < 1e-6 and sms:
        s0 = float(sms[0].get("s") or 0.0)
        s1 = float(sms[-1].get("s") or s0)
        length = max(s1 - s0, 1e-6)
    return max(length, 1e-6)


def _match_end_hop_times(seg, t0, t1):
    """First/last interior get dt = Δs / v_span. 1e-4 is only a last-resort epsilon."""
    if seg.get("dwell") or seg.get("force_fk"):
        return
    sms = seg.get("samples") or []
    if len(sms) < 3:
        return
    t0 = float(t0)
    t1 = float(t1)
    span = max(1e-9, t1 - t0)
    v = _seg_length_m(sms, seg) / span
    if v < 1e-9:
        return
    d0 = _sample_step_m(sms[0], sms[1])
    d1 = _sample_step_m(sms[-2], sms[-1])
    t_first = t0 + max(d0 / v, 1e-3 if d0 > 1e-4 else 0.0)
    t_last = t1 - max(d1 / v, 1e-3 if d1 > 1e-4 else 0.0)
    if t_last <= t_first:
        mid = 0.5 * (t0 + t1)
        t_first = min(t_first, mid)
        t_last = max(t_last, mid)
    if len(sms) == 3:
        sms[1]["t"] = 0.5 * (t_first + t_last)
        return
    hi = float(sms[2].get("t") or t1)
    sms[1]["t"] = min(t_first, hi) if hi > t0 else t_first
    lo = float(sms[-3].get("t") or t0)
    sms[-2]["t"] = max(t_last, lo) if lo < t1 else t_last


def _arc_fracs(samples):
    """Distance-along-path fraction (0..1) for each sample, or None.

    Ease / custom profiles map progress to time; progress must be distance,
    not the Bezier parameter u, or a span can be fast mid-curve.
    """
    try:
        pts = [np.asarray(sm.get("pos"), dtype=float).reshape(-1)[:3] for sm in samples]
    except Exception:
        return None
    if len(pts) < 2 or any(p.shape != (3,) for p in pts):
        return None
    cum = [0.0]
    for a, b in zip(pts, pts[1:]):
        cum.append(cum[-1] + float(np.linalg.norm(b - a)))
    total = cum[-1]
    if total < 1e-6:
        return None
    return [c / total for c in cum]


# The path's last span, when its sample frames are made (not yet timed): the
# tool slows to a stop over its last END_DECEL_S seconds instead of halting at
# full speed (settings.json end_decel_s, Preferences > Robot Settings; 0 = off).
END_DECEL_S = 0.5


def _end_decel_last_span():
    """The bake's part: the path's last span slows to a stop once, when its sample
    frames are new (seg["decel_set"] not set: a span just made or rebuilt by a
    spatial edit; carried frames keep the flag). Frames placed by hand (t_lock)
    or another transition are left alone. It ran at load before: the bake then
    rebuilt the span (its waypoint's joints changed) and the new frames came
    out evenly timed again."""
    if END_DECEL_S <= 0 or not segments or len(wp.waypoints) != len(segments) + 1:
        return False
    i = len(segments) - 1
    seg = segments[i]
    sms = seg.get("samples") or []
    if seg.get("decel_set") or seg.get("dwell") or seg.get("imported") or len(sms) < 3:
        return False
    mode = str(seg.get("transition") or "linear")
    if mode not in ("linear", "uniform") or any(sm.get("t_lock") is not None for sm in sms[1:-1]):
        seg["decel_set"] = True
        return False
    t0 = float(wp.waypoints[i].get("t") or 0.0)
    t1 = float(wp.waypoints[i + 1].get("t") or t0)
    _apply_seg_time_profile(seg, t0, t1, end_decel=True)
    seg["decel_set"] = True
    return True



def _start_accel_first_span():
    """The path's first span speeds up from rest over its first END_DECEL_S
    seconds, once, like the end's slow-down (seg["accel_set"]). The arm used to
    start the path at full speed (CineRobo's starts from rest)."""
    if END_DECEL_S <= 0 or len(segments) < 2 or len(wp.waypoints) != len(segments) + 1:
        return False
    seg = segments[0]
    sms = seg.get("samples") or []
    if seg.get("accel_set") or seg.get("dwell") or seg.get("imported") or len(sms) < 3:
        return False
    mode = str(seg.get("transition") or "linear")
    if mode not in ("linear", "uniform") or any(sm.get("t_lock") is not None for sm in sms[1:-1]):
        seg["accel_set"] = True
        return False
    t0 = float(wp.waypoints[0].get("t") or 0.0)
    t1 = float(wp.waypoints[1].get("t") or t0)
    _apply_seg_time_profile(seg, t0, t1, end_decel="start")
    seg["accel_set"] = True
    seg["ramp_start"] = True
    return True


# Speed through keyframes (settings.json flow_timing, Preferences > Path Bake).
# A linear span ran at one constant speed (its length / its time), so the speed
# changed at once at each keyframe to the next span's. Now a new span's frames
# follow a quintic in time: the speed at each keyframe is shared with the span
# on the other side (the mean of both spans' speeds, or what the other span
# already does: its timed frames, a dwell's 0, the ramp at the path's ends),
# acceleration 0 at the keyframe, each span still taking exactly its time.
FLOW_TIMING = True


def _seg_len(j):
    seg = segments[j]
    L = seg.get("length")
    if L is None:
        a = _arc_len(seg.get("samples") or [])
        L = a
    return float(L or 0.0)


def _arc_len(samples):
    pts = [np.asarray(sm.get("pos"), dtype=float).reshape(-1)[:3] for sm in samples if sm.get("pos") is not None]
    return float(sum(np.linalg.norm(b - a) for a, b in zip(pts, pts[1:])))


def _span_T(j):
    t0 = float(wp.waypoints[j].get("t") or 0.0)
    t1 = float(wp.waypoints[j + 1].get("t") or t0)
    return t1 - t0


def _fresh_linear(j):
    """Span j will be timed by the linear profile now (no frames yet)."""
    seg = segments[j]
    sms = seg.get("samples") or []
    if seg.get("dwell") or seg.get("imported") or len(sms) < 3:
        return False
    if str(seg.get("transition") or "linear") not in ("linear", "uniform"):
        return False
    return all(sm.get("t") is None for sm in sms[1:-1]) or bool(seg.get("_flow_pending"))


def _ramped(j, side):
    """Span j's end `side` (0 start, 1 end) is at its ramp's cruise speed."""
    if END_DECEL_S <= 0:
        return None
    last = len(segments) - 1
    seg = segments[j]
    if j == last and side == 0 and not seg.get("decel_set"):
        d = min(float(END_DECEL_S), _span_T(j))
    elif j == 0 and last >= 1 and side == 1 and not seg.get("accel_set"):
        d = min(float(END_DECEL_S), _span_T(j))
    else:
        return None
    T = _span_T(j)
    return _seg_len(j) / max(1e-6, T - 0.5 * d)


def _timed_end_speed(j, side):
    sms = segments[j].get("samples") or []
    if len(sms) < 2 or any(sm.get("t") is None for sm in sms):
        return None
    a, b = (sms[0], sms[1]) if side == 0 else (sms[-2], sms[-1])
    dt = float(b["t"]) - float(a["t"])
    if dt <= 1e-6:
        return None
    return float(np.linalg.norm(_as3(b.get("pos")) - _as3(a.get("pos")))) / dt


def _kf_speed(i, side):
    """Speed (m/s) span i should have at its start (side 0) or end (side 1)."""
    T = _span_T(i)
    L = _seg_len(i)
    own = L / T if T > 1e-6 else 0.0
    j = i - 1 if side == 0 else i + 1
    if j < 0 or j >= len(segments):
        return own
    nb = segments[j]
    if nb.get("dwell") or _seg_len(j) < 1e-3:
        return 0.0
    if str(nb.get("transition") or "linear") not in ("linear", "uniform"):
        return own
    ramp = _ramped(j, 1 - side)
    if ramp is not None:
        return ramp
    if _fresh_linear(j):
        Tj = _span_T(j)
        other = _seg_len(j) / Tj if Tj > 1e-6 else own
        return 0.5 * (own + other)
    got = _timed_end_speed(j, 1 - side)
    return own if got is None else got


def _flow_ends(i):
    """(a, b, span): the span's start / end speeds over its average speed."""
    T = _span_T(i)
    L = _seg_len(i)
    if T <= 1e-6 or L < 1e-3:
        return None
    own = L / T
    return (_kf_speed(i, 0) / own, _kf_speed(i, 1) / own)


def _quintic_s(tau, a, b):
    t3, t4, t5 = tau ** 3, tau ** 4, tau ** 5
    return (10 * t3 - 15 * t4 + 6 * t5) + a * (tau - 6 * t3 + 8 * t4 - 3 * t5) + b * (-4 * t3 + 7 * t4 - 3 * t5)


def _flow_times(arc, a, b):
    """Time fraction of each arc fraction for the quintic distance profile with
    normalised end speeds a, b (zero acceleration at both ends); a and b are
    pulled towards 1 while the profile would slow below a fifth of the average."""
    tau = np.linspace(0.0, 1.0, 2001)
    for _ in range(12):
        sv = _quintic_s(tau, a, b)
        if np.min(np.diff(sv)) * 2000.0 >= 0.2 * min(1.0, max(a, b, 1e-6)) or (abs(a - 1) < 1e-3 and abs(b - 1) < 1e-3):
            if np.all(np.diff(sv) > 0):
                break
        a, b = 1.0 + 0.7 * (a - 1.0), 1.0 + 0.7 * (b - 1.0)
    sv = _quintic_s(tau, a, b)
    return [float(x) for x in np.interp(np.clip(arc, 0.0, 1.0), sv, tau)]


def _end_decel_times(arc, span, d):
    """Time fraction of each arc fraction: constant speed, then a smooth stop over
    the last d seconds (speed 1 - smootherstep, so acceleration starts and ends at 0)."""
    d = min(max(0.0, d), span)
    if d <= 1e-6 or span <= 1e-6:
        return list(arc)
    tc = span - d
    # distance: v * tc + v * d / 2 = 1 (the smootherstep slow-down covers half its time at full speed)
    v = 1.0 / (tc + 0.5 * d)
    s_c = v * tc
    out = []
    for a in arc:
        if a <= s_c:
            out.append((a / v) / span)
            continue
        # s = s_c + v d (u - I(u)), I = integral of smootherstep: solve for u by bisection
        target = (a - s_c) / (v * d)
        lo, hi = 0.0, 1.0
        for _ in range(40):
            u = 0.5 * (lo + hi)
            val = u - u ** 4 * (u * (u - 3.0) + 2.5)
            if val < target:
                lo = u
            else:
                hi = u
        out.append((tc + 0.5 * (lo + hi) * d) / span)
    return out


def _apply_seg_time_profile(seg, t0, t1, end_decel=False):
    samples = seg.get("samples") or []
    if len(samples) < 2:
        return
    t0 = float(t0)
    t1 = float(t1)
    span = max(0.0, t1 - t0)
    n = max(1, len(samples) - 1)
    raw_mode = seg.get("transition")
    mode = str(raw_mode or "linear")
    samples[0]["t"] = t0
    samples[-1]["t"] = t1
    for sm in samples:
        sm.pop("t_lock", None)
    if seg.get("dwell") or n < 2:
        return
    arc = _arc_fracs(samples)
    if mode == "custom":
        rec = timeline.get_custom_curve(int(seg.get("i0") or 0))
        c1, c2 = rec["c1"], rec["c2"]
        for k, sm in enumerate(samples):
            if k == 0 or k == len(samples) - 1:
                continue
            u = arc[k] if arc else sm.get("u")
            if u is None:
                u = float(k) / float(n)
            s = timeline._s_for_progress(c1, c2, float(u))
            tau = timeline._bez(0.0, c1[0], c2[0], 1.0, s)
            sm["t"] = t0 + max(0.0, min(1.0, tau)) * span
    elif mode in ("linear", "uniform") or raw_mode in (None, "", "uniform"):
        # Constant speed: time by distance along the span. Samples are 0.02 m
        # apart except the last hop, which takes the rest (up to 1.55 x): even
        # times per sample made that hop 1.5 x faster, a bump at every waypoint.
        fr = [arc[k] if arc else float(k) / float(n) for k in range(len(samples))]
        if end_decel and END_DECEL_S > 0:
            if end_decel == "start":
                rev = _end_decel_times([1.0 - a for a in reversed(fr)], span, float(END_DECEL_S))
                fr = [1.0 - x for x in reversed(rev)]
                print("bake: first span speeds up from rest over its first %.2f s" % min(float(END_DECEL_S), span))
            else:
                fr = _end_decel_times(fr, span, float(END_DECEL_S))
                print("bake: last span slows to a stop over its last %.2f s" % min(float(END_DECEL_S), span))
        elif FLOW_TIMING and arc and seg.get("i0") is not None:
            ends = _flow_ends(int(seg.get("i0")))
            if ends is not None:
                fr = _flow_times(arc, *ends)
        for k in range(1, len(samples) - 1):
            samples[k]["t"] = t0 + span * fr[k]
    else:
        for k, sm in enumerate(samples):
            if k == 0 or k == len(samples) - 1:
                continue
            u = arc[k] if arc else sm.get("u")
            if u is None:
                u = float(k) / float(n)
            sm["t"] = t0 + span * timeline._ease_time_frac(mode, float(u))


def _even_by_index(seg, samples, t0, t1, tol=1e-4):
    """A linear span whose interior times are exactly t0 + span * k / n (the
    old linear timing, never dragged) while its hops differ in length."""
    if str(seg.get("transition") or "linear") not in ("linear", "uniform") or len(samples) < 3:
        return False
    n = len(samples) - 1
    for k in range(1, n):
        t = samples[k].get("t")
        if t is None or samples[k].get("t_lock") is not None:
            return False
        if abs(float(t) - (t0 + (t1 - t0) * k / n)) > tol:
            return False
    arc = _arc_fracs(samples)
    return bool(arc) and max(abs(arc[k] - k / n) for k in range(1, n)) > 0.01


def assign_sample_times():
    """Pin span endpoints to key times. Fill missing interior times once.

    Do not rewrite existing interior times — a transition or user drag owns those
    until the next explicit apply_transition / bake rebuild.
    """
    wps = wp.waypoints
    # Spans timed in this pass share their keyframe speeds (_kf_speed).
    for i, seg in enumerate(segments):
        if i + 1 < len(wps) and _fresh_linear(i):
            seg["_flow_pending"] = True
    try:
        _assign_sample_times(wps)
    finally:
        for seg in segments:
            seg.pop("_flow_pending", None)


def _assign_sample_times(wps):
    for i, seg in enumerate(segments):
        if i + 1 >= len(wps):
            break
        t0 = float(wps[i].get("t") or 0.0)
        t1 = float(wps[i + 1].get("t") or t0)
        samples = seg.get("samples") or []
        if len(samples) < 2:
            continue
        missing = [
            k for k in range(1, len(samples) - 1) if samples[k].get("t") is None
        ]
        fresh = bool(missing and len(missing) == len(samples) - 2)
        if fresh or _even_by_index(seg, samples, t0, t1):
            # A span with no frames yet takes its transition profile; so does a
            # linear one still timed evenly per sample (the old linear timing,
            # fast on its short-or-long last hop), now timed by distance. The
            # path's last span, made now, slows to a stop at its end.
            _apply_seg_time_profile(seg, t0, t1)
        else:
            samples[0]["t"] = t0
            samples[-1]["t"] = t1
            if missing:
                # Keep the frames that exist; space only the new ones.
                _fill_missing_times(samples)


def path_distance():
    total = 0.0
    last = None
    for seg in segments:
        for sm in seg.get("samples") or []:
            p = sm.get("pos")
            if p is None:
                continue
            p = np.asarray(p, dtype=float).reshape(3)
            if last is not None:
                total += float(np.linalg.norm(p - last))
            last = p
    return total


def joint_angle_deltas(q0, q1):
    a = np.asarray(q0, dtype=float).reshape(-1)[:6]
    b = np.asarray(q1, dtype=float).reshape(-1)[:6]
    out = []
    for i in range(min(6, len(a), len(b))):
        d = float(b[i] - a[i])
        d = (d + math.pi) % (2.0 * math.pi) - math.pi
        out.append(abs(d))
    return out


ACC_WINDOW_S = 0.12
# Per-hop speed check margins (fraction of the joint limit).
HOP_VEL_SLOP = 1.10
HOP_ACC_SLOP = 1.50


def _unwrap_q_series(qs):
    out = []
    prev = None
    for q in qs:
        q = np.asarray(q, dtype=float).reshape(-1)[:6].copy()
        if prev is not None:
            d = q - prev
            d = ((d + np.pi) % (2.0 * np.pi)) - np.pi
            q = prev + d
        out.append(q)
        prev = q
    return out


def _joint_kin_at(pts, t_query, half=ACC_WINDOW_S):
    """ω, α at t_query from a local quadratic q(t)=a+bτ+cτ².

    Window is a fixed duration so dense samples do not inflate α.
    Two-point spans fall back to constant-ω (α=0) plus a from-rest
    triangle only when the query sits on the path start.
    """
    if not pts:
        return [0.0] * 6, [0.0] * 6
    ts = np.array([float(p["t"]) for p in pts], dtype=float)
    qs = _unwrap_q_series([p["q"] for p in pts])
    t_query = float(t_query)
    half = max(0.04, float(half))
    idx = np.where(np.abs(ts - t_query) <= half)[0]
    if len(idx) < 3:
        lo = int(np.searchsorted(ts, t_query - half))
        hi = int(np.searchsorted(ts, t_query + half))
        lo = max(0, lo - 1)
        hi = min(len(ts), hi + 2)
        idx = np.arange(lo, hi)
    if len(idx) < 2:
        idx = np.arange(len(ts))
    tsel = ts[idx]
    span = float(tsel.max() - tsel.min()) if len(tsel) else 0.0
    speeds = [0.0] * 6
    accs = [0.0] * 6
    if len(idx) < 3 or span < 0.04:
        if len(idx) >= 2:
            dt = max(1e-6, float(ts[idx[-1]] - ts[idx[0]]))
            dq = qs[idx[-1]] - qs[idx[0]]
            speeds = [float(abs(v) / dt) for v in dq]
            t0 = float(ts[0])
            if abs(t_query - t0) <= half and dt >= 0.04:
                accs = [float(2.0 * abs(v) / (dt * dt)) for v in dq]
        return speeds, accs
    tau = tsel - t_query
    A = np.column_stack([np.ones(len(tau)), tau, tau * tau])
    for j in range(6):
        y = np.array([qs[i][j] for i in idx], dtype=float)
        try:
            coef, *_ = np.linalg.lstsq(A, y, rcond=None)
        except Exception:
            continue
        b, c = float(coef[1]), float(coef[2])
        speeds[j] = abs(b)
        accs[j] = abs(2.0 * c)
    return speeds, accs


def _joint_wmax():
    order = [
        "shoulder_joint", "upperArm_joint", "foreArm_joint",
        "wrist1_joint", "wrist2_joint", "wrist3_joint",
    ]
    vel = {str(k).lower(): v for k, v in (getattr(rr, "AUBO_I5_MAX_VEL_DEG", {}) or {}).items()}
    acc = {str(k).lower(): v for k, v in (getattr(rr, "AUBO_I5_MAX_ACCEL_DEG", {}) or {}).items()}
    w = [math.radians(float(vel.get(n, 180.0))) for n in order]
    a = [math.radians(float(acc.get(n, 400.0))) for n in order]
    return w, a


def min_duration_for_deltas(deltas):
    w, a = _joint_wmax()
    t_max = 0.0
    for i, dq in enumerate(deltas):
        dq = abs(float(dq))
        if dq < 1e-9:
            continue
        wi = w[i] if i < len(w) else w[-1]
        ai = a[i] if i < len(a) else a[-1]
        t_vel = dq / max(wi, 1e-6)
        # bang-bang / triangle or trapezoid
        dv = wi * wi / max(ai, 1e-6)
        if dq <= dv:
            t_acc = 2.0 * math.sqrt(dq / max(ai, 1e-6))
        else:
            t_acc = 2.0 * (wi / max(ai, 1e-6)) + (dq - dv) / max(wi, 1e-6)
        t_max = max(t_max, t_vel, t_acc)
    return t_max


_JOINT_NAMES = (
    "J1_shoulder", "J2_upperArm", "J3_foreArm",
    "J4_wrist1", "J5_wrist2", "J6_wrist3",
)


def _lin_dist(a, b):
    try:
        pa = np.asarray(a.get("pos"), dtype=float).reshape(-1)[:3]
        pb = np.asarray(b.get("pos"), dtype=float).reshape(-1)[:3]
        return float(np.linalg.norm(pb - pa))
    except Exception:
        return 0.0


def _hop_metrics(a, b, wmax, amax, prev_speeds=None, accs=None, kin_speeds=None):
    t0 = float(a.get("t") or 0.0)
    t1 = float(b.get("t") or t0)
    raw_dt = t1 - t0
    dt = raw_dt if raw_dt > 1e-6 else 1e-6
    deltas = joint_angle_deltas(a["q"], b["q"])
    if max(deltas) < 1e-5:
        return {
            "t0": t0, "t1": t1, "dt": float(max(0.0, raw_dt)),
            "lin_m": _lin_dist(a, b),
            "speed": 0.0, "limit": float(wmax[0]),
            "acc": 0.0, "acc_limit": float(amax[0]),
            "avail": float(max(0.0, raw_dt)), "need": 0.0,
            "over_vel": False, "over_acc": False, "over_time": False,
            "over": False, "status": "ok", "dwell": True,
            "deltas": deltas, "speeds": [0.0] * 6, "accs": [0.0] * 6,
            "fault_vel": [], "fault_acc": [],
        }
    speeds = [abs(d) / dt for d in deltas]
    if kin_speeds is not None and len(kin_speeds) == 6:
        speeds = [max(speeds[j], float(kin_speeds[j])) for j in range(6)]
    if accs is not None and len(accs) == 6:
        accs = [float(v) for v in accs]
    elif prev_speeds is not None and len(prev_speeds) == len(speeds):
        accs = [abs(speeds[j] - prev_speeds[j]) / max(dt, ACC_WINDOW_S) for j in range(len(speeds))]
    else:
        accs = [abs(d) * 2.0 / (max(dt, ACC_WINDOW_S) ** 2) for d in deltas]
    worst = int(max(
        range(len(speeds)),
        key=lambda j: speeds[j] / max(wmax[j] if j < len(wmax) else wmax[-1], 1e-6),
    )) if speeds else 0
    speed = speeds[worst] if speeds else 0.0
    acc_worst = int(max(
        range(len(accs)),
        key=lambda j: accs[j] / max(amax[j] if j < len(amax) else amax[-1], 1e-6),
    )) if accs else 0
    acc = accs[acc_worst] if accs else 0.0
    vlim = wmax[worst] if worst < len(wmax) else wmax[-1]
    alim = amax[acc_worst] if acc_worst < len(amax) else amax[-1]
    need = min_duration_for_deltas(deltas)
    over_vel = any(speeds[j] > (wmax[j] if j < len(wmax) else wmax[-1]) + 1e-9 for j in range(len(speeds)))
    over_acc = any(accs[j] > (amax[j] if j < len(amax) else amax[-1]) + 1e-9 for j in range(len(accs)))
    # Per-hop from-rest min-duration is only meaningful on a long hop.
    # Sub-samples of the same span would all fail 2*sqrt(dq/a) even when legal.
    over_time = raw_dt + 1e-6 < need and raw_dt >= 0.2
    fault_vel = [j for j in range(len(speeds)) if speeds[j] > (wmax[j] if j < len(wmax) else wmax[-1]) + 1e-9]
    fault_acc = [j for j in range(len(accs)) if accs[j] > (amax[j] if j < len(amax) else amax[-1]) + 1e-9]
    over = over_vel or over_acc or over_time
    return {
        "t0": t0,
        "t1": t1,
        "dt": float(max(0.0, raw_dt)),
        "lin_m": _lin_dist(a, b),
        "speed": float(speed),
        "limit": float(vlim),
        "acc": float(acc),
        "acc_limit": float(alim),
        "avail": float(max(0.0, raw_dt)),
        "need": float(need),
        "over_vel": bool(over_vel),
        "over_acc": bool(over_acc),
        "over_time": bool(over_time),
        "over": bool(over),
        "status": "too_fast" if over else "ok",
        "dwell": False,
        "deltas": deltas,
        "speeds": speeds,
        "accs": accs,
        "fault_vel": fault_vel,
        "fault_acc": fault_acc,
        "worst_vel": worst,
        "worst_acc": acc_worst,
    }


def _timing_points():
    pts = []
    last_t = None
    for seg in segments:
        if seg.get("status") != "ok":
            break
        for sm in seg.get("samples") or []:
            if sm.get("q") is None or sm.get("t") is None:
                continue
            t = float(sm["t"])
            if last_t is not None and abs(t - last_t) < 1e-9:
                pts[-1] = {"t": t, "q": sm["q"], "pos": sm.get("pos")}
                continue
            pts.append({"t": t, "q": sm["q"], "pos": sm.get("pos")})
            last_t = t
    return pts


def _signed_rates(a, b):
    """Signed joint rates (rad/s) over one hop and its dt."""
    dt = float(b.get("t") or 0.0) - float(a.get("t") or 0.0)
    qa = np.asarray(a["q"], dtype=float).reshape(-1)[:6]
    qb = np.asarray(b["q"], dtype=float).reshape(-1)[:6]
    d = (qb - qa + math.pi) % (2.0 * math.pi) - math.pi
    if dt <= 1e-6:
        return None, dt
    return d / dt, dt


def _hop_accels(wmax):
    """Joint acceleration at every sample, from the rate change between the
    hops on either side: |w_k - w_(k-1)| / mean(dt). Each sample's
    acceleration is blamed on the faster of its two hops, so a fault stays on
    the hop that causes it instead of leaking onto a neighbour.

    Returns {(seg, k): [acc per joint]} keyed by the hop's start sample index.
    """
    chain = []
    for i, seg in enumerate(segments):
        if seg.get("status") != "ok":
            break
        sms = [sm for sm in (seg.get("samples") or []) if sm.get("q") is not None]
        for k, (a, b) in enumerate(zip(sms, sms[1:])):
            w, dt = _signed_rates(a, b)
            if w is None:
                continue
            chain.append({"key": (i, k), "w": w, "dt": dt})
    out = {c["key"]: [0.0] * 6 for c in chain}
    zero = np.zeros(6)

    def _blame(acc, prev, cur):
        pick = cur
        if prev is not None and cur is not None:
            rp = max(abs(prev["w"][j]) / max(wmax[j], 1e-6) for j in range(6))
            rc = max(abs(cur["w"][j]) / max(wmax[j], 1e-6) for j in range(6))
            pick = prev if rp > rc else cur
        elif cur is None:
            pick = prev
        rec = out[pick["key"]]
        for j in range(6):
            rec[j] = max(rec[j], float(acc[j]))

    for n in range(len(chain) + 1):
        prev = chain[n - 1] if n > 0 else None
        cur = chain[n] if n < len(chain) else None
        if prev is None and cur is None:
            continue
        # The arm starts and ends the path at rest.
        w0 = prev["w"] if prev is not None else zero
        w1 = cur["w"] if cur is not None else zero
        if prev is not None and cur is not None:
            span = 0.5 * (prev["dt"] + cur["dt"])
        else:
            span = (cur or prev)["dt"]
        acc = np.abs(w1 - w0) / max(span, 1e-6)
        _blame(acc, prev, cur)
    return out


def evaluate_timing(force=False):
    """Score every hop and fail a span when any hop in it is over the limits.

    A hop fails on its own joint rate (dq/dt above limit * HOP_VEL_SLOP)
    or on the windowed joint acceleration (above limit * HOP_ACC_SLOP).
    A too-fast span does not block scoring of later spans.
    """
    if not force and not _speed_valid:
        return False
    timeline.pin_key_times()
    wmax, amax = _joint_wmax()
    any_fast = False
    prev_speeds = None
    series = _timing_points()
    acc_by_hop = _hop_accels(wmax)
    for i, seg in enumerate(segments):
        if seg.get("status") != "ok":
            if seg.get("status") == "fail":
                seg["timing"] = "fail"
            elif seg.get("timing") not in ("uncalc", "too_fast"):
                seg["timing"] = None
            seg["micro"] = []
            continue
        seg["micro"] = []
        samples = [sm for sm in (seg.get("samples") or []) if sm.get("q") is not None]
        if len(samples) < 2:
            seg["timing"] = "uncalc"
            continue
        for k, (a, b) in enumerate(zip(samples, samples[1:])):
            mid = 0.5 * (float(a.get("t") or 0.0) + float(b.get("t") or 0.0))
            kin_w, _ = _joint_kin_at(series, mid)
            # Per-sample rate change, not a windowed fit: the fit smoothed a
            # short fast hop away and smeared its fault onto the hop before.
            kin_a = acc_by_hop.get((i, k), [0.0] * 6)
            rec = _hop_metrics(
                a, b, wmax, amax,
                prev_speeds=prev_speeds,
                accs=kin_a,
                kin_speeds=kin_w,
            )
            prev_speeds = rec.get("speeds")
            # Hop pass/fail: raw dq/dt per joint (what the arm actually has to
            # do between these two samples) and the windowed acceleration fit.
            # Margins keep the 0.01 s time snap and fit noise from false-flagging.
            hop_dt = max(1e-6, float(b.get("t") or 0.0) - float(a.get("t") or 0.0))
            raw_w = [d / hop_dt for d in rec.get("deltas") or []]
            fault_vel = [j for j, v in enumerate(raw_w) if v > wmax[j] * HOP_VEL_SLOP]
            fault_acc = [] if rec.get("dwell") else [
                j for j, v in enumerate(kin_a or []) if v > amax[j] * HOP_ACC_SLOP
            ]
            rec["hop_w"] = raw_w
            rec["over_vel"] = bool(fault_vel)
            rec["over_acc"] = bool(fault_acc)
            rec["over_time"] = False
            rec["fault_vel"] = fault_vel
            rec["fault_acc"] = fault_acc
            rec["over"] = bool(fault_vel or fault_acc)
            rec["status"] = "too_fast" if rec["over"] else "ok"
            seg["micro"].append(rec)
            if a is samples[0]:
                a["timing"] = "ok"
            # Orange goes on the failing hop and the frame it arrives at only.
            b["timing"] = rec["status"]
            b["speed"] = rec["speed"]
            b["accel"] = rec["acc"]
            b["limit"] = rec["limit"]
        mid = 0.5 * (float(samples[0].get("t") or 0.0) + float(samples[-1].get("t") or 0.0))
        kin_w, kin_a = _joint_kin_at(series, mid)
        span = _hop_metrics(
            samples[0], samples[-1], wmax, amax,
            accs=kin_a,
            kin_speeds=kin_w,
        )
        t_span = float(samples[-1].get("t") or 0.0) - float(samples[0].get("t") or 0.0)
        deltas = joint_angle_deltas(samples[0]["q"], samples[-1]["q"])
        lin = _lin_dist(samples[0], samples[-1])
        # Keyframe span: mean joint rate vs limit only.
        # Accel / from-rest triangle on 0.1 s hops false-flags look-at paths.
        dt_use = max(t_span, 1e-3)
        mean_w = [abs(d) / dt_use for d in deltas]
        slop = 1.10
        over_vel = any(mean_w[j] > wmax[j] * slop for j in range(len(mean_w)))
        need_vel = 0.0
        for j, d in enumerate(deltas):
            need_vel = max(need_vel, abs(d) / max(wmax[j], 1e-6))
        span["need"] = need_vel
        span["over_vel"] = bool(over_vel)
        span["over_acc"] = False
        span["over_time"] = bool(t_span + 1e-6 < need_vel)
        if lin < 0.002 and max(deltas) < 0.02:
            span["over_vel"] = False
            span["over_time"] = False
        hop_vel = any(h.get("over_vel") for h in seg["micro"])
        hop_acc = any(h.get("over_acc") for h in seg["micro"])
        span["over_vel"] = bool(span["over_vel"] or hop_vel)
        span["over_acc"] = bool(hop_acc)
        span["over"] = bool(span["over_vel"] or span["over_acc"] or span["over_time"])
        if span.get("over"):
            seg["timing"] = "too_fast"
            any_fast = True
            # A hop fault already marked its own two samples above; only a
            # failed keyframe-to-keyframe mean marks the whole span.
            if not (hop_vel or hop_acc):
                for sm in samples:
                    sm["timing"] = "too_fast"
                for hop in seg["micro"]:
                    hop["over"] = True
                    hop["status"] = "too_fast"
                    hop["over_vel"] = span.get("over_vel")
                    hop["over_time"] = span.get("over_time")
        elif _seg_force_fk(i) or seg.get("force_fk"):
            span["status"] = "fk"
            for hop in seg["micro"]:
                hop["status"] = "fk"
            for sm in samples:
                sm["timing"] = "fk"
            seg["timing"] = "fk"
        else:
            seg["timing"] = "ok"
    return any_fast


def write_overspeed_report(path=None):
    """Write every overspeed/over-accel hop to CSV + xlsx under artifacts."""
    wmax, amax = _joint_wmax()
    names = _JOINT_NAMES
    rows = []
    # Same records evaluate_timing scored, so the report agrees with the
    # span colors (an all-ok bake writes 0 rows).
    for si, seg in enumerate(segments):
        for k, rec in enumerate(seg.get("micro") or []):
            if not rec.get("over"):
                continue
            fv = rec.get("fault_vel") or []
            fa = rec.get("fault_acc") or []
            rows.append({
                "seg": si,
                "hop": k,
                "t0_s": rec["t0"],
                "t1_s": rec["t1"],
                "dt_s": rec.get("dt"),
                "lin_m": rec.get("lin_m"),
                "set_duration_s": rec.get("avail"),
                "min_duration_s": rec.get("need"),
                "dwell": bool(rec.get("dwell") or seg.get("dwell")),
                "over_vel": rec.get("over_vel"),
                "over_acc": rec.get("over_acc"),
                "over_time": rec.get("over_time"),
                "fault_vel_joints": ",".join(names[j] for j in fv),
                "fault_vel_rad_s": ",".join("%.4f" % (rec.get("hop_w") or rec["speeds"])[j] for j in fv),
                "max_vel_rad_s": ",".join("%.4f" % (wmax[j] if j < len(wmax) else wmax[-1]) for j in fv),
                "fault_acc_joints": ",".join(names[j] for j in fa),
                "fault_acc_rad_s2": ",".join("%.4f" % rec["accs"][j] for j in fa),
                "max_acc_rad_s2": ",".join("%.4f" % (amax[j] if j < len(amax) else amax[-1]) for j in fa),
                "worst_vel": names[rec.get("worst_vel", 0)],
                "worst_acc": names[rec.get("worst_acc", 0)],
                "speed_rad_s": rec.get("speed"),
                "acc_rad_s2": rec.get("acc"),
            })
    out_dir = app_paths.ensure_dir(app_paths.EXPORTS_DIR)
    csv_path = Path(path) if path else out_dir / "bake_overspeed.csv"
    xlsx_path = csv_path.with_suffix(".xlsx")
    cols = [
        "seg", "hop", "t0_s", "t1_s", "dt_s", "lin_m", "set_duration_s",
        "min_duration_s", "dwell", "over_vel", "over_acc", "over_time",
        "fault_vel_joints", "fault_vel_rad_s", "max_vel_rad_s",
        "fault_acc_joints", "fault_acc_rad_s2", "max_acc_rad_s2",
        "worst_vel", "worst_acc", "speed_rad_s", "acc_rad_s2",
    ]
    try:
        import pandas as pd
        df = pd.DataFrame(rows, columns=cols)
        df.to_csv(csv_path, index=False)
        df.to_excel(xlsx_path, index=False)
    except Exception:
        import csv
        with open(csv_path, "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=cols)
            w.writeheader()
            for r in rows:
                w.writerow(r)
        xlsx_path = None
    print("overspeed report", csv_path, "rows", len(rows))
    return {"ok": True, "csv": str(csv_path), "xlsx": str(xlsx_path) if xlsx_path else None, "rows": len(rows)}


def export_overspeed():
    """/api/speed_export: rewrite the report from the current scored bake."""
    return write_overspeed_report()


def _first_overspeed_t():
    hops = list(baked_hops) if baked_hops else []
    if not hops:
        for s in segments:
            hops.extend(s.get("micro") or [])
    for hop in hops:
        if hop.get("over") or hop.get("status") == "too_fast":
            return float(hop.get("t1") or hop.get("t0") or 0.0)
    return None


def store_bake_motion():
    """Freeze hop speeds at bake time for timeline, export, and robot run."""
    global baked_hops, baked_points, _tl_cache
    baked_hops = timeline._spans_from_timed()
    pts = timed_joint_samples()
    baked_points = []
    for i, p in enumerate(pts):
        hop = baked_hops[i - 1] if i and (i - 1) < len(baked_hops) else None
        baked_points.append({
            "t": float(p["t"]),
            "q": list(p["q"]),
            "speed": float(hop["speed"]) if hop else 0.0,
            "acc": float(hop["acc"]) if hop else float(DEFAULT_ACC),
            "limit": None if hop is None else float(hop["limit"]),
            "acc_limit": None if hop is None else float(hop.get("acc_limit") or 0.0),
            "over": bool(hop["over"]) if hop else False,
        })
    _tl_cache = None
    print("bake motion stored", "points", len(baked_points), "hops", len(baked_hops))
    return baked_hops


def timed_joint_samples():
    assign_sample_times()
    out = []
    last_t = None
    for seg in segments:
        if seg.get("status") != "ok":
            break
        for sm in seg.get("samples") or []:
            q = sm.get("q")
            if q is None:
                continue
            t = float(sm.get("t") or 0.0)
            q = [float(v) for v in np.asarray(q, dtype=float).reshape(-1)[:6]]
            rec = {
                "t": t,
                "q": q,
                "speed": sm.get("speed"),
                "acc": sm.get("accel") or sm.get("acc") or DEFAULT_ACC,
                "limit": sm.get("limit"),
                "over": bool(sm.get("timing") == "too_fast"),
            }
            if last_t is not None and abs(t - last_t) < 1e-6:
                out[-1] = rec
            else:
                out.append(rec)
            last_t = t
    return out


def _interior_wp_times():
    wps = wp.waypoints or []
    if len(wps) < 3:
        return []
    return [float(w.get("t") or 0.0) for w in wps[1:-1]]


def _is_interior_wp_t(t, tol=0.02):
    t = float(t or 0.0)
    return any(abs(t - wt) <= tol for wt in _interior_wp_times())


def _joint_reversal(qa, qb, qc):
    vin = np.asarray(qb, dtype=float).reshape(-1)[:6] - np.asarray(qa, dtype=float).reshape(-1)[:6]
    vout = np.asarray(qc, dtype=float).reshape(-1)[:6] - np.asarray(qb, dtype=float).reshape(-1)[:6]
    if float(np.max(np.abs(vin) + np.abs(vout))) < 0.04:
        return False
    return bool(np.any((vin * vout) < -0.002))


def _dense_polyline():
    return len(wp.waypoints or []) >= 16


def diamond_timed_joints():
    """One timed q per diamond (segment endpoints). Raw SDK-style knots."""
    out = []
    last_t = None
    for seg in segments:
        if seg.get("status") != "ok":
            break
        sms = [sm for sm in (seg.get("samples") or []) if sm.get("q") is not None and sm.get("t") is not None]
        if not sms:
            continue
        ends = [sms[0]] if len(sms) == 1 else [sms[0], sms[-1]]
        for sm in ends:
            t = float(sm["t"])
            q = [float(v) for v in np.asarray(sm["q"], dtype=float).reshape(-1)[:6]]
            if last_t is not None and abs(t - last_t) < 1e-6:
                out[-1] = {"t": t, "q": q}
            else:
                out.append({"t": t, "q": q})
            last_t = t
    return out


def _fill_joint_times(recs, dt=0.02):
    """Linear joint fill so type-2 cubic cannot cut a corner between sparse knots."""
    if len(recs) < 2:
        return recs
    out = [{"t": float(recs[0]["t"]), "q": list(recs[0]["q"])[:6]}]
    prev = out[0]["q"]
    for rec in recs[1:]:
        t1 = float(rec["t"])
        q1 = _unwrap_toward(rec["q"], prev)
        t0 = out[-1]["t"]
        q0 = out[-1]["q"]
        span = t1 - t0
        if span > dt * 1.5:
            n = max(1, int(round(span / dt)))
            for k in range(1, n):
                u = k / float(n)
                out.append({
                    "t": t0 + span * u,
                    "q": [(1.0 - u) * q0[j] + u * q1[j] for j in range(6)],
                })
        out.append({"t": t1, "q": list(q1)})
        prev = q1
    return out


def execution_joint_samples():
    """Sim / real buffer: the baked samples, each dense span's IK every 10 ms in
    place of its samples, then the keyframe blends."""
    return _apply_blends(unblended_samples())


_base_cache = {"sig": None, "out": None}


def unblended_samples():
    """Baked samples with the dense points, before the keyframe blends (cached
    like padded_timed_joints; the Smooth popup's preview reads it per slider move)."""
    sig = _exec_sig(blends=False)
    if _base_cache["sig"] != sig or _base_cache["out"] is None:
        _base_cache["sig"], _base_cache["out"] = sig, _with_dense(_execution_base())
    return list(_base_cache["out"])


def _execution_base():
    """The baked samples only. No extra time-fill."""
    recs = []
    try:
        recs = [r for r in (_iter_motion_samples() or []) if r.get("q") is not None]
    except Exception:
        recs = timed_joint_samples()
    if len(recs) < 2:
        recs = timed_joint_samples()
    out = []
    for r in recs:
        t = float(r["t"])
        q = [float(v) for v in list(r["q"])[:6]]
        if out and abs(t - out[-1]["t"]) < 0.002:
            out[-1] = {"t": t, "q": q}
            continue
        out.append({"t": t, "q": q})
    return out


# ---------------------------------------------------------------------------
# Dense IK (settings.json dense_ik): after a bake, the arm's joints every
# DENSE_DT along each span, solved to the precise tolerance and seeded from the
# baked joints there, so the upload / Simulate don't join samples ~0.1 s apart
# (CineRobo solves every 10 ms). The baked samples are solved to 2 mm / 3 deg,
# loose enough for their joints to wander; the dense points are solved to
# IK_PRECISE_*. A point that won't solve, or lands more than DENSE_JUMP_DEG
# from its seed, is skipped (the upload's curve joins its neighbours). Kept per
# span in seg["dense"] with seg["dense_sig"]: any change to the span's samples
# (times, joints) makes it stale and it is ignored until the next bake.
DENSE_IK = True
SKIP_IK_SHARE = 0.25   # the bake may leave out up to this share of a span's interior samples that won't solve
SKIP_IK_RUN = 2        # and at most this many in a row
DENSE_DT = 0.01
DENSE_JUMP_DEG = 3.0
DENSE_MIN_KEEP = 0.5
DENSE_ROT_M_PER_RAD = 0.05   # progress weight of turning (metres per radian) for the dense curve   # a span keeping less than this share of its points uses its baked samples

_last_dense = [None]
bake_progress = {"stage": "", "span": 0, "spans": 0, "done": 0, "total": 0, "t0": 0.0, "note": "", "at": 0.0}


def _progress(**k):
    bake_progress.update(k)
    bake_progress["at"] = time.time()


def progress_dict():
    """What the bake is doing now (read without the arm lock: /api/bake_progress)."""
    d = dict(bake_progress)
    d["baking"] = bool(globals().get("_baking"))
    d["elapsed"] = round(time.time() - float(d.get("t0") or time.time()), 2) if d["baking"] else 0.0
    return d


def _dense_sig(i, seg):
    sms = seg.get("samples") or []
    return (
        seg.get("sig"),
        tuple(round(float(sm.get("t") or 0.0), 5) for sm in sms),
        tuple(tuple(np.round(np.asarray(sm["q"], dtype=float).reshape(-1)[:6], 5)) if sm.get("q") is not None else None
              for sm in sms),
        round(float(DENSE_DT), 5),
    )


def _span_dense_ok(i, seg):
    return bool(seg.get("dense")) and seg.get("dense_sig") == _dense_sig(i, seg)


def _dense_moving(i, seg):
    sms = [sm for sm in (seg.get("samples") or []) if sm.get("q") is not None and sm.get("t") is not None]
    if len(sms) < 2 or seg.get("dwell") or seg.get("force_fk") or _seg_force_fk(i) or seg.get("imported"):
        return None
    if float(sms[-1]["t"]) - float(sms[0]["t"]) < 2 * DENSE_DT:
        return None
    return sms


def _dense_runs():
    """Runs of consecutive baked moving spans: [[(i, samples), ...], ...]. A
    pause (dwell), a Force FK span or an unbaked one ends a run."""
    runs, cur = [], []
    for i, seg in enumerate(segments):
        if seg.get("status") != "ok":
            break
        sms = _dense_moving(i, seg)
        if sms is None:
            if cur:
                runs.append(cur)
            cur = []
            continue
        if cur and abs(float(cur[-1][1][-1]["t"]) - float(sms[0]["t"])) > 1e-6:
            runs.append(cur)
            cur = []
        cur.append((i, sms))
    if cur:
        runs.append(cur)
    return runs


def _dense_run(run, only=None):
    """{span index: ([{t, q}], dropped, wanted)} for one run. Position and
    rotation are one C2 curve over the whole run through every baked sample
    (per span they turned a corner at each waypoint: the arm's biggest jolts);
    a span with a Look At is aimed again from those positions."""
    from scipy.interpolate import CubicSpline
    from scipy.spatial.transform import RotationSpline
    ts, pos, rots, qs, owner = [], [], [], [], []
    for i, sms in run:
        for k, sm in enumerate(sms):
            t = float(sm["t"])
            if ts and t <= ts[-1] + 1e-6:
                continue   # the waypoint the spans share, or a repeated time
            ts.append(t)
            pos.append(_as3(sm.get("pos")))
            rots.append(_wxyz_to_xyzw(_as4(sm.get("wxyz"))))
            q = np.asarray(sm["q"], dtype=float).reshape(-1)[:6]
            qs.append(q if not qs else _unwrap_toward(q, qs[-1], limits=False))
            owner.append(i)
    ts = np.asarray(ts)
    if len(ts) < 2:
        return {}
    pos = np.asarray(pos)
    qs = np.asarray(qs)
    # Position and rotation both follow the path's progress (distance + a share
    # of turning, so a span that only turns still progresses), and progress over
    # time is one curve that is at rest where the run ends (the path's end, a
    # pause, a Force FK move). Spline in time, the rotation kept turning
    # into the stop (zero acceleration, not zero speed, at its ends) while the
    # position slowed: the joints sped up again over the last 0.1 s.
    rr_obj = R.from_quat(np.asarray(rots))
    steps = np.linalg.norm(np.diff(pos, axis=0), axis=1) + DENSE_ROT_M_PER_RAD * \
        (rr_obj[:-1].inv() * rr_obj[1:]).magnitude() if len(ts) > 1 else np.zeros(0)
    prog = np.r_[0.0, np.cumsum(np.maximum(steps, 1e-7))]
    pos_f = rot_f = None
    if len(ts) > 2:
        # At rest at the run's end only: the first span starts at full speed (no
        # speed-up at the path's start yet), and a rest start squeezed 0 -> full
        # speed into its first sample hop (1300 deg/s^2 on J4).
        # At rest at the start too when the run starts from rest: the path's
        # speed-up (_start_accel_first_span) or a pause before it (flow timing
        # brings the span to 0 there). Left free, the curve overshot the slow
        # first hops of a speed-up (2670 deg/s^2 on J4 at 0.18 s).
        first = run[0][0]
        rest_start = (first == 0 and bool(segments[0].get("ramp_start"))) or \
            (first > 0 and bool(segments[first - 1].get("dwell")) and FLOW_TIMING)
        prog_t = CubicSpline(ts, prog, bc_type=("clamped" if rest_start else "not-a-knot", "clamped"))
        pos_p = CubicSpline(prog, pos, axis=0)
        rot_p = RotationSpline(prog, rr_obj)

        def _p(t):
            return float(np.clip(prog_t(t), prog[0], prog[-1]))

        def pos_f(t):
            return pos_p(_p(t))

        def rot_f(tt):
            return rot_p([_p(tt[0])])
    out = {}
    jump = np.radians(DENSE_JUMP_DEG)
    prev = None
    for i, sms in run:
        if only is not None and i not in only:
            d = segments[i].get("dense") or []
            prev = np.asarray(d[-1]["q"], dtype=float) if d else None
            continue   # still current: kept (only the changed spans are solved again)
        a, b = float(sms[0]["t"]), float(sms[-1]["t"])
        n = max(2, int(round((b - a) / DENSE_DT)) + 1)
        pts = []
        for t in np.linspace(a, b, n):
            if pos_f is not None:
                p = pos_f(t)
                w = _xyzw_to_wxyz(rot_f([t]).as_quat()[0])
            else:
                u = (t - ts[0]) / (ts[1] - ts[0])
                p = pos[0] + (pos[1] - pos[0]) * u
                w = _xyzw_to_wxyz(Slerp(ts, R.from_quat(np.asarray(rots)))([t]).as_quat()[0])
            pts.append({"pos": np.asarray(p, dtype=float).reshape(3), "wxyz": w, "t": float(t),
                        "u": (t - a) / max(1e-9, b - a)})
        if _track_spec_for_seg(i):
            _aim_samples_at_track(i, pts)
        got, dropped = [], 0
        for pt in pts:
            j = int(np.clip(np.searchsorted(ts, pt["t"]) - 1, 0, len(ts) - 2))
            uu = (pt["t"] - ts[j]) / max(1e-9, ts[j + 1] - ts[j])
            seed = (1.0 - uu) * qs[j] + uu * qs[j + 1]
            q = None
            try:
                ee_p, ee_w = rr._ee_from_cursor(pt["pos"], pt["wxyz"], "sim")
                q = rr.solve_backup_ik(ee_p, ee_w, seed_q=prev if prev is not None else seed,
                                       quiet=True, precise=True, fine=True)
            except Exception as e:
                print("dense IK error span", i, "t %.3f" % pt["t"], e)
            if q is not None:
                q = _unwrap_toward(np.asarray(q, dtype=float).reshape(-1)[:6], seed, limits=False)
                if float(np.max(np.abs(q - seed))) > jump or _over_limit(q) is not None:
                    q = None
            if q is None:
                dropped += 1
                continue
            got.append({"t": pt["t"], "q": [float(v) for v in q]})
            prev = q
            bake_progress["done"] = bake_progress.get("done", 0) + 1
            if len(got) % 20 == 0:
                _progress()
        out[i] = (got, dropped, len(pts))
    return out


def run_dense_pass(force=False):
    """Dense IK for every run of baked spans in which a span changed since its last pass."""
    if not DENSE_IK:
        return {"spans": 0, "points": 0, "dropped": 0, "off": True}
    t_all = time.time()
    runs = _dense_runs()
    total = sum(int(round((float(sms[-1]["t"]) - float(sms[0]["t"])) / DENSE_DT)) + 1 for run in runs for _i, sms in run)
    _progress(stage="dense IK", span=0, spans=len(segments), done=0, total=total, note="")
    in_run = {i for run in runs for i, _s in run}
    for i, seg in enumerate(segments):
        if i not in in_run:
            seg["dense"] = None
            seg["dense_sig"] = None
    n_pts = n_drop = n_spans = n_cached = 0
    for run in runs:
        if not force and all(_span_dense_ok(i, segments[i]) for i, _s in run):
            for i, _s in run:
                n_cached += 1
                n_pts += len(segments[i]["dense"])
                bake_progress["done"] += len(segments[i]["dense"])
            continue
        _progress(span=run[0][0] + 1)
        t0 = time.time()
        stale = None if force else {i for i, _s in run if not _span_dense_ok(i, segments[i])}
        res = _dense_run(run, only=stale)
        ms = 1000.0 * (time.time() - t0)
        n_run = 0
        for i, _s in run:
            seg = segments[i]
            if stale is not None and i not in stale:
                n_cached += 1
                n_pts += len(seg["dense"])
                continue
            got, dropped, n = res.get(i, ([], 0, 0))
            seg["dense"] = None
            seg["dense_sig"] = None
            if len(got) < max(2, DENSE_MIN_KEEP * n):
                print("dense IK span %d: only %d / %d points solved, using its baked samples" % (i, len(got), n))
                n_drop += n - len(got)
                continue
            seg["dense"] = got
            seg["dense_sig"] = _dense_sig(i, seg)
            n_spans += 1
            n_pts += len(got)
            n_drop += dropped
            n_run += n
            print("dense IK span %d: %d points solved, %d dropped" % (i, len(got), dropped))
        print("dense IK spans %d-%d: %.0f ms (%.1f ms per point)" % (
            run[0][0], run[-1][0], ms, ms / max(1, n_run)))
    s = time.time() - t_all
    note = "dense IK %d points (%d dropped) in %.1f s" % (n_pts, n_drop, s)
    if n_cached:
        note += ", %d span(s) unchanged" % n_cached
    print("bake:", note)
    _progress(stage="", note=note)
    return {"spans": n_spans, "points": n_pts, "dropped": n_drop, "cached": n_cached, "seconds": round(s, 2)}


def dense_status():
    """{spans, points, stale} of the dense pass as the path is now."""
    spans = pts = stale = 0
    for i, seg in enumerate(segments):
        if seg.get("dense"):
            if _span_dense_ok(i, seg):
                spans += 1
                pts += len(seg["dense"])
            else:
                stale += 1
    return {"on": bool(DENSE_IK), "spans": spans, "points": pts, "stale": stale}


def _with_dense(recs):
    """Execution samples with each dense span's points in place of its baked ones."""
    if not DENSE_IK or not recs:
        return recs
    spans = []
    for i, seg in enumerate(segments):
        if seg.get("status") != "ok":
            break
        if _span_dense_ok(i, seg):
            spans.append((seg["dense"][0]["t"], seg["dense"][-1]["t"], seg["dense"]))
    if not spans:
        return recs
    out = []
    for r in recs:
        t = float(r["t"])
        if any(a - 1e-9 <= t <= b + 1e-9 for a, b, _p in spans):
            continue   # inside a dense span: its points replace it
        out.append(r)
    for _a, _b, pts in spans:
        out.extend({"t": float(p["t"]), "q": list(p["q"])} for p in pts)
    out.sort(key=lambda r: r["t"])
    merged = []
    for r in out:
        if merged and abs(r["t"] - merged[-1]["t"]) < 0.002:
            merged[-1] = r
        else:
            merged.append(r)
    # Joints continuous across spans (dense points are unwrapped near their seeds).
    for k in range(1, len(merged)):
        merged[k]["q"] = [float(v) for v in _unwrap_toward(merged[k]["q"], merged[k - 1]["q"], limits=False)]
    return merged


# ---------------------------------------------------------------------------
# Imported joints (a CineRobo joint command export): each span keeps the file's
# own joints and times as its samples (seg["imported"]), so Simulate and the
# upload play them as they are, with no IK. The waypoints (every 1 s) are still
# there to edit: a span whose waypoints or handles change, or whose times move,
# is rebuilt and baked the usual way; the others keep their imported joints.

def _cursor_from_q(q):
    """Sim cursor pose (world) for joints q, on the IK model (robot_sim untouched)."""
    with rr._ik_lock:
        m = rr.robot_ik
        old = np.asarray(m.angle_vector(), dtype=float).copy()
        try:
            m.angle_vector(np.asarray(q, dtype=float).reshape(-1)[:6])
            pos, wxyz = rr._cursor_pose_from_ee(m, "sim")
        finally:
            m.angle_vector(old)
    return np.asarray(pos, dtype=float).reshape(3), np.asarray(wxyz, dtype=float).reshape(4)


def _imported_ok(i, seg):
    """An imported span still as imported: same waypoints and handles, same end times."""
    if not seg.get("imported") or seg.get("status") != "ok":
        return False
    if i + 1 >= len(wp.waypoints) or seg.get("sig") != (_wp_sig(i), _wp_sig(i + 1)):
        return False
    sms = seg.get("samples") or []
    if len(sms) < 2:
        return False
    t0 = float(wp.waypoints[i].get("t") or 0.0)
    t1 = float(wp.waypoints[i + 1].get("t") or t0)
    return abs(float(sms[0].get("t") or 0.0) - t0) < 1e-4 and abs(float(sms[-1].get("t") or 0.0) - t1) < 1e-4


def adopt_imported_joints(rows):
    """rows: [{t, joints}] (the file's points). Spans take them as their samples."""
    global _speed_valid, _tl_cache, _bake_generation
    pts = []
    for r in rows or []:
        q = r.get("joints") if r.get("joints") is not None else r.get("q")
        if q is None or r.get("t") is None:
            continue
        pts.append((float(r["t"]), np.asarray(q, dtype=float).reshape(-1)[:6]))
    pts.sort(key=lambda x: x[0])
    for k in range(1, len(pts)):
        pts[k] = (pts[k][0], _unwrap_toward(pts[k][1], pts[k - 1][1], limits=False))
    rebuild_preview()
    times = [p[0] for p in pts]
    import bisect
    n_spans = n_pts = 0
    for i, seg in enumerate(segments):
        if i + 1 >= len(wp.waypoints):
            break
        t0 = float(wp.waypoints[i].get("t") or 0.0)
        t1 = float(wp.waypoints[i + 1].get("t") or t0)
        a = bisect.bisect_left(times, t0 - 1e-6)
        b = bisect.bisect_right(times, t1 + 1e-6)
        span = pts[a:b]
        if len(span) < 2:
            continue
        samples = []
        s_acc = 0.0
        prev = None
        for t, q in span:
            pos, wxyz = _cursor_from_q(q)
            if prev is not None:
                s_acc += float(np.linalg.norm(pos - prev))
            prev = pos
            sm = _empty_sample(pos, wxyz, 0.0, s_acc)
            sm["q"] = q.copy()
            sm["t"] = float(t)
            sm["t_lock"] = float(t)
            samples.append(sm)
        total = max(s_acc, 1e-9)
        for sm in samples:
            sm["u"] = float(sm["s"]) / total
        samples[0]["t"], samples[-1]["t"] = t0, t1
        seg["samples"] = samples
        seg["status"] = "ok"
        seg["imported"] = True
        seg["spacing"] = float(spacing)
        seg["sig"] = (_wp_sig(i), _wp_sig(i + 1))
        seg["timing"] = None
        seg["dense"] = None
        seg["dense_sig"] = None
        seg["fail_index"] = None
        wp.waypoints[i]["q"] = _wrap_pi(samples[0]["q"])
        wp.waypoints[i + 1]["q"] = _wrap_pi(samples[-1]["q"])
        wp.waypoints[i]["q_dirty"] = wp.waypoints[i + 1]["q_dirty"] = False
        n_spans += 1
        n_pts += len(samples)
    _bake_generation += 1
    _tl_cache = None
    if n_spans == len(segments) and segments:
        assign_sample_times()
        evaluate_timing(force=True)
        _speed_valid = True
        store_bake_motion()
    _draw_sample_dots()
    if hasattr(wp, "draw_path"):
        wp.draw_path()
    print("imported joints: %d spans, %d samples kept as they are (no IK)" % (n_spans, n_pts))
    return {"spans": n_spans, "samples": n_pts}


# ---------------------------------------------------------------------------
# Keyframe blends (Transition > Smooth…, waypoint["smooth"] = {range, strength}):
# at a keyframe where the path turns, each joint's speed changes within a
# sample or two (J4 went from +20 to -30 deg/s in ~0.2 s on the figure-eight).
# Moving sample frames in time cannot remove a change of direction, so the
# execution samples (Simulate, the upload) are blended across the keyframe:
# over [tk - range, tk + range] each joint follows a quintic that matches the
# joints' position, speed and acceleration at both window edges, mixed with
# the original by strength. The arm then rounds the keyframe a little (like a
# blend radius) instead of passing exactly through it; blend_report() says by
# how much.
BLEND_DT = 0.01


def _quintic(q0, v0, a0, q1, v1, a1, h, tau):
    """Quintic (per joint) from (q0, v0, a0) at 0 to (q1, v1, a1) at h, at times tau."""
    T = np.asarray(tau, dtype=float)[:, None] / h
    c0, c1, c2 = q0, v0 * h, 0.5 * a0 * h * h
    c3 = 10 * (q1 - q0) - (6 * v0 + 4 * v1) * h - (1.5 * a0 - 0.5 * a1) * h * h
    c4 = -15 * (q1 - q0) + (8 * v0 + 7 * v1) * h + (1.5 * a0 - a1) * h * h
    c5 = 6 * (q1 - q0) - 3 * (v0 + v1) * h - 0.5 * (a0 - a1) * h * h
    return c0 + T * (c1 + T * (c2 + T * (c3 + T * (c4 + T * c5))))


def _blend_windows():
    """[(waypoint index, a, b, tk, strength)] of the keyframes with a blend."""
    wps = wp.waypoints or []
    out = []
    for i in range(1, len(wps) - 1):
        sm = wps[i].get("smooth") or {}
        r = float(sm.get("range") or 0.0)
        st = float(sm.get("strength") if sm.get("strength") is not None else 1.0)
        if r <= 0 or st <= 0:
            continue
        if i - 1 < len(segments) and segments[i - 1].get("dwell"):
            continue
        if i < len(segments) and segments[i].get("dwell"):
            continue
        t_prev = float(wps[i - 1].get("t") or 0.0)
        tk = float(wps[i].get("t") or 0.0)
        t_next = float(wps[i + 1].get("t") or tk)
        # At most half of each span, so two blends next to each other never overlap.
        rl = min(r, 0.5 * (tk - t_prev))
        rr_ = min(r, 0.5 * (t_next - tk))
        if rl < 0.02 or rr_ < 0.02:
            continue
        out.append((i, tk - rl, tk + rr_, tk, min(1.0, st)))
    return out


def _apply_blends(recs, windows=None, report=None):
    """recs [{t, q}] (sorted) with the keyframe blends applied."""
    windows = _blend_windows() if windows is None else windows
    if not windows or len(recs) < 4:
        return recs
    from scipy.interpolate import CubicSpline
    ts = np.array([float(r["t"]) for r in recs])
    qs = np.array([np.asarray(r["q"], dtype=float)[:6] for r in recs])
    keep = np.r_[True, np.diff(ts) > 1e-6]
    ts, qs = ts[keep], qs[keep]
    if len(ts) < 4:
        return recs
    sp = CubicSpline(ts, qs, axis=0)
    out = [r for r in recs]
    for i, a, b, tk, st in windows:
        if a <= ts[0] or b >= ts[-1]:
            continue
        q0, v0, a0 = sp(a), sp(a, 1), sp(a, 2)
        q1, v1, a1 = sp(b), sp(b, 1), sp(b, 2)
        h = b - a
        inner = np.arange(a + BLEND_DT, b - 1e-9, BLEND_DT)
        tq = np.r_[inner]
        blend = _quintic(q0, v0, a0, q1, v1, a1, h, tq - a)
        orig = sp(tq)
        new = (1.0 - st) * orig + st * blend
        out = [r for r in out if not (a < float(r["t"]) < b)]
        out.extend({"t": float(t), "q": [float(v) for v in q]} for t, q in zip(tq, new))
        if report is not None:
            k = int(np.argmin(np.abs(tq - tk)))
            report.append({"index": i, "window": [round(a, 3), round(b, 3)],
                           "dev_deg": round(float(np.degrees(np.max(np.abs(new[k] - orig[k])))), 2)})
    out.sort(key=lambda r: r["t"])
    return out


def blend_report():
    rep = []
    try:
        _apply_blends(unblended_samples(), report=rep)
    except Exception as e:
        print("blend report failed:", e)
    return rep


def _blend_interior_knots(samples):
    if len(samples) < 3:
        return samples
    out = []
    n = len(samples)
    for i, s in enumerate(samples):
        if 0 < i < n - 1 and _is_interior_wp_t(s.get("t"), tol=0.02):
            if _joint_reversal(samples[i - 1]["q"], s["q"], samples[i + 1]["q"]):
                continue
        out.append({"t": float(s["t"]), "q": list(s["q"])[:6]})
    return out


def _pad_holds(samples, dt=0.05):
    """Repeat identical q across a dwell so type-2 cubic cannot carry velocity."""
    if not samples or len(samples) < 2:
        return samples
    out = [{"t": float(samples[0]["t"]), "q": list(samples[0]["q"])[:6]}]
    for rec in samples[1:]:
        t1 = float(rec["t"])
        q1 = list(rec["q"])[:6]
        t0 = out[-1]["t"]
        q0 = out[-1]["q"]
        span = t1 - t0
        same = False
        try:
            same = float(np.max(np.abs(np.asarray(q0, dtype=float) - np.asarray(q1, dtype=float)))) < 1e-5
        except Exception:
            same = False
        if same and span > dt * 1.5:
            n = max(2, int(round(span / dt)))
            for k in range(1, n):
                out.append({"t": t0 + span * k / float(n), "q": list(q0)})
        out.append({"t": t1, "q": list(q1)})
    return out


_exec_cache = {"sig": None, "out": None}


def _exec_sig(blends=True):
    """Cheap fingerprint of everything the execution samples come from: the
    viewer loop asks for them every tick (real_path_status -> _first_path_q),
    and rebuilding ~1700 IK-every-10-ms points each time (unwrap, merge,
    blends) took ~98 % of the loop and starved every web request."""
    parts = [_bake_generation, bool(DENSE_IK), len(segments)]
    for seg in segments:
        sms = seg.get("samples") or []
        parts.append((id(seg), seg.get("status"), len(sms), id(seg.get("dense")), seg.get("dwell"),
                      hash(tuple((sm.get("t"), id(sm.get("q"))) for sm in sms))))
    parts.append(tuple((w.get("t"), repr(w.get("smooth")) if blends else None) for w in (wp.waypoints or [])))
    return hash(tuple(parts))


def padded_timed_joints(samples=None):
    """Joint samples from t=0. Diamonds stay in the list. Without samples: the
    path's own, cached until the bake changes (a new list each call; the
    entries are shared, so callers must not change them)."""
    if not samples:
        sig = _exec_sig()
        if _exec_cache["sig"] == sig and _exec_cache["out"] is not None:
            return list(_exec_cache["out"])
        out = _padded_from(execution_joint_samples())
        _exec_cache["sig"], _exec_cache["out"] = sig, out
        return list(out)
    return _padded_from(samples)


def _padded_from(samples):
    if not samples:
        return []
    q0 = list(samples[0]["q"])
    t0 = float(samples[0]["t"])
    out = []
    if t0 > 1e-6:
        out.append({"t": 0.0, "q": q0})
        out.append({"t": t0, "q": list(q0)})
        for sm in samples:
            if abs(float(sm["t"]) - t0) < 1e-9:
                continue
            out.append({"t": float(sm["t"]), "q": list(sm["q"])})
    else:
        out = [{"t": float(s["t"]), "q": list(s["q"])} for s in samples]
    return _pad_holds(out)


def sample_interval(samples=None):
    samples = samples if samples is not None else padded_timed_joints()
    dts = []
    for a, b in zip(samples, samples[1:]):
        dt = float(b["t"]) - float(a["t"])
        if dt > 1e-6:
            dts.append(dt)
    if not dts:
        return 0.01
    dts.sort()
    return max(0.005, float(dts[len(dts) // 2]))


def is_ik_playable():
    """IK-solved prefix long enough to animate in sim (timing may be yellow/orange)."""
    if not segments or len(wp.waypoints) < 2:
        return False
    n = 0
    for seg in segments:
        if seg.get("status") != "ok":
            break
        for sm in seg.get("samples") or []:
            if sm.get("q") is not None:
                n += 1
    return n >= 2


def is_sim_playable():
    """Simulate needs the whole path baked as it is now: every span solved and
    timed (too fast is fine for a preview), no frames outside their span. The
    old test (an IK-solved prefix) left Simulate on after an edit unbaked a span
    (a new waypoint, a transition: grey), and it played the motion from before."""
    if not is_ik_playable():
        return False
    for seg in segments:
        if seg.get("status") != "ok" or seg.get("timing") in (None, "uncalc"):
            return False
    return not out_of_span()


def is_runnable():
    """Real Run needs a finished bake: IK plus every span scored, including Force FK."""
    if not segments:
        return False
    if not is_ik_playable():
        return False
    if out_of_span():
        return False
    if any(s.get("timing") == "too_fast" for s in segments):
        return False
    if any(s.get("status") != "ok" or s.get("timing") not in ("ok", "fk") for s in segments):
        return False
    return True


def status_dict():
    qs = joint_path_all()
    ik_pts = 0
    ik_total = 0
    speed_ok = 0
    speed_fail = 0
    speed_pending = 0
    for seg in segments:
        sms = list(seg.get("samples") or [])
        ik_total += len(sms)
        ik_pts += sum(1 for sm in sms if sm.get("q") is not None)
        hops = list(seg.get("micro") or [])
        if not hops and len(sms) >= 2:
            hops = sms[1:]
        timing = seg.get("timing")
        st = seg.get("status")
        n_h = max(0, len(hops))
        if st != "ok":
            speed_pending += n_h
        elif timing in ("ok", "fk"):
            speed_ok += n_h
        elif timing == "too_fast":
            speed_fail += n_h
        else:
            speed_pending += n_h
    hop_n = len(baked_hops or [])
    return {
        "spacing": spacing,
        "segments": len(segments),
        "ok": sum(1 for s in segments if s["status"] == "ok"),
        "fail": sum(1 for s in segments if s["status"] == "fail"),
        "pending": sum(1 for s in segments if s["status"] == "pending"),
        "samples": len(qs),
        "ik_pts": ik_pts,
        "ik_total": ik_total,
        "speed_ok": speed_ok,
        "speed_fail": speed_fail,
        "speed_pending": speed_pending,
        "speed_total": speed_ok + speed_fail + speed_pending,
        "hops": hop_n,
        "speed_valid": bool(_speed_valid),
        "baking": bool(globals().get("_baking")),
        "runnable": is_runnable(),
        "ik_ok": bool(segments) and all(s.get("status") == "ok" for s in segments),
        "path_distance": path_distance(),
        "show_viewer_samples": bool(show_viewer_samples),
        "show_tl_samples": bool(show_tl_samples),
        "dense": dense_status(),
        "progress": progress_dict(),
    }


def _json_sample(sm):
    def arr(x, n):
        if x is None:
            return None
        return [float(v) for v in np.asarray(x, dtype=float).reshape(-1)[:n]]
    return {
        "t": None if sm.get("t") is None else float(sm["t"]),
        "u": sm.get("u"),
        "s": sm.get("s"),
        "pos": arr(sm.get("pos"), 3),
        "wxyz": arr(sm.get("wxyz"), 4),
        "q": arr(sm.get("q"), 6),
        "timing": sm.get("timing"),
        "speed": sm.get("speed"),
        "accel": sm.get("accel"),
        "limit": sm.get("limit"),
        "t_lock": sm.get("t_lock"),
    }


def export_bake_state():
    segs = []
    for seg in segments:
        segs.append({
            "status": seg.get("status"),
            "timing": seg.get("timing"),
            "fail_index": seg.get("fail_index"),
            "samples": [_json_sample(sm) for sm in (seg.get("samples") or [])],
            "micro": list(seg.get("micro") or []),
        })
    return {
        "spacing": float(spacing),
        "speed_valid": bool(_speed_valid),
        "segments": segs,
        "hops": list(baked_hops),
        "points": list(baked_points),
    }


def import_bake_state(data):
    global segments, baked_hops, baked_points, _speed_valid, spacing
    if not data:
        return False
    if data.get("spacing") is not None:
        try:
            spacing = float(data["spacing"])
        except Exception:
            pass
    _sync_segment_count()
    raw = data.get("segments") or []
    for i, rec in enumerate(raw):
        if i >= len(segments):
            break
        samples = []
        for sm in rec.get("samples") or []:
            item = dict(sm)
            if sm.get("pos") is not None:
                item["pos"] = np.asarray(sm["pos"], dtype=float).reshape(-1)[:3]
            if sm.get("wxyz") is not None:
                item["wxyz"] = np.asarray(sm["wxyz"], dtype=float).reshape(-1)[:4]
            if sm.get("q") is not None:
                item["q"] = np.asarray(sm["q"], dtype=float).reshape(-1)[:6]
            samples.append(item)
        segments[i]["status"] = rec.get("status") or "pending"
        segments[i]["timing"] = rec.get("timing")
        segments[i]["fail_index"] = rec.get("fail_index")
        segments[i]["samples"] = samples
        segments[i]["micro"] = list(rec.get("micro") or [])
    baked_hops = list(data.get("hops") or [])
    baked_points = list(data.get("points") or [])
    _speed_valid = bool(data.get("speed_valid"))
    if any((s.get("samples") or []) for s in segments):
        try:
            evaluate_timing(force=True)
        except Exception as e:
            print("import timing failed", e)
    _draw_sample_dots()
    if hasattr(wp, "draw_path"):
        wp.draw_path()
    return True


# Timeline control (diamond drag, sample times, transitions, clipboard) lives
# in timeline.py; importing it exposes those functions here as bake.<name>.
import timeline  # noqa: E402,F401
