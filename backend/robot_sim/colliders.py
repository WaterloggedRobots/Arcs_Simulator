"""Collider component: sphere / cube collider boxes on scene objects, and one
robot-shaped collider on the Aubo Arm (sim_bot, the sim robot's base).

Scene objects hold a list of collider boxes, each a local transform relative
to the object's origin plus a full size in meters (independent of the
object's scale). The Aubo Arm's collider is the whole sim robot: one convex
hull per URDF link, grown by a margin. Its shape and size are fixed. The sim
cursor cannot take a collider; it is part of the arm's.

Data lives on the owner so undo snapshots and saves carry it:
  scene object -> obj["collider"]
      {"enabled": bool, "stop": bool,
       "items": [{"shape": "cube"|"sphere", "pos": [x, y, z],
                  "wxyz": [w, x, y, z], "scale": [sx, sy, sz]}]}
  Aubo Arm     -> wp.sim_collider (per arm; owner "sim" here)
      {"enabled": bool, "stop": bool, "margin": float}

Green outlines are drawn only while the Collider panel is clicked (focused);
selecting the object again hides them. During simulation, owners whose
colliders touch another owner's are tinted red, and a new contact pauses the
simulation when either side has "stop simulation if collide" ticked.
"""
import functools
import threading

import numpy as np

import waypoints as wp

OUTLINE_RGB = (60, 220, 90)
HIT_RGB = (230, 40, 40)
SHAPES = ("cube", "sphere")
MIN_SIZE = 1e-3

_lock = threading.RLock()
_focus_owner = None  # owner whose Collider panel was clicked
_viz = {}            # owner -> {"sig": ..., "handles": [(handle, kind, ref)]}
_viz_seq = 0
_robot_geom = {"model_id": None, "links": []}
_tinted = {}         # owner -> original rgb (objects) / True (robot)
_contacts = set()    # frozenset({owner_a, owner_b}) touching on the last tick
_status = {"hits": [], "pairs": [], "paused_by": None, "pause_seq": 0}


def _locked(fn):
    @functools.wraps(fn)
    def inner(*a, **k):
        with _lock:
            return fn(*a, **k)
    return inner


def _sv():
    import simulatorview
    return simulatorview


def _rr():
    import robot_runtime
    return robot_runtime


def _norm_owner(owner):
    """Owner key: "sim" for the active arm's robot collider (asked for as the
    Aubo Arm, sim_bot[@arm], or the old "sim" / "sim_cursor" ids, which also
    stand for the robot when a child names one as its parent), else the
    scene object id."""
    o = str(owner or "")
    if o == "sim":
        return o
    try:
        import arms
        base, aid = arms.split_id(o)
        if base in ("sim_bot", "sim_cursor") and aid is not None and aid == arms.current():
            return "sim"
    except Exception:
        if o in ("sim_cursor", "sim_bot"):
            return "sim"
    return o


def _gimbal_of(owner):
    """The gimbal object when owner is a Sim gimbal ("<oid>#sim"), else None."""
    o = str(owner or "")
    if not o.endswith("#sim"):
        return None
    obj = _sv()._find_object(o[:-4])
    return obj if obj is not None and obj.get("kind") == "gimbal" else None


def _gimbal_mod():
    import gimbal
    return gimbal


def _vec(v, n, fill):
    a = np.asarray(v if v is not None else fill, dtype=float).reshape(-1)
    if a.size < n:
        a = np.concatenate([a, np.asarray(fill, dtype=float).reshape(-1)[a.size:n]])
    return a[:n]


def _unit_q(q):
    q = _vec(q, 4, [1, 0, 0, 0])
    n = float(np.linalg.norm(q)) or 1.0
    return q / n


# ---------------------------------------------------------------------------
# Records
# ---------------------------------------------------------------------------
def clean_item(rec):
    rec = rec if isinstance(rec, dict) else {}
    shape = str(rec.get("shape") or "cube").lower()
    if shape not in SHAPES:
        shape = "cube"
    sc = np.abs(_vec(rec.get("scale"), 3, [0.1, 0.1, 0.1]))
    sc = np.maximum(sc, MIN_SIZE)
    if shape == "sphere":
        sc = np.full(3, float(np.max(sc)))
    out = {
        "shape": shape,
        "pos": [float(v) for v in _vec(rec.get("pos"), 3, [0, 0, 0])],
        "wxyz": [float(v) for v in _unit_q(rec.get("wxyz"))],
        "scale": [float(v) for v in sc],
    }
    ref = rec.get("ref")
    if ref is not None:
        r = np.abs(_vec(ref, 3, [1, 1, 1]))
        if np.all(r > 1e-9):
            out["ref"] = [float(v) for v in r]
    return out


def _obj_scale(obj):
    return np.maximum(np.abs(_vec((obj or {}).get("scale"), 3, [1, 1, 1])), 1e-9)


def _effective(obj, it):
    """The box as it is now: its size and offset stretched by the object's
    scale since the box was made or last edited ("ref"). Boxes kept their size
    when the object was scaled, so a scaled-up obstacle had a small collider
    deep inside it and the arm went through. A box without "ref" (older
    projects) takes the object's scale now, so it doesn't change."""
    s = _obj_scale(obj)
    ref = it.get("ref")
    if ref is None:
        it["ref"] = [float(v) for v in s]
        ratio = np.ones(3)
    else:
        ratio = s / np.maximum(np.abs(_vec(ref, 3, [1, 1, 1])), 1e-9)
    sc = np.abs(_vec(it.get("scale"), 3, [0.1] * 3)) * ratio
    if it.get("shape") == "sphere":
        sc = np.full(3, float(np.max(sc)))
    pos = _vec(it.get("pos"), 3, [0, 0, 0]) * ratio
    return pos, sc


def _effective_item(obj, it):
    pos, sc = _effective(obj, it)
    e = dict(it)
    e["pos"] = [float(v) for v in pos]
    e["scale"] = [float(v) for v in sc]
    return e


def clean_collider(rec):
    """JSON-safe copy of a scene-object collider record, or None."""
    if not isinstance(rec, dict):
        return None
    return {
        "enabled": bool(rec.get("enabled", True)),
        "stop": bool(rec.get("stop", False)),
        "ignore_parent": bool(rec.get("ignore_parent", False)),
        "items": [clean_item(it) for it in (rec.get("items") or []) if isinstance(it, dict)],
    }


def clean_sim_collider(rec):
    """JSON-safe copy of the sim cursor's collider record, or None."""
    if not isinstance(rec, dict):
        return None
    try:
        margin = max(0.0, float(rec.get("margin") or 0.0))
    except (TypeError, ValueError):
        margin = 0.0
    return {
        "enabled": bool(rec.get("enabled", True)),
        "stop": bool(rec.get("stop", False)),
        "margin": margin,
    }


def get_collider(owner):
    owner = _norm_owner(owner)
    if owner == "sim":
        return getattr(wp, "sim_collider", None)
    g = _gimbal_of(owner)
    if g is not None:
        return (g.get("gimbal") or {}).get("collider")
    obj = _sv()._find_object(owner)
    return None if obj is None else obj.get("collider")


def _set_record(owner, rec):
    owner = _norm_owner(owner)
    if owner == "sim":
        wp.sim_collider = rec
        return True
    g = _gimbal_of(owner)
    if g is not None:
        gd = g.setdefault("gimbal", {})
        if rec:
            gd["collider"] = _gimbal_mod().clean_collider(rec)
        else:
            gd.pop("collider", None)
        return True
    obj = _sv()._find_object(owner)
    if obj is None:
        return False
    obj["collider"] = rec
    return True


def collider_status(owner):
    """Props-panel payload."""
    owner = _norm_owner(owner)
    rec = get_collider(owner)
    if not rec:
        return {"added": False, "enabled": False}
    gim = _gimbal_of(owner) is not None
    out = clean_sim_collider(rec) if (owner == "sim" or gim) else clean_collider(rec)
    if not (owner == "sim" or gim):
        obj0 = _sv()._find_object(owner)
        out["items"] = [_effective_item(obj0, it) for it in (rec.get("items") or [])]
    out["added"] = True
    # Model-shaped like the robot's: no boxes to edit, a margin.
    out["robot"] = owner == "sim" or gim
    out["gimbal"] = gim
    obj = None if (owner == "sim" or gim) else _sv()._find_object(owner)
    out["has_parent"] = bool(obj is not None and obj.get("parent_id"))
    out["focused"] = _focus_owner == owner
    out["hit"] = owner in _status["hits"]
    return out


def default_item(obj):
    """A collider box that wraps the object as it is now."""
    sv = _sv()
    kind = str((obj or {}).get("kind") or "empty").lower()
    sc = np.abs(_vec((obj or {}).get("scale"), 3, [1, 1, 1]))
    h = (obj or {}).get("handle")
    item = {"shape": "cube", "pos": [0.0, 0.0, 0.0], "wxyz": [1.0, 0.0, 0.0, 0.0], "scale": [0.1, 0.1, 0.1]}
    try:
        verts = (obj or {}).get("_mesh_verts")
        if sv._is_mesh_kind(kind) and verts is not None and len(verts):
            v = np.asarray(verts, dtype=float).reshape(-1, 3) * sc
            lo, hi = v.min(axis=0), v.max(axis=0)
            item["pos"] = [float(x) for x in 0.5 * (lo + hi)]
            item["scale"] = [float(x) for x in (hi - lo)]
        elif h is not None and hasattr(h, "radius") and kind in ("sphere", "empty"):
            d = 2.0 * float(h.radius)
            item["shape"] = "sphere"
            item["scale"] = [d, d, d]
        elif kind in ("sphere", "empty"):
            d = 2.0 * (0.02 if kind == "empty" else 0.05) * max(1e-4, float(np.mean(sc)))
            item["shape"] = "sphere"
            item["scale"] = [d, d, d]
        elif h is not None and hasattr(h, "dimensions"):
            item["scale"] = [float(x) for x in np.asarray(h.dimensions, dtype=float).reshape(3)]
        else:
            item["scale"] = [float(x) for x in 0.1 * sc]
    except Exception as e:
        print("collider default size failed", e)
    item["ref"] = [float(v) for v in sc]
    return clean_item(item)


@_locked
def add_collider_component(owner):
    owner = _norm_owner(owner)
    if get_collider(owner):
        return collider_status(owner)
    if owner == "sim":
        rec = {"enabled": True, "stop": False, "margin": 0.0}
    elif _gimbal_of(owner) is not None:
        wp._push_history()
        rec = {"enabled": True, "stop": False, "margin": 0.0}
    else:
        obj = _sv()._find_object(owner)
        if obj is None:
            return None
        wp._push_history()
        rec = {"enabled": True, "stop": False, "items": [default_item(obj)]}
    if not _set_record(owner, rec):
        return None
    if owner != "sim" and _gimbal_of(owner) is None:
        _sv().note_component(owner, "collider")
    _refresh_focus_viz()
    return collider_status(owner)


def _truthy(v):
    return v is True or str(v).lower() in ("1", "true", "on", "yes")


@_locked
def update_collider(owner, act="update", enabled=None, stop=None, margin=None,
                    index=None, shape=None, pos=None, wxyz=None, scale=None,
                    ignore_parent=None):
    owner = _norm_owner(owner)
    rec = get_collider(owner)
    act = str(act or "update").lower()
    if act == "remove":
        if rec and owner != "sim":
            wp._push_history()
        _set_record(owner, None)
        if _focus_owner == owner:
            end_collider_edit()
        _untint(owner)
        _drop_viz(owner)
        return collider_status(owner)
    if not rec:
        return collider_status(owner)
    if owner != "sim":
        wp._push_history()
    rec = dict(rec)
    if enabled is not None:
        rec["enabled"] = _truthy(enabled)
    if stop is not None:
        rec["stop"] = _truthy(stop)
    if ignore_parent is not None and owner != "sim":
        rec["ignore_parent"] = _truthy(ignore_parent)
    if owner == "sim" or _gimbal_of(owner) is not None:
        # The robot's / Sim gimbal's collider is shaped by its URDF / model;
        # only the margin changes.
        if margin is not None:
            rec["margin"] = margin
        _set_record(owner, clean_sim_collider(rec))
        _refresh_focus_viz()
        return collider_status(owner)
    items = [dict(it) for it in (rec.get("items") or [])]
    if act == "add_item":
        obj = _sv()._find_object(owner)
        items.append(default_item(obj))
    elif act in ("remove_item", "item"):
        try:
            i = int(index)
        except (TypeError, ValueError):
            i = -1
        if 0 <= i < len(items):
            if act == "remove_item":
                items.pop(i)
            else:
                obj = _sv()._find_object(owner)
                # The panel shows (and edits) the box as it is now: re-base it on the
                # object's current scale first.
                it = _effective_item(obj, items[i])
                it["ref"] = [float(v) for v in _obj_scale(obj)]
                if shape is not None:
                    new_shape = str(shape).lower()
                    if new_shape == "sphere" and it.get("shape") != "sphere":
                        d = float(np.max(np.abs(_vec(it.get("scale"), 3, [0.1] * 3))))
                        it["scale"] = [d, d, d]
                    it["shape"] = new_shape
                if pos is not None:
                    it["pos"] = pos
                if wxyz is not None:
                    it["wxyz"] = wxyz
                if scale is not None:
                    it["scale"] = scale
                items[i] = clean_item(it)
    rec["items"] = items
    _set_record(owner, clean_collider(rec))
    _refresh_focus_viz()
    return collider_status(owner)


# ---------------------------------------------------------------------------
# World-space shapes
# ---------------------------------------------------------------------------
def _qmat(q):
    w, x, y, z = _unit_q(q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


def _owner_pose(owner):
    if owner == "sim":
        return None
    obj = _sv()._find_object(owner)
    if obj is None:
        return None
    return _vec(obj.get("pos"), 3, [0, 0, 0]), _unit_q(obj.get("wxyz"))


def _item_world(owner_pos, owner_q, it):
    """World center, rotation matrix and quaternion of one collider box."""
    sv = _sv()
    oq = _unit_q(owner_q)
    c = np.asarray(owner_pos, dtype=float).reshape(3) + sv._qrot(oq, _vec(it.get("pos"), 3, [0, 0, 0]))
    q = _unit_q(sv._qmul(oq, _unit_q(it.get("wxyz"))))
    return c, _qmat(q), q


def _object_shapes(owner, rec):
    pose = _owner_pose(owner)
    if pose is None:
        return []
    out = []
    obj = _sv()._find_object(owner)
    for it in rec.get("items") or []:
        it = _effective_item(obj, it)
        c, Rm, _q = _item_world(pose[0], pose[1], it)
        sc = np.abs(_vec(it.get("scale"), 3, [0.1] * 3))
        if it.get("shape") == "sphere":
            r = 0.5 * float(np.max(sc))
            out.append({"t": "sphere", "c": c, "r": r, "br": r})
        else:
            h = 0.5 * sc
            out.append({"t": "box", "c": c, "R": Rm, "h": h, "br": float(np.linalg.norm(h))})
    return out


def _link_mesh(link):
    import trimesh
    # URDF collision geometry first: the i5 forearm visual mesh carries a stray
    # part metres away that would blow its hull up to fill the scene.
    for attr in ("collision_mesh", "concatenated_visual_mesh", "visual_mesh"):
        m = getattr(link, attr, None)
        if m is None:
            continue
        if isinstance(m, (list, tuple)):
            parts = [g for g in m if hasattr(g, "vertices") and len(g.vertices)]
            if not parts:
                continue
            m = trimesh.util.concatenate(parts)
        if hasattr(m, "vertices") and len(m.vertices) >= 4:
            return m
    return None


def _robot_links():
    """Convex hull per sim-robot link, in link-local coordinates. Rebuilt
    when the robot model changes."""
    rr = _rr()
    model = getattr(rr, "robot_sim", None)
    if model is None:
        return []
    if _robot_geom["model_id"] == id(model):
        return _robot_geom["links"]
    links = []
    try:
        import trimesh
    except Exception as e:
        print("collider: trimesh missing", e)
        return []
    for link in getattr(model, "link_list", []) or []:
        mesh = _link_mesh(link)
        if mesh is None:
            continue
        try:
            hull = trimesh.convex.convex_hull(np.asarray(mesh.vertices, dtype=float))
        except Exception as e:
            print("collider hull failed", getattr(link, "name", "?"), e)
            continue
        V = np.asarray(hull.vertices, dtype=float)
        fn = np.asarray(hull.face_normals, dtype=float)
        N = np.unique(np.round(fn, 4), axis=0)
        N = N / np.maximum(np.linalg.norm(N, axis=1, keepdims=True), 1e-12)
        D = np.max(V @ N.T, axis=0)
        try:
            sharp = np.asarray(hull.face_adjacency_angles) > 0.08
            edges = np.asarray(hull.face_adjacency_edges)[sharp]
        except Exception:
            edges = np.asarray(hull.edges_unique)
        try:
            vn = np.asarray(hull.vertex_normals, dtype=float)
        except Exception:
            vn = V - V.mean(axis=0)
            vn = vn / np.maximum(np.linalg.norm(vn, axis=1, keepdims=True), 1e-12)
        links.append({"link": link, "V": V, "N": N, "D": D, "edges": edges, "vn": vn,
                      "name": getattr(link, "name", "")})
    _robot_geom["model_id"] = id(model)
    _robot_geom["links"] = links
    return links


def _link_pose(link):
    p = np.asarray(link.worldpos(), dtype=float).reshape(3)
    Rm = np.asarray(link.worldrot(), dtype=float).reshape(3, 3)
    return p, Rm


def _robot_shapes(rec):
    m = float(rec.get("margin") or 0.0)
    out = []
    for g in _robot_links():
        try:
            p, Rm = _link_pose(g["link"])
        except Exception:
            continue
        V = g["V"] @ Rm.T + p
        N = g["N"] @ Rm.T
        D = g["D"] + N @ p
        c = V.mean(axis=0)
        br = float(np.max(np.linalg.norm(V - c, axis=1))) + m
        out.append({"t": "hull", "V": V, "N": N, "D": D, "m": m, "c": c, "br": br})
    return out


def _gimbal_shapes(g, rec):
    out = []
    for s in _gimbal_mod().sim_collider_shapes(g, float(rec.get("margin") or 0.0)):
        if s["kind"] == "sphere":
            out.append({"t": "sphere", "c": s["c"], "r": s["r"], "br": s["r"], "q": None})
        else:
            out.append({"t": "box", "c": s["c"], "R": _qmat(s["q"]), "h": s["h"],
                        "br": float(np.linalg.norm(s["h"])), "q": s["q"]})
    return out


def _owner_shapes(owner):
    aid = _arm_of_key(owner)
    if aid is not None:
        A = _arms()
        with A.using(aid):
            rec = getattr(wp, "sim_collider", None)
            if not rec or not rec.get("enabled", True):
                return []
            return _robot_shapes(rec)
    rec = get_collider(owner)
    if not rec or not rec.get("enabled", True):
        return []
    if owner == "sim":
        return _robot_shapes(rec)
    g = _gimbal_of(owner)
    if g is not None:
        return _gimbal_shapes(g, rec)
    return _object_shapes(owner, rec)


# ---------------------------------------------------------------------------
# Overlap tests
# ---------------------------------------------------------------------------
def _sphere_box(s, b):
    d = b["R"].T @ (s["c"] - b["c"])
    q = np.clip(d, -b["h"], b["h"])
    return float(np.linalg.norm(d - q)) <= s["r"]


def _box_box(a, b):
    Ra, Rb = a["R"], b["R"]
    t = b["c"] - a["c"]
    axes = [Ra[:, i] for i in range(3)] + [Rb[:, i] for i in range(3)]
    for i in range(3):
        for j in range(3):
            ax = np.cross(Ra[:, i], Rb[:, j])
            if float(np.linalg.norm(ax)) > 1e-9:
                axes.append(ax)
    for ax in axes:
        ra = float(np.sum(a["h"] * np.abs(Ra.T @ ax)))
        rb = float(np.sum(b["h"] * np.abs(Rb.T @ ax)))
        if abs(float(t @ ax)) > ra + rb:
            return False
    return True


def _hull_sphere(h, s):
    # Distance to the farthest face plane: exact inside the hull, and a little
    # generous past edges and corners, which is fine for a sandbox check.
    return float(np.max(h["N"] @ s["c"] - h["D"])) <= s["r"] + h["m"]


def _hull_box(h, b):
    Rb = b["R"]
    axes = np.vstack([h["N"], Rb.T])
    proj = h["V"] @ axes.T
    lo = proj.min(axis=0) - h["m"]
    hi = proj.max(axis=0) + h["m"]
    bc = axes @ b["c"]
    br = np.abs(axes @ Rb) @ b["h"]
    return not bool(np.any((bc + br < lo) | (bc - br > hi)))


def shapes_touch(a, b):
    ca = a.get("c")
    cb = b.get("c")
    if ca is not None and cb is not None:
        if float(np.linalg.norm(ca - cb)) > a["br"] + b["br"]:
            return False
    rank = {"sphere": 0, "box": 1, "hull": 2}
    if rank[a["t"]] > rank[b["t"]]:
        a, b = b, a
    ta, tb = a["t"], b["t"]
    if ta == "sphere" and tb == "sphere":
        return float(np.linalg.norm(a["c"] - b["c"])) <= a["r"] + b["r"]
    if ta == "sphere" and tb == "box":
        return _sphere_box(a, b)
    if ta == "box" and tb == "box":
        return _box_box(a, b)
    if ta == "sphere" and tb == "hull":
        return _hull_sphere(b, a)
    if ta == "box" and tb == "hull":
        return _hull_box(b, a)
    return False


# Every arm's robot collider in the contact test: "arm:<aid>" (the UI's "sim"
# is only the arm loaded now, and only its robot was tested).
def _arms():
    import arms
    return arms


def _arm_key(aid):
    return "arm:%s" % aid


def _arm_of_key(owner):
    o = str(owner or "")
    return o[4:] if o.startswith("arm:") else None


def _robot_owner_keys():
    out = []
    try:
        A = _arms()
        for aid in A.each():
            with A.using(aid):
                if getattr(wp, "sim_collider", None):
                    out.append(_arm_key(aid))
    except Exception:
        if getattr(wp, "sim_collider", None):
            out.append("sim")
    return out


def _as_arm_key(owner):
    """"sim" / an arm's cursor or base id -> its "arm:<aid>" key (else owner)."""
    o = str(owner or "")
    try:
        A = _arms()
        if o == "sim":
            return _arm_key(A.current())
        base, aid = A.split_id(o)
        if base in ("sim_bot", "sim_cursor") and aid is not None:
            return _arm_key(aid)
    except Exception:
        pass
    return o


def _owners():
    out = list(_robot_owner_keys())
    for obj in getattr(wp, "scene_objects", None) or []:
        if obj.get("collider"):
            out.append(str(obj.get("id")))
        if obj.get("kind") == "gimbal" and (obj.get("gimbal") or {}).get("collider"):
            out.append(str(obj.get("id")) + "#sim")
    return out


def _ignored_parent(owner):
    """With "ignore parent collider" ticked, the nearest owner above this one
    that has a collider (the sim cursor's is the robot); else None."""
    obj = _sv()._find_object(owner) if owner != "sim" else None
    if obj is None or not (obj.get("collider") or {}).get("ignore_parent"):
        return None
    seen = set()
    while obj is not None:
        raw = obj.get("parent_id")
        ak = _as_arm_key(raw)
        if _arm_of_key(ak) is not None:
            # On an arm's cursor (or base): that arm's robot, if it has a collider.
            A = _arms()
            with A.using(_arm_of_key(ak)):
                return ak if getattr(wp, "sim_collider", None) else None
        pid = _norm_owner(raw)
        if not pid or pid in seen:
            return None
        seen.add(pid)
        if get_collider(pid):
            return pid
        if pid == "sim":
            return None
        g = _gimbal_of(pid)
        obj = g if g is not None else _sv()._find_object(pid)
    return None


def find_contacts():
    """Pairs of owners whose colliders overlap. Boxes of the same owner never
    count against each other. A child with "ignore parent collider" ticked
    skips its parent; otherwise parent and child collide like any pair, since
    the arm can hit its own end effector."""
    shapes = {o: _owner_shapes(o) for o in _owners()}
    owners = [o for o in shapes if shapes[o]]
    skip = {o: _ignored_parent(o) for o in owners}
    pairs = set()
    for i, a in enumerate(owners):
        for b in owners[i + 1:]:
            if skip[a] == b or skip[b] == a:
                continue
            if a.partition("#")[0] == b.partition("#")[0]:
                continue  # a gimbal's Sim gimbal against its own handle
            hit = False
            for sa in shapes[a]:
                for sb in shapes[b]:
                    if shapes_touch(sa, sb):
                        hit = True
                        break
                if hit:
                    break
            if hit:
                pairs.add(frozenset((a, b)))
    return pairs


# ---------------------------------------------------------------------------
# Red tint on colliding models
# ---------------------------------------------------------------------------
def _robot_handles():
    rr = _rr()
    viewer = getattr(rr, "viewer", None)
    model = getattr(rr, "robot_sim", None)
    handles = getattr(viewer, "_linkid_to_handle", None) or {}
    if model is None:
        return []
    out = []
    for link in getattr(model, "link_list", []) or []:
        h = handles.get(str(id(link)))
        if h is not None:
            out.append(h)
    return out


def _tint(owner):
    if owner in _tinted:
        return
    aid = _arm_of_key(owner)
    if aid is not None:
        A = _arms()
        with A.using(aid):
            for h in _robot_handles():
                try:
                    h.color = HIT_RGB
                except Exception:
                    pass
        _tinted[owner] = True
        return
    if owner == "sim":
        for h in _robot_handles():
            try:
                h.color = HIT_RGB
            except Exception:
                pass
        _tinted[owner] = True
        return
    g = _gimbal_of(owner)
    if g is not None:
        _gimbal_mod().set_twin_colour(g, "sim", HIT_RGB)
        _tinted[owner] = True
        return
    obj = _sv()._find_object(owner)
    h = None if obj is None else obj.get("handle")
    if h is None:
        return
    try:
        base = tuple(int(v) for v in np.asarray(h.color).reshape(-1)[:3])
    except Exception:
        base = (220, 220, 220)
    try:
        h.color = HIT_RGB
    except Exception:
        return
    _tinted[owner] = base


def _untint(owner):
    base = _tinted.pop(owner, None)
    if base is None:
        return
    aid = _arm_of_key(owner)
    if aid is not None:
        A = _arms()
        with A.using(aid):
            rgb = tuple(getattr(_rr(), "SIM_RGB", (90, 150, 230)))
            for h in _robot_handles():
                try:
                    h.color = rgb
                except Exception:
                    pass
        return
    if owner == "sim":
        rgb = tuple(getattr(_rr(), "SIM_RGB", (90, 150, 230)))
        for h in _robot_handles():
            try:
                h.color = rgb
            except Exception:
                pass
        return
    g = _gimbal_of(owner)
    if g is not None:
        _gimbal_mod().set_twin_colour(g, "sim")
        return
    obj = _sv()._find_object(owner)
    h = None if obj is None else obj.get("handle")
    if h is None:
        return
    try:
        h.color = base
    except Exception:
        pass


def _clear_hits():
    for owner in list(_tinted.keys()):
        _untint(owner)
    _contacts.clear()
    _status["hits"] = []
    _status["pairs"] = []


def _owner_name(owner):
    aid = _arm_of_key(owner)
    if aid is not None:
        try:
            return _arms().name_of(aid) or "Aubo Arm"
        except Exception:
            return "Aubo Arm"
    if owner == "sim":
        try:
            import arms
            return arms.name_of()
        except Exception:
            return getattr(_sv(), "SIM_BOT_NAME", "Aubo Arm")
    g = _gimbal_of(owner)
    if g is not None:
        return "%s (Sim gimbal)" % (g.get("name") or "Gimbal")
    obj = _sv()._find_object(owner)
    return str((obj or {}).get("name") or owner)


def _sim_state():
    """(playing, paused) of the whole Simulate: any arm's playback, or a
    gimbal / animation-only timeline on its own clock (which used to be
    left out: the check ran only for the arm loaded now)."""
    rr = _rr()
    active = paused = False
    try:
        A = _arms()
        for aid in A.each():
            with A.using(aid):
                pb = getattr(rr, "_pb", {}) or {}
                if pb.get("active"):
                    active = True
                    paused = paused or bool(pb.get("paused"))
    except Exception:
        pb = getattr(rr, "_pb", {}) or {}
        active, paused = bool(pb.get("active")), bool(pb.get("paused"))
    if not active:
        try:
            so = _gimbal_mod().solo_status("sim") or {}
            if so.get("active"):
                active, paused = True, bool(so.get("paused"))
        except Exception:
            pass
    return active, paused


def _pause_sim():
    """Pause the whole Simulate (every playing arm, or the solo clock)."""
    rr = _rr()
    done = False
    try:
        A = _arms()
        for aid in A.each():
            with A.using(aid):
                pb = getattr(rr, "_pb", {}) or {}
                if pb.get("active") and not pb.get("paused"):
                    rr.toggle_sim_pause()
                    done = True
    except Exception:
        pass
    if not done:
        try:
            g = _gimbal_mod()
            so = g.solo_status("sim") or {}
            if so.get("active") and not so.get("paused"):
                g.solo_pause()
        except Exception:
            pass


def _stops(owner):
    aid = _arm_of_key(owner)
    if aid is not None:
        A = _arms()
        with A.using(aid):
            return bool((getattr(wp, "sim_collider", None) or {}).get("stop"))
    return bool((get_collider(owner) or {}).get("stop"))


@_locked
def tick_collisions():
    """Viewer-loop tick: test colliders while a simulation runs or is paused."""
    active, paused = _sim_state()
    if not active:
        if _tinted or _contacts:
            _clear_hits()
        _status["paused_by"] = None
        return
    try:
        pairs = find_contacts()
    except Exception as e:
        print("collision check failed", e)
        return
    hits = set()
    for p in pairs:
        hits |= set(p)
    for owner in list(_tinted.keys()):
        if owner not in hits:
            _untint(owner)
    for owner in hits:
        _tint(owner)
    new = pairs - _contacts
    _contacts.clear()
    _contacts.update(pairs)
    shown = set(hits)
    try:
        if _arm_key(_arms().current()) in hits:
            shown.add("sim")  # the Collider panel of the arm loaded now
    except Exception:
        pass
    _status["hits"] = sorted(shown)
    _status["pairs"] = [sorted(_owner_name(o) for o in p) for p in pairs]
    # Pause on a new contact only, so Resume plays on while the same two
    # stay touching instead of pausing again straight away.
    if new and not paused:
        for p in new:
            if any(_stops(o) for o in p):
                _pause_sim()
                _status["paused_by"] = sorted(_owner_name(o) for o in p)
                _status["pause_seq"] += 1
                print("collision: paused on", _status["paused_by"])
                break


def collision_status():
    return {
        "hits": list(_status["hits"]),
        "pairs": [list(p) for p in _status["pairs"]],
        "paused_by": _status["paused_by"],
        "pause_seq": int(_status["pause_seq"]),
    }


# ---------------------------------------------------------------------------
# Green outlines (only while the Collider panel is focused)
# ---------------------------------------------------------------------------
def _box_edges(h):
    hx, hy, hz = [float(v) for v in h]
    c = np.array([[sx * hx, sy * hy, sz * hz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)])
    segs = []
    for i in range(8):
        for j in range(i + 1, 8):
            if int(np.sum(np.abs(c[i] - c[j]) > 1e-12)) == 1:
                segs.append([c[i], c[j]])
    return np.asarray(segs, dtype=np.float32)


def _sphere_edges(r, n=40):
    a = np.linspace(0, 2 * np.pi, n + 1)
    ca, sa = np.cos(a) * r, np.sin(a) * r
    z = np.zeros_like(a)
    rings = [np.stack([ca, sa, z], 1), np.stack([ca, z, sa], 1), np.stack([z, ca, sa], 1)]
    segs = []
    for ring in rings:
        segs.extend([[ring[k], ring[k + 1]] for k in range(n)])
    return np.asarray(segs, dtype=np.float32)


def _drop_viz(owner):
    v = _viz.pop(owner, None)
    if not v:
        return
    for h, _kind, _ref in v.get("handles") or []:
        try:
            h.remove()
        except Exception:
            pass


def _viz_sig(owner):
    rec = get_collider(owner)
    if not rec or not rec.get("enabled", True):
        return None
    if owner == "sim":
        return ("sim", round(float(rec.get("margin") or 0.0), 6), _robot_geom.get("model_id"))
    g = _gimbal_of(owner)
    if g is not None:
        return ("gimbal", round(float(rec.get("margin") or 0.0), 6), id(g.get("_model_used")))
    obj = _sv()._find_object(owner)
    return tuple((it.get("shape"), tuple(np.round(_effective(obj, it)[1], 6))) for it in rec.get("items") or [])


def _add_lines(name, segs):
    return wp.server.scene.add_line_segments(
        name=name, points=segs, colors=OUTLINE_RGB, line_width=2.0)


def _make_viz(owner):
    global _viz_seq
    rec = get_collider(owner)
    if wp.server is None or not rec or not rec.get("enabled", True):
        return None
    _viz_seq += 1
    base = "/collider_%s_%d" % (owner, _viz_seq)
    handles = []
    try:
        if owner == "sim":
            m = float(rec.get("margin") or 0.0)
            for k, g in enumerate(_robot_links()):
                V = g["V"] + g["vn"] * m
                e = np.asarray(g["edges"], dtype=int)
                if not len(e):
                    continue
                segs = np.stack([V[e[:, 0]], V[e[:, 1]]], axis=1).astype(np.float32)
                handles.append((_add_lines("%s/l%d" % (base, k), segs), "link", g["link"]))
        elif _gimbal_of(owner) is not None:
            for k, s in enumerate(_owner_shapes(owner)):
                segs = _sphere_edges(s["r"]) if s["t"] == "sphere" else _box_edges(s["h"])
                handles.append((_add_lines("%s/g%d" % (base, k), segs), "shape", k))
        else:
            obj = _sv()._find_object(owner)
            for k, it in enumerate(rec.get("items") or []):
                sc = _effective(obj, it)[1]
                segs = _sphere_edges(0.5 * float(np.max(sc))) if it.get("shape") == "sphere" else _box_edges(0.5 * sc)
                handles.append((_add_lines("%s/c%d" % (base, k), segs), "item", k))
    except Exception as e:
        print("collider outline failed", e)
    v = {"sig": _viz_sig(owner), "handles": handles}
    _viz[owner] = v
    return v


def _pose_key(owner):
    try:
        if owner == "sim":
            return tuple(np.round(np.asarray(_rr().robot_sim.angle_vector(), dtype=float).reshape(-1), 6))
        g = _gimbal_of(owner)
        if g is not None:
            return (tuple(np.round(_vec(g.get("pos"), 3, [0, 0, 0]), 6)), tuple(np.round(_vec(g.get("wxyz"), 4, [1, 0, 0, 0]), 6)),
                    tuple(np.round((g.get("gimbal") or {}).get("target") or [0, 0, 0], 3)))
        pose = _owner_pose(owner)
        if pose is None:
            return None
        # Item edits move outlines too, not just the owner.
        obj = _sv()._find_object(owner)
        items = tuple((tuple(np.round(_effective(obj, it)[0], 6)), tuple(it.get("wxyz") or ()))
                      for it in (get_collider(owner) or {}).get("items") or [])
        return tuple(np.round(np.concatenate(pose), 6)), items
    except Exception:
        return None


def _place_viz(owner, v):
    # Viser sends every assignment, so only move outlines when the owner moved.
    key = _pose_key(owner)
    if key is not None and key == v.get("last"):
        return
    v["last"] = key
    rec = get_collider(owner) or {}
    if owner == "sim":
        from scipy.spatial.transform import Rotation as R
        for h, _kind, link in v["handles"]:
            try:
                p, Rm = _link_pose(link)
                xyzw = R.from_matrix(Rm).as_quat()
                h.position = tuple(float(x) for x in p)
                h.wxyz = (float(xyzw[3]), float(xyzw[0]), float(xyzw[1]), float(xyzw[2]))
            except Exception:
                pass
        return
    if _gimbal_of(owner) is not None:
        shapes = _owner_shapes(owner)
        for h, _kind, k in v["handles"]:
            if k >= len(shapes):
                continue
            s = shapes[k]
            try:
                h.position = tuple(float(x) for x in s["c"])
                if s.get("q") is not None:
                    h.wxyz = tuple(float(x) for x in s["q"])
            except Exception:
                pass
        return
    pose = _owner_pose(owner)
    if pose is None:
        return
    items = rec.get("items") or []
    obj = _sv()._find_object(owner)
    for h, _kind, k in v["handles"]:
        if k >= len(items):
            continue
        c, _Rm, q = _item_world(pose[0], pose[1], _effective_item(obj, items[k]))
        try:
            h.position = tuple(float(x) for x in c)
            h.wxyz = tuple(float(x) for x in q)
        except Exception:
            pass


def _refresh_focus_viz():
    owner = _focus_owner
    for o in list(_viz.keys()):
        if o != owner:
            _drop_viz(o)
    if owner is None or wp.server is None:
        return
    if owner == "sim":
        _robot_links()
    sig = _viz_sig(owner)
    v = _viz.get(owner)
    if sig is None:
        _drop_viz(owner)
        return
    if v is None or v.get("sig") != sig:
        _drop_viz(owner)
        v = _make_viz(owner)
    if v is not None:
        _place_viz(owner, v)


def _bot_selected():
    try:
        import arms
        bot = arms.cid("sim_bot")
    except Exception:
        bot = "sim_bot"
    return any(kind == "obj" and str(key) == bot
               for kind, key in list(getattr(wp, "_selection", []) or []))


def _show_owner_gizmo(owner, on):
    if _gimbal_of(owner) is not None:
        return  # a Sim gimbal has no gizmo
    if owner == "sim":
        # The robot collider belongs to the Aubo Arm: park / bring back its gizmo.
        try:
            if not on:
                _sv().hide_sim_bot_gizmo()
            elif _bot_selected():
                _sv().show_sim_bot_gizmo()
        except Exception:
            pass
        return
    try:
        import offsets
        offsets._show_owner_gizmo(owner, on)
    except Exception:
        pass


@_locked
def begin_collider_edit(owner):
    """Collider panel clicked: draw this owner's outlines, park its gizmo."""
    global _focus_owner
    owner = _norm_owner(owner)
    if not get_collider(owner):
        return False
    try:
        import offsets
        offsets.end_offset_edit()
    except Exception:
        pass
    if _focus_owner and _focus_owner != owner:
        end_collider_edit()
    _focus_owner = owner
    _show_owner_gizmo(owner, False)
    _refresh_focus_viz()
    return True


@_locked
def end_collider_edit():
    global _focus_owner
    owner = _focus_owner
    _focus_owner = None
    for o in list(_viz.keys()):
        _drop_viz(o)
    if owner is None:
        return
    if owner == "sim":
        _show_owner_gizmo(owner, True)
        return
    try:
        import offsets
        if owner in offsets._selected_owners():
            _show_owner_gizmo(owner, True)
    except Exception:
        pass


@_locked
def on_selection_changed():
    """Selecting the object (or anything else) hides its collider outlines."""
    end_collider_edit()


@_locked
def forget_owner(owner):
    """Object being deleted: drop its outlines, tint and contacts only."""
    global _focus_owner
    owner = _norm_owner(owner)
    if _focus_owner == owner:
        _focus_owner = None
    _drop_viz(owner)
    _tinted.pop(owner, None)
    for p in [p for p in _contacts if owner in p]:
        _contacts.discard(p)


@_locked
def clear_collider_viz():
    global _focus_owner
    _focus_owner = None
    for o in list(_viz.keys()):
        _drop_viz(o)
    _clear_hits()


@_locked
def tick_colliders():
    """Viewer-loop tick: keep outlines on their owner, then test contacts."""
    if _focus_owner is not None:
        if not get_collider(_focus_owner):
            end_collider_edit()
        else:
            _refresh_focus_viz()
    tick_collisions()
