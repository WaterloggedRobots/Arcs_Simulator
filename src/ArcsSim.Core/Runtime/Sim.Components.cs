using System.Text.Json.Nodes;
using ArcsSim.MathUtil;

namespace ArcsSim.Runtime;

/// <summary>Components beyond Camera: Look At (sim cursor and waypoints), Collider (scene objects, the
/// Aubo Arm, the Sim gimbal) and Animate (scene objects). Which object takes which follows the page's
/// "+" menu (index.html compMenu).</summary>
public sealed partial class Sim
{
    public static readonly string[] AnimKinds = { "empty", "sphere", "cube", "camera", "mesh", "import", "gimbal" };

    /// <summary>The component types the "+" menu offers for the selected thing, in menu order.</summary>
    public static List<string> ComponentsFor(string kind, string gimbalPart)
    {
        if (kind == "gimbal" && gimbalPart == "sim") return new() { "track", "collider" };
        var o = new List<string>();
        if (kind is "sim" or "waypoint") o.Add("track");
        if (kind != "bot") o.Add("camera");
        if (kind is not ("waypoint" or "sim")) o.Add("collider");
        if (AnimKinds.Contains(kind) && gimbalPart == null) o.Add("anim");
        if (kind == "bot") return new() { "collider" };
        return o;
    }

    // ------------------------------------------------------------ Look At
    public JsonObject SimTrack = NewTrack();
    static JsonObject NewTrack() => new() { ["added"] = false, ["on"] = false, ["name"] = "", ["offset"] = new JsonArray(0.0, 0.0, 0.0), ["pos_offset"] = new JsonArray(0.0, 0.0, 0.0), ["tool"] = "" };

    /// <summary>Objects parented straight to the Sim Arm Cursor: the swappable tools Look At can aim from.</summary>
    public List<JsonObject> CursorChildren() => Objects.Where(o => o["parent_id"]?.ToString() is string p && (p == "sim" || p == CId("sim") || p.StartsWith("sim_cursor"))).ToList();

    JsonObject ToolByName(string key) => string.IsNullOrWhiteSpace(key) ? null
        : CursorChildren().FirstOrDefault(o => o["id"]?.ToString() == key.Trim() || o["name"]?.ToString() == key.Trim());

    /// <summary>Look At (pos offset, rx/ry/rz) from a cursor child's local transform (robot_runtime._tool_offsets):
    /// the tool's +z at the target, or for a Camera object (it views along -z, y up) its -z.</summary>
    (double[] pos, double[] rpy) ToolOffsets(JsonObject obj)
    {
        var lp = V(obj["local_pos"]); var lq = Q(obj["local_wxyz"]);
        var r = lq.Inverse();
        if (obj["camera"] is JsonObject) r = Quat.AxisAngle(Vec3.UnitY, Math.PI) * r;
        var e = r.ToRpy();
        return (new[] { lp.X, lp.Y, lp.Z }, new[] { e.X, e.Y, e.Z });
    }

    static JsonArray J3(double[] v) => new(v[0], v[1], v[2]);

    /// <summary>Look At records with a tool follow its current local transform (robot_runtime.refresh_tool_offsets).</summary>
    bool RefreshToolOffsets()
    {
        bool changed = false;
        foreach (var rec in new[] { SimTrack }.Concat(Waypoints.Select(w => w.TrackObject)))
        {
            if (rec == null || string.IsNullOrEmpty(rec["tool"]?.ToString()) || ToolByName(rec["tool"]?.ToString()) is not JsonObject obj) continue;
            var (lp, eu) = ToolOffsets(obj);
            var op = Arr(rec["pos_offset"]) ?? new double[3]; var or = Arr(rec["offset"]) ?? new double[3];
            if (Enumerable.Range(0, 3).All(i => Math.Abs(op.ElementAtOrDefault(i) - lp[i]) < 1e-6 && Math.Abs(or.ElementAtOrDefault(i) - eu[i]) < 1e-6)) continue;
            rec["pos_offset"] = J3(lp); rec["offset"] = J3(eu); changed = true;
        }
        return changed;
    }

    /// <summary>Look At target by object id (or name, as Python files store it): its world position.</summary>
    public Vec3? TrackTargetPos(string name)
    {
        if (string.IsNullOrEmpty(name)) return null;
        if (IsPrimary(name)) return PrimaryTargetPos();
        var o = FindObject(name) ?? Objects.FirstOrDefault(x => x["name"]?.ToString() == name);
        return o == null ? null : V(o["pos"]);
    }

    /// <summary>Cursor heading that looks at tgt from pos (robot_runtime._aim_wxyz): +z at the target, turned by the rx/ry/rz offset.</summary>
    public Quat AimWxyz(Vec3 pos, Vec3 tgt, double[] off, double[] posOff)
    {
        var rOff = Quat.FromRpy(off?.ElementAtOrDefault(0) ?? 0, off?.ElementAtOrDefault(1) ?? 0, off?.ElementAtOrDefault(2) ?? 0);
        var lp = new Vec3(posOff?.ElementAtOrDefault(0) ?? 0, posOff?.ElementAtOrDefault(1) ?? 0, posOff?.ElementAtOrDefault(2) ?? 0);
        var eye = pos; Quat r = SimCursorWxyz;
        for (int i = 0; i < (lp.Length > 1e-9 ? 6 : 1); i++)
        {
            if ((tgt - eye).Length < 1e-8) return r;
            r = (Quat.LookAt(eye, tgt, Vec3.UnitZ) * rOff).Normalized();
            eye = pos + r.Rotate(lp);
        }
        return r;
    }

    public JsonObject TrackStatus(JsonObject rec)
    {
        var o = (rec ?? NewTrack()).DeepClone() as JsonObject;
        foreach (var kv in NewTrack()) if (o[kv.Key] == null) o[kv.Key] = kv.Value?.DeepClone();
        var tgt = TrackTargetPos(o["name"]?.ToString());
        o["valid"] = tgt != null;
        o["pos"] = tgt?.ToJson();
        o["error"] = Truthy(o["on"]) && !string.IsNullOrEmpty(o["name"]?.ToString()) && tgt == null && !IsPrimary(o["name"]?.ToString());
        o["live"] = LiveEnabled;
        o["tool"] = o["tool"]?.ToString() ?? "";
        o["tools"] = new JsonArray(CursorChildren().Select(c => (JsonNode)new JsonObject { ["id"] = c["id"]?.ToString(), ["name"] = c["name"]?.ToString() ?? c["id"]?.ToString() }).ToArray());
        return o;
    }

    public static bool Truthy(JsonNode n) => n is JsonValue v && (v.TryGetValue<bool>(out var b) ? b : v.TryGetValue<string>(out var s) ? s.ToLowerInvariant() is "1" or "true" or "on" or "yes" : (Num(v) ?? 0) != 0);

    /// <summary>/api/track_object: Look At on the sim cursor, or on waypoint `index`.</summary>
    public JsonObject SetTrack(JsonObject b)
    {
        int? idx = b["index"] is JsonNode ix && Num(ix) is double d ? (int)d : null;
        JsonObject rec;
        if (idx is int i)
        {
            if (i < 0 || i >= Waypoints.Count) return new JsonObject { ["ok"] = false, ["error"] = "no such waypoint" };
            PushHistory();
            rec = Waypoints[i].TrackObject ??= NewTrack();
        }
        else rec = SimTrack;
        // hand edits that differ from the chosen tool's values drop the tool label
        if (b["tool"] == null && !string.IsNullOrEmpty(rec["tool"]?.ToString()))
            foreach (var key in new[] { "pos_offset", "offset" })
                if (Arr(b[key]) is double[] nv && Arr(rec[key]) is double[] ov && Enumerable.Range(0, 3).Any(i => Math.Abs(nv.ElementAtOrDefault(i) - ov.ElementAtOrDefault(i)) > 1e-5)) rec["tool"] = "";
        foreach (var key in new[] { "added", "on", "name", "offset", "pos_offset" })
            if (b[key] != null) rec[key] = b[key].DeepClone();
        if (b["tool"] != null)
        {
            var tk = b["tool"].ToString();
            if (string.IsNullOrWhiteSpace(tk)) rec["tool"] = "";
            else if (ToolByName(tk) is JsonObject tobj)
            {
                var (lp, eu) = ToolOffsets(tobj);
                rec["pos_offset"] = J3(lp); rec["offset"] = J3(eu); rec["tool"] = tobj["name"]?.ToString() ?? tobj["id"]?.ToString();
            }
        }
        if (b["live"] != null) SimTrack["live"] = Truthy(b["live"]);   // Live is one switch for the whole path (robot_runtime _track["live"])
        if (b["remove"] is JsonNode rm && Truthy(rm)) { foreach (var kv in NewTrack()) rec[kv.Key] = kv.Value?.DeepClone(); }
        if (idx is int wi) AimWaypoint(wi);
        else TickTrack();
        Version++;
        return new JsonObject { ["ok"] = true, ["track"] = TrackStatus(rec) };
    }

    /// <summary>Waypoint i with Look At on: turn it to face its target (the bake reads the waypoint pose).</summary>
    bool AimWaypoint(int i)
    {
        var w = Waypoints[i]; var rec = w.TrackObject;
        if (rec == null || !Truthy(rec["on"])) return false;
        // an animated target: where it is at the waypoint's time (animate.pos_at_name)
        var tgt0 = w.T is double wt ? AnimPosAtName(rec["name"]?.ToString(), wt) : null;
        if ((tgt0 ?? TrackTargetPos(rec["name"]?.ToString())) is not Vec3 tgt) return false;
        var q = AimWxyz(w.Pos, tgt, Arr(rec["offset"]), Arr(rec["pos_offset"]));
        if (q.AngleTo(w.Wxyz) < 1e-5) return false;
        MoveWaypoint(i, w.Pos, q);
        return true;
    }

    /// <summary>Re-aim every Look At waypoint (targets may have moved); before a bake.</summary>
    public void AimWaypoints()
    {
        if (EditsLocked) return;
        RefreshToolOffsets();
        for (int i = 0; i < Waypoints.Count; i++) AimWaypoint(i);
    }

    /// <summary>Viewer tick: the sim cursor keeps facing its Look At target.</summary>
    void TickTrack()
    {
        if (SimBusy || Rp.Active) return;
        if (RefreshToolOffsets()) Version++;
        if (!Truthy(SimTrack["added"]) || !Truthy(SimTrack["on"])) return;
        if (SmoothTarget("cursor", TrackTargetPos(SimTrack["name"]?.ToString())) is not Vec3 tgt) return;   // held in the deadband, low-passed (Real Time Motion)
        var q = AimWxyz(SimCursorPos, tgt, Arr(SimTrack["offset"]), Arr(SimTrack["pos_offset"]));
        if (q.AngleTo(SimCursorWxyz) > 1e-4) SetSimCursor(SimCursorPos, q);
    }

    /// <summary>The Look At record a waypoint added from the sim cursor keeps (robot_runtime.waypoint_track_record).</summary>
    JsonObject WaypointTrackRecord() => Truthy(SimTrack["added"]) && Truthy(SimTrack["on"]) && !string.IsNullOrEmpty(SimTrack["name"]?.ToString())
        ? (JsonObject)SimTrack.DeepClone() : null;

    // ------------------------------------------------------------ Collider
    public JsonObject BotCollider;     // the Aubo Arm's robot-shaped collider {enabled, stop, margin}
    public readonly HashSet<string> CollisionHits = new();

    static double[] ObjScale(JsonObject o) => (Arr(o?["scale"]) ?? new[] { 1.0, 1.0, 1.0 }).Select(v => Math.Max(Math.Abs(v), 1e-9)).ToArray();

    /// <summary>A collider box that wraps the object as it is now (colliders.default_item): an imported mesh gets its bounding
    /// box, spheres / empties a sphere, cubes their size.</summary>
    JsonObject DefaultColliderItem(JsonObject o)
    {
        var sc = ObjScale(o);
        string kind = o?["kind"]?.ToString() ?? "empty";
        var it = new JsonObject { ["shape"] = "cube", ["pos"] = new JsonArray(0.0, 0.0, 0.0), ["wxyz"] = new JsonArray(1.0, 0.0, 0.0, 0.0) };
        double[] size;
        if (kind is "mesh" or "import" && MeshBounds(o["mesh_path"]?.ToString()) is var (lo, hi))
        {
            it["pos"] = J3(new[] { 0.5 * (lo.X + hi.X) * sc[0], 0.5 * (lo.Y + hi.Y) * sc[1], 0.5 * (lo.Z + hi.Z) * sc[2] });
            size = new[] { (hi.X - lo.X) * sc[0], (hi.Y - lo.Y) * sc[1], (hi.Z - lo.Z) * sc[2] };
        }
        else if (kind is "sphere" or "empty")
        {
            double d = 2.0 * (kind == "empty" ? 0.02 : 0.05) * Math.Max(1e-4, sc.Average());
            it["shape"] = "sphere"; size = new[] { d, d, d };
        }
        else size = sc.Select(v => 0.1 * v).ToArray();
        it["scale"] = J3(size.Select(v => Math.Max(v, 1e-3)).ToArray());
        it["ref"] = J3(sc);
        return it;
    }

    /// <summary>Local bounding box of an imported mesh as the window shows it (centred, CAD over 2 m across brought to 0.25 m).</summary>
    static (Vec3 lo, Vec3 hi)? MeshBounds(string path)
    {
        try
        {
            var pts = MeshPoints(path);
            if (pts == null || pts.Count == 0) return null;
            var lo = new Vec3(pts.Min(p => p.X), pts.Min(p => p.Y), pts.Min(p => p.Z));
            var hi = new Vec3(pts.Max(p => p.X), pts.Max(p => p.Y), pts.Max(p => p.Z));
            var c = (lo + hi) * 0.5; var ext = hi - lo;
            double span = Math.Max(ext.X, Math.Max(ext.Y, ext.Z)), k = span > 2 ? 0.25 / span : 1;
            return ((lo - c) * k, (hi - c) * k);
        }
        catch (Exception e) { Log.Error("mesh bounds " + path, e); return null; }
    }

    /// <summary>Vertices of an imported mesh file (found in user_files/meshes when the saved path moved).</summary>
    static List<Vec3> MeshPoints(string path)
    {
        if (string.IsNullOrEmpty(path)) return null;
        if (!File.Exists(path)) { var alt = System.IO.Path.Combine(AppPaths.MeshesDir, System.IO.Path.GetFileName(path)); if (!File.Exists(alt)) return null; path = alt; }
        return path.EndsWith(".stl", StringComparison.OrdinalIgnoreCase) ? Stl.Load(path) : MeshFile.Points(path);
    }

    /// <summary>The box as it is now: size and offset stretched by the object's scale since the box was made or last edited
    /// ("ref"), so a scaled-up obstacle keeps a collider that wraps it (colliders._effective).</summary>
    static JsonObject EffectiveItem(JsonObject obj, JsonObject it)
    {
        var s = ObjScale(obj);
        var r = Arr(it["ref"]);
        if (r == null) { it["ref"] = J3(s); r = s; }
        var ratio = new double[3];
        for (int i = 0; i < 3; i++) ratio[i] = s[i] / Math.Max(Math.Abs(r[i]), 1e-9);
        var sc = (Arr(it["scale"]) ?? new[] { 0.1, 0.1, 0.1 }).Select((v, i) => Math.Abs(v) * ratio[i]).ToArray();
        if (it["shape"]?.ToString() == "sphere") { var m = sc.Max(); sc = new[] { m, m, m }; }
        var p = Arr(it["pos"]) ?? new double[3];
        var e = (JsonObject)it.DeepClone();
        e["pos"] = J3(new[] { p[0] * ratio[0], p[1] * ratio[1], p[2] * ratio[2] });
        e["scale"] = J3(sc);
        return e;
    }

    static JsonObject CleanItem(JsonObject it)
    {
        string shape = it["shape"]?.ToString() == "sphere" ? "sphere" : "cube";
        var sc = (Arr(it["scale"]) ?? new[] { 0.1, 0.1, 0.1 }).Select(v => Math.Max(Math.Abs(v), 1e-3)).ToArray();
        if (shape == "sphere") { var m = sc.Max(); sc = new[] { m, m, m }; }
        var q = Arr(it["wxyz"]) is { Length: 4 } qa ? qa : new[] { 1.0, 0, 0, 0 };
        double n = Math.Sqrt(q.Sum(v => v * v)); if (n < 1e-12) { q = new[] { 1.0, 0, 0, 0 }; n = 1; }
        var o = new JsonObject { ["shape"] = shape, ["pos"] = J3(Arr(it["pos"]) is { Length: >= 3 } p ? p : new double[3]),
            ["wxyz"] = new JsonArray(q[0] / n, q[1] / n, q[2] / n, q[3] / n), ["scale"] = J3(sc) };
        if (Arr(it["ref"]) is { Length: 3 } r && r.All(v => Math.Abs(v) > 1e-9)) o["ref"] = J3(r.Select(Math.Abs).ToArray());
        return o;
    }

    /// <summary>The Collider record as the panel shows it: object boxes at their current (scaled) size, and whether the
    /// object has a parent ("ignore parent collider" is offered then).</summary>
    public JsonNode ColliderView(JsonObject obj)
    {
        if (obj?["collider"] is not JsonObject rec) return null;
        var v = (JsonObject)rec.DeepClone();
        if (rec["items"] is JsonArray items)
            v["items"] = new JsonArray(items.OfType<JsonObject>().Select(i => (JsonNode)EffectiveItem(obj, i)).ToArray());
        v["has_parent"] = obj["parent_id"] != null && obj["parent_id"].ToString() != "";
        return v;
    }

    JsonObject ColliderRec(string owner) => owner == "sim_bot" ? BotCollider : FindObject(owner)?["collider"] as JsonObject;

    /// <summary>/api/collider: add / update / remove (colliders.py).</summary>
    public JsonObject ColliderAct(string owner, JsonObject b)
    {
        if (owner == "sim") return new JsonObject { ["ok"] = false, ["error"] = "the Collider component is on the Aubo Arm, not the sim cursor" };
        owner = owner?.Split('#')[0];
        var o = owner == "sim_bot" ? null : FindObject(owner);
        if (owner != "sim_bot" && o == null) return new JsonObject { ["ok"] = false, ["error"] = "no owner" };
        var act = (b["act"]?.ToString() ?? "update").ToLowerInvariant();
        var rec = ColliderRec(owner);
        if (act == "edit")
        {
            ColliderFocus = rec != null ? owner : null; Version++;
            return new JsonObject { ["ok"] = rec != null, ["collider"] = rec?.DeepClone() ?? new JsonObject() };
        }
        PushHistory();
        if (act == "add")
        {
            if (rec == null)
            {
                bool shaped = owner == "sim_bot" || o?["kind"]?.ToString() == "gimbal";
                rec = shaped ? new JsonObject { ["added"] = true, ["enabled"] = true, ["stop"] = false, ["margin"] = 0.0 }
                    : new JsonObject { ["added"] = true, ["enabled"] = true, ["stop"] = false, ["items"] = new JsonArray(DefaultColliderItem(o)) };
                if (owner == "sim_bot") BotCollider = rec; else o["collider"] = rec;
            }
            ColliderFocus = owner;
        }
        else if (rec == null) return new JsonObject { ["ok"] = false, ["error"] = "no collider" };
        else if (act == "remove") { if (owner == "sim_bot") BotCollider = null; else o["collider"] = null; rec = null; CollisionHits.Remove(owner); if (ColliderFocus == owner) ColliderFocus = null; }
        else
        {
            if (b["enabled"] != null) rec["enabled"] = Truthy(b["enabled"]);
            if (b["stop"] != null) rec["stop"] = Truthy(b["stop"]);
            if (Num(b["margin"]) is double m) rec["margin"] = Math.Max(0, m);
            if (b["ignore_parent"] != null && o != null) rec["ignore_parent"] = Truthy(b["ignore_parent"]);
            if (rec["items"] is JsonArray items && o != null)
            {
                int k = Num(b["index"]) is double di ? (int)di : (act == "update" && b["shape"] != null ? 0 : -1);
                if (act == "add_item") { items.Add(DefaultColliderItem(o)); ColliderFocus = owner; }
                else if (k >= 0 && k < items.Count && items[k] is JsonObject it0)
                {
                    if (act == "remove_item") items.RemoveAt(k);
                    else
                    {
                        // the panel shows (and edits) the box as it is now: re-base it on the object's current scale first
                        var it = EffectiveItem(o, it0);
                        it["ref"] = J3(ObjScale(o));
                        if (b["shape"]?.ToString() is "cube" or "sphere" && b["shape"].ToString() != it["shape"]?.ToString())
                        {
                            if (b["shape"].ToString() == "sphere") { var d = (Arr(it["scale"]) ?? new[] { 0.1 }).Max(Math.Abs); it["scale"] = new JsonArray(d, d, d); }
                            it["shape"] = b["shape"].ToString();
                        }
                        foreach (var key in new[] { "pos", "wxyz", "scale" }) if (b[key] is JsonArray a) it[key] = a.DeepClone();
                        items[k] = CleanItem(it);
                    }
                }
            }
        }
        Version++;
        return new JsonObject { ["ok"] = true, ["collider"] = (o != null ? ColliderView(o) : rec?.DeepClone()) ?? new JsonObject() };
    }

    // ---- shapes (colliders.py): object items are cubes / spheres, the Aubo Arm one convex hull per link
    public sealed class CShape
    {
        public string T;            // cube | sphere | hull
        public Vec3 C; public Quat Q = Quat.Identity; public Vec3 Half;   // cube / sphere (sphere radius = Half.X)
        public Vec3[] V; public Vec3[] N; public double[] D;               // hull (world)
        public double Br;           // bounding radius about C
    }

    /// <summary>Owner whose collider outlines show: set by a click on its Collider panel (or adding one), cleared by any selection change.</summary>
    public string ColliderFocus;

    List<(string link, Hull hull)> _hulls; string _hullsFor;
    /// <summary>Convex hull per robot link from its URDF collision meshes (link frame), built once per model.</summary>
    List<(string link, Hull hull)> RobotHulls()
    {
        if (_hullsFor == Urdf.Path && _hulls != null) return _hulls;
        var o = new List<(string, Hull)>();
        foreach (var link in Urdf.Links.Values)
        {
            var pts = new List<Vec3>();
            var meshes = link.Collisions.Count > 0 ? link.Collisions : link.Visuals;
            foreach (var m in meshes)
            {
                var file = ResolveMeshFile(m.Mesh);
                if (file == null || !file.EndsWith(".stl", StringComparison.OrdinalIgnoreCase) || !File.Exists(file)) continue;
                try
                {
                    foreach (var v in Stl.Load(file))
                        pts.Add(m.Origin.Apply(new Vec3(v.X * m.Scale[0], v.Y * m.Scale[1], v.Z * m.Scale[2])));
                }
                catch (Exception e) { Log.Error("collider mesh " + file, e); }
            }
            if (pts.Count < 4) continue;
            try { var h = Hull.Build(pts); if (h != null) o.Add((link.Name, h)); }
            catch (Exception e) { Log.Error("collider hull " + link.Name, e); }
        }
        Log.Info($"robot collider: {o.Count} link hulls");
        _hulls = o; _hullsFor = Urdf.Path;
        return o;
    }

    static string ResolveMeshFile(string mesh)
    {
        if (string.IsNullOrEmpty(mesh)) return null;
        const string pkg = "package://";
        var rel = mesh.StartsWith(pkg) ? mesh[pkg.Length..] : "aubo_description/" + mesh.TrimStart('/');
        return System.IO.Path.Combine(AppPaths.RobotDescriptionDir, rel.Replace('/', System.IO.Path.DirectorySeparatorChar));
    }

    List<CShape> RobotShapes(double margin)
    {
        var lp = Kin.LinkPoses(SimQ);
        var o = new List<CShape>();
        foreach (var (link, h) in RobotHulls())
        {
            if (!lp.TryGetValue(link, out var pose)) continue;
            var (v, n, d) = h.World(pose, margin);
            var c = v.Aggregate(Vec3.Zero, (acc, x) => acc + x) / v.Length;
            o.Add(new CShape { T = "hull", V = v, N = n, D = d, C = c, Br = v.Max(x => (x - c).Length) + margin });
        }
        return o;
    }

    List<CShape> OwnerShapes(string owner)
    {
        var o = new List<CShape>();
        if (owner == "sim_bot")
        {
            if (BotCollider != null && Truthy(BotCollider["enabled"])) o.AddRange(RobotShapes(Num(BotCollider["margin"]) ?? 0));
            return o;
        }
        var obj = FindObject(owner);
        if (obj?["collider"] is not JsonObject rec || !Truthy(rec["enabled"])) return o;
        var w = ObjWorld(obj);
        double margin = Num(rec["margin"]) ?? 0;
        if (obj["kind"]?.ToString() == "gimbal")
        {
            // the Sim gimbal's moving parts in the shape of its model (not the handle, which sits on the arm), grown by the margin
            foreach (var p in Gimbals.SimColliderShapes(obj, margin))
                o.Add(p.Kind == "sphere" ? new CShape { T = "sphere", C = p.C, Q = p.Q, Half = new Vec3(p.R, p.R, p.R), Br = p.R } : Box(p.C, p.Q, p.Half));
            return o;
        }
        foreach (var it0 in (rec["items"] as JsonArray ?? new JsonArray()).OfType<JsonObject>())
        {
            var it = EffectiveItem(obj, it0);
            var p = w.Apply(V(it["pos"])); var q = (w.Q * Q(it["wxyz"])).Normalized();
            var half = V(it["scale"], new Vec3(0.1, 0.1, 0.1)) / 2.0;
            if (it["shape"]?.ToString() == "sphere") { var r = Math.Max(half.X, Math.Max(half.Y, half.Z)); o.Add(new CShape { T = "sphere", C = p, Q = q, Half = new Vec3(r, r, r), Br = r }); }
            else o.Add(Box(p, q, half));
        }
        return o;
    }

    static CShape Box(Vec3 c, Quat q, Vec3 h) => new() { T = "cube", C = c, Q = q, Half = h, Br = h.Length };

    static Vec3[] Axes(Quat q) => new[] { q.Rotate(Vec3.UnitX), q.Rotate(Vec3.UnitY), q.Rotate(Vec3.UnitZ) };
    static Vec3[] Corners(CShape b)
    {
        var ax = Axes(b.Q); var o = new Vec3[8];
        for (int i = 0; i < 8; i++)
            o[i] = b.C + ax[0] * ((i & 1) == 0 ? -b.Half.X : b.Half.X) + ax[1] * ((i & 2) == 0 ? -b.Half.Y : b.Half.Y) + ax[2] * ((i & 4) == 0 ? -b.Half.Z : b.Half.Z);
        return o;
    }

    static bool Separated(Vec3 axis, IEnumerable<Vec3> a, IEnumerable<Vec3> b)
    {
        if (axis.Length < 1e-9) return false;
        double amin = double.MaxValue, amax = double.MinValue, bmin = double.MaxValue, bmax = double.MinValue;
        foreach (var p in a) { var d = axis.Dot(p); amin = Math.Min(amin, d); amax = Math.Max(amax, d); }
        foreach (var p in b) { var d = axis.Dot(p); bmin = Math.Min(bmin, d); bmax = Math.Max(bmax, d); }
        return amax < bmin || bmax < amin;
    }

    /// <summary>Do two collider shapes overlap (colliders.shapes_touch)?</summary>
    static bool Touch(CShape a, CShape b)
    {
        if ((a.C - b.C).Length > a.Br + b.Br) return false;
        if (a.T == "sphere" && b.T == "sphere") return (a.C - b.C).Length <= a.Half.X + b.Half.X;
        if (a.T != "sphere" && b.T == "sphere") (a, b) = (b, a);
        if (a.T == "sphere")
        {
            if (b.T == "cube")
            {
                var l = b.Q.Inverse().Rotate(a.C - b.C);
                var d = new Vec3(Math.Max(0, Math.Abs(l.X) - b.Half.X), Math.Max(0, Math.Abs(l.Y) - b.Half.Y), Math.Max(0, Math.Abs(l.Z) - b.Half.Z));
                return d.Length <= a.Half.X;
            }
            // hull: every face plane within the radius
            for (int i = 0; i < b.N.Length; i++) if (b.N[i].Dot(a.C) - b.D[i] > a.Half.X) return false;
            return true;
        }
        var pa = a.T == "hull" ? a.V : Corners(a); var pb = b.T == "hull" ? b.V : Corners(b);
        var axes = new List<Vec3>();
        if (a.T == "cube") axes.AddRange(Axes(a.Q)); else axes.AddRange(a.N);
        if (b.T == "cube") axes.AddRange(Axes(b.Q)); else axes.AddRange(b.N);
        if (a.T == "cube" && b.T == "cube") foreach (var x in Axes(a.Q)) foreach (var y in Axes(b.Q)) axes.Add(x.Cross(y));
        foreach (var ax in axes) if (Separated(ax, pa, pb)) return false;
        return true;
    }

    /// <summary>With "ignore parent collider" ticked, the nearest owner above this one that has a collider (an object on the
    /// arm's cursor or base: the Aubo Arm's); else null (colliders._ignored_parent). Otherwise parent and child collide
    /// like any pair, since the arm can hit its own end effector.</summary>
    string IgnoredParent(string owner)
    {
        var obj = owner == "sim_bot" ? null : FindObject(owner);
        if (obj?["collider"] is not JsonObject rec || !Truthy(rec["ignore_parent"])) return null;
        var seen = new HashSet<string>();
        while (obj != null)
        {
            var pid = obj["parent_id"]?.ToString()?.Split('#')[0];
            if (string.IsNullOrEmpty(pid) || !seen.Add(pid)) return null;
            if (pid is "sim" or "sim_cursor" or "sim_bot" or "real" or "real_bot") return BotCollider != null ? "sim_bot" : null;
            obj = FindObject(pid);
            if (obj?["collider"] is JsonObject) return pid;
        }
        return null;
    }

    /// <summary>While Simulate runs or is paused: owners whose colliders touch another owner's are tinted red, and a new contact
    /// pauses Simulate when either side has "Stop simulation if collide" ticked (colliders.tick_collisions).</summary>
    void TickCollisions()
    {
        if (!SimBusy)
        {
            if (CollisionHits.Count > 0) { CollisionHits.Clear(); _contacts.Clear(); Version++; }
            return;
        }
        var owners = new List<string>();
        if (BotCollider != null && Truthy(BotCollider["enabled"])) owners.Add("sim_bot");
        owners.AddRange(Objects.Where(o => o["collider"] is JsonObject r && Truthy(r["enabled"])).Select(o => o["id"].ToString()));
        if (owners.Count < 2) { if (CollisionHits.Count > 0) { CollisionHits.Clear(); _contacts.Clear(); Version++; } return; }
        var shapes = owners.ToDictionary(o => o, OwnerShapes);
        var contacts = new HashSet<(string, string)>();
        var skip = owners.ToDictionary(o => o, IgnoredParent);
        for (int i = 0; i < owners.Count; i++)
            for (int j = i + 1; j < owners.Count; j++)
            {
                if (skip[owners[i]] == owners[j] || skip[owners[j]] == owners[i]) continue;
                if (shapes[owners[i]].Any(x => shapes[owners[j]].Any(y => Touch(x, y)))) contacts.Add((owners[i], owners[j]));
            }
        var fresh = contacts.Except(_contacts).ToList();
        _contacts = contacts;
        var now = contacts.SelectMany(c => new[] { c.Item1, c.Item2 }).ToHashSet();
        if (!now.SetEquals(CollisionHits)) { CollisionHits.Clear(); CollisionHits.UnionWith(now); Version++; }
        if (fresh.Count > 0 && !Pb.Paused && fresh.Any(c => Truthy(ColliderRec(c.Item1)?["stop"]) || Truthy(ColliderRec(c.Item2)?["stop"])))
        {
            ToggleSimPause();
            string Name(string id) => id == "sim_bot" ? "Aubo Arm" : FindObject(id)?["name"]?.ToString() ?? id;
            Log.Info("simulation paused: " + string.Join(", ", fresh.Select(c => Name(c.Item1) + " hit " + Name(c.Item2))));
        }
    }
    HashSet<(string, string)> _contacts = new();

    /// <summary>View › All collision boxes: outline every enabled collider, whatever is focused.</summary>
    public bool ShowAllColliders;

    /// <summary>Green collider outlines of the focused owner (colliders._make_viz): hull edges for the arm, box / sphere wires for objects.
    /// With ShowAllColliders, every enabled collider.</summary>
    JsonArray ColliderFrame()
    {
        var o = new JsonArray();
        if (ShowAllColliders)
        {
            if (BotCollider != null && Truthy(BotCollider["enabled"])) OwnerOutline(o, "sim_bot");
            foreach (var ob in Objects.Where(x => x["collider"] is JsonObject r && Truthy(r["enabled"]))) OwnerOutline(o, ob["id"].ToString());
            return o;
        }
        if (ColliderFocus != null) OwnerOutline(o, ColliderFocus);
        return o;
    }

    void OwnerOutline(JsonArray o, string owner)
    {
        if (owner == "sim_bot")
        {
            if (BotCollider == null || !Truthy(BotCollider["enabled"])) return;
            double m = Num(BotCollider["margin"]) ?? 0;
            var lp = Kin.LinkPoses(SimQ);
            var pts = new JsonArray();
            foreach (var (link, h) in RobotHulls())
            {
                if (!lp.TryGetValue(link, out var pose)) continue;
                foreach (var (a, b) in h.Edges)
                {
                    var pa = pose.Apply(h.V[a] + h.VN[a] * m); var pb = pose.Apply(h.V[b] + h.VN[b] * m);
                    pts.Add(pa.X); pts.Add(pa.Y); pts.Add(pa.Z); pts.Add(pb.X); pts.Add(pb.Y); pts.Add(pb.Z);
                }
            }
            o.Add(new JsonObject { ["shape"] = "segs", ["pts"] = pts });
            return;
        }
        foreach (var s in OwnerShapes(owner))
            o.Add(new JsonObject { ["shape"] = s.T, ["p"] = s.C.ToJson(), ["q"] = s.Q.ToJson(), ["half"] = s.Half.ToJson() });
    }

    /// <summary>The viewer loop's component work each tick.</summary>
    void TickComponents()
    {
        TickAnims();
        TickTrack();
        TickCollisions();
    }
}
