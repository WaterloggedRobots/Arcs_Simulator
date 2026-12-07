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
    public List<JsonObject> CursorChildren() => Objects.Where(o => o["parent_id"]?.ToString() is string p && (p == "sim" || p.StartsWith("sim_cursor"))).ToList();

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

    JsonObject TrackStatus(JsonObject rec)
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

    static bool Truthy(JsonNode n) => n is JsonValue v && (v.TryGetValue<bool>(out var b) ? b : (Num(v) ?? 0) != 0);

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
        if (rec == null || !Truthy(rec["on"]) || TrackTargetPos(rec["name"]?.ToString()) is not Vec3 tgt) return false;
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
        if (Pb.Active || Rp.Active) return;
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

    JsonObject DefaultColliderItem(JsonObject o)
    {
        var sc = Arr(o["scale"]) ?? new[] { 1.0, 1.0, 1.0 };
        sc = sc.Select(Math.Abs).ToArray();
        switch (o["kind"]?.ToString())
        {
            case "sphere": case "empty":
                double dd = 2.0 * (o["kind"]?.ToString() == "empty" ? 0.02 : 0.05) * Math.Max(1e-4, sc.Average());
                return new() { ["shape"] = "sphere", ["pos"] = new JsonArray(0.0, 0.0, 0.0), ["wxyz"] = new JsonArray(1.0, 0.0, 0.0, 0.0), ["scale"] = new JsonArray(dd, dd, dd) };
            case "mesh":
                return new() { ["shape"] = "cube", ["pos"] = new JsonArray(0.0, 0.0, 0.0), ["wxyz"] = new JsonArray(1.0, 0.0, 0.0, 0.0), ["scale"] = new JsonArray(0.25 * sc[0], 0.25 * sc[1], 0.25 * sc[2]) };
            default:
                return new() { ["shape"] = "cube", ["pos"] = new JsonArray(0.0, 0.0, 0.0), ["wxyz"] = new JsonArray(1.0, 0.0, 0.0, 0.0), ["scale"] = new JsonArray(0.1 * sc[0], 0.1 * sc[1], 0.1 * sc[2]) };
        }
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
            if (rec["items"] is JsonArray items && (Num(b["index"]) is double di ? (int)di : 0) is int k && k >= 0 && k < items.Count && items[k] is JsonObject it)
            {
                if (b["shape"]?.ToString() is "cube" or "sphere") it["shape"] = b["shape"].ToString();
                foreach (var key in new[] { "pos", "wxyz", "scale" }) if (b[key] is JsonArray a) it[key] = a.DeepClone();
            }
        }
        Version++;
        return new JsonObject { ["ok"] = true, ["collider"] = rec?.DeepClone() ?? new JsonObject() };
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
            // the Sim gimbal's body: its column and head (SceneBuilder's gimbal boxes), grown by the margin
            var col = new Pose(w.Apply(new Vec3(0, 0, 0.08)), w.Q); var head = new Pose(w.Apply(new Vec3(0.03, 0, 0.19)), w.Q);
            o.Add(Box(col.P, col.Q, new Vec3(0.0175 + margin, 0.0175 + margin, 0.08 + margin)));
            o.Add(Box(head.P, head.Q, new Vec3(0.035 + margin, 0.025 + margin, 0.025 + margin)));
            return o;
        }
        foreach (var it in (rec["items"] as JsonArray ?? new JsonArray()).OfType<JsonObject>())
        {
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

    /// <summary>Owners whose colliders the other one should not be tested against (parent / child: they ride together).</summary>
    bool Related(string a, string b)
    {
        string P(string id) => id == "sim_bot" ? null : FindObject(id)?["parent_id"]?.ToString()?.Split('#')[0];
        static bool OnArm(string p) => p is "sim" or "sim_cursor" or "sim_bot";
        var pa = P(a); var pb = P(b);
        if (pa == b || pb == a) return true;
        if (a == "sim_bot" && OnArm(pb)) return true;
        if (b == "sim_bot" && OnArm(pa)) return true;
        return false;
    }

    /// <summary>While Simulate runs or is paused: owners whose colliders touch another owner's are tinted red, and a new contact
    /// pauses Simulate when either side has "Stop simulation if collide" ticked (colliders.tick_collisions).</summary>
    void TickCollisions()
    {
        if (!Pb.Active)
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
        for (int i = 0; i < owners.Count; i++)
            for (int j = i + 1; j < owners.Count; j++)
            {
                if (Related(owners[i], owners[j])) continue;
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

    /// <summary>Green collider outlines of the focused owner (colliders._make_viz): hull edges for the arm, box / sphere wires for objects.</summary>
    JsonArray ColliderFrame()
    {
        var o = new JsonArray();
        var owner = ColliderFocus;
        if (owner == null) return o;
        if (owner == "sim_bot")
        {
            if (BotCollider == null || !Truthy(BotCollider["enabled"])) return o;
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
            return o;
        }
        foreach (var s in OwnerShapes(owner))
            o.Add(new JsonObject { ["shape"] = s.T, ["p"] = s.C.ToJson(), ["q"] = s.Q.ToJson(), ["half"] = s.Half.ToJson() });
        return o;
    }

    // ------------------------------------------------------------ Animate
    static double KeyT(JsonNode k) => Num(k?["t"]) ?? 0;

    /// <summary>/api/anim: add / remove, insert / delete / edit keys (animate.py, keys only: linear moves, slerped turns).</summary>
    public JsonObject AnimAct(string oid, JsonObject b)
    {
        var o = FindObject(oid?.Split('#')[0]);
        var act = b["action"]?.ToString() ?? "";
        if (o == null) return new JsonObject { ["ok"] = false, ["error"] = "no object" };
        if (EditsLocked && act != "select") return new JsonObject { ["ok"] = false, ["error"] = "edits are locked while the robot runs" };
        var kind = o["kind"]?.ToString();
        if (act == "add" && !AnimKinds.Contains(kind)) return new JsonObject { ["ok"] = false, ["error"] = "this object cannot be animated" };
        PushHistory();
        var anim = o["anim"] as JsonObject;
        switch (act)
        {
            case "add":
                if (anim == null || !Truthy(anim["added"])) o["anim"] = anim = new JsonObject { ["added"] = true, ["max_speed"] = 0.5, ["max_acc"] = 1.0, ["keys"] = new JsonArray() };
                break;
            case "remove": o["anim"] = null; anim = null; break;
            case "insert_key":
            {
                if (anim == null) return new JsonObject { ["ok"] = false, ["error"] = "no Animate component" };
                double t = SnapT(Num(b["t"]) ?? Playhead);
                var keys = anim["keys"] as JsonArray ?? new JsonArray();
                var key = new JsonObject
                {
                    ["id"] = Guid.NewGuid().ToString("N")[..8], ["t"] = Math.Round(t, 4),
                    ["pos"] = (o["space"]?.ToString() == "local" || o["parent_id"] != null ? o["local_pos"] : o["pos"])?.DeepClone() ?? new JsonArray(0.0, 0.0, 0.0),
                    ["wxyz"] = (o["space"]?.ToString() == "local" || o["parent_id"] != null ? o["local_wxyz"] : o["wxyz"])?.DeepClone() ?? new JsonArray(1.0, 0.0, 0.0, 0.0),
                    ["scale"] = o["scale"]?.DeepClone() ?? new JsonArray(1.0, 1.0, 1.0), ["out"] = null, ["in"] = null,
                };
                var same = keys.FirstOrDefault(k => Math.Abs(KeyT(k) - t) < 1e-3);
                if (same != null) keys.Remove(same);
                keys.Add(key);
                anim["keys"] = new JsonArray(keys.OrderBy(KeyT).Select(k => k.DeepClone()).ToArray());
                break;
            }
            case "delete_keys":
            {
                if (anim?["keys"] is not JsonArray keys) break;
                var idx = (b["indices"] as JsonArray)?.Select(n => (int)(Num(n) ?? -1)).ToHashSet() ?? new HashSet<int>();
                anim["keys"] = new JsonArray(keys.Where((k, i) => !idx.Contains(i)).Select(k => k.DeepClone()).ToArray());
                break;
            }
            case "edit_key":
            {
                if (anim?["keys"] is not JsonArray keys || Num(b["index"]) is not double di || di < 0 || di >= keys.Count) break;
                var k = (JsonObject)keys[(int)di];
                if (Num(b["t"]) is double nt) k["t"] = Math.Round(SnapT(Math.Max(0, nt)), 4);
                foreach (var key in new[] { "pos", "wxyz", "scale" }) if (b[key] is JsonArray a) k[key] = a.DeepClone();
                anim["keys"] = new JsonArray(keys.OrderBy(KeyT).Select(x => x.DeepClone()).ToArray());
                break;
            }
            case "limits":
                if (anim == null) break;
                if (Num(b["max_speed"]) is double ms) anim["max_speed"] = Math.Max(1e-3, ms);
                if (Num(b["max_acc"]) is double ma) anim["max_acc"] = Math.Max(1e-3, ma);
                break;
            default: return new JsonObject { ["ok"] = false, ["error"] = $"anim {act} is not in the C# edition yet" };
        }
        ApplyAnims(PlayheadNow() ?? Playhead);
        Version++;
        return new JsonObject { ["ok"] = true, ["anim"] = o["anim"]?.DeepClone() ?? new JsonObject { ["added"] = false } };
    }

    /// <summary>Animated objects take their pose at timeline time t (animate.tick).</summary>
    void ApplyAnims(double t)
    {
        foreach (var o in Objects.ToList())
        {
            if (o["anim"] is not JsonObject anim || anim["keys"] is not JsonArray keys || keys.Count == 0) continue;
            JsonNode a = keys[0], b = keys[0]; double u = 0;
            if (t >= KeyT(keys[^1])) a = b = keys[^1];
            else if (t > KeyT(keys[0]))
                for (int i = 0; i + 1 < keys.Count; i++)
                    if (t < KeyT(keys[i + 1])) { a = keys[i]; b = keys[i + 1]; u = MathX.Smoothstep((t - KeyT(a)) / Math.Max(1e-9, KeyT(b) - KeyT(a))); break; }
            var pos = Vec3.Lerp(V(a["pos"]), V(b["pos"]), u);
            var q = Quat.Slerp(Q(a["wxyz"]), Q(b["wxyz"]), u);
            var sc = Vec3.Lerp(V(a["scale"], new Vec3(1, 1, 1)), V(b["scale"], new Vec3(1, 1, 1)), u);
            bool local = o["space"]?.ToString() == "local" || o["parent_id"] != null;
            if (local) { o["local_pos"] = pos.ToJson(); o["local_wxyz"] = q.ToJson(); SetWorldFromLocal(o); }
            else { o["pos"] = pos.ToJson(); o["wxyz"] = q.ToJson(); SetLocalFromWorld(o); }
            o["scale"] = sc.ToJson();
            Propagate(o["id"].ToString());
        }
    }

    double _animT = double.NaN;
    void TickAnims()
    {
        double t = PlayheadNow() ?? Playhead;
        if (t == _animT || !Objects.Any(o => o["anim"] is JsonObject a && a["keys"] is JsonArray k && k.Count > 0)) { _animT = t; return; }
        _animT = t;
        ApplyAnims(t);
    }

    /// <summary>The viewer loop's component work each tick.</summary>
    void TickComponents()
    {
        TickAnims();
        TickTrack();
        TickCollisions();
    }
}
