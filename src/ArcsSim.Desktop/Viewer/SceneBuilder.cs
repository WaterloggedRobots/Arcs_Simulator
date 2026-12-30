using System.Numerics;
using System.Text.Json.Nodes;

namespace ArcsSim.Desktop.Viewer;

public sealed class DrawItem
{
    public MeshData Mesh;
    public Matrix4x4 Model;
    public Vector4 Color;
    public bool Lit = true;
    public bool NoDepthWrite;
    public string Pick;
    public bool NoPov;           // left out of camera views: editing helpers (cursors, waypoints, handles...) and a gimbal's lens arrows
}

public sealed class LineBatch
{
    public float[] Pts;          // x y z per vertex, GL_LINES pairs
    public Vector4 Color;
    public float Width = 1;      // screen pixels (before display scaling); above 1 is drawn as a camera-facing ribbon
    public string Owner;         // pick id of the thing it belongs to (a camera view hides its own frustum)
    public bool NoPov;           // left out of camera views (paths, frustums, axes, outlines)
}

/// <summary>What the 3D view draws: built from a scene frame (Sim.SceneFrame) on the UI thread, read by the render thread.</summary>
public sealed class RenderScene
{
    public readonly List<DrawItem> Opaque = new(), Transparent = new();
    public readonly List<LineBatch> Lines = new();
    public JsonObject Gizmo;            // what the transform handle sits on (frame["gizmo"])
    public JsonObject Frame;
    public readonly Dictionary<string, string> Names = new();   // pick id -> hover name
}

/// <summary>
/// Turns a scene frame into draw lists, the same layers and colours as the three.js view
/// (wwwroot/viewer.js) of the web edition.
/// </summary>
public static class SceneBuilder
{
    static double N(JsonNode n) => ArcsSim.Runtime.Sim.Num(n) ?? 0;
    public static readonly MeshData Sphere = Shapes.Sphere(), SmallSphere = Shapes.Sphere(10, 7), Box = Shapes.Box(),
        Cyl = Shapes.Cylinder(), Cone = Shapes.Cylinder(16, 0), Octa = Shapes.Octahedron();

    public static Vector4 Hex(long c, float a = 1) => new(((c >> 16) & 255) / 255f, ((c >> 8) & 255) / 255f, (c & 255) / 255f, a);
    public static Vector4 Css(string s, float a = 1)
    {
        if (string.IsNullOrEmpty(s) || s[0] != '#') return Hex(0x9a9a9a, a);
        s = s switch { "#3fae6a" => "#5fb984", "#e39a3b" => "#d98a45", "#d24a4a" => "#d96e66", _ => s };   // a span's status (Sim.SegColor) in the timeline's shades
        return Hex(Convert.ToUInt32(s[1..], 16), a);
    }

    public static Matrix4x4 PoseM(JsonNode p)
    {
        if (p is not JsonArray a || a.Count < 7) return Matrix4x4.Identity;
        var q = new Quaternion((float)N(a[4]), (float)N(a[5]), (float)N(a[6]), (float)N(a[3]));
        return Matrix4x4.CreateFromQuaternion(Quaternion.Normalize(q)) * Matrix4x4.CreateTranslation((float)N(a[0]), (float)N(a[1]), (float)N(a[2]));
    }

    static Vector3 V3(JsonNode n) => n is JsonArray a && a.Count >= 3 ? new Vector3((float)N(a[0]), (float)N(a[1]), (float)N(a[2])) : Vector3.Zero;

    // ------------------------------------------------------------------ robot description
    public sealed class LinkVisual { public string Link; public MeshData Mesh; public Matrix4x4 Origin; public Vector4 Rgba; }
    public sealed class RobotModel { public int Version; public List<LinkVisual> Visuals = new(); public int Loading; }

    /// <summary>Start loading the robot's meshes; visuals fill in as they arrive.</summary>
    public static RobotModel LoadRobot(JsonObject desc, Action changed)
    {
        var rm = new RobotModel { Version = (int?)desc["version"] ?? 0 };
        foreach (var l in (desc["links"] as JsonArray ?? new JsonArray()).OfType<JsonObject>())
            foreach (var v in (l["visuals"] as JsonArray ?? new JsonArray()).OfType<JsonObject>())
            {
                var url = v["url"]?.ToString();
                if (url == null) continue;
                const string pre = "/robot_meshes/";
                var rel = url.StartsWith(pre) ? url[pre.Length..] : url;
                var path = System.IO.Path.Combine(AppPaths.RobotDescriptionDir, rel.Replace('/', System.IO.Path.DirectorySeparatorChar));
                var sc = v["scale"] as JsonArray;
                var scale = sc != null && sc.Count >= 3 ? Matrix4x4.CreateScale((float)N(sc[0]), (float)N(sc[1]), (float)N(sc[2])) : Matrix4x4.Identity;
                var rgba = v["rgba"] as JsonArray;
                var lv = new LinkVisual
                {
                    Link = l["name"]?.ToString(), Origin = scale * PoseM(v["origin"]),
                    Rgba = rgba != null && rgba.Count >= 3 ? new Vector4((float)N(rgba[0]), (float)N(rgba[1]), (float)N(rgba[2]), 1) : Vector4.One,
                };
                Interlocked.Increment(ref rm.Loading);
                MeshLoader.Load(path).ContinueWith(t =>
                {
                    lv.Mesh = t.Status == TaskStatus.RanToCompletion ? t.Result : null;
                    lock (rm.Visuals) rm.Visuals.Add(lv);
                    Interlocked.Decrement(ref rm.Loading);
                    changed?.Invoke();
                });
            }
        return rm;
    }

    // ------------------------------------------------------------------ scene
    /// <summary>Counts of the draw lists, to mark what a section added as an editing helper.</summary>
    static (int o, int t, int l) Mark(RenderScene s) => (s.Opaque.Count, s.Transparent.Count, s.Lines.Count);

    /// <summary>Marks everything added since <paramref name="m"/> as NoPov: camera views show only the 3D objects
    /// (arms, cubes, meshes, gimbals...), not cursors, waypoints, paths, handles or other helpers.</summary>
    static void Helpers(RenderScene s, (int o, int t, int l) m)
    {
        for (int i = m.o; i < s.Opaque.Count; i++) s.Opaque[i].NoPov = true;
        for (int i = m.t; i < s.Transparent.Count; i++) s.Transparent[i].NoPov = true;
        for (int i = m.l; i < s.Lines.Count; i++) s.Lines[i].NoPov = true;
    }

    public static RenderScene Build(JsonObject f, RobotModel robot, Func<string, MeshData> userMesh, Func<string, RobotModel> robotFor = null)
    {
        var s = new RenderScene { Frame = f, Gizmo = f["gizmo"] as JsonObject };
        var hits = (f["collider_hits"] as JsonArray ?? new()).Select(x => x?.ToString()).ToHashSet();
        if (robot != null)
        {
            List<LinkVisual> vis; lock (robot.Visuals) vis = robot.Visuals.ToList();
            // owners whose colliders touch are tinted red while Simulate runs (colliders.HIT_RGB)
            AddRobot(s, vis, f["sim"] as JsonObject, hits.Contains("sim_bot") ? Hex(0xe62828, 0.75f) : Hex(0x5791db, 0.6f), "bot");
            if (f["real"] is JsonObject real) AddRobot(s, vis, real, null, "real");
        }
        s.Names["bot"] = "Aubo Arm"; s.Names["sim"] = "Sim Arm Cursor"; s.Names["real"] = "Real Arm Cursor";

        // cursors
        var mk = Mark(s);
        bool simSel = f["sim_cursor_sel"] is JsonNode ss && (bool)ss;
        AddCursor(s, PoseM(f["sim_cursor"]), simSel ? 0xdfbf55 : 0x5791db, 0x5791db, "sim");
        if (f["real_cursor"] != null) AddCursor(s, PoseM(f["real_cursor"]), 0xd98a45, 0xd98a45, "real");
        Helpers(s, mk);

        // the other Aubo Arms (arms.py): robot, cursors, waypoints and path, picked as "...@arm"
        foreach (var a in (f["arms"] as JsonArray ?? new()).OfType<JsonObject>())
        {
            var aid = a["id"]?.ToString(); var aname = a["name"]?.ToString() ?? "Aubo Arm";
            var rm = robotFor?.Invoke(a["model"]?.ToString()) ?? robot;
            if (rm != null)
            {
                List<LinkVisual> av; lock (rm.Visuals) av = rm.Visuals.ToList();
                AddRobot(s, av, a["sim"] as JsonObject, Hex(0x5791db, 0.45f), "bot@" + aid);
                if (a["real"] is JsonObject ar) AddRobot(s, av, ar, null, "real@" + aid);
            }
            s.Names["bot@" + aid] = aname; s.Names["sim@" + aid] = aname + " · Sim Arm Cursor"; s.Names["real@" + aid] = aname + " · Real Arm Cursor";
            mk = Mark(s);
            AddCursor(s, PoseM(a["sim_cursor"]), 0x5791db, 0x5791db, "sim@" + aid);
            if (a["real_cursor"] != null) AddCursor(s, PoseM(a["real_cursor"]), 0xd98a45, 0xd98a45, "real@" + aid);
            foreach (var w in (a["waypoints"] as JsonArray ?? new()).OfType<JsonObject>())
            {
                var m = PoseM(w["p"]); var st = w["status"]?.ToString();
                long col = st == "fail" ? 0xd24a4a : st == "too_fast" ? 0xd98a45 : 0xc8c8c8;
                var id = $"wp:{(int)N(w["i"])}@{aid}";
                Add(s, Sphere, Matrix4x4.CreateScale(0.018f) * m, Hex(col, 0.8f), id);
                Arrow(s, m, Vector3.UnitZ, 0.05f, Hex(0x5791db), id);
                s.Names[id] = $"{aname} · Waypoint #{(int)N(w["i"])}";
            }
            foreach (var p in (a["paths"] as JsonArray ?? new()).OfType<JsonObject>())
            {
                var pts = (p["pts"] as JsonArray)?.Select(x => (float)N(x)).ToArray() ?? Array.Empty<float>();
                var seg = new List<float>();
                for (int i = 0; i + 5 < pts.Length; i += 3) seg.AddRange(new[] { pts[i], pts[i + 1], pts[i + 2], pts[i + 3], pts[i + 4], pts[i + 5] });
                var c = Css(p["color"]?.ToString()); c.W = 0.6f;
                s.Lines.Add(new LineBatch { Pts = seg.ToArray(), Color = c, Owner = "path" });
            }
            Helpers(s, mk);
        }

        // waypoints, paths, sample dots, handles, Animate path
        mk = Mark(s);
        foreach (var w in (f["waypoints"] as JsonArray ?? new()).OfType<JsonObject>())
        {
            var m = PoseM(w["p"]); var st = w["status"]?.ToString();
            bool sel = w["sel"] is JsonNode sn && (bool)sn;
            long col = sel ? 0xdfbf55 : st == "fail" ? 0xd24a4a : st == "too_fast" ? 0xd98a45 : 0xf0f0f0;
            var id = "wp:" + (int)N(w["i"]);
            Add(s, Sphere, Matrix4x4.CreateScale(0.02f) * m, Hex(col), id);
            Arrow(s, m, Vector3.UnitZ, 0.06f, Hex(0x5791db), id);
            Arrow(s, m, Vector3.UnitX, 0.04f, Hex(0xd24a4a), id);
            s.Names[id] = "Waypoint #" + (int)N(w["i"]);
        }
        // path curves
        foreach (var p in (f["paths"] as JsonArray ?? new()).OfType<JsonObject>())
        {
            var pts = (p["pts"] as JsonArray)?.Select(x => (float)N(x)).ToArray() ?? Array.Empty<float>();
            var seg = new List<float>();
            for (int i = 0; i + 5 < pts.Length; i += 3) seg.AddRange(new[] { pts[i], pts[i + 1], pts[i + 2], pts[i + 3], pts[i + 4], pts[i + 5] });
            s.Lines.Add(new LineBatch { Pts = seg.ToArray(), Color = Css(p["color"]?.ToString()), Owner = "path" });
        }
        // afterburner: the real tool's recent trail (weak = robot_runtime's colour 180, 80, 180; strong = thicker and brighter)
        if (f["afterburner"] is JsonArray ab && ab.Count >= 6)
        {
            var pts = ab.Select(x => (float)N(x)).ToArray();
            var seg = new List<float>();
            for (int i = 0; i + 5 < pts.Length; i += 3) seg.AddRange(new[] { pts[i], pts[i + 1], pts[i + 2], pts[i + 3], pts[i + 4], pts[i + 5] });
            bool strong = f["afterburner_strength"]?.ToString() == "strong";
            s.Lines.Add(new LineBatch { Pts = seg.ToArray(), Color = Css(strong ? "#ff8cff" : "#b450b4"), Width = strong ? 5 : 1, Owner = "path" });
        }
        // sample dots
        foreach (var d in (f["dots"] as JsonArray ?? new()).OfType<JsonArray>())
        {
            var id = $"sample:{(int)N(d[0])}:{(int)N(d[1])}";
            var m = Matrix4x4.CreateScale(0.006f) * Matrix4x4.CreateTranslation((float)N(d[2]), (float)N(d[3]), (float)N(d[4]));
            Add(s, SmallSphere, m, Hex((int)N(d[5]) == 1 ? 0xdfbf55 : 0xbfc5cc), id);
            s.Names[id] = $"Sample s{(int)N(d[0])}.{(int)N(d[1])}";
        }
        // bezier handles
        foreach (var c in (f["ctrls"] as JsonArray ?? new()).OfType<JsonObject>())
        {
            var p = V3(c["p"]); var a = V3(c["anchor"]);
            bool sel = c["sel"] is JsonNode sn && (bool)sn;
            var id = $"ctrl:{(int)N(c["i"])}:{c["which"]}";
            Add(s, Sphere, Matrix4x4.CreateScale(0.018f) * Matrix4x4.CreateTranslation(p), Hex(sel ? 0xdfbf55 : 0xd08cff), id);
            s.Lines.Add(new LineBatch { Pts = Dashed(a, p, 0.012f, 0.008f), Color = Hex(0xe0b0ff), Owner = id });
            s.Names[id] = c["which"]?.ToString() == "in" ? "In handle" : "Out handle";
        }
        // Animate path of the selected object: purple curve, keys (sphere + arrow), Bézier handles (animate.py colours)
        if (f["anim"] is JsonObject an)
        {
            var oid = an["oid"]?.ToString();
            var ap = (an["path"] as JsonArray ?? new()).Select(V3).ToList();
            var seg = new List<float>();
            for (int i = 0; i + 1 < ap.Count; i++) seg.AddRange(new[] { ap[i].X, ap[i].Y, ap[i].Z, ap[i + 1].X, ap[i + 1].Y, ap[i + 1].Z });
            if (seg.Count > 0) s.Lines.Add(new LineBatch { Pts = seg.ToArray(), Color = Hex(0xaa6eff), Owner = "anim" });
            foreach (var k in (an["keys"] as JsonArray ?? new()).OfType<JsonObject>())
            {
                int i = (int)N(k["index"]); bool sel = k["sel"] is JsonNode sn && (bool)sn;
                var id = $"akey:{oid}:{i}"; var m = PoseM(k["p"]);
                Add(s, Sphere, Matrix4x4.CreateScale(0.016f) * m, Hex(sel && an["sel_which"] == null ? 0xffd84a : 0xebebf0), id);
                Arrow(s, m, Vector3.UnitZ, 0.05f, Hex(0xbe8cff), id);
                s.Names[id] = $"Animate key {i}";
                foreach (var w in new[] { "out", "in" })
                {
                    if (k[w] is not JsonArray hp) continue;
                    var hid = $"actrl:{oid}:{i}:{w}"; var hv = V3(hp);
                    bool hsel = sel && an["sel_which"]?.ToString() == w;
                    Add(s, Sphere, Matrix4x4.CreateScale(0.014f) * Matrix4x4.CreateTranslation(hv), Hex(hsel ? 0xffd84a : 0xffb432), hid);
                    s.Lines.Add(new LineBatch { Pts = Dashed(V3(k["pos"]), hv, 0.012f, 0.008f), Color = Hex(0xffb432), Owner = hid });
                    s.Names[hid] = w == "in" ? "In handle" : "Out handle";
                }
            }
        }
        Helpers(s, mk);
        // scene objects
        foreach (var o in (f["objects"] as JsonArray ?? new()).OfType<JsonObject>()) AddObject(s, o, userMesh, hits.Contains(o["id"]?.ToString()));
        mk = Mark(s);
        // real_mirror ghosts: see-through orange copies on the Real Arm Cursor, not pickable
        foreach (var o in (f["ghosts"] as JsonArray ?? new()).OfType<JsonObject>()) AddObject(s, o, userMesh, ghost: true);
        // saved points, measure line, collider outlines, tracked points
        foreach (var p in (f["poses"] as JsonArray ?? new()).OfType<JsonObject>())
        {
            if (p["p"] == null) continue;
            var id = "pose:" + p["id"];
            bool sel = p["sel"] is JsonNode sn && (bool)sn;
            Add(s, Octa, Matrix4x4.CreateScale(0.015f) * Matrix4x4.CreateTranslation(V3(p["p"])), Hex(sel ? 0xdfbf55 : 0x8fd18f), id);
            s.Names[id] = p["name"]?.ToString() ?? "Saved point";
        }
        // measure line, tracked points
        if (f["measure"] is JsonObject me && me["a"] != null)
        {
            // dotted, 16 dashes (waypoints._dotted_points)
            Vector3 a = V3(me["a"]), b = V3(me["b"]);
            var pts = new List<float>();
            for (int k = 0; k < 16; k++)
            {
                var p0 = Vector3.Lerp(a, b, k / 16f); var p1 = Vector3.Lerp(a, b, (k + 0.55f) / 16f);
                pts.AddRange(new[] { p0.X, p0.Y, p0.Z, p1.X, p1.Y, p1.Z });
            }
            s.Lines.Add(new LineBatch { Pts = pts.ToArray(), Color = Hex(0xffdc28) });
        }
        // collider outlines of the owner whose Collider panel was clicked (colliders.py OUTLINE_RGB)
        foreach (var c in (f["colliders"] as JsonArray ?? new()).OfType<JsonObject>())
            s.Lines.Add(new LineBatch { Pts = c["shape"]?.ToString() == "segs" ? (c["pts"] as JsonArray ?? new()).Select(x => (float)N(x)).ToArray() : ColliderWire(c), Color = Hex(0x3cdc5a) });
        foreach (var t in (f["tracked"] as JsonArray ?? new()).OfType<JsonObject>())
        {
            bool prim = t["primary"] is JsonNode pn && (bool)pn;
            s.Transparent.Add(new DrawItem { Mesh = SmallSphere, Model = Matrix4x4.CreateScale(prim ? 0.018f : 0.012f) * Matrix4x4.CreateTranslation(V3(t["pos"])), Color = Hex(prim ? 0xff4d6d : 0xff9db0), Lit = false });
        }
        Helpers(s, mk);
        return s;
    }

    static void AddRobot(RenderScene s, List<LinkVisual> vis, JsonObject poses, Vector4? tint, string pick)
    {
        if (poses == null) return;
        foreach (var v in vis)
        {
            if (v.Mesh == null || v.Link == null || poses[v.Link] is not JsonArray lp) continue;
            // the Real arm keeps the meshes' own colours (orange / black AUBO shells), as in Viser
            if (tint == null && pick.StartsWith("real") && v.Mesh.Parts is { Count: > 0 } parts)
            {
                foreach (var (pm, pc) in parts)
                    s.Opaque.Add(new DrawItem { Mesh = pm, Model = v.Origin * PoseM(lp), Color = Lift(pc), Pick = pick });
                continue;
            }
            var col = tint ?? (v.Rgba.X >= 0.999f && v.Rgba.Y >= 0.999f && v.Rgba.Z >= 0.999f ? Hex(0xd8d8d8) : v.Rgba);
            var item = new DrawItem { Mesh = v.Mesh, Model = v.Origin * PoseM(lp), Color = col, Pick = pick, NoDepthWrite = tint != null };
            (col.W < 1 ? s.Transparent : s.Opaque).Add(item);
        }
    }

    // pure-black shells would lose all shading: keep a little floor
    static Vector4 Lift(Vector4 c) => new(Math.Max(c.X, 0.09f), Math.Max(c.Y, 0.09f), Math.Max(c.Z, 0.09f), 1);

    static void AddCursor(RenderScene s, Matrix4x4 m, long ball, long arrow, string pick)
    {
        Add(s, Sphere, Matrix4x4.CreateScale(0.03f) * m, Hex(ball, 0.85f), pick);
        Arrow(s, m, Vector3.UnitZ, 0.07f, Hex(arrow), pick);
        Arrow(s, m, Vector3.UnitX, 0.05f, Hex(0xd24a4a), pick);
    }

    static void AddObject(RenderScene s, JsonObject o, Func<string, MeshData> userMesh, bool hit = false, bool ghost = false)
    {
        var id = ghost ? null : "obj:" + o["id"];
        if (!ghost) s.Names[id] = o["name"]?.ToString() ?? id;
        var m = PoseM(o["p"]);
        var sc = o["scale"] as JsonArray;
        var scale = sc != null && sc.Count >= 3 ? Matrix4x4.CreateScale((float)N(sc[0]), (float)N(sc[1]), (float)N(sc[2])) : Matrix4x4.Identity;
        var world = scale * m;
        bool sel = o["sel"] is JsonNode sn && (bool)sn;
        var col = ghost ? Hex(0xd98a45, 0.4f) : Hex(hit ? 0xe62828 : sel ? 0xdfbf55 : 0x9fb3c8, 0.9f);
        switch (o["kind"]?.ToString())
        {
            case "cube": Add(s, Box, Matrix4x4.CreateScale(0.1f) * world, col, id); break;
            case "sphere": Add(s, Sphere, Matrix4x4.CreateScale(0.05f) * world, col, id); break;
            case "cylinder": Add(s, Cyl, Matrix4x4.CreateScale(0.05f, 0.05f, 0.1f) * Matrix4x4.CreateTranslation(0, 0, -0.05f) * world, col, id); break;
            case "gimbal":
                AddGimbal(s, o, id, hit, sel);
                break;
            case "mesh":
                var mesh = userMesh(o["mesh_path"]?.ToString());
                if (mesh != null) Add(s, mesh, world, ghost ? col : Hex(hit ? 0xe62828 : sel ? 0xdfbf55 : 0x9fb3c8, 0.95f), id);
                else Axes(s, world, 0.08f);
                break;
            default:
                Axes(s, world, 0.08f);
                // an invisible ball so an Empty can be clicked
                if (!ghost) s.Transparent.Add(new DrawItem { Mesh = SmallSphere, Model = Matrix4x4.CreateScale(0.015f) * world, Color = Hex(sel ? 0xdfbf55 : 0x9fb3c8, sel ? 0.9f : 0.35f), Pick = id, Lit = false, NoPov = true });
                break;
        }
        if (o["camera"] is JsonNode cn && (bool)cn)
        {
            // a camera looks along its -z, y up; the frustum is drawn 21x the old 8 cm (too small to see)
            Vector3[] f = { new(0, 0, 0), new(-0.04f, -0.03f, -0.08f), new(0, 0, 0), new(0.04f, -0.03f, -0.08f), new(0, 0, 0), new(0.04f, 0.03f, -0.08f), new(0, 0, 0), new(-0.04f, 0.03f, -0.08f),
                new(-0.04f, -0.03f, -0.08f), new(0.04f, -0.03f, -0.08f), new(0.04f, -0.03f, -0.08f), new(0.04f, 0.03f, -0.08f), new(0.04f, 0.03f, -0.08f), new(-0.04f, 0.03f, -0.08f), new(-0.04f, 0.03f, -0.08f), new(-0.04f, -0.03f, -0.08f) };
            s.Lines.Add(new LineBatch { Pts = f.SelectMany(p => { var w = Vector3.Transform(p * 21f, world); return new[] { w.X, w.Y, w.Z }; }).ToArray(), Color = ghost ? Hex(0xd98a45, 0.6f) : Hex(0x66d9ef), Owner = id, NoPov = true });
        }
    }

    /// <summary>A gimbal from its model file: the handle (grey, link 0) on the mount, the Sim gimbal's moving parts (blue)
    /// with lens / right arrows on its camera frame, and the Real gimbal (orange) while it reads.</summary>
    static void AddGimbal(RenderScene s, JsonObject o, string id, bool hit, bool sel)
    {
        var gs = o["gimbal_scene"] as JsonObject;
        var world = PoseM(o["p"]);
        if (gs == null) { Axes(s, world, 0.08f); return; }
        string part = o["gimbal_part_sel"]?.ToString();
        void Parts(JsonArray parts, Vector4 col, string pick)
        {
            foreach (var p in (parts ?? new JsonArray()).OfType<JsonObject>())
            {
                var h = p["half"] as JsonArray;
                float hx = (float)N(h?[0]), hy = (float)N(h?[1]), hz = (float)N(h?[2]);
                var m = PoseM(new JsonArray(p["p"][0].DeepClone(), p["p"][1].DeepClone(), p["p"][2].DeepClone(), p["q"][0].DeepClone(), p["q"][1].DeepClone(), p["q"][2].DeepClone(), p["q"][3].DeepClone()));
                if (p["kind"]?.ToString() == "sphere") Add(s, Sphere, Matrix4x4.CreateScale(hx) * m, col, pick);
                else Add(s, Box, Matrix4x4.CreateScale(2 * hx, 2 * hy, 2 * hz) * m, col, pick);
            }
        }
        void CamArrows(JsonObject cam, long colour, string pick)
        {
            if (cam == null) return;
            var m = PoseM(new JsonArray(cam["p"][0].DeepClone(), cam["p"][1].DeepClone(), cam["p"][2].DeepClone(), cam["q"][0].DeepClone(), cam["q"][1].DeepClone(), cam["q"][2].DeepClone(), cam["q"][3].DeepClone()));
            foreach (var (ax, len) in new[] { (Vector3.UnitZ, 0.10f), (Vector3.UnitX, 0.04f) })
                foreach (var it in ArrowItems(m, ax, len, Hex(colour), pick)) { it.NoPov = true; s.Opaque.Add(it); }
        }
        Parts(gs["handle"] as JsonArray, Hex(hit ? 0xe62828 : sel && part == null ? 0xdfbf55 : 0x96969e, 0.7f), id);
        if (!(gs["handle"] is JsonArray ha && ha.Count > 0)) Add(s, Sphere, Matrix4x4.CreateScale(0.02f) * world, Hex(sel && part == null ? 0xdfbf55 : 0x96969e, 0.7f), id);
        Parts(gs["sim"] as JsonArray, Hex(hit ? 0xe62828 : sel && part == "sim" ? 0xdfbf55 : 0x5791db, 0.55f), id + "#sim");
        CamArrows(gs["sim_cam"] as JsonObject, sel && part == "sim" ? 0xdfbf55 : 0x5791db, id + "#sim");
        if (gs["real"] is JsonArray ra)
        {
            Parts(ra, Hex(sel && part == "real" ? 0xdfbf55 : 0xd98a45, 0.55f), id + "#real");
            CamArrows(gs["real_cam"] as JsonObject, sel && part == "real" ? 0xdfbf55 : 0xd98a45, id + "#real");
        }
    }

    public static void Axes(RenderScene s, Matrix4x4 m, float len)
    {
        var o = Vector3.Transform(Vector3.Zero, m);
        s.Lines.Add(new LineBatch { Pts = Seg(o, Vector3.Transform(Vector3.UnitX * len, m)), Color = Hex(0xff5050), NoPov = true });
        s.Lines.Add(new LineBatch { Pts = Seg(o, Vector3.Transform(Vector3.UnitY * len, m)), Color = Hex(0x50e050), NoPov = true });
        s.Lines.Add(new LineBatch { Pts = Seg(o, Vector3.Transform(Vector3.UnitZ * len, m)), Color = Hex(0x5090ff), NoPov = true });
    }

    static void Add(RenderScene s, MeshData mesh, Matrix4x4 m, Vector4 col, string pick)
    {
        var it = new DrawItem { Mesh = mesh, Model = m, Color = col, Pick = pick };
        (col.W < 1 ? s.Transparent : s.Opaque).Add(it);
    }

    /// <summary>An arrow (ArrowHelper): shaft + cone, length len along a local axis of m.</summary>
    public static void Arrow(RenderScene s, Matrix4x4 m, Vector3 axis, float len, Vector4 col, string pick, bool lit = true)
    {
        foreach (var it in ArrowItems(m, axis, len, col, pick, lit)) (col.W < 1 ? s.Transparent : s.Opaque).Add(it);
    }

    public static IEnumerable<DrawItem> ArrowItems(Matrix4x4 m, Vector3 axis, float len, Vector4 col, string pick, bool lit = true, float shaftR = 0)
    {
        var rot = AlignZ(axis);
        float head = len * 0.3f, hw = len * 0.09f, r = shaftR > 0 ? shaftR : Math.Max(0.0012f, len * 0.025f);
        yield return new DrawItem { Mesh = Cyl, Model = Matrix4x4.CreateScale(r, r, len - head) * rot * m, Color = col, Pick = pick, Lit = lit };
        yield return new DrawItem { Mesh = Cone, Model = Matrix4x4.CreateScale(hw, hw, head) * Matrix4x4.CreateTranslation(0, 0, len - head) * rot * m, Color = col, Pick = pick, Lit = lit };
    }

    /// <summary>Rotation taking +z to the given axis.</summary>
    public static Matrix4x4 AlignZ(Vector3 axis)
    {
        axis = Vector3.Normalize(axis);
        var d = Vector3.Dot(Vector3.UnitZ, axis);
        if (d > 0.9999f) return Matrix4x4.Identity;
        if (d < -0.9999f) return Matrix4x4.CreateRotationX(MathF.PI);
        var ax = Vector3.Normalize(Vector3.Cross(Vector3.UnitZ, axis));
        return Matrix4x4.CreateFromAxisAngle(ax, MathF.Acos(d));
    }

    static float[] ColliderWire(JsonObject c)
    {
        var p = V3(c["p"]); var h = V3(c["half"]);
        var qa = c["q"] as JsonArray;
        var q = qa != null && qa.Count >= 4 ? new Quaternion((float)N(qa[1]), (float)N(qa[2]), (float)N(qa[3]), (float)N(qa[0])) : Quaternion.Identity;
        var m = Matrix4x4.CreateFromQuaternion(q) * Matrix4x4.CreateTranslation(p);
        var pts = new List<float>();
        void L(Vector3 a, Vector3 b) { a = Vector3.Transform(a, m); b = Vector3.Transform(b, m); pts.AddRange(new[] { a.X, a.Y, a.Z, b.X, b.Y, b.Z }); }
        if (c["shape"]?.ToString() == "sphere")
        {
            float r = Math.Max(h.X, Math.Max(h.Y, h.Z));
            for (int ax = 0; ax < 3; ax++)
                for (int i = 0; i < 32; i++)
                {
                    Vector3 P(int k) { double a = k * Math.PI / 16; float u = (float)(r * Math.Cos(a)), v = (float)(r * Math.Sin(a)); return ax == 0 ? new(0, u, v) : ax == 1 ? new(u, 0, v) : new(u, v, 0); }
                    L(P(i), P(i + 1));
                }
        }
        else
        {
            var cs = new List<Vector3>();
            for (int i = 0; i < 8; i++) cs.Add(new Vector3((i & 1) == 0 ? -h.X : h.X, (i & 2) == 0 ? -h.Y : h.Y, (i & 4) == 0 ? -h.Z : h.Z));
            for (int i = 0; i < 8; i++) foreach (var bit in new[] { 1, 2, 4 }) if ((i & bit) == 0) L(cs[i], cs[i | bit]);
        }
        return pts.ToArray();
    }

    public static float[] Seg(Vector3 a, Vector3 b) => new[] { a.X, a.Y, a.Z, b.X, b.Y, b.Z };

    static float[] Dashed(Vector3 a, Vector3 b, float dash, float gap)
    {
        var d = b - a; float len = d.Length();
        if (len < 1e-6f) return Array.Empty<float>();
        d /= len;
        var o = new List<float>();
        for (float t = 0; t < len; t += dash + gap)
        {
            var p0 = a + d * t; var p1 = a + d * Math.Min(len, t + dash);
            o.AddRange(new[] { p0.X, p0.Y, p0.Z, p1.X, p1.Y, p1.Z });
        }
        return o.ToArray();
    }
}
