using System.Text.Json.Nodes;
using ArcsSim.MathUtil;
using ArcsSim.Path;

namespace ArcsSim.Runtime;

/// <summary>
/// Opening motion-point documents (file_manage.parse_project_doc / normalize_point_list,
/// waypoints.load_from_motion_points) and CineRobo paths (cinerobo_import.py).
///
/// A document with "points" and no editor "waypoints" (an Export, a raw ARCS / pose list such as
/// eight_points.json, a CineRobo file) becomes waypoints: the points tagged is_waypoint (or all of
/// them, when none is tagged), with the points in between fitted into the Bézier handles.
///
/// CineRobo (WaterloggedRobots/CineRobo) documents:
/// - "trajectory": dense camera positions at a fixed delta_t (already timed);
/// - "trajpoints": a few camera positions, no timing (timed here at 0.2 m/s along the hops);
/// - its joint command export: points[].pose are J1-J6 in radians every resampled.interval s.
/// Positions become a waypoint every second of the source timing; the camera aim follows CineRobo's
/// contract (robot = world + (0, camera y at J (0, 0, 90, 0, 90, 0) deg, 0), camera on the flange
/// looking along world +x with +z up at that pose; metadata object_position_world, else
/// camera_forward_world, else the initial rotation). Imported joints keep the file's own joints and
/// times as the spans' samples, so Simulate and Run play them with no IK until a span is edited.
/// </summary>
public sealed partial class Sim
{
    static readonly double[] CineInitialQ = new[] { 0.0, 0.0, 90.0, 0.0, 90.0, 0.0 }.Select(d => d * MathX.Deg).ToArray();
    const double CineKeyS = 1.0, CineTrajpointsMps = 0.2;
    const double PointDefaultSpeed = 0.05, PointDefaultAcc = 0.2;

    /// <summary>'trajectory' / 'trajpoints' / 'joints' for a CineRobo document, else null.</summary>
    public static string CineKind(JsonObject d)
    {
        if (d == null) return null;
        var t = d["type"]?.ToString();
        if ((t == "trajectory" || t == "trajpoints") && d["waypoints"] is JsonArray or JsonObject) return t;
        var units = (d["units"]?.ToString() ?? "").ToLowerInvariant();
        if (d["points"] is JsonArray pts && units.Contains("joint space") && pts.Count > 0 && pts[0] is JsonObject p0 && p0["pose"] != null) return "joints";
        return null;
    }

    /// <summary>The document inside a wrapper ("doc" / "document" / "project"), CineRobo converted.</summary>
    public JsonObject ParseProjectDoc(JsonObject data)
    {
        foreach (var key in new[] { "doc", "document", "project" })
            if (data[key] is JsonObject block && (block["points"] != null || block["waypoints"] != null || block["format"] != null)) { data = block; break; }
        if (CineKind(data) != null) data = CineToDoc(data);
        return data;
    }

    // ---------------------------------------------------------------- CineRobo

    /// <summary>CineRobo's rotation_from_forward_up: local +z forward, +y up.</summary>
    static Quat ForwardUp(Vec3 f, Vec3 u)
    {
        f = f.Normalized();
        if (f.Cross(u).Length < 1e-8) u = Vec3.UnitY;
        u = (u - f * u.Dot(f)).Normalized();
        var x = u.Cross(f);
        var m = new double[3, 3] { { x.X, u.X, f.X }, { x.Y, u.Y, f.Y }, { x.Z, u.Z, f.Z } };
        return Quat.FromMatrix(m).Normalized();
    }

    /// <summary>Flange pose relative to the arm base for joints q.</summary>
    Pose FkBase(double[] q) => ArmBase.Inverse() * Kin.Fk(q);

    static Vec3 V3(JsonNode n, Vec3 def) => Arr(n) is double[] a && a.Length >= 3 ? new Vec3(a[0], a[1], a[2]) : def;

    List<Vec3> CinePositions(JsonObject d)
    {
        var w = d["waypoints"];
        var outp = new List<Vec3>();
        if (w is JsonObject o)
        {
            var xs = Arr(o["x"]) ?? Array.Empty<double>(); var ys = Arr(o["y"]) ?? Array.Empty<double>(); var zs = Arr(o["z"]) ?? Array.Empty<double>();
            for (int i = 0; i < Math.Min(xs.Length, Math.Min(ys.Length, zs.Length)); i++) outp.Add(new Vec3(xs[i], ys[i], zs[i]));
        }
        else if (w is JsonArray a)
        {
            if (a.Count > 0 && a[0] is JsonArray) foreach (var p in a) { if (Arr(p) is double[] v && v.Length >= 3) outp.Add(new Vec3(v[0], v[1], v[2])); }
            else { var f = Arr(a) ?? Array.Empty<double>(); for (int i = 0; i + 2 < f.Length; i += 3) outp.Add(new Vec3(f[i], f[i + 1], f[i + 2])); }
        }
        return outp;
    }

    static List<int> CineKeyIndices(IList<double> times)
    {
        var keys = new List<int> { 0 };
        for (int i = 1; i < times.Count - 1; i++) if (times[i] - times[keys[^1]] >= CineKeyS - 1e-9) keys.Add(i);
        if (times.Count > 1)
        {
            if (keys.Count > 1 && times[^1] - times[keys[^1]] < 0.35 * CineKeyS) keys[^1] = times.Count - 1;
            else keys.Add(times.Count - 1);
        }
        return keys;
    }

    JsonArray CineCartesian(JsonObject d, string k)
    {
        var meta = d["metadata"] as JsonObject ?? new JsonObject();
        var pos = CinePositions(d);
        if (pos.Count < 2) throw new InvalidOperationException($"CineRobo {k}: needs at least 2 points");
        var times = new double[pos.Count];
        List<int> keys;
        if (k == "trajectory")
        {
            double dt = Num(d["delta_t"]) ?? 0;
            if (dt <= 0) throw new InvalidOperationException("CineRobo trajectory: delta_t missing");
            for (int i = 0; i < pos.Count; i++) times[i] = i * dt;
            keys = CineKeyIndices(times);
        }
        else
        {
            for (int i = 1; i < pos.Count; i++) times[i] = times[i - 1] + (pos[i] - pos[i - 1]).Length / CineTrajpointsMps;
            keys = Enumerable.Range(0, pos.Count).ToList();
        }
        // frame: world origin in robot coordinates, camera-from-tip rotation
        var tip0 = FkBase(CineInitialQ);
        var camR0 = ForwardUp(Vec3.UnitX, Vec3.UnitZ);
        var tipFromCam = tip0.Q.Inverse() * camR0;
        var origin = new Vec3(0, tip0.P.Y, 0);
        Vec3? target = Arr(meta["object_position_world"]) is double[] tg && tg.Length >= 3 ? new Vec3(tg[0], tg[1], tg[2]) : null;
        var up = V3(meta["camera_up_world"], Vec3.UnitZ);
        Vec3? fixedF = Arr(meta["camera_forward_world"]) is double[] ff && ff.Length >= 3 ? new Vec3(ff[0], ff[1], ff[2]) : null;
        string mode = meta["view_mode"]?.ToString() ?? (target != null ? "point" : fixedF != null ? "direction" : "free");
        var keyset = keys.ToHashSet();
        var outp = new JsonArray();
        for (int i = 0; i < pos.Count; i++)
        {
            var p = pos[i];
            Quat tipR;
            if (mode == "point" && target is Vec3 tv && (tv - p).Length > 1e-6) tipR = ForwardUp(tv - p, up) * tipFromCam.Inverse();
            else if (mode == "direction") tipR = ForwardUp(fixedF ?? Vec3.UnitX, up) * tipFromCam.Inverse();
            else tipR = tip0.Q;
            var ee = ArmBase * new Pose(p + origin, tipR);
            var c = CursorFromEe(ee);
            outp.Add(new JsonObject
            {
                ["name"] = $"p{i:000}", ["pos"] = c.P.ToJson(), ["wxyz"] = c.Q.ToJson(),
                ["t"] = Math.Round(times[i], 6), ["is_waypoint"] = keyset.Contains(i),
            });
        }
        return outp;
    }

    static JsonArray CineJoints(JsonObject d)
    {
        var pts = (d["points"] as JsonArray ?? new JsonArray()).OfType<JsonObject>().ToList();
        double dt = Num(d["resampled"]?["interval"]) ?? 0;
        if (dt <= 0) { double lap = Num(d["estimated_seconds_per_lap"]) ?? 0; dt = lap > 0 ? lap / Math.Max(1, pts.Count - 1) : 0.01; }
        var times = Enumerable.Range(0, pts.Count).Select(i => i * dt).ToList();
        var keys = CineKeyIndices(times).ToHashSet();
        var outp = new JsonArray();
        for (int i = 0; i < pts.Count; i++)
        {
            var q = (Arr(pts[i]["pose"] ?? pts[i]["joints"]) ?? new double[6]).Take(6).ToArray();
            outp.Add(new JsonObject
            {
                ["name"] = pts[i]["name"]?.ToString() ?? $"p{i:000}", ["joints"] = new JsonArray(q.Select(v => (JsonNode)v).ToArray()),
                ["t"] = Math.Round(times[i], 6), ["is_waypoint"] = keys.Contains(i),
            });
        }
        return outp;
    }

    /// <summary>A motion document (points tagged is_waypoint, with times) from a CineRobo file.</summary>
    public JsonObject CineToDoc(JsonObject d)
    {
        var k = CineKind(d) ?? throw new InvalidOperationException("not a CineRobo document");
        var pts = k == "joints" ? CineJoints(d) : CineCartesian(d, k);
        var label = d["metadata"]?["label"]?.ToString() ?? d["name"]?.ToString() ?? k;
        int nWp = pts.Count(p => Truthy(p["is_waypoint"]));
        Log.Info($"CineRobo {k} '{label}': {pts.Count} points -> {nWp} waypoints, {Num(pts[^1]["t"]):0.00} s");
        return new JsonObject { ["points"] = pts, ["total_pts"] = pts.Count, ["cinerobo"] = k, ["title"] = d["title"]?.DeepClone() ?? label };
    }

    // ---------------------------------------------------------------- motion points

    sealed class MotionPoint
    {
        public string Name; public double T; public Vec3? Pos; public Quat? Wxyz; public double[] Q;
        public bool IsWp, ForceFk; public string AddedFrom; public JsonObject TrackObject;
        public Vec3? OutCtrl, InCtrl;
    }

    static double JointMoveDuration(double dq, double v, double a)
    {
        dq = Math.Abs(dq); v = Math.Max(1e-9, v); a = Math.Max(1e-9, a);
        if (dq <= 1e-12) return 0;
        return dq <= v * v / a ? 2 * Math.Sqrt(dq / a) : v / a + dq / v;
    }

    static double[] Six(JsonNode n) => Arr(n) is double[] a && a.Length >= 6 ? a.Take(6).ToArray() : null;

    /// <summary>file_manage.normalize_point_list: positions, joints and times for every point.</summary>
    List<MotionPoint> NormalizePoints(JsonArray raw, double? lap)
    {
        var outp = new List<MotionPoint>();
        double tPrev = 0; double[] qPrev = null; Vec3? posPrev = null;
        int i = 0;
        foreach (var n in raw ?? new JsonArray())
        {
            var p = n as JsonObject ?? new JsonObject();
            var ik = Six(p["ik"]) ?? Six(p["pose"]);
            var joints = Six(p["joints"] ?? p["q"])?.Select(MathX.WrapPi).ToArray();
            Vec3? pos = Arr(p["pos"]) is double[] pa && pa.Length >= 3 ? new Vec3(pa[0], pa[1], pa[2]) : null;
            Quat? wxyz = Arr(p["wxyz"]) is double[] wa && wa.Length >= 4 ? Quat.From(wa) : null;
            double[] q = null;
            if (pos == null && ik != null) { var c = CursorFromEe(WorldFromAubo(ik)); pos = c.P; wxyz ??= c.Q; }
            if (pos == null && joints != null) { var c = CursorFromEe(Kin.Fk(joints)); pos = c.P; wxyz ??= c.Q; q = joints; }
            q ??= joints;
            double? t = Num(p["t"] ?? p["time"]);
            if (t == null && Num(p["dur"] ?? p["duration"]) is double dur) t = tPrev + Math.Max(0, dur);
            if (t == null)
            {
                double speed = Num(p["speed"]) ?? PointDefaultSpeed, acc = Num(p["acc"]) ?? PointDefaultAcc, dt = 0;
                if (q != null && qPrev != null) dt = JointMoveDuration(MathX.MaxAbsDiff(q, qPrev), speed, acc);
                else if (pos is Vec3 pv && posPrev is Vec3 pp) dt = (pv - pp).Length / Math.Max(1e-9, speed);
                t = tPrev + dt;
            }
            var iw = p["is_waypoint"];
            outp.Add(new MotionPoint
            {
                Name = p["name"]?.ToString() ?? $"p{i:000}", T = t.Value, Pos = pos, Wxyz = wxyz, Q = q,
                IsWp = iw != null && (iw.ToString().Trim().ToLowerInvariant() is "1" or "true" or "yes"),
                ForceFk = Truthy(p["force_fk"]), AddedFrom = p["added_from"]?.ToString(), TrackObject = p["track_object"]?.DeepClone() as JsonObject,
                OutCtrl = Arr(p["out_ctrl_pos"]) is double[] oc && oc.Length >= 3 ? new Vec3(oc[0], oc[1], oc[2]) : null,
                InCtrl = Arr(p["in_ctrl_pos"]) is double[] ic && ic.Length >= 3 ? new Vec3(ic[0], ic[1], ic[2]) : null,
            });
            tPrev = t.Value; if (q != null) qPrev = q; if (pos != null) posPrev = pos;
            i++;
        }
        if (outp.Count > 0 && lap is double L && L > 0)
        {
            if (outp[^1].T > 1e-9) { double s = L / outp[^1].T; foreach (var r in outp) r.T *= s; }
            else if (outp.Count > 1) for (int k = 0; k < outp.Count; k++) outp[k].T = L * k / (outp.Count - 1);
        }
        return outp;
    }

    /// <summary>Bézier handles (out of p0, into p3) fitted by least squares to the points between them
    /// (u = time fraction through the span). Null with fewer than 2 points.</summary>
    static (Vec3, Vec3)? FitSpanCtrls(Vec3 p0, Vec3 p3, List<(double u, Vec3 p)> mids)
    {
        if (mids.Count < 2) return null;
        double a11 = 0, a12 = 0, a22 = 0; var r1 = Vec3.Zero; var r2 = Vec3.Zero;
        foreach (var (u0, p) in mids)
        {
            double u = Math.Clamp(u0, 0, 1), b1 = 3 * (1 - u) * (1 - u) * u, b2 = 3 * (1 - u) * u * u;
            var rhs = p - p0 * Math.Pow(1 - u, 3) - p3 * Math.Pow(u, 3);
            a11 += b1 * b1; a12 += b1 * b2; a22 += b2 * b2; r1 += rhs * b1; r2 += rhs * b2;
        }
        double det = a11 * a22 - a12 * a12;
        if (Math.Abs(det) < 1e-12 * Math.Max(1e-12, a11 * a22)) return null;
        var c1 = (r1 * a22 - r2 * a12) / det; var c2 = (r2 * a11 - r1 * a12) / det;
        if (!double.IsFinite(c1.X + c1.Y + c1.Z + c2.X + c2.Y + c2.Z)) return null;
        return (c1, c2);
    }

    /// <summary>waypoints.load_from_motion_points: waypoints from the tagged points, handles fitted to the rest.</summary>
    void LoadMotionPoints(List<MotionPoint> wps, List<MotionPoint> samples)
    {
        Waypoints = new List<Waypoint>();
        double[] seed = SimQ;
        foreach (var r in wps)
        {
            if (r.Pos is not Vec3 pos) continue;
            var wxyz = r.Wxyz ?? Quat.Identity;
            var q = r.Q;
            if (q == null) { try { q = IkToPose(EeFromCursor(pos, wxyz), seed); } catch { q = null; } }
            q ??= MathX.Copy(seed);
            seed = q;
            Waypoints.Add(new Waypoint
            {
                Pos = pos, Wxyz = wxyz.Normalized(), T = r.T, Q = MathX.Copy(q), Name = r.Name ?? $"Waypoint {Waypoints.Count + 1}",
                AddedAt = DateTimeOffset.UtcNow.ToUnixTimeMilliseconds() / 1000.0, AddedFrom = r.AddedFrom, TrackObject = r.TrackObject, ForceFk = r.ForceFk,
            });
        }
        var built = wps.Where(r => r.Pos != null).ToList();
        var sm = samples.Where(r => r.Pos != null).ToList();
        for (int i = 0; i + 1 < Waypoints.Count; i++)
        {
            var a = built[i]; var b = built[i + 1];
            if (a.OutCtrl != null || b.InCtrl != null)
            {
                Waypoints[i].OutCtrl = a.OutCtrl; Waypoints[i + 1].InCtrl = b.InCtrl;
                PlaceSegmentCtrls(i); continue;
            }
            double t0 = Waypoints[i].T ?? 0, t1 = Waypoints[i + 1].T ?? t0, span = Math.Max(1e-6, t1 - t0);
            var mids = sm.Where(s => t0 < s.T && s.T < t1).Select(s => ((s.T - t0) / span, s.Pos.Value)).ToList();
            if (mids.Count == 0 && sm.Count > 0 && Math.Abs(t1 - t0) < 1e-6)
                mids = sm.Select((s, k) => ((k + 1.0) / (sm.Count + 1), s.Pos.Value)).ToList();
            if (FitSpanCtrls(Waypoints[i].Pos, Waypoints[i + 1].Pos, mids) is (Vec3 c1, Vec3 c2)) { Waypoints[i].OutCtrl = c1; Waypoints[i + 1].InCtrl = c2; }
        }
        for (int i = 0; i < Waypoints.Count; i++) PlaceSegmentCtrls(i);
    }

    /// <summary>Waypoints from a document's "points" (file_manage._apply_arm_points without editor waypoints).</summary>
    void ApplyMotionPoints(JsonObject doc)
    {
        var pts = NormalizePoints(doc["points"] as JsonArray, Num(doc["estimated_seconds_per_lap"]));
        List<MotionPoint> wps, samples;
        if (pts.Any(p => p.IsWp)) { wps = pts.Where(p => p.IsWp).ToList(); samples = pts.Where(p => !p.IsWp).ToList(); }
        else { wps = pts; samples = new List<MotionPoint>(); }   // untagged pose lists: every point is a waypoint
        if (wps.Count == 0 && pts.Count > 0) { wps = pts.Count >= 2 ? new() { pts[0], pts[^1] } : pts.ToList(); samples = pts.Count > 2 ? pts.Skip(1).Take(pts.Count - 2).ToList() : new(); }
        LoadMotionPoints(wps, samples);
        Log.Info($"load doc format={doc["format"]?.ToString() ?? "?"} points={pts.Count} waypoints={Waypoints.Count}");
    }

    // ---------------------------------------------------------------- imported joints

    /// <summary>path_bake.adopt_imported_joints: each span takes the file's joints and times between its
    /// waypoints as its samples (no IK); the times are kept as hand-set frame times.</summary>
    JsonObject AdoptImportedJoints(JsonArray rows)
    {
        var pts = new List<(double t, double[] q)>();
        foreach (var r in (rows ?? new JsonArray()).OfType<JsonObject>())
            if (Arr(r["joints"] ?? r["q"]) is double[] q && q.Length >= Kin.Dof && Num(r["t"]) is double t) pts.Add((t, q.Take(Kin.Dof).ToArray()));
        pts.Sort((a, b) => a.t.CompareTo(b.t));
        for (int k = 1; k < pts.Count; k++)
        {
            var q = pts[k].q; var prev = pts[k - 1].q;
            for (int j = 0; j < q.Length; j++) q[j] = prev[j] + MathX.WrapPi(q[j] - prev[j]);
        }
        SyncSegmentCount();
        var times = pts.Select(p => p.t).ToList();
        int nSpans = 0, nPts = 0;
        for (int i = 0; i < Segments.Count && i + 1 < Waypoints.Count; i++)
        {
            double t0 = Waypoints[i].T ?? 0, t1 = Waypoints[i + 1].T ?? t0;
            var span = pts.Where(p => p.t >= t0 - 1e-6 && p.t <= t1 + 1e-6).ToList();
            if (span.Count < 2) continue;
            var seg = new Segment { Status = "ok", Sig = SegSig(i) };
            double acc = 0; Vec3? prev = null;
            var arc = new List<double>();
            foreach (var (t, q) in span)
            {
                var c = CursorFromEe(Kin.Fk(q));
                if (prev is Vec3 pv) acc += (c.P - pv).Length;
                prev = c.P; arc.Add(acc);
                seg.Samples.Add(new Sample { Pos = c.P, Wxyz = c.Q, T = t, Q = (double[])q.Clone() });
            }
            double total = Math.Max(acc, 1e-9), dur = Math.Max(1e-9, t1 - t0);
            var locks = new List<(double u, double f)>();
            for (int k = 0; k < seg.Samples.Count; k++)
            {
                seg.Samples[k].U = arc[k] / total;
                if (k > 0 && k < seg.Samples.Count - 1) locks.Add((seg.Samples[k].U, Math.Clamp((span[k].t - t0) / dur, 0, 1)));
            }
            seg.Samples[0].T = t0; seg.Samples[^1].T = t1;
            Segments[i] = seg;
            Waypoints[i].SampleLocks = locks;
            Waypoints[i].Q = seg.Samples[0].Q.Select(MathX.WrapPi).ToArray();
            Waypoints[i + 1].Q = seg.Samples[^1].Q.Select(MathX.WrapPi).ToArray();
            Waypoints[i].QDirty = Waypoints[i + 1].QDirty = false;
            nSpans++; nPts += seg.Samples.Count;
        }
        // the locks need the samples' sig to still match (waypoint joints are not in it)
        for (int i = 0; i < Segments.Count; i++) if (Segments[i].Status == "ok") Segments[i].Sig = SegSig(i);
        BakeGeneration++;
        if (nSpans > 0) { AssignSampleTimes(); EvaluateTiming(); }
        Log.Info($"imported joints: {nSpans} spans, {nPts} samples kept as they are (no IK)");
        return new JsonObject { ["spans"] = nSpans, ["samples"] = nPts };
    }
}
