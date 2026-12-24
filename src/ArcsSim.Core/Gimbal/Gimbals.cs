using System.Collections.Concurrent;
using System.Diagnostics;
using System.Text.Json.Nodes;
using ArcsSim.MathUtil;
using ArcsSim.Python;
using ArcsSim.Runtime;

namespace ArcsSim;

/// <summary>
/// Gimbal objects (gimbal.py). A Gimbal is one scene object (kind "gimbal"): its pose is the gimbal's HANDLE (the
/// mount); under it hang the Sim gimbal (blue, posed by the target angles) and the Real gimbal (orange, posed by the
/// angles read). Shape, joint axes and offsets come from a model file (GimbalModel). Angles are joint readings in
/// degrees, J1 / J2 / J3 (saved as yaw / roll / pitch).
///
/// Timeline: every gimbal has a track "gimbal_&lt;id&gt;" in Sim.Tracks with frames {t, yaw, roll, pitch, dir?, live?}.
/// The target follows the track (linear between frames) when the playhead moves, during Simulate and during a run.
/// During a real run the gimbal is driven along the track; before it, while the arm goes to the path start, the gimbal
/// goes to its initial pose. Look At on the Sim gimbal overrides the track and aims the lens at a target.
///
/// All gimbal I/O runs on one "gimbal" thread at 10 Hz; the driver script (user_files/gimbal_scripts/rs4_can.py)
/// stays Python and runs in its own process (script_host.py, gimbal mode). Routes run under Sim.Lock and only queue
/// work; the thread takes Sim.Lock only to read or write the document, never around driver calls.
/// </summary>
public static class Gimbals
{
    public const string TrackPrefix = "gimbal_";
    const string DefaultScript = "rs4_can.py";
    const double PeriodS = 0.1, ReconnectS = 2.0, MaxMoveS = 25.0;
    public static readonly string[] Axes = { "yaw", "roll", "pitch" };
    const int YawTurnsMax = 20;
    public static readonly double[] LimitsDeg = { 360.0 * YawTurnsMax, 360.0 * YawTurnsMax, 360.0 * YawTurnsMax };
    static readonly string[] FrameDirs = { "", "short", "cw", "ccw" };
    const double FrameEps = 1e-4;
    public const string SimCursorTarget = "Sim Arm Cursor", PrimaryTarget = "Primary target";

    static Sim _sim;
    static Thread _thread;
    static readonly ConcurrentDictionary<string, Rt> _rt = new();
    static double Now => Stopwatch.GetTimestamp() / (double)Stopwatch.Frequency;
    static double Wall => DateTimeOffset.UtcNow.ToUnixTimeMilliseconds() / 1000.0;

    // ------------------------------------------------------------ frames
    public sealed class Key
    {
        public double T; public double[] A = new double[3]; public string[] Dir = { "", "", "" }; public bool Live;
        public Key Clone() => new() { T = T, A = (double[])A.Clone(), Dir = (string[])Dir.Clone(), Live = Live };
        public JsonObject ToJson()
        {
            var o = new JsonObject { ["t"] = T, ["yaw"] = A[0], ["roll"] = A[1], ["pitch"] = A[2] };
            if (Dir.Any(d => d != "")) o["dir"] = new JsonArray(Dir.Select(d => (JsonNode)d).ToArray());
            if (Live) o["live"] = true;
            return o;
        }
    }

    sealed class TrackSt
    {
        public double Have, Sign = 1, Cmd, Moved, Settle, T; public double? Last, ErrMin, Ff, FfAt, FfT; public bool Learnt;
    }

    sealed class Rt
    {
        public GimbalDriverHost Driver; public string DriverPath, CfgSig;
        public bool Connected, ReadOk; public double[] Read; public double ReadAt; public int Fails;
        public string ConnErr = "", ReadErr = "", CmdErr = "", LookErr = "";
        public double NextTry;
        public readonly List<(double[] ang, double dur, string[] dir)> Requests = new();
        public bool Running, Follow = true, SimPlay; public double? LastPlay; public double CmdEnd = -1;
        public double[] LastCmd, LiveRead, PrePlay; public double? RestoreUntil;
        public (string sig, List<Key> keys)? RunKeys;
        public TrackSt Track; public double? J1Sign;
        public (double t0, double dur, string goal, List<Key> keys)? JMove;
        public double? StartHold; public bool PreRun;
        public (double[] ang, string[] dir, double dur, double at)? InitialReq;
        public (Vec3 p, Quat q)? MountLast; public double MountMovedAt;
        public double J3Busy; public (double t, double sent)? J3Ff;
        public string RunDrive; public JsonObject RunLog;
        public bool AdoptRead, CalibReq; public double? SnapUntil; public JsonObject Calib;
        public double[] IkErr;
        public Pose? RealRoot;
        public HashSet<string> Has = new();
    }

    static Rt RtFor(string oid) => _rt.GetOrAdd(oid, _ => new Rt());

    static double F(JsonNode n, double def = 0)
    {
        var v = Sim.Num(n);
        return v is double d && double.IsFinite(d) ? d : def;
    }

    public static double[] ClampAngles(double[] a)
    {
        var o = new double[3];
        for (int i = 0; i < 3; i++) o[i] = Math.Clamp(a != null && i < a.Length && double.IsFinite(a[i]) ? a[i] : 0, -LimitsDeg[i], LimitsDeg[i]);
        return o;
    }

    static JsonArray J(double[] a) => new(a.Select(v => (JsonNode)v).ToArray());

    // ------------------------------------------------------------ document data
    public static JsonObject DefaultCfg() => new()
    {
        ["drive"] = true, ["script"] = "", ["model"] = "", ["interface"] = "canalystii", ["channel"] = 0, ["bitrate"] = 1000000, ["move_s"] = 2.0,
    };

    /// <summary>The saved part of a gimbal: settings, target angles, Look At and the Sim gimbal's collider.</summary>
    public static JsonObject CleanGimbal(JsonNode rec)
    {
        var r = rec as JsonObject ?? new JsonObject();
        var src = r["cfg"] as JsonObject ?? new JsonObject();
        var cfg = new JsonObject
        {
            ["drive"] = src["drive"] is JsonNode d ? Sim.Truthy(d) : true,
            ["script"] = src["script"]?.ToString() ?? "",
            ["model"] = src["model"]?.ToString() ?? "",
            ["interface"] = src["interface"]?.ToString() is { Length: > 0 } it ? it : "canalystii",
            ["channel"] = (int)F(src["channel"], 0),
            ["bitrate"] = (int)F(src["bitrate"], 1000000),
            ["move_s"] = Math.Clamp(F(src["move_s"], 2.0), 0.1, MaxMoveS),
        };
        var o = new JsonObject { ["cfg"] = cfg, ["target"] = J(ClampAngles(Sim.Arr(r["target"]))), ["look"] = CleanLook(r["look"]) };
        if (r["collider"] is JsonObject c)
            o["collider"] = new JsonObject { ["added"] = true, ["enabled"] = c["enabled"] is JsonNode e ? Sim.Truthy(e) : true, ["stop"] = Sim.Truthy(c["stop"]), ["margin"] = Math.Max(0, F(c["margin"])) };
        return o;
    }

    static JsonObject CleanLook(JsonNode rec)
    {
        var r = rec as JsonObject ?? new JsonObject();
        return new JsonObject { ["added"] = Sim.Truthy(r["added"]), ["on"] = r["on"] is JsonNode on ? Sim.Truthy(on) : true, ["target"] = (r["target"]?.ToString() ?? "").Trim() };
    }

    static JsonObject G(JsonObject obj)
    {
        if (obj["gimbal"] is not JsonObject g) obj["gimbal"] = g = CleanGimbal(null);
        return g;
    }
    static double[] Target(JsonObject obj) => ClampAngles(Sim.Arr(G(obj)["target"]));
    static void SetTarget(JsonObject obj, double[] a) => G(obj)["target"] = J(ClampAngles(a));

    static IEnumerable<JsonObject> GimbalObjects() => ((_sim ??= Sim.I)?.Objects ?? new List<JsonObject>()).Where(o => o["kind"]?.ToString() == "gimbal");
    static JsonObject Find(string oid) => GimbalObjects().FirstOrDefault(o => o["id"]?.ToString() == oid);

    public static (GimbalModel model, string err) ModelOf(JsonObject obj)
    {
        var (m, e, _) = GimbalModel.Load((G(obj)["cfg"] as JsonObject)?["model"]?.ToString());
        return (m, e);
    }

    public static string TrackId(string oid) => TrackPrefix + oid;
    static string NumberedName(int i) => i <= 0 ? "Gimbal" : "Gimbal " + i;
    static string TrackName(JsonObject obj)
    {
        var ids = GimbalObjects().Select(o => o["id"].ToString()).ToList();
        int i = ids.IndexOf(obj["id"].ToString());
        return NumberedName(i < 0 ? ids.Count : i);
    }

    /// <summary>One track per gimbal object (frames kept), orphans dropped.</summary>
    public static void SyncTracks(Sim sim)
    {
        _sim ??= sim;
        var objs = GimbalObjects().ToDictionary(o => o["id"].ToString());
        var keep = new JsonArray(); var seen = new HashSet<string>();
        foreach (var n in sim.Tracks.ToList())
        {
            if (n is JsonObject tr && tr["id"]?.ToString() is string tid && tid.StartsWith(TrackPrefix))
            {
                var oid = tid[TrackPrefix.Length..];
                if (!objs.ContainsKey(oid) || !seen.Add(oid)) continue;
                tr["name"] = TrackName(objs[oid]); tr["gimbal"] = true;
                tr["keys"] = KeysJson(CleanKeys(tr["keys"] as JsonArray));
            }
            keep.Add(n?.DeepClone());
        }
        foreach (var (oid, obj) in objs)
            if (!seen.Contains(oid)) keep.Add(new JsonObject { ["id"] = TrackId(oid), ["name"] = TrackName(obj), ["gimbal"] = true, ["keys"] = new JsonArray() });
        sim.Tracks = keep;
    }

    static JsonArray KeysJson(IEnumerable<Key> keys) => new(keys.Select(k => (JsonNode)k.ToJson()).ToArray());

    public static double UnwrapYaw(double yaw, double? reff) => reff is double r ? r + Mod(yaw - r + 180, 360) - 180 : yaw;
    static double Mod(double a, double m) { a %= m; return a < 0 ? a + m : a; }
    static double Wrap(double a) => Mod(a + 180, 360) - 180;

    static string[] CleanDirs(JsonNode d)
    {
        var a = (d as JsonArray)?.Select(x => x?.ToString() ?? "").ToList() ?? new List<string>();
        while (a.Count < 3) a.Add("");
        return a.Take(3).Select(x => FrameDirs.Contains(x) ? x : "").ToArray();
    }

    public static List<Key> CleanKeys(JsonArray keys)
    {
        var rows = (keys ?? new JsonArray()).OfType<JsonObject>().Where(k => k["t"] != null).OrderBy(k => F(k["t"])).ToList();
        var o = new List<Key>(); double turns = 0;
        foreach (var k in rows)
        {
            turns += 360.0 * Math.Round(F(k["spin"]));   // older files: extra J1 turns into this frame
            var a = ClampAngles(new[] { F(k["yaw"]) + turns, F(k["roll"]), F(k["pitch"]) });
            o.Add(new Key { T = Math.Max(0, F(k["t"])), A = a, Dir = CleanDirs(k["dir"]), Live = Sim.Truthy(k["live"]) });
        }
        return o;
    }

    static List<Key> SortKeys(IEnumerable<Key> keys) => keys.OrderBy(k => k.T).Select(k => { var c = k.Clone(); c.A = ClampAngles(c.A); c.T = Math.Max(0, c.T); return c; }).ToList();

    /// <summary>Does a rising reading of joint i turn it anticlockwise as seen along the model's view for it?</summary>
    static bool RisingIsCcw(GimbalModel m, int i)
    {
        var j = m.Joints.FirstOrDefault(x => x.Sdk == Axes[i]) ?? m.Joints[Math.Min(i, m.Joints.Count - 1)];
        return j.Axis.Dot(-j.View) * j.Sign > 0;
    }

    /// <summary>The value equal to v (mod 360) reached from prev turning way d.</summary>
    static double TurnTo(double v, double prev, string d, bool risingCcw)
    {
        if (d == "short") return prev + Mod(v - prev + 180, 360) - 180;
        if (d is "cw" or "ccw")
        {
            double up = Mod(v - prev, 360);
            if (up < 1e-6 || up > 360 - 1e-6) return prev;
            return (d == "ccw") == risingCcw ? prev + up : prev - (360 - up);
        }
        return v;
    }

    /// <summary>Frames with their directions applied: a tagged joint takes the turn its direction gives from the frame
    /// before; an untagged one keeps its step from the frame before.</summary>
    static List<Key> ResolveKeys(JsonObject obj, List<Key> keys)
    {
        var m = obj != null ? ModelOf(obj).model : null;
        var rising = Enumerable.Range(0, 3).Select(i => m == null || RisingIsCcw(m, i)).ToArray();
        var o = new List<Key>(); Key prevOld = null;
        foreach (var k in keys)
        {
            var n = k.Clone();
            if (o.Count > 0)
                for (int i = 0; i < 3; i++)
                    n.A[i] = k.Dir[i] != "" ? TurnTo(k.A[i], o[^1].A[i], k.Dir[i], rising[i]) : k.A[i] + (o[^1].A[i] - prevOld.A[i]);
            prevOld = k; o.Add(n);
        }
        return o;
    }

    static JsonObject TrackObj(string oid, bool create = false)
    {
        var tid = TrackId(oid);
        var tr = _sim.Tracks.OfType<JsonObject>().FirstOrDefault(t => t["id"]?.ToString() == tid);
        if (tr != null || !create) return tr;
        var obj = Find(oid);
        tr = new JsonObject { ["id"] = tid, ["name"] = obj != null ? TrackName(obj) : "Gimbal", ["gimbal"] = true, ["keys"] = new JsonArray() };
        _sim.Tracks.Add(tr);
        return tr;
    }

    static void SetKeys(string oid, JsonObject tr, List<Key> keys) => tr["keys"] = KeysJson(SortKeys(ResolveKeys(Find(oid), SortKeys(keys))));

    public static List<Key> StoredKeys(string oid) => CleanKeys(TrackObj(oid)?["keys"] as JsonArray);

    static string KeysSig(List<Key> keys) => string.Join(";", keys.Select(k => $"{k.T:F4},{k.A[0]:F3},{k.A[1]:F3},{k.A[2]:F3},{k.Live},{string.Join("/", k.Dir)}"));

    /// <summary>The frames as played: a live frame ("real pose at run") takes the reading at the start of the run, or
    /// outside a run the angles that point the camera along world +x, level, from the Sim mount; during a run the
    /// frames after a live frame move with it.</summary>
    public static List<Key> KeysFor(string oid)
    {
        var keys = StoredKeys(oid);
        if (!keys.Any(k => k.Live)) return keys;
        var rt = RtFor(oid);
        var sig = KeysSig(keys);
        if (rt.RunKeys is var (s, rk) && s == sig) return rk.Select(k => k.Clone()).ToList();
        var obj = Find(oid);
        var read = rt.LiveRead;
        var o = new List<Key>(); double[] prev = null; var shift = new double[3];
        foreach (var k0 in keys)
        {
            var k = k0.Clone();
            if (k.Live)
            {
                var near = prev ?? (double[])k.A.Clone();
                var sim = obj != null ? LiveSim(obj, prev, k.T) : null;
                if (sim != null) sim = sim.Select((v, i) => UnwrapYaw(v, near[i])).ToArray();
                var src = read ?? sim;
                if (src != null)
                {
                    var a = src.Select((v, i) => UnwrapYaw(v, near[i])).ToArray();
                    shift = read != null && sim != null ? a.Select((v, i) => v - sim[i]).ToArray() : new double[3];
                    k.A = a;
                }
            }
            else if (shift.Any(v => v != 0)) for (int i = 0; i < 3; i++) k.A[i] += shift[i];
            o.Add(k); prev = (double[])k.A.Clone();
        }
        if (read != null) rt.RunKeys = (sig, o.Select(k => k.Clone()).ToList());
        return o;
    }

    static readonly Dictionary<string, double[]> _liveCache = new();

    /// <summary>The Sim Arm Cursor's rotation at path time t (from the bake's samples, else the waypoints).</summary>
    static Quat? CursorWxyzAt(double t)
    {
        var pts = _sim.Segments.SelectMany(s => s.Samples).Where(x => x.T != null).Select(x => (t: x.T.Value, q: x.Wxyz)).ToList();
        if (pts.Count < 2) pts = _sim.Waypoints.Select(w => (t: w.T ?? 0, q: w.Wxyz)).ToList();
        if (pts.Count == 0) return null;
        pts.Sort((a, b) => a.t.CompareTo(b.t));
        if (t <= pts[0].t) return pts[0].q;
        for (int i = 1; i < pts.Count; i++)
            if (t <= pts[i].t) return pts[i].t - pts[i - 1].t < 1e-9 ? pts[i - 1].q : Quat.Slerp(pts[i - 1].q, pts[i].q, (t - pts[i - 1].t) / (pts[i].t - pts[i - 1].t));
        return pts[^1].q;
    }

    /// <summary>The Sim mount's rotation when the path is at time t: on the Sim Arm Cursor it turns with the cursor.</summary>
    static Quat MountWxyzAt(JsonObject obj, double? t)
    {
        var pid = obj["parent_id"]?.ToString() ?? "";
        if (t is double tt && (pid == "sim" || pid.StartsWith("sim_cursor")) && obj["local_wxyz"] != null && CursorWxyzAt(tt) is Quat cq)
            return (cq * Quat.From(Sim.Arr(obj["local_wxyz"]))).Normalized();
        return Quat.From(Sim.Arr(obj["wxyz"]));
    }

    /// <summary>Joint angles that turn the camera along world +x, level, with the handle where the Sim mount is at t.</summary>
    static double[] LiveSim(JsonObject obj, double[] prev, double t)
    {
        var (m, _) = ModelOf(obj);
        var mq = MountWxyzAt(obj, t);
        var key = $"{obj["id"]}|{mq.W:F4},{mq.X:F4},{mq.Y:F4},{mq.Z:F4}|{m.GetHashCode()}";
        lock (_liveCache)
        {
            if (_liveCache.TryGetValue(key, out var hit)) return (double[])hit.Clone();
            var seed = prev ?? Target(obj);
            double[] r;
            try { r = m.Ik(mq, GimbalModel.WorldQ(0, 0, 0), seed).angles; }
            catch (Exception e) { Log.Info("live frame pose failed: " + e.Message); r = (double[])seed.Clone(); }
            if (_liveCache.Count > 64) _liveCache.Clear();
            _liveCache[key] = r;
            return (double[])r.Clone();
        }
    }

    /// <summary>Track value at time t: linear between frames, held before / after.</summary>
    public static double[] AnglesAt(List<Key> keys, double t)
    {
        if (keys == null || keys.Count == 0) return null;
        if (t <= keys[0].T) return (double[])keys[0].A.Clone();
        for (int i = 1; i < keys.Count; i++)
        {
            var a = keys[i - 1]; var b = keys[i];
            if (t <= b.T)
            {
                double span = b.T - a.T, u = span <= 1e-9 ? 1 : (t - a.T) / span;
                return Enumerable.Range(0, 3).Select(j => a.A[j] + (b.A[j] - a.A[j]) * u).ToArray();
            }
        }
        return (double[])keys[^1].A.Clone();
    }

    static void NoteKeysChanged(string oid)
    {
        _speed.Remove(TrackId(oid));
        RtFor(oid).Follow = true;
        _sim.Version++;
    }

    /// <summary>A frame at t with the given (or the target) angles; replaces one at t. reading: angles are a reading
    /// (each joint nearest the track there). live: a "real pose at run" frame.</summary>
    public static bool InsertFrame(string oid, double t, double[] angles = null, bool reading = false, bool live = false)
    {
        var obj = Find(oid); if (obj == null) return false;
        if (angles != null && reading)
        {
            var here = AnglesAt(KeysFor(oid), t) ?? Target(obj);
            angles = angles.Take(3).Select((a, i) => UnwrapYaw(a, here[i])).ToArray();
        }
        var ang = ClampAngles(angles ?? Target(obj));
        SetTarget(obj, ang);
        t = Math.Max(0, t);
        var tr = TrackObj(oid, true);
        var old = CleanKeys(tr["keys"] as JsonArray);
        var was = old.FirstOrDefault(k => Math.Abs(k.T - t) <= FrameEps);
        var keys = old.Where(k => Math.Abs(k.T - t) > FrameEps).ToList();
        keys.Add(new Key { T = t, A = ang, Dir = was?.Dir ?? new[] { "", "", "" }, Live = live });
        SetKeys(oid, tr, keys);
        NoteKeysChanged(oid);
        return true;
    }

    static int FrameIndex(List<Key> keys, JsonNode index, JsonNode t)
    {
        if (index != null) return (int)F(index, -1);
        if (t != null) { double tt = F(t); return keys.FindIndex(k => Math.Abs(k.T - tt) <= FrameEps); }
        return -1;
    }

    static string[] MergeDirs(string[] cur, JsonNode dirs)
    {
        var n = (dirs as JsonArray)?.ToList() ?? new List<JsonNode>();
        return Enumerable.Range(0, 3).Select(i => i < n.Count && n[i] != null ? (FrameDirs.Contains(n[i].ToString()) ? n[i].ToString() : "") : cur[i]).ToArray();
    }

    public static bool SetFrameDir(string oid, JsonNode dirs, JsonNode index, JsonNode t)
    {
        var tr = TrackObj(oid); if (tr == null) return false;
        var keys = CleanKeys(tr["keys"] as JsonArray);
        int i = FrameIndex(keys, index, t);
        if (i < 0 || i >= keys.Count) return false;
        keys[i].Dir = MergeDirs(keys[i].Dir, dirs);
        SetKeys(oid, tr, keys); NoteKeysChanged(oid);
        return true;
    }

    /// <summary>The timeline's Edit window: one frame's time, angles, directions and type (null keeps each).</summary>
    public static bool EditFrame(string oid, JsonNode index, JsonNode t, JsonNode angles, JsonNode dirs, JsonNode live)
    {
        var tr = TrackObj(oid); if (tr == null) return false;
        var keys = CleanKeys(tr["keys"] as JsonArray);
        int i = (int)F(index, -1);
        if (i < 0 || i >= keys.Count) return false;
        var k = keys[i].Clone();
        if (t != null) k.T = Math.Max(0, F(t));
        if (angles is JsonArray an) for (int j = 0; j < 3 && j < an.Count; j++) if (an[j] != null) k.A[j] = F(an[j], k.A[j]);
        k.A = ClampAngles(k.A);
        if (dirs != null) k.Dir = MergeDirs(k.Dir, dirs);
        if (live != null) k.Live = Sim.Truthy(live);
        var rest = keys.Where((x, j) => j != i && Math.Abs(x.T - k.T) > FrameEps).ToList();
        rest.Add(k);
        SetKeys(oid, tr, rest); NoteKeysChanged(oid);
        return true;
    }

    /// <summary>The timeline's Paste: frames [{t, yaw, roll, pitch, dir?}] (absolute times), each replacing one at its time.</summary>
    public static bool PasteFrames(string oid, JsonArray frames)
    {
        var rows = CleanKeys(frames);
        if (rows.Count == 0) return false;
        var tr = TrackObj(oid, true);
        var keys = CleanKeys(tr["keys"] as JsonArray).Where(k => rows.All(r => Math.Abs(k.T - r.T) > FrameEps)).ToList();
        SetKeys(oid, tr, keys.Concat(rows).ToList()); NoteKeysChanged(oid);
        return true;
    }

    public static bool DeleteFrame(string oid, JsonNode t, JsonNode index, JsonNode ts)
    {
        var tr = TrackObj(oid); if (tr == null) return false;
        var keys = CleanKeys(tr["keys"] as JsonArray); int n = keys.Count;
        if (index != null) { int i = (int)F(index, -1); keys = keys.Where((_, j) => j != i).ToList(); }
        else if (ts is JsonArray tsa) { var gone = tsa.Select(x => F(x)).ToList(); keys = keys.Where(k => gone.All(g => Math.Abs(k.T - g) > FrameEps)).ToList(); }
        else if (t != null) { double tt = F(t); keys = keys.Where(k => Math.Abs(k.T - tt) > FrameEps).ToList(); }
        SetKeys(oid, tr, keys); NoteKeysChanged(oid);
        return keys.Count != n;
    }

    /// <summary>Retime frames (the timeline's drag): moves [{t0, t}]; a frame left where a moved one lands is replaced.</summary>
    public static bool MoveFrames(string oid, JsonArray moves)
    {
        var tr = TrackObj(oid); if (tr == null) return false;
        var keys = CleanKeys(tr["keys"] as JsonArray);
        var moved = new List<Key>(); var to = new List<double>();
        foreach (var mv in (moves ?? new JsonArray()).OfType<JsonObject>())
        {
            double t0 = F(mv["t0"], -1), t1 = Math.Max(0, F(mv["t"]));
            var k = keys.FirstOrDefault(x => Math.Abs(x.T - t0) <= FrameEps && !moved.Contains(x));
            if (k == null) continue;
            moved.Add(k); to.Add(t1);
        }
        if (moved.Count == 0) return true;
        var stay = keys.Where(k => !moved.Contains(k) && to.All(t1 => Math.Abs(k.T - t1) > FrameEps)).ToList();
        for (int i = 0; i < moved.Count; i++) { var c = moved[i].Clone(); c.T = to[i]; stay.Add(c); }
        SetKeys(oid, tr, stay); NoteKeysChanged(oid);
        return true;
    }

    /// <summary>Undo / redo / file load: the target follows the restored frames.</summary>
    public static void AfterRestore(Sim sim)
    {
        _sim ??= sim;
        SyncTracks(sim);
        _speed.Clear();
        foreach (var o in GimbalObjects()) { Ensure(sim, o); RtFor(o["id"].ToString()).Follow = true; }
    }

    // ------------------------------------------------------------ speed check (with each bake)
    const double MinSegmentS = 0.1, TrackMaxDps = 180.0;
    static readonly Dictionary<string, JsonObject> _speed = new();

    /// <summary>Every segment between frames, each joint's speed against the model's max_dps (J1 also against the run
    /// drive's own cap). Called by the bake.</summary>
    public static void SpeedCheck()
    {
        var live = new HashSet<string>();
        foreach (var obj in GimbalObjects())
        {
            var oid = obj["id"].ToString(); var keys = KeysFor(oid); var (m, _) = ModelOf(obj);
            var limits = Axes.ToDictionary(a => a, a => m.Joints.FirstOrDefault(j => j.Sdk == a)?.MaxDps ?? 360.0);
            var names = Axes.Select(a => m.Joints.FirstOrDefault(j => j.Sdk == a)?.Name ?? a).ToArray();
            limits["yaw"] = Math.Min(limits["yaw"], TrackMaxDps);
            var segs = new JsonArray(); int over = 0;
            for (int i = 1; i < keys.Count; i++)
            {
                var a = keys[i - 1]; var b = keys[i]; double dt = b.T - a.T;
                var rows = new List<JsonObject>();
                for (int j = 0; j < 3; j++)
                {
                    double d = Math.Abs(b.A[j] - a.A[j]);
                    double dps = dt > 1e-9 ? d / dt : d < 1e-6 ? 0 : double.PositiveInfinity;
                    double mx = limits[Axes[j]];
                    rows.Add(new JsonObject { ["joint"] = names[j], ["dps"] = double.IsFinite(dps) ? Math.Round(dps, 1) : 1e9, ["max"] = mx, ["over"] = dps > mx + 1e-6 });
                }
                bool shortSeg = dt > 0 && dt < MinSegmentS && rows.Any(r => F(r["dps"]) > 0);
                var worst = rows.OrderByDescending(r => F(r["dps"]) / Math.Max(1e-9, F(r["max"]))).First();
                bool o = rows.Any(r => Sim.Truthy(r["over"])) || shortSeg; if (o) over++;
                segs.Add(new JsonObject { ["t0"] = a.T, ["t1"] = b.T, ["joints"] = new JsonArray(rows.Select(r => (JsonNode)r).ToArray()), ["over"] = o, ["short"] = shortSeg, ["worst"] = worst.DeepClone() });
            }
            var tid = TrackId(oid); live.Add(tid);
            _speed[tid] = new JsonObject { ["segments"] = segs, ["over"] = over, ["time"] = Wall, ["name"] = obj["name"]?.DeepClone() ?? oid };
        }
        foreach (var k in _speed.Keys.Where(k => !live.Contains(k)).ToList()) _speed.Remove(k);
    }

    /// <summary>Every gimbal track with frames to play has been checked by a bake since it last changed.</summary>
    public static bool TracksBaked() => _sim == null || GimbalObjects().All(o => KeysFor(o["id"].ToString()).Count < 2 || _speed.ContainsKey(TrackId(o["id"].ToString())));
    /// <summary>Baked and no segment too fast: what Upload / Run need.</summary>
    public static bool TracksOk() => TracksBaked() && !_speed.Values.Any(r => F(r["over"]) > 0);
    public static JsonObject SpeedStatus() => new(_speed.Select(kv => KeyValuePair.Create(kv.Key, (JsonNode)kv.Value.DeepClone())));

    /// <summary>One line for the bake hint, or "".</summary>
    public static string SpeedSummary()
    {
        if (_sim == null || !GimbalObjects().Any()) return "";
        if (!TracksBaked()) return "gimbal frames not baked: bake";
        var bad = _speed.Values.SelectMany(r => (r["segments"] as JsonArray).OfType<JsonObject>().Where(s => Sim.Truthy(s["over"])).Select(s => (name: r["name"]?.ToString(), s))).ToList();
        if (bad.Count == 0) return "";
        var (name, s) = bad[0]; var w = s["worst"] as JsonObject;
        string why = Sim.Truthy(s["short"]) && !Sim.Truthy(w["over"]) ? $"shorter than {MinSegmentS:0.0} s" : $"{w["joint"]} {F(w["dps"]):0}°/s > {F(w["max"]):0}°/s";
        return $"gimbal too fast: {bad.Count} segment{(bad.Count == 1 ? "" : "s")} ({name} {F(s["t0"]):0.00}–{F(s["t1"]):0.00}s: {why})";
    }

    /// <summary>Gimbal rows for the native timeline: frames and segments (red when too fast).</summary>
    public static JsonArray TimelineRows()
    {
        var o = new JsonArray();
        if (_sim == null) return o;
        foreach (var obj in GimbalObjects())
        {
            var oid = obj["id"].ToString(); var keys = KeysFor(oid); var stored = StoredKeys(oid);
            _speed.TryGetValue(TrackId(oid), out var rep);
            var segs = (rep?["segments"] as JsonArray)?.OfType<JsonObject>().ToList();
            var hops = new JsonArray();
            for (int i = 1; i < keys.Count; i++)
            {
                var s = segs?.FirstOrDefault(x => Math.Abs(F(x["t0"]) - keys[i - 1].T) < 1e-6 && Math.Abs(F(x["t1"]) - keys[i].T) < 1e-6);
                hops.Add(new JsonObject { ["t0"] = keys[i - 1].T, ["t1"] = keys[i].T, ["status"] = s == null ? "uncalc" : Sim.Truthy(s["over"]) ? "too_fast" : "gimbal",
                    ["hint"] = s == null ? "not checked: bake" : string.Join("\n", (s["joints"] as JsonArray).OfType<JsonObject>().Select(j => $"{j["joint"]} {F(j["dps"]):0.0}°/s (max {F(j["max"]):0})")) });
            }
            o.Add(new JsonObject
            {
                ["oid"] = oid, ["name"] = obj["name"]?.ToString() ?? TrackName(obj), ["kind"] = "gimbal", ["real_ok"] = RealOk(oid),
                ["anim"] = new JsonObject
                {
                    ["keys"] = new JsonArray(keys.Select((k, i) => (JsonNode)new JsonObject { ["index"] = i, ["t"] = k.T, ["status"] = "gimbal", ["live"] = i < stored.Count && stored[i].Live,
                        ["yaw"] = k.A[0], ["roll"] = k.A[1], ["pitch"] = k.A[2], ["dir"] = new JsonArray(k.Dir.Select(d => (JsonNode)d).ToArray()) }).ToArray()),
                    ["hops"] = hops, ["samples"] = new JsonArray(),
                },
                ["joints"] = new JsonArray(Axes.Select(a => (JsonNode)(ModelOf(obj).model.Joints.FirstOrDefault(j => j.Sdk == a)?.Name ?? a)).ToArray()),
            });
        }
        return o;
    }

    /// <summary>For the Export file: each gimbal with frames, its frames and its pose every step s (what Simulate plays).</summary>
    public static JsonArray ExportTracks(double step = 0.1)
    {
        var o = new JsonArray();
        if (_sim == null) return o;
        foreach (var obj in GimbalObjects())
        {
            var oid = obj["id"].ToString(); var keys = KeysFor(oid);
            if (keys.Count == 0) continue;
            double end = keys[^1].T; int n = (int)Math.Floor(end / step + 1e-9);
            var ts = Enumerable.Range(0, n + 1).Select(i => Math.Round(i * step, 6)).ToList();
            if (ts[^1] < end - 1e-9) ts.Add(Math.Round(end, 6));
            var poses = new JsonArray(ts.Select(t => { var a = AnglesAt(keys, t); return (JsonNode)new JsonObject { ["t"] = t, ["yaw"] = Math.Round(a[0], 3), ["roll"] = Math.Round(a[1], 3), ["pitch"] = Math.Round(a[2], 3) }; }).ToArray());
            o.Add(new JsonObject { ["id"] = oid, ["name"] = obj["name"]?.DeepClone() ?? oid, ["model"] = ModelOf(obj).model.Name,
                ["joints"] = new JsonObject { ["J1"] = "yaw", ["J2"] = "roll", ["J3"] = "pitch" }, ["units"] = "deg", ["frames"] = KeysJson(keys), ["poses"] = poses });
        }
        return o;
    }

    /// <summary>Last frame of the gimbal tracks with 2 frames or more (null when there is nothing to play).</summary>
    public static IEnumerable<double> KeyTimes() => _sim == null ? Array.Empty<double>() : GimbalObjects().SelectMany(o => KeysFor(o["id"].ToString()).Select(k => k.T));

    public static double? TEnd()
    {
        if (_sim == null) return null;
        var ends = GimbalObjects().Select(o => KeysFor(o["id"].ToString())).Where(k => k.Count >= 2).Select(k => k.Max(x => x.T)).ToList();
        return ends.Count > 0 && ends.Max() > 0 ? ends.Max() : null;
    }

    // ------------------------------------------------------------ scene
    public static Pose Mount(JsonObject obj) => new(Vec3.From(Sim.Arr(obj["pos"]) ?? new double[3]), Quat.From(Sim.Arr(obj["wxyz"])));

    /// <summary>World pose of a twin's camera frame (z lens, x right, y image down).</summary>
    public static Pose TwinCameraWorld(JsonObject obj, string part = "sim")
    {
        var (m, _) = ModelOf(obj);
        var rt = RtFor(obj["id"].ToString());
        var angles = part == "real" && rt.ReadOk && rt.Read != null ? rt.Read : Target(obj);
        var (q, p) = m.CameraPose(m.JointValues(angles));
        var root = part == "real" && rt.RealRoot is Pose rr ? rr : Mount(obj);
        return new Pose(root.Apply(p), (root.Q * q).Normalized());
    }

    /// <summary>World shapes of the Sim gimbal's moving parts (not the handle) for the collision check.</summary>
    public static List<GimbalModel.WorldPart> SimColliderShapes(JsonObject obj, double margin)
    {
        var (m, _) = ModelOf(obj);
        return m.WorldParts(m.JointValues(Target(obj)), Mount(obj), margin);
    }

    /// <summary>What the 3D view draws for a gimbal: handle parts (link 0) on the mount, the Sim twin's moving parts and
    /// camera frame, and the Real twin's while it reads.</summary>
    public static JsonObject SceneData(JsonObject obj)
    {
        var (m, _) = ModelOf(obj);
        var oid = obj["id"].ToString(); var rt = RtFor(oid);
        JsonArray Parts(double[] angles, Pose root, int minLink, int maxLink)
        {
            var a = new JsonArray();
            foreach (var p in m.WorldParts(m.JointValues(angles), root, 0, minLink).Where(p => p.Link <= maxLink))
                a.Add(new JsonObject { ["kind"] = p.Kind, ["p"] = p.C.ToJson(), ["q"] = p.Q.ToJson(), ["half"] = p.Half.ToJson() });
            return a;
        }
        var o = new JsonObject
        {
            ["handle"] = Parts(Target(obj), Mount(obj), 0, 0),
            ["sim"] = Parts(Target(obj), Mount(obj), 1, 99),
            ["sim_cam"] = PoseJson(TwinCameraWorld(obj, "sim")),
        };
        if (RealOk(oid))
        {
            var root = rt.RealRoot ?? Mount(obj);
            o["real"] = Parts(rt.Read, root, 1, 99);
            o["real_cam"] = PoseJson(TwinCameraWorld(obj, "real"));
        }
        return o;
    }
    static JsonObject PoseJson(Pose p) => new() { ["p"] = p.P.ToJson(), ["q"] = p.Q.ToJson() };

    /// <summary>World yaw / pitch / roll of a twin's camera.</summary>
    static double[] WorldAngles(JsonObject obj, string part) => GimbalModel.WorldYpr(TwinCameraWorld(obj, part).Q).Select(v => Math.Round(v, 2)).ToArray();

    /// <summary>A gimbal's target angles now (a program's Look At turns from them).</summary>
    public static double[] TargetOf(string oid) => Find(oid) is JsonObject o ? (double[])Target(o).Clone() : null;

    /// <summary>How far (degrees, its busiest joint) a gimbal has to turn from its target now to look at a place; 0 when it can't.</summary>
    public static double AimTurn(string oid, Vec3 at)
    {
        if (Find(oid) is not JsonObject o) return 0;
        var now = Target(o);
        return AimAngles(o, at, now) is double[] to ? to.Select((v, i) => Math.Abs(v - now[i])).Max() : 0;
    }

    static bool Aiming(JsonObject obj) { if (_sim.ProgramGimbalLook(obj["id"]?.ToString()) is { } pl) return pl.On; var l = CleanLook(G(obj)["look"]); return Sim.Truthy(l["added"]) && Sim.Truthy(l["on"]); }

    /// <summary>Set the Sim gimbal's target so its camera frame turns to camWorld (IK from the current angles). Returns
    /// the error in degrees, or null when Look At drives the target.</summary>
    public static double? SolveWorld(JsonObject obj, Quat camWorld)
    {
        if (Aiming(obj)) return null;
        var (m, _) = ModelOf(obj);
        var cur = Target(obj);
        var (a, err) = m.Ik(Mount(obj).Q, camWorld, cur);
        a[0] = UnwrapYaw(a[0], cur[0]);
        SetTarget(obj, a);
        RtFor(obj["id"].ToString()).IkErr = new[] { Math.Round(err, 2) };
        FollowNow(obj);
        return err;
    }

    public static double? SetWorldTarget(string oid, double[] ypr)
    {
        var obj = Find(oid); if (obj == null) return null;
        ypr = (ypr ?? new double[3]).Concat(new double[3]).Take(3).ToArray();
        return SolveWorld(obj, GimbalModel.WorldQ(ypr[0], ypr[1], ypr[2]));
    }

    /// <summary>The target changed: the Sim gimbal's children (its Camera) follow at once.</summary>
    static void FollowNow(JsonObject obj) { _sim.PropagateFrom(obj["id"].ToString()); _sim.Version++; }

    // ------------------------------------------------------------ Look At
    public static List<string> LookTargets(string oid) =>
        _sim.Objects.Where(o => o["id"]?.ToString() != oid && o["name"] != null).Select(o => o["name"].ToString()).Concat(new[] { SimCursorTarget, PrimaryTarget }).ToList();

    static Vec3? LookTargetPos(string oid, string name)
    {
        var key = (name ?? "").Trim().ToLowerInvariant();
        if (key == "") return null;
        if (key == PrimaryTarget.ToLowerInvariant()) return _sim.PrimaryTargetPos();
        if (key == SimCursorTarget.ToLowerInvariant() || key == "sim cursor") return _sim.SimCursorPos;
        var o = _sim.Objects.FirstOrDefault(x => x["id"]?.ToString() != oid && (x["name"]?.ToString() ?? "").Trim().ToLowerInvariant() == key);
        return o == null ? null : Vec3.From(Sim.Arr(o["pos"]));
    }

    static double[] AimAngles(JsonObject obj, Vec3 world, double[] prev)
    {
        var (m, _) = ModelOf(obj);
        var a = m.AimAt(Mount(obj), world, prev);
        if (a == null) return null;
        a[0] = UnwrapYaw(a[0], prev?[0]);
        return ClampAngles(a);
    }

    // ------------------------------------------------------------ runtime
    public static void Ensure(Sim sim, JsonObject obj)
    {
        _sim = sim;
        RtFor(obj["id"].ToString());
        if (_thread == null)
        {
            _thread = new Thread(Loop) { IsBackground = true, Name = "gimbal" };
            _thread.Start();
        }
    }

    /// <summary>A new gimbal: a Camera on its Sim gimbal at the camera frame; the Sim gimbal starts at the real pose.</summary>
    public static void AddGimbalCamera(Sim sim, JsonObject obj)
    {
        RtFor(obj["id"].ToString()).AdoptRead = true;
        sim.AddGimbalCamera(obj);
        SyncTracks(sim);
    }

    public static void Drop(string oid)
    {
        if (_rt.TryRemove(oid, out var rt)) ThreadPool.QueueUserWorkItem(_ => Disconnect(rt, true));
    }

    public static bool RealOk(string oid) => _rt.TryGetValue(oid, out var rt) && rt.Connected && rt.ReadOk && rt.Read != null;
    public static double[] Reading(string oid) => RealOk(oid) ? (double[])_rt[oid].Read.Clone() : null;

    static string ResolveScript(JsonObject cfg)
    {
        var p = (cfg?["script"]?.ToString() ?? "").Trim();
        if (p == "") { var (m, _, _) = GimbalModel.Load(cfg?["model"]?.ToString()); p = m.Driver is { Length: > 0 } d ? d : DefaultScript; }
        var moved = System.IO.Path.Combine(AppPaths.GimbalScriptsDir, System.IO.Path.GetFileName(p));
        if (File.Exists(moved)) return moved;
        return System.IO.Path.IsPathRooted(p) ? p : System.IO.Path.Combine(AppPaths.GimbalScriptsDir, p);
    }

    static void Disconnect(Rt rt, bool kill = false)
    {
        var d = rt.Driver;
        if (d != null && rt.Connected && Has(rt, "close")) { try { d.Call("close", timeoutMs: 2000); } catch (Exception e) { Log.Info("gimbal close failed: " + e.Message); } }
        rt.Connected = false; rt.ReadOk = false; rt.Track = null;
        if (kill) { d?.Dispose(); rt.Driver = null; }
    }

    static bool Has(Rt rt, string fn) => rt.Driver != null && rt.Has.Contains(fn);

    static bool EnsureConnected(string oid, JsonObject cfg, Rt rt)
    {
        var script = ResolveScript(cfg);
        var sig = string.Join("|", script, cfg["interface"], cfg["channel"], cfg["bitrate"]);
        if (rt.Driver != null && !rt.Driver.Alive) { rt.Driver.Dispose(); rt.Driver = null; rt.Connected = false; }
        if (rt.Connected && rt.CfgSig == sig) return true;
        if (rt.Connected) Disconnect(rt);
        if (Now < rt.NextTry) return false;
        rt.NextTry = Now + ReconnectS; rt.CfgSig = sig;
        try
        {
            if (rt.Driver == null || rt.DriverPath != script)
            {
                rt.Driver?.Dispose(); rt.Driver = null;
                if (!File.Exists(script)) throw new FileNotFoundException("script not found: " + script);
                rt.Driver = new GimbalDriverHost(oid, script); rt.DriverPath = script;
                rt.Has = new[] { "connect", "get_angles", "get_world", "move_to", "close", "track_begin", "track_speed", "track_end", "track_j3", "track_ready", "track_stats" }.Where(rt.Driver.Has).ToHashSet();
                foreach (var fn in new[] { "connect", "get_angles", "move_to" }) if (!rt.Has.Contains(fn)) throw new MissingMethodException("script has no " + fn + "()");
            }
            rt.Driver.Call("connect", new JsonArray(cfg.DeepClone()), timeoutMs: 8000);
        }
        catch (Exception e)
        {
            rt.ConnErr = e.GetType().Name + ": " + e.Message; rt.ReadOk = false; rt.ReadErr = "not connected (" + rt.ConnErr + ")";
            return false;
        }
        rt.Connected = true; rt.ConnErr = ""; rt.Fails = 0;
        Log.Info($"gimbal connected {oid} {script}");
        return true;
    }

    // ---- gimbal-only playback: frames to play while the arm has no path
    sealed class Solo { public string Kind; public bool Active, Paused, Uploaded; public double T, TEnd, Delay; public double? WallStart, ReadyAt; public int Plays = 1, Played; }
    static readonly Solo _solo = new();

    static void SoloTick()
    {
        var st = _solo;
        if (!st.Active || st.Paused || st.WallStart == null) return;
        double now = Now, t = now - st.WallStart.Value;
        if (t < st.TEnd) { st.T = Math.Max(0, t); return; }
        st.T = st.TEnd;
        if (t < st.TEnd + st.Delay) return;
        st.Played++;
        if (st.Plays < 0 || st.Played < st.Plays)
        {
            st.WallStart = now; st.T = 0;
            if (st.Kind == "real") { GoToInitialPose(); st.WallStart = now + MoveTimeAll(); }
            return;
        }
        st.Active = false; st.Uploaded = false;
    }

    static double MoveTimeAll() { var ts = GimbalObjects().Select(o => F((G(o)["cfg"] as JsonObject)?["move_s"], 2)).ToList(); return ts.Count > 0 ? ts.Max() + 0.3 : 0; }

    /// <summary>A real gimbal-only run is possible: frames, baked and fine, a gimbal reading, no arm path.</summary>
    public static bool SoloRealPossible() => _sim != null && _sim.Waypoints.Count < 2 && TEnd() != null && TracksOk() && GimbalObjects().Any(o => RealOk(o["id"].ToString()));

    public static bool SoloUpload(int loops, double delay)
    {
        var tEnd = TEnd();
        if (tEnd == null || !GimbalObjects().Any(o => RealOk(o["id"].ToString()))) return false;
        GoToInitialPose();
        _solo.Kind = "real"; _solo.Active = false; _solo.Paused = false; _solo.T = 0; _solo.TEnd = tEnd.Value; _solo.WallStart = null;
        _solo.Plays = loops < 0 ? -1 : 1 + loops; _solo.Played = 0; _solo.Delay = Math.Max(0, delay); _solo.Uploaded = true; _solo.ReadyAt = Now + MoveTimeAll();
        return true;
    }

    public static bool SoloRealStart()
    {
        if (_solo.Kind != "real" || !_solo.Uploaded || _solo.Active) return false;
        if (_solo.ReadyAt is double r && Now < r) return false;
        _solo.Active = true; _solo.Paused = false; _solo.T = 0; _solo.WallStart = Now;
        return true;
    }

    public static bool? SoloPause()
    {
        SoloTick();
        if (!_solo.Active) return null;
        if (_solo.Paused) { _solo.Paused = false; _solo.WallStart = Now - _solo.T; }
        else _solo.Paused = true;
        return _solo.Paused;
    }

    public static bool SoloStop() { bool was = _solo.Active || _solo.Uploaded; _solo.Active = false; _solo.Paused = false; _solo.Uploaded = false; _solo.ReadyAt = null; return was; }

    /// <summary>The real gimbal-only run as the real status shows it, or null when it is not the one in use.</summary>
    public static JsonObject SoloRealStatus()
    {
        SoloTick();
        if (_solo.Kind != "real" || !(_solo.Active || _solo.Uploaded)) return null;
        bool moving = !_solo.Active && _solo.ReadyAt is double r && Now < r;
        return new JsonObject { ["active"] = _solo.Active, ["paused"] = _solo.Paused, ["t"] = _solo.T, ["t_end"] = _solo.TEnd, ["gimbal_only"] = true,
            ["armed"] = _solo.Active, ["uploading"] = moving, ["uploaded"] = _solo.Uploaded && !moving, ["phase"] = moving ? "gimbal moving to its initial pose" : "", ["at_start"] = !moving };
    }

    /// <summary>(timeline t, real run driving, Simulate playing). Under Sim.Lock.</summary>
    static (double t, bool realOn, bool simOn) Clock()
    {
        SoloTick();
        if (_solo.Active)
        {
            bool on = !_solo.Paused && Now >= (_solo.WallStart ?? 0);
            return (_solo.T, on && _solo.Kind == "real", on && _solo.Kind == "sim");
        }
        bool realOn = _sim.Rp.Active && !_sim.Rp.Paused && !_sim.Rp.Preview;
        bool simOn = _sim.Pb.Active && !_sim.Pb.Paused;
        return (realOn ? _sim.Rp.T : _sim.Playhead, realOn, simOn);
    }

    static bool RunWaiting() => (_sim.Rp.Uploaded && !_sim.Rp.Active) || (_solo.Uploaded && !_solo.Active);

    // ---- moving the real gimbal
    const double AttitudeTiltMax = 20.0, TrackLookaheadS = 0.3, FfCatchupDps = 15.0, RunawayDeg = 45.0, StartTolDeg = 3.0,
        MountStillS = 0.6, MountPosTol = 0.002, MountRotTol = 0.5, InitialWaitS = 180.0, J3StepS = 0.4, J3MinDeg = 0.5,
        J3MaxDps = 180.0, J3SettleS = 0.15, StepMaxDeg = 90.0, LookStepDeg = 0.3, LookMoveS = 0.2, RestoreHoldS = 0.5, JMoveDps = 60.0, SnapWaitS = 30.0;

    /// <summary>Degrees between the real gimbal's hand end (handle +z) and world up.</summary>
    static double HandleTilt(Pose root) => Math.Acos(Math.Clamp(root.Q.Rotate(Vec3.UnitZ).Z, -1, 1)) / MathX.Deg;

    /// <summary>What the gimbal thread knows about one gimbal for a tick (read under the lock).</summary>
    sealed class Snap { public GimbalModel Model; public double Tilt; public bool Aiming; public JsonObject Cfg; public List<Key> Keys; public double T; public bool RealOn, SimOn; public double[] Target; }

    static bool CanTrack(Rt rt) => Has(rt, "track_begin") && Has(rt, "track_speed") && Has(rt, "track_end");
    static bool CanJ3(Rt rt) => Has(rt, "track_j3");
    static bool JointMode(Snap s, Rt rt) => s.Tilt > AttitudeTiltMax && CanTrack(rt) && CanJ3(rt);

    static bool Move(Snap s, Rt rt, double[] angles, double duration, bool yaw = true, bool roll = true)
    {
        if (s.Tilt > AttitudeTiltMax)
        {
            rt.CmdErr = $"handle {s.Tilt:0}° from upright: the RS 4's absolute moves are camera angles against gravity, not joints, so they would turn the wrong joints (J1 swings); not sent";
            return false;
        }
        var a = ClampAngles(angles);
        JsonNode y = yaw ? Wrap(a[0]) : null, r = roll ? Wrap(a[1]) : null; double p = Wrap(a[2]);
        try
        {
            var ok = rt.Driver.Call("move_to", new JsonArray(y, r, p), new JsonObject { ["duration"] = Math.Clamp(duration, 0.1, MaxMoveS) }, 5000);
            rt.LastCmd = new[] { yaw ? Wrap(a[0]) : double.NaN, roll ? Wrap(a[1]) : double.NaN, p };
            bool refused = ok is JsonValue v && v.TryGetValue<bool>(out var b) && !b;
            rt.CmdErr = refused ? "gimbal refused the move" : "";
            return !refused;
        }
        catch (Exception e) { rt.CmdErr = "move failed: " + e.Message; return false; }
    }

    static void TrackMount(Pose root, Rt rt)
    {
        var now = Now;
        if (rt.MountLast is not var (lp, lq)) { rt.MountLast = (root.P, root.Q); rt.MountMovedAt = now; return; }
        double turned = 2 * Math.Acos(Math.Min(1, Math.Abs(root.Q.Normalized().Dot(lq.Normalized())))) / MathX.Deg;
        if ((root.P - lp).Length > MountPosTol || turned > MountRotTol) { rt.MountLast = (root.P, root.Q); rt.MountMovedAt = now; }
    }
    static bool MountStill(Rt rt) => Now - rt.MountMovedAt >= MountStillS;

    static bool KeysMove(List<Key> keys) => keys.Zip(keys.Skip(1)).Any(p => Math.Abs(p.Second.A[0] - p.First.A[0]) > 0.5 || Math.Abs(p.Second.A[2] - p.First.A[2]) > 0.5);

    static void TrackEnd(Rt rt)
    {
        if (rt.Track == null) return;
        rt.Track = null;
        try { rt.Driver.Call("track_end", timeoutMs: 3000); } catch (Exception e) { rt.CmdErr = "run end failed: " + e.Message; }
    }

    static void Speed(Rt rt, double dps) => rt.Driver.Call("track_speed", new JsonArray(dps), timeoutMs: 2000);

    /// <summary>J3 during a run in joint drive: steps of the track's own change only.</summary>
    static void TrackJ3Ff(Rt rt, List<Key> keys, double t)
    {
        if (rt.Track == null) return;
        if (rt.J3Ff is not var (ft, sent) || t < ft - 0.5) { sent = AnglesAt(keys, 0)[2]; }
        rt.J3Ff = (t, sent);
        if (Now < rt.J3Busy) return;
        double d = AnglesAt(keys, t + J3StepS)[2] - sent;
        if (Math.Abs(d) < J3MinDeg) return;
        d = Math.Clamp(d, -StepMaxDeg, StepMaxDeg);
        double dur = Math.Max(J3StepS, Math.Abs(d) / J3MaxDps);
        try { rt.Driver.Call("track_j3", new JsonArray(d, dur), timeoutMs: 2000); rt.J3Ff = (t, sent + d); rt.J3Busy = Now + dur; }
        catch (Exception e) { rt.CmdErr = "J3 step failed: " + e.Message; rt.J3Busy = Now + 0.5; }
    }

    /// <summary>J3 during a move in joint mode: a step from the J3 reading to the track ahead (closed loop on the reading).</summary>
    static void TrackJ3(Rt rt, List<Key> keys, double t)
    {
        if (rt.Track == null || !(rt.ReadOk && rt.Read != null)) return;
        if (Now < rt.J3Busy) return;
        double want = AnglesAt(keys, t + J3StepS)[2];
        double d = want - UnwrapYaw(rt.Read[2], want);
        if (Math.Abs(d) < J3MinDeg) return;
        d = Math.Clamp(d, -StepMaxDeg, StepMaxDeg);
        double dur = Math.Max(J3StepS, Math.Abs(d) / J3MaxDps);
        try { rt.Driver.Call("track_j3", new JsonArray(d, dur), timeoutMs: 2000); rt.J3Busy = Now + dur + J3SettleS; }
        catch (Exception e) { rt.CmdErr = "J3 step failed: " + e.Message; rt.J3Busy = Now + 0.5; }
    }

    /// <summary>J1 during a run: follow the track (any number of turns) with speed commands, closing on the unwrapped
    /// reading. follow=false (a run in joint drive): only the track's own rate, closed on what has been sent.</summary>
    static void TrackJ1(Rt rt, List<Key> keys, double t, bool follow = true)
    {
        double? j1 = rt.ReadOk && rt.Read != null ? rt.Read[0] : null;
        double wantNow = AnglesAt(keys, t)[0];
        var tk = rt.Track;
        if (tk == null)
        {
            try { rt.Driver.Call("track_begin", timeoutMs: 3000); }
            catch (Exception e) { rt.CmdErr = "run start failed: " + e.Message; return; }
            tk = rt.Track = new TrackSt { Have = j1 is double r0 ? UnwrapYaw(r0, wantNow) : wantNow, Last = j1, Sign = rt.J1Sign ?? 1, Learnt = rt.J1Sign != null, Settle = Now + 0.3, T = t };
        }
        if (t < tk.T - 0.5) { tk.Have = UnwrapYaw(tk.Have, wantNow); tk.ErrMin = null; }
        tk.T = t;
        if (j1 is double jr && tk.Last is double last)
        {
            double d = Mod(jr - last + 180, 360) - 180;
            tk.Have += d; tk.Moved += d;
            if (!tk.Learnt && Now >= tk.Settle && Math.Abs(tk.Moved) > 6 && MountStill(rt) && Math.Abs(tk.Cmd) > 5 && (tk.Moved > 0) != (tk.Cmd > 0))
            {
                tk.Sign = -tk.Sign; tk.Learnt = true; rt.J1Sign = tk.Sign; tk.Settle = Now + 0.5;
            }
        }
        if (j1 != null) tk.Last = j1;
        double want = AnglesAt(keys, t + TrackLookaheadS)[0];
        if (!follow)
        {
            double now = Now;
            if (Has(rt, "track_ready"))
            {
                bool ready = true;
                try { ready = Sim.Truthy(rt.Driver.Call("track_ready", timeoutMs: 1000)); } catch { }
                if (!ready)
                {
                    try { Speed(rt, 0); } catch { }
                    tk.Cmd = 0; tk.FfAt = now; tk.Ff ??= t < 1 ? AnglesAt(keys, 0)[0] : wantNow; tk.FfT = t;
                    return;
                }
            }
            if (tk.Ff == null || t < (tk.FfT ?? t) - 0.5) { tk.Ff = t < 1 ? AnglesAt(keys, 0)[0] : wantNow; tk.FfAt = now; }
            else { tk.Ff += tk.Cmd * Math.Min(1, now - (tk.FfAt ?? now)); tk.FfAt = now; }
            tk.FfT = t;
            double slope = (AnglesAt(keys, t + PeriodS)[0] - wantNow) / PeriodS;
            double fix = (wantNow - tk.Ff.Value) / TrackLookaheadS;
            double rate = Math.Clamp(slope + Math.Clamp(fix, -FfCatchupDps, FfCatchupDps), -TrackMaxDps, TrackMaxDps);
            if (Math.Abs(rate) < 0.2) rate = 0;
            try { Speed(rt, rate * tk.Sign); tk.Cmd = rate; } catch (Exception e) { rt.CmdErr = "J1 speed failed: " + e.Message; }
            return;
        }
        double err = Math.Abs(wantNow - tk.Have);
        tk.ErrMin = Math.Min(tk.ErrMin ?? err, err);
        if (err > tk.ErrMin + RunawayDeg)
        {
            try { Speed(rt, 0); } catch { }
            TrackEnd(rt);
            rt.J1Sign = null; rt.JMove = null; rt.StartHold = null;
            rt.CmdErr = $"J1 went {err:0}° away from its target instead of towards it: stopped (the direction of its speed command is learnt again on the next move)";
            return;
        }
        double rt2 = Math.Clamp((want - tk.Have) / TrackLookaheadS, -TrackMaxDps, TrackMaxDps);
        if (Math.Abs(rt2) < 0.2) rt2 = 0;
        if ((rt2 > 0) != (tk.Cmd > 0) || tk.Cmd == 0) tk.Moved = 0;
        try { Speed(rt, rt2 * tk.Sign); tk.Cmd = rt2; } catch (Exception e) { rt.CmdErr = "J1 speed failed: " + e.Message; }
    }

    /// <summary>How a real run drives the gimbal, decided when it starts: "joint" (J1 by speed, J3 by steps, J2 held) or
    /// "absolute" (attitude moves, J1 by speed when it turns).</summary>
    static string RunDriveKind(Snap s, Rt rt, List<Key> keys)
    {
        if (!(CanTrack(rt) && keys.Count > 0)) return "absolute";
        bool j3 = keys.Zip(keys.Skip(1)).Any(p => Math.Abs(p.Second.A[2] - p.First.A[2]) > 0.5);
        if (j3 && !CanJ3(rt)) return "absolute";
        bool j2 = keys.Zip(keys.Skip(1)).Any(p => Math.Abs(p.Second.A[1] - p.First.A[1]) > 0.5);
        if (j2 && s.Tilt <= AttitudeTiltMax) return "absolute";
        return "joint";
    }

    static void DriveRun(Snap s, Rt rt, List<Key> keys, double t, bool follow = true)
    {
        if (keys.Count == 0) return;
        bool joint = !follow ? (rt.RunDrive ?? (JointMode(s, rt) ? "joint" : "absolute")) == "joint" : JointMode(s, rt);
        if (joint)
        {
            if (!follow)
            {
                if (KeysMove(keys)) { TrackJ1(rt, keys, t, false); TrackJ3Ff(rt, keys, t); }
                else if (rt.Track != null) TrackEnd(rt);
                return;
            }
            TrackJ1(rt, keys, t); TrackJ3(rt, keys, t);
            return;
        }
        bool tracking = CanTrack(rt) && keys.Zip(keys.Skip(1)).Any(p => Math.Abs(p.Second.A[0] - p.First.A[0]) > 0.5);
        if (tracking) TrackJ1(rt, keys, t);
        if (t < rt.CmdEnd - 1e-3) return;
        var nxt = keys.FirstOrDefault(k => k.T > t + 0.05);
        if (nxt == null) return;
        double tt = Math.Min(nxt.T, t + MaxMoveS);
        var now = AnglesAt(keys, t); var goal = AnglesAt(keys, tt);
        var driven = tracking ? new[] { 2 } : new[] { 0, 1, 2 };
        double step = driven.Max(i => Math.Abs(goal[i] - now[i]));
        if (step > StepMaxDeg) { tt = t + (tt - t) * StepMaxDeg / step; goal = AnglesAt(keys, tt); }
        double dur = Math.Max(0.1, Math.Round(tt - t, 1));
        bool ok;
        if (tracking)
        {
            if (Math.Abs(goal[2] - now[2]) < 0.5) { rt.CmdEnd = tt; return; }
            ok = Move(s, rt, goal, dur, yaw: false, roll: false);
        }
        else ok = Move(s, rt, goal, dur);
        rt.CmdEnd = ok ? t + dur : t + 0.2;
    }

    static void DriveLook(Snap s, Rt rt, double[] angles)
    {
        var last = rt.LastCmd;
        if (last != null && angles.Select((a, i) => double.IsNaN(last[i]) ? 0 : Math.Abs(Wrap(a) - last[i])).Max() < LookStepDeg) return;
        Move(s, rt, angles, LookMoveS);
    }

    static void ReadAngles(Rt rt)
    {
        try
        {
            var a = Sim.Arr(rt.Driver.Call("get_angles", timeoutMs: 1500));
            if (a == null || a.Length < 3 || !a.Take(3).All(double.IsFinite)) throw new InvalidDataException("bad angles");
            rt.Read = a.Take(3).ToArray(); rt.ReadOk = true; rt.ReadErr = ""; rt.ReadAt = Now; rt.Fails = 0;
        }
        catch (Exception e)
        {
            rt.ReadOk = false; rt.ReadErr = e.Message; rt.Fails++;
            if (rt.Fails >= 20) { Disconnect(rt); rt.ReadErr += " (reconnecting)"; }
        }
    }

    static readonly string[] MoveDirs = { "short", "cw", "ccw" };
    static string[] MoveDirsOf(JsonNode d)
    {
        var a = d is JsonArray arr ? arr.Select(x => x?.ToString() ?? "short").ToList() : new List<string> { d?.ToString() ?? "short" };
        while (a.Count < 3) a.Add("short");
        return a.Take(3).Select(x => MoveDirs.Contains(x) ? x : "short").ToArray();
    }
    static string GoalSig(double[] a, string[] d) => string.Join(",", a.Take(3).Select(v => Math.Round(v, 1))) + "|" + string.Join(",", d);

    static void JMoveStart(Snap s, Rt rt, double[] angles, double dur, string[] dirs)
    {
        var r = (double[])rt.Read.Clone();
        var end = new double[3];
        for (int i = 0; i < 3; i++)
        {
            double e = TurnTo(angles[i], r[i], dirs[i], RisingIsCcw(s.Model, i));
            if (dirs[i] != "short" && Math.Abs(e - r[i]) > 359.5) e = r[i];
            end[i] = e;
        }
        double delta = end.Select((e, i) => Math.Abs(e - r[i])).Max();
        dur = Math.Max(dur > 0 ? dur : 2, delta / JMoveDps);
        if (rt.Track != null) { rt.Track.T = 0; rt.Track.ErrMin = null; }
        rt.JMove = (Now, dur, GoalSig(angles, dirs), new List<Key> { new() { T = 0, A = r }, new() { T = dur, A = end } });
        rt.CmdEnd = -1;
    }

    static void JMoveTick(Snap s, Rt rt)
    {
        var (t0, dur, _, keys) = rt.JMove.Value;
        double t = Now - t0;
        if (t > dur + 1) { rt.JMove = null; if (rt.StartHold == null) TrackEnd(rt); return; }
        DriveRun(s, rt, keys, Math.Min(t, dur));
    }

    // ---- the gimbal thread
    static void Loop()
    {
        while (true)
        {
            var t0 = Now;
            try { Tick(); } catch (Exception e) { Log.Error("gimbal loop", e); }
            Thread.Sleep((int)Math.Max(10, (PeriodS - (Now - t0)) * 1000));
        }
    }

    static void Tick()
    {
        List<string> ids; (double, bool, bool) clock;
        lock (_sim.Lock)
        {
            ids = GimbalObjects().Select(o => o["id"].ToString()).ToList();
            foreach (var k in _rt.Keys.Where(k => !ids.Contains(k)).ToList()) if (_rt.TryRemove(k, out var old)) Disconnect(old, true);
            if (ids.Count == 0) return;
            clock = Clock();
        }
        foreach (var oid in ids)
        {
            var rt = RtFor(oid);
            try { TickOne(oid, rt, clock); }
            catch (Exception e) { if (rt.CmdErr != e.Message) Log.Error("gimbal tick " + oid, e); }
        }
    }

    static void TickOne(string oid, Rt rt, (double t, bool realOn, bool simOn) clock)
    {
        var (t, realOn, simOn) = clock;
        Snap s; List<(double[] ang, double dur, string[] dir)> reqs; bool calib;
        // ---- phase 1, under the lock: the document side (target follows the track or Look At)
        lock (_sim.Lock)
        {
            var obj = Find(oid); if (obj == null) return;
            var g = G(obj);
            var cfg = (g["cfg"] as JsonObject)?.DeepClone() as JsonObject ?? DefaultCfg();
            var (model, _) = ModelOf(obj);
            rt.RealRoot = RealRootOf(obj);
            if (realOn && !rt.Running)
            {
                rt.RunKeys = null;
                if (rt.Track != null) rt.Track.Ff = null;
                if (rt.ReadOk && rt.Read != null) rt.LiveRead = (double[])rt.Read.Clone();
            }
            else if (!realOn && !rt.Running) { rt.LiveRead = null; rt.RunKeys = null; rt.J3Ff = null; rt.RunDrive = null; }
            var keys = KeysFor(oid);
            var before = Target(obj);
            var prog = _sim.ProgramGimbalLook(oid);   // a running program has set its Look At
            bool playing = _sim.Pb.Active || (_solo.Active && _solo.Kind == "sim") || prog != null;
            if (playing && !rt.SimPlay) { rt.SimPlay = true; rt.PrePlay = Target(obj); rt.RestoreUntil = null; }
            else if (!playing && rt.SimPlay) { rt.SimPlay = false; if (rt.PrePlay != null) rt.RestoreUntil = Now + RestoreHoldS; }
            bool moved = rt.LastPlay == null || Math.Abs(t - rt.LastPlay.Value) > 1e-6;
            if (keys.Count > 0 && (realOn || simOn || moved || rt.Follow)) SetTarget(obj, AnglesAt(keys, t));
            rt.Follow = false; rt.LastPlay = t;
            if (rt.RestoreUntil is double ru)
            {
                if (Now < ru && rt.PrePlay != null) SetTarget(obj, rt.PrePlay);
                else { rt.RestoreUntil = null; rt.PrePlay = null; }
            }
            var look = CleanLook(g["look"]);
            bool aiming = false; rt.LookErr = "";
            if (prog?.On ?? (Sim.Truthy(look["added"]) && Sim.Truthy(look["on"])))
            {
                var tp = prog != null ? prog.Pos() : LookTargetPos(oid, look["target"]?.ToString());
                var aim = tp is Vec3 v ? AimAngles(obj, v, Target(obj)) : null;
                if (aim != null && prog?.From != null) { double u = prog.Part(); aim = aim.Select((x, i) => prog.From[i] + (x - prog.From[i]) * u).ToArray(); }
                if (aim == null) rt.LookErr = "no valid look at target.";
                else { SetTarget(obj, aim); aiming = true; }
            }
            var after = Target(obj);
            if (before.Select((v, i) => Math.Abs(v - after[i])).Max() > 1e-6) FollowNow(obj);
            lock (rt.Requests) { reqs = rt.Requests.ToList(); rt.Requests.Clear(); }
            var root = rt.RealRoot ?? Mount(obj);
            TrackMount(root, rt);
            if (rt.InitialReq is var (ia, idir, idur, iat))
            {
                if (realOn || Now - iat > InitialWaitS) rt.InitialReq = null;
                else if (MountStill(rt) && rt.ReadOk) { rt.InitialReq = null; reqs.Add((ia, idur, idir)); rt.StartHold = Now; }
            }
            calib = rt.CalibReq; rt.CalibReq = false;
            s = new Snap { Model = model, Tilt = HandleTilt(root), Aiming = aiming, Cfg = cfg, Keys = keys, T = t, RealOn = realOn, SimOn = simOn, Target = Target(obj) };
            if (realOn && !rt.Running)
            {
                rt.RunDrive = RunDriveKind(s, rt, keys);
                rt.RunLog = new JsonObject { ["started"] = DateTime.Now.ToString("yyyy-MM-dd HH:mm:ss"), ["drive"] = rt.RunDrive, ["tilt_start"] = Math.Round(s.Tilt, 1), ["frames"] = KeysJson(keys), ["samples"] = new JsonArray() };
                Log.Info($"gimbal run {oid}: drive {rt.RunDrive} (handle {s.Tilt:0}° from upright)");
            }
        }
        // ---- phase 2, no lock: the driver
        bool drive = Sim.Truthy(s.Cfg["drive"]);
        var keysNow = s.Keys;
        if (EnsureConnected(oid, s.Cfg, rt))
        {
            if (rt.StartHold is double sh && (realOn || (!RunWaitingLocked() && Now > sh + 2))) rt.StartHold = null;
            bool hold = rt.StartHold != null && keysNow.Count > 0 && drive && rt.JMove == null && !s.Aiming && JointMode(s, rt) && rt.ReadOk;
            if (hold && !MountStill(rt)) { hold = false; if (rt.Track != null) { try { Speed(rt, 0); } catch { } } }
            if (rt.PreRun && (realOn || !RunWaitingLocked() || !(keysNow.Count > 0 && keysNow[0].Live))) rt.PreRun = false;
            if (!(realOn && !s.Aiming) && rt.Track != null && rt.JMove == null && !hold && rt.StartHold == null && !rt.PreRun) TrackEnd(rt);
            if (drive)
            {
                foreach (var (ang, dur, dir) in reqs)
                {
                    if (realOn) continue;
                    bool turning = dir.Any(d => d is "cw" or "ccw");
                    if (rt.JMove is var (_, _, goal, _) && goal == GoalSig(ang, dir)) continue;
                    if ((turning || JointMode(s, rt)) && rt.ReadOk) JMoveStart(s, rt, ang, dur, dir);
                    else
                    {
                        rt.JMove = null; TrackEnd(rt);
                        Move(s, rt, ang, dur);
                        if (turning) rt.CmdErr = "CW / CCW needs a reading from the gimbal: moved the short way";
                    }
                }
                if (rt.JMove != null && !realOn) JMoveTick(s, rt);
                else if (hold) DriveRun(s, rt, keysNow.Take(1).ToList(), 0);
                else if (!realOn && rt.Track == null && keysNow.Count > 0 && keysNow[0].Live && KeysMove(keysNow) && RunWaitingLocked() && rt.ReadOk && !s.Aiming
                         && rt.InitialReq == null && rt.StartHold == null && RunDriveKind(s, rt, keysNow) == "joint")
                { TrackJ1(rt, keysNow.Take(1).ToList(), 0, false); rt.PreRun = true; }
                else if (rt.PreRun && !realOn && rt.Track != null) TrackJ1(rt, keysNow.Take(1).ToList(), 0, false);
                if (realOn && !rt.Running) rt.CmdEnd = -1;
                if (realOn && s.Aiming) DriveLook(s, rt, s.Target);
                else if (realOn) DriveRun(s, rt, keysNow, t, false);
            }
            ReadAngles(rt);
            if (realOn && rt.RunLog?["samples"] is JsonArray log && log.Count < 6000)
            {
                var want = keysNow.Count > 0 ? AnglesAt(keysNow, t) : null;
                log.Add(new JsonObject { ["t"] = Math.Round(t, 3), ["at"] = Math.Round(Wall, 3), ["track"] = want == null ? null : J(want.Select(v => Math.Round(v, 2)).ToArray()),
                    ["read"] = rt.ReadOk ? J(rt.Read.Select(v => Math.Round(v, 2)).ToArray()) : null, ["j1_have"] = rt.Track?.Have, ["j1_cmd"] = rt.Track == null ? null : rt.Track.Cmd * rt.Track.Sign, ["tilt"] = Math.Round(s.Tilt, 1) });
            }
        }
        else if (calib) rt.Calib = new JsonObject { ["ok"] = false, ["time"] = Wall, ["text"] = "Recalibrate failed: the real gimbal is not connected (" + (rt.ConnErr is { Length: > 0 } ce ? ce : "no reply") + ")" };
        JsonObject calibDone = null;
        if (calib && rt.Connected) calibDone = CalibrateHome(oid, s, rt);
        // ---- phase 3, under the lock: readings into the document
        lock (_sim.Lock)
        {
            var obj = Find(oid); if (obj == null) return;
            var before = Target(obj);
            if (rt.AdoptRead && rt.ReadOk)
            {
                rt.AdoptRead = false;
                if (KeysFor(oid).Count == 0 && !Aiming(obj)) SetTarget(obj, rt.Read);
            }
            if (rt.SnapUntil is double su && rt.ReadOk)
            {
                rt.SnapUntil = null;
                if (Now < su && !Aiming(obj)) SnapOne(obj, rt);
            }
            if (calibDone != null && Sim.Truthy(calibDone["ok"]) && !Aiming(obj)) SetTarget(obj, rt.Read);
            rt.Running = realOn;
            if (before.Select((v, i) => Math.Abs(v - Target(obj)[i])).Max() > 1e-6) FollowNow(obj);
            if (rt.ReadOk) _sim.Version++;
        }
    }

    static bool RunWaitingLocked() { lock (_sim.Lock) return RunWaiting(); }

    /// <summary>Where the Real gimbal's handle is: on the real arm when the mount rides on the Sim Arm Cursor (and the arm
    /// reads), else the mount.</summary>
    static Pose? RealRootOf(JsonObject obj)
    {
        var pid = obj["parent_id"]?.ToString() ?? "";
        if ((pid == "sim" || pid.StartsWith("sim_cursor")) && _sim.RealEe is Pose re && obj["local_pos"] != null)
            return _sim.CursorFromEe(re) * new Pose(Vec3.From(Sim.Arr(obj["local_pos"])), Quat.From(Sim.Arr(obj["local_wxyz"])));
        return null;
    }

    /// <summary>Recalibrate: the gimbal is in its home pose (handle vertical, hand end up, camera at +x, level, no roll);
    /// its reading becomes the model's all-zero pose (each joint's offset). No move is sent.</summary>
    static JsonObject CalibrateHome(string oid, Snap s, Rt rt)
    {
        try
        {
            if (!rt.ReadOk || rt.Read == null) throw new InvalidOperationException("the real gimbal is not reading");
            var reading = (double[])rt.Read.Clone();
            double[] world = null;
            if (Has(rt, "get_world")) { try { world = Sim.Arr(rt.Driver.Call("get_world", timeoutMs: 1500))?.Take(3).ToArray(); } catch { world = null; } }
            var file = s.Cfg["model"]?.ToString();
            var (model, err, _) = GimbalModel.Load(file);
            if (!string.IsNullOrEmpty(err)) throw new InvalidOperationException("the model file can't be read: " + err);
            var was = model.Joints.ToDictionary(j => j.Sdk, j => j.Offset);
            Quat mq; lock (_sim.Lock) mq = Find(oid) is JsonObject o ? Mount(o).Q : Quat.Identity;
            var (offs, ikErr) = model.HomeOffsets(reading, mq);
            if (ikErr > 2.0) throw new InvalidOperationException($"with the gimbal object turned as it is in the scene, the model can't look along world +x level ({ikErr:0.0} deg off): set its rotation to match the real handle");
            var inv = System.Globalization.CultureInfo.InvariantCulture;
            string note = DateTime.Now.ToString("yyyy-MM-dd HH:mm") + string.Format(inv, ": home pose (camera at +x, level) read J {0:0.0} / {1:0.0} / {2:0.0}", reading[0], reading[1], reading[2])
                + (world == null ? "" : string.Format(inv, ", world roll {0:0.0} pitch {1:0.0}", world[1], world[2]));
            var path = GimbalModel.WriteJoints(file, offs.ToDictionary(kv => kv.Key, kv => new Dictionary<string, double> { ["offset"] = kv.Value }), note);
            var names = model.Joints.ToDictionary(j => j.Sdk, j => j.Name);
            string text = "Recalibrated to the home pose: read " + string.Join(" / ", Axes.Select((k, i) => $"{names.GetValueOrDefault(k, k)} {reading[i]:0.0}"))
                + "; offsets " + string.Join(" / ", Axes.Where(offs.ContainsKey).Select(k => $"{names.GetValueOrDefault(k, k)} {offs[k]:0.0}"))
                + " (were " + string.Join(" / ", Axes.Where(was.ContainsKey).Select(k => $"{was[k]:0.0}")) + $"). Saved to {System.IO.Path.GetFileName(path)} (previous in .bak, the original in .orig).";
            if (world != null && (Math.Abs(world[1]) > 3 || Math.Abs(world[2]) > 3))
                text += $" The gimbal reads roll {world[1]:0.0}, pitch {world[2]:0.0} against gravity: the camera wasn't level, so the Sim gimbal will be off by that much; level it and recalibrate.";
            rt.Calib = new JsonObject { ["ok"] = true, ["time"] = Wall, ["reading"] = J(reading), ["text"] = text };
            Log.Info("gimbal calibrate: " + text);
        }
        catch (Exception e) { rt.Calib = new JsonObject { ["ok"] = false, ["time"] = Wall, ["text"] = "Recalibrate failed: " + e.Message }; Log.Info("gimbal calibrate failed: " + e.Message); }
        return rt.Calib;
    }

    static void SnapOne(JsonObject obj, Rt rt)
    {
        var read = (double[])rt.Read.Clone();
        read[0] = UnwrapYaw(read[0], Target(obj)[0]);
        SetTarget(obj, read);
    }

    // ------------------------------------------------------------ requests (routes, under Sim.Lock)
    public static bool RequestCalibrate(string oid)
    {
        if (Find(oid) == null) return false;
        var rt = RtFor(oid);
        rt.CalibReq = true;
        rt.Calib = new JsonObject { ["ok"] = null, ["time"] = Wall, ["text"] = "Reading the home pose…" };
        return true;
    }

    /// <summary>Move the real gimbal to the target, each joint its way (short / cw / ccw).</summary>
    public static bool RequestMove(Sim sim, string oid, JsonNode direction = null)
    {
        var obj = Find(oid); if (obj == null) return false;
        double dur = F((G(obj)["cfg"] as JsonObject)?["move_s"], 2);
        var rt = RtFor(oid);
        lock (rt.Requests) { rt.Requests.Clear(); rt.Requests.Add((Target(obj), dur, MoveDirsOf(direction))); }
        return true;
    }

    /// <summary>Snap sim to real: every reading gimbal takes its reading as its Sim target (J1 nearest the target).</summary>
    public static int SnapToReal()
    {
        if (_sim == null) return 0;
        int n = 0;
        foreach (var obj in GimbalObjects())
        {
            if (Aiming(obj)) continue;
            var rt = RtFor(obj["id"].ToString());
            if (!RealOk(obj["id"].ToString())) { rt.SnapUntil = Now + SnapWaitS; continue; }
            rt.SnapUntil = null; SnapOne(obj, rt); FollowNow(obj); n++;
        }
        return n;
    }

    /// <summary>Before a run (the arm going to the path start): every gimbal with frames moves to the track at t = 0, once
    /// the arm has stopped, then holds there until the run starts.</summary>
    public static int GoToInitialPose()
    {
        if (_sim == null) return 0;
        int n = 0;
        foreach (var obj in GimbalObjects())
        {
            var oid = obj["id"].ToString();
            var keys = KeysFor(oid);
            if (keys.Count == 0) continue;
            var st = StoredKeys(oid);
            if (st.Count > 0 && st[0].Live) continue;
            var ang = AnglesAt(keys, 0);
            var d = keys[0].Dir.Select(x => x == "" ? "short" : x).ToArray();
            SetTarget(obj, ang);
            RtFor(oid).InitialReq = (ClampAngles(ang), d, F((G(obj)["cfg"] as JsonObject)?["move_s"], 2), Now);
            n++;
        }
        return n;
    }

    /// <summary>(ok, why): every reading gimbal with frames is on its first frame (J1 / J3, and J2 unless held in joint drive).</summary>
    public static (bool ok, string why) AtInitialPose()
    {
        if (_sim == null) return (true, "");
        var notes = new List<string>();
        foreach (var obj in GimbalObjects())
        {
            var oid = obj["id"].ToString();
            var keys = StoredKeys(oid);
            if (keys.Count == 0 || !RealOk(oid) || keys[0].Live) continue;
            var rt = RtFor(oid); var r = rt.Read; var k = keys[0];
            var (m, _) = ModelOf(obj);
            var s = new Snap { Model = m, Tilt = HandleTilt(rt.RealRoot ?? Mount(obj)) };
            bool joint = JointMode(s, rt);
            var names = Axes.Select(a => m.Joints.FirstOrDefault(j => j.Sdk == a)?.Name ?? a).ToArray();
            var off = Enumerable.Range(0, 3).Select(i => Math.Abs(Wrap(r[i] - k.A[i]))).ToArray();
            var bad = (joint ? new[] { 0, 2 } : new[] { 0, 1, 2 }).Where(i => off[i] > StartTolDeg).ToList();
            var name = obj["name"]?.ToString() ?? oid;
            if (bad.Count > 0) return (false, $"{name} not at its first frame: " + string.Join(", ", bad.Select(i => $"{names[i]} off by {off[i]:0}°")));
            if (joint && off[1] > StartTolDeg) notes.Add($"{name} J2 is {off[1]:0}° off its first frame (not driven with the handle tilted)");
        }
        return (true, string.Join("; ", notes));
    }

    /// <summary>Settings / target / Look At from the Properties panel.</summary>
    public static bool Update(Sim sim, string oid, JsonObject data)
    {
        _sim ??= sim;
        var obj = Find(oid); if (obj == null) return false;
        var g = CleanGimbal(obj["gimbal"]);
        var dc = DefaultCfg();
        if (data["cfg"] is JsonObject c) foreach (var kv in c) if (dc.ContainsKey(kv.Key)) ((JsonObject)g["cfg"])[kv.Key] = kv.Value?.DeepClone();
        if (data["target"] != null) { g["target"] = data["target"].DeepClone(); RtFor(oid).AdoptRead = false; }
        if (data["look"] is JsonObject lk) { var look = (JsonObject)g["look"]; foreach (var kv in lk) look[kv.Key] = kv.Value?.DeepClone(); }
        if (g["collider"] == null && G(obj)["collider"] != null) g["collider"] = G(obj)["collider"].DeepClone();
        obj["gimbal"] = CleanGimbal(g);
        if (data["cfg"] is JsonObject c2 && c2.Any(kv => kv.Key is "script" or "interface" or "channel" or "bitrate" or "model")) RtFor(oid).NextTry = 0;
        FollowNow(obj);
        return true;
    }

    /// <summary>What the Properties panel shows.</summary>
    public static JsonObject Status(string oid)
    {
        var obj = _sim == null ? null : Find(oid);
        if (obj == null) return null;
        var rt = RtFor(oid);
        var g = CleanGimbal(obj["gimbal"]);
        var cfg = (JsonObject)g["cfg"];
        var (m, merr, _) = GimbalModel.Load(cfg["model"]?.ToString());
        string err = !rt.Connected ? "Angle read failed: not connected" + (rt.ConnErr != "" ? $" ({rt.ConnErr})" : "") : !rt.ReadOk ? "Angle read failed: " + (rt.ReadErr != "" ? rt.ReadErr : "no angles yet") : "";
        bool ok = RealOk(oid);
        var s = new Snap { Model = m, Tilt = HandleTilt(rt.RealRoot ?? Mount(obj)) };
        return new JsonObject
        {
            ["cfg"] = cfg.DeepClone(), ["target"] = g["target"]?.DeepClone(), ["script_path"] = ResolveScript(cfg),
            ["model"] = m.Status(cfg["model"]?.ToString(), merr), ["models"] = new JsonArray(GimbalModel.List().Select(f => (JsonNode)f).ToArray()),
            ["world"] = J(WorldAngles(obj, "sim")), ["world_real"] = ok ? J(WorldAngles(obj, "real")) : null,
            ["ik_err"] = rt.IkErr?[0], ["calib"] = rt.Calib?.DeepClone(),
            ["connected"] = rt.Connected, ["read"] = ok ? J(rt.Read) : null, ["read_ok"] = ok, ["part"] = _sim.SelectedObjId == oid ? _sim.GimbalPart : null,
            ["look"] = g["look"]?.DeepClone(), ["look_err"] = rt.LookErr, ["look_targets"] = new JsonArray(LookTargets(oid).Select(n => (JsonNode)n).ToArray()),
            ["read_age"] = rt.ReadAt > 0 ? Now - rt.ReadAt : null, ["read_err"] = err, ["cmd_err"] = rt.Connected ? rt.CmdErr : "",
            ["tilt"] = Math.Round(s.Tilt, 1), ["joint_drive"] = rt.Connected && JointMode(s, rt),
            ["keys"] = KeysJson(KeysFor(oid)), ["track_id"] = TrackId(oid),
            ["limits"] = new JsonObject { ["yaw"] = new JsonArray(-LimitsDeg[0], LimitsDeg[0]), ["roll"] = new JsonArray(-LimitsDeg[1], LimitsDeg[1]), ["pitch"] = new JsonArray(-LimitsDeg[2], LimitsDeg[2]) },
            ["joint_names"] = new JsonArray(Axes.Select(a => (JsonNode)(m.Joints.FirstOrDefault(j => j.Sdk == a)?.Name ?? a)).ToArray()),
            ["collider"] = g["collider"]?.DeepClone(),
        };
    }

    /// <summary>The last real run of each gimbal (its samples), for the speed export.</summary>
    public static JsonArray RunLogs()
    {
        var o = new JsonArray();
        if (_sim == null) return o;
        foreach (var obj in GimbalObjects())
            if (_rt.TryGetValue(obj["id"].ToString(), out var rt) && rt.RunLog != null)
            {
                var l = (JsonObject)rt.RunLog.DeepClone(); l["id"] = obj["id"].ToString(); l["name"] = obj["name"]?.DeepClone(); l["j1_sign"] = rt.J1Sign;
                o.Add(l);
            }
        return o;
    }
}
