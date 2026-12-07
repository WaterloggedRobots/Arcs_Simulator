using System.Text.Json;
using System.Text.Json.Nodes;
using ArcsSim.MathUtil;

namespace ArcsSim;

/// <summary>
/// Gimbal models from files (gimbal_model.py): joint axes, offsets and boxes, nothing built in. A model is a JSON file
/// in user_files/gimbal_models/ (dji_rs4.json); the Gimbal object stores only its file name (cfg "model"). Files are
/// re-read when they change on disk. Lengths in the file are mm, in the handle's frame with all joints at 0.
/// Kinematics: product of exponentials (joint k with unit axis w through point p turns by a: R = rot(w, a),
/// translation p - R p, in the frame of the joint before). The camera frame (z lens, x right, y image down) sits at
/// camera.origin on the last joint.
/// </summary>
public sealed class GimbalModel
{
    public static readonly string[] SdkKeys = { "yaw", "roll", "pitch" };
    public const string DefaultFile = "dji_rs4.json";

    public sealed class Joint
    {
        public string Name, Sdk, ViewName = "";
        public Vec3 Axis, View, Point;
        public double[] Range = { -180, 180 };
        public double Sign = 1, Offset, MaxDps = 360;
    }
    public sealed class Part
    {
        public int Link; public string Name, Kind;   // bar | sphere | box
        public Vec3 A, B, Center, Size; public double Width, Radius;
    }

    public string Name = "gimbal", Driver = "";
    public List<Joint> Joints = new();
    public int[] Aim = Array.Empty<int>();
    public Vec3 CamOrigin; public Quat CamQ = Quat.Identity;
    public List<Part> Parts = new();

    // ------------------------------------------------------------ files
    public static string ModelsDir => AppPaths.GimbalModelsDir;

    public static List<string> List()
    {
        try { return Directory.GetFiles(ModelsDir, "*.json").Select(System.IO.Path.GetFileName).OrderBy(f => f, StringComparer.Ordinal).ToList(); }
        catch { return new(); }
    }

    public static string PathOf(string name)
    {
        name = (name ?? "").Trim(); if (name == "") name = DefaultFile;
        return System.IO.Path.IsPathRooted(name) ? name : System.IO.Path.Combine(ModelsDir, name);
    }

    static Vec3 V(JsonNode n, string what, double scale = 1, Vec3? def = null)
    {
        if (n == null) { if (def is Vec3 d) return d; throw new InvalidDataException(what + " needs 3 numbers"); }
        var a = (n as JsonArray)?.Select(x => x?.GetValue<double>() ?? 0).ToArray();
        if (a == null || a.Length != 3) throw new InvalidDataException(what + " needs 3 numbers");
        return new Vec3(a[0], a[1], a[2]) * scale;
    }
    static double Dn(JsonNode n, double def) { try { return n == null ? def : n.GetValue<double>(); } catch { return double.TryParse(n?.ToString(), System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out var v) ? v : def; } }

    /// <summary>A model (metres, unit axes) from a file's JSON. Throws InvalidDataException.</summary>
    public static GimbalModel Parse(JsonObject raw)
    {
        const double mm = 0.001;
        var m = new GimbalModel { Name = raw["name"]?.ToString() ?? "gimbal", Driver = raw["driver"]?.ToString() ?? "" };
        int i = 0;
        foreach (var jn in (raw["joints"] as JsonArray ?? new JsonArray()).OfType<JsonObject>())
        {
            var axis = V(jn["axis"], $"joint {i + 1} axis");
            if (axis.Length < 1e-9) throw new InvalidDataException($"joint {i + 1} axis is zero");
            var sdk = jn["sdk"]?.ToString() ?? SdkKeys[Math.Min(i, 2)];
            if (!SdkKeys.Contains(sdk)) throw new InvalidDataException($"joint {i + 1} sdk must be one of yaw, roll, pitch");
            var view = jn["view"] != null ? V(jn["view"], $"joint {i + 1} view") : i == 0 ? new Vec3(0, 0, -1) : -axis;
            if (view.Length < 1e-9) throw new InvalidDataException($"joint {i + 1} view is zero");
            var rng = jn["range"] as JsonArray;
            m.Joints.Add(new Joint
            {
                Name = jn["name"]?.ToString() ?? "J" + (i + 1), Sdk = sdk, Axis = axis.Normalized(), View = view.Normalized(),
                ViewName = jn["view_name"]?.ToString() ?? (i == 0 ? "from the hand end" : ""),
                Point = V(jn["point"], $"joint {i + 1} point", mm, Vec3.Zero),
                Range = rng is { Count: >= 2 } ? new[] { Dn(rng[0], -180), Dn(rng[1], 180) } : new[] { -180.0, 180 },
                Sign = Dn(jn["sign"], 1) < 0 ? -1 : 1, Offset = Dn(jn["offset"], 0), MaxDps = Dn(jn["max_dps"], 360) is var md && md != 0 ? md : 360,
            });
            i++;
        }
        if (m.Joints.Count == 0) throw new InvalidDataException("no joints");
        var cam = raw["camera"] as JsonObject ?? new JsonObject();
        var lens = V(cam["lens"], "camera lens", 1, new Vec3(1, 0, 0)).Normalized();
        var right = V(cam["right"], "camera right", 1, new Vec3(0, -1, 0));
        right -= lens * right.Dot(lens);
        if (right.Length < 1e-6) throw new InvalidDataException("camera right is along the lens");
        right = right.Normalized();
        var down = lens.Cross(right);
        m.CamQ = FromColumns(right, down, lens);
        m.CamOrigin = V(cam["origin"], "camera origin", mm, Vec3.Zero);
        var names = m.Joints.Select(j => j.Name).ToList();
        var aimNames = (raw["aim_joints"] as JsonArray)?.Select(x => x?.ToString()).ToList() ?? new List<string> { names[0], names[^1] };
        m.Aim = aimNames.Where(n => names.Contains(n)).Take(2).Select(n => names.IndexOf(n)).ToArray();
        foreach (var p in (raw["parts"] as JsonArray ?? new JsonArray()).OfType<JsonObject>())
        {
            int link = (int)Dn(p["link"], 0);
            if (link < 0 || link > m.Joints.Count) throw new InvalidDataException($"part {p["name"]}: link {link} out of range");
            var part = new Part { Link = link, Name = p["name"]?.ToString() ?? "part" };
            if (p["from"] != null && p["to"] != null) { part.Kind = "bar"; part.A = V(p["from"], "part from", mm); part.B = V(p["to"], "part to", mm); part.Width = Dn(p["width"], 20) * mm; }
            else if (p["radius"] != null) { part.Kind = "sphere"; part.Center = V(p["center"], "part center", mm, Vec3.Zero); part.Radius = Dn(p["radius"], 10) * mm; }
            else { part.Kind = "box"; part.Center = V(p["center"], "part center", mm, Vec3.Zero); part.Size = V(p["size"], "part size", mm, new Vec3(0.02, 0.02, 0.02)); }
            m.Parts.Add(part);
        }
        return m;
    }

    /// <summary>A gimbal with no usable model file: three plain axes through the mount, no parts.</summary>
    public static readonly GimbalModel Fallback = MakeFallback();
    static GimbalModel MakeFallback()
    {
        var m = Parse(JsonNode.Parse("""{"joints":[{"sdk":"yaw","axis":[0,0,-1]},{"sdk":"roll","axis":[1,0,0]},{"sdk":"pitch","axis":[0,-1,0]}],"camera":{"lens":[1,0,0],"right":[0,-1,0]}}""")!.AsObject());
        m.Name = "no model";
        return m;
    }

    static readonly Dictionary<string, (DateTime mtime, GimbalModel model, string err)> _cache = new();

    /// <summary>(model, error, mtime): re-read when the file changes; any problem gives the fallback and the error.</summary>
    public static (GimbalModel model, string err, DateTime? mtime) Load(string name)
    {
        var path = PathOf(name);
        DateTime mt;
        try { if (!File.Exists(path)) return (Fallback, "model file not found: " + path, null); mt = File.GetLastWriteTimeUtc(path); }
        catch { return (Fallback, "model file not found: " + path, null); }
        lock (_cache)
        {
            if (_cache.TryGetValue(path, out var hit) && hit.mtime == mt) return (hit.model ?? Fallback, hit.err, mt);
            GimbalModel model = null; string err = "";
            try { model = Parse(JsonNode.Parse(File.ReadAllText(path))!.AsObject()); }
            catch (Exception e) { err = $"model {System.IO.Path.GetFileName(path)}: {e.Message}"; Log.Info("gimbal " + err); }
            _cache[path] = (mt, model, err);
            return (model ?? Fallback, err, mt);
        }
    }

    // ------------------------------------------------------------ maths
    static Quat QAxis(Vec3 axis, double deg) => Quat.AxisAngle(axis.Normalized(), deg * MathX.Deg);

    static Quat FromColumns(Vec3 c0, Vec3 c1, Vec3 c2)
    {
        var m = new double[3, 3];
        for (int r = 0; r < 3; r++) { m[r, 0] = c0[r]; m[r, 1] = c1[r]; m[r, 2] = c2[r]; }
        return Quat.FromMatrix(m).Normalized();
    }

    /// <summary>Rotation turning direction a onto direction b.</summary>
    public static Quat Between(Vec3 a, Vec3 b)
    {
        a = a.Normalized(); b = b.Normalized();
        double c = a.Dot(b);
        if (c < -0.999999)
        {
            var perp = a.Cross(Vec3.UnitX); if (perp.Length < 1e-6) perp = a.Cross(Vec3.UnitY);
            return QAxis(perp, 180);
        }
        var v = a.Cross(b);
        return new Quat(1 + c, v.X, v.Y, v.Z).Normalized();
    }

    static double Wrap(double a) { a = (a + 180) % 360; if (a < 0) a += 360; return a - 180; }

    /// <summary>Model joint angles (model order) from stored [yaw, roll, pitch] readings: sign * reading + offset.</summary>
    public double[] JointValues(double[] target)
    {
        var t = new double[3]; if (target != null) for (int i = 0; i < Math.Min(3, target.Length); i++) t[i] = target[i];
        return Joints.Select(j => j.Sign * t[Array.IndexOf(SdkKeys, j.Sdk)] + j.Offset).ToArray();
    }

    /// <summary>Model angles -> stored [yaw, roll, pitch] readings (in ±180).</summary>
    public double[] StoredValues(double[] angles)
    {
        var o = new double[3];
        for (int k = 0; k < Joints.Count; k++) { var j = Joints[k]; o[Array.IndexOf(SdkKeys, j.Sdk)] = Wrap((angles[k] - j.Offset) * j.Sign); }
        return o;
    }

    public (Quat q, Vec3 p) JointLocal(int k, double deg)
    {
        var j = Joints[k]; var q = QAxis(j.Axis, deg);
        return (q, j.Point - q.Rotate(j.Point));
    }

    /// <summary>Camera (wxyz, position) in the handle frame for joint angles (model order).</summary>
    public (Quat q, Vec3 p) CameraPose(double[] angles)
    {
        var q = Quat.Identity; var p = Vec3.Zero;
        for (int k = 0; k < Joints.Count; k++)
        {
            var (lq, lp) = JointLocal(k, k < angles.Length ? angles[k] : 0);
            p += q.Rotate(lp); q = (q * lq).Normalized();
        }
        return ((q * CamQ).Normalized(), p + q.Rotate(CamOrigin));
    }

    /// <summary>Poses of link 0 (handle) .. link n in the handle frame.</summary>
    public List<(Quat q, Vec3 p)> LinkPoses(double[] angles)
    {
        var q = Quat.Identity; var p = Vec3.Zero;
        var o = new List<(Quat, Vec3)> { (q, p) };
        for (int k = 0; k < Joints.Count; k++)
        {
            var (lq, lp) = JointLocal(k, k < angles.Length ? angles[k] : 0);
            p += q.Rotate(lp); q = (q * lq).Normalized();
            o.Add((q, p));
        }
        return o;
    }

    public sealed record WorldPart(string Kind, Vec3 C, Quat Q, Vec3 Half, double R, int Link);

    /// <summary>The parts in the world (links >= minLink), boxes and spheres grown by margin: colliders and drawing.</summary>
    public List<WorldPart> WorldParts(double[] angles, Pose mount, double margin = 0, int minLink = 1)
    {
        var links = LinkPoses(angles);
        var o = new List<WorldPart>();
        foreach (var part in Parts)
        {
            if (part.Link < minLink) continue;
            var (lq, lp) = links[part.Link];
            var wq = (mount.Q * lq).Normalized();
            Vec3 W(Vec3 v) => mount.Apply(lp + lq.Rotate(v));
            switch (part.Kind)
            {
                case "sphere": o.Add(new("sphere", W(part.Center), wq, new Vec3(part.Radius, part.Radius, part.Radius), part.Radius + margin, part.Link)); break;
                case "bar":
                    var d = part.B - part.A; double L = Math.Max(d.Length, 1e-4);
                    o.Add(new("box", W((part.A + part.B) / 2), (wq * Between(Vec3.UnitX, d)).Normalized(), new Vec3(L / 2 + margin, part.Width / 2 + margin, part.Width / 2 + margin), 0, part.Link)); break;
                default: o.Add(new("box", W(part.Center), wq, part.Size / 2 + new Vec3(margin, margin, margin), 0, part.Link)); break;
            }
        }
        return o;
    }

    // ------------------------------------------------------------ aim / IK
    /// <summary>Stored [yaw, roll, pitch] pointing the lens at worldTarget, turning only the aim joints (from prev, others
    /// at 0). Null when the target is at the camera.</summary>
    public double[] AimAt(Pose mount, Vec3 worldTarget, double[] prev)
    {
        var tgt = mount.Q.Inverse().Rotate(worldTarget - mount.P);
        var basev = JointValues(prev);
        var ai = Aim.Length > 0 ? Aim : new[] { 0, Joints.Count - 1 };
        var zero = new double[Joints.Count];
        var (_, p0) = CameraPose(zero);
        if ((tgt - p0).Length < 1e-6) return null;
        double Cost(double[] x)
        {
            var a = (double[])zero.Clone();
            for (int i = 0; i < ai.Length; i++) a[ai[i]] = x[i];
            var (q, p) = CameraPose(a);
            var d = tgt - p; var n = d.Length;
            if (n < 1e-6) return 0;
            return 1 - q.Rotate(Vec3.UnitZ).Dot(d / n);
        }
        var starts = new List<double[]> { ai.Select(k => basev[k]).ToArray() };
        foreach (var a in new[] { -135.0, -45, 45, 135 }) foreach (var b in new[] { -60.0, 0, 60 }) starts.Add(new[] { a, b }.Take(ai.Length).ToArray());
        (double f, double dist, double[] x)? best = null;
        for (int s = 0; s < starts.Count; s++)
        {
            var (x, f) = NelderMead(Cost, starts[s], 0.01, 1e-9, 400);
            double dist = ai.Select((k, i) => Math.Abs(Wrap(x[i] - basev[k]))).Sum();
            f = Math.Round(f, 6);
            if (best == null || f < best.Value.f || (f == best.Value.f && dist < best.Value.dist)) best = (f, dist, x);
            if (f < 1e-8 && s == 0) break;
        }
        var outA = (double[])zero.Clone();
        for (int i = 0; i < ai.Length; i++) outA[ai[i]] = Wrap(best.Value.x[i]);
        return StoredValues(outA);
    }

    /// <summary>Joint angles (stored order) turning the camera to camWorld with the handle at mountQ, nearest prev.
    /// Returns (angles, error in degrees: 0 when reachable).</summary>
    public (double[] angles, double err) Ik(Quat mountQ, Quat camWorld, double[] prev)
    {
        var want = (mountQ.Normalized().Inverse() * camWorld).Normalized();
        var basev = JointValues(prev);
        double[] Resid(double[] x)
        {
            var (q, _) = CameraPose(x);
            var d = q.Inverse() * want; if (d.W < 0) d = new Quat(-d.W, -d.X, -d.Y, -d.Z);
            var v = new Vec3(d.X, d.Y, d.Z); double s = v.Length, ang = 2 * Math.Atan2(s, d.W);
            var rv = s > 1e-12 ? v / s * ang : v * 2;
            var r = new double[3 + x.Length];
            r[0] = rv.X / MathX.Deg; r[1] = rv.Y / MathX.Deg; r[2] = rv.Z / MathX.Deg;
            for (int i = 0; i < x.Length; i++) r[3 + i] = 0.002 * (x[i] - basev[i]);
            return r;
        }
        var starts = new List<double[]> { basev };
        for (int k = 0; k < basev.Length; k++) foreach (var dv in new[] { 180.0, -180, 90, -90 }) { var s = (double[])basev.Clone(); s[k] += dv; starts.Add(s); }
        (double err, double dist, double[] x, double e)? best = null;
        for (int si = 0; si < starts.Count; si++)
        {
            var x = Lm(Resid, starts[si], 400);
            var (q, _) = CameraPose(x);
            double err = QAngle(q, want);
            double dist = x.Select((a, i) => Math.Abs(Wrap(a - basev[i]))).Sum();
            double er = Math.Round(err, 2);
            if (best == null || er < best.Value.err || (er == best.Value.err && dist < best.Value.dist)) best = (er, dist, x, err);
            if (err < 0.01 && si == 0) break;
        }
        return (StoredValues(best.Value.x), best.Value.e);
    }

    static double QAngle(Quat a, Quat b) { double d = Math.Abs(a.Normalized().Dot(b.Normalized())); return 2 * Math.Acos(Math.Min(1, d)) / MathX.Deg; }

    /// <summary>Nelder-Mead minimiser (scipy's defaults, roughly).</summary>
    static (double[] x, double f) NelderMead(Func<double[], double> f, double[] x0, double xatol, double fatol, int maxIter)
    {
        int n = x0.Length;
        var pts = new double[n + 1][]; var fv = new double[n + 1];
        pts[0] = (double[])x0.Clone();
        for (int i = 0; i < n; i++) { var p = (double[])x0.Clone(); p[i] = p[i] != 0 ? p[i] * 1.05 : 0.00025; pts[i + 1] = p; }
        for (int i = 0; i <= n; i++) fv[i] = f(pts[i]);
        for (int it = 0; it < maxIter; it++)
        {
            var idx = Enumerable.Range(0, n + 1).OrderBy(i => fv[i]).ToArray();
            pts = idx.Select(i => pts[i]).ToArray(); fv = idx.Select(i => fv[i]).ToArray();
            double xs = 0; for (int i = 1; i <= n; i++) for (int k = 0; k < n; k++) xs = Math.Max(xs, Math.Abs(pts[i][k] - pts[0][k]));
            if (xs <= xatol && fv.Skip(1).Max(v => Math.Abs(v - fv[0])) <= fatol) break;
            var c = new double[n]; for (int i = 0; i < n; i++) for (int k = 0; k < n; k++) c[k] += pts[i][k] / n;
            double[] At(double t) { var r = new double[n]; for (int k = 0; k < n; k++) r[k] = c[k] + t * (pts[n][k] - c[k]); return r; }
            var xr = At(-1); var fr = f(xr);
            if (fr < fv[0]) { var xe = At(-2); var fe = f(xe); if (fe < fr) { pts[n] = xe; fv[n] = fe; } else { pts[n] = xr; fv[n] = fr; } continue; }
            if (fr < fv[n - 1]) { pts[n] = xr; fv[n] = fr; continue; }
            var xc = fr < fv[n] ? At(-0.5) : At(0.5); var fc = f(xc);
            if (fc < Math.Min(fr, fv[n])) { pts[n] = xc; fv[n] = fc; continue; }
            for (int i = 1; i <= n; i++) { for (int k = 0; k < n; k++) pts[i][k] = pts[0][k] + 0.5 * (pts[i][k] - pts[0][k]); fv[i] = f(pts[i]); }
        }
        int b = Array.IndexOf(fv, fv.Min());
        return (pts[b], fv[b]);
    }

    /// <summary>Levenberg-Marquardt on a residual vector, numeric Jacobian.</summary>
    static double[] Lm(Func<double[], double[]> f, double[] x0, int maxEval)
    {
        var x = (double[])x0.Clone(); int n = x.Length;
        var r = f(x); double cost = r.Sum(v => v * v), lambda = 1e-3; int evals = 1;
        while (evals < maxEval)
        {
            var J = new double[r.Length, n];
            for (int k = 0; k < n; k++)
            {
                var xp = (double[])x.Clone(); double h = 1e-6 * Math.Max(1, Math.Abs(x[k])); xp[k] += h;
                var rp = f(xp); evals++;
                for (int i = 0; i < r.Length; i++) J[i, k] = (rp[i] - r[i]) / h;
            }
            var A = new double[n, n]; var g = new double[n];
            for (int a = 0; a < n; a++) { for (int c = 0; c < n; c++) { double s = 0; for (int i = 0; i < r.Length; i++) s += J[i, a] * J[i, c]; A[a, c] = s; } double gs = 0; for (int i = 0; i < r.Length; i++) gs += J[i, a] * r[i]; g[a] = -gs; }
            bool improved = false;
            for (int tries = 0; tries < 10 && evals < maxEval; tries++)
            {
                var Ad = (double[,])A.Clone(); for (int a = 0; a < n; a++) Ad[a, a] += lambda * Math.Max(A[a, a], 1e-9);
                double[] step;
                try { step = MathX.Solve(Ad, g); } catch { lambda *= 10; continue; }
                if (step == null) { lambda *= 10; continue; }
                var xn = x.Select((v, i) => v + step[i]).ToArray();
                var rn = f(xn); evals++; double cn = rn.Sum(v => v * v);
                if (cn < cost)
                {
                    bool small = step.Max(Math.Abs) < 1e-10 * (1 + x.Max(Math.Abs)) || cost - cn < 1e-10 * cost;
                    x = xn; r = rn; cost = cn; lambda = Math.Max(lambda / 10, 1e-12); improved = true;
                    if (small) return x;
                    break;
                }
                lambda *= 10;
            }
            if (!improved) break;
        }
        return x;
    }

    // ------------------------------------------------------------ world orientation <-> joints
    /// <summary>A camera's world [yaw, pitch, roll] in degrees (camera frame: z lens, x right, y image down).</summary>
    public static double[] WorldYpr(Quat camWorld)
    {
        var f = camWorld.Rotate(Vec3.UnitZ); var r = camWorld.Rotate(Vec3.UnitX);
        double pitch = Math.Asin(Math.Clamp(f.Z, -1, 1)) / MathX.Deg;
        double yaw = Math.Sqrt(f.X * f.X + f.Y * f.Y) > 1e-6 ? Math.Atan2(f.Y, f.X) / MathX.Deg : 0;
        double y = yaw * MathX.Deg;
        var r0 = new Vec3(Math.Sin(y), -Math.Cos(y), 0); var u0 = r0.Cross(f);
        double roll = Math.Atan2(-r.Dot(u0), r.Dot(r0)) / MathX.Deg;
        return new[] { yaw, pitch, roll };
    }

    /// <summary>Camera world wxyz for yaw / pitch / roll (WorldYpr's inverse).</summary>
    public static Quat WorldQ(double yaw, double pitch, double roll)
    {
        double y = yaw * MathX.Deg, p = pitch * MathX.Deg, r = roll * MathX.Deg;
        var f = new Vec3(Math.Cos(p) * Math.Cos(y), Math.Cos(p) * Math.Sin(y), Math.Sin(p));
        var r0 = new Vec3(Math.Sin(y), -Math.Cos(y), 0); var u0 = r0.Cross(f);
        var right = r0 * Math.Cos(r) - u0 * Math.Sin(r);
        var down = f.Cross(right);
        return FromColumns(right, down, f);
    }

    // ------------------------------------------------------------ calibration: the home pose
    /// <summary>The camera in the home pose, in the world: lens +x, right -y, image down -z.</summary>
    public static Quat HomeWorldQ => FromColumns(new Vec3(0, -1, 0), new Vec3(0, 0, -1), new Vec3(1, 0, 0));

    /// <summary>({sdk: offset}, error deg): offsets that put the camera, at reading [yaw, roll, pitch], looking along world
    /// +x, level, no roll, with the handle at mountQ. Signs and axes stay.</summary>
    public (Dictionary<string, double> offsets, double err) HomeOffsets(double[] reading, Quat mountQ)
    {
        var plain = new GimbalModel { Name = Name, Driver = Driver, Aim = Aim, CamOrigin = CamOrigin, CamQ = CamQ, Parts = Parts,
            Joints = Joints.Select(j => new Joint { Name = j.Name, Sdk = j.Sdk, ViewName = j.ViewName, Axis = j.Axis, View = j.View, Point = j.Point, Range = j.Range, Sign = 1, Offset = 0, MaxDps = j.MaxDps }).ToList() };
        var (angles, err) = plain.Ik(mountQ, HomeWorldQ, new double[3]);
        var o = new Dictionary<string, double>();
        for (int k = 0; k < Joints.Count; k++)
        {
            var j = Joints[k];
            o[j.Sdk] = Math.Round(Wrap(angles[Array.IndexOf(SdkKeys, j.Sdk)] - j.Sign * reading[Array.IndexOf(SdkKeys, j.Sdk)]), 2);
        }
        return (o, err);
    }

    /// <summary>Set joint fields in a model file: updates = {sdk: {field: value}}. Copies are kept first: file.orig the
    /// first time (never overwritten) and file.date-time.bak each time.</summary>
    public static string WriteJoints(string name, Dictionary<string, Dictionary<string, double>> updates, string note)
    {
        var path = PathOf(name);
        var raw = JsonNode.Parse(File.ReadAllText(path))!.AsObject();
        foreach (var j in (raw["joints"] as JsonArray ?? new JsonArray()).OfType<JsonObject>())
            if (j["sdk"]?.ToString() is string sdk && updates.TryGetValue(sdk, out var u))
            {
                foreach (var kv in u) j[kv.Key] = kv.Value;
                j["calibrated"] = note;
            }
        if (!File.Exists(path + ".orig")) File.Copy(path, path + ".orig");
        File.Copy(path, path + DateTime.Now.ToString(".yyyyMMdd-HHmmss") + ".bak", true);
        var tmp = path + ".tmp";
        File.WriteAllText(tmp, raw.ToJsonString(new JsonSerializerOptions { WriteIndented = true }));
        File.Move(tmp, path, true);
        return path;
    }

    /// <summary>The model's parts as the 3D view draws them: per part, its link, kind and local transform data.</summary>
    public JsonObject Status(string file, string err) => new()
    {
        ["file"] = string.IsNullOrEmpty(file) ? DefaultFile : file, ["name"] = Name, ["error"] = err ?? "", ["ok"] = string.IsNullOrEmpty(err),
        ["joints"] = new JsonArray(Joints.Select(j => (JsonNode)new JsonObject { ["name"] = j.Name, ["sdk"] = j.Sdk, ["range"] = new JsonArray(j.Range[0], j.Range[1]), ["view"] = j.ViewName }).ToArray()),
        ["folder"] = ModelsDir,
    };
}
