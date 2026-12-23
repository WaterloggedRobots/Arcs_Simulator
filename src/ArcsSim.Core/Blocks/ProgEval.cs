using System.Globalization;
using System.Text.Json.Nodes;
using ArcsSim.MathUtil;
using ArcsSim.Runtime;

namespace ArcsSim.Blocks;

/// <summary>A value a block gives: a number, a condition, a pose [x y z rx ry rz] (base frame, m and rad), six joints (rad), or a text.</summary>
public sealed class ProgVal
{
    public string Kind;          // num | bool | pose | joints | text
    public double N; public double[] V;
    /// <summary>pose: the joints it was made from (joints to pose, a saved point), to show the sim arm exactly so.</summary>
    public double[] Q;
    public string S;
    public static ProgVal Text(string s) => new() { Kind = "text", S = s ?? "" };
    public static ProgVal Num(double n) => new() { Kind = "num", N = n };
    public static ProgVal Bool(bool b) => new() { Kind = "bool", N = b ? 1 : 0 };
    public static ProgVal Pose(double[] p, double[] q = null) => new() { Kind = "pose", V = p, Q = q };
    public static ProgVal Joints(double[] q) => new() { Kind = "joints", V = q };
    public bool True => N != 0;

    static string F(double v, string f) { var s = v.ToString(f, CultureInfo.InvariantCulture); return s.TrimStart('-').Trim('0', '.') == "" ? s.TrimStart('-') : s; }
    public override string ToString() => Kind switch
    {
        "text" => S,
        "bool" => True ? "True" : "False",
        "pose" => $"x {F(V[0], "0.000")}  y {F(V[1], "0.000")}  z {F(V[2], "0.000")} m\nrx {F(V[3] / MathX.Deg, "0.0")}  ry {F(V[4] / MathX.Deg, "0.0")}  rz {F(V[5] / MathX.Deg, "0.0")}°",
        "joints" => $"J1 {F(V[0] / MathX.Deg, "0.0")}  J2 {F(V[1] / MathX.Deg, "0.0")}  J3 {F(V[2] / MathX.Deg, "0.0")}°\nJ4 {F(V[3] / MathX.Deg, "0.0")}  J5 {F(V[4] / MathX.Deg, "0.0")}  J6 {F(V[5] / MathX.Deg, "0.0")}°",
        _ => N.ToString("0.####", CultureInfo.InvariantCulture),
    };
}

/// <summary>Something in the program can't be done: shown on the block.</summary>
public sealed class ProgError : Exception
{
    public readonly string Block;
    public ProgError(string block, string message) : base(message) { Block = block; }
}

/// <summary>A value that is only known while the program runs (a variable, an end effector input).</summary>
public sealed class ProgUnknown : Exception { }

/// <summary>
/// Works out value blocks. The same code serves the running program and the results shown while editing
/// (<see cref="Live"/> false: variables and end effector inputs are unknown). Call under Sim.Lock.
/// </summary>
public sealed class ProgEval
{
    public readonly Sim S;
    public bool Live;
    public Dictionary<string, ProgVal> Vars = new();
    /// <summary>Where the arm is at this point of the program: its pose, and its joints (worked out from the pose when null).</summary>
    public double[] Pose, Q;
    public Func<int, bool> ReadEe;
    /// <summary>Told every value worked out: (block id, block type, value).</summary>
    public Action<string, string, ProgVal> Note;

    /// <summary>Told when something is not as wanted but the program can go on: (block id, message).</summary>
    public Action<string, string> Warn;

    public ProgEval(Sim s, double[] q) { S = s; SetQ(q); }
    public void SetQ(double[] q) { Q = MathX.Copy(q); Pose = S.AuboPose(S.Kin.Fk(q)); }
    public void SetPose(double[] p) { Pose = p; Q = null; }

    /// <summary>The joints that reach a pose, from the solution nearest `seed`, or null.</summary>
    public double[] Ik(double[] pose, double[] seed) => S.Kin.IkBest(S.WorldFromAubo(pose), seed, 1e-4, 5e-4);

    double[] QNow() => Q ?? (Q = Ik(Pose, S.SimQ)) ?? S.SimQ;

    /// <summary>What an input holds: its block's value, else its typed number.</summary>
    public ProgVal In(JsonObject b, string key)
    {
        var item = ProgBlocks.Get(ProgBlocks.Type(b)).Slots.First(i => i.Key == key);
        if (ProgBlocks.Plugged(b, key) is JsonObject p) return Eval(p);
        if (item.Accepts == "text") return ProgVal.Text(ProgBlocks.Text(ProgBlocks.SlotOf(b, key)?["v"]));
        if (item.Literal) return ProgVal.Num(Sim.Num(ProgBlocks.SlotOf(b, key)?["v"]) ?? item.Def);
        throw new ProgError(ProgBlocks.Id(b), ProgBlocks.Needs(item.Accepts));
    }
    public double N(JsonObject b, string key)
    {
        var v = In(b, key).N;
        return double.IsFinite(v) ? v : throw new ProgError(ProgBlocks.Id(b), "not a number");
    }

    public ProgVal Eval(JsonObject b)
    {
        var v = EvalOne(b);
        Note?.Invoke(ProgBlocks.Id(b), ProgBlocks.Type(b), v);
        return v;
    }

    double Angle(JsonObject b) => b["units"]?.ToString() == "rad" ? 1 : MathX.Deg;
    double[] SixJoints(JsonObject b) { var k = Angle(b); return Enumerable.Range(1, 6).Select(i => N(b, "j" + i) * k).ToArray(); }

    ProgVal EvalOne(JsonObject b)
    {
        var id = ProgBlocks.Id(b); var type = ProgBlocks.Type(b);
        switch (type)
        {
            case "true": return ProgVal.Bool(true);
            case "false": return ProgVal.Bool(false);
            case "target_seen": return ProgVal.Bool(S.PrimaryTargetPos() != null);
            case "not": return ProgVal.Bool(!In(b, "a").True);
            case "logic":
            {
                bool x = In(b, "a").True, y = In(b, "b").True;
                return ProgVal.Bool(b["op"]?.ToString() == "or" ? x || y : x && y);
            }
            case "cmp":
            {
                double x = N(b, "a"), y = N(b, "b"); bool eq = Math.Abs(x - y) < 1e-9;   // 0.1 + 0.2 = 0.3
                return ProgVal.Bool(b["op"]?.ToString() switch { "≠" => !eq, "<" => x < y && !eq, ">" => x > y && !eq, "≤" => x < y || eq, "≥" => x > y || eq, _ => eq });
            }
            case "arith":
            {
                double x = N(b, "a"), y = N(b, "b"); var op = b["op"]?.ToString();
                if (op == "÷" && y == 0) throw new ProgError(id, "divides by 0");
                return ProgVal.Num(op switch { "-" => x - y, "×" => x * y, "÷" => x / y, _ => x + y });
            }
            case "var":
            {
                if (!Live) throw new ProgUnknown();
                var name = b["name"]?.ToString() ?? "";
                return Vars.TryGetValue(name, out var v) ? v : throw new ProgError(id, $"\"{name}\" has no value yet: set it first");
            }
            case "number": return ProgVal.Num(N(b, "v"));
            case "ee_read":
            {
                if (!Live) throw new ProgUnknown();
                double n = N(b, "n");
                if (n < 1 || n > 4 || n != Math.Floor(n)) throw new ProgError(id, "the end effector outputs are 1 to 4");
                return ProgVal.Bool(ReadEe((int)n - 1));
            }
            case "text": return In(b, "v");
            case "join": return ProgVal.Text(In(b, "a").ToString() + In(b, "b"));
            case "obj" or "path": throw new ProgUnknown();   // only read by the block it is plugged into
            case "pose":
            {
                var k = Angle(b);
                return ProgVal.Pose(new[] { N(b, "x"), N(b, "y"), N(b, "z"), N(b, "rx") * k, N(b, "ry") * k, N(b, "rz") * k });
            }
            case "joint_pose": { var q = Limits(id, SixJoints(b)); return ProgVal.Pose(S.AuboPose(S.Kin.Fk(q)), q); }
            case "joints": return ProgVal.Joints(Limits(id, SixJoints(b)));
            case "offset_joints": return ProgVal.Joints(Limits(id, In(b, "a").V.Zip(In(b, "b").V, (x, y) => x + y).ToArray()));
            case "pose_joints":
            {
                var p = In(b, "p");
                return ProgVal.Joints(p.Q ?? Ik(p.V, QNow()) ?? throw new ProgError(id, "the arm can't reach this pose"));
            }
            case "offset":
            {
                double[] x = In(b, "a").V, y = In(b, "b").V;
                var px = Of(x); var py = Of(y);
                // tool: along the first pose's own axes. base: positions add up, the second rotation turns about the base's axes
                return ProgVal.Pose(To(b["frame"]?.ToString() == "tool" ? px * py : new Pose(px.P + py.P, (py.Q * px.Q).Normalized())));
            }
            case "cur": return ProgVal.Pose((double[])Pose.Clone(), Q);
            case "target":
            {
                if (S.PrimaryTargetPos() is not Vec3 t)
                {
                    Warn?.Invoke(id, "no primary target: the arm's own pose is used");
                    return ProgVal.Pose((double[])Pose.Clone(), Q);
                }
                var l = S.ArmBase.Inverse().Apply(t);
                return ProgVal.Pose(new[] { l.X, l.Y, l.Z, Pose[3], Pose[4], Pose[5] });
            }
            case "saved":
            {
                var rid = b["ref"]?.ToString();
                var rec = S.ListSimPoses().OfType<JsonObject>().FirstOrDefault(p => p["id"]?.ToString() == rid);
                var q = Sim.Arr(rec?["q"]) ?? (rid == "real" ? null : Sim.Arr(b["q"]));   // a point since deleted keeps the joints it was dragged in with
                if (q == null || q.Length < S.Kin.Dof) throw new ProgError(id, rid == "real" ? "the robot isn't connected" : "this saved point is gone");
                q = q.Take(S.Kin.Dof).ToArray();
                return ProgVal.Pose(S.AuboPose(S.Kin.Fk(q)), q);
            }
        }
        throw new ProgError(id, "not a value block");
    }

    double[] Limits(string id, double[] q)
    {
        for (int i = 0; i < Math.Min(q.Length, S.Kin.Dof); i++)
            if (q[i] < S.Kin.Lower[i] - 1e-6 || q[i] > S.Kin.Upper[i] + 1e-6)
                throw new ProgError(id, $"J{i + 1} is outside its limits ({S.Kin.Lower[i] / MathX.Deg:0} to {S.Kin.Upper[i] / MathX.Deg:0}°)");
        return q;
    }

    public static Pose Of(double[] p) => new(new Vec3(p[0], p[1], p[2]), Quat.FromRpy(p[3], p[4], p[5]));
    public static double[] To(Pose p) { var r = p.Q.ToRpy(); return new[] { p.P.X, p.P.Y, p.P.Z, r.X, r.Y, r.Z }; }
}

/// <summary>
/// One move at a speed %: a trapezoid along whichever of position / rotation (or, for joints, the joint that turns most)
/// takes longest; the rest keeps step with it. 100 % is <see cref="MaxMps"/> and 60°/s (AUBO's own moveLine / moveJoint defaults).
/// </summary>
public sealed class ProgMove
{
    public static double MaxMps = 0.25;
    public const double LinAcc = 1.2, MaxRad = 60 * MathX.Deg, RadAcc = 80 * MathX.Deg;
    public bool Joint;
    /// <summary>Distance (m) and turn (rad); a joint move only has the turn of its busiest joint.</summary>
    public double Dist, Turn;
    /// <summary>The speed and acceleration to send: m/s, or rad/s for a joint move and for one that only turns the tool.</summary>
    public double V, A;
    public double T;
    double _l, _v, _a;

    public bool Nothing => Dist < 1e-5 && Turn < 1e-4;

    static double Time(double l, double v, double a) => l <= 0 ? 0 : l <= v * v / a ? 2 * Math.Sqrt(l / a) : l / v + v / a;

    public static ProgMove Line(double[] a, double[] b, double pct)
    {
        var pa = ProgEval.Of(a); var pb = ProgEval.Of(b);
        return new ProgMove { Dist = (pb.P - pa.P).Length, Turn = pa.Q.AngleTo(pb.Q) }.At(pct);
    }
    public static ProgMove Joints(double[] a, double[] b, double pct) => new ProgMove { Joint = true, Turn = MathX.MaxAbsDiff(a, b) }.At(pct);

    public ProgMove At(double pct)
    {
        double p = Math.Clamp(pct, 0.0001, 100) / 100;
        double tl = Time(Dist, p * MaxMps, LinAcc), tr = Time(Turn, p * MaxRad, RadAcc);
        bool turn = tr > tl;
        (_l, _v, _a) = turn ? (Turn, p * MaxRad, RadAcc) : (Dist, p * MaxMps, LinAcc);
        T = Math.Max(tl, tr);
        // moveLine takes m/s unless the tool moves under 1 mm, then rad/s (AUBO's JSON-RPC guide)
        double k = turn && !Joint && Dist >= 1e-3 ? Dist / Turn : 1;
        V = _v * k; A = _a * k;
        if (!turn && !Joint && Dist < 1e-3 && Turn > 1e-4) { V = _v * Turn / Dist; A = _a * Turn / Dist; }
        return this;
    }

    /// <summary>How much of the move is done at time t (0 to 1).</summary>
    public double U(double t)
    {
        if (_l <= 0 || t >= T) return 1;
        if (t <= 0) return 0;
        double ta = Math.Min(_v / _a, T / 2), vp = _a * ta;
        double s = t < ta ? _a * t * t / 2 : t < T - ta ? _a * ta * ta / 2 + vp * (t - ta) : _l - _a * (T - t) * (T - t) / 2;
        return Math.Clamp(s / _l, 0, 1);
    }

    /// <summary>The speed % that makes the move take t seconds (100 when it can't be that quick, `quick` = its shortest time).</summary>
    public double PctFor(double t, out double quick)
    {
        quick = At(100).T;
        if (t <= quick) return 100;
        double lo = 0.0001, hi = 100;
        for (int i = 0; i < 60; i++) { double m = (lo + hi) / 2; if (At(m).T > t) lo = m; else hi = m; }
        return hi;
    }
}
