using System.Globalization;
using System.Text.Json.Nodes;
using ArcsSim.MathUtil;
using ArcsSim.Runtime;

namespace ArcsSim.Blocks;

/// <summary>A value a block gives: a number, a condition, a pose [x y z rx ry rz] (base frame, m and rad), six joints (rad), a text, None, or what a Python function returned (list | none).</summary>
public sealed class ProgVal
{
    public string Kind;          // num | bool | pose | joints | text | list | none
    public double N; public double[] V;
    /// <summary>pose: the joints it was made from (joints to pose, a saved point), to show the sim arm exactly so.</summary>
    public double[] Q;
    public string S;
    public static ProgVal Text(string s) => new() { Kind = "text", S = s ?? "" };
    public static ProgVal None => new() { Kind = "none", S = "None" };
    public static ProgVal Num(double n) => new() { Kind = "num", N = n };
    public static ProgVal Bool(bool b) => new() { Kind = "bool", N = b ? 1 : 0 };
    public static ProgVal Pose(double[] p, double[] q = null) => new() { Kind = "pose", V = p, Q = q };
    public static ProgVal Joints(double[] q) => new() { Kind = "joints", V = q };
    /// <summary>A Python function's result: numbers, conditions and texts as such, lists of numbers with V.</summary>
    public static ProgVal Py(JsonNode j)
    {
        if (j == null) return None;
        switch (j.GetValueKind())
        {
            case System.Text.Json.JsonValueKind.True: return Bool(true);
            case System.Text.Json.JsonValueKind.False: return Bool(false);
            case System.Text.Json.JsonValueKind.Number: return Num(Sim.Num(j) ?? 0);
            case System.Text.Json.JsonValueKind.String: return Text(j.ToString());
        }
        var v = (j as JsonArray)?.Select(x => x?.GetValueKind() == System.Text.Json.JsonValueKind.Number ? Sim.Num(x) : null).ToList();
        return new() { Kind = "list", V = v != null && v.All(x => x != null) ? v.Select(x => x.Value).ToArray() : null, S = Lit(j) };
    }

    /// <summary>JSON as Python writes it.</summary>
    static string Lit(JsonNode j) => j switch
    {
        null => "None",
        JsonArray a => "[" + string.Join(", ", a.Select(Lit)) + "]",
        JsonObject o => "{" + string.Join(", ", o.Select(k => ProgBlocks.PyText(k.Key) + ": " + Lit(k.Value))) + "}",
        _ => j.GetValueKind() switch { System.Text.Json.JsonValueKind.True => "True", System.Text.Json.JsonValueKind.False => "False", System.Text.Json.JsonValueKind.String => ProgBlocks.PyText(j.ToString()), _ => j.ToJsonString() },
    };
    static string R(double v) => double.IsFinite(v) ? v.ToString("R", CultureInfo.InvariantCulture) : "float('nan')";
    /// <summary>The value as a Python argument: poses in m and rad, joints in rad.</summary>
    public string PyLit() => Kind switch { "text" => ProgBlocks.PyText(S), "list" or "none" => S, "bool" => True ? "True" : "False", "num" => R(N), _ => "[" + string.Join(", ", V.Select(R)) + "]" };

    public bool True => N != 0;

    /// <summary>Equal, with numbers to within a billionth (0.1 + 0.2 = 0.3). None only equals None; a list of numbers can equal a pose or joints.</summary>
    public bool Same(ProgVal o)
    {
        if (Kind == "none" || o.Kind == "none") return Kind == o.Kind;
        if (Kind is "num" or "bool" && o.Kind is "num" or "bool") return Math.Abs(N - o.N) < 1e-9;
        if (V != null && o.V != null) return (Kind == o.Kind || Kind == "list" || o.Kind == "list") && V.Length == o.V.Length && V.Zip(o.V).All(p => Math.Abs(p.First - p.Second) < 1e-9);
        return ToString() == o.ToString();
    }

    static string F(double v, string f) { var s = v.ToString(f, CultureInfo.InvariantCulture); return s.TrimStart('-').Trim('0', '.') == "" ? s.TrimStart('-') : s; }
    public override string ToString() => Kind switch
    {
        "text" or "list" or "none" => S,
        "bool" => True ? "True" : "False",
        "pose" => $"x {F(V[0], "0.000")}  y {F(V[1], "0.000")}  z {F(V[2], "0.000")} m\nrx {F(V[3] / MathX.Deg, "0.0")}  ry {F(V[4] / MathX.Deg, "0.0")}  rz {F(V[5] / MathX.Deg, "0.0")}°",
        "joints" => $"J1 {F(V[0] / MathX.Deg, "0.0")}  J2 {F(V[1] / MathX.Deg, "0.0")}  J3 {F(V[2] / MathX.Deg, "0.0")}°\nJ4 {F(V[3] / MathX.Deg, "0.0")}  J5 {F(V[4] / MathX.Deg, "0.0")}  J6 {F(V[5] / MathX.Deg, "0.0")}°",
        _ => N.ToString("0.####", CultureInfo.InvariantCulture),
    };
}

/// <summary>Something in the program can't be done: shown on the block.</summary>
public class ProgError : Exception
{
    public readonly string Block;
    /// <summary>Every empty input when that is what is wrong, this one first.</summary>
    public List<ProgError> All;
    public ProgError(string block, string message) : base(message) { Block = block; }
}

/// <summary>Trouble with the robot itself, or in another part of the program: a try block doesn't hold it.</summary>
public sealed class ProgFault : ProgError { public ProgFault(string block, string message) : base(block, message) { } }

/// <summary>A value that is only known while the program runs (a variable, an end effector input).</summary>
public sealed class ProgUnknown : Exception { }

/// <summary>A Python function has to be called to go on: the runner does it outside Sim.Lock and works the value out again.</summary>
public sealed class ProgPyCall : Exception
{
    public readonly JsonObject Block; public readonly string Args;
    public ProgPyCall(JsonObject block, string args) { Block = block; Args = args; }
}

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
    public Func<string, string, bool> CamIs; public Func<bool> Moving; public Func<double> Timer;
    /// <summary>What the Python functions of the value being worked out gave, by block.</summary>
    public Dictionary<string, ProgVal> PyDone;
    /// <summary>Told every value worked out: (block id, block type, value).</summary>
    public Action<string, string, ProgVal> Note;

    public ProgEval(Sim s, double[] q) { S = s; SetQ(q); }
    public void SetQ(double[] q) { Q = MathX.Copy(q); Pose = S.AuboPose(S.Kin.Fk(q)); }
    public void SetPose(double[] p) { Pose = p; Q = null; }

    /// <summary>The joints that reach a pose, from the solution nearest `seed`, or null.</summary>
    public double[] Ik(double[] pose, double[] seed) => S.Kin.IkBest(S.WorldFromAubo(pose), seed, 1e-4, 5e-4);

    /// <summary>The joints along the straight line between two poses, from the joints q0 at the first; ProgError when the arm can't go that way.</summary>
    public List<double[]> LineWay(string id, double[] q0, double[] from, double[] to, ProgMove mv)
    {
        var a = Of(from); var b = Of(to);
        return ToolWay(q0, mv, u => new Pose(Vec3.Lerp(a.P, b.P, u), Quat.Slerp(a.Q, b.Q, u)),
            () => new ProgError(id, "the arm can't reach along this straight line (try move joints)"), () => new ProgError(id, "this straight line passes a singularity or a joint limit (try move joints)"));
    }

    /// <summary>Joints every 5 mm / 1° of the tool's way (`at`: where it is after a part of it, 0 to 1), each solved from the one before.</summary>
    public List<double[]> ToolWay(double[] q0, ProgMove mv, Func<double, Pose> at, Func<ProgError> unreachable, Func<ProgError> singular)
    {
        int n = (int)Math.Clamp(Math.Ceiling(Math.Max(mv.Dist / 0.005, mv.Turn / MathX.Deg)), 1, 2000);
        var o = new List<double[]> { q0 };
        for (int i = 1; i <= n; i++)
        {
            double u = (double)i / n;
            var p = S.ArmBase * at(u);
            var q = S.Kin.Ik(p, o[^1], 1e-4, 5e-4);
            if (q == null) throw unreachable();
            q = S.Kin.UnwrapToward(q, o[^1]);
            if (!S.Kin.WithinLimits(q) || MathX.MaxAbsDiff(q, o[^1]) > 20 * MathX.Deg) throw singular();
            o.Add(q);
        }
        return o;
    }

    /// <summary>Is there IK for both poses, and (line) for every step of the straight line between them, as a move to block goes?</summary>
    bool Solvable(ProgVal a, ProgVal b, bool line)
    {
        if ((a.Q ?? Ik(a.V, QNow())) is not double[] q0) return false;
        if (!line) return b.Q != null || Ik(b.V, q0) != null;
        var mv = ProgMove.Line(a.V, b.V, 100);
        try { return mv.Nothing || LineWay(null, q0, a.V, b.V, mv) != null; } catch (ProgError) { return false; }
    }

    double[] QNow() => Q ?? (Q = Ik(Pose, S.SimQ)) ?? S.SimQ;

    /// <summary>What an input holds: its block's value, else its typed number.</summary>
    public ProgVal In(JsonObject b, string key)
    {
        var item = ProgBlocks.SlotsOf(b).First(i => i.Key == key);
        if (ProgBlocks.Plugged(b, key) is JsonObject p) return As(Eval(p), item.Accepts, ProgBlocks.Id(b));
        if (item.Accepts == "text") return ProgVal.Text(ProgBlocks.Text(ProgBlocks.SlotOf(b, key)?["v"]));
        if (item.Literal) return ProgVal.Num(Sim.Num(ProgBlocks.SlotOf(b, key)?["v"]) ?? item.Def);
        throw new ProgError(ProgBlocks.Id(b), ProgBlocks.Needs(item.Accepts));
    }
    public double N(JsonObject b, string key)
    {
        var v = As(In(b, key), "num", ProgBlocks.Id(b)).N;
        return double.IsFinite(v) ? v : throw new ProgError(ProgBlocks.Id(b), "not a number");
    }

    /// <summary>What a Python function returned, as the kind of value an input needs.</summary>
    ProgVal As(ProgVal v, string accepts, string id)
    {
        string got() => v.ToString() is { Length: > 60 } l ? l[..60] + "…" : v.ToString();
        if (v.Kind == "none" && accepts is "num" or "speed" or "pose" or "aimat" or "point" or "joints") throw new ProgError(id, "got None here: check for it with an if block first, or use a try block");
        switch (accepts)
        {
            case "num" or "speed" when v.Kind is not ("num" or "bool"):
                return v.Kind == "text" && double.TryParse(v.S, NumberStyles.Float, CultureInfo.InvariantCulture, out var d) ? ProgVal.Num(d) : throw new ProgError(id, $"needs a number, but got {got()}");
            case "bool" when v.Kind is not ("num" or "bool"): return ProgVal.Bool(v.Kind == "none" ? false : v.S is not ("" or "[]" or "{}"));
            case "pose" or "aimat" or "point" when v.Kind != "pose" && !(accepts == "point" && v.Kind == "joints"):
                return v.Kind == "list" && v.V?.Length == 6 ? ProgVal.Pose(v.V) : throw new ProgError(id, $"needs a pose, a list of 6 numbers (x, y, z in m, rx, ry, rz in rad), but got {got()}");
            case "joints" when v.Kind != "joints":
                return v.Kind == "list" && v.V?.Length == 6 ? ProgVal.Joints(Limits(id, v.V)) : throw new ProgError(id, $"needs joint angles, a list of 6 numbers (rad), but got {got()}");
        }
        return v;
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
            case "ik":   // thousands of steps on a long line: not worked out again at every edit
                return Live ? ProgVal.Bool(Solvable(In(b, "a"), In(b, "b"), b["way"]?.ToString() != "end pose only")) : throw new ProgUnknown();
            case "cam_is": return Live ? ProgVal.Bool(CamIs(ProgBlocks.Plugged(b, "cam")?["ref"]?.ToString() ?? throw new ProgError(id, ProgBlocks.Needs("cam")), b["state"]?.ToString())) : throw new ProgUnknown();
            case "not": return ProgVal.Bool(!In(b, "a").True);
            case "logic":
            {
                // like Python: the second one isn't looked at when the first decides ("p ≠ None and x of p > 0")
                bool x = In(b, "a").True;
                return ProgVal.Bool(b["op"]?.ToString() == "or" ? x || In(b, "b").True : x && In(b, "b").True);
            }
            case "is_moving": return Live ? ProgVal.Bool(Moving()) : throw new ProgUnknown();
            case "timer": return Live ? ProgVal.Num(Math.Round(Timer(), 3)) : throw new ProgUnknown();
            case "py_func" or "py_call":
            {
                if (!Live) throw new ProgUnknown();
                if (PyDone != null && PyDone.TryGetValue(id, out var got)) return got;
                var args = new List<string>();
                foreach (var a in ProgBlocks.SlotsOf(b))
                    if (ProgBlocks.Plugged(b, a.Key) is JsonObject p) args.Add(Eval(p).PyLit());
                    else if (ProgBlocks.PyArg(ProgBlocks.Text(ProgBlocks.SlotOf(b, a.Key)?["v"])) is { Length: > 0 } t) args.Add(t);
                throw new ProgPyCall(b, string.Join(", ", args));
            }
            case "cmp":
            {
                if (b["op"]?.ToString() is "=" or "≠") return ProgVal.Bool(In(b, "a").Same(In(b, "b")) == (b["op"].ToString() == "="));
                double x = N(b, "a"), y = N(b, "b"); bool eq = Math.Abs(x - y) < 1e-9;   // 0.1 + 0.2 = 0.3
                return ProgVal.Bool(b["op"]?.ToString() switch { "<" => x < y && !eq, ">" => x > y && !eq, "≤" => x < y || eq, _ => x > y || eq });
            }
            case "arith":
            {
                double x = N(b, "a"), y = N(b, "b"); var op = b["op"]?.ToString();
                if (op == "÷" && y == 0) throw new ProgError(id, "divides by 0");
                return ProgVal.Num(op switch { "-" => x - y, "×" => x * y, "÷" => x / y, _ => x + y });
            }
            case "mod":
            {
                double x = N(b, "a"), y = N(b, "b");
                if (y == 0) throw new ProgError(id, "divides by 0");
                return ProgVal.Num(x - y * Math.Floor(x / y));   // the sign of the divisor, like Python's %
            }
            case "fn":
            {
                double x = N(b, "a"); var op = b["op"]?.ToString();
                if (op == "square root" && x < 0) throw new ProgError(id, "no square root of a negative number");
                return ProgVal.Num(op switch
                {
                    "round down" => Math.Floor(x), "round up" => Math.Ceiling(x), "absolute" => Math.Abs(x), "square root" => Math.Sqrt(x),
                    "sin" => Math.Round(Math.Sin(x * MathX.Deg), 12), "cos" => Math.Round(Math.Cos(x * MathX.Deg), 12), "tan" => Math.Round(Math.Tan(x * MathX.Deg), 12), _ => Math.Round(x, MidpointRounding.AwayFromZero),
                });
            }
            case "minmax": { double x = N(b, "a"), y = N(b, "b"); return ProgVal.Num(b["op"]?.ToString() == "max" ? Math.Max(x, y) : Math.Min(x, y)); }
            case "random":
            {
                double x = N(b, "a"), y = N(b, "b"); if (x > y) (x, y) = (y, x);
                if (!Live) throw new ProgUnknown();
                return ProgVal.Num(x == Math.Floor(x) && y == Math.Floor(y) && y - x > 1 && y - x < 1e15 ? x + Random.Shared.NextInt64((long)(y - x) + 1) : x + Random.Shared.NextDouble() * (y - x));
            }
            case "pose_part":
            {
                int i = Array.IndexOf(new[] { "x", "y", "z", "rx", "ry", "rz" }, b["part"]?.ToString());
                return ProgVal.Num(In(b, "p").V[Math.Max(0, i)] / (i < 3 ? 1 : MathX.Deg));
            }
            case "joint_part": return ProgVal.Num(In(b, "q").V[(b["part"]?.ToString() ?? "J1")[1] - '1'] / MathX.Deg);
            case "var":
            {
                if (!Live) throw new ProgUnknown();
                var name = b["name"]?.ToString() ?? "";
                return Vars.TryGetValue(name, out var v) ? v : throw new ProgError(id, $"\"{name}\" has no value yet: set it first");
            }
            case "none": return ProgVal.None;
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
                if (S.PrimaryTargetPos() is not Vec3 t) return Live ? ProgVal.None : throw new ProgUnknown();
                var l = S.ArmBase.Inverse().Apply(t);
                return ProgVal.Pose(new[] { l.X, l.Y, l.Z, Pose[3], Pose[4], Pose[5] });
            }
            case "sim_pose" or "real_pose":
            {
                var q = Sim.Arr(b["q"]);
                if (q == null || q.Length < S.Kin.Dof) throw new ProgError(id, ProgBlocks.NoArmPose(b));
                q = q.Take(S.Kin.Dof).ToArray();
                return ProgVal.Pose(S.AuboPose(S.Kin.Fk(q)), q);
            }
            case "saved":
            {
                var rid = b["ref"]?.ToString();
                var rec = S.ListSimPoses().OfType<JsonObject>().FirstOrDefault(p => p["id"]?.ToString() == rid);
                // a point since deleted keeps the joints it was dragged in with
                var q = Sim.Arr(rec?["q"]) ?? Sim.Arr(b["q"]);
                if (q == null || q.Length < S.Kin.Dof) throw new ProgError(id, "this saved point is gone");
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
    public static ProgMove Arc(double length, double turn, double pct) => new ProgMove { Dist = length, Turn = turn }.At(pct);
    public static ProgMove Spline(double turn, double pct) => new ProgMove { Joint = true, Turn = turn }.At(pct);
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
