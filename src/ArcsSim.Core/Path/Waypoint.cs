using System.Text.Json.Nodes;
using ArcsSim.MathUtil;

namespace ArcsSim.Path;

/// <summary>One keyframe of the arm path (a dict in waypoints.waypoints in Python).</summary>
public sealed class Waypoint
{
    public Vec3 Pos;                 // Sim Arm Cursor position (flange + cursor offset), world
    public Quat Wxyz = Quat.Identity;
    public double? T;
    public double[] Q;               // joints at this waypoint (rad)
    public string Name = "";
    public double AddedAt;
    public string Mode = "arc";
    public bool ForceFk, QDirty;
    /// <summary>The joints were typed in (Properties › FK): the bake keeps them as they are and does not re-solve them by IK.</summary>
    public bool JointsSet;
    public string AddedFrom;
    public Vec3? OutCtrl, InCtrl;    // Bezier handles (world); null = thirds
    public JsonObject TrackObject;
    public string ClipId, ClipName, ClipPath; public bool ClipLocked, ClipHead;
    public string Transition; public JsonNode TransC1, TransC2, Smooth; public double? LinSpeed;
    /// <summary>Sample frames of the span from here whose time was set by hand (drag, Smooth): (arc fraction u, time fraction of the span).</summary>
    public List<(double u, double f)> SampleLocks = new();
    /// <summary>Manual profile: sample frames of the span from here held at an absolute path time (arc fraction u, time t).</summary>
    public List<(double u, double t)> ManualTimes = new();
    /// <summary>"speed" profile: accel / decel points of the span from here (fractions of its time).</summary>
    public double? SpeedA, SpeedD;
    /// <summary>Look At blend block of the span from here (fractions of its time), between two targets; null = the whole span.</summary>
    public double[] LookBlend;

    public Waypoint Clone()
    {
        var w = (Waypoint)MemberwiseClone();
        w.Q = MathX.Copy(Q);
        w.TrackObject = TrackObject?.DeepClone() as JsonObject;
        w.TransC1 = TransC1?.DeepClone(); w.TransC2 = TransC2?.DeepClone(); w.Smooth = Smooth?.DeepClone();
        w.SampleLocks = new List<(double u, double f)>(SampleLocks);
        w.ManualTimes = new List<(double u, double t)>(ManualTimes);
        w.LookBlend = LookBlend == null ? null : (double[])LookBlend.Clone();
        return w;
    }

    static JsonArray Arr(double[] a) => a == null ? null : new JsonArray(a.Select(v => (JsonNode)v).ToArray());

    /// <summary>The saved-file record (file_manage._build_doc_one).</summary>
    public JsonObject ToJson(int i, int n, double? dur, double[] ik) => new()
    {
        ["name"] = string.IsNullOrEmpty(Name) ? $"Waypoint {i}" : Name,
        ["added_at"] = AddedAt,
        ["t"] = T,
        ["dur"] = dur,
        ["ik"] = Arr(ik),
        ["joints"] = Arr(Q),
        ["mode"] = Mode,
        ["pos"] = Pos.ToJson(),
        ["wxyz"] = Wxyz.ToJson(),
        ["out_ctrl_pos"] = i == n - 1 || OutCtrl == null ? null : OutCtrl.Value.ToJson(),
        ["in_ctrl_pos"] = i == 0 || InCtrl == null ? null : InCtrl.Value.ToJson(),
        ["force_fk"] = ForceFk,
        ["q_dirty"] = QDirty,
        ["joints_set"] = JointsSet,
        ["ik_stale"] = false,
        ["added_from"] = AddedFrom,
        ["track_object"] = TrackObject?.DeepClone(),
        ["is_waypoint"] = true,
        ["clip_id"] = ClipId, ["clip_path"] = ClipPath, ["clip_name"] = ClipName,
        ["clip_locked"] = ClipLocked, ["clip_head"] = ClipHead,
        ["transition"] = Transition, ["lin_speed"] = LinSpeed, ["smooth"] = Smooth?.DeepClone(),
        ["trans_c1"] = TransC1?.DeepClone(), ["trans_c2"] = TransC2?.DeepClone(),
        ["speed_a"] = SpeedA, ["speed_d"] = SpeedD,
        ["look_blend"] = LookBlend == null ? null : new JsonArray(LookBlend.Select(v => (JsonNode)v).ToArray()),
        ["manual_times"] = ManualTimes.Count == 0 ? null : new JsonArray(ManualTimes.Select(l => (JsonNode)new JsonArray(l.u, l.t)).ToArray()),
        ["sample_locks"] = SampleLocks.Count == 0 ? null : new JsonArray(SampleLocks.Select(l => (JsonNode)new JsonArray(l.u, l.f)).ToArray()),
    };

    static double[] D(JsonNode n) => n is JsonArray a ? a.Select(x => ArcsSim.Runtime.Sim.Num(x) ?? 0.0).ToArray() : null;
    static string S(JsonNode n) => n?.ToString();

    public static Waypoint FromJson(JsonObject o)
    {
        var w = new Waypoint
        {
            Pos = Vec3.From(D(o["pos"])),
            Wxyz = Quat.From(D(o["wxyz"])),
            T = ArcsSim.Runtime.Sim.Num(o["t"]),
            Q = D(o["joints"] ?? o["q"]),
            Name = S(o["name"]) ?? "",
            AddedAt = ArcsSim.Runtime.Sim.Num(o["added_at"]) ?? 0,
            ForceFk = o["force_fk"] is JsonNode f && (bool)f,
            QDirty = o["q_dirty"] is JsonNode qd && (bool)qd,
            JointsSet = o["joints_set"] is JsonNode js && (bool)js,
            AddedFrom = S(o["added_from"]),
            TrackObject = o["track_object"]?.DeepClone() as JsonObject,
            ClipId = S(o["clip_id"]), ClipName = S(o["clip_name"]), ClipPath = S(o["clip_path"]),
            ClipLocked = o["clip_locked"] is JsonNode cl && (bool)cl, ClipHead = o["clip_head"] is JsonNode ch && (bool)ch,
            Transition = S(o["transition"]), LinSpeed = Runtime.Sim.Num(o["lin_speed"]),
            Smooth = o["smooth"]?.DeepClone(), TransC1 = o["trans_c1"]?.DeepClone(), TransC2 = o["trans_c2"]?.DeepClone(),
        };
        if (o["sample_locks"] is JsonArray sl)
            foreach (var l in sl) if (D(l) is double[] uf && uf.Length >= 2) w.SampleLocks.Add((uf[0], uf[1]));
        w.SpeedA = ArcsSim.Runtime.Sim.Num(o["speed_a"]); w.SpeedD = ArcsSim.Runtime.Sim.Num(o["speed_d"]);
        if (D(o["look_blend"]) is double[] lb && lb.Length >= 2) w.LookBlend = lb.Take(2).ToArray();
        if (o["manual_times"] is JsonArray mt)
            foreach (var l in mt) if (D(l) is double[] ut && ut.Length >= 2) w.ManualTimes.Add((ut[0], ut[1]));
        if (D(o["out_ctrl_pos"]) is double[] oc) w.OutCtrl = Vec3.From(oc);
        if (D(o["in_ctrl_pos"]) is double[] ic) w.InCtrl = Vec3.From(ic);
        return w;
    }
}

/// <summary>One baked frame of a span.</summary>
public sealed class Sample
{
    public Vec3 Pos; public Quat Wxyz;
    public double U;          // arc fraction 0..1 inside its span
    public double? T;
    public double[] Q;
    public Sample Clone() { var s = (Sample)MemberwiseClone(); s.Q = MathX.Copy(Q); return s; }
}

/// <summary>Speed figures between two samples (a "hop" / micro span on the timeline).</summary>
public sealed class Hop
{
    public double T0, T1, Dt, LinM, Speed, Limit, Acc, AccLimit;
    public bool Over, OverVel, OverAcc;
    public int Joint, AccJoint; public double Dps, MaxDps, LinAcc;
    public double[] Speeds, Accs;   // every joint (rad/s, rad/s²), for the overspeed report
    public JsonObject ToJson(string status) => new()
    {
        ["t0"] = T0, ["t1"] = T1, ["status"] = status, ["speed"] = Speed, ["lin_m"] = LinM,
        ["lin_mps"] = Dt > 1e-9 ? LinM / Dt : null, ["acc"] = Acc, ["over"] = Over, ["dt"] = Dt,
        // hover hint: the joint closest to its limit, for speed and for acceleration (rad/s, rad/s²)
        ["lin_acc"] = LinAcc, ["joint"] = Joint, ["limit"] = Limit, ["acc_joint"] = AccJoint, ["acc_limit"] = AccLimit,
        ["over_vel"] = OverVel, ["over_acc"] = OverAcc,
    };
}

/// <summary>The span between waypoint i and i + 1 (path_bake.segments[i]).</summary>
public sealed class Segment
{
    public string Status = "pending";   // pending | ok | fail
    public string Timing = "uncalc";    // uncalc | ok | too_fast
    public List<Sample> Samples = new();
    public List<Hop> Hops = new();
    public string Error;
    public string Sig;                  // what the samples were built from (ends + handles)
    public bool LimitFail;
    public List<(double t, double[] q, Vec3 pos, Quat wxyz)> Dense;   // dense IK points (Sim.Dense.cs)
    public string DenseSig, DenseTried;
    /// <summary>Solved in joint space (Force FK, or a keyframe with typed-in joints the path could not reach by IK).</summary>
    public bool JointSpace;
}
