using System.Reflection;
using System.Text.Json.Nodes;
using ArcsSim.MathUtil;
using ArcsSim.Robot;

namespace ArcsSim.Runtime;

/// <summary>
/// Several Aubo Arms in one scene (arms.py). Each arm has its own robot model, base, cursors, waypoints,
/// bake, playback, real-arm connection and undo; the rest of the code keeps that state in Sim fields written
/// for one arm. As in the Python app, every arm keeps its own copy of those fields (<see cref="PerArmFields"/>)
/// and the arm being worked on is swapped in:
/// - <see cref="ActivateArm"/>: the arm the window edits (picking its cursor, base or waypoints, or picking
///   it in Robot Settings). Outside <see cref="UsingArm"/> the active arm is always the loaded one.
/// - <see cref="UsingArm"/>: run some code as another arm for a moment (ticks, playback, the scene frame,
///   files), then swap back. Callers hold <see cref="Lock"/>.
/// Scene objects, saved points and paths, tracks and the selection of objects stay shared.
/// The default arm keeps the plain ids ("sim", "sim_bot", "real"); the others add "@&lt;arm id&gt;".
/// </summary>
public sealed partial class Sim
{
    public const string DefaultArmId = "arm0", DefaultArmName = "Aubo Arm";
    static readonly string[] ArmBuiltins = { "sim", "sim_bot", "real" };

    static readonly string[] PerArmFieldNames =
    {
        "ModelId", "Urdf", "Kin", "ArmBase", "SimQ", "RealQ", "SimCursorPos", "SimCursorWxyz", "SimGizmo", "JointVelDeg", "JointAccDeg",
        "Waypoints", "_wpLabel", "SelectedIdx", "SelectedWpIdxs", "SelectedSample", "SelectedCtrl", "_undo", "_redo", "_base", "_baseStr", "_segCache", "_segCacheOrder", "_dragOpen", "PendingBreak",
        "Segments", "LastBakeError", "SimTrack", "BotCollider", "_hulls", "_hullsFor", "DenseNote",
        "_simAimer", "_streamer", "_streamBot", "_smooth",
        "Pb", "Rp", "Robot", "ArmState", "Holding", "HoldArrived", "_holdMode", "_holdQ", "_holdFollows", "_playSamples", "LinSim", "LinReal", "RealTrace", "_lastMotion",
        "_modelVersion", "_modelFor", "_burn", "SimCamera", "_realLink", "LookBars",
    };
    static readonly FieldInfo[] PerArmFields = PerArmFieldNames
        .Select(n => typeof(Sim).GetField(n, BindingFlags.Instance | BindingFlags.Public | BindingFlags.NonPublic)
                     ?? throw new MissingFieldException(nameof(Sim), n)).ToArray();

    sealed class ArmRec { public string Id, Name; public object[] State; }
    readonly List<ArmRec> _armList = new() { new ArmRec { Id = DefaultArmId, Name = DefaultArmName } };
    string _activeArm = DefaultArmId, _loadedArm = DefaultArmId;
    int _armSeq, _armDepth; bool _armSticky;
    static int _modelSeq;

    /// <summary>Real-arm link state per arm (the reader thread's reconnect timer).</summary>
    sealed class RealLink { public double NextTry, NextState; public bool WasUp; }
    RealLink _realLink = new();

    public string ActiveArm => _activeArm;
    public string LoadedArm => _loadedArm;
    public bool IsDefaultArm => _loadedArm == DefaultArmId;
    public IReadOnlyList<string> ArmIds => _armList.Select(a => a.Id).ToList();
    public bool ArmExists(string aid) => _armList.Any(a => a.Id == aid);
    public string ArmName(string aid = null) => _armList.FirstOrDefault(a => a.Id == (aid ?? _loadedArm))?.Name ?? "";
    ArmRec Arm(string aid) => _armList.First(a => a.Id == aid);

    /// <summary>Scene id of an arm's built-in item ("sim", "sim_bot", "real").</summary>
    public string CId(string b, string aid = null) { aid ??= _loadedArm; return aid == DefaultArmId ? b : b + "@" + aid; }

    /// <summary>"sim@arm2" -> ("sim", "arm2"); "sim" -> ("sim", "arm0"); anything else -> (id, null).</summary>
    public (string b, string aid) SplitArmId(string id)
    {
        var s = id ?? ""; int at = s.IndexOf('@');
        var b = at < 0 ? s : s[..at]; var aid = at < 0 ? "" : s[(at + 1)..];
        b = b switch { "sim_cursor" => "sim", "real_cursor" => "real", "bot" => "sim_bot", _ => b };
        if (!ArmBuiltins.Contains(b)) return (s, null);
        if (aid == "") return (b, DefaultArmId);
        return (b, ArmExists(aid) ? aid : null);
    }

    object[] StoreArmFields() => PerArmFields.Select(f => f.GetValue(this)).ToArray();
    void RestoreArmFields(object[] s) { for (int i = 0; i < PerArmFields.Length; i++) PerArmFields[i].SetValue(this, s[i]); }

    void SwapArm(string aid)
    {
        if (aid == _loadedArm || !ArmExists(aid)) return;
        Arm(_loadedArm).State = StoreArmFields();
        RestoreArmFields(Arm(aid).State);
        _loadedArm = aid;
    }

    public readonly struct ArmScope : IDisposable
    {
        readonly Sim _s; readonly string _prev;
        public ArmScope(Sim s, string prev) { _s = s; _prev = prev; }
        public void Dispose()
        {
            if (_s == null) return;
            _s._armDepth--;
            if (_s._armSticky) { _s.SwapArm(_s._activeArm); if (_s._armDepth == 0) _s._armSticky = false; }
            else if (_s.ArmExists(_prev)) _s.SwapArm(_prev);
            else _s.SwapArm(_s._activeArm);
        }
    }

    /// <summary>Run as arm aid until the scope ends (under Lock).</summary>
    public ArmScope UsingArm(string aid)
    {
        var prev = _loadedArm;
        _armDepth++;
        SwapArm(aid != null && ArmExists(aid) ? aid : _loadedArm);
        return new ArmScope(this, prev);
    }

    /// <summary>Run f as every arm in turn: [(arm id, result)].</summary>
    public List<(string aid, T r)> EachArm<T>(Func<T> f)
    {
        var o = new List<(string, T)>();
        foreach (var aid in ArmIds) using (UsingArm(aid)) o.Add((aid, f()));
        return o;
    }

    /// <summary>Make aid the arm the window edits. True when it changed.</summary>
    public bool ActivateArm(string aid)
    {
        if (!ArmExists(aid)) return false;
        if (aid == _activeArm) { SwapArm(aid); if (_armDepth > 0) _armSticky = true; return false; }
        SwapArm(_activeArm);
        // leave the old arm: its waypoint selection and gizmo go
        SelectedIdx = null; SelectedWpIdxs.Clear(); SelectedSample = null; SelectedCtrl = null; SimGizmo = false;
        SelKind = null; MeasurePick.Clear();
        SwapArm(aid);
        _activeArm = aid;
        if (_armDepth > 0) _armSticky = true;
        Log.Info($"arms: active {aid} {ArmName(aid)}");
        Version++;
        return true;
    }

    string NextArmName()
    {
        var used = _armList.Select(a => a.Name).ToHashSet();
        int n = 1; while (used.Contains($"{DefaultArmName} {n}")) n++;
        return $"{DefaultArmName} {n}";
    }

    /// <summary>Next to the last arm, so a new one does not stand inside another.</summary>
    Vec3 FreeArmSpot()
    {
        var ys = EachArm(() => ArmBase.P.Y).Select(r => r.r).ToList();
        return new Vec3(0, ys.Count == 0 ? 1.0 : ys.Max() + 1.0, 0);
    }

    /// <summary>A new Aubo Arm with its own robot and cursors; sim only until it has an IP.</summary>
    public string AddArm(string name = null, string aid = null, Vec3? pos = null, Quat? wxyz = null, string model = null, string ip = null, int? port = null, bool activate = true)
    {
        if (aid == null || ArmExists(aid))
        {
            do aid = "arm" + (++_armSeq); while (ArmExists(aid));
        }
        else if (int.TryParse(aid.Replace("arm", ""), out var n)) _armSeq = Math.Max(_armSeq, n);
        var at = pos ?? FreeArmSpot();
        model ??= ModelId;
        var rec = new ArmRec { Id = aid, Name = string.IsNullOrWhiteSpace(name) ? NextArmName() : name.Trim() };
        // build its state with the fields, then put the loaded arm's back
        var keep = StoreArmFields();
        ResetArmFields(model, new Pose(at, (wxyz ?? Quat.Identity).Normalized()), ip, port);
        rec.State = StoreArmFields();
        RestoreArmFields(keep);
        _armList.Add(rec);
        Log.Info($"arms: added {aid} {rec.Name} at {at.X:0.##} {at.Y:0.##} {at.Z:0.##}");
        if (activate) ActivateArm(aid);
        Version++;
        return aid;
    }

    void ResetArmFields(string model, Pose basePose, string ip, int? port)
    {
        LookBars = new();
        Urdf = null; Kin = null; ModelId = model; ArmBase = basePose;
        SimQ = HomeQDeg.Select(d => d * MathX.Deg).ToArray(); RealQ = null; SimGizmo = false;
        var lim = ModelLimitsDeg.TryGetValue(model == "aubo_i7" ? "aubo_iS7" : model, out var l) ? l : ModelLimitsDeg["aubo_i5"];
        JointVelDeg = (double[])lim.v.Clone(); JointAccDeg = (double[])lim.a.Clone();
        Waypoints = new(); _wpLabel = 0; SelectedIdx = null; SelectedWpIdxs = new(); SelectedSample = null; SelectedCtrl = null;
        _undo = new(); _redo = new(); _base = null; _baseStr = null; _segCache = new(); _segCacheOrder = new(); _dragOpen = false; PendingBreak = null; Segments = new(); LastBakeError = "";
        SimTrack = NewTrack(); BotCollider = null; _hulls = null; _hullsFor = null; DenseNote = "";
        _simAimer = null; _streamer = null; _streamBot = null; _smooth = new();
        Pb = new(); Rp = new(); Robot = new RobotArcs(string.IsNullOrWhiteSpace(ip) ? "" : ip.Trim(), port ?? 30004) { SmoothBuffer = Robot?.SmoothBuffer ?? true };
        Holding = false; HoldArrived = false; ArmState = null; _holdMode = null; _holdQ = null; _playSamples = null; LinSim = 0; LinReal = 0;
        _lastMotion = new() { ["sim"] = null, ["real"] = null };
        _modelVersion = 0; _modelFor = null; _burn = new(); SimCamera = null; _realLink = new();
        var savedId = ModelId; ModelId = null;   // LoadModel adopts the factory limits only on a change
        if (!LoadModel(savedId)) { ModelId = savedId; LoadModel("aubo_i5"); }
        Kin.Base = ArmBase;
        SnapCursorToEe();
    }

    /// <summary>Delete an extra arm. The default arm stays; objects on its cursors / base stay, now in the world.</summary>
    public bool RemoveArm(string aid)
    {
        if (aid == DefaultArmId || !ArmExists(aid)) return false;
        if (_activeArm == aid) ActivateArm(DefaultArmId);
        using (UsingArm(aid))
        {
            try { ExitSimulation(false); StopRealPath(); StopHoldMove(); Robot.Drop(); } catch (Exception e) { Log.Info("arms: teardown " + e.Message); }
        }
        var ids = ArmBuiltins.Select(b => CId(b, aid)).ToHashSet();
        foreach (var o in Objects.Where(o => ids.Contains(o["parent_id"]?.ToString() ?? "")).ToList())
        {
            o["parent_id"] = null; o["local_pos"] = o["pos"]?.DeepClone(); o["local_wxyz"] = o["wxyz"]?.DeepClone();
        }
        _armList.RemoveAll(a => a.Id == aid);
        Log.Info("arms: removed " + aid);
        Version++;
        return true;
    }

    public void RemoveExtraArms() { foreach (var aid in ArmIds.Where(a => a != DefaultArmId).ToList()) RemoveArm(aid); }

    public bool RenameArm(string aid, string name)
    {
        if (!ArmExists(aid) || string.IsNullOrWhiteSpace(name)) return false;
        Arm(aid).Name = name.Trim(); Version++;
        return true;
    }

    /// <summary>For /api/status: every arm, the active one flagged.</summary>
    public JsonArray ArmsListing() => new(EachArm(() => (JsonNode)new JsonObject
    {
        ["id"] = _loadedArm, ["name"] = ArmName(), ["active"] = _loadedArm == _activeArm, ["default"] = IsDefaultArm,
        ["sim_id"] = CId("sim"), ["bot_id"] = CId("sim_bot"), ["real_id"] = CId("real"),
        ["real_connected"] = RobotConnected, ["connected"] = RobotConnected, ["real_ok"] = RobotConnected,
        ["model"] = ModelId, ["ip"] = Robot.Ip, ["port"] = Robot.Port,
        ["waypoints"] = Waypoints.Count,
    }).Select(r => r.r).ToArray());

    /// <summary>Timeline rows of the arms not being edited: their keyframes and spans, read-only.</summary>
    public JsonArray ArmRows() => new(EachArm(() =>
    {
        if (_loadedArm == _activeArm) return (JsonNode)new JsonObject { ["id"] = _loadedArm, ["name"] = ArmName(), ["active"] = true };
        var tl = TimelinePayload();
        return new JsonObject
        {
            ["id"] = _loadedArm, ["name"] = ArmName(), ["active"] = false,
            ["keyframes"] = new JsonArray((tl["keyframes"] as JsonArray ?? new()).OfType<JsonObject>().Select(k => (JsonNode)new JsonObject
                { ["index"] = k["index"]?.DeepClone(), ["t"] = k["t"]?.DeepClone(), ["status"] = k["status"]?.DeepClone() }).ToArray()),
            ["spans"] = new JsonArray((tl["spans"] as JsonArray ?? new()).OfType<JsonObject>().Select(s => (JsonNode)new JsonObject
                { ["t0"] = s["t0"]?.DeepClone(), ["t1"] = s["t1"]?.DeepClone(), ["status"] = s["status"]?.DeepClone() }).ToArray()),
        };
    }).Select(r => r.r).ToArray());

    /// <summary>The other arms in the 3D view: robot, cursors, waypoints and path (picks carry "@arm").</summary>
    JsonArray OtherArmsFrame() => new(EachArm(() =>
    {
        if (_loadedArm == _activeArm) return null;
        var realEe = RealEe;
        var wps = new JsonArray();
        for (int i = 0; i < Waypoints.Count; i++) wps.Add(new JsonObject { ["i"] = i, ["p"] = P(new Pose(Waypoints[i].Pos, Waypoints[i].Wxyz)), ["status"] = KeyStatus(i) });
        var paths = new JsonArray();
        for (int i = 0; i + 1 < Waypoints.Count; i++)
            paths.Add(new JsonObject { ["i"] = i, ["color"] = SegColor(i), ["pts"] = new JsonArray(CurvePoints(i, 32).SelectMany(p => new[] { p.X, p.Y, p.Z }).Select(v => (JsonNode)v).ToArray()) });
        return (JsonNode)new JsonObject
        {
            ["id"] = _loadedArm, ["name"] = ArmName(), ["model"] = ModelId,
            ["sim"] = LinkPoses(Kin.LinkPoses(SimQ)),
            ["real"] = RealQ == null || HideRobot ? null : LinkPoses(Kin.LinkPoses(RealQ)),
            ["sim_cursor"] = P(new Pose(SimCursorPos, SimCursorWxyz)),
            ["real_cursor"] = realEe is Pose re ? P(CursorFromEe(re)) : null,
            ["base"] = P(ArmBase), ["waypoints"] = wps, ["paths"] = paths,
        };
    }).Where(r => r.r != null).Select(r => r.r).ToArray());

    /// <summary>The robot description of a model, for an arm whose model differs from the active one.</summary>
    public JsonObject RobotDescriptionOf(string model)
    {
        if (model == null || model == ModelId) return RobotDescription();
        foreach (var aid in ArmIds) using (UsingArm(aid)) if (ModelId == model) return RobotDescription();
        return RobotDescription();
    }

    /// <summary>A pick or id naming another arm's item: make that arm active and give the plain id.</summary>
    public string ArmTarget(string id)
    {
        var (b, aid) = SplitArmId(id);
        if (aid == null) return id;
        ActivateArm(aid);
        return b;
    }

    // ------------------------------------------------------------ files

    /// <summary>One extra arm's part of the saved document (file_manage arms records).</summary>
    JsonObject ArmDocPart()
    {
        var doc = BuildDocOne();
        var keep = new[] { "robot_type", "arm_base", "waypoints", "bake", "cursor", "sim_camera", "sim_track", "bot_collider", "spacing" };
        var o = new JsonObject { ["id"] = _loadedArm, ["name"] = ArmName(), ["robot_ip"] = Robot.Ip, ["robot_port"] = Robot.Port,
            ["joint_vel_deg"] = new JsonArray(JointVelDeg.Select(v => (JsonNode)v).ToArray()), ["joint_acc_deg"] = new JsonArray(JointAccDeg.Select(v => (JsonNode)v).ToArray()) };
        foreach (var k in keep) o[k] = doc[k]?.DeepClone();
        return o;
    }

    JsonArray ExtraArmsDoc() => new(EachArm(() => IsDefaultArm ? null : (JsonNode)ArmDocPart()).Where(r => r.r != null).Select(r => r.r).ToArray());

    /// <summary>The arms of a loaded document, after the default arm and the shared parts are in.</summary>
    void ApplyExtraArms(JsonObject doc)
    {
        foreach (var r in (doc["arms"] as JsonArray ?? new()).OfType<JsonObject>())
        {
            var ab = r["arm_base"] as JsonObject;
            var aid = AddArm(r["name"]?.ToString(), r["id"]?.ToString(), Vec3.From(Arr(ab?["pos"])), Quat.From(Arr(ab?["wxyz"])),
                r["robot_type"]?.ToString(), r["robot_ip"]?.ToString(), (int?)Num(r["robot_port"]), activate: false);
            using (UsingArm(aid))
            {
                try
                {
                    if (Arr(r["joint_vel_deg"]) is double[] jv && jv.Length >= 6) JointVelDeg = jv;
                    if (Arr(r["joint_acc_deg"]) is double[] ja && ja.Length >= 6) JointAccDeg = ja;
                    ApplyArmPart(r);
                }
                catch (Exception e) { Log.Error("load arm " + r["name"], e); }
            }
        }
        if (doc["active_arm"]?.ToString() is string act && ArmExists(act)) ActivateArm(act);
    }
}
