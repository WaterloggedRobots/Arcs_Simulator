using System.Text.Json.Nodes;
using ArcsSim.MathUtil;
using ArcsSim.Path;
using ArcsSim.Robot;

namespace ArcsSim.Runtime;

/// <summary>
/// The whole sandbox state: one Aubo arm (sim + real), its path, the scene
/// objects and the playback clocks. The Python app spread this over module
/// globals (robot_runtime, waypoints, path_bake, simulatorview, ...); here it
/// is one object split over partial files:
///   Sim.cs          robot model, cursors, selection, waypoint edits, undo
///   Sim.Bake.cs     path_bake: samples, IK, timing, speed check
///   Sim.Play.cs     Simulate clock, real arm link, upload / run, hold-to-move
///   Sim.Objects.cs  scene objects, saved points, saved paths, cameras
///   Sim.Files.cs    .arcspath save / open / autosave / export
///   Sim.Status.cs   the JSON the page polls (/api/status, /api/clock)
/// Threading is the same as in Python: every web request, the viewer loop and
/// viewer input take <see cref="Lock"/> (arms.LOCK), so state is only ever
/// changed by one thread at a time; slow I/O (RPC, Python hosts) runs on
/// threads of its own and hands results over under the lock.
/// </summary>
public sealed partial class Sim
{
    static Sim _i;
    public static Sim I => _i ??= new Sim();
    public readonly object Lock = new();

    // ---- robot model ----
    public string ModelId = "aubo_i5";
    public Urdf Urdf;
    public Kinematics Kin;
    public double CursorOffset = 0.05;                   // Sim / Real Arm Cursor sits 5 cm out along the flange z
    public Pose ArmBase = Pose.Identity;
    static readonly double[] AuboHomeDeg = { 0, 0, 90, 0, 90, 0 }, RoArmHomeDeg = { 0, 0, 90, 90, 90, 0 };
    /// <summary>The RoArm-M3 rebuilt with 6 joints in the AUBO's order. Home points the tool forwards: at the AUBO's, tool down, its J4 is at the end of its travel. Simulation only, nothing here speaks to the real one.</summary>
    public const string RoArmId = "roarm_m3_6j";
    public double[] HomeQDeg => ModelId == RoArmId ? RoArmHomeDeg : AuboHomeDeg;
    public double[] SimQ = AuboHomeDeg.Select(d => d * MathX.Deg).ToArray();
    public double[] RealQ;                               // null while the real arm is not read
    public Vec3 SimCursorPos; public Quat SimCursorWxyz = Quat.Identity;
    public bool SimGizmo;                                // the Sim Arm Cursor's gizmo is shown
    public double[] JointVelDeg = { 223, 223, 223, 267, 267, 267 };
    public double[] JointAccDeg = { 496, 496, 496, 594, 594, 594 };
    public static readonly Dictionary<string, (double[] v, double[] a)> ModelLimitsDeg = new()
    {
        ["aubo_i5"] = (new double[] { 223, 223, 223, 267, 267, 267 }, new double[] { 496, 496, 496, 594, 594, 594 }),
        ["aubo_iS7"] = (new double[] { 148.8, 148.8, 148.8, 178.2, 178.2, 178.2 }, new double[] { 330.9, 330.9, 330.9, 396.4, 396.4, 396.4 }),
        [RoArmId] = (new double[] { 180, 180, 180, 180, 180, 180 }, new double[] { 400, 400, 400, 400, 400, 400 }),   // the motors' 40 rpm is without load
    };
    public string GizmoSpace = "local";
    public bool DevMode, SnapToGrid, HideRobot, ShowViewerSamples = true, ShowTlSamples = true, ShowPoseMarkers = true;

    // ---- path ----
    public List<Waypoint> Waypoints = new();
    public double Playhead;
    int _wpLabel;

    // ---- selection ----
    public string SelKind;                 // waypoint | sim | object | sample | real | bot | null
    public int? SelectedIdx;
    public List<int> SelectedWpIdxs = new();
    public List<string> SelectedObjIds = new();
    public string SelectedObjId => SelectedObjIds.LastOrDefault();
    public (int seg, int k)? SelectedSample;
    public string SelectedCtrl;            // "i:out" / "i:in"
    public List<string> SelectedPoseIds = new();
    public string SelectedPathId;
    public bool SelCtrl, SelShift;         // modifier keys reported by the page

    // ---- undo (Sim.Undo.cs) ----
    public event Action Edited;            // autosave hook
    public long Version;                   // bumped on every change the 3D view should redraw

    Sim() { }

    public void Init()
    {
        var st = Settings.Load();
        ApplySettings(st);
        LoadModel(Settings.Str(st, "robot_model", "aubo_i5"));
        Robot.SetAddress(Settings.Str(st, "robot_ip", Robot.Ip), (int)Settings.Num(st, "robot_port", Robot.Port));
        SnapCursorToEe();
        LoadGlobalPaths();
    }

    public void ApplySettings(JsonObject st)
    {
        Spacing = Settings.Num(st, "spacing", Spacing);
        JointVelDeg = Settings.Arr(st, "joint_vel_deg", JointVelDeg);
        JointAccDeg = Settings.Arr(st, "joint_acc_deg", JointAccDeg);
        DevMode = Settings.Bool(st, "dev_mode", false);
        PreviewMps = Settings.Num(st, "preview_mps", PreviewMps);
        Blocks.ProgMove.MaxMps = Math.Clamp(Settings.Num(st, "program_max_mps", 0.25), 0.01, 2);
        Robot.SmoothBuffer = Settings.Bool(st, "smooth_buffer", true);
        bool flow = FlowTiming, blocks = SmoothBlocks; double endS = EndDecelS;
        SmoothBlocks = Settings.Bool(st, "smooth_blocks", true);
        FlowTiming = Settings.Bool(st, "flow_timing", true);
        EndDecelS = Settings.Num(st, "end_decel_s", 0.5);
        if ((flow != FlowTiming || blocks != SmoothBlocks || Math.Abs(endS - EndDecelS) > 1e-9) && Segments.Count > 0 && !EditsLocked) { InvalidateTiming(); Version++; }   // Auto spans re-space
        EeLevelJ4Deg = Math.Clamp(Settings.Num(st, "ee_level_j4_deg", 0), -180, 180);
        IkPref = Settings.Str(st, "ik_pref", "backup");
        GridSpacing = Math.Max(0.001, Settings.Num(st, "grid_spacing", 0.01));
        ApplyPadSettings(st);
        if (st["live_tuning"] is JsonObject lt) { var o = Settings.LiveTuningDefaults(); foreach (var kv in lt) if (o.ContainsKey(kv.Key) && Num(kv.Value) is double v) o[kv.Key] = v; LiveTuning = o; }
        RealGhosts = Settings.Bool(st, "real_ghosts", true);
        PathWinOn = Settings.Bool(st, "path_window_on", false);
        PathWinR = Math.Max(0, Settings.Num(st, "path_window_radius", 1.0));
        SetAfterburner(Settings.Str(st, "afterburner", "none"));
        Version++;
        bool auto = Settings.Bool(st, "auto_sample", false);
        if (auto != AutoSample) { AutoSample = auto; InvalidateFrom(0); }   // the next bake resamples every span
        bool dense = Settings.Bool(st, "dense_ik", true);
        if (dense != DenseIk) { DenseIk = dense; if (IsSimPlayable) RunDensePass(); }
    }

    // ---------------------------------------------------------------- robot model
    public static IEnumerable<(string id, string path)> ListModels()
    {
        if (!Directory.Exists(AppPaths.UrdfDir)) yield break;
        foreach (var f in Directory.GetFiles(AppPaths.UrdfDir, "*.urdf").OrderBy(x => x))
        {
            var id = System.IO.Path.GetFileNameWithoutExtension(f);
            if (!id.StartsWith("aubo_i") && id != RoArmId) continue;
            if (id.EndsWith("_sim") || id.Contains(' ') || id.Contains("gripper")) continue;
            yield return (id, f);
        }
    }

    public static string ResolveUrdf(string modelId, bool sim)
    {
        if (modelId == "aubo_i7") modelId = "aubo_iS7";
        var baseP = System.IO.Path.Combine(AppPaths.UrdfDir, modelId + ".urdf");
        if (!File.Exists(baseP)) baseP = System.IO.Path.Combine(AppPaths.UrdfDir, "aubo_i5.urdf");
        if (sim)
        {
            var s = System.IO.Path.Combine(AppPaths.UrdfDir, System.IO.Path.GetFileNameWithoutExtension(baseP) + "_sim.urdf");
            if (File.Exists(s)) return s;
        }
        return baseP;
    }

    public bool LoadModel(string modelId)
    {
        try
        {
            var u = Urdf.Load(ResolveUrdf(modelId, true));
            var k = new Kinematics(u) { Base = ArmBase };
            var old = ModelId;
            Urdf = u; Kin = k; ModelId = modelId == "aubo_i7" ? "aubo_iS7" : modelId;
            AdoptFactoryLimits(old, ModelId);
            Robot.SimOnly = ModelId == RoArmId; if (Robot.SimOnly) { Robot.Drop(); RealQ = null; }
            if (old != ModelId && (old == RoArmId || ModelId == RoArmId)) SimQ = HomeQDeg.Select(d => d * MathX.Deg).ToArray();
            SimQ = Kin.Clamp(SimQ.Take(Kin.Dof).ToArray());
            Version++;
            Log.Info($"robot model {ModelId}: {u.Path} ({Kin.Dof} joints, ee {Kin.EeLink})");
            InvalidateFrom(0);
            return true;
        }
        catch (Exception e) { Log.Error("robot model " + modelId, e); return false; }
    }

    void AdoptFactoryLimits(string oldId, string newId)
    {
        if (oldId == newId || !ModelLimitsDeg.TryGetValue(oldId ?? "", out var o) || !ModelLimitsDeg.TryGetValue(newId, out var n)) return;
        if (MathX.MaxAbsDiff(JointVelDeg, o.v) > 1e-6 || MathX.MaxAbsDiff(JointAccDeg, o.a) > 1e-6) return;
        JointVelDeg = (double[])n.v.Clone(); JointAccDeg = (double[])n.a.Clone();
    }

    public double[] VmaxRad => JointVelDeg.Select(v => v * MathX.Deg).ToArray();
    public double[] AmaxRad => JointAccDeg.Select(v => v * MathX.Deg).ToArray();

    // ---------------------------------------------------------------- cursor <-> flange
    public Pose CursorFromEe(Pose ee) => new(ee.P + ee.Q.Rotate(new Vec3(0, 0, CursorOffset)), ee.Q);
    public Pose EeFromCursor(Vec3 pos, Quat wxyz) => new(pos - wxyz.Rotate(new Vec3(0, 0, CursorOffset)), wxyz);
    public Pose SimEe => Kin.Fk(SimQ);
    public Pose? RealEe => RealQ == null ? null : Kin.Fk(RealQ);

    public void SnapCursorToEe()
    {
        var c = CursorFromEe(SimEe);
        SimCursorPos = c.P; SimCursorWxyz = c.Q; Version++;
    }

    /// <summary>AUBO pose [x, y, z, rx, ry, rz] (base frame) of a world flange pose.</summary>
    public double[] AuboPose(Pose worldEe)
    {
        var b = ArmBase.Inverse() * worldEe;
        var r = b.Q.ToRpy();
        return new[] { b.P.X, b.P.Y, b.P.Z, r.X, r.Y, r.Z };
    }

    public Pose WorldFromAubo(double[] ik) =>
        ArmBase * new Pose(new Vec3(ik[0], ik[1], ik[2]), Quat.FromRpy(ik[3], ik[4], ik[5]));

    public string IkPref = "backup";

    /// <summary>Point IK (rr._ik_to_pose): the controller's GetIK while connected and allowed, else ours.</summary>
    public double[] IkToPose(Pose ee, double[] seed, double posTol = 0.002, double angTol = 0.05)
    {
        seed ??= SimQ;
        if (IkPref is "robot" or "always_aubo" && Robot.HasConnected)
        {
            var q = Robot.GetIK(AuboPose(ee), seed);
            if (q != null) return Kin.Normalise(q);
        }
        var r = Kin.IkBest(ee, seed, posTol, angTol);
        return r == null ? null : Kin.UnwrapToward(r, seed);
    }

    /// <summary>Move the Sim Arm Cursor (gizmo drag / Properties IK); the sim arm follows by IK.</summary>
    public bool SetSimCursor(Vec3 pos, Quat wxyz, bool solve = true)
    {
        if (SimBusy) return false;
        SimCursorPos = pos; SimCursorWxyz = wxyz.Normalized();
        if (solve)
        {
            var q = IkToPose(EeFromCursor(pos, SimCursorWxyz), SimQ);
            if (q != null) SimQ = q;
        }
        MoveCursorChildren();
        Version++;
        return true;
    }

    public void SetSimQ(double[] q)
    {
        if (SimBusy || q == null || q.Length < Kin.Dof) return;
        SimQ = Kin.Clamp(q.Take(Kin.Dof).ToArray());
        SnapCursorToEe();
        MoveCursorChildren();
    }

    public void SetArmBase(Vec3? pos, Quat? wxyz)
    {
        if (EditsLocked) return;
        var cur = ArmBase.Inverse() * new Pose(SimCursorPos, SimCursorWxyz);
        ArmBase = new Pose(pos ?? ArmBase.P, (wxyz ?? ArmBase.Q).Normalized());
        Kin.Base = ArmBase;
        var c = ArmBase * cur; SimCursorPos = c.P; SimCursorWxyz = c.Q;
        MoveCursorChildren(); Propagate(CId("sim_bot"));   // what rides on the cursor or the base moves with it
        InvalidateFrom(0);
        Version++;
    }

    // ---------------------------------------------------------------- selection
    public void DeselectAll()
    {
        SelKind = null; SelectedIdx = null; SelectedWpIdxs.Clear(); SelectedObjIds.Clear();
        SelectedSample = null; SelectedCtrl = null; SelectedPoseIds.Clear(); SimGizmo = false; ChainMove = false;
        ColliderFocus = null; MeasurePick.Clear();
        Version++;
    }

    /// <summary>What the measure tool measures between (simulatorview.measure_selected_objects): the items picked
    /// in order, any kind (sim, bot, obj, wp, pose); Ctrl+click adds one of another kind.</summary>
    public readonly List<(string kind, string key)> MeasurePick = new();

    public void NoteMeasurePick(string kind, string key, bool add)
    {
        if (!add) { MeasurePick.Clear(); MeasurePick.Add((kind, key)); return; }
        if (!MeasurePick.Remove((kind, key))) MeasurePick.Add((kind, key));
    }

    public void SelectWaypoint(int idx, string mode = "replace")
    {
        if (idx < 0 || idx >= Waypoints.Count) return;
        if (mode == "chain" && PauseChainAt(idx) is var (ca, _))
        {
            // a pause block: its first keyframe, and moves carry the whole stop
            DeselectAll(); idx = ca; SelectedWpIdxs.Add(idx); NoteMeasurePick("wp", idx.ToString(), false); ChainMove = true;
        }
        else
        {
            mode = ModeFrom(mode == "chain" ? "replace" : mode);
            if (mode == "replace") { DeselectAll(); SelectedWpIdxs.Add(idx); }
            else if (mode == "add") { if (!SelectedWpIdxs.Remove(idx)) SelectedWpIdxs.Add(idx); }
            else if (mode == "range" && SelectedIdx is int a)
            {
                for (int i = Math.Min(a, idx); i <= Math.Max(a, idx); i++) if (!SelectedWpIdxs.Contains(i)) SelectedWpIdxs.Add(i);
            }
            if (mode != "range") NoteMeasurePick("wp", idx.ToString(), mode == "add");
        }
        SelKind = "waypoint"; SelectedIdx = idx; SelectedSample = null; SelectedCtrl = null; SimGizmo = false;
        Version++;
    }

    string ModeFrom(string mode)
    {
        if (mode == "replace" && SelCtrl) return "add";
        if (mode == "replace" && SelShift) return "range";
        return mode ?? "replace";
    }

    public void SelectSim(bool add = false) { var keep = MeasurePick.ToList(); DeselectAll(); if (add) MeasurePick.AddRange(keep); NoteMeasurePick("sim", "", add); SelKind = "sim"; SimGizmo = true; Version++; }
    public void SelectReal() { DeselectAll(); SelKind = "real"; Version++; }
    public void SelectBot(bool add = false) { var keep = MeasurePick.ToList(); DeselectAll(); if (add) MeasurePick.AddRange(keep); NoteMeasurePick("bot", "", add); SelKind = "bot"; Version++; }

    /// <summary>A saved point picked in the list or the 3D view (Ctrl / "add" toggles it).</summary>
    public void SelectPose(string id, bool add)
    {
        if (id == null) { SelectedPoseIds.Clear(); Version++; return; }
        if (add) { if (!SelectedPoseIds.Remove(id)) SelectedPoseIds.Add(id); }
        else SelectedPoseIds = new List<string> { id };
        NoteMeasurePick("pose", id, add);
        Version++;
    }

    public void SelectObject(string oid, string mode = "replace")
    {
        bool add = ModeFrom(mode) == "add";
        oid = ArmTarget(oid);   // another arm's built-in item makes that arm active
        if (oid == "sim" || oid == "sim_cursor") { SelectSim(add); return; }
        if (oid == "real" || oid == "real_cursor") { SelectReal(); return; }
        if (oid == "sim_bot") { SelectBot(add); return; }
        var baseId = oid?.Split('#')[0];
        if (FindObject(baseId) == null) return;
        mode = ModeFrom(mode);
        if (mode == "replace") { DeselectAll(); SelectedObjIds.Add(baseId); }
        else if (!SelectedObjIds.Remove(baseId)) SelectedObjIds.Add(baseId);
        NoteMeasurePick("obj", baseId, mode != "replace");
        SelKind = "object"; GimbalPart = oid.Contains('#') ? oid.Split('#')[1] : null;
        Version++;
    }
    public string GimbalPart;

    public void SelectSample(int seg, int k)
    {
        DeselectAll();
        if (seg >= 0 && seg < Segments.Count && k >= 0 && k < Segments[seg].Samples.Count) { SelectedSample = (seg, k); SelKind = "sample"; }
        Version++;
    }

    public void SelectControl(int i, string which)
    {
        // a neighbour's handle shown with the selected waypoint keeps that waypoint's set of handles up
        int anchor = SelectedIdx is int c && (SelKind == "waypoint" || SelKind == "ctrl") && Math.Abs(c - i) <= 1 ? c : i;
        DeselectAll(); SelectedCtrl = $"{i}:{which}"; SelKind = "ctrl"; SelectedIdx = anchor; Version++;
    }

    // ---------------------------------------------------------------- waypoints
    public bool EditsLocked => SimBusy || Rp.Active || Rp.Uploading;
    /// <summary>Simulate or a block program has the sim arm.</summary>
    public bool SimBusy => Pb.Active || _run.Active;

    public int? FindWaypointAt(double t, double tol = 1e-3)
    {
        for (int i = 0; i < Waypoints.Count; i++) if (Waypoints[i].T is double wt && Math.Abs(wt - t) < tol) return i;
        return null;
    }

    /// <summary>Timeline grid (Preferences > Timeline > Grid spacing): waypoint times land on it.</summary>
    public double GridSpacing = 0.01;
    /// <summary>The timeline's visible grid step (its minor ticks at the current zoom): snapping uses it when set.</summary>
    public double? ViewGrid;
    double SnapT(double t) { var g = Math.Max(0.001, ViewGrid ?? GridSpacing); return Math.Round(Math.Round(Math.Max(0, t) / g) * g, 4); }

    /// <summary>waypoints.add_waypoint: append (or replace at the same time) a keyframe at the cursor pose.</summary>
    public JsonObject AddWaypoint(Vec3 pos, Quat wxyz, double[] q, double? t, bool? replace, string from)
    {
        if (TimelineOff) return new JsonObject { ["ok"] = false, ["error"] = NoTimeline };
        if (EditsLocked) return new JsonObject { ["ok"] = false, ["error"] = "stop playback first" };
        if (t == null && Waypoints.Count == 0) t = 0;
        if (t is double tt)
        {
            tt = SnapT(tt);
            if (FindWaypointAt(tt) is int hit)
            {
                if (replace == false) return new JsonObject { ["needs_confirm"] = true, ["index"] = hit, ["t"] = tt, ["ok"] = false };
                PushHistory();
                MoveWaypoint(hit, pos, wxyz, q);
                return new JsonObject { ["ok"] = true, ["replaced"] = true, ["index"] = hit };
            }
            t = tt;
        }
        PushHistory();
        if (t == null) t = (Waypoints.LastOrDefault()?.T ?? 0) + 1.0;
        var w = new Waypoint
        {
            Pos = pos, Wxyz = wxyz.Normalized(), T = SnapT(t.Value), Q = MathX.Copy(q ?? SimQ),
            Name = $"Waypoint {++_wpLabel}", AddedAt = DateTimeOffset.UtcNow.ToUnixTimeMilliseconds() / 1000.0, AddedFrom = from,
            TrackObject = from == "sim" ? WaypointTrackRecord() : null,
        };
        // keep time order
        int idx = Waypoints.FindIndex(x => (x.T ?? 0) > w.T);
        if (idx < 0) idx = Waypoints.Count;
        Waypoints.Insert(idx, w);
        InsertFix(idx);   // at a keyframe's pose: a pause, the span's bend split around it (Sim.Pauses.cs)
        InvalidateFrom(0);
        Version++;
        return new JsonObject { ["ok"] = true, ["index"] = idx, ["t"] = w.T };
    }

    /// <summary>Handles at thirds for the spans either side of waypoint i (when not set).</summary>
    void PlaceSegmentCtrls(int i, bool force = false)
    {
        for (int s = Math.Max(0, i - 1); s <= Math.Min(Waypoints.Count - 2, i); s++)
        {
            var a = Waypoints[s]; var b = Waypoints[s + 1];
            if (force || a.OutCtrl == null) a.OutCtrl = a.Pos + (b.Pos - a.Pos) / 3.0;
            if (force || b.InCtrl == null) b.InCtrl = a.Pos + (b.Pos - a.Pos) * (2.0 / 3.0);
        }
    }

    /// <summary>Move keyframe idx. q: its joints (none = solved by IK); jointsSet: q was typed in (FK) and is kept as it is.</summary>
    public void MoveWaypoint(int idx, Vec3 pos, Quat? wxyz = null, double[] q = null, bool jointsSet = false)
    {
        if (idx < 0 || idx >= Waypoints.Count) return;
        var w = Waypoints[idx];
        var d = pos - w.Pos;
        // spans whose handles sit on their waypoints (a dwell, or keys added at one pose) unfold to thirds once
        // moved apart (waypoints.unfold_collapsed_ctrls): otherwise their handles stay hidden inside the waypoints
        var collapsed = new List<int>();
        for (int s = Math.Max(0, idx - 1); s <= Math.Min(Waypoints.Count - 2, idx); s++)
        {
            var a = Waypoints[s]; var b = Waypoints[s + 1];
            bool outOn = a.OutCtrl is not Vec3 ao || (ao - a.Pos).Length < 1e-6, inOn = b.InCtrl is not Vec3 bi || (bi - b.Pos).Length < 1e-6;
            if (outOn && inOn) collapsed.Add(s);
        }
        w.Pos = pos;
        if (wxyz is Quat r) w.Wxyz = r.Normalized();
        // handles ride along with their waypoint
        if (w.OutCtrl is Vec3 o) w.OutCtrl = o + d;
        if (w.InCtrl is Vec3 n) w.InCtrl = n + d;
        foreach (var s in collapsed)
        {
            var a = Waypoints[s]; var b = Waypoints[s + 1];
            if ((b.Pos - a.Pos).Length < 1e-6) continue;
            a.OutCtrl = a.Pos + (b.Pos - a.Pos) / 3.0; b.InCtrl = a.Pos + (b.Pos - a.Pos) * (2.0 / 3.0);
        }
        w.JointsSet = q != null && jointsSet;
        if (q != null) { w.Q = MathX.Copy(q); w.QDirty = false; }
        else
        {
            var qq = IkToPose(EeFromCursor(w.Pos, w.Wxyz), w.Q ?? SimQ);
            if (qq != null) { w.Q = qq; w.QDirty = false; } else w.QDirty = true;
        }
        InvalidateSpansAround(idx);
        Version++;
    }

    public void MoveControl(int i, string which, Vec3 pos)
    {
        if (i < 0 || i >= Waypoints.Count) return;
        if (which == "out") Waypoints[i].OutCtrl = pos; else Waypoints[i].InCtrl = pos;
        InvalidateSpansAround(i);
        Version++;
    }

    public void DeleteWaypoints(IEnumerable<int> idxs)
    {
        var set = idxs.Where(i => i >= 0 && i < Waypoints.Count).Distinct().OrderByDescending(i => i).ToList();
        if (set.Count == 0 || EditsLocked) return;
        PushHistory();
        foreach (var i in set) { DeleteFix(i); Waypoints.RemoveAt(i); }   // a pause losing a keyframe fuses its bend back
        for (int i = 0; i < Waypoints.Count; i++) PlaceSegmentCtrls(i);
        DeselectAll();
        InvalidateFrom(0);
    }

    public bool DeleteSelected()
    {
        if (SelKind == "object" && SelectedObjIds.Count > 0) { DeleteObjects(SelectedObjIds.ToList()); return true; }
        if (SelectedWpIdxs.Count > 0) { DeleteWaypoints(SelectedWpIdxs); return true; }
        if (SelectedIdx is int i && SelKind == "waypoint") { DeleteWaypoints(new[] { i }); return true; }
        if (SelectedPoseIds.Count > 0) { foreach (var p in SelectedPoseIds.ToList()) DeleteSimPose(p); SelectedPoseIds.Clear(); return true; }
        return false;
    }

    /// <summary>timeline.set_keyframe_times: [{index, t}] (drag on the timeline).</summary>
    public void SetKeyframeTimes(IEnumerable<(int idx, double t)> moves, bool released)
    {
        if (EditsLocked) return;
        PushHistory();
        foreach (var (i, t) in moves) if (i >= 0 && i < Waypoints.Count) Waypoints[i].T = SnapT(t);
        if (released)
        {
            var sel = SelectedWpIdxs.Select(i => Waypoints.ElementAtOrDefault(i)).Where(w => w != null).ToList();
            var before = Waypoints.ToList();
            Waypoints = Waypoints.OrderBy(w => w.T ?? 0).ToList();
            SelectedWpIdxs = sel.Select(w => Waypoints.IndexOf(w)).ToList();
            if (!before.SequenceEqual(Waypoints)) { NormalizePauseHandles(); InvalidateFrom(0); }
        }
        InvalidateTiming();
        Version++;
    }

    public static double[] Arr(JsonNode n) => n is JsonArray a ? a.Select(x => Num(x) ?? 0.0).ToArray() : null;

    /// <summary>A number from any JsonNode: parsed JSON, or a value built in-process from an int / float / long
    /// (`(double)node` throws for those, which read every in-process int as 0 in the desktop window).</summary>
    public static double? Num(JsonNode n)
    {
        if (n is not JsonValue v) return null;
        if (v.TryGetValue<double>(out var d)) return d;
        if (v.TryGetValue<int>(out var i)) return i;
        if (v.TryGetValue<long>(out var l)) return l;
        if (v.TryGetValue<float>(out var f)) return f;
        if (v.TryGetValue<decimal>(out var m)) return (double)m;
        if (v.TryGetValue<short>(out var sh)) return sh;
        if (v.TryGetValue<System.Text.Json.JsonElement>(out var e) && e.ValueKind == System.Text.Json.JsonValueKind.Number) return e.GetDouble();
        return double.TryParse(v.ToString(), System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out var p) ? p : null;
    }
}
