using System.Text.Json;
using System.Text.Json.Nodes;
using ArcsSim.MathUtil;
using ArcsSim.Path;

namespace ArcsSim.Runtime;

/// <summary>.arcspath documents (file_manage.py): the same format as the Python app, both ways.</summary>
public sealed partial class Sim
{
    public const int FormatVersion = 3;
    public JsonObject Session = new() { ["path"] = null, ["title"] = "Path editor", ["last_save_ts"] = 0.0, ["last_autosave_ts"] = 0.0, ["recovered"] = false, ["source"] = null };
    string _lastAutosaveHash;
    /// <summary>Native file dialogs, set by the desktop app (null in the headless server: paths come from the page).</summary>
    public static Func<string> PickOpenPath;
    public static Func<string, string> PickSavePath;
    static double Ts => DateTimeOffset.UtcNow.ToUnixTimeMilliseconds() / 1000.0;
    static readonly JsonSerializerOptions Indented = new() { WriteIndented = true };

    public bool SceneIsEmpty => Waypoints.Count == 0 && Objects.Count == 0 && Blocks.ProgBlocks.IsEmpty(ProgDoc);

    /// <summary>The saved document: the default arm and the shared parts, plus every added arm under "arms".</summary>
    public JsonObject BuildDoc(JsonArray tracks = null)
    {
        JsonObject doc;
        using (UsingArm(DefaultArmId)) doc = BuildDocOne(tracks);
        doc["repeat"] = new JsonObject { ["loops"] = PlayLoops, ["delay"] = PlayDelay };
        doc["program"] = ProgSave();   // the panel's mode and the block workspace, next to the timeline's path
        if (_armList.Count > 1) { doc["arms"] = ExtraArmsDoc(); doc["active_arm"] = _activeArm; }
        return doc;
    }

    JsonObject BuildDocOne(JsonArray tracks = null)
    {
        var doc = new JsonObject
        {
            ["format"] = "arcspath", ["version"] = FormatVersion, ["saved_at"] = DateTime.Now.ToString("yyyy-MM-ddTHH:mm:ss"),
            ["title"] = Session["title"]?.DeepClone(), ["spacing"] = Spacing,
            ["cursor"] = new JsonObject { ["ik"] = new JsonArray(AuboPose(EeFromCursor(SimCursorPos, SimCursorWxyz)).Select(v => (JsonNode)v).ToArray()),
                ["joints"] = new JsonArray(SimQ.Select(v => (JsonNode)v).ToArray()) },
            ["sim_track"] = SimTrack.DeepClone(), ["bot_collider"] = BotCollider?.DeepClone(),
            ["arm_base"] = new JsonObject { ["pos"] = ArmBase.P.ToJson(), ["wxyz"] = ArmBase.Q.ToJson() },
            ["tracks"] = (tracks ?? Tracks).DeepClone(),
            ["sim_poses"] = new JsonArray(SimPoses.Select(p => (JsonNode)p.DeepClone()).ToArray()),
            ["saved_paths"] = new JsonArray(SavedPaths.Select(p => (JsonNode)p.DeepClone()).ToArray()),
            ["objects"] = new JsonArray(Objects.Select(o => (JsonNode)o.DeepClone()).ToArray()),
            ["sim_camera"] = SimCamera?.DeepClone(), ["look_bars"] = LookBars.DeepClone(),
            ["last_save_ts"] = Session["last_save_ts"]?.DeepClone(), ["last_autosave_ts"] = Session["last_autosave_ts"]?.DeepClone(),
            ["source_path"] = Session["path"]?.DeepClone(),
            ["robot_type"] = ModelId,
            ["edition"] = "csharp",
        };
        var wps = new JsonArray(); double? prev = null;
        for (int i = 0; i < Waypoints.Count; i++)
        {
            var w = Waypoints[i];
            double? dur = w.T == null ? null : prev == null ? 0 : Math.Max(0, w.T.Value - prev.Value);
            if (w.T != null) prev = w.T;
            wps.Add(w.ToJson(i, Waypoints.Count, dur, AuboPose(EeFromCursor(w.Pos, w.Wxyz))));
        }
        doc["waypoints"] = wps;
        doc["bake"] = ExportBakeState();
        return doc;
    }

    JsonObject ExportBakeState() => new()
    {
        ["spacing"] = Spacing,
        ["segments"] = new JsonArray(Segments.Select(s => (JsonNode)new JsonObject
        {
            ["status"] = s.Status, ["timing"] = s.Timing, ["sig"] = s.Sig,
            ["samples"] = new JsonArray(s.Samples.Select(sm => (JsonNode)new JsonObject
            {
                ["t"] = sm.T, ["u"] = sm.U, ["pos"] = sm.Pos.ToJson(), ["wxyz"] = sm.Wxyz.ToJson(),
                ["q"] = sm.Q == null ? null : new JsonArray(sm.Q.Select(v => (JsonNode)v).ToArray()),
            }).ToArray()),
        }).ToArray()),
    };

    void ImportBakeState(JsonObject b)
    {
        SyncSegmentCount();
        if (b?["segments"] is not JsonArray segs) return;
        for (int i = 0; i < Math.Min(segs.Count, Segments.Count); i++)
        {
            if (segs[i] is not JsonObject so) continue;
            var seg = new Segment { Status = so["status"]?.ToString() ?? "pending", Timing = "uncalc" };
            foreach (var n in (so["samples"] as JsonArray) ?? new JsonArray())
            {
                if (n is not JsonObject sm) continue;
                seg.Samples.Add(new Sample { T = Num(sm["t"]), U = Num(sm["u"]) ?? 0,
                    Pos = Vec3.From(Arr(sm["pos"])), Wxyz = Quat.From(Arr(sm["wxyz"])), Q = Arr(sm["q"]) });
            }
            if (seg.Status == "ok" && (seg.Samples.Count < 2 || seg.Samples.Any(x => x.Q == null))) seg.Status = "pending";
            seg.Sig = seg.Status == "ok" ? SegSig(i) : null;   // the C# sig differs from Python's: trust a loaded ok span
            Segments[i] = seg;
        }
        if (Segments.Any(s => s.Status == "ok")) EvaluateTiming();
    }

    public JsonObject ApplyDoc(JsonObject doc)
    {
        if (doc == null) return new JsonObject { ["ok"] = false, ["error"] = "empty document" };
        if (doc["format"]?.ToString() == WorkspaceFormat) return new JsonObject { ["ok"] = false, ["error"] = "This is a block workspace: use File › Import in program mode." };
        DropProgram();
        doc = ParseProjectDoc(doc);
        // added arms go, the default arm takes the document's own part
        ActivateArm(DefaultArmId);
        foreach (var aid in ArmIds) using (UsingArm(aid)) ExitSimulation(false);
        RemoveExtraArms();
        Objects = ((doc["objects"] as JsonArray) ?? new JsonArray()).OfType<JsonObject>().Select(o => (JsonObject)o.DeepClone()).ToList();
        KeepRecording(Objects.Select(o => o["camera"] as JsonObject), _ => false);
        _objSeq = Objects.Select(o => int.TryParse(o["id"]?.ToString()?.TrimStart('o'), out var n) ? n : 0).DefaultIfEmpty(0).Max();
        foreach (var o in Objects.Where(o => o["kind"]?.ToString() == "gimbal")) { o["gimbal"] = Gimbals.CleanGimbal(o["gimbal"]); Gimbals.Ensure(this, o); }
        Tracks = (doc["tracks"] as JsonArray)?.DeepClone() as JsonArray ?? new JsonArray();
        foreach (var o in Objects.Where(o => o["kind"]?.ToString() == "gimbal" && o["collider"] == null && (o["gimbal"] as JsonObject)?["collider"] is JsonObject))
            o["collider"] = (doc["objects"] as JsonArray).OfType<JsonObject>().First(x => x["id"]?.ToString() == o["id"]?.ToString())["gimbal"]?["collider"]?.DeepClone();   // Python keeps the Sim gimbal's collider in gimbal.collider
        SimPoses = ((doc["sim_poses"] as JsonArray) ?? new JsonArray()).OfType<JsonObject>().Where(p => !(p["builtin"] is JsonNode b && (bool)b)).Select(p => (JsonObject)p.DeepClone()).ToList();
        SavedPaths = ((doc["saved_paths"] as JsonArray) ?? new JsonArray()).OfType<JsonObject>().Select(p => (JsonObject)p.DeepClone()).ToList();
        LoadGlobalPaths();
        ProgLoad(doc["program"] as JsonObject);
        var res = ApplyArmPart(doc);
        ApplyExtraArms(doc);
        Gimbals.AfterRestore(this);
        DeselectAll();
        Playhead = 0;
        // Repeat / Delay under Simulate and Run are kept with the path (0 / 0 when the file has none)
        PlayLoops = doc["repeat"]?["loops"] is JsonNode rl && Num(rl) is double lv ? (int)lv : 0;
        PlayDelay = doc["repeat"]?["delay"] is JsonNode rd && Num(rd) is double dv ? Math.Max(0, dv) : 0;
        PlayRepeatVersion++;
        Version++;
        return res;
    }

    /// <summary>One arm's part of a document: model, base, waypoints (or points), bake, cursor, Sim Arm Cursor components.</summary>
    JsonObject ApplyArmPart(JsonObject doc)
    {
        var model = doc["robot_type"]?.ToString();
        if (!string.IsNullOrEmpty(model) && model != ModelId) LoadModel(model);
        if (doc["spacing"] is JsonNode sp) Spacing = Num(sp) ?? Spacing;
        var ab = doc["arm_base"] as JsonObject;
        if (ab != null || IsDefaultArm) { ArmBase = ab == null ? Pose.Identity : new Pose(Vec3.From(Arr(ab["pos"])), Quat.From(Arr(ab["wxyz"]))); Kin.Base = ArmBase; }
        Waypoints = ((doc["waypoints"] as JsonArray) ?? new JsonArray()).OfType<JsonObject>().Select(Waypoint.FromJson).ToList();
        // files that only stored dur: sum them
        double acc = 0;
        foreach (var (w, o) in Waypoints.Zip(((doc["waypoints"] as JsonArray) ?? new JsonArray()).OfType<JsonObject>()))
        {
            if (w.T == null && o["dur"] is JsonNode d) { acc += Num(d) ?? 0; w.T = acc; } else if (w.T != null) acc = w.T.Value;
        }
        for (int i = 0; i < Waypoints.Count; i++) PlaceSegmentCtrls(i);
        // an Export, a raw pose list or a CineRobo file: waypoints from its points
        bool fromPoints = Waypoints.Count == 0 && doc["points"] is JsonArray { Count: > 0 };
        if (fromPoints)
        {
            ApplyMotionPoints(doc);
            var fmt = doc["format"]?.ToString()?.ToLowerInvariant() ?? "";
            if (fmt is not ("arcspath" or "arcs")) { foreach (var w in Waypoints) w.ForceFk = false; SnapToGrid = false; }   // raw times are off-grid: snap off for this session
        }
        _wpLabel = Waypoints.Count;
        SimCamera = doc["sim_camera"]?.DeepClone() as JsonObject; KeepRecording(new[] { SimCamera }, _ => false);
        LookBars = doc["look_bars"]?.DeepClone() as JsonArray ?? new JsonArray();
        SimTrack = doc["sim_track"]?.DeepClone() as JsonObject ?? NewTrack();
        BotCollider = doc["bot_collider"]?.DeepClone() as JsonObject;
        Segments.Clear(); SyncSegmentCount();
        ImportBakeState(doc["bake"] as JsonObject);
        AssignSampleTimes(); EvaluateTiming();
        var cur = doc["cursor"] as JsonObject;
        if (Arr(cur?["joints"]) is double[] q && q.Length >= Kin.Dof) { SimQ = Kin.Clamp(q.Take(Kin.Dof).ToArray()); }
        SnapCursorToEe();
        SelectedIdx = null; SelectedWpIdxs.Clear(); SelectedSample = null; SelectedCtrl = null;
        ClearHistory();
        var res = new JsonObject { ["ok"] = true, ["count"] = Waypoints.Count, ["waypoints"] = Waypoints.Count };
        if (fromPoints) res["points"] = (doc["points"] as JsonArray).Count;
        if (doc["cinerobo"]?.ToString() == "joints") res["imported_joints"] = AdoptImportedJoints(doc["points"] as JsonArray);   // played as they are (no IK)
        if (doc["cinerobo"] != null) res["cinerobo"] = doc["cinerobo"].DeepClone();
        return res;
    }

    public JsonObject LoadFromPath(string path, bool recovered = false)
    {
        var doc = JsonNode.Parse(File.ReadAllText(path)) as JsonObject;
        var r = ApplyDoc(doc);
        if (r["ok"] is JsonNode ok && (bool)ok)
        {
            Session["path"] = recovered ? doc?["source_path"]?.DeepClone() : path;
            Session["title"] = doc?["title"]?.ToString() ?? System.IO.Path.GetFileNameWithoutExtension(path);
            Session["recovered"] = recovered;
            Session["last_save_ts"] = doc?["last_save_ts"]?.DeepClone() ?? 0.0;
        }
        return r;
    }

    public JsonObject NewProject()
    {
        ApplyDoc(new JsonObject { ["waypoints"] = new JsonArray(), ["robot_type"] = ModelId, ["program"] = new JsonObject { ["mode"] = ProgModeName } });
        SimQ = HomeQDeg.Select(d => d * MathX.Deg).ToArray(); SnapCursorToEe();
        Session = new JsonObject { ["path"] = null, ["title"] = "Path editor", ["last_save_ts"] = 0.0, ["last_autosave_ts"] = 0.0, ["recovered"] = false, ["source"] = null };
        return new JsonObject { ["ok"] = true };
    }

    public JsonObject WriteSaveFile(string path, string title, JsonArray tracks, bool pick)
    {
        if (tracks != null) Tracks = (JsonArray)tracks.DeepClone();
        if (title != null) Session["title"] = title;
        path ??= pick ? null : Session["path"]?.ToString();
        if (path == null && pick)
        {
            var suggest = (Session["title"]?.ToString() ?? "path") + ".arcspath";
            path = PickSavePath?.Invoke(suggest);
            if (path == null && PickSavePath != null) return new JsonObject { ["ok"] = false, ["cancelled"] = true };
            path ??= System.IO.Path.Combine(AppPaths.EnsureDir(AppPaths.PathsDir), SafeName(Session["title"]?.ToString() ?? "path") + ".arcspath");
        }
        Session["last_save_ts"] = Ts;
        var doc = BuildDoc();
        AppPaths.EnsureDir(System.IO.Path.GetDirectoryName(System.IO.Path.GetFullPath(path)));
        File.WriteAllText(path, doc.ToJsonString(Indented));
        Session["path"] = path;
        if (title == null) Session["title"] = System.IO.Path.GetFileNameWithoutExtension(path);
        Log.Info("saved " + path);
        return new JsonObject { ["ok"] = true, ["path"] = path, ["title"] = Session["title"]?.DeepClone() };
    }

    static string SafeName(string s) => new(s.Select(c => char.IsLetterOrDigit(c) || "._-".Contains(c) ? c : '_').ToArray());

    public JsonObject WriteAutosave()
    {
        if (SceneIsEmpty) return new JsonObject { ["ok"] = true, ["skipped"] = true };
        var doc = BuildDoc();
        var stable = (JsonObject)doc.DeepClone(); stable.Remove("saved_at"); stable.Remove("last_autosave_ts"); stable.Remove("last_save_ts");
        var h = stable.ToJsonString();
        if (h == _lastAutosaveHash) return new JsonObject { ["ok"] = true, ["unchanged"] = true };
        Session["last_autosave_ts"] = Ts; doc["last_autosave_ts"] = Ts;
        AppPaths.EnsureDir(AppPaths.StateDir);
        File.WriteAllText(AppPaths.AutosavePath, doc.ToJsonString());
        _lastAutosaveHash = h;
        return new JsonObject { ["ok"] = true, ["path"] = AppPaths.AutosavePath };
    }

    public JsonObject AutosaveOffer()
    {
        var p = AppPaths.AutosavePath;
        if (!File.Exists(p)) return new JsonObject { ["offer"] = false };
        JsonObject d; try { d = JsonNode.Parse(File.ReadAllText(p)) as JsonObject; } catch { return new JsonObject { ["offer"] = false }; }
        if (d == null || ((d["waypoints"] as JsonArray)?.Count ?? 0) == 0 && ((d["objects"] as JsonArray)?.Count ?? 0) == 0 && Blocks.ProgBlocks.IsEmpty(d["program"]?["workspace"] as JsonObject)) return new JsonObject { ["offer"] = false };
        double auto = Num(d["last_autosave_ts"]) ?? 0, man = Num(d["last_save_ts"]) ?? 0;
        bool never = man <= 0;
        if (!never && auto <= man + 0.5) return new JsonObject { ["offer"] = false };
        return new JsonObject { ["offer"] = true, ["never_saved"] = never, ["auto_path"] = p, ["source_path"] = d["source_path"]?.DeepClone(),
            ["title"] = d["title"]?.ToString() ?? "autosave", ["last_autosave_ts"] = auto, ["last_save_ts"] = man };
    }

    /// <summary>Export: the timed joint path plus points (file_manage.write_export_json), with each gimbal's frames and its pose every 0.1 s.</summary>
    public JsonObject Export(string title)
    {
        var ts = ExecSamples();
        var pts = new JsonArray(); double prev = 0;
        foreach (var (t, q, pos, wxyz) in ts)
        {
            pts.Add(new JsonObject { ["dur"] = Math.Round(t - prev, 6), ["q"] = new JsonArray(q.Select(v => (JsonNode)v).ToArray()),
                ["pose"] = new JsonArray(AuboPose(EeFromCursor(pos, wxyz)).Select(v => (JsonNode)v).ToArray()) });
            prev = t;
        }
        var doc = new JsonObject { ["format"] = "arcs_export", ["title"] = title ?? Session["title"]?.DeepClone(), ["robot_type"] = ModelId, ["points"] = pts, ["gimbals"] = Gimbals.ExportTracks() };
        var path = System.IO.Path.Combine(AppPaths.EnsureDir(AppPaths.ExportsDir), SafeName(title ?? Session["title"]?.ToString() ?? "export") + ".json");
        File.WriteAllText(path, doc.ToJsonString(Indented));
        return new JsonObject { ["ok"] = true, ["path"] = path, ["count"] = pts.Count, ["doc"] = doc, ["title"] = doc["title"]?.DeepClone() };
    }
}
