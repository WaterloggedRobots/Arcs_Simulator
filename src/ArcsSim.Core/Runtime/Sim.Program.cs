using System.Text.Json.Nodes;
using ArcsSim.Blocks;
using ArcsSim.MathUtil;

namespace ArcsSim.Runtime;

/// <summary>
/// Program mode: the timeline panel's other face, where the arm is programmed with blocks (Blocks/ProgBlocks.cs).
/// This part keeps the program, swaps the two modes, and works out what the window shows while editing (conversion
/// results, the sim arm at a highlighted pose block). Sim.ProgramRun.cs runs it.
/// </summary>
public sealed partial class Sim
{
    public bool ProgramMode;
    public const string NoTimeline = "The timeline is off in program mode";
    /// <summary>Set while a phone's timeline page is served: it works on the timeline whatever the window shows.</summary>
    [ThreadStatic] static bool _onTimeline;
    /// <summary>Program mode, and it isn't the phone that asks.</summary>
    public bool TimelineOff => ProgramMode && !_onTimeline;
    public static T OnTimeline<T>(Func<T> f) { bool was = _onTimeline; _onTimeline = true; try { return f(); } finally { _onTimeline = was; } }
    /// <summary>Set while a phone's program page is served: it works on the program whatever the window shows.</summary>
    [ThreadStatic] static bool _onProgram;
    bool ProgramOff => !ProgramMode && !_onProgram;
    public static T OnProgram<T>(Func<T> f) { bool was = _onProgram; _onProgram = true; try { return f(); } finally { _onProgram = was; } }
    /// <summary>The path plays, on either arm: in program mode that is the phone's doing.</summary>
    public bool TimelinePlaying => Pb.Active || Rp.Active || Rp.Uploading;
    public JsonObject ProgDoc = ProgBlocks.Empty();
    /// <summary>Moves when the program or the mode changes: the window reads the program again.</summary>
    public int ProgVersion = 1;
    /// <summary>What blocks show under themselves: static results while editing, then what a run worked out.</summary>
    Dictionary<string, (string text, bool err)> _progStatic = new();
    Dictionary<string, double[]> _progKept = new();   // what the Sim pose and Real pose blocks hold (m, rad), to show on them
    Dictionary<string, ProgVal> _progVals = new();
    string _progStaticKey;
    string _progHi; double[] _progHiKeep, _progHiShown; string _progHiNote;

    // ------------------------------------------------------------ the two modes
    /// <summary>Swap timeline and program mode. Each keeps what is on it; Simulate and Run play the one that is shown.</summary>
    public JsonObject SetProgramMode(bool on)
    {
        if (on == ProgramMode) return new JsonObject { ["ok"] = true, ["mode"] = ProgModeName };
        if (EachArm(() => EditsLocked).Any(r => r.r)) return new JsonObject { ["ok"] = false, ["error"] = "stop playback first" };
        ProgHighlight(null);
        if (on) EachArm(() => { if (Rp.Uploaded) StopRealPath(); return true; });   // an uploaded path doesn't wait behind the program
        ProgramMode = on;
        ProgTouched();
        Log.Info("panel: " + ProgModeName + " mode");
        return new JsonObject { ["ok"] = true, ["mode"] = ProgModeName };
    }
    string ProgModeName => ProgramMode ? "program" : "timeline";

    void ProgTouched() { ProgVersion++; _progStaticKey = null; _run.ClearResults(); Version++; }

    /// <summary>The program as the window or a phone has just changed it: whole, so the newest change is what both show. Where the blocks lie on
    /// a phone is its own affair: a stack the program had keeps its place here.</summary>
    public JsonObject SetProgram(JsonObject doc)
    {
        if (ProgramOff) return new JsonObject { ["ok"] = false, ["error"] = "not in program mode" };
        if (_run.Active) return new JsonObject { ["ok"] = false, ["error"] = "stop the program first" };
        var was = ProgBlocks.Stacks(ProgDoc);
        ProgDoc = ProgBlocks.Clean(doc);
        if (_onProgram)
            foreach (var st in ProgBlocks.Stacks(ProgDoc))
                if (was.FirstOrDefault(o => HeadId(o) == HeadId(st)) is JsonObject old) { st["x"] = old["x"]?.DeepClone(); st["y"] = old["y"]?.DeepClone(); }
        ProgTouched();
        if (_progHi != null) ProgHighlight(_progHi);   // the sim arm follows the values being typed
        return new JsonObject { ["ok"] = true, ["version"] = ProgVersion, ["program"] = ProgDoc.DeepClone() };
    }

    static string HeadId(JsonObject stack) => ProgBlocks.Id(ProgBlocks.List(stack["blocks"]).First());

    /// <summary>A block as the block list gives it; Sim pose and Real pose hold where their arm is now. Null for a pose of a robot that isn't there.</summary>
    public JsonObject ProgNewBlock(string type)
    {
        if (ProgBlocks.Get(type) is not { Hidden: false }) return null;
        var b = ProgBlocks.New(type);
        if (!ProgBlocks.ArmPose(b)) return b;
        if (ProgArmQ(type == "real_pose") is not double[] q) return null;
        b["q"] = new JsonArray(q.Select(v => (JsonNode)v).ToArray());
        return b;
    }

    // ------------------------------------------------------------ files
    /// <summary>For the .arcspath and undo: the mode and the block workspace.</summary>
    JsonObject ProgSave() => new() { ["mode"] = ProgModeName, ["workspace"] = ProgBlocks.IsEmpty(ProgDoc) ? null : ProgDoc.DeepClone() };

    void ProgLoad(JsonObject o)
    {
        _progHi = null; _progHiKeep = null; _progHiNote = null;
        ProgramMode = o?["mode"]?.ToString() == "program";
        ProgDoc = o?["workspace"] is JsonObject w ? ProgBlocks.Clean(w) : ProgBlocks.Empty();
        ProgTouched();
    }

    public const string WorkspaceFormat = "arcs_workspace";

    /// <summary>Export in program mode: the block workspace on its own.</summary>
    public JsonObject ExportWorkspace(string title)
    {
        title ??= Session["title"]?.ToString();
        var doc = new JsonObject { ["format"] = WorkspaceFormat, ["version"] = 1, ["title"] = title, ["workspace"] = ProgDoc.DeepClone() };
        // the saved paths its blocks play go along
        doc["paths"] = new JsonArray(ProgPathRefs(ProgBlocks.WalkAll(ProgDoc)).Select(SavedPath).Where(r => r != null).Select(r => (JsonNode)r.DeepClone()).ToArray());
        var path = System.IO.Path.Combine(AppPaths.EnsureDir(AppPaths.ExportsDir), SafeName(title ?? "workspace") + "_workspace.json");
        File.WriteAllText(path, doc.ToJsonString(Indented));
        return new JsonObject { ["ok"] = true, ["path"] = path, ["count"] = ProgBlocks.WalkAll(ProgDoc).Count(), ["title"] = title };
    }

    /// <summary>Import: a workspace .json in program mode, a path .json in timeline mode; the other mode's file is refused.</summary>
    public JsonObject ImportJson(string path)
    {
        static JsonObject Err(string e) => new() { ["ok"] = false, ["error"] = e };
        if (EditsLocked) return Err("stop playback first");
        JsonNode n; try { n = JsonNode.Parse(File.ReadAllText(path)); } catch (Exception e) { return Err("Can't read this file: " + e.Message); }
        bool ws = (n as JsonObject)?["format"]?.ToString() == WorkspaceFormat;
        if (ProgramMode)
        {
            if (!ws || (n as JsonObject)["workspace"] is not JsonObject w || w["stacks"] is not JsonArray) return Err("This isn't a workspace file. Program mode imports workspace .json files; switch to the timeline to import a path.");
            ProgHighlight(null);
            foreach (var r0 in ((n as JsonObject)["paths"] as JsonArray ?? new()).OfType<JsonObject>())
                if (r0["id"]?.ToString() is { Length: > 0 } pid && SavedPath(pid) == null) { var c = (JsonObject)r0.DeepClone(); c["store"] = "local"; SavedPaths.Add(c); }
            ProgDoc = ProgBlocks.Clean(w); ProgTouched();
            return new JsonObject { ["ok"] = true, ["blocks"] = ProgBlocks.WalkAll(ProgDoc).Count() };
        }
        if (ws) return Err("This is a block workspace. Switch to program mode to import it.");
        var keep = ProgDoc;
        var r = LoadFromPath(path);
        if (Truthy(r["ok"]) && ProgBlocks.IsEmpty(ProgDoc) && !ProgBlocks.IsEmpty(keep)) { ProgDoc = keep; ProgTouched(); ClearHistory(); }   // only the timeline's side is imported
        Session["path"] = null;   // Save asks for a name: the imported .json is not the path's file
        return r;
    }

    // ------------------------------------------------------------ results while editing
    /// <summary>Walk the program from Start with the arm at its start pose (where it is now while that isn't set), as far as that can be known without running
    /// it, and work out every value block.</summary>
    void ProgStatic()
    {
        var target = PrimaryTargetPos();
        var key = $"{ProgVersion}|{_loadedArm}|{ModelId}|{string.Join(",", (_progHiKeep ?? SimQ).Select(v => v.ToString("F4")))}|{ArmBase.P}{ArmBase.Q.W:F4}{ArmBase.Q.Z:F4}|{(target is Vec3 t ? $"{t.X:F3},{t.Y:F3},{t.Z:F3}" : "")}|{(RealQ == null ? "" : string.Join(",", RealQ.Select(v => v.ToString("F3"))))}|{string.Join(",", SimPoses.Select(p => p["id"]))}|{string.Join(",", SavedPaths.Select(p => p["id"]))}";
        if (key == _progStaticKey) return;
        _progStaticKey = key;
        _progStatic = new(); _progVals = new(); _progKept = new();
        var q0 = _progHiKeep ?? SimQ;
        // a column that carries on another is walked from there; one nothing leads to comes last
        var cols = ProgBlocks.Stacks(ProgDoc).Where(s => ProgBlocks.Type(ProgBlocks.List(s["blocks"]).FirstOrDefault()) == "ext").ToDictionary(s => ProgBlocks.List(s["blocks"]).First()["pair"]?.ToString() ?? "", s => s);
        foreach (var st in ProgBlocks.Stacks(ProgDoc).Where(s => !cols.ContainsValue(s)).ToList()) Walk(st);
        while (cols.Count > 0) { var (k, st) = cols.First(); cols.Remove(k); Walk(st); }
        void Walk(JsonObject st)
        {
            var ev = new ProgEval(this, q0); double? time = null;
            StaticList(ProgBlocks.List(st["blocks"]), ev, ref time, cols);
        }
    }

    void StaticList(IEnumerable<JsonObject> blocks, ProgEval ev, ref double? time, Dictionary<string, JsonObject> cols)
    {
        foreach (var b in blocks)
        {
            if (ProgBlocks.Type(b) == "extend" && cols.Remove(b["pair"]?.ToString() ?? "", out var next)) StaticList(ProgBlocks.List(next["blocks"]), ev, ref time, cols);
            StaticValues(b, ev);
            var type = ProgBlocks.Type(b);
            if (type == "start" && ProgBlocks.Plugged(b, "pose") is JsonObject sp && !ProgBlocks.Unset(sp) && _progVals.TryGetValue(ProgBlocks.Id(sp), out var at0) && at0.V?.Length == 6)
            {
                if ((at0.Q ?? ev.Ik(at0.V, SimQ)) is double[] q0) ev.SetQ(q0); else _progStatic[ProgBlocks.Id(b)] = ("the arm can't reach this pose", true);
            }
            if (type == "set_speed") time = null;
            if (type == "set_time") try { time = ev.N(b, "t"); } catch (Exception e) when (e is ProgUnknown or ProgError) { time = null; }
            if (type is "move" or "movej" && ProgBlocks.Plugged(b, type == "move" ? "pose" : "q") is JsonObject p && _progVals.TryGetValue(ProgBlocks.Id(p), out var to))
            {
                if (time is double t && t > 0)
                    _progStatic[ProgBlocks.Id(b)] = (TimeText(type == "move" ? ProgMove.Line(ev.Pose, to.V, 100) : ProgMove.Joints(ev.Q ?? ev.Ik(ev.Pose, SimQ) ?? SimQ, to.V, 100), t, out _, out _), false);
                if (type == "move") ev.SetPose(to.V); else ev.SetQ(to.V);
            }
            if (type is "move_arc" or "move_spline") try
            {
                ProgMove mv; double[] goal = null, q = null;
                if (type == "move_arc") { goal = ev.In(b, "to").V; mv = ArcMove(ArcThrough(ev.Pose, ev.In(b, "via").V, goal) ?? throw new ProgError(ProgBlocks.Id(b), NoArc)); }
                else { var pts = SplinePoints(ev, b); q = pts[^1]; mv = ProgMove.Spline(SplineWay(ProgBlocks.Id(b), ev.Q ?? ev.Ik(ev.Pose, SimQ) ?? SimQ, pts).turn, 100); }
                if (time is double t && t > 0) _progStatic[ProgBlocks.Id(b)] = (TimeText(mv, t, out _, out _), false);
                if (q != null) ev.SetQ(q); else ev.SetPose(goal);
            }
            catch (ProgUnknown) { }
            catch (ProgError) when (EmptyIn(b)) { }   // still being built
            catch (ProgError e) { _progStatic[e.Block] = (e.Message, true); }
            if (type == "move_path" && ProgBlocks.Plugged(b, "p") is JsonObject pp)
            {
                var rec = SavedPath(pp["ref"]?.ToString());
                _progStatic[ProgBlocks.Id(b)] = rec == null ? ("this saved path is gone", true) : ($"takes {PathTime(rec):0.0#} s", false);
                if (rec != null && PathEndQ(rec) is double[] end) ev.SetQ(end);
            }
            foreach (var k in ProgBlocks.Get(type).Bodies) StaticList(ProgBlocks.List(b[k]), ev, ref time, cols);
        }
    }

    /// <summary>The speed a move needs to take t seconds, in words; slow: even 100 % takes longer.</summary>
    static string TimeText(ProgMove mv, double t, out double pct, out bool slow)
    {
        pct = 100; slow = false;
        if (mv.Nothing) return "no distance to move";
        pct = mv.PctFor(t, out var quick);
        slow = t < quick - 0.005;
        return slow ? $"⚠ too fast: {t:0.##} s asked, it takes {quick:0.0#} s at 100%" : pct < 10 ? $"{pct:0.0#}% for {t:0.##} s" : $"{pct:0.#}% for {t:0.##} s";
    }

    /// <summary>Every value block inside b, innermost first.</summary>
    void StaticValues(JsonObject b, ProgEval ev)
    {
        foreach (var s in ProgBlocks.SlotsOf(b))
            if (ProgBlocks.Plugged(b, s.Key) is JsonObject p) StaticValues(p, ev);
        var spec = ProgBlocks.Get(ProgBlocks.Type(b)); var id = ProgBlocks.Id(b);
        if (spec.Out is "hat" or "stmt") return;
        try
        {
            var v = ev.Eval(b);
            _progVals[id] = v;
            if (ProgBlocks.ArmPose(b)) _progKept[id] = v.V;
            if (spec.Result) _progStatic[id] = (v.ToString(), false);
        }
        catch (ProgUnknown) { if (spec.Result) _progStatic[id] = ("worked out when the program runs", false); }
        catch (ProgError e)
        {
            if (ProgBlocks.ArmPose(b) && ProgBlocks.Unset(b)) return;   // its dashes say so
            // an input missing further in is shown there; "needs a block" is no mistake while still building
            bool mine = e.Block == id;
            if (mine && !e.Message.StartsWith("needs")) _progStatic[id] = (e.Message, true);
            else if (spec.Result) _progStatic[id] = (mine ? e.Message : "–", false);
        }
    }

    // ------------------------------------------------------------ highlight
    /// <summary>A block picked in the workspace: a pose or joints block shows the sim arm there; anything else (or null) puts it back.</summary>
    public JsonObject ProgHighlight(string id)
    {
        if (_run.Active) return new JsonObject { ["ok"] = false };
        _progHi = null; _progHiNote = null;
        var b = id == null || !ProgramMode ? null : ProgBlocks.WalkAll(ProgDoc).FirstOrDefault(x => ProgBlocks.Id(x) == id);
        double[] q = null;
        if (b != null)
        {
            _progHi = id;
            if (ProgBlocks.Get(ProgBlocks.Type(b)).Out is "pose" or "joints" && !ProgBlocks.Unset(b))
            {
                ProgStatic();
                if (_progVals.TryGetValue(id, out var v))
                {
                    q = v.Kind == "joints" ? v.V : v.Q ?? new ProgEval(this, SimQ).Ik(v.V, SimQ);
                    if (q == null) _progHiNote = "the arm can't reach this pose";
                }
            }
        }
        // jogged away from the shown pose since: that is where the arm stays
        if (_progHiKeep != null && MathX.MaxAbsDiff(SimQ, _progHiShown) > 1e-6) _progHiKeep = null;
        if (q != null)
        {
            _progHiKeep ??= MathX.Copy(SimQ);
            SetSimQ(q); _progHiShown = MathX.Copy(SimQ);
        }
        else if (_progHiKeep != null) { var back = _progHiKeep; _progHiKeep = null; SetSimQ(back); }
        Version++;
        return new JsonObject { ["ok"] = true, ["shown"] = q != null, ["note"] = _progHiNote };
    }

    /// <summary>The joints a Sim pose or Real pose block stores now: the sim arm's own ones, not those a picked block shows;
    /// null without a robot.</summary>
    public double[] ProgArmQ(bool real)
    {
        if (real) return RobotConnected ? MathX.Copy(RealQ) : null;
        return MathX.Copy(_progHiKeep != null && MathX.MaxAbsDiff(SimQ, _progHiShown) <= 1e-6 ? _progHiKeep : SimQ);
    }

    // ------------------------------------------------------------ status
    public JsonObject ProgStatus()
    {
        // a program a phone started runs behind the timeline too: the window's Stop and its Sim / Real switch know of it
        if (ProgramOff) return new JsonObject { ["mode"] = "timeline", ["version"] = ProgVersion, ["run"] = !_run.Active ? null : new JsonObject { ["active"] = true, ["single"] = _run.Single, ["real"] = _run.Real, ["paused"] = _run.Paused } };
        if (!_run.Active) ProgStatic();
        var res = new JsonObject();
        foreach (var (id, r) in _progStatic) res[id] = new JsonObject { ["text"] = r.text, ["err"] = r.err };
        foreach (var (id, r) in _run.Results) res[id] = new JsonObject { ["text"] = r, ["err"] = false };
        if (_progHi != null && _progHiNote != null) res[_progHi] = new JsonObject { ["text"] = _progHiNote, ["err"] = true };
        if (_run.Error != null && _run.ErrorBlock != null) res[_run.ErrorBlock] = new JsonObject { ["text"] = _run.Error, ["err"] = true };
        return new JsonObject
        {
            ["mode"] = "program", ["timeline_playing"] = TimelinePlaying, ["log_seq"] = ProgLogSeq, ["scripts"] = Python.ScriptRun.Running, ["version"] = ProgVersion, ["empty"] = ProgBlocks.IsEmpty(ProgDoc), ["at_start"] = !_run.Active && ProgAtStartNow(), ["results"] = res, ["kept"] = new JsonObject(_progKept.Select(k => KeyValuePair.Create(k.Key, (JsonNode)new JsonArray(k.Value.Select(x => (JsonNode)x).ToArray())))),
            ["run"] = new JsonObject
            {
                ["active"] = _run.Active, ["single"] = _run.Single, ["real"] = _run.Real, ["paused"] = _run.Paused, ["stepping"] = _run.Stepping, ["steps"] = _run.Steps, ["block"] = _run.Active ? _run.Block : null, ["also"] = new JsonArray((_run.Active ? _run.Also.Values : Array.Empty<string>()).Select(x => (JsonNode)x).ToArray()), ["seq"] = _run.Seq,
                ["error"] = _run.Single ? null : _run.Error, ["error_block"] = _run.ErrorBlock, ["t"] = _run.T, ["note"] = _run.Finish,
            },
        };
    }

    /// <summary>/api/program: get, set {program}, mode {mode}, highlight {id}, run {real, step}, to_start (the real arm to the start pose, until
    /// /api/move_release), pause, step {dir, real}, stop,
    /// export_py {path} (Sim.ProgramExport.cs; export_state: how far it is), log, log_clear, note {kind, text} (a line from the window), check_obj {ref, accepts, other}. The red button is /api/estop.</summary>
    public JsonObject ProgramAct(JsonObject b)
    {
        switch (b["act"]?.ToString())
        {
            case "set": return SetProgram(b["program"] as JsonObject);
            case "mode": return SetProgramMode(b["mode"]?.ToString() == "program");
            case "highlight": return ProgHighlight(b["id"]?.ToString());
            case "to_start": return GoToProgStart();
            case "run": return RunProgram(Truthy(b["real"]), Truthy(b["step"]));
            case "step": return StepProgram(Num(b["dir"]) < 0 ? -1 : 1, Truthy(b["real"]));
            case "log": return ProgLogJson();
            case "log_clear": ProgLogClear(); return new JsonObject { ["ok"] = true };
            case "note": ProgLog(b["kind"]?.ToString() is "error" ? "error" : b["kind"]?.ToString() is "warning" ? "warning" : "info", b["text"]?.ToString()); return new JsonObject { ["ok"] = true };
            case "check_obj": { var why = ProgObjectCheck(b["ref"]?.ToString(), b["accepts"]?.ToString(), b["other"]?.ToString()); return new JsonObject { ["ok"] = why == null, ["error"] = why, ["name"] = ProgObjectName(b["ref"]?.ToString()) }; }
            case "export_py": return ExportPython(b["path"]?.ToString());
            case "export_state": { var st = ExportState(); st["ok"] = true; return st; }
            case "pause": return new JsonObject { ["ok"] = true, ["paused"] = ToggleProgramPause() };
            case "stop": StopProgram(); return new JsonObject { ["ok"] = true };
            default: return new JsonObject { ["ok"] = true, ["program"] = ProgDoc.DeepClone(), ["status"] = ProgStatus(), ["version"] = ProgVersion };
        }
    }
}
