using System.Text.Json.Nodes;
using ArcsSim.Blocks;
using ArcsSim.MathUtil;
using ArcsSim.Python;
using ArcsSim.Runtime;
using Microsoft.AspNetCore.Builder;
using Microsoft.AspNetCore.Http;

namespace ArcsSim.Server;

/// <summary>What the Android app's pages (backend/wwwroot/app.html) read and do besides voice and jogging: timeline, saved paths, camera and Look At.</summary>
public static partial class Routes
{
    static void MapPhoneApp(WebApplication app)
    {
        // the only calls without the key (PhoneHost.Build): a phone that found this PC on the network asks to be let in
        app.MapPost("/api/phone/ask", async (HttpRequest r) => Json(PhoneLink.Request(Str((await Body(r))["name"]), r.HttpContext.Connection.RemoteIpAddress?.ToString())));
        app.MapGet("/api/phone/ask", (HttpRequest r) => Json(PhoneLink.Answer(r.Query["token"], r.HttpContext.Connection.RemoteIpAddress?.ToString())));
        app.MapPost("/api/phone/leave", (HttpContext cx) => { PhoneLink.Leave(cx.Items["phone"] as string); return Json(new JsonObject { ["ok"] = true }); });
        app.MapPost("/api/phone/move", async (HttpRequest r) => { var o = PhoneMove.Step(await Body(r)); PhoneRobot(o); return Json(o); });
        app.MapPost("/api/phone/do", async (HttpRequest r) =>
        {
            var b = await Body(r);
            JsonObject o;
            string act = Str(b["act"]) ?? "";
            try { o = act.StartsWith("prog_") ? Sim.OnProgram(() => PhoneProgram(act, b)) : Sim.OnTimeline(() => PhoneDo(act, b)); } catch (Exception e) { Log.Error("phone " + act, e); o = new JsonObject { ["ok"] = false, ["error"] = e.Message }; }
            PhonePage(o, Str(b["page"]) ?? "", D(b["prog"]), D(b["log"]));
            return Json(o);
        });
        app.MapGet("/api/phone/blocks", () => Json(PhoneBlocks()));
        app.MapGet("/api/phone/devices", () => Json(new JsonObject { ["ok"] = true, ["devices"] = WebcamHost.ListDevices() }));
    }

    static double? Q(HttpRequest r, string key) => double.TryParse(r.Query[key], System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out var v) ? v : null;
    static JsonObject Say(string error) => new() { ["ok"] = false, ["error"] = error };

    const string PcRuns = "The PC is running its program";
    /// <summary>The program and the timeline take turns on the arm: whoever presses play gets what that device shows.</summary>
    static JsonObject TakeTimeline()
    {
        lock (S.Lock)
        {
            if (S.ProgramRunning) return Say(S.BlocksFromPhone ? "The program is running: stop it first" : S.ProgramMode ? PcRuns : "Stop playback first");
            if (S.ProgramMode) S.ProgHighlight(null);   // the sim arm leaves the pose block that is picked on the PC
            return null;
        }
    }

    /// <summary>The program page. Each block joined, taken off or changed on the phone comes as the whole program (prog_set), as the window's own
    /// changes do: the newest one is the program, and both sides read it again when its version moves. It works whichever side of the panel
    /// the window shows.</summary>
    static JsonObject PhoneProgram(string act, JsonObject b)
    {
        JsonObject Act(string a) => S.ProgramAct(new JsonObject { ["act"] = a });
        lock (S.Lock)
            switch (act)
            {
                case "prog_get": return new JsonObject { ["ok"] = true, ["program"] = S.ProgDoc.DeepClone(), ["version"] = S.ProgVersion };
                case "prog_set": return b["program"] is JsonObject doc && doc["stacks"] is JsonArray ? Undoably(() => S.SetProgram(doc)) : Say("program?");
                case "prog_block" when Str(b["ref"]) is { Length: > 0 } rf:   // a thing of the PC's as a block: a saved point, a saved path or an object
                {
                    var type = Str(b["type"]); var from = (type == "saved" ? S.ListSimPoses().OfType<JsonObject>() : type == "path" ? S.SavedPaths : S.Objects).FirstOrDefault(x => Str(x["id"]) == rf);
                    if (type is not ("saved" or "path" or "obj") || from == null && !(type == "obj" && rf == "sim")) return Say("It is gone on the PC");
                    if (type == "obj" && S.ProgObjectCheck(rf, Str(b["accepts"]), Str(b["other"])) is string why) return Say(why);
                    var n = ProgBlocks.New(type); n["ref"] = rf; n["label"] = from == null ? "Sim Arm Cursor" : Str(from["name"]) ?? rf; if (type == "saved") n["q"] = from["q"]?.DeepClone();
                    return new JsonObject { ["ok"] = true, ["block"] = n };
                }
                case "prog_block": return S.ProgNewBlock(Str(b["type"])) is JsonObject nb ? new JsonObject { ["ok"] = true, ["block"] = nb } : Say(Str(b["type"]) == "real_pose" ? "Robot not connected" : "unknown block");
                case "prog_files": return new JsonObject { ["ok"] = true, ["files"] = new JsonArray(ProgFiles().Select(f => (JsonNode)new JsonObject { ["path"] = f, ["defs"] = new JsonArray(ProgBlocks.PyDefs(f).Select(d => (JsonNode)d.name).ToArray()) }).ToArray()) };
                case "prog_check": return S.ProgramAct(new JsonObject { ["act"] = "check_obj", ["ref"] = b["ref"]?.DeepClone(), ["accepts"] = b["accepts"]?.DeepClone(), ["other"] = b["other"]?.DeepClone() });
                case "prog_run" or "prog_step":
                {
                    bool real = Sim.Truthy(b["real"]);
                    if (S.BlocksRunning) return act == "prog_step" ? S.StepProgram(1) : Act("pause");
                    if (real && JogLock.Owner != null) return Say("Occupied: another device has the arm");
                    var r = act == "prog_step" ? S.StepProgram(1, real) : S.RunProgram(real);
                    if (real && Sim.Truthy(r["ok"])) PhoneMove.Running();
                    return r;
                }
                case "prog_stop": return Act("stop");
                case "prog_log_clear": return Act("log_clear");
                default: return Say("unknown: " + act);
            }
    }

    /// <summary>The scripts a phone can put into a block: those in user_files (what is there for other scripts to import left out).</summary>
    static IEnumerable<string> ProgFiles()
    {
        try
        {
            return Directory.EnumerateFiles(AppPaths.UserDir, "*.py", new EnumerationOptions { RecurseSubdirectories = true, MaxRecursionDepth = 3, IgnoreInaccessible = true }).Select(ProgBlocks.RelPath)
                .Where(f => !f.Contains("/tracking/") && !f.Contains("__pycache__")).OrderBy(f => f, StringComparer.OrdinalIgnoreCase).Take(200).ToList();
        }
        catch { return Array.Empty<string>(); }
    }

    /// <summary>Every block there is, for a phone to draw the same ones: groups in their order, then type, colour, rows and mouths of each.</summary>
    static JsonObject PhoneBlocks() => new()
    {
        ["ok"] = true,
        ["groups"] = new JsonArray(ProgBlocks.Groups.Select(g => (JsonNode)new JsonObject { ["id"] = g.id, ["name"] = g.name }).ToArray()),
        ["blocks"] = new JsonArray(ProgBlocks.All.Select(s => (JsonNode)new JsonObject
        {
            ["type"] = s.Type, ["group"] = s.Group, ["out"] = s.Out, ["colour"] = s.Color, ["hidden"] = s.Hidden, ["grows"] = s.Grows, ["bodies"] = new JsonArray(s.Bodies.Select(x => (JsonNode)x).ToArray()),
            ["rows"] = new JsonArray(s.Rows.Select(row => (JsonNode)new JsonArray(row.Select(i => (JsonNode)new JsonObject
            {
                ["kind"] = i.Kind, ["text"] = i.Text, ["key"] = i.Key, ["accepts"] = i.Accepts, ["def"] = i.Kind == "slot" ? i.Def : null, ["options"] = i.Options == null ? null : new JsonArray(i.Options.Select(x => (JsonNode)x).ToArray()), ["variable"] = i.Variable,
            }).ToArray())).ToArray()),
        }).ToArray()),
    };

    /// <summary>One by one what a phone may change; the rest of the app's routes are not there for it.</summary>
    static JsonObject PhoneDo(string act, JsonObject b)
    {
        JsonObject Pass(string path, params string[] keys) => Call(path, new JsonObject(keys.Where(k => b[k] != null).Select(k => KeyValuePair.Create(k, b[k].DeepClone()))));
        switch (act)
        {
            // ---- timeline
            case "add_sim" or "add_real" or "add_point":
            {
                if (TakeTimeline() is JsonObject no) return no;
                var r = Pass(act switch { "add_sim" => "/api/add_waypoint_sim", "add_real" => "/api/add_waypoint_real", _ => "/api/add_waypoint_point" }, "id", "t", "replace");
                if (Sim.Truthy(r["ok"]) && D(r["t"]) is double t) Call("/api/playhead", new JsonObject { ["t"] = t + 1 });   // the next one goes a second later, as with the button
                return r;
            }
            case "time": b["released"] = true; return Pass("/api/keyframe_time", "index", "t", "released");
            case "delete": return Call("/api/delete_keyframes", new JsonObject { ["indices"] = new JsonArray(b["index"]?.DeepClone()) });
            case "rec":   // the record button: a recording starts at the playhead, or the one there stops; on its very start it goes
            {
                if (TakeTimeline() is JsonObject no) return no;
                string id = Str(b["id"]) ?? ""; if (AnyCam(id) == null) return Say("That camera is gone");
                double t = D(b["t"]) ?? S.Playhead; var keys = RecKeys(id); int at = keys.FindLastIndex(k => k.t <= t + 0.02); bool on = at >= 0 && keys[at].rec;
                var next = keys.FindIndex(k => k.t > t + 0.02); bool stops = next >= 0 && !keys[next].rec;   // the stop this recording had
                JsonObject Drop(params int[] l) => Call("/api/track_keys", new JsonObject { ["track"] = "cam_" + id, ["act"] = "delete", ["indices"] = new JsonArray(l.Select(i => (JsonNode)i).ToArray()) });
                if (on && t - keys[at].t < 0.05) return stops ? Drop(at, next) : Drop(at);
                if (on && stops) return Undoably(() => { var mv = new JsonObject { ["track"] = "cam_" + id, ["act"] = "move", ["moves"] = new JsonArray(new JsonObject { ["index"] = next, ["t"] = t }) }; return Call("/api/track_keys", mv); });
                return Call("/api/cam_rec_key", new JsonObject { ["id"] = id, ["t"] = t, ["rec"] = !on });
            }
            case "transition": return Str(b["mode"]) is "auto" or "speed" or "linear" or "manual" ? Pass("/api/transition", "index", "mode") : Say("unknown transition");
            case "speed": return Pass("/api/span_speed", "index", "a", "d");
            case "seek": if (TakeTimeline() is JsonObject busy) return busy; return Pass("/api/playhead", "t");
            case "load": return Call("/api/saved_paths", new JsonObject { ["act"] = "load", ["id"] = Str(b["id"]) });
            case "bake":
                lock (S.Lock) { if (S.EditsLocked) return Say("Stop playback first"); if (S.Waypoints.Count < 2) return Say("A path needs two waypoints"); }
                if (!S.Baking) ServerHost.BakeRequests.Add(new ServerHost.BakeRequest { Spacing = Settings.Num(Settings.Load(), "spacing", 0.05) });
                return new JsonObject { ["ok"] = true };
            case "fraction": return Pass("/api/speed_fraction", "percent");
            case "level":   // the sim arm's J4 to the End Effector Level; the real arm's is a held move (PhoneMove)
                lock (S.Lock) { if (S.EditsLocked || S.Holding) return Say("Stop playback first"); return S.SingleLevel(false, why => { if (!string.IsNullOrEmpty(why)) Log.Info("level: " + why); }) is string no ? Say(no) : new JsonObject { ["ok"] = true }; }

            case "point_save":   // the arm's pose into Bookmarks, as the + buttons there do
            {
                bool real = Sim.Truthy(b["real"]);
                lock (S.Lock) if (real && (!S.RobotConnected || S.RealQ == null)) return Say("Robot not connected");
                return Call("/api/sim_poses", new JsonObject { ["act"] = "add", ["source"] = real ? "real" : "sim" })["pose"] is JsonObject made ? new JsonObject { ["ok"] = true, ["name"] = Str(made["name"]) } : Say("The point could not be saved");
            }

            // ---- playing
            case "play":
                lock (S.Lock)
                {
                    if (TakeTimeline() is JsonObject why) return why;
                    return S.Pb.Active ? Call("/api/sim/pause", new JsonObject()) : Call("/api/simulate", new JsonObject { ["loops"] = S.PlayLoops, ["delay"] = S.PlayDelay });
                }
            case "upload": if (TakeTimeline() is JsonObject wait) return wait; return Call("/api/real/upload", new JsonObject { ["loops"] = S.PlayLoops, ["delay"] = S.PlayDelay });
            case "run":
            {
                if (JogLock.Owner != null) return Say("Occupied: another device has the arm");
                if (TakeTimeline() is JsonObject no) return no;
                var r = Call("/api/real/start", new JsonObject());
                if (Sim.Truthy(r["ok"])) PhoneMove.Running();
                return r;
            }

            // ---- camera
            case "cam_on":
                return Undoably(() =>
                {
                    var o = AnyCam(Str(b["id"])) ?? ArmCam();   // none yet: this one is the only camera a phone adds, more come from the PC
                    if (o == null) return new JsonObject { ["ok"] = S.AddCursorCamera() != null, ["made"] = true };
                    S.UpdateObject(Str(o["id"]), null, null, null, null, null, new JsonObject { ["enabled"] = true }, false);
                    return new JsonObject { ["ok"] = true };
                });
            case "cam_off":
                return Undoably(() =>
                {
                    if (AnyCam(Str(b["id"])) is not JsonObject o) return Say("That camera is gone");
                    S.UpdateObject(Str(o["id"]), null, null, null, null, null, new JsonObject { ["enabled"] = false }, false);
                    bool look = Sim.Truthy(S.SimTrack["on"]) && Mine(Str(o["id"])) != null; if (look) S.SetTrack(new JsonObject { ["on"] = false });
                    return new JsonObject { ["ok"] = true, ["look_off"] = look };
                });
            case "cam_add":
                return Undoably(() => ArmCam() != null ? Say("There is a camera on the arm already: add more on the PC") : S.AddCursorCamera() is JsonObject made ? new JsonObject { ["ok"] = true, ["id"] = Str(made["id"]) } : Say("The camera could not be added"));
            case "cam_set":
                return Undoably(() =>
                {
                    if (AnyCam(Str(b["id"])) is not JsonObject o || b["camera"] is not JsonObject set) return Say("That camera is gone");
                    var c = new JsonObject();
                    foreach (var k in new[] { "cv_index", "index_typed", "use_script", "marker", "manual", "recording" }) if (set[k] != null) c[k] = set[k].DeepClone();
                    if (Str(set["type"]) is "sim" or "webcam" or "opencv" or "sony") c["type"] = Str(set["type"]);
                    if (Str(set["script"]) is string name)   // by its name only: no file of the PC's choosing by a phone
                    {
                        if (CamScripts.List().FirstOrDefault(p => System.IO.Path.GetFileNameWithoutExtension(p) == name) is not string file) return Say("no such script");
                        c["script"] = file; c["no_script"] = false; c["click"] = null;
                    }
                    if (Sim.Truthy(c["recording"]) && !Sim.CamMaster(o["camera"] as JsonObject)) return Say("The camera is off");
                    S.UpdateObject(Str(o["id"]), null, null, null, null, null, c, false);
                    return new JsonObject { ["ok"] = true };
                });
            case "cam_pose":
                return Undoably(() =>
                {
                    if (AnyCam(Str(b["id"])) is not JsonObject o) return Say("That camera is gone");
                    var rpy = Arr(b["rpy"]);
                    S.UpdateObject(Str(o["id"]), null, Arr(b["pos"]), rpy is { Length: >= 3 } ? Quat.FromRpy(rpy[0] * MathX.Deg, rpy[1] * MathX.Deg, rpy[2] * MathX.Deg).ToArray() : null, null, HasParent(o) ? "local" : "world", null, false);
                    return new JsonObject { ["ok"] = true };
                });
            case "cam_click": return Pass("/api/cam_click", "id", "u", "v");
            case "cam_inputs": return Pass("/api/cam_inputs", "id", "inputs");   // without inputs: its question was closed

            // ---- Look At, on the Sim Arm Cursor only
            case "look":   // its offset is always that of a camera on the arm; without one it can only be switched off
                return Undoably(() =>
                {
                    var arm = LookCam(Str(b["id"]));
                    if (arm == null && !(b["on"] != null && !Sim.Truthy(b["on"]))) return Say(NoLookCam);
                    var set = new JsonObject { ["added"] = true };
                    foreach (var k in arm == null ? new[] { "on" } : new[] { "on", "name", "live" }) if (b[k] != null) set[k] = b[k].DeepClone();
                    if (arm != null) set["tool"] = Str(arm["id"]);
                    return S.SetTrack(set);
                });
            case "look_open":   // while it is off, the camera on the arm is made ready to be what looks
                return Undoably(() =>
                {
                    if (LookCam(Str(b["id"])) is JsonObject cam && !Sim.Truthy(S.SimTrack["on"])) S.SetTrack(new JsonObject { ["added"] = true, ["tool"] = Str(cam["id"]) });
                    return new JsonObject { ["ok"] = true };
                });
            default: return Say("unknown: " + act);
        }
    }

    /// <summary>A change made here is one undo step, as one from the window is.</summary>
    static JsonObject Undoably(Func<JsonObject> fn) { lock (S.Lock) { S.EnsureBase(); var r = fn(); S.Commit(); return r; } }

    /// <summary>The start and stop keys of a camera on the timeline.</summary>
    static List<(double t, bool rec)> RecKeys(string id) =>
        (S.Tracks.FirstOrDefault(x => Str(x["id"]) == "cam_" + id)?["keys"] as JsonArray ?? new()).OfType<JsonObject>().Select(k => (t: Sim.Num(k["t"]) ?? 0, rec: Sim.Truthy(k["rec"]))).OrderBy(k => k.t).ToList();
    /// <summary>From when to when it records; the last one may have no end.</summary>
    static JsonArray RecSpans(List<(double t, bool rec)> keys)
    {
        var o = new JsonArray(); double? from = null;
        foreach (var (t, rec) in keys)
            if (rec) from ??= t; else if (from is double a) { o.Add(new JsonArray(a, t)); from = null; }
        if (from is double b) o.Add(new JsonArray(b, null));
        return o;
    }

    const string NoLookCam = "Look At needs a camera on the arm";
    static JsonObject AnyCam(string id) => id == null ? null : S.Objects.FirstOrDefault(o => Str(o["id"]) == id && o["camera"] is JsonObject);
    /// <summary>A camera that sits on the Sim Arm Cursor.</summary>
    static JsonObject Mine(string id) => AnyCam(id) is JsonObject o && S.CursorChildren().Contains(o) ? o : null;
    /// <summary>The cameras on the arm, those that are on first.</summary>
    static IEnumerable<JsonObject> ArmCams() => S.CursorChildren().Where(o => o["camera"] is JsonObject).OrderBy(o => Sim.CamMaster(o["camera"] as JsonObject) ? 0 : 1);
    static JsonObject ArmCam() => ArmCams().FirstOrDefault();
    /// <summary>What Look At turns to its target: the camera picked on the phone if it is on the arm, else the one it uses now, else the first; it has to be on.</summary>
    static JsonObject LookCam(string id)
    {
        var l = ArmCams().Where(o => Sim.CamMaster(o["camera"] as JsonObject)).ToList(); string now = Str(S.SimTrack["tool"]);
        return l.FirstOrDefault(o => Str(o["id"]) == id) ?? l.FirstOrDefault(o => !string.IsNullOrEmpty(now) && (Str(o["name"]) == now || Str(o["id"]) == now)) ?? l.FirstOrDefault();
    }
    static bool HasParent(JsonObject o) => !string.IsNullOrEmpty(Str(o["parent_id"]));

    static bool HasPicture(JsonObject o) => Str(o["id"]) is string id && o["camera"] is JsonObject c && (S.CamFrames.ContainsKey(id) || Sim.CamMaster(c) && Str(c["type"]) == "sim");

    /// <summary>What one page of the app shows: "time", "prog", "paths", "cam", "look"; `prog` and `log`: the program's version and the log's number the phone has. A bake holds the lock for long: then only how far it is.</summary>
    static void PhonePage(JsonObject o, string page, double? prog = null, double? log = null)
    {
        o["baking"] = S.Baking ? new JsonObject { ["done"] = S.BakeProgress.done, ["total"] = S.BakeProgress.total } : null;
        if (!Monitor.TryEnter(S.Lock, 60)) return;
        try
        {
            var p = new JsonObject { ["arm_name"] = S.ArmName(), ["pc_runs"] = S.ProgramMode && S.ProgramRunning && !S.BlocksFromPhone, ["blocks_run"] = S.BlocksRunning, ["locked"] = S.EditsLocked, ["move"] = S.HoldMoveStatus(), ["fraction"] = S.RobotConnected ? S.Robot.Fraction : null };
            p["play"] = new JsonObject
            {
                ["sim"] = S.Pb.Active, ["paused"] = S.Pb.Paused, ["real"] = S.Rp.Active || S.ProgramOnReal, ["uploading"] = S.Rp.Uploading, ["uploaded"] = S.Rp.Uploaded,
                ["at_start"] = S.RealAtStart(), ["phase"] = S.Rp.Phase ?? "", ["head"] = S.Playhead,
            };
            if (page is "jog" or "time" or "cam" or "look") p["ask"] = S.CamAskStatus();   // where a camera's picture can be tapped
            p["films"] = S.FilmNews(true);
            if (page is "jog" or "time") p["points"] = new JsonArray(S.ListSimPoses().OfType<JsonObject>().Where(x => Str(x["id"]) != "real").Select(x => (JsonNode)new JsonObject { ["id"] = Str(x["id"]), ["name"] = Str(x["name"]), ["pos"] = x["pos"]?.DeepClone() }).ToArray());
            switch (page)
            {
                case "time":
                {
                    var tl = S.TimelinePayload(); var speeds = S.BakeStatus();
                    p["keys"] = new JsonArray((tl["keyframes"] as JsonArray).OfType<JsonObject>().Select((k, i) => (JsonNode)new JsonObject
                    {
                        ["t"] = k["t"]?.DeepClone(), ["pos"] = k["pos"]?.DeepClone(), ["ok"] = Str(k["status"]), ["real"] = S.Waypoints[i].AddedFrom == "real", ["trans"] = Str(k["transition"]), ["speed"] = k["speed"]?.DeepClone(),
                        ["pause"] = k["pause"]?.DeepClone(), ["fast"] = i < S.Segments.Count && S.Segments[i].Timing == "too_fast", ["fail"] = i < S.Segments.Count && S.Segments[i].Status == "fail",
                    }).ToArray());
                    p["name"] = S.Waypoints.Count > 0 && S.Waypoints[0].ClipName is { Length: > 0 } clip && S.Waypoints.All(w => w.ClipName == clip) ? clip : Str(S.Session["title"]) ?? "";
                    p["runnable"] = Sim.Truthy(tl["runnable"]); p["playable"] = Sim.Truthy(tl["sim_runnable"]);
                    p["pending"] = (int)(Sim.Num(speeds["pending"]) ?? 0);
                    p["recs"] = new JsonArray(ArmCams().Concat(S.Objects.Where(x => x["camera"] is JsonObject && Mine(Str(x["id"])) == null)).Select(x => (JsonNode)new JsonObject { ["id"] = Str(x["id"]), ["name"] = Str(x["name"]), ["spans"] = RecSpans(RecKeys(Str(x["id"]))) }).ToArray());
                    break;
                }
                case "prog":
                {
                    var st = Sim.OnProgram(S.ProgStatus);
                    st.Remove("mode"); p["prog"] = st;
                    if (prog != S.ProgVersion) p["program"] = S.ProgDoc.DeepClone();
                    if (log != D(st["log_seq"])) { var l = S.ProgramAct(new JsonObject { ["act"] = "log" }); p["log"] = new JsonObject { ["seq"] = l["seq"]?.DeepClone(), ["lines"] = l["lines"]?.DeepClone() }; }
                    JsonArray Names(IEnumerable<JsonObject> l) => new(l.Select(x => (JsonNode)new JsonObject { ["id"] = Str(x["id"]), ["name"] = Str(x["name"]) }).ToArray());
                    p["names"] = new JsonObject { ["objects"] = new JsonArray(S.Objects.Select(x => (id: Str(x["id"]), name: Str(x["name"]))).Prepend((id: "sim", name: "Sim Arm Cursor")).Select(x => (JsonNode)new JsonObject { ["id"] = x.id, ["name"] = x.name, ["cam"] = S.ProgObjectCheck(x.id, "cam") == null, ["look"] = S.ProgObjectCheck(x.id, "look") == null }).ToArray()), ["points"] = Names(S.ListSimPoses().OfType<JsonObject>().Where(x => Str(x["id"]) != "real")), ["paths"] = Names(S.SavedPaths) };
                    break;
                }
                case "paths":
                    p["paths"] = new JsonArray(S.SavedPaths.Select(x => (JsonNode)new JsonObject
                    {
                        ["id"] = Str(x["id"]), ["name"] = Str(x["name"]), ["n"] = (x["waypoints"] as JsonArray)?.Count ?? 0,
                        ["s"] = x["waypoints"] is JsonArray { Count: > 1 } w ? (Sim.Num(w[^1]?["t"]) ?? 0) - (Sim.Num(w[0]?["t"]) ?? 0) : 0,
                        ["loaded"] = S.Waypoints.Count > 0 && S.Waypoints.All(k => k.ClipPath == Str(x["id"])),
                    }).ToArray());
                    break;
                case "cam" or "look":
                    p["cams"] = new JsonArray(ArmCams().Concat(S.Objects.Where(x => x["camera"] is JsonObject && Mine(Str(x["id"])) == null)).Select(x =>
                    {
                        bool local = HasParent(x); var c = (JsonObject)x["camera"]; var e = Quat.From(Arr(x[local ? "local_wxyz" : "wxyz"])).ToRpy(); string id = Str(x["id"]);
                        return (JsonNode)new JsonObject
                        {
                            ["id"] = id, ["name"] = Str(x["name"]), ["arm"] = Mine(id) != null, ["enabled"] = Sim.CamMaster(c), ["type"] = Str(c["type"]) ?? "sim", ["cv_index"] = c["cv_index"]?.DeepClone(), ["index_typed"] = c["index_typed"]?.DeepClone(), ["use_script"] = c["use_script"]?.DeepClone(),
                            ["script"] = Sim.Truthy(c["no_script"]) || Str(c["script"]) is not { Length: > 0 } sc ? null : System.IO.Path.GetFileNameWithoutExtension((CamScripts.Renamed(System.IO.Path.GetFileName(sc.Replace('\\', '/'))) ?? sc).Replace('\\', '/')),
                            ["marker"] = Str(c["marker"]) ?? "none", ["manual"] = Sim.Truthy(c["manual"]), ["recording"] = Sim.Truthy(c["recording"]), ["error"] = c["error"]?.DeepClone(), ["inputs"] = S.CamInputs(c),
                            ["pos"] = x[local ? "local_pos" : "pos"]?.DeepClone(), ["rpy"] = new JsonArray(Round(e.X / MathX.Deg), Round(e.Y / MathX.Deg), Round(e.Z / MathX.Deg)), ["picture"] = HasPicture(x),
                        };
                    }).ToArray());
                    p["scripts"] = new JsonArray(CamScripts.List().Select(f => (JsonNode)System.IO.Path.GetFileNameWithoutExtension(f)).ToArray());
                    p["look"] = S.TrackStatus(S.SimTrack); p["look_cam"] = Str(LookCam(null)?["id"]);   // null: no camera on the arm is on, and Look At is off
                    p["targets"] = new JsonArray(S.Objects.Where(x => !S.CursorChildren().Contains(x)).Select(x => (JsonNode)new JsonObject { ["id"] = Str(x["id"]), ["name"] = Str(x["name"]) }).ToArray());
                    break;
            }
            o["page"] = p;
        }
        finally { Monitor.Exit(S.Lock); }
    }
    static double Round(double v) => Math.Round(v * 1000) / 1000;
}
