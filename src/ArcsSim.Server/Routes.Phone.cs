using System.Text.Json.Nodes;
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
            try { o = Sim.OnTimeline(() => PhoneDo(Str(b["act"]) ?? "", b)); } catch (Exception e) { Log.Error("phone " + Str(b["act"]), e); o = new JsonObject { ["ok"] = false, ["error"] = e.Message }; }
            PhonePage(o, Str(b["page"]) ?? "");
            return Json(o);
        });
        app.MapGet("/api/phone/devices", () => Json(new JsonObject { ["ok"] = true, ["devices"] = WebcamHost.ListDevices() }));
    }

    static JsonObject Say(string error) => new() { ["ok"] = false, ["error"] = error };

    const string PcRuns = "The PC is running its program";
    /// <summary>The program and the timeline take turns on the arm: the PC's play button runs what its window shows, the phone's always the timeline.</summary>
    static JsonObject TakeTimeline()
    {
        lock (S.Lock)
        {
            if (S.ProgramRunning) return Say(S.ProgramMode ? PcRuns : "Stop playback first");
            if (S.ProgramMode) S.ProgHighlight(null);   // the sim arm leaves the pose block that is picked on the PC
            return null;
        }
    }

    /// <summary>One by one what a phone may change; the rest of the app's routes are not there for it.</summary>
    static JsonObject PhoneDo(string act, JsonObject b)
    {
        JsonObject Pass(string path, params string[] keys) => Call(path, new JsonObject(keys.Where(k => b[k] != null).Select(k => KeyValuePair.Create(k, b[k].DeepClone()))));
        switch (act)
        {
            // ---- timeline
            case "add_sim" or "add_real":
            {
                if (TakeTimeline() is JsonObject no) return no;
                var r = Pass(act == "add_sim" ? "/api/add_waypoint_sim" : "/api/add_waypoint_real", "t", "replace");
                if (Sim.Truthy(r["ok"]) && D(r["t"]) is double t) Call("/api/playhead", new JsonObject { ["t"] = t + 1 });   // the next one goes a second later, as with the button
                return r;
            }
            case "time": b["released"] = true; return Pass("/api/keyframe_time", "index", "t", "released");
            case "delete": return Call("/api/delete_keyframes", new JsonObject { ["indices"] = new JsonArray(b["index"]?.DeepClone()) });
            case "transition": return Str(b["mode"]) is "auto" or "speed" or "linear" or "manual" ? Pass("/api/transition", "index", "mode") : Say("unknown transition");
            case "speed": return Pass("/api/span_speed", "index", "a", "d");
            case "seek": if (TakeTimeline() is JsonObject busy) return busy; return Pass("/api/playhead", "t");
            case "load": return Call("/api/saved_paths", new JsonObject { ["act"] = "load", ["id"] = Str(b["id"]) });
            case "bake":
                lock (S.Lock) { if (S.EditsLocked) return Say("Stop playback first"); if (S.Waypoints.Count < 2) return Say("A path needs two waypoints"); }
                if (!S.Baking) ServerHost.BakeRequests.Add(new ServerHost.BakeRequest { Spacing = Settings.Num(Settings.Load(), "spacing", 0.05) });
                return new JsonObject { ["ok"] = true };
            case "fraction": return Pass("/api/speed_fraction", "percent");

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
                    var o = Mine(Str(b["id"])) ?? S.CursorChildren().FirstOrDefault(x => x["camera"] is JsonObject);
                    if (o == null) return new JsonObject { ["ok"] = S.AddCursorCamera() != null, ["made"] = true };
                    S.UpdateObject(Str(o["id"]), null, null, null, null, null, new JsonObject { ["enabled"] = true }, false);
                    return new JsonObject { ["ok"] = true };
                });
            case "cam_off":
                return Undoably(() =>
                {
                    if (Mine(Str(b["id"])) is not JsonObject o) return Say("No camera on the arm");
                    S.UpdateObject(Str(o["id"]), null, null, null, null, null, new JsonObject { ["enabled"] = false }, false);
                    bool look = Sim.Truthy(S.SimTrack["on"]); if (look) S.SetTrack(new JsonObject { ["on"] = false });
                    return new JsonObject { ["ok"] = true, ["look_off"] = look };
                });
            case "cam_set":
                return Undoably(() =>
                {
                    if (Mine(Str(b["id"])) is not JsonObject o || b["camera"] is not JsonObject set) return Say("No camera on the arm");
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
                    if (Mine(Str(b["id"])) is not JsonObject o) return Say("No camera on the arm");
                    var rpy = Arr(b["rpy"]);
                    S.UpdateObject(Str(o["id"]), null, Arr(b["pos"]), rpy is { Length: >= 3 } ? Quat.FromRpy(rpy[0] * MathX.Deg, rpy[1] * MathX.Deg, rpy[2] * MathX.Deg).ToArray() : null, null, "local", null, false);
                    return new JsonObject { ["ok"] = true };
                });
            case "cam_click": return Pass("/api/cam_click", "id", "u", "v");
            case "cam_inputs": return Pass("/api/cam_inputs", "id", "inputs");   // without inputs: its question was closed

            // ---- Look At, on the Sim Arm Cursor only
            case "look":
                return Undoably(() =>
                {
                    var set = new JsonObject { ["added"] = true };
                    foreach (var k in new[] { "on", "name", "tool", "live", "pos_offset", "offset" }) if (b[k] != null) set[k] = b[k].DeepClone();
                    return S.SetTrack(set);
                });
            case "look_open":   // no offset yet: the camera on the arm is what looks
                return Undoably(() =>
                {
                    bool none = string.IsNullOrEmpty(Str(S.SimTrack["tool"])) && new[] { "offset", "pos_offset" }.All(k => (Arr(S.SimTrack[k]) ?? new double[0]).All(v => Math.Abs(v) < 1e-9));
                    if (none && (Mine(Str(b["id"])) ?? S.CursorChildren().FirstOrDefault(o => o["camera"] is JsonObject)) is JsonObject cam) S.SetTrack(new JsonObject { ["added"] = true, ["tool"] = Str(cam["name"]) ?? Str(cam["id"]) });
                    return new JsonObject { ["ok"] = true };
                });
            default: return Say("unknown: " + act);
        }
    }

    /// <summary>A change made here is one undo step, as one from the window is.</summary>
    static JsonObject Undoably(Func<JsonObject> fn) { lock (S.Lock) { S.EnsureBase(); var r = fn(); S.Commit(); return r; } }

    /// <summary>A camera that sits on the Sim Arm Cursor: the only ones the phone changes.</summary>
    static JsonObject Mine(string id) => id == null ? null : S.CursorChildren().FirstOrDefault(o => Str(o["id"]) == id && o["camera"] is JsonObject);

    static bool HasPicture(JsonObject o) => Str(o["id"]) is string id && o["camera"] is JsonObject c && (S.CamFrames.ContainsKey(id) || Sim.CamMaster(c) && Str(c["type"]) == "sim");

    /// <summary>What one page of the app shows: "time", "paths", "cam", "look". A bake holds the lock for long: then only how far it is.</summary>
    static void PhonePage(JsonObject o, string page)
    {
        o["baking"] = S.Baking ? new JsonObject { ["done"] = S.BakeProgress.done, ["total"] = S.BakeProgress.total } : null;
        if (!Monitor.TryEnter(S.Lock, 60)) return;
        try
        {
            var p = new JsonObject { ["arm_name"] = S.ArmName(), ["pc_runs"] = S.ProgramMode && S.ProgramRunning, ["locked"] = S.EditsLocked, ["move"] = S.HoldMoveStatus(), ["fraction"] = S.RobotConnected ? S.Robot.Fraction : null };
            p["play"] = new JsonObject
            {
                ["sim"] = S.Pb.Active, ["paused"] = S.Pb.Paused, ["real"] = S.Rp.Active || S.ProgramOnReal, ["uploading"] = S.Rp.Uploading, ["uploaded"] = S.Rp.Uploaded,
                ["at_start"] = S.RealAtStart(), ["phase"] = S.Rp.Phase ?? "", ["head"] = S.Playhead,
            };
            if (page is "jog" or "time" or "cam" or "look") p["ask"] = S.CamAskStatus();   // where a camera's picture can be tapped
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
                    p["cams"] = new JsonArray(S.CursorChildren().Where(x => x["camera"] is JsonObject).Select(x =>
                    {
                        var c = (JsonObject)x["camera"]; var e = Quat.From(Arr(x["local_wxyz"])).ToRpy(); string id = Str(x["id"]);
                        return (JsonNode)new JsonObject
                        {
                            ["id"] = id, ["name"] = Str(x["name"]), ["enabled"] = Sim.CamMaster(c), ["type"] = Str(c["type"]) ?? "sim", ["cv_index"] = c["cv_index"]?.DeepClone(), ["index_typed"] = c["index_typed"]?.DeepClone(), ["use_script"] = c["use_script"]?.DeepClone(),
                            ["script"] = Sim.Truthy(c["no_script"]) || Str(c["script"]) is not { Length: > 0 } sc ? null : System.IO.Path.GetFileNameWithoutExtension((CamScripts.Renamed(System.IO.Path.GetFileName(sc.Replace('\\', '/'))) ?? sc).Replace('\\', '/')),
                            ["marker"] = Str(c["marker"]) ?? "none", ["manual"] = Sim.Truthy(c["manual"]), ["recording"] = Sim.Truthy(c["recording"]), ["error"] = c["error"]?.DeepClone(), ["inputs"] = S.CamInputs(c),
                            ["pos"] = x["local_pos"]?.DeepClone(), ["rpy"] = new JsonArray(Round(e.X / MathX.Deg), Round(e.Y / MathX.Deg), Round(e.Z / MathX.Deg)), ["picture"] = HasPicture(x),
                        };
                    }).ToArray());
                    p["scripts"] = new JsonArray(CamScripts.List().Select(f => (JsonNode)System.IO.Path.GetFileNameWithoutExtension(f)).ToArray());
                    p["look"] = S.TrackStatus(S.SimTrack);
                    p["targets"] = new JsonArray(S.Objects.Where(x => !S.CursorChildren().Contains(x)).Select(x => (JsonNode)new JsonObject { ["id"] = Str(x["id"]), ["name"] = Str(x["name"]) }).ToArray());
                    break;
            }
            o["page"] = p;
        }
        finally { Monitor.Exit(S.Lock); }
    }
    static double Round(double v) => Math.Round(v * 1000) / 1000;
}
