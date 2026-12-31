using System.Text;
using System.Text.Json;
using System.Text.Json.Nodes;
using ArcsSim.MathUtil;
using ArcsSim.Python;
using ArcsSim.Runtime;
using Microsoft.AspNetCore.Builder;
using Microsoft.AspNetCore.Http;
using Microsoft.AspNetCore.Routing;

namespace ArcsSim.Server;

/// <summary>The page's API (webui.py routes), same paths and JSON fields.</summary>
public static partial class Routes
{
    static Sim S => Sim.I;
    static IResult Json(JsonNode n, int status = 200) => Results.Text(n?.ToJsonString() ?? "null", "application/json", Encoding.UTF8, status);
    static JsonObject Ok(bool ok = true) => new() { ["ok"] = ok };

    static async Task<JsonObject> Body(HttpRequest r)
    {
        if (r.HasFormContentType) return new JsonObject();
        try
        {
            using var sr = new StreamReader(r.Body, Encoding.UTF8);
            var s = await sr.ReadToEndAsync();
            return string.IsNullOrWhiteSpace(s) ? new JsonObject() : JsonNode.Parse(s) as JsonObject ?? new JsonObject();
        }
        catch { return new JsonObject(); }
    }

    static double? D(JsonNode n) => Sim.Num(n);
    static int? I(JsonNode n) => D(n) is double d ? (int)d : null;
    static bool B(JsonNode n, bool def = false) { try { return n == null ? def : n.GetValueKind() == JsonValueKind.True || (n.GetValueKind() == JsonValueKind.Number && (Sim.Num(n) ?? 0) != 0); } catch { return def; } }
    static string Str(JsonNode n) => n?.ToString();
    static double[] Arr(JsonNode n) => Sim.Arr(n);

    /// <summary>POST route run under the state lock (the Python app's before_request arms.LOCK).</summary>
    /// <summary>Routes that never change what undo keeps (playhead, live jogging, the real arm): no undo check after them.</summary>
    static readonly HashSet<string> NoUndoCheck = new()
    {
        "/api/playhead", "/api/select_mods", "/api/controller", "/api/move_hold", "/api/move_release", "/api/camera", "/api/speed_fraction",
        "/api/arm_state", "/api/arm_manage", "/api/halt", "/api/simulate", "/api/sim/pause", "/api/sim/step", "/api/real/upload", "/api/real/start",
        "/api/py_libs", "/api/real/pause", "/api/real/stop", "/api/cam_click", "/api/view_samples", "/api/gizmo_space", "/api/bake",
    };

    /// <summary>Edits that would put something on the timeline: refused in program mode, where it isn't shown, except from a phone (<see cref="Sim.OnTimeline"/>).</summary>
    static bool NeedsTimeline(string path, JsonObject b) => path switch
    {
        "/api/add_waypoint_sim" or "/api/add_waypoint_real" or "/api/add_waypoint_point" or "/api/paste" or "/api/mirror_path" or "/api/cam_rec_key" or "/api/track_keys" or "/api/dev_track" or "/api/audio" => true,
        "/api/saved_paths" => Str(b["act"]) is "place" or "add" or "load",
        "/api/anim" => Str(b["action"]) is "insert_key" or "paste",
        "/api/gimbal" => Str(b["action"]) is "insert_frame" or "paste_frames",
        _ => false,
    };

    /// <summary>Every POST is one user action: one undo step if it changed anything (Sim.Undo.cs).</summary>
    static Func<JsonObject, JsonNode> Undoable(string path, Func<JsonObject, JsonNode> fn) => NoUndoCheck.Contains(path) ? fn : b =>
    {
        if (S.TimelineOff && NeedsTimeline(path, b)) return new JsonObject { ["ok"] = false, ["error"] = Sim.NoTimeline };
        S.EnsureBase();
        var r = fn(b);
        S.Commit();
        return r;
    };

    static void Post(WebApplication app, string path, Func<JsonObject, JsonNode> fn)
    {
        fn = Undoable(path, fn);
        Local[path] = b => fn(b ?? new JsonObject());
        app.MapPost(path, async (HttpRequest r) => { var b = await Body(r); lock (S.Lock) return Json(fn(b)); });
    }
    static void Get(WebApplication app, string path, Func<HttpRequest, JsonNode> fn)
    {
        Local[path] = _ => fn(null);
        app.MapGet(path, (HttpRequest r) => { lock (S.Lock) return Json(fn(r)); });
    }
    static void Both(WebApplication app, string path, Func<JsonObject, bool, JsonNode> fn0)
    {
        Func<JsonObject, bool, JsonNode> fn = (b, post) => post ? Undoable(path, x => fn0(x, true))(b) : fn0(b, false);
        Local[path] = b => fn(b ?? new JsonObject(), b != null);
        app.MapPost(path, async (HttpRequest r) => { var b = await Body(r); lock (S.Lock) return Json(fn(b, true)); });
        app.MapGet(path, () => { lock (S.Lock) return Json(fn(new JsonObject(), false)); });
    }

    /// <summary>
    /// The same routes, callable in-process (the native desktop app): path -> handler.
    /// A null body is a GET; anything else a POST. Filled by <see cref="Map"/>.
    /// </summary>
    public static readonly Dictionary<string, Func<JsonObject, JsonNode>> Local = new();

    /// <summary>In-process routes that don't take the state lock (voice input).</summary>
    static readonly Dictionary<string, Func<JsonObject, JsonObject>> Free = new();

    /// <summary>Run a route in-process under the state lock, as a web request would.</summary>
    public static JsonObject Call(string path, JsonObject body = null)
    {
        if (Free.TryGetValue(path, out var free)) return free(body ?? new JsonObject());
        if (!Local.TryGetValue(path, out var fn))
            return new JsonObject { ["ok"] = false, ["error"] = $"{path} is not in the C# edition yet", ["not_ported"] = true };
        try { lock (S.Lock) return fn(body) as JsonObject ?? new JsonObject { ["ok"] = true }; }
        catch (Exception e) { Log.Error(path, e); return new JsonObject { ["ok"] = false, ["error"] = e.Message }; }
    }

    public static readonly JsonArray Languages = new(
        new JsonObject { ["code"] = "en", ["name"] = "English" },
        new JsonObject { ["code"] = "zh-CN", ["name"] = "简体中文" });

    static JsonNode I18nDict(string code)
    {
        if (code == "en") return null;
        var p = System.IO.Path.Combine(ServerHost.WwwRoot, "i18n", code + ".json");
        if (!File.Exists(p)) p = System.IO.Path.Combine(AppPaths.I18nDir, code + ".json");
        try { return File.Exists(p) ? JsonNode.Parse(File.ReadAllText(p)) : null; } catch { return null; }
    }

    static string _indexTpl, _i18nJs; static DateTime _indexMt;
    static string IndexHtml()
    {
        var p = System.IO.Path.Combine(ServerHost.WwwRoot, "index.html");
        var mt = File.GetLastWriteTimeUtc(p);
        if (_indexTpl == null || mt != _indexMt)
        {
            _indexTpl = File.ReadAllText(p); _indexMt = mt;
            var jp = System.IO.Path.Combine(ServerHost.WwwRoot, "i18n_runtime.js");
            _i18nJs = File.Exists(jp) ? File.ReadAllText(jp) : "";
        }
        var st = Settings.Load();
        var lang = Settings.Str(st, "language", "en");
        var dict = I18nDict(lang);
        if (dict == null) lang = "en";
        // The Jinja bits of templates/index.html, filled the same way.
        return _indexTpl
            .Replace("{{ ui_lang|default(\"en\")|tojson }}", JsonSerializer.Serialize(lang))
            .Replace("{{ ui_dict|default(None)|tojson }}", dict?.ToJsonString() ?? "null")
            .Replace("{{ ui_languages|default([])|tojson }}", Languages.ToJsonString())
            .Replace("{{ version }}", AppVersion.Number)
            .Replace("{{ viser_url }}", "/viewer?role=world")
            .Replace("{{ viser_cam_url }}", "/viewer?role=camera")
            .Replace("{% include \"i18n_runtime.js\" %}", _i18nJs);
    }

    public static void Map(WebApplication app)
    {
        app.MapGet("/", () => Results.Content(IndexHtml(), "text/html; charset=utf-8"));
        app.MapGet("/viewer", () => Results.File(System.IO.Path.Combine(ServerHost.WwwRoot, "viewer.html"), "text/html; charset=utf-8"));
        app.MapGet("/user_mesh", (string path) => File.Exists(path) ? Results.File(System.IO.Path.GetFullPath(path), "application/octet-stream") : Results.NotFound());
        app.MapGet("/api/i18n/{code}", (string code) =>
        {
            var d = I18nDict(code);
            return d == null ? Json(new JsonObject { ["ok"] = false, ["error"] = "no such language", ["languages"] = Languages.DeepClone() }, 404)
                : Json(new JsonObject { ["ok"] = true, ["code"] = code, ["dict"] = d, ["languages"] = Languages.DeepClone() });
        });

        Get(app, "/api/status", _ => S.Status());
        Get(app, "/api/clock", _ => S.Clock());
        // Lock-free: the bake holds the lock on the viewer loop.
        app.MapGet("/api/bake_progress", () => Json(new JsonObject { ["ok"] = true, ["active"] = S.Baking, ["done"] = S.BakeProgress.done, ["total"] = S.BakeProgress.total }));
        app.MapGet("/api/console", (long? after) =>
        {
            var rows = Log.After(after ?? 0);
            return Json(new JsonObject
            {
                ["ok"] = true,
                ["lines"] = new JsonArray(rows.Select(r => (JsonNode)new JsonObject { ["i"] = r.id, ["t"] = r.ts, ["line"] = r.text }).ToArray()),
                ["after"] = rows.Count > 0 ? rows[^1].id : (after ?? 0),
            });
        });

        // ---------------- settings
        // the robot fields of Robot Settings show the active arm (an added arm's are in the project file)
        static JsonObject ArmSettings(JsonObject st)
        {
            st["robot_ip"] = S.Robot.Ip; st["robot_port"] = S.Robot.Port; st["robot_model"] = S.ModelId;
            st["arm"] = S.ActiveArm; st["arm_name"] = S.ArmName(); st["arm_default"] = S.IsDefaultArm;
            st["arms"] = S.ArmsListing();
            return st;
        }
        Both(app, "/api/settings", (b, post) =>
        {
            if (post)
            {
                if (b["robot_ip"] != null || b["robot_port"] != null)
                    S.SetRobotAddress(Str(b["robot_ip"]) ?? S.Robot.Ip, I(b["robot_port"]) ?? S.Robot.Port);
                if (!S.IsDefaultArm)
                {
                    // an added arm keeps its address and limits in the project file, not in settings.json
                    if (Arr(b["joint_vel_deg"]) is double[] jv && jv.Length >= 6) S.JointVelDeg = jv;
                    if (Arr(b["joint_acc_deg"]) is double[] ja && ja.Length >= 6) S.JointAccDeg = ja;
                    foreach (var k in new[] { "robot_ip", "robot_port", "robot_model", "joint_vel_deg", "joint_acc_deg" }) b.Remove(k);
                    var st2 = Settings.Save(b);
                    using (S.UsingArm(Sim.DefaultArmId)) S.ApplySettings(st2);
                    return new JsonObject { ["ok"] = true, ["settings"] = ArmSettings(st2) };
                }
                var st = Settings.Save(b);
                S.ApplySettings(st);
                return new JsonObject { ["ok"] = true, ["settings"] = st };
            }
            var s = ArmSettings(Settings.Load());
            s["robot_models"] = new JsonArray(Sim.ListModels().Select(m => (JsonNode)new JsonObject { ["id"] = m.id, ["name"] = m.id.Replace('_', ' ') }).ToArray());
            s["robot_model"] = S.ModelId;
            s["joint_vel_deg"] = new JsonArray(S.JointVelDeg.Select(v => (JsonNode)v).ToArray());
            s["joint_acc_deg"] = new JsonArray(S.JointAccDeg.Select(v => (JsonNode)v).ToArray());
            s["live_tuning_defaults"] = Settings.LiveTuningDefaults();
            s["languages"] = Languages.DeepClone();
            return new JsonObject { ["ok"] = true, ["settings"] = s };
        });
        Post(app, "/api/robot_model", b =>
        {
            var mid = Str(b["id"]) ?? Str(b["robot_model"]);
            if (string.IsNullOrWhiteSpace(mid)) return new JsonObject { ["ok"] = false, ["error"] = "no model" };
            int n = S.Waypoints.Count;
            if (n > 0 && !B(b["confirm"])) return new JsonObject { ["ok"] = false, ["needs_confirm"] = true, ["waypoints"] = n };
            if (n > 0) { S.PushHistory(); S.Waypoints.Clear(); S.InvalidateFrom(0); }
            bool ok = S.LoadModel(mid);
            if (!S.IsDefaultArm) { S.SnapCursorToEe(); return new JsonObject { ["ok"] = ok, ["robot_model"] = S.ModelId, ["settings"] = ArmSettings(Settings.Load()), ["reloaded"] = ok, ["waypoints_cleared"] = n }; }
            var st = Settings.Save(new JsonObject { ["robot_model"] = S.ModelId,
                ["joint_vel_deg"] = new JsonArray(S.JointVelDeg.Select(v => (JsonNode)v).ToArray()),
                ["joint_acc_deg"] = new JsonArray(S.JointAccDeg.Select(v => (JsonNode)v).ToArray()) });
            S.SnapCursorToEe();
            return new JsonObject { ["ok"] = ok, ["robot_model"] = S.ModelId, ["settings"] = st, ["reloaded"] = ok, ["waypoints_cleared"] = n };
        });
        Both(app, "/api/controller", (b, post) =>
        {
            // game controller (deck_webui.api_controller): POST {target: sim | real | toggle} switches;
            // {lin, rot, dt} runs one jog tick as the pad would (lin: null = let go)
            if (post && b["target"] != null) S.SetPadTarget(Str(b["target"]));
            var st = S.PadStatus();
            st["ok"] = string.IsNullOrEmpty(S.PadError);
            return st;
        });
        // one jog tick as the pad would send it (lin null = let go); not under the lock: PadStep takes it
        // itself and runs the robot calls outside it
        Func<JsonObject, JsonNode> padStep = b =>
        {
            b ??= new JsonObject();
            S.PadStep(Arr(b["lin"]), Arr(b["rot"]) ?? new double[3], D(b["dt"]) ?? 0.03);
            lock (S.Lock) return S.PadStatus();
        };
        Local["/api/controller_step"] = padStep;
        app.MapPost("/api/controller_step", async (HttpRequest r) => Json(padStep(await Body(r))));
        Post(app, "/api/path_window", b =>
        {
            // the 3D view's Path Window switch (webui.api_path_window): saved, applied at once
            var ch = new JsonObject { ["path_window_on"] = B(b["on"]) };
            if (b["radius"] != null) ch["path_window_radius"] = Math.Max(0, D(b["radius"]) ?? 1.0);
            S.ApplySettings(Settings.Save(ch));
            return new JsonObject { ["ok"] = true, ["on"] = S.PathWinOn, ["radius"] = S.PathWinR };
        });
        Post(app, "/api/dev_mode", b => { var st = Settings.Save(new JsonObject { ["dev_mode"] = B(b["on"]) }); S.DevMode = B(b["on"]); return new JsonObject { ["ok"] = true, ["dev_mode"] = st["dev_mode"]?.DeepClone() }; });

        // ---------------- selection
        Post(app, "/api/select_object", b => { S.SelectObject(Str(b["id"]), Str(b["mode"]) ?? "replace"); return Ok(); });
        Post(app, "/api/select_waypoint", b =>
        {
            if (b["indices"] is JsonArray ia && ia.Count > 0)
            {
                // a clip's keyframes, selected together (index first)
                var ids = ia.Select(n => I(n) ?? -1).Where(i => i >= 0 && i < S.Waypoints.Count).ToList();
                if (ids.Count == 0) return Ok();
                S.SelectWaypoint(I(b["index"]) ?? ids[0], "replace");
                foreach (var i in ids) if (!S.SelectedWpIdxs.Contains(i)) S.SelectedWpIdxs.Add(i);
                return Ok();
            }
            if (I(b["index"]) is int i0) S.SelectWaypoint(i0, Str(b["mode"]) ?? "replace"); else S.DeselectAll();
            return Ok();
        });
        Post(app, "/api/select_sample", b => { if (I(b["seg"]) is int s && I(b["index"]) is int k) S.SelectSample(s, k); return Ok(); });
        Post(app, "/api/select_pose", b =>
        {
            S.SelectPose(Str(b["id"]), Str(b["mode"]) == "add");
            return Ok();
        });
        Post(app, "/api/select_mods", b => { S.SelCtrl = B(b["ctrl"]); S.SelShift = B(b["shift"]); return Ok(); });

        // ---------------- objects
        Post(app, "/api/add_object", b =>
        {
            if (Str(b["kind"]) == "aubo_arm")
            {
                var aid = S.AddArm();
                S.SelectObject(S.CId("sim_bot", aid));
                return new JsonObject { ["ok"] = true, ["id"] = S.CId("sim_bot", aid), ["arm"] = aid };
            }
            var o = S.AddObject(Str(b["kind"]) ?? "empty");
            return new JsonObject { ["ok"] = true, ["id"] = o?["id"]?.DeepClone() };
        });
        Post(app, "/api/add_camera_component", b =>
        {
            var oid = Str(b["kind"]) == "sim" ? "sim" : Str(b["id"]) ?? Str(b["oid"]);
            var rec = S.AddCameraComponent(oid);
            return new JsonObject { ["ok"] = rec != null, ["object"] = rec?.DeepClone() ?? new JsonObject() };
        });
        Post(app, "/api/track_object", b => S.SetTrack(b));
        Post(app, "/api/collider", b =>
        {
            var owner = Str(b["id"]) ?? Str(b["owner"]);
            if (Str(b["kind"]) == "sim" || owner == "sim") return S.ColliderAct("sim", b);
            if (Str(b["kind"]) == "bot") owner ??= "sim_bot";
            return S.ColliderAct(owner ?? S.SelectedObjId, b);
        });
        Post(app, "/api/anim", b =>
        {
            return S.AnimAct(Str(b["id"]) ?? S.SelectedObjId, b);
        });
        Post(app, "/api/object_props", b =>
        {
            if (b["ik"] is JsonArray ik)
            {
                var v = Arr(ik);
                if (S.SelKind == "waypoint" && S.SelectedIdx is int wi)
                {
                    var ee = S.WorldFromAubo(v); var c = S.CursorFromEe(ee);
                    S.BeginDrag(); S.MoveWaypointUser(wi, c.P, c.Q, null, true);
                    if (S.FinishUserMove()) return new JsonObject { ["ok"] = true, ["pause_break"] = S.PendingBreak?.DeepClone() };
                }
                else { var ee = S.WorldFromAubo(v); var c = S.CursorFromEe(ee); S.SetSimCursor(c.P, c.Q); }
            }
            if (b["q"] is JsonArray qa)
            {
                var q = Arr(qa);
                if (Str(b["units"]) == "deg") q = q.Select(x => x * MathX.Deg).ToArray();
                if (S.SelKind == "waypoint" && S.SelectedIdx is int wi && wi < S.Waypoints.Count)
                {
                    var c = S.CursorFromEe(S.Kin.Fk(q));
                    S.BeginDrag(); S.MoveWaypointUser(wi, c.P, c.Q, q, true, jointsSet: true);
                    if (S.FinishUserMove()) return new JsonObject { ["ok"] = true, ["pause_break"] = S.PendingBreak?.DeepClone() };
                }
                else S.SetSimQ(q);
            }
            if (!b.Any(kv => kv.Key is "pos" or "wxyz" or "scale" or "space" or "name" or "camera" or "remove_camera")) return Ok();
            var oid = Str(b["id"]) ?? S.SelectedObjId;
            if (Str(b["kind"]) == "bot" || oid == "sim_bot")
            {
                if (Arr(b["pos"]) is double[] p || Arr(b["wxyz"]) is double[]) { S.PushHistory(); S.SetArmBase(Arr(b["pos"]) is double[] pp ? Vec3.From(pp) : null, Arr(b["wxyz"]) is double[] qq ? Quat.From(qq) : null); }
            }
            else if (Str(b["kind"]) == "sim" || oid == "sim")
            {
                if (B(b["remove_camera"])) S.SimCamera = null;
                else if (b["camera"] is JsonObject cam) { S.SimCamera ??= new JsonObject(); foreach (var kv in cam) S.SimCamera[kv.Key] = kv.Value?.DeepClone(); }
                S.Version++;
            }
            else
            {
                S.PushHistory();
                S.UpdateObject(oid, Str(b["name"]), Arr(b["pos"]), Arr(b["wxyz"]), Arr(b["scale"]), Str(b["space"]), b["camera"] as JsonObject, B(b["remove_camera"]));
            }
            return Ok();
        });
        Post(app, "/api/reparent", b => Ok(S.Reparent(Str(b["id"]), Str(b["parent_id"]))));
        Post(app, "/api/delete_selected", b => { S.DeleteSelected(); return Ok(); });
        Post(app, "/api/gizmo_space", b => { S.GizmoSpace = Str(b["space"]) == "world" ? "world" : "local"; S.Version++; return Ok(); });
        Post(app, "/api/vis", b => { S.ItemVis[$"{Str(b["kind"])}:{Str(b["id"])}"] = B(b["on"], true); S.Version++; return Ok(); });
        Post(app, "/api/list_vis", b => { S.ListVis[Str(b["kind"]) ?? ""] = B(b["on"], true); S.Version++; return new JsonObject { ["ok"] = true, ["on"] = B(b["on"], true) }; });
        Post(app, "/api/view_samples", b =>
        {
            if (b["viewer"] != null) S.ShowViewerSamples = B(b["viewer"]);
            if (b["timeline"] != null) S.ShowTlSamples = B(b["timeline"]);
            S.Version++;
            return new JsonObject { ["ok"] = true, ["viewer"] = S.ShowViewerSamples, ["timeline"] = S.ShowTlSamples };
        });
        Post(app, "/api/hide_robot", b => { S.HideRobot = B(b["hide"] ?? b["hidden"]); S.Version++; return new JsonObject { ["ok"] = true, ["hidden"] = S.HideRobot }; });
        Post(app, "/api/audio", b => S.AudioAct(b));
        Post(app, "/api/show_colliders", b => { S.ShowAllColliders = B(b["on"]); S.Version++; return new JsonObject { ["ok"] = true, ["on"] = S.ShowAllColliders }; });
        Post(app, "/api/pose_markers", b => { S.ShowPoseMarkers = B(b["on"], true); S.Version++; return Ok(); });
        Post(app, "/api/camera", b =>
        {
            if (b["preview_id"] != null) { S.PreviewCamId = Str(b["preview_id"]); S.Version++; return Ok(); }
            if (b["view"] != null) { S.CamView = Str(b["view"]); S.CamViewSeq++; S.Version++; return Ok(); }
            return Ok();
        });
        Get(app, "/api/camera_state", _ => new JsonObject { ["ok"] = true, ["active"] = false, ["view"] = S.CamView, ["yaw"] = S.CamYaw, ["pitch"] = S.CamPitch });
        Post(app, "/api/cam_click", b =>
        {
            var box = Arr(b["box"]);
            return Ok(S.SetCameraClick(Str(b["id"]), D(b["u"]), D(b["v"]), box != null && box.Length >= 4 ? box : null));
        });
        // what is typed in a camera script's input fields: {id, inputs: {name: text}}; without inputs its pop-up was closed
        Post(app, "/api/cam_inputs", b =>
        {
            if (b["inputs"] is not JsonObject set) { S.CamAsk = null; return Ok(); }
            var ok = S.SetCameraInputs(Str(b["id"]), set);
            S.Commit();
            return Ok(ok);
        });
        app.MapPost("/api/cam_script", async (HttpRequest r) =>
        {
            if (!r.HasFormContentType) return Json(new JsonObject { ["ok"] = false, ["error"] = "no file" }, 400);
            var form = await r.ReadFormAsync();
            var f = form.Files.GetFile("file");
            if (f == null || string.IsNullOrEmpty(f.FileName)) return Json(new JsonObject { ["ok"] = false, ["error"] = "no file" }, 400);
            var dir = AppPaths.EnsureDir(AppPaths.CamScriptsDir);
            var dest = UniquePath(dir, f.FileName);
            using (var fs = File.Create(dest)) await f.CopyToAsync(fs);
            lock (S.Lock)
            {
                var o = S.FindObject(form["id"].ToString());
                if (o != null)
                {
                    var cam = o["camera"] as JsonObject ?? new JsonObject();
                    cam["script"] = dest; cam["no_script"] = false; cam.Remove("click"); o["camera"] = cam;
                }
                S.Commit();
            }
            return Json(new JsonObject { ["ok"] = true, ["path"] = dest });
        });
        app.MapPost("/api/import_mesh", async (HttpRequest r) =>
        {
            string path = null, name = null;
            var dir = AppPaths.EnsureDir(AppPaths.MeshesDir);
            if (r.HasFormContentType)
            {
                var f = (await r.ReadFormAsync()).Files.GetFile("file");
                if (f == null) return Json(new JsonObject { ["ok"] = false, ["error"] = "no file" }, 400);
                if (!MeshFile.Extensions.Contains(System.IO.Path.GetExtension(f.FileName).ToLowerInvariant())) return Json(new JsonObject { ["ok"] = false, ["error"] = "need " + string.Join(", ", MeshFile.Extensions) }, 400);
                path = UniquePath(dir, f.FileName); name = System.IO.Path.GetFileNameWithoutExtension(f.FileName);
                using var fs = File.Create(path); await f.CopyToAsync(fs);
            }
            else
            {
                var b = await Body(r); var src = Str(b["path"]) ?? Str(b["mesh_path"]);
                if (src == null || !File.Exists(src)) return Json(new JsonObject { ["ok"] = false, ["error"] = "path not found" }, 400);
                path = UniquePath(dir, System.IO.Path.GetFileName(src)); File.Copy(src, path); name = System.IO.Path.GetFileNameWithoutExtension(src);
            }
            lock (S.Lock)
            {
                S.EnsureBase();
                var o = S.AddObject("mesh", path, name);
                S.Commit();
                return Json(new JsonObject { ["ok"] = true, ["id"] = o["id"]?.DeepClone(), ["kind"] = "mesh", ["name"] = name, ["mesh_path"] = path });
            }
        });
        app.MapGet("/api/webcams", () => Json(new JsonObject { ["ok"] = true, ["devices"] = WebcamHost.ListDevices(), ["listing"] = false }));
        app.MapGet("/api/cam_frame", (string id) =>
        {
            var blob = string.IsNullOrEmpty(id) ? S.CamFrames.Values.FirstOrDefault() : S.CamFrames.TryGetValue(id, out var b) ? b : null;
            return blob == null ? Results.StatusCode(204) : Results.Bytes(blob, "image/jpeg");
        });
        app.MapGet("/api/cam_stream", CamStream);

        // ---------------- gimbal (gimbal.py): update {cfg?, target?, look?, world_target?} | move {direction} | calibrate |
        // use_read | insert_frame {t?, source?, live?} | delete_frame {t | index | ts} | move_frames {moves: [{t0, t}]} |
        // frame_dir {index | t, dir} | edit_frame {index, t?, angles?, dir?, live?} | paste_frames {frames}
        Post(app, "/api/gimbal", b =>
        {
            var oid = (Str(b["id"]) ?? S.SelectedObjId ?? "").Split('#')[0];
            if (S.FindObject(oid)?["kind"]?.ToString() != "gimbal") return new JsonObject { ["ok"] = false, ["error"] = "no such gimbal" };
            var act = Str(b["action"]) ?? "update";
            bool frameAct = act is "insert_frame" or "delete_frame" or "move_frames" or "frame_dir" or "edit_frame" or "paste_frames";
            if (frameAct && S.EditsLocked) return new JsonObject { ["ok"] = false, ["error"] = "stop playback first" };
            if ((new[] { "cfg", "target", "look", "world_target" }.Any(k => b[k] != null) || frameAct || act == "use_read") && !S.EditsLocked) S.PushHistory();
            bool ok = true;
            if (b["cfg"] != null || b["target"] != null || b["look"] != null) ok = Gimbals.Update(S, oid, b);
            if (b["world_target"] != null)
            {
                if (Gimbals.SetWorldTarget(oid, Arr(b["world_target"])) == null)
                    return new JsonObject { ["ok"] = false, ["error"] = "Look At is aiming the gimbal", ["gimbal"] = Gimbals.Status(oid) };
            }
            switch (act)
            {
                case "move": ok = Gimbals.RequestMove(S, oid, b["direction"]); break;
                case "calibrate": ok = Gimbals.RequestCalibrate(oid); break;
                case "use_read":
                    var r = Gimbals.Reading(oid); ok = r != null;
                    if (ok)
                    {
                        r[0] = Gimbals.UnwrapYaw(r[0], Arr(Gimbals.Status(oid)?["target"])?[0]);
                        Gimbals.Update(S, oid, new JsonObject { ["target"] = new JsonArray(r.Select(v => (JsonNode)v).ToArray()) });
                    }
                    break;
                case "insert_frame":
                    double t = D(b["t"]) ?? S.Playhead;
                    double[] angles = null;
                    if (Str(b["source"]) == "real")
                    {
                        angles = Gimbals.Reading(oid);
                        if (angles == null) return new JsonObject { ["ok"] = false, ["error"] = "the real gimbal is not reading", ["gimbal"] = Gimbals.Status(oid) };
                    }
                    ok = Gimbals.InsertFrame(oid, t, angles, angles != null, B(b["live"]));
                    break;
                case "delete_frame": ok = Gimbals.DeleteFrame(oid, b["t"], b["index"], b["ts"]); break;
                case "move_frames": ok = Gimbals.MoveFrames(oid, b["moves"] as JsonArray); break;
                case "frame_dir": ok = Gimbals.SetFrameDir(oid, b["dir"], b["index"], b["t"]); break;
                case "edit_frame": ok = Gimbals.EditFrame(oid, b["index"], b["t"], b["angles"], b["dir"], b["live"]); break;
                case "paste_frames": ok = Gimbals.PasteFrames(oid, b["frames"] as JsonArray); break;
                case "update": break;
                default: return new JsonObject { ["ok"] = false, ["error"] = "unknown gimbal action " + act };
            }
            S.Version++;
            return new JsonObject { ["ok"] = ok, ["gimbal"] = Gimbals.Status(oid), ["tracks"] = S.Tracks.DeepClone() };
        });

        // ---------------- waypoints / timeline
        Post(app, "/api/add_waypoint_sim", b => WithFrom(S.AddWaypoint(S.SimCursorPos, S.SimCursorWxyz, S.SimQ, D(b["t"]), b["replace"] == null ? null : B(b["replace"]), "sim"), "sim"));
        Post(app, "/api/add_waypoint_real", b =>
        {
            if (!S.RobotConnected) return new JsonObject { ["ok"] = false, ["error"] = "robot offline" };
            var c = S.CursorFromEe(S.Kin.Fk(S.RealQ));
            return WithFrom(S.AddWaypoint(c.P, c.Q, S.RealQ, D(b["t"]), b["replace"] == null ? null : B(b["replace"]), "real"), "real");
        });
        Post(app, "/api/add_waypoint_point", b =>   // a saved point, as it was saved: no Look At on it
        {
            if (Arr(S.ListSimPoses().OfType<JsonObject>().FirstOrDefault(p => Str(p["id"]) == Str(b["id"]))?["q"]) is not { Length: 6 } q) return new JsonObject { ["ok"] = false, ["error"] = "That point is gone" };
            var c = S.CursorFromEe(S.Kin.Fk(q));
            return WithFrom(S.AddWaypoint(c.P, c.Q, q, D(b["t"]), b["replace"] == null ? null : B(b["replace"]), "point"), "point");
        });
        Post(app, "/api/keyframe_time", b =>
        {
            if (S.EditsLocked) return new JsonObject { ["ok"] = false, ["error"] = "locked during playback" };
            if (b["moves"] is JsonArray mv)
            {
                var moves = mv.OfType<JsonObject>().Where(m => m["index"] != null && m["t"] != null).Select(m => ((int)D(m["index"]), D(m["t"]).Value)).ToList();
                S.SetKeyframeTimes(moves, B(b["released"]));
                return new JsonObject { ["ok"] = true, ["moves"] = mv.DeepClone() };
            }
            if (I(b["index"]) is int i && D(b["t"]) is double t) S.SetKeyframeTimes(new[] { (i, t) }, B(b["released"]));
            return new JsonObject { ["ok"] = true, ["t"] = D(b["t"]) };
        });
        Post(app, "/api/delete_keyframes", b =>
        {
            if (S.EditsLocked) return new JsonObject { ["ok"] = false, ["error"] = "edits are locked while the robot runs" };
            var idx = (b["indices"] as JsonArray)?.Select(n => (int)D(n)).ToList() ?? new List<int>();
            S.DeleteWaypoints(idx);
            return new JsonObject { ["ok"] = idx.Count > 0, ["deleted"] = idx.Count };
        });
        Post(app, "/api/mirror_path", b => S.MirrorPath(D(b["t"]) ?? S.Playhead, (b["indices"] as JsonArray)?.Select(n => (int)D(n)).ToList()));
        Post(app, "/api/copy", b => S.Copy(KeySel(b), false));
        Post(app, "/api/cut", b => S.Copy(KeySel(b), true));
        Post(app, "/api/paste", b => S.Paste(D(b["t"]) ?? S.Playhead));
        Post(app, "/api/playhead", b => { if (D(b["t"]) is double t) S.SeekPlayhead(t); return new JsonObject { ["ok"] = true, ["t"] = D(b["t"]) }; });
        Post(app, "/api/undo", b => Ok(S.Undo()));
        Post(app, "/api/redo", b => Ok(S.Redo()));
        Post(app, "/api/clear_bake", b => { S.ClearBake(); return Ok(); });
        Both(app, "/api/tracks", (b, post) =>
        {
            if (post && b["tracks"] is JsonArray tr)
            {
                // gimbal frames are edited only through /api/gimbal: keep the server's copy
                var gim = S.Tracks.OfType<JsonObject>().Where(t => B(t["gimbal"])).ToDictionary(t => Str(t["id"]), t => t["keys"]?.DeepClone());
                S.Tracks = (JsonArray)tr.DeepClone();
                foreach (var t in S.Tracks.OfType<JsonObject>()) if (Str(t["id"]) is string id && gim.TryGetValue(id, out var k)) t["keys"] = k;
                S.SyncCameraTracks(); Gimbals.SyncTracks(S); S.Version++;
            }
            S.SyncCameraTracks();
            return new JsonObject { ["ok"] = true, ["tracks"] = S.Tracks.DeepClone() };
        });
        // camera record keys (the camera row's ▶ / ❚❚ and the Record button)
        Post(app, "/api/cam_rec_key", b => new JsonObject { ["ok"] = S.AddRecKey(Str(b["id"]) ?? "", D(b["t"]) ?? S.Playhead, B(b["rec"])) });
        // keys of a camera or dev-mode track: move / delete / paste
        Post(app, "/api/track_keys", b =>
        {
            var err = S.EditTrackKeys(Str(b["track"]) ?? "", Str(b["act"]) ?? "", b);
            return new JsonObject { ["ok"] = err == null, ["error"] = err ?? "" };
        });
        Post(app, "/api/dev_track", b =>
        {
            if (Str(b["act"]) == "delete") return new JsonObject { ["ok"] = S.DeleteDevTrack(Str(b["id"]) ?? "") };
            return new JsonObject { ["ok"] = true, ["id"] = S.AddDevTrack(Str(b["name"])) };
        });
        Post(app, "/api/point_rename", b =>
        {
            if (Str(b["kind"]) == "wp" || (b["index"] != null && Str(b["kind"]) != "pose"))
            { if (I(b["index"]) is int i && i < S.Waypoints.Count) S.Waypoints[i].Name = Str(b["name"]) ?? ""; }
            else { var p = S.SimPoses.FirstOrDefault(x => Str(x["id"]) == (Str(b["id"]) ?? Str(b["pid"]))); if (p != null) p["name"] = Str(b["name"]); }
            S.Version++;
            return Ok();
        });

        // ---------------- bake
        app.MapPost("/api/bake", async (HttpRequest r) =>
        {
            var b = await Body(r);
            var req = new ServerHost.BakeRequest { Spacing = D(b["spacing"]) };
            ServerHost.BakeRequests.Add(req);
            bool finished = req.Done.Wait(TimeSpan.FromSeconds(120));
            lock (S.Lock)
            {
                var res = req.Result ?? new JsonObject();
                var o = new JsonObject
                {
                    ["ok"] = finished && B(res["ok"]), ["baked"] = res["baked"]?.DeepClone() ?? 0, ["total"] = S.Segments.Count,
                    ["failed_at"] = res["failed_at"]?.DeepClone(), ["error"] = Str(res["error"]) ?? (finished ? "" : "still baking"),
                    ["pending"] = !finished, ["skipped"] = 0, ["bake"] = S.BakeStatus(),
                };
                return Json(o);
            }
        });

        // ---------------- Aubo Arms (arms.py): activate | remove | rename
        Post(app, "/api/arm", b =>
        {
            var act = Str(b["action"]) ?? "activate"; var aid = Str(b["id"]) ?? "";
            if (!S.ArmExists(aid)) return new JsonObject { ["ok"] = false, ["error"] = "no such arm" };
            bool ok;
            if (act == "activate") { if (S.ActivateArm(aid)) S.SelectObject(S.CId("sim", aid)); ok = true; }
            else if (act == "remove") { if (S.EditsLocked) return new JsonObject { ["ok"] = false, ["error"] = "stop playback first" }; ok = S.RemoveArm(aid); }
            else if (act == "rename") ok = S.RenameArm(aid, Str(b["name"]));
            else return new JsonObject { ["ok"] = false, ["error"] = "unknown action" };
            return new JsonObject { ["ok"] = ok, ["arms"] = S.ArmsListing(), ["active_arm"] = S.ActiveArm };
        });

        // ---------------- Simulate (every arm with a path plays; the active one also plays animations / gimbals alone)
        Post(app, "/api/simulate", b =>
        {
            int loops = I(b["loops"] ?? b["repeat"]) ?? 0; double delay = D(b["delay"]) ?? 0; bool preview = B(b["preview"]);
            return new JsonObject { ["ok"] = S.StartSimulation(loops, delay, preview), ["sim"] = S.SimStatus() };
        });
        // {dir}: to the next (1) or the previous (-1) keyframe; loops, delay and preview count when it starts the simulation
        Post(app, "/api/sim/step", b =>
        {
            if (S.ProgramRunning || S.Rp.Active) return new JsonObject { ["ok"] = false, ["error"] = "already running" };
            return new JsonObject { ["ok"] = S.StepSimulation(I(b["dir"]) ?? 1, I(b["loops"]) ?? 0, D(b["delay"]) ?? 0, B(b["preview"])), ["sim"] = S.SimStatus() };
        });
        Post(app, "/api/sim/pause", b =>
        {
            if (S.ProgramRunning) return new JsonObject { ["ok"] = true, ["paused"] = S.ToggleProgramPause(), ["sim"] = S.SimStatus() };
            return new JsonObject { ["ok"] = true, ["paused"] = S.ToggleSimPlay() ?? false, ["sim"] = S.SimStatus() };
        });
        Post(app, "/api/halt", b => { S.EachArm(() => { S.Halt(); return true; }); return new JsonObject { ["ok"] = true, ["sim"] = S.SimStatus(), ["real"] = S.RealStatus() }; });

        MapVoice(app);
        Both(app, "/api/program", (b, post) => S.ProgramAct(post ? b : new JsonObject()));   // program mode (Sim.Program.cs)
        // the red button: straight away, not behind whatever holds the lock
        app.MapPost("/api/estop", () => Json(S.EmergencyStop()));
        // install a requirements.txt into the app's Python: {path} starts it, without one: how far it is
        Both(app, "/api/py_libs", (b, post) => { bool ok = !post || Str(b["path"]) is string f && Python.PyLibs.Start(f); var st = Python.PyLibs.State(); st["ok"] = ok; return st; });
        Post(app, "/api/file/import", b => S.ImportJson(Str(b["path"]) ?? ""));

        // ---------------- real arm
        Post(app, "/api/real/upload", b =>
        {
            int loops = I(b["loops"] ?? b["repeat"]) ?? 0; double delay = D(b["delay"]) ?? 0; bool preview = B(b["preview"]);
            S.PlayLoops = loops; S.PlayDelay = Math.Max(0, delay);
            // every connected arm with a path uploads its own (the active one also its gimbal-only run)
            var res = S.EachArm(() => S.LoadedArm == S.ActiveArm || (S.Waypoints.Count >= 2 && S.RobotConnected) ? (ok: S.UploadRealPath(loops, delay, preview), ph: S.Rp.Phase) : (ok: false, ph: (string)null));
            bool ok = res.Any(r => r.r.ok);
            var mine = res.First(r => r.aid == S.ActiveArm).r;
            return new JsonObject { ["ok"] = ok, ["real"] = S.RealStatus(), ["error"] = ok ? null : (mine.ph is { Length: > 0 } ph ? ph : "upload not started") };
        });
        Post(app, "/api/real/start", b =>
        {
            var res = S.EachArm(() => S.Rp.Uploaded || S.LoadedArm == S.ActiveArm ? S.FireRealPath() : "skip");
            var fired = res.Where(r => r.r == null).ToList();
            var err = fired.Count > 0 ? null : res.First(r => r.aid == S.ActiveArm).r;
            return new JsonObject { ["ok"] = err == null, ["real"] = S.RealStatus(), ["error"] = err };
        });
        Post(app, "/api/real/pause", b => { S.EachArm(() => { S.PauseRealPath(); return true; }); return new JsonObject { ["ok"] = true, ["real"] = S.RealStatus() }; });
        Post(app, "/api/real/stop", b => { S.EachArm(() => { S.StopRealPath(); return true; }); return new JsonObject { ["ok"] = true, ["real"] = S.RealStatus() }; });
        Post(app, "/api/snap_sim_to_real", b => S.RobotConnected ? Ok(S.SnapSimToReal()) : new JsonObject { ["ok"] = false, ["error"] = "robot offline" });
        Post(app, "/api/move_hold", b =>
        {
            double[] q = Arr(b["q"]);
            if (B(b["path_start"])) return Ok(S.GoToPathStart());
            return Ok(S.StartHoldMove(q, Str(b["mode"]) ?? "fk"));
        });
        Post(app, "/api/move_release", b => { S.StopHoldMove(); return Ok(); });
        // the teach pendant's speed % (Move to Pose slider): GET reads it, POST {percent} or {fraction} sets it on the controller
        Both(app, "/api/speed_fraction", (b, post) =>
        {
            if (post)
            {
                double? f = D(b["fraction"]) ?? (D(b["percent"]) is double p ? p / 100 : null);
                if (f == null) return new JsonObject { ["ok"] = false, ["error"] = "give percent or fraction" };
                if (!S.Robot.HasConnected) return new JsonObject { ["ok"] = false, ["error"] = "robot offline" };
                var bot = S.Robot; double fv = f.Value;
                bool ok = bot.SetUserFraction(fv);
                return new JsonObject { ["ok"] = ok, ["fraction"] = bot.Fraction, ["percent"] = bot.Fraction * 100 };
            }
            var fr = S.RobotConnected ? S.Robot.Fraction : null;
            return new JsonObject { ["ok"] = true, ["fraction"] = fr, ["percent"] = fr * 100, ["connected"] = S.RobotConnected };
        });
        // the arm's state (AUBO RobotState): operational / emergency_stop / collision / error, robot and safety mode, power, brakes
        Both(app, "/api/arm_state", (b, post) =>
        {
            if (post && B(b["refresh"]) && S.Robot.HasConnected) S.ArmState = S.Robot.ReadState();
            return new JsonObject { ["ok"] = true, ["connected"] = S.RobotConnected, ["state"] = S.ArmState?.DeepClone() };
        });
        // recovery (AUBO RobotManage): unlock (clear a collision / protective stop), reset (restart the safety interface
        // board after an e-stop / fault), poweron, startup (release the brakes), release_brake, lock_brake, poweroff
        Post(app, "/api/arm_manage", b =>
        {
            var act = Str(b["action"]) ?? "";
            if (S.Rp.Active || S.Holding) return new JsonObject { ["ok"] = false, ["error"] = "stop the run / move first" };
            try
            {
                var code = S.Robot.Manage(act);
                bool ok = code == null || code.GetValueKind() != System.Text.Json.JsonValueKind.Number || (double)code == 0;
                var st = S.Robot.ReadState(); if (st != null) S.ArmState = st;
                return new JsonObject { ["ok"] = ok, ["action"] = act, ["code"] = code?.DeepClone(), ["state"] = st?.DeepClone() };
            }
            catch (Exception e) { return new JsonObject { ["ok"] = false, ["action"] = act, ["error"] = e.Message }; }
        });
        Post(app, "/api/level_ee", b => S.EditsLocked ? new JsonObject { ["ok"] = false, ["error"] = "stop Simulate / the run before levelling" } : S.LevelRealArm());
        // ---------------- timeline edits (timeline.py)
        Post(app, "/api/transition", b => S.SetTransition(I(b["index"]) ?? -1, Str(b["mode"]), Arr(b["c1"]), Arr(b["c2"])));
        Both(app, "/api/custom_curve", (b, post) =>
        {
            int i = I(b["index"]) ?? S.SelectedIdx ?? 0; var (c1, c2) = S.CustomCurve(i);
            return new JsonObject { ["ok"] = true, ["c1"] = new JsonArray(c1[0], c1[1]), ["c2"] = new JsonArray(c2[0], c2[1]), ["mode"] = S.TransitionOf(i) };
        });
        Post(app, "/api/sample_time", b =>
        {
            var moves = (b["moves"] as JsonArray ?? new JsonArray(b.DeepClone())).OfType<JsonNode>()
                .Select(m => m is JsonArray a ? (I(a[0]) ?? -1, I(a[1]) ?? -1, D(a[2]) ?? 0) : (I(m["seg"]) ?? -1, I(m["index"]) ?? -1, D(m["t"]) ?? 0)).ToList();
            return new JsonObject { ["ok"] = true, ["moves"] = S.SetSampleTimes(moves) };
        });
        Post(app, "/api/span_speed", b => S.SetSpanSpeed(I(b["index"]) ?? -1, D(b["a"]) ?? 0, D(b["d"]) ?? 1));
        Post(app, "/api/look_blend", b => S.SetLookBlend(I(b["seg"]) ?? -1, D(b["f0"]) ?? 0, D(b["f1"]) ?? 1));
        Post(app, "/api/smooth_key", b =>
        {
            if (B(b["remove"])) return S.ClearSmooth(I(b["index"]) ?? -1);
            var o = S.SmoothKeyframe(I(b["index"]) ?? -1, D(b["range"]) ?? 0.5, D(b["strength"]) ?? 1.0, D(b["grid"]), B(b["apply"]));
            if (B(o["applied"])) o["timeline"] = S.TimelinePayload();
            return o;
        });
        Post(app, "/api/force_fk", b => S.ToggleForceFk(I(b["index"]) ?? S.SelectedIdx ?? -1));
        // keyframe menu "Reset Path Curve": {indices} (default: the selected keyframes)
        Post(app, "/api/reset_curve", b => S.ResetPathCurve(b["indices"] is JsonArray ri ? ri.Select(n => I(n) ?? -1).ToList() : KeySel(b)));
        // a pause keyframe moved out of its stop: {action: pending | break | move_all | cancel}
        Post(app, "/api/pause_break", b => Str(b["action"]) is null or "pending"
            ? new JsonObject { ["ok"] = true, ["pending"] = S.PendingBreak?.DeepClone() }
            : S.ResolveBreak(Str(b["action"])));
        Post(app, "/api/merge", b => S.MergeKeyframes(I(b["i"] ?? b["a"]) ?? -1, I(b["j"] ?? b["b"]) ?? -1));
        Post(app, "/api/arm_move_choice", b => Ok());   // the Python app never asks either (no resolve_arm_move): kept for the page
        Post(app, "/api/optomise", b => Ok());          // a no-op in webui.py too; Auto Sample is the bake setting
        Get(app, "/api/blend_report", r => new JsonObject { ["ok"] = true, ["blends"] = S.BlendReport() });

        Post(app, "/api/sim_go", b => { if (S.FirstPathQ() is double[] q) S.SetSimQ(q); return Ok(); });

        // ---------------- saved points / paths
        Both(app, "/api/sim_poses", (b, post) =>
        {
            var act = (Str(b["act"]) ?? Str(b["action"]) ?? "").ToLowerInvariant();
            JsonObject pose = null;
            if (post && act is "add" or "store" or "capture") pose = S.AddSimPose(Str(b["name"]), Str(b["source"]) ?? Str(b["from"]) ?? "sim");
            else if (post && act is "delete" or "remove") S.DeleteSimPose(Str(b["id"]) ?? Str(b["pid"]));
            else if (post && act == "rename") { var p = S.SimPoses.FirstOrDefault(x => Str(x["id"]) == (Str(b["id"]) ?? Str(b["pid"]))); if (p != null) p["name"] = Str(b["name"]); }
            return new JsonObject { ["ok"] = true, ["pose"] = pose?.DeepClone(), ["poses"] = S.ListSimPoses() };
        });
        Post(app, "/api/point_go", b => S.GoToPoint(b));
        Post(app, "/api/point_store", b => { S.AddSimPose(Str(b["name"]), Str(b["source"]) ?? "sim"); return Ok(); });
        Post(app, "/api/point_order", b =>
        {
            if (b["order"] is JsonArray ord) { var ids = ord.Select(Str).ToList(); S.SimPoses = S.SimPoses.OrderBy(p => { int i = ids.IndexOf(Str(p["id"])); return i < 0 ? int.MaxValue : i; }).ToList(); }
            return Ok();
        });
        Both(app, "/api/saved_paths", (b, post) =>
        {
            var act = (Str(b["act"]) ?? "").ToLowerInvariant();
            JsonObject rec = null;
            if (post && act is "add" or "capture")
            {
                if (S.SavePathError() is string why) return new JsonObject { ["ok"] = false, ["error"] = why, ["paths"] = Paths() };
                rec = new JsonObject
                {
                    ["id"] = "path_" + Guid.NewGuid().ToString("N")[..8], ["name"] = Str(b["name"]) ?? $"Path {S.SavedPaths.Count + 1}", ["store"] = "local",
                    ["robot_model"] = S.ModelId,
                    ["waypoints"] = new JsonArray(S.Waypoints.Select((w, i) => (JsonNode)w.ToJson(i, S.Waypoints.Count, null, null)).ToArray()),
                };
                S.SavedPaths.Add(rec);
                S.StartPreview(Str(rec["id"]));   // its video hint (path_preview.record)
            }
            else if (post && act is "delete" or "remove")
            {
                if (!S.CanDeletePath(Str(b["id"]))) return new JsonObject { ["ok"] = false, ["error"] = "a Global path: make it Local first", ["paths"] = Paths() };
                if (S.SavedPaths.RemoveAll(p => Str(p["id"]) == Str(b["id"])) > 0) S.DeletePreview(Str(b["id"]));
            }
            else if (post && act == "rename") { rec = S.SavedPaths.FirstOrDefault(p => Str(p["id"]) == Str(b["id"])); if (rec != null) { rec["name"] = Str(b["name"]); if (Str(rec["store"]) == "global") S.PersistGlobalPaths(); } }
            else if (post && act == "store") rec = S.SetPathStore(Str(b["id"]), Str(b["store"]));
            else if (post && act == "select") S.SelectedPathId = Str(b["id"]);
            else if (post && act == "unwrap") return new JsonObject { ["ok"] = true, ["n"] = S.UnwrapClip(Str(b["clip_id"])) };
            else if (post && act is "place" or "load")   // load: in place of the waypoints there are, from 0 s
            {
                rec = S.SavedPaths.FirstOrDefault(p => Str(p["id"]) == Str(b["id"]));
                if (rec?["waypoints"] is JsonArray wps && wps.Count > 0)
                {
                    bool load = act == "load";
                    double t0 = load ? 0 : D(b["t"]) ?? S.Playhead;
                    var list = wps.OfType<JsonObject>().Select(Path.Waypoint.FromJson).ToList();
                    double first = list[0].T ?? 0; var clip = "clip_" + Guid.NewGuid().ToString("N")[..6];
                    double span = (list[^1].T ?? 0) - first;
                    if (!load && S.Waypoints.Any(w => w.T >= t0 - 1e-6 && w.T <= t0 + span + 1e-6) && !B(b["confirm"]))
                        return new JsonObject { ["ok"] = false, ["needs_confirm"] = true, ["error"] = "the range is taken" };
                    S.PushHistory();
                    if (load) { S.Waypoints.Clear(); S.SeekPlayhead(0); }
                    foreach (var w in list)
                    {
                        w.T = Math.Round((t0 + (w.T ?? 0) - first) * 100) / 100; w.ClipId = clip; w.ClipName = Str(rec["name"]); w.ClipPath = Str(rec["id"]); w.ClipLocked = true; w.ClipHead = w == list[0];
                        int idx = S.Waypoints.FindIndex(x => (x.T ?? 0) > w.T); if (idx < 0) idx = S.Waypoints.Count;
                        S.Waypoints.Insert(idx, w);
                    }
                    S.InvalidateFrom(0);
                    return new JsonObject { ["ok"] = true, ["path"] = rec.DeepClone(), ["timeline"] = S.TimelinePayload(), ["paths"] = Paths() };
                }
            }
            S.Version++;
            return new JsonObject { ["ok"] = true, ["path"] = rec?.DeepClone(), ["paths"] = Paths(), ["selected"] = S.SelectedPathId };
        });
        app.MapGet("/api/path_preview", (string id, string status) =>
        {
            if (status != null) { lock (S.Lock) return Json(S.PreviewStatus(id)); }
            var f = Sim.PreviewFile(id);
            return File.Exists(f) ? Results.File(File.ReadAllBytes(f), "image/gif") : Results.Json(new { ok = false, error = "no preview" }, statusCode: 404);
        });

        // ---------------- files
        Post(app, "/api/file/new", b =>
        {
            if (!B(b["force"]) && !S.SceneIsEmpty) return new JsonObject { ["ok"] = false, ["needs_confirm"] = true };
            var o = S.NewProject(); o["session"] = S.Session.DeepClone(); return o;
        });
        app.MapPost("/api/file/open", async (HttpRequest r) =>
        {
            var b = await Body(r);
            string path = Str(b["path"]);
            // A native dialog waits on the user: never while holding the lock.
            if (b["doc"] == null && path == null) path = Sim.PickOpenPath?.Invoke();
            lock (S.Lock)
            {
                try
                {
                    if (b["doc"] is JsonObject doc)
                    {
                        var o = S.ApplyDoc(doc); S.Session["path"] = path; if (doc["title"] != null) S.Session["title"] = Str(doc["title"]);
                        o["session"] = S.Session.DeepClone(); o["title"] = S.Session["title"]?.DeepClone(); return Json(o);
                    }
                    if (path == null) return Json(new JsonObject { ["ok"] = false, ["cancelled"] = true });
                    var res = S.LoadFromPath(path);
                    res["session"] = S.Session.DeepClone(); res["title"] = S.Session["title"]?.DeepClone(); res["path"] = path;
                    return Json(res);
                }
                catch (Exception e) { Log.Error("open", e); return Json(new JsonObject { ["ok"] = false, ["error"] = e.Message }); }
            }
        });
        app.MapPost("/api/file/save", async (HttpRequest r) => SaveRoute(await Body(r), false));
        app.MapPost("/api/file/save_as", async (HttpRequest r) => SaveRoute(await Body(r), true));
        Get(app, "/api/file/session", _ =>
        {
            var o = (JsonObject)S.Session.DeepClone(); o["ok"] = true; o["empty"] = S.SceneIsEmpty; o["autosave"] = S.AutosaveOffer(); return o;
        });
        Post(app, "/api/file/autosave", b => S.WriteAutosave());
        Post(app, "/api/file/load_autosave", b =>
        {
            var offer = S.AutosaveOffer();
            if (!B(offer["offer"])) return new JsonObject { ["ok"] = false, ["error"] = "no autosave" };
            var o = S.LoadFromPath(Str(offer["auto_path"]), true); o["session"] = S.Session.DeepClone(); return o;
        });
        Post(app, "/api/file/export", b => S.ProgramMode ? S.ExportWorkspace(Str(b["title"])) : S.Export(Str(b["title"])));
        Both(app, "/api/speed_export", (b, post) =>
        {
            // GET (or POST without samples) just rewrites the overspeed report
            if (!post) return S.OverspeedReport();
            var doc = S.SpeedExportDoc(b["sim"], b["real"]);
            var p = System.IO.Path.Combine(AppPaths.EnsureDir(AppPaths.ExportsDir), "speed_export.json");
            File.WriteAllText(p, doc.ToJsonString(new System.Text.Json.JsonSerializerOptions { WriteIndented = true }));
            return new JsonObject { ["ok"] = true, ["path"] = p, ["sim"] = (doc["sim_ee"] as JsonArray)?.Count, ["real"] = (doc["real_ee"] as JsonArray)?.Count,
                ["gimbals"] = (doc["gimbals"] as JsonArray)?.Count, ["doc"] = doc };
        });

        // ---------------- controller: the window handles the pad buttons itself; the page gets none
        app.MapGet("/api/pad_events", () => Json(new JsonObject { ["ok"] = true, ["events"] = new JsonArray() }));

        // Anything else the page calls that this edition does not have yet.
        app.MapMethods("/api/{**rest}", new[] { "GET", "POST" }, (string rest) =>
            Json(new JsonObject { ["ok"] = false, ["error"] = $"/api/{rest} is not in the C# edition yet", ["not_ported"] = true }));
    }

    static JsonNode WithFrom(JsonObject o, string src) { o["added_from"] = src; return o; }
    static List<int> KeySel(JsonObject b) => (b["keyframes"] as JsonArray)?.Select(n => (int)D(n)).ToList()
        ?? (S.SelectedWpIdxs.Count > 0 ? S.SelectedWpIdxs.ToList() : S.SelectedIdx is int i ? new List<int> { i } : new List<int>());
    static JsonArray Paths() => new(S.SavedPaths.Select(p => (JsonNode)p.DeepClone()).ToArray());

    static IResult SaveRoute(JsonObject b, bool saveAs)
    {
        bool pick = saveAs || B(b["pick"]) || B(b["save_as"]);
        string path = Str(b["path"]);
        lock (S.Lock) if (S.Session["path"] == null) pick = true;
        if (pick && path == null && Sim.PickSavePath != null)
        {
            string title; lock (S.Lock) title = Str(b["title"]) ?? Str(S.Session["title"]) ?? "path";
            path = Sim.PickSavePath(title + ".arcspath");
            if (path == null) lock (S.Lock) return Json(new JsonObject { ["ok"] = false, ["cancelled"] = true, ["session"] = S.Session.DeepClone() });
        }
        lock (S.Lock)
        {
            try
            {
                var o = S.WriteSaveFile(path, Str(b["title"]), b["tracks"] as JsonArray, pick && path == null);
                o["session"] = S.Session.DeepClone();
                return Json(o);
            }
            catch (Exception e) { return Json(new JsonObject { ["ok"] = false, ["error"] = e.Message }); }
        }
    }

    static string UniquePath(string dir, string fileName)
    {
        var safe = new string(fileName.Select(c => char.IsLetterOrDigit(c) || "._-".Contains(c) ? c : '_').ToArray());
        var dest = System.IO.Path.Combine(dir, safe);
        var stem = System.IO.Path.GetFileNameWithoutExtension(safe); var ext = System.IO.Path.GetExtension(safe);
        for (int n = 1; File.Exists(dest); n++) dest = System.IO.Path.Combine(dir, $"{stem}_{n}{ext}");
        return dest;
    }

    /// <summary>MJPEG stream of a camera's frames (lock-free, like the Python route).</summary>
    static async Task CamStream(HttpContext ctx)
    {
        var id = ctx.Request.Query["id"].ToString();
        const string boundary = "arcsframe";
        ctx.Response.ContentType = "multipart/x-mixed-replace; boundary=" + boundary;
        ctx.Response.Headers.CacheControl = "no-store";
        byte[] last = null; var sentAt = DateTime.MinValue; var seenAt = DateTime.UtcNow;
        var ct = ctx.RequestAborted;
        try
        {
            while (!ct.IsCancellationRequested)
            {
                var blob = string.IsNullOrEmpty(id) ? S.CamFrames.Values.FirstOrDefault() : S.CamFrames.TryGetValue(id, out var b) ? b : null;
                var now = DateTime.UtcNow;
                if (blob != null) seenAt = now; else if ((now - seenAt).TotalSeconds > 10) return;
                bool fresh = blob != null && !ReferenceEquals(blob, last) && (now - sentAt).TotalSeconds >= 1.0 / 30;
                bool keep = last != null && (now - sentAt).TotalSeconds >= 2.0;
                if (fresh || keep)
                {
                    var part = fresh ? blob : last; last = part; sentAt = now;
                    var head = Encoding.ASCII.GetBytes($"--{boundary}\r\nContent-Type: image/jpeg\r\nContent-Length: {part.Length}\r\n\r\n");
                    await ctx.Response.Body.WriteAsync(head, ct);
                    await ctx.Response.Body.WriteAsync(part, ct);
                    await ctx.Response.Body.WriteAsync(Encoding.ASCII.GetBytes("\r\n"), ct);
                    await ctx.Response.Body.FlushAsync(ct);
                    continue;
                }
                await Task.Delay(5, ct);
            }
        }
        catch { }
    }
}
