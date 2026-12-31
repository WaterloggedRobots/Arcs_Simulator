using System.Collections.Concurrent;
using System.Text.Json.Nodes;
using ArcsSim.MathUtil;
using ArcsSim.Python;

namespace ArcsSim.Runtime;

/// <summary>
/// Cameras with a real image. OpenCV script cameras and webcams run in Python
/// processes (backend/python/script_host.py, webcam_proc.py); each process has
/// its own reader thread, and the viewer loop only starts / stops them and
/// picks up their newest frame and targets here.
/// </summary>
public sealed partial class Sim
{
    /// <summary>Newest JPEG per camera object id. Read lock-free by /api/cam_frame and /api/cam_stream.</summary>
    public readonly ConcurrentDictionary<string, byte[]> CamFrames = new();
    readonly Dictionary<string, CameraScriptHost> _camHosts = new();
    readonly Dictionary<int, WebcamHost> _webcams = new();
    readonly Dictionary<string, SonyHost> _sonys = new();
    /// <summary>World-space targets per camera from its script (primary first).</summary>
    public readonly Dictionary<string, (Vec3? primary, List<Vec3> targets)> CamTargets = new();
    double _nextCamTick;

    static string CamType(JsonObject cam) => cam?["type"]?.ToString() ?? "sim";

    string ResolveScript(JsonObject cam)
    {
        if (cam == null || (cam["no_script"] is JsonNode n && (bool)n)) return "";
        var s = cam["script"]?.ToString();
        if (string.IsNullOrWhiteSpace(s)) return "";
        if (CamScripts.Renamed(System.IO.Path.GetFileName(s)) is string now) return now;
        if (File.Exists(s)) return s;
        var alt = System.IO.Path.Combine(AppPaths.CamScriptsDir, System.IO.Path.GetFileName(s));
        return File.Exists(alt) ? alt : null;
    }

    /// <summary>Cameras that failed (a library their script needs was missing...) are opened again at the next tick.</summary>
    public void RetryCameras()
    {
        foreach (var (id, h) in _camHosts.Where(k => !string.IsNullOrEmpty(k.Value.Error)).ToList()) { h.Dispose(); _camHosts.Remove(id); }
        foreach (var (i, w) in _webcams.Where(k => k.Value.LastJpeg == null && !string.IsNullOrEmpty(k.Value.Error)).ToList()) { w.Dispose(); _webcams.Remove(i); }
        foreach (var (id, s) in _sonys.Where(k => k.Value.LastJpeg == null && !string.IsNullOrEmpty(k.Value.Error)).ToList()) { s.Dispose(); _sonys.Remove(id); }
    }

    /// <summary>What the timeline wanted to record with a camera whose master switch is off: its name, and a number that is new each time.</summary>
    public (string name, int no)? CamRefused;
    readonly HashSet<string> _camTold = new();   // the cameras this run through the timeline has told so

    /// <summary>While the timeline plays (Simulate or the real arm): a camera that is switched off should be recording now.</summary>
    void TickCamKeys()
    {
        double? t = _run.Active ? null : Pb.Active && !Pb.Preview ? Pb.T : Rp.Active && !Rp.Preview ? Rp.T : null;
        if (t is not double at) { _camTold.Clear(); return; }
        void Check(string id, JsonObject cam, string name)
        {
            if (cam == null || CamMaster(cam) || _camTold.Contains(id) || !CameraRecordAt(id, at)) return;
            _camTold.Add(id); CamRefused = (name, (CamRefused?.no ?? 0) + 1);
        }
        Check("sim", SimCamera, "Sim Arm Cursor");
        foreach (var o in Objects) if (o["id"]?.ToString() is string id) Check(id, o["camera"] as JsonObject, o["name"]?.ToString() ?? id);
    }

    /// <summary>A camera was switched off while a program records with it: the film ends here.</summary>
    void StopFilm(string id)
    {
        var run = _run;
        if (run.SonyRec.Remove(id)) ProgLog("warning", CamOffText(ProgObjectName(id)));
        if (!run.Recorders.ContainsKey(id)) return;
        ProgLog("warning", CamOffText(ProgObjectName(id)));
        ThreadPool.QueueUserWorkItem(_ => { try { StopRecorder(run, id, null); } catch (Exception e) { Log.Error("recording", e); } });
    }

    void TickCameras()
    {
        double now = Environment.TickCount64 / 1000.0;
        if (now < _nextCamTick) return;
        _nextCamTick = now + 0.03;
        TickCamKeys();
        var wantScripts = new HashSet<string>(); var wantCams = new HashSet<int>(); var wantSony = new HashSet<string>();
        foreach (var o in Objects)
        {
            var id = o["id"]?.ToString(); var own = o["camera"] as JsonObject; var cam = EffCam(o);   // a running program may have changed it
            if (id != null && own != null && !CamMaster(own)) StopFilm(id);
            if (id == null || cam == null || (cam["enabled"] is JsonNode en && !(bool)en)) continue;
            var t = CamType(cam);
            if (t is "cv" or "opencv")
            {
                var path = ResolveScript(cam);
                if (path == null) { own["error"] = "script not found"; continue; }
                if (path == "") { own["error"] = "No OpenCV script attached"; continue; }
                wantScripts.Add(id);
                // the Device / Index chosen in Properties goes to the script (camera_index); a change restarts it
                int devIdx = cam["cv_index"] is JsonNode cvi && Num(cvi) is double dv ? (int)dv : -1;
                if (_camHosts.TryGetValue(id, out var h) && (h.Path != path || h.MTime != File.GetLastWriteTimeUtc(path) || h.Index != devIdx))
                {
                    Log.Info(h.Index == devIdx ? "camera script changed, reloading " + path : $"camera device changed to index {devIdx}, restarting " + path);
                    h.Dispose(); _camHosts.Remove(id); h = null;
                }
                if (h == null && !_camHosts.ContainsKey(id))
                {
                    try { h = new CameraScriptHost(id, path, devIdx); _camHosts[id] = h; own["error"] = ""; }
                    catch (Exception e) { own["error"] = "python not found: " + e.Message; continue; }
                }
                if (h == null) continue;
                if (own["_box"] is JsonArray box) { h.Box(Arr(box)); own.Remove("_box"); }
                if (own["_click"] is JsonArray clk) { var c = Arr(clk); h.Click(c[0], c[1]); own.Remove("_click"); }
                if (h.LastJpeg is byte[] jpg) CamFrames[id] = jpg;
                own["error"] = h.Error;
                TickScript(id, o, own, cam, h);
                if (h.LastInfo is JsonObject info) SetTargets(id, ScriptTargets(id, o, cam, info));
            }
            else if (t == "webcam")
            {
                int idx = (int)(Num(cam["cv_index"]) ?? 0);
                wantCams.Add(idx);
                if (!_webcams.TryGetValue(idx, out var w))
                {
                    try { w = new WebcamHost(idx); _webcams[idx] = w; } catch (Exception e) { own["error"] = "python not found: " + e.Message; continue; }
                }
                if (w.LastJpeg is byte[] jpg) CamFrames[id] = jpg; else CamFrames.TryRemove(id, out _);
                own["error"] = w.LastJpeg == null ? w.Error : "";
            }
            else if (t == "sony")
            {
                // USB live view (PTP); the Record button (Manual) starts the camera's own movie recording, and during a
                // real run (not a preview) the camera's record keys on the timeline do (simulatorview._tick_sony_cameras)
                int idx = cam["cv_index"] is JsonNode ci ? (int)(Num(ci) ?? -1) : -1;
                wantSony.Add(id);
                if (_sonys.TryGetValue(id, out var sh) && (sh.Index != idx || !sh.Alive)) { sh.Dispose(); _sonys.Remove(id); sh = null; }
                if (sh == null)
                {
                    try { sh = new SonyHost(idx); _sonys[id] = sh; } catch (Exception e) { own["error"] = "python not found: " + e.Message; continue; }
                }
                bool want = _run.Active && _run.SonyRec.Contains(id) || (Truthy(cam["manual"]) ? Truthy(cam["recording"]) : Rp.Active && !Rp.Preview && CameraRecordAt(id, Rp.T));
                sh.SetRecording(want);
                if (sh.LastJpeg is byte[] jpg) CamFrames[id] = jpg; else CamFrames.TryRemove(id, out _);
                own["error"] = sh.LastJpeg == null ? sh.Error : "";
                own["rec_on"] = sh.Recording;
            }
        }
        foreach (var id in _sonys.Keys.Where(k => !wantSony.Contains(k)).ToList()) { _sonys[id].Dispose(); _sonys.Remove(id); }
        foreach (var id in _camHosts.Keys.Where(k => !wantScripts.Contains(k)).ToList()) DropCamera(id);
        foreach (var idx in _webcams.Keys.Where(k => !wantCams.Contains(k)).ToList()) { _webcams[idx].Dispose(); _webcams.Remove(idx); }
        foreach (var id in CamFrames.Keys.Where(k => !wantScripts.Contains(k) && !Objects.Any(o => o["id"]?.ToString() == k && CamType(EffCam(o)) is "webcam" or "sony")).ToList())
            CamFrames.TryRemove(id, out _);
        TickFilms();
    }

    // ------------------------------------------------------------ what scripts and the app tell each other
    /// <summary>The input fields of each script that ran, [{name, text}] with their defaults, by path.</summary>
    readonly Dictionary<string, JsonArray> _scriptInputs = new();
    /// <summary>The fields for the camera's field of view (script_host.py adds them); what is typed is for one script's camera.</summary>
    static readonly string[] ViewInputs = { "HFOV (deg)", "VFOV (deg)" };
    /// <summary>What a script asks for in a pop-up: (camera, names of inputs, a number that is new each time).</summary>
    public (string id, string[] names, int no)? CamAsk;
    int _askNo;

    void TickScript(string id, JsonObject o, JsonObject own, JsonObject cam, CameraScriptHost h)
    {
        if (h.Inputs is JsonArray fields) _scriptInputs[h.Path] = fields;
        while (h.Changed.TryDequeue(out var set)) SetCamInputs(own, set, CamInputs(own));   // the script changed them itself
        if (h.Ask is JsonArray ask)
        {
            h.Ask = null;
            CamAsk = (id, ask.Select(n => n.ToString()).ToArray(), ++_askNo);
        }
        bool same = ResolveScript(own) == h.Path;      // else a program runs another script: another camera's field of view
        h.SendInputs(new JsonObject((own["inputs"] as JsonObject ?? new()).Where(k => Blocks.ProgBlocks.PyArg(k.Value?.ToString()) != "" && (same || !ViewInputs.Contains(k.Key)))
            .Select(k => KeyValuePair.Create(k.Key, (JsonNode)Blocks.ProgBlocks.PyArg(k.Value.ToString()))).ToArray()));
        h.SendApp(() => AppForScript(id, o));
        if (!_camPlaces.TryGetValue(id, out var places)) _camPlaces[id] = places = new();
        double at = UnixNow;
        places.Enqueue((at, ScriptFrame(o)));
        while (at - places.Peek().t > 3) places.Dequeue();
    }

    /// <summary>The Camera component's input fields: [{name, default, text}], text = what counts now.</summary>
    public JsonArray CamInputs(JsonObject cam)
    {
        if (cam == null || CamType(cam) is not ("cv" or "opencv") || ResolveScript(cam) is not { Length: > 0 } path || !_scriptInputs.TryGetValue(path, out var fields)) return new();
        // two cameras with one script can have different lenses
        if (Objects.FirstOrDefault(o => ReferenceEquals(o["camera"], cam))?["id"]?.ToString() is string id && _camHosts.TryGetValue(id, out var h) && h.Path == path && h.Inputs is JsonArray its) fields = its;
        string Default(JsonObject f)
        {
            int view = Array.IndexOf(ViewInputs, f["name"].ToString());     // neither the script nor the picture says: the camera's
            return f["text"].ToString() is { Length: > 0 } d || view < 0 ? f["text"].ToString()
                : (Num(cam[view == 0 ? "hfov" : "vfov"]) ?? (view == 0 ? 90 : 60)).ToString("0.##", System.Globalization.CultureInfo.InvariantCulture);
        }
        var typed = cam["inputs"] as JsonObject;
        return new(fields.OfType<JsonObject>().Select(f => (JsonNode)new JsonObject
        {
            ["name"] = f["name"].ToString(), ["default"] = Default(f),
            ["text"] = typed?[f["name"].ToString()]?.ToString() is { Length: > 0 } t ? t : Default(f),
        }).ToArray());
    }

    /// <summary>Values typed (or changed by the script), {name: text}; one that is empty or the default is not kept.</summary>
    void SetCamInputs(JsonObject cam, JsonObject set, JsonArray fields)
    {
        var typed = cam["inputs"] as JsonObject ?? new JsonObject();
        foreach (var (k, v) in set)
        {
            var t = v?.ToString().Trim() ?? "";
            if (t == "" || fields.OfType<JsonObject>().Any(f => f["name"].ToString() == k && f["default"].ToString() == t)) typed.Remove(k);
            else typed[k] = t;
        }
        if (typed.Count == 0) cam.Remove("inputs"); else cam["inputs"] = typed;
        Version++;
    }

    /// <summary>Another script means another camera: the field of view typed for the old one goes.</summary>
    static void ForgetView(JsonObject cam)
    {
        if (cam["inputs"] is not JsonObject typed) return;
        foreach (var k in ViewInputs) typed.Remove(k);
        if (typed.Count == 0) cam.Remove("inputs");
    }

    public bool SetCameraInputs(string id, JsonObject set)
    {
        if (FindObject(id)?["camera"] is not JsonObject cam) return false;
        SetCamInputs(cam, set, CamInputs(cam));
        if (CamAsk?.id == id && set.Any(k => CamAsk.Value.names.Contains(k.Key))) CamAsk = null;
        return true;
    }

    public JsonObject CamAskStatus()
    {
        if (CamAsk is not (string id, string[] names, int no) || FindObject(id) is not JsonObject o) return null;
        return new JsonObject
        {
            ["id"] = id, ["no"] = no, ["name"] = o["name"]?.ToString(),
            ["inputs"] = new JsonArray(CamInputs(o["camera"] as JsonObject).Where(f => names.Contains(f["name"].ToString())).Select(f => f.DeepClone()).ToArray()),
        };
    }

    /// <summary>Whether numbers have changed in the last quarter of a second.</summary>
    sealed class Watch
    {
        double[] _at; double _t = -1;
        public bool Moving(double[] now, double eps, double t)
        {
            if (_at == null || _at.Length != now.Length || _at.Zip(now, (a, b) => Math.Abs(a - b)).Max() > eps)
            {
                if (_at != null) _t = t;
                _at = (double[])now.Clone();
            }
            return _t >= 0 && t - _t < 0.25;
        }
    }
    readonly Dictionary<string, Watch> _watches = new();
    bool MovingNow(string what, double[] now, double eps)
    {
        if (!_watches.TryGetValue(what, out var w)) _watches[what] = w = new Watch();
        return w.Moving(now, eps, Environment.TickCount64 / 1000.0);
    }

    /// <summary>What every camera script gets as `app`: where its camera is, what the arms do, and the time.</summary>
    JsonObject AppForScript(string id, JsonObject camObj)
    {
        var p = ScriptFrame(camObj); var r = p.Q.ToMatrix(); var t = p.P;
        var m = new[] { r[0, 0], r[0, 1], r[0, 2], t.X, r[1, 0], r[1, 1], r[1, 2], t.Y, r[2, 0], r[2, 1], r[2, 2], t.Z, 0, 0, 0, 1 };
        JsonNode Arm(string name, double[] q) => q == null ? null : new JsonObject
        {
            ["joints"] = new JsonArray(q.Select(v => (JsonNode)v).ToArray()), ["moving"] = MovingNow(name, q, 0.0003),
        };
        return new JsonObject
        {
            ["time"] = UnixNow,
            ["camera"] = new JsonArray(m.Chunk(4).Select(row => (JsonNode)new JsonArray(row.Select(v => (JsonNode)v).ToArray())).ToArray()),
            ["camera_moving"] = MovingNow("cam " + id, m, 0.0004),
            ["sim"] = Arm("sim", SimQ), ["real"] = Arm("real", RealQ),
            ["playing"] = PlayheadNow() != null, ["playhead"] = PlayheadNow() ?? Playhead,
        };
    }

    /// <summary>A camera's frame as scripts use it (z forward, y down); Camera objects look along their -z with y up.</summary>
    Pose ScriptFrame(JsonObject camObj) => ObjWorld(camObj) * new Pose(Vec3.Zero, Quat.AxisAngle(Vec3.UnitX, Math.PI));

    static double UnixNow => (DateTime.UtcNow - DateTime.UnixEpoch).TotalSeconds;
    /// <summary>Where each camera was in the last 3 seconds (its frame as scripts use it).</summary>
    readonly Dictionary<string, Queue<(double t, Pose p)>> _camPlaces = new();
    /// <summary>What a script said last, and its targets in the scene: worked out once, so they stay while the camera moves on
    /// before the next picture.</summary>
    readonly Dictionary<string, (JsonObject info, (Vec3? primary, List<Vec3> targets) at)> _placed = new();

    /// <summary>A script's targets in the scene, with the camera's place when the picture was taken. `target_space` says what they
    /// are: "pixel" (or nothing): [x px, y px, depth m], with HFOV and VFOV; "camera": metres, x right, y down, z forward; "world".</summary>
    (Vec3? primary, List<Vec3> targets) ScriptTargets(string id, JsonObject camObj, JsonObject cam, JsonObject info)
    {
        if (_placed.TryGetValue(id, out var old) && (ReferenceEquals(old.info, info) || JsonNode.DeepEquals(old.info, info))) return old.at;
        var space = info["space"]?.ToString().ToLowerInvariant();
        double taken = Num(info["at"]) ?? UnixNow;
        var pose = _camPlaces.TryGetValue(id, out var places) && places.Count > 0 ? places.MinBy(p => Math.Abs(p.t - taken)).p : ScriptFrame(camObj);
        var size = Arr(info["size"]); var view = info["view"] as JsonArray;
        double Half(int i, string key, double none) => Math.Tan((Num(view?[i]) ?? Num(cam[key]) ?? none) * Math.PI / 360);
        double kx = Half(0, "hfov", 90), ky = Half(1, "vfov", 60);
        Vec3? Map(double[] p)
        {
            if (p == null || p.Length < 3 || p.Any(v => !double.IsFinite(v))) return null;
            if (space == "world") return new Vec3(p[0], p[1], p[2]);
            if (p[2] <= 0) return null;                    // no depth there
            return pose.Apply(space is "camera" or "cam" or "m" or "metric" ? new Vec3(p[0], p[1], p[2])
                : new Vec3((p[0] / size[0] - 0.5) * 2 * kx * p[2], (p[1] / size[1] - 0.5) * 2 * ky * p[2], p[2]));
        }
        var now = (Map(Arr(info["primary"])), (info["targets"] as JsonArray)?.Select(n => Map(Arr(n))).OfType<Vec3>().ToList() ?? new List<Vec3>());
        _placed[id] = (info, now);
        return now;
    }

    /// <summary>The targets as the 3D view last drew them.</summary>
    readonly Dictionary<string, (Vec3? primary, List<Vec3> targets)> _drawnTargets = new();

    /// <summary>A camera's targets now. The 3D view draws again when one came, went or moved half a millimetre.</summary>
    void SetTargets(string id, (Vec3? primary, List<Vec3> targets) now)
    {
        CamTargets[id] = now;
        static bool Moved(Vec3 a, Vec3 b) => (a - b).Length > 0.0005;
        if (_drawnTargets.TryGetValue(id, out var was) && was.primary.HasValue == now.primary.HasValue && was.targets.Count == now.targets.Count
            && !(now.primary is Vec3 p && Moved(p, was.primary.Value)) && !now.targets.Where((t, i) => Moved(t, was.targets[i])).Any()) return;
        _drawnTargets[id] = now;
        Version++;
    }

    void DropCamera(string id)
    {
        if (_camHosts.Remove(id, out var h)) h.Dispose();
        CamFrames.TryRemove(id, out _);
        if (CamTargets.Remove(id)) Version++;
        _drawnTargets.Remove(id); _camPlaces.Remove(id); _placed.Remove(id); _watches.Remove("cam " + id);
        if (CamAsk?.id == id) CamAsk = null;
    }

    public bool SetCameraClick(string id, double? u, double? v, double[] box)
    {
        var o = string.IsNullOrEmpty(id) ? Objects.FirstOrDefault(x => CamType(x["camera"] as JsonObject) is "cv" or "opencv") : FindObject(id);
        if (o?["camera"] is not JsonObject cam) return false;
        if (box != null) cam["_box"] = new JsonArray(box.Select(x => (JsonNode)x).ToArray());
        else if (u is double uu && v is double vv) { cam["click"] = new JsonArray(uu, vv); cam["_click"] = new JsonArray(uu, vv); }
        return true;
    }

    public void ShutdownCameras()
    {
        EndFilms();
        foreach (var h in _camHosts.Values) h.Dispose();
        foreach (var w in _webcams.Values) w.Dispose();
        foreach (var h in _sonys.Values) h.Dispose();
        _camHosts.Clear(); _webcams.Clear(); _sonys.Clear();
    }
}
