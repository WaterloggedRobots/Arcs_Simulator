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

    void TickCameras()
    {
        double now = Environment.TickCount64 / 1000.0;
        if (now < _nextCamTick) return;
        _nextCamTick = now + 0.03;
        var wantScripts = new HashSet<string>(); var wantCams = new HashSet<int>(); var wantSony = new HashSet<string>();
        foreach (var o in Objects)
        {
            var id = o["id"]?.ToString(); var own = o["camera"] as JsonObject; var cam = EffCam(o);   // a running program may have changed it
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
                if (h.LastInfo is JsonObject info) CamTargets[id] = ScriptTargets(o, info);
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
    }

    (Vec3? primary, List<Vec3> targets) ScriptTargets(JsonObject camObj, JsonObject info)
    {
        bool camSpace = info["space"]?.ToString() == "camera";
        // Camera objects look along their -z with y up; script camera frames are z forward, y down.
        var camPose = ObjWorld(camObj) * new Pose(Vec3.Zero, Quat.AxisAngle(Vec3.UnitX, Math.PI));
        Vec3 Map(double[] p) { var v = new Vec3(p[0], p[1], p[2]); return camSpace ? camPose.Apply(v) : v; }
        Vec3? prim = Arr(info["primary"]) is double[] pa ? Map(pa) : null;
        var tg = (info["targets"] as JsonArray)?.Select(n => Map(Arr(n))).ToList() ?? new List<Vec3>();
        return (prim, tg);
    }

    void DropCamera(string id)
    {
        if (_camHosts.Remove(id, out var h)) h.Dispose();
        CamFrames.TryRemove(id, out _);
        CamTargets.Remove(id);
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
        foreach (var h in _camHosts.Values) h.Dispose();
        foreach (var w in _webcams.Values) w.Dispose();
        foreach (var h in _sonys.Values) h.Dispose();
        _camHosts.Clear(); _webcams.Clear(); _sonys.Clear();
    }
}
