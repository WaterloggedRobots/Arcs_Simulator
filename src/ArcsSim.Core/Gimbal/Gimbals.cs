using System.Collections.Concurrent;
using System.Text.Json.Nodes;
using ArcsSim.Python;
using ArcsSim.Runtime;

namespace ArcsSim;

/// <summary>
/// Gimbal objects (first part of gimbal.py). All gimbal I/O runs on one
/// "gimbal" thread at 10 Hz, as in Python; the driver script (e.g.
/// user_files/gimbal_scripts/rs4_can.py) stays Python and runs in its own
/// process through script_host.py (gimbal mode). Web requests only queue moves.
/// Ported: settings, target J1-J3, Move real to sim, Use reading, connect / read.
/// Not yet ported: model shapes / IK, frames and run drive, Look At, calibration.
/// </summary>
public static class Gimbals
{
    public static readonly double[] LimitsDeg = { 20 * 360, 180, 180 };
    sealed class Rt
    {
        public GimbalDriverHost Driver; public string Script;
        public bool Connected, ReadOk; public double[] Read; public double ReadAt;
        public string ConnErr = "", ReadErr = "", CmdErr = "";
        public double NextConnect;
        public readonly ConcurrentQueue<double[]> Moves = new();
    }
    static readonly ConcurrentDictionary<string, Rt> _rt = new();
    static Thread _thread;
    static Sim _sim;

    public static JsonObject CleanGimbal(JsonNode rec)
    {
        var src = (rec as JsonObject)?["cfg"] as JsonObject ?? new JsonObject();
        var cfg = new JsonObject
        {
            ["drive"] = src["drive"] is JsonNode d ? (bool)d : true,
            ["script"] = src["script"]?.ToString() ?? "",
            ["model"] = src["model"]?.ToString() ?? "",
            ["interface"] = src["interface"]?.ToString() ?? "canalystii",
            ["channel"] = (int)(ArcsSim.Runtime.Sim.Num(src["channel"]) ?? 0),
            ["bitrate"] = (int)(ArcsSim.Runtime.Sim.Num(src["bitrate"]) ?? 1000000),
            ["move_s"] = Math.Clamp(ArcsSim.Runtime.Sim.Num(src["move_s"]) ?? 2.0, 0.1, 30),
        };
        var t = Sim.Arr((rec as JsonObject)?["target"]) ?? new double[3];
        var tgt = new JsonArray(Enumerable.Range(0, 3).Select(i => (JsonNode)Math.Clamp(i < t.Length ? t[i] : 0, -LimitsDeg[i], LimitsDeg[i])).ToArray());
        var look = (rec as JsonObject)?["look"]?.DeepClone() ?? new JsonObject { ["added"] = false, ["on"] = true, ["target"] = "" };
        return new JsonObject { ["cfg"] = cfg, ["target"] = tgt, ["look"] = look };
    }

    public static void Ensure(Sim sim, JsonObject obj)
    {
        _sim = sim;
        _rt.GetOrAdd(obj["id"].ToString(), _ => new Rt());
        if (_thread == null)
        {
            _thread = new Thread(Loop) { IsBackground = true, Name = "gimbal" };
            _thread.Start();
        }
    }

    public static void Drop(string oid) { if (_rt.TryRemove(oid, out var rt)) rt.Driver?.Dispose(); }
    public static bool RealOk(string oid) => _rt.TryGetValue(oid, out var rt) && rt.Connected && rt.ReadOk;

    static string ResolveScript(JsonObject cfg)
    {
        var p = cfg?["script"]?.ToString();
        if (string.IsNullOrWhiteSpace(p)) p = "rs4_can.py";
        if (File.Exists(p)) return p;
        return System.IO.Path.Combine(AppPaths.GimbalScriptsDir, System.IO.Path.GetFileName(p));
    }

    static void Loop()
    {
        while (true)
        {
            var t0 = Environment.TickCount64;
            foreach (var (oid, rt) in _rt.ToArray())
            {
                JsonObject cfg;
                lock (_sim.Lock) cfg = (_sim.FindObject(oid)?["gimbal"] as JsonObject)?["cfg"]?.DeepClone() as JsonObject;
                if (cfg == null) continue;
                try { TickOne(oid, rt, cfg); } catch (Exception e) { rt.ReadErr = e.Message; }
            }
            var dt = Environment.TickCount64 - t0;
            Thread.Sleep((int)Math.Max(10, 100 - dt));
        }
    }

    static void TickOne(string oid, Rt rt, JsonObject cfg)
    {
        var script = ResolveScript(cfg);
        if (rt.Driver != null && (rt.Script != script || !rt.Driver.Alive)) { rt.Driver.Dispose(); rt.Driver = null; rt.Connected = false; }
        double now = Environment.TickCount64 / 1000.0;
        if (rt.Driver == null)
        {
            if (now < rt.NextConnect) return;
            rt.NextConnect = now + 3;
            if (!File.Exists(script)) { rt.ConnErr = "driver script not found: " + script; return; }
            try { rt.Driver = new GimbalDriverHost(oid, script); rt.Script = script; }
            catch (Exception e) { rt.ConnErr = "python: " + e.Message; return; }
        }
        if (!rt.Connected)
        {
            try
            {
                if (rt.Driver.Has("connect")) rt.Driver.Call("connect", new JsonArray(cfg.DeepClone()), timeoutMs: 8000);
                rt.Connected = true; rt.ConnErr = "";
            }
            catch (Exception e) { rt.ConnErr = e.Message; rt.NextConnect = now + 3; rt.Driver.Dispose(); rt.Driver = null; return; }
        }
        try
        {
            var r = Sim.Arr(rt.Driver.Call("get_angles", timeoutMs: 1500));
            if (r != null && r.Length >= 3) { rt.Read = r.Take(3).ToArray(); rt.ReadOk = true; rt.ReadAt = now; rt.ReadErr = ""; }
        }
        catch (Exception e) { rt.ReadOk = false; rt.ReadErr = e.Message; }
        while (rt.Moves.TryDequeue(out var tgt))
        {
            if (!(cfg["drive"] is JsonNode d && (bool)d)) { rt.CmdErr = "Drive is off"; continue; }
            try
            {
                double moveS = ArcsSim.Runtime.Sim.Num(cfg["move_s"]) ?? 2.0;
                rt.Driver.Call("move_to", new JsonArray(Wrap(tgt[0]), Wrap(tgt[1]), Wrap(tgt[2]), moveS), timeoutMs: 5000);
                rt.CmdErr = "";
            }
            catch (Exception e) { rt.CmdErr = e.Message; }
        }
    }

    static double Wrap(double a) { a = (a + 180) % 360; if (a < 0) a += 360; return a - 180; }

    public static bool Update(Sim sim, string oid, JsonObject data)
    {
        var obj = sim.FindObject(oid); if (obj == null) return false;
        var g = CleanGimbal(obj["gimbal"]);
        if (data["cfg"] is JsonObject c) foreach (var kv in c) ((JsonObject)g["cfg"])[kv.Key] = kv.Value?.DeepClone();
        if (data["target"] != null) g["target"] = data["target"].DeepClone();
        if (data["look"] is JsonObject lk) g["look"] = lk.DeepClone();
        obj["gimbal"] = CleanGimbal(g);
        sim.Version++;
        return true;
    }

    public static bool RequestMove(Sim sim, string oid)
    {
        if (!_rt.TryGetValue(oid, out var rt)) return false;
        var t = Sim.Arr((sim.FindObject(oid)?["gimbal"] as JsonObject)?["target"]);
        if (t == null) return false;
        rt.Moves.Enqueue(t);
        return true;
    }

    public static double[] Reading(string oid) => _rt.TryGetValue(oid, out var rt) && rt.ReadOk ? rt.Read : null;

    public static JsonObject Status(string oid)
    {
        var obj = _sim?.FindObject(oid);
        if (obj == null) return null;
        _rt.TryGetValue(oid, out var rt);
        var g = CleanGimbal(obj["gimbal"]);
        string err = rt == null ? "" : !rt.Connected ? "Angle read failed: not connected" + (rt.ConnErr != "" ? $" ({rt.ConnErr})" : "")
            : !rt.ReadOk ? "Angle read failed: " + (rt.ReadErr != "" ? rt.ReadErr : "no angles yet") : "";
        bool ok = RealOk(oid);
        return new JsonObject
        {
            ["cfg"] = g["cfg"]?.DeepClone(), ["target"] = g["target"]?.DeepClone(),
            ["script_path"] = ResolveScript(g["cfg"] as JsonObject),
            ["model"] = new JsonObject { ["name"] = "dji_rs4", ["ok"] = true }, ["models"] = new JsonArray("dji_rs4.json"),
            ["connected"] = rt?.Connected ?? false,
            ["read"] = ok ? new JsonArray(rt.Read.Select(v => (JsonNode)v).ToArray()) : null,
            ["read_ok"] = ok, ["part"] = _sim.GimbalPart,
            ["look"] = g["look"]?.DeepClone(), ["look_err"] = "", ["look_targets"] = new JsonArray(),
            ["read_age"] = rt != null && rt.ReadAt > 0 ? Environment.TickCount64 / 1000.0 - rt.ReadAt : null,
            ["read_err"] = err, ["cmd_err"] = rt?.Connected == true ? rt.CmdErr : "",
            ["tilt"] = 0.0, ["joint_drive"] = false, ["keys"] = new JsonArray(), ["track_id"] = "gimbal_" + oid,
            ["limits"] = new JsonObject { ["yaw"] = new JsonArray(-LimitsDeg[0], LimitsDeg[0]), ["roll"] = new JsonArray(-180.0, 180.0), ["pitch"] = new JsonArray(-180.0, 180.0) },
        };
    }
}
