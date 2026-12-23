using System.Diagnostics;
using System.Text.Json.Nodes;
using ArcsSim.MathUtil;
using ArcsSim.Robot;

namespace ArcsSim.Runtime;

/// <summary>Look At "Live" (robot_runtime.py / live_aim.py): the baked path re-aimed at the camera script's
/// moving primary target, in Simulate (an <see cref="Aimer"/>) and on the real arm (a <see cref="Streamer"/>).</summary>
public partial class Sim
{
    public const string PrimaryTargetName = "Primary target";
    public JsonObject LiveTuning = Settings.LiveTuningDefaults();
    Aimer _simAimer;
    Streamer _streamer;
    RobotArcs _streamBot;          // the stream's own connection (Real Time Motion "stream_process")

    /// <summary>A Real Time Motion value (Preferences, saved as live_tuning).</summary>
    public double Tune(string k) => Num(LiveTuning[k]) ?? Num(Settings.LiveTuningDefaults()[k]) ?? 0;

    public bool LiveEnabled => Truthy(SimTrack["live"]);

    public static bool IsPrimary(string name) => string.Equals((name ?? "").Trim(), PrimaryTargetName, StringComparison.OrdinalIgnoreCase);

    /// <summary>The camera scripts' primary target (the first one seen), or null.</summary>
    public Vec3? PrimaryTargetPos()
    {
        // of several cameras the one added to the scene first has it, the next one while that one sees nothing
        for (int i = 0; i < Objects.Count; i++)
            if (Objects.ElementAtOrDefault(i)?["id"]?.ToString() is string id && CamTargets.TryGetValue(id, out var t) && t.primary is Vec3 v) return v;
        return null;
    }

    static bool TrackOn(JsonObject r) => r != null && Truthy(r["on"]) && !string.IsNullOrEmpty(r["name"]?.ToString());
    static bool SameTrack(JsonObject a, JsonObject b)
    {
        if (!string.Equals((a["name"]?.ToString() ?? "").Trim(), (b["name"]?.ToString() ?? "").Trim(), StringComparison.OrdinalIgnoreCase)) return false;
        foreach (var k in new[] { "offset", "pos_offset" })
        {
            var va = Arr(a[k]) ?? new double[3]; var vb = Arr(b[k]) ?? new double[3];
            for (int i = 0; i < 3; i++) if (Math.Abs(va.ElementAtOrDefault(i) - vb.ElementAtOrDefault(i)) > 1e-6) return false;
        }
        return true;
    }

    /// <summary>[(t0, t1, spec)]: spans whose two waypoints both look at the primary target (live_aim.span_specs).</summary>
    public List<(double, double, JsonObject)> LiveSpecs()
    {
        var o = new List<(double, double, JsonObject)>();
        for (int i = 0; i + 1 < Waypoints.Count; i++)
        {
            var a = Waypoints[i].TrackObject; var b = Waypoints[i + 1].TrackObject;
            if (!TrackOn(a) || !TrackOn(b) || !SameTrack(a, b) || !IsPrimary(a["name"]?.ToString())) continue;
            if (Waypoints[i].T is double t0 && Waypoints[i + 1].T is double t1) o.Add((t0, t1, (JsonObject)a.DeepClone()));
        }
        return o;
    }

    sealed class SmoothState { public Vec3 P, Raw, V; public double T, RawT; }
    Dictionary<string, SmoothState> _smooth = new();
    static readonly Stopwatch _clock = Stopwatch.StartNew();

    /// <summary>The Look At target as followed live (robot_runtime.smooth_target): carried on at its speed
    /// between readings (predict_s), held inside the deadband, then low-passed (smooth_s).</summary>
    public Vec3? SmoothTarget(string key, Vec3? pos)
    {
        lock (_smooth)
        {
            if (pos is not Vec3 raw) { _smooth.Remove(key); return null; }
            double tau = Math.Max(0, Tune("smooth_s")), band = Math.Max(0, Tune("deadband_mm")) / 1000.0, pred = Math.Max(0, Tune("predict_s"));
            double now = _clock.Elapsed.TotalSeconds;
            if (!_smooth.TryGetValue(key, out var st) || (raw - st.Raw).Length > 0.5)
            {
                _smooth[key] = new SmoothState { P = raw, Raw = raw, V = Vec3.Zero, T = now, RawT = now };
                return raw;
            }
            double dt = Math.Clamp(now - st.T, 0, 0.5); st.T = now;
            if ((raw - st.Raw).Length > 1e-7)
            {
                double gap = now - st.RawT;
                var vNew = gap > 1e-3 && gap < 0.5 ? (raw - st.Raw) * (1.0 / gap) : Vec3.Zero;
                st.V = st.V * 0.5 + vNew * 0.5; st.Raw = raw; st.RawT = now;
            }
            else if (now - st.RawT > 0.5) st.V = Vec3.Zero;
            var cur = st.Raw + st.V * Math.Min(now - st.RawT, pred);
            var d = cur - st.P; double dist = d.Length;
            if (dist <= band) return st.P;
            var goal = cur - d * (band / dist);
            double k = tau <= 1e-6 ? 1.0 : 1.0 - Math.Exp(-dt / tau);
            st.P = st.P + (goal - st.P) * k;
            return st.P;
        }
    }

    /// <summary>Simulate: an aimer when Live is on and the path has primary-target spans.</summary>
    void LiveSimStart()
    {
        _simAimer = null;
        if (!LiveEnabled) return;
        var specs = LiveSpecs();
        if (specs.Count > 0) _simAimer = new Aimer(this, specs);
    }

    double[] LiveSimQ(double t, double[] q)
    {
        if (_simAimer == null) return q;
        try { return _simAimer.Step(t, q); }
        catch (Exception e) { Log.Info("live aim failed: " + e.Message); return q; }
    }

    JsonNode LiveSimStatus() => !LiveEnabled ? null : _simAimer == null ? new JsonObject { ["on"] = false, ["note"] = "no Look At spans at the Primary target" } : _simAimer.Status();

    JsonNode LiveStreamStatus() => !LiveEnabled ? null : _streamer == null ? new JsonObject { ["on"] = false } : new JsonObject
    {
        ["on"] = _streamer.Running, ["done"] = _streamer.Done, ["error"] = _streamer.Error, ["sent"] = _streamer.Sent, ["sender"] = _streamer.Sender,
    };

    void LiveStreamStop()
    {
        var s = _streamer; _streamer = null;
        try { s?.Stop(); } catch (Exception e) { Log.Info("live stream stop failed: " + e.Message); }
        try { s?.Bot.RestoreSpeed(); } catch { }   // the stream ran at 100%: back to the pendant's speed %
        var b = _streamBot; _streamBot = null;
        if (b != null) try { b.Close(); } catch { }
    }
}
