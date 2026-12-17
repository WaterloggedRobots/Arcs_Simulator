using System.Text.Json.Nodes;
using ArcsSim.MathUtil;
using ArcsSim.Path;

namespace ArcsSim.Runtime;

/// <summary>The speed track under the Arm and Animate rows: every span's speed as a trapezoid (speed-up until the accel
/// point, cruise, slow-down from the decel point), shown with two arrowheads. Auto works out the points (path ends,
/// pauses, "carry speed"); dragging an arrowhead makes the span's profile "speed" with the points where they were put.</summary>
public sealed partial class Sim
{
    /// <summary>A span's speed shape: accel / decel points (fractions of the span's time), speed at its start / end and
    /// the cruise speed (all as multiples of the span's mean speed), mean speed (m/s) and duration (s).</summary>
    public record SpanShape(string Mode, double A, double D, double V0, double V1, double V, double Mean, double T, bool Exact);

    /// <summary>Cruise speed of a trapezoid with sine ramps (ramp area = mean of its two ends) that covers 1 in time 1.</summary>
    public static double TrapezoidV(double a, double d, double v0, double v1)
    {
        double den = 0.5 * (1 + d - a);
        double v = den > 1e-9 ? (1 - v0 * a / 2 - v1 * (1 - d) / 2) / den : 1;
        return Math.Max(0.05, v);
    }

    /// <summary>Progress u (0..1) to time fraction for a trapezoid speed shape.</summary>
    public static Func<double, double> TrapezoidInverse(double a, double d, double v0, double v1)
    {
        a = Math.Clamp(a, 0, 1); d = Math.Clamp(d, 0, 1);
        if (a > d) a = d = 0.5 * (a + d);
        double V = TrapezoidV(a, d, v0, v1);
        if (a < 1e-6 && d > 1 - 1e-6) return u => Math.Clamp(u, 0, 1);
        const int N = 400;
        double Vel(double x)
        {
            if (a > 1e-6 && x < a) { double s = 0.5 - 0.5 * Math.Cos(Math.PI * x / a); return v0 + (V - v0) * s; }
            if (d < 1 - 1e-6 && x > d) { double s = 0.5 - 0.5 * Math.Cos(Math.PI * (1 - x) / (1 - d)); return v1 + (V - v1) * s; }
            return V;
        }
        var cum = new double[N + 1];
        for (int k = 1; k <= N; k++) cum[k] = cum[k - 1] + 0.5 * (Math.Max(1e-5, Vel((k - 1.0) / N)) + Math.Max(1e-5, Vel((double)k / N))) / N;
        double tot = cum[N];
        for (int k = 0; k <= N; k++) cum[k] /= tot;
        return u =>
        {
            u = Math.Clamp(u, 0, 1);
            int lo = 0, hi = N;
            while (hi - lo > 1) { int m = (lo + hi) / 2; if (cum[m] < u) lo = m; else hi = m; }
            double dd = cum[hi] - cum[lo];
            return (lo + (dd > 1e-12 ? (u - cum[lo]) / dd : 0)) / N;
        };
    }

    /// <summary>The accel / decel points shown for the profiles that are not trapezoids (approximate).</summary>
    static (double a, double d) ApproxPoints(string mode, double[] c1 = null, double[] c2 = null) => mode switch
    {
        "ease_in" or "sine_in" or "cubic_in" => (1, 1),
        "ease_out" or "sine_out" or "cubic_out" => (0, 0),
        "ease_in_out" or "sine_in_out" or "cubic_in_out" => (0.5, 0.5),
        "custom" => (Math.Clamp(c1?.ElementAtOrDefault(0) ?? 1 / 3.0, 0, 1), Math.Clamp(c2?.ElementAtOrDefault(0) ?? 2 / 3.0, 0, 1)),
        _ => (0, 1),
    };

    /// <summary>Trapezoid points of one span from its neighbours: rest (speed 0) at a path end or a pause, else the mean
    /// of the two spans' mean speeds. Auto ramps over rampS seconds; "speed" uses the points given.</summary>
    static (double a, double d, double v0, double v1) ShapeFor(string mode, double T, double mean, bool restIn, bool restOut,
        double carryIn, double carryOut, double rampS, bool flow, double? sa, double? sd)
    {
        double v0 = restIn ? 0 : carryIn > 0 ? Math.Clamp(carryIn / mean, 0, 3) : 1;
        double v1 = restOut ? 0 : carryOut > 0 ? Math.Clamp(carryOut / mean, 0, 3) : 1;
        if (mode == "speed")
        {
            double a = Math.Clamp(sa ?? 0, 0, 1), d = Math.Clamp(sd ?? 1, 0, 1);
            if (a > d) a = d = 0.5 * (a + d);
            return (a, d, a > 1e-6 ? v0 : 1, d < 1 - 1e-6 ? v1 : 1);
        }
        // auto: ramps of rampS seconds from / to rest, and (carry speed on) from / to the speed at the keyframe
        double r = T > 1e-9 ? rampS / T : 0;
        bool rin = r > 1e-6 && (restIn || (flow && Math.Abs(v0 - 1) > 1e-3));
        bool rout = r > 1e-6 && (restOut || (flow && Math.Abs(v1 - 1) > 1e-3));
        double lim = rin && rout ? 0.5 : 0.9;
        double ra = rin ? Math.Min(r, lim) : 0, rb = rout ? Math.Min(r, lim) : 0;
        return (ra, 1 - rb, rin ? v0 : 1, rout ? v1 : 1);
    }

    double SpanDur(int i) => (Waypoints[i + 1].T ?? i + 1) - (Waypoints[i].T ?? i);

    double SpanLen(int i) => i >= 0 && i < Segments.Count && Segments[i].Samples.Count >= 2 ? SpanLength(Segments[i]) : i >= 0 && i + 1 < Waypoints.Count ? (Waypoints[i + 1].Pos - Waypoints[i].Pos).Length : 0;

    /// <summary>Span i's speed shape (null: a manual span, a pause or a span with no time).</summary>
    public SpanShape ShapeOf(int i)
    {
        int n = Waypoints.Count - 1;
        if (i < 0 || i >= n) return null;
        string mode = TransitionOf(i);
        double T = SpanDur(i), L = SpanLen(i), mean = T > 1e-9 ? L / T : 0;
        if (mode == "manual") return new SpanShape(mode, 0, 1, 1, 1, 1, mean, T, false);
        if (T <= 1e-9 || mean <= 1e-9 || IsPause(i)) return new SpanShape(mode, 0, 1, 1, 1, 1, mean, T, mode is "auto" or "speed");
        if (mode is "auto" or "speed")
        {
            bool restIn = i == 0 || IsPause(i - 1), restOut = i == n - 1 || IsPause(i + 1);
            double MeanOf(int j) { double tj = SpanDur(j); return tj > 1e-9 ? SpanLen(j) / tj : 0; }
            double cin = restIn ? 0 : 0.5 * (MeanOf(i - 1) + mean), cout = restOut ? 0 : 0.5 * (MeanOf(i + 1) + mean);
            var w = Waypoints[i];
            var (a, d, v0, v1) = ShapeFor(mode, T, mean, restIn, restOut, cin, cout, EndDecelS, FlowTiming, w.SpeedA, w.SpeedD);
            return new SpanShape(mode, a, d, v0, v1, TrapezoidV(a, d, v0, v1), mean, T, true);
        }
        var (c1, c2) = CustomCurve(i);
        var (pa, pd) = mode == "linear" ? (0.0, 1.0) : ApproxPoints(mode, c1, c2);
        return new SpanShape(mode, pa, pd, 1, 1, 1, mean, T, false);
    }

    /// <summary>The shape as timeline data: arrowheads, readout figures (m/s, m/s², s).</summary>
    public JsonObject ShapeJson(SpanShape s)
    {
        if (s == null) return null;
        var o = new JsonObject { ["mode"] = s.Mode, ["a"] = s.A, ["d"] = s.D, ["manual"] = s.Mode == "manual", ["exact"] = s.Exact, ["mean"] = s.Mean };
        if (s.Exact && s.Mean > 1e-9)
        {
            o["cruise"] = s.V * s.Mean; o["v0"] = s.V0 * s.Mean; o["v1"] = s.V1 * s.Mean;
            o["accel_s"] = s.A * s.T; o["decel_s"] = (1 - s.D) * s.T;
            o["accel"] = s.A * s.T > 1e-6 ? Math.Abs(s.V - s.V0) * s.Mean / (s.A * s.T) : null;
            o["decel"] = (1 - s.D) * s.T > 1e-6 ? Math.Abs(s.V - s.V1) * s.Mean / ((1 - s.D) * s.T) : null;
        }
        return o;
    }

    /// <summary>/api/span_speed: arrowheads of span idx moved: its profile becomes "speed" with these points.</summary>
    public JsonObject SetSpanSpeed(int idx, double a, double d)
    {
        if (EditsLocked) return new JsonObject { ["ok"] = false, ["error"] = "locked during playback" };
        if (idx < 0 || idx >= Waypoints.Count - 1) return new JsonObject { ["ok"] = false, ["error"] = "no span after that keyframe" };
        if (TransitionOf(idx) == "manual") return new JsonObject { ["ok"] = false, ["error"] = "a Manual span: its frames are placed by hand" };
        a = Math.Clamp(a, 0, 1); d = Math.Clamp(d, 0, 1);
        if (a > d) a = d = 0.5 * (a + d);
        PushHistory();
        var w = Waypoints[idx];
        w.Transition = "speed"; w.SpeedA = Math.Round(a, 4); w.SpeedD = Math.Round(d, 4);
        w.SampleLocks.Clear(); w.ManualTimes.Clear();
        Retime();
        return new JsonObject { ["ok"] = true, ["index"] = idx, ["speed"] = ShapeJson(ShapeOf(idx)) };
    }

    // ------------------------------------------------------------------ Look At blends
    /// <summary>The blend of span i between two Look At targets, as fractions of the span's time (default: the whole span).</summary>
    (double f0, double f1) LookBlendOf(int i)
    {
        var b = Waypoints[i].LookBlend;
        if (b is not { Length: >= 2 }) return (0, 1);
        double f0 = Math.Clamp(b[0], 0, 1), f1 = Math.Clamp(b[1], 0, 1);
        return f0 <= f1 ? (f0, f1) : (f1, f0);
    }

    /// <summary>/api/look_blend: the blend block of span seg dragged (fractions of the span's time). The span needs a bake again.</summary>
    public JsonObject SetLookBlend(int seg, double f0, double f1)
    {
        if (EditsLocked) return new JsonObject { ["ok"] = false, ["error"] = "locked during playback" };
        if (seg < 0 || seg >= Waypoints.Count - 1) return new JsonObject { ["ok"] = false, ["error"] = "no such span" };
        f0 = Math.Clamp(f0, 0, 1); f1 = Math.Clamp(f1, 0, 1);
        if (f0 > f1) (f0, f1) = (f1, f0);
        PushHistory();
        Waypoints[seg].LookBlend = new[] { Math.Round(f0, 4), Math.Round(f1, 4) };
        SyncSegmentCount();
        if (seg < Segments.Count) Segments[seg] = new Segment();
        BakeGeneration++; Version++;
        return new JsonObject { ["ok"] = true, ["seg"] = seg, ["f0"] = f0, ["f1"] = f1 };
    }

    JsonArray LookBarsNow() { UpdateLookBars(); return (JsonArray)LookBars.DeepClone(); }

    string LookSig(int i)
    {
        var a = Waypoints[i].TrackObject; var b = Waypoints[i + 1].TrackObject;
        if (!TrackOn(a) || !TrackOn(b)) return "";
        var (f0, f1) = LookBlendOf(i);
        string P(JsonObject r) => TrackTargetPos(r["name"]?.ToString()) is Vec3 p ? $"{p.X:F4},{p.Y:F4},{p.Z:F4}" : "-";
        return $"|look:{Waypoints[i].T:F3}-{Waypoints[i + 1].T:F3}:{a["name"]}@{P(a)}>{b["name"]}@{P(b)}:{f0:F4}-{f1:F4}:{a["offset"]?.ToJsonString()}{b["offset"]?.ToJsonString()}{a["pos_offset"]?.ToJsonString()}{b["pos_offset"]?.ToJsonString()}";
    }

    Quat? AimRec(JsonObject rec, Vec3 pos, double t)
    {
        var name = rec["name"]?.ToString();
        if ((AnimPosAtName(name, t) ?? TrackTargetPos(name)) is not Vec3 tgt) return null;
        return AimWxyz(pos, tgt, Arr(rec["offset"]), Arr(rec["pos_offset"]));
    }

    /// <summary>Bake: a span whose two waypoints both look at something keeps looking along the way: every frame aims at
    /// the target (where an animated one is at that frame's time); between two targets the aim blends from the first to
    /// the second across the blend block.</summary>
    void ApplyLookProfile(int i, Segment seg)
    {
        var a = Waypoints[i].TrackObject; var b = Waypoints[i + 1].TrackObject;
        if (!TrackOn(a) || !TrackOn(b) || seg.Samples.Count < 3) return;
        bool same = SameTrack(a, b);
        var (f0, f1) = LookBlendOf(i);
        double ta = Waypoints[i].T ?? i, tb = Waypoints[i + 1].T ?? i + 1;
        SyncSegmentCount();
        var keep = Segments[i]; Segments[i] = seg;
        double[] fr;
        try { fr = TransitionOf(i) == "manual" ? seg.Samples.Select((_, k) => k / (seg.Samples.Count - 1.0)).ToArray() : SpanFracs(i, seg); }
        finally { Segments[i] = keep; }
        for (int k = 1; k < seg.Samples.Count - 1; k++)
        {
            var sm = seg.Samples[k];
            double f = fr[k], t = ta + (tb - ta) * f;
            var qa = AimRec(a, sm.Pos, t);
            Quat? q;
            if (same) q = qa;
            else
            {
                var qb = AimRec(b, sm.Pos, t);
                double x = f1 - f0 > 1e-6 ? Math.Clamp((f - f0) / (f1 - f0), 0, 1) : f >= f0 ? 1 : 0;
                double w = x * x * (3 - 2 * x);
                q = qa is Quat q1 && qb is Quat q2 ? Quat.Slerp(q1, q2, w) : qa ?? qb;
            }
            if (q is Quat qq) sm.Wxyz = qq.Normalized();
        }
    }

    // ------------------------------------------------------------------ live keyframe Smooth
    /// <summary>/api/smooth_key with remove: keyframe idx loses its Smooth.</summary>
    public JsonObject ClearSmooth(int idx)
    {
        if (EditsLocked) return new JsonObject { ["ok"] = false, ["error"] = "locked during playback" };
        if (idx < 0 || idx >= Waypoints.Count || Waypoints[idx].Smooth == null) return new JsonObject { ["ok"] = true, ["index"] = idx };
        PushHistory();
        Waypoints[idx].Smooth = null;
        Retime();
        return new JsonObject { ["ok"] = true, ["index"] = idx };
    }

    int? _smoothSkip; bool _smoothing;
    /// <summary>Preferences > Path Bake > Smooth blocks (smooth_blocks): off hides the blocks and smooths no keyframe.</summary>
    public bool SmoothBlocks = false;

    /// <summary>After the profiles have spaced the frames: every keyframe with a Smooth re-times the frames either side of it.</summary>
    void ApplySmooths()
    {
        if (_smoothing || !SmoothBlocks) return;
        _smoothing = true;
        try
        {
            for (int idx = 1; idx < Waypoints.Count - 1 && idx < Segments.Count; idx++)
            {
                if (idx == _smoothSkip || Waypoints[idx].Smooth is not JsonObject sm) continue;
                if (TransitionOf(idx - 1) == "manual" || TransitionOf(idx) == "manual") continue;
                double r = Num(sm["range"]) ?? 0, st = Num(sm["strength"]) ?? 0;
                if (r < 0.02 || st <= 0) continue;
                var o = SmoothKeyframe(idx, r, st, null, false, joints: false);
                if (o["ok"] is not JsonNode ok || !(bool)ok) continue;
                foreach (var mv in (o["moves"] as JsonArray ?? new()).OfType<JsonObject>())
                {
                    int si = (int)(Num(mv["seg"]) ?? -1), k = (int)(Num(mv["index"]) ?? -1);
                    if (si >= 0 && si < Segments.Count && k > 0 && k < Segments[si].Samples.Count - 1) Segments[si].Samples[k].T = Num(mv["t"]);
                }
            }
        }
        finally { _smoothing = false; }
    }
}
