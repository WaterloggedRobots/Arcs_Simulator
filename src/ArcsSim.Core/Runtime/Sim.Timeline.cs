using System.Text.Json.Nodes;
using ArcsSim.MathUtil;
using ArcsSim.Path;

namespace ArcsSim.Runtime;

/// <summary>Timeline edits of timeline.py: span transitions and custom curves, sample-frame times set by hand,
/// keyframe Smooth (sample re-timing plus the joint blend of path_bake), Force FK, merging two keyframes, clips.</summary>
public sealed partial class Sim
{
    public static readonly string[] TransitionModes =
        { "auto", "linear", "manual", "speed", "ease_in", "ease_out", "ease_in_out", "sine_in", "sine_out", "sine_in_out", "cubic_in", "cubic_out", "cubic_in_out", "custom" };
    static readonly double[] LinearC1 = { 1 / 3.0, 1 / 3.0 }, LinearC2 = { 2 / 3.0, 2 / 3.0 };
    public const double SmoothRangeMax = 5.0, BlendDt = 0.01;

    static double EaseFrac(string mode, double u)
    {
        u = Math.Clamp(u, 0, 1);
        switch (mode)
        {
            // u is the path fraction, the result its time fraction: each case is the inverse of the
            // usual easing curve (progress over time), so "in" starts slow and "out" ends slow.
            case "ease_in": return Math.Sqrt(u);                                   // quadratic: u = t^2
            case "ease_out": return 1 - Math.Sqrt(Math.Max(0, 1 - u));
            case "ease_in_out": return u < 0.5 ? Math.Sqrt(u / 2) : 1 - Math.Sqrt((1 - u) / 2);
            case "sine_in": return 2 / Math.PI * Math.Acos(1 - u);                 // u = 1 - cos(pi t / 2)
            case "sine_out": return 2 / Math.PI * Math.Asin(u);                    // u = sin(pi t / 2)
            case "sine_in_out": return Math.Acos(1 - 2 * u) / Math.PI;             // u = (1 - cos(pi t)) / 2
            case "cubic_in": return Math.Cbrt(u);
            case "cubic_out": return 1 - Math.Cbrt(1 - u);
            case "cubic_in_out": return u < 0.5 ? 0.5 * Math.Cbrt(2 * u) : 1 - 0.5 * Math.Cbrt(2 * (1 - u));
            default: return u;
        }
    }

    static double Bez1(double p0, double p1, double p2, double p3, double s)
    {
        s = Math.Clamp(s, 0, 1); double o = 1 - s;
        return o * o * o * p0 + 3 * o * o * s * p1 + 3 * o * s * s * p2 + s * s * s * p3;
    }

    static double SForProgress(double[] c1, double[] c2, double y)
    {
        double lo = 0, hi = 1;
        for (int i = 0; i < 48; i++) { double m = 0.5 * (lo + hi); if (Bez1(0, c1[1], c2[1], 1, m) < y) lo = m; else hi = m; }
        return 0.5 * (lo + hi);
    }

    /// <summary>The span's custom curve (c1, c2 in the unit square: x = time, y = progress).</summary>
    public (double[] c1, double[] c2) CustomCurve(int i)
    {
        var w = i >= 0 && i < Waypoints.Count ? Waypoints[i] : null;
        var c1 = Arr(w?.TransC1); var c2 = Arr(w?.TransC2);
        return (c1 is { Length: >= 2 } ? c1 : (double[])LinearC1.Clone(), c2 is { Length: >= 2 } ? c2 : (double[])LinearC2.Clone());
    }

    /// <summary>Span i's transition profile: null (files before profiles had "auto") is auto.</summary>
    public string TransitionOf(int i) => i >= 0 && i < Waypoints.Count && !string.IsNullOrEmpty(Waypoints[i].Transition) && Waypoints[i].Transition != "uniform" ? Waypoints[i].Transition : "auto";

    /// <summary>Time fraction of each sample of span i (not manual): auto ramps, linear even spacing, eases, custom curve; then hand-set fractions (Smooth).</summary>
    double[] SpanFracs(int i, Segment s)
    {
        int n = s.Samples.Count;
        var f = new double[n];
        string mode = TransitionOf(i);
        Func<double, double> auto = null;
        if (mode is "auto" or "speed" && ShapeOf(i) is SpanShape sh && sh.Exact) auto = TrapezoidInverse(sh.A, sh.D, sh.V0, sh.V1);
        for (int k = 0; k < n; k++)
        {
            double u = s.Samples[k].U;
            if (mode == "custom")
            {
                var (c1, c2) = CustomCurve(i);
                f[k] = Math.Clamp(Bez1(0, c1[0], c2[0], 1, SForProgress(c1, c2, u)), 0, 1);
            }
            else if (mode is "auto" or "speed") f[k] = auto?.Invoke(u) ?? u;
            else if (mode == "linear") f[k] = k / (n - 1.0);
            else f[k] = EaseFrac(mode, u);
        }
        f[0] = 0; f[^1] = 1;
        // hand-set frames (sample drags, Smooth)
        var locks = Waypoints[i].SampleLocks;
        if (locks.Count > 0)
            for (int k = 1; k < n - 1; k++)
                foreach (var (lu, lf) in locks) if (Math.Abs(lu - s.Samples[k].U) < 1e-4) { f[k] = lf; break; }
        // strictly increasing
        const double eps = 1e-4;
        for (int k = 1; k < n - 1; k++) f[k] = Math.Max(f[k], f[k - 1] + eps);
        for (int k = n - 2; k >= 1; k--) f[k] = Math.Min(f[k], f[k + 1] - eps);
        return f;
    }

    /// <summary>Sample times again (no IK) and the speed check: after a transition, a sample drag, a Smooth.</summary>
    public void Retime()
    {
        AssignSampleTimes();
        EvaluateTiming();
        BakeGeneration++; Version++;
    }

    /// <summary>/api/transition: span idx's timing profile (timeline.set_transition). Clears hand-set frame times in it.</summary>
    public JsonObject SetTransition(int idx, string mode, double[] c1 = null, double[] c2 = null)
    {
        if (EditsLocked) return new JsonObject { ["ok"] = false, ["error"] = "locked during playback" };
        if (idx < 0 || idx >= Waypoints.Count - 1) return new JsonObject { ["ok"] = false, ["error"] = "no span after that keyframe" };
        mode = string.IsNullOrEmpty(mode) ? "auto" : mode;
        if (!TransitionModes.Contains(mode)) return new JsonObject { ["ok"] = false, ["error"] = "unknown transition " + mode };
        PushHistory();
        var w = Waypoints[idx];
        if (mode == "custom")
        {
            var (o1, o2) = CustomCurve(idx);
            c1 = (c1 ?? o1).Take(2).Select(v => Math.Clamp(v, 0, 1)).ToArray();
            c2 = (c2 ?? o2).Take(2).Select(v => Math.Clamp(v, 0, 1)).ToArray();
            if (c2[0] < c1[0]) (c1[0], c2[0]) = (c2[0], c1[0]);
            w.TransC1 = new JsonArray(c1[0], c1[1]); w.TransC2 = new JsonArray(c2[0], c2[1]);
        }
        bool toManual = mode == "manual" && TransitionOf(idx) != "manual";
        if (mode == "speed" && (w.SpeedA == null || w.SpeedD == null) && ShapeOf(idx) is SpanShape cur) { w.SpeedA = Math.Round(cur.A, 4); w.SpeedD = Math.Round(cur.D, 4); }
        w.Transition = mode == "auto" ? null : mode;
        w.SampleLocks.Clear();
        if (toManual)
        {
            // keep every frame where it is now
            SyncSegmentCount();
            w.ManualTimes = idx < Segments.Count ? Segments[idx].Samples.Skip(1).SkipLast(1).Where(x => x.T != null).Select(x => (x.U, x.T.Value)).ToList() : new();
        }
        else if (mode != "manual") w.ManualTimes.Clear();
        Retime();
        return new JsonObject { ["ok"] = true, ["index"] = idx, ["mode"] = mode };
    }

    /// <summary>/api/sample_time: interior frames of manual spans moved on the timeline ({seg, index, t}); each stays 10 ms inside its neighbours.</summary>
    public JsonArray SetSampleTimes(IEnumerable<(int seg, int k, double t)> moves)
    {
        var applied = new JsonArray();
        if (EditsLocked) return applied;
        var list = moves.Where(m => m.seg >= 0 && m.seg < Segments.Count && m.k > 0 && m.k < Segments[m.seg].Samples.Count - 1 && TransitionOf(m.seg) == "manual").OrderBy(m => m.seg).ThenBy(m => m.k).ToList();
        if (list.Count == 0) return applied;
        PushHistory();
        foreach (var (si, k, t0) in list) Segments[si].Samples[k].T = t0;
        foreach (var (si, k, _) in list)
        {
            var sms = Segments[si].Samples; var sm = sms[k];
            double prev = sms[k - 1].T ?? 0, next = sms[k + 1].T ?? prev, lo = prev + 0.01, hi = next - 0.01;
            double t = hi < lo ? 0.5 * (prev + next) : Math.Clamp(sm.T ?? prev, lo, hi);
            t = Math.Max(0, Math.Round(t / 0.01) * 0.01);
            sm.T = t;
            var held = Waypoints[si].ManualTimes;
            held.RemoveAll(x => Math.Abs(x.u - sm.U) < 1e-4);
            held.Add((sm.U, t));
            applied.Add(new JsonObject { ["seg"] = si, ["index"] = k, ["t"] = t });
        }
        Retime();
        return applied;
    }

    void LockFrame(int seg, double u, double f)
    {
        var locks = Waypoints[seg].SampleLocks;
        locks.RemoveAll(l => Math.Abs(l.u - u) < 1e-4);
        locks.Add((u, Math.Clamp(f, 0, 1)));
    }

    /// <summary>/api/force_fk: span idx moves in joint space (only its two keyframes are solved).</summary>
    public JsonObject ToggleForceFk(int idx)
    {
        int n = Waypoints.Count;
        if (n < 2 || idx < 0 || EditsLocked) return new JsonObject { ["ok"] = false, ["force_fk"] = false, ["index"] = idx };
        if (idx >= n - 1) idx = n - 2;
        PushHistory();
        Waypoints[idx].ForceFk = !Waypoints[idx].ForceFk;
        SyncSegmentCount();
        Segments[idx] = new Segment();
        BakeGeneration++; Version++;
        Log.Info($"force FK {(Waypoints[idx].ForceFk ? "on" : "off")} on span {idx}");
        return new JsonObject { ["ok"] = true, ["force_fk"] = Waypoints[idx].ForceFk, ["index"] = idx };
    }

    /// <summary>Span i with Force FK: IK at the two keyframes only, joints straight between them (path_bake._solve_force_fk_segment).</summary>
    Segment BakeForceFk(int i)
    {
        var a = Waypoints[i]; var b = Waypoints[i + 1];
        var seg = new Segment
        {
            Sig = SegSig(i),
            Samples = new List<Sample> { new() { Pos = a.Pos, Wxyz = a.Wxyz, U = 0 }, new() { Pos = b.Pos, Wxyz = b.Wxyz, U = 1 } },
        };
        double[] Solve(Waypoint w, params double[][] seeds)
        {
            if (w.Q != null && !w.QDirty) return w.Q;
            foreach (var s in seeds.Where(x => x != null))
                if (Kin.IkBest(EeFromCursor(w.Pos, w.Wxyz), s) is double[] q) return Kin.UnwrapToward(q, s);
            return null;
        }
        var prev = i > 0 ? Segments[i - 1].Samples.LastOrDefault()?.Q : null;
        var qa = Solve(a, prev, SimQ);
        if (qa == null) { seg.Status = "fail"; seg.Error = $"span {i}: no IK at keyframe {i} (Force FK)"; return seg; }
        var qb = Solve(b, qa, Kin.Clamp(new double[Kin.Dof]), SimQ);
        if (qb == null) { seg.Status = "fail"; seg.Error = $"span {i}: no IK at keyframe {i + 1} (Force FK)"; return seg; }
        a.Q = MathX.Copy(qa); a.QDirty = false; b.Q = MathX.Copy(qb); b.QDirty = false;
        seg.Samples[0].Q = MathX.Copy(qa); seg.Samples[1].Q = MathX.Copy(qb);
        seg.JointSpace = true;
        seg.Status = "ok";
        return seg;
    }

    static bool PosesEqual(Waypoint a, Waypoint b) => (a.Pos - b.Pos).Length < 1e-4 && a.Wxyz.AngleTo(b.Wxyz) < 2e-3;

    /// <summary>/api/merge: two consecutive keyframes at one pose become one; later keyframes move back by the gap.</summary>
    public JsonObject MergeKeyframes(int i, int j)
    {
        if (i > j) (i, j) = (j, i);
        if (EditsLocked) return new JsonObject { ["ok"] = false, ["error"] = "locked during playback" };
        if (j != i + 1 || i < 0 || j >= Waypoints.Count) return new JsonObject { ["ok"] = false, ["error"] = "select two consecutive keyframes" };
        if (!PosesEqual(Waypoints[i], Waypoints[j])) return new JsonObject { ["ok"] = false, ["error"] = "poses differ" };
        PushHistory();
        double gap = (Waypoints[j].T ?? 0) - (Waypoints[i].T ?? 0);
        var outCtrl = Waypoints[j].OutCtrl;
        Waypoints[i].OutCtrl = outCtrl;
        Waypoints[i].Transition = Waypoints[j].Transition; Waypoints[i].TransC1 = Waypoints[j].TransC1; Waypoints[i].TransC2 = Waypoints[j].TransC2;
        Waypoints[i].ForceFk = Waypoints[j].ForceFk; Waypoints[i].SampleLocks = Waypoints[j].SampleLocks;
        Waypoints[i].SpeedA = Waypoints[j].SpeedA; Waypoints[i].SpeedD = Waypoints[j].SpeedD; Waypoints[i].LookBlend = Waypoints[j].LookBlend; Waypoints[i].ManualTimes = Waypoints[j].ManualTimes;
        Waypoints.RemoveAt(j);
        NormalizePauseHandles();
        if (gap > 1e-6)
            for (int k = i + 1; k < Waypoints.Count; k++)
                if (Waypoints[k].T is double tk) Waypoints[k].T = Math.Max(0, Math.Round((tk - gap) / 0.01) * 0.01);
        DeselectAll(); SelKind = "waypoint"; SelectedIdx = i; SelectedWpIdxs = new List<int> { i };
        InvalidateFrom(Math.Max(0, i - 1));
        Version++;
        return new JsonObject { ["ok"] = true, ["index"] = i, ["gap"] = gap };
    }

    /// <summary>Saved paths act "unwrap": the clip's keyframes become ordinary, editable keyframes.</summary>
    public int UnwrapClip(string clipId)
    {
        if (string.IsNullOrEmpty(clipId)) return 0;
        int n = 0;
        foreach (var w in Waypoints.Where(w => w.ClipId == clipId)) { w.ClipId = null; w.ClipName = null; w.ClipPath = null; w.ClipLocked = false; w.ClipHead = false; n++; }
        if (n > 0) { PushHistory(); Version++; }
        return n;
    }

    // ------------------------------------------------------------ keyframe Smooth
    static double Interp(double x, IList<double> xs, IList<double> ys)
    {
        if (x <= xs[0]) return ys[0];
        if (x >= xs[^1]) return ys[^1];
        int j = 0, hi = xs.Count - 1;
        while (hi - j > 1) { int m = (j + hi) / 2; if (xs[m] <= x) j = m; else hi = m; }
        double d = xs[j + 1] - xs[j];
        return d < 1e-12 ? ys[j] : ys[j] + (ys[j + 1] - ys[j]) * (x - xs[j]) / d;
    }

    static int SearchSorted(double[] a, double v, bool right)
    {
        int lo = 0, hi = a.Length;
        while (lo < hi) { int m = (lo + hi) / 2; if (right ? a[m] <= v : a[m] < v) lo = m + 1; else hi = m; }
        return lo;
    }

    static double SmootherInt(double u) { u = Math.Clamp(u, 0, 1); return u * u * u * u * (u * (u - 3) + 2.5); }

    /// <summary>timeline._smooth_side: new distance-vs-time for one span, the speed ramped to vK at the keyframe.</summary>
    static Func<double, double> SmoothSide(double[] T, double[] S, double tFar, double tk, double r, double vK, int side, out double lo, out double hi)
    {
        double l = side < 0 ? tFar : tk, h = side < 0 ? tk : tFar; lo = l; hi = h;
        double span = h - l; r = Math.Min(r, span);
        int j = Math.Clamp(SearchSorted(T, tk, side > 0) - 1, 0, T.Length - 2);
        double vEdge = (S[j + 1] - S[j]) / Math.Max(1e-9, T[j + 1] - T[j]), dv = vK - vEdge;
        double RampInt(double t)
        {
            if (side < 0) return t > tk - r ? dv * r * SmootherInt((t - (tk - r)) / r) : 0;
            return t > tk ? dv * (Math.Min(t, tk + r) - tk - r * SmootherInt(Math.Clamp((t - tk) / r, 0, 1))) : 0;
        }
        double E = RampInt(h);
        double BumpInt(double t) { double u = Math.Clamp((t - l) / span, 0, 1); return u * u * u * (10 - 15 * u + 6 * u * u); }
        return t => Interp(t, T, S) + RampInt(t) - E * BumpInt(t);
    }

    /// <summary>/api/smooth_key: preview (apply false) or set the frame times around keyframe idx (timeline.smooth_keyframe).</summary>
    public JsonObject SmoothKeyframe(int idx, double range, double strength, double? grid, bool apply, bool joints = true)
    {
        if (joints)
        {
            // the dialog / block works from the frames as the profiles place them, without this keyframe's own Smooth
            _smoothSkip = idx;
            try { AssignSampleTimes(); } finally { _smoothSkip = null; }
            try { return SmoothCore(idx, range, strength, grid, apply, true); }
            finally { if (!apply) AssignSampleTimes(); }
        }
        return SmoothCore(idx, range, strength, grid, apply, false);
    }

    JsonObject SmoothCore(int idx, double range, double strength, double? grid, bool apply, bool joints)
    {
        strength = Math.Clamp(strength, 0, 1);
        double step = 0.001;
        if (grid is double g && g > 0) { step = Math.Max(0.001, g); range = Math.Max(step, Math.Round(range / step) * step); }
        if (idx <= 0 || idx >= Waypoints.Count - 1 || idx >= Segments.Count) return new JsonObject { ["ok"] = false, ["error"] = "pick a keyframe between two others" };
        var left = Segments[idx - 1]; var right = Segments[idx];
        foreach (var sg in new[] { left, right })
        {
            if (sg.Status != "ok" || sg.Samples.Count < 2 || sg.Samples.Any(x => x.T == null)) return new JsonObject { ["ok"] = false, ["error"] = "bake the spans either side first" };
        }
        if (PosesEqual(Waypoints[idx - 1], Waypoints[idx]) || PosesEqual(Waypoints[idx], Waypoints[idx + 1]))
            return new JsonObject { ["ok"] = false, ["error"] = "a pause next to the keyframe: nothing to smooth" };
        if (TransitionOf(idx - 1) == "manual" || TransitionOf(idx) == "manual")
            return new JsonObject { ["ok"] = false, ["error"] = "a Manual span next to the keyframe: its frames are placed by hand" };
        var rows = new List<(double t, double s, int seg, int k)>(); double acc = 0; Vec3? prevP = null;
        foreach (var (si, sg) in new[] { (idx - 1, left), (idx, right) })
            for (int k = 0; k < sg.Samples.Count; k++)
            {
                if (si == idx && k == 0) continue;
                var p = sg.Samples[k].Pos;
                if (prevP is Vec3 pp) acc += (p - pp).Length;
                prevP = p;
                rows.Add((sg.Samples[k].T.Value, acc, si, k));
            }
        var T = rows.Select(r => r.t).ToArray(); var S = rows.Select(r => r.s).ToArray();
        for (int k = 1; k < T.Length; k++) if (T[k] <= T[k - 1] || S[k] < S[k - 1]) return new JsonObject { ["ok"] = false, ["error"] = "sample times out of order: bake again" };
        double tk = Waypoints[idx].T ?? 0, lo = left.Samples[0].T.Value, hi = right.Samples[^1].T.Value;
        double r = Math.Clamp(range, 0, SmoothRangeMax);
        if (r < 0.02 || tk - lo < 0.04 || hi - tk < 0.04) return new JsonObject { ["ok"] = false, ["error"] = "range too short" };
        int jl = Math.Clamp(SearchSorted(T, tk, false) - 1, 0, T.Length - 2), jr = Math.Clamp(SearchSorted(T, tk, true) - 1, 0, T.Length - 2);
        double vl = (S[jl + 1] - S[jl]) / Math.Max(1e-9, T[jl + 1] - T[jl]), vr = (S[jr + 1] - S[jr]) / Math.Max(1e-9, T[jr + 1] - T[jr]);
        double vMid = 0.5 * (vl + vr);
        var fl = SmoothSide(T, S, lo, tk, r, vl + strength * (vMid - vl), -1, out var al, out var bl);
        var fr = SmoothSide(T, S, hi, tk, r, vr + strength * (vMid - vr), +1, out var ar, out var br);
        bool retime = true;
        var curves = new Dictionary<int, (double[] g, double[] sg)>();
        foreach (var (side, f, a, b) in new[] { (-1, fl, al, bl), (1, fr, ar, br) })
        {
            var gg = Enumerable.Range(0, 800).Select(k => a + (b - a) * k / 799.0).ToArray();
            var sg = gg.Select(f).ToArray();
            for (int k = 1; k < sg.Length; k++) if (sg[k] <= sg[k - 1]) retime = false;
            for (int k = 1; k < sg.Length; k++) sg[k] = Math.Max(sg[k], sg[k - 1]);
            curves[side] = (gg, sg);
        }
        var newT = (double[])T.Clone();
        for (int n = 0; n < rows.Count; n++)
        {
            var (_, s, si, k) = rows[n];
            if (k == 0 || k == Segments[si].Samples.Count - 1 || !retime) continue;
            var (gg, sg) = curves[si == idx - 1 ? -1 : 1];
            newT[n] = Math.Round(Interp(s, sg, gg) / step) * step;
        }
        for (int n = 1; n < newT.Length - 1; n++)
        {
            double a = newT[n - 1] + 0.002, b = newT[n + 1] - 0.002;
            if (!(a <= newT[n] && newT[n] <= b)) newT[n] = Math.Min(Math.Max(newT[n], a), Math.Max(a, b));
        }
        var moves = new JsonArray();
        for (int n = 0; n < rows.Count; n++)
            if (Math.Abs(newT[n] - rows[n].t) > 1e-6)
                moves.Add(new JsonObject { ["seg"] = rows[n].seg, ["index"] = rows[n].k, ["t0"] = Math.Round(rows[n].t, 4), ["t"] = Math.Round(newT[n], 4) });
        JsonArray Speeds(double[] ts) => new(Enumerable.Range(0, ts.Length - 1).Select(n =>
            (JsonNode)new JsonObject { ["t"] = Math.Round(0.5 * (ts[n] + ts[n + 1]), 4), ["v"] = Math.Round((S[n + 1] - S[n]) / Math.Max(1e-6, ts[n + 1] - ts[n]), 4) }).ToArray());
        var o = new JsonObject
        {
            ["ok"] = true, ["index"] = idx, ["t"] = tk, ["window"] = new JsonArray(Math.Round(Math.Max(lo, tk - r), 4), Math.Round(Math.Min(hi, tk + r), 4)),
            ["range"] = Math.Round(range, 4), ["strength"] = strength, ["moves"] = moves, ["speed_before"] = Speeds(T), ["speed_after"] = Speeds(newT),
        };
        if (joints) try { if (JointPreview(idx, r, strength) is JsonObject jp) foreach (var kv in jp) o[kv.Key] = kv.Value?.DeepClone(); }
        catch (Exception e) { Log.Info("smooth: joint preview failed " + e.Message); }
        if (apply)
        {
            if (EditsLocked) return new JsonObject { ["ok"] = false, ["error"] = "locked during playback" };
            PushHistory();
            Waypoints[idx].Smooth = strength > 0 ? new JsonObject { ["range"] = Math.Round(r, 4), ["strength"] = Math.Round(strength, 3) } : null;
            // kept as a setting of the keyframe: the frames are re-timed from it whenever the timeline changes
            Waypoints[idx - 1].SampleLocks.Clear(); Waypoints[idx].SampleLocks.Clear();
            Retime();
            Log.Info($"smooth keyframe {idx}: blend +/- {range:F2} s, strength {100 * strength:F0} %, {moves.Count} sample frames moved, keyframe joints move {Num(o["dev_deg"]) ?? 0:F2} deg");
        }
        o["applied"] = apply;
        return o;
    }

    /// <summary>[(waypoint, a, b, tk, strength)] of the keyframes with a Smooth blend (path_bake._blend_windows).</summary>
    List<(int i, double a, double b, double tk, double st)> BlendWindows(int? only = null, JsonObject over = null)
    {
        var o = new List<(int, double, double, double, double)>();
        if (!SmoothBlocks && only == null) return o;   // Smooth blocks off: no keyframe is smoothed, joints included
        for (int i = 1; i < Waypoints.Count - 1; i++)
        {
            if (only is int oi && oi != i) continue;
            if (only == null && (TransitionOf(i - 1) == "manual" || TransitionOf(i) == "manual")) continue;
            var sm = (i == only && over != null ? over : Waypoints[i].Smooth) as JsonObject;
            if (sm == null) continue;
            double r = Num(sm["range"]) ?? 0, st = Num(sm["strength"]) ?? 1;
            if (r <= 0 || st <= 0) continue;
            if (PosesEqual(Waypoints[i - 1], Waypoints[i]) || PosesEqual(Waypoints[i], Waypoints[i + 1])) continue;
            double tp = Waypoints[i - 1].T ?? 0, tk = Waypoints[i].T ?? 0, tn = Waypoints[i + 1].T ?? tk;
            double rl = Math.Min(r, 0.5 * (tk - tp)), rr = Math.Min(r, 0.5 * (tn - tk));
            if (rl < 0.02 || rr < 0.02) continue;
            o.Add((i, tk - rl, tk + rr, tk, Math.Min(1, st)));
        }
        return o;
    }

    static double[] Quintic(double q0, double v0, double a0, double q1, double v1, double a1, double h, double tau)
    {
        double T = tau / h;
        double c0 = q0, c1 = v0 * h, c2 = 0.5 * a0 * h * h;
        double c3 = 10 * (q1 - q0) - (6 * v0 + 4 * v1) * h - (1.5 * a0 - 0.5 * a1) * h * h;
        double c4 = -15 * (q1 - q0) + (8 * v0 + 7 * v1) * h + (1.5 * a0 - a1) * h * h;
        double c5 = 6 * (q1 - q0) - 3 * (v0 + v1) * h - 0.5 * (a0 - a1) * h * h;
        return new[] { c0 + T * (c1 + T * (c2 + T * (c3 + T * (c4 + T * c5)))) };
    }

    /// <summary>The execution samples with the keyframe blends applied (path_bake._apply_blends): over each window a quintic
    /// per joint matching position, speed and acceleration at both edges, mixed with the original by strength.</summary>
    List<(double t, double[] q, Vec3 pos, Quat wxyz)> ApplyBlends(List<(double t, double[] q, Vec3 pos, Quat wxyz)> recs,
        List<(int i, double a, double b, double tk, double st)> windows, List<JsonObject> report = null)
    {
        if (windows.Count == 0 || recs.Count < 4) return recs;
        var keep = new List<(double t, double[] q, Vec3 pos, Quat wxyz)>();
        foreach (var r in recs) if (keep.Count == 0 || r.t > keep[^1].t + 1e-6) keep.Add(r);
        if (keep.Count < 4) return recs;
        var sp = new CubicSpline(keep.Select(r => r.t).ToList(), keep.Select(r => r.q.Take(6).ToArray()).ToList());
        var outp = new List<(double t, double[] q, Vec3 pos, Quat wxyz)>(recs);
        foreach (var (i, a, b, tk, st) in windows)
        {
            if (a <= keep[0].t || b >= keep[^1].t) continue;
            double[] q0 = sp.At(a), v0 = sp.At(a, 1), a0 = sp.At(a, 2), q1 = sp.At(b), v1 = sp.At(b, 1), a1 = sp.At(b, 2);
            double h = b - a; int dof = q0.Length;
            var add = new List<(double, double[], Vec3, Quat)>(); double dev = 0, bestD = 1e9, maxDev = 0;
            for (double t = a + BlendDt; t < b - 1e-9; t += BlendDt)
            {
                var orig = sp.At(t); var nq = new double[dof];
                for (int j = 0; j < dof; j++) nq[j] = (1 - st) * orig[j] + st * Quintic(q0[j], v0[j], a0[j], q1[j], v1[j], a1[j], h, t - a)[0];
                var ee = CursorFromEe(Kin.Fk(nq));
                add.Add((t, nq, ee.P, ee.Q));
                maxDev = Math.Max(maxDev, Enumerable.Range(0, dof).Max(j => Math.Abs(nq[j] - orig[j])) / MathX.Deg);
                if (Math.Abs(t - tk) < bestD) { bestD = Math.Abs(t - tk); dev = Enumerable.Range(0, dof).Max(j => Math.Abs(nq[j] - orig[j])) / MathX.Deg; }
            }
            // a blend that throws the joints far from the path (spline overshoot on uneven frames) is left out
            if (maxDev > 45 || add.Any(x => !Kin.WithinLimits(x.Item2) || x.Item2.Any(v => !double.IsFinite(v))))
            {
                Log.Info($"smooth keyframe {i}: joint blend left out (it would move the joints {maxDev:F0} deg off the path)");
                continue;
            }
            outp.RemoveAll(r => a < r.t && r.t < b);
            outp.AddRange(add);
            report?.Add(new JsonObject { ["index"] = i, ["window"] = new JsonArray(Math.Round(a, 3), Math.Round(b, 3)), ["dev_deg"] = Math.Round(dev, 2) });
        }
        outp.Sort((x, y) => x.t.CompareTo(y.t));
        return outp;
    }

    /// <summary>How far each keyframe's blend moves its joints (path_bake.blend_report).</summary>
    public JsonArray BlendReport()
    {
        var rep = new List<JsonObject>();
        try { ApplyBlends(ExecSamplesUnblended(), BlendWindows(), rep); } catch (Exception e) { Log.Info("blend report failed: " + e.Message); }
        return new JsonArray(rep.Select(r => (JsonNode)r).ToArray());
    }

    /// <summary>timeline._joint_preview: the joint whose motion changes most, its speed without / with this keyframe's blend.</summary>
    JsonObject JointPreview(int idx, double range, double strength)
    {
        double tLo = (Waypoints[Math.Max(0, idx - 1)].T ?? 0) - 0.5, tHi = (Waypoints[Math.Min(Waypoints.Count - 1, idx + 1)].T ?? 0) + 0.5;
        var bas = ExecSamplesUnblended().Where(r => tLo <= r.t && r.t <= tHi).ToList();
        var before = ApplyBlends(bas, BlendWindows().Where(w => w.i != idx).ToList());
        var mine = BlendWindows(idx, new JsonObject { ["range"] = range, ["strength"] = strength });
        if (mine.Count == 0) return null;
        var rep = new List<JsonObject>();
        var after = ApplyBlends(before, mine, rep);
        var (_, a, b, _, _) = mine[0];
        double pad = Math.Max(0.15, 0.25 * (b - a));
        (double[] t, double[][] v) Series(List<(double t, double[] q, Vec3 pos, Quat wxyz)> recs)
        {
            var r = recs.Where(x => x.t >= a - pad && x.t <= b + pad).ToList();
            if (r.Count < 3) return (Array.Empty<double>(), Array.Empty<double[]>());
            var t = new double[r.Count - 1]; var v = new double[r.Count - 1][];
            for (int k = 0; k + 1 < r.Count; k++)
            {
                double dt = Math.Max(1e-6, r[k + 1].t - r[k].t);
                t[k] = 0.5 * (r[k].t + r[k + 1].t);
                v[k] = Enumerable.Range(0, 6).Select(j => (r[k + 1].q[j] - r[k].q[j]) / MathX.Deg / dt).ToArray();
            }
            return (t, v);
        }
        var (tb, vb) = Series(before); var (ta, va) = Series(after);
        if (vb.Length < 2 || va.Length < 2) return null;
        double MaxAcc(double[][] v, int j) { double m = 0; for (int k = 1; k < v.Length; k++) m = Math.Max(m, Math.Abs(v[k][j] - v[k - 1][j])); return m; }
        int jBest = Enumerable.Range(0, 6).OrderByDescending(j => MaxAcc(vb, j) - MaxAcc(va, j)).First();
        JsonArray Pts(double[] t, double[][] v) { int st = Math.Max(1, t.Length / 120); var o = new JsonArray(); for (int k = 0; k < t.Length; k += st) o.Add(new JsonObject { ["t"] = Math.Round(t[k], 3), ["v"] = Math.Round(v[k][jBest], 2) }); return o; }
        return new JsonObject
        {
            ["joint"] = $"J{jBest + 1}", ["joint_before"] = Pts(tb, vb), ["joint_after"] = Pts(ta, va),
            ["dev_deg"] = rep.Count > 0 ? rep[0]["dev_deg"]?.DeepClone() : 0.0, ["window"] = new JsonArray(Math.Round(a, 4), Math.Round(b, 4)),
        };
    }
}
