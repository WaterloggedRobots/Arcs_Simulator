using System.Text.Json.Nodes;
using ArcsSim.MathUtil;
using ArcsSim.Path;

namespace ArcsSim.Runtime;

/// <summary>
/// Dense IK (settings.json dense_ik, path_bake.run_dense_pass): after a bake, the arm's joints every
/// 10 ms along each moving span, solved to the precise tolerance and seeded from the baked joints there,
/// so Simulate, the upload and the export don't join samples ~0.1 s apart. Position follows one C1 curve
/// through every baked frame of a run of spans (no corner at waypoints), rotation slerps between frames.
/// A point that won't solve, or lands more than 3° from its seed, is skipped; a span keeping less than
/// half its points uses its baked samples. Kept per span with a signature of its samples, so only spans
/// that changed are solved again.
/// </summary>
public sealed partial class Sim
{
    public bool DenseIk = true;
    public const double DenseDt = 0.01, DenseJumpDeg = 3.0, DenseMinKeep = 0.5;
    public string DenseNote = "";

    static string DenseSig(Segment s) =>
        s.Sig + "|" + string.Join(";", s.Samples.Select(x => $"{x.T:F5}:{(x.Q == null ? "-" : string.Join(",", x.Q.Select(v => v.ToString("F5"))))}"));

    bool DenseMoving(int i, Segment s)
    {
        if (s.Status != "ok" || s.Samples.Count < 2 || s.Samples.Any(x => x.T == null || x.Q == null)) return false;
        if (s.Samples[^1].T - s.Samples[0].T < 2 * DenseDt) return false;
        if (s.JointSpace || (i + 1 < Waypoints.Count && (Waypoints[i].ForceFk || Waypoints[i + 1].ForceFk))) return false;
        // a pause (both ends at one pose) needs no dense points
        var a = s.Samples[0]; var b = s.Samples[^1];
        double len = 0; for (int k = 1; k < s.Samples.Count; k++) len += (s.Samples[k].Pos - s.Samples[k - 1].Pos).Length;
        return len > 1e-5 || a.Wxyz.AngleTo(b.Wxyz) > 1e-4 || s.Samples.Any(x => x.Wxyz.AngleTo(a.Wxyz) > 1e-4);
    }

    /// <summary>Runs of consecutive baked moving spans (a pause, a Force FK span or an unbaked one ends a run).</summary>
    List<List<int>> DenseRuns()
    {
        var runs = new List<List<int>>(); var cur = new List<int>();
        for (int i = 0; i < Segments.Count; i++)
        {
            if (Segments[i].Status != "ok") break;
            if (!DenseMoving(i, Segments[i])) { if (cur.Count > 0) runs.Add(cur); cur = new(); continue; }
            if (cur.Count > 0 && Math.Abs(Segments[cur[^1]].Samples[^1].T.Value - Segments[i].Samples[0].T.Value) > 1e-6) { runs.Add(cur); cur = new(); }
            cur.Add(i);
        }
        if (cur.Count > 0) runs.Add(cur);
        return runs;
    }

    /// <summary>Dense IK for every run in which a span changed since its last pass.</summary>
    public JsonObject RunDensePass(bool force = false)
    {
        if (!DenseIk) { foreach (var s in Segments) { s.Dense = null; s.DenseSig = null; } DenseNote = ""; return new JsonObject { ["off"] = true }; }
        var sw = System.Diagnostics.Stopwatch.StartNew();
        var runs = DenseRuns();
        var inRun = runs.SelectMany(r => r).ToHashSet();
        for (int i = 0; i < Segments.Count; i++) if (!inRun.Contains(i)) { Segments[i].Dense = null; Segments[i].DenseSig = null; }
        int nPts = 0, nDrop = 0, nCached = 0, nSpans = 0;
        foreach (var run in runs)
        {
            // the run's frames: times, positions, rotations, joints (shared waypoint frames once)
            var ts = new List<double>(); var ps = new List<Vec3>(); var rs = new List<Quat>(); var qs = new List<double[]>();
            var idx = new Dictionary<int, int[]>();   // span -> run frame index of each of its samples
            foreach (var i in run)
            {
                var smp = Segments[i].Samples; var ix = new int[smp.Count];
                for (int k = 0; k < smp.Count; k++)
                {
                    var sm = smp[k];
                    if (ts.Count > 0 && sm.T.Value <= ts[^1] + 1e-6) { ix[k] = ts.Count - 1; continue; }
                    ts.Add(sm.T.Value); ps.Add(sm.Pos); rs.Add(sm.Wxyz);
                    qs.Add(qs.Count == 0 ? sm.Q : Kin.UnwrapToward(sm.Q, qs[^1], false));
                    ix[k] = ts.Count - 1;
                }
                idx[i] = ix;
            }
            if (ts.Count < 2) continue;
            // geometry and timing apart. Shape: a C1 curve through the frames over progress S (arc length, rotation
            // counted at 0.1 m per radian). Timing: the span's own transition profile evaluated at any point of the
            // span (SpanFracAt), not interpolated between frames: a ramp to rest is often one or two frames long, and
            // a curve through the frames' times sped up just before the slow-down.
            var S = new List<double> { 0 };
            for (int k = 1; k < ts.Count; k++)
            {
                double dp = (ps[k] - ps[k - 1]).Length, da = rs[k].AngleTo(rs[k - 1]) * 0.1;
                S.Add(S[^1] + Math.Max(1e-9, Math.Sqrt(dp * dp + da * da)));
            }
            double[] prev = null;
            foreach (var i in run)
            {
                var seg = Segments[i];
                var sig = DenseSig(seg);
                if (!force && seg.Dense != null && seg.DenseSig == sig) { nCached++; nSpans++; nPts += seg.Dense.Count; prev = seg.Dense[^1].q; continue; }
                double a = seg.Samples[0].T.Value, b = seg.Samples[^1].T.Value;
                int n = Math.Max(2, (int)Math.Round((b - a) / DenseDt) + 1);
                var got = new List<(double t, double[] q, Vec3 pos, Quat wxyz)>(); int dropped = 0;
                for (int k = 0; k < n; k++)
                {
                    double t = a + (b - a) * k / (n - 1);
                    var (j, u) = DenseFrameAt(i, seg, idx[i], (t - a) / Math.Max(1e-9, b - a));
                    if (j >= ts.Count - 1) { j = ts.Count - 2; u = 1; }
                    var p = Hermite(S, ps, j, u);
                    var w = Quat.Slerp(rs[j], rs[j + 1], u);
                    var seed = qs[j].Zip(qs[j + 1], (x, y) => x + (y - x) * u).ToArray();
                    var ee = EeFromCursor(p, w);
                    // tight tolerance: at 10 ms a slow move steps less than the bake's 0.5 mm, and the looser solve
                    // left the joints where they were until the error passed it, so slow parts moved in jerks
                    var q = Kin.Ik(ee, prev ?? seed, 2e-5, 2e-4, 100) ?? Kin.Ik(ee, prev ?? seed, 0.0005, 0.005, 60);
                    if (q != null)
                    {
                        q = Kin.UnwrapToward(q, seed, false);
                        if (MathX.MaxAbsDiff(q, seed) > DenseJumpDeg * MathX.Deg || !Kin.WithinLimits(q)) q = null;
                    }
                    if (q == null) { dropped++; continue; }
                    got.Add((t, q, p, w)); prev = q;
                }
                if (got.Count < Math.Max(2, DenseMinKeep * n))
                {
                    Log.Info($"dense IK span {i}: only {got.Count} / {n} points solved, using its baked samples");
                    seg.Dense = null; seg.DenseSig = null; seg.DenseTried = sig; nDrop += n - got.Count; continue;
                }
                seg.Dense = got; seg.DenseSig = sig;
                nSpans++; nPts += got.Count; nDrop += dropped;
            }
        }
        DenseNote = runs.Count == 0 ? "" : $"dense IK {nPts} points ({nDrop} dropped) in {sw.Elapsed.TotalSeconds:F1} s" + (nCached > 0 ? $", {nCached} span(s) unchanged" : "");
        if (DenseNote != "") Log.Info("bake: " + DenseNote);
        return new JsonObject { ["spans"] = nSpans, ["points"] = nPts, ["dropped"] = nDrop, ["cached"] = nCached, ["seconds"] = Math.Round(sw.Elapsed.TotalSeconds, 2) };
    }

    /// <summary>Where span i's tool is at time fraction f of the span: the run frame j before it and the fraction u
    /// towards frame j + 1. Uses the span's profile as a continuous curve (SpanFracAt) plus each frame's offset from
    /// it (Smooth, locked or hand-placed frames), so the frames are still met at their own times.</summary>
    (int j, double u) DenseFrameAt(int i, Segment seg, int[] ix, double f)
    {
        var sm = seg.Samples; int m = sm.Count;
        double t0 = sm[0].T.Value, span = Math.Max(1e-9, sm[^1].T.Value - t0);
        var off = new double[m];
        for (int k = 0; k < m; k++) off[k] = (sm[k].T.Value - t0) / span - SpanFracAt(i, sm[k].U, sm, k);
        double Ft(double uu)
        {
            int k = 0; while (k + 1 < m - 1 && sm[k + 1].U < uu) k++;
            double w = Math.Clamp((uu - sm[k].U) / Math.Max(1e-12, sm[k + 1].U - sm[k].U), 0, 1);
            return SpanFracAt(i, uu, sm, -1) + off[k] + (off[k + 1] - off[k]) * w;
        }
        double lo = 0, hi = 1;
        for (int it = 0; it < 40; it++) { double mid = 0.5 * (lo + hi); if (Ft(mid) < f) lo = mid; else hi = mid; }
        double uSpan = 0.5 * (lo + hi);
        int kk = 0; while (kk + 1 < m - 1 && sm[kk + 1].U < uSpan) kk++;
        double fr = Math.Clamp((uSpan - sm[kk].U) / Math.Max(1e-12, sm[kk + 1].U - sm[kk].U), 0, 1);
        if (ix[kk + 1] == ix[kk]) return (ix[kk], 0);
        return (ix[kk], fr);
    }

    /// <summary>SpanFracs for one point of span i at progress u: the time fraction the profile gives it. Linear and
    /// Manual spans follow their frames (k: the frame's index, -1 between frames).</summary>
    double SpanFracAt(int i, double u, List<Sample> sm, int k)
    {
        string mode = TransitionOf(i);
        if (mode is "auto" or "speed") return ShapeOf(i) is SpanShape sh && sh.Exact ? TrapezoidInverse(sh.A, sh.D, sh.V0, sh.V1)(u) : u;
        if (mode == "custom") { var (c1, c2) = CustomCurve(i); return Math.Clamp(Bez1(0, c1[0], c2[0], 1, SForProgress(c1, c2, u)), 0, 1); }
        if (mode is "linear" or "manual")
        {
            // frames evenly spaced in u (linear: and in time): the frames' own times, straight between them
            int m = sm.Count;
            if (k >= 0) return mode == "linear" ? k / (m - 1.0) : (sm[k].T.Value - sm[0].T.Value) / Math.Max(1e-9, sm[^1].T.Value - sm[0].T.Value);
            int j = 0; while (j + 1 < m - 1 && sm[j + 1].U < u) j++;
            double w = Math.Clamp((u - sm[j].U) / Math.Max(1e-12, sm[j + 1].U - sm[j].U), 0, 1);
            double fa = SpanFracAt(i, sm[j].U, sm, j), fb = SpanFracAt(i, sm[j + 1].U, sm, j + 1);
            return fa + (fb - fa) * w;
        }
        return EaseFrac(mode, u);
    }

    static int Seg(List<double> ts, double t)
    {
        int lo = 0, hi = ts.Count - 1;
        while (hi - lo > 1) { int m = (lo + hi) / 2; if (ts[m] <= t) lo = m; else hi = m; }
        return Math.Min(lo, ts.Count - 2);
    }

    /// <summary>Cubic Hermite between frames j and j+1 over the progress parameter S (≈ arc length), tangents from the
    /// neighbours (C1 through every frame), straight out of the run's first and last frames. Speed comes from S(t), not
    /// from here.</summary>
    static Vec3 Hermite(List<double> S, List<Vec3> ps, int j, double u)
    {
        double h = S[j + 1] - S[j];
        Vec3 Tan(int k)
        {
            if (k <= 0) return (ps[1] - ps[0]) * (1.0 / Math.Max(1e-12, S[1] - S[0]));
            if (k >= S.Count - 1) return (ps[k] - ps[k - 1]) * (1.0 / Math.Max(1e-12, S[k] - S[k - 1]));
            return (ps[k + 1] - ps[k - 1]) * (1.0 / Math.Max(1e-12, S[k + 1] - S[k - 1]));
        }
        var m0 = Tan(j) * h; var m1 = Tan(j + 1) * h;
        double u2 = u * u, u3 = u2 * u;
        return ps[j] * (2 * u3 - 3 * u2 + 1) + m0 * (u3 - 2 * u2 + u) + ps[j + 1] * (-2 * u3 + 3 * u2) + m1 * (u3 - u2);
    }

    /// <summary>Execution frames (Simulate, upload, export): baked frames with each current dense span's points in their place.</summary>
    /// <summary>What Simulate, Upload and Export run: the baked frames (dense where solved) with the keyframe blends (Smooth).</summary>
    public List<(double t, double[] q, Vec3 pos, Quat wxyz)> ExecSamples()
    {
        var recs = ExecSamplesUnblended();
        var win = BlendWindows();
        if (win.Count == 0) return recs;
        try { return ApplyBlends(recs, win); } catch (Exception e) { Log.Info("blend failed: " + e.Message); return recs; }
    }

    public List<(double t, double[] q, Vec3 pos, Quat wxyz)> ExecSamplesUnblended()
    {
        var recs = TimedSamples();
        if (DenseIk && DenseStale()) { try { RunDensePass(); } catch (Exception e) { Log.Error("dense IK", e); } }
        // every moving span runs as 10 ms points: its dense IK points, or else its baked frames' joints placed by the
        // span's timing profile (JointDense), never a curve through the frames' times (that sped up before a stop)
        var spans = new List<List<(double t, double[] q, Vec3 pos, Quat wxyz)>>();
        for (int i = 0; i < Segments.Count; i++)
        {
            var s = Segments[i];
            if (s.Status != "ok") break;
            if (DenseIk && s.Dense != null && s.DenseSig == DenseSig(s)) spans.Add(s.Dense);
            else if (DenseMoving(i, s)) { var jd = JointDense(i); if (jd != null) spans.Add(jd); }
        }
        if (spans.Count == 0) return recs;
        var o = recs.Where(r => !spans.Any(d => d[0].t - 1e-9 <= r.t && r.t <= d[^1].t + 1e-9)).ToList();
        foreach (var d in spans) o.AddRange(d);
        o.Sort((x, y) => x.t.CompareTo(y.t));
        var merged = new List<(double t, double[] q, Vec3 pos, Quat wxyz)>();
        foreach (var r in o)
        {
            if (merged.Count > 0 && Math.Abs(r.t - merged[^1].t) < 0.002) merged[^1] = r; else merged.Add(r);
        }
        for (int k = 1; k < merged.Count; k++) merged[k] = (merged[k].t, Kin.UnwrapToward(merged[k].q, merged[k - 1].q, false), merged[k].pos, merged[k].wxyz);
        return merged;
    }

    /// <summary>A moving span whose dense IK points are missing or out of date (frame times changed since: a transition,
    /// a keyframe move, a file opened). Spans whose last try failed aren't tried again until they change.</summary>
    bool DenseStale()
    {
        for (int i = 0; i < Segments.Count; i++)
        {
            var s = Segments[i];
            if (s.Status != "ok") break;
            if (!DenseMoving(i, s)) continue;
            var sig = DenseSig(s);
            if (s.Dense != null ? s.DenseSig != sig : s.DenseTried != sig) return true;
        }
        return false;
    }

    /// <summary>Span i without IK: every 10 ms, the baked frames' joints on a cubic through them (by frame, tangents
    /// across the neighbouring spans' frames), at the point the span's timing profile gives for that time.</summary>
    List<(double t, double[] q, Vec3 pos, Quat wxyz)> JointDense(int i)
    {
        var sm = Segments[i].Samples; int m = sm.Count;
        if (m < 2 || sm.Any(x => x.Q == null || x.T == null)) return null;
        double a = sm[0].T.Value, b = sm[^1].T.Value;
        if (b - a < 2 * DenseDt) return null;
        var qs = new List<double[]> { sm[0].Q };
        for (int k = 1; k < m; k++) qs.Add(Kin.UnwrapToward(sm[k].Q, qs[^1], false));
        double[] Nb(int si, int k) => si >= 0 && si < Segments.Count && Segments[si].Status == "ok" && Segments[si].Samples.Count > 2 && Segments[si].Samples[k < 0 ? ^2 : 1].Q is double[] q ? q : null;
        var before = i > 0 && DenseMoving(i - 1, Segments[i - 1]) ? Nb(i - 1, -1) : null;
        var after = i + 1 < Segments.Count && DenseMoving(i + 1, Segments[i + 1]) ? Nb(i + 1, 1) : null;
        double[] Tan(int k)
        {
            double[] lo = k > 0 ? qs[k - 1] : before != null ? Kin.UnwrapToward(before, qs[0], false) : null;
            double[] hi = k < m - 1 ? qs[k + 1] : after != null ? Kin.UnwrapToward(after, qs[^1], false) : null;
            if (lo == null && hi == null) return new double[qs[k].Length];
            if (lo == null) return hi.Zip(qs[k], (x, y) => x - y).ToArray();
            if (hi == null) return qs[k].Zip(lo, (x, y) => x - y).ToArray();
            return hi.Zip(lo, (x, y) => (x - y) / 2).ToArray();
        }
        var tans = Enumerable.Range(0, m).Select(Tan).ToArray();
        var ix = Enumerable.Range(0, m).ToArray();
        int n = Math.Max(2, (int)Math.Round((b - a) / DenseDt) + 1);
        var o = new List<(double t, double[] q, Vec3 pos, Quat wxyz)>(n);
        for (int k = 0; k < n; k++)
        {
            double t = a + (b - a) * k / (n - 1);
            var (j, u) = DenseFrameAt(i, Segments[i], ix, (t - a) / Math.Max(1e-9, b - a));
            if (j >= m - 1) { j = m - 2; u = 1; }
            double u2 = u * u, u3 = u2 * u, h00 = 2 * u3 - 3 * u2 + 1, h10 = u3 - 2 * u2 + u, h01 = -2 * u3 + 3 * u2, h11 = u3 - u2;
            var q = new double[qs[j].Length];
            for (int d = 0; d < q.Length; d++) q[d] = h00 * qs[j][d] + h10 * tans[j][d] + h01 * qs[j + 1][d] + h11 * tans[j + 1][d];
            o.Add((t, q, Vec3.Lerp(sm[j].Pos, sm[j + 1].Pos, u), Quat.Slerp(sm[j].Wxyz, sm[j + 1].Wxyz, u)));
        }
        return o;
    }

    public JsonObject DenseStatus()
    {
        int spans = 0, pts = 0, stale = 0;
        foreach (var s in Segments)
            if (s.Dense != null) { if (s.DenseSig == DenseSig(s)) { spans++; pts += s.Dense.Count; } else stale++; }
        return new JsonObject { ["on"] = DenseIk, ["spans"] = spans, ["points"] = pts, ["stale"] = stale, ["note"] = DenseNote };
    }
}
