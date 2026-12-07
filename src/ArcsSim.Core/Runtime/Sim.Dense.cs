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
        if (i + 1 < Waypoints.Count && (Waypoints[i].ForceFk || Waypoints[i + 1].ForceFk)) return false;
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
            foreach (var i in run)
                foreach (var sm in Segments[i].Samples)
                {
                    if (ts.Count > 0 && sm.T.Value <= ts[^1] + 1e-6) continue;
                    ts.Add(sm.T.Value); ps.Add(sm.Pos); rs.Add(sm.Wxyz);
                    qs.Add(qs.Count == 0 ? sm.Q : Kin.UnwrapToward(sm.Q, qs[^1], false));
                }
            if (ts.Count < 2) continue;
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
                    int j = Seg(ts, t);
                    double u = (t - ts[j]) / Math.Max(1e-9, ts[j + 1] - ts[j]);
                    var p = Hermite(ts, ps, j, u);
                    var w = Quat.Slerp(rs[j], rs[j + 1], u);
                    var seed = qs[j].Zip(qs[j + 1], (x, y) => x + (y - x) * u).ToArray();
                    var ee = EeFromCursor(p, w);
                    var q = Kin.Ik(ee, prev ?? seed, 0.0005, 0.005, 60);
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
                    seg.Dense = null; seg.DenseSig = null; nDrop += n - got.Count; continue;
                }
                seg.Dense = got; seg.DenseSig = sig;
                nSpans++; nPts += got.Count; nDrop += dropped;
            }
        }
        DenseNote = runs.Count == 0 ? "" : $"dense IK {nPts} points ({nDrop} dropped) in {sw.Elapsed.TotalSeconds:F1} s" + (nCached > 0 ? $", {nCached} span(s) unchanged" : "");
        if (DenseNote != "") Log.Info("bake: " + DenseNote);
        return new JsonObject { ["spans"] = nSpans, ["points"] = nPts, ["dropped"] = nDrop, ["cached"] = nCached, ["seconds"] = Math.Round(sw.Elapsed.TotalSeconds, 2) };
    }

    static int Seg(List<double> ts, double t)
    {
        int lo = 0, hi = ts.Count - 1;
        while (hi - lo > 1) { int m = (lo + hi) / 2; if (ts[m] <= t) lo = m; else hi = m; }
        return Math.Min(lo, ts.Count - 2);
    }

    /// <summary>Cubic Hermite between frames j and j+1, tangents from the neighbours (C1 through every frame), at rest at the run's ends.</summary>
    static Vec3 Hermite(List<double> ts, List<Vec3> ps, int j, double u)
    {
        double h = ts[j + 1] - ts[j];
        Vec3 Tan(int k)
        {
            if (k <= 0 || k >= ts.Count - 1) return new Vec3(0, 0, 0);
            return (ps[k + 1] - ps[k - 1]) * (1.0 / Math.Max(1e-9, ts[k + 1] - ts[k - 1]));
        }
        var m0 = Tan(j) * h; var m1 = Tan(j + 1) * h;
        // the run's first / last hop: keep the baked ease (rest there) but no overshoot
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
        if (!DenseIk) return recs;
        var spans = Segments.Where(s => s.Status == "ok" && s.Dense != null && s.DenseSig == DenseSig(s)).Select(s => s.Dense).ToList();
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

    public JsonObject DenseStatus()
    {
        int spans = 0, pts = 0, stale = 0;
        foreach (var s in Segments)
            if (s.Dense != null) { if (s.DenseSig == DenseSig(s)) { spans++; pts += s.Dense.Count; } else stale++; }
        return new JsonObject { ["on"] = DenseIk, ["spans"] = spans, ["points"] = pts, ["stale"] = stale, ["note"] = DenseNote };
    }
}
