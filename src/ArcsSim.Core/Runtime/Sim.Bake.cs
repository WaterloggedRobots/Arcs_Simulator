using System.Text.Json.Nodes;
using ArcsSim.MathUtil;
using ArcsSim.Path;

namespace ArcsSim.Runtime;

/// <summary>Port of path_bake.py (the core of it): spans -> samples -> IK -> times -> speed check.</summary>
public sealed partial class Sim
{
    public List<Segment> Segments = new();
    public bool AutoSample;
    public double Spacing = 0.05;
    public bool FlowTiming = true;
    public double EndDecelS = 0.5;
    public volatile bool Baking;
    public (int done, int total) BakeProgress;
    public string LastBakeError = "";
    public int BakeGeneration;

    // ---- invalidation ----
    public void InvalidateFrom(int idx)
    {
        SyncSegmentCount();
        for (int i = Math.Max(0, idx); i < Segments.Count; i++) Unbake(i);
        BakeGeneration++;
    }

    void SyncSegmentCount()
    {
        int n = Math.Max(0, Waypoints.Count - 1);
        while (Segments.Count < n) Segments.Add(new Segment());
        while (Segments.Count > n) Segments.RemoveAt(Segments.Count - 1);
    }

    void Unbake(int i)
    {
        var s = Segments[i];
        if (s.Sig != null && s.Sig == SegSig(i) && s.Status == "ok")
        {
            // same curve: keep the frames, re-time them
            s.Timing = "uncalc";
            return;
        }
        Segments[i] = new Segment { Samples = s.Samples.Select(x => { var c = x.Clone(); c.Q = null; return c; }).ToList() };
    }

    void InvalidateSpansAround(int idx)
    {
        SyncSegmentCount();
        for (int i = Math.Max(0, idx - 1); i <= Math.Min(Segments.Count - 1, idx); i++) Segments[i] = new Segment();
        BakeGeneration++;
    }

    /// <summary>After a keyframe time change: every span but manual ones spaces its frames again, then the speed check runs.</summary>
    public void InvalidateTiming()
    {
        SyncSegmentCount();
        foreach (var s in Segments) { s.Timing = "uncalc"; s.Hops.Clear(); }
        AssignSampleTimes();
        EvaluateTiming();
        BakeGeneration++;
    }

    public void ClearBake() { Segments.Clear(); SyncSegmentCount(); BakeGeneration++; Version++; }

    string SegSig(int i)
    {
        var a = Waypoints[i]; var b = Waypoints[i + 1];
        var (c1, c2) = Handles(i);
        return string.Join(",", new[] { a.Pos.X, a.Pos.Y, a.Pos.Z, b.Pos.X, b.Pos.Y, b.Pos.Z, a.Wxyz.W, a.Wxyz.X, a.Wxyz.Y, a.Wxyz.Z,
            b.Wxyz.W, b.Wxyz.X, b.Wxyz.Y, b.Wxyz.Z, c1.X, c1.Y, c1.Z, c2.X, c2.Y, c2.Z, Spacing, AutoSample ? 1 : 0, a.ForceFk ? 1 : 0 }.Select(v => v.ToString("F5"))) + LookSig(i) + JointsSig(a) + JointsSig(b);
    }

    /// <summary>Typed-in joints of a keyframe: part of its spans' signature (a whole turn on a joint is the same pose).</summary>
    static string JointsSig(Waypoint w) => w.JointsSet && w.Q != null ? "|q" + string.Join(",", w.Q.Select(v => v.ToString("F4"))) : "";

    /// <summary>A keyframe's typed-in joints, when they still put the flange on its pose (else null).</summary>
    double[] SetJoints(Waypoint w)
    {
        if (!w.JointsSet || w.QDirty || w.Q == null || w.Q.Length < Kin.Dof) return null;
        var ee = Kin.Fk(w.Q); var want = EeFromCursor(w.Pos, w.Wxyz);
        return (ee.P - want.P).Length < 0.002 && ee.Q.AngleTo(want.Q) < 0.01 ? w.Q : null;
    }

    (Vec3 c1, Vec3 c2) Handles(int i)
    {
        var a = Waypoints[i]; var b = Waypoints[i + 1];
        return (a.OutCtrl ?? a.Pos + (b.Pos - a.Pos) / 3.0, b.InCtrl ?? a.Pos + (b.Pos - a.Pos) * (2.0 / 3.0));
    }

    static Vec3 Bez(Vec3 p0, Vec3 c1, Vec3 c2, Vec3 p3, double s)
    {
        double m = 1 - s;
        return p0 * (m * m * m) + c1 * (3 * m * m * s) + c2 * (3 * m * s * s) + p3 * (s * s * s);
    }

    /// <summary>The span's curve as a dense polyline (path_bake._dense_cubic).</summary>
    public List<Vec3> CurvePoints(int i, int n = 80)
    {
        var a = Waypoints[i]; var b = Waypoints[i + 1]; var (c1, c2) = Handles(i);
        return Enumerable.Range(0, n + 1).Select(k => Bez(a.Pos, c1, c2, b.Pos, k / (double)n)).ToList();
    }

    /// <summary>Samples evenly spaced along the curve (arc length), rotation slerped by arc fraction.</summary>
    /// <summary>Frames the spacing asks for: one per spacing of travel and per ~10° of turn.</summary>
    int SpacingCount(int i)
    {
        var a = Waypoints[i]; var b = Waypoints[i + 1];
        var pts = CurvePoints(i, 200);
        double L = 0; for (int k = 1; k < pts.Count; k++) L += (pts[k] - pts[k - 1]).Length;
        return Math.Max(2, Math.Max((int)Math.Ceiling(L / Math.Max(Spacing, 1e-3)), (int)Math.Ceiling(a.Wxyz.AngleTo(b.Wxyz) / (10 * MathX.Deg))) + 1);
    }

    /// <summary>Auto Sample's fewest frames (path_bake._curvature_min_count): a straight span needs its two ends;
    /// a bend needs a frame per chord whose sagitta stays under eps (min(spacing / 2, 2 cm), at least 2 mm);
    /// a turn of the tool still gets a frame per 10°. Never more than the spacing count.</summary>
    int CurvatureMinCount(int i)
    {
        var pts = CurvePoints(i, 80);
        double sp = Math.Max(1e-4, Spacing), eps = Math.Max(0.002, Math.Min(0.5 * sp, 0.02));
        double L = 0; for (int k = 1; k < pts.Count; k++) L += (pts[k] - pts[k - 1]).Length;
        int cap = SpacingCount(i);
        double extra = 0;
        for (int k = 1; k < pts.Count - 1; k++)
        {
            var v0 = pts[k] - pts[k - 1]; var v1 = pts[k + 1] - pts[k];
            double l0 = v0.Length, l1 = v1.Length;
            if (l0 < 1e-9 || l1 < 1e-9) continue;
            double sinA = Math.Clamp(v0.Cross(v1).Length / (l0 * l1), 0, 1);
            if (sinA < 1e-6) continue;
            double ds = 0.5 * (l0 + l1), r = ds / Math.Max(sinA, 1e-6);
            if (r < 1e-4 || eps >= r) { extra += 1; continue; }
            double theta = 2 * Math.Acos(Math.Clamp(1 - eps / r, -1, 1));
            extra += ds / Math.Max(r * theta, 1e-4);
        }
        int nCurve = extra > 0.35 ? 2 + (int)Math.Ceiling(extra) : 2;
        int nTurn = (int)Math.Ceiling(Waypoints[i].Wxyz.AngleTo(Waypoints[i + 1].Wxyz) / (10 * MathX.Deg)) + 1;
        if (L < 0.5 * sp) nCurve = 2;
        return Math.Max(2, Math.Min(cap, Math.Max(nCurve, nTurn)));
    }

    List<Sample> BuildSamples(int i, int? count = null)
    {
        var a = Waypoints[i]; var b = Waypoints[i + 1];
        var pts = CurvePoints(i, 200);
        var cum = new double[pts.Count];
        for (int k = 1; k < pts.Count; k++) cum[k] = cum[k - 1] + (pts[k] - pts[k - 1]).Length;
        double L = cum[^1];
        int n = Math.Max(2, count ?? SpacingCount(i));
        var o = new List<Sample>(n);
        int j = 0;
        for (int k = 0; k < n; k++)
        {
            double u = k / (double)(n - 1);
            double target = u * L;
            while (j + 1 < cum.Length - 1 && cum[j + 1] < target) j++;
            double seg = cum[j + 1] - cum[j];
            double f = seg < 1e-12 ? 0 : (target - cum[j]) / seg;
            var p = L < 1e-9 ? a.Pos : Vec3.Lerp(pts[j], pts[j + 1], Math.Clamp(f, 0, 1));
            o.Add(new Sample { Pos = p, Wxyz = Quat.Slerp(a.Wxyz, b.Wxyz, u), U = u });
        }
        o[0].Pos = a.Pos; o[^1].Pos = b.Pos;
        return o;
    }

    double[] SeedFor(int i)
    {
        var w = Waypoints[i];
        if (w.Q != null && !w.QDirty)
        {
            var ee = Kin.Fk(w.Q); var want = EeFromCursor(w.Pos, w.Wxyz);
            if ((ee.P - want.P).Length < 0.02 && ee.Q.AngleTo(want.Q) < 0.1) return w.Q;
        }
        if (i > 0 && Segments[i - 1].Samples.LastOrDefault()?.Q is double[] prev) return prev;
        return null;
    }

    /// <summary>Bake every span that needs it. Runs on the caller's thread (the viewer loop, under Lock).</summary>
    public JsonObject RunBake(double? spacing = null)
    {
        Commit();   // edits before the bake are their own undo step; the bake's result is not one
        if (spacing is double sp && sp > 0.001 && Math.Abs(sp - Spacing) > 1e-9) { Spacing = sp; InvalidateFrom(0); }
        AimWaypoints();
        SyncSegmentCount();
        Baking = true;
        int baked = 0, failedAt = -1;
        var bakeClock = System.Diagnostics.Stopwatch.StartNew();
        try
        {
            BakeProgress = (0, Segments.Count);
            for (int i = 0; i < Segments.Count; i++)
            {
                if (Segments[i].Status == "ok" && Segments[i].Sig == SegSig(i)) { BakeProgress = (i + 1, Segments.Count); continue; }
                var seg = BakeSegment(i);
                Segments[i] = seg;
                BakeProgress = (i + 1, Segments.Count);
                if (seg.Status != "ok") { failedAt = i; break; }
                baked++;
            }
            AssignSampleTimes();
            EvaluateTiming();
            int frames = Segments.Where(x => x.Status == "ok").Sum(x => x.Samples.Count);
            Log.Info($"bake: {baked} span(s) solved by IK, {Segments.Count - baked - (failedAt >= 0 ? 1 : 0)} unchanged, {frames} frames, {bakeClock.ElapsedMilliseconds} ms");
            if (failedAt < 0) RunDensePass();
            int na = BakeAnims();
            if (na > 0) Log.Info($"animate: {na} spans baked");
            Gimbals.SpeedCheck();
            UpdateLookBars();
        }
        finally { Baking = false; BakeGeneration++; Version++; Rebase(); }
        LastBakeError = failedAt >= 0 ? Segments[failedAt].Error ?? "IK failed" : "";
        return new JsonObject
        {
            ["ok"] = failedAt < 0, ["baked"] = baked, ["failed_at"] = failedAt >= 0 ? failedAt : null,
            ["error"] = failedAt >= 0 ? LastBakeError : null, ["segments"] = Segments.Count,
        };
    }

    Segment BakeSegment(int i)
    {
        if (Waypoints[i].ForceFk) return BakeForceFk(i);
        var seg = BakeSegmentIk(i);
        // a keyframe with typed-in joints the path cannot reach by IK from there: joints straight between the keyframes
        if (seg.Status != "ok" && (SetJoints(Waypoints[i]) != null || SetJoints(Waypoints[i + 1]) != null))
        {
            var fk = BakeForceFk(i);
            if (fk.Status == "ok") { Log.Info($"{seg.Error}; typed-in joints at its ends: the span moves in joint space"); return fk; }
        }
        return seg;
    }

    Segment BakeSegmentIk(int i)
    {
        if (!AutoSample) return BakeSegment(i, null);
        // Auto Sample (path_bake.run_optomise): the fewest frames that still IK, one more after each failure
        int nMax = SpacingCount(i), nMin = Math.Min(CurvatureMinCount(i), nMax);
        Segment seg = null;
        for (int n = nMin; n <= nMax; n++)
        {
            seg = BakeSegment(i, n);
            if (seg.Status == "ok") { Log.Info($"auto sample span {i}: {n} of {nMax} frames (min {nMin})"); break; }
        }
        return seg;
    }

    Segment BakeSegment(int i, int? count)
    {
        var seg = new Segment { Samples = BuildSamples(i, count), Sig = SegSig(i) };
        ApplyLookProfile(i, seg);
        var seed = SeedFor(i);
        if (seed == null)
        {
            var w = Waypoints[i];
            seed = Kin.IkBest(EeFromCursor(w.Pos, w.Wxyz), SimQ);
            if (seed == null) { seg.Status = "fail"; seg.Error = $"no IK at waypoint {i}"; return seg; }
            w.Q = seed; w.QDirty = false;
        }
        double[] prev = seed;
        for (int k = 0; k < seg.Samples.Count; k++)
        {
            var sm = seg.Samples[k];
            var ee = EeFromCursor(sm.Pos, sm.Wxyz);
            var q = Kin.Ik(ee, prev, 0.0005, 0.005, 80);
            if (q == null) q = Kin.Ik(ee, prev, 0.002, 0.05, 120);
            if (q == null)
            {
                seg.Status = "fail"; seg.Error = $"span {i}: IK failed at frame {k} (out of reach?)";
                return seg;
            }
            q = Kin.UnwrapToward(q, prev);
            if (!Kin.WithinLimits(q))
            {
                int j = Enumerable.Range(0, Kin.Dof).First(x => q[x] < Kin.Lower[x] - 1e-3 || q[x] > Kin.Upper[x] + 1e-3);
                seg.Status = "fail"; seg.LimitFail = true; seg.Error = $"span {i}: J{j + 1} past its limit at frame {k}";
                return seg;
            }
            // a jump means IK flipped branch: refuse
            if (k > 0 && MathX.MaxAbsDiff(q, prev) > 60 * MathX.Deg)
            {
                seg.Status = "fail"; seg.Error = $"span {i}: joints jump {MathX.MaxAbsDiff(q, prev) / MathX.Deg:F0} deg at frame {k}";
                return seg;
            }
            sm.Q = q; prev = q;
        }
        // the end keyframe's joints were typed in: keep them. The path's own IK answer only replaces them when it is the
        // same arm pose and at most whole turns apart (J6 at 340° after turning past 180°, typed as -20°); any other
        // configuration (wrist or elbow flipped) cannot be reached along the path, so the span moves in joint space.
        if (SetJoints(Waypoints[i + 1]) is double[] typed)
        {
            bool sameConfig = Enumerable.Range(0, Kin.Dof).All(j => Math.Abs(MathX.WrapPi(prev[j] - typed[j])) < 2 * MathX.Deg);
            if (!sameConfig)
            {
                Log.Info($"span {i}: keyframe {i + 1}'s typed-in joints differ from the path's IK; the span moves in joint space");
                return BakeForceFk(i);
            }
            var end = typed.Select((v, j) => v + Math.Round((prev[j] - v) / (2 * Math.PI)) * 2 * Math.PI).ToArray();
            seg.Samples[^1].Q = end; prev = end;
        }
        Waypoints[i + 1].Q = MathX.Copy(prev); Waypoints[i + 1].QDirty = false;
        if (i == 0) Waypoints[0].Q = MathX.Copy(seg.Samples[0].Q);
        seg.Status = "ok";
        return seg;
    }

    // ---- timing ----
    /// <summary>Sample times from keyframe times, by each span's transition profile (SpanFracs). Manual spans keep
    /// their frames at their absolute times; new frames there get even spacing and are then held.</summary>
    public void AssignSampleTimes()
    {
        int n = Segments.Count;
        for (int i = 0; i < n; i++)
        {
            var s = Segments[i];
            if (s.Samples.Count < 2) continue;
            double t0 = Waypoints[i].T ?? i, t1 = Waypoints[i + 1].T ?? i + 1;
            if (TransitionOf(i) == "manual") { AssignManual(i, s, t0, t1); continue; }
            var fr = SpanFracs(i, s);
            for (int k = 0; k < s.Samples.Count; k++) s.Samples[k].T = t0 + (t1 - t0) * fr[k];
            s.Samples[0].T = t0; s.Samples[^1].T = t1;
        }
        ApplySmooths();
    }

    void AssignManual(int i, Segment s, double t0, double t1)
    {
        var held = Waypoints[i].ManualTimes;
        int m = s.Samples.Count;
        var keep = new List<(double u, double t)>();
        for (int k = 0; k < m; k++)
        {
            var sm = s.Samples[k];
            if (k == 0) { sm.T = t0; continue; }
            if (k == m - 1) { sm.T = t1; continue; }
            int h = held.FindIndex(x => Math.Abs(x.u - sm.U) < 1e-4);
            double t = h >= 0 ? held[h].t : Math.Round((t0 + (t1 - t0) * k / (m - 1.0)) / 0.001) * 0.001;
            sm.T = t; keep.Add((sm.U, t));
        }
        Waypoints[i].ManualTimes = keep;
    }

    /// <summary>A span whose two keyframes hold one pose (a pause).</summary>
    bool IsPause(int i) => i >= 0 && i + 1 < Waypoints.Count && PosesEqual(Waypoints[i], Waypoints[i + 1]);

    static double SpanLength(Segment s)
    {
        double L = 0;
        for (int k = 1; k < s.Samples.Count; k++) L += (s.Samples[k].Pos - s.Samples[k - 1].Pos).Length;
        return L;
    }

    double SpanMeanSpeed(int i)
    {
        if (i < 0 || i >= Segments.Count || Segments[i].Samples.Count < 2) return 0;
        double dt = (Waypoints[i + 1].T ?? i + 1) - (Waypoints[i].T ?? i);
        return dt > 1e-9 ? SpanLength(Segments[i]) / dt : 0;
    }

    /// <summary>Joint speed / acceleration of every sample-to-sample hop against the limits.</summary>
    public void EvaluateTiming()
    {
        var vmax = VmaxRad; var amax = AmaxRad;
        double[] prevSpeed = null; double? prevLin = null;
        foreach (var s in Segments)
        {
            s.Hops.Clear();
            if (s.Status != "ok" || s.Samples.Count < 2) { s.Timing = "uncalc"; continue; }
            bool over = false;
            for (int k = 1; k < s.Samples.Count; k++)
            {
                var a = s.Samples[k - 1]; var b = s.Samples[k];
                double dt = Math.Max(0, (b.T ?? 0) - (a.T ?? 0));
                var spd = new double[Kin.Dof]; var acc = new double[Kin.Dof];
                for (int j = 0; j < Kin.Dof; j++)
                {
                    spd[j] = dt > 1e-9 ? Math.Abs(b.Q[j] - a.Q[j]) / dt : (Math.Abs(b.Q[j] - a.Q[j]) > 1e-6 ? 1000 : 0);   // frames out of order (manual): far over, but finite for JSON
                    acc[j] = prevSpeed == null ? 0 : Math.Abs(spd[j] - prevSpeed[j]) / Math.Max(dt, 0.05);
                }
                int wv = Enumerable.Range(0, Kin.Dof).OrderByDescending(j => spd[j] / vmax[j]).First();
                int wa = Enumerable.Range(0, Kin.Dof).OrderByDescending(j => acc[j] / amax[j]).First();
                bool ov = spd.Select((v, j) => v > vmax[j] + 1e-9).Any(x => x);
                bool oa = acc.Select((v, j) => v > amax[j] * 1.5 + 1e-9).Any(x => x);  // finite-difference acc is noisy: 1.5 x margin
                double lin = dt > 1e-9 ? (b.Pos - a.Pos).Length / dt : 0;
                double linAcc = prevLin == null ? 0 : Math.Abs(lin - prevLin.Value) / Math.Max(dt, 0.05);
                var hop = new Hop
                {
                    LinAcc = linAcc, AccJoint = wa, Speeds = (double[])spd.Clone(), Accs = (double[])acc.Clone(),
                    T0 = a.T ?? 0, T1 = b.T ?? 0, Dt = dt, LinM = (b.Pos - a.Pos).Length,
                    Speed = double.IsFinite(spd[wv]) ? spd[wv] : 99, Limit = vmax[wv], Acc = acc[wa], AccLimit = amax[wa],
                    OverVel = ov, OverAcc = oa, Over = ov || oa, Joint = wv, Dps = spd[wv] / MathX.Deg, MaxDps = vmax[wv] / MathX.Deg,
                };
                over |= hop.Over;
                s.Hops.Add(hop);
                prevSpeed = spd.Select(v => double.IsFinite(v) ? v : 0).ToArray();
                prevLin = lin;
            }
            s.Timing = over ? "too_fast" : "ok";
        }
    }

    public bool IsSimPlayable => Segments.Count > 0 && Segments.All(s => s.Status == "ok" && s.Timing != "uncalc" && s.Samples.Count >= 2 && s.Samples.All(x => x.T != null));
    public bool IsRunnable => IsSimPlayable && Segments.All(s => s.Timing == "ok");

    /// <summary>Why the timeline can't be stored as a saved path (null: it can). Every span has to be baked and clear:
    /// IK found, frames inside their span, no hop over a joint's speed or acceleration limit.</summary>
    public string SavePathError()
    {
        if (ProgramMode) return NoTimeline;
        if (Waypoints.Count == 0) return "no waypoints to save";
        if (Waypoints.Count < 2) return "the arm's path needs 2 waypoints or more";
        if (Segments.Any(s => s.Status == "fail")) return "The bake failed: " + BakeNote();
        if (!IsSimPlayable) return "The path isn't baked. Bake it first, then save it.";
        if (((JsonArray)TimelinePayload()["samples"]).Any(s => s["status"]?.ToString() == "out")) return "A frame is outside its keyframes' times. Move it back, then save the path.";
        if (!IsRunnable) return "The path is too fast for the arm: " + BakeNote();
        return null;
    }

    /// <summary>All baked frames in time order (joint path), duplicates at span joins dropped.</summary>
    public List<(double t, double[] q, Vec3 pos, Quat wxyz)> TimedSamples()
    {
        var o = new List<(double, double[], Vec3, Quat)>();
        foreach (var s in Segments)
            foreach (var sm in s.Samples)
            {
                if (sm.Q == null || sm.T == null) continue;
                if (o.Count > 0 && Math.Abs(o[^1].Item1 - sm.T.Value) < 1e-6) continue;
                o.Add((sm.T.Value, sm.Q, sm.Pos, sm.Wxyz));
            }
        return o;
    }

    public double PathEnd => Waypoints.Count == 0 ? 0 : Waypoints.Max(w => w.T ?? 0);

    /// <summary>Joints at path time t (linear between baked frames).</summary>
    public double[] QAt(double t, List<(double t, double[] q, Vec3 pos, Quat wxyz)> ts = null)
    {
        ts ??= TimedSamples();
        if (ts.Count == 0) return null;
        if (t <= ts[0].t) return ts[0].q;
        if (t >= ts[^1].t) return ts[^1].q;
        int lo = 0, hi = ts.Count - 1;
        while (hi - lo > 1) { int m = (lo + hi) / 2; if (ts[m].t <= t) lo = m; else hi = m; }
        double u = (t - ts[lo].t) / Math.Max(1e-9, ts[hi].t - ts[lo].t);
        return ts[lo].q.Zip(ts[hi].q, (a, b) => a + (b - a) * u).ToArray();
    }

    public double PathDistance()
    {
        double d = 0;
        foreach (var s in Segments) for (int k = 1; k < s.Samples.Count; k++) d += (s.Samples[k].Pos - s.Samples[k - 1].Pos).Length;
        return d;
    }

    public string BakeNote()
    {
        var f = Segments.FirstOrDefault(s => s.Status == "fail");
        if (f != null) return f.Error ?? "";
        var tf = Segments.Select((s, i) => (s, i)).FirstOrDefault(x => x.s.Timing == "too_fast");
        if (tf.s != null)
        {
            var h = tf.s.Hops.First(x => x.Over);
            if (!h.OverVel && h.OverAcc)
                return $"span {tf.i}: J{h.AccJoint + 1} {h.Acc / MathX.Deg:F0}°/s² > {h.AccLimit / MathX.Deg:F0}°/s² at {h.T0:F2} s: give it more time or smooth the speed change";
            return $"span {tf.i}: J{h.Joint + 1} {h.Dps:F0}°/s > {h.MaxDps:F0}°/s at {h.T0:F2} s: give it more time";
        }
        return "";
    }
}
