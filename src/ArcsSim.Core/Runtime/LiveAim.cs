using System.Diagnostics;
using System.Text.Json.Nodes;
using ArcsSim.MathUtil;
using ArcsSim.Robot;

namespace ArcsSim.Runtime;

/// <summary>
/// Live Look At (live_aim.py): the path stays as baked; the aim follows the Look At target where it is now.
/// <see cref="Aimer"/> takes the baked joints at path time t, puts the Sim Arm Cursor where they put it, aims it
/// at the span's target (the camera script's primary target, smoothed by <see cref="Sim.SmoothTarget"/>), and
/// solves the joints for that aim (wrist first, or the exact pose). The aim's turn from the bake is moved
/// toward its goal with a deadband, a response time and speed / acceleration limits; the joints follow the IK
/// answers through a speed / acceleration-limited filter. An IK failure, a joint past its limit or a jump over
/// 4° from the last answer keeps the last good answer. Tuning: Preferences > Real Time Motion (Sim.Tune).
/// </summary>
public sealed class Aimer
{
    public const double MaxDevDeg = 60, JumpMaxDeg = 4, IkDeadbandDeg = 0.01;
    const int WristSteps = 3; const double WristEps = 1e-4, WristDamp = 2e-3;
    static readonly double[] WristCost = { 4, 4, 3, 1, 1, 1 };   // J1..J6: the wrist first

    readonly Sim _s;
    readonly List<(double t0, double t1, JsonObject spec)> _specs;
    readonly string _key = "live:" + Guid.NewGuid().ToString("N");
    public string Err = ""; public double DevDeg, LagDeg;

    Quat _corr, _corrOk, _goalF; Vec3 _w;
    public double[] DeltaT, Delta, Dv, RateT;
    double[] _ikD; double _ikT; double? _tPrev;

    public Aimer(Sim s, List<(double, double, JsonObject)> specs = null) { _s = s; _specs = specs ?? s.LiveSpecs(); Reset(); }

    public void Reset()
    {
        _corr = _corrOk = _goalF = Quat.Identity; _w = Vec3.Zero;
        DeltaT = new double[6]; Delta = new double[6]; Dv = new double[6]; RateT = new double[6];
        _ikD = null; _tPrev = null;
    }

    double T(string k) => _s.Tune(k);

    /// <summary>The path time went back by `by` for a Repeat of a path that ends where it starts: the aim keeps
    /// its state (no Reset), so the tracking carries on across the loop.</summary>
    public void Wrap(double by) { if (_tPrev is double p) _tPrev = p - by; _ikT -= by; }

    /// <summary>Spans are looked up at t modulo Period (a looping stream counts time on; 0 = no loop),
    /// held at PathEnd during the Delay between loops.</summary>
    public double Period, PathEnd;

    JsonObject SpecAt(double t)
    {
        if (Period > 1e-9) { t -= Math.Floor(t / Period) * Period; t = Math.Min(t, PathEnd); }
        foreach (var (a, b, sp) in _specs) if (a - 1e-6 <= t && t <= b + 1e-6) return sp;
        return null;
    }

    /// <summary>A critically damped follower with speed and acceleration caps, in substeps of at most 5 ms.</summary>
    public static void Follow(double[] x, double[] v, double[] goal, double vmax, double amax, double dt, double tau)
    {
        if (tau <= 1e-4)
        {
            if (dt <= 0) return;
            for (int i = 0; i < x.Length; i++) { var st = Math.Clamp(goal[i] - x[i], -vmax * dt, vmax * dt); x[i] += st; v[i] = st / dt; }
            return;
        }
        int n = Math.Max(1, (int)Math.Ceiling(dt / 0.005)); double h = dt / n;
        for (int k = 0; k < n; k++)
            for (int i = 0; i < x.Length; i++)
            {
                var acc = Math.Clamp((goal[i] - x[i]) / (tau * tau) - 2 * v[i] / tau, -amax, amax);
                v[i] = Math.Clamp(v[i] + acc * h, -vmax, vmax);
                x[i] += v[i] * h;
            }
    }

    double[] Out(double[] qBase, double dt, string why = "")
    {
        if (why != "") { Err = why; RateT = new double[6]; _corr = _corrOk; _w = Vec3.Zero; }
        Follow(Delta, Dv, DeltaT, T("joint_dps") * MathX.Deg, T("joint_acc") * MathX.Deg, dt, T("joint_smooth_s"));
        return qBase.Zip(Delta, (a, b) => a + b).ToArray();
    }

    /// <summary>Move the turn toward goal: through a deadzone, with the response time and speed / acceleration limits.</summary>
    void Turn(Quat goal, double dt)
    {
        double vmax = T("turn_dps") * MathX.Deg, amax = T("turn_acc") * MathX.Deg, db = T("aim_deadband_deg") * MathX.Deg;
        var ge = (goal * _goalF.Inverse()).ToRotVec(); double gd = ge.Length;
        if (gd > db) _goalF = (Quat.FromRotVec(ge * ((gd - db) / gd)) * _goalF).Normalized();
        if (dt <= 0) return;
        var e = (_goalF * _corr.Inverse()).ToRotVec(); double dist = e.Length;
        if (dist < 1e-7 && _w.Length < 1e-6) { _w = Vec3.Zero; return; }
        var u = e * (1.0 / Math.Max(dist, 1e-12));
        double speed = Math.Min(vmax, Math.Min(Math.Sqrt(2 * amax * dist), dist / dt));
        double resp = T("aim_response_s");
        if (resp > 1e-4) speed = Math.Min(speed, dist / resp);
        var dw = u * speed - _w; double n = dw.Length;
        if (n > amax * dt) dw = dw * (amax * dt / n);
        _w = _w + dw;
        _corr = (Quat.FromRotVec(_w * dt) * _corr).Normalized();
    }

    (Vec3 p, Quat r) CursorPose(double[] q) { var c = _s.CursorFromEe(_s.Kin.Fk(q)); return (c.P, c.Q); }

    /// <summary>Joints that point the lens like rD, by a few damped least-squares steps from q0: the position may
    /// drift up to aim_hold_mm, the wrist is preferred over J1-J3, and the roll about the lens is corrected gently.</summary>
    double[] WristFirst(double[] q0, Vec3 pD, Quat rD, Vec3? lookLocal, double rollGain, double rollDead)
    {
        var q = (double[])q0.Clone();
        double hold = Math.Max(0.5, T("aim_hold_mm")) / 1000.0, wPos = MathX.Deg / hold;
        var lam = WristCost.Select(c => WristDamp * c * c).ToArray();
        var (p0, r0) = CursorPose(q);
        var er0 = (rD * r0.Inverse()).ToRotVec();
        Quat rT;
        if (lookLocal is Vec3 ll)
        {
            var a0 = r0.Rotate(ll);
            double eRoll = er0.Dot(a0);
            double use = Math.CopySign(Math.Max(0, Math.Abs(eRoll) - rollDead), eRoll) * rollGain;
            rT = (Quat.FromRotVec(er0 - a0 * (eRoll - use)) * r0).Normalized();
        }
        else rT = rD;
        for (int it = 0; it < WristSteps; it++)
        {
            var (p, r) = CursorPose(q);
            var ep = pD - p; var er = (rT * r.Inverse()).ToRotVec();
            var J = new double[6, 6];
            for (int j = 0; j < 6; j++)
            {
                var qj = (double[])q.Clone(); qj[j] += WristEps;
                var (pj, rj) = CursorPose(qj);
                var dp = (pj - p) * (1 / WristEps); var dr = (rj * r.Inverse()).ToRotVec() * (1 / WristEps);
                J[0, j] = wPos * dp.X; J[1, j] = wPos * dp.Y; J[2, j] = wPos * dp.Z; J[3, j] = dr.X; J[4, j] = dr.Y; J[5, j] = dr.Z;
            }
            var ew = new[] { wPos * ep.X, wPos * ep.Y, wPos * ep.Z, er.X, er.Y, er.Z };
            var A = new double[6, 6]; var bv = new double[6];
            for (int a = 0; a < 6; a++)
            {
                for (int c = 0; c < 6; c++) { double s = 0; for (int k = 0; k < 6; k++) s += J[k, a] * J[k, c]; A[a, c] = s + (a == c ? lam[a] : 0); }
                double sb = 0; for (int k = 0; k < 6; k++) sb += J[k, a] * ew[k]; bv[a] = sb;
            }
            var dq = MathX.Solve(A, bv);
            if (dq == null) break;
            for (int j = 0; j < 6; j++) q[j] += Math.Clamp(dq[j], -0.1, 0.1);
            if (dq.Max(Math.Abs) < 1e-6) break;
        }
        return q;
    }

    /// <summary>The aimed joints at path time t (baked joints qBase); solve false: carry the answer on at its rate.</summary>
    public double[] Step(double t, double[] qBase, bool solve = true)
    {
        qBase = qBase.Take(6).ToArray();
        double dt = _tPrev == null ? 0.04 : Math.Min(0.2, Math.Max(0, t - _tPrev.Value));
        if (_tPrev != null && t < _tPrev.Value - 1e-6) { Reset(); dt = 0.04; }   // a loop, a seek
        _tPrev = t;
        if (!solve)
        {
            for (int i = 0; i < 6; i++) DeltaT[i] += RateT[i] * dt;
            return Out(qBase, dt);
        }
        var spec = SpecAt(t);
        var (pos, rBase) = CursorPose(qBase);
        var goal = Quat.Identity; Vec3? lookLocal = null;
        if (spec != null)
        {
            var name = spec["name"]?.ToString();
            var tgt = _s.SmoothTarget(_key, _s.TrackTargetPos(name));
            if (tgt is not Vec3 tg) return Out(qBase, dt, $"target '{name}' not found");
            var off = Sim.Arr(spec["offset"]); var po = Sim.Arr(spec["pos_offset"]);
            var aim = _s.AimWxyz(pos, tg, off, po);
            goal = (aim * rBase.Inverse()).Normalized();
            var lp = new Vec3(po?.ElementAtOrDefault(0) ?? 0, po?.ElementAtOrDefault(1) ?? 0, po?.ElementAtOrDefault(2) ?? 0);
            var toT = tg - (pos + aim.Rotate(lp));
            if (toT.Length > 1e-6) lookLocal = aim.Inverse().Rotate(toT.Normalized());
        }
        var gv = goal.ToRotVec();
        if (gv.Length / MathX.Deg > MaxDevDeg) goal = Quat.FromRotVec(gv * (MaxDevDeg * MathX.Deg / gv.Length));
        Turn(goal, dt);
        LagDeg = (goal * _corr.Inverse()).ToRotVec().Length / MathX.Deg;
        DevDeg = _corr.ToRotVec().Length / MathX.Deg;
        if (DevDeg < 1e-3 && _w.Length < 1e-6)
        {
            DeltaT = new double[6]; RateT = new double[6]; _ikD = null; _corrOk = _corr; Err = "";
            return Out(qBase, dt);
        }
        var refQ = qBase.Zip(DeltaT, (a, b) => a + b).ToArray();
        double[] q;
        var want = (_corr * rBase).Normalized();
        if (T("aim_solver") >= 0.5)
        {
            double hs = T("horizon_s"), gain = hs <= 1e-3 ? 1 : 1 - Math.Exp(-Math.Max(dt, 1e-3) / hs);
            q = WristFirst(refQ, pos, want, lookLocal, gain, T("horizon_dead_deg") * MathX.Deg);
        }
        else q = _s.Kin.Ik(_s.EeFromCursor(pos, want), refQ, 0.0005, 0.005, 60);
        if (q == null) return Out(qBase, dt, "IK failed");
        q = _s.Kin.UnwrapToward(q, qBase, false);
        if (!_s.Kin.WithinLimits(q)) return Out(qBase, dt, "joint limit");
        if (MathX.MaxAbsDiff(q, refQ) / MathX.Deg > JumpMaxDeg) return Out(qBase, dt, "joint jump");
        var d = q.Zip(qBase, (a, b) => a - b).ToArray();
        if (_ikD != null && t > _ikT + 1e-6)
        {
            double cap = T("joint_dps") * MathX.Deg;
            RateT = d.Zip(_ikD, (a, b) => Math.Clamp((a - b) / (t - _ikT), -cap, cap)).ToArray();
        }
        _ikD = d; _ikT = t;
        if (MathX.MaxAbsDiff(d, DeltaT) / MathX.Deg >= IkDeadbandDeg) DeltaT = d;   // smaller changes are IK noise
        _corrOk = _corr; Err = "";
        return Out(qBase, dt);
    }

    public JsonObject Status() => new() { ["err"] = Err, ["dev_deg"] = Math.Round(DevDeg, 1), ["lag_deg"] = Math.Round(LagDeg, 1) };
}

/// <summary>
/// The streamed Live run (live_aim.Streamer): two threads. The sender sends, every 20 ms, the baked joints at
/// the next path time plus the aim's joint change (blended through the aimer's answers and filtered), checked
/// against the path's own step plus the aim's speed, with trackJoint. The aimer solves the aim at path times
/// k / aim_hz a little ahead of the sender. The path time moves on only when a point is taken; the run stops
/// (stopJoint) when the aim asks for more than the limits allow or the arm falls behind.
/// With Sender "Own connection" the stream gets a controller connection of its own (a second TCP session), as
/// the Python app's stream process did; in this edition it is a thread of the app, since C# threads don't
/// share an interpreter.
/// </summary>
public sealed class Streamer
{
    public const double Dt = 0.02, StepMarginDps = 20, StopBehindDeg = 3, FollowStopDeg = 10, FullStopS = 1, SettleMaxS = 0.5, ResyncS = 0.25;
    public const int ReadEvery = 5, LeadPoints = 3, QueueMax = 8, AnswersKept = 12;

    readonly Sim _s; readonly RobotArcs _bot; readonly bool _ownBot;
    readonly List<(double t, double[] q)> _samples;
    public readonly double TEnd;
    /// <summary>Repeat: stream time runs on to RunEnd (infinite for Repeat ∞) and plays the path every Period
    /// (its length plus the Delay, holding the last pose meanwhile). Only for a path that ends where it starts.</summary>
    public readonly double Period, RunEnd;
    public readonly Aimer Aimer;
    volatile bool _stop;
    Thread _send, _aim;
    public volatile string Error = "";
    public volatile bool Done;
    double _sSent;
    List<(double s, double[] d)> _answers = new();
    double[] _aimD = new double[6];
    readonly double[] _delta = new double[6], _dv = new double[6];
    public double[] QLast;
    public int Sent;
    public string Sender => _ownBot ? "own connection" : "app";
    public RobotArcs Bot => _bot;

    public Streamer(Sim s, RobotArcs bot, bool ownBot, List<(double t, double[] q)> samples, int loops = 0, double delay = 0)
    {
        _s = s; _bot = bot; _ownBot = ownBot; _samples = samples;
        TEnd = samples.Count > 0 ? samples[^1].t : 0;
        Aimer = new Aimer(s);
        if (loops != 0 && TEnd > 1e-6)
        {
            Period = TEnd + Math.Max(0, delay);
            RunEnd = loops < 0 ? double.PositiveInfinity : TEnd + loops * Period;
            Aimer.Period = Period; Aimer.PathEnd = TEnd;
        }
        else RunEnd = TEnd;
        QLast = Interp(0);
    }

    /// <summary>Stream time to path time (the same unless the run repeats).</summary>
    public double PathTime(double t)
    {
        if (Period <= 1e-9 || t <= TEnd) return t;
        if (t >= RunEnd) return TEnd;
        return Math.Min(TEnd, t - Math.Floor(t / Period) * Period);
    }

    double[] Interp(double t)
    {
        t = PathTime(t);
        var a = _samples;
        if (a.Count == 0) return new double[6];
        if (t <= a[0].t) return a[0].q.Take(6).ToArray();
        if (t >= a[^1].t) return a[^1].q.Take(6).ToArray();
        int lo = 0, hi = a.Count - 1;
        while (hi - lo > 1) { int m = (lo + hi) / 2; if (a[m].t <= t) lo = m; else hi = m; }
        double u = (t - a[lo].t) / Math.Max(1e-9, a[hi].t - a[lo].t);
        return Enumerable.Range(0, 6).Select(j => a[lo].q[j] + (a[hi].q[j] - a[lo].q[j]) * u).ToArray();
    }

    public void Start()
    {
        _bot.PrepareJog(); _bot.ClearPath();
        _aim = new Thread(AimLoop) { IsBackground = true, Name = "live_aim" };
        _send = new Thread(Run) { IsBackground = true, Name = "live_stream", Priority = ThreadPriority.AboveNormal };
        _aim.Start(); _send.Start();
    }

    public void Stop()
    {
        _stop = true;
        foreach (var t in new[] { _send, _aim }) if (t != null && t != Thread.CurrentThread) t.Join(1000);
        if (_ownBot) _bot.Close();
    }

    public bool Running => _send != null && _send.IsAlive;

    double AimLead() => LeadPoints * Dt + 2.0 / Math.Max(1, _s.Tune("aim_hz")) + 4 * Dt;

    void AimLoop()
    {
        double? last = null;
        while (!_stop)
        {
            double step = 1.0 / Math.Max(1, _s.Tune("aim_hz")), sSent = _sSent;
            if (last is double l && l >= RunEnd - 1e-9) { Thread.Sleep(10); continue; }
            double k = Math.Floor((last ?? sSent) / step + 1e-9) + 1;
            double s = Math.Min(RunEnd, Math.Max(k * step, Math.Ceiling(sSent / step - 1e-9) * step));
            if (last != null && s - sSent > AimLead()) { Thread.Sleep(5); continue; }
            try
            {
                Aimer.Step(s, Interp(s));
                var d = (double[])Aimer.DeltaT.Clone();
                var list = new List<(double, double[])>(_answers) { (s, d) };
                if (list.Count > AnswersKept) list.RemoveRange(0, list.Count - AnswersKept);
                _answers = list; _aimD = d; last = s;
            }
            catch (Exception e) { Aimer.Err = "aim failed: " + e.Message; Thread.Sleep(20); }
        }
    }

    /// <summary>The aim's joint change at path time s: a Catmull-Rom curve through the answers either side.</summary>
    double[] DeltaGoal(double s)
    {
        var ans = _answers;
        if (ans.Count == 0) return (double[])_delta.Clone();
        if (s <= ans[0].s)
        {
            double sPrev = Math.Min(_sSent, s), u = ans[0].s - sPrev < 1e-9 ? 1 : (s - sPrev) / (ans[0].s - sPrev);
            return _delta.Zip(ans[0].d, (a, b) => (1 - u) * a + u * b).ToArray();
        }
        for (int i = 0; i + 1 < ans.Count; i++)
        {
            var (s0, d0) = ans[i]; var (s1, d1) = ans[i + 1];
            if (s < s0 || s > s1) continue;
            double h = Math.Max(1e-9, s1 - s0), u = (s - s0) / h, u2 = u * u, u3 = u2 * u;
            var (sa, da) = i > 0 ? ans[i - 1] : (s0, d0);
            var (sb, db) = i + 2 < ans.Count ? ans[i + 2] : (s1, d1);
            var o = new double[6];
            for (int j = 0; j < 6; j++)
            {
                double m0 = (d1[j] - da[j]) / Math.Max(1e-9, s1 - sa), m1 = (db[j] - d0[j]) / Math.Max(1e-9, sb - s0);
                o[j] = (2 * u3 - 3 * u2 + 1) * d0[j] + (u3 - 2 * u2 + u) * h * m0 + (-2 * u3 + 3 * u2) * d1[j] + (u3 - u2) * h * m1;
            }
            return o;
        }
        return ans[^1].d;
    }

    double[] StepDelta(double dur, double[] goal)
    {
        Aimer.Follow(_delta, _dv, goal, _s.Tune("joint_dps") * MathX.Deg, _s.Tune("joint_acc") * MathX.Deg, dur, _s.Tune("joint_smooth_s"));
        return _delta;
    }

    double[] Limit(double[] q, double[] qBase, double[] qbPrev, double dur)
    {
        var o = new double[6]; double behind = 0;
        for (int j = 0; j < 6; j++)
        {
            double lim = Math.Abs(qBase[j] - qbPrev[j]) + (_s.Tune("joint_dps") + StepMarginDps) * MathX.Deg * dur;
            o[j] = QLast[j] + Math.Clamp(q[j] - QLast[j], -lim, lim);
            behind = Math.Max(behind, Math.Abs(q[j] - o[j]) / MathX.Deg);
        }
        if (behind > StopBehindDeg) throw new Exception($"the aimed path asks for a {behind:F1}° jump, more than the arm may make: stopped");
        return o;
    }

    static void SleepUntil(Stopwatch sw, double t)
    {
        while (true)
        {
            double left = t - sw.Elapsed.TotalSeconds;
            if (left <= 0) return;
            if (left > 0.002) Thread.Sleep(1); else Thread.SpinWait(50);
        }
    }

    void Run()
    {
        var sw = Stopwatch.StartNew();
        double due = -LeadPoints * Dt, s = 0; var qbPrev = Interp(0);
        double? fullSince = null, settle = null; int n = 0; bool qfn = true;
        try
        {
            while (!_stop)
            {
                int? qn = null;
                if (qfn) { int v = _bot.GetTrajectoryQueueSize(); if (v < 0) qfn = false; else qn = v; }
                if (qn >= QueueMax) { SleepUntil(sw, sw.Elapsed.TotalSeconds + 0.004); continue; }
                n++; due += Dt;
                double sNew, dur; double[] qBase, q;
                if (settle == null)
                {
                    double behind = sw.Elapsed.TotalSeconds - LeadPoints * Dt - s;
                    double step = behind > 2 * Dt ? Math.Min(4 * Dt, Math.Max(Dt, behind)) : Dt;
                    sNew = Math.Min(s + step, RunEnd); dur = Math.Max(Dt, sNew - s);
                    qBase = Interp(sNew);
                    var dl = StepDelta(dur, DeltaGoal(sNew));
                    q = qBase.Zip(dl, (a, b) => a + b).ToArray();
                }
                else
                {
                    sNew = s; dur = Dt; qBase = qbPrev;
                    var dl = StepDelta(dur, _aimD);
                    q = qBase.Zip(dl, (a, b) => a + b).ToArray();
                }
                q = Limit(q, qBase, qbPrev, dur);
                int rc = _bot.TrackJoint(q, dur, _s.Tune("track_smooth"), _s.Tune("track_delay"));
                double now = sw.Elapsed.TotalSeconds;
                if (rc == 0) { QLast = q; s = sNew; qbPrev = qBase; _sSent = s; Sent++; fullSince = null; }
                else if (rc == 2) { fullSince ??= now; if (now - fullSince > FullStopS) throw new Exception($"the controller kept refusing points (queue full) for {FullStopS:F1} s"); }
                else if (rc is -3 or -4) { _bot.ClearPath(); if (_bot.GetJoints() is double[] cur) QLast = cur.Take(6).ToArray(); }
                else if (rc == -22) throw new Exception($"the controller predicts a self-collision at t {sNew:F2}");
                else throw new Exception($"trackJoint rc {rc} at t {sNew:F2}");
                if (n % ReadEvery == 0 && _bot.GetJoints() is double[] c2)
                {
                    double follow = MathX.MaxAbsDiff(c2.Take(6).ToArray(), QLast) / MathX.Deg;
                    if (follow > FollowStopDeg) throw new Exception($"the arm is {follow:F1}° behind the stream: stopped");
                }
                if (settle == null && s >= RunEnd - 1e-9) settle = now;
                if (settle != null && (now - settle > SettleMaxS || _dv.Max(Math.Abs) < 0.5 * MathX.Deg)) break;
                if (now - due > ResyncS) due = now;
                else if (qn is int qq && qq <= 1) due = Math.Min(due, now);
                else SleepUntil(sw, due);
            }
        }
        catch (Exception e)
        {
            Error = e.Message;
            Log.Info("live stream stopped: " + e.Message);
            _bot.StopSpeed(1.0, 2.0, 3.0);
        }
        finally { _stop = true; Done = true; }
        Log.Info($"live stream done: {Sent} points, path {s:F2} s of {(double.IsInfinity(RunEnd) ? "∞" : RunEnd.ToString("F2"))} s in {sw.Elapsed.TotalSeconds:F2} s ({Sender})");
    }
}
