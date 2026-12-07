using System.Diagnostics;
using System.Text.Json.Nodes;
using ArcsSim.MathUtil;
using ArcsSim.Robot;

namespace ArcsSim.Runtime;

public sealed class PlayState
{
    public bool Active, Paused;
    public double T, TEnd, PlayheadRestore;
    public int LoopsLeft; public double LoopDelay;
    public double[] SavedQ;
    public long WallTicks; public double OriginT;
    public double LinMps;
}

public sealed class RealRunState
{
    public bool Active, Paused, Uploading, Uploaded, Preview;
    public string Phase = "", Error;
    public double T, TEnd;
    public int LoopsLeft; public double LoopDelay;
    public long StartTicks;
    public List<(double t, double[] q, Vec3 pos, Quat wxyz)> Samples;
}

/// <summary>Simulate clock, the real arm link and runs (robot_runtime.py playback / real parts).</summary>
public sealed partial class Sim
{
    public readonly PlayState Pb = new();
    public readonly RealRunState Rp = new();
    public readonly RobotArcs Robot = new();
    public double HoldLinMps = 0.05, PreviewMps = 0.1;
    public bool Holding, HoldArrived; string _holdMode; double[] _holdQ;
    static double Now => Stopwatch.GetTimestamp() / (double)Stopwatch.Frequency;

    public bool RobotConnected => Robot.HasConnected && RealQ != null;

    // ------------------------------------------------------------ Simulate
    public bool EnterSimulation(int loops, double delay)
    {
        if (!IsSimPlayable) { Log.Info("simulate: bake the path first (a span is unbaked)"); return false; }
        var ts = ExecSamples();
        if (ts.Count < 2) return false;
        _playSamples = ts;
        Pb.SavedQ = MathX.Copy(SimQ);
        Pb.PlayheadRestore = Playhead;
        Pb.T = 0; Pb.TEnd = ts[^1].t; Pb.Active = true; Pb.Paused = false;
        Pb.LoopsLeft = loops; Pb.LoopDelay = Math.Max(0, delay);
        Pb.WallTicks = Stopwatch.GetTimestamp(); Pb.OriginT = 0;
        SimGizmo = false;
        ApplySimQAt(0);
        Log.Info($"sim mode on t_end {Pb.TEnd:F2} n {ts.Count}");
        return true;
    }
    List<(double t, double[] q, Vec3 pos, Quat wxyz)> _playSamples;

    public void ExitSimulation(bool restore = true)
    {
        if (!Pb.Active) return;
        Pb.Active = false; Pb.Paused = false;
        if (restore && Pb.SavedQ != null) { SimQ = Pb.SavedQ; SnapCursorToEe(); }
        Playhead = Pb.PlayheadRestore;
        Version++;
    }

    public bool ToggleSimPause()
    {
        if (!Pb.Active) return false;
        Pb.Paused = !Pb.Paused;
        Pb.OriginT = Pb.T; Pb.WallTicks = Stopwatch.GetTimestamp();
        return Pb.Paused;
    }

    void ApplySimQAt(double t)
    {
        var q = QAt(t, _playSamples);
        if (q == null) return;
        var prevEe = SimEe.P;
        SimQ = q;
        var c = CursorFromEe(SimEe); SimCursorPos = c.P; SimCursorWxyz = c.Q;
        MoveCursorChildren();
        NoteMotion("sim", prevEe, SimEe.P, t);
        Version++;
    }

    /// <summary>One viewer-loop step of the Simulate clock.</summary>
    void TickSimulation()
    {
        if (!Pb.Active || Pb.Paused) return;
        double t = Pb.OriginT + (Stopwatch.GetTimestamp() - Pb.WallTicks) / (double)Stopwatch.Frequency;
        if (t >= Pb.TEnd + Pb.LoopDelay)
        {
            if (Pb.LoopsLeft != 0)
            {
                if (Pb.LoopsLeft > 0) Pb.LoopsLeft--;
                Pb.OriginT = 0; Pb.WallTicks = Stopwatch.GetTimestamp(); t = 0;
            }
            else { Pb.T = Pb.TEnd; ApplySimQAt(Pb.TEnd); ExitSimulation(false); return; }
        }
        Pb.T = Math.Min(t, Pb.TEnd);
        Playhead = Pb.T;
        ApplySimQAt(Pb.T);
    }

    /// <summary>The playhead moved while stopped: show the sim arm at that time.</summary>
    public void SeekPlayhead(double t)
    {
        Playhead = Math.Max(0, t);
        if (Pb.Active) { Pb.OriginT = Playhead; Pb.T = Playhead; Pb.WallTicks = Stopwatch.GetTimestamp(); ApplySimQAt(Playhead); return; }
        if (IsSimPlayable && !Rp.Active)
        {
            var q = QAt(Playhead);
            if (q != null) { SimQ = q; SnapCursorToEe(); MoveCursorChildren(); }
        }
        Version++;
    }

    public double? PlayheadNow() => Pb.Active ? Pb.T : Rp.Active ? Rp.T : Playhead;

    // ------------------------------------------------------------ speed graph
    readonly Dictionary<string, (Vec3 p, double t)?> _lastMotion = new() { ["sim"] = null, ["real"] = null };
    public double LinSim, LinReal;
    void NoteMotion(string which, Vec3 prev, Vec3 cur, double t)
    {
        var last = _lastMotion[which];
        if (last is (Vec3 p, double t0) && t > t0 + 1e-4)
        {
            double v = (cur - p).Length / (t - t0);
            if (which == "sim") LinSim = 0.7 * LinSim + 0.3 * v; else LinReal = 0.7 * LinReal + 0.3 * v;
            _lastMotion[which] = (cur, t);
        }
        else if (last == null || t < (last?.t ?? 0)) _lastMotion[which] = (cur, t);
    }

    // ------------------------------------------------------------ real arm link (own thread)
    public void SetRobotAddress(string ip, int? port) { if (Robot.SetAddress(ip, port)) { lock (Lock) RealQ = null; } }

    /// <summary>Real-arm thread body (real_robot_updater): connect, read joints ~25 Hz, reconnect when lost.</summary>
    public void RealArmLoop(CancellationToken stop)
    {
        double nextTry = 0; bool wasUp = false;
        while (!stop.IsCancellationRequested)
        {
            if (!Robot.HasConnected)
            {
                if (wasUp) { lock (Lock) { RealQ = null; Version++; } Log.Info("real arm: link lost"); wasUp = false; }
                if (Now >= nextTry) { Robot.Connect(1500); nextTry = Now + 2.0; }
                if (!Robot.HasConnected) { Thread.Sleep(200); continue; }
            }
            var q = Robot.GetJoints();
            lock (Lock)
            {
                if (q != null && q.Length >= Kin.Dof)
                {
                    var prev = RealQ == null ? (Vec3?)null : Kin.Fk(RealQ).P;
                    RealQ = q.Take(Kin.Dof).ToArray();
                    var cur = Kin.Fk(RealQ).P;
                    if (prev is Vec3 p) NoteMotion("real", p, cur, Now);
                    AfterburnerPush(Kin.Fk(RealQ).P);
                    if (!wasUp) { Log.Info("real arm: reading joints"); wasUp = true; if (!EditsLocked && Waypoints.Count == 0) SnapSimToReal(); }
                    if (Holding && _holdQ != null && MathX.MaxAbsDiff(RealQ, _holdQ) < 0.012) HoldArrived = true;
                    Version++;
                }
            }
            Thread.Sleep(40);
        }
    }

    public bool SnapSimToReal()
    {
        if (RealQ == null || Pb.Active) return false;
        SimQ = (double[])RealQ.Clone(); SnapCursorToEe(); MoveCursorChildren();
        return true;
    }

    // ------------------------------------------------------------ hold to move (Move / Go to start)
    public (double jvel, double jacc) HoldMoveLimits()
    {
        double f = 0.6;
        return (VmaxRad.Min() * f, AmaxRad.Min() * f);
    }

    public bool StartHoldMove(double[] q, string mode)
    {
        if (!Robot.HasConnected) { Log.Info("hold move: no robot"); return false; }
        q ??= SimQ;
        _holdQ = (double[])q.Clone(); _holdMode = "fk"; HoldArrived = false;
        var target = _holdQ;
        double scale = Math.Clamp(Math.Max(0.001, HoldLinMps) / 0.375, 0.02, 1.0);
        var (jv, ja) = HoldMoveLimits();
        Holding = true;
        ThreadPool.QueueUserWorkItem(_ =>
        {
            try { Robot.SetSpeed(scale); Robot.StartMove(); Robot.MoveJAsync(target, jv, ja); Log.Info("hold move start fk"); }
            catch (Exception e) { Log.Error("hold move", e); lock (Lock) Holding = false; }
        });
        return true;
    }

    public void StopHoldMove()
    {
        Holding = false;
        ThreadPool.QueueUserWorkItem(_ => Robot.StopMove());
    }

    public JsonObject HoldMoveStatus()
    {
        bool mismatch = RealQ != null && MathX.MaxAbsDiff(RealQ, SimQ) > 0.012;
        return new JsonObject { ["holding"] = Holding, ["arrived"] = HoldArrived || !mismatch, ["mismatch"] = mismatch, ["mode"] = _holdMode };
    }

    // ------------------------------------------------------------ real runs
    public double[] FirstPathQ() => Segments.FirstOrDefault()?.Samples.FirstOrDefault()?.Q;

    public bool RealAtStart()
    {
        var q0 = Rp.Samples?.FirstOrDefault().q ?? FirstPathQ();
        return q0 != null && RealQ != null && MathX.MaxAbsDiff(q0, RealQ) < 2 * MathX.Deg;
    }

    /// <summary>Preview runs: the baked tool path at a slow, even speed.</summary>
    List<(double t, double[] q, Vec3 pos, Quat wxyz)> PreviewSamples(List<(double t, double[] q, Vec3 pos, Quat wxyz)> s)
    {
        var o = new List<(double, double[], Vec3, Quat)> { s[0] };
        var vmax = VmaxRad; double t = 0;
        for (int i = 1; i < s.Count; i++)
        {
            double d = (s[i].pos - o[^1].Item3).Length;
            double jd = Enumerable.Range(0, Kin.Dof).Max(j => Math.Abs(s[i].q[j] - o[^1].Item2[j]) / (0.3 * vmax[j]));
            if (d < 0.0005 && jd < 0.05 * MathX.Deg) continue;
            t += Math.Max(d / Math.Max(0.01, PreviewMps), jd);
            o.Add((t, s[i].q, s[i].pos, s[i].wxyz));
        }
        return o;
    }

    public bool UploadRealPath(int loops, double delay, bool preview)
    {
        if (!Robot.HasConnected) { Rp.Phase = "robot offline"; return false; }
        if (!IsRunnable && !preview) { Rp.Phase = "bake first"; return false; }
        if (Rp.Uploading || Rp.Active) return false;
        var s = ExecSamples();
        if (s.Count < 2) return false;
        if (preview) s = PreviewSamples(s);
        Rp.Samples = s; Rp.Uploading = true; Rp.Uploaded = false; Rp.Preview = preview; Rp.Phase = "uploading"; Rp.Error = null;
        Rp.LoopsLeft = loops; Rp.LoopDelay = delay; Rp.TEnd = s[^1].t; Rp.T = 0;
        var pts = s.Select(x => x.q).ToList(); var ts = s.Select(x => x.t).ToList();
        var vmax = VmaxRad; var amax = AmaxRad;
        new Thread(() =>
        {
            try
            {
                Robot.PreparePathBuffer(pts, ts, "rec", vmax, amax);
                lock (Lock) { Rp.Uploaded = true; Rp.Phase = "uploaded"; }
                Log.Info("path buffer uploaded");
            }
            catch (Exception e) { lock (Lock) { Rp.Phase = "upload failed: " + e.Message; Rp.Error = e.Message; } Log.Error("upload", e); }
            finally { lock (Lock) Rp.Uploading = false; }
        }) { IsBackground = true, Name = "path-upload" }.Start();
        return true;
    }

    public string FireRealPath()
    {
        if (!Rp.Uploaded) return "not uploaded";
        if (!RealAtStart()) return "not at start pose";
        try { Robot.RunPathBuffer("rec"); }
        catch (Exception e) { return e.Message; }
        Rp.Active = true; Rp.Paused = false; Rp.Phase = "running"; Rp.T = 0; Rp.StartTicks = Stopwatch.GetTimestamp();
        Log.Info("real run start");
        return null;
    }

    public void PauseRealPath()
    {
        if (!Rp.Active) return;
        Robot.PauseMove(); Rp.Active = false; Rp.Paused = true; Rp.Phase = "paused";
    }

    public void StopRealPath()
    {
        bool had = Rp.Active || Rp.Uploaded || Rp.Uploading;
        Rp.Active = false; Rp.Paused = false; Rp.Uploaded = false; Rp.Phase = had ? "stopped" : "";
        ThreadPool.QueueUserWorkItem(_ => Robot.AbortPathBuffer("rec"));
    }

    public void Halt()
    {
        ExitSimulation(false);
        StopRealPath();
        StopHoldMove();
    }

    void TickRealPath()
    {
        if (!Rp.Active) return;
        Rp.T = (Stopwatch.GetTimestamp() - Rp.StartTicks) / (double)Stopwatch.Frequency;
        if (!Rp.Preview) Playhead = Math.Min(Rp.T, Rp.TEnd);
        if (Rp.T > Rp.TEnd + 0.5 && Robot.GetExecId() == -1)
        {
            if (Rp.LoopsLeft != 0 && RealAtStart())
            {
                if (Rp.LoopsLeft > 0) Rp.LoopsLeft--;
                Rp.Active = false; FireRealPath();
                return;
            }
            Rp.Active = false; Rp.Phase = "done"; Rp.Uploaded = false;
            Log.Info("real run finished");
        }
    }

    /// <summary>The viewer loop's work each tick (robot_sim_run main loop): clocks and bake requests.</summary>
    public void Tick()
    {
        TickSimulation();
        TickRealPath();
        TickCameras();
        TickComponents();
    }
}
