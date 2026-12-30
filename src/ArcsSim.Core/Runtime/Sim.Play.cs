using System.Diagnostics;
using System.Text.Json.Nodes;
using ArcsSim.MathUtil;
using ArcsSim.Robot;

namespace ArcsSim.Runtime;

public sealed class PlayState
{
    public bool Active, Paused;
    /// <summary>Preview: the arm's path at the Preview speed, without its pauses (animations, gimbals, Live and
    /// the playhead are left out, as their times no longer match).</summary>
    public bool Preview;
    public double T, TEnd, PlayheadRestore;
    public int LoopsLeft; public double LoopDelay;
    public double[] SavedQ;
    public long WallTicks; public double OriginT;
    public double LinMps;
    /// <summary>The keyframes' times on this run's clock, for the step buttons. While a step is on its way: the time it
    /// stops (pauses) at, and whether it plays backwards.</summary>
    public List<double> Stops = new(); public double? StopAt; public bool Back;
    const double StopTol = 1e-3;
    public double? NextStop => Stops.Where(s => s > T + StopTol).Select(s => (double?)s).FirstOrDefault();
    public double? PrevStop => Stops.Where(s => s < T - StopTol).Select(s => (double?)s).LastOrDefault();
    public bool AtEnd => T >= TEnd - StopTol;
    /// <summary>The clock goes on (or holds) from T, as normal play or as a step to a time.</summary>
    public void From(double t, bool paused, double? stopAt = null, bool back = false)
    { T = OriginT = t; WallTicks = Stopwatch.GetTimestamp(); Paused = paused; StopAt = stopAt; Back = back; }
}

public sealed class RealRunState
{
    public bool Active, Paused, Uploading, Uploaded, Preview, Live;
    public string Phase = "", Error;
    public double T, TEnd;
    public int LoopsLeft; public double LoopDelay;
    public long StartTicks;
    public List<(double t, double[] q, Vec3 pos, Quat wxyz)> Samples;
}

/// <summary>Simulate clock, the real arm link and runs (robot_runtime.py playback / real parts).</summary>
public sealed partial class Sim
{
    public PlayState Pb = new();
    public RealRunState Rp = new();
    public RobotArcs Robot = new();
    /// <summary>Repeat (-1 = infinite) and Delay (s) under Simulate and Run: saved with the path, so a file
    /// opens with its own; PlayRepeatVersion moves when a file sets them (the window copies them then).</summary>
    public int PlayLoops; public double PlayDelay; public int PlayRepeatVersion;
    public double PreviewMps = 0.1;
    /// <summary>Move to Pose joint speed / acceleration at 100% on the pendant (rad/s, rad/s²); the controller scales
    /// both by the pendant's speed %. AUBO's own moveJoint defaults (60°/s, 80°/s²).</summary>
    public double HoldVel = 60 * MathX.Deg, HoldAcc = 80 * MathX.Deg;
    public bool Holding, HoldArrived; string _holdMode; double[] _holdQ; bool _holdFollows;
    /// <summary>The arm's last state read (RobotArcs.ReadState), null while offline.</summary>
    public JsonObject ArmState;
    static double Now => Stopwatch.GetTimestamp() / (double)Stopwatch.Frequency;

    public bool RobotConnected => Robot.HasConnected && RealQ != null;

    static readonly Dictionary<string, string> ArmStateLabels = new()
    {
        ["operational"] = "Operational", ["emergency_stop"] = "Emergency stop", ["collision"] = "Collision / protective stop",
        ["error"] = "Fault", ["poweroff"] = "Powered off", ["poweroffing"] = "Powering off", ["poweron"] = "Powered on (brakes on)",
        ["idle"] = "Idle", ["booting"] = "Booting", ["brakereleasing"] = "Releasing brakes", ["backdrive"] = "Back drive",
        ["confirmsafety"] = "Confirm safety", ["maintaince"] = "Maintenance", ["running"] = "Running",
        ["disconnected"] = "Controller disconnected", ["nocontroller"] = "No controller",
    };

    /// <summary>The robot status bar: its text, the modes at the right, its colour, and whether the arm is ready to move.</summary>
    public static (string label, string detail, string colour, bool ok) ArmLook(JsonObject state, bool connected)
    {
        if (!connected) return ("Not connected", "", "#4a4a52", false);
        if (state == null) return ("Reading the robot…", "", "#4a4a52", false);
        string key = Str0(state["state"]), safety = Str0(state["safety_mode"]);
        bool ok = key == "operational" || key == "idle" && (safety is "Normal" or "ReducedMode") && !(state["collision"] is JsonValue c && c.TryGetValue<bool>(out var hit) && hit);
        string label = ok ? key == "idle" ? "OK (idle)" : "OK" : ArmStateLabels.GetValueOrDefault(key ?? "") ?? key ?? "Unknown";
        return (label, $"{Str0(state["robot_mode"])} · {safety}", key == "emergency_stop" ? "#c0392b" : ok ? "#2e8b57" : "#d9822b", ok);
    }

    // ------------------------------------------------------------ Simulate
    public bool EnterSimulation(int loops, double delay, bool preview = false)
    {
        if (preview && Waypoints.Count < 2) { Log.Info("simulate preview: the arm has no path"); return false; }
        var ts = new List<(double t, double[] q, Vec3 pos, Quat wxyz)>();
        if (Waypoints.Count >= 2 || (AnimTEnd() == null && Gimbals.TEnd() == null))
        {
            if (!IsSimPlayable) { Log.Info("simulate: bake the path first (a span is unbaked)"); return false; }
            ts = ExecSamples();
            if (ts.Count < 2) return false;
        }
        else if (!SoloPlayable) { Log.Info("simulate: bake first (an animation span or the gimbal frames changed since the bake)"); return false; }
        var clock = new List<(double from, double to)>();
        if (preview) ts = PreviewSamples(ts, clock);
        _playSamples = ts;
        Pb.SavedQ = MathX.Copy(SimQ);
        Pb.PlayheadRestore = Playhead;
        Pb.Preview = preview;
        Pb.TEnd = preview ? ts[^1].t : Math.Max(Math.Max(ts.Count > 0 ? ts[^1].t : 0, AnimTEnd() ?? 0), Gimbals.TEnd() ?? 0); Pb.Active = true;
        Pb.LoopsLeft = loops; Pb.LoopDelay = Math.Max(0, delay);
        Pb.Stops = SimStops(clock);
        Pb.From(0, false);
        SimGizmo = false;
        if (!preview) LiveSimStart();
        ApplySimQAt(0);
        Log.Info($"sim mode on{(preview ? " (preview)" : "")} t_end {Pb.TEnd:F2} n {ts.Count}");
        return true;
    }
    List<(double t, double[] q, Vec3 pos, Quat wxyz)> _playSamples;

    /// <summary>No arm path, but animations or gimbal frames to play (baked since they changed).</summary>
    public bool SoloPlayable => Waypoints.Count < 2 && (AnimTEnd() != null || Gimbals.TEnd() != null) && AnimTracksBaked && Gimbals.TracksBaked();

    public void ExitSimulation(bool restore = true)
    {
        if (!Pb.Active) return;
        Pb.Active = false; Pb.Paused = false; Pb.StopAt = null; Pb.Back = false; _simAimer = null;
        if (restore && Pb.SavedQ != null) { SimQ = Pb.SavedQ; SnapCursorToEe(); }
        Playhead = Pb.PlayheadRestore;
        Version++;
    }

    public bool ToggleSimPause()
    {
        if (!Pb.Active) return false;
        Pb.From(Pb.T, !Pb.Paused);
        return Pb.Paused;
    }

    /// <summary>Pause / resume on every arm that plays; at the end of the last round (a step got there) it plays from the start again.</summary>
    public bool? ToggleSimPlay()
    {
        bool over = EachArm(() => !Pb.Active || Pb.Paused && Pb.AtEnd && Pb.LoopsLeft == 0).All(r => r.r);
        return EachArm(() =>
        {
            if (!Pb.Active) return (bool?)null;
            if (over) Pb.T = 0;
            return ToggleSimPause();
        }).Select(r => r.r).FirstOrDefault(r => r != null);
    }

    /// <summary>The times a step stops at: the arm's keyframes (without a path, the animations' and gimbals') and the end.</summary>
    List<double> SimStops(List<(double from, double to)> clock)
    {
        var at = Waypoints.Count >= 2 ? Waypoints.Where(w => w.T != null).Select(w => w.T.Value)
            : AnimatedObjects().SelectMany(o => AKeys(AnimOf(o)).Select(k => KT(k))).Concat(Gimbals.KeyTimes());
        if (Pb.Preview) at = at.Select(t => clock.LastOrDefault(c => c.from <= t + 1e-6).to);
        var o = new List<double>();
        foreach (var t in at.Append(Pb.TEnd).Select(t => Math.Clamp(t, 0, Pb.TEnd)).OrderBy(t => t))
            if (o.Count == 0 || t - o[^1] > 0.005) o.Add(t);
        return o;
    }

    /// <summary>Step forward (dir 1): play to the next keyframe and pause there, from the start when nothing plays. Step back: play
    /// back to the one before. The active arm's keyframes count; the other playing arms go to the same time.</summary>
    public bool StepSimulation(int dir, int loops, double delay, bool preview)
    {
        if (!EachArm(() => Pb.Active).Any(r => r.r) && (dir < 0 || !StartSimulation(loops, delay, preview))) return false;
        var playing = EachArm(() => Pb.Active ? Pb : null).Where(r => r.r != null).ToList();
        var lead = playing.FirstOrDefault(r => r.aid == ActiveArm).r ?? playing[0].r;
        bool round = dir > 0 && lead.NextStop == null;   // at the last keyframe: the first step of the next repeat
        if (round && lead.LoopsLeft == 0) return false;
        if (round) foreach (var (_, p) in playing) { p.T = 0; if (p.LoopsLeft > 0) p.LoopsLeft--; }
        if ((dir > 0 ? lead.NextStop : lead.PrevStop) is not double to) return false;
        foreach (var (_, p) in playing) p.From(p.T, false, Math.Min(to, p.TEnd), dir < 0);
        Version++;
        return true;
    }

    /// <summary>Simulate: every arm with a path plays; the active one also plays animations / gimbals alone.</summary>
    public bool StartSimulation(int loops, double delay, bool preview)
    {
        PlayLoops = loops; PlayDelay = Math.Max(0, delay);
        return EachArm(() => (_loadedArm == _activeArm || Waypoints.Count >= 2) && EnterSimulation(loops, delay, preview)).Any(r => r.r);
    }

    void ApplySimQAt(double t)
    {
        var q = QAt(t, _playSamples);
        if (q == null) return;
        if (!Pb.Preview && !Pb.Back) q = LiveSimQ(t, q);   // the Live aim only follows forwards
        var prevEe = SimEe.P;
        SimQ = q;
        var c = CursorFromEe(SimEe); SimCursorPos = c.P; SimCursorWxyz = c.Q;
        MoveCursorChildren();
        NoteMotion("sim", prevEe, SimEe.P, t);
        Version++;
    }

    /// <summary>The path's last joints are its first (within 0.5°): Repeat plays it on without a jump.</summary>
    public static bool PathCloses(List<(double t, double[] q, Vec3 pos, Quat wxyz)> s) => s is { Count: >= 2 } && MathX.MaxAbsDiff(s[0].q.Take(6).ToArray(), s[^1].q.Take(6).ToArray()) < 0.5 * MathX.Deg;

    /// <summary>One viewer-loop step of the Simulate clock.</summary>
    void TickSimulation()
    {
        if (!Pb.Active || Pb.Paused) return;
        double t = Pb.OriginT + (Pb.Back ? -1 : 1) * (Stopwatch.GetTimestamp() - Pb.WallTicks) / (double)Stopwatch.Frequency;
        if (Pb.StopAt is double stop && (Pb.Back ? t <= stop : t >= stop))
        {
            t = Pb.T = stop;
            if (!Pb.Preview) Playhead = stop;
            ApplySimQAt(stop);
            Pb.From(stop, true);
            return;
        }
        if (t >= Pb.TEnd + Pb.LoopDelay)
        {
            if (Pb.LoopsLeft != 0)
            {
                if (Pb.LoopsLeft > 0) Pb.LoopsLeft--;
                // a path that ends where it starts loops on without a jump: the Live aim carries on as it was
                if (_simAimer != null && PathCloses(_playSamples)) _simAimer.Wrap(Pb.T);
                Pb.OriginT = 0; Pb.WallTicks = Stopwatch.GetTimestamp(); t = 0;
            }
            else { Pb.T = Pb.TEnd; ApplySimQAt(Pb.TEnd); ExitSimulation(false); return; }
        }
        Pb.T = Math.Min(t, Pb.TEnd);
        if (!Pb.Preview) Playhead = Pb.T;
        ApplySimQAt(Pb.T);
    }

    /// <summary>The playhead moved while stopped: show the sim arm at that time.</summary>
    public void SeekPlayhead(double t)
    {
        Playhead = Math.Max(0, t);
        if (Pb.Active) { Pb.From(Playhead, Pb.Paused || Pb.StopAt != null); ApplySimQAt(Playhead); return; }   // a step under way ends here
        if (IsSimPlayable && !Rp.Active)
        {
            var q = QAt(Playhead);
            if (q != null) { SimQ = q; SnapCursorToEe(); MoveCursorChildren(); }
        }
        Version++;
    }

    /// <summary>The playhead the timeline shows: a repeating Live stream's time runs on, so it shows the path time
    /// (TickRealPath sets Playhead from Streamer.PathTime), which loops back with each repeat.</summary>
    public double? PlayheadNow() => _run.Active ? (_run.Single ? Playhead : _run.T) : Pb.Active && !Pb.Preview ? Pb.T : Rp.Active ? (Rp.Live && !Rp.Preview ? Playhead : Rp.T) : Playhead;

    // ------------------------------------------------------------ speed graph
    Dictionary<string, (Vec3 p, double t)?> _lastMotion = new() { ["sim"] = null, ["real"] = null };
    public double LinSim, LinReal;
    /// <summary>The real arm's joints read during the last real run, (seconds since Run, q): for the speed export.</summary>
    public List<(double t, double[] q)> RealTrace = new();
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

    /// <summary>Every arm's connection, for the emergency stop: it must not wait for the state lock.</summary>
    readonly System.Collections.Concurrent.ConcurrentDictionary<string, RobotArcs> _bots = new();

    /// <summary>Real-arm thread body (real_robot_updater): for every arm, connect, read joints ~25 Hz, reconnect when lost.
    /// RPC runs outside the lock, on the arm's own connection.</summary>
    public void RealArmLoop(CancellationToken stop)
    {
        while (!stop.IsCancellationRequested)
        {
            List<string> ids; lock (Lock) ids = ArmIds.ToList();
            foreach (var gone in _bots.Keys.Except(ids)) _bots.TryRemove(gone, out _);
            foreach (var aid in ids)
            {
                RobotArcs bot; RealLink link;
                lock (Lock) { if (!ArmExists(aid)) continue; using (UsingArm(aid)) { bot = Robot; link = _realLink; } _bots[aid] = bot; }
                try { RealStep(aid, bot, link); } catch (Exception e) { Log.Info("real pose update: " + e.Message); }
            }
            Thread.Sleep(40);
        }
    }

    void RealStep(string aid, RobotArcs bot, RealLink link)
    {
        if (string.IsNullOrWhiteSpace(bot.Ip)) return;   // an added arm stays sim only until it has an IP
        if (!bot.HasConnected)
        {
            if (link.WasUp) { lock (Lock) using (UsingArm(aid)) { if (Robot == bot) { RealQ = null; ArmState = null; Version++; } } Log.Info($"real arm: link lost ({ArmName(aid)})"); link.WasUp = false; }
            if (Now >= link.NextTry) { bot.Connect(1500); link.NextTry = Now + 2.0; }
            if (!bot.HasConnected) return;
        }
        var q = bot.GetJoints();
        JsonObject state = null;
        if (Now >= link.NextState) { link.NextState = Now + 0.5; state = bot.ReadState(); }
        lock (Lock)
        {
            if (!ArmExists(aid)) return;
            if (state != null) using (UsingArm(aid)) if (Robot == bot) { if (ArmState?.ToJsonString() != state.ToJsonString()) { if (ArmState == null || Str0(ArmState["state"]) != Str0(state["state"])) Log.Info($"real arm: {state["state"]} ({state["robot_mode"]} / {state["safety_mode"]})"); ArmState = state; Version++; } }
            using (UsingArm(aid))
            {
                if (Robot != bot || q == null || q.Length < Kin.Dof) return;
                var prev = RealQ == null ? (Vec3?)null : Kin.Fk(RealQ).P;
                RealQ = q.Take(Kin.Dof).ToArray();
                var cur = Kin.Fk(RealQ).P;
                if (prev is Vec3 p) NoteMotion("real", p, cur, Now);
                AfterburnerPush(Kin.Fk(RealQ).P);
                if (Rp.Active && RealTrace.Count < 60000) RealTrace.Add(((Stopwatch.GetTimestamp() - Rp.StartTicks) / (double)Stopwatch.Frequency, (double[])RealQ.Clone()));
                if (!link.WasUp) { Log.Info($"real arm: reading joints ({ArmName(aid)})"); link.WasUp = true; if (!EditsLocked && Waypoints.Count == 0) SnapSimToReal(); }
                if (Holding && _holdQ != null && MathX.MaxAbsDiff(RealQ, _holdQ) < 0.012) HoldArrived = true;
                Version++;
            }
        }
    }

    static string Str0(JsonNode n) => n?.ToString();

    public bool SnapSimToReal()
    {
        Gimbals.SnapToReal();
        if (RealQ == null || SimBusy) return false;
        SimQ = (double[])RealQ.Clone(); SnapCursorToEe(); MoveCursorChildren();
        return true;
    }

    // ------------------------------------------------------------ hold to move (Move / Go to start)
    public (double jvel, double jacc) HoldMoveLimits()
    {
        double f = 0.6;
        return (VmaxRad.Min() * f, AmaxRad.Min() * f);
    }

    /// <summary>Go to the path start: the gimbals go to their first frame too (once the arm has stopped).</summary>
    public bool GoToPathStart()
    {
        Gimbals.GoToInitialPose();
        var q0 = FirstPathQ();
        return q0 != null && StartHoldMove(q0, "fk");
    }

    public bool StartHoldMove(double[] q, string mode)
    {
        if (!Robot.HasConnected) { Log.Info("hold move: no robot"); return false; }
        if (ProgramOnReal) { Log.Info("hold move: a program is running"); return false; }
        _holdFollows = q == null;   // Move: jogging the sim arm meanwhile re-aims it (FollowReal); a hold to a point keeps its point
        q ??= SimQ;
        bool resend = Holding && _holdQ != null;
        _holdQ = (double[])q.Clone(); _holdMode = "fk"; HoldArrived = false;
        var target = _holdQ; var bot = Robot;
        double v = Math.Min(HoldVel, VmaxRad.Min()), a = Math.Min(HoldAcc, AmaxRad.Min());
        Holding = true;
        // the pendant's speed % scales this move: it is never overridden here
        bot.Enqueue(() =>
        {
            if (!resend) bot.StartMove();
            bot.MoveJoint(target, a, v);
            Log.Info($"hold move start fk (v {v / MathX.Deg:F0}°/s, a {a / MathX.Deg:F0}°/s², pendant {(bot.Fraction ?? 1) * 100:F0}%)");
        });
        return true;
    }

    public void StopHoldMove()
    {
        if (!Holding) return;
        Holding = false;
        // decelerate at the move's own acceleration: a short press no longer slams to a quick stop
        double a = Math.Min(HoldAcc, AmaxRad.Min()) * Math.Max(0.2, Robot.Fraction ?? 1);
        var bot = Robot;
        bot.Enqueue(() => bot.SoftStop(a));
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
        return q0 != null && RealQ != null && MathX.MaxAbsDiff(q0, RealQ) < 2 * MathX.Deg && Gimbals.AtInitialPose().ok;
    }

    /// <summary>Preview runs: the baked tool path at a slow, even speed.</summary>
    List<(double t, double[] q, Vec3 pos, Quat wxyz)> PreviewSamples(List<(double t, double[] q, Vec3 pos, Quat wxyz)> s, List<(double from, double to)> clock = null)
    {
        clock?.Add((s[0].t, 0));
        var o = new List<(double, double[], Vec3, Quat)> { s[0] };
        var vmax = VmaxRad; double t = 0;
        for (int i = 1; i < s.Count; i++)
        {
            double d = (s[i].pos - o[^1].Item3).Length;
            double jd = Enumerable.Range(0, Kin.Dof).Max(j => Math.Abs(s[i].q[j] - o[^1].Item2[j]) / (0.3 * vmax[j]));
            if (d < 0.0005 && jd < 0.05 * MathX.Deg) continue;
            t += Math.Max(d / Math.Max(0.01, PreviewMps), jd);
            clock?.Add((s[i].t, t));
            o.Add((t, s[i].q, s[i].pos, s[i].wxyz));
        }
        return o;
    }

    public bool UploadRealPath(int loops, double delay, bool preview)
    {
        if (Waypoints.Count < 2 && !preview && Gimbals.TEnd() != null)
        {
            // gimbal-only timeline: "upload" sends the gimbals to their initial pose
            if (!Gimbals.TracksOk()) { Rp.Phase = Gimbals.TracksBaked() ? Gimbals.SpeedSummary() : "bake first (the gimbal frames changed)"; return false; }
            if (!Gimbals.SoloUpload(loops, delay)) { Rp.Phase = "the real gimbal is not reading"; return false; }
            return true;
        }
        if (!preview && !Gimbals.TracksOk()) { Rp.Phase = Gimbals.TracksBaked() ? Gimbals.SpeedSummary() : "bake first (the gimbal frames changed)"; return false; }
        if (!Robot.HasConnected) { Rp.Phase = "robot offline"; return false; }
        if (!IsRunnable && !preview) { Rp.Phase = "bake first"; return false; }
        if (Rp.Uploading || Rp.Active) return false;
        var s = ExecSamples();
        if (s.Count < 2) return false;
        if (preview) s = PreviewSamples(s);
        Rp.Samples = s; Rp.Uploading = true; Rp.Uploaded = false; Rp.Preview = preview; Rp.Phase = "uploading"; Rp.Error = null;
        Rp.LoopsLeft = loops; Rp.LoopDelay = delay; Rp.TEnd = s[^1].t; Rp.T = 0;
        Rp.Live = LiveEnabled && !preview && LiveSpecs().Count > 0;
        if (LiveEnabled && !preview && !Rp.Live) Log.Info("real run: Live is on but the path has no Look At spans at the Primary target: using the controller's path buffer");
        if (Rp.Live) { PrepareLiveStream(); return true; }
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

    /// <summary>A Live run: no upload, the app streams the path at Fire. With Real Time Motion "stream_process"
    /// the stream gets its own controller connection, opened now.</summary>
    void PrepareLiveStream()
    {
        LiveStreamStop();
        bool own = Tune("stream_process") >= 0.5;
        string ip = Robot.Ip; int port = Robot.Port;
        new Thread(() =>
        {
            RobotArcs bot = null;
            if (own)
            {
                try { bot = new RobotArcs(ip, port); if (!bot.Connect(3000)) { bot = null; Log.Info("live run: second connection failed, streaming from the app's"); } }
                catch (Exception e) { bot = null; Log.Info("live run: second connection failed: " + e.Message); }
            }
            lock (Lock)
            {
                if (!Rp.Uploading) { bot?.Close(); return; }   // stopped meanwhile
                _streamBot = bot; Rp.Uploading = false; Rp.Uploaded = true; Rp.Phase = "ready to stream";
            }
            Log.Info("real path ready to stream (Live Look At), n " + Rp.Samples.Count + ", sender " + (bot != null ? "own connection" : "app"));
        }) { IsBackground = true, Name = "live_prepare" }.Start();
    }

    public string FireRealPath()
    {
        if (!Rp.Uploaded && Gimbals.SoloRealStatus() is JsonObject solo) return Gimbals.SoloRealStart() ? null : Sim.Truthy(solo["uploading"]) ? "the gimbal is still moving to its initial pose" : "not uploaded";
        if (!Rp.Uploaded) return "not uploaded";
        if (!RealAtStart()) return "not at start pose";
        if (_jog.Jogging) return "let go of the arm first";
        if (Rp.Live)
        {
            // Repeat streams on without stopping when the path ends where it starts; otherwise it plays once
            int loops = Rp.LoopsLeft;
            if (loops != 0 && !PathCloses(Rp.Samples)) { Log.Info("live run: Repeat needs a path that ends where it starts: playing once"); loops = 0; }
            Rp.LoopsLeft = 0;
            var bot = _streamBot ?? Robot; bool own = _streamBot != null; _streamBot = null;
            _streamer = new Streamer(this, bot, own, Rp.Samples.Select(x => (x.t, x.q)).ToList(), loops, Rp.LoopDelay);
            try { _streamer.Start(); } catch (Exception e) { _streamer = null; return e.Message; }
            Rp.Active = true; Rp.Paused = false; Rp.Phase = "streaming"; Rp.T = 0; Rp.StartTicks = Stopwatch.GetTimestamp(); RealTrace = new();
            Log.Info("live run start (" + _streamer.Sender + ")");
            return null;
        }
        try { Robot.RunPathBuffer("rec"); }
        catch (Exception e) { return e.Message; }
        Rp.Active = true; Rp.Paused = false; Rp.Phase = "running"; Rp.T = 0; Rp.StartTicks = Stopwatch.GetTimestamp(); RealTrace = new();
        Log.Info("real run start");
        return null;
    }

    public void PauseRealPath()
    {
        if (!Rp.Active && Gimbals.SoloPause() != null) return;
        if (!Rp.Active) return;
        if (Rp.Live) { StopRealPath(); return; }   // a stream cannot pause: stop it
        Robot.PauseMove(); Rp.Active = false; Rp.Paused = true; Rp.Phase = "paused";
    }

    public void StopRealPath()
    {
        if (ProgramOnReal) { StopProgram(); return; }
        Gimbals.SoloStop();
        bool had = Rp.Active || Rp.Uploaded || Rp.Uploading;
        Rp.Active = false; Rp.Paused = false; Rp.Uploaded = false; Rp.Phase = had ? "stopped" : "";
        if (Rp.Live) { Rp.Uploading = false; LiveStreamStop(); return; }
        var bot = Robot;
        ThreadPool.QueueUserWorkItem(_ => { bot.AbortPathBuffer("rec"); bot.RestoreSpeed(); });
    }

    public void Halt()
    {
        StopProgram();
        ExitSimulation(false);
        StopRealPath();
        StopHoldMove();
    }

    void TickRealPath()
    {
        if (!Rp.Active) return;
        Rp.T = (Stopwatch.GetTimestamp() - Rp.StartTicks) / (double)Stopwatch.Frequency;
        if (!Rp.Preview) Playhead = Math.Min(Rp.T, Rp.TEnd);
        if (Rp.Live)
        {
            var st = _streamer;
            if (st == null) { Rp.Active = false; return; }
            if (!Rp.Preview) Playhead = st.PathTime(Math.Max(0, Rp.T - Streamer.LeadPoints * Streamer.Dt));
            if (st.QLast is double[] ql) { var pe = SimEe.P; SimQ = Kin.Clamp(ql.Take(Kin.Dof).ToArray()); var c = CursorFromEe(SimEe); SimCursorPos = c.P; SimCursorWxyz = c.Q; NoteMotion("sim", pe, SimEe.P, Rp.T); Version++; }
            if (!string.IsNullOrEmpty(st.Error)) { Rp.Active = false; Rp.Uploaded = false; Rp.Phase = "stream stopped: " + st.Error; Rp.Error = st.Error; LiveStreamStop(); }
            else if (st.Done || !st.Running) { Rp.Active = false; Rp.Uploaded = false; Rp.Phase = "done"; LiveStreamStop(); Log.Info("real run finished (streamed)"); }
            return;
        }
        // the sim arm plays the uploaded points on the run's clock, so the speed graph draws planned and real side by side
        if (Rp.Samples is { Count: >= 2 } rs && QAt(Math.Min(Rp.T, Rp.TEnd), rs) is double[] sq)
        {
            var pe = SimEe.P;
            SimQ = sq; var c = CursorFromEe(SimEe); SimCursorPos = c.P; SimCursorWxyz = c.Q; MoveCursorChildren();
            NoteMotion("sim", pe, SimEe.P, Rp.T);
            Version++;
        }
        if (Rp.T > Rp.TEnd + 0.5 && Robot.GetExecId() == -1)
        {
            if (Rp.LoopsLeft != 0 && RealAtStart())
            {
                if (Rp.LoopsLeft > 0) Rp.LoopsLeft--;
                Rp.Active = false; FireRealPath();
                return;
            }
            Rp.Active = false; Rp.Phase = "done"; Rp.Uploaded = false;
            var bot = Robot; ThreadPool.QueueUserWorkItem(_ => bot.RestoreSpeed());   // back to the pendant's speed %
            Log.Info("real run finished");
        }
    }

    /// <summary>The viewer loop's work each tick (robot_sim_run main loop): clocks and bake requests.</summary>
    public void Tick()
    {
        // every arm plays and runs its own path (robot_sim_run per arm)
        if (_armList.Count > 1) foreach (var aid in ArmIds) using (UsingArm(aid)) { TickSimulation(); TickRealPath(); }
        else { TickSimulation(); TickRealPath(); }
        TickCameras();
        TickComponents();
    }
}
