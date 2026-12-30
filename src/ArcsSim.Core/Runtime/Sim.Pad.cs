using System.Diagnostics;
using System.Text.Json.Nodes;
using ArcsSim.MathUtil;

namespace ArcsSim.Runtime;

/// <summary>
/// Game controller jogging (deck_webui.py, shared with the Steam Deck edition). The pad reader
/// (Desktop/Gamepad.cs) calls <see cref="PadStep"/> from its own thread with the sticks in -1..1:
/// lin = (x, y, z) at Stick speed, rot = (roll, pitch, yaw) at Rotation speed, always along / about
/// the robot base's axes, turning about the tool point. "sim" moves the Sim Arm Cursor (the step is
/// dropped when IK has no answer); "real" jogs the real arm with the Real jog command (servoJoint,
/// speedLine or speedJoint), ramped over Real ramp time, and shows the sim at the real arm when let go.
/// </summary>
public sealed partial class Sim
{
    /// <summary>Jog speed at full input and 100%: AUBO's moveLine default (0.25 m/s) and Move to Pose's joint speed (60°/s).
    /// Scaled by PadFraction, the Move to Pose speed % (the teach pendant's %, or the held speed override).</summary>
    public const double JogLinTop = 0.25, JogRotTopDps = 60;
    public volatile float PadFraction = 1;
    public double PadLinAcc = 0.5, PadRotAccDps = 90;
    double PadLinMps => JogLinTop * Math.Clamp(PadFraction, 0.01, 1);
    double PadRotDps => JogRotTopDps * Math.Clamp(PadFraction, 0.01, 1);
    double[] _simV = new double[6];
    /// <summary>The sim cursor is still slowing down after the inputs were let go (keep calling PadStep with zeros).</summary>
    public volatile bool PadCoasting;
    public string PadRealMethod = "servoJoint";
    public static readonly string[] PadRealMethods = { "servoJoint", "speedLine", "speedJoint" };
    public string PadTarget = "sim", PadError = "";
    /// <summary>The controller the reader found (set by Desktop/Gamepad.cs): connected, name, type, family, labels, error, seen.</summary>
    public static JsonObject PadDevice = new() { ["connected"] = false, ["started"] = false, ["name"] = "", ["error"] = "" };
    public bool PadIkFail;
    bool _padDirty; double _padLastFollow;

    void ApplyPadSettings(JsonObject st)
    {
        PadLinAcc = Math.Clamp(Settings.Num(st, "jog_lin_acc", 0.5), 0.01, 10);
        PadRotAccDps = Math.Clamp(Settings.Num(st, "jog_rot_acc", 90), 1, 2000);
        var m = Settings.Str(st, "deck_real_jog", "servoJoint");
        PadRealMethod = PadRealMethods.Contains(m) ? m : "servoJoint";
    }

    /// <summary>Which arm the sticks drive (call under Lock). Real starts from where the real arm is.</summary>
    public string SetPadTarget(string mode)
    {
        mode = mode == "toggle" ? (PadTarget == "real" ? "sim" : "real") : mode == "real" ? "real" : "sim";
        PadError = "";
        if (mode == "real")
        {
            if (!RobotConnected) { PadError = "robot not connected"; return PadTarget; }
            _padDirty = false;
        }
        else if (PadTarget == "real") ThreadPool.QueueUserWorkItem(_ => RealJogStop());
        PadTarget = mode;
        Log.Info("controller: sticks drive the " + mode + " bot");
        return mode;
    }

    /// <summary>One jog tick: lin / rot in -1..1 (the speed is that fraction of the Move to Pose speed; the
    /// speed moves toward it at no more than the jog accelerations), or null once when everything has stopped.</summary>
    public void PadStep(double[] lin, double[] rot, double dt)
    {
        if (PadTarget == "real" || _jog.Jogging) { _simV = new double[6]; PadCoasting = false; RealStep(lin, rot, dt); return; }
        lock (Lock)
        {
            if (lin == null)
            {
                // let go: the real arm (while Hold to move is held) goes to where the sim cursor stopped
                _simV = new double[6]; PadCoasting = false;
                PadIkFail = false;
                FollowReal(true);
                return;
            }
            if (EditsLocked) { _simV = new double[6]; PadCoasting = false; return; }
            var v = RampTo(_simV, Twist(lin, rot), dt);
            bool moving = v.Any(x => Math.Abs(x) > 1e-6);
            PadCoasting = moving;
            if (!moving) { _simV = v; return; }
            bool ok = JogSimCursor(v, dt);
            PadIkFail = !ok;
            _simV = ok ? v : new double[6];
            if (ok) { _padDirty = true; FollowReal(false); }
        }
    }

    bool JogSimCursor(double[] v, double dt)
    {
        var bq = ArmBase.Q;
        var d = new Vec3(v[0], v[1], v[2]) * dt;
        var rv = new Vec3(v[3], v[4], v[5]) * dt;
        var pos1 = SimCursorPos + bq.Rotate(d);
        var r1 = (Quat.FromRotVec(bq.Rotate(rv)) * SimCursorWxyz).Normalized();
        var q = IkToPose(EeFromCursor(pos1, r1), SimQ);
        if (q == null) return false;
        SimQ = q; SimCursorPos = pos1; SimCursorWxyz = r1;
        MoveCursorChildren();
        Version++;
        return true;
    }

    /// <summary>While Hold to move is held, keep the real arm aimed at the jogged sim pose.</summary>
    void FollowReal(bool force)
    {
        if (!_padDirty || !Holding || !_holdFollows) return;
        double now = Now;
        if (!force && now - _padLastFollow < 0.25) return;
        _padLastFollow = now; _padDirty = false;
        StartHoldMove(null, "fk");
    }

    // ---------------------------------------------------------------- real jog
    const double RealSpeedT = 1.0, RealKeepS = 0.8, RealStepTilt = 0.1, RealJAcc = 2.0, RealLookaheadS = 0.25, RealMaxQd = 1.0;
    const double ServoPeriod = 0.02, ServoLookahead = 0.1, ServoGain = 200, ServoLeadMax = 0.08;
    const int ServoLeadEvery = 10;
    const double ServoSettleMaxS = 1.5, ServoSettleRad = 0.001;

    sealed class JogState
    {
        public volatile bool Jogging; public bool Blocked;
        public double[] V = new double[6];
        public double[] Pose, Q;
        public int? Ret; public bool Hold;
        public (int, int, int, int, int, int)? Sent; public double SentT;
        public volatile double[] Want;
        public Thread Stream;
    }
    readonly JogState _jog = new();

    double[] Twist(double[] lin, double[] rot) => new[]
    {
        lin[0] * PadLinMps, lin[1] * PadLinMps, lin[2] * PadLinMps,
        rot[0] * PadRotDps * MathX.Deg, rot[1] * PadRotDps * MathX.Deg, rot[2] * PadRotDps * MathX.Deg,
    };

    (double lin, double ang) Accels() => (PadLinAcc, PadRotAccDps * MathX.Deg);

    /// <summary>Move the real jog speed toward xd by at most the jog accelerations over dt.</summary>
    double[] Ramp(double[] xd, double dt) => _jog.V = RampTo(_jog.V, xd, dt);

    /// <summary>v moved toward xd by at most the jog accelerations over dt (linear and angular parts each): a stick
    /// moved slower than that is followed as it is, faster is limited to it.</summary>
    double[] RampTo(double[] v, double[] xd, double dt)
    {
        var (la, aa) = Accels();
        var o = (double[])v.Clone();
        foreach (var (a0, acc) in new[] { (0, la), (3, aa) })
        {
            double dx = xd[a0] - v[a0], dy = xd[a0 + 1] - v[a0 + 1], dz = xd[a0 + 2] - v[a0 + 2];
            double n = Math.Sqrt(dx * dx + dy * dy + dz * dz), top = acc * Math.Max(dt, 0), k = n <= top ? 1 : top / n;
            o[a0] = v[a0] + dx * k; o[a0 + 1] = v[a0 + 1] + dy * k; o[a0 + 2] = v[a0 + 2] + dz * k;
        }
        return o;
    }

    void RealStep(double[] lin, double[] rot, double dt)
    {
        if (lin == null && PadTarget == "real" && PadRealMethod == "servoJoint" && _jog.Jogging && !_jog.Blocked)
        {
            _jog.Want = null;   // the stream slows down, stops and shows the arm by itself
            return;
        }
        if (lin == null || PadTarget != "real")
        {
            RealJogStop();
            // the sim bot stays where it is: jogging the real arm never moves it
            return;
        }
        if (ProgramOnReal || Rp.Active) return;   // a block program or a path has the arm
        if (!RobotConnected)
        {
            RealJogStop();
            lock (Lock) { PadTarget = "sim"; PadError = "robot disconnected: back to Sim"; }
            return;
        }
        try { RealJog(lin, rot, dt); }
        catch (Exception e) { Log.Error("real jog", e); RealJogStop(); }
    }

    void RealBegin()
    {
        Robot.PrepareJog();
        var pose = Robot.GetTcpPose(); var q = Robot.GetJoints();
        _jog.V = new double[6]; _jog.Ret = null; _jog.Sent = null; _jog.SentT = 0; _jog.Hold = false; _jog.Blocked = false;
        _jog.Pose = pose?.Take(6).ToArray(); _jog.Q = q?.Take(6).ToArray();
        if (PadRealMethod == "servoJoint") Robot.ServoMode(true);
        Log.Info("real jog: start with " + PadRealMethod);
    }

    void RealJog(double[] lin, double[] rot, double dt)
    {
        if (!_jog.Jogging) { _jog.Jogging = true; RealBegin(); }
        if (_jog.Blocked) return;
        var xd = Twist(lin, rot);
        if (PadRealMethod == "servoJoint")
        {
            _jog.Want = xd;
            if (_jog.Stream == null || !_jog.Stream.IsAlive)
            {
                _jog.Stream = new Thread(ServoStream) { IsBackground = true, Name = "pad-servo", Priority = ThreadPriority.AboveNormal };
                _jog.Stream.Start();
            }
            return;
        }
        // speed commands restart the controller's move: re-send only when the sticks move a step, or every RealKeepS
        var all = lin.Concat(rot).Select(v => (int)Math.Round(v / RealStepTilt)).ToArray();
        var key = (all[0], all[1], all[2], all[3], all[4], all[5]);
        double now = Now;
        if (_jog.Sent == key && now - _jog.SentT < RealKeepS) return;
        _jog.Sent = key; _jog.SentT = now;
        int ret = PadRealMethod == "speedJoint" ? SpeedJointAhead(xd) : Robot.SpeedLine(xd, Accels().lin, RealSpeedT);
        if (ret != 0 && ret != _jog.Ret) { Log.Info($"real jog: {PadRealMethod} returned {ret}"); PadError = $"{PadRealMethod} returned {ret}"; }
        _jog.Ret = ret;
    }

    /// <summary>The controller's IK of the base-frame TCP pose moved dt along twist xd.</summary>
    (double[] target, double[] q) IkAhead(double[] pose, double[] xd, double dt, double[] seed)
    {
        var p = new Vec3(pose[0] + xd[0] * dt, pose[1] + xd[1] * dt, pose[2] + xd[2] * dt);
        var r = (Quat.FromRotVec(new Vec3(xd[3], xd[4], xd[5]) * dt) * Quat.FromRpy(pose[3], pose[4], pose[5])).Normalized();
        var e = r.ToRpy();
        var target = new[] { p.X, p.Y, p.Z, e.X, e.Y, e.Z };
        return (target, Robot.GetIK(target, seed));
    }

    int SpeedJointAhead(double[] xd)
    {
        var q = Robot.GetJoints(); var pose = Robot.GetTcpPose();
        if (q == null || pose == null) return -1;
        var (_, qt) = IkAhead(pose, xd, RealLookaheadS, q);
        if (qt == null) return -1;
        var qd = new double[6];
        for (int j = 0; j < 6; j++) { var dq = qt[j] - q[j]; dq = (dq + Math.PI) % (2 * Math.PI); if (dq < 0) dq += 2 * Math.PI; qd[j] = (dq - Math.PI) / RealLookaheadS; }
        double top = qd.Max(Math.Abs);
        if (top > RealMaxQd) for (int j = 0; j < 6; j++) qd[j] *= RealMaxQd / top;
        return Robot.SpeedJoint(qd, RealJAcc, RealSpeedT);
    }

    /// <summary>servoJoint stream: every period, ramp toward the wanted speed, move the target pose one period
    /// along it and send its joints; once let go and stopped, leave servo mode and show the arm.</summary>
    void ServoStream()
    {
        var sw = Stopwatch.StartNew(); double next = 0; int k = 0;
        try
        {
            while (true)
            {
                var want = _jog.Want;
                var xd = Ramp(want ?? new double[6], ServoPeriod);
                if (want == null && Math.Sqrt(xd.Sum(v => v * v)) < 1e-5)
                {
                    ServoSettle();
                    if (_jog.Want == null) break;   // pressed again while settling: carry on jogging
                    next = sw.Elapsed.TotalSeconds; continue;
                }
                if (!RobotConnected || _jog.Pose == null || _jog.Q == null) break;
                if (k % ServoLeadEvery == 0)
                {
                    var now = Robot.GetTcpPose();
                    double lead = now == null ? 0 : Math.Sqrt(Enumerable.Range(0, 3).Sum(i => (now[i] - _jog.Pose[i]) * (now[i] - _jog.Pose[i])));
                    _jog.Hold = lead > ServoLeadMax;
                }
                if (!_jog.Hold && xd.Any(v => Math.Abs(v) > 1e-9))
                {
                    var (target, q) = IkAhead(_jog.Pose, xd, ServoPeriod, _jog.Q);
                    if (q != null) { _jog.Pose = target; _jog.Q = q; }
                }
                int ret = Robot.ServoJoint(_jog.Q, ServoPeriod, ServoLookahead, ServoGain);
                if (ret != 0 && ret != _jog.Ret) { Log.Info("real jog: servoJoint returned " + ret); PadError = "servoJoint returned " + ret; }
                _jog.Ret = ret;
                k++;
                next += ServoPeriod;
                if (sw.Elapsed.TotalSeconds - next > ServoPeriod) next = sw.Elapsed.TotalSeconds;
                while (sw.Elapsed.TotalSeconds < next) { var left = next - sw.Elapsed.TotalSeconds; if (left > 0.002) Thread.Sleep(1); else Thread.SpinWait(50); }
            }
        }
        catch (Exception e) { Log.Error("real jog: servo stream", e); }
        _jog.V = new double[6]; _jog.Want = null;
        Robot.ServoMode(false);
        Robot.RestoreSpeed();
        _jog.Jogging = false;
    }

    /// <summary>After the ramp down the arm still trails the last target (servoJoint's lookahead): keep sending that
    /// target until the joints have reached it, so leaving servo mode doesn't stop the arm short (the hard stop the user
    /// heard at the end of every jog, whatever the deceleration).</summary>
    void ServoSettle()
    {
        if (_jog.Q == null || !RobotConnected) return;
        var sw = Stopwatch.StartNew(); double next = 0; int k = 0, still = 0;
        double[] prev = null;
        while (sw.Elapsed.TotalSeconds < ServoSettleMaxS && _jog.Want == null && RobotConnected)
        {
            Robot.ServoJoint(_jog.Q, ServoPeriod, ServoLookahead, ServoGain);
            if (k++ % 3 == 0)
            {
                var q = Robot.GetJoints();
                if (q != null)
                {
                    double off = Enumerable.Range(0, 6).Max(j => Math.Abs(q[j] - _jog.Q[j]));
                    double moved = prev == null ? double.MaxValue : Enumerable.Range(0, 6).Max(j => Math.Abs(q[j] - prev[j]));
                    prev = q;
                    still = off < ServoSettleRad && moved < ServoSettleRad * 0.2 ? still + 1 : 0;
                    if (still >= 3) break;   // there and not moving for three checks in a row
                }
            }
            next += ServoPeriod;
            while (sw.Elapsed.TotalSeconds < next) { var left = next - sw.Elapsed.TotalSeconds; if (left > 0.002) Thread.Sleep(1); else Thread.SpinWait(50); }
        }
    }

    void RealJogStop()
    {
        if (!_jog.Jogging) return;
        if (PadRealMethod == "servoJoint" && !_jog.Blocked)
        {
            _jog.Want = null;
            var t = _jog.Stream;
            if (t != null && t.IsAlive && t != Thread.CurrentThread) t.Join(TimeSpan.FromSeconds(Math.Max(PadLinMps / PadLinAcc, PadRotDps / PadRotAccDps) + 2));
            _jog.Jogging = false;
            return;
        }
        _jog.Jogging = false;
        var (la, aa) = Accels();
        // one stop at the jog's own deceleration: stopJoint straight after stopLine cut the line stop short at 3 rad/s²
        if (PadRealMethod == "speedJoint") Robot.StopJoint(RealJAcc);
        else Robot.StopLine(la, aa);
        Robot.RestoreSpeed();
    }

    public JsonObject PadStatus() => new()
    {
        ["controller"] = PadDevice.DeepClone(), ["started"] = PadDevice["started"]?.DeepClone(),
        ["target"] = PadTarget, ["error"] = PadError, ["ik_fail"] = PadIkFail, ["jogging"] = _jog.Jogging,
        ["settings"] = new JsonObject { ["jog_lin_mps"] = PadLinMps, ["jog_rot_dps"] = PadRotDps, ["jog_lin_acc"] = PadLinAcc, ["jog_rot_acc"] = PadRotAccDps, ["deck_real_jog"] = PadRealMethod },
    };
}
