using System.Text.Json.Nodes;
using ArcsSim.MathUtil;

namespace ArcsSim.Robot;

/// <summary>
/// One AUBO controller (port of arcscontrol.RobotArcs). Every method is safe
/// to call while offline: reads return null and moves are dropped.
/// </summary>
public sealed class RobotArcs
{
    public string Ip, User = "aubo", Pwd = "123456";
    public int Port;
    ArcsRpcClient _c;
    string _name;
    volatile bool _connecting;
    (double[] v, double[] a)? _limits;
    public bool SmoothBuffer = true;

    public RobotArcs(string ip = "192.168.2.124", int port = 30004) { Ip = ip; Port = port; }

    public bool HasConnected => _c != null && _c.Connected && _name != null;

    string M(string fn) => _name + ".MotionControl." + fn;
    string S(string fn) => _name + ".RobotState." + fn;
    string C(string fn) => _name + ".RobotConfig." + fn;
    string Mg(string fn) => _name + ".RobotManage." + fn;
    static JsonArray A(IEnumerable<double> v) => new(v.Select(x => (JsonNode)JsonValue.Create(x)).ToArray());

    public bool SetAddress(string ip, int? port)
    {
        ip = string.IsNullOrWhiteSpace(ip) ? Ip : ip.Trim();
        int p = port ?? Port;
        if (ip == Ip && p == Port) return false;
        Log.Info($"arcscontrol: robot address {Ip} -> {ip} {p}");
        Ip = ip; Port = p; Drop();
        return true;
    }

    public void Drop() { var c = _c; _c = null; _name = null; _limits = null; try { c?.Disconnect(); } catch { } }

    public bool Connect(int timeoutMs = 3000)
    {
        if (HasConnected) return true;
        if (_connecting) return false;
        _connecting = true;
        try
        {
            Drop();
            var c = new ArcsRpcClient();
            if (!c.Connect(Ip, Port, timeoutMs)) return false;
            try { c.Call("SystemInfo.getInterfaceVersionCode"); } catch { }
            c.Login(User, Pwd);
            var names = c.Call("getRobotNames") as JsonArray;
            if (names == null || names.Count == 0) { Log.Info("arcscontrol: no robots on controller"); c.Disconnect(); return false; }
            _c = c; _name = names[0].ToString();
            // the speed fraction is the teach pendant's speed %: read it, never override it on connect
            try { Fraction = (double)_c.Call(M("getSpeedFraction")); } catch { Fraction = null; }
            try { _c.Call(C("setTcpOffset"), new JsonObject { ["offset"] = A(new double[6]) }); } catch { }
            try { _limits = ReadLimits(); } catch { _limits = null; }
            Log.Info("arcscontrol: RPC connected " + Ip);
            return true;
        }
        catch (Exception e) { Log.Info("arcscontrol: " + e.Message); Drop(); return false; }
        finally { _connecting = false; }
    }

    public bool Reconnect() => HasConnected || Connect(2000);
    public void Close() => Drop();

    JsonNode Call(string m, JsonObject a = null, int? to = null)
    {
        var c = _c;
        if (c == null) throw new IOException("robot offline");
        try { return c.Call(m, a, to); }
        catch (IOException) { Drop(); throw; }
    }

    static double[] Arr(JsonNode n) => n is JsonArray a ? a.Select(x => (double)x).ToArray() : null;

    (double[], double[])? ReadLimits()
    {
        foreach (var (vn, an) in new[] { ("getLimitJointMaxSpeeds", "getLimitJointMaxAccelerations"), ("getJointMaxSpeeds", "getJointMaxAccelerations") })
        {
            try
            {
                var v = Arr(Call(C(vn))); var a = Arr(Call(C(an)));
                if (v == null || a == null || v.Length < 6 || a.Length < 6 || v.Min() <= 0 || a.Min() <= 0) continue;
                if (v.Max() > 20) { v = v.Select(x => x * MathX.Deg).ToArray(); a = a.Select(x => x * MathX.Deg).ToArray(); }
                if (v.Max() < 0.5 || v.Max() > 20 || a.Max() < 0.5) continue;
                return (v.Take(6).ToArray(), a.Take(6).ToArray());
            }
            catch { }
        }
        return null;
    }

    public (double[] v, double[] a)? JointLimitRad => HasConnected ? _limits : null;

    public double[] GetJoints() { if (!HasConnected) return null; try { return Arr(Call(S("getJointPositions"))); } catch { return null; } }
    public double[] GetTcpPose() { if (!HasConnected) return null; try { return Arr(Call(S("getTcpPose"))); } catch { return null; } }
    public double[] GetToolPose() { if (!HasConnected) return null; try { return Arr(Call(S("getToolPose"))); } catch { return null; } }

    public double[] GetIK(double[] pose, double[] seed)
    {
        if (!HasConnected) return null;
        seed ??= GetJoints();
        if (seed == null) return null;
        try
        {
            var r = Call(_name + ".RobotAlgorithm.inverseKinematics", new JsonObject { ["qnear"] = A(seed.Take(6)), ["pose"] = A(pose.Take(6)) });
            // [[q...], code]
            if (r is JsonArray a && a.Count >= 2 && a[0] is JsonArray qa)
            {
                if ((int)(double)a[1] != 0) return null;
                var q = Arr(qa);
                return q.Length == 6 ? q : null;
            }
        }
        catch { }
        return null;
    }

    void Try(string m, JsonObject a = null) { try { Call(m, a); } catch { } }

    // one command lane for hold moves: a release can never overtake its press
    readonly object _laneLock = new();
    Task _lane = Task.CompletedTask;
    public void Enqueue(Action a)
    {
        lock (_laneLock) _lane = _lane.ContinueWith(_ => { try { a(); } catch (Exception e) { Log.Error("robot command", e); } }, TaskScheduler.Default);
    }

    public void SetSpeed(double f) => Try(M("setSpeedFraction"), new JsonObject { ["fraction"] = f });

    // ---------------------------------------------------------------- speed fraction (teach pendant %)
    /// <summary>The controller's speed fraction (0..1) as last read: the same number as the teach pendant's speed %.</summary>
    public double? Fraction;
    double? _savedFraction;   // the pendant's value while a run / jog forces 100%

    public double? ReadSpeedFraction()
    {
        if (!HasConnected) return null;
        try { var f = (double)Call(M("getSpeedFraction")); if (_savedFraction == null) Fraction = f; return f; } catch { return null; }
    }

    /// <summary>Set the pendant's speed % (the Move to Pose slider). During a run the value is kept and applied when it ends.</summary>
    public bool SetUserFraction(double f)
    {
        f = Math.Clamp(f, 0.01, 1.0);
        Fraction = f;
        if (_savedFraction != null) { _savedFraction = f; return true; }
        try { Call(M("setSpeedFraction"), new JsonObject { ["fraction"] = f }); return true; } catch { return false; }
    }

    /// <summary>Path runs and jogs need 100% for their timing: remember the pendant's value first.</summary>
    public void ForceFullSpeed()
    {
        if (_savedFraction == null) { try { _savedFraction = (double)Call(M("getSpeedFraction")); } catch { _savedFraction = Fraction ?? 1.0; } }
        SetSpeed(1.0);
    }

    /// <summary>Put the pendant's speed % back after a run / jog.</summary>
    public void RestoreSpeed()
    {
        var f = _savedFraction; _savedFraction = null;
        if (f is double v) { SetSpeed(v); Fraction = v; }
    }

    // ---------------------------------------------------------------- arm state (RobotState / RobotManage)
    static int EnumOf(JsonNode n, string[] names, int offset = 0)
    {
        if (n == null) return int.MinValue;
        if (n.GetValueKind() == System.Text.Json.JsonValueKind.Number) return (int)(double)n;
        var s = n.ToString(); var dot = s.LastIndexOf('.'); if (dot >= 0) s = s[(dot + 1)..];
        int i = Array.FindIndex(names, x => string.Equals(x, s, StringComparison.OrdinalIgnoreCase));
        return i < 0 ? int.MinValue : i + offset;
    }
    public static readonly string[] RobotModes = { "NoController", "Disconnected", "ConfirmSafety", "Booting", "PowerOff", "PowerOn", "Idle", "BrakeReleasing", "BackDrive", "Running", "Maintaince", "Error", "PowerOffing" };   // -1..11
    public static readonly string[] SafetyModes = { "Undefined", "Normal", "ReducedMode", "Recovery", "Violation", "ProtectiveStop", "SafeguardStop", "SystemEmergencyStop", "RobotEmergencyStop", "Fault" };   // 0..9

    /// <summary>One read of the arm's state (AUBO SDK RobotState): robot mode, safety mode, power, collision,
    /// steady, within limits, plus the speed fraction. Null while offline.</summary>
    public JsonObject ReadState()
    {
        if (!HasConnected) return null;
        JsonNode Q(string m) { try { return Call(S(m)); } catch { return null; } }
        bool? B(string m) { var n = Q(m); try { return n == null ? null : (bool)n; } catch { return null; } }
        int rm = EnumOf(Q("getRobotModeType"), RobotModes, -1), sm = EnumOf(Q("getSafetyModeType"), SafetyModes);
        string rmn = rm >= -1 && rm <= 11 ? RobotModes[rm + 1] : "Unknown", smn = sm >= 0 && sm <= 9 ? SafetyModes[sm] : "Unknown";
        bool? coll = B("isCollisionOccurred");
        bool estop = smn is "SystemEmergencyStop" or "RobotEmergencyStop";
        bool prot = smn is "ProtectiveStop" or "SafeguardStop";
        bool fault = smn is "Fault" or "Violation" || rmn == "Error";
        bool operational = rmn == "Running" && (smn is "Normal" or "ReducedMode") && coll != true;
        return new JsonObject
        {
            ["robot_mode"] = rmn, ["safety_mode"] = smn,
            ["power_on"] = B("isPowerOn"), ["steady"] = B("isSteady"), ["within_limits"] = B("isWithinSafetyLimits"),
            ["collision"] = coll, ["emergency_stop"] = estop, ["protective_stop"] = prot, ["fault"] = fault,
            ["operational"] = operational, ["speed_fraction"] = ReadSpeedFraction(),
            ["state"] = estop ? "emergency_stop" : coll == true || prot ? "collision" : fault ? "error" : operational ? "operational" : rmn.ToLowerInvariant(),
        };
    }

    /// <summary>Recovery calls (AUBO SDK RobotManage). Returns the controller's code (0 = accepted) or null when it failed.
    /// unlock: clear a protective / collision stop. reset: restart the safety interface board (after an e-stop / fault).
    /// poweron, startup (releases the brakes into Idle / Running), release_brake, lock_brake, poweroff.</summary>
    public JsonNode Manage(string action)
    {
        string m = action switch
        {
            "unlock" or "clear_collision" => "setUnlockProtectiveStop",
            "reset" or "restart_interface" => "restartInterfaceBoard",
            "poweron" => "poweron", "startup" => "startup", "release_brake" => "releaseRobotBrake",
            "lock_brake" => "lockRobotBrake", "poweroff" => "poweroff",
            _ => null,
        };
        if (m == null) throw new ArgumentException("unknown action " + action);
        if (!HasConnected) throw new IOException("robot offline");
        Log.Info("arm manage: " + m);
        return Call(Mg(m))?.DeepClone() ?? JsonValue.Create(0);
    }

    /// <summary>moveJoint with the SDK's own argument order: a = joint acceleration (rad/s²), v = joint speed (rad/s).
    /// The controller scales both by the speed fraction (the pendant %).</summary>
    public void MoveJoint(double[] q, double acc, double vel) =>
        Call(M("moveJoint"), new JsonObject { ["q"] = A(q.Take(6)), ["a"] = acc, ["v"] = vel, ["blend_radius"] = 0.0, ["duration"] = 0.0 });

    static int Code(JsonNode n) => n == null ? 0 : n.GetValueKind() == System.Text.Json.JsonValueKind.Number ? (int)(double)n : 0;
    /// <summary>moveJoint / moveLine for a block program: a = acceleration, v = speed; the controller's return code (0 = accepted).</summary>
    public int MoveJointCode(double[] q, double acc, double vel) =>
        Code(Call(M("moveJoint"), new JsonObject { ["q"] = A(q.Take(6)), ["a"] = acc, ["v"] = vel, ["blend_radius"] = 0.0, ["duration"] = 0.0 }));
    public int MoveLineCode(double[] pose, double acc, double vel) =>
        Code(Call(M("moveLine"), new JsonObject { ["pose"] = A(pose.Take(6)), ["a"] = acc, ["v"] = vel, ["blend_radius"] = 0.0, ["duration"] = 0.0 }));

    /// <summary>An arc from where the tool is, through via's place, to `end`; the tool turns evenly from its start to its end orientation.</summary>
    public int MoveCircleCode(double[] via, double[] end, double acc, double vel)
    {
        Try(M("setCirclePathMode"), new JsonObject { ["mode"] = 1 });
        return Code(Call(M("moveCircle"), new JsonObject { ["via_pose"] = A(via.Take(6)), ["end_pose"] = A(end.Take(6)), ["a"] = acc, ["v"] = vel, ["blend_radius"] = 0.0, ["duration"] = 0.0 }));
    }
    /// <summary>A curve through every set of joints: one call for each, and one without joints ends the list.</summary>
    public int MoveSplineCode(IEnumerable<double[]> points, double acc, double vel)
    {
        foreach (var q in points.Select(p => p.Take(6)).Append(Enumerable.Empty<double>()))
            if (Code(Call(M("moveSpline"), new JsonObject { ["q"] = A(q), ["a"] = acc, ["v"] = vel, ["duration"] = 0.0 })) is int c && c != 0) { StopMove(); return c; }
        return 0;
    }

    // ---------------------------------------------------------------- end effector (the tool flange's four digital IOs)
    string Io(string fn) => _name + ".IoControl." + fn;
    public int SetToolIoInput(int index, bool input) => Code(Call(Io("setToolIoInput"), new JsonObject { ["index"] = index, ["input"] = input }));
    public int SetToolOutput(int index, bool on) => Code(Call(Io("setToolDigitalOutput"), new JsonObject { ["index"] = index, ["value"] = on }));
    public bool? GetToolOutput(int index) { try { return (bool)Call(Io("getToolDigitalOutput"), new JsonObject { ["index"] = index }); } catch { return null; } }

    /// <summary>A gentle stop: decelerate the joints at `acc` (the move's own acceleration), wait until steady, drop the queue.</summary>
    public void SoftStop(double acc)
    {
        Try(M("stopJoint"), new JsonObject { ["acc"] = acc });
        var t0 = DateTime.UtcNow;
        while ((DateTime.UtcNow - t0).TotalSeconds < 3)
        {
            bool steady = false;
            try { steady = (bool)Call(S("isSteady")); } catch { steady = GetExecId() == -1; }
            if (steady) break;
            Thread.Sleep(20);
        }
        Try(M("clearPath"));
    }
    public int GetExecId() { try { return (int)(double)Call(M("getExecId")); } catch { return -1; } }

    // Same positional mapping as arcscontrol (its 2nd argument goes in `a`, the 3rd in `v`).
    public void MoveJAsync(double[] q, double jvel = 0.4, double jacc = 0.2) =>
        Call(M("moveJoint"), new JsonObject { ["q"] = A(q.Take(6)), ["a"] = jvel, ["v"] = jacc, ["blend_radius"] = 0.0, ["duration"] = 0.0 });
    public void MoveLAsync(double[] pose, double vel = 1.2, double acc = 0.25) =>
        Call(M("moveLine"), new JsonObject { ["pose"] = A(pose.Take(6)), ["a"] = vel, ["v"] = acc, ["blend_radius"] = 0.0, ["duration"] = 0.0 });

    public void StopMove()
    {
        Try(M("stopMove"), new JsonObject { ["quick"] = true, ["all_tasks"] = true });
        Try(M("stopJoint"), new JsonObject { ["acc"] = 8.0 });
        Try(M("stopLine"), new JsonObject { ["acc"] = 4.0, ["acc_rot"] = 8.0 });
        Try(M("clearPath"));
    }
    /// <summary>The hardest stop a program can ask for: quick stop, then power off, which closes the joint brakes. The SDK has no
    /// call for the emergency stop circuit itself; only the pendant's and the cabinet's buttons open that. Returns poweroff's code.</summary>
    public int EmergencyStop()
    {
        Log.Info("arm: emergency stop");
        Try(M("stopMove"), new JsonObject { ["quick"] = true, ["all_tasks"] = true });
        Try(M("stopJoint"), new JsonObject { ["acc"] = 15.0 });
        var t0 = DateTime.UtcNow;
        while ((DateTime.UtcNow - t0).TotalSeconds < 0.6)
        {
            try { if ((bool)Call(S("isSteady"))) break; } catch { break; }
            Thread.Sleep(20);
        }
        int code = Code(Call(Mg("poweroff")));
        Try(M("clearPath"));
        return code;
    }
    public void PauseMove() => Try(M("stopMove"), new JsonObject { ["quick"] = true, ["all_tasks"] = true });
    public void StartMove() { Try(M("clearPath")); Try(M("startMove")); }
    public void ClearPath() => Try(M("clearPath"));

    public void AbortPathBuffer(string name = "rec")
    {
        StopMove();
        Try(M("pathBufferFree"), new JsonObject { ["name"] = name });
        var t0 = DateTime.UtcNow;
        while (GetExecId() != -1 && (DateTime.UtcNow - t0).TotalSeconds < 0.25) { Try(M("stopJoint"), new JsonObject { ["acc"] = 8.0 }); Thread.Sleep(20); }
    }

    public int SpeedJoint(double[] qd, double acc = 1.0, double t = 0.2) { try { return (int)(double)Call(M("speedJoint"), new JsonObject { ["qd"] = A(qd.Take(6)), ["a"] = acc, ["t"] = t }); } catch { return -1; } }
    public int SpeedLine(double[] xd, double acc = 0.5, double t = 0.2) { try { return (int)(double)Call(M("speedLine"), new JsonObject { ["xd"] = A(xd.Take(6)), ["a"] = acc, ["t"] = t }); } catch { return -1; } }
    public void StopSpeed(double acc = 1.0, double rotAcc = 2.0, double jointAcc = 3.0)
    {
        Try(M("stopLine"), new JsonObject { ["acc"] = acc, ["acc_rot"] = rotAcc });
        Try(M("stopJoint"), new JsonObject { ["acc"] = jointAcc });
    }
    public void StopLine(double acc, double rotAcc) => Try(M("stopLine"), new JsonObject { ["acc"] = acc, ["acc_rot"] = rotAcc });
    public void StopJoint(double acc) => Try(M("stopJoint"), new JsonObject { ["acc"] = acc });
    public void PrepareJog()
    {
        Try(M("startMove"));
        try { if ((bool)Call(M("isServoModeEnabled"))) Call(M("setServoMode"), new JsonObject { ["enable"] = false }); } catch { }
        ForceFullSpeed();
    }

    /// <summary>Servo mode on / off (the game controller's servoJoint jog). True when the controller took it.</summary>
    public bool ServoMode(bool on)
    {
        try { Call(M("setServoMode"), new JsonObject { ["enable"] = on }); return true; } catch { return false; }
    }
    public int ServoJoint(double[] q, double t, double lookahead = 0.1, double gain = 200)
    {
        try { return (int)(double)Call(M("servoJoint"), new JsonObject { ["q"] = A(q.Take(6)), ["a"] = 0.0, ["v"] = 0.0, ["t"] = t, ["lookahead_time"] = lookahead, ["gain"] = gain }); }
        catch { return -1; }
    }

    public int TrackJoint(double[] q, double t, double smooth = 0.5, double delay = 1.0)
    {
        try { return (int)(double)Call(M("trackJoint"), new JsonObject { ["q"] = A(q.Take(6)), ["t"] = t, ["smooth_scale"] = smooth, ["delay_sacle"] = delay }); }
        catch { return -1; }
    }
    public int GetTrajectoryQueueSize() { try { return (int)(double)Call(M("getTrajectoryQueueSize")); } catch { return -1; } }

    /// <summary>Load joint points into a controller path buffer (cubic spline, 10 ms). Does not move.</summary>
    public void PreparePathBuffer(IList<double[]> points, IList<double> times, string name = "rec", double[] vmax = null, double[] amax = null)
    {
        var (dt, traj) = BufferPoints(points, times, SmoothBuffer); int n = traj.Count;
        var lim = JointLimitRad;
        vmax ??= lim?.v ?? new[] { 3.892, 3.892, 3.892, 4.136, 4.136, 4.136 };
        amax ??= lim?.a ?? new[] { 8.65, 8.65, 8.65, 10.37, 10.37, 10.37 };
        int to = 120000;
        Try(M("pathBufferFree"), new JsonObject { ["name"] = name });
        Call(M("pathBufferAlloc"), new JsonObject { ["name"] = name, ["type"] = 2, ["size"] = n }, to);
        for (int i = 0; i < n; i += 40)
        {
            var chunk = new JsonArray(traj.Skip(i).Take(40).Select(q => (JsonNode)A(q)).ToArray());
            Call(M("pathBufferAppend"), new JsonObject { ["name"] = name, ["waypoints"] = chunk }, to);
        }
        var ev = Call(M("pathBufferEval"), new JsonObject { ["name"] = name, ["v"] = A(vmax), ["a"] = A(amax), ["t"] = dt }, to);
        Log.Info($"pathBufferEval {name} n {n} dt {dt} ret {ev}");
        if (ev != null && (double)ev != 0) throw new InvalidOperationException($"pathBufferEval rejected {name} (ret={ev})");
        double wait = Math.Max(20, Math.Min(120, 10 + n * 0.008));
        var t0 = DateTime.UtcNow;
        while (true)
        {
            bool ok = false;
            try { ok = (bool)Call(M("pathBufferValid"), new JsonObject { ["name"] = name }, to); } catch { }
            if (ok) break;
            if ((DateTime.UtcNow - t0).TotalSeconds > wait) throw new TimeoutException("pathBufferEval timed out for " + name);
            Thread.Sleep(50);
        }
    }

    /// <summary>A path as the buffer takes it: a point every 10 ms, at most 4000.</summary>
    public static (double dt, List<double[]> points) BufferPoints(IList<double[]> points, IList<double> times, bool smooth)
    {
        if (points.Count < 2) throw new ArgumentException("pathBuffer needs at least 2 joint points");
        // keep holds, drop zero-time duplicates
        var kq = new List<double[]> { points[0] }; var kt = new List<double> { times[0] };
        for (int i = 1; i < points.Count; i++)
        {
            bool same = MathX.MaxAbsDiff(points[i], kq[^1]) < 1e-4;
            if (same && times[i] - kt[^1] < 1e-3) { kt[^1] = times[i]; continue; }
            kq.Add(points[i]); kt.Add(times[i]);
        }
        if (kq.Count < 2) throw new ArgumentException("pathBuffer needs at least 2 joint points");
        double dt = 0.01; double tEnd = Math.Max(kt[^1] - kt[0], dt);
        int n = Math.Max(2, (int)Math.Round(tEnd / dt) + 1);
        if (n > 4000) { dt = tEnd / 3999; n = 4000; }
        var outT = Enumerable.Range(0, n).Select(i => kt[0] + Math.Min(i * dt, tEnd)).ToArray();
        var traj = smooth ? JointSpline.Resample(kq, kt, outT) : JointSpline.Linear(kq, kt, outT);
        return (dt, traj.ToList());
    }

    /// <summary>Play an uploaded buffer; the controller's return code (0 = accepted).</summary>
    public int RunPathBuffer(string name = "rec")
    {
        Try(M("startMove"));
        ForceFullSpeed();
        return Code(Call(M("movePathBuffer"), new JsonObject { ["name"] = name }));
    }
}
