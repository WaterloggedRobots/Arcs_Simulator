using System.Diagnostics;
using System.Text.Json.Nodes;
using ArcsSim.Runtime;

namespace ArcsSim.Server;

/// <summary>
/// What a phone does with the real arm apart from jogging: Move to Pose and "to the start" while its button is held, and a path
/// run. A held move is one complete moveJoint on the controller, so the phone's word that the button is still held comes about
/// 20 times a second, and without it for <see cref="PhoneJog.FreshMs"/> the arm is stopped. A run started here is stopped when the
/// phone hasn't been heard for <see cref="LostS"/>: whoever started it has no stop button any more.
/// </summary>
public static class PhoneMove
{
    const double LostS = 3;
    static Sim S => Sim.I;
    static readonly object _lock = new();
    static string _id; static double _press = -1, _ended = -1; static string _endedId; static long _until;
    static volatile bool _run;
    static Timer _watch;
    static long Now => Stopwatch.GetTimestamp() * 1000 / Stopwatch.Frequency;

    static void Watch() => _watch ??= new Timer(_ => Tick(), null, 30, 30);
    static void Tick()
    {
        try
        {
            lock (_lock) if (_id != null && (Now >= _until || !S.Holding)) End();
            if (!_run) return;
            if (!S.Rp.Active && !S.Rp.Uploading && !S.ProgramOnReal) { _run = false; return; }
            if (PhoneLink.Silent > LostS) Lost();
        }
        catch (Exception e) { Log.Error("phone move", e); }
    }

    /// <summary>Under _lock: the arm brakes, and this press is over.</summary>
    static void End()
    {
        _ended = _press; _endedId = _id; _id = null;
        if (!S.Holding) return;
        bool got = Monitor.TryEnter(S.Lock, 100);   // a bake has it for long: the arm stops all the same
        try { S.StopHoldMove(); } finally { if (got) Monitor.Exit(S.Lock); }
    }

    /// <summary>The phone has gone: nothing it started goes on.</summary>
    internal static void Lost()
    {
        lock (_lock) if (_id != null) End();
        if (!_run) return;
        _run = false; Log.Info("the phone is gone: its run is stopped");
        Routes.Call("/api/halt", new JsonObject());
    }
    /// <summary>A run on the real arm was started from the phone.</summary>
    internal static void Running() { _run = true; Watch(); }

    /// <summary>One word: `id`, `press` (counts up with each press), `t` (the phone's clock, ms), `held`, `to` ("pose": the sim arm's, "start": the path's, "prog": the program's, "level": Auto level).</summary>
    public static JsonObject Step(JsonObject b)
    {
        static JsonObject R(string error = null) { var m = S.HoldMoveStatus(); return new JsonObject { ["ok"] = error == null, ["error"] = error, ["move"] = m }; }
        string id = b["id"]?.ToString(), to = b["to"]?.ToString(); long now = Now;
        if (string.IsNullOrEmpty(id) || id.Length > 40 || Sim.Num(b["press"]) is not double press || Sim.Num(b["t"]) is not double t) return R("id, press, t?");
        bool held = Sim.Truthy(b["held"]); double late = PhoneJog.Late(id, t, now);
        Watch();
        lock (_lock)
        {
            if (!held) { if (_id == id && press >= _press) End(); if (id != _endedId || press > _ended) { _endedId = id; _ended = press; } return R(); }
            if (_id == id && press == _press) { if (late < PhoneJog.FreshMs) _until = Math.Max(_until, now + PhoneJog.FreshMs - (long)Math.Max(0, late)); return R(); }
            if (_endedId == id && press <= _ended) return R("Let go and press again");
            if (late > PhoneJog.FreshMs) return R();   // too old to start on; the next word may be in time
            if (_id != null || JogLock.Owner != null) return R("Occupied: another device has the arm");
            string why = null;
            lock (S.Lock)
            {
                if (S.Holding) why = "Occupied: another device has the arm";
                else if (S.EditsLocked) why = "Stop playback first";
                else if (!Sim.ArmLook(S.ArmState, S.RobotConnected).ok) why = "The robot isn't ready";
                else
                {
                    var r = to == "start" ? Routes.Call("/api/move_hold", new JsonObject { ["path_start"] = true })
                        : to == "prog" ? Sim.OnProgram(() => S.ProgramAct(new JsonObject { ["act"] = "to_start" }))
                        : to == "level" ? Routes.Call("/api/level_ee", new JsonObject())
                        : Routes.Call("/api/move_hold", new JsonObject());
                    if (to == "level" && Sim.Truthy(r["ok"]) && !Sim.Truthy(r["moved"])) why = "Already level"; else
                    if (!Sim.Truthy(r["ok"]) || !S.Holding) why = r["error"]?.ToString() ?? "The move was not started";
                }
            }
            if (why != null) { _endedId = id; _ended = press; return R(why); }
            _id = id; _press = press; _until = now + PhoneJog.FreshMs;
            return R();
        }
    }
}
