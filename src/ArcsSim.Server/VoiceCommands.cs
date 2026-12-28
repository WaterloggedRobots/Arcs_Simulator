using System.Globalization;
using System.Text.Json.Nodes;
using ArcsSim.MathUtil;
using ArcsSim.Runtime;
using ArcsSim.Voice;

namespace ArcsSim.Server;

/// <summary>
/// What was said (or typed), matched with the command table and done through the same routes as the buttons.
/// A spoken command is shown for <see cref="AutoSeconds"/> and then done; a typed one is done at once. What moves the real arm,
/// spoken or typed, can be taken back for <see cref="RealSeconds"/> first. A row with "ask first" waits for a yes by button or
/// by voice instead, and lapses after <see cref="AskSeconds"/>. One command at a time: a new one takes the place of one still waiting.
/// Voice is off (<see cref="Lock"/>) while a command runs, something plays or uploads, a device is unlocked to jog, or the real arm isn't OK; only "stop" is always heard.
/// Voice is no safety stop: it takes a moment to recognise, and may mishear. The emergency stop button is the safety stop.
/// </summary>
public static class VoiceCommands
{
    public const double AskSeconds = 15, AutoSeconds = 1, RealSeconds = 2;

    sealed class Cmd
    {
        public long Id; public VoiceMatch M; public bool Real; public string Arm;
        public string State, Error = "", Text = "";   // ask / auto (done when `Until` comes) / running / done / failed / cancelled / expired / none
        public DateTime Until; public readonly long At = DateTimeOffset.UtcNow.ToUnixTimeMilliseconds();
    }
    static readonly object _lock = new();   // never held while Sim.Lock is taken
    static Cmd _cmd; static long _next = 1;
    static readonly List<Cmd> _past = new(); const int KeepPast = 30;   // the phone's history, oldest first

    static Sim S => Sim.I;
    static double Limit(JsonObject st, string k, double def, double lo, double hi) => Math.Clamp(Settings.Num(st, k, def), lo, hi);
    public static double BareUnit(JsonObject st) => Settings.Str(st, "voice_unit", "cm") switch { "mm" => 0.001, "m" => 1, _ => 0.01 };
    public static double MaxMoveMm(JsonObject st) => Limit(st, "voice_max_move_mm", 300, 1, 2000);
    public static double MaxTurnDeg(JsonObject st) => Limit(st, "voice_max_turn_deg", 90, 1, 360);

    static VoiceContext Context()
    {
        var cx = new VoiceContext { BareUnit = BareUnit(Settings.Load()) };
        lock (S.Lock)
        {
            // "real" is where the real arm is: nothing to name
            cx.Points = S.ListSimPoses().OfType<JsonObject>().Where(p => p["id"]?.ToString() != "real").Select(p => new VoiceItem(p["id"]?.ToString(), p["name"]?.ToString() ?? "", p["id"]?.ToString() != "home")).ToList();
            cx.Paths = S.SavedPaths.Select(p => new VoiceItem(p["id"]?.ToString(), p["name"]?.ToString() ?? "")).ToList();
        }
        return cx;
    }

    public static (VoiceMatcher, VoiceContext) Table() => (VoiceTable.Matcher, Context());

    // ------------------------------------------------------------------ when voice is off
    /// <summary>The device that has the arm for jogging ("keyboard", "controller", "phone"; null = none), told by the window.</summary>
    public static volatile string JogDevice;
    static volatile string _lastBusy;

    /// <summary>Why no command is taken now, or null. `going`: asked for a command that is under way itself.</summary>
    public static string Lock(bool going = false) => Busy(going) is var b && b == "command" ? "Voice is off while a command runs"
        : JogDevice switch { "keyboard" => "Voice is off: the keyboard is unlocked to jog", "controller" => "Voice is off: the controller is unlocked to jog", "phone" => "Voice is off: the phone is unlocked to jog", _ => null }
        ?? b switch { "playback" => "Voice is off during playback", "robot" => "Voice is off until the robot is OK", _ => null };

    /// <summary>What has the arm: "command" (a single move or an upload), "playback", "robot" (the real arm is chosen and not OK), or null.</summary>
    internal static string Busy(bool going)
    {
        if (!going) lock (_lock) if (_cmd is { State: "running" }) return "command";
        // the status asks this all the time: it doesn't wait for a bake
        if (!Monitor.TryEnter(S.Lock, going ? Timeout.Infinite : 60)) return _lastBusy;
        try { return _lastBusy = S.Holding || S.Rp.Uploading ? "command" : S.EditsLocked ? "playback" : S.PadTarget == "real" && !Sim.ArmLook(S.ArmState, S.RobotConnected).ok ? "robot" : null; }
        finally { Monitor.Exit(S.Lock); }
    }

    // ------------------------------------------------------------------ in
    /// <summary>Do what `text` says, or ask first. `spoken`: it can still be taken back for a second. Returns <see cref="State"/>.</summary>
    public static JsonObject Hear(string text, bool spoken = false)
    {
        var (m, error) = VoiceTable.Matcher.Match(text, Context());
        if (m == null) return Refuse(text, null, error);
        switch (m.Action.Id)
        {
            case "stop": return Stop(text);
            case "confirm": return Confirm(null);
            case "cancel": return Cancel(null);
        }
        if (Lock() is string off) return Refuse(text, m, off);
        var st = Settings.Load();
        string bad = m.Action.Slot switch
        {
            VoiceSlot.Distance when m.Value * 1000 > MaxMoveMm(st) + 1e-6 => $"over the largest move by voice ({MaxMoveMm(st):0.#} mm)",
            VoiceSlot.Angle when m.Value > MaxTurnDeg(st) + 1e-6 => $"over the largest turn by voice ({MaxTurnDeg(st):0.#}°)",
            VoiceSlot.Distance or VoiceSlot.Angle when m.Value < 1e-4 => "nothing to move",
            VoiceSlot.Percent when m.Value is < 1 or > 100 => "the speed goes from 1 to 100 %",
            _ => null,
        };
        if (bad != null) return Refuse(text, m, bad);
        bool real; string arm; lock (S.Lock) { real = m.Action.Id == "run" || m.Action.Real && S.PadTarget == "real"; arm = S.ActiveArm; }
        var c = new Cmd { M = m, Real = real, Arm = arm, Text = text };
        if (m.Row.Ask) { c.State = "ask"; c.Until = DateTime.UtcNow.AddSeconds(AskSeconds); return Put(c); }
        if (spoken || real)
        {
            double wait = real ? RealSeconds : AutoSeconds;
            c.State = "auto"; c.Until = DateTime.UtcNow.AddSeconds(wait);
            var j = Put(c);
            _ = Task.Delay(TimeSpan.FromSeconds(wait)).ContinueWith(_ =>
            {
                lock (_lock) { if (_cmd != c || c.State != "auto") return; c.State = "running"; }
                Do(c);
            });
            return j;
        }
        c.State = "running"; Put(c); Do(c);
        return State();
    }

    /// <summary>Everything that moves stops, and nothing waits for a yes any more.</summary>
    public static JsonObject Stop(string text)
    {
        Drop("cancelled");
        var r = Routes.Call("/api/halt", new JsonObject());
        bool ok = r["ok"]?.GetValue<bool>() == true;
        return Put(new Cmd { M = new(null, VoiceTable.Get("stop"), null, null, 0), Text = text, State = ok ? "done" : "failed", Error = ok ? "" : r["error"]?.ToString() ?? "" });
    }

    /// <summary>Yes to the command waiting; `id` (a button's) only fits the one that was shown.</summary>
    public static JsonObject Confirm(long? id)
    {
        Cmd c;
        lock (_lock)
        {
            Lapse(); c = _cmd;
            if (c is not { State: "ask" or "auto" } || id != null && id != c.Id) c = null;
            else c.State = "running";
        }
        if (c == null) return id == null ? Refuse("", null, "nothing to confirm") : State();
        Do(c);
        return State();
    }

    public static JsonObject Cancel(long? id)
    {
        lock (_lock) if (_cmd is { State: "ask" or "auto" } c && (id == null || id == c.Id)) c.State = "cancelled";
        return State();
    }

    static void Drop(string state) { lock (_lock) if (_cmd is { State: "ask" or "auto" } c) c.State = state; }
    static void Lapse() { if (_cmd is { State: "ask" } c && DateTime.UtcNow > c.Until) c.State = "expired"; }
    static JsonObject Put(Cmd c)
    {
        lock (_lock)
        {
            if (_cmd is { State: "ask" or "auto" } old) old.State = "cancelled";
            c.Id = _next++; _cmd = c; Keep(c); return Json(c);
        }
    }
    static void Keep(Cmd c) { _past.Add(c); if (_past.Count > KeepPast) _past.RemoveAt(0); }

    /// <summary>Something not understood is said, but doesn't take the place of a command still waiting for its yes or under way.</summary>
    static JsonObject Refuse(string text, VoiceMatch m, string why)
    {
        var c = new Cmd { M = m, Text = text, State = m == null ? "none" : "failed", Error = why };
        lock (_lock) { Lapse(); if (_cmd is { State: "ask" or "auto" or "running" }) { c.Id = _next++; Keep(c); return Json(c); } }
        return Put(c);
    }

    // ------------------------------------------------------------------ out
    public static JsonObject State() { lock (_lock) { Lapse(); return _cmd == null ? null : Json(_cmd); } }

    /// <summary>The commands that are over, oldest first.</summary>
    public static JsonArray History() { lock (_lock) { Lapse(); return new JsonArray(_past.Where(c => c.State is not ("ask" or "auto" or "running")).Select(c => (JsonNode)Json(c)).ToArray()); } }

    /// <summary>Phrases to pick from on the phone, each with what the table takes it for: one the user has taken out of the table isn't offered.</summary>
    public static JsonArray Common(string lang)
    {
        var cx = Context(); var table = VoiceTable.Matcher; var a = new JsonArray();
        void Add(string action, string en, string zh, string item = null)
        {
            foreach (var say in lang == "zh-CN" ? new[] { zh, en } : new[] { en, zh })
                if (table.Match(say, cx).match is { } m && m.Action.Id == action && (item == null || m.Item?.Id == item))
                {
                    a.Add(new JsonObject { ["say"] = say, ["action"] = action, ["title"] = m.Action.Title, ["detail"] = Detail(m) });
                    return;
                }
        }
        Add("forward", "move forward 10 cm", "向前移动10厘米"); Add("back", "move back 10 cm", "向后移动10厘米");
        Add("left", "move left 10 cm", "向左移动10厘米"); Add("right", "move right 10 cm", "向右移动10厘米");
        Add("up", "move up 5 cm", "向上移动5厘米"); Add("down", "move down 5 cm", "向下移动5厘米");
        Add("yaw_left", "turn left 30 degrees", "左转30度"); Add("yaw_right", "turn right 30 degrees", "右转30度");
        Add("goto", "go home", "回到原点", "home"); Add("level", "level", "自动调平");
        Add("use_sim", "use sim arm", "控制仿真机械臂"); Add("use_real", "use real arm", "控制真实机械臂");
        Add("simulate", "simulate", "开始仿真"); Add("speed", "set speed to 50 percent", "速度设为50%");
        foreach (var p in cx.Points.Where(p => p.Id != "home").Take(4)) Add("goto", "go to " + p.Name, "去" + p.Name, p.Id);
        foreach (var p in cx.Paths.Take(6)) Add("load_path", "load path " + p.Name, "加载路径" + p.Name, p.Id);
        return a;
    }

    static JsonObject Json(Cmd c) => new()
    {
        ["id"] = c.Id, ["at"] = c.At, ["state"] = c.State, ["heard"] = c.Text, ["action"] = c.M?.Action.Id, ["title"] = c.M?.Action.Title, ["detail"] = Detail(c.M),
        ["bot"] = c.M == null ? null : c.Real ? "real" : c.M.Action.Real ? "sim" : null, ["error"] = c.Error,
        ["left_s"] = c.State is "ask" or "auto" ? Math.Round(Math.Max(0, (c.Until - DateTime.UtcNow).TotalSeconds), 2) : null,
        ["wait_s"] = c.State == "auto" ? c.Real ? RealSeconds : AutoSeconds : null,
    };

    static string Detail(VoiceMatch m)
    {
        if (m?.Item != null) return m.Item.Name;
        if (m?.Value is not double v) return "";
        string N(double x) => Math.Round(x, 2).ToString("0.##", CultureInfo.InvariantCulture);
        return m.Action.Slot switch { VoiceSlot.Distance => v < 0.00995 ? N(v * 1000) + " mm" : N(v * 100) + " cm", VoiceSlot.Angle => N(v) + "°", _ => N(v) + "%" };
    }

    static void End(Cmd c, string error)
    {
        lock (_lock) { c.State = error == null ? "done" : error == "stopped" ? "cancelled" : "failed"; c.Error = error is null or "stopped" ? "" : error; }
        if (error != null) Log.Info($"voice: {c.M.Action.Title} {Detail(c.M)}: {error}");
    }

    // ------------------------------------------------------------------ doing it
    const string NotHere = "not in program mode: switch to the timeline first";

    static void Do(Cmd c)
    {
        Log.Info($"voice: {c.M.Action.Title} {Detail(c.M)}{(c.Real ? " (real arm)" : "")}");
        try
        {
            bool other; lock (S.Lock) other = S.ActiveArm != c.Arm;
            if (other) { End(c, "another arm was picked meanwhile: say it again"); return; }
            // it was free when the command came, but the countdown takes a moment
            if (Lock(going: true) is string off) { End(c, off); return; }
            if (c.M.Action.Id == "bake")
            {
                // may take a while (so may the upload below): not on the thread that has to hear "stop"
                bool prog; lock (S.Lock) prog = S.ProgramMode;
                if (prog) { End(c, NotHere); return; }
                var req = new ServerHost.BakeRequest { Spacing = Settings.Num(Settings.Load(), "spacing", 0.05) };
                ServerHost.BakeRequests.Add(req);
                _ = Task.Run(() =>
                {
                    bool done = req.Done.Wait(TimeSpan.FromMinutes(10));
                    JsonObject r; lock (S.Lock) r = req.Result?.DeepClone() as JsonObject;
                    End(c, !done ? "still baking" : r?["ok"]?.GetValue<bool>() == true ? null : r?["error"]?.ToString() is { Length: > 0 } e ? e : "the bake failed");
                });
                return;
            }
            if (c.M.Action.Id == "upload")
            {
                if (Act(c) is string no) { End(c, no); return; }
                _ = Task.Run(() =>
                {
                    for (var t = DateTime.UtcNow; (DateTime.UtcNow - t).TotalSeconds < 120; Thread.Sleep(100))
                        lock (S.Lock)
                        {
                            if (S.Rp.Uploading) continue;
                            End(c, S.Rp.Uploaded || S.Waypoints.Count < 2 ? null : S.Rp.Error is { Length: > 0 } e ? e : S.Rp.Phase is { Length: > 0 } ph ? ph : "upload not started");
                            return;
                        }
                    End(c, "still uploading");
                });
                return;
            }
            if (c.M.Action.Real && c.M.Action.Id != "run")
            {
                string why; lock (S.Lock) why = Move(c, e => End(c, e));
                if (why != null) End(c, why);
                return;
            }
            End(c, Act(c));
        }
        catch (Exception e) { Log.Error("voice command", e); End(c, e.Message); }
    }

    /// <summary>Starts a move under Sim.Lock: why not, or null and `done` is told later.</summary>
    static string Move(Cmd c, Action<string> done)
    {
        double v = c.M.Value ?? 0, a = v * MathX.Deg; var o = new Vec3(0, 0, 0);
        string Step(double x, double y, double z) => S.SingleStep(c.Real, new Vec3(x, y, z), o, done);
        string Turn(double x, double y, double z) => S.SingleStep(c.Real, o, new Vec3(x, y, z), done);
        return c.M.Action.Id switch
        {
            "forward" => Step(v, 0, 0), "back" => Step(-v, 0, 0), "left" => Step(0, v, 0), "right" => Step(0, -v, 0), "up" => Step(0, 0, v), "down" => Step(0, 0, -v),
            "yaw_left" => Turn(0, 0, a), "yaw_right" => Turn(0, 0, -a), "pitch_down" => Turn(0, a, 0), "pitch_up" => Turn(0, -a, 0), "roll_right" => Turn(a, 0, 0), "roll_left" => Turn(-a, 0, 0),
            "goto" => S.SingleToPoint(c.Real, c.M.Item.Id, done), "level" => S.SingleLevel(c.Real, done), "path_start" => S.SingleToPathStart(c.Real, done),
            _ => "no command like that",
        };
    }

    /// <summary>Everything else, by the buttons' routes. Null = done, else why not.</summary>
    static string Act(Cmd c)
    {
        static JsonObject R(string path, JsonObject b = null) => Routes.Call(path, b ?? new JsonObject());
        static string Why(JsonObject r, string otherwise = "it didn't work") => r["ok"]?.GetValue<bool>() == true ? null : r["error"]?.ToString() is { Length: > 0 } e ? e : otherwise;
        bool prog, progOn, realPad, simOn, realOn, locked, empty; int loops; double delay, head;
        lock (S.Lock)
        {
            prog = S.ProgramMode; progOn = S.ProgramRunning; realPad = S.PadTarget == "real"; simOn = S.SimBusy && !S.ProgramOnReal; realOn = S.Rp.Active || S.ProgramOnReal;
            locked = S.EditsLocked; loops = S.PlayLoops; delay = S.PlayDelay; head = S.Playhead; empty = S.Waypoints.Count == 0;
        }
        var run = new JsonObject { ["loops"] = loops, ["delay"] = delay };
        switch (c.M.Action.Id)
        {
            case "load_path":
            case "add_path":
            {
                if (locked) return "stop playback first";
                if (prog) return NotHere;
                if (c.M.Action.Id == "add_path") return Why(R("/api/saved_paths", new JsonObject { ["act"] = "place", ["id"] = c.M.Item.Id, ["t"] = head }) is var r && r["needs_confirm"] != null ? new JsonObject { ["error"] = "there are waypoints there already: move the playhead" } : r);
                return Why(R("/api/saved_paths", new JsonObject { ["act"] = "load", ["id"] = c.M.Item.Id }));
            }
            case "simulate":
                if (prog) return Why(R("/api/program", new JsonObject { ["act"] = "run", ["real"] = false }));
                if (simOn || realOn) return "already running";
                return Why(R("/api/simulate", run), "bake the path first");
            case "upload": return prog ? NotHere : Why(R("/api/real/upload", run), "upload not started");
            case "run": return prog ? Why(R("/api/program", new JsonObject { ["act"] = "run", ["real"] = true })) : Why(R("/api/real/start"));
            case "pause":
                if (progOn) return Why(R("/api/sim/pause"));   // a block program or a voice move, on either arm
                // a path on the real arm can't pause: stopping is what "pause" is said for
                if (realOn) { R("/api/halt"); return "the real arm can't pause: it was stopped"; }
                return simOn ? Why(R("/api/sim/pause")) : "nothing is playing";
            case "speed": return Why(R("/api/speed_fraction", new JsonObject { ["percent"] = c.M.Value }));
            case "waypoint":
            {
                if (prog) return NotHere;
                if (locked) return "stop playback first";
                var r = R(realPad ? "/api/add_waypoint_real" : "/api/add_waypoint_sim", new JsonObject { ["t"] = empty ? 0.0 : head, ["replace"] = false });
                if (r["needs_confirm"]?.GetValue<bool>() == true) return "a waypoint is there already: move the playhead";
                // the next one goes a second later, as with the button
                if (r["ok"]?.GetValue<bool>() == true && Sim.Num(r["t"]) is double t) R("/api/playhead", new JsonObject { ["t"] = t + 1 });
                return Why(r);
            }
            case "save_point": return Why(R("/api/point_store", new JsonObject { ["source"] = realPad ? "real" : "sim" }));
            case "undo": return locked ? "stop playback first" : Why(R("/api/undo"), "nothing to undo");
            case "redo": return locked ? "stop playback first" : Why(R("/api/redo"), "nothing to redo");
            case "use_sim":
            case "use_real":
            {
                var want = c.M.Action.Id == "use_real" ? "real" : "sim";
                R("/api/controller", new JsonObject { ["target"] = want });
                lock (S.Lock) return S.PadTarget == want ? null : S.PadError;
            }
        }
        return "no command like that";
    }
}
