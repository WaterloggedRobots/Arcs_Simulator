using System.Diagnostics;
using System.Text.Json.Nodes;
using ArcsSim.Blocks;
using ArcsSim.MathUtil;
using ArcsSim.Robot;

namespace ArcsSim.Runtime;

/// <summary>
/// Runs a block program on a thread of its own ("program"): on the sim arm alone, or on the real arm with moveLine /
/// moveJoint, one move at a time, the sim arm playing along. State changes are made under <see cref="Lock"/>;
/// waiting and the arm's moves are outside it. Any error stops the program and is shown on its block.
/// The runner keeps its own stack of block lists, so it can stop between any two blocks, go on, and step back.
/// Look At is in Sim.ProgramLook.cs, saved paths in Sim.ProgramPath.cs, camera and object blocks in Sim.ProgramObjects.cs.
/// </summary>
public sealed partial class Sim
{
    sealed class ProgRun
    {
        public volatile bool Active, Paused, Stop;
        /// <summary>Paused, but one block is on its way (step forward).</summary>
        public volatile bool Stepping;
        /// <summary>Asked for while paused: 1 = one block on, -1 = one back.</summary>
        public volatile int StepReq;
        public volatile int Steps;            // how many blocks can be stepped back over
        public bool Real;
        /// <summary>One move on its own (a voice command), not the block program: the sim arm stays where it ends, the playhead doesn't move.</summary>
        public bool Single;
        /// <summary>Started on a phone.</summary>
        public bool Phone;
        /// <summary>An uploaded path is on the arm: it goes first.</summary>
        public bool DropPath;
        /// <summary>Single moves: told how it ended (null = there, else why not), under the lock.</summary>
        public Action<string> Done;
        public string Arm, Block, Error, ErrorBlock, Finish;
        public double T;
        public int Seq;                       // one per run
        public double[] SavedQ, StartQ;
        public RobotArcs Bot;
        /// <summary>Held while a command goes to the arm, so a stop can't slip in between the check and the move.</summary>
        public readonly object Cmd = new();
        public readonly Dictionary<string, string> Results = new();
        /// <summary>What the run changed on cameras: object id to the camera fields on top of its own.</summary>
        public Dictionary<string, JsonObject> Cams = new();
        public readonly HashSet<string> SonyRec = new();
        public bool OwnError;   // the error is an error block's own text
        public readonly System.Collections.Concurrent.ConcurrentDictionary<string, Media.CamRecorder> Recorders = new();
        public Dictionary<string, GimbalLook> Gimbals = new();
        public void ClearResults() { if (Active) return; Results.Clear(); Error = null; ErrorBlock = null; Finish = null; }
        public Thread Thread;
        /// <summary>The blocks other threads and a move on its way are at, by whose they are.</summary>
        public readonly System.Collections.Concurrent.ConcurrentDictionary<object, string> Also = new();
        /// <summary>What went wrong in a thread or in a move the program doesn't wait for: the main program ends with it.</summary>
        public volatile ProgError Fail;
        /// <summary>The main program is over: its threads and moves end too.</summary>
        public volatile bool Quit;
        /// <summary>Goes up with every step forward: each thread runs one block of its own.</summary>
        public volatile int StepNo;
        public readonly System.Collections.Concurrent.ConcurrentDictionary<string, Python.FuncHost> Hosts = new();
    }
    volatile ProgRun _run = new();
    sealed class ProgStop : Exception { }
    sealed class ProgBack : Exception { }
    sealed class ProgCut : Exception { }

    public bool ProgramRunning => _run.Active;
    /// <summary>The block program runs, not a voice command's single move.</summary>
    public bool BlocksRunning => _run.Active && !_run.Single;
    public bool BlocksFromPhone => BlocksRunning && _run.Phone;
    public bool ProgramOnReal => _run.Active && _run.Real;

    /// <summary>What stops a run before it starts: missing inputs, objects without the component, scripts that aren't there,
    /// break outside a loop, calls to blocks that aren't defined, moves in a thread, a move right after one the program doesn't wait for.</summary>
    void CheckProgram(JsonObject start, List<JsonObject> main, Dictionary<string, List<JsonObject>> defs, Dictionary<string, List<JsonObject>> heads)
    {
        var seen = new HashSet<string>(); 
        // empty inputs come first, all of them at once
        var empty = new List<ProgError>(); var ran = new HashSet<string>(); EmptyInputs(start, empty); Empty(main);
        void Empty(IEnumerable<JsonObject> list)
        {
            foreach (var b in list)
            {
                EmptyInputs(b, empty); var type = ProgBlocks.Type(b);
                if (ProgBlocks.Joins(type)) Empty(heads[b["pair"].ToString()]);
                if (type == "call" && b["name"]?.ToString() is string n && defs.TryGetValue(n, out var body) && ran.Add(n)) Empty(body);
                foreach (var k in ProgBlocks.Get(type).Bodies) Empty(ProgBlocks.List(b[k]));
            }
        }
        if (empty.Count > 0) { empty[0].All = empty; throw empty[0]; }
        void Go(IEnumerable<JsonObject> list, bool loop, bool thread = false)
        {
            foreach (var b in list)
            {
                var id = ProgBlocks.Id(b); var type = ProgBlocks.Type(b); var spec = ProgBlocks.Get(type);
                Inputs(b);
                if (thread && (IsMove(type) || type is "look_at" or "look_off" && RefIn(b, "who")?.Split('@')[0] == "sim")) throw new ProgError(id, "blocks that move the arm only work in the main program, not in a thread");
                if (type == "split") Go(heads[b["pair"].ToString()], false, true);
                if (type == "extend") Go(heads[b["pair"].ToString()], loop, thread);
                if (type is "break" or "continue" && !loop) throw new ProgError(id, type + " only works inside a loop");
                if (spec.Items.Any(i => i.Kind == "file")) FileThere(b);
                if (type == "call")
                {
                    var n = b["name"]?.ToString() ?? "";
                    if (!defs.TryGetValue(n, out var body)) throw new ProgError(id, $"no \"define {n}\" block");
                    if (seen.Add(n + (thread ? "|thread" : ""))) Go(body, false, thread);
                }
                foreach (var k in spec.Bodies) Go(ProgBlocks.List(b[k]), loop || type is "for" or "while" or "repeat", thread);
            }
        }
        static void FileThere(JsonObject b)
        {
            var id = ProgBlocks.Id(b); var path = b["path"]?.ToString();
            if (!File.Exists(ProgBlocks.AbsPath(path))) throw new ProgError(id, "script not found: " + System.IO.Path.GetFileName(path));
        }
        // the move the program went on from and nothing has asked about yet, block by block
        var calls = new HashSet<string>();
        string Moves(IEnumerable<JsonObject> list, string open)
        {
            foreach (var b in list)
            {
                var type = ProgBlocks.Type(b); var id = ProgBlocks.Id(b); var body = ProgBlocks.List(b["body"]);
                bool asks = ProgBlocks.SlotsOf(b).Select(s => ProgBlocks.Plugged(b, s.Key)).Where(p => p != null).SelectMany(ProgBlocks.Walk).Any(p => ProgBlocks.Type(p) == "is_moving");
                if (asks || type == "interrupt") open = null;
                if (IsMove(type) || type == "look_at" && RefIn(b, "who")?.Split('@')[0] == "sim")
                {
                    if (open != null) throw new ProgError(id, "the arm may still be on the move before this one, which the program doesn't wait for: put an isMoving block in between, like \"wait until not isMoving\", or interrupt motion");
                    open = GoesOn(b) ? id : null;
                }
                else if (type is "if") open = Moves(body, open) ?? open;
                else if (type is "ifelse" or "try") open = Moves(body, open) ?? Moves(ProgBlocks.List(b["else"]), open);
                else if (type is "ifelif") open = Moves(body, open) ?? Moves(ProgBlocks.List(b["elif"]), open) ?? Moves(ProgBlocks.List(b["else"]), open);
                else if (type is "for" or "while" or "repeat") { var once = Moves(body, open); open = Moves(body, asks ? null : once) ?? (asks ? null : open); }
                else if (type == "extend") open = Moves(heads[b["pair"].ToString()], open);
                else if (type == "call" && b["name"]?.ToString() is string n && calls.Add(n)) { open = Moves(defs[n], open); calls.Remove(n); }
            }
            return open;
        }
        void Inputs(JsonObject b)
        {
            foreach (var s in ProgBlocks.SlotsOf(b))
                if (ProgBlocks.Plugged(b, s.Key) is JsonObject p)
                {
                    if (ProgBlocks.Type(p) == "obj" && ProgObjectCheck(p["ref"]?.ToString(), s.Accepts, s.Key == "at" ? RefIn(b, "who") : null) is string why) throw new ProgError(ProgBlocks.Id(b), why);
                    if (ProgBlocks.Get(ProgBlocks.Type(p)).Py) FileThere(p);
                    if (ProgBlocks.Type(p) == "path" && SavedPath(p["ref"]?.ToString()) == null) throw new ProgError(ProgBlocks.Id(b), "this saved path is gone");
                    Inputs(p);
                }
        }
        Go(main, false); Moves(main, null);
    }
    static bool IsMove(string type) => type is "move" or "movej" or "move_arc" or "move_spline" or "move_path";
    /// <summary>A move the next block doesn't wait for.</summary>
    static bool GoesOn(JsonObject b) => b["wait"]?.ToString() == "and go on";

    /// <summary>The object dragged into an input, or null.</summary>
    static string RefIn(JsonObject b, string key) => ProgBlocks.Plugged(b, key) is JsonObject p && ProgBlocks.Type(p) == "obj" ? p["ref"]?.ToString() : null;

    /// <summary>The saved path dragged into an input, or null.</summary>
    static string RefOf(JsonObject b, string key) => ProgBlocks.Plugged(b, key)?["ref"]?.ToString();

    /// <summary>Why the real arm must not move now, or null.</summary>
    static string ArmTrouble(JsonObject st) => Truthy(st?["emergency_stop"]) ? "emergency stop" : Truthy(st?["protective_stop"]) || Truthy(st?["collision"]) ? "protective stop" : Truthy(st?["fault"]) ? "robot fault" : null;

    /// <summary>Run from Start. step: only the first block, then pause.</summary>
    public JsonObject RunProgram(bool real, bool step = false)
    {
        JsonObject Err(string e, string block = null) => ProgRefuse(e, block);
        if (ProgramOff) return new JsonObject { ["ok"] = false, ["error"] = "not in program mode" };
        if (TimelinePlaying) return Err("the timeline is playing from the phone: stop it first");
        if (EditsLocked) return new JsonObject { ["ok"] = false, ["error"] = "already running" };
        if (Holding || _jog.Jogging) return Err("let go of the arm first");
        ProgHighlight(null);
        List<JsonObject> main; Dictionary<string, List<JsonObject>> defs, heads; double[] q0 = null; bool there;
        try { (main, defs, heads) = ProgParts(); there = ProgAtStart(); if (!real) q0 = ProgStartQ(SimQ); } catch (ProgError e) { return ProgRefuse(e); }
        if (real && RealTrouble() is string why) return Err(why);
        if (real && !there) return Err("the robot isn't at the start pose: hold M until it is there");
        Python.ScriptRun.KillAll();   // scripts the last run left going on their own
        // a path the phone uploaded doesn't wait behind the program; this arm's buffer is freed before the first move (Runner.Main)
        bool drop = Rp.Uploaded && !Rp.Live;
        if (drop) { Rp.Uploaded = false; Rp.Phase = "stopped"; }
        EachArm(() => { if (Rp.Uploaded) StopRealPath(); return true; });
        StartRun(new ProgRun { Real = real, Phone = _onProgram, Paused = step, StepReq = step ? 1 : 0, StartQ = q0, DropPath = drop }, main, defs, heads);
        return new JsonObject { ["ok"] = true };
    }

    string RealTrouble() => !RobotConnected ? "the robot isn't connected" : ArmTrouble(ArmState) is string why ? "the robot can't move: " + why : null;

    void StartRun(ProgRun run, List<JsonObject> main, Dictionary<string, List<JsonObject>> defs, Dictionary<string, List<JsonObject>> heads)
    {
        bool real = run.Real;
        run.Active = true; run.Arm = _activeArm; run.Bot = Robot; run.SavedQ = MathX.Copy(SimQ); run.Seq = _run.Seq + 1;
        _run = run;
        _lastMotion["sim"] = null; SimGizmo = false; LinSim = 0;
        double pct = Math.Clamp((real ? Robot.Fraction : RobotConnected ? Robot.Fraction : null) ?? 1, 0.01, 1) * 100;
        if (!run.Single) ProgLog("info", real ? "program started on the robot" : "program started");
        run.Thread = new Thread(() => new Runner(this, run, defs, heads, pct).Main(main)) { IsBackground = true, Name = "program" };
        run.Thread.Start();
        Version++;
        Log.Info(run.Single ? $"single move start ({(real ? "real arm" : "sim")}, {pct:0}%)" : $"program speed {pct:0}% until a set speed block");
    }

    /// <summary>One move / movej block on its own, in either mode. Null when it started, else why not; `done` gets the ending.</summary>
    string RunSingle(bool real, JsonObject block, Action<string> done)
    {
        if (EditsLocked) return "already running";
        if (Holding || _jog.Jogging) return "let go of the arm first";
        if (real && RealTrouble() is string why) return why;
        StartRun(new ProgRun { Real = real, Single = true, Done = done }, new List<JsonObject> { block }, new(), new());
        return null;
    }

    /// <summary>Hold the program where it is, or let it go on. The real arm stops, and finishes its move when it goes on.</summary>
    public bool ToggleProgramPause()
    {
        if (!_run.Active) return false;
        _run.StepReq = 0; _run.Stepping = false; _run.Paused = !_run.Paused; Version++;
        return _run.Paused;
    }

    /// <summary>One block on (1) or back (-1). A running program pauses; an idle one starts paused.</summary>
    public JsonObject StepProgram(int dir, bool real = false)
    {
        var run = _run;
        if (!run.Active) return dir > 0 ? RunProgram(real, true) : new JsonObject { ["ok"] = false, ["error"] = "nothing to step back to" };
        if (dir < 0 && run.Steps == 0) return new JsonObject { ["ok"] = false, ["error"] = "nothing to step back to" };
        if (!run.Paused) { run.Stepping = false; run.Paused = true; if (dir < 0) run.StepReq = -1; }
        else if (dir < 0) { run.Stepping = false; run.StepReq = -1; }
        else if (!run.Stepping) run.StepReq = 1;
        Version++;
        return new JsonObject { ["ok"] = true };
    }

    public void StopProgram(bool wait = false)
    {
        Python.ScriptRun.KillAll();
        var run = _run;
        if (!run.Active || run.Stop) return;
        run.Stop = true;
        if (!run.Real) return;
        var t = new Thread(() => { lock (run.Cmd) run.Bot.StopMove(); }) { IsBackground = true, Name = "program-stop" };
        t.Start();
        if (wait) t.Join(2000);
    }

    /// <summary>The red button: the program and its scripts end, the arm stops as hard as it can and its power goes off, which
    /// closes the brakes. Call it without Sim.Lock: it must not wait for anything.</summary>
    public JsonObject EmergencyStop()
    {
        var run = _run; run.Stop = true;
        var bots = new HashSet<RobotArcs>(_bots.Values) { Robot }; if (run.Bot != null) bots.Add(run.Bot);
        var arms = bots.Where(b => b?.HasConnected == true).ToList();
        string err = null;
        foreach (var b in arms) try { if (b.EmergencyStop() is int c && c != 0) err = $"the arm stopped, but it refused to power off (code {c})"; } catch (Exception e) { err = "the stop didn't reach the robot: " + e.Message; }
        Python.ScriptRun.KillAll();
        var text = arms.Count == 0 ? "emergency stop: everything is stopped, no robot is connected" : err != null ? "emergency stop: " + err : "emergency stop: the arm is stopped and powered off. Power it on again from the teach pendant";
        ProgLog("error", text);
        // everything else that may be moving: a path, a hold, a jog
        ThreadPool.QueueUserWorkItem(_ => { try { lock (Lock) { EachArm(() => { Halt(); return true; }); SetPadTarget("sim"); Version++; } } catch (Exception e) { Log.Error("emergency stop", e); } });
        return new JsonObject { ["ok"] = err == null, ["robot"] = arms.Count > 0, ["error"] = err, ["text"] = text };
    }

    /// <summary>A file is being opened: stop the run and let it go, so it can't write into the new state.</summary>
    void DropProgram() { StopProgram(); if (_run.Active) _run = new ProgRun { Seq = _run.Seq }; }

    /// <summary>The program thread's work.</summary>
    sealed partial class Runner
    {
        readonly Sim _s; readonly ProgRun _r; readonly Dictionary<string, List<JsonObject>> _defs, _heads;
        ProgEval _ev; double _pct; double? _time;   // the speed %, or how long every move takes
        bool _ioReady; readonly bool[] _io = new bool[4]; double _timer;   // the main program's, like _past and Look At
        readonly Stopwatch _sw = Stopwatch.StartNew(); double _last;

        /// <summary>A list of blocks being run: the program, a branch, a loop's body or a block of the user's own.</summary>
        sealed class Frame { public string Kind; public List<JsonObject> List; public int At; public JsonObject Loop; public double C, N; public Frame Copy() => (Frame)MemberwiseClone(); }
        readonly List<Frame> _stack = new();
        Frame Top => _stack[^1];

        /// <summary>Everything as it was before a block, to step back to.</summary>
        sealed class Snap
        {
            public JsonObject Block; public List<Frame> Stack; public Dictionary<string, ProgVal> Vars; public double Pct, T, Timer; public double? Time; public double[] Q; public bool[] Io;
            public Aim Aim; public Dictionary<string, JsonObject> Cams; public Dictionary<string, GimbalLook> Gimbals;
        }
        readonly List<Snap> _past = new();

        public Runner(Sim s, ProgRun r, Dictionary<string, List<JsonObject>> defs, Dictionary<string, List<JsonObject>> heads, double pct) { _s = s; _r = r; _defs = defs; _heads = heads; _pct = pct; _m = this; }

        /// <summary>A file opened meanwhile dropped this run: it must not touch the new state.</summary>
        bool Dropped => !ReferenceEquals(_s._run, _r);
        T Locked<T>(Func<T> f) { lock (_s.Lock) { if (Dropped) throw new ProgStop(); using (_s.UsingArm(_r.Arm)) return f(); } }
        void Locked(Action f) => Locked(() => { f(); return true; });

        public void Main(List<JsonObject> main)
        {
            string err = null, block = null, finish = "done";
            try
            {
                if (_r.DropPath) lock (_r.Cmd) _r.Bot.AbortPathBuffer("rec");
                if (_r.Real) lock (_r.Cmd) { Check(); _r.Bot.StartMove(); _r.Bot.ForceFullSpeed(); }   // the blocks' speed is the speed: the pendant's % goes back after
                Aim start = null;
                Locked(() =>
                {
                    if (_r.Real && _s.RealQ != null) { _s.SimQ = MathX.Copy(_s.RealQ); _s.SnapCursorToEe(); }
                    if (_r.StartQ != null) { _s.SimQ = MathX.Copy(_r.StartQ); _s.SnapCursorToEe(); _s.MoveCursorChildren(); }
                    _ev = NewEval();
                    // the Look At component works in the program too, from its start
                    if (!_r.Single && Truthy(_s.SimTrack["added"]) && Truthy(_s.SimTrack["on"]) && _s.SimTrack["name"]?.ToString() is { Length: > 0 } n)
                        start = new Aim(IsPrimary(n) ? "the primary target" : _s.ProgObjectName(n), IsPrimary(n), n, null);
                });
                BakePaths(main); LoadScripts(main);
                _last = _sw.Elapsed.TotalSeconds;
                _aim = start;
                _stack.Add(new Frame { Kind = "main", List = main });
                Run(); Ends();
            }
            catch (ProgStop) { finish = "stopped"; }
            catch (ProgError e) { err = e.Message; block = e.Block; finish = "error"; }
            catch (Exception e) { err = e.Message; block = Blk; finish = "error"; Log.Error("program", e); }
            _r.Quit = true;
            if (_r.Real)
            {
                // an error part-way leaves nothing moving
                try { lock (_r.Cmd) { if (finish != "done") _r.Bot.StopMove(); _r.Bot.RestoreSpeed(); } } catch (Exception e) { Log.Info("program end: " + e.Message); }
            }
            _going?.Join(1000);
            foreach (var t in _threads.Values.ToList()) t.t.Join(1000);
            foreach (var h in _r.Hosts.Values) h.Dispose();
            foreach (var id in _r.Recorders.Keys.ToList()) _s.StopRecorder(_r, id, null);
            if (finish != "done" && !_r.Single) Python.ScriptRun.KillAll();
            if (!Dropped) try { Locked(() =>
            {
                _r.Active = false; _r.Paused = _r.Stepping = false; _r.Error = err; _r.ErrorBlock = block; _r.Finish = finish;
                _s.LinSim = 0; _s._progStaticKey = null;
                if (!_r.Real && !_r.Single) { _s.SimQ = _r.SavedQ; _s.SnapCursorToEe(); _s.MoveCursorChildren(); }
                _s.Version++;
                _r.Done?.Invoke(err ?? (finish == "stopped" ? "stopped" : null));
            }); } catch (ProgStop) { }
            if (_r.Single) { Log.Info($"single move {finish}{(err != null ? ": " + err : "")} ({_r.T:0.0} s)"); return; }
            if (err != null) _s.ProgLog("error", err, block, own: _r.OwnError);
            _s.ProgLog("info", $"program {(finish == "done" ? "finished" : "stopped")} after {_r.T:0.0} s");
        }

        // ------------------------------------------------------------ the stack
        void Run()
        {
            while (true)
            {
                var f = Top;
                if (f.At >= f.List.Count)
                {
                    if (f.Kind == "main") { if (IsMain && Gate()) continue; return; }
                    try { if (f.Kind != "loop" || !Again(f)) _stack.Remove(f); else f.At = 0; }
                    catch (ProgBack) { Back(); }
                    catch (ProgError e) { if (!Tried(e)) throw; }
                    continue;
                }
                if (Gate()) continue;
                Keep(f.List[f.At]);
                try { var b = f.List[f.At++]; One(b); }
                catch (ProgBack) { Back(); }
                catch (ProgError e) { if (!Tried(e)) throw; }
            }
        }

        /// <summary>Something couldn't be done inside a try block: go on with its "if it fails" part. False when there is none around it.</summary>
        bool Tried(ProgError e)
        {
            int i = _stack.FindLastIndex(f => f.Kind == "try");
            if (i < 0 || e is ProgFault) return false;
            var b = _stack[i].Loop;
            _stack.RemoveRange(i, _stack.Count - i);
            _r.OwnError = false;
            _s.ProgLog("info", "try: " + e.Message, e.Block);
            Locked(() => { if (e.Block != null) _r.Results[e.Block] = "⚠ " + e.Message; _s.Version++; });
            Push("body", ProgBlocks.List(b["else"]));
            return true;
        }

        /// <summary>Between two blocks: wait here while paused. True when a step back put the program somewhere else.</summary>
        bool Gate()
        {
            if (!IsMain) { ThreadGate(); return false; }
            if (_r.Stepping && Going) WaitGoing();   // step by step, one move at a time
            _r.Stepping = false;
            while (_r.Paused)
            {
                Check();
                int req = _r.StepReq; _r.StepReq = 0;
                if (req > 0) { _r.StepNo++; _r.Stepping = true; break; }
                if (req < 0 && _past.Count > 0) { Back(); return true; }
                if (Blk != NextId) Locked(() => { Blk = NextId; _s.Version++; });   // the block it waits in front of
                Thread.Sleep(20);
            }
            Check(); _last = _sw.Elapsed.TotalSeconds;
            return false;
        }
        string NextId => Top.At < Top.List.Count ? ProgBlocks.Id(Top.List[Top.At]) : null;

        void Keep(JsonObject b)
        {
            if (!IsMain) return;   // steps back go through the main program
            Locked(() => _past.Add(new Snap
            {
                Block = b, Stack = _stack.Select(x => x.Copy()).ToList(), Vars = new(_ev.Vars), Pct = _pct, Time = _time, T = _r.T, Timer = _timer, Q = MathX.Copy(_s.SimQ), Io = _ioReady ? (bool[])_io.Clone() : null,
                Aim = _aim, Cams = _r.Cams.ToDictionary(k => k.Key, k => (JsonObject)k.Value.DeepClone()), Gimbals = new(_r.Gimbals),
            }));
            if (_past.Count > 500) _past.RemoveAt(0);
            _r.Steps = _past.Count;
        }

        /// <summary>Undo the last block: the arm goes back to where it was before it, and variables, speed, outputs, cameras and
        /// Look At are as they were. What a script, a recording or the log did stays done.</summary>
        void Back()
        {
            _r.StepReq = 0;
            if (_past.Count == 0) return;
            if (Going) { _cut++; while (Going) { Thread.Sleep(10); Check(); } }
            var s = _past[^1]; _past.RemoveAt(_past.Count - 1); _r.Steps = _past.Count;
            var id = ProgBlocks.Id(s.Block);
            if (ProgBlocks.Type(s.Block) == "split" && _threads.TryGetValue(s.Block["pair"].ToString(), out var th)) { th.r._quit = true; th.t.Join(2000); }
            Locked(() => { Blk = id; _r.Results.Remove(id); _r.Cams = s.Cams; _r.Gimbals = s.Gimbals; _ev.Vars.Clear(); foreach (var v in s.Vars) _ev.Vars[v.Key] = v.Value; _s.Version++; });
            _aim = s.Aim;
            _r.Stepping = true;   // the way back runs although the program is paused
            try
            {
                if (s.Io != null && _ioReady && !s.Io.SequenceEqual(_io)) SetIo(id, s.Io);
                bool line = ProgBlocks.Type(s.Block) == "move";
                double[] pose = null; Locked(() => pose = _s.AuboPose(_s.Kin.Fk(s.Q)));
                try { Way(id, !line, line ? pose : s.Q, null); }
                catch (ProgError) when (line) { Way(id, true, s.Q, null); }
                if (!_r.Real) Locked(() => { _s.SimQ = MathX.Copy(s.Q); _s.SnapCursorToEe(); _s.MoveCursorChildren(); });
            }
            catch (ProgBack) { }   // pressed again on the way: the next one back goes on from here
            finally { _r.Stepping = false; }
            _stack.Clear(); _stack.AddRange(s.Stack.Select(x => x.Copy()));
            _pct = s.Pct; _time = s.Time; _r.T = s.T; _timer = s.Timer;
        }

        // ------------------------------------------------------------ time
        void Check()
        {
            if (_r.Stop || _quit) throw new ProgStop();
            if (!IsMain) { if (_r.Quit) throw new ProgStop(); }
            else if (_r.Fail is ProgError f) throw f as ProgFault ?? new ProgFault(f.Block, f.Message);
            if (!_r.Real) return;
            if (!_r.Bot.HasConnected) throw new ProgFault(Blk, "the robot's connection was lost");
        }

        /// <summary>Paused, and no step is on its way.</summary>
        bool Held => _r.Paused && !(_kind == Kinds.Thread ? _step : _r.Stepping);

        /// <summary>Wait in the middle of a block until the program goes on; a step forward finishes the block, a step back undoes it.</summary>
        void Hold()
        {
            while (Held)
            {
                Thread.Sleep(20); Check(); CutCheck();
                if (_kind == Kinds.Thread) StepAlong();
                if (!IsMain) continue;
                int req = _r.StepReq; _r.StepReq = 0;
                if (req > 0) { _r.StepNo++; _r.Stepping = true; }
                if (req < 0) throw new ProgBack();
            }
            _last = _sw.Elapsed.TotalSeconds;
        }

        /// <summary>About 15 ms of program time; waits while paused (hold false: the caller sees to a pause itself).</summary>
        double Tick(int ms = 15, bool hold = true)
        {
            Thread.Sleep(ms);
            Check(); CutCheck();
            if (hold && Held) Hold();
            if (IsMain && _r.Stepping && _r.StepReq < 0) { _r.StepReq = 0; throw new ProgBack(); }
            double now = _sw.Elapsed.TotalSeconds, dt = now - _last; _last = now;
            if (IsMain) _r.T += dt;
            return dt;
        }

        // ------------------------------------------------------------ values
        void Noted(string id, string type, ProgVal v)
        {
            if (type is "joint_pose" or "offset" or "pose_joints" or "offset_joints" or "cur" or "target") _r.Results[id] = v.ToString();
        }

        /// <summary>Not as asked, but the program goes on: a line in the log and a note on the block.</summary>
        void Warn(string id, string text)
        {
            _s.ProgLog("warning", text, id);
            if (id != null) Locked(() => { _r.Results[id] = "⚠ " + text; _s.Version++; });
        }

        /// <summary>Work something out with the arm where it really is.</summary>
        T Value<T>(Func<T> f)
        {
            // Python functions are called between two tries, not under the lock
            Dictionary<string, ProgVal> done = null;
            while (true)
                try { return ValueNow(f, done); }
                catch (ProgPyCall c) { (done ??= new())[ProgBlocks.Id(c.Block)] = CallPy(c); }
        }
        T ValueNow<T>(Func<T> f, Dictionary<string, ProgVal> done)
        {
            double[] real = null;
            if (_r.Real) real = _r.Bot.GetJoints() ?? throw new ProgFault(Blk, "can't read the robot's joints");
            return Locked(() => { _ev.PyDone = done; _ev.SetQ((real ?? _s.SimQ).Take(_s.Kin.Dof).ToArray()); return f(); });
        }

        bool ReadEe(int i) => _r.Real ? _r.Bot.GetToolOutput(i) ?? throw new ProgFault(Blk, "can't read the end effector's state") : _m._io[i];

        /// <summary>Set the four end effector outputs and wait until the arm reports them: it takes a moment to change a pin's
        /// direction and to report its new state. A pin that doesn't follow gets a second try, then a warning that says why.</summary>
        void SetIo(string id, bool[] on)
        {
            if (_r.Real)
            {
                var bot = _r.Bot;
                void Send(int i, Func<int> f)
                {
                    lock (_r.Cmd) { Check(); if (f() is int c && c != 0) throw new ProgFault(id, $"the robot refused end effector output {i + 1} (code {c})"); }
                }
                // up to `seconds` for every pin to pass; the pins that don't
                List<int> Late(double seconds, Func<int, bool> good)
                {
                    var sw = System.Diagnostics.Stopwatch.StartNew(); var left = Enumerable.Range(0, 4).ToList();
                    while (true)
                    {
                        left.RemoveAll(i => good(i));
                        if (left.Count == 0 || sw.Elapsed.TotalSeconds > seconds) return left;
                        Thread.Sleep(20); Check();
                    }
                }
                if (!_m._ioReady)
                {
                    for (int i = 0; i < 4; i++) { int k = i; Send(k, () => bot.SetToolIoInput(k, false)); }
                    Late(1, i => bot.IsToolIoInput(i) != true);
                }
                for (int i = 0; i < 4; i++) { int k = i; Send(k, () => bot.SetToolOutput(k, on[k])); }
                var late = Late(0.5, i => bot.GetToolOutput(i) == on[i]);
                if (late.Count > 0)
                {
                    foreach (int k in late) Send(k, () => bot.SetToolOutput(k, on[k]));
                    late = Late(1, i => bot.GetToolOutput(i) == on[i]);
                }
                foreach (int i in late)
                    Warn(id, $"end effector output {i + 1} doesn't switch {(on[i] ? "on" : "off")}" + (bot.IsToolIoInput(i) == true ? ": the robot has it set as an input" : bot.ToolOutputFunction(i) is string fn ? $": the robot uses it for {fn}" : ""));
            }
            on.CopyTo(_m._io, 0);
        }

        // ------------------------------------------------------------ blocks
        void At(string id) => Locked(() => { if (Blk != id) { Blk = id; _s.Version++; } });
        bool Cond(JsonObject b, string key = "c") { At(ProgBlocks.Id(b)); return Value(() => _ev.In(b, key).True); }
        void Push(string kind, IEnumerable<JsonObject> list, JsonObject loop = null, double n = 0) => _stack.Add(new Frame { Kind = kind, List = list.ToList(), Loop = loop, N = n });

        /// <summary>A loop's body is through: is there another round?</summary>
        bool Again(Frame f)
        {
            Tick(1);   // a loop without moves or delays must not take the whole processor
            var b = f.Loop; var id = ProgBlocks.Id(b);
            switch (ProgBlocks.Type(b))
            {
                case "while": return Cond(b);
                case "repeat":
                    if (++f.C >= f.N) return false;
                    At(id); Locked(() => _r.Results[id] = $"{f.C + 1:0} / {f.N:0}");
                    return true;
                default:
                {
                    var name = b["var"]?.ToString() ?? "";
                    Value(() => _ev.Vars[name] = ProgVal.Num((_ev.Vars.TryGetValue(name, out var v) ? v.N : 0) + _ev.N(b, "s")));
                    Locked(() => _r.Results[id] = $"{name} = {_ev.Vars[name]}");
                    return Cond(b);
                }
            }
        }

        /// <summary>Leave the lists inside the innermost loop.</summary>
        void ToLoop() { while (Top.Kind != "loop") _stack.RemoveAt(_stack.Count - 1); }

        void One(JsonObject b)
        {
            Check();
            var id = ProgBlocks.Id(b); var body = ProgBlocks.List(b["body"]);
            At(id);
            switch (ProgBlocks.Type(b))
            {
                case "break": ToLoop(); _stack.RemoveAt(_stack.Count - 1); break;
                case "continue": ToLoop(); Top.At = Top.List.Count; break;
                case "stop": _stack.RemoveRange(1, _stack.Count - 1); Top.At = Top.List.Count; break;   // this thread is through, the others go on
                case "move": { var to = Facing(id, Value(() => _ev.In(b, "pose")).V); var t = _time; Go(id, b, r => r.Way(id, false, to, t)); break; }
                case "movej": { var to = Value(() => _ev.In(b, "q")).V; var t = _time; Go(id, b, r => r.Way(id, true, to, t)); break; }
                case "move_arc":
                {
                    double[] via = null, to = null; Value(() => { via = _ev.In(b, "via").V; to = _ev.In(b, "to").V; return true; });
                    to = Facing(id, to); var t = _time; Go(id, b, r => r.Arc(id, via, to, t)); break;
                }
                case "move_spline": { var pts = Value(() => _s.SplinePoints(_ev, b)); var t = _time; Go(id, b, r => r.Spline(id, pts, t)); break; }
                case "move_path": Go(id, b, r => r.PlayPath(id, RefOf(b, "p"))); break;
                case "interrupt": Interrupt(id); break;
                case "split": Split(id, b["pair"].ToString()); break;
                case "extend": Push("body", _heads[b["pair"].ToString()]); break;
                case "wait_go":
                    if (_r.Paused) break;   // step by step it is waiting anyway
                    _s.ProgLog("info", "waiting: press Resume to go on", id);
                    Locked(() => { _r.Paused = true; _r.StepReq = 0; _s.Version++; });
                    break;
                case "timer_reset": Locked(() => _m._timer = _r.T); break;
                case "py_call": { var v = Value(() => _ev.Eval(b)); Locked(() => { _r.Results[id] = v.ToString(); _s.Version++; }); break; }
                case "delay": Wait(Value(() => _ev.N(b, "t"))); break;
                case "set_speed":
                {
                    double v = Value(() => _ev.N(b, "v"));
                    if (v <= 0) throw new ProgError(id, "the speed must be over 0 %");
                    _time = null; _pct = Math.Min(100, v);
                    if (v > 100) Warn(id, $"{v:0.#}% is over the most: 100% is used");
                    else if (ProgBlocks.Plugged(b, "v") != null) Locked(() => _r.Results[id] = $"{_pct:0.#}%");
                    break;
                }
                case "set_time":
                {
                    double t = Value(() => _ev.N(b, "t"));
                    if (t <= 0) throw new ProgError(id, "the time must be over 0 s");
                    _time = t;
                    if (ProgBlocks.Plugged(b, "t") != null) Locked(() => _r.Results[id] = $"{t:0.##} s");
                    break;
                }
                case "ee":
                {
                    var on = Value(() => new[] { "s1", "s2", "s3", "s4" }.Select(k => _ev.N(b, k) != 0).ToArray());
                    if (!_m._ioReady && _m._past.Count > 0) _m._past[^1].Io = _r.Real ? Enumerable.Range(0, 4).Select(i => _r.Bot.GetToolOutput(i) ?? false).ToArray() : new bool[4];
                    SetIo(id, on);
                    _m._ioReady = true;
                    Locked(() => { _r.Results[id] = string.Join("  ", on.Select((x, i) => $"{i + 1} {(x ? "on" : "off")}")); _s.Version++; });
                    break;
                }
                case "if": if (Cond(b)) Push("body", body); break;
                case "try": Push("try", body, b); break;
                case "ifelse": Push("body", Cond(b) ? body : ProgBlocks.List(b["else"])); break;
                case "ifelif": Push("body", Cond(b) ? body : Cond(b, "c2") ? ProgBlocks.List(b["elif"]) : ProgBlocks.List(b["else"])); break;
                case "while": if (Cond(b)) Push("loop", body, b); break;
                case "repeat":
                {
                    double n = Math.Round(Value(() => _ev.N(b, "n")));
                    if (n < 1) break;
                    Locked(() => _r.Results[id] = $"1 / {n:0}");
                    Push("loop", body, b, n);
                    break;
                }
                case "for":
                {
                    var name = b["var"]?.ToString() ?? "";
                    Value(() => _ev.Vars[name] = ProgVal.Num(_ev.N(b, "a")));
                    Locked(() => _r.Results[id] = $"{name} = {_ev.Vars[name]}");
                    if (Cond(b)) Push("loop", body, b);
                    break;
                }
                case "wait_until":
                {
                    double limit = Value(() => _ev.N(b, "t")), t = 0;
                    while (!Cond(b))
                    {
                        if (limit > 0 && t >= limit) throw new ProgError(id, $"still waiting after {limit:0.##} s");
                        t += Tick(30);
                    }
                    break;
                }
                case "set_var":
                {
                    var name = b["name"]?.ToString() ?? "";
                    Value(() =>
                    {
                        var v = _ev.In(b, "v");
                        _ev.Vars[name] = v; _r.Results[id] = $"{name} = {v}";
                        return true;
                    });
                    break;
                }
                case "error": _r.OwnError = true; throw new ProgError(id, Value(() => _ev.In(b, "v").ToString()) is { Length: > 0 } why ? why : "stopped by an error block");
                case "print":
                case "warn":
                {
                    var text = Value(() => _ev.In(b, "v").ToString());
                    _s.ProgLog(ProgBlocks.Type(b) == "warn" ? "warning" : "print", text, id, own: true);
                    if (ProgBlocks.Plugged(b, "v") != null) Locked(() => { _r.Results[id] = text; _s.Version++; });
                    break;
                }
                case "call":
                    if (_stack.Count(f => f.Kind == "call") >= 50) throw new ProgError(id, "this block keeps running itself");
                    Push("call", _defs[b["name"]?.ToString() ?? ""]);
                    break;
                case "run_py": RunScript(id, b); break;
                case "look_at": Look(id, b); break;
                case "look_off":
                {
                    var who = RefIn(b, "who");
                    if (who.Split('@')[0] == "sim") _aim = null;
                    else Locked(() => _r.Gimbals[who.Split('#')[0]] = new GimbalLook());
                    break;
                }
                case "photo": Photo(id, b); break;
                case var t when t.StartsWith("cam_") || t.StartsWith("rec_"): Camera(id, t, b); break;
            }
        }

        void Wait(double s) { while (s > 0) s -= Tick(); }

        void RunScript(string id, JsonObject b)
        {
            var path = ProgBlocks.AbsPath(b["path"].ToString()); var name = System.IO.Path.GetFileName(path); var sim = _s;
            bool wait = b["wait"]?.ToString() != "run independently";
            Python.ScriptRun p;
            try
            {
                p = new Python.ScriptRun(path, l => sim.ProgLog("script", l, id), wait ? null : r =>
                {
                    if (r.Killed) return;
                    if (r.Code != 0) sim.ProgLog("error", $"{name} failed: {(r.LastErr == "" ? "exit code " + r.Code : r.LastErr)}", id); else sim.ProgLog("info", $"{name} finished", id);
                });
            }
            catch (Exception e) { throw new ProgError(id, "can't run Python: " + e.Message); }
            Locked(() => { _r.Results[id] = wait ? "running" : "running on its own"; _s.Version++; });
            if (!wait) return;
            try { while (!p.Done) Tick(); }
            catch { p.Kill(); throw; }
            if (p.Code != 0) throw new ProgError(id, $"{name} failed: {(p.LastErr == "" ? "exit code " + p.Code : p.LastErr)}");
            Locked(() => _r.Results[id] = "finished");
        }

        /// <summary>look_at: the arm (its Look At turns the tool) or a gimbal, to an object, the primary target or a pose's position.</summary>
        void Look(string id, JsonObject b)
        {
            var who = RefIn(b, "who"); double pct = Value(() => _ev.N(b, "v"));
            if (pct <= 0) throw new ProgError(id, "the speed must be over 0 %");
            if (pct > 100) { Warn(id, $"{pct:0.#}% is over the most: 100% is used"); pct = 100; }
            var at = ProgBlocks.Plugged(b, "at"); Aim aim;
            if (ProgBlocks.Type(at) == "target") aim = new Aim("the primary target", true, null, null);
            else if (RefIn(b, "at") is string r) aim = r.Split('@')[0] == "sim" ? new Aim("Sim Arm Cursor", false, "sim", null) : new Aim(Locked(() => _s.ProgObjectName(r)), false, r.Split('#')[0], null);
            else aim = Value(() => new Aim("the pose", false, null, _s.WorldFromAubo(_ev.In(b, "at").V).P));
            if (who.Split('@')[0] == "sim")
            {
                // turn to it on the spot; the moves after this one arrive facing it
                Settle(id);
                var before = _aim; _aim = aim; double was = _pct; _pct = pct;
                try { Go(id, b, r => r.Way(id, false, Facing(id, Value(() => _ev.Pose)), null)); }
                catch (ProgError) { _aim = before; throw; }   // in a try block the program goes on
                finally { _pct = was; }
                return;
            }
            var gid = who.Split('#')[0];
            double dur = 0;
            Locked(() =>
            {
                Vec3? Pos() => aim.Primary ? _s.PrimaryTargetPos() : aim.Object == "sim" ? _s.SimCursorPos : aim.Fixed ?? _s.TrackTargetPos(aim.Object);
                if (Pos() is Vec3 at0) dur = 1.5 * Gimbals.AimTurn(gid, at0) / (60 * pct / 100);   // eased: 1.5 times as fast in the middle
                else if (aim.Primary) throw new ProgError(id, NoPrimary);
                else Warn(id, $"{aim.Name} is gone");
                _r.Gimbals[gid] = new GimbalLook { On = true, Pos = Pos, T0 = GimbalLook.Now, Dur = dur, From = Gimbals.TargetOf(gid) };
            });
            Wait(dur);
        }

        /// <summary>The camera blocks: changes are kept in the run, the camera's own settings aren't touched.</summary>
        void Camera(string id, string type, JsonObject b)
        {
            var cam = RefIn(b, "cam"); var name = Locked(() => _s.ProgObjectName(cam));
            if (cam.Split('@')[0] == "sim") { Warn(id, "the Sim Arm Cursor's camera is a simulated view: it can't be recorded or run a script"); return; }
            cam = cam.Split('#')[0]; double n = type == "cam_setup" ? Value(() => _ev.N(b, "n")) : 0;
            var eff = Locked(() => (JsonObject)_s.EffCam(_s.FindObject(cam))?.DeepClone()) ?? throw new ProgError(id, "this object is gone");
            var kind = CamType(eff); bool on = eff["enabled"] is not JsonNode en || Truthy(en), master = Locked(() => CamMaster(_s.FindObject(cam)?["camera"] as JsonObject));
            void Set(params (string k, JsonNode v)[] ch) => Locked(() =>
            {
                if (!_r.Cams.TryGetValue(cam, out var c)) _r.Cams[cam] = c = new JsonObject();
                foreach (var (k, v) in ch) c[k] = v;
                _s.Version++;
            });
            void StopRec() { if (_r.SonyRec.Contains(cam)) { Locked(() => _r.SonyRec.Remove(cam)); _s.ProgLog("info", $"{name}: recording stopped, the film is on the camera's card", id); } _s.StopRecorder(_r, cam, id); }
            switch (type)
            {
                case "cam_on": Set(("enabled", true)); if (!master) Warn(id, CamOffText(name)); break;
                case "cam_off": StopRec(); Set(("enabled", false)); break;
                case "cam_script":
                    Set(("type", "opencv"), ("script", ProgBlocks.AbsPath(b["path"].ToString())), ("no_script", false));
                    break;
                case "cam_setup":
                {
                    var to = b["kind"]?.ToString() switch { "Sony" => "sony", "OpenCV script" => "opencv", _ => "webcam" };
                    if (to != kind) StopRec();
                    Set(("type", to), ("cv_index", (int)Math.Max(-1, n)));
                    break;
                }
                case "rec_start":
                    if (_r.Recorders.ContainsKey(cam) || _r.SonyRec.Contains(cam)) { Warn(id, $"{name} is recording already"); break; }
                    if (!master) { Warn(id, CamOffText(name)); break; }
                    if (!on) { Warn(id, $"{name} is disabled: nothing is recorded"); break; }
                    if (kind == "sim") { Warn(id, $"{name} is a simulated camera: it can't be recorded"); break; }
                    if (kind == "sony") Locked(() => { _r.SonyRec.Add(cam); _s.Version++; });
                    else
                    {
                        var frames = _s.CamFrames;
                        _r.Recorders[cam] = new Media.CamRecorder(name, () => frames.TryGetValue(cam, out var j) ? j : null);
                    }
                    _s.ProgLog("info", kind == "sony" || _s.CamFrames.ContainsKey(cam) ? $"{name}: recording" : $"{name}: recording starts with its first picture", id);
                    break;
                case "rec_stop":
                    if (!_r.Recorders.ContainsKey(cam) && !_r.SonyRec.Contains(cam)) Warn(id, $"{name} isn't recording");
                    else StopRec();
                    break;
            }
        }

        // ------------------------------------------------------------ moves
        /// <summary>A move to a pose or to joints, at the set speed or in `time` seconds.</summary>
        void Way(string id, bool joint, double[] to, double? time)
        {
            while (!Move(id, joint, to, time)) time = null;   // paused on the way: from where the arm stopped, at the speed it had
        }

        /// <summary>False when a pause stopped the real arm part-way.</summary>
        bool Move(string id, bool joint, double[] target, double? time)
        {
            // the way there, checked on the arm's model before anything moves
            ProgMove mv = null; List<double[]> way = null; double pct = _held ?? _pct; _held = null; bool slow = false;
            Value(() =>
            {
                var q0 = _ev.Q; var pose = _ev.Pose;
                mv = joint ? ProgMove.Joints(q0, target, pct) : ProgMove.Line(pose, target, pct);
                if (time is double t && !mv.Nothing) { _r.Results[id] = TimeText(mv, t, out pct, out slow); _s.Version++; }
                mv.At(pct);
                way = joint ? new List<double[]> { q0, target } : LineWay(id, q0, target, mv);
                return true;
            });
            return Ride(id, mv, way, pct, slow, joint, target, () => joint ? _r.Bot.MoveJointCode(target, mv.A, mv.V) : _r.Bot.MoveLineCode(target, mv.A, mv.V));
        }

        /// <summary>Send a move and see it through, the sim arm playing along `way`. False when a pause stopped the real arm part-way.</summary>
        bool Ride(string id, ProgMove mv, List<double[]> way, double pct, bool slow, bool joint, double[] target, Func<int> send)
        {
            if (mv.Nothing) return true;
            if (slow) Warn(id, _r.Results[id].Replace("⚠ ", ""));
            if (_r.Real)
                lock (_r.Cmd)
                {
                    Check();
                    if (Locked(() => ArmTrouble(_s.ArmState)) is string why) throw new ProgFault(id, "the robot can't move: " + why);
                    int code = send();
                    if (code != 0) throw new ProgFault(id, $"the robot refused the move (code {code})");
                }
            double at = 0; bool started = false; int idle = 0; double nextPoll = 0;
            while (true)
            {
                if (_r.Real && Held)
                {
                    Halt();
                    _held = pct;
                    try { Hold(); } catch { _held = null; throw; }   // interrupted while it stands: nothing to stop
                    return false;
                }
                double u = mv.U(at);
                Locked(() =>
                {
                    double x = u * (way.Count - 1); int i = Math.Min((int)x, way.Count - 2);
                    var prev = _s.SimEe.P;
                    _s.SimQ = way[i].Zip(way[i + 1], (a, b) => a + (b - a) * (x - i)).ToArray();
                    _s.SnapCursorToEe(); _s.MoveCursorChildren();
                    _s.NoteMotion("sim", prev, _s.SimEe.P, _r.T);
                });
                if (at >= mv.T && !_r.Real) return true;
                if (_r.Real && at >= nextPoll)
                {
                    nextPoll = at + 0.04;
                    if (_r.Bot.GetExecId() != -1) { started = true; idle = 0; }
                    else if (++idle >= 2 && (started || at > 1.0))
                    {
                        // nothing is moving any more: it must be there
                        if (Arrived(joint, target)) return true;
                        Check();
                        if (started ? idle >= 8 : at > 3) { NotThere(id, started, joint, target); return true; }
                    }
                }
                try { at += Tick(hold: !_r.Real); }
                catch (Exception e) when (_r.Real && e is ProgBack or ProgCut) { if (_r.Real) Halt(); throw; }
            }
        }
        /// <summary>The arm stands away from its target: an error that says why, or how far away. Returns when it got there after all.</summary>
        void NotThere(string id, bool started, bool joint, double[] target)
        {
            if (WhyStopped() is string why) throw new ProgFault(id, "the robot stopped: " + why);
            if (Arrived(joint, target)) return;
            if (!started) throw new ProgFault(id, "the robot didn't start moving");
            if (_r.Bot.GetJoints() is not { } q) throw new ProgFault(id, "the robot stopped before it got there");
            var (mm, deg) = Locked(() =>
            {
                Pose At(double[] j) => _s.ArmBase.Inverse() * _s.Kin.Fk(j.Take(_s.Kin.Dof).ToArray());
                var a = At(q); var t = joint ? At(target) : ProgEval.Of(target);
                return ((a.P - t.P).Length * 1000, a.Q.AngleTo(t.Q) / MathX.Deg);
            });
            throw new ProgFault(id, $"the robot stopped {mm:0.0} mm and {deg:0.0}° before it got there");
        }

        /// <summary>The arm stands though it shouldn't: its state is read twice a second, so give the reason time to come in.</summary>
        string WhyStopped()
        {
            for (int i = 0; ; i++)
            {
                if (Locked(() => ArmTrouble(_s.ArmState)) is string why) return why;
                if (i >= 35) return null;
                Thread.Sleep(20); Check();
            }
        }
        double? _held;   // the speed of the move a pause interrupted

        /// <summary>Stop the real arm in its move and wait until it stands, ready for the next one.</summary>
        void Halt()
        {
            lock (_r.Cmd) { Check(); _r.Bot.StopMove(); }
            _was = null;
            for (int i = 0; i < 80; i++) { Thread.Sleep(25); if (Settled()) break; }
            lock (_r.Cmd) { Check(); _r.Bot.StartMove(); }
        }

        double[] _was;
        /// <summary>The real arm's joints haven't changed since the last look; the sim arm goes to where they are.</summary>
        bool Settled()
        {
            var q = _r.Bot.GetJoints(); if (q == null) return false;
            bool still = _was != null && MathX.MaxAbsDiff(q, _was) < 2e-4; _was = still ? null : q;
            Locked(() => { _s.SimQ = q.Take(_s.Kin.Dof).ToArray(); _s.SnapCursorToEe(); _s.MoveCursorChildren(); });
            return still;
        }

        bool Arrived(bool joint, double[] target)
        {
            var q = _r.Bot.GetJoints();
            if (q == null) return false;
            if (joint) return MathX.MaxAbsDiff(q, target) < 0.02;
            return Locked(() =>
            {
                var a = _s.ArmBase.Inverse() * _s.Kin.Fk(q.Take(_s.Kin.Dof).ToArray()); var t = ProgEval.Of(target);
                return (a.P - t.P).Length < 0.003 && a.Q.AngleTo(t.Q) < 0.02;
            });
        }

        /// <summary>The joints along the straight line.</summary>
        List<double[]> LineWay(string id, double[] q0, double[] to, ProgMove mv)
        {
            var a = ProgEval.Of(_ev.Pose); var b = ProgEval.Of(to);
            return ToolWay(q0, mv, u => new Pose(Vec3.Lerp(a.P, b.P, u), Quat.Slerp(a.Q, b.Q, u)),
                () => new ProgError(id, "the arm can't reach along this straight line (try move joints)"), () => new ProgError(id, "this straight line passes a singularity or a joint limit (try move joints)"));
        }

        /// <summary>Joints every 5 mm / 1° of the tool's way (`at`: where it is after a part of it, 0 to 1), each solved from the one before.</summary>
        List<double[]> ToolWay(double[] q0, ProgMove mv, Func<double, Pose> at, Func<ProgError> unreachable, Func<ProgError> singular)
        {
            int n = (int)Math.Clamp(Math.Ceiling(Math.Max(mv.Dist / 0.005, mv.Turn / MathX.Deg)), 1, 2000);
            var o = new List<double[]> { q0 };
            for (int i = 1; i <= n; i++)
            {
                double u = (double)i / n;
                var p = _s.ArmBase * at(u);
                var q = _s.Kin.Ik(p, o[^1], 1e-4, 5e-4);
                if (q == null) throw unreachable();
                q = _s.Kin.UnwrapToward(q, o[^1]);
                if (!_s.Kin.WithinLimits(q) || MathX.MaxAbsDiff(q, o[^1]) > 20 * MathX.Deg) throw singular();
                o.Add(q);
            }
            return o;
        }
    }
}
