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
/// </summary>
public sealed partial class Sim
{
    sealed class ProgRun
    {
        public volatile bool Active, Paused, Stop;
        public bool Real;
        /// <summary>One move on its own (a voice command), not the block program: the sim arm stays where it ends, the playhead doesn't move.</summary>
        public bool Single;
        /// <summary>Single moves: told how it ended (null = there, else why not), under the lock.</summary>
        public Action<string> Done;
        public string Arm, Block, Error, ErrorBlock, Finish;
        public double T;
        public int Seq;                       // one per run, so the window reports an error once
        public double[] SavedQ;
        public RobotArcs Bot;
        /// <summary>Held while a command goes to the arm, so a stop can't slip in between the check and the move.</summary>
        public readonly object Cmd = new();
        public readonly Dictionary<string, string> Results = new();
        public void ClearResults() { if (Active) return; Results.Clear(); Error = null; ErrorBlock = null; Finish = null; }
        public Thread Thread;
    }
    ProgRun _run = new();
    sealed class ProgStop : Exception { }
    enum Flow { Next, Break, Continue }

    public bool ProgramRunning => _run.Active;
    public bool ProgramOnReal => _run.Active && _run.Real;

    /// <summary>What stops a run before it starts: missing inputs, break outside a loop, calls to blocks that aren't defined.</summary>
    void CheckProgram(List<JsonObject> main, Dictionary<string, List<JsonObject>> defs)
    {
        var seen = new HashSet<string>();
        void Go(IEnumerable<JsonObject> list, bool loop)
        {
            foreach (var b in list)
            {
                var id = ProgBlocks.Id(b); var type = ProgBlocks.Type(b); var spec = ProgBlocks.Get(type);
                Inputs(b);
                if (type is "break" or "continue" && !loop) throw new ProgError(id, type + " only works inside a loop");
                if (type is "set_var" or "change_var" or "for" && string.IsNullOrWhiteSpace(b[type == "for" ? "var" : "name"]?.ToString())) throw new ProgError(id, "the variable needs a name");
                if (type == "call")
                {
                    var n = b["name"]?.ToString() ?? "";
                    if (!defs.TryGetValue(n, out var body)) throw new ProgError(id, $"no \"define {n}\" block");
                    if (seen.Add(n)) Go(body, false);
                }
                foreach (var k in spec.Bodies) Go(ProgBlocks.List(b[k]), loop || type is "for" or "while" or "repeat");
            }
        }
        void Inputs(JsonObject b)
        {
            foreach (var s in ProgBlocks.Get(ProgBlocks.Type(b)).Slots)
            {
                if (ProgBlocks.Plugged(b, s.Key) is JsonObject p) Inputs(p);
                else if (!s.Literal) throw new ProgError(ProgBlocks.Id(b), s.Accepts switch { "pose" => "needs a pose block", "joints" => "needs a joints block", _ => "needs a condition block" });
            }
        }
        Go(main, false);
    }

    /// <summary>Why the real arm must not move now, or null.</summary>
    static string ArmTrouble(JsonObject st) => Truthy(st?["emergency_stop"]) ? "emergency stop" : Truthy(st?["protective_stop"]) || Truthy(st?["collision"]) ? "protective stop" : Truthy(st?["fault"]) ? "robot fault" : null;

    public JsonObject RunProgram(bool real)
    {
        JsonObject Err(string e, string block = null)
        {
            _run.ClearResults(); _run.Error = e; _run.ErrorBlock = block; Version++;
            return new JsonObject { ["ok"] = false, ["error"] = e, ["block"] = block };
        }
        if (!ProgramMode) return new JsonObject { ["ok"] = false, ["error"] = "not in program mode" };
        if (EditsLocked) return new JsonObject { ["ok"] = false, ["error"] = "already running" };
        if (Holding || _jog.Jogging) return Err("let go of the arm first");
        ProgHighlight(null);
        var stacks = ProgBlocks.Stacks(ProgDoc).Select(s => ProgBlocks.List(s["blocks"]).Select(b => (JsonObject)b.DeepClone()).ToList()).ToList();
        var main = stacks.FirstOrDefault(s => ProgBlocks.Type(s[0]) == "start")?.Skip(1).ToList();
        if (main == null || main.Count == 0) return Err("put blocks under Start first");
        var defs = new Dictionary<string, List<JsonObject>>();
        foreach (var s in stacks.Where(s => ProgBlocks.Type(s[0]) == "define"))
            if (!defs.TryAdd(s[0]["name"]?.ToString() ?? "", s.Skip(1).ToList())) return Err($"\"{s[0]["name"]}\" is defined twice", ProgBlocks.Id(s[0]));
        try { CheckProgram(main, defs); } catch (ProgError e) { return Err(e.Message, e.Block); }
        if (real && RealTrouble() is string why) return Err(why);
        StartRun(new ProgRun { Real = real }, main, defs);
        return new JsonObject { ["ok"] = true };
    }

    string RealTrouble() => !RobotConnected ? "the robot isn't connected" : ArmTrouble(ArmState) is string why ? "the robot can't move: " + why : null;

    void StartRun(ProgRun run, List<JsonObject> main, Dictionary<string, List<JsonObject>> defs)
    {
        bool real = run.Real;
        run.Active = true; run.Arm = _activeArm; run.Bot = Robot; run.SavedQ = MathX.Copy(SimQ); run.Seq = _run.Seq + 1;
        _run = run;
        _lastMotion["sim"] = null; SimGizmo = false; LinSim = 0;
        double pct = Math.Clamp((real ? Robot.Fraction : RobotConnected ? Robot.Fraction : null) ?? 1, 0.01, 1) * 100;
        run.Thread = new Thread(() => new Runner(this, run, defs, pct).Main(main)) { IsBackground = true, Name = "program" };
        run.Thread.Start();
        Version++;
        Log.Info($"{(run.Single ? "single move" : "program")} start ({(real ? "real arm" : "sim")}, {pct:0}%{(run.Single ? "" : " until a set speed block")})");
    }

    /// <summary>One move / movej block on its own, in either mode. Null when it started, else why not; `done` gets the ending.</summary>
    string RunSingle(bool real, JsonObject block, Action<string> done)
    {
        if (EditsLocked) return "already running";
        if (Holding || _jog.Jogging) return "let go of the arm first";
        if (real && RealTrouble() is string why) return why;
        StartRun(new ProgRun { Real = real, Single = true, Done = done }, new List<JsonObject> { block }, new());
        return null;
    }

    /// <summary>Simulated runs pause where they are; a real one can only be stopped.</summary>
    public bool ToggleProgramPause()
    {
        if (!_run.Active || _run.Real) return false;
        _run.Paused = !_run.Paused; Version++;
        return _run.Paused;
    }

    public void StopProgram(bool wait = false)
    {
        var run = _run;
        if (!run.Active || run.Stop) return;
        run.Stop = true;
        if (!run.Real) return;
        var t = new Thread(() => { lock (run.Cmd) run.Bot.StopMove(); }) { IsBackground = true, Name = "program-stop" };
        t.Start();
        if (wait) t.Join(2000);
    }

    /// <summary>A file is being opened: stop the run and let it go, so it can't write into the new state.</summary>
    void DropProgram() { StopProgram(); if (_run.Active) _run = new ProgRun { Seq = _run.Seq }; }

    /// <summary>The program thread's work.</summary>
    sealed class Runner
    {
        readonly Sim _s; readonly ProgRun _r; readonly Dictionary<string, List<JsonObject>> _defs;
        ProgEval _ev; double _pct; (string id, double t)? _time;   // a time to speed waiting for its move
        int _depth; bool _ioReady; readonly bool[] _io = new bool[4];
        readonly Stopwatch _sw = Stopwatch.StartNew(); double _last;

        public Runner(Sim s, ProgRun r, Dictionary<string, List<JsonObject>> defs, double pct) { _s = s; _r = r; _defs = defs; _pct = pct; }

        /// <summary>A file opened meanwhile dropped this run: it must not touch the new state.</summary>
        bool Dropped => !ReferenceEquals(_s._run, _r);
        T Locked<T>(Func<T> f) { lock (_s.Lock) { if (Dropped) throw new ProgStop(); using (_s.UsingArm(_r.Arm)) return f(); } }
        void Locked(Action f) => Locked(() => { f(); return true; });

        public void Main(List<JsonObject> main)
        {
            string err = null, block = null, finish = "done";
            try
            {
                if (_r.Real) lock (_r.Cmd) { Check(); _r.Bot.StartMove(); _r.Bot.ForceFullSpeed(); }   // the blocks' speed is the speed: the pendant's % goes back after
                Locked(() =>
                {
                    if (_r.Real && _s.RealQ != null) { _s.SimQ = MathX.Copy(_s.RealQ); _s.SnapCursorToEe(); }
                    _ev = new ProgEval(_s, _s.SimQ) { Live = true, Note = Noted, ReadEe = ReadEe };
                });
                _last = _sw.Elapsed.TotalSeconds;
                Exec(main);
            }
            catch (ProgStop) { finish = "stopped"; }
            catch (ProgError e) { err = e.Message; block = e.Block; finish = "error"; }
            catch (Exception e) { err = e.Message; block = _r.Block; finish = "error"; Log.Error("program", e); }
            if (_r.Real)
            {
                // an error part-way leaves nothing moving
                try { lock (_r.Cmd) { if (finish == "error") _r.Bot.StopMove(); _r.Bot.RestoreSpeed(); } } catch (Exception e) { Log.Info("program end: " + e.Message); }
            }
            if (!Dropped) try { Locked(() =>
            {
                _r.Active = false; _r.Paused = false; _r.Error = err; _r.ErrorBlock = block; _r.Finish = finish;
                _s.LinSim = 0; _s._progStaticKey = null;
                if (!_r.Real && !_r.Single) { _s.SimQ = _r.SavedQ; _s.SnapCursorToEe(); _s.MoveCursorChildren(); }
                _s.Version++;
                _r.Done?.Invoke(err ?? (finish == "stopped" ? "stopped" : null));
            }); } catch (ProgStop) { }
            Log.Info($"program {finish}{(err != null ? ": " + err : "")} ({_r.T:0.0} s)");
        }

        // ------------------------------------------------------------ time
        void Check()
        {
            if (_r.Stop) throw new ProgStop();
            if (!_r.Real) return;
            if (!_r.Bot.HasConnected) throw new ProgError(_r.Block, "the robot's connection was lost");
        }

        /// <summary>About 15 ms of program time; waits while paused.</summary>
        double Tick(int ms = 15)
        {
            Thread.Sleep(ms);
            Check();
            if (_r.Paused) { while (_r.Paused) { Thread.Sleep(20); Check(); } _last = _sw.Elapsed.TotalSeconds; }
            double now = _sw.Elapsed.TotalSeconds, dt = now - _last; _last = now;
            _r.T += dt;
            return dt;
        }

        // ------------------------------------------------------------ values
        void Noted(string id, string type, ProgVal v)
        {
            if (type is "joint_pose" or "offset" or "pose_joints" or "offset_joints" or "cur" or "target") _r.Results[id] = v.ToString();
        }

        /// <summary>Work something out with the arm where it really is.</summary>
        T Value<T>(Func<T> f)
        {
            double[] real = null;
            if (_r.Real) real = _r.Bot.GetJoints() ?? throw new ProgError(_r.Block, "can't read the robot's joints");
            return Locked(() => { _ev.SetQ((real ?? _s.SimQ).Take(_s.Kin.Dof).ToArray()); return f(); });
        }

        bool ReadEe(int i) => _r.Real ? _r.Bot.GetToolOutput(i) ?? throw new ProgError(_r.Block, "can't read the end effector's state") : _io[i];

        // ------------------------------------------------------------ blocks
        Flow Exec(IEnumerable<JsonObject> list)
        {
            foreach (var b in list) { var f = One(b); if (f != Flow.Next) return f; }
            return Flow.Next;
        }

        /// <summary>One round of a loop: false when it was left with break.</summary>
        bool Round(JsonObject b)
        {
            Tick(1);   // a loop without moves or delays must not take the whole processor
            return Exec(ProgBlocks.List(b["body"])) != Flow.Break;
        }

        Flow One(JsonObject b)
        {
            Check();
            var id = ProgBlocks.Id(b);
            void At() => Locked(() => { if (_r.Block != id) { _r.Block = id; _s.Version++; } });
            At();
            bool Cond() { At(); return Value(() => _ev.In(b, "c").True); }
            switch (ProgBlocks.Type(b))
            {
                case "break": return Flow.Break;
                case "continue": return Flow.Continue;
                case "stop": throw new ProgStop();
                case "move": Move(id, false, Value(() => _ev.In(b, "pose"))); break;
                case "movej": Move(id, true, Value(() => _ev.In(b, "q"))); break;
                case "delay":
                {
                    double left = Value(() => _ev.N(b, "t"));
                    while (left > 0) left -= Tick();
                    break;
                }
                case "set_speed":
                {
                    var v = Value(() => _ev.In(b, "v"));
                    if (v.Kind == "time") { _time = (ProgBlocks.Id(ProgBlocks.Plugged(b, "v")), v.N); break; }
                    if (!double.IsFinite(v.N) || v.N <= 0) throw new ProgError(id, "the speed must be over 0 %");
                    _time = null; _pct = Math.Min(100, v.N);
                    if (ProgBlocks.Plugged(b, "v") != null) Locked(() => _r.Results[id] = $"{_pct:0.#}%{(v.N > 100 ? " (the most)" : "")}");
                    break;
                }
                case "ee":
                {
                    var on = Value(() => new[] { "s1", "s2", "s3", "s4" }.Select(k => _ev.N(b, k) != 0).ToArray());
                    if (_r.Real)
                        for (int i = 0; i < 4; i++)
                            lock (_r.Cmd)
                            {
                                Check();
                                if (!_ioReady && _r.Bot.SetToolIoInput(i, false) is int c0 && c0 != 0) throw new ProgError(id, $"the robot refused end effector output {i + 1} (code {c0})");
                                if (_r.Bot.SetToolOutput(i, on[i]) is int c1 && c1 != 0) throw new ProgError(id, $"the robot refused end effector output {i + 1} (code {c1})");
                            }
                    _ioReady = true; on.CopyTo(_io, 0);
                    Locked(() => { _r.Results[id] = string.Join("  ", on.Select((x, i) => $"{i + 1} {(x ? "on" : "off")}")); _s.Version++; });
                    break;
                }
                case "if": return Cond() ? Exec(ProgBlocks.List(b["body"])) : Flow.Next;
                case "ifelse": return Exec(ProgBlocks.List(b[Cond() ? "body" : "else"]));
                case "while":
                    while (Cond()) if (!Round(b)) break;
                    break;
                case "repeat":
                {
                    double n = Math.Round(Value(() => _ev.N(b, "n")));
                    for (int i = 0; i < n; i++)
                    {
                        At(); int k = i + 1; Locked(() => _r.Results[id] = $"{k} / {n:0}");
                        if (!Round(b)) break;
                    }
                    break;
                }
                case "for":
                {
                    var name = b["var"]?.ToString() ?? "";
                    _ev.Vars[name] = Value(() => ProgVal.Num(_ev.N(b, "a")));
                    while (true)
                    {
                        Locked(() => _r.Results[id] = $"{name} = {_ev.Vars[name]}");
                        if (!Cond() || !Round(b)) break;
                        _ev.Vars[name] = Value(() => ProgVal.Num(_ev.Vars[name].N + _ev.N(b, "s")));
                    }
                    break;
                }
                case "wait_until":
                {
                    double limit = Value(() => _ev.N(b, "t")), t = 0;
                    while (!Cond())
                    {
                        if (limit > 0 && t >= limit) throw new ProgError(id, $"still waiting after {limit:0.##} s");
                        t += Tick(30);
                    }
                    break;
                }
                case "set_var":
                case "change_var":
                {
                    var name = b["name"]?.ToString() ?? "";
                    Value(() =>
                    {
                        var v = _ev.In(b, "v");
                        if (ProgBlocks.Type(b) == "change_var")
                            v = ProgVal.Num((_ev.Vars.TryGetValue(name, out var old) ? old.N : throw new ProgError(id, $"\"{name}\" has no value yet: set it first")) + v.N);
                        _ev.Vars[name] = v; _r.Results[id] = $"{name} = {v}";
                        return true;
                    });
                    break;
                }
                case "print":
                {
                    var text = Value(() => { var v = _ev.In(b, "v").ToString(); _r.Results[id] = v; _s.Version++; return v; });
                    Log.Info("program print: " + text.Replace("\n", "  "));
                    break;
                }
                case "call":
                {
                    if (++_depth > 50) throw new ProgError(id, "this block keeps running itself");
                    Exec(_defs[b["name"]?.ToString() ?? ""]);
                    _depth--;
                    break;
                }
            }
            return Flow.Next;
        }

        // ------------------------------------------------------------ moves
        void Move(string id, bool joint, ProgVal to)
        {
            // the way there, checked on the arm's model before anything moves
            double[] q0 = null, target = null; ProgMove mv = null; List<double[]> way = null;
            Locked(() =>
            {
                q0 = _ev.Q;
                mv = joint ? ProgMove.Joints(q0, to.V, _pct) : ProgMove.Line(_ev.Pose, to.V, _pct);
                if (_time is var (tid, t))
                {
                    _r.Results[tid] = TimeSpeedText(mv, t, out var pct);
                    _pct = pct; _time = null;
                }
                mv.At(_pct);
                target = to.V;
                way = joint ? new List<double[]> { q0, to.V } : LineWay(id, q0, to.V, mv);
            });
            if (mv.Nothing) return;
            if (_r.Real)
                lock (_r.Cmd)
                {
                    Check();
                    if (Locked(() => ArmTrouble(_s.ArmState)) is string why) throw new ProgError(id, "the robot can't move: " + why);
                    int code = joint ? _r.Bot.MoveJointCode(target, mv.A, mv.V) : _r.Bot.MoveLineCode(target, mv.A, mv.V);
                    if (code != 0) throw new ProgError(id, $"the robot refused the move (code {code})");
                }
            double at = 0; bool started = false; int idle = 0; double nextPoll = 0;
            while (true)
            {
                double u = mv.U(at);
                Locked(() =>
                {
                    double x = u * (way.Count - 1); int i = Math.Min((int)x, way.Count - 2);
                    var prev = _s.SimEe.P;
                    _s.SimQ = way[i].Zip(way[i + 1], (a, b) => a + (b - a) * (x - i)).ToArray();
                    _s.SnapCursorToEe(); _s.MoveCursorChildren();
                    _s.NoteMotion("sim", prev, _s.SimEe.P, _r.T);
                });
                if (at >= mv.T && !_r.Real) return;
                if (_r.Real && at >= nextPoll)
                {
                    nextPoll = at + 0.04;
                    if (_r.Bot.GetExecId() != -1) { started = true; idle = 0; }
                    else if (++idle >= 2 && (started || at > 1.0))
                    {
                        // nothing is moving any more: it must be there
                        if (Arrived(joint, target)) return;
                        Check();
                        var why = Locked(() => ArmTrouble(_s.ArmState));
                        if (started ? idle >= 8 : at > 3) throw new ProgError(id, why != null ? "the robot stopped: " + why : started ? "the robot stopped before it got there" : "the robot didn't start moving");
                    }
                }
                at += Tick();
            }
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

        /// <summary>Joints every 5 mm / 1° of the straight line, each solved from the one before.</summary>
        List<double[]> LineWay(string id, double[] q0, double[] to, ProgMove mv)
        {
            var a = ProgEval.Of(_ev.Pose); var b = ProgEval.Of(to);
            int n = (int)Math.Clamp(Math.Ceiling(Math.Max(mv.Dist / 0.005, mv.Turn / MathX.Deg)), 1, 2000);
            var o = new List<double[]> { q0 };
            for (int i = 1; i <= n; i++)
            {
                double u = (double)i / n;
                var p = _s.ArmBase * new Pose(Vec3.Lerp(a.P, b.P, u), Quat.Slerp(a.Q, b.Q, u));
                var q = _s.Kin.Ik(p, o[^1], 1e-4, 5e-4);
                if (q == null) throw new ProgError(id, "the arm can't reach along this straight line (try move joints)");
                q = _s.Kin.UnwrapToward(q, o[^1]);
                if (!_s.Kin.WithinLimits(q) || MathX.MaxAbsDiff(q, o[^1]) > 20 * MathX.Deg) throw new ProgError(id, "this straight line passes a singularity or a joint limit (try move joints)");
                o.Add(q);
            }
            return o;
        }
    }
}
