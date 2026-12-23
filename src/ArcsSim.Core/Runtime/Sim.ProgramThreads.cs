using System.Collections.Concurrent;
using System.Text.Json.Nodes;
using ArcsSim.Blocks;

namespace ArcsSim.Runtime;

/// <summary>What runs beside the main program: threads (split blocks), and a move the program doesn't wait for. Each has a
/// <see cref="Runner"/> of its own on a thread of its own; variables, outputs, cameras and Look At are the main program's (_m).</summary>
public sealed partial class Sim
{
    sealed partial class Runner
    {
        enum Kinds { Main, Thread, Move }
        readonly Kinds _kind; readonly Runner _m; bool IsMain => _kind == Kinds.Main;
        volatile bool _quit; bool _step; int _seenStep; string _blk;

        /// <summary>The block it is at.</summary>
        string Blk
        {
            get => _blk;
            set { _blk = value; if (IsMain) _r.Block = value; else if (value == null) _r.Also.TryRemove(this, out _); else _r.Also[this] = value; }
        }

        Runner(Runner main, Kinds kind, string at)
        {
            _m = main; _kind = kind; _s = main._s; _r = main._r; _defs = main._defs; _heads = main._heads; _pct = main._pct; _seenStep = _r.StepNo;
            Locked(() => { _ev = NewEval(); _ev.Vars = main._ev.Vars; Blk = at; _s.Version++; });
        }

        ProgEval NewEval() => new(_s, _s.SimQ) { Live = true, Note = Noted, ReadEe = ReadEe, CamIs = CamIs, Warn = Warn, Moving = () => _m._moving > 0, Timer = () => _r.T - _m._timer };

        // ------------------------------------------------------------ moves
        int _moving; volatile int _cut, _cutDone;   // the main program's: moves on their way, interrupts asked for and carried out
        int _cutAt; bool _inMove;
        Thread _going; bool Going => _going is { IsAlive: true };

        /// <summary>Run a move block, here or beside the program.</summary>
        void Go(string id, JsonObject b, Action<Runner> move)
        {
            Settle(id);
            bool beside = GoesOn(b);
            if (beside && Looking && ProgBlocks.Type(b) == "move_path") { beside = false; Warn(id, "Look At is on: the program waits for this path"); }
            Interlocked.Increment(ref _moving);
            if (!beside) { Motion(() => move(this)); return; }
            Runner r; try { r = new Runner(this, Kinds.Move, id); } catch { Interlocked.Decrement(ref _moving); throw; }
            _going = new Thread(() => r.Beside(() => r.Motion(() => move(r)))) { IsBackground = true, Name = "program-move" };
            _going.Start();
        }

        /// <summary>A move that an interrupt can end.</summary>
        void Motion(Action move)
        {
            _cutAt = _m._cut; _inMove = true;
            try { move(); }
            catch (ProgCut) { Locked(() => { _r.Results[Blk] = "interrupted"; _s.Version++; }); }
            finally { _inMove = false; _m._cutDone = _m._cut; Interlocked.Decrement(ref _m._moving); }
        }
        void CutCheck() { if (_inMove && _cutAt != _m._cut) throw new ProgCut(); }

        void Interrupt(string id)
        {
            if (_m._moving == 0) return;
            int n = Interlocked.Increment(ref _m._cut);
            while (_m._moving > 0 && _m._cutDone < n) Tick(10);
        }

        void WaitGoing() { while (Going) Tick(); Check(); }
        /// <summary>The arm does one thing at a time: a move that is still going on is waited for.</summary>
        void Settle(string id)
        {
            if (!Going) { Check(); return; }
            Warn(id, "the arm is still on the move before: this block waits for it");
            WaitGoing();
        }

        /// <summary>The work of another thread: what goes wrong in it ends the main program.</summary>
        void Beside(Action work)
        {
            try { work(); }
            catch (ProgStop) { }
            catch (ProgError e) { _r.Fail ??= e; }
            catch (Exception e) { _r.Fail ??= new ProgError(Blk, e.Message); Log.Error("program thread", e); }
            finally { Blk = null; }
        }

        // ------------------------------------------------------------ threads
        readonly ConcurrentDictionary<string, (Runner r, Thread t)> _threads = new();   // by the split block's pair

        void Split(string id, string pair)
        {
            if (_m._threads.TryGetValue(pair, out var old) && old.t.IsAlive) { Warn(id, "this thread is still running: it isn't started again"); return; }
            var list = _heads[pair]; if (list.Count == 0) return;
            var r = new Runner(_m, Kinds.Thread, ProgBlocks.Id(list[0])) { _pct = _pct, _time = _time };
            r._stack.Add(new Frame { Kind = "main", List = list });
            var t = new Thread(() => r.Beside(() => { r._last = r._sw.Elapsed.TotalSeconds; r.Run(); })) { IsBackground = true, Name = "program-thread" };
            _m._threads[pair] = (r, t); t.Start();
        }

        /// <summary>Paused, a thread takes one block for every step forward.</summary>
        void ThreadGate()
        {
            _step = false; if (!_r.Paused) _seenStep = _r.StepNo;
            while (_r.Paused && !_step) { Check(); StepAlong(); if (!_step) Thread.Sleep(20); }
            Check(); _last = _sw.Elapsed.TotalSeconds;
        }
        void StepAlong() { if (_seenStep != _r.StepNo) { _seenStep = _r.StepNo; _step = true; } }

        /// <summary>The main program is through: the move still going on and every thread come to their end.</summary>
        void Ends()
        {
            WaitGoing();
            while (_threads.Values.Any(t => t.t.IsAlive))
            {
                if (_r.Paused) { _r.Stepping = false; int req = _r.StepReq; _r.StepReq = 0; if (req > 0) _r.StepNo++; Thread.Sleep(20); Check(); _last = _sw.Elapsed.TotalSeconds; }
                else Tick();
            }
            Check();
        }

        // ------------------------------------------------------------ Python functions
        Python.FuncHost Host(string path)
        {
            var sim = _s; var full = ProgBlocks.AbsPath(path);
            return _r.Hosts.GetOrAdd(full, p => new Python.FuncHost(p, l => sim.ProgLog("script", l)));
        }

        JsonNode Ask(string id, JsonObject b, JsonObject what)
        {
            var name = System.IO.Path.GetFileNameWithoutExtension(b["path"].ToString()) + "." + b["fn"];
            Python.FuncHost h; int n;
            try { lock (_r.Hosts) h = Host(b["path"].ToString()); what["fn"] = b["fn"].ToString(); n = h.Send(what); }
            catch (Exception e) when (e is not ProgStop) { throw new ProgError(id, "can't run Python: " + e.Message); }
            while (true)
            {
                if (h.Take(n) is JsonObject r) return r["error"]?.ToString() is string e ? throw new ProgError(id, $"{name}: {e}") : r["value"]?.DeepClone();
                if (h.Dead) { Check(); if (h.Take(n) == null) throw new ProgError(id, $"{name}: the script ended{(h.LastErr == "" ? "" : ": " + h.LastErr)}"); }
                Tick(3);
            }
        }

        ProgVal CallPy(ProgPyCall c)
        {
            var id = ProgBlocks.Id(c.Block);
            var v = ProgVal.Py(Ask(id, c.Block, new JsonObject { ["args"] = c.Args }));
            Locked(() => { _r.Results[id] = v.ToString() is { Length: > 60 } l ? l[..60] + "…" : v.ToString(); _s.Version++; });
            return v;
        }

        /// <summary>Import every script whose functions are used, before anything moves: a missing library or function shows now.</summary>
        void LoadScripts(List<JsonObject> main)
        {
            foreach (var b in main.Concat(_defs.Values.Concat(_heads.Values).SelectMany(l => l)).SelectMany(ProgBlocks.Walk).Where(b => ProgBlocks.Get(ProgBlocks.Type(b)).Py))
            {
                if (!File.Exists(ProgBlocks.AbsPath(b["path"]?.ToString() ?? "")) || string.IsNullOrWhiteSpace(b["fn"]?.ToString())) continue;   // in a block that is never run
                var typed = ProgBlocks.SlotsOf(b).Where(s => ProgBlocks.Plugged(b, s.Key) == null).Select(s => (JsonNode)ProgBlocks.PyArg(ProgBlocks.Text(ProgBlocks.SlotOf(b, s.Key)?["v"]))).ToArray();
                At(ProgBlocks.Id(b)); Ask(ProgBlocks.Id(b), b, new JsonObject { ["check"] = new JsonArray(typed) });
            }
        }

        // ------------------------------------------------------------ cameras
        /// <summary>cam_is: called under Sim.Lock.</summary>
        bool CamIs(string cam, string state)
        {
            bool sim = cam.Split('@')[0] == "sim"; cam = cam.Split('#')[0];
            var c = sim ? _s.SimCamera : _s.EffCam(_s.FindObject(cam));
            bool on = c != null && (c["enabled"] is not JsonNode en || Truthy(en));
            return state switch
            {
                "sending pictures" => on && !sim && _s.CamFrames.ContainsKey(cam),
                "recording" => !sim && (_r.Recorders.ContainsKey(cam) || _r.SonyRec.Contains(cam) || on && _s._sonys.TryGetValue(cam, out var h) && h.Recording),
                _ => on,
            };
        }

        // ------------------------------------------------------------ photos
        void Photo(string id, JsonObject b)
        {
            var cam = RefIn(b, "cam"); var name = Locked(() => _s.ProgObjectName(cam)); cam = cam.Split('#')[0];
            var eff = cam.Split('@')[0] == "sim" ? null : Locked(() => (JsonObject)_s.EffCam(_s.FindObject(cam))?.DeepClone()) ?? throw new ProgError(id, "this object is gone");
            if (eff == null || CamType(eff) == "sim") { Warn(id, $"{name} is a simulated camera: it can't take photos"); return; }
            if (eff["enabled"] is JsonNode en && !Truthy(en)) { Warn(id, $"{name} is disabled: no photo was taken"); return; }
            byte[] jpg; double t = 0;
            while (!_s.CamFrames.TryGetValue(cam, out jpg) && t < 5) t += Tick(30);   // just switched on: its first picture takes a moment
            if (jpg == null) { Warn(id, $"{name}: no picture came from the camera, no photo was taken"); return; }
            foreach (var c in System.IO.Path.GetInvalidFileNameChars()) name = name.Replace(c, '_');
            var path = System.IO.Path.Combine(AppPaths.EnsureDir(AppPaths.PhotosDir), $"{name}_{DateTime.Now:yyyyMMdd_HHmmss_fff}.jpg");
            try { File.WriteAllBytes(path, jpg); } catch (Exception e) { throw new ProgError(id, "the photo wasn't saved: " + e.Message); }
            _s.ProgLog("info", "photo saved: " + ProgBlocks.RelPath(path), id);
        }
    }
}
