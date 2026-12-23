using System.Text.Json.Nodes;
using ArcsSim.Blocks;
using ArcsSim.MathUtil;
using ArcsSim.Path;

namespace ArcsSim.Runtime;

/// <summary>Saved paths in a block program (the move path block): baked on their own when the program starts, without touching
/// the timeline, then played at their own times. The real arm gets them through a path buffer of the program's own.</summary>
public sealed partial class Sim
{
    public JsonObject SavedPath(string id) => id == null ? null : SavedPaths.FirstOrDefault(p => p["id"]?.ToString() == id);
    static IEnumerable<string> ProgPathRefs(IEnumerable<JsonObject> blocks) => blocks.Where(b => ProgBlocks.Type(b) == "path").Select(b => b["ref"]?.ToString()).Where(r => r != null).Distinct();
    static List<JsonObject> PathPoints(JsonObject rec) => (rec["waypoints"] as JsonArray ?? new()).OfType<JsonObject>().ToList();

    /// <summary>How long a saved path takes (s): its last waypoint's time minus its first one's.</summary>
    static double PathTime(JsonObject rec)
    {
        var w = PathPoints(rec).Select(Waypoint.FromJson).ToList();
        return w.Count < 2 ? 0 : (w[^1].T ?? w.Count - 1) - (w[0].T ?? 0);
    }

    /// <summary>The joints a saved path ends at, or null when the arm can't be there.</summary>
    double[] PathEndQ(JsonObject rec)
    {
        if (PathPoints(rec).LastOrDefault() is not JsonObject o) return null;
        var w = Waypoint.FromJson(o); var ee = EeFromCursor(w.Pos, w.Wxyz);
        return Kin.Ik(ee, w.Q is { } q && q.Length >= Kin.Dof ? q : SimQ, 1e-3, 1e-2) ?? Kin.IkBest(ee, SimQ);
    }

    /// <summary>A baked saved path: its joints over time, from 0. TooFast: why the real arm can't play it.</summary>
    sealed record PathRun(string Name, List<(double t, double[] q)> S, string TooFast);
    /// <summary>Animated objects count as where they are now, not where the timeline has them at a path time.</summary>
    bool _animAsIs;

    /// <summary>Bake a saved path the way the timeline would, leaving the timeline's own waypoints and spans alone.</summary>
    PathRun BakeSavedPath(JsonObject rec)
    {
        var name = rec["name"]?.ToString() ?? "path";
        var keep = (Waypoints, Segments, LookBars, _wpLabel, SelectedIdx, DenseNote, BakeGeneration);
        try
        {
            _animAsIs = true;
            Waypoints = PathPoints(rec).Select(Waypoint.FromJson).ToList(); Segments = new(); LookBars = new();
            if (Waypoints.Count < 2) throw new InvalidOperationException($"{name} needs at least two waypoints");
            for (int i = 0; i < Waypoints.Count; i++) { Waypoints[i].T ??= i; PlaceSegmentCtrls(i); }
            RefreshToolOffsets();
            for (int i = 0; i < Waypoints.Count; i++) AimWaypoint(i);
            SyncSegmentCount();
            for (int i = 0; i < Segments.Count; i++)
            {
                Segments[i] = BakeSegment(i);
                if (Segments[i].Status != "ok") throw new InvalidOperationException($"{name}: {Segments[i].Error}");
            }
            AssignSampleTimes(); EvaluateTiming(); RunDensePass();
            var s = ExecSamples();
            if (s.Count < 2) throw new InvalidOperationException($"{name} has no movement");
            return new PathRun(name, s.Select(x => (x.t - s[0].t, x.q)).ToList(), IsRunnable ? null : BakeNote());
        }
        finally
        {
            _animAsIs = false;
            (Waypoints, Segments, LookBars, _wpLabel, SelectedIdx, DenseNote, BakeGeneration) = keep;
        }
    }

    sealed partial class Runner
    {
        const double UploadWait = 0.5, AfterPath = 0.5;   // s: the controller's time to settle after the upload, and after the path's end
        const string Buffer = "prog";
        readonly Dictionary<string, PathRun> _paths = new();
        Task _upload; PathRun _uploaded;

        /// <summary>Every saved path the program plays, baked before anything moves: a path that can't run stops it here.</summary>
        void BakePaths(List<JsonObject> main)
        {
            foreach (var b in main.Concat(_defs.Values.Concat(_heads.Values).SelectMany(l => l)).SelectMany(ProgBlocks.Walk).Where(b => ProgBlocks.Type(b) == "move_path"))
            {
                var pid = RefOf(b, "p"); var id = ProgBlocks.Id(b);
                if (pid == null || _paths.ContainsKey(pid)) continue;
                Check(); At(id);
                try
                {
                    var p = Locked(() => _s.SavedPath(pid) is JsonObject rec ? _s.BakeSavedPath(rec) : null);
                    if (p == null) continue;   // in a block of the user's own that is never run
                    if (p.TooFast != null && _r.Real) throw new ProgError(id, $"{p.Name} is too fast for the arm: {p.TooFast}");
                    if (p.TooFast != null) Warn(id, $"{p.Name} is too fast for the arm: {p.TooFast}");
                    _paths[pid] = p;
                }
                catch (InvalidOperationException e) { throw new ProgError(id, e.Message); }
            }
        }

        /// <summary>move_path: to the path's start at the set speed, then the path at its own times.</summary>
        void PlayPath(string id, string pid)
        {
            if (!_m._paths.TryGetValue(pid, out var path)) throw new ProgError(id, "this saved path is gone");
            // the path has the tool's direction in it: Look At waits until it is through
            var aim = Looking ? _aim : null; var aimBlock = _aimBlock;
            if (Looking) LookAt(null, 0, null);
            Way(id, true, Value(() => { path = Near(path, _ev.Q); return path.S[0].q; }), _time);
            var rest = path;
            try { while (rest != null) rest = Play(id, rest); }
            catch (ProgCut) when (aim != null) { LookAt(aim, 0, aimBlock); throw; }
            if (aim != null) LookAt(aim, 0, aimBlock);   // back to it as fast as the turn limits allow
        }

        /// <summary>The same path with joints counted in whole turns as near to q as their limits allow.</summary>
        PathRun Near(PathRun p, double[] q)
        {
            var off = new double[q.Length];
            for (int j = 0; j < q.Length; j++)
            {
                double o = Math.Round((q[j] - p.S[0].q[j]) / (2 * Math.PI)) * 2 * Math.PI;
                if (o != 0 && p.S.All(x => x.q[j] + o >= _s.Kin.Lower[j] && x.q[j] + o <= _s.Kin.Upper[j])) off[j] = o;
            }
            return off.All(o => o == 0) ? p : p with { S = p.S.Select(x => (x.t, x.q.Zip(off, (a, b) => a + b).ToArray())).ToList() };
        }

        static double[] QOf(PathRun p, double t)
        {
            if (t <= 0) return p.S[0].q; if (t >= p.S[^1].t) return p.S[^1].q;
            int lo = 0, hi = p.S.Count - 1;
            while (hi - lo > 1) { int m = (lo + hi) / 2; if (p.S[m].t <= t) lo = m; else hi = m; }
            double u = (t - p.S[lo].t) / Math.Max(1e-9, p.S[hi].t - p.S[lo].t);
            return p.S[lo].q.Zip(p.S[hi].q, (a, b) => a + (b - a) * u).ToArray();
        }

        /// <summary>Null when the path is through; else what is left of it after a pause stopped the real arm on the way.</summary>
        PathRun Play(string id, PathRun p)
        {
            double end = p.S[^1].t;
            void Say(string t) => Locked(() => { _r.Results[id] = t; _s.Version++; });
            if (_r.Real)
            {
                if (!ReferenceEquals(_m._uploaded, p))
                {
                    Say("uploading");
                    while (_m._upload is { IsCompleted: false }) Tick();   // one a step back left on its way
                    _m._uploaded = null;
                    var bot = _r.Bot; var lim = Locked(() => (_s.VmaxRad, _s.AmaxRad));
                    _m._upload = Task.Run(() => bot.PreparePathBuffer(p.S.Select(x => x.q).ToList(), p.S.Select(x => x.t).ToList(), Buffer, lim.VmaxRad, lim.AmaxRad));
                    while (!_m._upload.IsCompleted) Tick();
                    if (_m._upload.Exception?.GetBaseException() is Exception e) { Check(); throw new ProgError(id, "the path wasn't uploaded: " + e.Message); }
                    _m._uploaded = p;
                }
            }
            Wait(UploadWait);
            Say($"takes {end:0.0#} s");
            if (Held) Hold();
            if (_r.Real)
                lock (_r.Cmd)
                {
                    Check();
                    if (Locked(() => ArmTrouble(_s.ArmState)) is string why) throw new ProgError(id, "the robot can't move: " + why);
                    int code; try { code = _r.Bot.RunPathBuffer(Buffer); } catch (Exception e) { throw new ProgError(id, "the robot refused the path: " + e.Message); }
                    if (code != 0) throw new ProgError(id, $"the robot refused the path (code {code})");
                }
            double at = 0, nextPoll = 0; bool started = false; int idle = 0;
            while (true)
            {
                if (_r.Real && Held)
                {
                    Halt();
                    var left = Rest(p, Math.Min(at, end));
                    Hold();
                    if (left == null) { Way(id, true, p.S[^1].q, null); return null; }
                    Way(id, true, left.S[0].q, null);
                    return left;
                }
                Locked(() =>
                {
                    var prev = _s.SimEe.P;
                    _s.SimQ = MathX.Copy(QOf(p, at)); _s.SnapCursorToEe(); _s.MoveCursorChildren();
                    _s.NoteMotion("sim", prev, _s.SimEe.P, _r.T);
                });
                if (!_r.Real && at >= end + AfterPath) return null;
                if (_r.Real && at >= nextPoll)
                {
                    nextPoll = at + 0.04;
                    if (_r.Bot.GetExecId() != -1) { started = true; idle = 0; } else idle++;
                    bool there = idle >= 2 && at >= end && Arrived(true, p.S[^1].q);
                    if (there && at >= end + AfterPath) return null;
                    if (!there && idle >= 2)
                    {
                        Check();
                        if (started ? idle >= 8 : at > 3)
                        {
                            throw new ProgError(id, WhyStopped() is string why ? "the robot stopped: " + why : started ? "the robot stopped before it got there" : "the robot didn't start moving");
                        }
                    }
                }
                try { at += Tick(hold: !_r.Real); }
                catch (Exception e) when (_r.Real && e is ProgBack or ProgCut) { if (_r.Real) Halt(); throw; }
            }
        }

        /// <summary>What is left of a path the arm stopped in: from the point of it nearest to where the arm stands, picking up
        /// speed over half a second. Null when that is as good as its end.</summary>
        PathRun Rest(PathRun p, double at)
        {
            const double ramp = 0.5;
            var q = Locked(() => MathX.Copy(_s.SimQ)); double end = p.S[^1].t;   // Halt read the real joints into it
            var near = p.S.Where(x => x.t >= at - 1 && x.t <= at + 0.5).OrderBy(x => MathX.MaxAbsDiff(x.q, q)).ToList();
            double from = near.Count > 0 ? near[0].t : at;
            if (from + ramp / 2 >= end - 0.05) return null;
            var o = new List<(double t, double[] q)>();
            for (int i = 0; i <= 25; i++) { double t = ramp * i / 25; o.Add((t, QOf(p, from + t * t / (2 * ramp)))); }
            foreach (var x in p.S) if (x.t > from + ramp / 2 + 0.005) o.Add((x.t - from + ramp / 2, x.q));
            return p with { S = o };
        }
    }
}
