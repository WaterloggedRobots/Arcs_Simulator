using System.Diagnostics;
using System.Text.Json.Nodes;
using ArcsSim.Blocks;
using ArcsSim.MathUtil;

namespace ArcsSim.Runtime;

public sealed partial class Sim
{
    /// <summary>
    /// Look At while a program runs. A thread of its own steers the arm for as long as it is on: the moves only say where
    /// the flange goes, the tool keeps facing the target, between moves too. On the sim arm it sets the joints; on the real
    /// arm it streams them (trackJoint, every 20 ms), since moveLine can't turn the tool after a moving target.
    /// The turn is limited to 60°/s and 160°/s², the joints to 120°/s.
    /// </summary>
    sealed partial class Runner
    {
        const double TurnV = 60 * MathX.Deg, TurnA = 160 * MathX.Deg, JointV = 120 * MathX.Deg, StreamDt = 0.02;

        /// <summary>What is looked at: the primary target, an object, or a fixed place.</summary>
        sealed record Aim(string Name, bool Primary, string Object, Vec3? Fixed);

        Thread _lkT; volatile bool _lkEnd; volatile string _lkErr;
        // under Sim.Lock
        Aim _aim, _aimOld; string _aimBlock; double _aimT0, _aimDur; Quat _aimFrom; bool _aimLate, _aimLost;
        double _lkTime, _lkOff; Func<double, Vec3> _base;
        bool Looking => _m._lkT != null;

        Vec3? Where(Aim a) => a == null ? null : a.Primary ? _s.SmoothTarget("program", _s.PrimaryTargetPos()) : a.Fixed ?? _s.TrackTargetPos(a.Object);

        /// <summary>The flange's rotation that looks at `to` from flange position p, with the Look At component's tool and offsets.</summary>
        Quat AimFrom(Vec3 p, Vec3 to)
        {
            var po = Arr(_s.SimTrack["pos_offset"]) ?? new double[3];
            return _s.AimWxyz(p, to, Arr(_s.SimTrack["offset"]), new[] { po[0], po[1], po[2] + _s.CursorOffset });
        }

        /// <summary>Look At without live tracking: what every move to block turns the tool to at its end.</summary>
        volatile Aim _still;

        /// <summary>Where a move to block really goes: with Look At on (and not tracking live) its rx, ry, rz are the ones that face
        /// the target from there. The block keeps what is typed in it.</summary>
        double[] Facing(string id, double[] to)
        {
            if (_m._still is not Aim a || Looking) return to;
            string gone = null;
            var o = Locked(() =>
            {
                var at = a.Primary ? _s.PrimaryTargetPos() : a.Fixed ?? _s.TrackTargetPos(a.Object);
                if (at is not Vec3 t) { gone = a.Primary ? "no primary target to look at: the block's own rx, ry, rz are used" : $"{a.Name} is gone: the block's own rx, ry, rz are used"; return to; }
                var p = _s.WorldFromAubo(to).P; var pose = new Pose(p, AimFrom(p, t));
                if (_s.Kin.IkBest(pose, _s.SimQ, 1e-4, 5e-4) == null) throw new ProgError(id, $"the arm can't reach this place while looking at {a.Name}");
                var q = _s.AuboPose(pose); string D(int i) => (Math.Round(q[i] / MathX.Deg, 1) + 0.0).ToString("0.0", System.Globalization.CultureInfo.InvariantCulture);
                _r.Results[id] = $"looks at {a.Name}: rx {D(3)}  ry {D(4)}  rz {D(5)}°"; _s.Version++;
                return q;
            });
            if (gone != null) Warn(id, gone);
            return o;
        }

        void StartLook()
        {
            if (Looking) return;
            if (_r.Real) lock (_r.Cmd) { Check(); _r.Bot.PrepareJog(); _r.Bot.ClearPath(); }
            var q = _r.Real ? _r.Bot.GetJoints() ?? throw new ProgError(Blk, "can't read the robot's joints") : Locked(() => MathX.Copy(_s.SimQ));
            _lkEnd = false; _lkErr = null; _lkTime = 0; _base = null;
            _lkT = new Thread(() => LookLoop(q.Take(_s.Kin.Dof).ToArray())) { IsBackground = true, Name = "program-look", Priority = ThreadPriority.AboveNormal };
            _lkT.Start();
        }

        /// <summary>Let the turn come to rest and give the arm back to the move commands.</summary>
        void EndLook()
        {
            var t = _lkT; if (t == null) return;
            _lkEnd = true; if (!t.Join(4000)) throw new ProgError(Blk, "Look At didn't come to rest"); _lkT = null;
            if (!_r.Real || _r.Stop || _lkErr != null) return;
            var q = Locked(() => MathX.Copy(_s.SimQ));
            for (int i = 0; i < 100 && !_r.Stop; i++) { if (_r.Bot.GetJoints() is double[] c && MathX.MaxAbsDiff(c.Take(q.Length).ToArray(), q) < 0.01) break; Thread.Sleep(20); }
            lock (_r.Cmd) if (!_r.Stop) _r.Bot.StartMove();
        }

        /// <summary>Turn to a target over `dur` seconds and stay on it; null switches Look At off.</summary>
        void LookAt(Aim a, double dur, string block)
        {
            if (a == null) { Locked(() => { _aimOld = _aim = null; }); EndLook(); return; }
            Locked(() => { if (Looking) _aimFrom = _s.SimEe.Q; });
            bool was = Looking; StartLook();
            Locked(() =>
            {
                _aimOld = was ? _aim : null; _aim = a; _aimBlock = block; _aimT0 = _lkTime; _aimDur = dur; _aimFrom = _s.SimEe.Q; _aimLate = _aimLost = false;
            });
        }

        void LookLoop(double[] q)
        {
            Vec3 p = default, w = Vec3.Zero; Quat r = default; Quat? seen = null; Vec3 gv = Vec3.Zero; double rate = 1, fail = 0; int n = 0; bool held = false;
            var sw = Stopwatch.StartNew(); double due = 0, full = 0;
            try
            {
                Locked(() => { var e = _s.Kin.Fk(q); p = e.P; r = e.Q; });
                while (!_r.Stop)
                {
                    double dt = StreamDt; double[] next = null; bool rest = false; string say = null, sayAt = null;
                    Locked(() =>
                    {
                        // a pause slows everything to a stand and lets go again
                        rate = Math.Clamp(rate + (Held ? -dt : dt) / 0.3, 0, 1);
                        _lkTime += dt * rate;
                        bool moving = _base != null; var p1 = _base?.Invoke(_lkTime) ?? p;
                        var goal = r; bool aimed = false;
                        if (_aim != null && rate > 0)
                        {
                            if (Where(_aim) is Vec3 at)
                            {
                                _aimLost = false;
                                double u = _aimDur <= 0 ? 1 : Math.Clamp((_lkTime - _aimT0) / _aimDur, 0, 1);
                                goal = AimFrom(p1, at); aimed = true;
                                if (u < 1)
                                {
                                    var from = _aimOld != null && Where(_aimOld) is Vec3 was && !(_aimOld.Primary && _aim.Primary) ? AimFrom(p1, was) : _aimFrom;
                                    goal = Quat.Slerp(from, goal, u * u * (3 - 2 * u));
                                }
                                _lkOff = r.AngleTo(goal);
                                if (u >= 1 && !_aimLate) { _aimLate = true; if (_aimDur > 0 && _lkOff > 3 * MathX.Deg) { say = $"too fast: still {_lkOff / MathX.Deg:0}° off after {_aimDur:0.##} s"; sayAt = _aimBlock; } }
                            }
                            else if (!_aimLost) { _aimLost = true; _lkOff = 0; say = _aim.Primary ? "no primary target to look at: the tool stays as it is" : $"{_aim.Name} is gone: the tool stays as it is"; sayAt = _aimBlock; }
                        }
                        var r1 = r; var w1 = w; 
                        var g = aimed && seen is Quat sg ? (goal * sg.Inverse()).ToRotVec() * (1 / dt) : Vec3.Zero; seen = aimed ? goal : null;
                        gv = !aimed || g.Length > 1.5 * TurnV || rate < 1 ? Vec3.Zero : gv * 0.6 + g * 0.4;   // a goal that jumps is caught up with, not followed
                        Turn(ref r1, ref w1, goal, gv, dt);
                        rest = w1.Length < 0.01 && !moving;
                        // near a singularity a small turn asks for a big joint move: turn as much of it as the joints can keep up with
                        double[] sol = null; string bad = null;
                        foreach (double part in new[] { 1, 0.5, 0.2, 0.05, 0 })
                        {
                            var rp = part == 1 ? r1 : Quat.Slerp(r, r1, part);
                            bad = null; sol = _s.Kin.Ik(new Pose(p1, rp), q, 1e-4, 5e-4);
                            if (sol == null) bad = "the arm can't reach";
                            else
                            {
                                sol = _s.Kin.UnwrapToward(sol, q);
                                if (!_s.Kin.WithinLimits(sol)) bad = "a joint is at its limit";
                                else if (MathX.MaxAbsDiff(sol, q) > JointV * dt) bad = "a joint would turn too fast";
                            }
                            if (bad != null || part == 0 && !moving) continue;
                            r1 = rp; w1 = w1 * part; break;
                        }
                        if (bad == null && !moving && r1.AngleTo(r) < 1e-9 && _lkOff > 1 * MathX.Deg && _aim != null && rate > 0) bad = "a joint would turn too fast";
                        if (bad == null)
                        {
                            var prev = _s.SimEe.P;
                            p = p1; r = r1; w = w1; q = sol; fail = 0; if (held) held = false;
                            _s.SimQ = MathX.Copy(q); _s.SnapCursorToEe(); _s.MoveCursorChildren(); _s.NoteMotion("sim", prev, _s.SimEe.P, _r.T);
                        }
                        else if (moving) throw new ProgError(Blk, $"{bad} while looking at {_aim?.Name ?? "the target"}");
                        else
                        {
                            // standing still: wait for the target to come back to where the arm can face it
                            w = Vec3.Zero; fail += dt; rest = true;
                            if (fail > 0.3 && !held) { held = true; say = $"{bad}: can't turn further to {_aim?.Name}"; sayAt = _aimBlock; }
                        }
                        next = q;
                    });
                    if (say != null) Warn(sayAt, say);
                    if (_r.Real && !Send(next, ref n, ref full)) { if (_r.Stop) return; }
                    if (_lkEnd && rest) return;
                    due += dt; double left = due - sw.Elapsed.TotalSeconds;
                    if (left < -0.25) due = sw.Elapsed.TotalSeconds; else if (left > 0) Thread.Sleep(TimeSpan.FromSeconds(left));
                }
            }
            catch (ProgStop) { }
            catch (Exception e)
            {
                _lkErr = e.Message; Log.Info("program look at stopped: " + e.Message);
                if (_r.Real) lock (_r.Cmd) _r.Bot.StopSpeed();
            }
        }

        /// <summary>One point to the real arm; checks now and then that the arm follows and nothing stopped it.</summary>
        bool Send(double[] q, ref int n, ref double full)
        {
            while (true)
            {
                int rc;
                lock (_r.Cmd) { if (_r.Stop) return false; rc = _r.Bot.TrackJoint(q, StreamDt, _s.Tune("track_smooth"), _s.Tune("track_delay")); }
                if (rc == 0) { full = 0; break; }
                if (rc == 2) { full += 0.004; if (full > 1) throw new Exception("the controller keeps refusing points (queue full)"); Thread.Sleep(4); continue; }   // full: the same point again
                if (rc is -3 or -4 && full < 1) { full += 0.2; _r.Bot.ClearPath(); continue; }
                throw new Exception(rc == -22 ? "the controller predicts a self-collision" : $"the robot refused the Look At stream (code {rc})");
            }
            if (++n % 5 != 0) return true;
            if (!_r.Bot.HasConnected) throw new Exception("the robot's connection was lost");
            if (Locked(() => ArmTrouble(_s.ArmState)) is string why) throw new Exception("the robot stopped: " + why);
            if (_r.Bot.GetJoints() is double[] c && MathX.MaxAbsDiff(c.Take(q.Length).ToArray(), q) > 10 * MathX.Deg) throw new Exception("the arm fell behind the Look At stream: stopped");
            return true;
        }

        /// <summary>Turn r towards goal within the speed and acceleration limits (w: its turning speed; g: how fast the goal itself
        /// turns, so a moving goal isn't trailed).</summary>
        static void Turn(ref Quat r, ref Vec3 w, Quat goal, Vec3 g, double dt)
        {
            var e = (goal * r.Inverse()).ToRotVec(); double d = e.Length;
            if (d < 1e-6 && w.Length < 1e-4 && g.Length < 1e-4) { w = Vec3.Zero; return; }
            double v = Math.Min(Math.Sqrt(1.6 * TurnA * d), d / dt);
            var want = g + (d < 1e-12 ? Vec3.Zero : e * (v / d));
            if (want.Length > TurnV) want = want * (TurnV / want.Length);
            var dw = want - w; double n = dw.Length;
            if (n > TurnA * dt) dw = dw * (TurnA * dt / n);
            w = w + dw; r = (Quat.FromRotVec(w * dt) * r).Normalized();
        }

        /// <summary>A move while Look At is on: only the flange's way there; the loop above turns the tool.</summary>
        void MoveLooking(string id, bool joint, double[] to, ProgMove mv)
        {
            double t0 = 0;
            Locked(() =>
            {
                var q0 = MathX.Copy(_s.SimQ); var a = _s.Kin.Fk(q0).P; var b = joint ? default : _s.WorldFromAubo(to).P;
                Vec3 At(double u) => joint ? _s.Kin.Fk(q0.Zip(to, (x, y) => x + (y - x) * u).ToArray()).P : Vec3.Lerp(a, b, u);
                // can the arm go there facing the target where it is now? found out before it sets off
                if (Where(_m._aim) is Vec3 tgt)
                {
                    var q = q0; int n = (int)Math.Clamp(Math.Ceiling((At(1) - a).Length / 0.03), 2, 60);
                    for (int i = 1; i <= n; i++)
                    {
                        var p = At((double)i / n);
                        q = _s.Kin.Ik(new Pose(p, AimFrom(p, tgt)), q, 1e-4, 5e-4);
                        if (q == null || !_s.Kin.WithinLimits(q)) throw new ProgError(id, $"the arm can't go there while looking at {_m._aim.Name}");
                    }
                }
                t0 = _m._lkTime; _m._base = t => At(mv.U(t - t0));
            });
            try { while (_m._lkTime < t0 + mv.T) Tick(); }
            catch (ProgCut)
            {
                // interrupted: brake over a third of a second
                const double brake = 0.33; double tc = 0; var go = _m._base;
                Locked(() => { tc = _m._lkTime; _m._base = t => { double x = Math.Clamp(t - tc, 0, brake); return go(tc + x - x * x / (2 * brake)); }; });
                while (_m._lkTime < tc + brake) { Thread.Sleep(10); Check(); }
                throw;
            }
            finally { if (!Dropped) try { Locked(() => _m._base = null); } catch (ProgStop) { } }
        }
    }
}
