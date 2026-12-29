using System.Diagnostics;
using System.Text.Json.Nodes;
using ArcsSim.MathUtil;
using ArcsSim.Runtime;

namespace ArcsSim.Server;

/// <summary>
/// Jogging from the phone page's joysticks. While one of its lock buttons is held, the page says so about 20 times a second, with
/// where the sticks are; the window's jog loop reads <see cref="Input"/> along with the keys and the controller. The arm moves only
/// on fresh word: when none comes for <see cref="FreshMs"/> (Wi-Fi gone, page closed), when something blocks jogging, or when the
/// jogged arm is changed, the input ends, and the lock has to be let go and pressed again. It is one device in <see cref="JogLock"/>, and
/// of several phones the first one has it.
/// </summary>
public static class PhoneJog
{
    public const int FreshMs = 300;

    sealed class Phone { public string Id; public double Seq = -1, Offset = double.MaxValue; public bool Again; public long Seen; }
    sealed record Hold(string Id, double[] V, long Until, string Target, Quat? Gyro = null);

    static Sim S => Sim.I;
    static readonly object _lock = new();
    static readonly Dictionary<string, Phone> _phones = new();
    static volatile Hold _hold;
    static volatile string _block; static long _occupiedAt = long.MinValue / 2, _blockAt = long.MinValue / 2;
    static long Now => Stopwatch.GetTimestamp() * 1000 / Stopwatch.Frequency;

    /// <summary>x, y, z, roll, pitch, yaw in -1..1 while a lock button is held, else null.</summary>
    public static double[] Input()
    {
        lock (_lock)
        {
            var h = _hold;
            if (h != null && Now < h.Until && h.Target == S.PadTarget) return Turned(h, Now);
            _turning = false;
            JogLock.Take("phone", false);
            return null;
        }
    }

    /// <summary>A lock button is held on a phone, but another device has the arm.</summary>
    public static bool Occupied => Now - Interlocked.Read(ref _occupiedAt) < FreshMs && JogLock.Owner is not (null or "phone");

    /// <summary>One word from a phone: `id` (its page), `seq`, `t` (its clock, ms), `held`, `v` (6 numbers), `g` (gyro, 4 numbers or none). Answers what the page shows.</summary>
    public static JsonObject Step(JsonObject b)
    {
        string id = b?["id"]?.ToString(); long now = Now;
        if (string.IsNullOrEmpty(id) || id.Length > 40 || Sim.Num(b["seq"]) is not double seq || Sim.Num(b["t"]) is not double t) return new JsonObject { ["ok"] = false, ["error"] = "id, seq, t?" };
        bool held = b["held"] is JsonValue hv && hv.TryGetValue<bool>(out var on) && on, armed = false, again, occupied = false;
        var block = Block(now);
        lock (_lock)
        {
            double late = LateLocked(id, t, now, out var p);
            if (seq > p.Seq)
            {
                p.Seq = seq;
                var h = _hold;
                bool mine = h?.Id == id, live = h != null && now < h.Until;
                if (!held) { p.Again = false; if (mine) _hold = null; }
                else if (JogLock.Owner is string o && (o != "phone" || live && !mine)) { occupied = p.Again = true; if (mine) _hold = null; }
                else
                {
                    // held on, but the input has ended meanwhile
                    if (mine && (!live || h.Target != S.PadTarget) || block != null || late > FreshMs) p.Again = true;
                    if (!p.Again && !JogLock.Take("phone", true)) occupied = p.Again = true;   // another device was quicker
                    if (p.Again) { if (mine) _hold = null; }
                    else
                    {
                        var v = Sim.Arr(b["v"]) ?? Array.Empty<double>();
                        var to = Enumerable.Range(0, 6).Select(i => i < v.Length && double.IsFinite(v[i]) ? Math.Clamp(v[i], -1, 1) : 0).ToArray();
                        var g = Sim.Arr(b["g"]) is { Length: 4 } q && q.All(double.IsFinite) && Math.Abs(q.Sum(x => x * x) - 1) < 0.1 ? Quat.From(q) : (Quat?)null;
                        if (Aimed) g = null;
                        if (g != null || Aimed) to[3] = to[4] = to[5] = 0;
                        if (!mine) _turning = false;
                        _hold = new Hold(id, to, now + FreshMs - (long)Math.Max(0, late), S.PadTarget, g);
                    }
                }
            }
            armed = _hold?.Id == id; again = p.Again;
            if (occupied) Interlocked.Exchange(ref _occupiedAt, now);
        }
        return new JsonObject { ["ok"] = true, ["armed"] = armed, ["again"] = again, ["block"] = block, ["occupied"] = occupied, ["ik_fail"] = armed && S.PadIkFail, ["aimed"] = Aimed };
    }

    /// <summary>How much longer than the quickest one this word was on its way (ms): what was said long ago isn't true any more. The two clocks
    /// drift: 1 ms a second is let go.</summary>
    internal static double Late(string id, double t, long now) { lock (_lock) return LateLocked(id, t, now, out _); }
    static double LateLocked(string id, double t, long now, out Phone p)
    {
        foreach (var old in _phones.Values.Where(x => now - x.Seen > 60000).ToList()) _phones.Remove(old.Id);
        if (!_phones.TryGetValue(id, out p)) _phones[id] = p = new Phone { Id = id, Seen = now };
        p.Offset = Math.Min(p.Offset + (now - p.Seen) * 0.001, now - t);
        p.Seen = now;
        return now - t - p.Offset;
    }

    // ------------------------------------------------------------------ gyro
    /* The phone sends how it is turned since the lock was pressed (`g`: w, x, y, z about the base's axes). The tool is to be turned by the same
       from where it was then. What is sent on to the jog loop is a speed, as from a stick, so its top speed, its acceleration and the arm's own
       limits count as always; `_at` adds up what was sent. */
    static Quat _at, _before; static Vec3 _w; static bool _turning; static long _gyroAt;

    /// <summary>Look At turns the sim arm's tool: nothing else does.</summary>
    static bool Aimed => _aimed && S.PadTarget == "sim";
    static volatile bool _aimed;

    static double[] Turned(Hold h, long now)
    {
        if (h.Gyro is not Quat g) { _turning = false; return h.V; }
        double dt = _turning ? Math.Clamp((now - _gyroAt) / 1000.0, 0, 0.05) : 0; _gyroAt = now;
        if (!_turning) { _turning = true; _at = _before = Quat.Identity; _w = Vec3.Zero; }
        double top = Sim.JogRotTopDps * MathX.Deg * Math.Clamp(S.PadFraction, 0.01, 1), acc = S.PadRotAccDps * MathX.Deg;
        var e = (g * _at.Conjugate()).ToRotVec(); double a = e.Length;
        // as fast as it can still brake from
        double v = Math.Min(top, Math.Min(8 * a, Math.Sqrt(1.4 * acc * a)));
        var d = (a > 1e-6 ? e * (v / a) : Vec3.Zero) - _w; double n = d.Length, m = acc * dt;
        var w = n > m ? _w + d * (m / n) : _w + d;
        if (h.Target == "sim" && S.PadIkFail) { w = Vec3.Zero; _at = _before; }   // out of reach: it tries again from standing
        _before = _at; _at = (Quat.FromRotVec(w * dt) * _at).Normalized();
        _w = w;
        var o = (double[])h.V.Clone(); o[3] = w.X / top; o[4] = w.Y / top; o[5] = w.Z / top;
        return o;
    }

    /// <summary>Sim / Real, not while a lock button is held.</summary>
    public static JsonObject Target(string to)
    {
        if (Input() != null) return new JsonObject { ["ok"] = false, ["error"] = "Let go of the lock first" };
        lock (S.Lock)
        {
            S.SetPadTarget(to); _blockAt = long.MinValue / 2;
            return new JsonObject { ["ok"] = S.PadError == "", ["error"] = S.PadError == "" ? null : "Robot not connected" };
        }
    }

    /// <summary>Why the phone can't jog now, or null; looked up every 150 ms at most.</summary>
    static string Block(long now)
    {
        if (now - Interlocked.Read(ref _blockAt) < 150) return _block;
        Interlocked.Exchange(ref _blockAt, now);
        if (Monitor.TryEnter(S.Lock, 20)) try { _aimed = Sim.Truthy(S.SimTrack["on"]) && S.TrackTargetPos(S.SimTrack["name"]?.ToString()) != null; } finally { Monitor.Exit(S.Lock); }
        return _block = VoiceCommands.Busy(false) switch { "command" => "Jogging is off while a command runs", "playback" => "Jogging is off during playback", "robot" => "Jogging is off until the robot is OK", _ => null };
    }
}
