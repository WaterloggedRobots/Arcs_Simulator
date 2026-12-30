using System.Text.Json.Nodes;
using ArcsSim.Blocks;
using ArcsSim.MathUtil;

namespace ArcsSim.Runtime;

/// <summary>The program's curved moves: move arc and move spline. The real arm gets both as timed joints through the path buffer,
/// like a saved path: the controller's own moveCircle took longer than planned and ended away from its target.</summary>
public sealed partial class Sim
{
    const string NoArc = "no arc goes through these places: they are on one line or two of them are the same (use move to)";

    /// <summary>A part of a circle, and the tool's even turn from its start to its end orientation.</summary>
    sealed record ArcPath(Vec3 Centre, Vec3 Out, Vec3 Axis, double Radius, double Sweep, Quat From, Quat To)
    {
        public double Length => Radius * Sweep;
        public Pose At(double u) => new(Centre + Quat.AxisAngle(Axis, Sweep * u).Rotate(Out) * Radius, Quat.Slerp(From, To, u));
    }

    /// <summary>The arc from a pose, through another's place, to a third; null when there is none (a line, or two in one place).</summary>
    static ArcPath ArcThrough(double[] from, double[] via, double[] to)
    {
        var pa = ProgEval.Of(from); var pc = ProgEval.Of(to);
        var a = ProgEval.Of(via).P - pa.P; var b = pc.P - pa.P; var n = a.Cross(b); double nn = n.Dot(n);
        if (a.Length < 1e-3 || b.Length < 1e-3 || (a - b).Length < 1e-3 || Math.Sqrt(nn) < 1e-3 * a.Length * b.Length) return null;
        var c = (b * a.Dot(a) - a * b.Dot(b)).Cross(n) / (2 * nn); var axis = n.Normalized(); var o = (c * -1).Normalized(); var e = b - c;
        double sweep = Math.Atan2(o.Cross(e).Dot(axis), o.Dot(e)); if (sweep <= 0) sweep += 2 * Math.PI;
        return new ArcPath(pa.P + c, o, axis, c.Length, sweep, pa.Q, pc.Q);
    }
    static ProgMove ArcMove(ArcPath a, double pct = 100) => ProgMove.Arc(a.Length, a.From.AngleTo(a.To), pct);

    static bool EmptyIn(JsonObject b) { var o = new List<ProgError>(); EmptyInputs(b, o); return o.Count > 0; }

    /// <summary>A spline block's points as joints; a pose without joints of its own gets the solution nearest to the point before.</summary>
    List<double[]> SplinePoints(ProgEval ev, JsonObject b)
    {
        var o = new List<double[]>(); var near = ev.Q ?? ev.Ik(ev.Pose, SimQ) ?? SimQ;
        foreach (var s in ProgBlocks.SlotsOf(b))
        {
            if (ProgBlocks.Plugged(b, s.Key) is not JsonObject p) continue;
            var v = ev.In(b, s.Key);
            near = v.Kind == "joints" ? v.V : v.Q ?? ev.Ik(v.V, near) ?? throw new ProgError(ProgBlocks.Id(p), "the arm can't reach this pose");
            o.Add(near.Take(Kin.Dof).ToArray());
        }
        if (o.Count < 2) throw new ProgError(ProgBlocks.Id(b), ProgBlocks.Needs("point"));
        return o;
    }

    /// <summary>The curve through the points from q0: a natural cubic spline of the joints, as a list of joints an equal turn of the
    /// busiest joint apart. turn: that joint's whole turn.</summary>
    (List<double[]> way, double turn) SplineWay(string id, double[] q0, List<double[]> pts)
    {
        int dof = q0.Length; var p = new List<double[]> { q0 }; var knot = new List<double> { 0 };
        for (int i = 0; i < pts.Count; i++)
        {
            double d = Math.Sqrt(pts[i].Zip(p[^1], (x, y) => (x - y) * (x - y)).Sum());
            if (d > 1e-4) { p.Add(pts[i]); knot.Add(knot[^1] + d); }   // the same place twice is one point
        }
        int n = p.Count - 1;
        if (n == 0) return (new() { q0, q0 }, 0);
        // second derivatives at the points, joint by joint (0 at both ends)
        var m = new double[n + 1][]; for (int i = 0; i <= n; i++) m[i] = new double[dof];
        double H(int i) => knot[i + 1] - knot[i];
        for (int j = 0; j < dof; j++)
        {
            var c = new double[n + 1]; var r = new double[n + 1];
            for (int i = 1; i < n; i++)
            {
                double lo = H(i - 1), hi = H(i), w = 2 * (lo + hi) - lo * c[i - 1];
                c[i] = hi / w; r[i] = (6 * ((p[i + 1][j] - p[i][j]) / hi - (p[i][j] - p[i - 1][j]) / lo) - lo * r[i - 1]) / w;
            }
            for (int i = n - 1; i > 0; i--) m[i][j] = r[i] - c[i] * m[i + 1][j];
        }
        var fine = new List<double[]> { q0 }; var turn = new List<double> { 0 };
        for (int i = 0; i < n; i++)
        {
            double h = H(i); int k = (int)Math.Clamp(Math.Ceiling(h / (0.5 * MathX.Deg)), 4, 1000);
            for (int s = 1; s <= k; s++)
            {
                double b = (double)s / k, a = 1 - b; var q = new double[dof];
                for (int j = 0; j < dof; j++) q[j] = s == k ? p[i + 1][j] : a * p[i][j] + b * p[i + 1][j] + ((a * a * a - a) * m[i][j] + (b * b * b - b) * m[i + 1][j]) * h * h / 6;
                if (!Kin.WithinLimits(q)) throw new ProgError(id, "the curve goes past a joint limit (put another point in between)");
                turn.Add(turn[^1] + MathX.MaxAbsDiff(q, fine[^1])); fine.Add(q);
            }
        }
        double all = turn[^1]; int count = Math.Clamp((int)Math.Ceiling(all / (0.5 * MathX.Deg)), 2, 20000), f = 0; var way = new List<double[]>(count + 1);
        for (int i = 0; i <= count; i++)
        {
            double t = all * i / count; while (f < fine.Count - 2 && turn[f + 1] < t) f++;
            double u = Math.Clamp((t - turn[f]) / Math.Max(1e-12, turn[f + 1] - turn[f]), 0, 1);
            way.Add(fine[f].Zip(fine[f + 1], (x, y) => x + (y - x) * u).ToArray());
        }
        return (way, all);
    }

    sealed partial class Runner
    {
        /// <summary>The speed of a move that is about to start: the set one, the one a pause interrupted, or what makes it take `time` seconds.</summary>
        void Pace(string id, ProgMove mv, double? time, out double pct, out bool slow)
        {
            pct = _held ?? _pct; _held = null; slow = false;
            if (time is double t && !mv.Nothing) { _r.Results[id] = TimeText(mv, t, out pct, out slow); _s.Version++; }
            mv.At(pct);
        }

        /// <summary>The joints a part of the way (0 to 1) along evenly spaced ones, smooth through them (Catmull-Rom).</summary>
        static double[] Along(List<double[]> way, double u)
        {
            double x = Math.Clamp(u, 0, 1) * (way.Count - 1); int i = Math.Min((int)x, way.Count - 2); double t = x - i, t2 = t * t, t3 = t2 * t;
            double[] a = way[i], b = way[i + 1], p = i > 0 ? way[i - 1] : null, n = i + 2 < way.Count ? way[i + 2] : null; var q = new double[a.Length];
            for (int j = 0; j < q.Length; j++)
            {
                double d = b[j] - a[j], ma = p == null ? d : (b[j] - p[j]) / 2, mb = n == null ? d : (n[j] - a[j]) / 2;
                q[j] = a[j] + (3 * t2 - 2 * t3) * d + (t3 - 2 * t2 + t) * ma + (t3 - t2) * mb;
            }
            return q;
        }

        /// <summary>A curve's joints over time, a point every 10 ms.</summary>
        PathRun Timed(string id, ProgMove mv, List<double[]> way)
        {
            int n = (int)Math.Clamp(Math.Ceiling(mv.T / 0.01), 2, 20000);
            var s = Enumerable.Range(0, n + 1).Select(i => mv.T * i / n).Select(t => (t, q: Along(way, mv.U(t)))).ToList();
            var vmax = Locked(() => _s.VmaxRad); double dt = mv.T / n;
            for (int j = 0; j < Math.Min(vmax.Length, way[0].Length); j++)
            {
                double v = s.Zip(s.Skip(1), (a, b) => Math.Abs(b.q[j] - a.q[j])).Max() / dt;
                if (v > vmax[j]) throw new ProgError(id, $"this curve is too fast for J{j + 1} ({v / MathX.Deg:0}°/s, it can do {vmax[j] / MathX.Deg:0}): set a lower speed");
            }
            return new PathRun("the curve", s, null);
        }

        /// <summary>Play a curve at the sim's own times on either arm; after a pause the rest of the same curve follows.</summary>
        void Curve(string id, ProgMove mv, List<double[]> way, double pct, bool slow)
        {
            if (mv.Nothing) return;
            var rest = Timed(id, mv, way);
            if (!_r.Real) { Ride(id, mv, way, pct, slow, true, way[^1], null); return; }
            if (slow) Warn(id, _r.Results[id].Replace("⚠ ", ""));
            while (rest != null) rest = Play(id, rest, curve: true);
        }

        /// <summary>move arc.</summary>
        void Arc(string id, double[] via, double[] to, double? time)
        {
            ProgMove mv = null; List<double[]> way = null; double pct = 0; bool slow = false;
            Value(() =>
            {
                var arc = ArcThrough(_ev.Pose, via, to) ?? throw new ProgError(id, NoArc);
                Pace(id, mv = ArcMove(arc), time, out pct, out slow);
                way = _ev.ToolWay(_ev.Q, mv, arc.At, () => new ProgError(id, "the arm can't reach along this arc"), () => new ProgError(id, "this arc passes a singularity or a joint limit"));
                return true;
            });
            Curve(id, mv, way, pct, slow);
        }

        /// <summary>move spline.</summary>
        void Spline(string id, List<double[]> pts, double? time)
        {
            ProgMove mv = null; List<double[]> way = null; double pct = 0; bool slow = false;
            Value(() =>
            {
                (way, var turn) = _s.SplineWay(id, _ev.Q, pts);
                Pace(id, mv = ProgMove.Spline(turn, 100), time, out pct, out slow);
                return true;
            });
            Curve(id, mv, way, pct, slow);
        }
    }
}
