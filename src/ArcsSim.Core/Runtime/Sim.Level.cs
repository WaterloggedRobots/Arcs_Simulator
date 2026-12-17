using System.Text.Json.Nodes;
using ArcsSim.MathUtil;

namespace ArcsSim.Runtime;

public sealed partial class Sim
{
    /// <summary>A J4 / J5 change bigger than this is refused (likely the other wrist branch).</summary>
    public const double LevelWristMaxDeg = 120.0;

    static Pose PoseFrom6(double[] p) => new(new Vec3(p[0], p[1], p[2]), Quat.FromRpy(p[3], p[4], p[5]));
    static double[] Pose6(Pose t) { var r = t.Q.ToRpy(); return new[] { t.P.X, t.P.Y, t.P.Z, r.X, r.Y, r.Z }; }

    /// <summary>Flange pose in the robot base frame from the app's model.</summary>
    Pose FlangeBase(double[] q) => ArmBase.Inverse() * Kin.Fk(q);

    /// <summary>Preferences > End Effector Level (settings "ee_level_deg"): the tool's pitch for auto level,
    /// in degrees from straight down. 0 = straight down (the wrist's J4 at 90 deg in the owner's terms),
    /// + tilts it up away from the base (90 = level, pointing out), - tilts it the other way, towards the base.</summary>
    public double EeLevelDeg;

    /// <summary>The way the tool points for auto level, in the robot base frame, at joints q: in the arm's
    /// vertical plane (normal to J2's axis), EeLevelDeg up from straight down, "up" leaning away from the base.
    /// Converts the pitch to an elevation from horizontal: elevation = EeLevelDeg - 90.</summary>
    public Vec3 LevelDirection(double[] q) => LevelDirection(q, EeLevelDeg);

    public Vec3 LevelDirection(double[] q, double offsetDeg)
    {
        var up = Vec3.UnitZ;
        var h = LevelHeading(q);
        double el = (offsetDeg - 90) * MathX.Deg;
        return (h * Math.Cos(el) + up * Math.Sin(el)).Normalized();
    }

    /// <summary>Horizontal unit vector (base frame) in the arm's plane, pointing away from the base.</summary>
    Vec3 LevelHeading(double[] q)
    {
        var inv = ArmBase.Inverse();
        var links = Kin.LinkPoses(q);
        Vec3 Flat(Vec3 v) => new(v.X, v.Y, 0);
        Vec3 h = Vec3.Zero;
        if (Kin.MovingIndex.Length > 1)
        {
            var j2 = Kin.Chain[Kin.MovingIndex[1]];
            if (links.TryGetValue(j2.Child, out var p2))
                h = Flat(inv.Q.Rotate(p2.Q.Rotate(j2.Axis))).Cross(Vec3.UnitZ);   // normal to J2's axis, horizontal
        }
        // which way is "out": towards the wrist (then the flange) from the base axis
        Vec3 reach = Vec3.Zero;
        if (Kin.MovingIndex.Length > 4 && links.TryGetValue(Kin.Chain[Kin.MovingIndex[4]].Child, out var p5)) reach = Flat((inv * p5).P);
        if (reach.Length < 0.02) reach = Flat(FlangeBase(q).P);
        if (h.Length < 1e-6) h = reach;                                            // no J2 axis: the reach itself
        if (h.Length < 1e-6) h = Vec3.UnitX;
        h = h.Normalized();
        if (reach.Length >= 1e-6 && h.Dot(reach) < 0) h = -h;
        return h;
    }

    /// <summary>The auto level button (robot_runtime.level_real_arm): tilt the real tool to the End Effector
    /// Level pitch (LevelDirection; 0 = straight down, controller rx = pi, ry = 0) with J4 and J5 only;
    /// J1-J3 and J6 stay as read. Gauss-Newton on (J4, J5) over the app's FK from the reading, the
    /// controller's TCP offset included. The tip moves a little (the AUBO wrist is offset); both are
    /// reported. Driven like Move (hold to run, released by /api/move_release).</summary>
    public JsonObject LevelRealArm()
    {
        JsonObject Fail(string e) => new() { ["ok"] = false, ["error"] = e };
        if (!RobotConnected) return Fail("Robot not connected");
        var qr = Robot.GetJoints(); var tcp = Robot.GetTcpPose();
        if (qr == null || qr.Length < 6 || tcp == null || tcp.Length < 6) return Fail("could not read the arm's pose");
        qr = qr.Take(6).ToArray();
        var tNow = PoseFrom6(tcp);
        var want = LevelDirection(qr);
        // two unit vectors across the wanted direction: the residual is the tool axis' part along them
        var e1 = (Math.Abs(want.Z) < 0.9 ? want.Cross(Vec3.UnitZ) : want.Cross(Vec3.UnitX)).Normalized();
        var e2 = want.Cross(e1).Normalized();
        double Ang(Vec3 z) => Math.Acos(Math.Clamp(z.Dot(want), -1, 1)) / MathX.Deg;
        double turn = Ang(tNow.Q.Rotate(Vec3.UnitZ));
        static JsonArray Arr(double[] v, int dp) => new(v.Select(x => (JsonNode)Math.Round(x, dp)).ToArray());
        if (turn < 0.05) return new JsonObject { ["ok"] = true, ["moved"] = false, ["turn_deg"] = Math.Round(turn, 2), ["level_deg"] = Math.Round(EeLevelDeg, 2), ["pose"] = Arr(tcp.Take(6).ToArray(), 4) };
        var off = FlangeBase(qr).Inverse() * tNow;           // flange -> TCP, from the reading
        Pose Tool(double[] q) => FlangeBase(q) * off;
        double[] With(double a, double b) { var q = (double[])qr.Clone(); q[3] = a; q[4] = b; return q; }
        (double, double) Resid(double a, double b) { var z = Tool(With(a, b)).Q.Rotate(Vec3.UnitZ); return (z.Dot(e1), z.Dot(e2)); }

        (double step, double[] q)? best = null;
        // seeds: the reading, the other wrist branch, then J4 every 30 deg (a tilted target can be far from the reading)
        var seeds = new List<(double, double)> { (qr[3], qr[4]), (qr[3], -qr[4]) };
        for (int d = -150; d <= 180; d += 30) if (d != 0) { seeds.Add((qr[3] + d * MathX.Deg, qr[4])); seeds.Add((qr[3] + d * MathX.Deg, -qr[4])); }
        foreach (var (a0, b0) in seeds)
        {
            double a = a0, b = b0;
            for (int it = 0; it < 60; it++)
            {
                var (r0, r1) = Resid(a, b);
                if (Math.Sqrt(r0 * r0 + r1 * r1) < 1e-6) break;
                const double h = 1e-6;
                var (ra0, ra1) = Resid(a + h, b); var (rb0, rb1) = Resid(a, b + h);
                double j00 = (ra0 - r0) / h, j10 = (ra1 - r1) / h, j01 = (rb0 - r0) / h, j11 = (rb1 - r1) / h;
                // (J^T J + 1e-9 I) dx = J^T r
                double m00 = j00 * j00 + j10 * j10 + 1e-9, m01 = j00 * j01 + j10 * j11, m11 = j01 * j01 + j11 * j11 + 1e-9;
                double g0 = j00 * r0 + j10 * r1, g1 = j01 * r0 + j11 * r1;
                double det = m00 * m11 - m01 * m01;
                if (Math.Abs(det) < 1e-30) break;
                a -= (m11 * g0 - m01 * g1) / det; b -= (m00 * g1 - m01 * g0) / det;
                a = Wrap(a); b = Wrap(b);
            }
            var q = Kin.UnwrapToward(With(a, b), qr);
            if (Ang(Tool(q).Q.Rotate(Vec3.UnitZ)) > 0.2 || OutOfLimits(q)) continue;
            double step = Math.Max(Math.Abs(q[3] - qr[3]), Math.Abs(q[4] - qr[4])) / MathX.Deg;
            if (best == null || step < best.Value.step) best = (step, q);
        }
        if (best == null) return Fail(Math.Abs(EeLevelDeg) < 1e-9 ? "J4 and J5 alone can't point the tool straight down here (or it takes them out of range)" : $"J4 and J5 alone can't point the tool at the End Effector Level ({EeLevelDeg:0.#}°) here (or it takes them out of range)");
        var (st, qb) = best.Value;
        if (st > LevelWristMaxDeg) return Fail($"levelling would turn J4 / J5 by {st:0} deg: refused");
        var tEnd = Tool(qb);
        double shift = (tEnd.P - tNow.P).Length * 1000;
        if (!StartHoldMove(qb, "fk")) return Fail("the move did not start");
        var end = Pose6(tEnd);
        Log.Info($"level: J4 / J5 {st:0.0} deg, tool {turn:0.0} deg to {EeLevelDeg:0.#} deg from straight down, tip moves {shift:0.0} mm");
        return new JsonObject
        {
            ["ok"] = true, ["moved"] = true, ["turn_deg"] = Math.Round(turn, 2), ["level_deg"] = Math.Round(EeLevelDeg, 2), ["pose"] = Arr(end, 4),
            ["shift_mm"] = Math.Round(shift, 1), ["q_deg"] = Arr(qb.Select(v => v / MathX.Deg).ToArray(), 2),
        };
    }

    static double Wrap(double v) { v = (v + Math.PI) % (2 * Math.PI); if (v < 0) v += 2 * Math.PI; return v - Math.PI; }
    bool OutOfLimits(double[] q) { for (int i = 0; i < Kin.Dof && i < q.Length; i++) if (q[i] < Kin.Lower[i] - 1e-6 || q[i] > Kin.Upper[i] + 1e-6) return true; return false; }
}
