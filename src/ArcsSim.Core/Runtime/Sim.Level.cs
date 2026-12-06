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

    /// <summary>The auto level button (robot_runtime.level_real_arm): tilt the real tool straight down
    /// (controller rx = pi, ry = 0, base frame) with J4 and J5 only; J1-J3 and J6 stay as read.
    /// Gauss-Newton on (J4, J5) over the app's FK from the reading, the controller's TCP offset
    /// included. The tip moves a little (the AUBO wrist is offset); both are reported. Driven like
    /// Move (hold to run, released by /api/move_release).</summary>
    public JsonObject LevelRealArm()
    {
        JsonObject Fail(string e) => new() { ["ok"] = false, ["error"] = e };
        if (!RobotConnected) return Fail("Robot not connected");
        var qr = Robot.GetJoints(); var tcp = Robot.GetTcpPose();
        if (qr == null || qr.Length < 6 || tcp == null || tcp.Length < 6) return Fail("could not read the arm's pose");
        qr = qr.Take(6).ToArray();
        var tNow = PoseFrom6(tcp);
        var down = new Vec3(0, 0, -1);
        double Ang(Vec3 z) => Math.Acos(Math.Clamp(z.Dot(down), -1, 1)) / MathX.Deg;
        double turn = Ang(tNow.Q.Rotate(Vec3.UnitZ));
        static JsonArray Arr(double[] v, int dp) => new(v.Select(x => (JsonNode)Math.Round(x, dp)).ToArray());
        if (turn < 0.05) return new JsonObject { ["ok"] = true, ["moved"] = false, ["turn_deg"] = Math.Round(turn, 2), ["pose"] = Arr(tcp.Take(6).ToArray(), 4) };
        var off = FlangeBase(qr).Inverse() * tNow;           // flange -> TCP, from the reading
        Pose Tool(double[] q) => FlangeBase(q) * off;
        double[] With(double a, double b) { var q = (double[])qr.Clone(); q[3] = a; q[4] = b; return q; }
        (double, double) Resid(double a, double b) { var z = Tool(With(a, b)).Q.Rotate(Vec3.UnitZ); return (z.X, z.Y); }

        (double step, double[] q)? best = null;
        foreach (var (a0, b0) in new[] { (qr[3], qr[4]), (qr[3], -qr[4]) })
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
        if (best == null) return Fail("J4 and J5 alone can't point the tool straight down here (or it takes them out of range)");
        var (st, qb) = best.Value;
        if (st > LevelWristMaxDeg) return Fail($"levelling would turn J4 / J5 by {st:0} deg: refused");
        var tEnd = Tool(qb);
        double shift = (tEnd.P - tNow.P).Length * 1000;
        if (!StartHoldMove(qb, "fk")) return Fail("the move did not start");
        var end = Pose6(tEnd);
        Log.Info($"level: J4 / J5 {st:0.0} deg, tool {turn:0.0} deg to straight down, tip moves {shift:0.0} mm");
        return new JsonObject
        {
            ["ok"] = true, ["moved"] = true, ["turn_deg"] = Math.Round(turn, 2), ["pose"] = Arr(end, 4),
            ["shift_mm"] = Math.Round(shift, 1), ["q_deg"] = Arr(qb.Select(v => v / MathX.Deg).ToArray(), 2),
        };
    }

    static double Wrap(double v) { v = (v + Math.PI) % (2 * Math.PI); if (v < 0) v += 2 * Math.PI; return v - Math.PI; }
    bool OutOfLimits(double[] q) { for (int i = 0; i < Kin.Dof && i < q.Length; i++) if (q[i] < Kin.Lower[i] - 1e-6 || q[i] > Kin.Upper[i] + 1e-6) return true; return false; }
}
