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

    /// <summary>Preferences > End Effector Level (settings "ee_level_j4_deg"): the J4 value Auto level turns to,
    /// which is also the page's line angle (owner's rule, 12-17: line forwards = J4 0, line up = J4 90; J4 = line
    /// angle exactly, nothing added for J2 / J3 or J5). -180 to 180, default 0.</summary>
    public double EeLevelJ4Deg = 0;

    /// <summary>Joints (radians) for the level `j4Deg` (default EeLevelJ4Deg) from `q`: J4 set to it, every other
    /// joint as given; null when J4 would be outside its limits. For Auto level and calibration.</summary>
    public double[] LevelJoints(double[] q, double? j4Deg = null)
    {
        var t = q.Take(6).ToArray();
        t[3] = (j4Deg ?? EeLevelJ4Deg) * MathX.Deg;
        return t[3] < Kin.Lower[3] - 1e-6 || t[3] > Kin.Upper[3] + 1e-6 ? null : t;
    }

    /// <summary>The auto level button (robot_runtime.level_real_arm): J4 to the End Effector Level (LevelJoints);
    /// J1-J3, J5 and J6 stay as read. Refused past LevelWristMaxDeg of wrist turn. Driven like
    /// Move (hold to run, released by /api/move_release); the tip moves a little (the AUBO wrist is offset).</summary>
    public JsonObject LevelRealArm()
    {
        JsonObject Fail(string e) => new() { ["ok"] = false, ["error"] = e };
        if (!RobotConnected) return Fail("Robot not connected");
        var qr = Robot.GetJoints(); var tcp = Robot.GetTcpPose();
        if (qr == null || qr.Length < 6 || tcp == null || tcp.Length < 6) return Fail("could not read the arm's pose");
        qr = qr.Take(6).ToArray();
        static JsonArray Arr(double[] v, int dp) => new(v.Select(x => (JsonNode)Math.Round(x, dp)).ToArray());
        var qb = LevelJoints(qr);
        if (qb == null) return Fail($"J4 {EeLevelJ4Deg:0.#}° is outside its range");
        double st = Math.Max(Math.Abs(qb[3] - qr[3]), Math.Abs(qb[4] - qr[4])) / MathX.Deg;
        var zNow = FlangeBase(qr).Q.Rotate(Vec3.UnitZ); var zEnd = FlangeBase(qb).Q.Rotate(Vec3.UnitZ);
        double turn = Math.Acos(Math.Clamp(zNow.Dot(zEnd), -1, 1)) / MathX.Deg;
        var jd = new[] { qb[3] / MathX.Deg, qb[4] / MathX.Deg };
        if (st < 0.05) return new JsonObject { ["ok"] = true, ["moved"] = false, ["turn_deg"] = Math.Round(turn, 2), ["level_deg"] = Math.Round(EeLevelJ4Deg, 2), ["j4_deg"] = Math.Round(jd[0], 2), ["pose"] = Arr(tcp.Take(6).ToArray(), 4) };
        if (st > LevelWristMaxDeg) return Fail($"levelling would turn J4 by {st:0} deg: refused");
        var tNow = PoseFrom6(tcp);
        var off = FlangeBase(qr).Inverse() * tNow;           // flange -> TCP, from the reading
        var tEnd = FlangeBase(qb) * off;
        double shift = (tEnd.P - tNow.P).Length * 1000;
        if (!StartHoldMove(qb, "fk")) return Fail("the move did not start");
        Log.Info($"level: J4 {jd[0]:0.0}, J5 {jd[1]:0.0} deg (level {EeLevelJ4Deg:0.#} deg), wrist turn {st:0.0} deg, tip moves {shift:0.0} mm");
        return new JsonObject
        {
            ["ok"] = true, ["moved"] = true, ["turn_deg"] = Math.Round(turn, 2), ["level_deg"] = Math.Round(EeLevelJ4Deg, 2), ["j4_deg"] = Math.Round(jd[0], 2), ["pose"] = Arr(Pose6(tEnd), 4),
            ["shift_mm"] = Math.Round(shift, 1), ["q_deg"] = Arr(qb.Select(v => v / MathX.Deg).ToArray(), 2),
        };
    }

    static double Wrap(double v) { v = (v + Math.PI) % (2 * Math.PI); if (v < 0) v += 2 * Math.PI; return v - Math.PI; }
    bool OutOfLimits(double[] q) { for (int i = 0; i < Kin.Dof && i < q.Length; i++) if (q[i] < Kin.Lower[i] - 1e-6 || q[i] > Kin.Upper[i] + 1e-6) return true; return false; }
}
