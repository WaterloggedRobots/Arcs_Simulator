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

    /// <summary>Preferences > End Effector Level (settings "ee_level_deg"): the end effector's angle from
    /// straight down, as the page's tool line shows it (0 = straight down, + the way J4 turns positive,
    /// - the other way; -180 to 180). Auto level and calibration work in J4 terms: LevelJoints.</summary>
    public double EeLevelDeg;

    /// <summary>The page's line angle to the wrist joints that hold it (owner's rule, 12-17): J4 = line + 90 with
    /// J5 = -90 (straight down = J4 at 90 with the shoulder and elbow at 0). J2, J3 and J4 turn about parallel
    /// axes, so J4 also takes back what J2 - J3 tilts the forearm: J4 = line + 90 - (J2 - J3). The other wrist
    /// branch, J5 = +90, has J4 180 deg round from that. J1, J2, J3 and J6 are kept. Returns both branches (degrees).</summary>
    public static (double j4, double j5)[] LevelWrist(double[] qDeg, double lineDeg)
    {
        double bend = qDeg[1] - qDeg[2];
        return new[] { (lineDeg + 90 - bend, -90.0), (lineDeg - 90 - bend, 90.0) };
    }

    /// <summary>Joints (radians) that put the end effector at `lineDeg` (default EeLevelDeg) from `q`: J4 / J5 by
    /// LevelWrist, the branch with the smaller wrist turn within the joint limits, J4 unwrapped towards the reading.
    /// The model's FK checks the result points the way the line says; null when no branch fits.</summary>
    public double[] LevelJoints(double[] q, double? lineDeg = null)
    {
        double line = lineDeg ?? EeLevelDeg;
        var qd = q.Take(6).Select(v => v / MathX.Deg).ToArray();
        double[] best = null; double bestStep = double.MaxValue;
        foreach (var (j4, j5) in LevelWrist(qd, line))
        {
            var t = (double[])q.Clone();
            t[3] = j4 * MathX.Deg; t[4] = j5 * MathX.Deg;
            // nearest turn of J4 / J5 to the reading that stays within the limits
            for (int i = 3; i <= 4; i++)
            {
                double bestV = double.NaN;
                for (int k = -2; k <= 2; k++)
                {
                    double v = t[i] + k * 2 * Math.PI;
                    if (v < Kin.Lower[i] - 1e-6 || v > Kin.Upper[i] + 1e-6) continue;
                    if (double.IsNaN(bestV) || Math.Abs(v - q[i]) < Math.Abs(bestV - q[i])) bestV = v;
                }
                t[i] = bestV;
            }
            if (double.IsNaN(t[3]) || double.IsNaN(t[4]) || OutOfLimits(t)) continue;
            double step = Math.Max(Math.Abs(t[3] - q[3]), Math.Abs(t[4] - q[4]));
            if (step < bestStep) { bestStep = step; best = t; }
        }
        if (best == null) return null;
        return Math.Acos(Math.Clamp(FlangeBase(best).Q.Rotate(Vec3.UnitZ).Dot(LineDirection(best, line)), -1, 1)) / MathX.Deg > 0.5 ? null : best;
    }

    /// <summary>Where the page's line points (robot base frame) with J1 at q[0]: `lineDeg` from straight down
    /// towards the J1-turned +x (the way J4 turning positive tilts the tool on this arm).</summary>
    static Vec3 LineDirection(double[] q, double lineDeg)
    {
        double a = lineDeg * MathX.Deg, c = Math.Cos(q[0]), s = Math.Sin(q[0]);
        return new Vec3(Math.Sin(a) * c, Math.Sin(a) * s, -Math.Cos(a));
    }

    /// <summary>The auto level button (robot_runtime.level_real_arm): J4 / J5 to LevelJoints (the End Effector
    /// Level in J4 terms); J1-J3 and J6 stay as read. Refused past LevelWristMaxDeg of wrist turn. Driven like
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
        if (qb == null) return Fail(Math.Abs(EeLevelDeg) < 1e-9 ? "J4 and J5 alone can't point the tool straight down here (or it takes them out of range)" : $"J4 and J5 alone can't point the tool at the End Effector Level ({EeLevelDeg:0.#}°) here (or it takes them out of range)");
        double st = Math.Max(Math.Abs(qb[3] - qr[3]), Math.Abs(qb[4] - qr[4])) / MathX.Deg;
        var zNow = FlangeBase(qr).Q.Rotate(Vec3.UnitZ); var zEnd = FlangeBase(qb).Q.Rotate(Vec3.UnitZ);
        double turn = Math.Acos(Math.Clamp(zNow.Dot(zEnd), -1, 1)) / MathX.Deg;
        var jd = new[] { qb[3] / MathX.Deg, qb[4] / MathX.Deg };
        if (st < 0.05) return new JsonObject { ["ok"] = true, ["moved"] = false, ["turn_deg"] = Math.Round(turn, 2), ["level_deg"] = Math.Round(EeLevelDeg, 2), ["j4_deg"] = Math.Round(jd[0], 2), ["pose"] = Arr(tcp.Take(6).ToArray(), 4) };
        if (st > LevelWristMaxDeg) return Fail($"levelling would turn J4 / J5 by {st:0} deg: refused");
        var tNow = PoseFrom6(tcp);
        var off = FlangeBase(qr).Inverse() * tNow;           // flange -> TCP, from the reading
        var tEnd = FlangeBase(qb) * off;
        double shift = (tEnd.P - tNow.P).Length * 1000;
        if (!StartHoldMove(qb, "fk")) return Fail("the move did not start");
        Log.Info($"level: J4 {jd[0]:0.0}, J5 {jd[1]:0.0} deg (line {EeLevelDeg:0.#} deg), wrist turn {st:0.0} deg, tip moves {shift:0.0} mm");
        return new JsonObject
        {
            ["ok"] = true, ["moved"] = true, ["turn_deg"] = Math.Round(turn, 2), ["level_deg"] = Math.Round(EeLevelDeg, 2), ["j4_deg"] = Math.Round(jd[0], 2), ["pose"] = Arr(Pose6(tEnd), 4),
            ["shift_mm"] = Math.Round(shift, 1), ["q_deg"] = Arr(qb.Select(v => v / MathX.Deg).ToArray(), 2),
        };
    }

    static double Wrap(double v) { v = (v + Math.PI) % (2 * Math.PI); if (v < 0) v += 2 * Math.PI; return v - Math.PI; }
    bool OutOfLimits(double[] q) { for (int i = 0; i < Kin.Dof && i < q.Length; i++) if (q[i] < Kin.Lower[i] - 1e-6 || q[i] > Kin.Upper[i] + 1e-6) return true; return false; }
}
