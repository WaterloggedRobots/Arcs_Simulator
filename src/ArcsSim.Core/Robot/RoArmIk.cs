using ArcsSim.MathUtil;

namespace ArcsSim.Robot;

/// <summary>
/// Exact IK of the RoArm-M3 with its gripper motor as joint 6. J2, J3 and J4 are parallel, and the J5 and J6 axes
/// cross at 90 degrees in the arm's own upright plane, so every answer (up to 8) comes from plain trigonometry.
/// All lengths are read from the URDF: a new bracket only needs its flange joint changed there.
/// </summary>
public sealed class RoArmIk
{
    readonly Kinematics _k;
    readonly Pose _toolInv;                       // flange -> joint 6
    readonly double _zS, _l2, _a2, _l3, _off, _lw;   // shoulder height, upper arm and its built-in angle, forearm, wrist offset, J4 -> J6

    RoArmIk(Kinematics k)
    {
        _k = k;
        UrdfJoint J(string n) => k.Urdf.Joints.First(j => j.Name == n);
        _zS = J("world_to_base_link").Origin.P.Z + J("base_link_to_link1").Origin.P.Z + J("link1_to_link2").Origin.P.Z;
        var e = J("link2_to_link3").Origin.P; _l2 = Math.Sqrt(e.X * e.X + e.Y * e.Y); _a2 = Math.Atan2(e.Y, e.X);
        _l3 = -J("link3_to_link4").Origin.P.Y;
        var w = J("link4_to_link5").Origin.P; _off = w.X; _lw = -w.Y + J("link5_to_tool_link").Origin.P.Z;
        _toolInv = J("tool_link_to_flange").Origin.Inverse();
    }

    /// <summary>The solver for this arm, or null for any other.</summary>
    public static RoArmIk For(Kinematics k) => k.Urdf.Name == "roarm_m3_6j" && k.EeLink == "flange_link" ? new RoArmIk(k) : null;

    static double Wrap(double a) => Math.Atan2(Math.Sin(a), Math.Cos(a));

    /// <summary>Every joint answer for a flange pose, before the joint limits. `seed` settles the free joint in a dead spot.</summary>
    public List<double[]> All(Pose target, double[] seed = null)
    {
        var o = new List<double[]>(8);
        var T = _k.Base.Inverse() * target * _toolInv;
        var P = T.P; Vec3 ry = T.Q.Rotate(Vec3.UnitY), rz = T.Q.Rotate(Vec3.UnitZ);
        double rho = Math.Sqrt(P.X * P.X + P.Y * P.Y), az = rho < 1e-7 ? (seed?[0] ?? 0) : Math.Atan2(P.Y, P.X);
        for (int front = 0; front < 2; front++)
        {
            double q1 = front == 0 ? az : az + Math.PI, c1 = Math.Cos(q1), s1 = Math.Sin(q1), r = front == 0 ? rho : -rho;
            var fwd = new Vec3(c1, s1, 0); var n = new Vec3(-s1, c1, 0);
            // the J5 axis lies in the arm's plane, at right angles to the J6 axis (ry)
            double br = ry.Dot(fwd), bz = ry.Z;
            bool dead = br * br + bz * bz < 1e-12;      // J6 lines up with J2-J4: any pitch will do, keep the seed's
            double phi0 = dead ? (seed != null ? seed[1] + seed[2] + seed[3] : Math.PI / 2) : Math.Atan2(-bz, br);
            for (int flip = 0; flip < 2; flip++)
            {
                double phi = phi0 + flip * Math.PI, sp = Math.Sin(phi), cp = Math.Cos(phi);
                var u = fwd * sp + Vec3.UnitZ * cp; var v = fwd * cp - Vec3.UnitZ * sp;
                double q5 = Math.Atan2(ry.Dot(n), ry.Dot(v));
                var x5 = n * -Math.Cos(q5) + v * Math.Sin(q5);
                double q6 = Math.Atan2(rz.Dot(x5), rz.Dot(u));
                // J4's place, then the two-link triangle
                double x = r - _lw * sp - _off * cp, z = P.Z - _zS - _lw * cp + _off * sp;
                double c = (x * x + z * z - _l2 * _l2 - _l3 * _l3) / (2 * _l2 * _l3);
                if (Math.Abs(c) > 1 + 1e-9) continue;
                double d = Math.Acos(Math.Clamp(c, -1, 1));
                for (int elbow = 0; elbow < 2; elbow++, d = -d)
                {
                    double a = Math.Atan2(x, z) - Math.Atan2(_l3 * Math.Sin(d), _l2 + _l3 * Math.Cos(d));
                    double q2 = Wrap(a - _a2), q3 = Wrap(d + _a2);
                    o.Add(new[] { Wrap(q1), q2, q3, Wrap(phi - q2 - q3), q5, q6 });
                }
            }
        }
        return o;
    }

    /// <summary>The answer inside the joint limits that is nearest the seed, or null when there is none.</summary>
    public double[] Solve(Pose target, double[] seed)
    {
        double[] best = null; double bestD = double.MaxValue;
        foreach (var q in All(target, seed))
        {
            if (!_k.WithinLimits(q, 1e-6)) continue;
            double d = seed == null ? q.Sum(Math.Abs) : MathX.MaxAbsDiff(q, seed);
            if (d < bestD) { bestD = d; best = q; }
        }
        return best;
    }
}
