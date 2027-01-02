using ArcsSim.MathUtil;

namespace ArcsSim.Robot;

/// <summary>
/// Forward / inverse kinematics of one arm from its URDF: the C# side of what
/// skrobot + robot_runtime.solve_backup_ik / _jacobian_ik6 did in Python.
/// Thread safe: every call works on its own arrays (no shared model state),
/// so the bake, the viewer and the streamer can solve at the same time
/// (Python needed `_ik_lock` / `own_model()` for that).
/// </summary>
public sealed class Kinematics
{
    public readonly Urdf Urdf;
    public readonly List<UrdfJoint> Chain;      // root -> end-effector (fixed joints included)
    public readonly int[] MovingIndex;          // chain index of each moving joint
    public readonly string EeLink;
    public int Dof => MovingIndex.Length;
    public Pose Base = Pose.Identity;           // arm base in the world (Aubo Arm object pose)
    public double[] Lower, Upper;
    readonly RoArmIk _exact;                    // an arm with its own exact IK (null: the iterative one below)

    public Kinematics(Urdf urdf, string eeLink = null)
    {
        Urdf = urdf;
        EeLink = eeLink ?? (urdf.Links.ContainsKey("wrist3_Link") ? "wrist3_Link"
            : urdf.Links.ContainsKey("flange_link") ? "flange_link"
            : urdf.Joints.LastOrDefault(j => j.Moving)?.Child ?? urdf.Links.Keys.Last());
        Chain = urdf.ChainTo(EeLink);
        MovingIndex = Enumerable.Range(0, Chain.Count).Where(i => Chain[i].Moving).ToArray();
        Lower = MovingIndex.Select(i => Chain[i].Lower).ToArray();
        Upper = MovingIndex.Select(i => Chain[i].Upper).ToArray();
        _exact = RoArmIk.For(this);
    }

    /// <summary>World pose of every link in the chain (index 0 = root), for drawing.</summary>
    public Dictionary<string, Pose> LinkPoses(double[] q)
    {
        var o = new Dictionary<string, Pose>();
        var T = Base;
        o[Urdf.Root] = T;
        int k = 0;
        // Every joint of the URDF, not just the chain, so side links (grippers, cameras) draw too.
        var byParent = Urdf.Joints.GroupBy(j => j.Parent).ToDictionary(g => g.Key, g => g.ToList());
        var stack = new Stack<(string link, Pose T)>();
        stack.Push((Urdf.Root, T));
        var qByJoint = new Dictionary<string, double>();
        foreach (var i in MovingIndex) qByJoint[Chain[i].Name] = q != null && k < q.Length ? q[k++] : 0;
        while (stack.Count > 0)
        {
            var (link, Tp) = stack.Pop();
            if (!byParent.TryGetValue(link, out var js)) continue;
            foreach (var j in js)
            {
                var Tj = Tp * j.Origin * JointMotion(j, qByJoint.TryGetValue(j.Name, out var v) ? v : 0);
                o[j.Child] = Tj;
                stack.Push((j.Child, Tj));
            }
        }
        return o;
    }

    static Pose JointMotion(UrdfJoint j, double v)
    {
        if (j.Type == "prismatic") return new Pose(j.Axis * v, Quat.Identity);
        if (j.Moving) return new Pose(Vec3.Zero, Quat.AxisAngle(j.Axis, v));
        return Pose.Identity;
    }

    /// <summary>World pose of the end-effector link (flange).</summary>
    public Pose Fk(double[] q) => Fk(q, out _, out _);

    Pose Fk(double[] q, Vec3[] axes, Vec3[] origins)
    {
        var T = Base; int k = 0;
        for (int i = 0; i < Chain.Count; i++)
        {
            var j = Chain[i];
            T = T * j.Origin;
            if (j.Moving)
            {
                if (axes != null) { axes[k] = T.Q.Rotate(j.Axis); origins[k] = T.P; }
                T = T * JointMotion(j, q[k]);
                k++;
            }
        }
        return T;
    }

    Pose Fk(double[] q, out Vec3[] axes, out Vec3[] origins)
    {
        axes = new Vec3[Dof]; origins = new Vec3[Dof];
        return Fk(q, axes, origins);
    }

    /// <summary>6 x n geometric Jacobian (linear rows 0-2, angular 3-5) in the world frame.</summary>
    public double[,] Jacobian(double[] q, out Pose ee)
    {
        ee = Fk(q, out var axes, out var origins);
        var J = new double[6, Dof];
        for (int k = 0; k < Dof; k++)
        {
            var lin = axes[k].Cross(ee.P - origins[k]);
            J[0, k] = lin.X; J[1, k] = lin.Y; J[2, k] = lin.Z;
            J[3, k] = axes[k].X; J[4, k] = axes[k].Y; J[5, k] = axes[k].Z;
        }
        return J;
    }

    public double[] Clamp(double[] q)
    {
        var o = (double[])q.Clone();
        for (int i = 0; i < Dof; i++) o[i] = Math.Clamp(o[i], Lower[i], Upper[i]);
        return o;
    }

    public bool WithinLimits(double[] q, double tol = 1e-3)
    {
        for (int i = 0; i < Dof; i++) if (q[i] < Lower[i] - tol || q[i] > Upper[i] + tol) return false;
        return true;
    }

    /// <summary>
    /// Damped least squares IK for a full pose (position + rotation) of the
    /// flange, from `seed`. Returns null when it does not converge within
    /// posTol (m) / angTol (rad). Joint limits are respected by wrapping each
    /// joint by whole turns into range (like _most_leeway / _unwrap_toward),
    /// not by clamping inside the loop (clamping stopped the Jacobian at a limit).
    /// </summary>
    public double[] Ik(Pose target, double[] seed, double posTol = 0.002, double angTol = 0.05, int iters = 60, double posWeight = 1.0)
    {
        if (_exact != null) return _exact.Solve(target, seed);
        var q = (double[])(seed ?? new double[Dof]).Clone();
        double lam = 0.02;
        double prevErr = double.MaxValue;
        for (int it = 0; it < iters; it++)
        {
            var J = Jacobian(q, out var ee);
            var dp = target.P - ee.P;
            var dr = (target.Q * ee.Q.Inverse()).ToRotVec();
            double pe = dp.Length, ae = dr.Length;
            if (pe < posTol && ae < angTol) return Normalise(q);
            double err = pe * posWeight + ae * 0.2;
            lam = err < prevErr ? Math.Max(1e-4, lam * 0.5) : Math.Min(1.0, lam * 4);
            prevErr = Math.Min(prevErr, err);
            // limit the step
            double sc = Math.Min(1.0, 0.25 / Math.Max(pe, 1e-9));
            double sr = Math.Min(1.0, 0.6 / Math.Max(ae, 1e-9));
            var e = new[] { dp.X * sc * posWeight, dp.Y * sc * posWeight, dp.Z * sc * posWeight, dr.X * sr, dr.Y * sr, dr.Z * sr };
            for (int r = 0; r < 3; r++) for (int c = 0; c < Dof; c++) J[r, c] *= posWeight;
            // dq = J^T (J J^T + lam^2 I)^-1 e
            var A = new double[6, 6];
            for (int r = 0; r < 6; r++)
                for (int c = 0; c < 6; c++)
                {
                    double s = 0; for (int k = 0; k < Dof; k++) s += J[r, k] * J[c, k];
                    A[r, c] = s + (r == c ? lam * lam : 0);
                }
            var y = MathX.Solve(A, e);
            if (y == null) break;
            for (int k = 0; k < Dof; k++) { double s = 0; for (int r = 0; r < 6; r++) s += J[r, k] * y[r]; q[k] += s; }
        }
        return null;
    }

    /// <summary>Each joint by whole turns to the value furthest inside its limits (`_most_leeway`).</summary>
    public double[] Normalise(double[] q)
    {
        var o = (double[])q.Clone();
        for (int i = 0; i < Dof; i++)
        {
            double best = o[i], bestLee = double.MinValue;
            for (int k = -3; k <= 3; k++)
            {
                double v = o[i] + k * 2 * Math.PI;
                double lee = Math.Min(v - Lower[i], Upper[i] - v);
                if (lee > bestLee) { bestLee = lee; best = v; }
            }
            o[i] = best;
        }
        return o;
    }

    /// <summary>Each joint's whole-turn equivalent nearest `reference` inside its limits (`path_bake._unwrap_toward`).</summary>
    public double[] UnwrapToward(double[] q, double[] reference, bool limits = true)
    {
        var o = (double[])q.Clone();
        for (int i = 0; i < Dof; i++)
        {
            double best = double.NaN, bestD = double.MaxValue;
            for (int k = -3; k <= 3; k++)
            {
                double v = q[i] + k * 2 * Math.PI;
                if (limits && (v < Lower[i] - 1e-6 || v > Upper[i] + 1e-6)) continue;
                double d = Math.Abs(v - reference[i]);
                if (d < bestD) { bestD = d; best = v; }
            }
            if (!double.IsNaN(best)) o[i] = best;
        }
        return o;
    }

    /// <summary>IK trying the seed first, then a few standard seeds; the answer nearest the seed wins.</summary>
    public double[] IkBest(Pose target, double[] seed, double posTol = 0.002, double angTol = 0.05)
    {
        var seeds = new List<double[]>();
        if (seed != null) seeds.Add(seed);
        seeds.Add(new[] { 0, 0, 90 * MathX.Deg, 0, 90 * MathX.Deg, 0 });
        seeds.Add(new[] { 0, 30 * MathX.Deg, 100 * MathX.Deg, 0, 90 * MathX.Deg, 0 });
        seeds.Add(new[] { 90 * MathX.Deg, 0, 90 * MathX.Deg, 0, 90 * MathX.Deg, 0 });
        seeds.Add(new[] { -90 * MathX.Deg, 0, 90 * MathX.Deg, 0, 90 * MathX.Deg, 0 });
        double[] best = null; double bestD = double.MaxValue;
        foreach (var s in seeds)
        {
            var q = Ik(target, s.Take(Dof).ToArray(), posTol, angTol);
            if (q == null) continue;
            if (seed != null) q = UnwrapToward(q, seed);
            if (!WithinLimits(q)) continue;
            double d = seed == null ? 0 : MathX.MaxAbsDiff(q, seed);
            if (d < bestD) { bestD = d; best = q; }
            if (seed != null && ReferenceEquals(s, seed)) break;  // the seed's own answer is continuous: take it
        }
        return best;
    }
}
