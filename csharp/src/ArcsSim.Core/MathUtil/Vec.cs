using System.Text.Json.Nodes;

namespace ArcsSim.MathUtil;

/// <summary>Double-precision 3-vector (System.Numerics is float only).</summary>
public readonly struct Vec3
{
    public readonly double X, Y, Z;
    public Vec3(double x, double y, double z) { X = x; Y = y; Z = z; }
    public static readonly Vec3 Zero = new(0, 0, 0);
    public static readonly Vec3 UnitX = new(1, 0, 0), UnitY = new(0, 1, 0), UnitZ = new(0, 0, 1);
    public static Vec3 operator +(Vec3 a, Vec3 b) => new(a.X + b.X, a.Y + b.Y, a.Z + b.Z);
    public static Vec3 operator -(Vec3 a, Vec3 b) => new(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
    public static Vec3 operator -(Vec3 a) => new(-a.X, -a.Y, -a.Z);
    public static Vec3 operator *(Vec3 a, double s) => new(a.X * s, a.Y * s, a.Z * s);
    public static Vec3 operator *(double s, Vec3 a) => a * s;
    public static Vec3 operator /(Vec3 a, double s) => new(a.X / s, a.Y / s, a.Z / s);
    public double Dot(Vec3 b) => X * b.X + Y * b.Y + Z * b.Z;
    public Vec3 Cross(Vec3 b) => new(Y * b.Z - Z * b.Y, Z * b.X - X * b.Z, X * b.Y - Y * b.X);
    public double Length => Math.Sqrt(X * X + Y * Y + Z * Z);
    public Vec3 Normalized() { var l = Length; return l < 1e-12 ? this : this / l; }
    public double this[int i] => i == 0 ? X : i == 1 ? Y : Z;
    public static Vec3 Lerp(Vec3 a, Vec3 b, double u) => a + (b - a) * u;
    public double[] ToArray() => new[] { X, Y, Z };
    public static Vec3 From(IList<double> a, Vec3 def = default) => a == null || a.Count < 3 ? def : new(a[0], a[1], a[2]);
    public JsonArray ToJson() => new(X, Y, Z);
    public bool IsFinite => double.IsFinite(X) && double.IsFinite(Y) && double.IsFinite(Z);
    public override string ToString() => $"({X:F4}, {Y:F4}, {Z:F4})";
}

/// <summary>Unit quaternion stored w, x, y, z (the order the page and the saved files use).</summary>
public readonly struct Quat
{
    public readonly double W, X, Y, Z;
    public Quat(double w, double x, double y, double z) { W = w; X = x; Y = y; Z = z; }
    public static readonly Quat Identity = new(1, 0, 0, 0);
    public static Quat operator *(Quat a, Quat b) => new(
        a.W * b.W - a.X * b.X - a.Y * b.Y - a.Z * b.Z,
        a.W * b.X + a.X * b.W + a.Y * b.Z - a.Z * b.Y,
        a.W * b.Y - a.X * b.Z + a.Y * b.W + a.Z * b.X,
        a.W * b.Z + a.X * b.Y - a.Y * b.X + a.Z * b.W);
    public Quat Conjugate() => new(W, -X, -Y, -Z);
    public Quat Inverse() => Conjugate();
    public double Norm => Math.Sqrt(W * W + X * X + Y * Y + Z * Z);
    public Quat Normalized() { var n = Norm; return n < 1e-12 ? Identity : new(W / n, X / n, Y / n, Z / n); }
    public Vec3 Rotate(Vec3 v)
    {
        var u = new Vec3(X, Y, Z);
        var t = 2.0 * u.Cross(v);
        return v + W * t + u.Cross(t);
    }
    public static Quat AxisAngle(Vec3 axis, double angle)
    {
        var a = axis.Normalized(); var s = Math.Sin(angle / 2);
        return new Quat(Math.Cos(angle / 2), a.X * s, a.Y * s, a.Z * s);
    }
    /// <summary>Rotation vector (axis * angle) from this quaternion, shortest way.</summary>
    public Vec3 ToRotVec()
    {
        var q = W < 0 ? new Quat(-W, -X, -Y, -Z) : this;
        var v = new Vec3(q.X, q.Y, q.Z); var s = v.Length;
        if (s < 1e-12) return v * 2.0;
        var ang = 2.0 * Math.Atan2(s, q.W);
        return v / s * ang;
    }
    public static Quat FromRotVec(Vec3 rv) { var a = rv.Length; return a < 1e-12 ? Identity : AxisAngle(rv / a, a); }
    public double AngleTo(Quat b) => (Inverse() * b).ToRotVec().Length;
    public double Dot(Quat b) => W * b.W + X * b.X + Y * b.Y + Z * b.Z;

    public static Quat Slerp(Quat a, Quat b, double u)
    {
        var d = a.Dot(b);
        if (d < 0) { b = new Quat(-b.W, -b.X, -b.Y, -b.Z); d = -d; }
        if (d > 0.9995)
            return new Quat(a.W + (b.W - a.W) * u, a.X + (b.X - a.X) * u, a.Y + (b.Y - a.Y) * u, a.Z + (b.Z - a.Z) * u).Normalized();
        var th = Math.Acos(Math.Clamp(d, -1, 1)); var s = Math.Sin(th);
        var wa = Math.Sin((1 - u) * th) / s; var wb = Math.Sin(u * th) / s;
        return new Quat(a.W * wa + b.W * wb, a.X * wa + b.X * wb, a.Y * wa + b.Y * wb, a.Z * wa + b.Z * wb);
    }

    /// <summary>scipy "xyz" (extrinsic X, then Y, then Z) = AUBO rx, ry, rz.</summary>
    public static Quat FromRpy(double rx, double ry, double rz) =>
        AxisAngle(Vec3.UnitZ, rz) * AxisAngle(Vec3.UnitY, ry) * AxisAngle(Vec3.UnitX, rx);

    public Vec3 ToRpy()
    {
        var m = ToMatrix();
        // R = Rz * Ry * Rx
        double ry = Math.Asin(Math.Clamp(-m[2, 0], -1, 1));
        double rx, rz;
        if (Math.Abs(m[2, 0]) < 0.999999) { rx = Math.Atan2(m[2, 1], m[2, 2]); rz = Math.Atan2(m[1, 0], m[0, 0]); }
        else { rx = 0; rz = Math.Atan2(-m[0, 1], m[1, 1]); }
        return new Vec3(rx, ry, rz);
    }

    public double[,] ToMatrix()
    {
        double w = W, x = X, y = Y, z = Z;
        return new double[,] {
            { 1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w) },
            { 2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w) },
            { 2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y) } };
    }

    public static Quat FromMatrix(double[,] m)
    {
        double tr = m[0, 0] + m[1, 1] + m[2, 2];
        if (tr > 0) { double s = Math.Sqrt(tr + 1.0) * 2; return new Quat(0.25 * s, (m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s).Normalized(); }
        if (m[0, 0] > m[1, 1] && m[0, 0] > m[2, 2]) { double s = Math.Sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2; return new Quat((m[2, 1] - m[1, 2]) / s, 0.25 * s, (m[0, 1] + m[1, 0]) / s, (m[0, 2] + m[2, 0]) / s).Normalized(); }
        if (m[1, 1] > m[2, 2]) { double s = Math.Sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2; return new Quat((m[0, 2] - m[2, 0]) / s, (m[0, 1] + m[1, 0]) / s, 0.25 * s, (m[1, 2] + m[2, 1]) / s).Normalized(); }
        { double s = Math.Sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2; return new Quat((m[1, 0] - m[0, 1]) / s, (m[0, 2] + m[2, 0]) / s, (m[1, 2] + m[2, 1]) / s, 0.25 * s).Normalized(); }
    }

    /// <summary>Rotation whose +z looks from eye to target with up as close to `up` as possible (x right).</summary>
    public static Quat LookAt(Vec3 eye, Vec3 target, Vec3 up)
    {
        var z = (target - eye).Normalized();
        var x = up.Cross(z); if (x.Length < 1e-6) x = Vec3.UnitX.Cross(z);
        x = x.Normalized(); var y = z.Cross(x);
        return FromMatrix(new double[,] { { x.X, y.X, z.X }, { x.Y, y.Y, z.Y }, { x.Z, y.Z, z.Z } });
    }

    public static Quat From(IList<double> a) => a == null || a.Count < 4 ? Identity : new Quat(a[0], a[1], a[2], a[3]).Normalized();
    public double[] ToArray() => new[] { W, X, Y, Z };
    public JsonArray ToJson() => new(W, X, Y, Z);
    public bool IsFinite => double.IsFinite(W) && double.IsFinite(X) && double.IsFinite(Y) && double.IsFinite(Z);
}

/// <summary>Rigid transform: position + rotation.</summary>
public readonly struct Pose
{
    public readonly Vec3 P; public readonly Quat Q;
    public Pose(Vec3 p, Quat q) { P = p; Q = q; }
    public static readonly Pose Identity = new(Vec3.Zero, Quat.Identity);
    public static Pose operator *(Pose a, Pose b) => new(a.P + a.Q.Rotate(b.P), (a.Q * b.Q).Normalized());
    public Pose Inverse() { var qi = Q.Inverse(); return new Pose(-qi.Rotate(P), qi); }
    public Vec3 Apply(Vec3 v) => P + Q.Rotate(v);
}

public static class MathX
{
    public const double Deg = Math.PI / 180.0;
    public static double WrapPi(double a) { a = (a + Math.PI) % (2 * Math.PI); if (a < 0) a += 2 * Math.PI; return a - Math.PI; }
    public static double Smoothstep(double u) { u = Math.Clamp(u, 0, 1); return u * u * (3 - 2 * u); }
    public static double[] Copy(double[] a) => a == null ? null : (double[])a.Clone();
    public static double MaxAbsDiff(double[] a, double[] b) { double m = 0; for (int i = 0; i < Math.Min(a.Length, b.Length); i++) m = Math.Max(m, Math.Abs(a[i] - b[i])); return m; }

    /// <summary>Solve A x = b (n x n) by Gaussian elimination with partial pivoting.</summary>
    public static double[] Solve(double[,] a, double[] b)
    {
        int n = b.Length; var m = (double[,])a.Clone(); var x = (double[])b.Clone();
        for (int c = 0; c < n; c++)
        {
            int p = c; for (int r = c + 1; r < n; r++) if (Math.Abs(m[r, c]) > Math.Abs(m[p, c])) p = r;
            if (Math.Abs(m[p, c]) < 1e-14) return null;
            if (p != c) { for (int k = 0; k < n; k++) (m[c, k], m[p, k]) = (m[p, k], m[c, k]); (x[c], x[p]) = (x[p], x[c]); }
            for (int r = c + 1; r < n; r++)
            {
                double f = m[r, c] / m[c, c]; if (f == 0) continue;
                for (int k = c; k < n; k++) m[r, k] -= f * m[c, k];
                x[r] -= f * x[c];
            }
        }
        for (int r = n - 1; r >= 0; r--) { double s = x[r]; for (int k = r + 1; k < n; k++) s -= m[r, k] * x[k]; x[r] = s / m[r, r]; }
        return x;
    }
}
