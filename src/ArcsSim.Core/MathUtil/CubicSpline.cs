namespace ArcsSim.MathUtil;

/// <summary>Natural cubic spline through (t, q[]) per column, with first and second derivatives (scipy CubicSpline stand-in).</summary>
public sealed class CubicSpline
{
    readonly double[] _t; readonly double[][] _q; readonly double[][] _m;   // m: second derivatives [knot][col]
    public CubicSpline(IList<double> t, IList<double[]> q)
    {
        int n = t.Count, d = q[0].Length;
        _t = t.ToArray(); _q = q.Select(x => (double[])x.Clone()).ToArray(); _m = new double[n][];
        for (int i = 0; i < n; i++) _m[i] = new double[d];
        if (n < 3) return;
        for (int c = 0; c < d; c++)
        {
            var a = new double[n]; var b = new double[n]; var cc = new double[n]; var r = new double[n];
            b[0] = 1; b[n - 1] = 1;
            for (int i = 1; i < n - 1; i++)
            {
                double h0 = _t[i] - _t[i - 1], h1 = _t[i + 1] - _t[i];
                a[i] = h0 / 6; b[i] = (h0 + h1) / 3; cc[i] = h1 / 6;
                r[i] = (_q[i + 1][c] - _q[i][c]) / h1 - (_q[i][c] - _q[i - 1][c]) / h0;
            }
            for (int i = 1; i < n; i++) { double w = a[i] / b[i - 1]; b[i] -= w * cc[i - 1]; r[i] -= w * r[i - 1]; }
            var m = new double[n]; m[n - 1] = r[n - 1] / b[n - 1];
            for (int i = n - 2; i >= 0; i--) m[i] = (r[i] - cc[i] * m[i + 1]) / b[i];
            for (int i = 0; i < n; i++) _m[i][c] = m[i];
        }
    }

    /// <summary>Value (der 0), speed (1) or acceleration (2) at t.</summary>
    public double[] At(double t, int der = 0)
    {
        int n = _t.Length, d = _q[0].Length;
        int j = Array.BinarySearch(_t, t); if (j < 0) j = ~j - 1;
        j = Math.Clamp(j, 0, n - 2);
        double h = _t[j + 1] - _t[j], A = (_t[j + 1] - t) / h, B = 1 - A;
        var o = new double[d];
        for (int c = 0; c < d; c++)
        {
            double y0 = _q[j][c], y1 = _q[j + 1][c], m0 = _m[j][c], m1 = _m[j + 1][c];
            o[c] = der switch
            {
                0 => A * y0 + B * y1 + ((A * A * A - A) * m0 + (B * B * B - B) * m1) * h * h / 6,
                1 => (y1 - y0) / h - (3 * A * A - 1) / 6 * h * m0 + (3 * B * B - 1) / 6 * h * m1,
                _ => A * m0 + B * m1,
            };
        }
        return o;
    }
}
