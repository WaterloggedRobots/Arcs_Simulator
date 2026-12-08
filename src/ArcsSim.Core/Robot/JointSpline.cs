namespace ArcsSim.Robot;

/// <summary>Joint resampling (from joint_spline.py): a monotone cubic per moving stretch, holds kept flat.</summary>
public static class JointSpline
{
    public static List<double[]> Linear(IList<double[]> q, IList<double> t, IList<double> outT)
    {
        var o = new List<double[]>(outT.Count); int j = 0;
        foreach (var tt in outT)
        {
            while (j + 1 < t.Count && t[j + 1] < tt) j++;
            if (j + 1 >= t.Count) { o.Add((double[])q[^1].Clone()); continue; }
            double span = t[j + 1] - t[j]; double u = span < 1e-9 ? 0 : Math.Clamp((tt - t[j]) / span, 0, 1);
            o.Add(q[j].Zip(q[j + 1], (a, b) => a + (b - a) * u).ToArray());
        }
        return o;
    }

    /// <summary>Joints at the times outT: per moving run (holds kept flat), a monotone cubic (Fritsch-Carlson) per
    /// joint through the frames. Unlike the natural cubic used before, it never swings past the frames, so where the
    /// frames' spacing in time changes (a ramp to a stop) the joints don't speed up on the way into it.</summary>
    public static List<double[]> Resample(IList<double[]> q, IList<double> t, IList<double> outT)
    {
        int n = q.Count, dof = q[0].Length;
        if (n < 3) return Linear(q, t, outT);
        // split into moving runs separated by holds (same q)
        var runs = new List<(int a, int b)>(); int start = 0;
        for (int i = 1; i < n; i++)
        {
            bool hold = q[i].Zip(q[i - 1], (x, y) => Math.Abs(x - y)).Max() < 1e-6;
            if (hold) { if (i - 1 > start) runs.Add((start, i - 1)); start = i; }
        }
        if (n - 1 > start) runs.Add((start, n - 1));
        var slopes = new Dictionary<int, double[][]>(); // run start -> per joint slopes
        foreach (var (a, b) in runs)
        {
            var x = t.Skip(a).Take(b - a + 1).ToList();
            var m = new double[dof][];
            for (int k = 0; k < dof; k++) m[k] = PchipSlopes(x, q.Skip(a).Take(b - a + 1).Select(r => r[k]).ToList(), restEnds: true);
            slopes[a] = m;
        }
        var o = new List<double[]>(outT.Count); int j = 0;
        foreach (var tt in outT)
        {
            while (j + 1 < n && t[j + 1] < tt) j++;
            if (j + 1 >= n) { o.Add((double[])q[^1].Clone()); continue; }
            var run = runs.FirstOrDefault(r => j >= r.a && j + 1 <= r.b);
            double h = t[j + 1] - t[j];
            if (h < 1e-9 || (run.a == 0 && run.b == 0 && !slopes.ContainsKey(0)) || !slopes.TryGetValue(run.a, out var m))
            { o.Add((double[])q[j].Clone()); continue; }
            double u = Math.Clamp((tt - t[j]) / h, 0, 1), u2 = u * u, u3 = u2 * u;
            var row = new double[dof];
            for (int k = 0; k < dof; k++)
            {
                double d0 = m[k][j - run.a], d1 = m[k][j + 1 - run.a];
                row[k] = q[j][k] * (2 * u3 - 3 * u2 + 1) + d0 * h * (u3 - 2 * u2 + u) + q[j + 1][k] * (-2 * u3 + 3 * u2) + d1 * h * (u3 - u2);
            }
            o.Add(row);
        }
        return o;
    }

    /// <summary>Fritsch-Carlson slopes of a monotone cubic through (x, y) (y rising): no overshoot between the points.
    /// An end whose hop is much slower than the next one (a ramp to rest) gets slope 0.</summary>
    public static double[] PchipSlopes(IList<double> x, IList<double> y, bool restEnds = true)
    {
        int n = x.Count; var d = new double[n];
        if (n < 2) return d;
        var h = new double[n - 1]; var del = new double[n - 1];
        for (int k = 0; k < n - 1; k++) { h[k] = Math.Max(1e-12, x[k + 1] - x[k]); del[k] = (y[k + 1] - y[k]) / h[k]; }
        if (n == 2) { d[0] = d[1] = del[0]; return d; }
        for (int k = 1; k < n - 1; k++)
        {
            if (del[k - 1] * del[k] <= 0) { d[k] = 0; continue; }
            double w1 = 2 * h[k] + h[k - 1], w2 = h[k] + 2 * h[k - 1];
            d[k] = (w1 + w2) / (w1 / del[k - 1] + w2 / del[k]);
        }
        double End(double h0, double h1, double d0, double d1)
        {
            double e = ((2 * h0 + h1) * d0 - h0 * d1) / (h0 + h1);
            if (e * d0 <= 0) return 0;
            if (d0 * d1 <= 0 && Math.Abs(e) > Math.Abs(3 * d0)) e = 3 * d0;
            return restEnds && Math.Abs(e) < 0.5 * Math.Abs(d0) ? 0 : e;
        }
        d[0] = End(h[0], h[1], del[0], del[1]);
        d[n - 1] = End(h[n - 2], h[n - 3 < 0 ? 0 : n - 3], del[n - 2], del[n - 3 < 0 ? 0 : n - 3]);
        return d;
    }

    public static double PchipAt(IList<double> x, IList<double> y, double[] d, double t)
    {
        int n = x.Count;
        if (t <= x[0]) return y[0];
        if (t >= x[n - 1]) return y[n - 1];
        int lo = 0, hi = n - 1;
        while (hi - lo > 1) { int m = (lo + hi) / 2; if (x[m] <= t) lo = m; else hi = m; }
        double h = x[lo + 1] - x[lo], u = (t - x[lo]) / Math.Max(1e-12, h), u2 = u * u, u3 = u2 * u;
        return y[lo] * (2 * u3 - 3 * u2 + 1) + d[lo] * h * (u3 - 2 * u2 + u) + y[lo + 1] * (-2 * u3 + 3 * u2) + d[lo + 1] * h * (u3 - u2);
    }
}
