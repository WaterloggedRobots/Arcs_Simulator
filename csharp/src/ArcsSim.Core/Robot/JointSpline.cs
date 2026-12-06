namespace ArcsSim.Robot;

/// <summary>Joint resampling (port of joint_spline.py): a natural cubic per moving stretch, holds kept flat.</summary>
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
        var coef = new Dictionary<int, double[][]>(); // run start -> per joint second derivatives
        foreach (var (a, b) in runs)
        {
            var m2 = new double[dof][];
            for (int k = 0; k < dof; k++) m2[k] = Natural(t, q, a, b, k);
            coef[a] = m2;
        }
        var o = new List<double[]>(outT.Count); int j = 0;
        foreach (var tt in outT)
        {
            while (j + 1 < n && t[j + 1] < tt) j++;
            if (j + 1 >= n) { o.Add((double[])q[^1].Clone()); continue; }
            var run = runs.FirstOrDefault(r => j >= r.a && j + 1 <= r.b);
            double h = t[j + 1] - t[j];
            if (h < 1e-9 || (run.a == 0 && run.b == 0 && !coef.ContainsKey(0)) || !coef.TryGetValue(run.a, out var m))
            { o.Add((double[])q[j].Clone()); continue; }
            double A = (t[j + 1] - tt) / h, B = 1 - A;
            var row = new double[dof];
            for (int k = 0; k < dof; k++)
            {
                double M0 = m[k][j - run.a], M1 = m[k][j + 1 - run.a];
                row[k] = A * q[j][k] + B * q[j + 1][k] + ((A * A * A - A) * M0 + (B * B * B - B) * M1) * h * h / 6.0;
            }
            o.Add(row);
        }
        return o;
    }

    static double[] Natural(IList<double> t, IList<double[]> q, int a, int b, int k)
    {
        int n = b - a + 1; var M = new double[n];
        if (n < 3) return M;
        var al = new double[n]; var l = new double[n]; var mu = new double[n]; var z = new double[n];
        l[0] = 1;
        for (int i = 1; i < n - 1; i++)
        {
            double h0 = t[a + i] - t[a + i - 1], h1 = t[a + i + 1] - t[a + i];
            if (h0 < 1e-9 || h1 < 1e-9) { l[i] = 1; continue; }
            al[i] = 3 / h1 * (q[a + i + 1][k] - q[a + i][k]) - 3 / h0 * (q[a + i][k] - q[a + i - 1][k]);
            l[i] = 2 * (t[a + i + 1] - t[a + i - 1]) - h0 * mu[i - 1];
            mu[i] = h1 / l[i];
            z[i] = (al[i] - h0 * z[i - 1]) / l[i];
        }
        var c = new double[n];
        for (int i = n - 2; i >= 1; i--) c[i] = z[i] - mu[i] * c[i + 1];
        for (int i = 0; i < n; i++) M[i] = 2 * c[i];  // second derivative = 2c
        return M;
    }
}
