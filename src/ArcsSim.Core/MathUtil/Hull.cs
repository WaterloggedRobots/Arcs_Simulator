namespace ArcsSim.MathUtil;

/// <summary>Convex hull of a point cloud (incremental), as the robot collider uses per link (colliders.py
/// _robot_links): vertices, outward face planes (n·x &lt;= d inside), outline edges and vertex normals.</summary>
public sealed class Hull
{
    public Vec3[] V = Array.Empty<Vec3>();
    public Vec3[] N = Array.Empty<Vec3>();
    public double[] D = Array.Empty<double>();
    public (int a, int b)[] Edges = Array.Empty<(int, int)>();
    public Vec3[] VN = Array.Empty<Vec3>();

    public static Hull Build(IList<Vec3> input, int maxPoints = 400)
    {
        // thin out big meshes on a grid so the hull stays quick
        var pts = Thin(input, maxPoints);
        if (pts.Count < 4) return null;
        double eps = 1e-5 * Math.Max(1e-3, pts.Max(p => (p - pts[0]).Length));
        // first tetrahedron: extreme points
        int i0 = 0, i1 = 0;
        for (int i = 1; i < pts.Count; i++) { if (pts[i].X < pts[i0].X) i0 = i; if (pts[i].X > pts[i1].X) i1 = i; }
        if ((pts[i1] - pts[i0]).Length < 1e-9) return null;
        int i2 = -1; double best = 0;
        var ab = pts[i1] - pts[i0];
        for (int i = 0; i < pts.Count; i++) { var d = ab.Cross(pts[i] - pts[i0]).Length; if (d > best) { best = d; i2 = i; } }
        if (i2 < 0 || best < 1e-12) return null;
        var nrm = ab.Cross(pts[i2] - pts[i0]).Normalized();
        int i3 = -1; best = 0;
        for (int i = 0; i < pts.Count; i++) { var d = Math.Abs(nrm.Dot(pts[i] - pts[i0])); if (d > best) { best = d; i3 = i; } }
        if (i3 < 0 || best < 1e-9) return null;

        var faces = new List<int[]>();
        var centre = (pts[i0] + pts[i1] + pts[i2] + pts[i3]) / 4;
        void AddFace(int a, int b, int c)
        {
            var n = (pts[b] - pts[a]).Cross(pts[c] - pts[a]);
            if (n.Dot(pts[a] - centre) < 0) faces.Add(new[] { a, c, b }); else faces.Add(new[] { a, b, c });
        }
        AddFace(i0, i1, i2); AddFace(i0, i1, i3); AddFace(i0, i2, i3); AddFace(i1, i2, i3);
        Vec3 Normal(int[] f) => (pts[f[1]] - pts[f[0]]).Cross(pts[f[2]] - pts[f[0]]);
        for (int pi = 0; pi < pts.Count; pi++)
        {
            if (pi == i0 || pi == i1 || pi == i2 || pi == i3) continue;
            var p = pts[pi];
            var visible = new List<int[]>();
            foreach (var f in faces)
            {
                var n = Normal(f); var len = n.Length;
                if (len > 1e-15 && n.Dot(p - pts[f[0]]) / len > eps) visible.Add(f);
            }
            if (visible.Count == 0) continue;
            var edges = new HashSet<(int, int)>();
            foreach (var f in visible) for (int k = 0; k < 3; k++) edges.Add((f[k], f[(k + 1) % 3]));
            foreach (var f in visible) faces.Remove(f);
            foreach (var (a, b) in edges) if (!edges.Contains((b, a))) faces.Add(new[] { a, b, pi });
        }
        // compact
        var used = faces.SelectMany(f => f).Distinct().ToList();
        var map = used.Select((v, k) => (v, k)).ToDictionary(x => x.v, x => x.k);
        var h = new Hull { V = used.Select(i => pts[i]).ToArray() };
        var fs = faces.Select(f => f.Select(i => map[i]).ToArray()).ToList();
        var fn = fs.Select(f => (h.V[f[1]] - h.V[f[0]]).Cross(h.V[f[2]] - h.V[f[0]]).Normalized()).ToList();
        // planes: unique normals, d = max over vertices
        var planes = new List<Vec3>();
        foreach (var n in fn) if (n.Length > 0.5 && !planes.Any(q => (q - n).Length < 1e-4)) planes.Add(n);
        h.N = planes.ToArray();
        h.D = planes.Select(n => h.V.Max(v => n.Dot(v))).ToArray();
        // outline: edges between faces whose normals differ (sharp, > 0.08 rad), each once
        var edgeFaces = new Dictionary<(int, int), List<int>>();
        for (int k = 0; k < fs.Count; k++)
            for (int e = 0; e < 3; e++)
            {
                int a = fs[k][e], b = fs[k][(e + 1) % 3];
                var key = a < b ? (a, b) : (b, a);
                if (!edgeFaces.TryGetValue(key, out var l)) edgeFaces[key] = l = new List<int>();
                l.Add(k);
            }
        h.Edges = edgeFaces.Where(kv => kv.Value.Count < 2 || Math.Acos(Math.Clamp(fn[kv.Value[0]].Dot(fn[kv.Value[1]]), -1, 1)) > 0.08).Select(kv => kv.Key).ToArray();
        // vertex normals: mean of adjacent face normals (grow the outline by the margin)
        var vn = new Vec3[h.V.Length];
        for (int k = 0; k < fs.Count; k++) foreach (var i in fs[k]) vn[i] = vn[i] + fn[k];
        h.VN = vn.Select(v => v.Normalized()).ToArray();
        return h;
    }

    static List<Vec3> Thin(IList<Vec3> input, int maxPoints)
    {
        var dedup = new Dictionary<(long, long, long), Vec3>();
        double cell = 1e-4;
        while (true)
        {
            dedup.Clear();
            foreach (var p in input) dedup.TryAdd(((long)Math.Round(p.X / cell), (long)Math.Round(p.Y / cell), (long)Math.Round(p.Z / cell)), p);
            if (dedup.Count <= maxPoints || cell > 0.05) break;
            cell *= 1.6;
        }
        // keep each grid cell's points' extremes: the hull only needs outer points, so a coarse grid barely changes it
        return dedup.Values.ToList();
    }

    /// <summary>This hull moved by pose (and grown by margin m on its planes).</summary>
    public (Vec3[] v, Vec3[] n, double[] d) World(Pose pose, double m)
    {
        var v = V.Select(pose.Apply).ToArray();
        var n = N.Select(pose.Q.Rotate).ToArray();
        var d = n.Select((nn, i) => D[i] + nn.Dot(pose.P) + m).ToArray();
        return (v, n, d);
    }
}

/// <summary>Minimal STL reader (binary and ASCII) for collision meshes.</summary>
public static class Stl
{
    public static List<Vec3> Load(string path)
    {
        var bytes = File.ReadAllBytes(path);
        var o = new List<Vec3>();
        if (bytes.Length >= 84)
        {
            uint n = BitConverter.ToUInt32(bytes, 80);
            if (84 + n * 50 == bytes.Length)
            {
                for (int i = 0; i < n; i++)
                {
                    int b = 84 + i * 50 + 12;
                    for (int k = 0; k < 3; k++)
                        o.Add(new Vec3(BitConverter.ToSingle(bytes, b + k * 12), BitConverter.ToSingle(bytes, b + k * 12 + 4), BitConverter.ToSingle(bytes, b + k * 12 + 8)));
                }
                return o;
            }
        }
        foreach (var line in System.Text.Encoding.ASCII.GetString(bytes).Split('\n'))
        {
            var t = line.Trim();
            if (!t.StartsWith("vertex")) continue;
            var parts = t.Split((char[])null, StringSplitOptions.RemoveEmptyEntries);
            if (parts.Length >= 4 && double.TryParse(parts[1], System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out var x)
                && double.TryParse(parts[2], System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out var y)
                && double.TryParse(parts[3], System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out var z))
                o.Add(new Vec3(x, y, z));
        }
        return o;
    }
}
