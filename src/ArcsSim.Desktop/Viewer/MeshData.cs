using System.Collections.Concurrent;
using System.Globalization;
using System.Numerics;
using System.Xml.Linq;
using ArcsSim;

namespace ArcsSim.Desktop.Viewer;

/// <summary>Triangles on the CPU: interleaved position + normal (6 floats a vertex), for upload and ray picks.</summary>
public sealed class MeshData
{
    public float[] Verts;            // x y z nx ny nz, 3 vertices a triangle
    public Vector3 Min, Max;
    /// <summary>The file's own material colours (Collada), one sub-mesh per colour; null when it has none.</summary>
    public List<(MeshData mesh, Vector4 rgba)> Parts;
    public int VertexCount => Verts.Length / 6;

    public MeshData(float[] verts) { Verts = verts; Bounds(); }

    void Bounds()
    {
        Min = new Vector3(float.MaxValue); Max = new Vector3(float.MinValue);
        for (int i = 0; i < Verts.Length; i += 6)
        {
            var p = new Vector3(Verts[i], Verts[i + 1], Verts[i + 2]);
            Min = Vector3.Min(Min, p); Max = Vector3.Max(Max, p);
        }
        if (Verts.Length == 0) Min = Max = Vector3.Zero;
    }

    /// <summary>Nearest hit distance of a ray (in the mesh's own frame) or null.</summary>
    public float? Raycast(Vector3 o, Vector3 d)
    {
        if (!RayBox(o, d, Min, Max)) return null;
        float best = float.MaxValue;
        for (int i = 0; i + 17 < Verts.Length; i += 18)
        {
            var a = new Vector3(Verts[i], Verts[i + 1], Verts[i + 2]);
            var b = new Vector3(Verts[i + 6], Verts[i + 7], Verts[i + 8]);
            var c = new Vector3(Verts[i + 12], Verts[i + 13], Verts[i + 14]);
            if (RayTri(o, d, a, b, c) is float t && t < best) best = t;
        }
        return best < float.MaxValue ? best : null;
    }

    public static bool RayBox(Vector3 o, Vector3 d, Vector3 mn, Vector3 mx)
    {
        float t0 = 0, t1 = float.MaxValue;
        for (int k = 0; k < 3; k++)
        {
            float ok = k == 0 ? o.X : k == 1 ? o.Y : o.Z, dk = k == 0 ? d.X : k == 1 ? d.Y : d.Z;
            float lo = k == 0 ? mn.X : k == 1 ? mn.Y : mn.Z, hi = k == 0 ? mx.X : k == 1 ? mx.Y : mx.Z;
            if (Math.Abs(dk) < 1e-12f) { if (ok < lo || ok > hi) return false; continue; }
            float a = (lo - ok) / dk, b = (hi - ok) / dk;
            if (a > b) (a, b) = (b, a);
            t0 = Math.Max(t0, a); t1 = Math.Min(t1, b);
            if (t0 > t1) return false;
        }
        return true;
    }

    public static float? RayTri(Vector3 o, Vector3 d, Vector3 a, Vector3 b, Vector3 c)
    {
        var e1 = b - a; var e2 = c - a;
        var p = Vector3.Cross(d, e2);
        float det = Vector3.Dot(e1, p);
        if (Math.Abs(det) < 1e-12f) return null;
        float inv = 1 / det;
        var s = o - a;
        float u = Vector3.Dot(s, p) * inv; if (u < 0 || u > 1) return null;
        var q = Vector3.Cross(s, e1);
        float v = Vector3.Dot(d, q) * inv; if (v < 0 || u + v > 1) return null;
        float t = Vector3.Dot(e2, q) * inv;
        return t > 1e-6f ? t : null;
    }

    public static MeshData FromTriangles(List<Vector3> pos, List<Vector3> nrm = null)
    {
        var v = new float[pos.Count * 6];
        for (int i = 0; i + 2 < pos.Count; i += 3)
        {
            var fn = Vector3.Cross(pos[i + 1] - pos[i], pos[i + 2] - pos[i]);
            fn = fn.LengthSquared() > 1e-20f ? Vector3.Normalize(fn) : Vector3.UnitZ;
            for (int k = 0; k < 3; k++)
            {
                var p = pos[i + k];
                var n = nrm != null && nrm.Count > i + k && nrm[i + k].LengthSquared() > 1e-12f ? Vector3.Normalize(nrm[i + k]) : fn;
                int o = (i + k) * 6;
                v[o] = p.X; v[o + 1] = p.Y; v[o + 2] = p.Z; v[o + 3] = n.X; v[o + 4] = n.Y; v[o + 5] = n.Z;
            }
        }
        return new MeshData(v);
    }
}

/// <summary>Loads robot / user meshes (Collada .dae, .stl) off the UI thread and caches them by path.</summary>
public static class MeshLoader
{
    static readonly ConcurrentDictionary<string, Task<MeshData>> _cache = new();

    public static Task<MeshData> Load(string path) =>
        _cache.GetOrAdd(path ?? "", p => Task.Run(() =>
        {
            try
            {
                if (!File.Exists(p)) { Log.Info("mesh not found: " + p); return null; }
                var ext = System.IO.Path.GetExtension(p).ToLowerInvariant();
                return ext == ".dae" ? LoadDae(p) : ext == ".stl" ? LoadStl(p) : LoadAny(p);
            }
            catch (Exception e) { Log.Error("mesh " + p, e); return null; }
        }));

    static readonly ConcurrentDictionary<string, Task<MeshData>> _userCache = new();

    /// <summary>An imported object's mesh (simulatorview._load_mesh_arrays / _fit_import_mesh): found in
    /// user_files/meshes when the saved path moved, centred, and mm-scale CAD (over 2 m across) brought to 0.25 m.</summary>
    public static Task<MeshData> LoadUser(string path) =>
        _userCache.GetOrAdd(path ?? "", p => Task.Run(async () =>
        {
            var f = p;
            if (!File.Exists(f)) { var alt = System.IO.Path.Combine(AppPaths.MeshesDir, System.IO.Path.GetFileName(p)); if (File.Exists(alt)) f = alt; }
            var m = await Load(f);
            if (m == null || m.Verts.Length == 0) return m;
            var c = (m.Min + m.Max) * 0.5f; var ext = m.Max - m.Min;
            float span = Math.Max(ext.X, Math.Max(ext.Y, ext.Z));
            float k = span > 2f ? 0.25f / span : 1f;
            var v = (float[])m.Verts.Clone();
            for (int i = 0; i < v.Length; i += 6) { v[i] = (v[i] - c.X) * k; v[i + 1] = (v[i + 1] - c.Y) * k; v[i + 2] = (v[i + 2] - c.Z) * k; }
            return new MeshData(v);
        }));

    /// <summary>A URDF "package://..." (or relative) mesh name as a file on disk.</summary>
    public static string ResolveRobotMesh(string mesh)
    {
        if (string.IsNullOrEmpty(mesh)) return null;
        const string pkg = "package://";
        var rel = mesh.StartsWith(pkg) ? mesh[pkg.Length..] : "aubo_description/" + mesh.TrimStart('/');
        return System.IO.Path.Combine(AppPaths.RobotDescriptionDir, rel.Replace('/', System.IO.Path.DirectorySeparatorChar));
    }

    /// <summary>FBX, OBJ, glTF, PLY... through Assimp (ArcsSim.MathUtil.MeshFile), flat-shaded.</summary>
    public static MeshData LoadAny(string path)
    {
        var tri = ArcsSim.MathUtil.MeshFile.Triangles(path);
        if (tri.Count < 3) return null;
        return MeshData.FromTriangles(tri.Select(v => new Vector3((float)v.X, (float)v.Y, (float)v.Z)).ToList());
    }

    // ------------------------------------------------------------------ STL
    public static MeshData LoadStl(string path)
    {
        var bytes = File.ReadAllBytes(path);
        var pos = new List<Vector3>();
        bool binary = bytes.Length >= 84 && 84 + BitConverter.ToUInt32(bytes, 80) * 50L == bytes.Length;
        if (binary)
        {
            uint n = BitConverter.ToUInt32(bytes, 80);
            for (int i = 0; i < n; i++)
            {
                int o = 84 + i * 50 + 12;
                for (int k = 0; k < 3; k++, o += 12)
                    pos.Add(new Vector3(BitConverter.ToSingle(bytes, o), BitConverter.ToSingle(bytes, o + 4), BitConverter.ToSingle(bytes, o + 8)));
            }
        }
        else
        {
            foreach (var line in System.Text.Encoding.ASCII.GetString(bytes).Split('\n'))
            {
                var t = line.Trim();
                if (!t.StartsWith("vertex")) continue;
                var f = t.Split((char[])null, StringSplitOptions.RemoveEmptyEntries);
                pos.Add(new Vector3(F(f[1]), F(f[2]), F(f[3])));
            }
        }
        return MeshData.FromTriangles(pos);
    }

    static float F(string s) => float.Parse(s, NumberStyles.Float, CultureInfo.InvariantCulture);

    // ------------------------------------------------------------------ Collada
    /// <summary>
    /// Enough of Collada 1.4 for the AUBO meshes: geometry triangles / polylist (positions,
    /// normals), placed by the visual scene's node matrices and the unit scale. Material diffuse
    /// colours go into <see cref="MeshData.Parts"/> (the Real arm is drawn in them, as Viser did).
    /// </summary>
    public static MeshData LoadDae(string path)
    {
        var doc = XDocument.Load(path);
        var root = doc.Root;
        XNamespace ns = root.Name.Namespace;
        float unit = 1;
        var u = root.Element(ns + "asset")?.Element(ns + "unit")?.Attribute("meter")?.Value;
        if (u != null) unit = F(u);

        // material id -> diffuse colour
        var fx = new Dictionary<string, Vector4>();
        foreach (var e in root.Descendants(ns + "effect"))
        {
            var c = e.Descendants(ns + "diffuse").FirstOrDefault()?.Element(ns + "color")?.Value;
            var f = c != null ? Floats(c) : null;
            if (f != null && f.Length >= 3) fx[(string)e.Attribute("id") ?? ""] = new Vector4(f[0], f[1], f[2], 1);
        }
        var mats = new Dictionary<string, Vector4>();
        foreach (var m in root.Descendants(ns + "material"))
            if (fx.TryGetValue(Ref2(m.Element(ns + "instance_effect")?.Attribute("url")) ?? "", out var col)) mats[(string)m.Attribute("id") ?? ""] = col;
        var geoms = new Dictionary<string, (List<Vector3> p, List<Vector3> n, List<string> m)>();
        foreach (var g in root.Descendants(ns + "geometry"))
        {
            var mesh = g.Element(ns + "mesh"); if (mesh == null) continue;
            var sources = mesh.Elements(ns + "source").ToDictionary(s => (string)s.Attribute("id") ?? "", s => Floats(s.Element(ns + "float_array")?.Value));
            var verts = mesh.Element(ns + "vertices");
            string vertId = (string)verts?.Attribute("id");
            string posSrc = Ref(verts?.Elements(ns + "input").FirstOrDefault(i => (string)i.Attribute("semantic") == "POSITION"));
            string vNrmSrc = Ref(verts?.Elements(ns + "input").FirstOrDefault(i => (string)i.Attribute("semantic") == "NORMAL"));
            var P = new List<Vector3>(); var N = new List<Vector3>(); var M = new List<string>();
            foreach (var prim in mesh.Elements().Where(e => e.Name.LocalName is "triangles" or "polylist"))
            {
                var inputs = prim.Elements(ns + "input").ToList();
                int stride = inputs.Count == 0 ? 1 : inputs.Max(i => (int?)i.Attribute("offset") ?? 0) + 1;
                var vin = inputs.FirstOrDefault(i => (string)i.Attribute("semantic") == "VERTEX");
                var nin = inputs.FirstOrDefault(i => (string)i.Attribute("semantic") == "NORMAL");
                int vOff = (int?)vin?.Attribute("offset") ?? 0;
                int nOff = (int?)nin?.Attribute("offset") ?? -1;
                string nSrc = nin != null ? Ref(nin) : vNrmSrc;
                if (nin == null && vNrmSrc != null) nOff = vOff;
                if (!sources.TryGetValue(posSrc ?? "", out var pa) || pa == null) continue;
                sources.TryGetValue(nSrc ?? "", out var na);
                var idx = Ints(prim.Element(ns + "p")?.Value);
                var vcount = prim.Name.LocalName == "polylist" ? Ints(prim.Element(ns + "vcount")?.Value) : null;
                string sym = (string)prim.Attribute("material") ?? "";
                void Emit(int corner)
                {
                    M.Add(sym);
                    int pi = idx[corner * stride + vOff];
                    P.Add(new Vector3(pa[pi * 3], pa[pi * 3 + 1], pa[pi * 3 + 2]));
                    if (na != null && nOff >= 0) { int ni = idx[corner * stride + nOff]; N.Add(ni * 3 + 2 < na.Length ? new Vector3(na[ni * 3], na[ni * 3 + 1], na[ni * 3 + 2]) : Vector3.Zero); }
                    else N.Add(Vector3.Zero);
                }
                if (vcount == null)
                {
                    int corners = idx.Length / stride;
                    for (int c = 0; c + 2 < corners; c += 3) { Emit(c); Emit(c + 1); Emit(c + 2); }
                }
                else
                {
                    int c0 = 0;
                    foreach (var vc in vcount)
                    {
                        for (int k = 1; k + 1 < vc; k++) { Emit(c0); Emit(c0 + k); Emit(c0 + k + 1); }   // fan
                        c0 += vc;
                    }
                }
            }
            geoms[(string)g.Attribute("id") ?? ""] = (P, N, M);
        }

        var outP = new List<Vector3>(); var outN = new List<Vector3>(); var outC = new List<Vector4?>();
        var scene = root.Element(ns + "library_visual_scenes")?.Elements(ns + "visual_scene").FirstOrDefault();
        void Walk(XElement node, Matrix4x4 parent)
        {
            var m = LocalMatrix(node, ns) * parent;
            foreach (var ig in node.Elements(ns + "instance_geometry"))
            {
                var id = ((string)ig.Attribute("url") ?? "").TrimStart('#');
                if (!geoms.TryGetValue(id, out var g)) continue;
                Matrix4x4.Invert(m, out var inv); var nm = Matrix4x4.Transpose(inv);
                // material symbol -> material id (bind_material), else the symbol is the id
                var bind = ig.Descendants(ns + "instance_material").ToDictionary(im => (string)im.Attribute("symbol") ?? "", im => Ref2(im.Attribute("target")) ?? "");
                for (int i = 0; i < g.p.Count; i++)
                {
                    outP.Add(Vector3.Transform(g.p[i], m) * unit);
                    outN.Add(Vector3.TransformNormal(g.n[i], nm));
                    var sym = g.m[i];
                    outC.Add(mats.TryGetValue(bind.TryGetValue(sym, out var mid) ? mid : sym, out var col) ? col : null);
                }
            }
            foreach (var c in node.Elements(ns + "node")) Walk(c, m);
        }
        if (scene != null) foreach (var n in scene.Elements(ns + "node")) Walk(n, Matrix4x4.Identity);
        else foreach (var g in geoms.Values) { outP.AddRange(g.p.Select(p => p * unit)); outN.AddRange(g.n); outC.AddRange(g.m.Select(sym => mats.TryGetValue(sym, out var col) ? (Vector4?)col : null)); }
        var whole = MeshData.FromTriangles(outP, outN);
        if (outC.Any(c => c != null))
        {
            whole.Parts = new();
            foreach (var grp in Enumerable.Range(0, outP.Count / 3).GroupBy(t => outC[t * 3] ?? new Vector4(0.85f, 0.85f, 0.85f, 1)))
            {
                var pp = new List<Vector3>(); var nn = new List<Vector3>();
                foreach (var t in grp) for (int k = 0; k < 3; k++) { pp.Add(outP[t * 3 + k]); nn.Add(outN[t * 3 + k]); }
                whole.Parts.Add((MeshData.FromTriangles(pp, nn), grp.Key));
            }
        }
        return whole;
    }

    static string Ref2(XAttribute a) => ((string)a)?.TrimStart('#');
    static string Ref(XElement input) => ((string)input?.Attribute("source"))?.TrimStart('#');

    /// <summary>A node's transform in System.Numerics row-vector form (v * M).</summary>
    static Matrix4x4 LocalMatrix(XElement node, XNamespace ns)
    {
        var m = Matrix4x4.Identity;
        foreach (var e in node.Elements())
        {
            var f = e.Name.LocalName switch { "matrix" or "translate" or "rotate" or "scale" => Floats(e.Value), _ => null };
            if (f == null) continue;
            Matrix4x4 t = e.Name.LocalName switch
            {
                // Collada matrices are row-major column-vector: transpose for v * M
                "matrix" when f.Length >= 16 => Matrix4x4.Transpose(new Matrix4x4(f[0], f[1], f[2], f[3], f[4], f[5], f[6], f[7], f[8], f[9], f[10], f[11], f[12], f[13], f[14], f[15])),
                "translate" when f.Length >= 3 => Matrix4x4.CreateTranslation(f[0], f[1], f[2]),
                "rotate" when f.Length >= 4 => Matrix4x4.CreateFromAxisAngle(Vector3.Normalize(new Vector3(f[0], f[1], f[2])), f[3] * MathF.PI / 180f),
                "scale" when f.Length >= 3 => Matrix4x4.CreateScale(f[0], f[1], f[2]),
                _ => Matrix4x4.Identity,
            };
            m = t * m;   // later transforms apply first
        }
        return m;
    }

    static float[] Floats(string s)
    {
        if (s == null) return null;
        var parts = s.Split((char[])null, StringSplitOptions.RemoveEmptyEntries);
        var r = new float[parts.Length];
        for (int i = 0; i < parts.Length; i++) r[i] = F(parts[i]);
        return r;
    }

    static int[] Ints(string s)
    {
        if (s == null) return Array.Empty<int>();
        var parts = s.Split((char[])null, StringSplitOptions.RemoveEmptyEntries);
        var r = new int[parts.Length];
        for (int i = 0; i < parts.Length; i++) r[i] = int.Parse(parts[i], CultureInfo.InvariantCulture);
        return r;
    }
}
