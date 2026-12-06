using System.Numerics;

namespace ArcsSim.Desktop.Viewer;

/// <summary>Unit primitives for the scene (built once, drawn with a model matrix).</summary>
public static class Shapes
{
    public static MeshData Sphere(int seg = 20, int rings = 14)
    {
        var p = new List<Vector3>(); var n = new List<Vector3>();
        Vector3 S(int i, int j)
        {
            float th = MathF.PI * j / rings, ph = 2 * MathF.PI * i / seg;
            return new Vector3(MathF.Sin(th) * MathF.Cos(ph), MathF.Sin(th) * MathF.Sin(ph), MathF.Cos(th));
        }
        for (int j = 0; j < rings; j++)
            for (int i = 0; i < seg; i++)
            {
                var a = S(i, j); var b = S(i + 1, j); var c = S(i + 1, j + 1); var d = S(i, j + 1);
                p.AddRange(new[] { a, d, c, a, c, b }); n.AddRange(new[] { a, d, c, a, c, b });
            }
        return MeshData.FromTriangles(p, n);
    }

    /// <summary>Box of size 1 centred on the origin.</summary>
    public static MeshData Box()
    {
        var p = new List<Vector3>();
        void Face(Vector3 c, Vector3 u, Vector3 v)
        {
            var a = c - u - v; var b = c + u - v; var cc = c + u + v; var d = c - u + v;
            p.AddRange(new[] { a, b, cc, a, cc, d });
        }
        float h = 0.5f;
        Face(new(h, 0, 0), new(0, h, 0), new(0, 0, h)); Face(new(-h, 0, 0), new(0, 0, h), new(0, h, 0));
        Face(new(0, h, 0), new(0, 0, h), new(h, 0, 0)); Face(new(0, -h, 0), new(h, 0, 0), new(0, 0, h));
        Face(new(0, 0, h), new(h, 0, 0), new(0, h, 0)); Face(new(0, 0, -h), new(0, h, 0), new(h, 0, 0));
        return MeshData.FromTriangles(p);
    }

    /// <summary>Cylinder radius 1 from z = 0 to z = 1 (or a cone when top = 0).</summary>
    public static MeshData Cylinder(int seg = 20, float top = 1)
    {
        var p = new List<Vector3>(); var n = new List<Vector3>();
        for (int i = 0; i < seg; i++)
        {
            float a0 = 2 * MathF.PI * i / seg, a1 = 2 * MathF.PI * (i + 1) / seg;
            var c0 = new Vector3(MathF.Cos(a0), MathF.Sin(a0), 0); var c1 = new Vector3(MathF.Cos(a1), MathF.Sin(a1), 0);
            var t0 = c0 * top + Vector3.UnitZ; var t1 = c1 * top + Vector3.UnitZ;
            var n0 = Vector3.Normalize(c0 + Vector3.UnitZ * (1 - top)); var n1 = Vector3.Normalize(c1 + Vector3.UnitZ * (1 - top));
            p.AddRange(new[] { c0, c1, t1, c0, t1, t0 }); n.AddRange(new[] { n0, n1, n1, n0, n1, n0 });
            p.AddRange(new[] { Vector3.Zero, c1, c0 }); n.AddRange(new[] { -Vector3.UnitZ, -Vector3.UnitZ, -Vector3.UnitZ });
            if (top > 0) { p.AddRange(new[] { Vector3.UnitZ, t0, t1 }); n.AddRange(new[] { Vector3.UnitZ, Vector3.UnitZ, Vector3.UnitZ }); }
        }
        return MeshData.FromTriangles(p, n);
    }

    public static MeshData Octahedron()
    {
        var v = new[] { Vector3.UnitX, -Vector3.UnitX, Vector3.UnitY, -Vector3.UnitY, Vector3.UnitZ, -Vector3.UnitZ };
        var p = new List<Vector3>();
        foreach (var z in new[] { 4, 5 })
            foreach (var (a, b) in new[] { (0, 2), (2, 1), (1, 3), (3, 0) })
                if (z == 4) p.AddRange(new[] { v[a], v[b], v[z] }); else p.AddRange(new[] { v[b], v[a], v[z] });
        return MeshData.FromTriangles(p);
    }

    /// <summary>Torus in the xy plane, major radius 1.</summary>
    public static MeshData Torus(float minor = 0.03f, int seg = 64, int tube = 8)
    {
        var p = new List<Vector3>(); var n = new List<Vector3>();
        (Vector3 pos, Vector3 nrm) T(int i, int j)
        {
            float u = 2 * MathF.PI * i / seg, v = 2 * MathF.PI * j / tube;
            var c = new Vector3(MathF.Cos(u), MathF.Sin(u), 0);
            var nn = c * MathF.Cos(v) + Vector3.UnitZ * MathF.Sin(v);
            return (c + nn * minor, nn);
        }
        for (int i = 0; i < seg; i++)
            for (int j = 0; j < tube; j++)
            {
                var a = T(i, j); var b = T(i + 1, j); var c = T(i + 1, j + 1); var d = T(i, j + 1);
                p.AddRange(new[] { a.pos, b.pos, c.pos, a.pos, c.pos, d.pos }); n.AddRange(new[] { a.nrm, b.nrm, c.nrm, a.nrm, c.nrm, d.nrm });
            }
        return MeshData.FromTriangles(p, n);
    }
}
