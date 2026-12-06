using System.Globalization;
using System.Xml.Linq;
using ArcsSim.MathUtil;

namespace ArcsSim.Robot;

public sealed class UrdfVisual
{
    public string Mesh;          // "package://aubo_description/meshes/..." as written
    public Pose Origin = Pose.Identity;
    public double[] Scale = { 1, 1, 1 };
    public double[] Rgba = { 1, 1, 1, 1 };
}

public sealed class UrdfLink
{
    public string Name;
    public List<UrdfVisual> Visuals = new();
    public List<UrdfVisual> Collisions = new();   // <collision> meshes (the robot collider's hulls)
}

public sealed class UrdfJoint
{
    public string Name, Type, Parent, Child;
    public Pose Origin = Pose.Identity;
    public Vec3 Axis = Vec3.UnitZ;
    public double Lower = -Math.PI, Upper = Math.PI, Velocity;
    public bool Moving => Type == "revolute" || Type == "continuous" || Type == "prismatic";
}

/// <summary>A URDF file read into links / joints (what skrobot gave the Python app).</summary>
public sealed class Urdf
{
    public string Name, Path;
    public Dictionary<string, UrdfLink> Links = new();
    public List<UrdfJoint> Joints = new();
    public string Root;

    static double D(string s) => double.Parse(s, CultureInfo.InvariantCulture);
    static double[] Arr(string s, int n, double def = 0)
    {
        var o = Enumerable.Repeat(def, n).ToArray();
        if (string.IsNullOrWhiteSpace(s)) return o;
        var parts = s.Split(new[] { ' ', '\t', '\n', ',' }, StringSplitOptions.RemoveEmptyEntries);
        for (int i = 0; i < Math.Min(n, parts.Length); i++) o[i] = D(parts[i]);
        return o;
    }

    static Pose Origin(XElement e)
    {
        if (e == null) return Pose.Identity;
        var xyz = Arr((string)e.Attribute("xyz"), 3);
        var rpy = Arr((string)e.Attribute("rpy"), 3);
        // URDF rpy: fixed axes X, Y, Z = Rz * Ry * Rx, same as AUBO's rx, ry, rz.
        return new Pose(new Vec3(xyz[0], xyz[1], xyz[2]), Quat.FromRpy(rpy[0], rpy[1], rpy[2]));
    }

    public static Urdf Load(string path)
    {
        var doc = XDocument.Load(path);
        var robot = doc.Root;
        var u = new Urdf { Name = (string)robot.Attribute("name"), Path = path };
        var materials = new Dictionary<string, double[]>();
        foreach (var m in robot.Elements("material"))
        {
            var c = m.Element("color");
            if (c != null) materials[(string)m.Attribute("name") ?? ""] = Arr((string)c.Attribute("rgba"), 4, 1);
        }
        foreach (var le in robot.Elements("link"))
        {
            var link = new UrdfLink { Name = (string)le.Attribute("name") };
            foreach (var ve in le.Elements("visual"))
            {
                var mesh = ve.Element("geometry")?.Element("mesh");
                if (mesh == null) continue;
                var v = new UrdfVisual { Mesh = (string)mesh.Attribute("filename"), Origin = Origin(ve.Element("origin")) };
                if (mesh.Attribute("scale") != null) v.Scale = Arr((string)mesh.Attribute("scale"), 3, 1);
                var mat = ve.Element("material");
                var col = mat?.Element("color");
                if (col != null) v.Rgba = Arr((string)col.Attribute("rgba"), 4, 1);
                else if (mat != null && materials.TryGetValue((string)mat.Attribute("name") ?? "", out var rgba)) v.Rgba = rgba;
                link.Visuals.Add(v);
            }
            foreach (var ce in le.Elements("collision"))
            {
                var mesh = ce.Element("geometry")?.Element("mesh");
                if (mesh == null) continue;
                var v = new UrdfVisual { Mesh = (string)mesh.Attribute("filename"), Origin = Origin(ce.Element("origin")) };
                if (mesh.Attribute("scale") != null) v.Scale = Arr((string)mesh.Attribute("scale"), 3, 1);
                link.Collisions.Add(v);
            }
            u.Links[link.Name] = link;
        }
        foreach (var je in robot.Elements("joint"))
        {
            var j = new UrdfJoint
            {
                Name = (string)je.Attribute("name"),
                Type = (string)je.Attribute("type"),
                Parent = (string)je.Element("parent")?.Attribute("link"),
                Child = (string)je.Element("child")?.Attribute("link"),
                Origin = Origin(je.Element("origin")),
            };
            var ax = je.Element("axis");
            if (ax != null) { var a = Arr((string)ax.Attribute("xyz"), 3); j.Axis = new Vec3(a[0], a[1], a[2]).Normalized(); }
            var lim = je.Element("limit");
            if (lim != null)
            {
                if (lim.Attribute("lower") != null) j.Lower = D((string)lim.Attribute("lower"));
                if (lim.Attribute("upper") != null) j.Upper = D((string)lim.Attribute("upper"));
                if (lim.Attribute("velocity") != null) j.Velocity = D((string)lim.Attribute("velocity"));
            }
            if (j.Type == "continuous") { j.Lower = -4 * Math.PI; j.Upper = 4 * Math.PI; }
            u.Joints.Add(j);
        }
        var children = u.Joints.Select(j => j.Child).ToHashSet();
        u.Root = u.Links.Keys.FirstOrDefault(n => !children.Contains(n)) ?? u.Links.Keys.First();
        return u;
    }

    /// <summary>Joints from the root to `tip`, in order.</summary>
    public List<UrdfJoint> ChainTo(string tip)
    {
        var chain = new List<UrdfJoint>();
        var cur = tip;
        while (cur != Root)
        {
            var j = Joints.FirstOrDefault(x => x.Child == cur);
            if (j == null) break;
            chain.Insert(0, j);
            cur = j.Parent;
        }
        return chain;
    }
}
