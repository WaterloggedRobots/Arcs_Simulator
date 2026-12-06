using System.Globalization;
using System.Numerics;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Input;
using Avalonia.Media;
using ArcsSim.Desktop.Viewer;

namespace ArcsSim.Desktop.Controls;

/// <summary>
/// The view cube in the 3D view's bottom-right corner: turns with the camera every frame
/// (read straight from the viewport's camera, so it can't fall behind it), and a click on a
/// face or corner sets the view. Faces: Front = +x, Right = +y, Top = +z.
/// </summary>
public sealed class ViewCube : Control
{
    public OrbitCamera Camera;
    public event Action<string> FacePicked;          // front / back / ...
    public event Action<Vector3> CornerPicked;

    static readonly (string name, Vector3 n, Vector3 u, Vector3 v)[] Faces =
    {
        ("Front", Vector3.UnitX, Vector3.UnitY, Vector3.UnitZ), ("Back", -Vector3.UnitX, -Vector3.UnitY, Vector3.UnitZ),
        ("Right", Vector3.UnitY, -Vector3.UnitX, Vector3.UnitZ), ("Left", -Vector3.UnitY, Vector3.UnitX, Vector3.UnitZ),
        ("Top", Vector3.UnitZ, Vector3.UnitY, -Vector3.UnitX), ("Bottom", -Vector3.UnitZ, Vector3.UnitY, Vector3.UnitX),
    };
    string _hover;

    public ViewCube() { Width = 150; Height = 150; Cursor = new Cursor(StandardCursorType.Hand); }

    const float Half = 26;   // px, half the cube's edge

    Vector3 ToScreen(Vector3 w, out float depth)
    {
        Camera.Basis(out var right, out var up, out var fwd);
        depth = Vector3.Dot(w, fwd);
        return new Vector3(Vector3.Dot(w, right), -Vector3.Dot(w, up), 0);
    }

    Point P(Vector3 w) { var s = ToScreen(w, out _); var c = Bounds.Center - Bounds.Position; return new Point(c.X + s.X, c.Y + s.Y); }

    IEnumerable<(string name, Point[] poly, float depth, Vector3 n)> FacePolys()
    {
        foreach (var f in Faces)
        {
            var c = f.n * Half; var u = f.u * Half; var v = f.v * Half;
            var pts = new[] { P(c - u - v), P(c + u - v), P(c + u + v), P(c - u + v) };
            ToScreen(f.n, out var d);
            yield return (f.name, pts, d, f.n);
        }
    }

    public override void Render(DrawingContext ctx)
    {
        if (Camera == null) return;
        var faces = FacePolys().OrderByDescending(f => f.depth).ToList();   // far first
        var tf = new Typeface("Inter, Segoe UI", FontStyle.Normal, FontWeight.SemiBold);
        // axes from the cube's back corner, behind the faces
        var origin = new Vector3(-Half, -Half, -Half);
        void Axis(Vector3 dir, IBrush b, string label)
        {
            var a = P(origin); var e = P(origin + dir * (2 * Half + 30));
            ctx.DrawLine(new Pen(b, 2), a, e);
            var tip = P(origin + dir * (2 * Half + 42));
            var ft = new FormattedText(label, CultureInfo.InvariantCulture, FlowDirection.LeftToRight, tf, 12, b);
            ctx.DrawText(ft, new Point(tip.X - ft.Width / 2, tip.Y - ft.Height / 2));
        }
        Axis(Vector3.UnitX, new SolidColorBrush(Color.FromRgb(0xe0, 0x50, 0x50)), "X");
        Axis(Vector3.UnitY, new SolidColorBrush(Color.FromRgb(0x50, 0xd0, 0x60)), "Y");
        Axis(Vector3.UnitZ, new SolidColorBrush(Color.FromRgb(0x5a, 0x9a, 0xff)), "Z");
        var edge = new Pen(new SolidColorBrush(Color.FromArgb(220, 0xd8, 0xd8, 0xde)), 1);
        foreach (var f in faces)
        {
            bool front = f.depth < 0;   // facing the camera
            var geo = new StreamGeometry();
            using (var g = geo.Open()) { g.BeginFigure(f.poly[0], true); for (int i = 1; i < 4; i++) g.LineTo(f.poly[i]); g.EndFigure(true); }
            byte a = front ? (byte)(_hover == f.name ? 235 : 200) : (byte)60;
            var fill = new SolidColorBrush(_hover == f.name && front ? Color.FromArgb(a, 0x3d, 0x6e, 0xbd) : Color.FromArgb(a, 0x3a, 0x3c, 0x44));
            ctx.DrawGeometry(fill, edge, geo);
            if (!front) continue;
            float facing = -f.depth;             // 1 = square on
            if (facing < 0.25f) continue;
            var cx = f.poly.Average(p => p.X); var cy = f.poly.Average(p => p.Y);
            var ft = new FormattedText(f.name, CultureInfo.InvariantCulture, FlowDirection.LeftToRight, tf, 10.5, new SolidColorBrush(Color.FromArgb((byte)(255 * Math.Min(1, facing * 1.4)), 0xee, 0xee, 0xf2)));
            ctx.DrawText(ft, new Point(cx - ft.Width / 2, cy - ft.Height / 2));
        }
        // corner dots (iso views) on the near side
        foreach (var c in Corners())
        {
            ToScreen(c, out var d);
            if (d > -0.3f * Half) continue;
            var p = P(c);
            ctx.DrawEllipse(new SolidColorBrush(Color.FromArgb(_hover == Key(c) ? (byte)255 : (byte)150, 0xe3, 0x9a, 0x3c)), null, p, 4, 4);
        }
    }

    static IEnumerable<Vector3> Corners()
    {
        foreach (var x in new[] { -1, 1 }) foreach (var y in new[] { -1, 1 }) foreach (var z in new[] { -1, 1 }) yield return new Vector3(x, y, z) * Half;
    }
    static string Key(Vector3 c) => $"{Math.Sign(c.X)},{Math.Sign(c.Y)},{Math.Sign(c.Z)}";

    string HitTestAt(Point p, out Vector3 corner)
    {
        corner = default;
        if (Camera == null) return null;
        foreach (var c in Corners())
        {
            ToScreen(c, out var d);
            if (d > -0.3f * Half) continue;
            var q = P(c);
            if (Math.Abs(q.X - p.X) < 7 && Math.Abs(q.Y - p.Y) < 7) { corner = c; return Key(c); }
        }
        foreach (var f in FacePolys().Where(f => f.depth < 0).OrderBy(f => f.depth))
            if (Inside(p, f.poly)) return f.name;
        return null;
    }

    static bool Inside(Point p, Point[] poly)
    {
        bool inside = false;
        for (int i = 0, j = poly.Length - 1; i < poly.Length; j = i++)
            if ((poly[i].Y > p.Y) != (poly[j].Y > p.Y) && p.X < (poly[j].X - poly[i].X) * (p.Y - poly[i].Y) / (poly[j].Y - poly[i].Y) + poly[i].X) inside = !inside;
        return inside;
    }

    protected override void OnPointerMoved(PointerEventArgs e)
    {
        var h = HitTestAt(e.GetPosition(this), out _);
        if (h != _hover) { _hover = h; InvalidateVisual(); }
    }

    protected override void OnPointerExited(PointerEventArgs e) { _hover = null; InvalidateVisual(); }

    protected override void OnPointerPressed(PointerPressedEventArgs e)
    {
        var h = HitTestAt(e.GetPosition(this), out var corner);
        if (h == null) return;
        e.Handled = true;
        if (h.Contains(',')) CornerPicked?.Invoke(corner);
        else FacePicked?.Invoke(h.ToLowerInvariant());
    }
}
