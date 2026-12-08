using Avalonia;
using Avalonia.Controls;
using Avalonia.Media;

namespace ArcsSim.Desktop.Controls;

/// <summary>Framing marks drawn over a camera view (sim render or live frame): crosshair, thirds, quarters,
/// safe areas... Chosen per camera in its Camera component (camera record key "marker").</summary>
public sealed class CameraMarkers : Control
{
    /// <summary>(value stored in the camera record, label in the Marker list)</summary>
    public static readonly (string id, string label)[] Types =
    {
        ("none", "None"), ("crosshair", "Crosshair"), ("dot", "Centre dot"), ("grid2", "2x2"), ("grid3", "3x3 (thirds)"),
        ("grid4", "4x4"), ("phi", "Golden ratio"), ("diagonals", "Diagonals"), ("safe", "Safe areas (90% / 80%)"),
    };

    string _type = "none";
    public string Type { get => _type; set { value = string.IsNullOrEmpty(value) ? "none" : value; if (value == _type) return; _type = value; InvalidateVisual(); } }

    /// <summary>The picture's pixel size inside this control (live frames are letterboxed); null = the whole control.</summary>
    public Func<Size?> Content;

    public CameraMarkers() { IsHitTestVisible = false; }

    public override void Render(DrawingContext ctx)
    {
        if (_type == "none") return;
        var b = Bounds;
        if (b.Width < 4 || b.Height < 4) return;
        // the picture's rectangle (Stretch.Uniform)
        var r = new Rect(0, 0, b.Width, b.Height);
        if (Content?.Invoke() is Size px && px.Width > 0 && px.Height > 0)
        {
            double s = Math.Min(b.Width / px.Width, b.Height / px.Height);
            double w = px.Width * s, h = px.Height * s;
            r = new Rect((b.Width - w) / 2, (b.Height - h) / 2, w, h);
        }
        // light line with a dark edge, readable on any picture
        var dark = new Pen(new SolidColorBrush(Color.FromArgb(110, 0, 0, 0)), 3);
        var light = new Pen(new SolidColorBrush(Color.FromArgb(200, 255, 255, 255)), 1);
        void L(Point a, Point c) { ctx.DrawLine(dark, a, c); ctx.DrawLine(light, a, c); }
        void Rect(Rect q) { ctx.DrawRectangle(null, dark, q); ctx.DrawRectangle(null, light, q); }
        double X(double f) => r.X + r.Width * f;
        double Y(double f) => r.Y + r.Height * f;
        void Grid(params double[] fs) { foreach (var f in fs) { L(new(X(f), r.Top), new(X(f), r.Bottom)); L(new(r.Left, Y(f)), new(r.Right, Y(f))); } }
        var c = r.Center;
        switch (_type)
        {
            case "crosshair":
                double a = Math.Min(r.Width, r.Height) * 0.06, gap = a * 0.25;
                L(new(c.X - a, c.Y), new(c.X - gap, c.Y)); L(new(c.X + gap, c.Y), new(c.X + a, c.Y));
                L(new(c.X, c.Y - a), new(c.X, c.Y - gap)); L(new(c.X, c.Y + gap), new(c.X, c.Y + a));
                break;
            case "dot":
                ctx.DrawEllipse(new SolidColorBrush(Color.FromArgb(220, 255, 255, 255)), dark, c, 3, 3);
                break;
            case "grid2": Grid(0.5); break;
            case "grid3": Grid(1 / 3.0, 2 / 3.0); break;
            case "grid4": Grid(0.25, 0.5, 0.75); break;
            case "phi": Grid(0.382, 0.618); break;
            case "diagonals":
                L(r.TopLeft, r.BottomRight); L(r.TopRight, r.BottomLeft);
                break;
            case "safe":
                Rect(r.Deflate(new Thickness(r.Width * 0.05, r.Height * 0.05)));
                Rect(r.Deflate(new Thickness(r.Width * 0.10, r.Height * 0.10)));
                L(new(c.X - 6, c.Y), new(c.X + 6, c.Y)); L(new(c.X, c.Y - 6), new(c.X, c.Y + 6));
                break;
        }
    }
}
