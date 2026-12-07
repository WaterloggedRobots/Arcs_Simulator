using System.Globalization;
using System.Text.Json.Nodes;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Media;

namespace ArcsSim.Desktop.Controls;

/// <summary>
/// The speed graph under the timeline: the tool's linear speed (sim and real, m/s) sampled
/// every 100 ms against the playhead time, scaled to the fastest sample drawn.
/// </summary>
public sealed class SpeedGraph : Control
{
    readonly List<(double t, double sim, double real)> _pts = new();
    public double Window = 12;   // seconds shown
    static readonly Typeface Tf = new("Inter, Segoe UI");
    static readonly IBrush SimB = new SolidColorBrush(Color.Parse("#3aadc4")), RealB = new SolidColorBrush(Color.Parse("#e39a3c"));

    public void Push(double t, double sim, double real)
    {
        if (_pts.Count > 0 && t < _pts[^1].t - 0.05) _pts.Clear();          // seek back / new play
        _pts.Add((t, sim, real));
        while (_pts.Count > 4000) _pts.RemoveAt(0);
        InvalidateVisual();
    }

    public void Clear() { _pts.Clear(); InvalidateVisual(); }

    public JsonObject Export() => new()
    {
        ["sim"] = new JsonArray(_pts.Where(p => double.IsFinite(p.sim)).Select(p => (JsonNode)new JsonObject { ["t"] = p.t, ["v"] = p.sim }).ToArray()),
        ["real"] = new JsonArray(_pts.Where(p => double.IsFinite(p.real)).Select(p => (JsonNode)new JsonObject { ["t"] = p.t, ["v"] = p.real }).ToArray()),
    };

    public override void Render(DrawingContext ctx)
    {
        var w = Bounds.Width; var h = Bounds.Height;
        ctx.FillRectangle(new SolidColorBrush(Color.Parse("#16171b")), new Rect(0, 0, w, h));
        double left = 44, bottom = h - 18, top = 10;
        double tEnd = _pts.Count > 0 ? _pts[^1].t : 0, t0 = Math.Max(0, tEnd - Window), t1 = Math.Max(Window, tEnd);
        if (tEnd < Window) t0 = 0;
        var vis = _pts.Where(p => p.t >= t0).ToList();
        double vmax = Math.Max(0.05, vis.Count > 0 ? vis.Max(p => Math.Max(p.sim, p.real)) * 1.15 : 0.29);
        var grid = new Pen(new SolidColorBrush(Color.Parse("#26272e")), 1);
        var lbl = new SolidColorBrush(Color.Parse("#8a8a92"));
        foreach (var f in new[] { 0.0, 0.5, 1.0 })
        {
            double y = bottom - (bottom - top) * f;
            ctx.DrawLine(grid, new Point(left, y), new Point(w - 6, y));
            var s = f == 1 ? $"{vmax:0.00} m/s" : (vmax * f).ToString(f == 0 ? "0" : "0.00", CultureInfo.InvariantCulture);
            var ft = new FormattedText(s, CultureInfo.InvariantCulture, FlowDirection.LeftToRight, Tf, 9.5, lbl);
            ctx.DrawText(ft, new Point(4, y - ft.Height / 2));
        }
        double X(double t) => left + (t - t0) / Math.Max(1e-6, t1 - t0) * (w - 6 - left);
        double Y(double v) => bottom - (bottom - top) * Math.Min(1, v / vmax);
        ctx.DrawLine(new Pen(new SolidColorBrush(Color.Parse("#e8e8ea")), 1), new Point(left, top), new Point(left, bottom));
        var tl = new FormattedText($"{t0:0.00}s", CultureInfo.InvariantCulture, FlowDirection.LeftToRight, Tf, 9.5, lbl);
        ctx.DrawText(tl, new Point(left, bottom + 3));
        void Line(Func<(double t, double sim, double real), double> v, IBrush b)
        {
            if (vis.Count < 2) return;
            var geo = new StreamGeometry();
            using (var g = geo.Open())
            {
                g.BeginFigure(new Point(X(vis[0].t), Y(v(vis[0]))), false);
                for (int i = 1; i < vis.Count; i++) g.LineTo(new Point(X(vis[i].t), Y(v(vis[i]))));
            }
            ctx.DrawGeometry(null, new Pen(b, 1.5), geo);
        }
        Line(p => p.sim, SimB);
        Line(p => p.real, RealB);
    }
}
