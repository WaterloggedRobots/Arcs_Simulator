using System.Globalization;
using System.Text.Json.Nodes;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Input;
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
    /// <summary>The timeline's playhead: drawn as the graph's cursor (a white line with its time).</summary>
    public double Playhead;
    /// <summary>Small text at the bottom right, beside the times (the app's version).</summary>
    public string Corner = "";
    double? _hoverX; bool _scrub;
    /// <summary>Click or drag on the graph: move the playhead there.</summary>
    public event Action<double> PlayheadSet;

    public SpeedGraph()
    {
        PointerMoved += (_, e) =>
        {
            _hoverX = e.GetPosition(this).X;
            if (_scrub) PlayheadSet?.Invoke(Math.Max(0, TimeAtX(_hoverX.Value)));
            InvalidateVisual();
        };
        PointerPressed += (_, e) =>
        {
            var x = e.GetPosition(this).X;
            if (x < _left || !e.GetCurrentPoint(this).Properties.IsLeftButtonPressed) return;
            _scrub = true; e.Pointer.Capture(this);
            PlayheadSet?.Invoke(Math.Max(0, TimeAtX(x)));
        };
        PointerReleased += (_, e) => { _scrub = false; e.Pointer.Capture(null); };
        PointerExited += (_, _) => { _hoverX = null; InvalidateVisual(); };
    }

    // what Render last used to place points (for the hover)
    double _t0, _t1, _left = 44, _right;

    /// <summary>Sim and real speed at time t (linear between the samples), or NaN where there is none.</summary>
    (double sim, double real) At(double t)
    {
        if (_pts.Count == 0 || t < _pts[0].t - 0.15 || t > _pts[^1].t + 0.15) return (double.NaN, double.NaN);
        int i = _pts.FindIndex(p => p.t >= t);
        if (i <= 0) return (_pts[Math.Max(0, i)].sim, _pts[Math.Max(0, i)].real);
        var a = _pts[i - 1]; var b = _pts[i];
        double u = b.t - a.t > 1e-9 ? (t - a.t) / (b.t - a.t) : 0;
        double L(double x, double y) => double.IsFinite(x) && double.IsFinite(y) ? x + (y - x) * u : double.IsFinite(x) ? x : y;
        return (L(a.sim, b.sim), L(a.real, b.real));
    }

    double TimeAtX(double x) => MapT != null ? MapT(x) : _t0 + (x - _left) / Math.Max(1e-6, _right - _left) * (_t1 - _t0);

    /// <summary>The timeline's time axis in this control's coordinates (time → x, x → time) and where its lanes start,
    /// so both playheads line up; null: the graph's own 12 s window.</summary>
    public Func<double, double> MapX, MapT; public Func<double> MapLeft;

    static readonly Typeface Tf = new("Inter, Segoe UI");
    static readonly IBrush SimB = new SolidColorBrush(Color.Parse("#3aadc4")), RealB = new SolidColorBrush(Color.Parse("#e39a3c"));

    public void CopyFrom(SpeedGraph o) { _pts.Clear(); _pts.AddRange(o._pts); }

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
        double left = MapX != null ? Math.Max(44, MapLeft?.Invoke() ?? 44) : 44, bottom = h - 18, top = 10;
        double tEnd = _pts.Count > 0 ? _pts[^1].t : 0, t0 = Math.Max(0, tEnd - Window), t1 = Math.Max(Window, tEnd);
        if (tEnd < Window) t0 = 0;
        if (MapX != null) { t0 = Math.Max(0, MapT(left)); t1 = MapT(w - 6); }
        var vis = _pts.Where(p => p.t >= t0 - 0.2 && p.t <= t1 + 0.2).ToList();
        double vmax = Math.Max(0.05, vis.Count > 0 ? vis.Max(p => Math.Max(p.sim, p.real)) * 1.15 : 0.29);
        var grid = new Pen(new SolidColorBrush(Color.Parse("#26272e")), 1);
        var lbl = new SolidColorBrush(Color.Parse("#8a8a92"));
        foreach (var f in new[] { 0.0, 0.5, 1.0 })
        {
            double y = bottom - (bottom - top) * f;
            ctx.DrawLine(grid, new Point(left, y), new Point(w - 6, y));
            var s = f == 1 ? $"{vmax:0.00} m/s" : (vmax * f).ToString(f == 0 ? "0" : "0.00", CultureInfo.InvariantCulture);
            var ft = new FormattedText(s, CultureInfo.InvariantCulture, FlowDirection.LeftToRight, Tf, 9.5, lbl);
            ctx.DrawText(ft, new Point(Math.Max(4, left - 6 - ft.Width), y - ft.Height / 2)); // right-aligned against the axis
        }
        double X(double t) => MapX != null ? MapX(t) : left + (t - t0) / Math.Max(1e-6, t1 - t0) * (w - 6 - left);
        double Y(double v) => bottom - (bottom - top) * Math.Min(1, v / vmax);
        ctx.DrawLine(new Pen(new SolidColorBrush(Color.Parse("#e8e8ea")), 1), new Point(left, top), new Point(left, bottom));
        var tl = new FormattedText($"{t0:0.00}s", CultureInfo.InvariantCulture, FlowDirection.LeftToRight, Tf, 9.5, lbl);
        ctx.DrawText(tl, new Point(left, bottom + 3));
        var corner = new FormattedText(Corner, CultureInfo.InvariantCulture, FlowDirection.LeftToRight, Tf, 10, lbl);
        ctx.DrawText(corner, new Point(w - 6 - corner.Width, bottom + 3));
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
        using (ctx.PushClip(new Rect(left, 0, Math.Max(0, w - left), h)))
        {
            Line(p => p.sim, SimB);
            Line(p => p.real, RealB);
        }
        _t0 = t0; _t1 = t1; _left = left; _right = w - 6;
        // the cursor: the playhead's time
        if (Playhead >= t0 - 1e-9 && Playhead <= t1 + 1e-9)
        {
            double px = Math.Round(X(Playhead)) + 0.5;
            var phB = new SolidColorBrush(Color.Parse("#e8e8ea"));
            ctx.DrawLine(new Pen(phB, 1.5), new Point(px, 0), new Point(px, bottom));
            var head = new StreamGeometry();
            using (var g = head.Open()) { g.BeginFigure(new Point(px - 6, 0), true); g.LineTo(new Point(px + 6, 0)); g.LineTo(new Point(px + 6, 8)); g.LineTo(new Point(px, 14)); g.LineTo(new Point(px - 6, 8)); g.EndFigure(true); }
            ctx.DrawGeometry(phB, null, head);
            var pl = new FormattedText($"{Playhead:0.00}s", CultureInfo.InvariantCulture, FlowDirection.LeftToRight, Tf, 9.5, new SolidColorBrush(Color.Parse("#c8c8c8")));
            ctx.DrawText(pl, new Point(Math.Min(w - 6 - corner.Width - 12 - pl.Width, Math.Max(left + 40, px - pl.Width / 2)), bottom + 3));
        }
        // hover: a faint line and a dot on each graph at the pointer's time
        if (_hoverX is double hx && hx >= left && hx <= w - 6)
        {
            ctx.DrawLine(new Pen(new SolidColorBrush(Color.Parse("#8a8a92")), 1, new DashStyle(new double[] { 2, 2 }, 0)), new Point(hx, top), new Point(hx, bottom));
            var (sv, rv) = At(TimeAtX(hx));
            if (double.IsFinite(sv)) ctx.DrawEllipse(SimB, new Pen(Brushes.White, 1), new Point(hx, Y(sv)), 4, 4);
            if (double.IsFinite(rv)) ctx.DrawEllipse(RealB, new Pen(Brushes.White, 1), new Point(hx, Y(rv)), 4, 4);
            // the hint, drawn in the graph next to the pointer: time, Sim and actual speed
            var ci = CultureInfo.InvariantCulture;
            string text = $"{TimeAtX(hx).ToString("0.00", ci)} s\nSim     " + (double.IsFinite(sv) ? sv.ToString("0.000", ci) + " m/s" : "–")
                + "\nActual  " + (double.IsFinite(rv) && rv > 1e-5 ? rv.ToString("0.000", ci) + " m/s" : "–");
            var ft = new FormattedText(text, ci, FlowDirection.LeftToRight, new Typeface("Consolas, Menlo, monospace"), 11, new SolidColorBrush(Color.Parse("#e8e8ea")));
            double bx = hx + 12 + ft.Width + 12 > w ? hx - 12 - ft.Width - 12 : hx + 12, by = top + 2;
            var box = new Rect(bx, by, ft.Width + 12, ft.Height + 8);
            ctx.DrawRectangle(new SolidColorBrush(Color.Parse("#26272e"), 0.95), new Pen(new SolidColorBrush(Color.Parse("#4a4b55")), 1), box, 4, 4);
            ctx.DrawText(ft, new Point(bx + 6, by + 4));
        }
    }
}
