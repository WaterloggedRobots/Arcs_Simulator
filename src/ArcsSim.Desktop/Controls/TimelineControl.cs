using System.Globalization;
using System.Text.Json.Nodes;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Input;
using Avalonia.Media;

namespace ArcsSim.Desktop.Controls;

/// <summary>
/// The timeline (index.html's #tlCanvas): ruler, the Arm track with its keyframes (diamonds),
/// sample frames and baked hops coloured by status, and the playhead. Click the ruler or an
/// empty spot to move the playhead, click / Ctrl+click / Shift+click a diamond to select,
/// drag diamonds to retime, wheel to zoom, Shift+wheel to scroll, right-click for Copy / Cut /
/// Paste / Delete. The + buttons on the Arm row add a waypoint from the Real / Sim arm.
/// </summary>
public sealed class TimelineControl : Control
{
    static double N(System.Text.Json.Nodes.JsonNode n) => ArcsSim.Runtime.Sim.Num(n) ?? 0;
    public const double RulerH = 28, TrackH = 28, NamesW = 196;
    public double Pps = 100;               // pixels per second
    public double ScrollX;                 // seconds at the left edge of the lanes
    public bool Snap = true;
    public double Grid = 0.01;

    public JsonArray Keyframes = new(), Samples = new(), Spans = new();
    public HashSet<int> SelectedKeys = new();
    public (int seg, int k)? SelectedSample;
    public double Playhead;
    public bool Locked, ShowSamples = true, RealOk;

    public event Action<double> PlayheadSet;
    public event Action<int, string> KeySelected;                // index, mode
    public event Action<int, int> SampleSelected;
    public event Action<List<(int index, double t)>> KeysMoved;  // on release
    public event Action<string, double> ContextAction;            // copy / cut / paste / delete, at time
    public event Action<string> AddWaypoint;                      // "sim" / "real"
    public event Action AltWheel;                                  // Alt+wheel zoom (the window keeps the menu shut)
    public event Action Changed;                                   // zoom / scroll (readout)

    static readonly Dictionary<string, Color> KfColor = new()
    {
        ["unbaked"] = C("#f2f2f2"), ["empty"] = C("#f2f2f2"), ["pending"] = C("#f2f2f2"), ["fail"] = C("#e25b5b"), ["out"] = C("#ff3b3b"),
        ["uncalc"] = C("#8d8e96"), ["baked"] = C("#8d8e96"), ["too_fast"] = C("#f08a3a"), ["ok"] = C("#6ee08a"), ["fk"] = C("#4aa3ff"), ["force_fk"] = C("#4aa3ff"),
    };
    static Color C(string s) => Color.Parse(s);
    static readonly Typeface Tf = new("Inter, Segoe UI", FontStyle.Normal, FontWeight.Normal);

    public TimelineControl() { Focusable = true; ClipToBounds = true; }

    double LanesX => NamesW;
    /// <summary>Gap between the names column and 0 s, so the 0 s label, diamond and playhead are drawn whole.</summary>
    public const double LeftPad = 14;
    double T0X => NamesW + LeftPad;
    double LanesW => Math.Max(10, Bounds.Width - NamesW);
    public double TimeToX(double t) => T0X + (t - ScrollX) * Pps;
    public double XToTime(double x) => (x - T0X) / Pps + ScrollX;
    double RowY(int row) => RulerH + row * TrackH;
    double ArmCy => RowY(0) + TrackH / 2;
    Rect RealPlus => new(NamesW - 56, RowY(0) + 6, 16, 16);
    Rect SimPlus => new(NamesW - 34, RowY(0) + 6, 16, 16);

    public double MarkStep => TickStep();
    double TickStep() { var s = 10 / Pps; foreach (var c in new[] { 0.01, 0.02, 0.05, 0.1, 0.2, 0.5, 1, 2, 5, 10, 30, 60 }) if (c >= s) return c; return 60; }
    double LabelStep() { var s = 70 / Pps; foreach (var c in new[] { 0.05, 0.1, 0.2, 0.5, 1, 2, 5, 10, 30, 60, 120 }) if (c >= s) return c; return 120; }

    // drag state
    List<(int idx, double t0)> _drag; double _dragX0; bool _dragMoved; double _dragDt;
    bool _scrubbing;

    public override void Render(DrawingContext ctx)
    {
        var w = Bounds.Width; var h = Bounds.Height;
        ctx.FillRectangle(new SolidColorBrush(C("#16171b")), new Rect(0, 0, w, h));
        // lanes
        ctx.FillRectangle(new SolidColorBrush(C("#22232a")), new Rect(LanesX, RowY(0), LanesW, TrackH));
        ctx.DrawLine(new Pen(Brushes.Black, 1), new Point(0, RowY(1) + 0.5), new Point(w, RowY(1) + 0.5));
        ctx.FillRectangle(new SolidColorBrush(C("#1a1b20")), new Rect(LanesX, 0, LanesW, RulerH));
        using (ctx.PushClip(new Rect(LanesX, 0, LanesW, h)))
        {
            double step = TickStep(), lastT = XToTime(w), firstT = Math.Max(0, Math.Floor(ScrollX / step) * step);
            for (double t = firstT; t <= lastT + step * 0.5; t = Math.Round((t + step) / step) * step)
            {
                double x = Math.Round(TimeToX(t)) + 0.5;
                bool major = Math.Abs(t - Math.Round(t)) < 1e-6, tenth = Math.Abs(t / 0.1 - Math.Round(t / 0.1)) < 1e-6;
                ctx.DrawLine(new Pen(new SolidColorBrush(C(major ? "#6a6c78" : tenth ? "#3a3b44" : "#2a2b32")), 1), new Point(x, major ? 14 : tenth ? 18 : 22), new Point(x, RulerH));
                if (major) ctx.DrawLine(new Pen(new SolidColorBrush(C("#2e2f38")), 1), new Point(x, RulerH), new Point(x, RowY(1)));
            }
            double ls = LabelStep();
            for (double t = Math.Max(0, Math.Floor(ScrollX / ls) * ls); t <= lastT + 1e-9; t = Math.Round((t + ls) / ls) * ls)
            {
                var ft = new FormattedText(Fmt(t, ls) + "s", CultureInfo.InvariantCulture, FlowDirection.LeftToRight, Tf, 10, new SolidColorBrush(C("#d0d0d6")));
                ctx.DrawText(ft, new Point(TimeToX(t) - ft.Width / 2, 3));
            }

            double cy = ArmCy;
            // baked hops
            foreach (var sp in Spans.OfType<JsonObject>())
            {
                var st = sp["status"]?.ToString();
                if (st == null || st == "pending" || sp["t0"] == null || sp["t1"] == null) continue;
                double a = N(sp["t0"]), b = N(sp["t1"]);
                if (b < a) (a, b) = (b, a);
                if (b <= a + 1e-6) continue;
                var col = Locked ? C("#555555") : KfColor.GetValueOrDefault(st, KfColor["uncalc"]);
                ctx.DrawLine(new Pen(new SolidColorBrush(col), 5), new Point(TimeToX(a), cy), new Point(TimeToX(b), cy));
            }
            // sample frames
            if (ShowSamples)
                foreach (var sm in Samples.OfType<JsonObject>())
                {
                    if (sm["t"] == null) continue;
                    double x = TimeToX(N(sm["t"]));
                    if (x < LanesX - 10 || x > w + 10) continue;
                    var st = sm["status"]?.ToString() ?? "ok";
                    var col = Locked ? C("#555555") : KfColor.GetValueOrDefault(st, C("#888888"));
                    bool sel = SelectedSample is (int s, int k) && (int)N(sm["seg"]) == s && (int)N(sm["index"]) == k;
                    ctx.DrawEllipse(new SolidColorBrush(col), sel ? new Pen(Brushes.White, 2) : null, new Point(x, cy), 4.5, 4.5);
                }
            // keyframes
            foreach (var kf in Keyframes.OfType<JsonObject>())
            {
                if (kf["t"] == null) continue;
                int idx = (int)N(kf["index"]);
                double t = N(kf["t"]);
                if (_drag != null && _drag.Any(d => d.idx == idx)) t = Math.Max(0, _drag.First(d => d.idx == idx).t0 + _dragDt);
                double x = TimeToX(t);
                var st = Backend.B(kf["force_fk"]) ? "force_fk" : kf["status"]?.ToString() ?? "unbaked";
                var col = Locked ? C("#666666") : KfColor.GetValueOrDefault(st, KfColor["unbaked"]);
                var geo = new StreamGeometry();
                using (var g = geo.Open()) { g.BeginFigure(new Point(x, cy - 12), true); g.LineTo(new Point(x + 11, cy)); g.LineTo(new Point(x, cy + 12)); g.LineTo(new Point(x - 11, cy)); g.EndFigure(true); }
                Pen pen = SelectedKeys.Contains(idx) ? new Pen(new SolidColorBrush(C("#ffd84a")), 3) : Math.Abs(t - Playhead) < 1e-4 ? new Pen(Brushes.White, 2) : null;
                ctx.DrawGeometry(new SolidColorBrush(col), pen, geo);
            }
            // playhead
            double px = Math.Round(TimeToX(Playhead)) + 0.5;
            ctx.DrawLine(new Pen(new SolidColorBrush(C("#e8e8ea")), 1.5), new Point(px, 0), new Point(px, h));
            var head = new StreamGeometry();
            using (var g = head.Open()) { g.BeginFigure(new Point(px - 6, 0), true); g.LineTo(new Point(px + 6, 0)); g.LineTo(new Point(px + 6, 8)); g.LineTo(new Point(px, 14)); g.LineTo(new Point(px - 6, 8)); g.EndFigure(true); }
            ctx.DrawGeometry(new SolidColorBrush(C("#e8e8ea")), null, head);
        }
        // names column
        ctx.FillRectangle(new SolidColorBrush(C("#1a1b20")), new Rect(0, 0, NamesW, RulerH));
        ctx.FillRectangle(new SolidColorBrush(C("#22232a")), new Rect(0, RowY(0), NamesW, TrackH));
        ctx.FillRectangle(new SolidColorBrush(C("#16171b")), new Rect(0, RowY(1), NamesW, Math.Max(0, h - RowY(1))));
        ctx.DrawLine(new Pen(Brushes.Black, 1), new Point(NamesW - 0.5, 0), new Point(NamesW - 0.5, h));
        var name = new FormattedText("Arm", CultureInfo.InvariantCulture, FlowDirection.LeftToRight, Tf, 11.5, new SolidColorBrush(C("#c8c8cf")));
        ctx.DrawText(name, new Point(10, ArmCy - name.Height / 2));
        PlusButton(ctx, RealPlus, C(RealOk && !Locked ? "#e39a3c" : "#5a4a36"));
        PlusButton(ctx, SimPlus, C(!Locked ? "#3d6ebd" : "#33405a"));
    }

    static void PlusButton(DrawingContext ctx, Rect r, Color c)
    {
        ctx.FillRectangle(new SolidColorBrush(c), r, 3);
        var p = new Pen(Brushes.White, 1.6);
        ctx.DrawLine(p, new Point(r.Center.X - 4, r.Center.Y), new Point(r.Center.X + 4, r.Center.Y));
        ctx.DrawLine(p, new Point(r.Center.X, r.Center.Y - 4), new Point(r.Center.X, r.Center.Y + 4));
    }

    static string Fmt(double t, double step) => step >= 1 ? t.ToString("0", CultureInfo.InvariantCulture) : step >= 0.1 ? t.ToString("0.0", CultureInfo.InvariantCulture) : t.ToString("0.00", CultureInfo.InvariantCulture);

    int? KeyAt(Point p)
    {
        if (Math.Abs(p.Y - ArmCy) > 13) return null;
        int? best = null; double bd = 12;
        foreach (var kf in Keyframes.OfType<JsonObject>())
        {
            if (kf["t"] == null) continue;
            var d = Math.Abs(TimeToX(N(kf["t"])) - p.X);
            if (d < bd) { bd = d; best = (int)N(kf["index"]); }
        }
        return best;
    }

    (int, int)? SampleAt(Point p)
    {
        if (!ShowSamples || Math.Abs(p.Y - ArmCy) > 7) return null;
        foreach (var sm in Samples.OfType<JsonObject>())
            if (sm["t"] != null && Math.Abs(TimeToX(N(sm["t"])) - p.X) < 5) return ((int)N(sm["seg"]), (int)N(sm["index"]));
        return null;
    }

    /// <summary>The baked hop (bar between two frames) under the pointer on the arm row (index.html hitHop).</summary>
    JsonObject HopAt(Point p)
    {
        if (p.X < LanesX || Math.Abs(p.Y - ArmCy) > 10) return null;
        JsonObject best = null; double bd = 1e9;
        foreach (var sp in Spans.OfType<JsonObject>())
        {
            if (sp["t0"] == null || sp["t1"] == null || sp["status"]?.ToString() is null or "pending") continue;
            double x0 = TimeToX(N(sp["t0"])), x1 = TimeToX(N(sp["t1"]));
            double lo = Math.Min(x0, x1), hi = Math.Max(x0, x1);
            if (p.X < lo - 2 || p.X > hi + 2) continue;
            var d = Math.Abs(p.X - (lo + hi) / 2);
            if (d < bd) { bd = d; best = sp; }
        }
        return best;
    }

    /// <summary>The hop's figures: linear speed / acceleration and the joint nearest its limit (speed, acceleration).</summary>
    static string HopHint(JsonObject sp)
    {
        const double deg = 180 / Math.PI;
        var ci = CultureInfo.InvariantCulture;
        double dt = Math.Max(1e-9, N(sp["t1"]) - N(sp["t0"]));
        double lin = sp["lin_mps"] != null ? N(sp["lin_mps"]) : N(sp["lin_m"]) / dt;
        var lines = new List<string>
        {
            $"{N(sp["t0"]).ToString("0.00", ci)} – {N(sp["t1"]).ToString("0.00", ci)} s",
            $"max linear speed   {lin.ToString("0.000", ci)} m/s",
            $"max linear accel   {N(sp["lin_acc"]).ToString("0.00", ci)} m/s²",
        };
        string J(string k) => sp[k] != null ? $"J{(int)N(sp[k]) + 1} " : "";
        string Lim(string k) => sp[k] != null ? $"  (limit {(N(sp[k]) * deg).ToString("0", ci)})" : "";
        lines.Add($"max joint speed    {J("joint")}{(N(sp["speed"]) * deg).ToString("0.0", ci)} °/s{Lim("limit")}" + (Backend.B(sp["over_vel"]) ? "  over" : ""));
        lines.Add($"max joint accel    {J("acc_joint")}{(N(sp["acc"]) * deg).ToString("0.0", ci)} °/s²{Lim("acc_limit")}" + (Backend.B(sp["over_acc"]) ? "  over" : ""));
        return string.Join("\n", lines);
    }

    JsonObject _hintHop;
    void UpdateHint(Point p)
    {
        var hop = _drag == null && !_scrubbing && KeyAt(p) == null ? HopAt(p) : null;
        if (ReferenceEquals(hop, _hintHop)) return;
        _hintHop = hop;
        ToolTip.SetIsOpen(this, false);
        if (hop == null) { ToolTip.SetTip(this, null); return; }
        ToolTip.SetTip(this, new TextBlock { Text = HopHint(hop), FontFamily = new FontFamily("Consolas, Menlo, monospace"), FontSize = 11.5 });
        ToolTip.SetPlacement(this, PlacementMode.Pointer);
        ToolTip.SetIsOpen(this, true);
    }

    protected override void OnPointerExited(PointerEventArgs e) { base.OnPointerExited(e); _hintHop = null; ToolTip.SetIsOpen(this, false); ToolTip.SetTip(this, null); }

    double SnapT(double t) => Snap && Grid > 0 ? Math.Round(t / Grid) * Grid : t;

    protected override void OnPointerPressed(PointerPressedEventArgs e)
    {
        Focus();
        var pt = e.GetCurrentPoint(this); var p = pt.Position;
        if (p.X < NamesW)
        {
            if (RealPlus.Inflate(3).Contains(p) && RealOk && !Locked) AddWaypoint?.Invoke("real");
            else if (SimPlus.Inflate(3).Contains(p) && !Locked) AddWaypoint?.Invoke("sim");
            return;
        }
        if (pt.Properties.IsRightButtonPressed)
        {
            var k = KeyAt(p);
            if (k is int ki && !SelectedKeys.Contains(ki)) KeySelected?.Invoke(ki, "replace");
            ShowMenu(p, XToTime(p.X), k != null || SelectedKeys.Count > 0);
            return;
        }
        if (p.Y < RulerH) { _scrubbing = true; e.Pointer.Capture(this); PlayheadSet?.Invoke(Math.Max(0, SnapT(XToTime(p.X)))); return; }
        if (KeyAt(p) is int idx)
        {
            var mods = e.KeyModifiers;
            string mode = mods.HasFlag(KeyModifiers.Control) || mods.HasFlag(KeyModifiers.Meta) ? "add" : mods.HasFlag(KeyModifiers.Shift) ? "range" : "replace";
            if (mode != "replace" || !SelectedKeys.Contains(idx)) KeySelected?.Invoke(idx, mode);
            if (Locked) return;
            var sel = mode == "replace" && !SelectedKeys.Contains(idx) ? new HashSet<int> { idx } : new HashSet<int>(SelectedKeys) { idx };
            _drag = Keyframes.OfType<JsonObject>().Where(k => sel.Contains((int)N(k["index"])) && k["t"] != null).Select(k => ((int)N(k["index"]), N(k["t"]))).ToList();
            _dragX0 = p.X; _dragMoved = false; _dragDt = 0;
            e.Pointer.Capture(this);
            return;
        }
        if (SampleAt(p) is (int s, int kk)) { SampleSelected?.Invoke(s, kk); return; }
        _scrubbing = true; e.Pointer.Capture(this);
        PlayheadSet?.Invoke(Math.Max(0, SnapT(XToTime(p.X))));
    }

    protected override void OnPointerMoved(PointerEventArgs e)
    {
        var p = e.GetPosition(this);
        UpdateHint(p);
        if (_scrubbing) { PlayheadSet?.Invoke(Math.Max(0, SnapT(XToTime(p.X)))); return; }
        if (_drag != null)
        {
            double dt = (p.X - _dragX0) / Pps;
            if (Math.Abs(p.X - _dragX0) > 3) _dragMoved = true;
            if (!_dragMoved) return;
            double minT0 = _drag.Min(d => d.t0);
            dt = Math.Max(-minT0, dt);
            if (Snap) dt = SnapT(minT0 + dt) - minT0;
            _dragDt = dt;
            InvalidateVisual();
        }
    }

    protected override void OnPointerReleased(PointerReleasedEventArgs e)
    {
        if (_drag != null && _dragMoved && Math.Abs(_dragDt) > 1e-9)
            KeysMoved?.Invoke(_drag.Select(d => (d.idx, Math.Round(Math.Max(0, d.t0 + _dragDt) * 100) / 100)).ToList());
        _drag = null; _scrubbing = false;
        e.Pointer.Capture(null);
        InvalidateVisual();
    }

    protected override void OnPointerWheelChanged(PointerWheelEventArgs e)
    {
        var p = e.GetPosition(this);
        // wheel scrolls sideways, Alt+wheel zooms (some systems turn Alt+wheel into a sideways delta)
        double d = Math.Abs(e.Delta.Y) >= Math.Abs(e.Delta.X) ? e.Delta.Y : e.Delta.X;
        if (e.KeyModifiers.HasFlag(KeyModifiers.Alt))
            AltWheel?.Invoke();
        if (e.KeyModifiers.HasFlag(KeyModifiers.Alt))
            ZoomAt(p.X < NamesW ? TimeToX(Playhead) : p.X, d > 0 ? 1.25 : 0.8);
        else
            ScrollX = Math.Clamp(ScrollX - d * 80 / Pps, 0, Math.Max(0, ContentEnd - VisibleSeconds * 0.5));
        e.Handled = true;
        InvalidateVisual(); Changed?.Invoke();
    }

    public void ZoomAt(double x, double factor)
    {
        double t = XToTime(x);
        Pps = Math.Clamp(Pps * factor, 5, 4000);
        ScrollX = Math.Max(0, t - (x - T0X) / Pps);
        InvalidateVisual(); Changed?.Invoke();
    }

    /// <summary>Seconds of track the lanes show at the current zoom.</summary>
    public double VisibleSeconds => (LanesW - LeftPad) / Pps;

    /// <summary>The end of the content (last keyframe / sample / playhead) plus room to add after it.</summary>
    public double ContentEnd
    {
        get
        {
            double end = Math.Max(Playhead, 10);
            foreach (var n in Keyframes) if (n?["t"] is JsonNode t) end = Math.Max(end, (double)t);
            foreach (var n in Samples) if (n?["t"] is JsonNode t) end = Math.Max(end, (double)t);
            return end + Math.Max(2, VisibleSeconds * 0.25);
        }
    }

    /// <summary>Keep the playhead in view while it plays.</summary>
    public void Follow()
    {
        double x = TimeToX(Playhead);
        if (x > Bounds.Width - 30) ScrollX = Playhead - LanesW * 0.2 / Pps;
        else if (x < LanesX) ScrollX = Math.Max(0, Playhead - LanesW * 0.1 / Pps);
    }

    void ShowMenu(Point p, double t, bool hasSel)
    {
        var menu = new ContextMenu();
        MenuItem Item(string text, string act, bool on) { var m = new MenuItem { Header = text, IsEnabled = on && !Locked }; m.Click += (_, _) => ContextAction?.Invoke(act, t); return m; }
        menu.Items.Add(Item("Copy", "copy", hasSel));
        menu.Items.Add(Item("Cut", "cut", hasSel));
        menu.Items.Add(Item("Paste", "paste", true));
        menu.Items.Add(Item("Delete", "delete", hasSel));
        menu.PlacementTarget = this;
        menu.Placement = PlacementMode.Pointer;
        menu.Open(this);
    }
}
