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
public sealed partial class TimelineControl : Control
{
    static double N(System.Text.Json.Nodes.JsonNode n) => ArcsSim.Runtime.Sim.Num(n) ?? 0;
    public const double RulerH = 28, TrackH = 28;
    /// <summary>Width of the track-name column: drag its right edge (kept in settings.json, tl_names_w).</summary>
    public double NamesW = 196;
    public event Action<double, bool> NamesWChanged;   // width, released
    bool _resizingNames;
    bool NearNamesEdge(Point p) => Math.Abs(p.X - NamesW) <= 4;
    public double Pps = 100;               // pixels per second
    public double ScrollX;                 // seconds at the left edge of the lanes
    public bool Snap = true;
    public double Grid = 0.01;
    public double SnapPlayhead() => SnapTime(Playhead);
    /// <summary>Snapping goes to the closest grid line drawn (the minor ticks at the current zoom).</summary>
    public double SnapStep => TickStep();
    /// <summary>Where a saved path dragged over the timeline would be placed (drawn as a dashed line), or null.</summary>
    public double? DropHint;
    public double SnapTime(double t) => Snap ? Math.Round(Math.Round(t / SnapStep) * SnapStep, 4) : t;

    public JsonArray Keyframes = new(), Samples = new(), Spans = new();
    public HashSet<int> SelectedKeys = new();
    public (int seg, int k)? SelectedSample;
    public double Playhead;
    public bool Locked, ShowSamples = true, RealOk;

    public event Action<double> PlayheadSet;
    public event Action<int, string> KeySelected;                // index, mode
    public event Action<int, int> SampleSelected;
    public event Action<List<(int index, double t)>> KeysMoved;  // on release
    public event Action<List<int>, int> GroupSelected;            // a clip's keyframes (all, the one clicked)
    public event Action<int, int, double> SampleMoved;            // seg, index, new time (sample frame dragged)
    public string MenuClip;                                        // the clip under the last right-click
    /// <summary>Extra rows under Arm: one per animated object ({oid, name, anim: {keys, samples, hops}}).</summary>
    public List<JsonObject> Rows = new();
    public string SelRowOid; public HashSet<int> SelRowKeys = new();
    public event Action<string, int, string> RowKeySelected;                 // oid, key index, mode
    public event Action<string, List<(int index, double t)>> RowKeysMoved;  // oid, moves (on release)
    public event Action<string, int, int, double> RowSampleMoved;            // oid, seg, k, t
    public event Action<string, string, double> RowAction;                   // oid, copy / cut / paste / delete, at time
    public event Action<string, double> ContextAction;            // copy / cut / paste / delete, at time
    public event Action<string> AddWaypoint;                      // "sim" / "real"
    public event Action AltWheel;                                  // Alt+wheel zoom (the window keeps the menu shut)
    public event Action Changed;                                   // zoom / scroll (readout)

    static readonly Dictionary<string, Color> KfColor = new()
    {
        ["unbaked"] = C("#e2e2e2"), ["empty"] = C("#e2e2e2"), ["pending"] = C("#e2e2e2"), ["fail"] = C("#d96e66"), ["out"] = C("#ff3b3b"),
        ["uncalc"] = C("#9e9e9e"), ["baked"] = C("#9e9e9e"), ["too_fast"] = C("#f08a3a"), ["ok"] = C("#5fb984"), ["fk"] = C("#4aa3ff"), ["force_fk"] = C("#4aa3ff"), ["gimbal"] = C("#2ec4b6"),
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
    double RowY(int row) { double y = RulerH - ScrollY; for (int j = 0; j < row; j++) y += RowH(j); return y; }
    /// <summary>Row 0 (the Arm) and Animate rows are two lanes high: the keys and, under them, the speed track.</summary>
    double RowH(int row) => HasSpeedLane(row) || (row > 0 && IsAudioRow(row - 1)) ? 2 * TrackH : TrackH;
    /// <summary>Rows scrolled up under the ruler (the ruler stays on top); the wheel over the names scrolls them.</summary>
    public double ScrollY;
    /// <summary>Lanes in all rows, each TrackH high (the Arm row is two: keys and speed track).</summary>
    public int LaneCount { get { int n = 0; for (int r = 0; r <= Rows.Count; r++) n += (int)Math.Round(RowH(r) / TrackH); return n; } }
    /// <summary>Height the rows can scroll (for the vertical scroll bar) and how much of it shows.</summary>
    public double ScrollYMax => MaxScrollY;
    public double ViewH => Math.Max(0, Bounds.Height - RulerH);
    double MaxScrollY => Math.Max(0, RowY(1 + Rows.Count) + ScrollY + (DevMode ? 30 : 4) - Bounds.Height);
    double ArmCy => RowY(0) + TrackH / 2;
    Rect RealPlus => new(NamesW - 56, RowY(0) + RowH(0) / 2 - 8, 16, 16);
    Rect SimPlus => new(NamesW - 34, RowY(0) + RowH(0) / 2 - 8, 16, 16);
    Rect RowPlus(int r, string which) => new(NamesW - (which == "real" ? 56 : 34), RowY(r + 1) + RowH(r + 1) / 2 - 8, 16, 16);
    bool IsGimbalRow(int r) => r >= 0 && r < Rows.Count && Rows[r]["kind"]?.ToString() == "gimbal";
    public event Action<string, string> RowPlusClicked;   // oid, "sim" / "real"
    /// <summary>Another Aubo Arm's row (arms.py): read-only keys and hops; a click makes that arm active.</summary>
    bool IsArmRow(int r) => r >= 0 && r < Rows.Count && Rows[r]["kind"]?.ToString() == "arm";
    public event Action<string> ArmRowClicked;            // arm id
    /// <summary>A camera's (or dev-mode track's) record row: keys {t, rec}; ▶ / ❚❚ add a start / stop key at the playhead.</summary>
    bool IsRecRow(int r) => r >= 0 && r < Rows.Count && Rows[r]["kind"]?.ToString() == "rec";
    bool IsDevRow(int r) => IsRecRow(r) && Rows[r]["dev"] is JsonNode dn && dn.GetValueKind() == System.Text.Json.JsonValueKind.True;
    /// <summary>The Look At row: bars from the last bake, read-only.</summary>
    bool IsLookRow(int r) => r >= 0 && r < Rows.Count && Rows[r]["kind"]?.ToString() == "look";
    public event Action<string, bool> RecKeyClicked;      // track id, start (true) / stop
    public event Action<string> DevTrackDelete;           // track id
    public event Action DevTrackAdd;
    /// <summary>Dev mode: a "+" under the track names adds a free track.</summary>
    public bool DevMode;
    Rect DevAddRect => new(10, RowY(1 + Rows.Count) + 6, 16, 16);
    Rect DevDel(int r) => new(NamesW - 78, RowY(r + 1) + 6, 16, 16);
    /// <summary>The top row's name: "Arm", or the active arm's name when there are several.</summary>
    public string ArmLabel = "Arm";

    public double MarkStep => TickStep();
    double TickStep() { var s = 10 / Pps; foreach (var c in new[] { 0.01, 0.02, 0.05, 0.1, 0.2, 0.5, 1, 2, 5, 10, 30, 60 }) if (c >= s) return c; return 60; }
    double LabelStep() { var s = 70 / Pps; foreach (var c in new[] { 0.05, 0.1, 0.2, 0.5, 1, 2, 5, 10, 30, 60, 120 }) if (c >= s) return c; return 120; }

    // drag state
    List<(int idx, double t0)> _drag; double _dragX0; bool _dragMoved; double _dragDt;
    bool _scrubbing;
    (int seg, int k, double t0)? _sdrag; double _sdragT, _sdragX0; bool _sdragMoved;
    string _dragRow;                                   // the animated object whose keys _drag moves (null: the Arm)
    (string oid, int seg, int k, double t0)? _rdrag;  // an Animate sample frame being dragged

    int RowAt(Point p)
    {
        if (p.Y < RulerH || p.Y < RowY(1)) return -1;
        for (int r = 0; r < Rows.Count; r++) if (p.Y < RowY(r + 2)) return r;
        return -2;
    }

    int? RowKeyAt(int r, Point p)
    {
        int? best = null; double bd = 11;
        foreach (var kf in ((Rows[r]["anim"] as JsonObject)?["keys"] as JsonArray ?? new()).OfType<JsonObject>())
        {
            var d = Math.Abs(TimeToX(N(kf["t"])) - p.X);
            if (d < bd) { bd = d; best = (int)N(kf["index"]); }
        }
        return best;
    }

    (int seg, int k, double t)? RowSampleAt(int r, Point p)
    {
        if (!ShowSamples) return null;
        foreach (var sm in ((Rows[r]["anim"] as JsonObject)?["samples"] as JsonArray ?? new()).OfType<JsonObject>())
            if (Math.Abs(TimeToX(N(sm["t"])) - p.X) < 4.5) return ((int)N(sm["seg"]), (int)N(sm["k"]), N(sm["t"]));
        return null;
    }

    JsonObject RowHopAt(int r, Point p)
    {
        foreach (var hp in ((Rows[r]["anim"] as JsonObject)?["hops"] as JsonArray ?? new()).OfType<JsonObject>())
        {
            double x0 = TimeToX(N(hp["t0"])), x1 = TimeToX(N(hp["t1"]));
            if (p.X >= Math.Min(x0, x1) - 1 && p.X <= Math.Max(x0, x1) + 1) return hp;
        }
        return null;
    }

    public override void Render(DrawingContext ctx)
    {
        try { RenderInner(ctx); }
        catch (Exception e) { ArcsSim.Log.Info("timeline render: " + e); }
    }

    void RenderInner(DrawingContext ctx)
    {
        var w = Bounds.Width; var h = Bounds.Height;
        ScrollY = Math.Clamp(ScrollY, 0, MaxScrollY);
        ctx.FillRectangle(new SolidColorBrush(C("#1a1a1a")), new Rect(0, 0, w, h));
        // lanes
        ctx.FillRectangle(new SolidColorBrush(C("#222222")), new Rect(LanesX, RowY(0), LanesW, RowH(0)));
        ctx.FillRectangle(new SolidColorBrush(C("#1b1b1b")), new Rect(LanesX, RowY(0) + TrackH, LanesW, TrackH));
        ctx.DrawLine(new Pen(Brushes.Black, 1), new Point(0, RowY(1) + 0.5), new Point(w, RowY(1) + 0.5));
        for (int r = 0; r < Rows.Count; r++)
        {
            ctx.FillRectangle(new SolidColorBrush(C(r % 2 == 0 ? "#1e1e1e" : "#202020")), new Rect(LanesX, RowY(r + 1), LanesW, RowH(r + 1)));
            if (HasSpeedLane(r + 1)) ctx.FillRectangle(new SolidColorBrush(C("#1b1b1b")), new Rect(LanesX, RowY(r + 1) + TrackH, LanesW, TrackH));
            ctx.DrawLine(new Pen(Brushes.Black, 1), new Point(0, RowY(r + 2) + 0.5), new Point(w, RowY(r + 2) + 0.5));
        }
        ctx.FillRectangle(new SolidColorBrush(C("#1b1b1b")), new Rect(LanesX, 0, LanesW, RulerH));
        using (ctx.PushClip(new Rect(LanesX, 0, LanesW, h)))
        {
            double step = TickStep(), lastT = XToTime(w), firstT = Math.Max(0, Math.Floor(ScrollX / step) * step);
            for (double t = firstT; t <= lastT + step * 0.5; t = Math.Round((t + step) / step) * step)
            {
                double x = Math.Round(TimeToX(t)) + 0.5;
                bool major = Math.Abs(t - Math.Round(t)) < 1e-6, tenth = Math.Abs(t / 0.1 - Math.Round(t / 0.1)) < 1e-6;
                ctx.DrawLine(new Pen(new SolidColorBrush(C(major ? "#787878" : tenth ? "#3f3f3f" : "#282828")), 1), new Point(x, major ? 14 : tenth ? 18 : 22), new Point(x, RulerH));
                if (major) ctx.DrawLine(new Pen(new SolidColorBrush(C("#2f2f2f")), 1), new Point(x, RulerH), new Point(x, RowY(1 + Rows.Count)));
            }
            double ls = LabelStep();
            for (double t = Math.Max(0, Math.Floor(ScrollX / ls) * ls); t <= lastT + 1e-9; t = Math.Round((t + ls) / ls) * ls)
            {
                var ft = new FormattedText(Fmt(t, ls) + "s", CultureInfo.InvariantCulture, FlowDirection.LeftToRight, Tf, 10, new SolidColorBrush(C("#c8c8c8")));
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
                var col = Locked ? C("#595959") : KfColor.GetValueOrDefault(st, KfColor["uncalc"]);
                ctx.DrawLine(new Pen(new SolidColorBrush(col), 5), new Point(TimeToX(a), cy), new Point(TimeToX(b), cy));
            }
            // sample frames
            if (ShowSamples)
                foreach (var sm in Samples.OfType<JsonObject>())
                {
                    if (sm["t"] == null) continue;
                    double x = TimeToX(_sdrag is (int ds, int dk, _) && ds == (int)N(sm["seg"]) && dk == (int)N(sm["index"]) ? _sdragT : N(sm["t"]));
                    if (x < LanesX - 10 || x > w + 10) continue;
                    var st = sm["status"]?.ToString() ?? "ok";
                    var col = Locked ? C("#595959") : KfColor.GetValueOrDefault(st, C("#989898"));
                    bool sel = SelectedSample is (int s, int k) && (int)N(sm["seg"]) == s && (int)N(sm["index"]) == k;
                    ctx.DrawEllipse(new SolidColorBrush(col), sel ? new Pen(Brushes.White, 2) : null, new Point(x, cy), 4.5, 4.5);
                }
            // placed saved paths (clips) under the pointer: a see-through bar, its keyframes and frames on top
            DrawClips(ctx, true);
            DrawPauses(ctx, true);
            // keyframes
            foreach (var kf in Keyframes.OfType<JsonObject>())
            {
                if (kf["t"] == null) continue;
                int idx = (int)N(kf["index"]);
                double t = N(kf["t"]);
                if (_drag != null && _drag.Any(d => d.idx == idx)) t = Math.Max(0, _drag.First(d => d.idx == idx).t0 + _dragDt);
                double x = TimeToX(t);
                var st = Backend.B(kf["force_fk"]) ? "force_fk" : kf["status"]?.ToString() ?? "unbaked";
                var col = Locked ? C("#6d6d6d") : KfColor.GetValueOrDefault(st, KfColor["unbaked"]);
                var geo = new StreamGeometry();
                using (var g = geo.Open()) { g.BeginFigure(new Point(x, cy - 12), true); g.LineTo(new Point(x + 11, cy)); g.LineTo(new Point(x, cy + 12)); g.LineTo(new Point(x - 11, cy)); g.EndFigure(true); }
                Pen pen = SelectedKeys.Contains(idx) ? new Pen(new SolidColorBrush(C("#dfbf55")), 3) : Math.Abs(t - Playhead) < 1e-4 ? new Pen(Brushes.White, 2) : null;
                ctx.DrawGeometry(new SolidColorBrush(col), pen, geo);
            }
            // the other clips: solid blocks covering their keyframes and frames
            DrawClips(ctx, false);
            DrawPauses(ctx, false);   // pauses: one block per stop (TimelineControl.Pauses.cs)
            // Animate rows
            for (int r = 0; r < Rows.Count; r++)
            {
                double ly = RowY(r + 1) + TrackH / 2;
                if (IsLookRow(r)) { DrawLookRow(ctx, r, ly); continue; }
                if (IsAudioRow(r)) { DrawAudioRow(ctx, r); continue; }
                if (IsRecRow(r))
                {
                    // shaded where the camera records: from a start key to the next stop key (or the end)
                    var ks = ((Rows[r]["anim"] as JsonObject)?["keys"] as JsonArray ?? new()).OfType<JsonObject>().OrderBy(k => N(k["t"])).ToList();
                    double? on = null;
                    foreach (var k in ks)
                    {
                        bool rec = k["status"]?.ToString() == "ok";
                        if (rec && on == null) on = N(k["t"]);
                        else if (!rec && on is double a) { ctx.FillRectangle(new SolidColorBrush(C("#5fb984"), 0.18), new Rect(TimeToX(a), ly - 8, Math.Max(0, TimeToX(N(k["t"])) - TimeToX(a)), 16)); on = null; }
                    }
                    if (on is double a2) ctx.FillRectangle(new SolidColorBrush(C("#5fb984"), 0.18), new Rect(TimeToX(a2), ly - 8, Math.Max(0, w - TimeToX(a2)), 16));
                }
                var an = Rows[r]["anim"] as JsonObject; if (an == null) continue;
                string oid = Rows[r]["oid"]?.ToString(); double ry = ly;
                foreach (var hp in (an["hops"] as JsonArray ?? new()).OfType<JsonObject>())
                {
                    double a = N(hp["t0"]), b = N(hp["t1"]); if (b <= a + 1e-6) continue;
                    var col = Locked ? C("#595959") : KfColor.GetValueOrDefault(hp["status"]?.ToString() ?? "ok", KfColor["uncalc"]);
                    ctx.DrawLine(new Pen(new SolidColorBrush(col), 4), new Point(TimeToX(a), ry), new Point(TimeToX(b), ry));
                }
                if (ShowSamples)
                    foreach (var sm in (an["samples"] as JsonArray ?? new()).OfType<JsonObject>())
                    {
                        bool dragging = _rdrag is var (ro, rs, rk, _) && ro == oid && rs == (int)N(sm["seg"]) && rk == (int)N(sm["k"]);
                        double x = TimeToX(dragging ? _sdragT : N(sm["t"]));
                        if (x < LanesX - 10 || x > w + 10) continue;
                        var col = Locked ? C("#595959") : KfColor.GetValueOrDefault(sm["status"]?.ToString() ?? "ok", C("#989898"));
                        ctx.DrawEllipse(new SolidColorBrush(col), null, new Point(x, ry), 3.5, 3.5);
                    }
                foreach (var kf in (an["keys"] as JsonArray ?? new()).OfType<JsonObject>())
                {
                    int idx = (int)N(kf["index"]); double t = N(kf["t"]);
                    if (_drag != null && _dragRow == oid && _drag.Any(d => d.idx == idx)) t = Math.Max(0, _drag.First(d => d.idx == idx).t0 + _dragDt);
                    double x = TimeToX(t);
                    var st = kf["status"]?.ToString() ?? "ok";
                    var col = Locked ? C("#6d6d6d") : KfColor.GetValueOrDefault(st, KfColor["unbaked"]);
                    var geo = new StreamGeometry();
                    using (var g = geo.Open()) { g.BeginFigure(new Point(x, ry - 10), true); g.LineTo(new Point(x + 9, ry)); g.LineTo(new Point(x, ry + 10)); g.LineTo(new Point(x - 9, ry)); g.EndFigure(true); }
                    bool sel = SelRowOid == oid && SelRowKeys.Contains(idx);
                    bool live = kf["live"] is JsonNode lv && lv.GetValueKind() == System.Text.Json.JsonValueKind.True;   // a "real pose at run" gimbal frame: hollow
                    ctx.DrawGeometry(live ? new SolidColorBrush(C("#1e1e1e")) : new SolidColorBrush(col), sel ? new Pen(new SolidColorBrush(C("#dfbf55")), 3) : live ? new Pen(new SolidColorBrush(col), 2) : null, geo);
                }
            }
            DrawSpeedLanes(ctx, w);
            // playhead
            double px = Math.Round(TimeToX(Playhead)) + 0.5;
            ctx.DrawLine(new Pen(new SolidColorBrush(C("#dfdfdf")), 1.5), new Point(px, 0), new Point(px, h));
            var head = new StreamGeometry();
            using (var g = head.Open()) { g.BeginFigure(new Point(px - 6, 0), true); g.LineTo(new Point(px + 6, 0)); g.LineTo(new Point(px + 6, 8)); g.LineTo(new Point(px, 14)); g.LineTo(new Point(px - 6, 8)); g.EndFigure(true); }
            ctx.DrawGeometry(new SolidColorBrush(C("#dfdfdf")), null, head);
        }
        if (DropHint is double dh)
        {
            double dx = Math.Round(TimeToX(dh)) + 0.5;
            ctx.DrawLine(new Pen(new SolidColorBrush(C("#5fb984")), 2, new DashStyle(new double[] { 3, 2 }, 0)), new Point(dx, RulerH), new Point(dx, h));
            var lab = new FormattedText($"place at {dh.ToString("0.00", CultureInfo.InvariantCulture)} s", CultureInfo.InvariantCulture, FlowDirection.LeftToRight, Tf, 10.5, new SolidColorBrush(C("#5fb984")));
            ctx.DrawText(lab, new Point(dx + 5, RulerH + 2));
        }
        // names column
        DrawRulerOnTop(ctx, w, h);
        ctx.FillRectangle(new SolidColorBrush(C("#1b1b1b")), new Rect(0, 0, NamesW, RulerH));
        ctx.FillRectangle(new SolidColorBrush(C("#222222")), new Rect(0, RowY(0), NamesW, RowH(0)));
        ctx.FillRectangle(new SolidColorBrush(C("#1a1a1a")), new Rect(0, RowY(1 + Rows.Count), NamesW, Math.Max(0, h - RowY(1 + Rows.Count))));
        ctx.DrawLine(new Pen(Brushes.Black, 1), new Point(NamesW - 0.5, 0), new Point(NamesW - 0.5, h));
        var name = new FormattedText(ArmLabel, CultureInfo.InvariantCulture, FlowDirection.LeftToRight, Tf, 11.5, new SolidColorBrush(C("#c0c0c0")));
        ctx.DrawText(name, new Point(10, RowY(0) + RowH(0) / 2 - name.Height / 2));
        for (int r = 0; r < Rows.Count; r++)
        {
            double y = RowY(r + 1);
            double rh = RowH(r + 1);
            ctx.FillRectangle(new SolidColorBrush(C(r % 2 == 0 ? "#1e1e1e" : "#202020")), new Rect(0, y, NamesW, rh));
            ctx.DrawLine(new Pen(Brushes.Black, 1), new Point(0, y + rh + 0.5), new Point(NamesW, y + rh + 0.5));
            bool gim = IsGimbalRow(r), arm = IsArmRow(r);
            if (IsAudioRow(r)) { DrawAudioName(ctx, r, y); continue; }
            if (IsLookRow(r) || IsRecRow(r))
            {
                bool dev = IsDevRow(r), look = IsLookRow(r);
                var tn = new FormattedText((look ? "◎ " : dev ? "▭ " : "● ") + (Rows[r]["name"]?.ToString() ?? ""), CultureInfo.InvariantCulture, FlowDirection.LeftToRight, Tf, 11, new SolidColorBrush(C(look ? "#9db8ff" : "#c0c0c0")));
                using (ctx.PushClip(new Rect(0, y, NamesW - (look ? 8 : dev ? 84 : 62), TrackH))) ctx.DrawText(tn, new Point(10, y + TrackH / 2 - tn.Height / 2));
                if (!look)
                {
                    GlyphButton(ctx, RowPlus(r, "real"), C(!Locked ? "#2f9e57" : "#2f4a38"), "▶");
                    GlyphButton(ctx, RowPlus(r, "sim"), C(!Locked ? "#c24444" : "#4a2f2f"), "❚❚");
                    if (dev) GlyphButton(ctx, DevDel(r), C("#3e3e3e"), "✕");
                }
                continue;
            }
            if (arm)
            {
                var an2 = new FormattedText(Rows[r]["name"]?.ToString() ?? "", CultureInfo.InvariantCulture, FlowDirection.LeftToRight, Tf, 11.5, new SolidColorBrush(C("#a3a3a3")));
                using (ctx.PushClip(new Rect(0, y, NamesW - 8, TrackH))) ctx.DrawText(an2, new Point(10, y + TrackH / 2 - an2.Height / 2));
                continue;
            }
            var rn = new FormattedText((gim ? "◇ " : "◆ ") + (Rows[r]["name"]?.ToString() ?? ""), CultureInfo.InvariantCulture, FlowDirection.LeftToRight, Tf, 11, new SolidColorBrush(C(gim ? "#5fd6cb" : "#b9a3e8")));
            using (ctx.PushClip(new Rect(0, y, NamesW - (gim ? 62 : 40), rh))) ctx.DrawText(rn, new Point(10, y + rh / 2 - rn.Height / 2));
            bool rok = Rows[r]["real_ok"] is JsonNode ro && ro.GetValueKind() == System.Text.Json.JsonValueKind.True;
            if (gim) PlusButton(ctx, RowPlus(r, "real"), C(rok && !Locked ? "#d98a45" : "#3a3a3a"));
            PlusButton(ctx, RowPlus(r, "sim"), C(!Locked ? "#5791db" : "#3a3a3a"));
        }
        PlusButton(ctx, RealPlus, C(RealOk && !Locked ? "#d98a45" : "#3a3a3a"));
        PlusButton(ctx, SimPlus, C(!Locked ? "#5791db" : "#3a3a3a"));
        if (DevMode) PlusButton(ctx, DevAddRect, C(!Locked ? "#636363" : "#3e3e3e"));
        ctx.FillRectangle(new SolidColorBrush(C("#1b1b1b")), new Rect(0, 0, NamesW, RulerH));
        ctx.DrawLine(new Pen(Brushes.Black, 1), new Point(NamesW - 0.5, 0), new Point(NamesW - 0.5, RulerH));
    }

    /// <summary>The ruler again over rows scrolled up under it: ticks, labels and the playhead's head.</summary>
    void DrawRulerOnTop(DrawingContext ctx, double w, double h)
    {
        if (ScrollY <= 0) return;
        ctx.FillRectangle(new SolidColorBrush(C("#1b1b1b")), new Rect(LanesX, 0, LanesW, RulerH));
        using (ctx.PushClip(new Rect(LanesX, 0, LanesW, RulerH)))
        {
            double step = TickStep(), lastT = XToTime(w), firstT = Math.Max(0, Math.Floor(ScrollX / step) * step);
            for (double t = firstT; t <= lastT + step * 0.5; t = Math.Round((t + step) / step) * step)
            {
                double x = Math.Round(TimeToX(t)) + 0.5;
                bool major = Math.Abs(t - Math.Round(t)) < 1e-6, tenth = Math.Abs(t / 0.1 - Math.Round(t / 0.1)) < 1e-6;
                ctx.DrawLine(new Pen(new SolidColorBrush(C(major ? "#787878" : tenth ? "#3f3f3f" : "#282828")), 1), new Point(x, major ? 14 : tenth ? 18 : 22), new Point(x, RulerH));
            }
            double ls = LabelStep();
            for (double t = Math.Max(0, Math.Floor(ScrollX / ls) * ls); t <= lastT + 1e-9; t = Math.Round((t + ls) / ls) * ls)
            {
                var ft = new FormattedText(Fmt(t, ls) + "s", CultureInfo.InvariantCulture, FlowDirection.LeftToRight, Tf, 10, new SolidColorBrush(C("#c8c8c8")));
                ctx.DrawText(ft, new Point(TimeToX(t) - ft.Width / 2, 3));
            }
            double px = Math.Round(TimeToX(Playhead)) + 0.5;
            ctx.DrawLine(new Pen(new SolidColorBrush(C("#dfdfdf")), 1.5), new Point(px, 0), new Point(px, RulerH));
            var head = new StreamGeometry();
            using (var g = head.Open()) { g.BeginFigure(new Point(px - 6, 0), true); g.LineTo(new Point(px + 6, 0)); g.LineTo(new Point(px + 6, 8)); g.LineTo(new Point(px, 14)); g.LineTo(new Point(px - 6, 8)); g.EndFigure(true); }
            ctx.DrawGeometry(new SolidColorBrush(C("#dfdfdf")), null, head);
        }
        ctx.DrawLine(new Pen(Brushes.Black, 1), new Point(0, RulerH - 0.5), new Point(w, RulerH - 0.5));
    }

    static void GlyphButton(DrawingContext ctx, Rect r, Color c, string glyph)
    {
        ctx.FillRectangle(new SolidColorBrush(c), r, 3);
        var g = new FormattedText(glyph, CultureInfo.InvariantCulture, FlowDirection.LeftToRight, Tf, 8.5, Brushes.White);
        ctx.DrawText(g, new Point(r.Center.X - g.Width / 2, r.Center.Y - g.Height / 2));
    }

    static string LookLabel(JsonObject bar)
    {
        var tool = bar["tool"]?.ToString();
        bool off = (bar["offset"] as JsonArray ?? new()).Concat(bar["pos_offset"] as JsonArray ?? new()).Any(v => Math.Abs(N(v)) > 1e-9);
        return (bar["name"]?.ToString() ?? "") + (!string.IsNullOrEmpty(tool) ? " · " + tool : off ? " · offset" : "");
    }

    static string LookHint(JsonObject bar)
    {
        var ci = CultureInfo.InvariantCulture;
        if (Backend.B(bar["blend"]))
            return $"Look At blend  {bar["from"]} → {bar["to"]}\n{N(bar["t0"]).ToString("0.00", ci)} – {N(bar["t1"]).ToString("0.00", ci)} s\ndrag its ends to start / end the turn; bake to apply";
        string V(JsonNode n) => string.Join(", ", (n as JsonArray ?? new()).Select(v => N(v).ToString("0.###", ci)));
        return $"Look At {bar["name"]}\n{N(bar["t0"]).ToString("0.00", ci)} – {N(bar["t1"]).ToString("0.00", ci)} s"
            + (string.IsNullOrEmpty(bar["tool"]?.ToString()) ? "" : $"\ntool  {bar["tool"]}") + $"\npos offset  {V(bar["pos_offset"])}\nrot offset  {V(bar["offset"])}";
    }

    static void GButton(DrawingContext ctx, Rect r)
    {
        var bg = new LinearGradientBrush { StartPoint = new RelativePoint(0, 0, RelativeUnit.Relative), EndPoint = new RelativePoint(1, 1, RelativeUnit.Relative), GradientStops = { new GradientStop(C("#393939"), 0), new GradientStop(C("#2a2a2a"), 1) } };
        ctx.DrawRectangle(bg, new Pen(new SolidColorBrush(C("#4d4d4d")), 1), r.Deflate(0.5), 4, 4);
    }

    static void PlusButton(DrawingContext ctx, Rect r, Color c)
    {
        GButton(ctx, r); if (c.R == c.G && c.G == c.B) c = C("#6a6a6a");
        var p = new Pen(new SolidColorBrush(c), 1.8);
        ctx.DrawLine(p, new Point(r.Center.X - 4, r.Center.Y), new Point(r.Center.X + 4, r.Center.Y));
        ctx.DrawLine(p, new Point(r.Center.X, r.Center.Y - 4), new Point(r.Center.X, r.Center.Y + 4));
    }

    static string Fmt(double t, double step) => step >= 1 ? t.ToString("0", CultureInfo.InvariantCulture) : step >= 0.1 ? t.ToString("0.0", CultureInfo.InvariantCulture) : t.ToString("0.00", CultureInfo.InvariantCulture);

    List<(string cid, List<JsonObject> grp)> ClipGroups() => Keyframes.OfType<JsonObject>()
        .Where(k => !string.IsNullOrEmpty(k["clip_id"]?.ToString()) && k["t"] != null)
        .GroupBy(k => k["clip_id"].ToString()).Select(g => (g.Key, g.OrderBy(k => N(k["t"])).ToList())).ToList();

    Rect ClipRect(List<JsonObject> grp)
    {
        double Tk(JsonObject k) { int i = (int)N(k["index"]); double t = N(k["t"]); return _drag != null && _drag.Any(d => d.idx == i) ? Math.Max(0, _drag.First(d => d.idx == i).t0 + _dragDt) : t; }
        double x0 = TimeToX(Tk(grp[0])), x1 = TimeToX(Tk(grp[^1]));
        return new Rect(Math.Min(x0, x1), ArmCy - 11, Math.Max(18, Math.Abs(x1 - x0)), 22);
    }

    /// <summary>Placed saved paths: a solid block with the path's name by default; the one under the pointer (or being
    /// dragged / selected) opens up, see-through, so its keyframes and frames show.</summary>
    void DrawClips(DrawingContext ctx, bool open)
    {
        double cy = ArmCy;
        foreach (var (cid, grp) in ClipGroups())
        {
            bool isOpen = cid == _hoverClip || (_drag != null && grp.Any(k => _drag.Any(d => d.idx == (int)N(k["index"]))));
            if (isOpen != open) continue;
            var r = ClipRect(grp);
            string st = grp.All(k => k["status"]?.ToString() == "ok") ? "ok" : grp.Any(k => k["status"]?.ToString() == "fail") ? "fail"
                : grp.Any(k => k["status"]?.ToString() == "too_fast") ? "too_fast" : "unbaked";
            var col = KfColor.GetValueOrDefault(st, C("#c0c0c0")); if (st == "unbaked") col = C("#c0c0c0");
            if (Locked) col = C("#6d6d6d");
            bool sel = grp.Any(k => SelectedKeys.Contains((int)N(k["index"])));
            if (!open) r = new Rect(r.X - 12, cy - 13, r.Width + 24, 26);   // cover the end keyframes' diamonds too
            ctx.DrawRectangle(new SolidColorBrush(col, open ? 0.55 : 1.0), sel ? new Pen(new SolidColorBrush(C("#dfbf55")), 2) : null, r, 6, 6);
            var cname = new FormattedText(grp[0]["clip_name"]?.ToString() ?? "path", CultureInfo.InvariantCulture, FlowDirection.LeftToRight, Tf, 10.5, new SolidColorBrush(C("#1e1e1e")));
            using (ctx.PushClip(r)) ctx.DrawText(cname, new Point(r.X + 8, cy - cname.Height / 2));
        }
    }
    string _hoverClip;

    string ClipAt(Point p) => ClipGroups().FirstOrDefault(g => ClipRect(g.grp).Contains(p)).cid;

    JsonObject KeyJson(int idx) => Keyframes.OfType<JsonObject>().FirstOrDefault(k => (int)N(k["index"]) == idx);

    void StartGroupDrag(string cid, int idx, Point p, IPointer ptr)
    {
        var grp = Keyframes.OfType<JsonObject>().Where(k => k["clip_id"]?.ToString() == cid && k["t"] != null).ToList();
        var ids = grp.Select(k => (int)N(k["index"])).ToList();
        GroupSelected?.Invoke(ids, idx);
        SelectedKeys = ids.ToHashSet();
        if (Locked) return;
        _drag = grp.Select(k => ((int)N(k["index"]), N(k["t"]))).ToList();
        _dragX0 = p.X; _dragMoved = false; _dragDt = 0;
        ptr.Capture(this);
        InvalidateVisual();
    }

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
        JsonObject hop = null;
        if (SpeedHint(p)) return;
        if (RowAt(p) is int lkr && IsLookRow(lkr))
        {
            JsonObject bar = null;
            foreach (var b in (Rows[lkr]["bars"] as JsonArray ?? new()).OfType<JsonObject>())
            {
                double x0 = TimeToX(N(b["t0"])), x1 = TimeToX(N(b["t1"]));
                bool single = b["single"] is JsonNode sg && sg.GetValueKind() == System.Text.Json.JsonValueKind.True;
                double lo = single ? x0 - 5 : Math.Min(x0, x1), hi = single ? x0 + 5 : Math.Max(Math.Max(x0, x1), lo + 18);
                if (p.X >= lo && p.X <= hi) bar = b;
            }
            if (ReferenceEquals(bar, _hintHop)) return;
            _hintHop = bar; ToolTip.SetIsOpen(this, false);
            if (bar == null) { ToolTip.SetTip(this, null); return; }
            ToolTip.SetTip(this, new TextBlock { Text = LookHint(bar), FontFamily = new FontFamily("Consolas, Menlo, monospace"), FontSize = 11.5 });
            ToolTip.SetPlacement(this, PlacementMode.Pointer); ToolTip.SetIsOpen(this, true);
            return;
        }
        if (RowAt(p) is int hr && hr >= 0 && !IsArmRow(hr) && !IsRecRow(hr))
        {
            if (_drag == null && !_scrubbing && RowKeyAt(hr, p) == null && RowHopAt(hr, p) is JsonObject rh) hop = rh;
            if (ReferenceEquals(hop, _hintHop)) return;
            _hintHop = hop; ToolTip.SetIsOpen(this, false);
            if (hop == null) { ToolTip.SetTip(this, null); return; }
            var ci = CultureInfo.InvariantCulture;
            ToolTip.SetTip(this, new TextBlock
            {
                Text = $"{N(hop["t0"]).ToString("0.00", ci)} – {N(hop["t1"]).ToString("0.00", ci)} s\nspeed   {N(hop["v"]).ToString("0.000", ci)} m/s\nturn    {N(hop["w"]).ToString("0.0", ci)} °/s" + (hop["status"]?.ToString() == "too_fast" ? "\nover the object's max speed" : hop["status"]?.ToString() == "unbaked" ? "\nnot baked" : ""),
                FontFamily = new FontFamily("Consolas, Menlo, monospace"), FontSize = 11.5,
            });
            ToolTip.SetPlacement(this, PlacementMode.Pointer); ToolTip.SetIsOpen(this, true);
            return;
        }
        hop = _drag == null && !_scrubbing && KeyAt(p) == null ? HopAt(p) : null;
        if (ReferenceEquals(hop, _hintHop)) return;
        _hintHop = hop;
        ToolTip.SetIsOpen(this, false);
        if (hop == null) { ToolTip.SetTip(this, null); return; }
        ToolTip.SetTip(this, new TextBlock { Text = HopHint(hop), FontFamily = new FontFamily("Consolas, Menlo, monospace"), FontSize = 11.5 });
        ToolTip.SetPlacement(this, PlacementMode.Pointer);
        ToolTip.SetIsOpen(this, true);
    }

    protected override void OnPointerExited(PointerEventArgs e) { base.OnPointerExited(e); if (_hoverClip != null || _hoverPause != null) { _hoverClip = null; _hoverPause = null; InvalidateVisual(); } _hintHop = null; ToolTip.SetIsOpen(this, false); ToolTip.SetTip(this, null); }

    double SnapT(double t) => SnapTime(t);

    protected override void OnPointerPressed(PointerPressedEventArgs e)
    {
        Focus();
        var pt = e.GetCurrentPoint(this); var p = pt.Position;
        if (NearNamesEdge(p) && pt.Properties.IsLeftButtonPressed) { _resizingNames = true; e.Pointer.Capture(this); return; }
        if (RowAt(p) is int ar && IsArmRow(ar)) { ArmRowClicked?.Invoke(Rows[ar]["arm"]?.ToString()); return; }
        if (p.X < NamesW)
        {
            if (AudioNamePressed(p)) return;
            if (RealPlus.Inflate(3).Contains(p) && RealOk && !Locked) AddWaypoint?.Invoke("real");
            else if (SimPlus.Inflate(3).Contains(p) && !Locked) AddWaypoint?.Invoke("sim");
            else if (DevMode && !Locked && DevAddRect.Inflate(3).Contains(p)) DevTrackAdd?.Invoke();
            else if (!Locked)
                for (int r = 0; r < Rows.Count; r++)
                {
                    if (IsArmRow(r) || IsLookRow(r)) continue;
                    if (IsRecRow(r))
                    {
                        if (RowPlus(r, "real").Inflate(3).Contains(p)) RecKeyClicked?.Invoke(Rows[r]["oid"]?.ToString(), true);
                        else if (RowPlus(r, "sim").Inflate(3).Contains(p)) RecKeyClicked?.Invoke(Rows[r]["oid"]?.ToString(), false);
                        else if (IsDevRow(r) && DevDel(r).Inflate(3).Contains(p)) DevTrackDelete?.Invoke(Rows[r]["oid"]?.ToString());
                        continue;
                    }
                    if (IsGimbalRow(r) && RowPlus(r, "real").Inflate(3).Contains(p)) RowPlusClicked?.Invoke(Rows[r]["oid"]?.ToString(), "real");
                    else if (RowPlus(r, "sim").Inflate(3).Contains(p)) RowPlusClicked?.Invoke(Rows[r]["oid"]?.ToString(), "sim");
                }
            return;
        }
        if (SpeedPressed(p, pt, e)) return;
        if (AudioPressed(RowAt(p), p, pt, e)) return;
        if (RowAt(p) is int lr && IsLookRow(lr)) { LookPressed(lr, p, pt, e); return; }
        if (RowAt(p) is int row && row >= 0)
        {
            string oid = Rows[row]["oid"]?.ToString();
            var rk = RowKeyAt(row, p);
            if (pt.Properties.IsRightButtonPressed)
            {
                if (rk is int rki && !(SelRowOid == oid && SelRowKeys.Contains(rki))) { SelRowOid = oid; SelRowKeys = new() { rki }; RowKeySelected?.Invoke(oid, rki, "replace"); }
                ShowRowMenu(oid, XToTime(p.X), rk != null || (SelRowOid == oid && SelRowKeys.Count > 0), IsGimbalRow(row), IsRecRow(row));
                return;
            }
            if (rk is int ki2)
            {
                var mods = e.KeyModifiers;
                bool add = mods.HasFlag(KeyModifiers.Control) || mods.HasFlag(KeyModifiers.Meta);
                if (SelRowOid != oid) SelRowKeys.Clear();
                SelRowOid = oid;
                if (add) { if (!SelRowKeys.Remove(ki2)) SelRowKeys.Add(ki2); }
                else if (!SelRowKeys.Contains(ki2)) SelRowKeys = new() { ki2 };
                RowKeySelected?.Invoke(oid, ki2, add ? "add" : "replace");
                InvalidateVisual();
                if (Locked) return;
                var keys = ((Rows[row]["anim"] as JsonObject)?["keys"] as JsonArray ?? new()).OfType<JsonObject>();
                _drag = keys.Where(k => SelRowKeys.Contains((int)N(k["index"]))).Select(k => ((int)N(k["index"]), N(k["t"]))).ToList();
                _dragRow = oid; _dragX0 = p.X; _dragMoved = false; _dragDt = 0;
                e.Pointer.Capture(this);
                return;
            }
            if (RowSampleAt(row, p) is (int rs, int rkk, double rt) && !Locked)
            {
                _rdrag = (oid, rs, rkk, rt); _sdragT = rt; _sdragX0 = p.X; _sdragMoved = false;
                e.Pointer.Capture(this);
                return;
            }
            SelRowKeys.Clear();
            _scrubbing = true; e.Pointer.Capture(this);
            PlayheadSet?.Invoke(Math.Max(0, SnapT(XToTime(p.X))));
            return;
        }
        if (pt.Properties.IsRightButtonPressed)
        {
            var k = KeyAt(p);
            MenuClip = ClipAt(p) ?? (k is int kc ? KeyJson(kc)?["clip_id"]?.ToString() : null);
            if (k is int ki && !SelectedKeys.Contains(ki)) KeySelected?.Invoke(ki, "replace");
            else if (k == null && MenuClip != null)
            {
                var ids = Keyframes.OfType<JsonObject>().Where(x => x["clip_id"]?.ToString() == MenuClip).Select(x => (int)N(x["index"])).ToList();
                GroupSelected?.Invoke(ids, ids[0]); SelectedKeys = ids.ToHashSet();
            }
            ShowMenu(p, XToTime(p.X), k != null || SelectedKeys.Count > 0, k ?? (SelectedKeys.Count > 0 ? SelectedKeys.Min() : null));
            return;
        }
        if (p.Y < RulerH) { _scrubbing = true; e.Pointer.Capture(this); PlayheadSet?.Invoke(Math.Max(0, SnapT(XToTime(p.X)))); return; }
        var hitKey = KeyAt(p); var hitClip = ClipAt(p);
        var hitKj = hitKey is int hk ? KeyJson(hk) : null;
        if (hitClip != null && !(hitKj != null && hitKj["clip_id"]?.ToString() == hitClip && !Backend.B(hitKj["clip_locked"])))
        {
            // a placed path's bar (or one of its locked keyframes): the whole clip, dragged as one
            StartGroupDrag(hitClip, hitKey ?? (int)N(Keyframes.OfType<JsonObject>().First(x => x["clip_id"]?.ToString() == hitClip)["index"]), p, e.Pointer);
            return;
        }
        if (PausePressed(p, e)) return;   // a pause block: its stop, dragged in time as one
        if (hitKey is int idx)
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
        if (SampleAt(p) is (int s, int kk))
        {
            SampleSelected?.Invoke(s, kk);
            SelectedSample = (s, kk);
            var sj = Samples.OfType<JsonObject>().First(x => (int)N(x["seg"]) == s && (int)N(x["index"]) == kk);
            if (!Locked && Backend.B(sj["manual"]))   // frames move by hand only in the Manual profile
            {
                double t0 = N(sj["t"]);
                _sdrag = (s, kk, t0); _sdragT = t0; _sdragX0 = p.X; _sdragMoved = false;
                e.Pointer.Capture(this);
            }
            return;
        }
        _scrubbing = true; e.Pointer.Capture(this);
        PlayheadSet?.Invoke(Math.Max(0, SnapT(XToTime(p.X))));
    }

    protected override void OnPointerMoved(PointerEventArgs e)
    {
        var p = e.GetPosition(this);
        if (_resizingNames) { NamesW = Math.Clamp(p.X, 120, Math.Max(130, Math.Min(480, Bounds.Width - 120))); NamesWChanged?.Invoke(NamesW, false); InvalidateVisual(); return; }
        Cursor = NearNamesEdge(p) ? new Cursor(StandardCursorType.SizeWestEast) : Cursor.Default;
        var hc = p.Y >= RowY(0) && p.Y < RowY(0) + TrackH ? ClipGroups().FirstOrDefault(g => { var r = ClipRect(g.grp); return p.X >= r.X - 12 && p.X <= r.Right + 12; }).cid : null;
        if (hc != _hoverClip) { _hoverClip = hc; InvalidateVisual(); }
        UpdateHoverPause(p);
        UpdateHint(p);
        if (SpeedMoved(p)) return;
        if (AudioMoved(p)) return;
        if (_scrubbing) { PlayheadSet?.Invoke(Math.Max(0, SnapT(XToTime(p.X)))); return; }
        if (_rdrag is (string, int, int, double t0r))
        {
            if (Math.Abs(p.X - _sdragX0) > 3) _sdragMoved = true;
            if (_sdragMoved) { _sdragT = Math.Max(0, SnapT(t0r + (p.X - _sdragX0) / Pps)); InvalidateVisual(); }
            return;
        }
        if (_sdrag is (int, int, double t0s))
        {
            if (Math.Abs(p.X - _sdragX0) > 3) _sdragMoved = true;
            if (!_sdragMoved) return;
            _sdragT = Math.Max(0, SnapT(t0s + (p.X - _sdragX0) / Pps));
            InvalidateVisual();
            return;
        }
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
        if (_resizingNames) { _resizingNames = false; e.Pointer.Capture(null); NamesWChanged?.Invoke(NamesW, true); return; }
        if (SpeedReleased(e)) return;
        if (AudioReleased(e)) return;
        if (_drag != null && _dragMoved && Math.Abs(_dragDt) > 1e-9)
        {
            var mv = _drag.Select(d => (d.idx, Math.Round(Math.Max(0, d.t0 + _dragDt) * 100) / 100)).ToList();
            if (_dragRow != null) RowKeysMoved?.Invoke(_dragRow, mv); else KeysMoved?.Invoke(mv);
        }
        if (_rdrag is (string ro, int rs2, int rk2, double rt0) && _sdragMoved && Math.Abs(_sdragT - rt0) > 1e-9) RowSampleMoved?.Invoke(ro, rs2, rk2, Math.Round(_sdragT * 1000) / 1000);
        _rdrag = null; _dragRow = null;
        if (_sdrag is (int ss, int sk, double st0) && _sdragMoved && Math.Abs(_sdragT - st0) > 1e-9) SampleMoved?.Invoke(ss, sk, Math.Round(_sdragT * 100) / 100);
        _drag = null; _scrubbing = false; _sdrag = null;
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
        else if (p.X < NamesW || e.KeyModifiers.HasFlag(KeyModifiers.Shift))
            ScrollY = Math.Clamp(ScrollY - d * TrackH, 0, MaxScrollY);   // over the names (or Shift): the rows up / down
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

    void ShowRowMenu(string oid, double t, bool hasSel, bool gimbal = false, bool rec = false)
    {
        var menu = new ContextMenu();
        MenuItem Item(string text, string act, bool on) { var m = new MenuItem { Header = text, IsEnabled = on && !Locked }; m.Click += (_, _) => RowAction?.Invoke(oid, act, t); return m; }
        if (gimbal)
        {
            menu.Items.Add(Item("Edit…", "edit", SelRowOid == oid && SelRowKeys.Count == 1));
            menu.Items.Add(new Separator());
        }
        else if (rec)
        {
            menu.Items.Add(Item("Start recording here", "rec_on", true));
            menu.Items.Add(Item("Stop recording here", "rec_off", true));
            menu.Items.Add(new Separator());
        }
        else menu.Items.Add(Item("Insert key at playhead", "insert", true));
        menu.Items.Add(Item("Copy", "copy", hasSel));
        menu.Items.Add(Item("Cut", "cut", hasSel));
        menu.Items.Add(Item("Paste", "paste", true));
        menu.Items.Add(Item("Delete", "delete", hasSel));
        if (gimbal)
        {
            var live = Item("Insert real-pose frame", "insert_live", true);
            ToolTip.SetTip(live, "Real gimbal start frame");
            menu.Items.Add(live);
        }
        menu.PlacementTarget = this; menu.Placement = PlacementMode.Pointer;
        menu.Open(this);
    }

    /// <summary>Height the lanes need: ruler, Arm and one row per animated object.</summary>
    public double ContentHeight => RowY(1 + Rows.Count) + (DevMode ? 30 : 4);

    static readonly (string mode, string label)[] Transitions =
    {
        ("auto", "Auto"), ("linear", "Linear"), ("manual", "Manual"), ("ease_in", "Ease in"), ("ease_out", "Ease out"), ("ease_in_out", "Ease in-out"), ("sine_in", "Sine in"), ("sine_out", "Sine out"),
        ("sine_in_out", "Sine in-out"), ("cubic_in", "Cubic in"), ("cubic_out", "Cubic out"), ("cubic_in_out", "Cubic in-out"),
    };

    static bool PosesClose(JsonObject a, JsonObject b)
    {
        if (a?["pos"] is not JsonArray pa || b?["pos"] is not JsonArray pb) return false;
        double d = 0; for (int i = 0; i < 3; i++) d += Math.Pow(N(pa[i]) - N(pb[i]), 2);
        if (Math.Sqrt(d) >= 1e-4) return false;
        var qa = a["wxyz"] as JsonArray; var qb = b["wxyz"] as JsonArray; double s = 0;
        for (int i = 0; i < 4; i++) s += Math.Pow(N(qa?[i]) - N(qb?[i]), 2);
        return Math.Sqrt(s) < 1e-3;
    }

    /// <summary>The keyframe menu (index.html #kfMenu): clipboard, Unwrap path, Merge, Force FK, the span's transition, Smooth, Linear speed.</summary>
    void ShowMenu(Point p, double t, bool hasSel, int? key)
    {
        var menu = new ContextMenu();
        MenuItem Item(string text, string act, bool on, bool tick = false)
        {
            var m = new MenuItem { Header = text, IsEnabled = on && !Locked };
            if (tick) m.Icon = new TextBlock { Text = "✓" };
            m.Click += (_, _) => ContextAction?.Invoke(act, t);
            return m;
        }
        var kj = key is int ki ? KeyJson(ki) : null;
        int n = Keyframes.Count;
        bool span = key is int k0 && n >= 2;
        var next = key is int k1 ? KeyJson(k1 + 1) : null;
        string mode = kj?["transition"]?.ToString() ?? "auto";
        menu.Items.Add(Item("Copy", "copy", hasSel));
        menu.Items.Add(Item("Cut", "cut", hasSel));
        menu.Items.Add(Item("Paste", "paste", true));
        menu.Items.Add(Item("Delete", "delete", hasSel));
        menu.Items.Add(new Separator());
        if (MenuClip != null) menu.Items.Add(Item("Unwrap path", "unwrap", true));
        menu.Items.Add(Item("Merge", "merge", kj != null && next != null && PosesClose(kj, next)));
        var reset = Item("Reset Path Curve", "reset_curve", hasSel && n >= 2);
        ToolTip.SetTip(reset, "Straighten the path here");
        menu.Items.Add(reset);
        menu.Items.Add(Item("Force FK", "force_fk", span, Backend.B(kj?["force_fk"])));
        // the span's transition and Smooth are on the speed track under the keyframes now
        menu.PlacementTarget = this;
        menu.Placement = PlacementMode.Pointer;
        menu.Open(this);
    }
}
