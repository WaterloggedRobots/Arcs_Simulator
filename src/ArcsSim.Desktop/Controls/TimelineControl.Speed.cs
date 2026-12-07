using System.Globalization;
using System.Text.Json.Nodes;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Input;
using Avalonia.Media;

namespace ArcsSim.Desktop.Controls;

/// <summary>
/// The speed track under the Arm row and each Animate row: every span's speed (baked hops, or the planned trapezoid
/// before a bake), two arrowheads per span (where speeding up ends, where slowing down starts) that drag, the span's
/// transition profile on right-click, greyed out for Manual spans. The Arm's speed track also has a Smooth block on
/// every inner keyframe (drag its ends for the range, right-click for its options). The Look At row draws solid bars
/// per target and blend blocks between two targets whose ends drag.
/// </summary>
public sealed partial class TimelineControl
{
    public event Action<string, int, double, double> SpanSpeedSet;    // row oid (null: the Arm), span, accel point, decel point
    public event Action<string, int, string> SpanProfileSet;          // row oid (null: the Arm), span, profile
    public event Action<int, double> SmoothRangeSet;                  // keyframe, range (s)
    public event Action<int, double, double> LookBlendSet;            // span, start / end fraction

    static readonly (string mode, string label)[] AnimTransitions =
    {
        ("auto", "Auto"), ("linear", "Linear"), ("manual", "Manual"), ("ease_in", "Ease in"), ("ease_out", "Ease out"), ("ease_in_out", "Ease in-out"),
        ("sine_in", "Sine in"), ("sine_out", "Sine out"), ("sine_in_out", "Sine in-out"), ("cubic_in", "Cubic in"), ("cubic_out", "Cubic out"), ("cubic_in_out", "Cubic in-out"),
    };

    /// <summary>Preferences > Path Bake > Smooth blocks.</summary>
    public bool ShowSmooth = true;

    bool IsAnimRow(int r) => r >= 0 && r < Rows.Count && Rows[r]["kind"]?.ToString() is null or "anim" && (Rows[r]["anim"] as JsonObject)?["spans"] is JsonArray;
    bool HasSpeedLane(int row) => row == 0 || IsAnimRow(row - 1);
    /// <summary>Top of the speed lane of row (0: the Arm, r + 1: Rows[r]).</summary>
    double LaneTop(int row) => RowY(row) + TrackH;

    /// <summary>One span on a speed lane: its row, index, times, shape json, and the hops inside it.</summary>
    record LaneSpan(int Row, string Oid, int Seg, double T0, double T1, JsonObject Shape, List<(double t0, double t1, double v)> Hops);

    IEnumerable<LaneSpan> LaneSpans(int row)
    {
        if (row == 0)
        {
            var ks = Keyframes.OfType<JsonObject>().Where(k => k["t"] != null).OrderBy(k => N(k["index"])).ToList();
            var hops = Spans.OfType<JsonObject>().Where(h => h["t0"] != null && h["t1"] != null && h["status"]?.ToString() is not (null or "pending"))
                .Select(h => (N(h["t0"]), N(h["t1"]), h["lin_mps"] != null ? N(h["lin_mps"]) : N(h["lin_m"]) / Math.Max(1e-9, N(h["t1"]) - N(h["t0"])))).ToList();
            for (int i = 0; i + 1 < ks.Count; i++)
            {
                double t0 = N(ks[i]["t"]), t1 = N(ks[i + 1]["t"]);
                if (_drag != null && _dragRow == null)
                {
                    int i0 = (int)N(ks[i]["index"]), i1 = (int)N(ks[i + 1]["index"]);
                    if (_drag.Any(d => d.idx == i0)) t0 = Math.Max(0, _drag.First(d => d.idx == i0).t0 + _dragDt);
                    if (_drag.Any(d => d.idx == i1)) t1 = Math.Max(0, _drag.First(d => d.idx == i1).t0 + _dragDt);
                }
                yield return new LaneSpan(0, null, (int)N(ks[i]["index"]), t0, t1, ks[i]["speed"] as JsonObject,
                    hops.Where(h => h.Item1 >= N(ks[i]["t"]) - 1e-6 && h.Item2 <= N(ks[i + 1]["t"]) + 1e-6).ToList());
            }
            yield break;
        }
        int r = row - 1;
        var an = Rows[r]["anim"] as JsonObject; string oid = Rows[r]["oid"]?.ToString();
        var ah = (an?["hops"] as JsonArray ?? new()).OfType<JsonObject>().Select(h => (N(h["t0"]), N(h["t1"]), N(h["v"]))).ToList();
        foreach (var sp in (an?["spans"] as JsonArray ?? new()).OfType<JsonObject>())
        {
            double t0 = N(sp["t0"]), t1 = N(sp["t1"]);
            yield return new LaneSpan(row, oid, (int)N(sp["seg"]), t0, t1, sp, ah.Where(h => h.Item1 >= t0 - 1e-6 && h.Item2 <= t1 + 1e-6).ToList());
        }
    }

    IEnumerable<int> SpeedRows() { yield return 0; for (int r = 0; r < Rows.Count; r++) if (IsAnimRow(r)) yield return r + 1; }

    // ---------------------------------------------------------------- drag state
    (int row, string oid, int seg, bool accel, double a, double d, double t0, double t1)? _adrag;
    (int key, double tk, double range, double lo, double hi)? _smdrag;
    (int seg, bool start, double f0, double f1, double ta, double tb)? _lbdrag;

    (double a, double d) ShapeAD(LaneSpan s) => _adrag is var (ar, ao, aseg, _, aa, ad, _, _) && ar == s.Row && ao == s.Oid && aseg == s.Seg ? (aa, ad) : (N(s.Shape?["a"]), s.Shape?["d"] != null ? N(s.Shape["d"]) : 1);
    static bool Manual(LaneSpan s) => Backend.B(s.Shape?["manual"]);

    // ---------------------------------------------------------------- drawing
    void DrawSpeedLanes(DrawingContext ctx, double w)
    {
        foreach (int row in SpeedRows())
        {
            double top = LaneTop(row), bot = top + TrackH;
            if (bot < RulerH || top > Bounds.Height) continue;
            var spans = LaneSpans(row).ToList();
            double vmax = 1e-6;
            foreach (var s in spans)
            {
                foreach (var h in s.Hops) vmax = Math.Max(vmax, h.v);
                if (s.Shape?["cruise"] != null) vmax = Math.Max(vmax, Math.Max(N(s.Shape["cruise"]), Math.Max(N(s.Shape["v0"]), N(s.Shape["v1"]))));
            }
            double Y(double v) => bot - 4 - Math.Clamp(v / vmax, 0, 1.05) * (TrackH - 9);
            // one speed line for the whole lane: from rest at the first frame, through each hop's middle, to rest at the last
            var allHops = spans.SelectMany(x => x.Hops).OrderBy(h => h.t0).ToList();
            var line = new List<(double t, double v)>();
            if (allHops.Count > 0)
            {
                line.Add((allHops[0].t0, 0));
                foreach (var h in allHops) line.Add((0.5 * (h.t0 + h.t1), h.v));
                line.Add((allHops[^1].t1, 0));
            }
            ctx.DrawLine(new Pen(new SolidColorBrush(C("#2c2d35")), 1), new Point(LanesX, top + 0.5), new Point(w, top + 0.5));
            if (row == 0) DrawSmoothBlocks(ctx, top, bot);
            foreach (var s in spans)
            {
                double x0 = TimeToX(s.T0), x1 = TimeToX(s.T1);
                if (x1 < LanesX - 20 || x0 > w + 20 || x1 - x0 < 1) continue;
                bool man = Manual(s);
                var lineCol = man || Locked ? C("#4a4b52") : C("#7fd1ff");
                // the speed: baked hops (one line through the middle of each hop: the arm's path buffer joins frames
                // smoothly, so speed changes gradually between them), else the planned trapezoid
                if (s.Hops.Count > 0 && _adrag == null && line.Count > 1)
                {
                    using (ctx.PushClip(new Rect(x0, top, Math.Max(1, x1 - x0), TrackH)))
                    {
                        var g = new StreamGeometry();
                        using (var c = g.Open())
                        {
                            c.BeginFigure(new Point(TimeToX(line[0].t), bot - 4), true);
                            foreach (var (lt, lv) in line) c.LineTo(new Point(TimeToX(lt), Y(lv)));
                            c.LineTo(new Point(TimeToX(line[^1].t), bot - 4));
                            c.EndFigure(true);
                        }
                        ctx.DrawGeometry(new SolidColorBrush(lineCol, 0.18), null, g);
                        var gl = new StreamGeometry();
                        using (var c = gl.Open())
                        {
                            c.BeginFigure(new Point(TimeToX(line[0].t), Y(line[0].v)), false);
                            foreach (var (lt, lv) in line.Skip(1)) c.LineTo(new Point(TimeToX(lt), Y(lv)));
                            c.EndFigure(false);
                        }
                        ctx.DrawGeometry(null, new Pen(new SolidColorBrush(lineCol, 0.9), 1.2), gl);
                    }
                }
                else if (s.Shape?["cruise"] != null)
                {
                    var (a, d) = ShapeAD(s);
                    double v0 = N(s.Shape["v0"]), v1 = N(s.Shape["v1"]), mean = N(s.Shape["mean"]);
                    double V = ArcsSim.Runtime.Sim.TrapezoidV(a, d, mean > 1e-9 ? v0 / mean : 1, mean > 1e-9 ? v1 / mean : 1) * mean;
                    var g = new StreamGeometry();
                    using (var c = g.Open())
                    {
                        c.BeginFigure(new Point(x0, a > 1e-6 ? Y(v0) : Y(V)), false);
                        for (int k = 1; k <= 48; k++)
                        {
                            double x = k / 48.0, v = V;
                            if (a > 1e-6 && x < a) v = v0 + (V - v0) * (0.5 - 0.5 * Math.Cos(Math.PI * x / a));
                            else if (d < 1 - 1e-6 && x > d) v = v1 + (V - v1) * (0.5 - 0.5 * Math.Cos(Math.PI * (1 - x) / (1 - d)));
                            c.LineTo(new Point(x0 + (x1 - x0) * x, Y(v)));
                        }
                        c.EndFigure(false);
                    }
                    ctx.DrawGeometry(null, new Pen(new SolidColorBrush(lineCol, 0.9), 1.5, new DashStyle(new double[] { 3, 2 }, 0)), g);
                }
                // arrowheads: ▶ where speeding up ends, ◀ where slowing down starts
                var (pa, pd) = ShapeAD(s);
                bool exact = Backend.B(s.Shape?["exact"]);
                var ac = man || Locked ? C("#55565e") : exact ? C("#ffd84a") : C("#b8b9c2");
                Arrow(ctx, x0 + (x1 - x0) * pa, top + TrackH / 2, true, ac);
                Arrow(ctx, x0 + (x1 - x0) * pd, top + TrackH / 2, false, ac);
                if (man)
                {
                    var mt = new FormattedText("manual", CultureInfo.InvariantCulture, FlowDirection.LeftToRight, Tf, 9.5, new SolidColorBrush(C("#6a6b74")));
                    if (x1 - x0 > mt.Width + 30) ctx.DrawText(mt, new Point((x0 + x1) / 2 - mt.Width / 2, top + 2));
                }
            }
        }
    }

    static void Arrow(DrawingContext ctx, double x, double y, bool right, Color c)
    {
        var g = new StreamGeometry();
        using (var o = g.Open())
        {
            if (right) { o.BeginFigure(new Point(x - 11, y - 9), true); o.LineTo(new Point(x, y)); o.LineTo(new Point(x - 11, y + 9)); }
            else { o.BeginFigure(new Point(x + 11, y - 9), true); o.LineTo(new Point(x, y)); o.LineTo(new Point(x + 11, y + 9)); }
            o.EndFigure(true);
        }
        ctx.DrawGeometry(new SolidColorBrush(c), new Pen(new SolidColorBrush(Color.FromRgb(20, 20, 24)), 1), g);
        ctx.DrawLine(new Pen(new SolidColorBrush(c, 0.6), 1), new Point(x, y - 12), new Point(x, y + 12));
    }

    /// <summary>The inner keyframes' Smooth blocks: (key, time, range, span start, span end, adjacent Manual).</summary>
    List<(int k, double tk, double r, double lo, double hi, bool man)> SmoothBlocks()
    {
        var o = new List<(int, double, double, double, double, bool)>();
        if (!ShowSmooth) return o;
        var ks = Keyframes.OfType<JsonObject>().Where(k => k["t"] != null).OrderBy(k => N(k["index"])).ToList();
        for (int i = 1; i + 1 < ks.Count; i++)
        {
            int k = (int)N(ks[i]["index"]);
            double tk = N(ks[i]["t"]);
            double r = _smdrag is var (sk, _, sr, _, _) && sk == k ? sr : ks[i]["smooth"] is JsonObject sm && N(sm["strength"]) > 0 ? N(sm["range"]) : 0;
            bool man = Backend.B((ks[i - 1]["speed"] as JsonObject)?["manual"]) || Backend.B((ks[i]["speed"] as JsonObject)?["manual"]);
            o.Add((k, tk, r, N(ks[i - 1]["t"]), N(ks[i + 1]["t"]), man));
        }
        return o;
    }

    Rect SmoothRect((int k, double tk, double r, double lo, double hi, bool man) b, double top)
    {
        if (b.r <= 1e-6) return new Rect(TimeToX(b.tk) - 5, top + 3, 10, TrackH - 6);
        double x0 = TimeToX(Math.Max(b.lo, b.tk - b.r)), x1 = TimeToX(Math.Min(b.hi, b.tk + b.r));
        return new Rect(x0, top + 3, Math.Max(10, x1 - x0), TrackH - 6);
    }

    void DrawSmoothBlocks(DrawingContext ctx, double top, double bot)
    {
        foreach (var b in SmoothBlocks())
        {
            var r = SmoothRect(b, top);
            bool on = b.r > 1e-6;
            var col = b.man || Locked ? C("#4a4b52") : C("#b98cff");
            ctx.DrawRectangle(on ? new SolidColorBrush(col, 0.28) : null, new Pen(new SolidColorBrush(col, on ? 0.9 : 0.6), 1, on ? null : new DashStyle(new double[] { 2, 2 }, 0)), r, 4, 4);
            if (on)
            {
                var lab = new FormattedText("smooth", CultureInfo.InvariantCulture, FlowDirection.LeftToRight, Tf, 9.5, new SolidColorBrush(col));
                if (r.Width > lab.Width + 8) ctx.DrawText(lab, new Point(r.Center.X - lab.Width / 2, r.Y + 1));
                ctx.DrawLine(new Pen(new SolidColorBrush(col), 2), new Point(r.X + 1, r.Y + 3), new Point(r.X + 1, r.Bottom - 3));
                ctx.DrawLine(new Pen(new SolidColorBrush(col), 2), new Point(r.Right - 1, r.Y + 3), new Point(r.Right - 1, r.Bottom - 3));
            }
        }
    }

    static Color TargetColour(string name)
    {
        var pal = new[] { "#7aa2ff", "#ff9f6e", "#6ee0b4", "#e07ad8", "#f2d36b", "#8fd0ff", "#ff7a8a" };
        int h = 0; foreach (var ch in name ?? "") h = h * 31 + ch;
        return C(pal[Math.Abs(h) % pal.Length]);
    }

    void DrawLookRow(DrawingContext ctx, int r, double ly)
    {
        var items = (Rows[r]["bars"] as JsonArray ?? new()).OfType<JsonObject>().ToList();
        foreach (var bar in items.Where(b => !Backend.B(b["blend"])))
        {
            bool single = Backend.B(bar["single"]);
            double x0 = TimeToX(N(bar["t0"])), x1 = TimeToX(N(bar["t1"]));
            double bw = single ? 4 : Math.Max(4, Math.Abs(x1 - x0)), bx = single ? x0 - bw / 2 : Math.Min(x0, x1);
            var br = new Rect(bx, ly - 11, bw, 22);
            var col = Locked ? C("#555555") : TargetColour(bar["name"]?.ToString());
            ctx.DrawRectangle(new SolidColorBrush(col, 0.85), null, br, 3, 3);
            if (!single)
            {
                var lt = new FormattedText(LookLabel(bar), CultureInfo.InvariantCulture, FlowDirection.LeftToRight, Tf, 10, new SolidColorBrush(C("#141418")));
                using (ctx.PushClip(br)) ctx.DrawText(lt, new Point(bx + 6, ly - lt.Height / 2));
            }
        }
        foreach (var bl in items.Where(b => Backend.B(b["blend"])))
        {
            double ta = N(bl["ta"]), tb = N(bl["tb"]), t0 = N(bl["t0"]), t1 = N(bl["t1"]);
            if (_lbdrag is var (ls, _, f0, f1, _, _) && ls == (int)N(bl["seg"])) { t0 = ta + (tb - ta) * f0; t1 = ta + (tb - ta) * f1; }
            double x0 = TimeToX(t0), x1 = Math.Max(TimeToX(t1), x0 + 6);
            var rr = new Rect(x0, ly - 13, x1 - x0, 26);
            Color ca = TargetColour(bl["from"]?.ToString()), cb = TargetColour(bl["to"]?.ToString());
            var grad = new LinearGradientBrush
            {
                StartPoint = new RelativePoint(0, 0.5, RelativeUnit.Relative), EndPoint = new RelativePoint(1, 0.5, RelativeUnit.Relative),
                GradientStops = { new GradientStop(ca, 0), new GradientStop(cb, 1) },
            };
            ctx.DrawRectangle(Locked ? new SolidColorBrush(C("#555555")) : grad, new Pen(Brushes.White, 1.5), rr, 4, 4);
            ctx.DrawLine(new Pen(Brushes.White, 3), new Point(rr.X + 1.5, rr.Y + 4), new Point(rr.X + 1.5, rr.Bottom - 4));
            ctx.DrawLine(new Pen(Brushes.White, 3), new Point(rr.Right - 1.5, rr.Y + 4), new Point(rr.Right - 1.5, rr.Bottom - 4));
        }
    }

    // ---------------------------------------------------------------- hit tests
    /// <summary>The speed lane row under p (0: the Arm, r + 1: Rows[r]), or null.</summary>
    int? SpeedRowAt(Point p)
    {
        if (p.X < LanesX || p.Y < RulerH) return null;
        foreach (int row in SpeedRows()) if (p.Y >= LaneTop(row) && p.Y < LaneTop(row) + TrackH) return row;
        return null;
    }

    LaneSpan SpanAtX(int row, double x) => LaneSpans(row).FirstOrDefault(s => x >= TimeToX(s.T0) && x <= TimeToX(s.T1));

    (LaneSpan s, bool accel)? ArrowAt(int row, Point p)
    {
        (LaneSpan, bool)? best = null; double bd = 10;
        foreach (var s in LaneSpans(row))
        {
            double x0 = TimeToX(s.T0), x1 = TimeToX(s.T1);
            var (a, d) = ShapeAD(s);
            double xa = x0 + (x1 - x0) * a - 5, xd = x0 + (x1 - x0) * d + 5;
            if (Math.Abs(p.X - xa) < bd) { bd = Math.Abs(p.X - xa); best = (s, true); }
            if (Math.Abs(p.X - xd) < bd) { bd = Math.Abs(p.X - xd); best = (s, false); }
        }
        return best;
    }

    // ---------------------------------------------------------------- pointer
    bool SpeedPressed(Point p, PointerPoint pt, PointerPressedEventArgs e)
    {
        if (SpeedRowAt(p) is not int row) return false;
        double top = LaneTop(row);
        if (pt.Properties.IsRightButtonPressed)
        {
            if (row == 0)
                foreach (var b in SmoothBlocks())
                    if (SmoothRect(b, top).Inflate(2).Contains(p)) { ShowSmoothMenu(b.k, b.r > 1e-6, b.man); return true; }
            if (SpanAtX(row, p.X) is LaneSpan s) ShowSpanMenu(s, XToTime(p.X));
            return true;
        }
        if (!pt.Properties.IsLeftButtonPressed) return true;
        if (!Locked && ArrowAt(row, p) is (LaneSpan sp, bool acc) && !Manual(sp))
        {
            var (a, d) = ShapeAD(sp);
            _adrag = (row, sp.Oid, sp.Seg, acc, a, d, sp.T0, sp.T1);
            e.Pointer.Capture(this); InvalidateVisual();
            return true;
        }
        if (row == 0 && !Locked)
            foreach (var b in SmoothBlocks())
            {
                var r = SmoothRect(b, top);
                bool edge = b.r <= 1e-6 ? r.Inflate(3).Contains(p) : Math.Abs(p.X - r.X) < 6 || Math.Abs(p.X - r.Right) < 6;
                if (!edge || b.man || p.X < r.X - 6 || p.X > r.Right + 6) continue;
                _smdrag = (b.k, b.tk, b.r, b.lo, b.hi);
                e.Pointer.Capture(this); InvalidateVisual();
                return true;
            }
        // elsewhere on the speed lane: the playhead
        _scrubbing = true; e.Pointer.Capture(this);
        PlayheadSet?.Invoke(Math.Max(0, SnapT(XToTime(p.X))));
        return true;
    }

    void LookPressed(int r, Point p, PointerPoint pt, PointerPressedEventArgs e)
    {
        if (Locked || !pt.Properties.IsLeftButtonPressed) return;
        foreach (var bl in (Rows[r]["bars"] as JsonArray ?? new()).OfType<JsonObject>().Where(b => Backend.B(b["blend"])))
        {
            double ta = N(bl["ta"]), tb = N(bl["tb"]);
            if (tb - ta < 1e-6) continue;
            double x0 = TimeToX(N(bl["t0"])), x1 = Math.Max(TimeToX(N(bl["t1"])), x0 + 6);
            double f0 = (N(bl["t0"]) - ta) / (tb - ta), f1 = (N(bl["t1"]) - ta) / (tb - ta);
            bool start = Math.Abs(p.X - x0) < 6, end = Math.Abs(p.X - x1) < 6;
            if (!start && !end) continue;
            if (start && end) start = p.X < (x0 + x1) / 2;
            _lbdrag = ((int)N(bl["seg"]), start, f0, f1, ta, tb);
            e.Pointer.Capture(this); InvalidateVisual();
            return;
        }
    }

    bool SpeedMoved(Point p)
    {
        if (_adrag is var (row, oid, seg, accel, a, d, t0, t1))
        {
            double f = t1 - t0 > 1e-9 ? Math.Clamp((SnapT(XToTime(p.X)) - t0) / (t1 - t0), 0, 1) : 0;
            if (accel) a = Math.Min(f, d); else d = Math.Max(f, a);
            _adrag = (row, oid, seg, accel, a, d, t0, t1);
            InvalidateVisual();
            return true;
        }
        if (_smdrag is var (k, tk, _, lo, hi))
        {
            double r = Math.Clamp(Math.Abs(SnapT(XToTime(p.X)) - tk), 0, Math.Min(5, Math.Max(tk - lo, hi - tk)));
            _smdrag = (k, tk, r, lo, hi);
            InvalidateVisual();
            return true;
        }
        if (_lbdrag is var (ls, start, f0, f1, ta, tb))
        {
            double f = Math.Clamp((SnapT(XToTime(p.X)) - ta) / (tb - ta), 0, 1);
            if (start) f0 = Math.Min(f, f1); else f1 = Math.Max(f, f0);
            _lbdrag = (ls, start, f0, f1, ta, tb);
            InvalidateVisual();
            return true;
        }
        return false;
    }

    bool SpeedReleased(PointerReleasedEventArgs e)
    {
        if (_adrag is var (_, oid, seg, _, a, d, _, _))
        {
            _adrag = null; e.Pointer.Capture(null);
            SpanSpeedSet?.Invoke(oid, seg, Math.Round(a, 4), Math.Round(d, 4));
            InvalidateVisual();
            return true;
        }
        if (_smdrag is var (k, _, r, _, _))
        {
            _smdrag = null; e.Pointer.Capture(null);
            SmoothRangeSet?.Invoke(k, Math.Round(r, 3));
            InvalidateVisual();
            return true;
        }
        if (_lbdrag is var (ls, _, f0, f1, _, _))
        {
            _lbdrag = null; e.Pointer.Capture(null);
            LookBlendSet?.Invoke(ls, Math.Round(f0, 4), Math.Round(f1, 4));
            InvalidateVisual();
            return true;
        }
        return false;
    }

    // ---------------------------------------------------------------- menus and hints
    void ShowSpanMenu(LaneSpan s, double t)
    {
        var menu = new ContextMenu();
        string mode = s.Shape?["mode"]?.ToString() ?? (s.Row == 0 ? "auto" : "linear");
        menu.Items.Add(new MenuItem { Header = "Transition", IsEnabled = false, FontSize = 11 });
        if (s.Row == 0)
        {
            // the Arm: select the span's first keyframe, then the keyframe actions the window already has
            if (!SelectedKeys.Contains(s.Seg) || SelectedKeys.Count != 1) { KeySelected?.Invoke(s.Seg, "replace"); SelectedKeys = new() { s.Seg }; }
            MenuItem Item(string text, string act, bool tick)
            {
                var m = new MenuItem { Header = text, IsEnabled = !Locked };
                if (tick) m.Icon = new TextBlock { Text = "✓" };
                m.Click += (_, _) => ContextAction?.Invoke(act, t);
                return m;
            }
            foreach (var (m, label) in Transitions) menu.Items.Add(Item("   " + label, "tr-" + m, mode == m));
            if (mode == "speed") menu.Items.Add(Item("   Speed points (arrowheads)", "tr-speed", true));
            menu.Items.Add(Item("   Custom…", "tr-custom", mode == "custom"));
            menu.Items.Add(new Separator());
            menu.Items.Add(Item("Linear speed…", "lin_speed", false));
        }
        else
        {
            foreach (var (m, label) in AnimTransitions)
            {
                var mi = new MenuItem { Header = "   " + label, IsEnabled = !Locked };
                if (mode == m) mi.Icon = new TextBlock { Text = "✓" };
                string mm = m; mi.Click += (_, _) => SpanProfileSet?.Invoke(s.Oid, s.Seg, mm);
                menu.Items.Add(mi);
            }
            if (mode == "speed") menu.Items.Add(new MenuItem { Header = "   Speed points (arrowheads)", IsEnabled = false, Icon = new TextBlock { Text = "✓" } });
        }
        menu.PlacementTarget = this; menu.Placement = PlacementMode.Pointer;
        menu.Open(this);
    }

    void ShowSmoothMenu(int k, bool on, bool man)
    {
        if (!SelectedKeys.Contains(k) || SelectedKeys.Count != 1) { KeySelected?.Invoke(k, "replace"); SelectedKeys = new() { k }; }
        var menu = new ContextMenu();
        var edit = new MenuItem { Header = "Smooth…", IsEnabled = !Locked && !man };
        edit.Click += (_, _) => ContextAction?.Invoke("tr-smooth", 0);
        var rem = new MenuItem { Header = "Remove smooth", IsEnabled = !Locked && on };
        rem.Click += (_, _) => ContextAction?.Invoke("smooth-remove", 0);
        menu.Items.Add(edit); menu.Items.Add(rem);
        if (man) menu.Items.Add(new MenuItem { Header = "(a Manual span is next to this keyframe)", IsEnabled = false, FontSize = 11 });
        menu.PlacementTarget = this; menu.Placement = PlacementMode.Pointer;
        menu.Open(this);
    }

    static string ProfileName(string m) => m switch
    {
        "auto" => "Auto", "linear" => "Linear", "manual" => "Manual", "speed" => "Speed points", "custom" => "Custom",
        _ => CultureInfo.InvariantCulture.TextInfo.ToTitleCase((m ?? "").Replace('_', ' ')),
    };

    object _hintSpeed;
    bool SpeedHint(Point p)
    {
        if (_adrag != null || _smdrag != null || _lbdrag != null || SpeedRowAt(p) is not int row) { if (_hintSpeed != null) { _hintSpeed = null; ToolTip.SetIsOpen(this, false); ToolTip.SetTip(this, null); } return false; }
        var ci = CultureInfo.InvariantCulture;
        string text = null; object key = null;
        if (row == 0)
            foreach (var b in SmoothBlocks())
                if (SmoothRect(b, LaneTop(0)).Inflate(2).Contains(p))
                {
                    var kj = KeyJson(b.k)?["smooth"] as JsonObject;
                    key = "smooth" + b.k;
                    text = b.r > 1e-6 ? $"Smooth on keyframe {b.k}\n± {b.r.ToString("0.00", ci)} s, strength {(N(kj?["strength"]) * 100).ToString("0", ci)} %\ndrag an end for the range; right-click for options"
                        : $"Keyframe {b.k}: no Smooth\ndrag to smooth the speed through it";
                    if (b.man) text += "\n(off: a Manual span is next to it)";
                }
        if (text == null && SpanAtX(row, p.X) is LaneSpan s && s.Shape is JsonObject sh)
        {
            key = s.Shape;
            string F(string k, string fmt) => sh[k] == null ? "–" : N(sh[k]).ToString(fmt, ci);
            var lines = new List<string> { $"{ProfileName(sh["mode"]?.ToString())}  ·  {s.T0.ToString("0.00", ci)} – {s.T1.ToString("0.00", ci)} s" };
            if (Manual(s)) lines.Add("Manual: frames are placed by hand (drag them on the row above)");
            else if (sh["cruise"] != null)
            {
                lines.Add($"cruise   {F("cruise", "0.000")} m/s   (mean {F("mean", "0.000")})");
                lines.Add($"accel    {F("accel", "0.000")} m/s²  over {F("accel_s", "0.00")} s from {F("v0", "0.000")} m/s");
                lines.Add($"decel    {F("decel", "0.000")} m/s²  over {F("decel_s", "0.00")} s to {F("v1", "0.000")} m/s");
                lines.Add("drag ▶ / ◀ to move where speeding up ends / slowing down starts");
            }
            else lines.Add($"mean speed {F("mean", "0.000")} m/s; drag ▶ / ◀ to switch to speed points");
            text = string.Join("\n", lines);
        }
        if (Equals(key, _hintSpeed)) return text != null;
        _hintSpeed = key; _hintHop = null; ToolTip.SetIsOpen(this, false);
        if (text == null) { ToolTip.SetTip(this, null); return false; }
        ToolTip.SetTip(this, new TextBlock { Text = text, FontFamily = new FontFamily("Consolas, Menlo, monospace"), FontSize = 11.5 });
        ToolTip.SetPlacement(this, PlacementMode.Pointer); ToolTip.SetIsOpen(this, true);
        return true;
    }
}
