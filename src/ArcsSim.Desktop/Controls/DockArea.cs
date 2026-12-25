using System.Text.Json.Nodes;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Input;
using Avalonia.Interactivity;
using Avalonia.Layout;
using Avalonia.Media;

namespace ArcsSim.Desktop.Controls;

/// <summary>Which panel is in which of the three columns, from top to bottom, and how high and wide they are.</summary>
public sealed class DockLayout
{
    public List<string>[] Cols = { new(), new(), new() };
    public Dictionary<string, double> H = new();
    public double[] W = { 319, 800, 377 };

    public DockLayout Clone() => new() { Cols = Cols.Select(c => c.ToList()).ToArray(), H = new(H), W = W.ToArray() };
    public (int col, int row) Find(string id)
    {
        for (int c = 0; c < 3; c++) if (Cols[c].IndexOf(id) is var i and >= 0) return (c, i);
        return (-1, -1);
    }
    public bool SamePlaces(DockLayout o) => Cols.Zip(o.Cols).All(p => p.First.SequenceEqual(p.Second));
}

/// <summary>
/// The panels of the main window in three columns of any number of rows. A panel is dragged by its header: onto the upper or
/// lower third of another panel it goes above or below it, onto the edge of the window it opens an empty column again, onto the
/// middle of a panel or out of the window it gets a window of its own (<see cref="Dropped"/>). Bars between rows and the edges
/// between columns resize. The panels are all direct children, so the 3D view keeps its GL context when it moves inside.
/// </summary>
public sealed class DockArea : Panel
{
    public const double Gap = 6;          // the bar between two rows
    const double Line = 1, EdgeZone = 70, ColMin = 240, Useful = 200;

    sealed class Pane { public string Title; public Control Body; public double Min, Natural; public int Rank; public bool Fixed; }
    readonly Dictionary<string, Pane> _panes = new();
    readonly Dictionary<string, (int col, int row, double h)> _back = new();   // where the ones outside go back to
    readonly HashSet<string> _gone = new();   // of those, the deleted ones
    readonly List<(Border bar, int col, int row)> _bars = new();
    readonly Border _mark = new() { IsVisible = false, IsHitTestVisible = false, Background = new SolidColorBrush(Color.Parse("#903d7be0")), BorderBrush = new SolidColorBrush(Color.Parse("#7fa6ec")), BorderThickness = new Thickness(2), CornerRadius = new CornerRadius(4), ZIndex = 20 };
    readonly TextBlock _markText = new() { FontSize = 14, FontWeight = FontWeight.SemiBold, Foreground = Brushes.White, HorizontalAlignment = HorizontalAlignment.Center, VerticalAlignment = VerticalAlignment.Center, TextAlignment = TextAlignment.Center };
    readonly Control _grip;
    Rect _markAt, _gripAt;
    DockLayout _l = new(); Size _size;

    public DockArea(IBrush line)
    {
        Background = line; ClipToBounds = true;
        _mark.Child = _markText;
        _grip = new Avalonia.Controls.Shapes.Path
        {
            Data = Geometry.Parse(string.Join(" ", Enumerable.Range(0, 10).Select(i => FormattableString.Invariant($"M{i % 5 * 6},{i / 5 * 5} h2 v2 h-2 Z")))), Fill = new SolidColorBrush(Color.Parse("#90ffffff")),
            Width = 26, Height = 7, Stretch = Stretch.None, IsVisible = false, IsHitTestVisible = false, ZIndex = 19,
        };
        Children.Add(_grip); Children.Add(_mark);
        AddHandler(PointerMovedEvent, (_, e) => ShowGrip(e.GetPosition(this)), RoutingStrategies.Tunnel, handledEventsToo: true);
        PointerExited += (_, _) => _grip.IsVisible = false;
    }

    /// <summary>A panel released over this area or outside it: the layout it asked for, or null for a window of its own.</summary>
    public event Action<string, DockLayout, PixelPoint> Dropped;
    /// <summary>A bar was dragged.</summary>
    public event Action Resized;

    // ------------------------------------------------------------------ panels
    /// <summary>rank: in a column, the panel with the lowest one takes what the others leave. A fixed one is always min high.</summary>
    public void Add(string id, string title, Control body, int rank, double min, bool isFixed = false) { _panes[id] = new Pane { Title = title, Body = body, Rank = rank, Min = min, Fixed = isFixed }; }
    public bool Has(string id) => _panes.ContainsKey(id);
    public IEnumerable<string> Ids => _l.Cols.SelectMany(c => c);
    bool Stretches(string id) => !_panes[id].Fixed;
    static string Kind(string id) => id.Split('#')[0];
    public bool Docked(string id) => _l.Find(id).col >= 0;
    public Size SizeOf(string id) => Rects(_l, _size).TryGetValue(id, out var r) ? r.Size : default;
    /// <summary>The height a panel's content asks for: dropped somewhere, it gets that if there is room.</summary>
    public void SetNatural(string id, double h) { if (_panes.TryGetValue(id, out var p)) p.Natural = h; }

    public DockLayout Layout
    {
        get => _l;
        set
        {
            _l = value;
            foreach (var (b, _, _) in _bars) Children.Remove(b);
            _bars.Clear();
            for (int c = 0; c < 3; c++)
            {
                for (int r = 0; r + 1 < _l.Cols[c].Count; r++) AddBar(c, r, _l.Cols[c].Take(r + 1).Any(Stretches) && _l.Cols[c].Skip(r + 1).Any(Stretches));
                if (_l.Cols[c].Count > 0 && _l.Cols.Skip(c + 1).Any(x => x.Count > 0)) AddBar(c, -1, true);
            }
            foreach (var (id, p) in _panes)
            {
                bool docked = Docked(id);
                if (docked) { _back.Remove(id); _gone.Remove(id); }
                if (docked && p.Body.Parent == null) Children.Add(p.Body);
                else if (!docked && p.Body.Parent == this) Children.Remove(p.Body);
            }
            InvalidateMeasure(); InvalidateArrange();
        }
    }

    /// <summary>Something else in the panel's place (a note), or the panel itself again.</summary>
    public void SetBody(string id, Control body)
    {
        var p = _panes[id];
        if (p.Body.Parent == this) Children.Remove(p.Body);
        p.Body = body; Layout = _l;
    }

    /// <summary>Takes a panel out; its neighbour gets the room, and it is remembered where it was.</summary>
    public void Take(string id)
    {
        var l = Frozen(_l); var (c, r) = l.Find(id); if (c < 0) return;
        double h = l.H[id];
        Remove(l, id); Layout = l; _back[id] = (c, r, h);
    }

    /// <summary>Taken out for good, until it is put back.</summary>
    public void Delete(string id) { Take(id); _gone.Add(id); }
    /// <summary>Nothing outside is remembered any more.</summary>
    public void Forget() { _back.Clear(); _gone.Clear(); }
    /// <summary>It was here before, so PutBack knows its place.</summary>
    public bool Remembers(string id) => _back.ContainsKey(id);

    /// <summary>A new panel in a column, from this row on down: the column's tallest panel makes room, at most half of its own.</summary>
    public void Insert(string id, int c, int row, double want)
    {
        var l = Frozen(_l); if (l.Find(id).col >= 0) return;
        var col = l.Cols[c]; double min = _panes[id].Min;
        if (col.Where(Stretches).MaxBy(x => l.H[x]) is { } tall)
        {
            want = Math.Clamp(want, min, Math.Max(min, Math.Min(l.H[tall] / 2, l.H[tall] - _panes[tall].Min) - Gap));
            l.H[tall] -= want + Gap;
        }
        l.H[id] = want; col.Insert(Math.Clamp(row, 0, col.Count), id); Layout = l;
    }

    public void PutBack(string id) => Layout = WithBack(Frozen(_l), id);

    DockLayout WithBack(DockLayout l, string id)
    {
        if (!_back.TryGetValue(id, out var b) || l.Find(id).col >= 0) return l;
        var col = l.Cols[b.col]; int row = Math.Min(b.row, col.Count);
        if (col.Count == 0) { col.Add(id); l.H[id] = b.h; return l; }
        string near = col.Take(row).LastOrDefault(Stretches) ?? col.Skip(row).FirstOrDefault(Stretches);
        if (near == null) { l.H[id] = b.h; col.Insert(row, id); return l; }
        l.H[id] = Math.Max(_panes[id].Min, Math.Min(b.h, l.H[near] - _panes[near].Min - Gap));
        l.H[near] -= l.H[id] + Gap; col.Insert(row, id);
        return l;
    }

    void Remove(DockLayout l, string id)
    {
        var (c, r) = l.Find(id); if (c < 0) return;
        var col = l.Cols[c]; col.RemoveAt(r);
        if (col.Count > 0 && col[Math.Max(0, r - 1)] is var near && Stretches(near)) l.H[near] += l.H[id] + Gap;   // else the column's main panel takes it
    }

    // ------------------------------------------------------------------ saved with the settings
    public JsonObject Save()
    {
        var l = Frozen(_l);
        foreach (var id in _back.Keys.Where(k => !_gone.Contains(k)).Reverse().ToList()) l = WithBack(l, id);   // as if everything was in, but for the deleted ones
        return new JsonObject
        {
            ["v"] = 2, ["cols"] = new JsonArray(l.Cols.Select(c => (JsonNode)new JsonArray(c.Select(x => (JsonNode)x).ToArray())).ToArray()),
            ["h"] = new JsonObject(l.H.Where(kv => double.IsFinite(kv.Value)).Select(kv => KeyValuePair.Create(kv.Key, (JsonNode)Math.Round(kv.Value)))),
            ["w"] = new JsonArray(l.W.Select(x => (JsonNode)Math.Round(x)).ToArray()),
        };
    }

    /// <summary>A saved layout over the default one: no panel is in it twice, whatever the file says. One it doesn't have was deleted,
    /// but in a file of the first version (no "v"), where every panel was always there.</summary>
    public DockLayout Read(JsonObject o, DockLayout def)
    {
        if (o?["cols"] is not JsonArray { Count: 3 } cols) return def;
        var l = def.Clone(); var seen = new HashSet<string>();
        for (int c = 0; c < 3; c++) l.Cols[c] = (cols[c] as JsonArray ?? new()).Select(x => x?.ToString()).Where(x => x != null && _panes.ContainsKey(x) && seen.Add(x)).ToList();
        if (o["v"] == null) for (int c = 0; c < 3; c++) foreach (var id in def.Cols[c]) if (seen.Add(id)) l.Cols[c].Add(id);
        if (o["h"] is JsonObject h) foreach (var id in _panes.Keys) if (Runtime.Sim.Num(h[id]) is double v && v > 0) l.H[id] = v;
        if (o["w"] is JsonArray { Count: 3 } w) for (int c = 0; c < 3; c++) if (Runtime.Sim.Num(w[c]) is double v && v > 0) l.W[c] = v;
        return l;
    }

    // ------------------------------------------------------------------ sizes
    /// <summary>The column that takes the width the others leave: the 3D view's, else the timeline's, else the middle.</summary>
    int Star(DockLayout l)
    {
        foreach (var id in new[] { "view", "timeline" }) for (int c = 0; c < 3; c++) if (l.Cols[c].Any(x => Kind(x) == id)) return c;
        return l.Cols[1].Count > 0 ? 1 : l.Cols[2].Count > 0 ? 2 : 0;
    }

    double[] Widths(DockLayout l, double total)
    {
        var w = new double[3]; var on = Enumerable.Range(0, 3).Where(c => l.Cols[c].Count > 0).ToList(); if (on.Count == 0) return w;
        int star = Star(l); total -= Line * (on.Count - 1);
        foreach (var c in on) w[c] = Math.Max(ColMin, l.W[c]);
        double rest = total - on.Where(c => c != star).Sum(c => w[c]);
        if (rest < ColMin && on.Count > 1)
        {
            double others = on.Where(c => c != star).Sum(c => w[c]), k = Math.Max(0, total - ColMin) / others;
            foreach (var c in on) if (c != star) w[c] *= k;
            rest = ColMin;
        }
        w[star] = Math.Max(0, rest);
        return w;
    }

    double[] Heights(DockLayout l, int c, double total)
    {
        var ids = l.Cols[c]; int n = ids.Count; total = Math.Max(0, total - Gap * (n - 1));
        var h = ids.Select(id => Math.Max(_panes[id].Min, l.H.TryGetValue(id, out var v) && double.IsFinite(v) ? v : 200)).ToArray();
        var min = ids.Select(id => _panes[id].Min).ToArray();
        for (int i = 0; i < n; i++) if (!Stretches(ids[i])) h[i] = min[i];
        double stiff = ids.Where(id => !Stretches(id)).Sum(id => _panes[id].Min);
        if (!ids.Any(Stretches)) { if (stiff > total) for (int i = 0; i < n; i++) h[i] *= total / stiff; return h; }   // only fixed ones: the rest of the column stays empty
        int flex = Enumerable.Range(0, n).Where(i => Stretches(ids[i])).MinBy(i => _panes[ids[i]].Rank);
        h[flex] = total - (h.Sum() - h[flex]);
        double lack = min[flex] - h[flex];
        if (lack > 0)   // the others give way, down to their least
        {
            h[flex] = min[flex];
            for (int i = n - 1; i >= 0 && lack > 0; i--) if (i != flex) { double d = Math.Min(lack, h[i] - min[i]); h[i] -= d; lack -= d; }
            if (lack > 0) { double k = Math.Max(0, total - stiff) / (h.Sum() - stiff); for (int i = 0; i < n; i++) if (Stretches(ids[i])) h[i] *= k; }
        }
        return h;
    }

    Dictionary<string, Rect> Rects(DockLayout l, Size s)
    {
        var o = new Dictionary<string, Rect>(); var w = Widths(l, s.Width); double x = 0;
        for (int c = 0; c < 3; c++)
        {
            if (l.Cols[c].Count == 0) continue;
            var h = Heights(l, c, s.Height); double y = 0;
            for (int r = 0; r < h.Length; r++) { o[l.Cols[c][r]] = new Rect(x, y, w[c], h[r]); y += h[r] + Gap; }
            x += w[c] + Line;
        }
        return o;
    }

    /// <summary>A copy with the sizes on screen written into it, but for the width of the column that only takes what is left.</summary>
    DockLayout Frozen(DockLayout l)
    {
        var o = l.Clone(); if (_size.Width <= 0) return o;
        foreach (var (id, r) in Rects(l, _size)) o.H[id] = r.Height;
        var w = Widths(l, _size.Width); for (int c = 0; c < 3; c++) if (l.Cols[c].Count > 0 && c != Star(l)) o.W[c] = w[c];
        return o;
    }

    protected override Size MeasureOverride(Size s)
    {
        if (!double.IsFinite(s.Width) || !double.IsFinite(s.Height)) s = new Size(1100, 640);
        foreach (var (id, r) in Rects(_l, s)) _panes[id].Body.Measure(r.Size);
        foreach (var (b, _, _) in _bars) b.Measure(s);
        _mark.Measure(s); _grip.Measure(s);
        return s;
    }

    protected override Size ArrangeOverride(Size s)
    {
        _size = s;
        var rects = Rects(_l, s);
        foreach (var (id, r) in rects) _panes[id].Body.Arrange(r);
        foreach (var (b, c, r) in _bars)
        {
            var at = rects[_l.Cols[c][Math.Max(0, r)]];
            b.Arrange(r >= 0 ? new Rect(at.X, at.Bottom, at.Width, Gap) : new Rect(at.Right - 2, 0, 5, s.Height));
        }
        _mark.Arrange(_markAt); _grip.Arrange(_gripAt);
        return s;
    }

    /// <summary>A bar under row <paramref name="row"/>, or (-1) the edge right of the column. What one side gets the other loses;
    /// a neighbour at its least, or of a fixed height, passes the bar's push on to the next. Not live: only fixed ones on a side.</summary>
    void AddBar(int col, int row, bool live)
    {
        bool rows = row >= 0;
        var bar = new Border { Background = rows ? new SolidColorBrush(Color.Parse("#16171b")) : Brushes.Transparent, Cursor = !live ? null : new Cursor(rows ? StandardCursorType.SizeNorthSouth : StandardCursorType.SizeWestEast), ZIndex = rows ? 0 : 5 };
        _bars.Add((bar, col, row)); Children.Add(bar); if (!live) return;
        DockLayout from = null; Point start = default;
        bar.PointerPressed += (_, e) =>
        {
            if (!e.GetCurrentPoint(bar).Properties.IsLeftButtonPressed) return;
            from = Frozen(_l); if (!rows) from.W[Star(_l)] = Widths(_l, _size.Width)[Star(_l)]; start = e.GetPosition(this); e.Pointer.Capture(bar); e.Handled = true;
        };
        bar.PointerMoved += (_, e) =>
        {
            if (from == null) return;
            var d = e.GetPosition(this) - start; var l = from.Clone();
            if (rows)
            {
                var ids = l.Cols[col]; var h = ids.Select(id => l.H[id]).ToArray();
                Push(h, ids.Select(id => _panes[id].Min).ToArray(), ids.Select(id => !Stretches(id)).ToArray(), row, d.Y);
                for (int i = 0; i < h.Length; i++) l.H[ids[i]] = h[i];
            }
            else
            {
                var on = Enumerable.Range(0, 3).Where(c => l.Cols[c].Count > 0).ToList(); var w = on.Select(c => l.W[c]).ToArray();
                Push(w, on.Select(_ => ColMin).ToArray(), new bool[on.Count], on.IndexOf(col), d.X);
                for (int i = 0; i < w.Length; i++) l.W[on[i]] = w[i];
            }
            _l.H = l.H; _l.W = l.W; InvalidateMeasure(); InvalidateArrange();
        };
        bar.PointerReleased += (_, e) => { if (from == null) return; from = null; e.Pointer.Capture(null); Resized?.Invoke(); };
        bar.PointerCaptureLost += (_, _) => from = null;
    }

    static void Push(double[] v, double[] min, bool[] stiff, int at, double d)
    {
        int step = d > 0 ? 1 : -1, first = d > 0 ? at + 1 : at, grow = first - step; double want = Math.Abs(d), got = 0;
        while (grow >= 0 && grow < v.Length && stiff[grow]) grow -= step;
        if (grow < 0 || grow >= v.Length) return;
        for (int i = first; i >= 0 && i < v.Length && got < want; i += step) if (!stiff[i]) { double t = Math.Max(0, Math.Min(want - got, v[i] - min[i])); v[i] -= t; got += t; }
        v[grow] += got;
    }

    // ------------------------------------------------------------------ dragging a panel
    string _drag; DockLayout _to; bool _own, _outside;

    /// <summary>Lets a panel be dragged by <paramref name="h"/>, wherever it is; buttons in it keep their clicks.</summary>
    public void Handle(string id, Control h)
    {
        Point? at = null; PixelPoint last = default;
        h.PointerPressed += (_, e) => at = e.GetCurrentPoint(h).Properties.IsLeftButtonPressed ? e.GetPosition(h) : null;
        h.PointerMoved += (_, e) =>
        {
            if (at is not Point a) return;
            var p = e.GetPosition(h);
            if (!e.GetCurrentPoint(h).Properties.IsLeftButtonPressed) { at = null; return; }
            if (_drag == null)
            {
                if (Math.Abs(p.X - a.X) + Math.Abs(p.Y - a.Y) < 8) return;
                _drag = id; _outside = TopLevel.GetTopLevel(h) != TopLevel.GetTopLevel(this); e.Pointer.Capture(h);
            }
            DragTo(last = h.PointToScreen(p));
        };
        h.PointerReleased += (_, _) =>
        {
            at = null; if (_drag != id) return;
            var to = _to; bool own = _own; CancelDrag();
            if (own || to != null) Avalonia.Threading.Dispatcher.UIThread.Post(() => Dropped?.Invoke(id, own ? null : to, last));   // after this event: the panel may leave its window
        };
        h.PointerCaptureLost += (_, _) => { at = null; if (_drag == id) CancelDrag(); };
    }

    public bool Dragging => _drag != null;
    public void CancelDrag() { _drag = null; _to = null; _own = false; _mark.IsVisible = false; }

    void DragTo(PixelPoint screen)
    {
        var p = this.PointToClient(screen);
        _to = null; _own = false; Rect? show = null;
        if (!new Rect(_size).Contains(p)) _own = true;
        else
        {
            var l = Frozen(_l); int edge = EdgeColumn(p.X);
            if (edge >= 0)
            {
                Remove(l, _drag); l.Cols[edge].Add(_drag); l.H.TryAdd(_drag, 300); _to = l;
            }
            else
            {
                var (on, r) = Rects(_l, _size).FirstOrDefault(kv => kv.Value.Inflate(new Thickness(0, 0, Line, Gap)).Contains(p));
                if (on == null && ColumnAt(p.X) is var under and >= 0) { on = _l.Cols[under][^1]; r = new Rect(0, p.Y - 1, 1, 1); }   // the empty rest of a column
                double f = on == null ? 0.5 : (p.Y - r.Y) / Math.Max(1, r.Height);
                if (on == _drag && _outside) _to = l;   // onto the note in its place
                else if (f is > 1 / 3.0 and < 2 / 3.0) _own = true;
                else if (on != _drag)
                {
                    if (l.Find(_drag).col < 0 && !l.H.ContainsKey(_drag)) l.H[_drag] = 300;
                    double h = l.H[_drag]; Remove(l, _drag);
                    var (c, row) = l.Find(on); double has = l.H[on];
                    double get = Math.Min(h, Math.Max((has - Gap) / 2, Math.Min(_panes[_drag].Natural, has - Gap - _panes[on].Min)));
                    l.H[_drag] = get = Math.Max(get, Math.Min(h, Useful)); l.H[on] = Math.Max(has - get - Gap, Math.Min(has, Useful * 0.6));   // beside a low panel the column's tallest gives the rest
                    l.Cols[c].Insert(f < 0.5 ? row : row + 1, _drag); _to = l;
                }
            }
            // the column that took the spare width doesn't any more: a share of it stays, the rest goes to the new one
            if (_to != null && Star(_l) is var s0 && Star(_to) != s0) _to.W[s0] = Math.Min(_to.W[s0], _size.Width * 0.35);
            if (_to != null && !_outside && _to.SamePlaces(_l)) _to = null;
            if (_to != null) show = Rects(_to, _size)[_drag];
            else if (_own) show = new Rect(p.X - 130, p.Y - 20, 260, 160);
        }
        _mark.IsVisible = show != null; _grip.IsVisible = false;
        if (show is not Rect at) return;
        _markText.Text = _own ? I18n.T(_panes[_drag].Title) + "\n" + I18n.T("Own window") : _panes[_drag].Title;
        _markAt = at; InvalidateArrange(); _mark.InvalidateMeasure();
    }

    /// <summary>The column with panels at this x, else -1.</summary>
    int ColumnAt(double x)
    {
        var w = Widths(_l, _size.Width);
        for (int c = 0; c < 3; c++) if (_l.Cols[c].Count > 0) { if (x <= w[c] + Line) return c; x -= w[c] + Line; }
        return -1;
    }

    /// <summary>An empty column whose edge the pointer is at, else -1. The dragged panel's own column counts as empty when it is alone there.</summary>
    int EdgeColumn(double x)
    {
        bool Empty(int c) => _l.Cols[c].Count == 0;
        if (Empty(0) && Empty(1) && Empty(2)) return 1;
        if (Empty(0) && x < EdgeZone) return 0;
        if (Empty(2) && x > _size.Width - EdgeZone) return 2;
        if (Empty(1) && !Empty(0) && !Empty(2) && Math.Abs(x - Widths(_l, _size.Width)[0]) < EdgeZone / 2) return 1;
        return -1;
    }

    /// <summary>Dots at the top of the panel under the pointer: here it can be dragged.</summary>
    void ShowGrip(Point p)
    {
        if (_drag != null) return;
        var (id, r) = Rects(_l, _size).FirstOrDefault(kv => kv.Value.Contains(p));
        _grip.IsVisible = id != null; if (id == null) return;
        var at = new Rect(r.Center.X - 13, r.Y + 4, 26, 7);
        if (at != _gripAt) { _gripAt = at; InvalidateArrange(); }
    }
}
