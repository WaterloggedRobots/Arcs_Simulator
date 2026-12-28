using System.Text.Json.Nodes;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Input;
using Avalonia.Interactivity;
using Avalonia.Layout;
using Avalonia.Media;

namespace ArcsSim.Desktop.Controls;

/// <summary>Which panels are in which of the three columns: a column is rows from top to bottom, a row is panels side by side.
/// Based on rows (<see cref="ByRows"/>) all of it is transposed: "columns" are three rows from top to bottom, their "rows" stand side by
/// side, and the panels in one of those are on top of each other; H is then a width, S a share of the height and W the heights.</summary>
public sealed class DockLayout
{
    public List<List<string>>[] Cols = { new(), new(), new() };
    /// <summary>How high a panel's row is, and which share of its row's width it has (any unit).</summary>
    public Dictionary<string, double> H = new(), S = new();
    public double[] W = { 319, 800, 377 };
    public bool ByRows;
    /// <summary>Panels that size themselves (<see cref="DockArea.Add"/>), until a bar beside them is dragged.</summary>
    public HashSet<string> Auto = new();

    /// <summary>Columns of rows with one panel each.</summary>
    public static List<List<string>>[] Rows(params string[][] cols) => cols.Select(c => c.Select(r => r.Split(' ').ToList()).ToList()).ToArray();
    public DockLayout Clone() => new() { Cols = Cols.Select(c => c.Select(r => r.ToList()).ToList()).ToArray(), H = new(H), S = new(S), W = W.ToArray(), Auto = new(Auto), ByRows = ByRows };
    public (int col, int row, int at) Find(string id)
    {
        for (int c = 0; c < 3; c++) for (int r = 0; r < Cols[c].Count; r++) if (Cols[c][r].IndexOf(id) is var i and >= 0) return (c, r, i);
        return (-1, -1, -1);
    }
    public List<string> RowOf(string id) => Find(id) is var (c, r, _) && c >= 0 ? Cols[c][r] : null;
    public bool SamePlaces(DockLayout o) => ByRows == o.ByRows && Cols.Zip(o.Cols).All(p => p.First.Count == p.Second.Count && p.First.Zip(p.Second).All(q => q.First.SequenceEqual(q.Second)));
}

/// <summary>
/// The panels of the main window in three columns of any number of rows, and any number of panels side by side in a row. A panel
/// is dragged by its header: near the top or bottom of another panel it goes above or below that one's row, near its left or right
/// edge beside it into the row, onto the edge of the window it opens an empty column again, onto the middle of a panel or out of
/// the window it gets a window of its own (<see cref="Dropped"/>). Bars between rows, the edges between the columns (always the
/// whole column) and the bars inside a row resize. A panel that is <see cref="SetThin"/> is only as thick as a bar. The panels are all direct children, so the 3D view keeps its GL context when it moves inside.
/// In a layout based on rows everything here is reckoned with x and y swapped (<see cref="Turn(Rect)"/>) and turned back where it meets the screen.
/// </summary>
public sealed class DockArea : Panel
{
    public const double Gap = 6;          // the bar between two rows
    const double Line = 1, EdgeZone = 70, ColMin = 240, CellMin = 120, SideMin = 160, Useful = 200;

    sealed class Pane { public string Title; public Control Body; public double Min, Natural; public int Rank; public bool Fixed, Self, Thin; public Border Strip; }
    readonly Dictionary<string, Pane> _panes = new();
    readonly Dictionary<string, (int col, int row, int at, double h, double share, List<string> mates)> _back = new();   // where the ones outside go back to
    readonly HashSet<string> _gone = new();   // of those, the deleted ones
    readonly List<(Border bar, int col, int row, int at)> _bars = new();
    readonly Border _mark = new() { IsVisible = false, IsHitTestVisible = false, Background = new SolidColorBrush(Color.Parse("#903d7be0")), BorderBrush = new SolidColorBrush(Color.Parse("#7fa6ec")), BorderThickness = new Thickness(2), CornerRadius = new CornerRadius(4), ZIndex = 20 };
    readonly TextBlock _markText = new() { FontSize = 14, FontWeight = FontWeight.SemiBold, Foreground = Brushes.White, HorizontalAlignment = HorizontalAlignment.Center, VerticalAlignment = VerticalAlignment.Center, TextAlignment = TextAlignment.Center };
    readonly Control _grip;
    // the three big columns' borders, while something is dragged
    readonly Border[] _frames = Enumerable.Range(0, 3).Select(_ => new Border { IsVisible = false, IsHitTestVisible = false, ZIndex = 18, CornerRadius = new CornerRadius(3) }).ToArray();
    static readonly IBrush FrameB = new SolidColorBrush(Color.Parse("#ffffffff")), FrameDimB = new SolidColorBrush(Color.Parse("#80ffffff"));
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
        Children.Add(_grip); Children.Add(_mark); Children.AddRange(_frames);
        AddHandler(PointerMovedEvent, (_, e) => ShowGrip(e.GetPosition(this)), RoutingStrategies.Tunnel, handledEventsToo: true);
        PointerExited += (_, _) => _grip.IsVisible = false;
    }

    /// <summary>A panel released over this area or outside it: the layout it asked for, or null for a window of its own.</summary>
    public event Action<string, DockLayout, PixelPoint> Dropped;
    /// <summary>A thin panel was clicked: its id, and the strip that stands for it.</summary>
    public event Action<string, Border> Picked;
    /// <summary>A bar was dragged.</summary>
    public event Action Resized;
    /// <summary>Where a panel released here outside the layout opens its window.</summary>
    public Func<string, PixelPoint, (PixelPoint at, Size size)?> OwnPlace;

    // ------------------------------------------------------------------ panels
    /// <summary>rank: in a column, the panel with the lowest one takes what the others leave. A fixed one is always min high.
    /// One that sizes itself (self) has its share of the row, one n-th, or alone in a row a third of the height, until it is resized by hand.</summary>
    public void Add(string id, string title, Control body, int rank, double min, bool isFixed = false, bool self = false)
    {
        var p = _panes[id] = new Pane { Title = title, Body = body, Rank = rank, Min = min, Fixed = isFixed, Self = self };
        body.ClipToBounds = true; if (!self) return;
        p.Strip = new Border { Background = BarB, Cursor = new Cursor(StandardCursorType.SizeAll) };
        ToolTip.SetTip(p.Strip, title);
        void Shade(bool over) => p.Strip.Background = p.Strip.Classes.Contains("on") ? StripOnB : over ? StripB : BarB;   // on: selected
        p.Strip.PointerEntered += (_, _) => Shade(true); p.Strip.PointerExited += (_, _) => Shade(false); p.Strip.Classes.CollectionChanged += (_, _) => Shade(false);
        Handle(id, p.Strip); p.Strip.Tapped += (_, _) => Picked?.Invoke(id, p.Strip);
    }
    static readonly IBrush BarB = new SolidColorBrush(Color.Parse("#16171b")), StripB = new SolidColorBrush(Color.Parse("#3d5a8f")), StripOnB = new SolidColorBrush(Color.Parse("#5b8def"));

    /// <summary>Nothing to show in it: only as thick as a bar, by which it can still be dragged. When it opens again it sizes itself,
    /// or has the size it was given by hand.</summary>
    public void SetThin(string id, bool on)
    {
        if (!_panes.TryGetValue(id, out var p) || p.Strip == null || p.Thin == on) return;
        if (on && _size.Width > 0) _l = Frozen(_l);
        p.Thin = on; Layout = _l;
    }
    public bool Has(string id) => _panes.ContainsKey(id);
    public IEnumerable<string> Ids => _l.Cols.SelectMany(c => c).SelectMany(r => r);
    bool Thin(string id) => _panes[id].Thin;
    bool ByRows => _l.ByRows;
    Rect Turn(Rect r) => ByRows ? new Rect(r.Y, r.X, r.Height, r.Width) : r;
    Size Turn(Size s) => ByRows ? new Size(s.Height, s.Width) : s;
    Point Turn(Point p) => ByRows ? new Point(p.Y, p.X) : p;
    /// <summary>The area's size as the layout reckons it.</summary>
    Size Room() => Turn(_size);
    bool Stretches(string id) => (ByRows || !_panes[id].Fixed) && !Thin(id);
    /// <summary>It takes a share of its row; a fixed one on top of others in a layout based on rows doesn't.</summary>
    bool Shares(string id) => !(ByRows && _panes[id].Fixed) && !Thin(id);
    double MinHigh(string id) => ByRows ? SideMin : _panes[id].Min;
    double MinWide(string id) => ByRows ? _panes[id].Min : CellMin;
    bool Stretches(List<string> row) => row.Any(Stretches);
    bool Thin(List<string> row) => row.All(Thin);
    bool Thin(List<List<string>> col) => col.All(Thin);
    double MinOf(List<string> row) => Thin(row) ? Gap : row.Where(x => !Thin(x)).Max(MinHigh);
    /// <summary>The least width of a column.</summary>
    double MinOf(List<List<string>> col) => Thin(col) ? Gap : !ByRows ? ColMin : col.Max(r => r.Sum(x => Thin(x) ? Gap : _panes[x].Min) + Gaps(r.Select(Thin)).Sum());
    /// <summary>Its width can be chosen.</summary>
    bool Stretches(List<List<string>> col) => !Thin(col) && (!ByRows || col.Any(r => r.Any(Shares)));
    int RankOf(List<string> row) => row.Where(Stretches).Min(x => _panes[x].Rank);
    /// <summary>The panel a row's height is kept with.</summary>
    string Lead(List<string> row) => row.OrderBy(x => Thin(x) ? 1 : 0).ThenBy(x => _panes[x].Fixed ? 1 : 0).ThenBy(x => _panes[x].Rank).First();
    double High(DockLayout l, List<string> row) => l.H.TryGetValue(Lead(row), out var h) && double.IsFinite(h) ? h : 200;
    void High(DockLayout l, List<string> row, double h) { foreach (var id in row) l.H[id] = h; }
    /// <summary>The space after each of these: a bar, but beside a thin one, which is a bar itself.</summary>
    static double[] Gaps(IEnumerable<bool> thin) { var t = thin.ToList(); return t.Select((x, i) => !x && t.Skip(i + 1).Contains(false) ? Gap : 0).ToArray(); }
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
            foreach (var (b, _, _, _) in _bars) Children.Remove(b);
            _bars.Clear();
            for (int c = 0; c < 3; c++)
            {
                var col = _l.Cols[c]; var gaps = Gaps(col.Select(Thin));
                for (int r = 0; r < col.Count; r++)
                {
                    if (gaps[r] > 0) AddBar(c, r, -1, col.Take(r + 1).Any(Stretches) && col.Skip(r + 1).Any(Stretches));
                    var side = Gaps(col[r].Select(Thin)); for (int i = 0; i < side.Length; i++) if (side[i] > 0) AddBar(c, r, i, col[r].Take(i + 1).Any(Shares) && col[r].Skip(i + 1).Any(Shares));
                }
                if (!Thin(col) && _l.Cols.Skip(c + 1).Any(x => !Thin(x))) AddBar(c, -1, -1, true);
            }
            foreach (var (id, p) in _panes)
            {
                bool docked = Docked(id);
                if (docked) { _back.Remove(id); _gone.Remove(id); }
                if (docked && p.Body.Parent == null) Children.Add(p.Body);
                else if (!docked && p.Body.Parent == this) Children.Remove(p.Body);
                bool strip = docked && p.Thin; p.Body.IsVisible = !strip;
                if (strip && p.Strip.Parent == null) Children.Add(p.Strip); else if (!strip && p.Strip?.Parent == this) Children.Remove(p.Strip);
            }
            InvalidateMeasure(); InvalidateArrange();
        }
    }

    /// <summary>Something else in the panel's place (a note), or the panel itself again.</summary>
    public void SetBody(string id, Control body)
    {
        var p = _panes[id];
        if (p.Body.Parent == this) Children.Remove(p.Body);
        p.Body = body; body.ClipToBounds = true; Layout = _l;
    }

    /// <summary>Takes a panel out; its neighbour gets the room, and it is remembered where it was.</summary>
    public void Take(string id)
    {
        var l = Frozen(_l); if (Out(l, id)) Layout = l;
    }

    bool Out(DockLayout l, string id)
    {
        var (c, r, i) = l.Find(id); if (c < 0) return false;
        var mates = l.Cols[c][r].Where(x => x != id).ToList(); double all = l.Cols[c][r].Sum(x => l.S.GetValueOrDefault(x));
        double h = l.H[id], share = mates.Count > 0 && all > 0 ? l.S.GetValueOrDefault(id) / all : 0;
        Remove(l, id); _back[id] = (c, r, i, h, share, mates);
        return true;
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
        var col = l.Cols[c]; double min = MinHigh(id); l.S.Remove(id); if (_panes[id].Self) l.Auto.Add(id);
        if (!Thin(id) && col.Where(Stretches).MaxBy(x => High(l, x)) is { } tall)
        {
            want = Math.Clamp(want, min, Math.Max(min, Math.Min(High(l, tall) / 2, High(l, tall) - MinOf(tall)) - Gap));
            High(l, tall, High(l, tall) - want - Gap);
        }
        l.H[id] = want; col.Insert(Math.Clamp(row, 0, col.Count), new() { id }); Layout = l;
    }

    /// <summary>A new panel in the row of another, left or right of it.</summary>
    public void InsertBeside(string id, string on, bool after)
    {
        var l = Frozen(_l); if (l.Find(id).col >= 0 || l.Find(on).col < 0) return;
        Beside(l, id, on, after); Layout = l;
    }

    /// <summary>Puts a panel that isn't in l beside another one, which gives it half of its width.</summary>
    void Beside(DockLayout l, string id, string on, bool after)
    {
        var row = l.RowOf(on); double h = Thin(row) && l.H.TryGetValue(id, out var own) ? own : High(l, row), mean = row.Where(x => l.S.ContainsKey(x)).Select(x => l.S[x]).DefaultIfEmpty(100).Average();
        double half = Shares(on) && Shares(id) && !l.Auto.Contains(on) && l.S.TryGetValue(on, out var s) ? l.S[on] = s / 2 : mean;
        l.S[id] = half; if (_panes[id].Self) l.Auto.Add(id);
        row.Insert(row.IndexOf(on) + (after ? 1 : 0), id); High(l, row, h);
    }

    public void PutBack(string id) => Layout = WithBack(Frozen(_l), id);

    DockLayout WithBack(DockLayout l, string id)
    {
        if (!_back.TryGetValue(id, out var b) || l.Find(id).col >= 0) return l;
        if (b.mates.Select(l.RowOf).FirstOrDefault(x => x != null) is { } mates)   // its row is still there
        {
            double h = High(l, mates); l.S[id] = b.share is > 0 and < 1 ? b.share / (1 - b.share) * mates.Sum(x => l.S.GetValueOrDefault(x)) : 0;
            if (l.S[id] <= 0) l.S[id] = mates.Select(x => l.S.GetValueOrDefault(x)).Where(x => x > 0).DefaultIfEmpty(1).Average();
            if (Thin(mates) && !Thin(id)) h = Room(l, id, l.Cols[l.Find(mates[0]).col], l.Find(mates[0]).row, b.h);
            mates.Insert(Math.Min(b.at, mates.Count), id); High(l, mates, h);
            return l;
        }
        var col = l.Cols[b.col]; int row = Math.Min(b.row, col.Count);
        l.H[id] = Room(l, id, col, row, b.h); col.Insert(row, new() { id });
        return l;
    }

    /// <summary>The height a panel gets back at this row, up to h: a neighbour gives it.</summary>
    double Room(DockLayout l, string id, List<List<string>> col, int row, double h)
    {
        var near = Thin(id) ? null : col.Take(row).LastOrDefault(Stretches) ?? col.Skip(row).FirstOrDefault(Stretches); if (near == null) return h;
        h = Math.Max(MinHigh(id), Math.Min(h, High(l, near) - MinOf(near) - Gap)); High(l, near, High(l, near) - h - Gap);
        return h;
    }

    void Remove(DockLayout l, string id)
    {
        var (c, r, i) = l.Find(id); if (c < 0) return;
        var col = l.Cols[c]; col[r].RemoveAt(i); if (!Thin(col[r])) return;   // the others in the row share its width
        int next = r > 0 ? r - 1 : col[r].Count > 0 ? 1 : 0; if (col[r].Count == 0) col.RemoveAt(r);
        if (!Thin(id) && next < col.Count && col[next] is var near && Stretches(near)) High(l, near, High(l, near) + l.H[id] + Gap);   // else the column's main panel takes it
    }

    // ------------------------------------------------------------------ based on columns or on rows
    /// <summary>The whole layout on the other base, with every panel as near its place as that base allows; the panels in windows stay out.</summary>
    public void Rebase(bool rows)
    {
        if (_l.ByRows == rows) return;
        var l = Frozen(_l); var outside = _back.Keys.Where(k => !_gone.Contains(k)).ToList();
        foreach (var id in outside.AsEnumerable().Reverse()) l = WithBack(l, id);
        l = OnBase(l, rows); Forget(); _l = l;
        foreach (var id in outside) Out(l, id);
        Layout = l;
    }

    /// <summary>This layout on the base asked for: of all the ways to cut the area into up to three columns (or rows), the one that moves the panels least.</summary>
    public DockLayout OnBase(DockLayout l, bool rows)
    {
        if (l.ByRows == rows || !l.Cols.Any(c => c.Count > 0)) { l = l.Clone(); l.ByRows = rows; return l; }
        var keep = _l; var size = _size.Width > 0 ? _size : new Size(1600, 900);
        _l = l; var was = Rects(l, size);
        _l = new DockLayout { ByRows = rows }; var at = was.ToDictionary(kv => kv.Key, kv => Turn(kv.Value)); var room = Turn(size);
        var cuts = at.Values.Select(r => Math.Round(r.X)).Where(x => x > 1).Distinct().OrderBy(x => x).ToList(); DockLayout best = null; double least = double.MaxValue;
        for (int i = -1; i < cuts.Count; i++)
            for (int j = i; j < cuts.Count; j++)
            {
                if (i < 0 && j >= 0) continue;
                var bands = at.GroupBy(kv => (i >= 0 && kv.Value.Center.X > cuts[i] ? 1 : 0) + (j > i && kv.Value.Center.X > cuts[j] ? 1 : 0)).OrderBy(g => g.Key).ToList();
                // the 3D view's is the middle one, so that the empty ones are at the edges
                int first = bands.Count == 3 ? 0 : bands.Count == 1 ? 1 : bands[0].Any(kv => Kind(kv.Key) == "view") ? 1 : 0;
                var n = new DockLayout { ByRows = rows, Auto = new(l.Auto) };
                for (int b = 0; b < bands.Count; b++)
                {
                    n.W[first + b] = bands[b].Max(kv => kv.Value.Right) - bands[b].Min(kv => kv.Value.X);
                    foreach (var (id, r) in bands[b].OrderBy(kv => kv.Value.Y).ThenBy(kv => kv.Value.X))
                    {
                        // into the row it overlaps, unless it is over or under one of that row
                        var row = n.Cols[first + b].FirstOrDefault(x => x.All(y => Shared(at[y].Y, at[y].Bottom, r.Y, r.Bottom) > 0.5 && Shared(at[y].X, at[y].Right, r.X, r.Right) < 0.5));
                        if (row == null) n.Cols[first + b].Add(new() { id }); else row.Insert(row.TakeWhile(y => at[y].X < r.X).Count(), id);
                        var open = Thin(id) ? new Size(l.H.GetValueOrDefault(id, 300), l.S.GetValueOrDefault(id, 300)) : r.Size;   // a thin one takes the size it opens to along
                        n.S[id] = open.Width; n.H[id] = open.Height;
                    }
                    foreach (var row in n.Cols[first + b]) if (row.Where(x => !Thin(x)).ToList() is { Count: > 0 } wide) High(n, wide, wide.Average(x => n.H[x]));
                }
                _l = n; double off = Places(n, room).panels.Sum(kv => at[kv.Key] is var a ? Math.Abs(a.X - kv.Value.X) + Math.Abs(a.Y - kv.Value.Y) + Math.Abs(a.Right - kv.Value.Right) + Math.Abs(a.Bottom - kv.Value.Bottom) : 0) + bands.Count;
                if (off < least) { least = off; best = n; }
            }
        _l = keep;
        return best;
    }

    /// <summary>How much of the shorter of two stretches lies in the other.</summary>
    static double Shared(double a, double b, double c, double d) => (Math.Min(b, d) - Math.Max(a, c)) / Math.Max(1, Math.Min(b - a, d - c));

    // ------------------------------------------------------------------ saved with the settings
    public JsonObject Save()
    {
        var l = Frozen(_l);
        foreach (var id in _back.Keys.Where(k => !_gone.Contains(k)).Reverse().ToList()) l = WithBack(l, id);   // as if everything was in, but for the deleted ones
        return new JsonObject
        {
            ["v"] = 3, ["base"] = l.ByRows ? "rows" : "columns", ["cols"] = new JsonArray(l.Cols.Select(c => (JsonNode)new JsonArray(c.Select(r => r.Count == 1 ? (JsonNode)r[0] : new JsonArray(r.Select(x => (JsonNode)x).ToArray())).ToArray())).ToArray()),
            ["h"] = new JsonObject(l.H.Where(kv => double.IsFinite(kv.Value)).Select(kv => KeyValuePair.Create(kv.Key, (JsonNode)Math.Round(kv.Value)))),
            ["s"] = new JsonObject(l.Cols.SelectMany(c => c).Where(r => r.Count > 1).SelectMany(r => r).Where(l.S.ContainsKey).Select(x => KeyValuePair.Create(x, (JsonNode)Math.Round(l.S[x], 1)))),
            ["auto"] = new JsonArray(l.Auto.Select(x => (JsonNode)x).ToArray()),
            ["w"] = new JsonArray(l.W.Select(x => (JsonNode)Math.Round(x)).ToArray()),
        };
    }

    /// <summary>A saved layout over the default one: no panel is in it twice, whatever the file says. One it doesn't have was deleted,
    /// but in a file of the first version (no "v"), where every panel was always there. A row is a name or, side by side, a list of names.</summary>
    public DockLayout Read(JsonObject o, DockLayout def)
    {
        if (o?["cols"] is not JsonArray { Count: 3 } cols) return def;
        var l = def.Clone(); l.ByRows = o["base"]?.ToString() == "rows"; var seen = new HashSet<string>();
        for (int c = 0; c < 3; c++) l.Cols[c] = (cols[c] as JsonArray ?? new()).Select(r => InRow(r).Where(x => _panes.ContainsKey(x) && seen.Add(x)).ToList()).Where(r => r.Count > 0).ToList();
        if (o["v"] == null) for (int c = 0; c < 3; c++) foreach (var id in def.Cols[c].SelectMany(r => r)) if (seen.Add(id)) l.Cols[c].Add(new() { id });
        if (o["h"] is JsonObject h) foreach (var id in _panes.Keys) if (Runtime.Sim.Num(h[id]) is double v && v > 0) l.H[id] = v;
        if (o["s"] is JsonObject s) foreach (var id in _panes.Keys) if (Runtime.Sim.Num(s[id]) is double v && v > 0) l.S[id] = v;
        l.Auto = _panes.Where(p => p.Value.Self && (o["auto"] is not JsonArray a || a.Any(x => x?.ToString() == p.Key))).Select(p => p.Key).ToHashSet();
        if (o["w"] is JsonArray { Count: 3 } w) for (int c = 0; c < 3; c++) if (Runtime.Sim.Num(w[c]) is double v && v > 0) l.W[c] = v;
        return l;
    }

    /// <summary>The panels of one saved row.</summary>
    public static IEnumerable<string> InRow(JsonNode row) => (row as JsonArray ?? new JsonArray(row?.DeepClone())).Select(x => x?.ToString()).Where(x => x != null);

    // ------------------------------------------------------------------ sizes
    /// <summary>The column that takes the width the others leave: the 3D view's, else the timeline's, else the middle.</summary>
    int Star(DockLayout l)
    {
        foreach (var id in new[] { "view", "timeline" }) for (int c = 0; c < 3; c++) if (l.Cols[c].Any(r => r.Any(x => Kind(x) == id))) return c;
        return !Thin(l.Cols[1]) ? 1 : !Thin(l.Cols[2]) ? 2 : !Thin(l.Cols[0]) ? 0 : Math.Max(0, Array.FindIndex(l.Cols, c => c.Count > 0));
    }

    double[] Widths(DockLayout l, double total)
    {
        var w = new double[3]; var on = Enumerable.Range(0, 3).Where(c => l.Cols[c].Count > 0).ToList(); if (on.Count == 0) return w;
        int star = Star(l); total -= Line * (on.Count - 1);
        foreach (var c in on) w[c] = !Stretches(l.Cols[c]) ? MinOf(l.Cols[c]) : ByRows && c != star && l.Cols[c].SelectMany(r => r).Where(x => !Thin(x)).All(l.Auto.Contains) ? total / 3 : Math.Max(MinOf(l.Cols[c]), l.W[c]);
        double rest = total - on.Where(c => c != star).Sum(c => w[c]);
        double least = MinOf(l.Cols[star]);
        if (rest < least && on.Count > 1)
        {
            var give = on.Where(c => c != star && Stretches(l.Cols[c])).ToList(); if (give.Count == 0) give = on.Where(c => c != star).ToList();
            double k = Math.Max(0, total - least - on.Except(give).Where(c => c != star).Sum(c => w[c])) / give.Sum(c => w[c]);
            foreach (var c in give) w[c] *= k;
            rest = total - on.Where(c => c != star).Sum(c => w[c]);
        }
        w[star] = Math.Max(0, rest);
        return w;
    }

    double[] Heights(DockLayout l, int c, double total)
    {
        var rows = l.Cols[c]; int n = rows.Count; double all = total; total = Math.Max(0, total - Gaps(rows.Select(Thin)).Sum());
        var min = rows.Select(MinOf).ToArray();
        var h = rows.Select((r, i) => !Stretches(r) ? min[i] : Math.Max(min[i], r.Where(x => !Thin(x)).All(l.Auto.Contains) ? all / (ByRows ? rows.Count(x => !Thin(x)) : 3) : High(l, r))).ToArray();
        double stiff = Enumerable.Range(0, n).Where(i => !Stretches(rows[i])).Sum(i => min[i]);
        if (!rows.Any(Stretches)) { if (stiff > total) for (int i = 0; i < n; i++) h[i] *= total / stiff; return h; }   // only fixed ones: the rest of the column stays empty
        int flex = Enumerable.Range(0, n).Where(i => Stretches(rows[i])).MinBy(i => RankOf(rows[i]));
        h[flex] = total - (h.Sum() - h[flex]);
        double lack = min[flex] - h[flex];
        if (lack > 0)   // the others give way, down to their least
        {
            h[flex] = min[flex];
            for (int i = n - 1; i >= 0 && lack > 0; i--) if (i != flex) { double d = Math.Min(lack, h[i] - min[i]); h[i] -= d; lack -= d; }
            if (lack > 0) { double k = Math.Max(0, total - stiff) / (h.Sum() - stiff); for (int i = 0; i < n; i++) if (Stretches(rows[i])) h[i] *= k; }
        }
        return h;
    }

    /// <summary>The widths of the panels in a row that is this wide.</summary>
    double[] Across(DockLayout l, List<string> row, double total)
    {
        var w = row.Select(x => Thin(x) ? Gap : Shares(x) ? 0 : _panes[x].Min).ToArray(); var on = Enumerable.Range(0, row.Count).Where(i => Shares(row[i])).ToList();
        if (on.Count == 0 && !Thin(row)) return w;   // only fixed ones: the rest stays empty
        if (on.Count == 0) { w[0] = total; for (int i = 1; i < w.Length; i++) w[i] = 0; return w; }
        total = Math.Max(0, total - w.Sum() - Gaps(row.Select(Thin)).Sum());
        var self = on.Where(i => l.Auto.Contains(row[i])).ToList(); var rest = on.Except(self).ToList();
        foreach (var i in self) w[i] = total / on.Count;
        double mean = rest.Where(i => l.S.ContainsKey(row[i])).Select(i => l.S[row[i]]).DefaultIfEmpty(1).Average();
        double Share(int i) => l.S.TryGetValue(row[i], out var s) && s > 0 ? s : Math.Max(mean, 0.001);
        double shares = rest.Sum(Share), left = total - self.Sum(i => w[i]); foreach (var i in rest) w[i] = left * Share(i) / shares;
        double Least(int i) => Math.Min(MinWide(row[i]), total / on.Count);
        for (int k = 0; k < on.Count; k++)   // too narrow ones get theirs from the widest
        {
            int a = on.MaxBy(i => Least(i) - w[i]); double d = Least(a) - w[a]; if (d < 0.01) break;
            w[a] += d; foreach (var i in on.OrderByDescending(i => w[i])) { double t = Math.Min(d, Math.Max(0, w[i] - Least(i))); w[i] -= t; d -= t; }
        }
        return w;
    }

    /// <summary>Where everything is, as the layout reckons it: the panels, the rows and the columns.</summary>
    (Dictionary<string, Rect> panels, Dictionary<(int, int), Rect> rows, Dictionary<int, Rect> cols) Places(DockLayout l, Size s)
    {
        var o = new Dictionary<string, Rect>(); var rows = new Dictionary<(int, int), Rect>(); var cols = new Dictionary<int, Rect>(); var w = Widths(l, s.Width); double x = 0;
        for (int c = 0; c < 3; c++)
        {
            if (l.Cols[c].Count == 0) continue;
            var h = Heights(l, c, s.Height); var under = Gaps(l.Cols[c].Select(Thin)); double y = 0;
            for (int r = 0; r < h.Length; r++)
            {
                var row = l.Cols[c][r]; var a = Across(l, row, w[c]); var after = Gaps(row.Select(Thin)); double at = x;
                for (int i = 0; i < a.Length; i++) { o[row[i]] = new Rect(at, y, a[i], _panes[row[i]].Fixed && !ByRows ? Math.Min(h[r], _panes[row[i]].Min) : h[r]); at += a[i] + after[i]; }
                rows[(c, r)] = new Rect(x, y, w[c], h[r]); y += h[r] + under[r];
            }
            cols[c] = new Rect(x, 0, w[c], s.Height); x += w[c] + Line;
        }
        return (o, rows, cols);
    }
    /// <summary>The panels on the screen.</summary>
    Dictionary<string, Rect> Rects(DockLayout l, Size s) => Places(l, Turn(s)).panels.ToDictionary(kv => kv.Key, kv => Turn(kv.Value));

    /// <summary>A copy with the sizes on screen written into it, but for the width of the column that only takes what is left.</summary>
    DockLayout Frozen(DockLayout l)
    {
        var o = l.Clone(); if (_size.Width <= 0) return o;
        var (at, rows, _) = Places(l, Room());
        foreach (var ((c, r), box) in rows) if (!Thin(l.Cols[c][r])) High(o, o.Cols[c][r], box.Height);
        foreach (var row in o.Cols.SelectMany(c => c))
        {
            double was = row.Where(x => !Thin(x)).Sum(x => l.S.GetValueOrDefault(x)), now = 0;
            foreach (var id in row) if (!Thin(id)) now += o.S[id] = at[id].Width;
            foreach (var id in row) if (Thin(id) && was > 0 && now > 0 && l.S.TryGetValue(id, out var s)) o.S[id] = s / was * now;   // the share it opens with again
        }
        var w = Widths(l, Room().Width); for (int c = 0; c < 3; c++) if (!Thin(l.Cols[c]) && c != Star(l)) o.W[c] = w[c];
        return o;
    }

    protected override Size MeasureOverride(Size s)
    {
        if (!double.IsFinite(s.Width) || !double.IsFinite(s.Height)) s = new Size(1100, 640);
        foreach (var (id, r) in Rects(_l, s)) (_panes[id].Thin ? _panes[id].Strip : _panes[id].Body).Measure(r.Size);
        foreach (var (b, _, _, _) in _bars) b.Measure(s);
        _mark.Measure(s); _grip.Measure(s); foreach (var f in _frames) f.Measure(s);
        return s;
    }

    protected override Size ArrangeOverride(Size s)
    {
        _size = s;
        var (panels, rows, cols) = Places(_l, Room());
        foreach (var (id, r) in panels) (_panes[id].Thin ? _panes[id].Strip : _panes[id].Body).Arrange(Turn(r));
        foreach (var (b, c, r, i) in _bars)
        {
            if (r < 0) { b.Arrange(Turn(new Rect(cols[c].Right - 2, 0, 5, Room().Height))); continue; }
            var row = rows[(c, r)];
            // a thin panel after it is part of the line, so the bar is right after its panel or row
            b.Arrange(Turn(i < 0 ? new Rect(row.X, row.Bottom, row.Width, Gap) : new Rect(panels[_l.Cols[c][r][i]].Right, row.Y, Gap, row.Height)));
        }
        _mark.Arrange(_markAt); _grip.Arrange(_gripAt);
        for (int c = 0; c < 3; c++) _frames[c].Arrange(cols.TryGetValue(c, out var col) ? Turn(col) : default);
        return s;
    }

    /// <summary>A bar under row <paramref name="row"/>, right of the panel <paramref name="at"/> in that row (at >= 0), or (row -1) the
    /// edge right of the column. What one side gets the other loses; a neighbour at its least, or of a fixed height, passes the
    /// bar's push on to the next. Not live: only fixed ones on a side.</summary>
    void AddBar(int col, int row, int at, bool live)
    {
        bool rows = row >= 0 && at < 0, side = at >= 0;
        var bar = new Border { Background = rows || side ? BarB : Brushes.Transparent, Cursor = !live ? null : new Cursor(rows != ByRows ? StandardCursorType.SizeNorthSouth : StandardCursorType.SizeWestEast), ZIndex = rows || side ? 0 : 5 };
        _bars.Add((bar, col, row, at)); Children.Add(bar); if (!live) return;
        DockLayout from = null; Point start = default;
        void Plain() { if (rows || side) return; bar.Background = Brushes.Transparent; bar.Opacity = 1; }
        bar.PointerPressed += (_, e) =>
        {
            if (!e.GetCurrentPoint(bar).Properties.IsLeftButtonPressed) return;
            from = Frozen(_l); if (!rows && !side) { bar.Background = FrameB; bar.Opacity = 0.75; }
            if (!rows && !side) from.W[Star(_l)] = Widths(_l, Room().Width)[Star(_l)]; start = e.GetPosition(this); e.Pointer.Capture(bar); e.Handled = true;
        };
        bar.PointerMoved += (_, e) =>
        {
            if (from == null) return;
            var d = Turn(e.GetPosition(this)) - Turn(start); var l = from.Clone();
            if (rows)
            {
                var all = l.Cols[col]; var h = all.Select(r => Thin(r) ? Gap : High(l, r)).ToArray(); var was = h.ToArray();
                Push(h, all.Select(MinOf).ToArray(), all.Select(r => !Stretches(r)).ToArray(), row, d.Y);
                for (int i = 0; i < h.Length; i++) if (h[i] != was[i]) { High(l, all[i], h[i]); if (all[i].Where(x => !Thin(x)).All(l.Auto.Contains)) l.Auto.ExceptWith(all[i]); }
            }
            else if (side)
            {
                var ids = l.Cols[col][row]; var w = ids.Select(x => Thin(x) ? Gap : l.S[x]).ToArray();
                Push(w, ids.Select(x => Math.Min(MinWide(x), l.S.GetValueOrDefault(x))).ToArray(), ids.Select(x => !Shares(x)).ToArray(), at, d.X);
                for (int i = 0; i < w.Length; i++) if (!Thin(ids[i])) { l.S[ids[i]] = w[i]; if (d.X != 0) l.Auto.Remove(ids[i]); }
            }
            else
            {
                var on = Enumerable.Range(0, 3).Where(c => l.Cols[c].Count > 0).ToList(); var w = on.Select(c => Thin(l.Cols[c]) ? Gap : l.W[c]).ToArray();
                var was = w.ToArray(); Push(w, on.Select(c => MinOf(l.Cols[c])).ToArray(), on.Select(c => !Stretches(l.Cols[c])).ToArray(), on.IndexOf(col), d.X);
                for (int i = 0; i < w.Length; i++) if (Stretches(l.Cols[on[i]])) { l.W[on[i]] = w[i]; if (ByRows && w[i] != was[i] && l.Cols[on[i]].SelectMany(r => r).Where(x => !Thin(x)).All(l.Auto.Contains)) l.Auto.ExceptWith(l.Cols[on[i]].SelectMany(r => r)); }
            }
            _l.H = l.H; _l.W = l.W; _l.S = l.S; _l.Auto = l.Auto; InvalidateMeasure(); InvalidateArrange();
        };
        bar.PointerReleased += (_, e) => { if (from == null) return; from = null; e.Pointer.Capture(null); Plain(); Resized?.Invoke(); };
        bar.PointerCaptureLost += (_, _) => { from = null; Plain(); };
        if (rows || side) return;
        bar.PointerEntered += (_, _) => { if (_drag == null && from == null) { bar.Background = FrameB; bar.Opacity = 0.4; } };
        bar.PointerExited += (_, _) => { if (from == null) Plain(); };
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
    public void CancelDrag() { _drag = null; _to = null; _own = false; _mark.IsVisible = false; ShowFrames(-2); }

    /// <summary>The borders of the three big columns: strong on the one a panel would land in. -1: none of them, -2: no drag.</summary>
    void ShowFrames(int on)
    {
        for (int c = 0; c < 3; c++)
        {
            var f = _frames[c]; f.IsVisible = on > -2 && !Thin(_l.Cols[c]);
            f.BorderBrush = c == on ? FrameB : FrameDimB; f.BorderThickness = new Thickness(c == on ? 4 : 1.5);
        }
    }

    void DragTo(PixelPoint screen)
    {
        var p = this.PointToClient(screen);
        _to = null; _own = false; Rect? show = null;
        if (!new Rect(_size).Contains(p)) _own = true;
        else
        {
            p = Turn(p); Func<Rect, Rect> near = null;   // where the pointer is, if the panel lands elsewhere because others close up
            var l = Frozen(_l); int edge = EdgeColumn(p.X);
            if (edge >= 0)
            {
                Remove(l, _drag); l.Cols[edge].Add(new() { _drag }); l.H.TryAdd(_drag, 300); l.S.Remove(_drag); if (_panes[_drag].Self) l.Auto.Add(_drag); _to = l;
            }
            else
            {
                var (panels, rows, _) = Places(_l, Room());
                var (on, r) = panels.OrderBy(kv => Thin(kv.Key) ? 0 : 1).FirstOrDefault(kv => kv.Value.Inflate(Thin(kv.Key) ? new Thickness(4) : new Thickness(0, 0, Gap, Gap)).Contains(p));
                if (on == null && ColumnAt(p.X) is var under and >= 0)
                {
                    var (row, box) = rows.FirstOrDefault(kv => kv.Value.Contains(p));
                    on = _l.Cols[under][box == default ? ^1 : row.Item2][^1]; r = ByRows && box != default ? new Rect(p.X - 9, p.Y - 1, 10, 2) : new Rect(p.X - 1, p.Y - 9, 2, 10);   // the empty rest of a column, or under a low panel in its row
                }
                double fx = on == null ? 0.5 : (p.X - r.X) / Math.Max(1, r.Width), fy = on == null ? 0.5 : (p.Y - r.Y) / Math.Max(1, r.Height);
                double dx = Math.Min(fx, 1 - fx), dy = Math.Min(fy, 1 - fy); bool side = dx < dy;
                if (on != null && Thin(on)) { side = _l.RowOf(on).Count > 1; dx = dy = 0; }
                if (on != null)
                {
                    var line = rows[_l.Find(on) is var (oc, or, _) ? (oc, or) : default]; var hit = r; bool thin = Thin(on), beside = side;
                    double Beside(double from, double to, double size, bool after, double all) => thin ? Math.Clamp(after ? to : from - size, 0, Math.Max(0, all - size)) : after ? to - size : from;
                    near = land =>
                    {
                        double w = thin ? land.Width : Math.Min(land.Width, hit.Width / 2), h = thin ? land.Height : Math.Min(land.Height, line.Height / 2);
                        return beside ? new Rect(Beside(hit.X, hit.Right, w, fx >= 0.5, Room().Width), hit.Y, w, hit.Height) : new Rect(line.X, Beside(line.Y, line.Bottom, h, fy >= 0.5, Room().Height), line.Width, h);
                    };
                }
                // its own row, above or below: out of a split row, into a new one
                if (on == _drag && !side && _l.RowOf(on)?.FirstOrDefault(x => x != _drag) is { } mate && Math.Min(dx, dy) < 1 / 3.0) on = mate;
                if (on == _drag && _outside) _to = l;   // onto the note in its place
                else if (Math.Min(dx, dy) > 1 / 3.0) _own = true;
                else if (on != _drag && side)
                {
                    l.H.TryAdd(_drag, 300); Remove(l, _drag); Beside(l, _drag, on, fx >= 0.5); _to = l;
                }
                else if (on != _drag)
                {
                    if (l.Find(_drag).col < 0 && !l.H.ContainsKey(_drag)) l.H[_drag] = 300;
                    double h = l.H[_drag]; Remove(l, _drag); l.S.Remove(_drag); if (_panes[_drag].Self) l.Auto.Add(_drag);
                    var (c, row, _) = l.Find(on); var to = l.Cols[c][row]; double has = High(l, to);
                    if (!Thin(_drag) && Stretches(to))
                    {
                        double get = Math.Min(h, Math.Max((has - Gap) / 2, Math.Min(ByRows ? 0 : _panes[_drag].Natural, has - Gap - MinOf(to))));
                        l.H[_drag] = get = Math.Max(get, Math.Min(h, Useful)); High(l, to, Math.Max(has - get - Gap, Math.Min(has, Useful * 0.6)));   // beside a low panel the column's tallest gives the rest
                    }
                    int at0 = fy < 0.5 ? row : row + 1; if (Thin(to)) l.H[_drag] = Room(l, _drag, l.Cols[c], at0, h);
                    l.Cols[c].Insert(at0, new() { _drag }); _to = l;
                }
            }
            // the column that took the spare width doesn't any more: a share of it stays, the rest goes to the new one
            if (_to != null && Star(_l) is var s0 && Star(_to) != s0) _to.W[s0] = Math.Min(_to.W[s0], Room().Width * 0.35);
            if (_to != null && !_outside && _to.SamePlaces(_l)) _to = null;
            if (_to != null)
            {
                var land = Places(_to, Room()).panels[_drag];
                show = Turn(near == null || land.Inflate(4).Contains(p) ? land : near(land));
            }
            else if (_own && OwnPlace?.Invoke(_drag, screen) is (PixelPoint corner, Size size)) show = new Rect(this.PointToClient(corner), size);
        }
        ShowFrames(_to?.Find(_drag).col ?? -1);
        _mark.IsVisible = show != null; _grip.IsVisible = false;
        if (show is not Rect at) return;
        _markText.Text = _own ? I18n.T(_panes[_drag].Title) + "\n" + I18n.T("Own window") : _panes[_drag].Title;
        _markAt = at; InvalidateArrange(); _mark.InvalidateMeasure();
    }

    /// <summary>The column with panels at this x, else -1.</summary>
    int ColumnAt(double x)
    {
        var w = Widths(_l, Room().Width);
        for (int c = 0; c < 3; c++) if (_l.Cols[c].Count > 0) { if (x <= w[c] + Line) return c; x -= w[c] + Line; }
        return -1;
    }

    /// <summary>An empty column whose edge the pointer is at, else -1. The dragged panel's own column counts as empty when it is alone there.</summary>
    int EdgeColumn(double x)
    {
        bool Empty(int c) => Thin(_l.Cols[c]);
        if (Empty(0) && Empty(1) && Empty(2)) return 1;
        if (Empty(0) && x < EdgeZone) return 0;
        if (Empty(2) && x > Room().Width - EdgeZone) return 2;
        if (Empty(1) && !Empty(0) && !Empty(2) && Math.Abs(x - Widths(_l, Room().Width)[0]) < EdgeZone / 2) return 1;
        return -1;
    }

    /// <summary>Dots at the top of the panel under the pointer: here it can be dragged.</summary>
    void ShowGrip(Point p)
    {
        if (_drag != null) return;
        var (id, r) = Rects(_l, _size).FirstOrDefault(kv => kv.Value.Contains(p) && !Thin(kv.Key));
        _grip.IsVisible = id != null; if (id == null) return;
        var at = new Rect(r.Center.X - 13, r.Y + 4, 26, 7);
        if (at != _gripAt) { _gripAt = at; InvalidateArrange(); }
    }
}
