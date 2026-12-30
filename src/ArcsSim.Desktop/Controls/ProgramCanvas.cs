using System.Globalization;
using System.Text.Json.Nodes;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Input;
using Avalonia.Media;
using ArcsSim.Blocks;

namespace ArcsSim.Desktop.Controls;

/// <summary>
/// The block workspace of program mode: the block list on the left, the program on the right.
/// Left drag moves a block (with what hangs under it) and snaps it to inputs and stacks it fits; right drag pans;
/// the wheel scrolls, Alt / Ctrl + wheel zooms. Edits change <see cref="Doc"/> and raise <see cref="Changed"/>.
/// </summary>
public sealed partial class ProgramCanvas : Control
{
    public JsonObject Doc { get; private set; } = ProgBlocks.Empty();
    /// <summary>Shown under blocks: conversion results, values from the last run, errors.</summary>
    public Dictionary<string, (string text, bool err)> Results = new();
    /// <summary>What the Sim pose and Real pose blocks hold (m, rad).</summary>
    public Dictionary<string, double[]> Kept = new();
    public Dictionary<string, string> SavedNames = new(), ObjectNames = new();
    public HashSet<string> RunBlocks = new(); public string ErrBlock;
    public string Selected { get; private set; }
    /// <summary>The program runs: look, don't touch.</summary>
    public bool Locked;
    /// <summary>Said over the darkened block list while the program runs (null = not running).</summary>
    public string ListNote { get => _listNote; set { if (_listNote != value) { _listNote = value; PaletteChanged?.Invoke(); InvalidateVisual(); } } }
    string _listNote;

    public event Action Changed;
    public event Action<string> SelectionChanged;
    /// <summary>A typed value or name was clicked: (block id, item, its place in this control, text now).</summary>
    public event Action<string, ProgItem, Rect, string> EditField;

    const double PalZ = 0.92, SnapPx = 30, HeadH = 34;   // HeadH: a category's heading above its blocks
    const double ListMin = 130, MiniW = 28, ListTop = 38;   // ListTop: the search box over the list
    double _listW = 320, _listMax = 320, _listOwn;   // as wide as the widest block in the list, or as the user dragged it (0 = not)
    bool _mini;
    double CatW => _mini ? 0 : 98;
    public double PaletteW => _mini ? MiniW : CatW + _listW;
    /// <summary>Where the search box goes: over the list, left of its button (null: folded away, or a program plays).</summary>
    public Rect? SearchBox => _mini || _listNote != null ? null : new Rect(CatW + 8, 6, Math.Max(40, _listW - 45), 26);
    /// <summary>Only the blocks with these words are listed.</summary>
    public string Search { get => _search; set { value = (value ?? "").Trim(); if (value == _search) return; _search = value; _palette = null; _palScroll = 0; InvalidateVisual(); } }
    string _search = "";
    public event Action SearchCleared;

    /// <summary>Every word is in the block's text, its choices, its hint or its category, in English or the language shown.</summary>
    static bool Found(ProgSpec s, string words)
    {
        if (words == "") return true;
        var texts = s.Rows.SelectMany(r => r).SelectMany(i => i.Kind == "menu" ? i.Key == "wait" ? Array.Empty<string>() : i.Options ?? Array.Empty<string>() : new[] { i.Text })
            .Append(s.Tip).Append(s.Type.Replace('_', ' ')).Append(ProgBlocks.Groups.First(g => g.id == s.Group).name).Where(t => !string.IsNullOrEmpty(t)).ToList();
        var all = string.Join(" ", texts) + "\n" + string.Join(" ", texts.Select(t => I18n.T(t)));
        return words.Split(' ', StringSplitOptions.RemoveEmptyEntries).All(w => all.Contains(w, StringComparison.OrdinalIgnoreCase));
    }

    /// <summary>The list's width as dragged (0 = as wide as its blocks), and the list folded away to a strip.</summary>
    public double ListWidth { get => _listOwn; set { _listOwn = value; FitList(); InvalidateVisual(); } }
    public bool ListMini { get => _mini; set { if (_mini == value) return; double was = PaletteW; _mini = value; Widened(was); InvalidateVisual(); } }
    Vector _pan = new(428, 0); double _zoom = 1;
    /// <summary>The block list has another width now.</summary>
    public event Action PaletteChanged;
    /// <summary>The user has dragged the list's edge, folded it away or brought it back.</summary>
    public event Action PaletteEdited;
    List<(JsonObject stack, List<Node> nodes)> _stacks = new();
    List<(string group, double y, Node n)> _palette; double _palScroll, _palH; string _palLang; HashSet<string> _palGroups = new(); double _palFor;

    public ProgramCanvas() { ClipToBounds = true; Focusable = true; }

    // ------------------------------------------------------------------ state
    public void Load(JsonObject doc, bool home)
    {
        Doc = doc ?? ProgBlocks.Empty(); _drag = null;
        if (Selected != null && !ProgBlocks.WalkAll(Doc).Any(b => ProgBlocks.Id(b) == Selected)) Selected = null;
        if (home) { _pan = new(PaletteW + 10, 0); _zoom = 1; }
        Rebuild();
    }

    /// <summary>The language the blocks were laid out in.</summary>
    public string Lang { get; private set; }

    public void Rebuild()
    {
        Lang = I18n.Lang;
        _stacks = ProgBlocks.Stacks(Doc).Select(s => (s, Chain((JsonArray)s["blocks"], D(s["x"]), D(s["y"]), s))).ToList();
        if (_drag != null) LayoutDrag();
        InvalidateVisual();
    }
    static double D(JsonNode n) => Runtime.Sim.Num(n) ?? 0;
    IEnumerable<Node> AllNodes => Walk(_stacks.SelectMany(s => s.nodes));
    Node Find(string id) => id == null ? null : AllNodes.FirstOrDefault(n => n.Id == id);

    void Edited()
    {
        foreach (var b in ProgBlocks.WalkAll(Doc).Where(b => ProgBlocks.Get(ProgBlocks.Type(b)).Grows != null).ToList()) ProgBlocks.FixArgs(b);
        Rebuild();
        ProgBlocks.Pair(Doc, HeadPlace);
        Rebuild(); Changed?.Invoke();
    }

    /// <summary>Where the head of a new thread or column goes: free space to the right of the block that leads to it.</summary>
    (double x, double y) HeadPlace(JsonObject b)
    {
        var id = ProgBlocks.Id(b); var col = _stacks.FirstOrDefault(s => Walk(s.nodes).Any(n => n.Id == id)).nodes; var me = Find(id);
        if (col == null || me == null) return (420, 20);
        double x = col.Max(n => n.X + n.W) + 80, y = ProgBlocks.Type(b) == "extend" ? col[0].Y + 24 : me.Y;
        var taken = _stacks.Where(s => s.nodes != col).SelectMany(s => s.nodes).Select(n => n.Rect.Inflate(16)).ToList();
        for (int i = 0; i < 200; i++)
        {
            var hit = taken.Where(r => r.Intersects(new Rect(x, y, 240, 260))).ToList();
            if (hit.Count == 0) break;
            x = hit.Max(r => r.Right) + 30;
        }
        return (Math.Round(x), Math.Round(y));
    }

    /// <summary>A thread's or column's head is deleted: the block that leads to it goes too.</summary>
    void DropLeads(IEnumerable<JsonObject> heads)
    {
        foreach (var h in heads.Where(h => ProgBlocks.Type(h) is "thread" or "ext").ToList())
            if (AllNodes.FirstOrDefault(n => ProgBlocks.Joins(n.Sp.Type) && n.B["pair"]?.ToString() == h["pair"]?.ToString()) is Node n) { n.List.Remove(n.B); Rebuild(); }
        DropEmpty();
    }

    public void Select(string id)
    {
        if (Selected == id) return;
        Selected = id; InvalidateVisual(); SelectionChanged?.Invoke(id);
    }

    Point ToWorld(Point p) => new((p.X - _pan.X) / _zoom, (p.Y - _pan.Y) / _zoom);
    Rect ToScreen(Rect r) => new(r.X * _zoom + _pan.X, r.Y * _zoom + _pan.Y, r.Width * _zoom, r.Height * _zoom);

    void BuildPalette()
    {
        if (_palette != null && _palLang == I18n.Lang && _palFor == Bounds.Height) return;
        _palFor = Bounds.Height; _palLang = I18n.Lang; _palette = new(); _palGroups.Clear(); double y = 0, wide = 0;
        foreach (var (id, _) in ProgBlocks.Groups)
        {
            bool first = true;
            foreach (var s in ProgBlocks.All.Where(s => s.Group == id && !s.Hidden))
            {
                var b = ProgBlocks.New(s.Type); b["id"] = "";
                var n = Measure(b); wide = Math.Max(wide, n.W);   // of all of them: a search doesn't change the list's width
                if (!Found(s, _search)) continue;
                if (first) { y += HeadH; _palGroups.Add(id); }
                Place(n, 8, y);
                _palette.Add((first ? id : null, y, n)); first = false;
                y += n.H + 9;
            }
            if (first) continue;
            if (_search == "" && Note(id) != null) y += 20;
            y += 8;
        }
        _listMax = Math.Max(300, Math.Ceiling((wide + 16) * PalZ));
        FitList();
        _palH = _search != "" ? y : Math.Max(y, _palette.Last(p => p.group != null).y - HeadH + ListH / PalZ);   // the last category can reach the top too
    }

    double ListH => Math.Max(0, Bounds.Height - ListTop);
    Point ToList(Point p) => new((p.X - CatW) / PalZ, (p.Y - ListTop + _palScroll) / PalZ);

    void FitList()
    {
        double was = PaletteW, w = _listOwn > 0 ? Math.Clamp(_listOwn, ListMin, _listMax) : _listMax;
        if (w == _listW) return;
        _listW = w; Widened(was);
    }
    /// <summary>The blocks keep their distance to the list's edge.</summary>
    void Widened(double was) { if (PaletteW != was) { _pan += new Vector(PaletteW - was, 0); PaletteChanged?.Invoke(); } }

    Rect MiniBtn => _mini ? new(3, 5, MiniW - 6, 22) : new(PaletteW - 29, 5, 22, 22);
    bool OnListEdge(Point p) => !_mini && Math.Abs(p.X - PaletteW) <= 4;

    /// <summary>What can be dragged in from the side panel, under its category.</summary>
    static string Note(string group) => group switch { "motion" => "★ Drag saved paths in from Bookmarks", "pose" => "★ Drag saved points in from Bookmarks", "look" or "cam" => "Drag objects in from the Objects list", _ => null };

    // ------------------------------------------------------------------ render
    static readonly IBrush WorkB = B("#1b1b1b"), PalB = B("#202020"), CatB = B("#242424"), CatOn = B("#373737"), HeadT = B("#b8b8b8"), HeadLit = B("#ffffff"), CatT = B("#dddddd"), DotB = B("#666666");
    static readonly IPen LineP = new Pen(B("#161616"), 1), EdgeP = new Pen(B("#5791db"), 3), ChevP = new Pen(B("#dfdfdf"), 1.5, lineCap: PenLineCap.Round);

    public override void Render(DrawingContext g)
    {
        BuildPalette();
        var all = new Rect(Bounds.Size);
        g.FillRectangle(WorkB, all);
        // dots that move with the workspace
        double step = 32 * _zoom; while (step < 18) step *= 2;
        for (double x = PaletteW + ((_pan.X - PaletteW) % step + step) % step; x < all.Width; x += step)
            for (double y = (_pan.Y % step + step) % step; y < all.Height; y += step) g.FillRectangle(DotB, new Rect(x - 1, y - 1, 2, 2));

        using (g.PushClip(new Rect(PaletteW, 0, Math.Max(0, all.Width - PaletteW), all.Height)))
        using (g.PushTransform(Matrix.CreateScale(_zoom, _zoom) * Matrix.CreateTranslation(_pan)))
        {
            // arrows to threads and columns, under the blocks
            var all2 = AllNodes.Concat(_drag is { Moving: true } dr ? Walk(dr.Nodes) : Array.Empty<Node>()).Where(n => n.B["pair"] != null).ToList();
            foreach (var a in all2.Where(n => ProgBlocks.Joins(n.Sp.Type)))
                if (all2.FirstOrDefault(n => n.Sp.Out == "hat" && n.B["pair"].ToString() == a.B["pair"].ToString()) is Node to) DrawLink(g, a, to);
            // a stack's next block covers the tab of the one above it: draw from the bottom up so tabs stay visible
            foreach (var (_, nodes) in _stacks) foreach (var n in Enumerable.Reverse(nodes)) DrawNode(g, n);
            if (_scriptHint is var (hid, hkey) && Find(hid)?.Pieces.FirstOrDefault(q => q.It.Key == hkey) is Piece hp) g.DrawRectangle(null, SnapPen, new Rect(hp.X, hp.Y, hp.W, hp.H).Inflate(2), 5, 5);
        }

        // the block list
        if (!_mini) DrawList(g, all);
        else g.FillRectangle(CatB, new Rect(0, 0, MiniW, all.Height));
        if (_listNote != null)
        {
            g.FillRectangle(B("#c8171717"), new Rect(0, 0, PaletteW, all.Height));
            double fs = 19; FormattedText t; do t = Txt(I18n.T(_listNote), Brushes.White, fs); while (t.Width > PaletteW - 24 && !_mini && (fs -= 0.5) >= 11);
            if (!_mini) g.DrawText(t, new Point((PaletteW - t.Width) / 2, (all.Height - t.Height) / 2));
            else
            {
                t = Txt(I18n.T(_listNote), Brushes.White, 13);
                using (g.PushTransform(Matrix.CreateRotation(-Math.PI / 2) * Matrix.CreateTranslation((MiniW - t.Height) / 2, (all.Height + t.Width) / 2))) g.DrawText(t, default);
            }
        }
        var mb = MiniBtn; double mx = mb.Center.X, my = mb.Center.Y, k = _mini ? 1 : -1;
        g.DrawRectangle(B(IsPointerOver && mb.Contains(_mouse) ? "#515151" : "#373737"), null, mb, 4, 4);
        foreach (double o in new[] { -2.5, 2.5 }) { g.DrawLine(ChevP, new Point(mx + o - 2 * k, my - 4), new Point(mx + o + 2 * k, my)); g.DrawLine(ChevP, new Point(mx + o + 2 * k, my), new Point(mx + o - 2 * k, my + 4)); }
        g.DrawLine(_sizing || IsPointerOver && OnListEdge(_mouse) && _drag == null && _panning == null ? EdgeP : LineP, new Point(PaletteW, 0), new Point(PaletteW, all.Height));

        if (_drag is Drag d && d.Moving)
        {
            using (g.PushTransform(Matrix.CreateScale(_zoom, _zoom) * Matrix.CreateTranslation(_pan)))
            {
                if (d.Snap is SnapTo sn)
                {
                    if (sn.Piece != null) g.DrawGeometry(HoleB, SnapPen, ValueShape(sn.Piece.It.Accepts is "any" or "all" ? "" : sn.Piece.It.Accepts, new Rect(sn.Piece.X, sn.Piece.Y, sn.Piece.W, sn.Piece.H).Inflate(2)));
                    else g.DrawLine(new Pen(Brushes.White, 4), new Point(sn.X, sn.LineY), new Point(sn.X + 90, sn.LineY));
                }
                using (g.PushOpacity(d.Trash ? 0.4 : 0.9)) foreach (var n in Enumerable.Reverse(d.Nodes)) DrawNode(g, n);
            }
            if (d.Trash)
            {
                g.FillRectangle(B("#b0402020"), new Rect(0, 0, PaletteW, all.Height));
                var t = Txt(I18n.T("Drop here to delete"), Brushes.White, 13);
                if (!_mini) g.DrawText(t, new Point((PaletteW - t.Width) / 2, all.Height / 2 - 8));
            }
        }
    }

    void DrawList(DrawingContext g, Rect all)
    {
        g.FillRectangle(PalB, new Rect(CatW, 0, _listW, all.Height));
        using (g.PushClip(new Rect(CatW, ListTop, _listW, ListH)))
        using (g.PushTransform(Matrix.CreateScale(PalZ, PalZ) * Matrix.CreateTranslation(CatW, ListTop - _palScroll)))
            foreach (var (grp, y, n) in _palette)
            {
                double sy = y * PalZ - _palScroll;
                if (grp != null && sy > -40 && sy < all.Height + 30) g.DrawText(Txt(I18n.T(ProgBlocks.Groups.First(x => x.id == grp).name), HeadLit, 17), new Point(8, y - 27));
                if (sy < all.Height && sy + n.H * PalZ > 0) DrawNode(g, n, true);
                if (_search == "" && Note(n.Sp.Group) is string note && ProgBlocks.All.Last(s => s.Group == n.Sp.Group && !s.Hidden) == n.Sp) g.DrawText(Txt(I18n.T(note), HeadT, 10.5), new Point(8, y + n.H + 9));
            }
        if (_palette.Count == 0) g.DrawText(Txt(I18n.T("No blocks found"), HeadT, 13), new Point(CatW + 12, ListTop + 10));
        g.FillRectangle(CatB, new Rect(0, 0, CatW, all.Height));
        string cur = CurrentGroup(); double cy = 4, ch = CatH;
        foreach (var (id, name) in ProgBlocks.Groups)
        {
            if (id == cur) g.FillRectangle(CatOn, new Rect(0, cy, CatW, ch));
            using var dim = g.PushOpacity(_palGroups.Contains(id) ? 1 : 0.35);
            g.DrawEllipse(Col(ProgBlocks.All.First(s => s.Group == id && !s.Hidden).Color).fill, null, new Point(13, cy + ch / 2), 5, 5);
            double fs = 12; FormattedText t; do t = Txt(I18n.T(name), id == cur ? Brushes.White : CatT, fs); while (t.Width > CatW - 26 && (fs -= 0.5) >= 8);
            g.DrawText(t, new Point(23, cy + (ch - t.Height) / 2));
            cy += ch;
        }
    }

    double CatH => Math.Clamp((Bounds.Height - 8) / ProgBlocks.Groups.Length, 14, 24);
    string CurrentGroup()
    {
        string cur = _palette.FirstOrDefault().group;
        foreach (var (grp, y, _) in _palette) if (grp != null && (y - HeadH - 2) * PalZ <= _palScroll + 1) cur = grp;
        return cur;
    }

    // ------------------------------------------------------------------ hit test
    static Node HitIn(IEnumerable<Node> nodes, Point p)
    {
        foreach (var n in nodes)
        {
            foreach (var m in n.Mouths) if (HitIn(m.Nodes, p) is Node c) return c;
            if (!n.Rect.Contains(p)) continue;
            foreach (var q in n.Pieces) if (q.Child != null && HitIn(new[] { q.Child }, p) is Node k) return k;
            return n;
        }
        return null;
    }
    Node Hit(Point world) { for (int i = _stacks.Count - 1; i >= 0; i--) if (HitIn(_stacks[i].nodes, world) is Node n) return n; return null; }
    static Piece HitPiece(Node n, Point p) => n.Pieces.FirstOrDefault(q => q.Child == null && q.It.Kind is not ("text" or "show") && new Rect(q.X, q.Y, q.W, q.H).Inflate(1).Contains(p));

    // ------------------------------------------------------------------ pointer
    sealed class SnapTo { public double X, Y, LineY; public JsonArray List; public int Index; public JsonObject Slot, Stack; public Piece Piece; public Node Owner; }
    sealed class Drag
    {
        public JsonArray Blocks; public List<Node> Nodes = new(); public Vector Grab; public Point At, Press; public bool Moving, New, Trash; public SnapTo Snap;
        public Node From; public Piece Click;
    }
    Drag _drag; (Point at, Vector pan, bool moved)? _panning; Point _mouse = new(-1, -1); bool _sizing;

    protected override void OnPointerPressed(PointerPressedEventArgs e)
    {
        base.OnPointerPressed(e);
        Focus();
        var pt = e.GetCurrentPoint(this); var p = pt.Position; _mouse = p;
        if (pt.Properties.IsRightButtonPressed)
        {
            if (_drag != null) return;
            _panning = (p, _pan, false); e.Pointer.Capture(this); e.Handled = true; return;
        }
        if (!pt.Properties.IsLeftButtonPressed || _panning != null) return;
        e.Handled = true;
        if (MiniBtn.Contains(p) || _mini && p.X < MiniW) { CloseEditor?.Invoke(); ListMini = !_mini; PaletteEdited?.Invoke(); return; }
        if (OnListEdge(p)) { CloseEditor?.Invoke(); _sizing = true; e.Pointer.Capture(this); return; }
        if (_listNote != null && p.X < PaletteW) return;
        if (p.X < CatW)
        {
            int i = (int)((p.Y - 4) / CatH);
            if (i >= 0 && i < ProgBlocks.Groups.Length && !_palGroups.Contains(ProgBlocks.Groups[i].id)) { SearchCleared?.Invoke(); BuildPalette(); }
            if (i >= 0 && i < ProgBlocks.Groups.Length) { ScrollPalette(_palette.First(x => x.group == ProgBlocks.Groups[i].id).y * PalZ - HeadH * PalZ - _palScroll); }
            return;
        }
        if (p.X < PaletteW)
        {
            if (Locked) return;
            if (p.Y < ListTop) return;
            var q = ToList(p);
            if (HitIn(_palette.Select(x => x.n), q) is not Node hit) return;
            while (hit.Parent != null) hit = hit.Parent;
            _drag = new Drag { New = true, Press = p, At = p, Grab = new Vector(q.X - hit.X, q.Y - hit.Y), Blocks = new JsonArray(ProgBlocks.New(hit.Sp.Type)) };
            e.Pointer.Capture(this);
            return;
        }
        var w = ToWorld(p); var n = Hit(w);
        if (n == null) { Select(null); return; }
        Select(n.Id);
        if (Locked) return;
        _drag = new Drag { From = n, Press = p, At = p, Grab = new Vector(w.X - n.X, w.Y - n.Y), Click = HitPiece(n, w) };
        e.Pointer.Capture(this);
    }

    protected override void OnPointerMoved(PointerEventArgs e)
    {
        base.OnPointerMoved(e);
        var p = e.GetPosition(this); var was = _mouse; _mouse = p;
        if (_sizing) { ListWidth = Math.Clamp(p.X - CatW, ListMin, Math.Min(_listMax, Math.Max(ListMin, Bounds.Width - CatW - 120))); return; }
        if (_panning is var (at, pan, moved))
        {
            if (!moved && Dist(p, at) < 4) return;
            _panning = (at, pan, true); _pan = pan + (p - at); Cursor = new Cursor(StandardCursorType.SizeAll); InvalidateVisual(); return;
        }
        if (_drag == null)
        {
            if (OnListEdge(p) != OnListEdge(was) || MiniBtn.Contains(p) != MiniBtn.Contains(was)) { Cursor = OnListEdge(p) ? new Cursor(StandardCursorType.SizeWestEast) : Cursor.Default; InvalidateVisual(); }
            ShowTip(p); return;
        }
        if (!_drag.Moving)
        {
            if (Dist(p, _drag.Press) < 5) return;
            _drag.Moving = true; ToolTip.SetIsOpen(this, false);
            if (_drag.From != null) Detach(_drag.From);
        }
        DragTo(p);
    }
    static double Dist(Point a, Point b) => Math.Sqrt((a.X - b.X) * (a.X - b.X) + (a.Y - b.Y) * (a.Y - b.Y));

    protected override void OnPointerReleased(PointerReleasedEventArgs e)
    {
        base.OnPointerReleased(e);
        var pan = _panning; var d = _drag; _panning = null; _drag = null;   // before Capture(null), which reports the capture lost at once
        bool sized = _sizing; _sizing = false;
        e.Pointer.Capture(null);
        if (sized) { InvalidateVisual(); PaletteEdited?.Invoke(); return; }
        if (pan is var (_, _, moved))
        {
            if (!moved) BlockMenu(e.GetPosition(this));
            return;
        }
        if (d == null) return;
        if (d.Moving) { Drop(d); return; }
        if (d.Click != null) ClickPiece(d.From, d.Click);
    }

    protected override void OnPointerExited(PointerEventArgs e) { base.OnPointerExited(e); InvalidateVisual(); }

    protected override void OnPointerCaptureLost(PointerCaptureLostEventArgs e)
    {
        base.OnPointerCaptureLost(e);
        if (_sizing) { _sizing = false; PaletteEdited?.Invoke(); }
        _panning = null; Cursor = Cursor.Default;
        if (_drag is Drag d) { _drag = null; if (d.Moving) { d.Trash = false; Drop(d); } }   // let go outside: the block stays
    }

    protected override void OnPointerWheelChanged(PointerWheelEventArgs e)
    {
        base.OnPointerWheelChanged(e);
        var p = e.GetPosition(this); e.Handled = true;
        CloseEditor?.Invoke();
        double dy = e.Delta.Y != 0 ? e.Delta.Y : e.Delta.X;
        if (p.X < PaletteW) { if (!_mini) ScrollPalette(-dy * 48); return; }
        if (e.KeyModifiers.HasFlag(KeyModifiers.Alt) || e.KeyModifiers.HasFlag(KeyModifiers.Control))
        {
            if (e.KeyModifiers.HasFlag(KeyModifiers.Alt)) AltWheel?.Invoke();
            double z = Math.Clamp(_zoom * Math.Pow(1.12, dy), 0.35, 2.5); var w = ToWorld(p);
            _zoom = z; _pan = new Vector(p.X - w.X * z, p.Y - w.Y * z);
        }
        else _pan += e.KeyModifiers.HasFlag(KeyModifiers.Shift) ? new Vector(dy * 48, 0) : new Vector(e.Delta.X * 48, e.Delta.Y * 48);
        if (_drag?.Moving == true) DragTo(p);
        InvalidateVisual();
    }
    public event Action AltWheel;
    /// <summary>Set by the panel: finish typing before the blocks move under the text box.</summary>
    public Action CloseEditor;

    void ScrollPalette(double by) { _palScroll = Math.Clamp(_palScroll + by, 0, Math.Max(0, _palH * PalZ - ListH)); InvalidateVisual(); }

    string _tip;
    void ShowTip(Point p)
    {
        string tip = null;
        if (MiniBtn.Contains(p)) tip = _mini ? "Show blocks list" : "Minimise blocks list";
        else if (!_mini && p.X >= CatW && p.X < PaletteW && p.Y >= ListTop && _listNote == null && _palette != null)
        {
            var h = HitIn(_palette.Select(x => x.n), ToList(p));
            while (h?.Parent != null) h = h.Parent;
            tip = h?.Sp.Tip;
        }
        object show = tip;
        if (p.X >= PaletteW && Hit(ToWorld(p)) is Node pn && (pn.Sp.Type == "path" ? pn.B : pn.Sp.Type == "move_path" ? ProgBlocks.Plugged(pn.B, "p") : null) is JsonObject path && path["ref"]?.ToString() is string pid)
        {
            // a saved path: its preview, like on its row in Bookmarks
            tip = "path " + pid;
            if (tip != _tip) show = PathTip?.Invoke(pid, SavedNames.GetValueOrDefault(pid) ?? path["label"]?.ToString() ?? "");
        }
        else if (p.X >= PaletteW && Hit(ToWorld(p)) is Node hn && HitPiece(hn, ToWorld(p)) is Piece { It.Kind: "here" })
            show = tip = hn.Sp.Type == "real_pose" ? "Update to the real arm's current pose" : "Update to the sim arm's current pose";
        if (tip == _tip) return;
        _tip = tip; ToolTip.SetIsOpen(this, false); ToolTip.SetTip(this, show);
    }

    /// <summary>Makes the hover hint of a saved path: (id, name).</summary>
    public Func<string, string, Control> PathTip;

    // ------------------------------------------------------------------ dragging
    /// <summary>Take the block (a stack block with everything under it) out of the program.</summary>
    void Detach(Node n)
    {
        var d = _drag;
        if (n.Slot != null) { var s = ProgBlocks.SlotOf(n.Parent.B, n.Slot); s.Remove("b"); d.Blocks = new JsonArray(n.B); }
        else { d.Blocks = TakeFrom(n.List, n.Index, n.List.Count - n.Index); DropEmpty(); }
        Rebuild();
    }

    static JsonArray TakeFrom(JsonArray list, int at, int count)
    {
        var o = new JsonArray();
        for (int i = 0; i < count; i++) { var b = list[at]; list.RemoveAt(at); o.Add(b); }
        return o;
    }
    void DropEmpty()
    {
        var a = (JsonArray)Doc["stacks"];
        for (int i = a.Count - 1; i >= 0; i--) if (a[i]?["blocks"] is not JsonArray { Count: > 0 }) a.RemoveAt(i);
    }

    void DragTo(Point p)
    {
        var d = _drag; d.At = p;
        d.Trash = p.X < PaletteW && !ProgBlocks.List(d.Blocks).Any(b => ProgBlocks.Type(b) == "start");
        LayoutDrag(); InvalidateVisual();
    }

    void LayoutDrag()
    {
        var d = _drag;
        if (d?.Blocks == null) return;
        var w = ToWorld(d.At); double x = w.X - d.Grab.X, y = w.Y - d.Grab.Y;
        d.Nodes = Chain(d.Blocks, x, y);
        d.Snap = d.Trash || d.At.X < PaletteW ? null : FindSnap(d.Nodes, x, y);
        if (d.Snap != null) d.Nodes = Chain(d.Blocks, d.Snap.X, d.Snap.Y);
    }

    /// <summary>The nearest place this block fits: a joint in a stack within 30 px, or an input of its shape within 30 px or under it.</summary>
    SnapTo FindSnap(List<Node> nodes, double x, double y)
    {
        var first = nodes[0]; SnapTo best = null; double bd = SnapPx / _zoom, bs = double.MaxValue;
        void Try(double sx, double sy, Func<SnapTo> make, double bias = 0)
        {
            double dd = Math.Sqrt((sx - x) * (sx - x) + (sy - y) * (sy - y)) + bias;
            if (dd < bd) { bd = dd; best = make(); }
        }
        if (first.Sp.Out == "hat") return null;
        if (first.Sp.Out == "stmt")
        {
            var own = _drag.Blocks == null ? new() : ProgBlocks.List(_drag.Blocks).SelectMany(ProgBlocks.Walk).Where(b => ProgBlocks.Joins(ProgBlocks.Type(b))).Select(b => b["pair"]?.ToString()).Where(p => p != null).ToHashSet();
            void Joints(List<Node> l, JsonArray list)
            {
                foreach (var n in l)
                {
                    if (ProgBlocks.Ends(n.Sp.Type)) continue;   // the program goes on in its column, or stops
                    int i = n.Index + 1; double jy = n.Y + n.H;
                    Try(n.X, jy, () => new SnapTo { X = n.X, Y = jy, LineY = jy, List = list, Index = i });
                    Inner(n);
                }
            }
            void Inner(Node n)
            {
                foreach (var m in n.Mouths)
                {
                    Try(m.X, m.Y, () => new SnapTo { X = m.X, Y = m.Y, LineY = m.Y, List = m.List, Index = 0 });
                    Joints(m.Nodes, m.List);
                }
            }
            double h = nodes.Sum(n => n.H);
            foreach (var (st, l) in _stacks)
            {
                if (!l[0].IsStack || l[0].B["pair"] is JsonNode hp && own.Contains(hp.ToString())) continue;   // not into the thread or column it leads to
                if (l[0].Sp.Out == "stmt" && nodes[^1].Sp.Type != "stop") Try(l[0].X, l[0].Y - h, () => new SnapTo { X = l[0].X, Y = l[0].Y - h, LineY = l[0].Y, List = (JsonArray)st["blocks"], Index = 0, Stack = st });
                Joints(l, (JsonArray)st["blocks"]);
            }
            return best;
        }
        double mid = Math.Min(first.H / 2, 11); var box = new Rect(x, y, first.W, first.H); var at = ToWorld(_drag.At);
        foreach (var n in AllNodes)
            foreach (var p in n.Pieces)
                if (p.It.Kind == "slot" && n.Sp.Type is not ("number" or "text") && ProgBlocks.Fits(first.Sp.Out, p.It.Accepts))
                {
                    double sy = p.Y + Math.Min(p.H / 2, 11) - mid;
                    // laid over an input counts too, however far apart their corners are: the nearest such input wins
                    var r = new Rect(p.X, p.Y, p.W, p.H); var o = r.Intersect(box);
                    bool over = r.Contains(at) || o.Width > 0 && o.Height > 0 && o.Width * o.Height >= 0.5 * Math.Min(r.Width * r.Height, box.Width * box.Height);
                    double dd = Math.Sqrt((p.X - x) * (p.X - x) + (sy - y) * (sy - y)), near = SnapPx / _zoom;
                    if (dd >= near && !over) continue;
                    // pointing right into a free input settles it; a block that is only lain over gives way to a corner close by (an offset's own inputs)
                    double score = p.Child == null && r.Contains(at) ? dd * 0.3 : dd < near ? dd : dd + near;
                    if (score >= bs) continue;
                    bs = score; best = new SnapTo { X = p.X, Y = sy, Piece = p, Slot = ProgBlocks.SlotOf(n.B, p.It.Key), Owner = n };
                }
        return best;
    }

    void Drop(Drag d)
    {
        if (d.Trash) { if (d.New) { Rebuild(); return; } DropLeads(ProgBlocks.List(d.Blocks)); if (ProgBlocks.List(d.Blocks).SelectMany(ProgBlocks.Walk).Any(b => ProgBlocks.Id(b) == Selected)) Select(null); Edited(); return; }
        if (d.New && d.At.X < PaletteW) { Rebuild(); return; }
        // from the list or Bookmarks: it stores the pose the arm has as it is dropped (none without a robot: ↻ later)
        if (d.New && d.Blocks[0] is JsonObject ap && ProgBlocks.ArmPose(ap) && ProgBlocks.Unset(ap)) ReadArm(ap);
        string firstId = ProgBlocks.Id((JsonObject)d.Blocks[0]);
        bool isObj = ProgBlocks.Type((JsonObject)d.Blocks[0]) == "obj";
        if (isObj && d.Snap == null && ToWorld(d.At) is var on && Hit(on) is Node hn && HitPiece(hn, on) is Piece { It.Kind: "slot" } hp)
        {
            // laid on an input that takes something else
            Rebuild(); ObjectRefused?.Invoke(hp.It.TakesObject ? null : "this input doesn't take an object"); return;
        }
        if (d.Snap is SnapTo s)
        {
            if (s.Slot != null)
            {
                // what was in the input steps aside: its block, or a typed value as a value block of its own
                var old = s.Slot["b"]?.DeepClone() as JsonObject; s.Slot.Remove("b");
                if (old == null && s.Piece.It.Texty)
                {
                    var was = ProgBlocks.Text(s.Slot["v"]);
                    if (s.Piece.It.Accepts == "arg" && was.Length > 1 && was[0] == was[^1] && was[0] is '\'' or '"') was = was[1..^1];
                    if (was != "") { old = ProgBlocks.New("text"); old["in"]["v"]["v"] = was; s.Slot["v"] = ""; }
                }
                else if (old == null && s.Piece.It.Literal && D(s.Slot["v"]) != s.Piece.It.Def)
                {
                    old = ProgBlocks.New("number"); old["in"]["v"]["v"] = D(s.Slot["v"]); s.Slot["v"] = s.Piece.It.Def;
                }
                // a new pose / joints block added to another starts from no offset
                if (d.New && s.Piece.It.Key == "b" && d.Blocks[0]["in"] is JsonObject inp && ProgBlocks.Type((JsonObject)d.Blocks[0]) is "pose" or "joints")
                    foreach (var kv in inp) kv.Value["v"] = 0;
                s.Slot["b"] = TakeFrom(d.Blocks, 0, 1)[0].DeepClone();
                if (old != null) PutBeside(old, s.X, s.Y);
            }
            else
            {
                if (s.Stack != null) s.Stack["y"] = s.Y;
                var bl = d.Blocks.Select(b => b.DeepClone()).ToList();
                for (int i = 0; i < bl.Count; i++) s.List.Insert(s.Index + i, bl[i]);
            }
        }
        else
        {
            var w = ToWorld(d.At);
            AddStack((JsonArray)d.Blocks.DeepClone(), Math.Round(w.X - d.Grab.X), Math.Round(w.Y - d.Grab.Y));
        }
        // read pose straight into an input is often a mix-up with the sim arm's pose: nothing is sent until the window has asked
        if (d.Snap?.Slot != null && AskRead != null && ProgBlocks.Type((JsonObject)d.Snap.Slot["b"]) == "cur" && d.Snap.Owner.Sp.Type is not ("offset" or "ik")
            && !(d.From?.Parent?.Id == d.Snap.Owner.Id && d.From.Slot == d.Snap.Piece.It.Key)) { Rebuild(); AskRead(firstId); return; }
        // an object needs the right component: the window asks the core before anything is sent
        if (isObj && d.Snap?.Slot != null && AskObject != null) { Rebuild(); AskObject(firstId); return; }
        Edited();
        if (d.New) Select(firstId);
    }

    /// <summary>An object was dropped into an input. Answer with KeepObject, or load the program again to undo the drop.</summary>
    public event Action<string> AskObject;
    /// <summary>An object was dropped on an input that never takes one: why; the program must be loaded again.</summary>
    public event Action<string> ObjectRefused;
    public void KeepObject(string id) { if (Find(id) == null) return; Edited(); Select(id); }
    /// <summary>Where a plugged-in object block sits: the object, what its input takes, and the object in the block's other input.</summary>
    public (string obj, string accepts, string other)? ObjectAt(string id)
    {
        if (Find(id) is not Node { Slot: not null } n) return null;
        var other = ProgBlocks.SlotsOf(n.Parent.B).Where(i => i.TakesObject && i.Key != n.Slot).Select(i => ProgBlocks.Plugged(n.Parent.B, i.Key)).FirstOrDefault(x => ProgBlocks.Type(x) == "obj");
        return (n.B["ref"]?.ToString(), ProgBlocks.SlotsOf(n.Parent.B).First(i => i.Key == n.Slot).Accepts, other?["ref"]?.ToString());
    }

    /// <summary>A script input was clicked: (block id, field, its path now).</summary>
    public event Action<string, string, string> PickFile;
    public void SetFile(string id, string key, string path)
    {
        if (Locked || Find(id) is not Node n || n.B[key]?.ToString() == path) return;
        n.B[key] = path;
        if (n.Sp.Py && ProgBlocks.PyDefs(path) is { Count: > 0 } defs && defs.All(x => x.name != n.B["fn"]?.ToString())) n.B["fn"] = defs[0].name;
        Edited();
    }

    /// <summary>Pick a block and bring it into view.</summary>
    public void Reveal(string id)
    {
        if (Find(id) is not Node n) return;
        var r = ToScreen(n.Rect); var view = new Rect(PaletteW + 10, 10, Math.Max(60, Bounds.Width - PaletteW - 20), Math.Max(60, Bounds.Height - 20));
        if (!view.Contains(r.TopLeft) || r.Y + Math.Min(r.Height, 40) > view.Bottom) _pan += new Vector(view.X + Math.Min(60, view.Width / 4) - r.X, view.Y + view.Height / 3 - r.Y);
        Select(id); InvalidateVisual();
    }

    /// <summary>A read pose block was dropped into an input that isn't an offset's. Answer with KeepRead, or load the program again to undo the drop.</summary>
    public event Action<string> AskRead;

    /// <summary>Keep the read pose block just dropped, or put a Sim pose block with the arm's pose now in its place.</summary>
    public void KeepRead(string id, bool sim = false)
    {
        if (Find(id) is not Node { Slot: not null } n) return;
        if (sim) { var b = ProgBlocks.New("sim_pose"); ReadArm(b); ProgBlocks.SlotOf(n.Parent.B, n.Slot)["b"] = b; id = ProgBlocks.Id(b); }
        Edited();
        Select(id);
    }

    /// <summary>A replaced input's old content: loose, at its height, to the right of whatever is in the way.</summary>
    void PutBeside(JsonObject b, double x, double y)
    {
        Rebuild();
        var m = Measure(b); var taken = AllNodes.Where(n => n.Slot == null).Select(n => n.Rect.Inflate(10)).ToList();
        for (int i = 0; i < 200; i++)
        {
            var hit = taken.Where(r => r.Intersects(new Rect(x, y, m.W, m.H))).ToList();
            if (hit.Count == 0) break;
            x = hit.Max(r => r.Right) + 6;
        }
        AddStack(new JsonArray(b), Math.Round(x), Math.Round(y));
    }

    void AddStack(JsonArray blocks, double x, double y) => ((JsonArray)Doc["stacks"]).Add(new JsonObject { ["x"] = x, ["y"] = y, ["blocks"] = blocks });

    // ---- a saved point dragged in from Bookmarks, scripts dragged in from the file manager
    public void ExternalDrag(Point p, params JsonObject[] blocks)
    {
        if (Locked || p.X < PaletteW) { ExternalLeave(); return; }
        _drag ??= new Drag { New = true, Moving = true, Grab = new Vector(12, 10), Blocks = new JsonArray(blocks.Select(b => b.DeepClone()).ToArray()) };
        DragTo(p);
    }
    /// <summary>Is there an input for a saved path at this point?</summary>
    public bool PathInputAt(Point p) { var w = ToWorld(p); return p.X >= PaletteW && AllNodes.SelectMany(n => n.Pieces).Any(q => q.It.Accepts == "path" && new Rect(q.X, q.Y, q.W, q.H).Contains(w)); }
    /// <summary>The script input a dragged script would go into: of the block at this point, anywhere on it.</summary>
    public (string id, string key)? ScriptInputAt(Point p) =>
        !Locked && p.X >= PaletteW && Hit(ToWorld(p)) is Node n && n.Pieces.FirstOrDefault(q => q.It.Kind == "file") is Piece f ? (n.Id, f.It.Key) : null;
    /// <summary>The script input lit up while a script is held over it.</summary>
    public (string id, string key)? ScriptHint { get => _scriptHint; set { if (_scriptHint == value) return; _scriptHint = value; InvalidateVisual(); } }
    (string id, string key)? _scriptHint;
    public void ExternalLeave() { _drag = null; ScriptHint = null; InvalidateVisual(); }
    public void ExternalDrop(Point p, params JsonObject[] blocks)
    {
        ExternalDrag(p, blocks);
        if (_drag is Drag d) { _drag = null; Drop(d); }
    }

    // ------------------------------------------------------------------ inputs, menus, names
    void ClickPiece(Node n, Piece p)
    {
        switch (p.It.Kind)
        {
            case "file": PickFile?.Invoke(n.Id, p.It.Key, n.B[p.It.Key]?.ToString() ?? ""); break;
            case "here": if (ReadArm(n.B)) { Edited(); Refreshed?.Invoke(n.Id); } break;
            case "units":
            {
                // the same angles in the other unit
                bool toRad = n.B["units"]?.ToString() != "rad";
                n.B["units"] = toRad ? "rad" : "deg";
                foreach (var it in ProgBlocks.SlotsOf(n.B).Where(i => i.Key is not ("x" or "y" or "z")))
                    if (ProgBlocks.SlotOf(n.B, it.Key) is JsonObject s) s["v"] = Math.Round(D(s["v"]) * (toRad ? Math.PI / 180 : 180 / Math.PI), 6);
                Edited(); break;
            }
            case "name" when p.It.Variable:
            {
                // the names the program has already; a new one is typed
                var m = new ContextMenu { Placement = PlacementMode.Pointer };
                foreach (var name in ProgBlocks.Variables(Doc))
                {
                    var i = new MenuItem { Header = name.Replace("_", "__") }; i.Classes.Add("noi18n");
                    i.Click += (_, _) => { if (Find(n.Id) is Node x && x.B[p.It.Key]?.ToString() != name) { x.B[p.It.Key] = name; Edited(); } };
                    m.Items.Add(i);
                }
                if (m.Items.Count > 0) m.Items.Add(new Separator());
                var add = new MenuItem { Header = "Add new +" }; add.Click += (_, _) => Edit(n, p, "");
                m.Items.Add(add); m.Open(this); break;
            }
            case "menu":
            {
                var m = new ContextMenu { Placement = PlacementMode.Pointer };
                foreach (var o in p.It.Options)
                {
                    var i = new MenuItem { Header = o }; i.Click += (_, _) => { if (Find(n.Id) is Node x) { x.B[p.It.Key] = o; Edited(); } };
                    m.Items.Add(i);
                }
                m.Open(this); break;
            }
            case "name" when p.It.Key == "fn" && ProgBlocks.PyDefs(n.B["path"]?.ToString() ?? "") is { Count: > 0 } defs:
            {
                // the script's functions to choose from
                var m = new ContextMenu { Placement = PlacementMode.Pointer };
                foreach (var (name, args) in defs)
                {
                    var i = new MenuItem { Header = $"{name}({args})".Replace("_", "__") }; i.Classes.Add("noi18n");
                    i.Click += (_, _) => { if (Find(n.Id) is Node x) { x.B["fn"] = name; Edited(); } };
                    m.Items.Add(i);
                }
                var other = new MenuItem { Header = "Type a name…" }; other.Click += (_, _) => Edit(n, p);
                m.Items.Add(new Separator()); m.Items.Add(other);
                m.Open(this); break;
            }
            case "name" when !Named(n):
            case "slot" when p.It.Literal:
                Edit(n, p); break;
        }
    }

    /// <summary>Set by the window: the joints of the sim arm (false) or the real arm (true) now, or null without a robot.</summary>
    public Func<bool, double[]> ArmQ;
    /// <summary>There is no robot to read a real pose from.</summary>
    public event Action NoRobot;
    /// <summary>A Sim pose or Real pose block has a new pose.</summary>
    public event Action<string> Refreshed;

    bool ReadArm(JsonObject b)
    {
        if (ArmQ?.Invoke(ProgBlocks.Type(b) == "real_pose") is not double[] q) { NoRobot?.Invoke(); return false; }
        b["q"] = new JsonArray(q.Select(v => (JsonNode)v).ToArray()); return true;
    }

    /// <summary>A new Sim pose or Real pose block with the arm's pose now, at a free place in view.</summary>
    public void AddArmPose(bool real)
    {
        var b = ProgBlocks.New(real ? "real_pose" : "sim_pose");
        if (Locked || Doc == null || !ReadArm(b)) return;
        CloseEditor?.Invoke(); Rebuild();
        var m = Measure(b); var a = ToWorld(new Point(PaletteW, 0)); var z = ToWorld(new Point(Bounds.Width, Bounds.Height));
        double w = m.W + 90, h = m.H;   // its numbers come with the next status
        var taken = AllNodes.Where(n => n.Slot == null).Select(n => n.Rect.Inflate(12)).ToList();
        double right = taken.Where(r => r.Right < z.X && r.Bottom > a.Y && r.Y < z.Y).Select(r => r.Right).DefaultIfEmpty(a.X + 20).Max();
        // right of the blocks in view first, then any gap in view
        var xs = new[] { Math.Max(right + 10, a.X + 20) }.Concat(Enumerable.Range(0, 200).Select(i => a.X + 20 + i * 20)).Where(x => x + w <= z.X);
        var spots = xs.SelectMany(x => Enumerable.Range(0, 200).Select(i => new Rect(x, a.Y + 20 + i * 10, w, h))).Where(r => r.Bottom <= z.Y - 10);
        var free = spots.FirstOrDefault(r => !taken.Any(t => t.Intersects(r)));
        bool inView = free.Width > 0;
        if (inView) AddStack(new JsonArray(b), Math.Round(free.X), Math.Round(free.Y)); else PutBeside(b, a.X + 20, a.Y + 20);
        Edited();
        if (!inView) Reveal(ProgBlocks.Id(b));
    }

    void Edit(Node n, Piece p, string text = null) => EditField?.Invoke(n.Id, p.It, ToScreen(new Rect(p.X, p.Y, p.W, p.H)), text ?? (p.It.Texty ? ProgBlocks.Text(ProgBlocks.SlotOf(n.B, p.It.Key)?["v"]) : p.Text));

    /// <summary>Text typed into a block's input or name. False when it isn't a number.</summary>
    public bool SetField(string id, ProgItem it, string text)
    {
        if (Locked || Find(id) is not Node n) return true;
        text = (text ?? "").Trim();
        if (it.Kind == "name")
        {
            if ((n.B[it.Key]?.ToString() ?? "") == text || it.Variable && text == "") return true;
            n.B[it.Key] = text; Edited(); return true;
        }
        if (it.Texty)
        {
            if (it.Accepts == "arg") text = ProgBlocks.PyArg(text);
            if (ProgBlocks.SlotOf(n.B, it.Key) is JsonObject ts && ProgBlocks.Text(ts["v"]) != text) { ts["v"] = text; Edited(); }
            return true;
        }
        if (!double.TryParse(text.Replace(',', '.').Replace("%", ""), NumberStyles.Float, CultureInfo.InvariantCulture, out var v) || !double.IsFinite(v)) return false;
        v = ProgBlocks.ClampInput(n.Sp.Type, it.Key, v);
        var s = ProgBlocks.SlotOf(n.B, it.Key);
        if (s == null || D(s["v"]) == v) return true;
        s["v"] = v; Edited();
        return true;
    }

    /// <summary>Tab: the block's next typed input.</summary>
    public void EditNext(string id, ProgItem it, bool back)
    {
        if (Find(id) is not Node n) return;
        var l = n.Pieces.Where(p => p.Child == null && (p.It.Literal || p.It.Kind == "name" && (!p.It.Variable || p.It == it))).ToList();
        int i = l.FindIndex(p => p.It == it);
        if (i >= 0 && l.Count > 1) Edit(n, l[(i + (back ? l.Count - 1 : 1)) % l.Count]);
    }

    // ------------------------------------------------------------------ copy, paste, delete
    static JsonObject _clip;

    public bool Copy()
    {
        if (Find(Selected) is not Node n || n.Sp.Type is "start" or "thread" or "ext") return false;
        _clip = (JsonObject)n.B.DeepClone(); return true;
    }

    public void Paste()
    {
        if (Locked || _clip == null) return;
        var b = (JsonObject)_clip.DeepClone(); ProgBlocks.FreshIds(b);
        var at = _mouse.X > PaletteW && _mouse.X < Bounds.Width && _mouse.Y > 0 && _mouse.Y < Bounds.Height ? _mouse : new Point(PaletteW + 60, 60);
        var w = ToWorld(at);
        AddStack(new JsonArray(b), Math.Round(w.X + 8), Math.Round(w.Y + 8));
        Edited(); Select(ProgBlocks.Id(b));
    }

    /// <summary>Delete the picked block with what is inside it; blocks under it move up.</summary>
    public bool Delete()
    {
        if (Locked || Find(Selected) is not Node n || n.Sp.Type == "start") return false;
        if (n.Slot != null) ProgBlocks.SlotOf(n.Parent.B, n.Slot).Remove("b");
        else if (n.Sp.Type is "thread" or "ext") DropLeads(new[] { n.B });
        else
        {
            n.List.RemoveAt(n.Index); DropEmpty();
        }
        Select(null); Edited();
        return true;
    }

    void BlockMenu(Point p)
    {
        if (p.X < PaletteW || Locked) return;
        var n = Hit(ToWorld(p));
        Select(n?.Id);
        var m = new ContextMenu { Placement = PlacementMode.Pointer };
        void Item(string text, Action act, bool on, KeyGesture key) { var i = new MenuItem { Header = text, IsEnabled = on, InputGesture = key }; i.Click += (_, _) => act(); m.Items.Add(i); }
        bool can = n != null && n.Sp.Type != "start";
        bool copy = can && n.Sp.Type is not ("thread" or "ext");
        Item("Cut", () => { if (Copy()) Delete(); }, copy, new KeyGesture(Key.X, KeyModifiers.Control));
        Item("Copy", () => Copy(), copy, new KeyGesture(Key.C, KeyModifiers.Control));
        Item("Paste", Paste, _clip != null, new KeyGesture(Key.V, KeyModifiers.Control));
        Item("Delete", () => Delete(), can, new KeyGesture(Key.Delete));
        m.Open(this);
    }
}

/// <summary>The workspace with the text box that opens over an input being typed in.</summary>
public sealed class ProgramPanel : Panel
{
    public readonly ProgramCanvas Canvas = new();
    readonly TextBox _box = new() { IsVisible = false, Padding = new Thickness(4, 0), MinHeight = 0, FontSize = 12, HorizontalAlignment = Avalonia.Layout.HorizontalAlignment.Left, VerticalAlignment = Avalonia.Layout.VerticalAlignment.Top, VerticalContentAlignment = Avalonia.Layout.VerticalAlignment.Center, BorderBrush = Brushes.White };
    readonly TextBox _find = new() { Watermark = "Search blocks", FontSize = 12, MinHeight = 0, Height = 26, Padding = new Thickness(8, 4, 4, 4), HorizontalAlignment = Avalonia.Layout.HorizontalAlignment.Left, VerticalAlignment = Avalonia.Layout.VerticalAlignment.Top, VerticalContentAlignment = Avalonia.Layout.VerticalAlignment.Center, Classes = { "clearButton" } };
    (string id, ProgItem it)? _edit;

    public ProgramPanel()
    {
        Children.Add(Canvas); Children.Add(_find); Children.Add(_box);
        _find.TextChanged += (_, _) => Canvas.Search = _find.Text;
        _find.KeyDown += (_, e) => { if (e.Key == Key.Escape) { _find.Text = ""; Canvas.Focus(); e.Handled = true; } };
        Canvas.SearchCleared += () => { _find.Text = ""; Canvas.Search = ""; };
        SizeChanged += (_, _) => PlaceOver();
        Canvas.PaletteChanged += () => Avalonia.Threading.Dispatcher.UIThread.Post(PlaceOver);
        PlaceOver();
        Canvas.CloseEditor = () => Commit();
        Canvas.EditField += (id, it, r, text) =>
        {
            _edit = null;
            _box.Text = text; _box.Width = Math.Max(it.Texty ? 200 : it.Kind == "name" ? 130 : 64, r.Width + 8); _box.Height = Math.Max(22, r.Height + 4);
            _box.Margin = new Thickness(Math.Max(0, r.X - 3), Math.Max(0, r.Y - 2), 0, 0);
            _box.IsVisible = true; _edit = (id, it);
            Avalonia.Threading.Dispatcher.UIThread.Post(() => { _box.Focus(); _box.SelectAll(); });
        };
        _box.LostFocus += (_, _) => Commit();
        _box.AddHandler(KeyDownEvent, (_, e) =>
        {
            if (_edit is not var (id, it)) return;
            if (e.Key == Key.Enter) { Commit(); Canvas.Focus(); e.Handled = true; }
            else if (e.Key == Key.Escape) { _edit = null; _box.IsVisible = false; Canvas.Focus(); e.Handled = true; }
            else if (e.Key == Key.Tab) { Commit(); Canvas.EditNext(id, it, e.KeyModifiers.HasFlag(KeyModifiers.Shift)); e.Handled = true; }
        }, Avalonia.Interactivity.RoutingStrategies.Tunnel);
    }

    /// <summary>The floating sim view, kept on the workspace, off the block list.</summary>
    public FloatView Float { get; private set; }
    public void AddFloat(FloatView f) { Float = f; Children.Add(f); PlaceOver(); }

    /// <summary>What lies over the canvas goes along with the block list's edge.</summary>
    void PlaceOver()
    {
        _find.IsVisible = Canvas.SearchBox != null;
        if (Canvas.SearchBox is Rect r) { _find.Margin = new Thickness(r.X, r.Y, 0, 0); _find.Width = r.Width; }
        if (Float != null) Float.Area = new Rect(Canvas.PaletteW, 0, Math.Max(0, Bounds.Width - Canvas.PaletteW), Bounds.Height);
    }

    /// <summary>Take what was typed; text that isn't a number leaves the value as it was.</summary>
    public void Commit()
    {
        if (_edit is not var (id, it)) return;
        _edit = null; _box.IsVisible = false;
        Canvas.SetField(id, it, _box.Text);
    }
}
