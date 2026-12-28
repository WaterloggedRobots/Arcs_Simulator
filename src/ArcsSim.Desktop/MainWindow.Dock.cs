using System.Text.Json.Nodes;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Interactivity;
using Avalonia.Threading;
using ArcsSim.Desktop.Controls;
using static ArcsSim.Desktop.Backend;

namespace ArcsSim.Desktop;

/// <summary>The panels' places: snapped into the main window's three columns (or rows), side by side in a row or above each other (Controls/DockArea), or in windows of their own.
/// The layout is kept in settings.json ("dock"). The timeline's own window is the pop-out one (MainWindow.PanelWindow).</summary>
public sealed partial class MainWindow
{
    DockArea _dock; readonly Dictionary<string, Window> _ownWins = new(); DockLayout _dockTo; bool _shutting, _dockReady;

    // rank: in a column, the lowest one takes the room the others leave
    static readonly (string id, string title, int rank, double min)[] DockPanels =
    {
        ("view", "Main View", 0, 120), ("cams", "Camera View", 8, 100), ("lists", "Scene List", 1, 100), ("props", "Object Properties", 2, 100), ("timeline", "Timeline", 3, 60),
        ("robot", "Move Control", 4, 120), ("play", "Play Control", 5, 120), ("speed", "Speed Graph", 6, 60), ("estop", "Emergency Stop", 7, StopH),   // always this high
    };
    static readonly string[] PanelMenu = { "lists", "props", "view", "cams", "timeline", "speed", "robot", "play", "estop" };
    const double StopH = 88, SideH = 477, BarH = 27; const int MostPanels = 9;

    /// <summary>An emergency stop on each side. It and the panel under it are together as high as timeline and speed graph.</summary>
    static DockLayout DefaultDock() => new()
    {
        Cols = DockLayout.Rows(new[] { "lists", "estop", "robot" }, new[] { "cams view", "timeline", "speed" }, new[] { "props", "estop#2", "play" }), Auto = new() { "cams" },
        H = new() { ["estop"] = StopH, ["estop#2"] = StopH, ["robot"] = SideH - StopH - DockArea.Gap, ["play"] = SideH - StopH - DockArea.Gap, ["timeline"] = 303, ["speed"] = 168, ["view"] = 400, ["lists"] = 400, ["props"] = 400 },
    };

    static string KindOf(string id) => id.Split('#')[0];
    static int NoOf(string id) => id.Split('#') is { Length: 2 } a && int.TryParse(a[1], out var n) ? n : 1;
    static string TitleOf(string id) => DockPanels.First(p => p.id == KindOf(id)).title;
    static bool IsPanel(string id) => id != null && DockPanels.Any(p => p.id == KindOf(id)) && (id == KindOf(id) || NoOf(id) is >= 2 and <= MostPanels && id == KindOf(id) + "#" + NoOf(id));

    // ------------------------------------------------------------------ headers
    /// <summary>A panel's header: its name, what else belongs beside it, and the × at the right.</summary>
    Border PanelBar(string kind, string title, Control beside = null, string id = null)
    {
        var name = T(title, 13); DockPanel.SetDock(name, Dock.Left);
        var d = new DockPanel { Children = { name, DockRight(CloseButton(id ?? IdOf(kind)), new Thickness(8, 0, 0, 0)) } };
        d.Children.Add(beside ?? new Border());
        var bar = new Border { Background = PanelB, BorderBrush = LineB, BorderThickness = new Thickness(0, 0, 0, 1), Padding = new Thickness(10, 0, 6, 0), Height = BarH, Child = d };
        if (id == null) _bars[kind] = bar;
        return bar;
    }

    static DockPanel Headed(Control bar, Control body)
    {
        DockPanel.SetDock(bar, Dock.Top);
        return new DockPanel { Children = { bar, body } };
    }

    Button CloseButton(string id)
    {
        var b = Btn("", "close"); b.Focusable = false; b.VerticalAlignment = Avalonia.Layout.VerticalAlignment.Center;
        b.Content = new Avalonia.Controls.Shapes.Path { Data = Avalonia.Media.Geometry.Parse("M1,1 L8,8 M8,1 L1,8"), Stroke = Br("#a5a6b0"), StrokeThickness = 1.3, StrokeLineCap = Avalonia.Media.PenLineCap.Round, Width = 9, Height = 9, Stretch = Avalonia.Media.Stretch.None };
        ToolTip.SetTip(b, "Delete panel");
        b.Click += async (_, _) => await Main.AskDeletePanel(id);
        return b;
    }

    // ------------------------------------------------------------------ the dock
    /// <summary>The panel with this id is known to the dock: the main window's own, or a duplicate from a further set.</summary>
    void EnsurePanel(string id)
    {
        if (_dock.Has(id)) return;
        var kind = KindOf(id); var (_, title, rank, min) = DockPanels.First(p => p.id == kind); Control body, bar; Control more = null;
        if (kind == "estop")
        {
            bar = PanelBar(kind, title, id: id);
            body = Headed(bar, new Border { Background = PanelB, Padding = new Thickness(16, 9), Child = BuildEmergencyButton() });
            body.ClipToBounds = true; _bodies[id] = body;
        }
        else
        {
            var s = SetNo(NoOf(id)); body = s._bodies[kind]; bar = s._bars[kind];
            if (kind == "robot") more = s._armRow;
            _bodies[id] = body;
        }
        _dock.Add(id, title, body, rank, min, kind == "estop", kind == "cams");
        if (kind == "cams") SetNo(NoOf(id)).SyncCamThin();
        _dock.Handle(id, bar); if (more != null) _dock.Handle(id, more);
    }

    /// <summary>The set a panel belongs to.</summary>
    MainWindow SetOf(string id) => KindOf(id) == "estop" ? this : _sets[Math.Min(NoOf(id), _sets.Count) - 1];

    Control BuildDock()
    {
        _dock = new DockArea(LineB);
        var saved = Settings.Load()["dock"] as JsonObject; var def = DefaultDock();
        foreach (var id in def.Cols.SelectMany(c => c).SelectMany(r => r)) EnsurePanel(id);
        foreach (var id in PanelsIn(saved)) EnsurePanel(id);
        _dock.Layout = ReadDock(saved);
        _dock.Dropped += OnPanelDropped;
        _dock.Resized += SaveDock; _dock.Picked += PickThin;
        _dock.OwnPlace = (id, at) => WindowOf(id) is { } w ? (at, w.ClientSize) : WindowSize(id) is var s ? (OnScreen(at, s), s) : null;
        foreach (var s in _sets) s.SyncCamThin();
        Opened += (_, _) => Dispatcher.UIThread.Post(() =>
        {
            OpenOwnWindows(saved);
            _dockReady = true; SyncSpeedMenu();
        }, DispatcherPriority.Background);
        WatchWindow(this);
        Closing += (_, e) => { if (e.Cancel) return; SaveDock(); _shutting = true; };   // the panels' windows close with this one
        return _dock;
    }

    static List<string> PanelsIn(JsonObject saved) => (saved?["cols"] as JsonArray ?? new()).OfType<JsonArray>().SelectMany(c => c).SelectMany(DockArea.InRow).Where(IsPanel).ToList();

    /// <summary>A saved layout; one from before gets the panels that were still part of others then.</summary>
    DockLayout ReadDock(JsonObject saved)
    {
        foreach (var s in _sets) s._camOpen = saved?["open"] is JsonArray open && open.Any(x => x?.ToString() == s.IdOf("cams"));
        var l = _dock.Read(saved, DefaultDock()); if (saved?["cols"] == null) return l;
        if (saved["v"] == null) AddStops(l);
        if (Runtime.Sim.Num(saved["v"]) is not >= 3)   // the camera pictures were in Main View
        {
            foreach (var r in l.Cols.SelectMany(c => c)) r.Remove("cams");
            foreach (var c in l.Cols) c.RemoveAll(r => r.Count == 0);
            if (l.RowOf("view") is { } row) row.Insert(row.IndexOf("view"), "cams"); else l.Cols[1].Insert(0, new() { "cams" });
        }
        return l;
    }

    /// <summary>The panels a saved layout has in windows of their own.</summary>
    void OpenOwnWindows(JsonObject saved)
    {
        foreach (var (id, v) in (saved?["own"] as JsonObject ?? new()).ToList())
        {
            if (!IsPanel(id) || !_dock.Docked(id)) continue;
            var o = v is JsonArray { Count: 4 } a ? new JsonObject { ["x"] = D(a[0]), ["y"] = D(a[1]), ["w"] = D(a[2]), ["h"] = D(a[3]) } : v as JsonObject; if (o == null) continue;
            PanelToWindow(id, new PixelPoint((int)D(o["x"]), (int)D(o["y"])), new Size(Math.Max(240, D(o["w"])), Math.Max(100, D(o["h"]))), B(o["note"]));
            if (B(o["max"]) && WindowOf(id) is { } w) w.WindowState = WindowState.Maximized;
        }
    }

    void CloseOwnWindows()
    {
        foreach (var w in _ownWins.Values.ToList()) w.Close();
        _panelWin?.Close();
    }

    /// <summary>A layout saved when the emergency stops were still part of the panels under them.</summary>
    static void AddStops(DockLayout l)
    {
        foreach (var (stop, on) in new[] { ("estop", "robot"), ("estop#2", "play") })
        {
            foreach (var c in l.Cols) c.RemoveAll(r => r.Contains(stop));
            var (col, row, _) = l.Find(on); if (col < 0) continue;
            l.Cols[col].Insert(row, new() { stop }); l.H[stop] = StopH; l.H[on] = Math.Max(120, l.H[on] - StopH - DockArea.Gap);
        }
    }

    // ------------------------------------------------------------------ saved by itself
    readonly Dictionary<Window, (PixelPoint at, Size size)> _normal = new();   // where a window is when it isn't maximised
    DispatcherTimer _saveSoon;

    /// <summary>Moved, resized or maximised: the layout is saved a moment later.</summary>
    void WatchWindow(Window w)
    {
        w.PositionChanged += (_, _) => SaveSoon(); w.SizeChanged += (_, _) => SaveSoon();
        w.PropertyChanged += (_, e) => { if (e.Property == WindowStateProperty) SaveSoon(); };
        w.Closed += (_, _) => _normal.Remove(w);
    }

    void SaveSoon()
    {
        if (_saveSoon == null) { _saveSoon = new DispatcherTimer { Interval = TimeSpan.FromMilliseconds(600) }; _saveSoon.Tick += (_, _) => { _saveSoon.Stop(); SaveDock(); }; }
        _saveSoon.Stop(); _saveSoon.Start();
    }

    JsonObject PlaceOf(Window w)
    {
        if (w.WindowState == WindowState.Normal) _normal[w] = (w.Position, w.ClientSize);
        var o = new JsonObject { ["max"] = w.WindowState == WindowState.Maximized || w == this && w.WindowState == WindowState.FullScreen && _preFull == WindowState.Maximized };
        if (_normal.TryGetValue(w, out var n)) { o["x"] = n.at.X; o["y"] = n.at.Y; o["w"] = Math.Round(n.size.Width); o["h"] = Math.Round(n.size.Height); }
        if (w == this && w.WindowState == WindowState.Minimized) o["max"] = _wasMax; else if (w == this) _wasMax = B(o["max"]);
        return o;
    }
    bool _wasMax = true;

    void SaveDock()
    {
        if (_shutting || _dock == null || !_dockReady) return;
        Settings.Save(new JsonObject { ["dock"] = DockNow() });
    }

    /// <summary>The layout on the screen as it is saved.</summary>
    JsonObject DockNow()
    {
        var o = _dock.Save(); var own = new JsonObject();
        void Put(string id, Window w, bool note = false) { var p = PlaceOf(w); if (p["x"] == null) { p["x"] = w.Position.X; p["y"] = w.Position.Y; p["w"] = Math.Round(w.Width); p["h"] = Math.Round(w.Height); } if (note) p["note"] = true; own[id] = p; }
        foreach (var (id, w) in _ownWins) Put(id, w);
        if (_panelWin != null) Put("timeline", _panelWin, _dock.Docked("timeline"));
        o["own"] = own; o["open"] = new JsonArray(_sets.Where(s => s._camOpen).Select(s => (JsonNode)s.IdOf("cams")).ToArray()); o["window"] = PlaceOf(this);
        return o;
    }

    /// <summary>The main window where and as large as it was last time, if that screen is still there; maximised the first time.</summary>
    void PlaceMainWindow()
    {
        WindowState = WindowState.Maximized;
        if ((Settings.Load()["dock"] as JsonObject)?["window"] is not JsonObject o) return;
        if (o["x"] != null)
        {
            var at = new PixelPoint((int)D(o["x"]), (int)D(o["y"]));
            if (Screens.All.Any(s => s.WorkingArea.Contains(new PixelPoint(at.X + 60, at.Y + 10))))
            {
                Width = Math.Max(MinWidth, D(o["w"])); Height = Math.Max(MinHeight, D(o["h"]));
                WindowStartupLocation = WindowStartupLocation.Manual; Position = at; _normal[this] = (at, new Size(Width, Height));
            }
        }
        if (!B(o["max"])) WindowState = WindowState.Normal;
    }

    // ------------------------------------------------------------------ adding and deleting
    /// <summary>Layout › Add panel: a deleted one comes back where it was, else it is one more of its kind, under the one that is there (a picture beside it).</summary>
    void AddPanel(string kind)
    {
        bool There(string x) => _dock.Docked(x) || WindowOf(x) != null;
        var id = Enumerable.Range(1, MostPanels).Select(n => n == 1 ? kind : kind + "#" + n).FirstOrDefault(x => !There(x));
        if (id == null) { Toast(string.Format(I18n.T("No more than {0} of a kind"), MostPanels), true); return; }
        var like = _dock.Ids.Where(x => KindOf(x) == kind).ToList();
        EnsurePanel(id);
        if (like.Count == 0 && _dock.Remembers(id)) _dock.PutBack(id);
        else if (id == "cams" && _dock.Docked("view")) Put("view", true, false);
        else if (like.Count > 0) Put(like[^1], kind is "view" or "cams", true);
        else
        {
            var def = _dock.OnBase(DefaultDock(), _dock.Layout.ByRows); var (c, r, i) = def.Find(kind); var row = def.Cols[c][r];
            if (row.FirstOrDefault(_dock.Docked) is { } mate) _dock.InsertBeside(id, mate, row.IndexOf(mate) < i);
            else
            {
                var before = def.Cols[c].Take(r).SelectMany(x => x).LastOrDefault(_dock.Docked);
                _dock.Insert(id, c, before == null ? 0 : _dock.Layout.Find(before).row + 1, def.H.GetValueOrDefault(kind, 200));
            }
        }
        // left / right of another panel or over / under it, whichever of the two a row of this layout is
        void Put(string on, bool side, bool after)
        {
            if (side != _dock.Layout.ByRows) { _dock.InsertBeside(id, on, after); return; }
            var (c, r, _) = _dock.Layout.Find(on); var s = _dock.SizeOf(on); _dock.Insert(id, c, after ? r + 1 : r, side ? s.Width : kind == "estop" ? StopH : s.Height);
        }
        if (_status.Count > 0) SetOf(id).TakeStatus(_status);
        SetOf(id).SyncOwn();
        SyncSpeedMenu(); RedrawView(); SaveDock();
    }

    async Task AskDeletePanel(string id)
    {
        string name = I18n.T(id == "timeline" || KindOf(id) == "timeline" ? PanelTitle : TitleOf(id));
        bool last = KindOf(id) == "estop" && _dock.Ids.Concat(_ownWins.Keys).Count(x => KindOf(x) == "estop") <= 1;
        var text = string.Format(I18n.T("{0} is taken off the screen. You can add it again under Layout."), name) + (last ? "\n\n" + I18n.T("It is the last emergency stop button.") : "");
        if (!await Dialogs.Dialogs.Confirm(this, "Delete panel?", text, "Delete")) return;
        DeletePanel(id);
        Toast(string.Format(I18n.T("{0} deleted"), name));
    }

    void DeletePanel(string id)
    {
        WindowOf(id)?.Close();   // which puts it back first
        _dock.Delete(id);
        SyncSpeedMenu(); RedrawView(); SaveDock();
    }

    Window WindowOf(string id) => id == "timeline" ? _panelWin : _ownWins.GetValueOrDefault(id);

    void OnPanelDropped(string id, DockLayout to, PixelPoint at)
    {
        var w = WindowOf(id); at = new PixelPoint(at.X - 60, at.Y - 10);
        if (to == null)
        {
            if (w != null) { w.WindowState = WindowState.Normal; w.Position = at; } else PanelToWindow(id, at, null);
        }
        else if (w != null) { _dockTo = to; w.Close(); _dockTo = null; }   // its Closed puts the panel where it was dropped
        else { _dock.Layout = to; RedrawView(); }
        SaveDock();
    }

    /// <summary>A window of this size wholly on the screen it was dropped on (or was on last time, if that one is still there).</summary>
    PixelPoint OnScreen(PixelPoint at, Size s)
    {
        var scr = Screens.All.FirstOrDefault(x => x.WorkingArea.Contains(new PixelPoint(at.X + 60, at.Y + 10)));
        if (scr == null) return new PixelPoint(Position.X + 80, Position.Y + 80);
        var a = scr.WorkingArea; int wide = (int)(s.Width * scr.Scaling), high = (int)((s.Height + 32) * scr.Scaling);
        return new PixelPoint(Math.Max(a.X, Math.Min(at.X, a.Right - wide)), Math.Max(a.Y, Math.Min(at.Y, a.Bottom - high)));
    }

    /// <summary>The size of the window a docked panel gets.</summary>
    Size WindowSize(string id)
    {
        var was = _dock.SizeOf(id); var s = new Size(Math.Max(300, was.Width), Math.Max(200, was.Height));
        return KindOf(id) == "estop" ? s.WithHeight(StopH) : id == "timeline" ? new Size(Math.Max(640, s.Width), Math.Max(300, s.Height)) : s;
    }

    void PanelToWindow(string id, PixelPoint at, Size? size, bool note = false)
    {
        if (WindowOf(id) != null || !_dock.Docked(id)) return;
        bool stop = KindOf(id) == "estop"; var s = size ?? WindowSize(id);
        if (stop) s = s.WithHeight(StopH);
        at = OnScreen(at, s);
        if (id == "timeline")
        {
            _panelPos = at; _panelSize = new Size(Math.Max(640, s.Width), Math.Max(300, s.Height)); _panelState = WindowState.Normal;
            PopOutPanel(note); return;
        }
        var body = _bodies[id];
        _dock.Take(id);
        UpdateLayout();   // a control still queued for this window's layout crashes it once it is in another window
        var host = new Panel { Children = { body } };
        var w = _ownWins[id] = new Window
        {
            Title = TitleOf(id), Icon = App.Icon, Background = Background, Content = host,
            Width = s.Width, Height = s.Height, MinWidth = 240, MinHeight = stop ? StopH : 160, MaxHeight = stop ? StopH : double.PositiveInfinity, WindowStartupLocation = WindowStartupLocation.Manual, Position = at,
        };
        WirePanelKeys(w); WatchWindow(w);
        w.AddHandler(PointerPressedEvent, (_, _) => _progKeys = false, RoutingStrategies.Tunnel, handledEventsToo: true);
        w.Activated += (_, _) => MoveToasts(host);
        w.Closed += (_, _) =>
        {
            if (_shutting) return;
            ReleaseAllKeys(); MoveToasts(_overlayHost);
            host.Children.Remove(body); w.UpdateLayout(); _ownWins.Remove(id);
            if (_dockTo != null) _dock.Layout = _dockTo; else _dock.PutBack(id);
            SetOf(id).SyncOwn(); RedrawView(); SaveDock();
        };
        w.Show(this); SetOf(id).SyncOwn();
        RedrawView();
    }

    /// <summary>The main window's shortcuts, in a panel's window too.</summary>
    void WirePanelKeys(Window w)
    {
        w.AddHandler(KeyDownEvent, OnKeymapDown, RoutingStrategies.Tunnel);
        w.AddHandler(KeyUpEvent, OnKeymapUp, RoutingStrategies.Tunnel, handledEventsToo: true);
        w.KeyDown += OnKey;
        w.Deactivated += (_, _) => ReleaseAllKeys();
    }

    /// <summary>A 3D view's GL context is new after it changed windows.</summary>
    void RedrawView() => DispatcherTimer.RunOnce(() => { _sceneDirty = true; foreach (var s in _sets) s._view.RequestNextFrameRendering(); }, TimeSpan.FromMilliseconds(150));

    void ResetDock()
    {
        CloseOwnWindows();
        _dock.Layout = _dock.OnBase(DefaultDock(), _dock.Layout.ByRows); _dock.Forget(); SyncSpeedMenu();
        foreach (var s in _sets) { s._camOpen = false; s.SyncCamThin(); }
        RedrawView(); SaveDock();
    }

    /// <summary>The layout on three columns or three rows, the panels as near their places as it goes.</summary>
    void SetBase(bool rows) { _dock.Rebase(rows); RedrawView(); SaveDock(); }

    IEnumerable<string> SpeedPanels => _dock.Ids.Concat(_ownWins.Keys).Where(x => KindOf(x) == "speed").ToList();
    void ToggleSpeedGraph()
    {
        if (SpeedPanels.Any()) foreach (var id in SpeedPanels) DeletePanel(id); else AddPanel("speed");
    }
    void SyncSpeedMenu() => _spdMenu.Header = SpeedPanels.Any() ? "Speed graph ✓" : "Speed graph";
}
