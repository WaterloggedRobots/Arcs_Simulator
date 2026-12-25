using System.Text.Json.Nodes;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Interactivity;
using Avalonia.Threading;
using ArcsSim.Desktop.Controls;
using static ArcsSim.Desktop.Backend;

namespace ArcsSim.Desktop;

/// <summary>The panels' places: snapped into the main window's three columns (Controls/DockArea) or in windows of their own.
/// The layout is kept in settings.json ("dock"). The timeline's own window is the pop-out one (MainWindow.PanelWindow).</summary>
public sealed partial class MainWindow
{
    DockArea _dock; readonly Dictionary<string, Window> _ownWins = new(); DockLayout _dockTo; bool _shutting;

    static readonly (string id, string title, int rank, double min)[] DockPanels =
    {
        ("view", "World view", 0, 120), ("lists", "Path editor", 1, 100), ("props", "Object Properties", 2, 100), ("timeline", "Timeline", 3, 60),
        ("robot", "Control panel", 4, 120), ("play", "Play panel", 5, 120), ("speed", "Speed Graph", 6, 60),
    };

    /// <summary>Timeline and speed graph together are as high as the control panel and the play panel beside them.</summary>
    static DockLayout DefaultDock() => new()
    {
        Cols = new List<string>[] { new() { "lists", "robot" }, new() { "view", "timeline", "speed" }, new() { "props", "play" } },
        H = new() { ["robot"] = 477, ["play"] = 477, ["timeline"] = 303, ["speed"] = 168, ["view"] = 400, ["lists"] = 400, ["props"] = 400 },
    };

    Control BuildDock(Dictionary<string, Control> bodies)
    {
        _dock = new DockArea(LineB);
        foreach (var (id, title, rank, min) in DockPanels) _dock.Add(id, title, bodies[id], rank, min);
        _dock.Handle("view", _viewBar); _dock.Handle("lists", _listsBar); _dock.Handle("props", _propsBar); _dock.Handle("timeline", _tlBar); _dock.Handle("speed", _spdBar);
        _dock.Handle("robot", _armRow); _dock.Handle("robot", _robotTop); _dock.Handle("play", _playCells[0]);
        var saved = Settings.Load()["dock"] as JsonObject;
        _dock.Layout = _dock.Read(saved, DefaultDock());
        _dock.Dropped += OnPanelDropped;
        _dock.Resized += SaveDock;
        Opened += (_, _) =>
        {
            if (saved?["own"] is not JsonObject own) return;
            Dispatcher.UIThread.Post(() =>
            {
                foreach (var (id, v) in own.ToList())
                    if (v is JsonArray { Count: 4 } a && DockPanels.Any(p => p.id == id)) PanelToWindow(id, new PixelPoint((int)D(a[0]), (int)D(a[1])), new Size(Math.Max(240, D(a[2])), Math.Max(160, D(a[3]))));
            }, DispatcherPriority.Background);
        };
        Closing += (_, e) => { if (e.Cancel) return; SaveDock(); _shutting = true; };   // the panels' windows close with this one
        return _dock;
    }

    void SaveDock()
    {
        if (_shutting || _dock == null) return;
        var o = _dock.Save(); var own = new JsonObject();
        void Put(string id, Window w) => own[id] = new JsonArray(w.Position.X, w.Position.Y, Math.Round(w.ClientSize.Width), Math.Round(w.ClientSize.Height));
        foreach (var (id, w) in _ownWins) Put(id, w);
        if (_panelWin != null && !_dock.Docked("timeline")) Put("timeline", _panelWin);
        o["own"] = own;
        Settings.Save(new JsonObject { ["dock"] = o });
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

    void PanelToWindow(string id, PixelPoint at, Size? size)
    {
        if (WindowOf(id) != null || !_dock.Docked(id)) return;
        var was = _dock.SizeOf(id); var s = size ?? new Size(Math.Max(300, was.Width), Math.Max(200, was.Height));
        // wholly on the screen it was dropped on (or was on last time, if that one is still there)
        var scr = Screens.All.FirstOrDefault(x => x.WorkingArea.Contains(new PixelPoint(at.X + 60, at.Y + 10)));
        if (scr == null) at = new PixelPoint(Position.X + 80, Position.Y + 80);
        else
        {
            var a = scr.WorkingArea; int wide = (int)(s.Width * scr.Scaling), high = (int)((s.Height + 32) * scr.Scaling);
            at = new PixelPoint(Math.Max(a.X, Math.Min(at.X, a.Right - wide)), Math.Max(a.Y, Math.Min(at.Y, a.Bottom - high)));
        }
        if (id == "timeline")
        {
            _panelPos = at; _panelSize = new Size(Math.Max(640, s.Width), Math.Max(300, s.Height)); _panelState = WindowState.Normal;
            PopOutPanel(false); return;
        }
        var body = _bodies[id];
        _dock.Take(id);
        UpdateLayout();   // a control still queued for this window's layout crashes it once it is in another window
        var host = new Panel { Children = { body } };
        var w = _ownWins[id] = new Window
        {
            Title = DockPanels.First(p => p.id == id).title, Icon = App.Icon, Background = Background, Content = host,
            Width = s.Width, Height = s.Height, MinWidth = 240, MinHeight = 160, WindowStartupLocation = WindowStartupLocation.Manual, Position = at,
        };
        WirePanelKeys(w);
        w.AddHandler(PointerPressedEvent, (_, _) => _progKeys = false, RoutingStrategies.Tunnel, handledEventsToo: true);
        w.Activated += (_, _) => MoveToasts(host);
        w.Closed += (_, _) =>
        {
            if (_shutting) return;
            ReleaseAllKeys(); MoveToasts(_overlayHost);
            host.Children.Remove(body); w.UpdateLayout(); _ownWins.Remove(id);
            if (_dockTo != null) _dock.Layout = _dockTo; else _dock.PutBack(id);
            RedrawView(); SaveDock();
        };
        w.Show(this);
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

    /// <summary>The 3D view's GL context is new after it changed windows.</summary>
    void RedrawView() => DispatcherTimer.RunOnce(() => { _sceneDirty = true; _view.RequestNextFrameRendering(); }, TimeSpan.FromMilliseconds(150));

    void ResetDock()
    {
        foreach (var w in _ownWins.Values.ToList()) w.Close();
        _panelWin?.Close();
        _dock.Layout = DefaultDock(); SyncSpeedMenu();
        RedrawView(); SaveDock();
    }

    void ToggleSpeedGraph()
    {
        if (_ownWins.TryGetValue("speed", out var w)) w.Close();
        else if (_dock.Docked("speed")) _dock.Take("speed");
        else _dock.PutBack("speed");
        SyncSpeedMenu();
    }
    void SyncSpeedMenu() => _spdMenu.Header = _dock.Docked("speed") || _ownWins.ContainsKey("speed") ? "Speed graph ✓" : "Speed graph";
}
