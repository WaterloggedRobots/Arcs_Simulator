using System.Numerics;
using System.Text.Json.Nodes;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Controls.Primitives;
using Avalonia.Input;
using Avalonia.Layout;
using Avalonia.Media;
using Avalonia.Threading;
using ArcsSim.Desktop.Controls;
using ArcsSim.Desktop.Viewer;
using static ArcsSim.Desktop.Backend;

namespace ArcsSim.Desktop;

/// <summary>
/// The main window: menu bar and the panels (MainWindow.Dock), by default hierarchy and control panel on the left, the 3D
/// view with its HUD and view cube over the timeline and the speed graph, Object Properties and play panel on the right. State comes from the same JSON the page polled
/// (/api/status every 250 ms, /api/clock every 50 ms), the 3D scene from Sim.SceneFrame.
/// </summary>
public sealed partial class MainWindow : Window
{
    public static readonly IBrush BgB = Br("#1e1e1e"), PanelB = Br("#242424"), MutedB = Br("#a8a8a8"), TextB = Br("#dfdfdf"), LineB = Br("#161616");
    public static SolidColorBrush Br(string c) => new(Color.Parse(c));

    readonly Viewport3D _view;
    readonly ViewCube _cube = new();
    readonly TimelineControl _tl = new();
    readonly SpeedGraph _spd = new();
    readonly Border _hover = new() { Background = Br("#cc000000"), CornerRadius = new CornerRadius(4), Padding = new Thickness(6, 2), IsVisible = false, IsHitTestVisible = false };
    readonly TextBlock _hoverText = new() { FontSize = 11, Foreground = Brushes.White };
    JsonObject _status = new();
    SceneBuilder.RobotModel _robot;
    int _robotVer = -1;
    long _sceneVer = -1;

    public MainWindow()
    {
        _sh = new(); _sets.Add(this); _view = new();
        Title = "AUBO ARCS Simulator"; Icon = App.Icon;
        Width = 1600; Height = 900; MinWidth = 1100; MinHeight = 700;
        PlaceMainWindow();
        Content = WithKeyOverlay(BuildLayout());
        WireViewport();
        WireTimeline();
        KeyDown += OnKey;
        WireKeymap();
        ApplyPrefs();
        StartGamepad();
        Opened += (_, _) => I18n.Apply(Settings.Str(Settings.Load(), "language", "en"));
        // Alt+wheel zooms the timeline: releasing Alt after it must not open the menu bar
        _tl.AltWheel += () => _altWheel = true;
        AddHandler(KeyUpEvent, (_, e) =>
        {
            if (e.Key is Key.LeftAlt or Key.RightAlt && _altWheel)
            {
                _altWheel = false;
                Dispatcher.UIThread.Post(() => _menuBar?.Close(), DispatcherPriority.Input);
            }
        }, Avalonia.Interactivity.RoutingStrategies.Tunnel | Avalonia.Interactivity.RoutingStrategies.Bubble, handledEventsToo: true);

        // 3D scene: rebuilt when the core's Version moves (without waiting on the lock)
        new DispatcherTimer(TimeSpan.FromMilliseconds(8), DispatcherPriority.Background, (_, _) => PumpScene()).Start();
        new DispatcherTimer(TimeSpan.FromMilliseconds(250), DispatcherPriority.Background, async (_, _) => await PollStatus()).Start();
        new DispatcherTimer(TimeSpan.FromMilliseconds(50), DispatcherPriority.Background, async (_, _) => await PollClock()).Start();
        new DispatcherTimer(TimeSpan.FromMilliseconds(100), DispatcherPriority.Background, (_, _) => { foreach (var s in _sets) if (s.AnyShown) s.SampleSpeed(); }).Start();
        Opened += async (_, _) => await OfferAutosave();
        Closing += (_, _) => { try { lock (S.Lock) { S.StopHoldMove(); S.StopProgram(true); } } catch { } };
    }

    // =================================================================== layout
    Control BuildLayout()
    {
        var menu = BuildMenu(); menu.Height = 32;
        DockPanel.SetDock(menu, Dock.Top);
        BuildBodies();
        return new DockPanel { Children = { menu, BuildDock() } };
    }

    void BuildBodies()
    {
        _bodies = new()
        {
            ["lists"] = BuildHierarchy(), ["robot"] = BuildSidebar(), ["play"] = _playPanel, ["view"] = BuildViewer(), ["cams"] = BuildCameraView(),
            ["props"] = BuildProps(), ["timeline"] = _tlPanel = BuildTimeline(), ["speed"] = BuildSpeedGraph(),
        };
        foreach (var b in _bodies.Values) b.ClipToBounds = true;
    }
    Dictionary<string, Control> _bodies; Control _playPanel; ScrollViewer _playScroll;
    readonly Dictionary<string, Control> _bars = new();   // each panel's header, by which it is dragged
    const double PlayPad = 14, PlayPadMax = 42;     // the least and the most space above and below a section of the play panel

    /// <summary>The sections of Play Control and Move Control share their panel's height: the same space above and below each of them, down to the bottom
    /// edge. In less room than they need, it scrolls.</summary>
    void MatchPanels()
    {
        if (_playCells == null || Main._dock == null) return;
        double need = 0;
        foreach (var c in _playCells)
        {
            if (c.Child.Bounds.Height > 0) c.Tag = c.Child.Bounds.Height;   // Bake keeps its share while the log is there
            need += (c.Tag as double? ?? 0) + c.BorderThickness.Bottom;
        }
        int n = _playCells.Length * 2;
        double pad = Math.Clamp(Math.Floor((_playScroll.Bounds.Height - need) / n), PlayPad, PlayPadMax);
        foreach (var c in _playCells) c.Padding = new Thickness(16, pad);
        _playLog.Height = (_bakeBox.Tag as double? ?? 78) + 2 * pad + _bakeBox.BorderThickness.Bottom;
        Main._dock.SetNatural(IdOf("play"), need + n * PlayPad + BarH);
        // Move Control the same way; the slider and the voice line have some space of their own below, which counts
        double have = _armRow.Height; foreach (var c in _robotCells) have += c.Child.Bounds.Height + c.BorderThickness.Bottom - OwnSpace(c);
        n = _robotCells.Length * 2;
        double own = _robotCells.Sum(OwnSpace), room = _robotScroll.Bounds.Height - have;
        pad = Math.Floor(room / n);
        if (pad < own / 2) pad = Math.Floor((room - own) / (n - 2));   // less than the slider and the voice line have themselves: nothing more under those two
        pad = Math.Clamp(pad, RobotPad, PlayPadMax);
        foreach (var c in _robotCells) c.Padding = new Thickness(16, pad, 16, Math.Max(0, pad - OwnSpace(c)));
        Main._dock.SetNatural(IdOf("robot"), have + own + (n - 2) * RobotPad + BarH);
    }
    Border[] _playCells, _robotCells; ScrollViewer _robotScroll;
    const double RobotPad = 4;
    double OwnSpace(Border cell) => cell == _robotCells[^1] ? 0 : 10;

    MenuItem _spdMenu; Menu _menuBar;

    static TextBlock T(string text, double size = 13, IBrush fg = null, FontWeight w = FontWeight.Normal) =>
        new() { Text = text, FontSize = size, Foreground = fg ?? TextB, FontWeight = w, VerticalAlignment = VerticalAlignment.Center };

    static Button Btn(string text, string classes, EventHandler<Avalonia.Interactivity.RoutedEventArgs> click = null)
    {
        var b = new Button { Content = text };
        foreach (var c in classes.Split(' ', StringSplitOptions.RemoveEmptyEntries)) b.Classes.Add(c);
        if (click != null) b.Click += click;
        return b;
    }

    // ------------------------------------------------------------------ viewer
    ToggleSwitch _axesSwitch, _pathWin; TextBlock _measure;

    Control BuildViewer()
    {
        var stage = new Panel();
        stage.Children.Add(_view);

        // HUD box, top right (Axes Mode / Path Window / robot link)
        _axesSwitch = new ToggleSwitch { Margin = new Thickness(4, 0) };
        _axesSwitch.IsCheckedChanged += async (_, _) =>
        {
            if (_syncing) return;
            await Call("/api/gizmo_space", new JsonObject { ["space"] = _axesSwitch.IsChecked == true ? "world" : "local" });
        };
        var pathWin = _pathWin = new ToggleSwitch { Margin = new Thickness(4, 0), IsChecked = Settings.Bool(Settings.Load(), "path_window_on", false) };
        ToolTip.SetTip(pathWin, "Path window");
        Mirror(ToggleButton.IsCheckedProperty, s => s._pathWin);
        pathWin.IsCheckedChanged += async (_, _) => await Call("/api/path_window", new JsonObject { ["on"] = pathWin.IsChecked == true });
        Control HudRow(string label, string off, ToggleSwitch sw, string on) => new StackPanel
        {
            Orientation = Orientation.Horizontal, Spacing = 4,
            Children = { new TextBlock { Text = label, FontSize = 12, Width = 78, VerticalAlignment = VerticalAlignment.Center }, T(off, 12), sw, T(on, 12) },
        };
        var hud = new Border
        {
            Background = Br("#e81e1e1e"), CornerRadius = new CornerRadius(6), Padding = new Thickness(10, 8), Margin = new Thickness(0, 8, 10, 0),
            HorizontalAlignment = HorizontalAlignment.Right, VerticalAlignment = VerticalAlignment.Top,
            Child = new StackPanel { Spacing = 2, Children = { HudRow("Axes Mode", "Local", _axesSwitch, "Global"), HudRow("Path Window", "Off", pathWin, "On"), BuildPadHud(HudRow) } },
        };
        stage.Children.Add(hud);
        stage.Children.Add(BuildDevicePanel(stage));

        _cube.Camera = _view.Camera;
        _cube.HorizontalAlignment = HorizontalAlignment.Right; _cube.VerticalAlignment = VerticalAlignment.Bottom;
        _cube.Margin = new Thickness(0, 0, 30, 18);
        _cube.FacePicked += v => { _view.Camera.SetView(v); _view.RequestNextFrameRendering(); };
        _cube.CornerPicked += c => { _view.Camera.SetDirection(c); _view.RequestNextFrameRendering(); };
        stage.Children.Add(_cube);
        stage.SizeChanged += (_, e) => _cube.IsVisible = e.NewSize.Height > 290;   // in a low panel it would lie on the switches

        // the page's #measureHud: bottom left of the 3D view, monospace, white
        _measure = new TextBlock { FontSize = 12, LineHeight = 17, FontFamily = new FontFamily("Consolas, Menlo, DejaVu Sans Mono, monospace"), Foreground = Brushes.White,
            Margin = new Thickness(12, 10, 12, 28), HorizontalAlignment = HorizontalAlignment.Left, VerticalAlignment = VerticalAlignment.Bottom, IsVisible = false, IsHitTestVisible = false };
        stage.Children.Add(_measure);
        _hover.Child = _hoverText;
        _hover.HorizontalAlignment = HorizontalAlignment.Left; _hover.VerticalAlignment = VerticalAlignment.Top;
        stage.Children.Add(_hover);
        return Headed(PanelBar("view", "Main View"), stage);
    }

    void WireViewport()
    {
        // one camera for every Main View
        if (Copy) _view.CameraMoved += () => _main._view.Steer(_ => { });
        else _view.CameraMoved += () =>
        {
            foreach (var s in _sets) { s._cube.InvalidateVisual(); if (s != this) s._view.RequestNextFrameRendering(); }
            // keep /api/camera_state (and a browser's view cube) in step
            var yaw = _view.Camera.Yaw; var pitch = _view.Camera.Pitch;
            ThreadPool.QueueUserWorkItem(_ => { try { lock (S.Lock) S.ViewerInput(new JsonObject { ["type"] = "view", ["yaw"] = (double)yaw, ["pitch"] = (double)pitch }); } catch (Exception ex) { Log.Error("view", ex); } });
        };
        _view.Picked += async (target, mode) =>
        {
            if (_toolPick != null && target is string pt0 && pt0.StartsWith("obj:") && await TakeToolPick(pt0[4..])) return;
            var m = new JsonObject { ["type"] = "pick", ["target"] = target, ["mode"] = mode };
            await Locked(s => s.ViewerInput(m));
            _sceneDirty = true; await PollStatus();
        };
        _view.Hovered += (label, p) =>
        {
            _hover.IsVisible = label != null && p != null;
            if (label != null && p is Point pt) { _hoverText.Text = label; _hover.Margin = new Thickness(pt.X + 12, pt.Y + 10, 0, 0); }
        };
        _view.GizmoDragged += (target, pos, rot, start) => GizmoQueue(target, pos, rot, start);
        _view.GizmoReleased += target => { lock (_gizmoLock) _gizmoEnd = target; GizmoQueue(null, default, default, false); };
    }

    // gizmo drags: latest wins, one worker at a time (a bake can hold the lock)
    // the release goes after the last move: the drag becomes one undo step, or a pause keyframe moved out of its stop asks first
    JsonObject _gizmoPending; bool _gizmoBusy; string _gizmoEnd; readonly object _gizmoLock = new();
    void GizmoQueue(string target, Vector3 pos, Quaternion rot, bool start)
    {
        lock (_gizmoLock)
        {
            if (target != null)
            {
                var m = new JsonObject
                {
                    ["type"] = "gizmo", ["target"] = target, ["start"] = start,
                    ["p"] = new JsonArray((double)pos.X, (double)pos.Y, (double)pos.Z, (double)rot.W, (double)rot.X, (double)rot.Y, (double)rot.Z),
                };
                if (_gizmoPending != null && Backend.B(_gizmoPending["start"])) m["start"] = true;
                _gizmoPending = m;
            }
            if (_gizmoBusy) return;
            _gizmoBusy = true;
        }
        ThreadPool.QueueUserWorkItem(_ =>
        {
            while (true)
            {
                JsonObject next; string end = null;
                lock (_gizmoLock)
                {
                    next = _gizmoPending; _gizmoPending = null;
                    if (next == null) { end = _gizmoEnd; _gizmoEnd = null; if (end == null) { _gizmoBusy = false; return; } }
                }
                if (next != null) { try { lock (S.Lock) S.ViewerInput(next); } catch (Exception e) { Log.Error("gizmo", e); } continue; }
                bool ask = false;
                try { lock (S.Lock) { S.ViewerInput(new JsonObject { ["type"] = "gizmo_end", ["target"] = end }); ask = S.PendingBreak != null; } } catch (Exception e) { Log.Error("gizmo", e); }
                if (ask) Avalonia.Threading.Dispatcher.UIThread.Post(async () => await AskPauseBreak());
            }
        });
    }

    /// <summary>A pause keyframe was moved out of its stop: Break pause / Move all / Cancel.</summary>
    async Task AskPauseBreak()
    {
        var choice = await Dialogs.Dialogs.Choose(this, "Break pause?",
            "This keyframe is part of a pause. Moving it alone breaks the pause.\n\nBreak pause: keep it here, the pause is split.\nMove all: the other keyframes of the pause follow it.\nCancel: put it back where it was.",
            new[] { ("Break pause", "break"), ("Move all", "move_all"), ("Cancel", "cancel") }) ?? "cancel";
        await Call("/api/pause_break", new JsonObject { ["action"] = choice });
        _sceneDirty = true; _propKey = null;
        await PollStatus();
    }

    long _lastPump;
    void PumpScene()
    {
        // Preferences > App frame rate caps (lower while the window is in the background; nothing while minimised)
        if (WindowState == WindowState.Minimized && !_sets.Any(s => s._prog.Float?.Drawing == true && s.OwnTimeline is { IsVisible: true, WindowState: not WindowState.Minimized })) return;
        double fps = FrontWindow.IsActive ? AppLimits.Fps : AppLimits.BgFps;
        long nowT = System.Diagnostics.Stopwatch.GetTimestamp();
        if ((nowT - _lastPump) / (double)System.Diagnostics.Stopwatch.Frequency < 1.0 / fps - 0.002) return;
        _lastPump = nowT;
        JsonObject frame = null, desc = null;
        TryLocked(s =>
        {
            var d = s.RobotDescription();
            if ((int)D(d["version"]) != _robotVer) { desc = d; _robotVer = (int)D(d["version"]); _robotModelId = s.ModelId; }
            if (s.Version != _sceneVer || _sceneDirty || desc != null) { frame = s.SceneFrame(); _sceneVer = s.Version; _sceneDirty = false; }
        });
        if (desc != null) _robot = SceneBuilder.LoadRobot(desc, () => Dispatcher.UIThread.Post(() => _sceneDirty = true));
        if (frame != null)
        {
            _view.Scene = SceneBuilder.Build(frame, _robot, path => UserMesh(path), RobotFor);
            foreach (var s in _sets) { if (s != this) s._view.Scene = _view.Scene; s._prog.Float?.SyncScene(); s.UpdateCameraPoses(frame); }
        }
        PumpPreviews(); PumpPhoneView();
    }

    /// <summary>The meshes of another arm's robot model (arms.py): the active arm's when it matches, else loaded once.</summary>
    SceneBuilder.RobotModel RobotFor(string model)
    {
        if (model == null || model == _robotModelId) return _robot;
        if (_otherRobots.TryGetValue(model, out var rm)) return rm;
        JsonObject d = null;
        if (!TryLocked(s => d = s.RobotDescriptionOf(model)) || d == null) return _robot;
        return _otherRobots[model] = SceneBuilder.LoadRobot(d, () => Dispatcher.UIThread.Post(() => _sceneDirty = true));
    }
    readonly Dictionary<string, SceneBuilder.RobotModel> _otherRobots = new();
    string _robotModelId;

    MeshData UserMesh(string path)
    {
        if (string.IsNullOrEmpty(path)) return null;
        var t = MeshLoader.LoadUser(path);
        if (t.IsCompleted) return t.Status == TaskStatus.RanToCompletion ? t.Result : null;
        t.ContinueWith(_ => Dispatcher.UIThread.Post(() => _sceneDirty = true));
        return null;
    }

    // ------------------------------------------------------------------ timeline + speed graph
    TextBlock _tlReadout; Button _snapBtn; TextBlock _spdNow;

    Control BuildTimeline()
    {
        _tlReadout = T("", 12, MutedB);
        _snapBtn = Btn("⊓", "tiny on"); _snapBtn.Width = 32; _snapBtn.FontSize = 16;
        ToolTip.SetTip(_snapBtn, "Snap to grid");
        _snapBtn.Click += (_, _) => { bool on = !_tl.Snap; foreach (var s in Sets) { s._tl.Snap = on; s._snapBtn.Classes.Set("on", on); s.UpdateReadout(); } };
        var mirrorBtn = Btn("⇋", "tiny"); mirrorBtn.Width = 32; mirrorBtn.FontSize = 16;
        ToolTip.SetTip(mirrorBtn, "Mirror path");
        mirrorBtn.Click += async (_, _) => await TlAction("mirror", _tl.Playhead);
        _tlTitle = T("Timeline", 13);
        var head = _bars["timeline"] = new Border
        {
            Background = PanelB, BorderBrush = LineB, BorderThickness = new Thickness(0, 0, 0, 1), Padding = new Thickness(10, 6), Height = 45,   // the same in both modes
            Child = new DockPanel { Children = { DockRight(CloseButton(IdOf("timeline")), new Thickness(8, 0, -4, 0)), DockRight(BuildModeButton()), DockRight(BuildPopButton(), new Thickness(0, 0, 8, 0)), DockRight(BuildFloatButton(), new Thickness(0, 0, 8, 0)), DockRight(BuildLibsButton(), new Thickness(0, 0, 8, 0)), DockRight(BuildPyExportButton(), new Thickness(0, 0, 8, 0)), DockRight(_snapBtn, new Thickness(0, 0, 10, 0)), DockRight(mirrorBtn, new Thickness(0, 0, 6, 0)), DockRight(_tlReadout, new Thickness(0, 0, 12, 0)),
                BuildRunButtons(), _tlTitle } },
        };
        _tlTools = new() { _snapBtn, mirrorBtn, _tlReadout };
        // horizontal scroll bar under the lanes (seconds; the names column stays put)
        _tl.NamesW = Math.Clamp(Settings.Num(Settings.Load(), "tl_names_w", 196), 120, 480);
        _tlScroll = new ScrollBar { Orientation = Orientation.Horizontal, Margin = new Thickness(_tl.NamesW, 0, 0, 0), AllowAutoHide = false, Minimum = 0 };
        _tl.NamesWChanged += (wd, done) =>
        {
            _tlScroll.Margin = new Thickness(wd, 0, 0, 0); SyncTlScroll(); UpdateReadout();
            if (done) Settings.Save(new JsonObject { ["tl_names_w"] = Math.Round(wd) });
        };
        _tlScroll.ValueChanged += (_, e) =>
        {
            if (_tlScrollSync) return;
            _tl.ScrollX = e.NewValue; _tl.InvalidateVisual(); UpdateReadout();
        };
        // vertical scroll bar beside the rows once there are more than 3 lanes (the Arm row counts as 2)
        _tlVScroll = new ScrollBar { Orientation = Orientation.Vertical, AllowAutoHide = false, Minimum = 0, IsVisible = false, Margin = new Thickness(0, Controls.TimelineControl.RulerH, 0, 0) };
        _tlVScroll.ValueChanged += (_, e) =>
        {
            if (_tlScrollSync) return;
            _tl.ScrollY = e.NewValue; _tl.InvalidateVisual();
        };
        var d = new DockPanel { Background = Br("#1a1a1a") };
        DockPanel.SetDock(head, Dock.Top);
        DockPanel.SetDock(_tlScroll, Dock.Bottom);
        DockPanel.SetDock(_tlVScroll, Dock.Right);
        _tlBody = new DockPanel { Children = { _tlScroll, _tlVScroll, _tl } };
        d.Children.Add(head); d.Children.Add(new Panel { Children = { _tlBody, BuildProgramBody() } });   // program mode shows its blocks in the lanes' place
        _tl.SizeChanged += (_, _) => SyncTlScroll();
        return d;
    }

    static Control DockRight(Control c, Thickness? m = null) { DockPanel.SetDock(c, Dock.Right); if (m is Thickness t) c.Margin = t; return c; }

    ScrollBar _tlScroll, _tlVScroll; bool _tlScrollSync;

    /// <summary>Range / thumb of the timeline scroll bar from the zoom, the content's end and ScrollX.</summary>
    void SyncTlScroll()
    {
        if (_tlScroll == null) return;
        _tlScrollSync = true;
        double vis = _tl.VisibleSeconds;
        double max = Math.Max(_tl.ScrollX, _tl.ContentEnd - vis);
        _tlScroll.Maximum = Math.Max(0, max);
        _tlScroll.ViewportSize = vis;
        _tlScroll.LargeChange = vis * 0.8; _tlScroll.SmallChange = vis * 0.1;
        _tlScroll.Value = Math.Clamp(_tl.ScrollX, 0, _tlScroll.Maximum);
        if (_tlVScroll != null)
        {
            double vmax = _tl.ScrollYMax;
            _tlVScroll.IsVisible = _tl.LaneCount > 3;
            _tlVScroll.Maximum = Math.Max(0, vmax);
            _tlVScroll.ViewportSize = Math.Max(1, _tl.ViewH);
            _tlVScroll.LargeChange = Math.Max(1, _tl.ViewH * 0.8); _tlVScroll.SmallChange = Controls.TimelineControl.TrackH;
            _tlVScroll.Value = Math.Clamp(_tl.ScrollY, 0, Math.Max(0, vmax));
        }
        _tlScrollSync = false;
    }

    void UpdateReadout()
    {
        SyncTlScroll();
        int tracks = 1 + _tl.Rows.Count;
        _tlReadout.Text = $"{_tl.Playhead:0.00}s · {_tl.Pps:0} px/s · tick {(_tl.Pps >= 100 ? 0.1 : _tl.Pps >= 20 ? 0.5 : 1)}s · {tracks} tracks";
    }

    Control BuildSpeedGraph()
    {
        _spdNow = T("0.00 m/s", 13);
        _spd.Corner = $"v{AppVersion.Number} · C# native";
        var export = Btn("", "tiny"); export.Width = 32; export.Content = Glyph(ExportGlyph); ToolTip.SetTip(export, "Export");
        export.Click += async (_, _) => await ExportSpeed();
        var legend = new StackPanel
        {
            Orientation = Orientation.Horizontal, Spacing = 6, Margin = new Thickness(0, 0, 10, 0), VerticalAlignment = VerticalAlignment.Center,
            Children = { T("Sim EE", 11.5, Br("#5791db"), FontWeight.SemiBold), T("·", 11.5, MutedB), T("Real EE", 11.5, Br("#d98a45"), FontWeight.SemiBold) },
        };
        var head = _bars["speed"] = new Border
        {
            Background = PanelB, BorderBrush = LineB, BorderThickness = new Thickness(0, 0, 0, 1), Padding = new Thickness(10, 5),
            Child = new DockPanel { Children = { DockRight(CloseButton(IdOf("speed")), new Thickness(8, 0, -4, 0)), DockRight(export), DockRight(legend), new StackPanel { Orientation = Orientation.Horizontal, Spacing = 10, Children = { T("Speed Graph", 13), _spdNow } } } },
        };
        var d = new DockPanel();
        DockPanel.SetDock(head, Dock.Top);
        d.Children.Add(head); d.Children.Add(_spd);
        return d;
    }

    double _linSim, _linReal, _clockT; bool _playing;
    void SampleSpeed()
    {
        if (_playing) _spd.Push(_clockT, _linSim, _linReal);
        if (Math.Abs(_spd.Playhead - _tl.Playhead) > 1e-6) { _spd.Playhead = _tl.Playhead; _spd.InvalidateVisual(); }
        _spdNow.Text = $"{(_linReal > 1e-4 ? _linReal : _linSim):0.00} m/s";
    }

    /// <summary>Settings the window itself uses (timeline grid spacing); run at start and after Preferences.</summary>
    internal void ApplyPrefs()
    {
        if (!Copy) foreach (var s in _sets.Skip(1)) s.ApplyPrefs();
        var st = Settings.Load();
        AppLimits.Apply(st);
        Keymap.Load(st);
        RefreshKeyHints();
        _tl.Grid = Math.Max(0.001, Settings.Num(st, "grid_spacing", 0.01));
        _tl.InvalidateVisual();
    }
}
