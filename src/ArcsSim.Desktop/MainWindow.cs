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
/// The main window, laid out like index.html: menu bar; left column (hierarchy + Move / Bake /
/// Simulate / Upload); the 3D view with its HUD and view cube; Object Properties on the right;
/// the timeline and the speed graph below. State comes from the same JSON the page polled
/// (/api/status every 250 ms, /api/clock every 50 ms), the 3D scene from Sim.SceneFrame.
/// </summary>
public sealed partial class MainWindow : Window
{
    public static readonly IBrush BgB = Br("#1c1d21"), PanelB = Br("#2a2b31"), MutedB = Br("#9a9aa3"), TextB = Br("#e8e8ea"), LineB = Br("#111111");
    public static SolidColorBrush Br(string c) => new(Color.Parse(c));

    readonly Viewport3D _view = new();
    readonly ViewCube _cube = new();
    readonly TimelineControl _tl = new();
    readonly SpeedGraph _spd = new();
    readonly Border _hover = new() { Background = Br("#cc000000"), CornerRadius = new CornerRadius(4), Padding = new Thickness(6, 2), IsVisible = false, IsHitTestVisible = false };
    readonly TextBlock _hoverText = new() { FontSize = 11, Foreground = Brushes.White };
    JsonObject _status = new();
    SceneBuilder.RobotModel _robot;
    int _robotVer = -1;
    long _sceneVer = -1;
    bool _sceneDirty = true;

    public MainWindow()
    {
        Title = "AUBO ARCS Simulator"; Icon = App.Icon;
        Width = 1600; Height = 900; MinWidth = 1100; MinHeight = 700;
        WindowState = WindowState.Maximized;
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
        new DispatcherTimer(TimeSpan.FromMilliseconds(100), DispatcherPriority.Background, (_, _) => SampleSpeed()).Start();
        Opened += async (_, _) => await OfferAutosave();
        Closing += (_, _) => { try { lock (S.Lock) { S.StopHoldMove(); S.StopProgram(true); } } catch { } };
    }

    // =================================================================== layout
    // Path editor | 3D view (over the play controls too) | Object Properties, and below them the robot's controls | timeline
    // and speed graph, which run on under Object Properties.
    Control BuildLayout()
    {
        var root = _rootGrid = new Grid
        {
            RowDefinitions = new RowDefinitions("32,*,6,168,6,168"),
            ColumnDefinitions = new ColumnDefinitions("320,378,*,378"),
        };
        void Put(Control c, int row, int col, int rows = 1, int cols = 1)
        {
            Grid.SetRow(c, row); Grid.SetColumn(c, col); Grid.SetRowSpan(c, rows); Grid.SetColumnSpan(c, cols);
            root.Children.Add(c);
        }
        Put(new Border { Background = BgB }, 1, 0, 5, 2);   // shows over the play controls when the timeline is taller than them
        Put(BuildMenu(), 0, 0, cols: 4);
        _controls = BuildControls();
        Put(_lists = new Border { BorderBrush = LineB, BorderThickness = new Thickness(0, 0, 1, 0), Child = BuildHierarchy() }, 1, 0, 5);
        Put(BuildViewer(), 1, 1, cols: 2);
        Put(BuildProps(), 1, 3);
        Put(_controls, 1, 0, 5, 2);
        Put(RowSplitter(3), 2, 1, cols: 3);
        _tlPanel = BuildTimeline(); _tlPanel.ClipToBounds = true;
        Put(_tlPanel, 3, 2, cols: 2);
        Put(_spdSplit = RowSplitter(5), 4, 2, cols: 2);
        Put(_spdPanel = BuildSpeedGraph(), 5, 2, cols: 2);
        root.SizeChanged += (_, _) => AlignTimeline();
        return root;
    }
    Grid _rootGrid; Control _spdPanel; Border _spdSplit, _controls, _lists;
    bool _tlAuto = true;   // the timeline and the speed graph share TlTotal until the timeline's bar is dragged
    double _tlH = 168;     // the height it was dragged to
    const double TlTotal = 477;    // also the height of the robot's controls beside them
    const double PlayPad = 14;     // the least space above and below a section of the play controls

    /// <summary>The robot's controls keep their height at the bottom left, whatever the timeline's. The play sections share
    /// what the emergency stop leaves of it: the same space above and below each of them, down to the bottom edge.</summary>
    void MatchPanels()
    {
        if (_playCells == null) return;
        double need = 0;
        foreach (var c in _playCells)
        {
            if (c.Child.Bounds.Height > 0) c.Tag = c.Child.Bounds.Height;   // Bake keeps its share while the log is there
            need += (c.Tag as double? ?? 0) + c.BorderThickness.Bottom;
        }
        int n = _playCells.Length * 2;
        double top = _controlsTop.Bounds.Height, h = Math.Max(TlTotal, top + Math.Max(_moveCol.Bounds.Height, need + n * PlayPad)), pad = Math.Floor((h - top - need) / n);
        _controls.Height = h; _lists.Margin = new Thickness(0, 0, 0, h);
        foreach (var c in _playCells) c.Padding = new Thickness(16, pad);
        _playLog.Height = (_bakeBox.Tag as double? ?? 78) + 2 * pad + _bakeBox.BorderThickness.Bottom;
        AlignTimeline();
    }
    Border[] _playCells;

    /// <summary>Size the timeline to what the speed graph leaves of their share of the window. Together they are never lower
    /// than the robot's controls beside them, where the 3D view ends.</summary>
    void AlignTimeline()
    {
        if (_rootGrid == null) return;
        var rows = _rootGrid.RowDefinitions;
        double below = rows[4].Height.Value + (_spdPanel.IsVisible ? rows[5].Height.Value : 0), min = TimelineMin(below);
        double max = Math.Max(min, _rootGrid.Bounds.Height - rows[0].Height.Value - rows[2].Height.Value - below - 120);   // keep 120 px of 3D view
        double h = Math.Clamp(_tlAuto ? TlTotal - below : _tlH, min, max);
        if (Math.Abs(rows[3].Height.Value - h) > 0.5) rows[3].Height = new GridLength(h);
    }
    double TimelineMin(double below) => Math.Max(60, (double.IsNaN(_controls.Height) ? TlTotal : _controls.Height) - below);

    /// <summary>A bar that resizes the panel below it (row <paramref name="row"/>); the 3D view takes up the difference.
    /// GridSplitter resized the rows on both sides, so the speed graph's bar moved the timeline instead.</summary>
    Border RowSplitter(int row)
    {
        var bar = new Border { Background = Br("#16171b"), Cursor = new Cursor(StandardCursorType.SizeNorthSouth) };
        double startY = 0, startH = 0; bool drag = false;
        bar.PointerPressed += (_, e) =>
        {
            drag = true; startY = e.GetPosition(_rootGrid).Y; startH = _rootGrid.RowDefinitions[row].ActualHeight;
            if (row == 3) { _tlAuto = false; _tlH = startH; }
            e.Pointer.Capture(bar); e.Handled = true;
        };
        bar.PointerMoved += (_, e) =>
        {
            if (!drag) return;
            double dy = e.GetPosition(_rootGrid).Y - startY;
            double others = 0;
            for (int i = 0; i < _rootGrid.RowDefinitions.Count; i++) if (i != 1 && i != row) others += _rootGrid.RowDefinitions[i].ActualHeight;
            double min = row == 3 ? TimelineMin(_rootGrid.RowDefinitions[4].ActualHeight + _rootGrid.RowDefinitions[5].ActualHeight) : 60;
            double max = Math.Max(min, _rootGrid.Bounds.Height - others - 120);   // keep 120 px of 3D view
            _rootGrid.RowDefinitions[row].Height = new GridLength(Math.Clamp(startH - dy, min, max));
            if (row == 3) _tlH = _rootGrid.RowDefinitions[3].Height.Value; else AlignTimeline();
        };
        bar.PointerReleased += (_, e) => { drag = false; e.Pointer.Capture(null); };
        return bar;
    }

    void ToggleSpeedGraph()
    {
        bool show = !_spdPanel.IsVisible;
        _spdPanel.IsVisible = show; _spdSplit.IsVisible = show;
        _rootGrid.RowDefinitions[4].Height = new GridLength(show ? 6 : 0);
        if (show) _rootGrid.RowDefinitions[5].Height = new GridLength(_spdH);
        else { _spdH = Math.Max(60, _rootGrid.RowDefinitions[5].ActualHeight); _rootGrid.RowDefinitions[5].Height = new GridLength(0); }
        _spdMenu.Header = show ? "Speed graph ✓" : "Speed graph";
        AlignTimeline();
    }
    MenuItem _spdMenu; double _spdH = 168; Menu _menuBar; bool _altWheel;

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
    ToggleSwitch _axesSwitch; TextBlock _measure;

    Control BuildViewer()
    {
        var centre = new Grid { RowDefinitions = new RowDefinitions("28,*") };
        var bar = new Border
        {
            Background = Br("#121316"), BorderBrush = PanelB, BorderThickness = new Thickness(0, 0, 0, 1), Padding = new Thickness(8, 0),
            Child = T("World view", 13),
        };
        centre.Children.Add(bar);
        var stage = new Panel();
        Grid.SetRow(stage, 1);
        stage.Children.Add(_view);

        // HUD box, top right (Axes Mode / Path Window / robot link)
        _axesSwitch = new ToggleSwitch { Margin = new Thickness(4, 0) };
        _axesSwitch.IsCheckedChanged += async (_, _) =>
        {
            if (_syncing) return;
            await Call("/api/gizmo_space", new JsonObject { ["space"] = _axesSwitch.IsChecked == true ? "world" : "local" });
        };
        var pathWin = new ToggleSwitch { Margin = new Thickness(4, 0), IsChecked = Settings.Bool(Settings.Load(), "path_window_on", false) };
        ToolTip.SetTip(pathWin, "Path window");
        pathWin.IsCheckedChanged += async (_, _) => await Call("/api/path_window", new JsonObject { ["on"] = pathWin.IsChecked == true });
        Control HudRow(string label, string off, ToggleSwitch sw, string on) => new StackPanel
        {
            Orientation = Orientation.Horizontal, Spacing = 4,
            Children = { new TextBlock { Text = label, FontSize = 12, Width = 78, VerticalAlignment = VerticalAlignment.Center }, T(off, 12), sw, T(on, 12) },
        };
        var hud = new Border
        {
            Background = Br("#e8202021"), CornerRadius = new CornerRadius(6), Padding = new Thickness(10, 8), Margin = new Thickness(0, 8, 10, 0),
            HorizontalAlignment = HorizontalAlignment.Right, VerticalAlignment = VerticalAlignment.Top,
            Child = new StackPanel { Spacing = 2, Children = { HudRow("Axes Mode", "Local", _axesSwitch, "Global"), HudRow("Path Window", "Off", pathWin, "On"), BuildPadHud(HudRow) } },
        };
        stage.Children.Add(hud);

        _cube.Camera = _view.Camera;
        _cube.HorizontalAlignment = HorizontalAlignment.Right; _cube.VerticalAlignment = VerticalAlignment.Bottom;
        _cube.Margin = new Thickness(0, 0, 30, 18);
        _cube.FacePicked += v => { _view.Camera.SetView(v); _view.RequestNextFrameRendering(); };
        _cube.CornerPicked += c => { _view.Camera.SetDirection(c); _view.RequestNextFrameRendering(); };
        stage.Children.Add(_cube);

        // the page's #measureHud: bottom left of the 3D view, monospace, white
        _measure = new TextBlock { FontSize = 12, LineHeight = 17, FontFamily = new FontFamily("Consolas, Menlo, DejaVu Sans Mono, monospace"), Foreground = Brushes.White,
            Margin = new Thickness(12, 10, 12, 28), HorizontalAlignment = HorizontalAlignment.Left, VerticalAlignment = VerticalAlignment.Bottom, IsVisible = false, IsHitTestVisible = false };
        stage.Children.Add(_measure);
        _hover.Child = _hoverText;
        _hover.HorizontalAlignment = HorizontalAlignment.Left; _hover.VerticalAlignment = VerticalAlignment.Top;
        stage.Children.Add(_hover);
        centre.Children.Add(stage);
        return WrapWithCameraPane(centre);
    }

    void WireViewport()
    {
        _view.CameraMoved += () =>
        {
            _cube.InvalidateVisual();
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
        if (WindowState == WindowState.Minimized && !(_prog.Float?.Drawing == true && _panelWin is { IsVisible: true, WindowState: not WindowState.Minimized })) return;
        double fps = IsActive || _panelWin?.IsActive == true ? AppLimits.Fps : AppLimits.BgFps;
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
        if (frame != null) { _view.Scene = SceneBuilder.Build(frame, _robot, path => UserMesh(path), RobotFor); _prog.Float?.SyncScene(); UpdateCameraPoses(frame); }
        PumpPreviews();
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
        _snapBtn.Click += (_, _) => { _tl.Snap = !_tl.Snap; _snapBtn.Classes.Set("on", _tl.Snap); UpdateReadout(); };
        var mirrorBtn = Btn("⇋", "tiny"); mirrorBtn.Width = 32; mirrorBtn.FontSize = 16;
        ToolTip.SetTip(mirrorBtn, "Mirror path");
        mirrorBtn.Click += async (_, _) => await TlAction("mirror", _tl.Playhead);
        _tlTitle = T("Timeline", 13);
        var head = new Border
        {
            Background = PanelB, BorderBrush = LineB, BorderThickness = new Thickness(0, 0, 0, 1), Padding = new Thickness(10, 6), Height = 45,   // the same in both modes
            Child = new DockPanel { Children = { DockRight(BuildModeButton()), DockRight(BuildPopButton(), new Thickness(0, 0, 8, 0)), DockRight(BuildFloatButton(), new Thickness(0, 0, 8, 0)), DockRight(BuildLibsButton(), new Thickness(0, 0, 8, 0)), DockRight(BuildPyExportButton(), new Thickness(0, 0, 8, 0)), DockRight(_snapBtn, new Thickness(0, 0, 10, 0)), DockRight(mirrorBtn, new Thickness(0, 0, 6, 0)), DockRight(_tlReadout, new Thickness(0, 0, 12, 0)),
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
        var d = new DockPanel { Background = Br("#16171b") };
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
        _spd.Corner = "v_beta10.06 · C# native";
        var export = Btn("Export", "act play");
        export.Height = 26; export.FontSize = 13; export.Width = 64; export.HorizontalAlignment = HorizontalAlignment.Right;
        export.Click += async (_, _) => await ExportSpeed();
        var legend = new StackPanel
        {
            Orientation = Orientation.Horizontal, Spacing = 6, Margin = new Thickness(0, 0, 10, 0), VerticalAlignment = VerticalAlignment.Center,
            Children = { T("Sim EE", 11.5, Br("#3aadc4"), FontWeight.SemiBold), T("·", 11.5, MutedB), T("Real EE", 11.5, Br("#e39a3c"), FontWeight.SemiBold) },
        };
        var head = new Border
        {
            Background = PanelB, BorderBrush = LineB, BorderThickness = new Thickness(0, 0, 0, 1), Padding = new Thickness(10, 5),
            Child = new DockPanel { Children = { DockRight(export), DockRight(legend), new StackPanel { Orientation = Orientation.Horizontal, Spacing = 10, Children = { T("Speed Graph", 13), _spdNow } } } },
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
        var st = Settings.Load();
        AppLimits.Apply(st);
        Keymap.Load(st);
        RefreshKeyHints();
        _tl.Grid = Math.Max(0.001, Settings.Num(st, "grid_spacing", 0.01));
        _tl.InvalidateVisual();
    }
}
