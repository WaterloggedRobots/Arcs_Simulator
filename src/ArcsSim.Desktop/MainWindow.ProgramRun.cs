using System.Text.Json.Nodes;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Controls.Documents;
using Avalonia.Controls.Templates;
using Avalonia.Input;
using Avalonia.Interactivity;
using Avalonia.Layout;
using Avalonia.Media;
using Avalonia.Platform.Storage;
using ArcsSim.Blocks;
using static ArcsSim.Desktop.Backend;

namespace ArcsSim.Desktop;

/// <summary>Program mode's run buttons, the log on the right of the blocks, objects dragged into blocks, the script picker and
/// the Python library installer.</summary>
public sealed partial class MainWindow
{
    // ------------------------------------------------------------------ run buttons
    StackPanel _runBtns; string _playSig;
    /// <summary>Step back, play, step forward and stop: once in the Program panel's header, once in Play Control.</summary>
    sealed record RunSet(Button Back, Button Play, Button Step, Button Stop, double Zoom) { public Button[] All => new[] { Back, Play, Step, Stop }; }
    RunSet _headRun, _panelRun; IEnumerable<RunSet> RunSets => new[] { _headRun, _panelRun };
    // which arm the run buttons work on. A switch of its own, so that choosing the real arm here doesn't arm the jog keys
    ToggleSwitch _progSwitch; bool _progAtStart, _startPress;

    static Control Glyph(string path, string fill = "#e1e1e1", double w = 14, double h = 14) => new Avalonia.Controls.Shapes.Path
    { Data = Geometry.Parse(path), Fill = Br(fill), Width = w, Height = h, Stretch = Stretch.None, HorizontalAlignment = HorizontalAlignment.Center, VerticalAlignment = VerticalAlignment.Center };

    /// <summary>White triangle with an exclamation mark, for the red button.</summary>
    static Control AlarmIcon() => new Avalonia.Controls.Shapes.Path
    {
        Data = Geometry.Parse("M9,1.5 L17,15.5 L1,15.5 Z M9,6 L9,10.8 M9,13 L9,13.2"), Stroke = Brushes.White, StrokeThickness = 1.8, StrokeLineCap = PenLineCap.Round, StrokeJoin = PenLineJoin.Round,
        Width = 18, Height = 17, Stretch = Stretch.None, HorizontalAlignment = HorizontalAlignment.Center, VerticalAlignment = VerticalAlignment.Center,
    };

    /// <summary>The Emergency Stop panel's button, always the same height.</summary>
    Button BuildEmergencyButton()
    {
        var b = Btn("", "estop"); b.Focusable = false; b.Height = double.NaN; b.MinHeight = 24; b.VerticalAlignment = VerticalAlignment.Stretch;
        b.Content = new StackPanel { Orientation = Orientation.Horizontal, Spacing = 10, Children = { StopSign(), T("Emergency stop", 15, w: FontWeight.SemiBold) } };
        b.Click += async (_, _) => await EmergencyStop();
        return b;
    }

    /// <summary>A stop sign: an octagon with a square in it.</summary>
    static Control StopSign() => new Panel
    {
        Width = 24, Height = 24,
        Children =
        {
            new Avalonia.Controls.Shapes.Path { Data = Geometry.Parse("M7.5,2 L16.5,2 L22,7.5 L22,16.5 L16.5,22 L7.5,22 L2,16.5 L2,7.5 Z"), Stroke = Brushes.White, StrokeThickness = 1.8, StrokeJoin = PenLineJoin.Round },
            new Border { Width = 8, Height = 8, CornerRadius = new CornerRadius(1), Background = Brushes.White },
        },
    };

    // ------------------------------------------------------------------ the arm that plays
    // One Sim / Real choice for the timeline and for programs: Play Control's tabs and the Program panel's switch both
    // show it. Jog Mode is a switch of its own (MainWindow.Pad).
    bool _playedReal, _playedSim; Button _simTab, _realTab; Border _playLine;
    bool RealConnected => B((_status?["real"] as JsonObject)?["connected"]);

    /// <summary>The two tabs (Preview at their right) and a line under them in the arm's colour, over the run buttons.</summary>
    Control BuildPlayTabs(Control preview, Control buttons)
    {
        Button Tab(string text, string cls, bool real)
        {
            var b = Btn(text, "armtab " + cls); b.Focusable = false;
            ToolTip.SetTip(b, "Sim / Real arm");
            b.Click += (_, _) => SetPlayArm(real);
            return b;
        }
        _simTab = Tab("Sim", "sim", false); _realTab = Tab("Real", "real", true);
        _playLine = new Border { Height = 2, Margin = new Thickness(0, 0, 0, 12) };
        var tabs = new StackPanel { Orientation = Orientation.Horizontal, Spacing = 4, VerticalAlignment = VerticalAlignment.Bottom, Children = { _simTab, _realTab } };
        DockPanel.SetDock(tabs, Dock.Left);
        preview.HorizontalAlignment = HorizontalAlignment.Right; preview.VerticalAlignment = VerticalAlignment.Center;
        ShowPlayArmHere();
        return new StackPanel { Children = { new DockPanel { Children = { tabs, preview } }, _playLine, buttons } };
    }

    /// <summary>The user's choice, on the tabs or the Program panel's switch.</summary>
    void SetPlayArm(bool real)
    {
        if (real && !RealConnected)
        {
            // back to Sim once the switch is through with this click: turned back in the middle of it, its dot would stay on Real
            ToastError(I18n.T("Robot not connected"));
            Avalonia.Threading.Dispatcher.UIThread.Post(() => ShowPlayArm(false));
            return;
        }
        ShowPlayArm(real);
        foreach (var s in Sets) if (s._status != null) s.SyncPlayButtons(s._status);
    }

    void ShowPlayArm(bool real) { _playReal = real; foreach (var s in Sets) s.ShowPlayArmHere(); }
    void ShowPlayArmHere()
    {
        bool real = _playReal;
        _simTab.Classes.Set("on", !real); _realTab.Classes.Set("on", real);
        _playLine.Background = Br(real ? "#d98a45" : "#5791db");
        if (_progSwitch == null) return;
        if ((_progSwitch.IsChecked == true) != real) _progSwitch.IsChecked = real;
        if (!_progRunning) SyncPlayButton();
    }

    /// <summary>The choice follows what starts elsewhere (keys, voice, a phone), and falls back to Sim without the robot.
    /// A single voice move leaves it alone.</summary>
    void SyncPlayArm(JsonObject st)
    {
        var real = st["real"] as JsonObject ?? new(); var run = (st["program"] as JsonObject)?["run"] as JsonObject ?? new();
        bool prog = B(run["active"]), single = B(run["active"]) && B(run["single"]) || B(real["single"]) || B((st["sim"] as JsonObject)?["single"]);
        bool onReal = !single && (prog ? B(run["real"]) : B(real["active"]) || B(real["uploading"]));
        bool onSim = !single && !onReal && (prog || B((st["sim"] as JsonObject)?["active"]));
        if (Copy) { }
        else if (onReal && !_playedReal) ShowPlayArm(true);
        else if (onSim && !_playedSim && !_playedReal || _playReal && !onReal && !prog && !single && !B(real["connected"])) ShowPlayArm(false);
        _playedReal = onReal; _playedSim = onSim;
        _simTab.IsEnabled = _realTab.IsEnabled = _progSwitch.IsEnabled = !prog && !single && !onReal && !onSim;
    }

    /// <summary>An icon made larger for Play Control's buttons.</summary>
    static Control Zoomed(Control icon, double zoom) => zoom == 1 ? icon : new Viewbox { Width = 14 * zoom, Height = 14 * zoom, Child = icon };

    const string BackGlyph = "M3,2 L5,2 L5,12 L3,12 Z M12,2 L12,12 L6,7 Z", StepGlyph = "M9,2 L11,2 L11,12 L9,12 Z M2,2 L8,7 L2,12 Z", StopGlyph = "M3,3 L11,3 L11,11 L3,11 Z",
        PauseGlyph = "M3,2 L6,2 L6,12 L3,12 Z M8.5,2 L11.5,2 L11.5,12 L8.5,12 Z", PlayGlyph = "M3.5,1.5 L12,7 L3.5,12.5 Z";
    const double LargeRun = 1.5;

    static Button RunButton(string glyph, string tip, Func<Task> act, bool large)
    {
        var b = Btn("", "tiny run"); b.Width = 34; if (glyph != null) b.Content = Zoomed(Glyph(glyph), large ? LargeRun : 1);
        if (large) { b.Width = double.NaN; b.Height = 44; b.CornerRadius = new CornerRadius(6); b.HorizontalAlignment = HorizontalAlignment.Stretch; }
        ToolTip.SetTip(b, tip); ToolTip.SetShowOnDisabled(b, true); b.Focusable = false;
        b.Click += async (_, _) => await act();
        return b;
    }

    // the same four for the timeline's Simulate, stepping from keyframe to keyframe
    RunSet _simRun; string _simSig;
    RunSet MakeSimSet()
    {
        async Task Act(string path, JsonObject body = null) { await Call(path, body); await PollStatus(); }
        JsonObject Step(int dir) => new() { ["dir"] = dir, ["loops"] = Loops(), ["delay"] = Delay(), ["preview"] = Preview };
        return new RunSet(RunButton(BackGlyph, "Step back", () => Act("/api/sim/step", Step(-1)), true),
            RunButton(null, "", () => B((_status?["sim"] as JsonObject)?["active"]) ? Act("/api/sim/pause") : Simulate(), true),
            RunButton(StepGlyph, "Step forward", () => Act("/api/sim/step", Step(1)), true),
            RunButton(StopGlyph, "Stop", () => Act("/api/halt"), true), LargeRun);
    }

    void SyncSimButtons(JsonObject sim, bool canStart)
    {
        bool active = B(sim["active"]), paused = B(sim["paused"]);
        var sig = !active ? "play" : paused ? "resume" : "pause";
        if (sig != _simSig)
        {
            _simSig = sig;
            _simRun.Play.Content = Zoomed(Glyph(sig == "pause" ? PauseGlyph : PlayGlyph, sig == "play" ? "#5791db" : "#dedede"), LargeRun);
            ToolTip.SetTip(_simRun.Play, sig switch { "play" => "Simulate", "resume" => "Resume", _ => "Pause" });
            _simRun.Play.Classes.Set("resume", sig == "resume"); _simRun.Play.Classes.Set("sim", sig == "play");
        }
        _simRun.Play.IsEnabled = active || canStart;
        _simRun.Step.IsEnabled = active ? B(sim["can_step"]) : canStart;
        _simRun.Back.IsEnabled = active && B(sim["can_back"]);
        _simRun.Stop.IsEnabled = active;
    }

    RunSet MakeRunSet(bool large)
    {
        async Task Act(JsonObject body) { await CommitPrograms(); var r = await Call("/api/program", body); if (Str(r["error"]) is string e && Str(body["act"]) == "step" && D(body["dir"]) < 0) SetNote(e); await PollStatus(); }
        var back = RunButton(BackGlyph, "Step back", () => Act(new() { ["act"] = "step", ["dir"] = -1 }), large);
        var play = RunButton(null, "", () => _progRunning ? Act(new() { ["act"] = "pause" }) : _startPress ? Task.CompletedTask : RunProgram(_playReal), large);
        HoldToStart(play, () => _playReal);
        var step = RunButton(StepGlyph, "Step forward", () => Act(new() { ["act"] = "step", ["dir"] = 1, ["real"] = _playReal }), large);
        var stop = RunButton(StopGlyph, "Stop the program", async () => { if (_phonePlays) await Call("/api/halt", new JsonObject()); await Act(new() { ["act"] = "stop" }); }, large);
        return new RunSet(back, play, step, stop, large ? LargeRun : 1);
    }

    Control BuildRunButtons()
    {
        _headRun = MakeRunSet(false); _panelRun ??= MakeRunSet(true);
        var alarm = Btn("", "tiny alarm"); alarm.Width = 40; alarm.Focusable = false; alarm.Margin = new Thickness(10, 0, 0, 0); alarm.Content = AlarmIcon(); ToolTip.SetTip(alarm, "Emergency stop");
        alarm.Click += async (_, _) => await EmergencyStop();
        _progSwitch = new ToggleSwitch { Margin = new Thickness(4, 0), Focusable = false, Classes = { "simreal" } };
        ToolTip.SetTip(_progSwitch, "Sim / Real arm");
        _progSwitch.IsCheckedChanged += (_, _) =>
        {
            bool real = _progSwitch.IsChecked == true;
            if (real != _playReal) SetPlayArm(real);
        };
        var sw = new StackPanel { Orientation = Orientation.Horizontal, Margin = new Thickness(0, 0, 12, 0), Children = { T("Sim", 12), _progSwitch, T("Real", 12) } };
        _runBtns = new StackPanel { Orientation = Orientation.Horizontal, Spacing = 5, IsVisible = false, HorizontalAlignment = HorizontalAlignment.Center, Children = { sw, _headRun.Back, _headRun.Play, _headRun.Step, _headRun.Stop, alarm } };
        DockPanel.SetDock(_runBtns, Dock.Right); _runBtns.Margin = new Thickness(0, 0, 24, 0);
        return _runBtns;
    }

    void SyncRunButtons(JsonObject run, bool empty, int scripts, bool phonePlays)
    {
        bool active = B(run["active"]), paused = B(run["paused"]);
        SyncPlayButton(active, paused);
        foreach (var s in RunSets)
        {
            s.Play.IsEnabled = s.Step.IsEnabled = active || !empty && !phonePlays; s.Back.IsEnabled = active && D(run["steps"]) > 0;
            s.Stop.IsEnabled = active || scripts > 0 || phonePlays;
        }
    }


    /// <summary>Pause while it runs, grey to resume; on the real arm "M" until the arm is at the start pose; the play triangle otherwise.</summary>
    void SyncPlayButton(bool active = false, bool paused = false)
    {
        var sig = active && !paused ? "pause" : active ? "resume" : !_playReal ? "play" : _progAtStart ? "real" : "move";
        if (sig != _playSig)
        {
            _playSig = sig;
            foreach (var s in RunSets)
            {
                var m = new TextBlock { Text = "M", FontSize = 14, FontWeight = FontWeight.Bold, HorizontalAlignment = HorizontalAlignment.Center, VerticalAlignment = VerticalAlignment.Center }; m.Classes.Add("noi18n");
                s.Play.Content = Zoomed(sig == "move" ? m : Glyph(sig == "pause" ? PauseGlyph : PlayGlyph, sig == "play" ? "#5791db" : sig == "real" ? "#d98a45" : "#dedede"), s.Zoom);
                ToolTip.SetTip(s.Play, sig switch { "play" => "Run the program on the sim arm", "real" => "Run the program on the real robot", "move" => "Move to start pose (Hold)", "resume" => "Resume the program", _ => "Pause the program" });
            }
        }
        foreach (var s in RunSets) { s.Play.Classes.Set("resume", sig == "resume"); s.Play.Classes.Set("sim", sig == "play"); s.Play.Classes.Set("real", sig is "real" or "move"); }
    }

    /// <summary>A run button for the real arm: while the arm isn't at the start pose, holding it moves it there. That press never
    /// starts the program, even when the arm has arrived by its release.</summary>
    void HoldToStart(Button b, Func<bool> real) => HoldButton(b, async () =>
    {
        await CommitPrograms();
        await Call("/api/program", new JsonObject { ["act"] = "to_start" });   // why it doesn't move comes through the log
    }, () => _startPress = _progMode && !_progRunning && real() && !_progAtStart);

    /// <summary>Straight to the core, not behind anything that waits for the state lock.</summary>
    async Task EmergencyStop()
    {
        ShowPlayArm(false);
        var r = await Task.Run(() => S.EmergencyStop());
        if (!_progMode) ToastError(I18n.T(LogHead("error")) + " " + I18n.T(Str(r["text"])));   // the program's log shows it otherwise
        await PollStatus();
    }

    // ------------------------------------------------------------------ the log
    sealed record LogLine(string Kind, string Text, string Block, string At, int N, long Seq, string[] Before, bool Own);
    Grid _progBody; List<ListBox> _logs = new(); Action _logSync; long _logSeq = -1, _logShown = -1; bool _logBusy; static bool _logTime = true, _logEach; List<LogLine> _logLines = new();

    /// <summary>The log with its header. There are two, showing the same: in Play Control, and in the popped-out program window.</summary>
    Control BuildLog()
    {
        var log = new ListBox
        {
            Background = Br("#1a1a1a"), BorderThickness = default, Padding = new Thickness(0, 4), ItemTemplate = new FuncDataTemplate<LogLine>((l, _) => l == null ? null : LogRow(l)),
        };
        _logs.Add(log); log.Classes.Add("log");
        log.SelectionChanged += (_, _) => { if (log.SelectedItem is LogLine { Block: string id }) _prog.Canvas.Reveal(id); };
        log.AddHandler(KeyDownEvent, (_, e) => { if (e.Key == Key.C && e.KeyModifiers == KeyModifiers.Control) { CopyLog(log); e.Handled = true; } }, RoutingStrategies.Tunnel);
        var copy = new MenuItem { Header = "Copy" }; copy.Click += (_, _) => CopyLog(log);
        var all = new MenuItem { Header = "Copy all" }; all.Click += (_, _) => CopyLog(log, true);
        log.ContextMenu = new ContextMenu { ItemsSource = new[] { copy, all } };
        var clear = Btn("Clear", "tiny"); clear.Width = double.NaN; clear.Padding = new Thickness(8, 0); clear.Height = 22; clear.FontSize = 11;
        clear.Click += async (_, _) => { await Call("/api/program", new JsonObject { ["act"] = "log_clear" }); await PollStatus(); };
        _logTime = Settings.Load()["log_time"] is not JsonNode lt || B(lt);
        var time = Btn("", "tiny noi18n"); time.Content = "xx:xx"; time.Width = double.NaN; time.Padding = new Thickness(8, 0); time.Height = 22; time.FontSize = 11; time.Margin = new Thickness(0, 0, 4, 0);
        void SyncTime() { time.Classes.Set("sim", _logTime); ToolTip.SetTip(time, _logTime ? "Hide timestamps" : "Show timestamps"); }
        SyncTime(); _logSync += SyncTime;
        time.Click += (_, _) =>
        {
            _logTime = !_logTime; foreach (var s in Sets) s._logSync();
            Settings.Save(new JsonObject { ["log_time"] = _logTime });
            foreach (var s in Sets) s.ShowLog();   // every row again
        };
        _logEach = B(Settings.Load()["log_new_line"]);
        var each = Btn("", "tiny noi18n"); each.Content = "n/"; each.Width = double.NaN; each.Padding = new Thickness(8, 0); each.Height = 22; each.FontSize = 11; each.Margin = new Thickness(0, 0, 4, 0);
        void SyncEach() { each.Classes.Set("sim", _logEach); ToolTip.SetTip(each, _logEach ? "New line for repeats: on" : "New line for repeats: off"); }
        SyncEach(); _logSync += SyncEach;
        each.Click += (_, _) => { _logEach = !_logEach; Settings.Save(new JsonObject { ["log_new_line"] = _logEach }); foreach (var s in Sets) { s._logSync(); s.ShowLog(true); } };
        var head = new Border { Background = PanelB, BorderBrush = LineB, BorderThickness = new Thickness(0, 0, 0, 1), Padding = new Thickness(10, 4, 6, 4), Child = new DockPanel { Children = { DockRight(clear), DockRight(time), DockRight(each), T("Log", 12) } } };
        DockPanel.SetDock(head, Dock.Top);
        return new DockPanel { Children = { head, log } };
    }

    Control BuildProgramBody()
    {
        var side = BuildLog();
        var split = new GridSplitter { Width = 5, Background = Br("#181818"), ResizeDirection = GridResizeDirection.Columns, HorizontalAlignment = HorizontalAlignment.Stretch };
        _progBody = new Grid { IsVisible = false, ColumnDefinitions = new ColumnDefinitions { new ColumnDefinition(1, GridUnitType.Star) { MinWidth = 420 }, new ColumnDefinition(5, GridUnitType.Pixel), new ColumnDefinition(280, GridUnitType.Pixel) { MinWidth = 120 } } };
        _prog.IsVisible = true;
        _prog.Canvas.PaletteChanged += () => Avalonia.Threading.Dispatcher.UIThread.Post(FitLog);
        _progBody.SizeChanged += (_, _) => FitLog(); split.DragCompleted += (_, _) => _logW = _progBody.ColumnDefinitions[2].ActualWidth;
        var st = Settings.Load();
        _prog.Canvas.ListWidth = Settings.Num(st, "prog_list_w", 0); _prog.Canvas.ListMini = Settings.Bool(st, "prog_list_min", false);
        _prog.Canvas.PaletteEdited += () => Settings.Save(new JsonObject { ["prog_list_w"] = Math.Round(_prog.Canvas.ListWidth), ["prog_list_min"] = _prog.Canvas.ListMini });
        Grid.SetColumn(split, 1); Grid.SetColumn(side, 2);
        _progBody.Children.Add(_prog); _progBody.Children.Add(split); _progBody.Children.Add(side);
        // copy, cut, paste and delete go to the blocks unless the last click was outside the panel (an object, the 3D view)
        if (!Copy) AddHandler(PointerPressedEvent, (_, _) => _progKeys = false, RoutingStrategies.Tunnel, handledEventsToo: true);
        _progBody.AddHandler(PointerPressedEvent, (_, _) => { _progKeys = true; _sh.ProgAt = this; }, RoutingStrategies.Tunnel, handledEventsToo: true);   // comes after the window's own
        return _progBody;
    }

    /// <summary>In the main window the log is in Play Control, and the blocks have all the room here. In its own window: room
    /// for some workspace beside the block list, the log gives way, down to 120 px.</summary>
    void FitLog()
    {
        var c = _progBody.ColumnDefinitions; double w = _progBody.Bounds.Width; if (w <= 0) return;
        bool own = OwnTimeline != null;
        c[1].Width = new GridLength(own ? 5 : 0); c[2].MinWidth = own ? 120 : 0;
        if (!own) { c[0].MinWidth = 0; c[2].Width = new GridLength(0); return; }
        double canvas = Math.Max(120, Math.Min(_prog.Canvas.PaletteW + 40, w - 5 - 120));
        c[0].MinWidth = canvas;
        c[2].Width = new GridLength(Math.Clamp(_logW, 120, Math.Max(120, w - 5 - canvas)));
    }
    double _logW = 280;

    static string LogHead(string kind) => kind switch { "warning" => "Warning:", "error" => "Error:", "print" => "Log:", "script" => "Script:", _ => "" };
    static string LogText(LogLine l) => l.Own || l.Kind is "print" or "script" ? l.Text : I18n.T(l.Text);

    static Control LogRow(LogLine l)
    {
        var colour = l.Kind switch { "warning" => WarnText, "error" => ErrText, "print" => Br("#e0e0e0"), "script" => Br("#a9c4dc"), _ => Br("#969696") };
        var t = new TextBlock { TextWrapping = TextWrapping.Wrap, FontSize = 12, Foreground = colour, Margin = new Thickness(10, 1, 8, 1) };
        t.Classes.Add("noi18n");
        if (_logTime) t.Inlines.Add(new Run(l.At + " -> ") { Foreground = Br("#676767"), FontSize = 10 });
        if (LogHead(l.Kind) is { Length: > 0 } h) t.Inlines.Add(new Run(I18n.T(h) + " ") { FontWeight = FontWeight.SemiBold });
        t.Inlines.Add(new Run(LogText(l)));
        if (l.N > 1) t.Inlines.Add(new Run($"  ×{l.N}") { Foreground = Br("#969696"), FontSize = 11 });
        return t;
    }

    void CopyLog(ListBox log, bool all = false)
    {
        var lines = all ? (log.ItemsSource as IEnumerable<LogLine>)?.ToList() : log.SelectedItem is LogLine one ? new() { one } : null;
        if (lines?.Count > 0) _ = GetTopLevel(log)?.Clipboard?.SetTextAsync(string.Join("\n", lines.Select(l => $"{(_logTime ? l.At + " -> " : "")}{I18n.T(LogHead(l.Kind))} {LogText(l)}{(l.N > 1 ? $"  ×{l.N}" : "")}")));
    }

    /// <summary>The lines in the panel: repeats counted on one line, or ("New line") each on its own.</summary>
    void ShowLog(bool toEnd = false)
    {
        var show = !_logEach ? _logLines.ToList() : _logLines.SelectMany(l => l.Before.Append(l.At).Select(at => l with { At = at, N = 1 })).ToList();
        foreach (var log in _logs)
        {
            var sv = Avalonia.VisualTree.VisualExtensions.GetVisualDescendants(log).OfType<ScrollViewer>().FirstOrDefault();
            bool end = toEnd || sv == null || sv.Offset.Y >= sv.Extent.Height - sv.Viewport.Height - 30;   // scrolled up to read: stay there
            log.ItemsSource = show;
            if (end && show.Count > 0) Avalonia.Threading.Dispatcher.UIThread.Post(() => log.ScrollIntoView(show.Count - 1), Avalonia.Threading.DispatcherPriority.Background);
        }
    }

    /// <summary>New lines since the last poll: into the panel, warnings and errors as bubbles too.</summary>
    async void SyncLog(long seq)
    {
        if (seq == _logSeq || _logBusy) return;
        _logBusy = true;
        try
        {
            var r = await Call("/api/program", new JsonObject { ["act"] = "log" });
            var lines = (r["lines"] as JsonArray ?? new()).OfType<JsonObject>().Select(l => new LogLine(Str(l["kind"]), Str(l["text"]) ?? "", Str(l["block"]), Str(l["at"]), (int)D(l["n"]), (long)D(l["seq"]), (l["before"] as JsonArray ?? new()).Select(t => Str(t)).ToArray(), B(l["own"]))).ToList();
            _logSeq = (long)D(r["seq"]);
            _logLines = lines; ShowLog();
            if (_logShown >= 0 && !Copy)
                foreach (var l in lines.Where(l => l.Seq > _logShown && l.Kind is "warning" or "error" && l.Seq > _logShown).TakeLast(ToastMax))
                {
                    var text = I18n.T(LogHead(l.Kind)) + " " + LogText(l);
                    if (_toastItems.Any(t => !t.Leaving && t.Text == text.Trim())) continue;   // it is up already
                    Bubble(text, l.Kind == "error" ? ErrText : WarnText, translated: true);
                }
            _logShown = _logSeq;
        }
        finally { _logBusy = false; }
    }

    Task ProgNote(string kind, string text) => Call("/api/program", new JsonObject { ["act"] = "note", ["kind"] = kind, ["text"] = text });

    // ------------------------------------------------------------------ objects dragged in from the Objects list
    /// <summary>Rows that can go into a block: objects, the arm's Sim cursor and a gimbal's Sim cursor.</summary>
    static bool IsProgObject(string id) => id != null && !id.StartsWith("sim_bot") && !id.StartsWith("real") && !id.EndsWith("#real");

    JsonObject _objBlock;
    JsonObject ObjectBlock(string id)
    {
        if (_objBlock != null && Str(_objBlock["ref"]) == id) return _objBlock;
        var b = ProgBlocks.New("obj"); b["ref"] = id;
        b["label"] = id.Split('@')[0] == "sim" ? "Sim Arm Cursor" : Str((_status["scene_objects"] as JsonArray ?? new()).OfType<JsonObject>().FirstOrDefault(o => Str(o["id"]) == id.Split('#')[0])?["name"]) ?? id;
        return _objBlock = b;
    }

    /// <summary>The row being dragged is over the workspace: it shows there as a block.</summary>
    bool ProgDragOver(string id, PixelPoint at)
    {
        if (!_progMode || !IsProgObject(id)) return false;
        var c = CanvasAt(at, out var p); if (c?.Locked == true) c = null;
        DragCursor(c != null ? new Cursor(StandardCursorType.DragCopy) : Cursor.Default);
        CanvasesLeave(c); c?.ExternalDrag(p, ObjectBlock(id));
        return c != null;
    }
    bool ProgDragDrop(string id, PixelPoint at)
    {
        Point p = default; var c = _progMode && IsProgObject(id) ? CanvasAt(at, out p) : null; if (c?.Locked == true) c = null;
        if (c != null) c.ExternalDrop(p, ObjectBlock(id)); else if (_progMode) CanvasesLeave();
        _objBlock = null;
        return c != null;
    }

    /// <summary>An object went into an input: the core knows whether it has the component. If not, the drop is undone.</summary>
    async Task AskObject(string id)
    {
        var c = _prog.Canvas;
        if (c.ObjectAt(id) is not var (obj, accepts, other)) return;
        var r = await Call("/api/program", new JsonObject { ["act"] = "check_obj", ["ref"] = obj, ["accepts"] = accepts, ["other"] = other });
        if (B(r["ok"])) { c.KeepObject(id); return; }
        await RefuseObject($"{Str(r["name"])}: {I18n.T(Str(r["error"]))}");
    }

    async Task RefuseObject(string why)
    {
        await _progSending; await ReloadProgram(_progVer);   // the drop was never sent
        if (why != null) await ProgNote("error", I18n.T(why));
        await PollStatus();
    }

    // ------------------------------------------------------------------ scripts and libraries
    async Task PickScript(string id, string key, string now)
    {
        var sp = FrontWindow.StorageProvider;
        var dir = now != "" && System.IO.Path.GetDirectoryName(ProgBlocks.AbsPath(now)) is string d && Directory.Exists(d) ? d : AppPaths.EnsureDir(System.IO.Path.Combine(AppPaths.UserDir, "scripts"));
        var files = await sp.OpenFilePickerAsync(new FilePickerOpenOptions
        {
            Title = "Choose a Python script", AllowMultiple = false, SuggestedStartLocation = await sp.TryGetFolderFromPathAsync(dir),
            FileTypeFilter = new[] { new FilePickerFileType("Python script") { Patterns = new[] { "*.py" } } },
        });
        if (files.FirstOrDefault()?.TryGetLocalPath() is string path) _prog.Canvas.SetFile(id, key, ProgBlocks.RelPath(path));
    }

    /// <summary>The Python scripts among the files being dragged.</summary>
    static List<string> DraggedScripts(DragEventArgs e) => !e.Data.Contains(DataFormats.Files) ? new() :
        (e.Data.GetFiles() ?? Enumerable.Empty<IStorageItem>()).Select(f => f.TryGetLocalPath()).Where(p => p != null && p.EndsWith(".py", StringComparison.OrdinalIgnoreCase)).ToList();

    /// <summary>Scripts dropped on the workspace: on a block with a script input the (first) script goes in there, anywhere else each becomes a run block.</summary>
    void SetupScriptDrop()
    {
        var c = _prog.Canvas; JsonObject[] blocks = null;
        void Leave() { blocks = null; c.ExternalLeave(); }
        bool Show(DragEventArgs e, out List<string> scripts)
        {
            e.Handled = true; e.DragEffects = DragDropEffects.None;
            var p = e.GetPosition(c); scripts = DraggedScripts(e);
            if (scripts.Count == 0 || c.Locked || p.X < c.PaletteW) { Leave(); return false; }
            e.DragEffects = DragDropEffects.Copy;
            if (c.ScriptInputAt(p) is { } input) { Leave(); c.ScriptHint = input; return true; }
            c.ScriptHint = null;
            blocks ??= scripts.Select(s => { var b = ProgBlocks.New("run_py"); b["path"] = ProgBlocks.RelPath(s); return b; }).ToArray();
            c.ExternalDrag(p, blocks);
            return true;
        }
        DragDrop.SetAllowDrop(c, true);
        c.AddHandler(DragDrop.DragEnterEvent, (_, e) => Show(e, out List<string> _));
        c.AddHandler(DragDrop.DragOverEvent, (_, e) => Show(e, out List<string> _));
        c.AddHandler(DragDrop.DragLeaveEvent, (_, _) => Leave());
        c.AddHandler(DragDrop.DropEvent, (_, e) =>
        {
            if (!Show(e, out var scripts)) return;
            _prog.Commit();
            if (c.ScriptHint is var (id, key)) c.SetFile(id, key, ProgBlocks.RelPath(scripts[0]));
            else c.ExternalDrop(e.GetPosition(c), blocks);
            Leave();
        });
    }

    Button _libsBtn, _camLibsBtn;   // in the program panel's header and in a camera's properties

    /// <summary>A book with the Python logo on its cover (the logo's outline is Simple Icons', CC0).</summary>
    static Control PyBookIcon()
    {
        static Avalonia.Controls.Shapes.Path P(string d, string fill, string line = null, double w = 0) => new() { Data = Geometry.Parse(d), Fill = fill == null ? null : Br(fill), Stroke = line == null ? null : Br(line), StrokeThickness = w, StrokeJoin = PenLineJoin.Round, StrokeLineCap = PenLineCap.Round };
        const string blue = "M11.858 0c-.978.005-1.913.088-2.736.234C6.7.662 6.26 1.558 6.26 3.21v2.182h5.725v.727H4.111c-1.664 0-3.121 1-3.577 2.903-.526 2.181-.549 3.542 0 5.82.407 1.694 1.379 2.902 3.043 2.902h1.969v-2.616c0-1.89 1.635-3.557 3.576-3.557h5.72c1.591 0 2.862-1.31 2.862-2.91v-5.45c0-1.553-1.309-2.718-2.863-2.977A18 18 0 0 0 11.858 0M8.762 1.755c.591 0 1.074.491 1.074 1.095 0 .601-.483 1.087-1.074 1.087A1.08 1.08 0 0 1 7.688 2.85c0-.604.48-1.095 1.074-1.095",
            gold = "M18.418 6.119v2.543c0 1.971-1.671 3.63-3.577 3.63H9.122c-1.566 0-2.862 1.34-2.862 2.91v5.452c0 1.551 1.349 2.464 2.862 2.91 1.813.532 3.55.628 5.72 0 1.44-.418 2.862-1.258 2.862-2.91V18.47h-5.719v-.727h8.582c1.664 0 2.284-1.16 2.862-2.903.598-1.793.573-3.518 0-5.819-.41-1.656-1.196-2.903-2.862-2.903zM15.202 19.926a1.08 1.08 0 0 1 1.074 1.088c0 .604-.48 1.094-1.074 1.094-.592 0-1.075-.49-1.075-1.094 0-.601.483-1.088 1.075-1.088";
        var logo = new Canvas { Width = 24, Height = 24, Children = { P(blue, "#5aa2e0"), P(gold, "#ffd43b") }, RenderTransformOrigin = RelativePoint.TopLeft, RenderTransform = new MatrixTransform(Matrix.CreateScale(0.42, 0.42) * Matrix.CreateTranslation(5.6, 2.1)) };
        return new Canvas
        {
            Width = 18, Height = 18, HorizontalAlignment = HorizontalAlignment.Center, VerticalAlignment = VerticalAlignment.Center,
            Children = { P("M4,0.7 L17.2,0.7 L17.2,17.3 L4,17.3 A2.2,2.2 0 0 1 1.8,15.1 L1.8,2.9 A2.2,2.2 0 0 1 4,0.7 Z", "#22303f", "#dfdfdf", 1.2), P("M1.8,15.1 A2.2,2.2 0 0 1 4,13.6 L17.2,13.6", null, "#dfdfdf", 1.1), logo },
        };
    }

    Control BuildLibsButton()
    {
        _libsBtn = MakeLibsButton(); _libsBtn.IsVisible = false;
        return _libsBtn;
    }

    Button MakeLibsButton()
    {
        var b = Btn("", "tiny"); b.FontSize = 12; ToolTip.SetShowOnDisabled(b, true);
        b.Click += async (_, _) => await InstallLibs();
        ShowLibsBusy(b, null);
        return b;
    }

    void ShowLibsBusy(Button b, string text)
    {
        b.IsEnabled = !_installing; b.Width = _installing ? double.NaN : 32; b.Padding = new Thickness(_installing ? 8 : 0, 0);
        b.Content = _installing ? I18n.T("Installing…") : PyBookIcon();
        ToolTip.SetTip(b, _installing ? text ?? _installText : "Install script libraries");
    }
    void SyncLibs() { foreach (var s in Sets) { ShowLibsBusy(s._libsBtn, _installText); if (s._camLibsBtn != null) ShowLibsBusy(s._camLibsBtn, _installText); } }

    // ------------------------------------------------------------ export as a Python program
    Button _pyExportBtn; MenuItem _pyExportMenu;
    const string PyExportTip = "Export as Python";
    const string ExportGlyph = "M7,0.5 L11,4.7 L8.2,4.7 L8.2,9.6 L5.8,9.6 L5.8,4.7 L3,4.7 Z M1,7.5 L3,7.5 L3,12 L11,12 L11,7.5 L13,7.5 L13,14 L1,14 Z";   // an arrow out of a tray
    Control BuildPyExportButton()
    {
        _pyExportBtn = Btn("", "tiny"); _pyExportBtn.IsVisible = false; _pyExportBtn.FontSize = 12;
        _pyExportBtn.Click += async (_, _) => await ExportPython();
        SyncPyExport();
        return _pyExportBtn;
    }
    void SyncPyExport(string busy = null) { ShowPyExport(busy); foreach (var s in Sets) if (s != this) s.ShowPyExport(busy); }
    void ShowPyExport(string busy)
    {
        _pyExportBtn.IsEnabled = busy == null; _pyExportBtn.Width = busy == null ? 32 : double.NaN; _pyExportBtn.Padding = new Thickness(busy == null ? 0 : 8, 0);
        _pyExportBtn.Content = busy != null ? busy : Glyph(ExportGlyph);
        ToolTip.SetTip(_pyExportBtn, PyExportTip);
    }

    async Task ExportPython()
    {
        if (_exporting) return;
        await CommitPrograms();
        if (!await Dialogs.Dialogs.Confirm(this, "Export with the robot's password?", "The exported program contains the robot's IP address, user name and password as plain text (at the top of part 2 in main.py), so that it can connect. Anyone who gets the file can read them and control the robot on the same network.\n\nOnly share it with people you trust, or clear them in main.py first.", "Export")) return;
        string title = null; await Locked(s => title = Str(s.Session["title"]));
        var f = await FrontWindow.StorageProvider.SaveFilePickerAsync(new FilePickerSaveOptions
        {
            Title = "Export as a Python program", SuggestedFileName = (title ?? "program") + ".zip", DefaultExtension = "zip",
            FileTypeChoices = new[] { new FilePickerFileType("Zip") { Patterns = new[] { "*.zip" } } },
            SuggestedStartLocation = await StorageProvider.TryGetFolderFromPathAsync(AppPaths.EnsureDir(AppPaths.ExportsDir)),
        });
        if (f?.TryGetLocalPath() is string path) await ExportPythonTo(path);
    }

    async Task ExportPythonTo(string path)
    {
        var r = await Call("/api/program", new() { ["act"] = "export_py", ["path"] = path });
        if (!B(r["ok"])) { ToastError(I18n.T("Not exported") + ": " + I18n.T(Str(r["error"]) ?? "")); await PollStatus(); return; }
        _exporting = true; JsonObject st;
        while (true)
        {
            st = await Call("/api/program", new() { ["act"] = "export_state" });
            if (!B(st["busy"])) break;
            SyncPyExport($"{I18n.T("Exporting…")} {D(st["part"]) * 100:0}%");
            await Task.Delay(200);
        }
        _exporting = false; SyncPyExport();
        r = st["result"] as JsonObject ?? new();
        if (!B(r["ok"])) { ToastError(I18n.T("Not exported") + ": " + Str(r["error"])); return; }
        foreach (var n in (r["notes"] as JsonArray ?? new())) Toast(I18n.T(Str(n)), true);
        Toast(I18n.T("Exported") + ": " + System.IO.Path.GetFileName(path) + ". " + I18n.T(B(r["python"]) ? "Unpack it and start run.bat" : "Unpack it and start run.bat: it installs the Python libraries the first time"));
    }

    async Task InstallLibs()
    {
        if (_installing) return;
        var files = await FrontWindow.StorageProvider.OpenFilePickerAsync(new FilePickerOpenOptions
        {
            Title = "Choose a requirements.txt", AllowMultiple = false,
            FileTypeFilter = new[] { new FilePickerFileType("Python requirements (.txt)") { Patterns = new[] { "*.txt" } } },
        });
        if (files.FirstOrDefault()?.TryGetLocalPath() is not string path) return;
        await InstallLibsFrom(path);
    }

    async Task InstallLibsFrom(string path)
    {
        if (!B((await Call("/api/py_libs", new JsonObject { ["path"] = path }))["ok"])) { Toast(I18n.T("Libraries are being installed already"), true); return; }
        _installing = true; _installText = ""; SyncLibs(); JsonObject st;
        while (true)
        {
            st = await Get("/api/py_libs");
            if (!B(st["busy"])) break;
            if (Str(st["text"]) is string t && t != _installText) { _installText = t; SyncLibs(); }
            await Task.Delay(300);
        }
        _installing = false; SyncLibs();
        await Locked(s => s.RetryCameras());   // a camera script that lacked a library starts again
        await ShowLibs(st["result"] as JsonObject ?? new());
    }

    /// <summary>What was installed and what wasn't, library by library.</summary>
    async Task ShowLibs(JsonObject r)
    {
        var items = (r["items"] as JsonArray ?? new()).OfType<JsonObject>().ToList(); int bad = items.Count(i => !B(i["ok"]));
        var list = new StackPanel { Spacing = 5 };
        foreach (var i in items.OrderBy(i => B(i["ok"])))
        {
            bool ok = B(i["ok"]);
            var t = new TextBlock { TextWrapping = TextWrapping.Wrap, FontSize = 12.5, MaxWidth = 480, Foreground = Br(ok ? "#d8d8d8" : "#ff6b6b") };
            t.Classes.Add("noi18n");
            t.Inlines.Add(new Run(ok ? "✓  " : "✗  ") { Foreground = ok ? Br("#5fb984") : ErrText, FontWeight = FontWeight.Bold });
            t.Inlines.Add(new Run(Str(i["name"])) { FontWeight = FontWeight.SemiBold });
            t.Inlines.Add(new Run("   " + I18n.T(Str(i["note"]))) { Foreground = Br(ok ? "#a8a8a8" : "#ff9a9a") });
            list.Children.Add(t);
        }
        if (Str(r["error"]) is string e) list.Children.Add(new TextBlock { Text = I18n.T(e), Foreground = ErrText, TextWrapping = TextWrapping.Wrap, MaxWidth = 480 });
        var body = new StackPanel { Spacing = 10, Children = { new ScrollViewer { Content = list, MaxHeight = 360, MinWidth = 380 } } };
        var foot = new TextBlock { Text = (Str(r["made"]) != null ? I18n.T("A Python environment was made for the app") + ": " : I18n.T("Installed into") + " ") + (Str(r["made"]) ?? Str(r["python"])), FontSize = 11, Foreground = Br("#969696"), TextWrapping = TextWrapping.Wrap, MaxWidth = 480 };
        foot.Classes.Add("noi18n"); body.Children.Add(foot);
        await Dialogs.Dialogs.Card(Str(r["error"]) != null ? "Nothing was installed" : bad == 0 ? "All libraries are installed" : $"{bad} of {items.Count} libraries failed", body, ("OK", "play", true)).ShowDialog<object>(FrontWindow);
    }
}
