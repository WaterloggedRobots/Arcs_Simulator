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
    StackPanel _runBtns; Button _playBtn, _backBtn, _stepBtn, _progStop, _estopBtn; string _playSig;

    static Control Glyph(string path, string fill = "#f0f0f3", double w = 14, double h = 14) => new Avalonia.Controls.Shapes.Path
    { Data = Geometry.Parse(path), Fill = Br(fill), Width = w, Height = h, Stretch = Stretch.None, HorizontalAlignment = HorizontalAlignment.Center, VerticalAlignment = VerticalAlignment.Center };

    /// <summary>White triangle with an exclamation mark, for the red button.</summary>
    static Control AlarmIcon() => new Avalonia.Controls.Shapes.Path
    {
        Data = Geometry.Parse("M9,1.5 L17,15.5 L1,15.5 Z M9,6 L9,10.8 M9,13 L9,13.2"), Stroke = Brushes.White, StrokeThickness = 1.8, StrokeLineCap = PenLineCap.Round, StrokeJoin = PenLineJoin.Round,
        Width = 18, Height = 17, Stretch = Stretch.None, HorizontalAlignment = HorizontalAlignment.Center, VerticalAlignment = VerticalAlignment.Center,
    };

    Control BuildRunButtons()
    {
        Button Make(Control icon, string tip, Func<Task> act, string cls = "tiny")
        {
            var b = Btn("", cls); b.Width = 34; b.Content = icon; ToolTip.SetTip(b, tip); ToolTip.SetShowOnDisabled(b, true); b.Focusable = false;
            b.Click += async (_, _) => await act();
            return b;
        }
        async Task Act(JsonObject body) { _prog.Commit(); await _progSending; var r = await Call("/api/program", body); if (Str(r["error"]) is string e && Str(body["act"]) == "step" && D(body["dir"]) < 0) SetNote(e); await PollStatus(); }
        _backBtn = Make(Glyph("M3,2 L5,2 L5,12 L3,12 Z M12,2 L12,12 L6,7 Z"), "Step back: undo the last block, the arm goes back to where it was", () => Act(new() { ["act"] = "step", ["dir"] = -1 }));
        _playBtn = Make(null, "", () => _progRunning ? Act(new() { ["act"] = "pause" }) : RunProgram(false));
        _stepBtn = Make(Glyph("M9,2 L11,2 L11,12 L9,12 Z M2,2 L8,7 L2,12 Z"), "Step forward: run one block, then pause", () => Act(new() { ["act"] = "step", ["dir"] = 1 }));
        _progStop = Make(Glyph("M3,3 L11,3 L11,11 L3,11 Z"), "Stop the program and go back to its beginning", () => Act(new() { ["act"] = "stop" }));
        _estopBtn = Make(AlarmIcon(), "Emergency stop: stops the program, stops the arm at once and powers it off. It works over the network, so it doesn't replace the red button on the teach pendant", EmergencyStop, "tiny estop");
        _estopBtn.Width = 40; _estopBtn.Margin = new Thickness(12, 0, 0, 0);
        _runBtns = new StackPanel { Orientation = Orientation.Horizontal, Spacing = 5, IsVisible = false, HorizontalAlignment = HorizontalAlignment.Center, Children = { _backBtn, _playBtn, _stepBtn, _progStop, _estopBtn } };
        DockPanel.SetDock(_runBtns, Dock.Right); _runBtns.Margin = new Thickness(0, 0, 24, 0);
        return _runBtns;
    }

    void SyncRunButtons(JsonObject run, bool empty, int scripts)
    {
        bool active = B(run["active"]), paused = B(run["paused"]);
        var sig = !active ? "play" : paused ? "resume" : "pause";
        if (sig != _playSig)
        {
            _playSig = sig;
            _playBtn.Content = Glyph(sig == "pause" ? "M3,2 L6,2 L6,12 L3,12 Z M8.5,2 L11.5,2 L11.5,12 L8.5,12 Z" : "M3.5,1.5 L12,7 L3.5,12.5 Z");
            ToolTip.SetTip(_playBtn, sig switch { "play" => "Run the program on the sim arm", "resume" => "Resume the program", _ => "Pause the program" });
        }
        _playBtn.Classes.Set("sim", !active || paused);
        _playBtn.IsEnabled = active || !empty;
        _stepBtn.IsEnabled = active || !empty; _backBtn.IsEnabled = active && D(run["steps"]) > 0;
        _progStop.IsEnabled = active || scripts > 0;
    }

    /// <summary>Straight to the core, not behind anything that waits for the state lock.</summary>
    async Task EmergencyStop() { await Task.Run(() => S.EmergencyStop()); await PollStatus(); }

    // ------------------------------------------------------------------ the log
    sealed record LogLine(string Kind, string Text, string Block, string At, int N, long Seq);
    Grid _progBody; ListBox _log; long _logSeq = -1, _logShown = -1; bool _logBusy, _progKeys; static bool _logTime = true;

    Control BuildProgramBody()
    {
        _log = new ListBox
        {
            Background = Br("#17181c"), BorderThickness = default, Padding = new Thickness(0, 4), ItemTemplate = new FuncDataTemplate<LogLine>((l, _) => l == null ? null : LogRow(l)),
        };
        _log.Classes.Add("log");
        _log.SelectionChanged += (_, _) => { if (_log.SelectedItem is LogLine { Block: string id }) _prog.Canvas.Reveal(id); };
        _log.AddHandler(KeyDownEvent, (_, e) => { if (e.Key == Key.C && e.KeyModifiers == KeyModifiers.Control) { CopyLog(); e.Handled = true; } }, RoutingStrategies.Tunnel);
        var copy = new MenuItem { Header = "Copy" }; copy.Click += (_, _) => CopyLog();
        var all = new MenuItem { Header = "Copy all" }; all.Click += (_, _) => CopyLog(true);
        _log.ContextMenu = new ContextMenu { ItemsSource = new[] { copy, all } };
        var clear = Btn("Clear", "tiny"); clear.Width = double.NaN; clear.Padding = new Thickness(8, 0); clear.Height = 22; clear.FontSize = 11;
        clear.Click += async (_, _) => { await Call("/api/program", new JsonObject { ["act"] = "log_clear" }); await PollStatus(); };
        _logTime = Settings.Load()["log_time"] is not JsonNode lt || B(lt);
        var time = Btn("Timestamp", "tiny"); time.Width = double.NaN; time.Padding = new Thickness(8, 0); time.Height = 22; time.FontSize = 11; time.Margin = new Thickness(0, 0, 4, 0);
        void SyncTime() { time.Classes.Set("sim", _logTime); ToolTip.SetTip(time, _logTime ? "Hide timestamps" : "Show timestamps"); }
        SyncTime();
        time.Click += (_, _) =>
        {
            _logTime = !_logTime; SyncTime(); Settings.Save(new JsonObject { ["log_time"] = _logTime });
            if (_log.ItemsSource is IEnumerable<LogLine> now) _log.ItemsSource = now.ToList();   // every row again
        };
        var head = new Border { Background = PanelB, BorderBrush = LineB, BorderThickness = new Thickness(0, 0, 0, 1), Padding = new Thickness(10, 4, 6, 4), Child = new DockPanel { Children = { DockRight(clear), DockRight(time), T("Log", 12) } } };
        DockPanel.SetDock(head, Dock.Top);
        var side = new DockPanel { Children = { head, _log } };
        var split = new GridSplitter { Width = 5, Background = Br("#111216"), ResizeDirection = GridResizeDirection.Columns, HorizontalAlignment = HorizontalAlignment.Stretch };
        _progBody = new Grid { IsVisible = false, ColumnDefinitions = new ColumnDefinitions { new ColumnDefinition(1, GridUnitType.Star) { MinWidth = 420 }, new ColumnDefinition(5, GridUnitType.Pixel), new ColumnDefinition(280, GridUnitType.Pixel) { MinWidth = 120 } } };
        _prog.IsVisible = true;
        Grid.SetColumn(split, 1); Grid.SetColumn(side, 2);
        _progBody.Children.Add(_prog); _progBody.Children.Add(split); _progBody.Children.Add(side);
        // copy, cut, paste and delete go to the blocks unless the last click was outside the panel (an object, the 3D view)
        AddHandler(PointerPressedEvent, (_, e) => _progKeys = e.Source is Visual v && (v == _progBody || Avalonia.VisualTree.VisualExtensions.GetVisualAncestors(v).Contains(_progBody)), RoutingStrategies.Tunnel, handledEventsToo: true);
        _progBody.AddHandler(PointerPressedEvent, (_, _) => _progKeys = true, RoutingStrategies.Tunnel, handledEventsToo: true);   // in its own window
        return _progBody;
    }

    static string LogHead(string kind) => kind switch { "warning" => "Warning:", "error" => "Error:", "print" => "Log:", "script" => "Script:", _ => "" };
    static string LogText(LogLine l) => l.Kind is "print" or "script" ? l.Text : I18n.T(l.Text);

    static Control LogRow(LogLine l)
    {
        var colour = l.Kind switch { "warning" => WarnText, "error" => ErrText, "print" => Br("#eceaf0"), "script" => Br("#a9c4dc"), _ => Br("#83848f") };
        var t = new TextBlock { TextWrapping = TextWrapping.Wrap, FontSize = 12, Foreground = colour, Margin = new Thickness(10, 1, 8, 1) };
        t.Classes.Add("noi18n");
        if (_logTime) t.Inlines.Add(new Run(l.At + " -> ") { Foreground = Br("#5d5e68"), FontSize = 10 });
        if (LogHead(l.Kind) is { Length: > 0 } h) t.Inlines.Add(new Run(I18n.T(h) + " ") { FontWeight = FontWeight.SemiBold });
        t.Inlines.Add(new Run(LogText(l)));
        if (l.N > 1) t.Inlines.Add(new Run($"  ×{l.N}") { Foreground = Br("#83848f"), FontSize = 11 });
        return t;
    }

    void CopyLog(bool all = false)
    {
        var lines = all ? (_log.ItemsSource as IEnumerable<LogLine>)?.ToList() : _log.SelectedItem is LogLine one ? new() { one } : null;
        if (lines?.Count > 0) _ = GetTopLevel(_log)?.Clipboard?.SetTextAsync(string.Join("\n", lines.Select(l => $"{(_logTime ? l.At + " -> " : "")}{I18n.T(LogHead(l.Kind))} {LogText(l)}{(l.N > 1 ? $"  ×{l.N}" : "")}")));
    }

    /// <summary>New lines since the last poll: into the panel, warnings and errors as bubbles too.</summary>
    async void SyncLog(long seq)
    {
        if (seq == _logSeq || _logBusy) return;
        _logBusy = true;
        try
        {
            var r = await Call("/api/program", new JsonObject { ["act"] = "log" });
            var lines = (r["lines"] as JsonArray ?? new()).OfType<JsonObject>().Select(l => new LogLine(Str(l["kind"]), Str(l["text"]) ?? "", Str(l["block"]), Str(l["at"]), (int)D(l["n"]), (long)D(l["seq"]))).ToList();
            _logSeq = (long)D(r["seq"]);
            var sv = Avalonia.VisualTree.VisualExtensions.GetVisualDescendants(_log).OfType<ScrollViewer>().FirstOrDefault();
            bool end = sv == null || sv.Offset.Y >= sv.Extent.Height - sv.Viewport.Height - 30;   // scrolled up to read: stay there
            _log.ItemsSource = lines;
            if (end && lines.Count > 0) Avalonia.Threading.Dispatcher.UIThread.Post(() => _log.ScrollIntoView(lines.Count - 1), Avalonia.Threading.DispatcherPriority.Background);
            if (_logShown >= 0)
                foreach (var l in lines.Where(l => l.Seq > _logShown && l.Kind is "warning" or "error" && l.Seq > _logShown).TakeLast(ToastMax))
                {
                    var text = I18n.T(LogHead(l.Kind)) + " " + LogText(l);
                    if (_toastItems.Any(t => !t.Leaving && t.Text == text.Trim())) continue;   // it is up already
                    if (l.Kind == "error") ToastError(text); else Toast(text, true);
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
        var c = _prog.Canvas;
        if (!_progMode || !IsProgObject(id)) return false;
        bool over = !c.Locked && Over(c, at, out _);
        Cursor = over ? new Cursor(StandardCursorType.DragCopy) : Cursor.Default;
        if (over) { Over(c, at, out var p); c.ExternalDrag(p, ObjectBlock(id)); } else c.ExternalLeave();
        return over;
    }
    bool ProgDragDrop(string id, PixelPoint at)
    {
        var c = _prog.Canvas; bool over = _progMode && IsProgObject(id) && !c.Locked && Over(c, at, out _);
        if (over) { Over(c, at, out var p); c.ExternalDrop(p, ObjectBlock(id)); } else if (_progMode) c.ExternalLeave();
        _objBlock = null;
        return over;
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

    Button _libsBtn; bool _installing;
    Control BuildLibsButton()
    {
        _libsBtn = Btn("Python libraries…", "tiny"); _libsBtn.Width = double.NaN; _libsBtn.Padding = new Thickness(8, 0); _libsBtn.IsVisible = false; _libsBtn.FontSize = 12;
        ToolTip.SetTip(_libsBtn, "Install the libraries your scripts need: choose a requirements.txt");
        _libsBtn.Click += async (_, _) => await InstallLibs();
        return _libsBtn;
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
        _installing = true; _libsBtn.IsEnabled = false; JsonObject st;
        while (true)
        {
            st = await Get("/api/py_libs");
            if (!B(st["busy"])) break;
            _libsBtn.Content = I18n.T("Installing…"); ToolTip.SetTip(_libsBtn, Str(st["text"])); ToolTip.SetShowOnDisabled(_libsBtn, true);
            await Task.Delay(300);
        }
        _installing = false; _libsBtn.IsEnabled = true; _libsBtn.Content = "Python libraries…";
        ToolTip.SetTip(_libsBtn, "Install the libraries your scripts need: choose a requirements.txt");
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
            var t = new TextBlock { TextWrapping = TextWrapping.Wrap, FontSize = 12.5, MaxWidth = 480, Foreground = Br(ok ? "#dfe0e6" : "#ff6b6b") };
            t.Classes.Add("noi18n");
            t.Inlines.Add(new Run(ok ? "✓  " : "✗  ") { Foreground = ok ? Br("#6ee08a") : ErrText, FontWeight = FontWeight.Bold });
            t.Inlines.Add(new Run(Str(i["name"])) { FontWeight = FontWeight.SemiBold });
            t.Inlines.Add(new Run("   " + I18n.T(Str(i["note"]))) { Foreground = Br(ok ? "#9a9ba6" : "#ff9a9a") });
            list.Children.Add(t);
        }
        if (Str(r["error"]) is string e) list.Children.Add(new TextBlock { Text = I18n.T(e), Foreground = ErrText, TextWrapping = TextWrapping.Wrap, MaxWidth = 480 });
        var body = new StackPanel { Spacing = 10, Children = { new ScrollViewer { Content = list, MaxHeight = 360, MinWidth = 380 } } };
        var foot = new TextBlock { Text = (Str(r["made"]) != null ? I18n.T("A Python environment was made for the app") + ": " : I18n.T("Installed into") + " ") + (Str(r["made"]) ?? Str(r["python"])), FontSize = 11, Foreground = Br("#83848f"), TextWrapping = TextWrapping.Wrap, MaxWidth = 480 };
        foot.Classes.Add("noi18n"); body.Children.Add(foot);
        await Dialogs.Dialogs.Card(Str(r["error"]) != null ? "Nothing was installed" : bad == 0 ? "All libraries are installed" : $"{bad} of {items.Count} libraries failed", body, ("OK", "play", true)).ShowDialog<object>(FrontWindow);
    }
}
