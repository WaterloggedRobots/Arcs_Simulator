using System.Text.Json.Nodes;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Input;
using Avalonia.Media;
using Avalonia.Platform.Storage;
using ArcsSim.Blocks;
using ArcsSim.Desktop.Controls;
using static ArcsSim.Desktop.Backend;

namespace ArcsSim.Desktop;

/// <summary>Program mode in the window: the &lt;/&gt; / clock button on the timeline's header, the block workspace in the
/// timeline's place, and Simulate / Run on robot for the program (Sim.Program.cs, Sim.ProgramRun.cs).</summary>
public sealed partial class MainWindow
{
    readonly ProgramPanel _prog = new() { IsVisible = false };
    Button _modeBtn; TextBlock _tlTitle; Control _tlBody; List<Control> _tlTools;
    bool _progMode; int _progVer = -1, _progSends; bool _progRunning, _phonePlays;

    /// <summary>Outline clock (in program mode: back to the timeline).</summary>
    static Control ClockIcon() => new Avalonia.Controls.Shapes.Path
    {
        Data = Geometry.Parse("M7,1 A6,6 0 1 1 6.99,1 Z M7,3.6 L7,7 L9.6,8.6"), Stroke = Br("#dfdfdf"), StrokeThickness = 1.3, StrokeLineCap = PenLineCap.Round,
        Width = 14, Height = 14, Stretch = Stretch.None, HorizontalAlignment = Avalonia.Layout.HorizontalAlignment.Center, VerticalAlignment = Avalonia.Layout.VerticalAlignment.Center,
    };
    static Control CodeIcon() => new Avalonia.Controls.Shapes.Path
    {
        Data = Geometry.Parse("M4.5,3 L1,7 L4.5,11 M12.5,3 L16,7 L12.5,11 M9.8,1.8 L7.2,12.2"), Stroke = Br("#dfdfdf"), StrokeThickness = 1.4, StrokeLineCap = PenLineCap.Round, StrokeJoin = PenLineJoin.Round,
        Width = 17, Height = 14, Stretch = Stretch.None, HorizontalAlignment = Avalonia.Layout.HorizontalAlignment.Center, VerticalAlignment = Avalonia.Layout.VerticalAlignment.Center,
    };

    Button BuildModeButton()
    {
        _modeBtn = Btn("", "tiny"); _modeBtn.Width = 32;
        SyncModeButton();
        _modeBtn.Click += async (_, _) => await SwapMode();
        var c = _prog.Canvas;
        c.Changed += () => _ = SendProgram();
        c.SelectionChanged += id => _ = HighlightBlock(id);
        c.ArmQ = real => { lock (S.Lock) return S.ProgArmQ(real); };
        c.NoRobot += () => ToastError(I18n.T("Robot not connected"));
        c.Refreshed += id => { if (c.Selected == id) _ = HighlightBlock(id); };
        c.AskRead += id => Avalonia.Threading.Dispatcher.UIThread.Post(() => _ = AskReadPose(id));
        c.AskObject += id => _ = AskObject(id);
        c.ObjectRefused += why => _ = RefuseObject(why);
        c.PickFile += (id, key, now) => _ = PickScript(id, key, now);
        c.PathTip = (pid, name) => new PathPreviewView(pid, name);
        c.AltWheel += () => _altWheel = true;
        return _modeBtn;
    }

    /// <summary>Read pose went straight into an input: meant, or the sim cursor's pose instead? Cancel undoes the drop.</summary>
    async Task AskReadPose(string id)
    {
        var pick = await Dialogs.Dialogs.Choose(this, "Use read pose here?",
            "Read pose is only read when this block runs in the program: it gives the pose the arm has at that moment.\n\nDid you mean the sim cursor's pose?",
            ("Cancel", "cancel"), ("Keep read pose", "keep"), ("Use sim cursor pose", "sim"));
        if (pick == "keep") _prog.Canvas.KeepRead(id);
        else if (pick == "sim") _prog.Canvas.KeepRead(id, true);
        else { await _progSending; await ReloadProgram(_progVer); }   // the drop was never sent
    }

    /// <summary>The button shows the mode it goes to: blue code brackets for the program, an orange clock for the timeline.</summary>
    void SyncModeButton()
    {
        _modeBtn.Content = _progMode ? ClockIcon() : CodeIcon();
        _modeBtn.Classes.Set("sim", !_progMode); _modeBtn.Classes.Set("real", _progMode);
        ToolTip.SetTip(_modeBtn, _progMode ? "Back to the timeline" : "Program mode");
    }

    async Task SwapMode()
    {
        await CommitPrograms();
        string to = _progMode ? "timeline" : "program";
        var r = await Call("/api/program", new JsonObject { ["act"] = "mode", ["mode"] = to });
        if (!B(r["ok"])) SetNote(Str(r["error"]) ?? "Can't switch now");
        _sceneDirty = true; await PollStatus();
    }

    /// <summary>The status poll: which mode the panel is in, the blocks when they changed elsewhere (undo, open), results and the running block.</summary>
    void SyncProgram(JsonObject p)
    {
        if (p == null) return;
        bool on = Str(p["mode"]) == "program";
        if (on != _progMode)
        {
            _progMode = on;
            _progBody.IsVisible = _libsBtn.IsVisible = _pyExportBtn.IsVisible = _pyExportMenu.IsVisible = on; _tlBody.IsVisible = !on; _progKeys = on;
            _bakeBox.IsVisible = !on; _playLog.IsVisible = on;
            foreach (var c in _tlTools) c.IsVisible = !on;
            _tlTitle.Text = on ? "Program" : "Timeline";
            _logShown = -1;   // only what is said from now on gets a bubble
            SyncModeButton();
            SyncPopNote(); SyncFloat();
            SyncAddTips();
            _exportMenu.Header = on ? "Export workspace (.json)" : "Export path (.json)";
            _importMenu.Header = on ? "Import workspace (.json)…" : "Import path (.json)…";
            _repeat.IsEnabled = _infBtn.IsEnabled = _delay.IsEnabled = _previewChk.IsEnabled = !on;
        }
        int ver = (int)D(p["version"]);
        if (!on) { _progVer = ver; _progRunning = _phonePlays = false; _prog.Canvas.ListNote = null; return; }
        var cv = _prog.Canvas;
        if (ver > _progVer && _progSends == 0) _ = ReloadProgram(ver);
        var run = p["run"] as JsonObject ?? new();
        _progRunning = B(run["active"]);
        cv.Locked = _progRunning;
        cv.ListNote = !_progRunning || B(run["single"]) ? null : B(run["paused"]) ? "Program is Paused" : "Program is Playing";
        var res = (p["results"] as JsonObject ?? new()).ToDictionary(kv => kv.Key, kv => (Str(kv.Value["text"]) ?? "", B(kv.Value["err"])));
        var names = (_status["sim_poses"] as JsonArray ?? new()).OfType<JsonObject>().ToDictionary(x => Str(x["id"]) ?? "", x => Str(x["name"]));
        foreach (var x in (_status["saved_paths"] as JsonArray ?? new()).OfType<JsonObject>()) names[Str(x["id"]) ?? ""] = Str(x["name"]);
        var rb = (run["also"] as JsonArray ?? new()).Select(x => Str(x)).Append(Str(run["block"])).Where(x => x != null).ToHashSet(); string eb = Str(run["error_block"]);
        var kept = (p["kept"] as JsonObject ?? new()).ToDictionary(kv => kv.Key, kv => ((JsonArray)kv.Value).Select(v => D(v)).ToArray());
        var objs = (_status["scene_objects"] as JsonArray ?? new()).OfType<JsonObject>().ToDictionary(x => Str(x["id"]) ?? "", x => Str(x["name"]));
        _progAtStart = B(p["at_start"]);
        SyncRunButtons(run, B(p["empty"]), (int)D(p["scripts"]), _phonePlays = B(p["timeline_playing"]));
        SyncLog((long)D(p["log_seq"]));
        bool same = cv.Lang == I18n.Lang && cv.RunBlocks.SetEquals(rb) && cv.ErrBlock == eb && Same(cv.Results, res) && cv.Kept.Count == kept.Count && kept.All(k => cv.Kept.TryGetValue(k.Key, out var o) && o.SequenceEqual(k.Value)) && cv.SavedNames.Count == names.Count && names.All(kv => cv.SavedNames.GetValueOrDefault(kv.Key) == kv.Value)
            && cv.ObjectNames.Count == objs.Count && objs.All(kv => cv.ObjectNames.GetValueOrDefault(kv.Key) == kv.Value);
        if (!same) { cv.Results = res; cv.Kept = kept; cv.SavedNames = names; cv.ObjectNames = objs; cv.RunBlocks = rb; cv.ErrBlock = eb; cv.Rebuild(); }
    }
    static bool Same(Dictionary<string, (string, bool)> a, Dictionary<string, (string, bool)> b) => a.Count == b.Count && b.All(kv => a.TryGetValue(kv.Key, out var v) && v == kv.Value);

    async Task ReloadProgram(int ver)
    {
        bool first = _progVer < 0 || _prog.Canvas.Doc == null || ProgBlocks.IsEmpty(_prog.Canvas.Doc);
        _progVer = ver; _prog.Commit();
        var r = await Get("/api/program");
        if (r?["program"] is JsonObject d) { _prog.Canvas.Load((JsonObject)d.DeepClone(), first); _progVer = Math.Max(_progVer, (int)D(r["version"])); }
    }

    /// <summary>Every edit goes to the core at once (one undo step each), in order.</summary>
    Task _progSending = Task.CompletedTask;
    async Task SendProgram()
    {
        var doc = (JsonObject)_prog.Canvas.Doc.DeepClone(); var prev = _progSending; var mine = new TaskCompletionSource();
        _progSending = mine.Task; _progSends++;
        try
        {
            await prev;
            var r = await Call("/api/program", new JsonObject { ["act"] = "set", ["program"] = doc });
            if (B(r["ok"])) _progVer = Math.Max(_progVer, (int)D(r["version"]));
            else SetNote(Str(r["error"]) ?? "");
        }
        finally { _progSends--; mine.SetResult(); }
        await PollStatus();
    }

    async Task HighlightBlock(string id)
    {
        await _progSending;
        if (_progRunning) return;
        await Call("/api/program", new JsonObject { ["act"] = "highlight", ["id"] = id });
        await PollStatus();
    }

    async Task RunProgram(bool real)
    {
        await CommitPrograms();
        await Call("/api/program", new JsonObject { ["act"] = "run", ["real"] = real });   // why it didn't start comes through the log
        await PollStatus();
    }

    /// <summary>Import (.json): a workspace in program mode, a path in timeline mode.</summary>
    async Task FileImport()
    {
        await CommitPrograms();
        bool ws = _progMode;
        var files = await StorageProvider.OpenFilePickerAsync(new FilePickerOpenOptions
        {
            Title = ws ? "Import workspace" : "Import path", AllowMultiple = false,
            FileTypeFilter = new[] { new FilePickerFileType(ws ? "Block workspace (.json)" : "Path (.json)") { Patterns = new[] { "*.json" } } },
        });
        if (files.FirstOrDefault()?.TryGetLocalPath() is not string path) return;
        bool empty = ws ? ProgBlocks.IsEmpty(_prog.Canvas.Doc) : (_status["keyframes"] as JsonArray ?? new()).Count == 0 && (_status["scene_objects"] as JsonArray ?? new()).Count == 0;
        if (!empty && !await Dialogs.Dialogs.Confirm(this, ws ? "Import workspace?" : "Import path?", ws ? "It takes the place of the blocks in the workspace." : "It takes the place of the open path and objects.", "Import")) return;
        var r = await Call("/api/file/import", new JsonObject { ["path"] = path });
        if (!B(r["ok"])) await Dialogs.Dialogs.Info(this, "Import", Str(r["error"]) ?? "Import failed");
        _sceneDirty = true; await PollStatus();
    }

    // ------------------------------------------------------------------ saved points dragged in from Bookmarks
    (string id, Point at)? _posePress;

    JsonObject SavedBlock(string id)
    {
        if ((_status["sim_poses"] as JsonArray ?? new()).OfType<JsonObject>().FirstOrDefault(p => Str(p["id"]) == id) is not JsonObject p) return null;
        if (id == "real") return ProgBlocks.New("real_pose");   // reads the arm as it is dropped
        var b = ProgBlocks.New("saved");
        b["ref"] = id; b["label"] = Str(p["name"]) ?? id; b["q"] = p["q"]?.DeepClone();
        return b;
    }

    void AttachPoseDrag(Control row, string id) =>
        row.AddHandler(PointerPressedEvent, (_, e) => { if (_progMode && !(_pointReal && e.Source is Visual v && Avalonia.VisualTree.VisualExtensions.FindAncestorOfType<Button>(v, true) != null) && e.GetCurrentPoint(row).Properties.IsLeftButtonPressed) _posePress = (id, e.GetPosition(_bodies["lists"])); }, Avalonia.Interactivity.RoutingStrategies.Tunnel);

    /// <summary>The program panel's workspace at this screen point.</summary>
    Controls.ProgramCanvas CanvasAt(PixelPoint at, out Point p)
    {
        p = default;
        foreach (var s in Sets) if (Over(s._prog.Canvas, at, out p)) return s._prog.Canvas;
        return null;
    }
    void CanvasesLeave(Controls.ProgramCanvas but = null) { foreach (var s in Sets) if (s._prog.Canvas != but) s._prog.Canvas.ExternalLeave(); }

    /// <summary>The panel follows the pointer itself: the workspace may be in the popped-out window, which system drag and drop
    /// between two windows doesn't reach everywhere.</summary>
    void SetupPoseDrag()
    {
        JsonObject block = null;
        TrackRowDrag(() => _posePress, () => _posePress = null, id => block = SavedBlock(id),
            (id, at) =>
            {
                if (block == null) return false;
                Point p = default; var c = _progMode ? CanvasAt(at, out p) : null; if (c?.Locked == true) c = null;
                CanvasesLeave(c); c?.ExternalDrag(p, block); return c != null;
            },
            (id, at) => { Point p = default; var c = block != null && _progMode ? CanvasAt(at, out p) : null; if (c != null) c.ExternalDrop(p, block); else CanvasesLeave(); },
            () => CanvasesLeave());
    }

    // ------------------------------------------------------------------ saved paths dragged in from Bookmarks
    JsonObject _pathBlock; bool _pathInput; string _pathBlockId;
    /// <summary>A saved path over the workspace: over an empty path input it is just the path, anywhere else a whole move path block.</summary>
    bool PathDragOver(string id, PixelPoint at)
    {
        var c = CanvasAt(at, out var p); if (c?.Locked == true) c = null;
        CanvasesLeave(c); if (c == null) return false;
        bool input = c.PathInputAt(p);
        if (_pathBlock == null || _pathInput != input || _pathBlockId != id)
        {
            c.ExternalLeave();
            var b = ProgBlocks.New("path"); b["ref"] = id;
            b["label"] = Str((_status["saved_paths"] as JsonArray ?? new()).OfType<JsonObject>().FirstOrDefault(x => Str(x["id"]) == id)?["name"]) ?? id;
            if (!input) { var m = ProgBlocks.New("move_path"); m["in"]["p"]["b"] = b; b = m; }
            (_pathBlock, _pathInput, _pathBlockId) = (b, input, id);
        }
        c.ExternalDrag(p, _pathBlock);
        return true;
    }
    void PathDragDrop(string id, PixelPoint at) { if (PathDragOver(id, at) && CanvasAt(at, out var p) is { } c) c.ExternalDrop(p, _pathBlock); PathDragEnd(); }
    void PathDragEnd() { CanvasesLeave(); _pathBlock = null; }

    /// <summary>Is this screen point over a control (in whichever window it is)?</summary>
    static bool Over(Control c, PixelPoint at, out Point p)
    {
        p = default;
        if (!c.IsEffectivelyVisible || TopLevel.GetTopLevel(c) == null) return false;
        p = c.PointToClient(at);
        return new Rect(c.Bounds.Size).Contains(p);
    }

    /// <summary>Drag a side panel row somewhere: starts once the pressed pointer moves 8 px, `over` says whether it can be dropped there.</summary>
    void TrackRowDrag(Func<(string id, Point at)?> press, Action clear, Action<string> start, Func<string, PixelPoint, bool> over, Action<string, PixelPoint> drop, Action cancel)
    {
        bool on = false; string id = null; var box = _bodies["lists"];
        void End() { on = false; DragCursor(Cursor.Default); clear(); }
        box.AddHandler(PointerMovedEvent, (_, e) =>
        {
            if (press() is not var (rid, d)) return;
            var p = e.GetPosition(box);
            if (!on)
            {
                if (!e.GetCurrentPoint(box).Properties.IsLeftButtonPressed) { clear(); return; }
                if (Math.Abs(p.X - d.X) + Math.Abs(p.Y - d.Y) < 8) return;
                on = true; id = rid; start(id); e.Pointer.Capture(box);
            }
            DragCursor(new Cursor(over(id, box.PointToScreen(p)) ? StandardCursorType.DragCopy : StandardCursorType.No));
            e.Handled = true;
        }, Avalonia.Interactivity.RoutingStrategies.Tunnel | Avalonia.Interactivity.RoutingStrategies.Bubble, handledEventsToo: true);
        box.AddHandler(PointerReleasedEvent, (_, e) =>
        {
            if (!on) { clear(); return; }
            var at = box.PointToScreen(e.GetPosition(box)); End(); e.Pointer.Capture(null); e.Handled = true;
            drop(id, at);
        }, Avalonia.Interactivity.RoutingStrategies.Tunnel | Avalonia.Interactivity.RoutingStrategies.Bubble, handledEventsToo: true);
        box.AddHandler(PointerCaptureLostEvent, (_, e) => { if (on && e.Source == box) { End(); cancel(); } }, handledEventsToo: true);
    }
}
