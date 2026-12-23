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
    bool _progMode; int _progVer = -1, _progSends, _progRunSeq = -1; bool _progRunning;

    /// <summary>Outline clock (in program mode: back to the timeline).</summary>
    static Control ClockIcon() => new Avalonia.Controls.Shapes.Path
    {
        Data = Geometry.Parse("M7,1 A6,6 0 1 1 6.99,1 Z M7,3.6 L7,7 L9.6,8.6"), Stroke = Br("#e8e8ea"), StrokeThickness = 1.3, StrokeLineCap = PenLineCap.Round,
        Width = 14, Height = 14, Stretch = Stretch.None, HorizontalAlignment = Avalonia.Layout.HorizontalAlignment.Center, VerticalAlignment = Avalonia.Layout.VerticalAlignment.Center,
    };
    static Control CodeIcon() => new Avalonia.Controls.Shapes.Path
    {
        Data = Geometry.Parse("M4.5,3 L1,7 L4.5,11 M12.5,3 L16,7 L12.5,11 M9.8,1.8 L7.2,12.2"), Stroke = Br("#e8e8ea"), StrokeThickness = 1.4, StrokeLineCap = PenLineCap.Round, StrokeJoin = PenLineJoin.Round,
        Width = 17, Height = 14, Stretch = Stretch.None, HorizontalAlignment = Avalonia.Layout.HorizontalAlignment.Center, VerticalAlignment = Avalonia.Layout.VerticalAlignment.Center,
    };

    Button BuildModeButton()
    {
        _modeBtn = Btn("", "tiny"); _modeBtn.Width = 30; _modeBtn.Content = CodeIcon();
        ToolTip.SetTip(_modeBtn, "Program mode: control the robot with blocks");
        _modeBtn.Click += async (_, _) => await SwapMode();
        var c = _prog.Canvas;
        c.Changed += () => _ = SendProgram();
        c.SelectionChanged += id => _ = HighlightBlock(id);
        c.AltWheel += () => _altWheel = true;
        DragDrop.SetAllowDrop(_prog, true);
        _prog.AddHandler(DragDrop.DragOverEvent, (_, e) =>
        {
            e.DragEffects = DragDropEffects.None;
            if (e.Data.Get(PoseDragFormat) is string id && SavedBlock(id) is JsonObject b && !c.Locked) { c.ExternalDrag(e.GetPosition(c), b); e.DragEffects = DragDropEffects.Copy; }
        });
        _prog.AddHandler(DragDrop.DragLeaveEvent, (_, _) => c.ExternalLeave());
        _prog.AddHandler(DragDrop.DropEvent, (_, e) => { if (e.Data.Get(PoseDragFormat) is string id && SavedBlock(id) is JsonObject b) c.ExternalDrop(e.GetPosition(c), b); });
        return _modeBtn;
    }

    async Task SwapMode()
    {
        _prog.Commit();
        string to = _progMode ? "timeline" : "program";
        var r = await Call("/api/program", new JsonObject { ["act"] = "mode", ["mode"] = to });
        if (B(r["needs_confirm"]))
        {
            bool ok = _progMode
                ? await Dialogs.Dialogs.Confirm(this, "Switch to the timeline?", "This erases every block in the program workspace.", "Erase and switch")
                : await Dialogs.Dialogs.Confirm(this, "Switch to program mode?", "This erases everything on the timeline: waypoints, animation and gimbal keys, camera record keys and audio.", "Erase and switch");
            if (!ok) return;
            r = await Call("/api/program", new JsonObject { ["act"] = "mode", ["mode"] = to, ["force"] = true });
        }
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
            _prog.IsVisible = on; _tlBody.IsVisible = !on;
            foreach (var c in _tlTools) c.IsVisible = !on;
            _tlTitle.Text = on ? "Program" : "Timeline";
            _modeBtn.Content = on ? ClockIcon() : CodeIcon();
            ToolTip.SetTip(_modeBtn, on ? "Back to the timeline" : "Program mode: control the robot with blocks");
            _exportMenu.Header = on ? "Export workspace (.json)" : "Export path (.json)";
            _importMenu.Header = on ? "Import workspace (.json)…" : "Import path (.json)…";
            _repeat.IsEnabled = _infBtn.IsEnabled = _delay.IsEnabled = _previewChk.IsEnabled = !on;
        }
        int ver = (int)D(p["version"]);
        if (!on) { _progVer = ver; _progRunning = false; return; }
        var cv = _prog.Canvas;
        if (ver > _progVer && _progSends == 0) _ = ReloadProgram(ver);
        var run = p["run"] as JsonObject ?? new();
        _progRunning = B(run["active"]);
        cv.Locked = _progRunning;
        var res = (p["results"] as JsonObject ?? new()).ToDictionary(kv => kv.Key, kv => (Str(kv.Value["text"]) ?? "", B(kv.Value["err"])));
        var names = (_status["sim_poses"] as JsonArray ?? new()).OfType<JsonObject>().ToDictionary(x => Str(x["id"]) ?? "", x => Str(x["name"]));
        string rb = Str(run["block"]), eb = Str(run["error_block"]);
        bool same = cv.Lang == I18n.Lang && cv.RunBlock == rb && cv.ErrBlock == eb && Same(cv.Results, res) && cv.SavedNames.Count == names.Count && names.All(kv => cv.SavedNames.GetValueOrDefault(kv.Key) == kv.Value);
        if (!same) { cv.Results = res; cv.SavedNames = names; cv.RunBlock = rb; cv.ErrBlock = eb; cv.Rebuild(); }
        int seq = (int)D(run["seq"]);
        if (!_progRunning && seq != _progRunSeq)
        {
            if (_progRunSeq >= 0 && Str(run["error"]) is string e) Toast(I18n.T("Program stopped") + ": " + I18n.T(e), true);
            _progRunSeq = seq;
        }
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
        _prog.Commit(); await _progSending;
        if (real && !await Dialogs.Dialogs.Confirm(this, "Run on the real robot?", "The robot starts moving as soon as you press Run. Keep clear of it, and keep the emergency stop within reach.", "Run")) return;
        var r = await Call("/api/program", new JsonObject { ["act"] = "run", ["real"] = real });
        if (!B(r["ok"]) && Str(r["error"]) is string e) Toast(I18n.T("Program not started") + ": " + I18n.T(e), true);
        await PollStatus();
    }

    /// <summary>Import (.json): a workspace in program mode, a path in timeline mode.</summary>
    async Task FileImport()
    {
        _prog.Commit(); await _progSending;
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
    const string PoseDragFormat = "arcs-saved-point";
    (string id, Point at)? _posePress;

    JsonObject SavedBlock(string id)
    {
        if ((_status["sim_poses"] as JsonArray ?? new()).OfType<JsonObject>().FirstOrDefault(p => Str(p["id"]) == id) is not JsonObject p) return null;
        var b = ProgBlocks.New("saved");
        b["ref"] = id; b["label"] = Str(p["name"]) ?? id; b["q"] = p["q"]?.DeepClone();
        return b;
    }

    void AttachPoseDrag(Control row, string id) =>
        row.AddHandler(PointerPressedEvent, (_, e) => { if (_progMode && e.GetCurrentPoint(row).Properties.IsLeftButtonPressed) _posePress = (id, e.GetPosition(this)); }, Avalonia.Interactivity.RoutingStrategies.Tunnel);

    void SetupPoseDrag()
    {
        AddHandler(PointerReleasedEvent, (_, _) => _posePress = null, Avalonia.Interactivity.RoutingStrategies.Tunnel, handledEventsToo: true);
        AddHandler(PointerMovedEvent, async (_, e) =>
        {
            if (_posePress is not var (id, d)) return;
            if (!e.GetCurrentPoint(this).Properties.IsLeftButtonPressed) { _posePress = null; return; }
            var p = e.GetPosition(this);
            if (Math.Abs(p.X - d.X) + Math.Abs(p.Y - d.Y) < 8) return;
            _posePress = null;
            var data = new DataObject(); data.Set(PoseDragFormat, id);
            await DragDrop.DoDragDrop(e, data, DragDropEffects.Copy);
            _prog.Canvas.ExternalLeave();
        }, Avalonia.Interactivity.RoutingStrategies.Tunnel, handledEventsToo: true);
    }
}
