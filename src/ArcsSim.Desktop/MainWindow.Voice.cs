using System.Text.Json.Nodes;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Controls.Primitives;
using Avalonia.Controls.Shapes;
using Avalonia.Input;
using Avalonia.Layout;
using Avalonia.Media;
using Avalonia.Threading;
using static ArcsSim.Desktop.Backend;

namespace ArcsSim.Desktop;

/// <summary>
/// The control panel's voice rows: the phone's QR button above; under it a record button, a command box and an Enter button.
/// What was said is shown in the box and done a second later (Server/VoiceCommands.cs counts it down), unless the text is
/// touched first; Enter does what the box says at once. While something is recorded or about to be done the Enter button is an
/// X that takes it back. Before the real arm moves, a bar runs round the box for two seconds.
/// A row with "ask first" waits for a yes in a card under the row.
/// The table and the settings are in Dialogs/VoiceWindow.cs.
/// </summary>
public partial class MainWindow
{
    Button _voiceRec, _voiceGo; Control _voiceDot, _voiceSquare, _voiceX, _voiceArrow; bool _voiceCancels, _voiceDropped; DateTime _voiceCancelled; long? _voiceWaits; Avalonia.Controls.Shapes.Path _voiceBar; long? _voiceReal; DateTime _voiceDue; double _voiceWait; DispatcherTimer _voiceRun; TextBox _voiceBox; TextBlock _voiceInfo, _voiceAskText; Popup _voiceAsk; Button _voiceYes, _voiceNo; Border _voiceCard;
    DispatcherTimer _voiceTimer; bool _voicePolling, _voiceFilling, _voiceOn; long _voiceSeen; readonly HashSet<long> _voiceTold = new(); long? _voiceAuto, _voiceAsking; DateTime _voiceSince;
    Task _voiceLast = Task.CompletedTask;

    Control BuildVoiceRow()
    {
        _voiceDot = new Ellipse { Width = 16, Height = 16, Fill = Br("#e5443b") };
        _voiceSquare = new Border { Width = 14, Height = 14, CornerRadius = new CornerRadius(2), Background = Brushes.White, IsVisible = false };
        _voiceX = new Avalonia.Controls.Shapes.Path { Data = Geometry.Parse("M1,1 L13,13 M13,1 L1,13"), Stroke = Br("#ff5a4d"), StrokeThickness = 3, StrokeLineCap = PenLineCap.Round, Width = 14, Height = 14};
        _voiceArrow = new Avalonia.Controls.Shapes.Path { Data = Geometry.Parse("M14,1 V7 H2 M6,3 L2,7 L6,11"), Stroke = Br("#f0f0f3"), StrokeThickness = 2, StrokeLineCap = PenLineCap.Round, StrokeJoin = PenLineJoin.Round, Width = 15, Height = 12 };
        _voiceRec = Btn("", "act outline"); _voiceRec.Focusable = false;   // the keyboard keeps jogging
        _voiceRec.Width = 36; _voiceRec.Padding = new Thickness(0);
        _voiceRec.Content = new Panel { Children = { _voiceDot, _voiceSquare } };
        ToolTip.SetTip(_voiceRec, "Record voice command");
        // a click records until the next click; held down, it records until it is let go
        bool finger = false; DateTime down = default;
        _voiceRec.AddHandler(PointerPressedEvent, (_, e) =>
        {
            if (!e.GetCurrentPoint(_voiceRec).Properties.IsLeftButtonPressed) return;
            if (_voiceOn) { finger = false; _ = VoiceTalk(false); return; }
            finger = true; down = DateTime.UtcNow; _ = VoiceTalk(true);
        }, Avalonia.Interactivity.RoutingStrategies.Tunnel);
        _voiceRec.AddHandler(PointerReleasedEvent, (_, _) => { if (finger && (DateTime.UtcNow - down).TotalSeconds > 0.4) _ = VoiceTalk(false); finger = false; }, Avalonia.Interactivity.RoutingStrategies.Tunnel);

        _voiceBox = new TextBox { Classes = { "big", "noi18n" }, MinHeight = 36, VerticalContentAlignment = VerticalAlignment.Center, MaxLength = 300 };
        _voiceBox.KeyDown += async (_, e) =>
        {
            if (e.Key == Key.Escape) { e.Handled = true; if (_voiceOn) await VoiceTalk(false, drop: true); else await VoiceHold(); return; }
            if (e.Key != Key.Enter || string.IsNullOrWhiteSpace(_voiceBox.Text)) return;
            e.Handled = true;
            await VoiceEnter();
        };
        _voiceGo = Btn("", "act outline"); _voiceGo.Width = 36; _voiceGo.Padding = new Thickness(0); _voiceGo.Focusable = false;
        _voiceGo.Content = new Panel { HorizontalAlignment = HorizontalAlignment.Center, VerticalAlignment = VerticalAlignment.Center, Children = { _voiceArrow, _voiceX } };
        _voiceGo.Click += async (_, _) =>
        {
            if (_voiceCancels) await VoiceTakeBack();
            // a click meant for the X that comes just too late must not do the command again
            else if ((DateTime.UtcNow - _voiceCancelled).TotalSeconds > 0.7 && !string.IsNullOrWhiteSpace(_voiceBox.Text)) await VoiceEnter();
        };
        // touching the text means it isn't right yet: nothing is done until Enter
        _voiceBox.TextChanging += (_, _) => { if (!_voiceFilling) _ = VoiceHold(); };
        _voiceBox.TextChanged += (_, _) => VoiceGoDraw();
        _voiceBox.AddHandler(PointerPressedEvent, (_, _) => _ = VoiceHold(), Avalonia.Interactivity.RoutingStrategies.Tunnel);

        _voiceInfo = new TextBlock { FontSize = 11, Foreground = Br("#7fa6ec"), TextTrimming = TextTrimming.CharacterEllipsis, TextAlignment = TextAlignment.Right, VerticalAlignment = VerticalAlignment.Center, Margin = new Thickness(8, 0, 0, 0), Classes = { "noi18n" } };
        var label = new TextBlock { Text = "Voice control", Classes = { "field" } };
        DockPanel.SetDock(label, Dock.Left); DockPanel.SetDock(_voiceRec, Dock.Left); _voiceRec.Margin = new Thickness(0, 0, 8, 0);

        _voiceAskText = new TextBlock { FontSize = 14, FontWeight = FontWeight.SemiBold, TextWrapping = TextWrapping.Wrap, Classes = { "noi18n" } };
        _voiceYes = Btn("Confirm", "act real"); _voiceNo = Btn("Cancel", "act outline"); _voiceYes.Classes.Add("noi18n");
        _voiceYes.Click += async (_, _) => await VoiceAnswer("confirm");
        _voiceNo.Click += async (_, _) => await VoiceAnswer("cancel_command");
        var two = new Grid { ColumnDefinitions = new ColumnDefinitions("*,8,*"), Margin = new Thickness(0, 10, 0, 0), Children = { _voiceNo, _voiceYes } }; Grid.SetColumn(_voiceYes, 2);
        _voiceCard = new Border
        {
            Background = Br("#33343c"), BorderBrush = Br("#e39a3c"), BorderThickness = new Thickness(1), Padding = new Thickness(12, 10),   // square: a popup's corners may not be see-through
            Child = new StackPanel { Children = { _voiceAskText, two } },
        };
        var phone = Btn("", "act outline"); phone.Width = 36; phone.Padding = new Thickness(0); phone.Focusable = false;
        phone.Content = Glyph("M0,0 H7 V7 H0 Z M1.5,1.5 V5.5 H5.5 V1.5 Z M2.7,2.7 H4.3 V4.3 H2.7 Z M11,0 H18 V7 H11 Z M12.5,1.5 V5.5 H16.5 V1.5 Z M13.7,2.7 H15.3 V4.3 H13.7 Z M0,11 H7 V18 H0 Z M1.5,12.5 V16.5 H5.5 V12.5 Z M2.7,13.7 H4.3 V15.3 H2.7 Z " +
            "M8.2,1 H9.8 V4 H8.2 Z M8.2,6 H9.8 V9.8 H6 V8.2 H8.2 Z M1,8.2 H4 V9.8 H1 Z M11,8.2 H13.5 V9.8 H11 Z M15.5,8.2 H18 V11 H15.5 Z M8.2,12 H9.8 V18 H8.2 Z M11,11 H13.5 V13.5 H11 Z M13.5,13.5 H16 V16 H13.5 Z M16,16 H18 V18 H16 Z M11,16 H13 V18 H11 Z", w: 18, h: 18);
        ToolTip.SetTip(phone, "Connect a phone");
        phone.Click += (_, _) => Dialogs.PhoneWindow.Pair(this, () => Toast("✓ " + I18n.T("Phone connected")));
        // over the box's own edge, from the top centre clockwise
        _voiceBar = new Avalonia.Controls.Shapes.Path { Stroke = Br("#ffb867"), StrokeThickness = 3, IsHitTestVisible = false, IsVisible = false };
        _voiceRun = new DispatcherTimer(TimeSpan.FromMilliseconds(25), DispatcherPriority.Render, (_, _) => VoiceBarDraw()); _voiceRun.Stop();
        var row = new DockPanel { Children = { _voiceRec, DockRight(_voiceGo, new Thickness(8, 0, 0, 0)), new Panel { Children = { _voiceBox, _voiceBar } } } };
        // over what is above, so nothing jumps and it stays in the window
        _voiceAsk = new Popup { PlacementTarget = row, Placement = PlacementMode.Top, VerticalOffset = -6, IsLightDismissEnabled = false, Child = _voiceCard };
        row.SizeChanged += (_, e) => _voiceCard.Width = e.NewSize.Width;

        _voiceTimer = new DispatcherTimer(TimeSpan.FromMilliseconds(400), DispatcherPriority.Background, async (_, _) => await VoicePoll());
        Opened += async (_, _) =>
        {
            foreach (var x in (await Call("/api/voice"))["results"] as JsonArray ?? new()) _voiceSeen = Math.Max(_voiceSeen, (long)D(x["id"]));
            _voiceTimer.Start();
        };
        Closed += (_, _) => _voiceTimer.Stop();
        VoiceDraw("");
        label.VerticalAlignment = VerticalAlignment.Center; label.Margin = new Thickness(0);
        return new StackPanel { Children = { new DockPanel { Margin = new Thickness(0, 0, 0, 8), Children = { label, DockRight(phone, new Thickness(8, 0, 0, 0)), _voiceInfo } }, row, _voiceAsk } };
    }

    /// <summary>Start / finish recording (the button, or the key or controller button for "Voice control: talk").</summary>
    async Task VoiceTalk(bool on, bool drop = false)
    {
        if (on == _voiceOn) return;
        _voiceOn = on; _voiceSince = DateTime.UtcNow; if (on) _voiceDropped = false;
        if (on) { await VoiceHold(); VoiceFill(""); }
        VoiceDraw(on ? "opening" : "recognising");
        // one after the other: a quick release must not overtake the microphone's opening
        var before = _voiceLast; JsonObject r = null;
        async Task Go() { await before; r = await Call("/api/voice", new JsonObject { ["act"] = on ? "start" : drop ? "cancel" : "stop" }); }
        await (_voiceLast = Go());
        if (!B(r["ok"])) { if (on) _voiceOn = false; if (Str(r["error"]) != "not listening") ToastError(I18n.T(Str(r["error"]) ?? "")); }
        await VoicePoll();
    }

    /// <summary>The command counting down is not done; its text stays.</summary>
    async Task VoiceHold()
    {
        if (_voiceAuto is not long id) return;
        _voiceAuto = null;
        await Call("/api/voice", new JsonObject { ["act"] = "cancel_command", ["id"] = id });
    }

    /// <summary>Do what the box says.</summary>
    async Task VoiceEnter()
    {
        // still counting down: the same command now, not a second one
        bool now = _voiceAuto != null; var body = now ? new JsonObject { ["act"] = "confirm", ["id"] = _voiceAuto.Value } : new JsonObject { ["act"] = "say", ["text"] = _voiceBox.Text.Trim() };
        _voiceAuto = null; _voiceBox.SelectAll();
        var r = await Call("/api/voice", body);
        if (!B(r["ok"])) ToastError(I18n.T(Str(r["error"]) ?? ""));
        VoiceShow(r["command"] as JsonObject); VoiceTell(r["command"] as JsonObject); VoiceDraw("");
    }

    /// <summary>The X: the recording is dropped, or what was heard isn't done.</summary>
    async Task VoiceTakeBack()
    {
        if (_voiceOn) { await VoiceTalk(false, drop: true); return; }
        if (_voiceWaits is not long id) { _voiceDropped = true; return; }   // not recognised yet: when it is
        _voiceReal = _voiceAuto = _voiceWaits = null; VoiceDraw("");
        VoiceShow((await Call("/api/voice", new JsonObject { ["act"] = "cancel_command", ["id"] = id }))["command"] as JsonObject);
    }

    /// <summary>The button right of the box: Enter, or the X.</summary>
    void VoiceGoDraw()
    {
        _voiceX.IsVisible = _voiceCancels; _voiceArrow.IsVisible = !_voiceCancels;
        _voiceGo.IsEnabled = _voiceCancels || !string.IsNullOrWhiteSpace(_voiceBox.Text);
        ToolTip.SetTip(_voiceGo, _voiceCancels ? "Cancel" : "Enter");
    }

    /// <summary>As much of the box's edge as of the two seconds has gone.</summary>
    void VoiceBarDraw()
    {
        double w = _voiceBox.Bounds.Width - 3, h = _voiceBox.Bounds.Height - 3, r = 4, part = _voiceReal == null || _voiceWait <= 0 ? 0 : Math.Clamp(1 - (_voiceDue - DateTime.UtcNow).TotalSeconds / _voiceWait, 0, 1);
        _voiceBar.IsVisible = part > 0 && w > 2 * r;
        if (_voiceReal == null) _voiceRun.Stop();
        if (!_voiceBar.IsVisible) return;
        double q = Math.PI * r / 2, left = part * (2 * (w - 2 * r) + 2 * (h - 2 * r) + 4 * q);
        var g = new StreamGeometry();
        using (var c = g.Open())
        {
            double x = 1.5 + w / 2, y = 1.5;
            c.BeginFigure(new Point(x, y), false);
            void Line(double dx, double dy, double len) { double l = Math.Min(left, len); if (l <= 0) return; x += dx * l; y += dy * l; c.LineTo(new Point(x, y)); left -= l; }
            void Corner(double dx, double dy) { if (left <= 0) return; x += dx * r; y += dy * r; c.ArcTo(new Point(x, y), new Size(r, r), 0, false, SweepDirection.Clockwise); left -= q; }
            Line(1, 0, w / 2 - r); Corner(1, 1); Line(0, 1, h - 2 * r); Corner(-1, 1); Line(-1, 0, w - 2 * r); Corner(-1, -1); Line(0, -1, h - 2 * r); Corner(1, -1); Line(1, 0, w / 2 - r);
            c.EndFigure(false);
        }
        _voiceBar.Data = g;
    }

    async Task VoiceAnswer(string act)
    {
        if (_voiceAsking is not long id) return;
        var c = (await Call("/api/voice", new JsonObject { ["act"] = act, ["id"] = id }))["command"] as JsonObject;
        VoiceShow(c); VoiceTell(c);
    }

    void VoiceFill(string text) { _voiceFilling = true; _voiceBox.Text = text; _voiceBox.CaretIndex = text.Length; Dispatcher.UIThread.Post(() => _voiceFilling = false, DispatcherPriority.Input); }

    async Task VoicePoll()
    {
        if (_voicePolling) return;
        _voicePolling = true;
        try
        {
            var s = await Call("/api/voice", new JsonObject { ["act"] = "status", ["after"] = _voiceSeen });
            var state = Str(s["state"]); var c = s["command"] as JsonObject;
            foreach (var x in (s["results"] as JsonArray ?? new()).OfType<JsonObject>())
            {
                _voiceSeen = Math.Max(_voiceSeen, (long)D(x["id"]));
                if (Str(x["source"]) != "pc") continue;   // a phone shows its own
                var h = x["command"] as JsonObject;
                if (!_voiceOn) VoiceFill(Str(x["text"]) ?? "");
                if (_voiceDropped)
                {
                    _voiceDropped = false;
                    if (Str(h?["state"]) is "auto" or "ask") { c = (await Call("/api/voice", new JsonObject { ["act"] = "cancel_command", ["id"] = (long)D(h["id"]) }))["command"] as JsonObject; continue; }
                }
                _voiceAuto = Str(h?["state"]) == "auto" ? (long)D(h["id"]) : null;
                VoiceTell(h);
            }
            if (_voiceAuto is long id && !(Str(c?["state"]) == "auto" && (long)D(c["id"]) == id)) _voiceAuto = null;   // it is being done
            if (_voiceOn && (DateTime.UtcNow - _voiceSince).TotalSeconds > ArcsSim.Voice.VoiceHub.MaxSeconds + 0.5) _ = VoiceTalk(false);
            VoiceShow(c, state);
            VoiceDraw(_voiceOn && state != "opening" ? "listening" : state, D(s["level"]));
            VoiceTell(c, late: true);
            _voiceTimer.Interval = TimeSpan.FromMilliseconds(_voiceOn || state is "recognising" or "loading" || Str(c?["state"]) is "auto" or "ask" or "running" ? 100 : 400);
        }
        finally { _voicePolling = false; }
    }

    void VoiceDraw(string state, double level = 0)
    {
        bool cancels = _voiceOn || _voiceWaits != null || state == "recognising" && !_voiceDropped;
        if (_voiceCancels && !cancels) _voiceCancelled = DateTime.UtcNow;
        _voiceCancels = cancels; VoiceGoDraw();
        _voiceDot.IsVisible = !_voiceOn; _voiceSquare.IsVisible = _voiceOn;
        _voiceRec.Classes.Set("outline", !_voiceOn); _voiceRec.Classes.Set("stop", _voiceOn);
        _voiceSquare.Opacity = _voiceOn ? 0.55 + 0.45 * Math.Clamp(Math.Sqrt(level) * 1.6, 0, 1) : 1;
        _voiceBox.Watermark = I18n.T(state switch { "opening" => "Getting the microphone ready…", "listening" => "Listening…", "recognising" => "Recognising…", "loading" => "Getting the speech model ready…", _ => "Say or type a command" });
    }

    static string VoiceName(JsonObject c)
    {
        var bot = Str(c["bot"]) switch { "real" => I18n.T("real arm"), "sim" => I18n.T("sim arm"), _ => "" };
        return (I18n.T(Str(c["title"]) ?? "") + " " + Str(c["detail"])).Trim() + (bot != "" ? "  ·  " + bot : "");
    }

    /// <summary>What the words were taken for, beside the label until it is done, and the card that asks.</summary>
    void VoiceShow(JsonObject c, string state = "")
    {
        var st = Str(c?["state"]); bool ask = st == "ask", real = Str(c?["bot"]) == "real";
        _voiceInfo.Text = !_voiceOn && state != "recognising" && (st is "auto" or "running") ? VoiceName(c) + "…" : "";
        ToolTip.SetTip(_voiceInfo, _voiceInfo.Text == "" ? null : _voiceInfo.Text);
        _voiceAsking = ask ? (long)D(c["id"]) : null;
        _voiceWaits = st is "auto" or "ask" ? (long)D(c["id"]) : null;
        long? going = st == "auto" && real ? (long)D(c["id"]) : null;
        if (going != null && going != _voiceReal) { _voiceWait = D(c["wait_s"]); _voiceDue = DateTime.UtcNow.AddSeconds(D(c["left_s"])); _voiceRun.Start(); }
        if (going != _voiceReal) { _voiceReal = going; VoiceDraw(state); VoiceBarDraw(); }
        if (ask)
        {
            _voiceAskText.Text = VoiceName(c) + "?"; _voiceAskText.Foreground = Br(real ? "#f0b060" : "#e8e8ea");
            _voiceCard.BorderBrush = Br(real ? "#e39a3c" : "#3d6ebd");
            _voiceYes.Classes.Set("real", real); _voiceYes.Classes.Set("play", !real);
            _voiceYes.Content = I18n.T("Confirm") + $" ({Math.Ceiling(D(c["left_s"])):0})";
        }
        if (_voiceAsk.IsOpen != ask) _voiceAsk.IsOpen = ask;
    }

    /// <summary>A bubble for how a command ended, once: done, not answered, not understood or failed. `late` = seen by the poll.</summary>
    void VoiceTell(JsonObject c, bool late = false)
    {
        var st = Str(c?["state"]);
        if (st is not ("done" or "expired" or "none" or "failed") || !_voiceTold.Add((long)D(c["id"]))) return;
        if (st == "done") { Toast("✓ " + VoiceName(c)); return; }
        if (st == "expired") { Toast(VoiceName(c) + ": " + I18n.T("no answer, not done"), true); return; }
        if (late && st == "none") return;   // a phone's: it says so itself
        // why a program doesn't start is in its log, which shows a bubble of its own
        if (_progMode && (Str(c["action"]) is "simulate" or "run") && Str(c["error"]) != "already running") return;
        var err = I18n.T(Str(c["error"]) ?? ""); var heard = Str(c["heard"]);
        ToastError(st == "failed" && c["title"] != null ? VoiceName(c) + ": " + err : string.IsNullOrWhiteSpace(heard) ? err : $"“{heard}”: {err}");
    }
}
