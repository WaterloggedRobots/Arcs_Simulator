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
/// Move Control's voice rows: the phone's QR button above; under it a record button, a command box and an Enter button.
/// What was said is shown in the box and done a second later, two on the real arm (Server/VoiceCommands.cs counts it down),
/// unless the text is touched first; Enter does what the box says at once. The box fills up meanwhile, the line under it says
/// which arm and how long, and the Enter button is Cancel while something is recorded or about to be done.
/// A row with "ask first" waits for a yes in a card under the row.
/// The table and the settings are in Dialogs/VoicePane.cs.
/// </summary>
public partial class MainWindow
{
    Button _voiceRec, _voiceGo; Control _voiceDot, _voiceSquare; bool _voiceCancels; DateTime _voiceCancelled; long? _voiceWaits; Border _voiceBar, _voiceFrame; TextBlock _voiceHint; JsonObject _voiceCmd; long? _voiceCount, _voiceOver; DateTime _voiceOverAt; DateTime _voiceDue; double _voiceWait; DispatcherTimer _voiceRun; TextBox _voiceBox; TextBlock _voiceInfo, _voiceAskText; Popup _voiceAsk; Button _voiceYes, _voiceNo; Border _voiceCard;
    DispatcherTimer _voiceTimer; bool _voicePolling, _voiceFilling; long _voiceSeen; long? _voiceAsking;

    Control BuildVoiceRow()
    {
        _voiceDot = new Ellipse { Width = 16, Height = 16, Fill = Br("#e5443b") };
        _voiceSquare = new Border { Width = 14, Height = 14, CornerRadius = new CornerRadius(2), Background = Brushes.White, IsVisible = false };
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

        _voiceBox = new TextBox { Classes = { "big", "noi18n" }, FontSize = 13, MinHeight = 36, VerticalContentAlignment = VerticalAlignment.Center, MaxLength = 300 };
        _voiceBox.KeyDown += async (_, e) =>
        {
            if (e.Key == Key.Escape) { e.Handled = true; if (_voiceOn) await VoiceTalk(false, drop: true); else await VoiceHold(); return; }
            if (e.Key != Key.Enter || string.IsNullOrWhiteSpace(_voiceBox.Text)) return;
            e.Handled = true;
            await VoiceEnter();
        };
        _voiceGo = Btn("Enter", "act"); _voiceGo.Padding = new Thickness(10, 0); _voiceGo.FontSize = 13; _voiceGo.Focusable = false;
        _voiceGo.Click += async (_, _) =>
        {
            if (_voiceCancels) await VoiceTakeBack();
            // a click meant for the X that comes just too late must not do the command again
            else if ((DateTime.UtcNow - _voiceCancelled).TotalSeconds > 0.7 && !string.IsNullOrWhiteSpace(_voiceBox.Text)) await VoiceEnter();
        };
        // touching the text means it isn't right yet: nothing is done until Enter
        _voiceBox.TextChanging += (_, _) => { if (_voiceFilling || _mirroring) return; _voiceOverAt = default; _ = VoiceHold(); };
        Mirror(TextBox.TextProperty, s => s._voiceBox);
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
        phone.Click += (_, _) => Dialogs.PhoneWindow.Pair(FrontWindow, () => Toast("✓ " + I18n.T("Phone connected")));
        // over the box: the countdown filling it, and its edge in the colour of what is going on
        _voiceBar = new Border { CornerRadius = new CornerRadius(4), HorizontalAlignment = HorizontalAlignment.Left, IsHitTestVisible = false, IsVisible = false };
        _voiceFrame = new Border { CornerRadius = new CornerRadius(4), BorderThickness = new Thickness(2), IsHitTestVisible = false, IsVisible = false };
        _voiceHint = new TextBlock { FontSize = 12, Height = 16, Margin = new Thickness(0, 6, 0, 0), Foreground = Br("#a5a6b0"), TextTrimming = TextTrimming.CharacterEllipsis, Classes = { "noi18n" } };
        _voiceRun = new DispatcherTimer(TimeSpan.FromMilliseconds(25), DispatcherPriority.Render, (_, _) => VoiceLook()); _voiceRun.Stop();
        var row = new DockPanel { Children = { _voiceRec, DockRight(_voiceGo, new Thickness(8, 0, 0, 0)), new Panel { Children = { _voiceBox, _voiceBar, _voiceFrame } } } };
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
        VoiceDrawHere("");
        label.VerticalAlignment = VerticalAlignment.Center; label.Margin = new Thickness(0);
        return new StackPanel { Children = { new DockPanel { Margin = new Thickness(0, 0, 0, 8), Children = { label, DockRight(phone, new Thickness(8, 0, 0, 0)), _voiceInfo } }, row, _voiceHint, _voiceAsk } };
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
        _voiceAuto = null;
        var r = await Call("/api/voice", body);
        if (!B(r["ok"])) ToastError(I18n.T(Str(r["error"]) ?? ""));
        // typed for the real arm: it counts down too
        if (r["command"] is JsonObject c && Str(c["state"]) == "auto") _voiceAuto = (long)D(c["id"]); else _voiceBox.SelectAll();
        VoiceShow(r["command"] as JsonObject); VoiceTell(r["command"] as JsonObject); VoiceDraw("");
    }

    /// <summary>Enter does the command counting down at once and Esc takes it back wherever the keyboard is, but in another
    /// text box. A key held down counts once: it must not hurry what its own press has just started.</summary>
    bool VoiceKey(KeyEventArgs e, bool fresh)
    {
        if (e.Key is not (Key.Enter or Key.Escape) || !VoiceFocused && Typing) return false;
        if (e.Key == Key.Escape)
        {
            if (!_voiceOn && _voiceAuto == null) return false;
            if (fresh) _ = VoiceTakeBack();
            return true;
        }
        if (_voiceAuto == null) return VoiceFocused && !fresh;
        if (fresh) _ = VoiceEnter();
        return true;
    }

    bool VoiceFocused => Sets.Any(s => s._voiceBox.IsFocused);

    /// <summary>The X: the recording is dropped, or what was heard isn't done.</summary>
    async Task VoiceTakeBack()
    {
        if (_voiceOn) { await VoiceTalk(false, drop: true); return; }
        if (_voiceWaits is not long id) { _voiceDropped = true; return; }   // not recognised yet: when it is
        _voiceAuto = _voiceWaits = null; VoiceDraw("");
        VoiceShow((await Call("/api/voice", new JsonObject { ["act"] = "cancel_command", ["id"] = id }))["command"] as JsonObject);
    }

    /// <summary>The button right of the box: Enter, or the X.</summary>
    void VoiceGoDraw()
    {
        _voiceGo.Content = _voiceCancels ? "✕ " + I18n.T("Cancel") : "Enter"; _voiceGo.Classes.Set("outline-red", _voiceCancels);
        _voiceGo.IsEnabled = _voiceCancels || !string.IsNullOrWhiteSpace(_voiceBox.Text);
    }

    /// <summary>The box's edge and fill, and the line under it: listening, counting down, under way, and for a moment how it ended.</summary>
    void VoiceLook()
    {
        var st = Str(_voiceCmd?["state"]); double left = (_voiceDue - DateTime.UtcNow).TotalSeconds, part = 0;
        bool real = Str(_voiceCmd?["bot"]) == "real", over = _voiceOver != null && (DateTime.UtcNow - _voiceOverAt).TotalSeconds < 3;
        string arm = Str(_voiceCmd?["bot"]) switch { "real" => I18n.T("real arm"), "sim" => I18n.T("sim arm"), _ => "" }, edge = null, text = "";
        if (arm != "") arm = char.ToUpper(arm[0]) + arm[1..];
        bool done = false;
        if (_voiceOn) { edge = "#c93a32"; text = I18n.T("Click the red square when finished"); arm = ""; }
        else if (_voiceCount != null)
        {
            edge = real ? "#e39a3c" : "#3d6ebd"; part = _voiceWait <= 0 ? 0 : Math.Clamp(1 - left / _voiceWait, 0, 1);
            text = string.Format(I18n.T("starts in {0} s"), Math.Max(1, Math.Ceiling(left))) + " · " + I18n.T("Enter key = now");
        }
        else if (st == "running") { edge = real ? "#e39a3c" : "#3d6ebd"; text = I18n.T("under way…"); }
        else if (over && st == "done") { edge = "#2f8f58"; text = I18n.T("done"); done = true; }
        else if (over && st == "cancelled") { edge = "#6b6d78"; text = I18n.T("cancelled"); }
        else arm = "";
        if (_voiceCount == null) _voiceRun.Stop();
        _voiceFrame.IsVisible = edge != null; if (edge != null) { _voiceFrame.BorderBrush = Br(edge); _voiceBar.Background = Br("#66" + edge[1..]); }
        _voiceBar.IsVisible = part > 0; _voiceBar.Width = part * _voiceBox.Bounds.Width;
        _voiceBox.InnerLeftContent = !done ? null : _voiceTick ??= new TextBlock { Text = "✓", FontSize = 14, Foreground = Br("#6fdc9b"), VerticalAlignment = VerticalAlignment.Center, Margin = new Thickness(9, 0, 0, 0) };
        if (_voiceHint.Tag as string == arm + "|" + text) return;
        _voiceHint.Tag = arm + "|" + text;
        _voiceHint.Inlines.Clear();
        if (arm != "") _voiceHint.Inlines.Add(new Avalonia.Controls.Documents.Run(arm + (text != "" ? " · " : "")) { Foreground = Br(real ? "#f0b060" : "#a5a6b0"), FontWeight = real ? FontWeight.SemiBold : FontWeight.Normal });
        _voiceHint.Inlines.Add(new Avalonia.Controls.Documents.Run(text));
    }
    TextBlock _voiceTick;

    async Task VoiceAnswer(string act)
    {
        if (_voiceAsking is not long id) return;
        var c = (await Call("/api/voice", new JsonObject { ["act"] = act, ["id"] = id }))["command"] as JsonObject;
        VoiceShow(c); VoiceTell(c);
    }

    void VoiceFill(string text) { _voiceFilling = true; _voiceBox.Text = text; _voiceBox.CaretIndex = 0; Dispatcher.UIThread.Post(() => _voiceFilling = false, DispatcherPriority.Input); }

    async Task VoicePoll()
    {
        if (Copy) { await _main.VoicePoll(); return; }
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

    void VoiceDraw(string state, double level = 0) { foreach (var s in Sets) s.VoiceDrawHere(state, level); }
    void VoiceDrawHere(string state, double level = 0)
    {
        bool cancels = _voiceOn || _voiceWaits != null || state == "recognising" && !_voiceDropped;
        if (_voiceCancels && !cancels) _voiceCancelled = DateTime.UtcNow;
        _voiceCancels = cancels; VoiceGoDraw();
        _voiceDot.IsVisible = !_voiceOn; _voiceSquare.IsVisible = _voiceOn;
        _voiceRec.Classes.Set("outline", !_voiceOn); _voiceRec.Classes.Set("stop", _voiceOn);
        _voiceSquare.Opacity = _voiceOn ? 0.55 + 0.45 * Math.Clamp(Math.Sqrt(level) * 1.6, 0, 1) : 1;
        _voiceBox.Watermark = I18n.T(state switch { "opening" => "Getting the microphone ready…", "listening" => "Listening…", "recognising" => "Recognising…", "loading" => "Getting the speech model ready…", _ => "Say or type a command" });
        VoiceLook();
    }

    static string VoiceTitle(JsonObject c) => (I18n.T(Str(c["title"]) ?? "") + " " + Str(c["detail"])).Trim();
    static string VoiceName(JsonObject c)
    {
        var bot = Str(c["bot"]) switch { "real" => I18n.T("real arm"), "sim" => I18n.T("sim arm"), _ => "" };
        return VoiceTitle(c) + (bot != "" ? "  ·  " + bot : "");
    }

    /// <summary>What the words were taken for, beside the label until it is done, and the card that asks.</summary>
    void VoiceShow(JsonObject c, string state = "") { foreach (var s in Sets) s.VoiceShowHere(c, state); }
    void VoiceShowHere(JsonObject c, string state)
    {
        var st = Str(c?["state"]); bool ask = st == "ask", real = Str(c?["bot"]) == "real";
        _voiceInfo.Text = !_voiceOn && state != "recognising" && (st is "auto" or "running") ? VoiceTitle(c) : "";
        ToolTip.SetTip(_voiceInfo, _voiceInfo.Text == "" ? null : _voiceInfo.Text);
        _voiceAsking = ask ? (long)D(c["id"]) : null;
        _voiceWaits = st is "auto" or "ask" ? (long)D(c["id"]) : null;
        long? going = st == "auto" ? (long)D(c["id"]) : null; _voiceCmd = c;
        if (going != null && going != _voiceCount) { _voiceWait = D(c["wait_s"]); _voiceDue = DateTime.UtcNow.AddSeconds(D(c["left_s"])); _voiceRun.Start(); }
        if (st is "done" or "cancelled") { if (_voiceOver != (long)D(c["id"])) { _voiceOver = (long)D(c["id"]); _voiceOverAt = DateTime.UtcNow; } } else _voiceOver = null;
        if (going != _voiceCount) { _voiceCount = going; VoiceDrawHere(state); }
        VoiceLook();
        if (ask)
        {
            _voiceAskText.Text = VoiceName(c) + "?"; _voiceAskText.Foreground = Br(real ? "#f0b060" : "#e8e8ea");
            _voiceCard.BorderBrush = Br(real ? "#e39a3c" : "#3d6ebd");
            _voiceYes.Classes.Set("real", real); _voiceYes.Classes.Set("play", !real);
            _voiceYes.Content = I18n.T("Confirm") + $" ({Math.Ceiling(D(c["left_s"])):0})";
        }
        if (_voiceAsk.IsOpen != ask) _voiceAsk.IsOpen = ask && TopLevel.GetTopLevel(_voiceBox) != null;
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
