using System.Globalization;
using System.Text.Json.Nodes;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Controls.Primitives;
using Avalonia.Input;
using Avalonia.Layout;
using Avalonia.Media;
using Avalonia.Threading;
using static ArcsSim.Desktop.Backend;

namespace ArcsSim.Desktop.Dialogs;

/// <summary>Panel › Voice control: hold to talk, what was heard and the command waiting for a yes, and the command table
/// (Core/Voice/VoiceTable.cs). Stays open beside the main window; one at a time.</summary>
public sealed class VoiceWindow : Window
{
    static IBrush Br(string c) => new SolidColorBrush(Color.Parse(c));
    static VoiceWindow _open;

    /// <summary>`activate` false (a key is held to talk): the main window keeps the keyboard, or it would miss the key's release.</summary>
    public static void ShowFor(Window owner, bool activate = true)
    {
        if (_open == null) { _open = new VoiceWindow { ShowActivated = activate }; _open.Show(owner); }
        else if (activate) { if (_open.WindowState == WindowState.Minimized) _open.WindowState = WindowState.Normal; _open.Activate(); }
    }

    // ------------------------------------------------------------------ hold to talk (the button here, or a key / controller button)
    static bool _talking; static Task<JsonObject> _last = Task.FromResult<JsonObject>(null);
    public static async Task Talk(bool down)
    {
        if (down == _talking) return;
        _talking = down;
        // one after the other: a quick release must not overtake the microphone's opening
        var r = await (_last = After(_last, down ? "start" : "stop"));
        if (!B(r["ok"])) { if (_open != null) _open._refused = Str(r["error"]) ?? ""; }
        else if (down && _open != null) _open._refused = "";
        if (_open != null) await _open.Poll();
    }
    static async Task<JsonObject> After(Task before, string act) { await before; return await Call("/api/voice", new JsonObject { ["act"] = act }); }

    readonly Border _talk; readonly TextBlock _talkText, _heard, _what, _state; readonly Border _level;
    readonly Button _yes, _no; readonly TextBox _say;
    readonly DispatcherTimer _timer; bool _polling; string _refused = ""; long _seen; long? _asking;

    // table
    sealed class Line { public CheckBox On, Ask; public ComboBox Action; public TextBlock Slot, No; public TextBox Value, En, Zh, Yue; public Control Row; }
    readonly List<Line> _lines = new(); readonly StackPanel _rows = new() { Spacing = 0 };
    readonly TextBlock _msg; readonly Button _save; bool _dirty, _filling; List<(string id, string title, string slot)> _actions = new();
    readonly ComboBox _lang, _mic, _unit; readonly TextBox _maxMove, _maxTurn; List<string> _mics = new();
    static readonly (string code, string name)[] Langs = { ("auto", "Automatic (all three)"), ("zh", "普通话"), ("yue", "粵語"), ("en", "English") };
    static readonly string[] Units = { "mm", "cm", "m" };
    static ColumnDefinitions Cols() => new("30,34,210,70,*,*,*,70,34");

    VoiceWindow()
    {
        Title = "Voice control"; Icon = App.Icon; Width = 1180; Height = 780; MinWidth = 860; MinHeight = 480;
        WindowStartupLocation = WindowStartupLocation.CenterOwner; Background = Br("#2a2b31");

        // ---- top: talk | what was heard, and yes / no
        _talkText = new TextBlock { Text = "Hold to talk", FontSize = 16, FontWeight = FontWeight.SemiBold, Foreground = Brushes.White, HorizontalAlignment = HorizontalAlignment.Center };
        _level = new Border { Height = 4, Width = 0, CornerRadius = new CornerRadius(2), Background = Brushes.White, Margin = new Thickness(0, 8, 0, 0), HorizontalAlignment = HorizontalAlignment.Center };
        _talk = new Border
        {
            Width = 210, MinHeight = 96, CornerRadius = new CornerRadius(8), Background = Br("#3d6ebd"), Cursor = new Cursor(StandardCursorType.Hand), Focusable = true,
            Child = new StackPanel { VerticalAlignment = VerticalAlignment.Center, Children = { _talkText, _level } },
        };
        ToolTip.SetTip(_talk, "Speak while you hold this. A key or controller button can do the same (Preferences > Keymapping)");
        _talk.PointerPressed += (_, e) => { if (e.GetCurrentPoint(_talk).Properties.IsLeftButtonPressed) { e.Pointer.Capture(_talk); _talk.Focus(); _ = Talk(true); } };
        _talk.PointerReleased += (_, _) => _ = Talk(false);
        _talk.PointerCaptureLost += (_, _) => _ = Talk(false);
        _talk.KeyDown += (_, e) => { if (e.Key == Key.Space) { e.Handled = true; _ = Talk(true); } };
        _talk.KeyUp += (_, e) => { if (e.Key == Key.Space) { e.Handled = true; _ = Talk(false); } };
        _talk.LostFocus += (_, _) => _ = Talk(false);

        _state = new TextBlock { FontSize = 12, Foreground = Br("#9a9aa3") };
        _heard = new TextBlock { FontSize = 13, Foreground = Br("#c8c8cf"), TextTrimming = TextTrimming.CharacterEllipsis }; _heard.Classes.Add("noi18n");
        _what = new TextBlock { FontSize = 18, FontWeight = FontWeight.SemiBold, TextWrapping = TextWrapping.Wrap, Margin = new Thickness(0, 4, 0, 4) }; _what.Classes.Add("noi18n");
        _yes = Btn("Confirm", "act play"); _no = Btn("Cancel", "act outline");
        foreach (var b in new[] { _yes, _no }) { b.Width = 130; b.Height = 40; b.IsVisible = false; }
        _yes.Click += async (_, _) => await Answer("confirm");
        _no.Click += async (_, _) => await Answer("cancel_command");
        _say = new TextBox { Watermark = "Or type a command and press Enter", MinWidth = 320 };
        _say.KeyDown += async (_, e) =>
        {
            if (e.Key != Key.Enter || string.IsNullOrWhiteSpace(_say.Text)) return;
            e.Handled = true; var t = _say.Text; _say.Text = ""; _refused = "";
            Show((await Call("/api/voice", new JsonObject { ["act"] = "say", ["text"] = t }))["command"] as JsonObject);
        };
        var texts = new StackPanel { Children = { _state, _what, _heard }, VerticalAlignment = VerticalAlignment.Center };
        var answer = new StackPanel { Orientation = Orientation.Horizontal, Spacing = 8, VerticalAlignment = VerticalAlignment.Center, Children = { _yes, _no } };
        var card = new Grid { ColumnDefinitions = new ColumnDefinitions("*,Auto"), Children = { texts, answer } }; Grid.SetColumn(answer, 1);
        var top = new Grid { ColumnDefinitions = new ColumnDefinitions("Auto,14,*") };
        var cardB = new Border { Background = Br("#1f2025"), CornerRadius = new CornerRadius(8), Padding = new Thickness(16, 10), Child = card };
        Grid.SetColumn(cardB, 2); top.Children.Add(_talk); top.Children.Add(cardB);

        // ---- settings
        _lang = new ComboBox { ItemsSource = Langs.Select(l => l.code == "auto" ? I18n.T(l.name) : l.name).ToList(), Width = 170 }; _lang.Classes.Add("noi18n");
        _mic = new ComboBox { Width = 220 }; _mic.Classes.Add("noi18n");
        _unit = new ComboBox { ItemsSource = Units, Width = 70 }; _unit.Classes.Add("noi18n");
        _maxMove = new TextBox { Width = 64 }; _maxTurn = new TextBox { Width = 64 };
        ToolTip.SetTip(_unit, "What a distance said without a unit is in (\"move up 5\")");
        ToolTip.SetTip(_maxMove, "Longer steps are refused: a misheard number can't send the arm far");
        ToolTip.SetTip(_maxTurn, "Larger turns are refused");
        _lang.SelectionChanged += (_, _) => { if (_lang.SelectedIndex >= 0) Set("language", Langs[_lang.SelectedIndex].code); };
        _mic.SelectionChanged += (_, _) => { if (_mic.SelectedIndex >= 0) Set("mic", _mics[_mic.SelectedIndex]); };
        _unit.SelectionChanged += (_, _) => { if (_unit.SelectedIndex >= 0) Set("unit", Units[_unit.SelectedIndex]); };
        foreach (var (box, key) in new[] { (_maxMove, "max_move_mm"), (_maxTurn, "max_turn_deg") })
        {
            void Commit() { if (double.TryParse(box.Text, NumberStyles.Float, CultureInfo.InvariantCulture, out var d)) Set(key, d); else _ = LoadSettings(); }
            box.LostFocus += (_, _) => Commit();
            box.KeyDown += (_, e) => { if (e.Key == Key.Enter) Commit(); };
        }
        var opts = new WrapPanel { Margin = new Thickness(0, 10, 0, 10) };
        foreach (var (label, c) in new (string, Control)[] { (null, _say), ("Language", _lang), ("Microphone", _mic), ("Unit if none is said", _unit), ("Largest move (mm)", _maxMove), ("Largest turn (°)", _maxTurn) })
        {
            var p = new StackPanel { Orientation = Orientation.Horizontal, Spacing = 6, Margin = new Thickness(0, 0, 16, 6) };
            if (label != null) p.Children.Add(new TextBlock { Text = label, FontSize = 12, Foreground = Br("#c8c8cf"), VerticalAlignment = VerticalAlignment.Center });
            p.Children.Add(c); opts.Children.Add(p);
        }

        var phone = Btn("Phone…", "act outline"); phone.Height = 26; phone.FontSize = 12; phone.Padding = new Thickness(12, 0); phone.HorizontalAlignment = HorizontalAlignment.Left;
        ToolTip.SetTip(phone, "Use a phone as the microphone");
        phone.Click += async (_, _) => await new PhoneWindow().ShowDialog(this);
        opts.Children.Add(phone);

        // ---- table
        var head = new Grid { ColumnDefinitions = Cols(), Margin = new Thickness(0, 0, 12, 4) };
        foreach (var (i, t, own) in new[] { (1, "On", false), (2, "Command", false), (3, "Value", false), (4, "English", true), (5, "普通话", true), (6, "粵語", true), (7, "Ask first", false) })
        {
            var h = new TextBlock { Text = t, FontSize = 12, FontWeight = FontWeight.SemiBold, Foreground = Br("#9a9aa3"), Margin = new Thickness(4, 0) };
            if (own) h.Classes.Add("noi18n");
            Grid.SetColumn(h, i); head.Children.Add(h);
        }
        var scroll = new ScrollViewer { Content = _rows, HorizontalScrollBarVisibility = ScrollBarVisibility.Disabled, AllowAutoHide = false };
        _rows.Margin = new Thickness(0, 0, 12, 0);

        var add = Btn("+ Add command", "act outline"); add.Click += (_, _) => { AddLine(new JsonObject { ["on"] = true, ["action"] = "forward", ["ask"] = true }); Dirty(); Dispatcher.UIThread.Post(scroll.ScrollToEnd, DispatcherPriority.Background); };
        var reset = Btn("Reset to defaults", "act outline");
        reset.Click += async (_, _) =>
        {
            if (!await Dialogs.Confirm(this, "Reset the commands?", "This puts back the commands the app came with. Your own ones are lost.")) return;
            Fill(await Call("/api/voice", new JsonObject { ["act"] = "table_reset" }));
        };
        _save = Btn("Save", "act play"); _save.IsEnabled = false; _save.Click += async (_, _) => await Save();
        foreach (var b in new[] { add, reset, _save }) { b.Height = 32; b.Padding = new Thickness(14, 0); b.FontSize = 13; }
        _msg = new TextBlock { FontSize = 12, Foreground = Br("#ff8f80"), TextWrapping = TextWrapping.Wrap, VerticalAlignment = VerticalAlignment.Center, Margin = new Thickness(12, 0) };
        var foot = new Grid { ColumnDefinitions = new ColumnDefinitions("Auto,8,Auto,*,Auto"), Margin = new Thickness(0, 10, 0, 0) };
        Grid.SetColumn(reset, 2); Grid.SetColumn(_msg, 3); Grid.SetColumn(_save, 4);
        foreach (var c in new Control[] { add, reset, _msg, _save }) foot.Children.Add(c);
        var notes = new StackPanel { Children =
        {
            Note("Separate phrases with ;   [word] may be left out   (one|other) is either   {distance} {angle} {percent} {point} {path} is where the number or name goes. Value is used when none is said."),
            Note("Anything that moves the real arm always asks first. Saying \"stop\" is not a safety stop: it takes a moment to be recognised. Keep the emergency stop within reach."),
        } };

        var root = new Grid { Margin = new Thickness(16, 14, 16, 14), RowDefinitions = new RowDefinitions("Auto,Auto,Auto,*,Auto,Auto") };
        int r = 0; foreach (var c in new Control[] { top, opts, head, scroll, foot, notes }) { Grid.SetRow(c, r++); root.Children.Add(c); }
        Content = root;

        _timer = new DispatcherTimer(TimeSpan.FromMilliseconds(100), DispatcherPriority.Background, async (_, _) => await Poll());
        Opened += async (_, _) =>
        {
            var last = await Call("/api/voice", new JsonObject { ["act"] = "warm" });   // the model loads while the window is looked at
            foreach (var x in last["results"] as JsonArray ?? new()) _seen = Math.Max(_seen, (long)D(x["id"]));
            _timer.Start();
            var t = await Call("/api/voice", new JsonObject { ["act"] = "table" });
            _actions = (t["actions"] as JsonArray ?? new()).Select(a => (Str(a["id"]), Str(a["title"]), Str(a["slot"]))).ToList();
            Fill(t);
            await LoadSettings();
        };
        Closing += async (_, e) =>
        {
            if (!_dirty) return;
            e.Cancel = true;
            var pick = await Dialogs.Choose(this, "Save the commands?", "The command table has changes that aren't saved.", ("Cancel", "cancel"), ("Don't save", "drop"), ("Save", "save"));
            if (pick == "drop") _dirty = false; else if (pick == "save") await Save(); else return;
            if (!_dirty) Close();
        };
        Closed += (_, _) => { _timer.Stop(); _open = null; _ = Talk(false); };
    }

    static Button Btn(string text, string classes) { var b = new Button { Content = text }; foreach (var c in classes.Split(' ')) b.Classes.Add(c); return b; }
    static TextBlock Note(string t) => new() { Text = t, FontSize = 11, Foreground = Br("#8a8a92"), TextWrapping = TextWrapping.Wrap, Margin = new Thickness(0, 6, 0, 0) };

    // ------------------------------------------------------------------ what was heard
    async Task Poll()
    {
        if (_polling) return;
        _polling = true;
        try
        {
            var s = await Call("/api/voice", new JsonObject { ["act"] = "status", ["after"] = _seen });
            var state = Str(s["state"]);
            bool on = state == "listening";
            _talk.Background = Br(on ? "#e0684c" : state is "no_model" ? "#3a3b42" : "#3d6ebd");
            _talkText.Text = on ? "Listening…" : "Hold to talk";
            _level.Width = on ? Math.Clamp(Math.Sqrt(D(s["level"])) * 170, 4, 170) : 0;
            _state.Text = _refused != "" ? _refused : state switch
            {
                "loading" => "Getting the speech model ready…", "recognising" => "Recognising…", "listening" => "Let go when you have finished",
                "no_model" => "The speech model is not installed: run build.bat while online", "error" => Str(s["error"]), _ => "",
            };
            _state.Foreground = Br(_refused != "" || state is "error" or "no_model" ? "#ff8f80" : "#9a9aa3");
            _state.IsVisible = !string.IsNullOrEmpty(_state.Text);
            JsonObject heard = null;
            foreach (var x in (s["results"] as JsonArray ?? new()).OfType<JsonObject>()) { _seen = Math.Max(_seen, (long)D(x["id"])); heard = x["command"] as JsonObject; }
            Show(s["command"] as JsonObject, heard);
        }
        finally { _polling = false; }
    }

    string _said = "";
    /// <summary>The command there is now; `said` = what was just heard, which may not have become a command.</summary>
    void Show(JsonObject c, JsonObject said = null)
    {
        if (said != null && Str(said["state"]) == "none" && c != null && Str(c["state"]) == "ask") _said = $"“{Str(said["heard"])}”: {I18n.T(Str(said["error"]))}";
        else if (said != null) _said = "";
        var state = Str(c?["state"]);
        bool ask = state == "ask";
        _asking = ask ? (long)D(c["id"]) : null;
        _yes.IsVisible = _no.IsVisible = ask;
        if (c == null) { _what.Text = I18n.T("Say a command, or type one below"); _what.Foreground = Br("#8a8a92"); _heard.Text = ""; return; }
        var bot = Str(c["bot"]) switch { "real" => I18n.T("real arm"), "sim" => I18n.T("sim arm"), _ => "" };
        var name = (I18n.T(Str(c["title"])) + " " + Str(c["detail"])).Trim() + (bot != "" ? "  ·  " + bot : "");
        var err = I18n.T(Str(c["error"]) ?? "");
        (_what.Text, var colour) = state switch
        {
            "ask" => (name + "?", Str(c["bot"]) == "real" ? "#e39a3c" : "#e8e8ea"),
            "running" => (name + "…", "#7fa6ec"), "done" => (name + "  ✓", "#6fd3a5"),
            "cancelled" => (name + ": " + I18n.T("cancelled"), "#9a9aa3"), "expired" => (name + ": " + I18n.T("no answer, not done"), "#9a9aa3"),
            "none" => (err, "#ff8f80"), _ => (name + ": " + err, "#ff8f80"),
        };
        _what.Foreground = Br(colour);
        _yes.Content = I18n.T("Confirm") + (ask ? $" ({Math.Ceiling(D(c["left_s"])):0})" : "");
        _yes.Classes.Set("real", ask && Str(c["bot"]) == "real"); _yes.Classes.Set("play", !(ask && Str(c["bot"]) == "real"));
        _heard.Text = _said != "" ? _said : Str(c["heard"]) is { Length: > 0 } h ? $"“{h}”" : "";
        _heard.IsVisible = _heard.Text != "";
    }

    async Task Answer(string act)
    {
        if (_asking is not long id) return;
        Show((await Call("/api/voice", new JsonObject { ["act"] = act, ["id"] = id }))["command"] as JsonObject);
    }

    // ------------------------------------------------------------------ settings
    async Task LoadSettings()
    {
        var t = await Call("/api/voice", new JsonObject { ["act"] = "table" });
        var d = await Call("/api/voice", new JsonObject { ["act"] = "devices" });
        _filling = true;
        try
        {
            _lang.SelectedIndex = Array.FindIndex(Langs, l => l.code == Str(t["language"]));
            _unit.SelectedIndex = Array.IndexOf(Units, Str(t["unit"]));
            _maxMove.Text = D(t["max_move_mm"]).ToString("0.#", CultureInfo.InvariantCulture); _maxTurn.Text = D(t["max_turn_deg"]).ToString("0.#", CultureInfo.InvariantCulture);
            _mics = new List<string> { "" }; _mics.AddRange((d["devices"] as JsonArray ?? new()).Select(Str));
            var now = Str(t["mic"]) ?? "";
            if (!_mics.Contains(now)) _mics.Add(now);   // unplugged: still the one chosen
            _mic.ItemsSource = _mics.Select(m => m == "" ? I18n.T("The system's default") : m).ToList();
            _mic.SelectedIndex = _mics.IndexOf(now);
        }
        finally { _filling = false; }
    }

    async void Set(string key, JsonNode value)
    {
        if (_filling) return;
        await Call("/api/voice", new JsonObject { ["act"] = "set", [key] = value });
        if (key is "max_move_mm" or "max_turn_deg") await LoadSettings();   // shows what it was limited to
    }

    // ------------------------------------------------------------------ table
    void Fill(JsonObject t)
    {
        _filling = true;
        _lines.Clear(); _rows.Children.Clear();
        foreach (var c in (t["commands"] as JsonArray ?? new()).OfType<JsonObject>()) AddLine(c);
        _filling = false;
        _dirty = false; _save.IsEnabled = false; _msg.Text = "";
    }

    void Dirty() { if (_filling) return; _dirty = true; _save.IsEnabled = true; _msg.Text = ""; }

    void AddLine(JsonObject c)
    {
        var l = new Line();
        CheckBox Check(string key) { var b = new CheckBox { IsChecked = c[key] == null || B(c[key]), MinWidth = 0, Padding = new Thickness(0), HorizontalAlignment = HorizontalAlignment.Center, VerticalAlignment = VerticalAlignment.Center }; b.IsCheckedChanged += (_, _) => Dirty(); return b; }
        TextBox Cell(string key) { var b = new TextBox { Text = Str(c[key]) ?? "", TextWrapping = TextWrapping.Wrap, Margin = new Thickness(2, 3), VerticalAlignment = VerticalAlignment.Center }; b.TextChanged += (_, _) => { if (b.IsLoaded) Dirty(); }; return b; }
        l.On = Check("on"); l.Ask = Check("ask"); l.Value = Cell("value"); l.En = Cell("en"); l.Zh = Cell("zh"); l.Yue = Cell("yue");
        l.No = new TextBlock { FontSize = 11, Foreground = Br("#6a6b72"), VerticalAlignment = VerticalAlignment.Center, HorizontalAlignment = HorizontalAlignment.Center };
        l.Slot = new TextBlock { FontSize = 11, Foreground = Br("#7fa6ec"), Margin = new Thickness(8, 1, 0, 0) }; l.Slot.Classes.Add("noi18n");
        l.Action = new ComboBox { ItemsSource = _actions.Select(a => I18n.T(a.title)).ToList(), HorizontalAlignment = HorizontalAlignment.Stretch }; l.Action.Classes.Add("noi18n");
        void Slot()
        {
            var s = l.Action.SelectedIndex >= 0 ? _actions[l.Action.SelectedIndex].slot : null;
            l.Slot.Text = s == null ? "" : "{" + s + "}"; l.Slot.IsVisible = s != null; l.Value.IsVisible = s != null;
        }
        l.Action.SelectedIndex = _actions.FindIndex(a => a.id == Str(c["action"])); Slot();
        l.Action.SelectionChanged += (_, _) => { Slot(); Dirty(); };
        var del = Btn("✕", "tiny"); ToolTip.SetTip(del, "Remove this command");
        var g = new Grid { ColumnDefinitions = Cols() };
        var act = new StackPanel { Margin = new Thickness(2, 3), VerticalAlignment = VerticalAlignment.Center, Children = { l.Action, l.Slot } };
        int i = 0; foreach (var x in new Control[] { l.No, l.On, act, l.Value, l.En, l.Zh, l.Yue, l.Ask, del }) { Grid.SetColumn(x, i++); g.Children.Add(x); }
        l.Row = new Border { BorderBrush = Br("#34353e"), BorderThickness = new Thickness(0, 0, 0, 1), Padding = new Thickness(0, 2), Child = g };
        del.Click += (_, _) => { _lines.Remove(l); _rows.Children.Remove(l.Row); Number(); Dirty(); };
        _lines.Add(l); _rows.Children.Add(l.Row); Number();
    }

    void Number() { for (int i = 0; i < _lines.Count; i++) _lines[i].No.Text = (i + 1).ToString(); }

    async Task Save()
    {
        var a = new JsonArray();
        foreach (var l in _lines)
            a.Add(new JsonObject
            {
                ["on"] = l.On.IsChecked == true, ["action"] = l.Action.SelectedIndex >= 0 ? _actions[l.Action.SelectedIndex].id : "", ["value"] = l.Value.IsVisible ? l.Value.Text : "",
                ["en"] = l.En.Text, ["zh"] = l.Zh.Text, ["yue"] = l.Yue.Text, ["ask"] = l.Ask.IsChecked == true,
            });
        var r = await Call("/api/voice", new JsonObject { ["act"] = "table_set", ["commands"] = a });
        if (!B(r["ok"])) { _msg.Text = Str(r["error"]) ?? ""; return; }
        _dirty = false; _save.IsEnabled = false; _msg.Text = "";
    }
}
