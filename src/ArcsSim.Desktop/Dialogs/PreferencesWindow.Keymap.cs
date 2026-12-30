using System.Globalization;
using System.Text.Json.Nodes;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Controls.Shapes;
using Avalonia.Input;
using Avalonia.Interactivity;
using Avalonia.Layout;
using Avalonia.Media;
using static ArcsSim.Desktop.Backend;

namespace ArcsSim.Desktop.Dialogs;

/// <summary>Preferences › Keymapping: Keyboard (jog speeds + the bind list, combos recorded under a dark cover) and
/// Controller (Xbox picture with a menu per button; PS4 not laid out yet). Nothing is stored until Apply.</summary>
public sealed partial class PreferencesWindow
{
    const double DefW = 720, DefH = 640, PadW = 1180, PadH = 730;
    string _tab = "robot", _sub = "keyboard";
    readonly StackPanel _applyRow = new() { Orientation = Orientation.Horizontal, Spacing = 8, IsVisible = false };
    readonly Border _overlay = MainWindow.KeyOverlay();
    Button _apply;
    Dictionary<string, string> _pk, _pp;          // pending bindings: action -> combo / pad button
    readonly JsonObject _pending = new();         // pending jog / controller settings
    Action _renderKeys, _renderPad;

    void FitSize()
    {
        bool big = _tab == "keys" && _sub == "controller", voice = _tab == "voice";
        double w = voice ? 1200 : big ? PadW : DefW, h = voice ? 720 : big ? PadH : DefH;
        if (Width == w && Height == h) return;
        Width = w; Height = h;
        if (Owner is Window o)   // stay centred on the main window
            Position = new PixelPoint(o.Position.X + (int)((o.Bounds.Width - w) / 2 * o.RenderScaling), o.Position.Y + (int)((o.Bounds.Height - h) / 2 * o.RenderScaling));
    }

    /// <summary>After a resize, measure and draw the shown pane again on the next frames.</summary>
    void Redraw(Control pane)
    {
        void Go()
        {
            pane.InvalidateMeasure();
            foreach (var v in Avalonia.VisualTree.VisualExtensions.GetVisualDescendants(pane).Prepend(pane))
            { if (v is Layoutable l) l.InvalidateMeasure(); v.InvalidateVisual(); }
        }
        Avalonia.Threading.Dispatcher.UIThread.Post(Go, Avalonia.Threading.DispatcherPriority.Render);
        Avalonia.Threading.DispatcherTimer.RunOnce(Go, TimeSpan.FromMilliseconds(120));
    }

    void Dirty() { if (_apply != null) _apply.IsEnabled = true; }

    Control KeysPane()
    {
        Keymap.Load(_st);
        _pk = new(Keymap.KeyBinds); _pp = new(Keymap.PadBinds);

        _apply = new Button { Content = "Apply", Width = 90, Height = 32, IsEnabled = false };
        _apply.Classes.Add("act");
        _apply.Click += async (_, _) => await ApplyKeymap();
        var defaults = new Button { Content = "Defaults", Height = 32, VerticalContentAlignment = VerticalAlignment.Center };
        ToolTip.SetTip(defaults, "Reset all keys");
        defaults.Click += (_, _) =>
        {
            foreach (var a in Keymap.Actions) { if (a.Keys) _pk[a.Id] = Keymap.Norm(a.Key ?? ""); if (a.PadOk) _pp[a.Id] = a.Pad ?? ""; }
            _renderKeys?.Invoke(); _renderPad?.Invoke(); Dirty();
        };
        _applyRow.Children.Add(defaults); _applyRow.Children.Add(_apply);

        var kb = new ScrollViewer { Content = KeyboardPane(), Padding = new Thickness(0, 0, 14, 0) };
        var pad = new ScrollViewer { Content = ControllerPane(), Padding = new Thickness(0, 0, 14, 0) };
        // both panes stay in the tree and only swap visibility: swapping content while the window resized
        // left the Keyboard pane's text boxes unrendered on Windows
        var host = new Grid { Children = { kb, pad } };
        var tabs = new StackPanel { Orientation = Orientation.Horizontal, Spacing = 4, Margin = new Thickness(0, 0, 0, 10) };
        var subs = new Dictionary<string, Button>();
        void Sub(string id)
        {
            _sub = id;
            foreach (var (k, b) in subs) b.Classes.Set("on", k == id);
            kb.IsVisible = id != "controller"; pad.IsVisible = id == "controller";
            FitSize();
            Redraw(id == "controller" ? pad : kb);
        }
        foreach (var (id, label) in new[] { ("keyboard", "Keyboard"), ("controller", "Controller") })
        {
            var b = new Button { Content = label, Padding = new Thickness(14, 6), CornerRadius = new CornerRadius(5), FontSize = 12.5 };
            b.Classes.Add("htab");
            b.Click += (_, _) => Sub(id);
            subs[id] = b; tabs.Children.Add(b);
        }
        Sub("keyboard");
        _sub = "keyboard";
        var dp = new DockPanel();
        DockPanel.SetDock(tabs, Dock.Top);
        dp.Children.Add(tabs); dp.Children.Add(host);
        return dp;
    }

    async Task ApplyKeymap()
    {
        var changes = new JsonObject { ["keymap"] = Keymap.ToSettings(_pk, _pp) };
        foreach (var (k, v) in _pending) changes[k] = v?.DeepClone();
        await Save(changes);
        _pending.Clear();
        Keymap.Load(_st);
        MainWindow.Instance?.ApplyPrefs();
        _apply.IsEnabled = false;
    }

    // ------------------------------------------------------------------ Keyboard
    TextBox PNum(string key, double def, Func<double, double> clamp)
    {
        var tb = new TextBox { Text = Settings.Num(_st, key, def).ToString(CultureInfo.InvariantCulture) };
        tb.TextChanged += (_, _) =>
        {
            if (!double.TryParse(tb.Text, NumberStyles.Float, CultureInfo.InvariantCulture, out var v)) return;
            if (Math.Abs(clamp(v) - Settings.Num(_st, key, def)) < 1e-12 && !_pending.ContainsKey(key)) return;
            _pending[key] = clamp(v); Dirty();
        };
        return tb;
    }

    Control KeyboardPane()
    {
        var sp = new StackPanel();
        sp.Children.Add(Head("Key binds"));
        sp.Children.Add(Note("Click a bind, then press the new key or keys together (a combo) and let go. Esc on its own cancels; × clears. Ctrl+C / X / V / Z / Y, Ctrl+O / S / Shift+S, F11, Backspace and Esc are fixed. Changes take effect on Apply."));
        var list = new StackPanel { Margin = new Thickness(0, 4, 0, 0) };
        sp.Children.Add(list);
        var buttons = new Dictionary<string, Button>();
        foreach (var g in Keymap.Actions.Where(a => a.Keys).GroupBy(a => a.Group))
        {
            list.Children.Add(new TextBlock { Text = g.Key, FontSize = 12, FontWeight = FontWeight.SemiBold, Foreground = Br("#95b7e6"), Margin = new Thickness(0, 10, 0, 2) });
            foreach (var a in g)
            {
                var row = new Grid { ColumnDefinitions = new ColumnDefinitions("*,190,28"), Margin = new Thickness(0, 1) };
                var lab = new TextBlock { Text = a.Label, FontSize = 12, Foreground = Br("#c0c0c0"), TextWrapping = TextWrapping.Wrap, VerticalAlignment = VerticalAlignment.Center, Margin = new Thickness(0, 0, 8, 0) };
                var bind = new Button { Background = Br("#1e1e1e"), BorderBrush = Br("#3f3f3f"), BorderThickness = new Thickness(1), HorizontalAlignment = HorizontalAlignment.Stretch, HorizontalContentAlignment = HorizontalAlignment.Center, Padding = new Thickness(6, 4), FontSize = 12 };
                bind.Classes.Add("noi18n");
                var id = a.Id;
                bind.Click += (_, _) => StartCapture(id);
                var clear = new Button { Content = "×", Padding = new Thickness(0), Width = 24, Height = 24, HorizontalAlignment = HorizontalAlignment.Right, HorizontalContentAlignment = HorizontalAlignment.Center };
                ToolTip.SetTip(clear, "No key");
                clear.Click += async (_, _) => { if (id == "jog_safety" && _pk[id] != "" && !await NoSafety("keyboard")) return; _pk[id] = ""; _renderKeys(); Dirty(); };
                Grid.SetColumn(bind, 1); Grid.SetColumn(clear, 2);
                row.Children.Add(lab); row.Children.Add(bind); row.Children.Add(clear);
                buttons[id] = bind;
                list.Children.Add(row);
            }
        }
        sp.Children.Add(Head("Arm jog speed"));
        sp.Children.Add(Note("For the arm jog keys and the game controller. Top speed is the Move to Pose speed % (the blue slider under Move) of 0.25 m/s and 60°/s; a key or button goes at the top speed, a stick from 0 to it with how far it is pushed. The speed changes no faster than these accelerations (a stick moved more gently is followed as it is). The Jog Mode switch in the 3D view picks the bot they move."));
        sp.Children.Add(Label("Linear acceleration (m/s²)")); sp.Children.Add(PNum("jog_lin_acc", 0.5, v => Math.Clamp(v, 0.01, 10)));
        sp.Children.Add(Label("Rotation acceleration (°/s²)")); sp.Children.Add(PNum("jog_rot_acc", 90, v => Math.Clamp(v, 1, 2000)));
        var jogs = new[] { "servoJoint", "speedLine", "speedJoint" };
        var jog = new ComboBox { ItemsSource = jogs, HorizontalAlignment = HorizontalAlignment.Stretch };
        jog.Classes.Add("noi18n");
        jog.SelectedIndex = Math.Max(0, Array.IndexOf(jogs, Settings.Str(_st, "deck_real_jog", "servoJoint")));
        jog.SelectionChanged += (_, _) => { _pending["deck_real_jog"] = jogs[Math.Max(0, jog.SelectedIndex)]; Dirty(); };
        sp.Children.Add(Label("Real jog command")); sp.Children.Add(jog);

        _renderKeys = () =>
        {
            foreach (var (id, b) in buttons)
            {
                var c = _pk.GetValueOrDefault(id) ?? "";
                b.Content = c == "" ? "—" : Keymap.Display(c);
                // the same combo on two actions
                var clash = c == "" ? new List<string>() : _pk.Where(x => x.Key != id && x.Value == c)
                    .Select(x => I18n.T(Keymap.ById[x.Key].Label)).ToList();
                b.Foreground = Br(c == "" ? "#767676" : "#dfdfdf");
                // the same combo on another action: filled red (hovered / pressed too)
                b.Background = Br(clash.Count > 0 ? "#b83a3a" : "#1e1e1e");
                b.Resources["ButtonBackgroundPointerOver"] = Br(clash.Count > 0 ? "#c94848" : "#282828");
                b.Resources["ButtonBackgroundPressed"] = Br(clash.Count > 0 ? "#a83232" : "#353535");
                ToolTip.SetTip(b, clash.Count > 0 ? I18n.T("Also used by:") + " " + string.Join(", ", clash) : null);
            }
        };
        _renderKeys();
        return sp;
    }

    /// <summary>Asked before a device's jog safety button is taken away.</summary>
    Task<bool> NoSafety(string device) => Dialogs.Warn(this, "Remove the jog safety button?",
        device == "keyboard" ? "The keyboard will move the arm, also the real one, as soon as a jog key is pressed." : "The controller will move the arm, also the real one, as soon as a stick or a jog button is touched.", "Remove");

    // recording a combo: every key pressed until all are let go
    string _capId;
    readonly HashSet<string> _capHeld = new();
    readonly List<string> _capAll = new();

    void StartCapture(string id)
    {
        _capId = id; _capHeld.Clear(); _capAll.Clear();
        MainWindow.Capturing = true;
        _overlay.IsVisible = true;
        MainWindow.Instance?.ShowKeyOverlay(true);
        Focus();
    }

    void EndCapture(string combo)
    {
        if (_capId != null && combo != null) { _pk[_capId] = combo; _renderKeys(); Dirty(); }
        _capId = null;
        MainWindow.Capturing = false;
        _overlay.IsVisible = false;
        MainWindow.Instance?.ShowKeyOverlay(false);
    }

    void WireCapture()
    {
        AddHandler(KeyDownEvent, (_, e) =>
        {
            if (_capId == null) return;
            e.Handled = true;
            var k = Keymap.KeyName(e.Key);
            if (k == "None") return;
            _capHeld.Add(k);
            if (!_capAll.Contains(k)) _capAll.Add(k);
        }, RoutingStrategies.Tunnel);
        AddHandler(KeyUpEvent, (_, e) =>
        {
            if (_capId == null) return;
            e.Handled = true;
            _capHeld.Remove(Keymap.KeyName(e.Key));
            if (_capHeld.Count > 0 || _capAll.Count == 0) return;
            EndCapture(_capAll.Count == 1 && _capAll[0] == "Escape" ? null : Keymap.Combo(_capAll));
        }, RoutingStrategies.Tunnel);
        _overlay.PointerPressed += (_, e) => { e.Handled = true; EndCapture(null); };
        Deactivated += (_, _) => { if (_capId != null) EndCapture(null); };
        Closed += (_, _) => { if (_capId != null) EndCapture(null); };
    }

    // ------------------------------------------------------------------ Controller
    // where each button sits on the drawn Xbox controller (canvas px) and which side its menu is on
    static readonly (string btn, double x, double y, bool right)[] XboxSpots =
    {
        ("LT", 348, 76, false), ("LB", 348, 106, false), ("LS", 363, 185, false), ("BACK", 423, 182, false),
        ("DPAD_UP", 408, 236, false), ("DPAD_LEFT", 398, 245, false), ("DPAD_RIGHT", 418, 245, false), ("DPAD_DOWN", 408, 254, false),
        ("RT", 552, 76, true), ("RB", 552, 106, true), ("Y", 536, 162, true), ("START", 478, 182, true),
        ("B", 559, 185, true), ("X", 513, 185, true), ("A", 536, 208, true), ("RS", 490, 245, true),
    };
    const double CanvasW = 900, CanvasH = 480;

    Control ControllerPane()
    {
        var sp = new StackPanel();
        var types = new[] { "Xbox", "PS4" };
        var type = new ComboBox { ItemsSource = types, Width = 160 };
        type.Classes.Add("noi18n");
        type.SelectedIndex = Settings.Str(_st, "pad_layout", "xbox") == "ps4" ? 1 : 0;
        var dev = new TextBlock { FontSize = 11.5, Foreground = Br("#a8a8a8"), TextWrapping = TextWrapping.Wrap, VerticalAlignment = VerticalAlignment.Center, Margin = new Thickness(14, 0, 0, 0) };
        dev.Classes.Add("noi18n");
        var top = new DockPanel { Children = { Top2(new TextBlock { Text = "Controller", VerticalAlignment = VerticalAlignment.Center, Margin = new Thickness(0, 0, 8, 0) }), Top2(type), dev } };
        sp.Children.Add(top);
        _ = Get("/api/controller").ContinueWith(t => Avalonia.Threading.Dispatcher.UIThread.Post(() =>
        {
            var c = t.Result?["controller"] as JsonObject ?? new();
            bool on = c["connected"] is JsonNode n && (bool)n;
            dev.Text = on ? $"{Str(c["name"])} — {Str(c["type"]) ?? "controller"}" : I18n.T("No controller connected") + (string.IsNullOrEmpty(Str(c["error"])) ? "" : $" ({Str(c["error"])})");
        }));
        var xbox = XboxPane();
        var ps4 = new TextBlock { Text = "PS4 layout: not set up yet.", Foreground = Br("#9c9c9c"), Margin = new Thickness(0, 30, 0, 0) };
        var host = new ContentControl();
        void Pick()
        {
            host.Content = type.SelectedIndex == 1 ? ps4 : xbox;
            var v = type.SelectedIndex == 1 ? "ps4" : "xbox";
            if (v != Settings.Str(_st, "pad_layout", "xbox") || _pending.ContainsKey("pad_layout")) { _pending["pad_layout"] = v; Dirty(); }
        }
        type.SelectionChanged += (_, _) => Pick();
        host.Content = type.SelectedIndex == 1 ? ps4 : xbox;
        sp.Children.Add(host);
        sp.Children.Add(Note("Left stick: move X / Y. Right stick: roll / pitch. Jog speeds are on the Keyboard tab. The sticks and the arm jog buttons only work while the controller's own jog safety button is held. Changes take effect on Apply."));
        return sp;
    }

    static Control Top2(Control c) { DockPanel.SetDock(c, Dock.Left); return c; }

    Control XboxPane()
    {
        var canvas = new Canvas { Width = CanvasW, Height = CanvasH, Margin = new Thickness(0, 10, 0, 0) };
        var line = Br("#c0c0c0"); var dim = Br("#767676");
        void Add(Control c, double x = 0, double y = 0) { Canvas.SetLeft(c, x); Canvas.SetTop(c, y); canvas.Children.Add(c); }
        Avalonia.Controls.Shapes.Path P(string d, IBrush stroke, double w = 2, IBrush fill = null) => new() { Data = Geometry.Parse(d), Stroke = stroke, StrokeThickness = w, Fill = fill };
        // body (local 0..364 x 0..250), placed at (268, 110)
        Add(P("M 60,20 C 100,2 140,12 182,12 C 224,12 264,2 304,20 C 344,40 362,120 364,180 C 366,232 330,252 300,226 C 274,204 260,176 236,170 L 128,170 C 104,176 90,204 64,226 C 34,252 -2,232 0,180 C 2,120 20,40 60,20 Z", line, 2.2, Br("#202020")), 268, 110);
        // bumpers and triggers
        Add(P("M 46,16 C 60,0 100,-6 124,0", line, 5), 268, 106);
        Add(P("M 318,16 C 304,0 264,-6 240,0", line, 5), 268, 106);
        Add(new Rectangle { Width = 46, Height = 30, RadiusX = 8, RadiusY = 8, Stroke = line, StrokeThickness = 2 }, 325, 60);
        Add(new Rectangle { Width = 46, Height = 30, RadiusX = 8, RadiusY = 8, Stroke = line, StrokeThickness = 2 }, 529, 60);
        void Circle(double cx, double cy, double r, IBrush s, double w = 2) => Add(new Ellipse { Width = 2 * r, Height = 2 * r, Stroke = s, StrokeThickness = w }, cx - r, cy - r);
        Circle(363, 185, 22, line); Circle(363, 185, 14, dim, 1.5);          // left stick
        Circle(490, 245, 22, line); Circle(490, 245, 14, dim, 1.5);          // right stick
        Add(P("M 8,0 L 20,0 L 20,8 L 28,8 L 28,20 L 20,20 L 20,28 L 8,28 L 8,20 L 0,20 L 0,8 L 8,8 Z", line), 394, 231);   // D-pad
        foreach (var (b, x, y) in new[] { ("Y", 536.0, 162.0), ("X", 513.0, 185.0), ("B", 559.0, 185.0), ("A", 536.0, 208.0) })
        {
            var col = b switch { "A" => "#5fbf5f", "B" => "#e05a5a", "X" => "#5a8fe0", _ => "#e0c25a" };
            Circle(x, y, 10, Br(col));
            Add(new TextBlock { Text = b, FontSize = 10, FontWeight = FontWeight.Bold, Foreground = Br(col), Width = 20, TextAlignment = TextAlignment.Center }, x - 10, y - 7);
        }
        Circle(423, 182, 7, line, 1.5); Circle(478, 182, 7, line, 1.5);     // View, Menu
        Circle(450, 150, 13, line, 1.5);                                     // Xbox button
        Add(new TextBlock { Text = "L", FontSize = 9, Foreground = dim }, 360, 155);
        Add(new TextBlock { Text = "R", FontSize = 9, Foreground = dim }, 487, 215);

        // a menu per button, with a leader line to it
        var acts = Keymap.Actions.Where(a => a.PadOk).ToList();
        var items = new List<string> { "—" }.Concat(acts.Select(a => a.Label)).ToList();
        var combos = new Dictionary<string, ComboBox>();
        bool sync = false;
        var left = XboxSpots.Where(s => !s.right).ToList(); var right = XboxSpots.Where(s => s.right).ToList();
        foreach (var (side, list) in new[] { (false, left), (true, right) })
            for (int i = 0; i < list.Count; i++)
            {
                var (btn, bx, by, _) = list[i];
                double rowY = 4 + i * 58, boxX = side ? CanvasW - 250 : 0;
                Add(new TextBlock { Text = Keymap.PadLabel(btn), FontSize = 11, FontWeight = FontWeight.SemiBold, Foreground = Br("#95b7e6") }, boxX, rowY);
                var cb = new ComboBox { ItemsSource = items, Width = 250, FontSize = 11.5 };
                var b = btn;
                cb.SelectionChanged += async (_, _) =>
                {
                    if (sync) return;
                    // another action on the safety button, or none, leaves the controller without one
                    if (_pp.GetValueOrDefault("jog_safety") == b && !await NoSafety("controller")) { _renderPad(); return; }
                    foreach (var a in acts.Where(a => _pp.GetValueOrDefault(a.Id) == b)) _pp[a.Id] = "";
                    if (cb.SelectedIndex > 0) _pp[acts[cb.SelectedIndex - 1].Id] = b;
                    _renderPad(); Dirty();
                };
                Add(cb, boxX, rowY + 16);
                combos[btn] = cb;
                double lx = side ? boxX - 4 : boxX + 254, ly = rowY + 32;
                Add(new Line { StartPoint = new Point(lx, ly), EndPoint = new Point(bx, by), Stroke = Br("#5791db"), StrokeThickness = 1.2 });
                Add(new Ellipse { Width = 6, Height = 6, Fill = Br("#5791db") }, bx - 3, by - 3);
            }
        _renderPad = () =>
        {
            sync = true;
            foreach (var (btn, cb) in combos)
            {
                var i = acts.FindIndex(a => _pp.GetValueOrDefault(a.Id) == btn);
                cb.SelectedIndex = i + 1;
            }
            sync = false;
        };
        _renderPad();
        return canvas;
    }
}
