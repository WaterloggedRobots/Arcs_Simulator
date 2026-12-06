using System.Globalization;
using System.Text.Json.Nodes;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Layout;
using Avalonia.Media;
using static ArcsSim.Desktop.Backend;

namespace ArcsSim.Desktop.Dialogs;

/// <summary>Edit > Preferences (index.html's #ctrlSettings): Robot Settings, Simulator, Path Bake, Developer Mode.</summary>
public sealed class PreferencesWindow : Window
{
    static IBrush Br(string c) => new SolidColorBrush(Color.Parse(c));
    readonly Dictionary<string, Control> _panes = new();
    readonly Dictionary<string, Button> _tabs = new();
    JsonObject _st = new();
    readonly ContentControl _main = new();

    public PreferencesWindow()
    {
        Title = "Preferences"; Icon = App.Icon;
        Width = 640; Height = 600; CanResize = false;
        WindowStartupLocation = WindowStartupLocation.CenterOwner;
        Background = Br("#2a2b31");
        Opened += async (_, _) => { _st = (await Get("/api/settings"))["settings"] as JsonObject ?? new(); Build(); };
    }

    void Build()
    {
        var side = new StackPanel { Width = 170, Spacing = 2, Margin = new Thickness(0, 0, 12, 0) };
        foreach (var (id, label, pane) in new[] { ("robot", "Robot Settings", RobotPane()), ("sim", "Simulator", SimPane()), ("bake", "Path Bake", BakePane()), ("dev", "Developer Mode", DevPane()) })
        {
            var b = new Button { Content = label, HorizontalAlignment = HorizontalAlignment.Stretch, HorizontalContentAlignment = HorizontalAlignment.Left, Padding = new Thickness(10, 7) };
            b.Classes.Add("htab");
            b.CornerRadius = new CornerRadius(5);
            b.FontSize = 12.5;
            b.Click += (_, _) => Show(id);
            _tabs[id] = b; side.Children.Add(b);
            _panes[id] = new ScrollViewer { Content = pane };
        }
        var ok = new Button { Content = "OK", Width = 90, Height = 32, HorizontalAlignment = HorizontalAlignment.Right };
        ok.Classes.Add("act"); ok.Classes.Add("play");
        ok.Click += (_, _) => Close();
        var main = new DockPanel();
        DockPanel.SetDock(ok, Dock.Bottom); main.Children.Add(ok); main.Children.Add(_main);
        var body = new DockPanel { Margin = new Thickness(16) };
        DockPanel.SetDock(side, Dock.Left);
        body.Children.Add(side); body.Children.Add(main);
        Content = new DockPanel
        {
            Children = { Top(new TextBlock { Text = "Preferences", FontSize = 15, FontWeight = FontWeight.SemiBold, Margin = new Thickness(16, 14, 16, 0) }), body },
        };
        Show("robot");
    }

    static Control Top(Control c) { DockPanel.SetDock(c, Dock.Top); return c; }

    void Show(string id)
    {
        foreach (var (k, b) in _tabs) b.Classes.Set("on", k == id);
        _main.Content = _panes[id];
    }

    static TextBlock Label(string t) => new() { Text = t, FontSize = 12.5, Foreground = Br("#c8c8cf"), Margin = new Thickness(0, 10, 0, 4) };
    static TextBlock Note(string t) => new() { Text = t, FontSize = 11, Foreground = Br("#8a8a92"), TextWrapping = TextWrapping.Wrap, Margin = new Thickness(0, 4, 0, 0) };
    static TextBlock Head(string t) => new() { Text = t, FontSize = 13, FontWeight = FontWeight.SemiBold, Margin = new Thickness(0, 14, 0, 0), Foreground = Br("#e8e8ea") };

    async Task Save(JsonObject changes)
    {
        var r = await Call("/api/settings", changes);
        if (r["settings"] is JsonObject s) _st = s;
    }

    TextBox Num(string key, double def, Func<double, JsonObject> changes = null)
    {
        var tb = new TextBox { Text = Settings.Num(_st, key, def).ToString(CultureInfo.InvariantCulture) };
        async void Commit()
        {
            if (!double.TryParse(tb.Text, NumberStyles.Float, CultureInfo.InvariantCulture, out var v)) return;
            await Save(changes?.Invoke(v) ?? new JsonObject { [key] = v });
        }
        tb.LostFocus += (_, _) => Commit();
        tb.KeyDown += (_, e) => { if (e.Key == Avalonia.Input.Key.Enter) Commit(); };
        return tb;
    }

    Control Toggle(string key, bool def)
    {
        var sw = new ToggleSwitch { IsChecked = Settings.Bool(_st, key, def) };
        sw.IsCheckedChanged += async (_, _) => await Save(new JsonObject { [key] = sw.IsChecked == true });
        return new StackPanel { Orientation = Orientation.Horizontal, Spacing = 4, Children = { new TextBlock { Text = "Off", VerticalAlignment = VerticalAlignment.Center, Foreground = Br("#9a9aa3") }, sw, new TextBlock { Text = "On", VerticalAlignment = VerticalAlignment.Center } } };
    }

    Control RobotPane()
    {
        var sp = new StackPanel();
        var models = (_st["robot_models"] as JsonArray ?? new()).OfType<JsonObject>().Select(m => Str(m["id"])).ToList();
        var model = new ComboBox { ItemsSource = models, SelectedItem = Str(_st["robot_model"]), HorizontalAlignment = HorizontalAlignment.Stretch };
        model.SelectionChanged += async (_, _) =>
        {
            var id = model.SelectedItem?.ToString();
            if (id == null || id == Str(_st["robot_model"])) return;
            var r = await Call("/api/robot_model", new JsonObject { ["id"] = id });
            if (B(r["needs_confirm"]))
            {
                if (!await Dialogs.Confirm(this, "Switch robot type?", $"This will delete all {D(r["waypoints"]):0} timeline waypoints. Saved points are kept.")) { model.SelectedItem = Str(_st["robot_model"]); return; }
                r = await Call("/api/robot_model", new JsonObject { ["id"] = id, ["confirm"] = true });
            }
            if (r["settings"] is JsonObject s) _st = s;
            _st["robot_model"] = id;
        };
        sp.Children.Add(Label("Robot type")); sp.Children.Add(model);
        sp.Children.Add(Note("URDF from aubo_description. Changing the type reloads the arm (timeline waypoints are cleared after a confirm)."));
        var ip = new TextBox { Text = Str(_st["robot_ip"]) ?? "" };
        ip.LostFocus += async (_, _) => await Save(new JsonObject { ["robot_ip"] = ip.Text?.Trim() });
        sp.Children.Add(Label("Robot IP")); sp.Children.Add(ip);
        sp.Children.Add(Label("Port")); sp.Children.Add(Num("robot_port", 30004, v => new JsonObject { ["robot_port"] = (int)v }));
        sp.Children.Add(Note("The app reconnects to the new address on its own."));

        sp.Children.Add(Head("Joint limits"));
        var vel = Settings.Arr(_st, "joint_vel_deg", new double[] { 223, 223, 223, 267, 267, 267 });
        var acc = Settings.Arr(_st, "joint_acc_deg", new double[] { 496, 496, 496, 594, 594, 594 });
        var grid = new Grid { ColumnDefinitions = new ColumnDefinitions("40,*,8,*"), Margin = new Thickness(0, 6, 0, 0) };
        grid.RowDefinitions.Add(new RowDefinition(GridLength.Auto));
        void Cell(Control c, int r, int col) { Grid.SetRow(c, r); Grid.SetColumn(c, col); grid.Children.Add(c); }
        Cell(new TextBlock { Text = "Speed (°/s)", FontSize = 11, Foreground = Br("#9a9aa3") }, 0, 1);
        Cell(new TextBlock { Text = "Accel (°/s²)", FontSize = 11, Foreground = Br("#9a9aa3") }, 0, 3);
        var vBoxes = new TextBox[6]; var aBoxes = new TextBox[6];
        async void CommitLimits()
        {
            double P(TextBox t, double d) => double.TryParse(t.Text, NumberStyles.Float, CultureInfo.InvariantCulture, out var v) ? v : d;
            await Save(new JsonObject
            {
                ["joint_vel_deg"] = new JsonArray(vBoxes.Select((t, i) => (JsonNode)P(t, vel[i])).ToArray()),
                ["joint_acc_deg"] = new JsonArray(aBoxes.Select((t, i) => (JsonNode)P(t, acc[i])).ToArray()),
            });
        }
        for (int i = 0; i < 6; i++)
        {
            grid.RowDefinitions.Add(new RowDefinition(GridLength.Auto));
            Cell(new TextBlock { Text = $"J{i + 1}", VerticalAlignment = VerticalAlignment.Center }, i + 1, 0);
            vBoxes[i] = new TextBox { Text = vel[i].ToString(CultureInfo.InvariantCulture), Margin = new Thickness(0, 2) };
            aBoxes[i] = new TextBox { Text = acc[i].ToString(CultureInfo.InvariantCulture), Margin = new Thickness(0, 2) };
            vBoxes[i].LostFocus += (_, _) => CommitLimits(); aBoxes[i].LostFocus += (_, _) => CommitLimits();
            Cell(vBoxes[i], i + 1, 1); Cell(aBoxes[i], i + 1, 3);
        }
        sp.Children.Add(grid);
        sp.Children.Add(Label("Move robot to pose linear speed (m/s)")); sp.Children.Add(Num("hold_lin_mps", 0.05));
        sp.Children.Add(Label("Preview speed (m/s)")); sp.Children.Add(Num("preview_mps", 0.1));
        return sp;
    }

    Control SimPane()
    {
        var sp = new StackPanel();
        sp.Children.Add(Head("Offline Mode"));
        var opts = new[] { ("backup", "Use Backup IK"), ("robot", "Use Aubo IK while connected") };
        var ik = new ComboBox { ItemsSource = opts.Select(o => o.Item2).ToList(), HorizontalAlignment = HorizontalAlignment.Stretch };
        ik.SelectedIndex = Math.Max(0, Array.FindIndex(opts, o => o.Item1 == Str(_st["ik_pref"])));
        ik.SelectionChanged += async (_, _) => await Save(new JsonObject { ["ik_pref"] = opts[Math.Max(0, ik.SelectedIndex)].Item1 });
        sp.Children.Add(Label("Offline IK")); sp.Children.Add(ik);
        sp.Children.Add(Note("Use Backup IK: the app's own solver. Aubo IK: the controller's GetIK while the arm is connected."));
        sp.Children.Add(Head("Ghost Models"));
        sp.Children.Add(Label("Ghosts on the real side")); sp.Children.Add(Toggle("real_ghosts", true));
        return sp;
    }

    Control BakePane()
    {
        var sp = new StackPanel();
        sp.Children.Add(Head("Sample Points"));
        sp.Children.Add(Label("Bake spacing (m)")); sp.Children.Add(Num("spacing", 0.05));
        sp.Children.Add(Head("Smoothen Speed"));
        sp.Children.Add(Label("Smooth path upload")); sp.Children.Add(Toggle("smooth_buffer", true));
        sp.Children.Add(Label("Carry speed through keyframes")); sp.Children.Add(Toggle("flow_timing", true));
        sp.Children.Add(Label("Speed up / slow down at the path's ends (s)")); sp.Children.Add(Num("end_decel_s", 0.5));
        sp.Children.Add(Label("IK every 10 ms at bake")); sp.Children.Add(Toggle("dense_ik", true));
        sp.Children.Add(Note("Dense IK is saved for the Python app; the C# edition does not run it yet."));
        return sp;
    }

    Control DevPane()
    {
        var sp = new StackPanel();
        sp.Children.Add(Label("Developer Mode")); sp.Children.Add(Toggle("dev_mode", false));
        sp.Children.Add(Note("Settings file: " + AppPaths.SettingsPath));
        return sp;
    }
}

/// <summary>View > Console: the app's log lines (the page's console panel).</summary>
public sealed class ConsoleWindow : Window
{
    static ConsoleWindow _open;
    readonly TextBox _text = new() { IsReadOnly = true, AcceptsReturn = true, FontFamily = new FontFamily("Consolas, Menlo, monospace"), FontSize = 11.5, TextWrapping = TextWrapping.NoWrap };
    long _after;

    public static void ShowFor(Window owner)
    {
        if (_open != null) { _open.Activate(); return; }
        _open = new ConsoleWindow { Icon = App.Icon };
        _open.Closed += (_, _) => _open = null;
        _open.Show(owner);
    }

    ConsoleWindow()
    {
        Title = "Console"; Width = 820; Height = 460;
        Background = new SolidColorBrush(Color.Parse("#16171b"));
        Content = new ScrollViewer { Content = _text };
        var timer = new Avalonia.Threading.DispatcherTimer(TimeSpan.FromMilliseconds(500), Avalonia.Threading.DispatcherPriority.Background, (_, _) => Pump());
        timer.Start();
        Closed += (_, _) => timer.Stop();
        Pump();
    }

    void Pump()
    {
        var rows = Log.After(_after);
        if (rows.Count == 0) return;
        _after = rows[^1].id;
        var sb = new System.Text.StringBuilder(_text.Text ?? "");
        foreach (var r in rows) sb.Append(DateTimeOffset.FromUnixTimeMilliseconds((long)(r.ts * 1000)).ToLocalTime().ToString("HH:mm:ss ")).AppendLine(r.text);
        _text.Text = sb.ToString();
        _text.CaretIndex = _text.Text.Length;
    }
}
