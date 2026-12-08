using System.Globalization;
using System.Text.Json.Nodes;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Layout;
using Avalonia.Media;
using static ArcsSim.Desktop.Backend;

namespace ArcsSim.Desktop.Dialogs;

/// <summary>Edit > Preferences (index.html's #ctrlSettings): Robot Settings, Simulator, Path Bake, Controller, Timeline, Real Time Motion, Language, Developer Mode.</summary>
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
        Width = 720; Height = 640; CanResize = false;
        WindowStartupLocation = WindowStartupLocation.CenterOwner;
        Background = Br("#2a2b31");
        Opened += async (_, _) => { _st = (await Get("/api/settings"))["settings"] as JsonObject ?? new(); Build(); };
    }

    void Build()
    {
        var side = new StackPanel { Width = 170, Spacing = 2, Margin = new Thickness(0, 0, 12, 0) };
        foreach (var (id, label, pane) in new[] { ("robot", "Robot Settings", RobotPane()), ("sim", "Simulator", SimPane()), ("bake", "Path Bake", BakePane()), ("pad", "Controller", PadPane()), ("rtm", "Real Time Motion", RtmPane()), ("app", "App", AppPane()), ("lang", "Language", LangPane()), ("dev", "Developer Mode", DevPane()) })
        {
            object content = label;
            if (id == "lang")
            {
                var lg = new Grid { ColumnDefinitions = new ColumnDefinitions("*,Auto") };
                var ico = Globe(); Grid.SetColumn(ico, 1);
                lg.Children.Add(new TextBlock { Text = label, VerticalAlignment = VerticalAlignment.Center });
                lg.Children.Add(ico);
                content = lg;
            }
            var b = new Button { Content = content, HorizontalAlignment = HorizontalAlignment.Stretch, HorizontalContentAlignment = id == "lang" ? HorizontalAlignment.Stretch : HorizontalAlignment.Left, Padding = new Thickness(10, 7) };
            b.Classes.Add("htab");
            b.CornerRadius = new CornerRadius(5);
            b.FontSize = 12.5;
            b.Click += (_, _) => Show(id);
            _tabs[id] = b; side.Children.Add(b);
            _panes[id] = new ScrollViewer { Content = pane, Padding = new Thickness(0, 0, 14, 0) };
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

    /// <summary>The page's wireframe globe beside Language (circle, meridian ellipse, three parallels).</summary>
    static Control Globe() => new Avalonia.Controls.Shapes.Path
    {
        Data = Geometry.Parse("M3,12 A9,9 0 1 1 21,12 A9,9 0 1 1 3,12 Z M8,12 A4,9 0 1 1 16,12 A4,9 0 1 1 8,12 Z M3,12 L21,12 M4.6,7.5 L19.4,7.5 M4.6,16.5 L19.4,16.5"),
        Stroke = Br("#c8c8cf"), StrokeThickness = 1.6, Width = 14, Height = 14, Stretch = Stretch.Uniform,
        VerticalAlignment = VerticalAlignment.Center,
    };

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

    TextBox Num(string key, double def, Func<double, JsonObject> changes = null, string tip = null)
    {
        var tb = new TextBox { Text = Settings.Num(_st, key, def).ToString(CultureInfo.InvariantCulture) };
        if (tip != null) ToolTip.SetTip(tb, tip);
        async void Commit()
        {
            if (!double.TryParse(tb.Text, NumberStyles.Float, CultureInfo.InvariantCulture, out var v)) return;
            await Save(changes?.Invoke(v) ?? new JsonObject { [key] = v });
        }
        tb.LostFocus += (_, _) => Commit();
        tb.KeyDown += (_, e) => { if (e.Key == Avalonia.Input.Key.Enter) Commit(); };
        return tb;
    }

    Control Toggle(string key, bool def, string tip = null)
    {
        var sw = new ToggleSwitch { IsChecked = Settings.Bool(_st, key, def), OnContent = "", OffContent = "" };
        sw.IsCheckedChanged += async (_, _) => await Save(new JsonObject { [key] = sw.IsChecked == true });
        if (tip != null) ToolTip.SetTip(sw, tip);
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
        sp.Children.Add(Label("Preview speed (m/s)")); sp.Children.Add(Num("preview_mps", 0.1));
        return sp;
    }

    Control SimPane()
    {
        var sp = new StackPanel();
        sp.Children.Add(Head("Path Window"));
        sp.Children.Add(Label("Path window radius (s)")); sp.Children.Add(Num("path_window_radius", 1));
        sp.Children.Add(Label("Afterburner"));
        sp.Children.Add(Label("Burner duration (s)")); sp.Children.Add(Num("burner_duration", 2));
        sp.Children.Add(Note("Path Window (the switch in the 3D view) hides the path within this many seconds of the playhead. Afterburner: the real tool's trail over the last Burner duration seconds."));
        sp.Children.Add(Head("Offline Mode"));
        var opts = new[] { ("backup", "Use Backup IK"), ("always_aubo", "Always use Aubo IK") };
        var ik = new ComboBox { ItemsSource = opts.Select(o => o.Item2).ToList(), HorizontalAlignment = HorizontalAlignment.Stretch };
        var cur = Str(_st["ik_pref"]);
        ik.SelectedIndex = cur is "always_aubo" or "robot" ? 1 : 0;
        ik.SelectionChanged += async (_, _) => await Save(new JsonObject { ["ik_pref"] = opts[Math.Max(0, ik.SelectedIndex)].Item1 });
        sp.Children.Add(Label("Offline IK")); sp.Children.Add(ik);
        sp.Children.Add(Note("Always use Aubo IK: sim cursor drag and bake IK need a connected arm. Use Backup IK: local solver only while disconnected. Reconnect clears the bake."));
        sp.Children.Add(Head("Ghost Models"));
        sp.Children.Add(Label("Ghosts on the real side")); sp.Children.Add(Toggle("real_ghosts", true, "Show see-through copies of what rides on the Sim Arm Cursor on the Real Arm Cursor (Real Gimbal Cursors always show)"));
        sp.Children.Add(Note("Objects on the Sim Arm Cursor are mirrored onto the Real Arm Cursor (or onto \"Robot Not Connected\" while the robot is offline). Ghosts are the mirrored objects that have no real cursor of their own."));
        return sp;
    }

    Control BakePane()
    {
        var sp = new StackPanel();
        sp.Children.Add(Head("Sample Points"));
        sp.Children.Add(Label("Bake spacing (m)")); sp.Children.Add(Num("spacing", 0.05));
        sp.Children.Add(Label("Auto Sample")); sp.Children.Add(Toggle("auto_sample", false, "Run Auto Sample when baking"));
        sp.Children.Add(Head("Smoothen Speed"));
        sp.Children.Add(Label("Smooth path upload")); sp.Children.Add(Toggle("smooth_buffer", true, "Join the baked samples with a smooth curve (continuous speed and acceleration, pauses kept still) for the arm's path buffer. Off: straight lines between samples, as before"));
        sp.Children.Add(Label("Carry speed through keyframes")); sp.Children.Add(Toggle("flow_timing", true, "Auto transition spans only: the speed at each keyframe is the mean of the two spans either side (no sudden speed change at keyframes); each span still takes exactly its time. Off: each Auto span runs at one constant speed between its ramps"));
        sp.Children.Add(Label("Speed up / slow down at the path's ends and pauses (s)")); sp.Children.Add(Num("end_decel_s", 0.5, null, "Auto transition spans only: the tool speeds up from rest over this many seconds at the path's start and after each pause (two keyframes in a row at one pose), and slows to a stop over this many seconds before each pause and the path's end, instead of starting and stopping at full speed. 0: no ramps"));
        sp.Children.Add(Label("Smooth blocks")); sp.Children.Add(Toggle("smooth_blocks", true, "The purple Smooth blocks on the speed track's inner keyframes, and the keyframe Smooth they set. Off: blocks hidden and no keyframe is smoothed (each keyframe keeps its Smooth for when this is on again)"));
        sp.Children.Add(Label("IK every 10 ms at bake")); sp.Children.Add(Toggle("dense_ik", true, "After the bake, solve the arm's joints every 10 ms along the path (aimed like the samples) for Simulate and the upload. A point that won't solve is skipped. Off: only the baked samples"));
        sp.Children.Add(Head("Timeline"));
        sp.Children.Add(Label("Grid spacing (s)")); sp.Children.Add(Num("grid_spacing", 0.01, v => new JsonObject { ["grid_spacing"] = Math.Max(0.001, v) }));
        sp.Children.Add(Note("Snapping uses the grid the timeline draws at its zoom; this step is the fallback before it is drawn."));
        return sp;
    }

    Control PadPane()
    {
        var sp = new StackPanel();
        var dev = new TextBlock { FontSize = 12, Foreground = Br("#e8e8ea"), TextWrapping = TextWrapping.Wrap, Margin = new Thickness(0, 0, 0, 4) };
        dev.Classes.Add("noi18n");
        var binds = new Grid { ColumnDefinitions = new ColumnDefinitions("150,*"), Margin = new Thickness(0, 6, 0, 0) };
        void Render(JsonObject d)
        {
            var c = d?["controller"] as JsonObject ?? new();
            bool on = c["connected"] is JsonNode n && (bool)n;
            dev.Text = on ? $"{Str(c["name"])} — {Str(c["type"]) ?? "controller"}, via {Str(c["backend"]) ?? "SDL"}"
                : I18n.T("No controller connected") + (string.IsNullOrEmpty(Str(c["error"])) ? "" : $" ({Str(c["error"])})") + (string.IsNullOrEmpty(Str(c["seen"])) ? "" : ". SDL sees: " + Str(c["seen"]));
            var L = c["labels"] as JsonObject ?? new();
            string Lb(string k, string def) => Str(L[k]) ?? def;
            var rows = new[]
            {
                ("Left stick", "up +x, left +y"),
                ($"{Lb("L1", "L1")} / {Lb("L2", "L2")}", "+z / -z"),
                ("Right stick", "left +roll (about x), up +pitch (about y)"),
                ($"{Lb("R1", "R1")} / {Lb("R2", "R2")}", "+yaw / -yaw (about z)"),
                (Lb("A", "A"), "add a waypoint from the cursor the controller drives (Sim / Real)"),
                (Lb("B", "B"), "delete the selected waypoint(s), else the one on the playhead"),
                (Lb("X", "X"), "Bake"),
                (Lb("Y", "Y"), "Sim: Simulate, Pause / Resume while playing. Real: Upload, then hold to move to the start, then Run; Stop while running"),
                ("D-pad left / right", "playhead back / on one timeline mark (hold to keep moving)"),
                ("D-pad up / down", "zoom the timeline in / out around the playhead (hold to keep zooming)"),
                (Lb("BACK", "View") + " (hold)", "move the real arm to the sim pose"),
                (Lb("START", "Menu"), "switch between the Sim bot and the Real bot"),
            };
            binds.Children.Clear(); binds.RowDefinitions.Clear();
            for (int i = 0; i < rows.Length; i++)
            {
                binds.RowDefinitions.Add(new RowDefinition(GridLength.Auto));
                var a = new TextBlock { Text = rows[i].Item1, FontSize = 11.5, Foreground = Br("#c8c8cf"), Margin = new Thickness(0, 2) };
                var b = new TextBlock { Text = rows[i].Item2, FontSize = 11.5, Foreground = Br("#9a9aa3"), TextWrapping = TextWrapping.Wrap, Margin = new Thickness(0, 2) };
                Grid.SetRow(a, i); Grid.SetRow(b, i); Grid.SetColumn(b, 1);
                binds.Children.Add(a); binds.Children.Add(b);
            }
        }
        Render(null);
        _ = Get("/api/controller").ContinueWith(t => Avalonia.Threading.Dispatcher.UIThread.Post(() => Render(t.Result)));
        sp.Children.Add(Label("Game controller")); sp.Children.Add(dev);
        sp.Children.Add(Note("Xbox or PlayStation (4 / 5) controller on this PC, by USB or wireless. The first one found is used; turn it on or plug it in at any time."));
        sp.Children.Add(binds);
        sp.Children.Add(new Border { Height = 1, Background = Br("#2a2b32"), Margin = new Thickness(0, 12) });
        sp.Children.Add(Label("Stick speed (m/s)")); sp.Children.Add(Num("deck_lin_mps", 0.1, v => new JsonObject { ["deck_lin_mps"] = Math.Clamp(v, 0.001, 0.5) }));
        sp.Children.Add(Label("Rotation speed (°/s)")); sp.Children.Add(Num("deck_rot_dps", 20, v => new JsonObject { ["deck_rot_dps"] = Math.Max(0.1, v) }));
        sp.Children.Add(Label("Real ramp time (s)")); sp.Children.Add(Num("deck_ramp_s", 0.5, v => new JsonObject { ["deck_ramp_s"] = Math.Clamp(v, 0.05, 3) }));
        var jogs = new[] { "servoJoint", "speedLine", "speedJoint" };
        var jog = new ComboBox { ItemsSource = jogs, HorizontalAlignment = HorizontalAlignment.Stretch };
        jog.Classes.Add("noi18n");
        jog.SelectedIndex = Math.Max(0, Array.IndexOf(jogs, Settings.Str(_st, "deck_real_jog", "servoJoint")));
        jog.SelectionChanged += async (_, _) => await Save(new JsonObject { ["deck_real_jog"] = jogs[Math.Max(0, jog.SelectedIndex)] });
        sp.Children.Add(Label("Real jog command")); sp.Children.Add(jog);
        sp.Children.Add(Note("Shared with the Steam Deck edition. Speeds are at full tilt; Real ramp time is how long the real arm takes to reach full speed and to stop."));
        return sp;
    }

    // Real Time Motion: settings.live_tuning (key, label, tooltip); presets as on the page
    static readonly (string group, (string k, string label, string tip, string[] opts)[] rows)[] RtmRows =
    {
        ("Target", new[] {
            ("smooth_s", "Target smoothing (s)", "Low-pass time constant on the followed target (0 = none). Higher hides jitter, adds lag.", (string[])null),
            ("deadband_mm", "Target deadband (mm)", "The target is held while it moves less than this (0 = none).", null),
            ("predict_s", "Target prediction (s)", "Between the target's updates (a camera target changes at the camera's frame rate) it is carried on at its speed this long, so the aim moves smoothly instead of in steps (0 = none).", null) }),
        ("Aim", new[] {
            ("aim_deadband_deg", "Aim deadband (°)", "Aim changes smaller than this are ignored; past it the aim follows at that distance (0 = none).", (string[])null),
            ("aim_response_s", "Aim response time (s)", "The turn is at most what is left per this time: higher eases in, lower reacts sooner (0 = only the limits below).", null),
            ("turn_dps", "Aim turn speed (°/s)", "Fastest turn of the aim.", null),
            ("turn_acc", "Aim turn acceleration (°/s²)", "How fast the turn speeds up and slows down.", null),
            ("aim_solver", "Aim solver", "Wrist first: points the lens with the wrist (J4-J6) before the base, shoulder and elbow, lets the tool drift a little and corrects the horizon gently, so small aim changes don't move all six joints. Exact pose: holds the baked position and a level horizon exactly (every correction spreads over all six joints).", new[] { "Exact pose", "Wrist first" }),
            ("aim_hold_mm", "Position give (mm)", "Wrist first: how far the tool may drift from the baked path to keep the aim with the wrist (mm). More gives J2 / J3 less to do.", null),
            ("horizon_s", "Horizon correction (s)", "Wrist first: how gently the camera's horizon is brought back level (time constant, s). Holding it exactly level turned J6 a lot for small aim changes, so target jitter became J6 swings; longer is smoother but the image may tilt a little more for a moment (0 = exact).", null),
            ("horizon_dead_deg", "Horizon deadband (°)", "Wrist first: horizon tilts smaller than this are left alone (deg).", null) }),
        ("Joints", new[] {
            ("joint_smooth_s", "Joint smoothing (s)", "Time constant of the joints' filter after the IK (0 = none).", (string[])null),
            ("joint_dps", "Joint speed cap (°/s)", "Fastest joint change the aim may add on top of the baked path (a streamed Run also checks each point against it).", null),
            ("joint_acc", "Joint acceleration cap (°/s²)", "Acceleration of that change.", null) }),
        ("Streamed Run (trackJoint)", new[] {
            ("aim_hz", "Aim answers per second", "How many times per second of path the aim is solved, at evenly spaced times; the joints follow a smooth curve through the answers. Higher reacts sooner but computes more (which can slow the points going out).", (string[])null),
            ("stream_process", "Sender", "Send the points over a connection of their own to the controller (a second TCP session over the same cable), so the app's joint reads and moves never queue behind them. Falls back to the app's connection if it can't connect. Takes effect at the next Upload.", new[] { "In the app", "Own connection" }),
            ("track_smooth", "trackJoint smooth scale", "trackJoint's smooth_scale (0 to 1).", null),
            ("track_delay", "trackJoint delay scale", "trackJoint's delay_scale (lower = less controller lag).", null) }),
    };

    static readonly Dictionary<string, JsonObject> RtmPresets = new()
    {
        ["low"] = new() { ["smooth_s"] = 0.02, ["deadband_mm"] = 0, ["predict_s"] = 0.1, ["aim_deadband_deg"] = 0.05, ["aim_response_s"] = 0.05, ["joint_smooth_s"] = 0.01, ["aim_hz"] = 20 },
        ["smooth"] = new() { ["smooth_s"] = 0.5, ["deadband_mm"] = 5, ["aim_deadband_deg"] = 2, ["aim_response_s"] = 0.8, ["turn_dps"] = 20, ["turn_acc"] = 40, ["joint_smooth_s"] = 0.15, ["aim_hz"] = 10, ["aim_solver"] = 1, ["aim_hold_mm"] = 20, ["horizon_s"] = 1.5, ["horizon_dead_deg"] = 2 },
    };

    // What raising each value does, like gear stats in a game (index.html RTM_FX):
    // word, arrows (1 up, 2 a lot up, -1 / -2 down), a gain (true) or a cost
    static readonly Dictionary<string, (string w, int n, bool good)[]> RtmFx = new()
    {
        ["smooth_s"] = new[] { ("Jitter", -2, true), ("Lag", 1, false) },
        ["deadband_mm"] = new[] { ("Jitter", -1, true), ("Accuracy", -1, false) },
        ["predict_s"] = new[] { ("Stepping", -1, true), ("Overshoot", 1, false) },
        ["aim_deadband_deg"] = new[] { ("Jitter", -2, true), ("Accuracy", -2, false) },
        ["aim_response_s"] = new[] { ("Smoothness", 2, true), ("Lag", 2, false) },
        ["turn_dps"] = new[] { ("Speed", 1, true), ("Smoothness", -1, false) },
        ["turn_acc"] = new[] { ("Snap", 1, true), ("Smoothness", -1, false) },
        ["aim_hold_mm"] = new[] { ("Smoothness", 1, true), ("Drift", 1, false) },
        ["horizon_s"] = new[] { ("Smoothness", 1, true), ("Tilt", 1, false) },
        ["horizon_dead_deg"] = new[] { ("Smoothness", 1, true), ("Tilt", 1, false) },
        ["joint_smooth_s"] = new[] { ("Smoothness", 1, true), ("Lag", 1, false) },
        ["joint_dps"] = new[] { ("Speed", 1, true), ("Safety", -1, false) },
        ["joint_acc"] = new[] { ("Snap", 1, true), ("Smoothness", -1, false) },
        ["aim_hz"] = new[] { ("Lag", -1, true), ("Load", 1, false) },
        ["track_smooth"] = new[] { ("Smoothness", 1, true), ("Lag", 1, false) },
        ["track_delay"] = new[] { ("Smoothness", 1, true), ("Lag", 1, false) },
    };

    // Choices: the effect of the option picked (index 1 = value 1)
    static readonly Dictionary<string, (string w, int n, bool good)[][]> RtmFxChoice = new()
    {
        ["aim_solver"] = new[] { new[] { ("Accuracy", 2, true), ("Shake", 1, false) }, new[] { ("Smoothness", 2, true), ("Accuracy", -1, false) } },
        ["stream_process"] = new[] { new[] { ("Steadiness", -2, false) }, new[] { ("Steadiness", 2, true), ("Startup", 1, false) } },
    };

    static Control FxLine(string lead, (string w, int n, bool good)[] list)
    {
        var wp = new WrapPanel { Margin = new Thickness(0, -1, 0, 7) };
        wp.Children.Add(new TextBlock { Text = lead, FontSize = 10.5, Foreground = Br("#6e6f78"), Margin = new Thickness(0, 0, 4, 0) });
        foreach (var (w, n, good) in list)
        {
            var arrow = n switch { 2 => "⇈", 1 => "↑", -1 => "↓", -2 => "⇊", _ => "" };
            wp.Children.Add(new StackPanel
            {
                Orientation = Orientation.Horizontal, Margin = new Thickness(0, 0, 10, 0),
                Children =
                {
                    new TextBlock { Text = w, FontSize = 10.5, Foreground = Br("#8a8a92") },
                    new TextBlock { Text = arrow, FontSize = 10.5, FontWeight = FontWeight.SemiBold, Foreground = Br(good ? "#4cc38a" : "#e5484d"), Margin = new Thickness(2, 0, 0, 0) },
                },
            });
        }
        return wp;
    }

    readonly Dictionary<string, Action> _rtmRefresh = new();

    double Rtm(string k)
    {
        var lt = _st["live_tuning"] as JsonObject ?? new();
        var defs = _st["live_tuning_defaults"] as JsonObject ?? Settings.LiveTuningDefaults();
        return Settings.Num(lt, k, Settings.Num(defs, k, 0));
    }

    async Task SaveRtm(JsonObject patch)
    {
        await Save(new JsonObject { ["live_tuning"] = patch });
        foreach (var r in _rtmRefresh.Values) r();
    }

    Control RtmPane()
    {
        var sp = new StackPanel();
        sp.Children.Add(new TextBlock { Text = "Look At Live (Simulate and the streamed Run) and the Sim Arm Cursor's own Look At. Changes apply at once, also during a run. Hover a field for what it does.", FontSize = 11, Foreground = Br("#8a8a92"), TextWrapping = TextWrapping.Wrap, Margin = new Thickness(0, 0, 0, 6) });
        var presets = new StackPanel { Orientation = Orientation.Horizontal, Spacing = 6 };
        foreach (var (id, label) in new[] { ("low", "Least lag"), ("default", "Defaults"), ("smooth", "Smoothest") })
        {
            var b = new Button { Content = label, Padding = new Thickness(12, 5) };
            b.Click += async (_, _) => await SaveRtm(id == "default" ? (_st["live_tuning_defaults"] as JsonObject ?? Settings.LiveTuningDefaults()).DeepClone().AsObject() : RtmPresets[id].DeepClone().AsObject());
            presets.Children.Add(b);
        }
        sp.Children.Add(presets);
        foreach (var (group, rows) in RtmRows)
        {
            sp.Children.Add(new TextBlock { Text = group, FontSize = 12.5, FontWeight = FontWeight.SemiBold, Foreground = Br("#cfd2da"), Margin = new Thickness(0, 12, 0, 2) });
            foreach (var (k, label, tip, opts) in rows)
            {
                var g = new Grid { ColumnDefinitions = new ColumnDefinitions("*,150"), Margin = new Thickness(0, 2) };
                ToolTip.SetTip(g, tip);
                g.Children.Add(new TextBlock { Text = label, FontSize = 12, Foreground = Br("#c8c8cf"), VerticalAlignment = VerticalAlignment.Center, TextWrapping = TextWrapping.Wrap });
                Control field, fx = null;
                if (opts != null)
                {
                    var cb = new ComboBox { ItemsSource = opts, HorizontalAlignment = HorizontalAlignment.Stretch, SelectedIndex = Rtm(k) >= 0.5 ? 1 : 0 };
                    var fxHost = new ContentControl();
                    void Fx() => fxHost.Content = RtmFxChoice.TryGetValue(k, out var c) ? FxLine("This choice:", c[Math.Max(0, cb.SelectedIndex)]) : null;
                    Fx();
                    bool quiet = false;
                    cb.SelectionChanged += async (_, _) => { Fx(); if (!quiet) await SaveRtm(new JsonObject { [k] = Math.Max(0, cb.SelectedIndex) }); };
                    _rtmRefresh[k] = () => { quiet = true; cb.SelectedIndex = Rtm(k) >= 0.5 ? 1 : 0; quiet = false; };
                    fx = fxHost;
                    field = cb;
                }
                else
                {
                    var tb = new TextBox { Text = Rtm(k).ToString(CultureInfo.InvariantCulture) };
                    async void Commit()
                    {
                        if (!double.TryParse(tb.Text, NumberStyles.Float, CultureInfo.InvariantCulture, out var v)) { tb.Text = Rtm(k).ToString(CultureInfo.InvariantCulture); return; }
                        if (Math.Abs(v - Rtm(k)) < 1e-12) return;
                        await SaveRtm(new JsonObject { [k] = v });
                    }
                    tb.LostFocus += (_, _) => Commit();
                    tb.KeyDown += (_, e) => { if (e.Key == Avalonia.Input.Key.Enter) Commit(); };
                    _rtmRefresh[k] = () => tb.Text = Rtm(k).ToString(CultureInfo.InvariantCulture); // clamped value back from the save
                    if (RtmFx.TryGetValue(k, out var list)) fx = FxLine("Higher:", list);
                    field = tb;
                }
                Grid.SetColumn(field, 1); g.Children.Add(field);
                sp.Children.Add(g);
                if (fx != null) sp.Children.Add(fx);
            }
        }
        sp.Children.Add(Note("Lag adds up from target smoothing, aim response time and joint smoothing (plus the controller's own queue). \"Least lag\" keeps the speed and acceleration limits."));
        return sp;
    }

    Control LangPane()
    {
        var sp = new StackPanel();
        var langs = I18n.Languages().ToList();
        var combo = new ComboBox { ItemsSource = langs.Select(l => l.name).ToList(), HorizontalAlignment = HorizontalAlignment.Stretch };
        combo.Classes.Add("noi18n");
        combo.SelectedIndex = Math.Max(0, langs.FindIndex(l => l.code == Settings.Str(_st, "language", "en")));
        var apply = new Button { Content = "Apply", Padding = new Thickness(14, 5) };
        apply.Classes.Add("act");
        var msg = Note("");
        apply.Click += async (_, _) =>
        {
            var code = langs[Math.Max(0, combo.SelectedIndex)].code;
            await Save(new JsonObject { ["language"] = code });
            I18n.Apply(code);
            msg.Text = I18n.T(code == "en" ? "English is on." : "Language applied.");
        };
        var row = new Grid { ColumnDefinitions = new ColumnDefinitions("*,8,Auto") };
        Grid.SetColumn(apply, 2); row.Children.Add(combo); row.Children.Add(apply);
        sp.Children.Add(Label("Language")); sp.Children.Add(row);
        sp.Children.Add(Note("Choose a language for the whole app (menus, buttons, hints and messages; the console's log lines stay as written). Apply switches it at once and keeps it for the next start."));
        sp.Children.Add(msg);
        return sp;
    }

    /// <summary>Caps on what the app uses (AppLimits): frame rates, cameras, CPU, threads, memory.</summary>
    Control AppPane()
    {
        var sp = new StackPanel();
        var usage = Note(AppLimits.Usage());
        var timer = new Avalonia.Threading.DispatcherTimer(TimeSpan.FromSeconds(1), Avalonia.Threading.DispatcherPriority.Background, (_, _) => usage.Text = AppLimits.Usage());
        timer.Start(); Closed += (_, _) => timer.Stop();
        sp.Children.Add(Head("Now")); sp.Children.Add(usage);
        async Task SaveApply(JsonObject c) { await Save(c); AppLimits.Apply(_st); }
        // saved, then applied once the save has landed
        TextBox N(string key, double def, double lo, double hi, string tip) => Num(key, def, v =>
        {
            Avalonia.Threading.DispatcherTimer.RunOnce(() => AppLimits.Apply(_st), TimeSpan.FromMilliseconds(300));
            return new JsonObject { [key] = Math.Clamp(v, lo, hi) };
        }, tip);
        Control Pick(string key, (string id, string label)[] opts, string def, string tip)
        {
            var cur = Settings.Str(_st, key, def);
            var box = new ComboBox { ItemsSource = opts.Select(o => o.label).ToList(), SelectedIndex = Math.Max(0, Array.FindIndex(opts, o => o.id == cur)), HorizontalAlignment = HorizontalAlignment.Stretch };
            ToolTip.SetTip(box, tip);
            box.SelectionChanged += async (_, _) => { if (box.SelectedIndex >= 0) await SaveApply(new JsonObject { [key] = opts[box.SelectedIndex].id }); };
            return box;
        }

        sp.Children.Add(Head("Rendering"));
        sp.Children.Add(Label("3D view frame rate cap (fps)"));
        sp.Children.Add(N("app_fps", 60, 5, 120, "Most frames a second the 3D view and the sim camera panes draw (5-120). They only draw when something changes."));
        sp.Children.Add(Label("In the background (fps)"));
        sp.Children.Add(N("app_bg_fps", 10, 1, 120, "Frame rate cap while the window isn't the active one; nothing is drawn while it's minimised"));
        sp.Children.Add(Label("Live camera frame rate cap (fps)"));
        sp.Children.Add(N("app_cam_fps", 30, 1, 120, "USB / OpenCV camera readers deliver at most this many frames a second (applies when a camera opens)"));

        sp.Children.Add(Head("CPU"));
        sp.Children.Add(Label($"CPU cores the app may use (0 = all {Environment.ProcessorCount})"));
        sp.Children.Add(N("app_cpu_cores", 0, 0, Environment.ProcessorCount, "Pins the app (and the camera processes it starts after this) to this many cores"));
        sp.Children.Add(Label("Priority"));
        sp.Children.Add(Pick("app_priority", new[] { ("above_normal", "Above normal"), ("normal", "Normal"), ("below_normal", "Below normal"), ("low", "Low") }, "normal",
            "Windows process priority. Below normal / Low leave room for other programs; real runs stream from this process, so keep Normal while driving the arm"));
        sp.Children.Add(Label("Worker threads (0 = automatic)"));
        sp.Children.Add(N("app_max_threads", 0, 0, 512, "Most thread-pool threads (bakes, previews, camera and robot commands); at least 8 are always allowed"));

        sp.Children.Add(Head("Memory"));
        sp.Children.Add(Label("Memory cap (MB, 0 = none; applies at the next start)"));
        sp.Children.Add(N("app_mem_mb", 0, 0, 65536, "Hard cap on the app's managed memory (.NET heap, at least 256 MB). Graphics drivers and the Python camera processes are not counted. If the app needs more it reports out-of-memory errors, so leave headroom"));
        sp.Children.Add(Label("Low-memory mode (applies at the next start)"));
        sp.Children.Add(Toggle("app_low_memory", false, "The .NET garbage collector compacts harder to keep memory low, at some CPU cost"));
        sp.Children.Add(Note("Typical use: about 300-600 MB and a few % CPU when idle; Simulate with camera panes costs the most (drawing). Frame rate caps save the most CPU."));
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
