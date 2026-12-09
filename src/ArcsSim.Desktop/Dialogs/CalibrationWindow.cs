using System.Text.Json.Nodes;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Layout;
using Avalonia.Media;
using static ArcsSim.Desktop.Backend;

namespace ArcsSim.Desktop.Dialogs;

/// <summary>
/// Tools > Calibration: EXAMPLE UI ONLY. Two tabs, "Camera on tool" (hand-eye: the camera's pose on the flange
/// from a still ChArUco board, no measured placement) and "Target position" (triangulate a static target from a
/// sideways move). No calibration logic exists yet: every action button only says so. The plan is in the
/// project's "Camera and target calibration plan" doc; the controls here follow its steps.
/// </summary>
public sealed class CalibrationWindow : Window
{
    static IBrush Br(string c) => new SolidColorBrush(Color.Parse(c));
    static CalibrationWindow _open;
    readonly Dictionary<string, Control> _panes = new();
    readonly Dictionary<string, Button> _tabs = new();
    readonly ContentControl _main = new();
    readonly TextBlock _msg = new() { FontSize = 11.5, Foreground = Br("#e39a3c"), TextWrapping = TextWrapping.Wrap, VerticalAlignment = VerticalAlignment.Center };
    readonly JsonObject _st;

    /// <summary>Open (or bring forward) the window on tab "hand" or "target", from a status snapshot.</summary>
    public static void ShowFor(Window owner, JsonObject status, string tab = "hand", string cameraId = null)
    {
        if (_open == null)
        {
            _open = new CalibrationWindow(status ?? new JsonObject(), cameraId) { Icon = App.Icon };
            _open.Closed += (_, _) => _open = null;
            _open.Show(owner);
        }
        else _open.Activate();
        _open.ShowTab(tab);
    }

    readonly string _camId;

    CalibrationWindow(JsonObject status, string cameraId)
    {
        _st = status; _camId = cameraId;
        Title = "Calibration"; Width = 780; Height = 700; MinWidth = 700; MinHeight = 520;
        WindowStartupLocation = WindowStartupLocation.CenterOwner;
        Background = Br("#2a2b31");
        Build();
    }

    // ------------------------------------------------------------------ data from the status snapshot
    List<JsonObject> Objects => (_st["scene_objects"] as JsonArray ?? new()).OfType<JsonObject>().ToList();
    /// <summary>Cameras with a real picture (USB, OpenCV, Sony): the ones that can be calibrated.</summary>
    List<JsonObject> RealCameras => Objects.Where(o => o["camera"] is JsonObject && Str(o["cam_type"]) is "webcam" or "opencv" or "cv" or "sony").ToList();
    bool Connected => B((_st["real"] as JsonObject)?["connected"]);
    static string Name(JsonObject o) => Str(o["name"]) ?? Str(o["id"]) ?? "?";

    // ------------------------------------------------------------------ layout
    void Build()
    {
        var side = new StackPanel { Width = 170, Spacing = 2, Margin = new Thickness(0, 0, 12, 0) };
        foreach (var (id, label, pane) in new[] { ("hand", "1  Camera on tool", HandEyePane()), ("target", "2  Target position", TargetPane()) })
        {
            var b = new Button { Content = label, HorizontalAlignment = HorizontalAlignment.Stretch, HorizontalContentAlignment = HorizontalAlignment.Left, Padding = new Thickness(10, 7), FontSize = 12.5 };
            b.Classes.Add("htab"); b.CornerRadius = new CornerRadius(5);
            b.Click += (_, _) => ShowTab(id);
            _tabs[id] = b; side.Children.Add(b);
            _panes[id] = new ScrollViewer { Content = pane, Padding = new Thickness(0, 0, 14, 0), HorizontalScrollBarVisibility = Avalonia.Controls.Primitives.ScrollBarVisibility.Disabled };
        }
        side.Children.Add(new TextBlock
        {
            Text = "Run 1 first: 2 needs the camera's pose on the tool.", FontSize = 11, Foreground = Br("#8a8a92"),
            TextWrapping = TextWrapping.Wrap, Margin = new Thickness(4, 12, 4, 0),
        });
        var close = new Button { Content = "Close", Width = 90, Height = 32 };
        close.Classes.Add("act"); close.Classes.Add("play");
        close.Click += (_, _) => Close();
        var bottom = new DockPanel { Margin = new Thickness(0, 8, 0, 0) };
        DockPanel.SetDock(close, Dock.Right); bottom.Children.Add(close); bottom.Children.Add(_msg);
        var main = new DockPanel();
        DockPanel.SetDock(bottom, Dock.Bottom); main.Children.Add(bottom); main.Children.Add(_main);
        var body = new DockPanel { Margin = new Thickness(16) };
        DockPanel.SetDock(side, Dock.Left); body.Children.Add(side); body.Children.Add(main);
        var head = new StackPanel { Margin = new Thickness(16, 14, 16, 0), Spacing = 4, Children =
        {
            new TextBlock { Text = "Calibration", FontSize = 15, FontWeight = FontWeight.SemiBold },
            new Border
            {
                Background = Br("#33e39a3c"), BorderBrush = Br("#e39a3c"), BorderThickness = new Thickness(1), CornerRadius = new CornerRadius(4), Padding = new Thickness(8, 4),
                Child = new TextBlock { Text = "Example layout: the calibration itself is not implemented yet. Buttons only say what they will do.", FontSize = 11.5, Foreground = Br("#f0c890"), TextWrapping = TextWrapping.Wrap },
            },
        } };
        DockPanel.SetDock(head, Dock.Top);
        Content = new DockPanel { Children = { head, body } };
        ShowTab("hand");
    }

    void ShowTab(string id)
    {
        if (!_panes.ContainsKey(id)) id = "hand";
        foreach (var (k, b) in _tabs) b.Classes.Set("on", k == id);
        _main.Content = _panes[id];
        _msg.Text = "";
    }

    // ------------------------------------------------------------------ small builders
    static TextBlock Head(string t) => new() { Text = t, FontSize = 13, FontWeight = FontWeight.SemiBold, Margin = new Thickness(0, 14, 0, 2), Foreground = Br("#e8e8ea") };
    static TextBlock Note(string t) => new() { Text = t, FontSize = 11, Foreground = Br("#8a8a92"), TextWrapping = TextWrapping.Wrap, Margin = new Thickness(0, 2, 0, 4) };
    static TextBlock Lbl(string t, double w = 150) => new() { Text = t, FontSize = 12, Foreground = Br("#b8b8c0"), Width = w, VerticalAlignment = VerticalAlignment.Center };

    static Control Row(string label, params Control[] cs)
    {
        var sp = new StackPanel { Orientation = Orientation.Horizontal, Spacing = 8, Margin = new Thickness(0, 3) };
        sp.Children.Add(Lbl(label));
        foreach (var c in cs) sp.Children.Add(c);
        return sp;
    }

    static TextBox Box(string text, double w = 70, string tip = null)
    {
        var tb = new TextBox { Text = text, Width = w, FontSize = 12 };
        if (tip != null) ToolTip.SetTip(tb, tip);
        return tb;
    }

    static ComboBox Combo(IEnumerable<string> items, int sel = 0, double w = 200, string tip = null)
    {
        var list = items.ToList();
        var c = new ComboBox { ItemsSource = list, SelectedIndex = list.Count == 0 ? -1 : Math.Clamp(sel, 0, list.Count - 1), Width = w, FontSize = 12, IsEnabled = list.Count > 0 };
        if (tip != null) ToolTip.SetTip(c, tip);
        return c;
    }

    static TextBlock Unit(string t) => new() { Text = t, FontSize = 11.5, Foreground = Br("#8a8a92"), VerticalAlignment = VerticalAlignment.Center };

    /// <summary>An action button. Example UI: it only reports what it will do.</summary>
    Button Act(string text, string willDo, string cls = null, bool needsArm = false)
    {
        var b = new Button { Content = text, Padding = new Thickness(12, 4), FontSize = 12, Width = double.NaN, Height = 28 };
        b.Classes.Add("tiny"); if (cls != null) b.Classes.Add(cls);
        ToolTip.SetTip(b, willDo + (needsArm ? " Needs the real arm connected." : ""));
        b.Click += (_, _) => _msg.Text = "Not implemented yet. " + text + " will: " + willDo
            + (needsArm && !Connected ? " (The real arm is not connected.)" : "");
        return b;
    }

    static StackPanel Buttons(params Control[] cs)
    {
        var sp = new StackPanel { Orientation = Orientation.Horizontal, Spacing = 6, Margin = new Thickness(0, 6, 0, 2) };
        foreach (var c in cs) sp.Children.Add(c);
        return sp;
    }

    /// <summary>A read-only result grid: label / value pairs, two per row, values shown as "—" until solved.</summary>
    static Control Results(params string[] labels)
    {
        var g = new Grid { ColumnDefinitions = new ColumnDefinitions("150,110,150,110"), Margin = new Thickness(0, 4) };
        for (int i = 0; i < labels.Length; i++)
        {
            int r = i / 2, c = (i % 2) * 2;
            while (g.RowDefinitions.Count <= r) g.RowDefinitions.Add(new RowDefinition(GridLength.Auto));
            var l = Lbl(labels[i]); var v = new TextBlock { Text = "—", FontSize = 12, Foreground = Br("#e8e8ea"), Margin = new Thickness(0, 3) };
            Grid.SetRow(l, r); Grid.SetColumn(l, c); Grid.SetRow(v, r); Grid.SetColumn(v, c + 1);
            g.Children.Add(l); g.Children.Add(v);
        }
        return g;
    }

    /// <summary>An empty table with a header row (poses / stations), as the run will fill it.</summary>
    static Control EmptyTable(string[] cols, string empty)
    {
        var head = new Grid { ColumnDefinitions = new ColumnDefinitions(string.Join(",", cols.Select((_, i) => i == 0 ? "50" : "*"))) };
        for (int i = 0; i < cols.Length; i++)
        {
            var t = new TextBlock { Text = cols[i], FontSize = 11, Foreground = Br("#9a9aa3"), Margin = new Thickness(6, 3) };
            Grid.SetColumn(t, i); head.Children.Add(t);
        }
        return new Border
        {
            BorderBrush = Br("#3a3b42"), BorderThickness = new Thickness(1), CornerRadius = new CornerRadius(4), Margin = new Thickness(0, 4), Background = Br("#22232a"),
            Child = new StackPanel { Children =
            {
                new Border { Background = Br("#2e2f36"), Child = head },
                new TextBlock { Text = empty, FontSize = 11.5, Foreground = Br("#7a7a82"), Margin = new Thickness(8, 14), HorizontalAlignment = HorizontalAlignment.Center },
            } },
        };
    }

    Control CameraPick(out ComboBox box)
    {
        var cams = RealCameras;
        int sel = Math.Max(0, cams.FindIndex(o => Str(o["id"]) == _camId));
        box = Combo(cams.Count == 0 ? new[] { "no USB / OpenCV camera in the scene" } : cams.Select(o => Name(o) + "  (" + (Str(o["cam_type"]) == "webcam" ? "USB" : Str(o["cam_type"]) == "sony" ? "Sony" : "OpenCV") + ")"), sel, 260,
            "A USB or OpenCV camera, parented to the Sim Arm Cursor");
        if (cams.Count == 0) box.IsEnabled = false;
        return Row("Camera", box);
    }

    Control ArmState() => new TextBlock
    {
        Text = Connected ? "● Real arm connected" : "● Real arm not connected: runs need it",
        FontSize = 11.5, Foreground = Br(Connected ? "#3fb888" : "#9a9aa3"), Margin = new Thickness(0, 2),
    };

    // ------------------------------------------------------------------ 1. camera on tool (hand-eye)
    Control HandEyePane()
    {
        var sp = new StackPanel { Spacing = 0, Margin = new Thickness(0, 0, 10, 0) };
        sp.Children.Add(Note("Finds where the camera sits on the flange. A printed board lies still anywhere 0.3 to 0.6 m in front of the arm; "
            + "its position is never measured, it is solved with the camera. Only the printed square size is measured."));
        sp.Children.Add(CameraPick(out _));
        sp.Children.Add(ArmState());
        sp.Children.Add(Row("Current result", new TextBlock { Text = "not calibrated", FontSize = 12, Foreground = Br("#9a9aa3"), VerticalAlignment = VerticalAlignment.Center }));

        sp.Children.Add(Head("Board"));
        sp.Children.Add(Row("Type", Combo(new[] { "ChArUco", "Chessboard" }, 0, 140, "ChArUco works when part of the board is out of view")));
        sp.Children.Add(Row("Squares", Box("7", 50), Unit("x"), Box("5", 50)));
        sp.Children.Add(Row("Square size", Box("30.00", 70, "Measured on the print with calipers, across several squares"), Unit("mm")));
        sp.Children.Add(Row("Marker size", Box("22.00", 70), Unit("mm")));
        sp.Children.Add(Row("Dictionary", Combo(new[] { "5X5_100", "4X4_50", "6X6_250", "AprilTag 36h11" }, 0, 140)));
        sp.Children.Add(Buttons(Act("Save board image…", "save the board as a PNG / PDF at 1:1 scale for printing.")));
        sp.Children.Add(Note("Lock the lens first: manual focus, fixed zoom, autofocus off. The result is only valid at that setting."));

        sp.Children.Add(Head("Poses"));
        sp.Children.Add(Row("Distance from board", Box("0.45", 60), Unit("m  ± 15%")));
        sp.Children.Add(Row("Tilt", Box("15", 50), Unit("to"), Box("35", 50), Unit("°")));
        sp.Children.Add(Row("Roll about view axis", Box("45", 50), Unit("° max")));
        sp.Children.Add(Row("Number of poses", Box("20", 50)));
        sp.Children.Add(Buttons(
            Act("Use current pose as centre", "take the real arm's pose (board centred in the camera) as the middle of the pose cloud.", needsArm: true),
            Act("Generate poses", "make the poses on a sphere cap around the board, each checked by IK, joint limits and colliders."),
            Act("Show on sim arm", "step the sim arm through the poses and draw the camera's view cone at each.")));
        sp.Children.Add(EmptyTable(new[] { "#", "Reachable", "Corners found", "Reprojection px" }, "No poses yet"));

        sp.Children.Add(Head("Run"));
        sp.Children.Add(Row("Settle time", Box("0.5", 50), Unit("s before each picture")));
        sp.Children.Add(Row("Min. corners", Box("60", 50), Unit("% of the board, fewer skips the view")));
        sp.Children.Add(Buttons(
            Act("Run", "move to each pose at the Move to Pose speed, wait to settle, read the flange pose and take a picture.", "sim", needsArm: true),
            Act("Stop", "stop the arm and keep the pictures taken so far.", "real")));
        sp.Children.Add(new ProgressBar { Minimum = 0, Maximum = 20, Value = 0, Height = 6, Margin = new Thickness(0, 6) });

        sp.Children.Add(Head("Result"));
        sp.Children.Add(Results("Reprojection RMS", "Board spread", "Offset x", "Rotation rx", "Offset y", "Rotation ry", "Offset z", "Rotation rz", "fx / fy", "cx / cy", "Views used", "Method"));
        sp.Children.Add(Note("Offsets are the camera centre in the flange frame (mm, °). Good: under 0.5 px RMS and under 2 mm board spread."));
        sp.Children.Add(Buttons(
            Act("Solve", "find the lens values, then the camera pose on the flange and the board pose, and refine both on all pictures."),
            Act("Apply to camera", "set the camera's local transform under the Sim Arm Cursor and store the lens values in its Camera component.", "sim"),
            Act("Undo", "put back the camera's previous transform and lens values."),
            Act("Verify", "move to 3 new poses and draw the predicted board corners over the live picture.", needsArm: true)));
        return sp;
    }

    // ------------------------------------------------------------------ 2. target position (triangulation)
    Control TargetPane()
    {
        var sp = new StackPanel { Spacing = 0, Margin = new Thickness(0, 0, 10, 0) };
        sp.Children.Add(Note("Finds a still target's 3D position: the camera watches it from several stations along a sideways move, "
            + "and the target is where the rays meet. Then the target object moves there. Not for the live Primary target."));
        sp.Children.Add(CameraPick(out _));
        var targets = Objects.Where(o => Str(o["kind"]) is not "gimbal" && !RealCameras.Any(c => Str(c["id"]) == Str(o["id"]))).ToList();
        sp.Children.Add(Row("Target object", Combo(targets.Count == 0 ? new[] { "no objects in the scene" } : targets.Select(Name), 0, 260, "The scene object to move to the found position")));
        sp.Children.Add(ArmState());
        sp.Children.Add(Row("Camera on tool", new TextBlock { Text = "not calibrated: run 1 first", FontSize = 12, Foreground = Br("#e39a3c"), VerticalAlignment = VerticalAlignment.Center }));

        sp.Children.Add(Head("Target in the picture"));
        sp.Children.Add(Row("Find it by", Combo(new[] { "Click in the camera pane", "Box in the camera pane", "ArUco marker" }, 0, 220,
            "Click / box: followed by template matching. Marker: found by id, and also gives the target's rotation")));
        sp.Children.Add(Row("Marker id", Box("", 60, "Only for ArUco marker"), Unit("size"), Box("", 60), Unit("mm")));
        sp.Children.Add(Row("Picked at", new TextBlock { Text = "— px", FontSize = 12, Foreground = Br("#e8e8ea"), VerticalAlignment = VerticalAlignment.Center },
            Act("Pick", "wait for a click (or a drag for a box) on the target in this camera's pane.")));

        sp.Children.Add(Head("Sideways move"));
        sp.Children.Add(Row("Length", Box("0.40", 60, "Longer is far more accurate than more stations"), Unit("m")));
        sp.Children.Add(Row("Stations", Box("9", 50)));
        sp.Children.Add(Row("From current pose", Combo(new[] { "Centred", "To the left", "To the right" }, 0, 140)));
        sp.Children.Add(Row("Orientation", Combo(new[] { "Keep fixed", "Keep aiming at the estimate" }, 0, 220,
            "Aiming keeps the target near the middle of the picture on long moves")));
        sp.Children.Add(Row("Settle time", Box("0.3", 50), Unit("s at each station")));
        sp.Children.Add(Row("Predicted depth error", new TextBlock { Text = "—  (from the distance estimate, length and lens)", FontSize = 12, Foreground = Br("#9a9aa3"), VerticalAlignment = VerticalAlignment.Center }));
        sp.Children.Add(Buttons(
            Act("Plan move", "make a horizontal line through the current pose, square to the view, checked by IK, joint limits and colliders."),
            Act("Show on sim arm", "draw the line and the camera at each station on the sim arm."),
            Act("Run", "stop at each station, read the flange pose, take a picture and find the target.", "sim", needsArm: true),
            Act("Stop", "stop the arm and keep the stations seen so far.", "real")));
        sp.Children.Add(EmptyTable(new[] { "#", "Camera position", "Target px", "Ray miss mm" }, "No stations yet"));

        sp.Children.Add(Head("Result"));
        sp.Children.Add(Results("Found x", "Old x", "Found y", "Old y", "Found z", "Old z", "Shift", "Ray angle", "Depth error ±", "Reprojection RMS"));
        sp.Children.Add(Note("World position in m. The rotation is only found with an ArUco marker; otherwise the target keeps its rotation."));
        sp.Children.Add(Buttons(
            Act("Solve", "turn each station's pixel into a world ray and take the point closest to all rays, refined on pixel error."),
            Act("Show ghost", "draw the found position with its error ellipsoid in the 3D view."),
            Act("Apply to target", "move the target object there; Look At waypoints re-aim and the path needs a new Bake.", "sim"),
            Act("Undo", "put the target back where it was.")));
        return sp;
    }
}
