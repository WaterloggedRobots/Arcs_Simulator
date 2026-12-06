using System.Globalization;
using System.Text.Json.Nodes;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Input;
using Avalonia.Layout;
using Avalonia.Media;
using ArcsSim.MathUtil;
using static ArcsSim.Desktop.Backend;

namespace ArcsSim.Desktop;

/// <summary>Object Properties (index.html's .props panel): IK / FK of the arm cursors and waypoints, pose / scale / camera of scene objects.</summary>
public sealed partial class MainWindow
{
    StackPanel _propsBody;
    TextBlock _propName;
    string _propKey;
    bool _deg = true;
    readonly Dictionary<string, TextBox> _fields = new();
    readonly Dictionary<string, TextBlock> _labels = new();
    bool _syncing;

    Control BuildProps()
    {
        _propName = new TextBlock { Text = "Nothing selected", FontSize = 11, Foreground = MutedB, Margin = new Thickness(10, 6) };
        _propsBody = new StackPanel { Margin = new Thickness(0, 0, 0, 20) };
        var head = new Border { BorderBrush = LineB, BorderThickness = new Thickness(0, 0, 0, 1), Padding = new Thickness(10, 8, 10, 6), Child = T("Object Properties", 13, TextB, FontWeight.SemiBold) };
        var sp = new StackPanel { Children = { head, _propName, _propsBody } };
        return new Border
        {
            Background = BgB, BorderBrush = LineB, BorderThickness = new Thickness(1, 0, 0, 0),
            Child = new ScrollViewer { Content = sp, HorizontalScrollBarVisibility = Avalonia.Controls.Primitives.ScrollBarVisibility.Disabled },
        };
    }

    static string F4(double v) => v.ToString("0.0000", CultureInfo.InvariantCulture);
    static string F2(double v) => v.ToString("0.00", CultureInfo.InvariantCulture);
    static double? Parse(string s) => double.TryParse(s, NumberStyles.Float, CultureInfo.InvariantCulture, out var v) ? v : null;

    TextBox Field(string key, bool editable, Action commit)
    {
        var tb = new TextBox { IsReadOnly = !editable, MinWidth = 0, HorizontalAlignment = HorizontalAlignment.Stretch };
        tb.KeyDown += (_, e) => { if (e.Key == Key.Enter && editable) { commit(); e.Handled = true; } };
        tb.LostFocus += (_, _) => { if (editable && tb.Tag is true) commit(); };
        tb.TextChanged += (_, _) => { if (!_syncing) tb.Tag = true; };
        _fields[key] = tb;
        return tb;
    }

    void SetField(string key, string text)
    {
        if (!_fields.TryGetValue(key, out var tb) || tb.IsFocused) return;
        if (tb.Text != text) { _syncing = true; tb.Text = text; tb.Tag = false; _syncing = false; }
    }

    double[] Read(params string[] keys) => keys.Select(k => Parse(_fields[k].Text) ?? 0).ToArray();

    static Control Sec(string title, Control right = null)
    {
        var d = new DockPanel { Margin = new Thickness(10, 12, 10, 4) };
        if (right != null) { DockPanel.SetDock(right, Dock.Right); d.Children.Add(right); }
        d.Children.Add(T(title, 14, TextB, FontWeight.SemiBold));
        return d;
    }

    /// <summary>A row of three labelled fields (x / y / z).</summary>
    Control Triple(string[] labels, string[] keys, bool editable, Action commit)
    {
        var g = new Grid { ColumnDefinitions = new ColumnDefinitions("22,*,26,*,26,*"), Margin = new Thickness(10, 3) };
        for (int i = 0; i < 3; i++)
        {
            var l = T(labels[i], 12, MutedB); l.HorizontalAlignment = HorizontalAlignment.Left;
            Grid.SetColumn(l, i * 2);
            var f = Field(keys[i], editable, commit); f.Margin = new Thickness(0, 0, 4, 0);
            Grid.SetColumn(f, i * 2 + 1);
            g.Children.Add(l); g.Children.Add(f);
        }
        return g;
    }

    Control Switch(string off, string on, bool isOn, Action<bool> changed, string cls = "blue")
    {
        var sw = new ToggleSwitch { IsChecked = isOn, Margin = new Thickness(4, 0) };
        sw.Classes.Add(cls);
        sw.IsCheckedChanged += (_, _) => { if (!_syncing) changed(sw.IsChecked == true); };
        return new StackPanel { Orientation = Orientation.Horizontal, Children = { T(off, 12, MutedB), sw, T(on, 12, Br("#7fa6ec")) } };
    }

    void RenderProps(JsonObject obj)
    {
        string kind = Str(obj?["kind"]);
        // the name sits in the Name field (or the panel's own heading): only say when nothing is selected
        _propName.Text = "Nothing selected"; _propName.IsVisible = kind == null;
        bool camera = obj?["camera"] is JsonObject;
        string key = $"{kind}|{Str(obj?["id"])}|{Str(obj?["index"])}|{Str(obj?["seg"])}|{camera}|{Str(obj?["space"])}|{_deg}";
        if (key != _propKey)
        {
            _propKey = key;
            _fields.Clear(); _labels.Clear();
            _propsBody.Children.Clear();
            if (kind is "sim" or "waypoint" or "sample" or "real") BuildArmProps(obj, kind);
            else if (kind is "bot") BuildPoseProps(obj, false, true);
            else if (kind != null) BuildPoseProps(obj, true, false);
        }
        FillProps(obj, kind);
    }

    void BuildArmProps(JsonObject obj, string kind)
    {
        bool editable = B(obj["editable"]);
        void CommitIk() => _ = PostProps(new JsonObject { ["ik"] = new JsonArray(Read("x", "y", "z", "rx", "ry", "rz").Select(v => (JsonNode)v).ToArray()) });
        void CommitQ() => _ = PostProps(new JsonObject { ["q"] = new JsonArray(Read("j0", "j1", "j2", "j3", "j4", "j5").Select(v => (JsonNode)v).ToArray()), ["units"] = _deg ? "deg" : "rad" });
        _propsBody.Children.Add(Sec("IK"));
        if (kind is "sim" or "real")
        {
            var lin = T("0.000", 13, TextB, FontWeight.SemiBold); _labels["lin"] = lin;
            _propsBody.Children.Add(new StackPanel { Orientation = Orientation.Horizontal, Spacing = 6, Margin = new Thickness(10, 2, 10, 6), Children = { T("linear speed:", 12, MutedB), lin, T("m/s", 12, TextB) } });
        }
        _propsBody.Children.Add(Triple(new[] { "x", "y", "z" }, new[] { "x", "y", "z" }, editable, CommitIk));
        _propsBody.Children.Add(Triple(new[] { "rx", "ry", "rz" }, new[] { "rx", "ry", "rz" }, editable, CommitIk));
        _propsBody.Children.Add(new Border { Height = 1, Background = Br("#2a2b31"), Margin = new Thickness(10, 12, 10, 0) });
        _propsBody.Children.Add(Sec("FK", Switch("rad", "deg", _deg, on => { _deg = on; _propKey = null; RenderProps(_status["object"] as JsonObject); })));
        for (int i = 0; i < 6; i++)
        {
            var g = new Grid { ColumnDefinitions = new ColumnDefinitions("30,*,44,70"), Margin = new Thickness(10, 3) };
            var l = T($"J{i + 1}", 12, MutedB);
            var f = Field("j" + i, editable, CommitQ); Grid.SetColumn(f, 1);
            var u = T(_deg ? "deg" : "rad", 12, MutedB); u.Margin = new Thickness(8, 0, 0, 0); Grid.SetColumn(u, 2);
            var spd = T(kind is "sim" or "real" ? "0.0 °/s" : "", 12, Br("#c8c8cf")); Grid.SetColumn(spd, 3); _labels["qd" + i] = spd;
            g.Children.Add(l); g.Children.Add(f); g.Children.Add(u); g.Children.Add(spd);
            _propsBody.Children.Add(g);
        }
        if (kind == "sim")
        {
            if (obj["camera"] is JsonObject cam) AddCameraSection(cam, "sim");
            else
            {
                var add = Btn("+", "tiny"); add.Margin = new Thickness(0, 16, 0, 0); add.HorizontalAlignment = HorizontalAlignment.Center;
                ToolTip.SetTip(add, "Add a Camera component");
                add.Click += async (_, _) => { await Call("/api/add_camera_component", new JsonObject { ["kind"] = "sim" }); _propKey = null; await PollStatus(); };
                _propsBody.Children.Add(add);
            }
        }
    }

    void BuildPoseProps(JsonObject obj, bool isObject, bool isBot)
    {
        string id = Str(obj["id"]);
        if (isObject)
        {
            var g = new Grid { ColumnDefinitions = new ColumnDefinitions("52,*"), Margin = new Thickness(10, 8, 10, 4) };
            var name = Field("name", true, () => _ = PostProps(new JsonObject { ["id"] = id, ["name"] = _fields["name"].Text }));
            Grid.SetColumn(name, 1);
            g.Children.Add(T("Name:", 12, MutedB)); g.Children.Add(name);
            _propsBody.Children.Add(g);
        }
        void CommitPose()
        {
            var p = Read("ox", "oy", "oz"); var r = Read("orx", "ory", "orz").Select(d => d * MathX.Deg).ToArray();
            var q = Quat.FromRpy(r[0], r[1], r[2]);
            var body = new JsonObject { ["id"] = id, ["pos"] = new JsonArray(p.Select(v => (JsonNode)v).ToArray()), ["wxyz"] = q.ToJson() };
            if (isBot) body["kind"] = "bot";
            _ = PostProps(body);
        }
        bool local = Str(obj["space"]) == "local";
        _propsBody.Children.Add(Sec("Pos", isObject ? Switch("Local", "Global", !local, on => _ = PostProps(new JsonObject { ["id"] = id, ["space"] = on ? "world" : "local" })) : null));
        _propsBody.Children.Add(Triple(new[] { "x", "y", "z" }, new[] { "ox", "oy", "oz" }, true, CommitPose));
        _propsBody.Children.Add(Sec("Rot (°)"));
        _propsBody.Children.Add(Triple(new[] { "rx", "ry", "rz" }, new[] { "orx", "ory", "orz" }, true, CommitPose));
        if (isObject)
        {
            _propsBody.Children.Add(Sec("Scale"));
            _propsBody.Children.Add(Triple(new[] { "x", "y", "z" }, new[] { "sx", "sy", "sz" }, true,
                () => _ = PostProps(new JsonObject { ["id"] = id, ["scale"] = new JsonArray(Read("sx", "sy", "sz").Select(v => (JsonNode)v).ToArray()) })));
            if (Str(obj["kind"]) == "gimbal" && obj["gimbal"] is JsonObject gim) AddGimbalSection(gim, id);
            if (obj["camera"] is JsonObject cam) AddCameraSection(cam, id);
            else
            {
                var add = Btn("+", "tiny"); add.Margin = new Thickness(0, 16, 0, 0); add.HorizontalAlignment = HorizontalAlignment.Center;
                ToolTip.SetTip(add, "Add a Camera component");
                add.Click += async (_, _) => { await Call("/api/add_camera_component", new JsonObject { ["id"] = id }); _propKey = null; await PollStatus(); };
                _propsBody.Children.Add(add);
            }
        }
        if (isBot)
        {
            _propsBody.Children.Add(new TextBlock { Text = "Robot type: " + Str(obj["robot_model"])?.Replace('_', ' ') + "  (Edit > Preferences)", FontSize = 11, Foreground = MutedB, Margin = new Thickness(10, 12, 10, 0) });
        }
    }

    void AddCameraSection(JsonObject cam, string oid)
    {
        var rm = Btn("✕", "tiny"); ToolTip.SetTip(rm, "Remove the Camera component");
        rm.Click += async (_, _) =>
        {
            if (oid == "sim") { await Locked(s => { s.SimCamera = null; s.Version++; }); }
            else await Call("/api/object_props", new JsonObject { ["id"] = oid, ["remove_camera"] = true });
            _propKey = null; await PollStatus();
        };
        _propsBody.Children.Add(new Border { Height = 1, Background = Br("#2a2b31"), Margin = new Thickness(10, 14, 10, 0) });
        _propsBody.Children.Add(Sec("Camera", rm));
        var type = new ComboBox { ItemsSource = new[] { "sim", "webcam", "opencv", "sony" }, SelectedItem = Str(cam["type"]) ?? "sim", Width = 140 };
        type.SelectionChanged += async (_, _) =>
        {
            if (_syncing || oid == "sim") return;
            await Call("/api/object_props", new JsonObject { ["id"] = oid, ["camera"] = new JsonObject { ["type"] = type.SelectedItem?.ToString() } });
        };
        _propsBody.Children.Add(new StackPanel { Orientation = Orientation.Horizontal, Spacing = 8, Margin = new Thickness(10, 4), Children = { T("Type", 12, MutedB), type } });
        if (oid == "sim") return;
        var idx = Field("cv_index", true, () => _ = Call("/api/object_props", new JsonObject { ["id"] = oid, ["camera"] = new JsonObject { ["cv_index"] = (int)(Parse(_fields["cv_index"].Text) ?? 0) } }));
        idx.Width = 60;
        SetFieldNow(idx, Str(cam["cv_index"]) ?? "0");
        var script = new TextBlock { Text = System.IO.Path.GetFileName(Str(cam["script"]) ?? "") is { Length: > 0 } s ? s : "no script", FontSize = 12, Foreground = MutedB, VerticalAlignment = VerticalAlignment.Center, TextTrimming = TextTrimming.CharacterEllipsis, MaxWidth = 170 };
        var pick = Btn("Script…", "tiny"); pick.Width = 64;
        pick.Click += async (_, _) => await PickCamScript(oid);
        _propsBody.Children.Add(new StackPanel { Orientation = Orientation.Horizontal, Spacing = 8, Margin = new Thickness(10, 4), Children = { T("Index", 12, MutedB), idx } });
        _propsBody.Children.Add(new StackPanel { Orientation = Orientation.Horizontal, Spacing = 8, Margin = new Thickness(10, 4), Children = { T("Script", 12, MutedB), script, pick } });
        if (Str(cam["error"]) is { Length: > 0 } err)
            _propsBody.Children.Add(new TextBlock { Text = err, FontSize = 11, Foreground = Br("#e05555"), Margin = new Thickness(10, 4), TextWrapping = TextWrapping.Wrap });
    }

    void AddGimbalSection(JsonObject gim, string oid)
    {
        _propsBody.Children.Add(new Border { Height = 1, Background = Br("#2a2b31"), Margin = new Thickness(10, 14, 10, 0) });
        _propsBody.Children.Add(Sec("Gimbal"));
        var read = Arr(gim["read"]);
        _propsBody.Children.Add(new TextBlock
        {
            Text = read != null ? $"Reading  J1 {read[0]:0.0}°  J2 {read[1]:0.0}°  J3 {read[2]:0.0}°" : (Str(gim["error"]) ?? "Not reading"),
            FontSize = 12, Foreground = read != null ? TextB : MutedB, Margin = new Thickness(10, 4), TextWrapping = TextWrapping.Wrap,
        });
        var move = Btn("Move real to sim", "act real"); move.Height = 30; move.Margin = new Thickness(10, 6);
        move.Click += async (_, _) => await Call("/api/gimbal", new JsonObject { ["id"] = oid, ["action"] = "move" });
        var use = Btn("Use reading", "act outline"); use.Height = 30; use.Margin = new Thickness(10, 0);
        use.Click += async (_, _) => await Call("/api/gimbal", new JsonObject { ["id"] = oid, ["action"] = "use_read" });
        _propsBody.Children.Add(move); _propsBody.Children.Add(use);
    }

    static void SetFieldNow(TextBox tb, string text) => tb.Text = text;

    void FillProps(JsonObject obj, string kind)
    {
        if (kind == null) return;
        if (kind is "sim" or "waypoint" or "sample" or "real")
        {
            var ik = Arr(obj["ik"]) ?? new double[6]; var q = Arr(obj["q"]) ?? new double[6];
            string[] ks = { "x", "y", "z", "rx", "ry", "rz" };
            for (int i = 0; i < 6 && i < ik.Length; i++) SetField(ks[i], F4(ik[i]));
            for (int i = 0; i < 6 && i < q.Length; i++) SetField("j" + i, _deg ? F2(q[i] / MathX.Deg) : F4(q[i]));
            if (_labels.TryGetValue("lin", out var lin)) lin.Text = D(obj["lin_mps"]).ToString("0.000", CultureInfo.InvariantCulture);
            var qd = Arr(obj["qdot"]);
            for (int i = 0; i < 6; i++) if (_labels.TryGetValue("qd" + i, out var l) && l.Text.Length > 0) l.Text = $"{(qd != null && i < qd.Length ? qd[i] / MathX.Deg : 0):0.0} °/s";
            return;
        }
        var p = Arr(obj["pos"]) ?? new double[3]; var w = Arr(obj["wxyz"]) ?? new double[] { 1, 0, 0, 0 };
        var rpy = Quat.From(w).ToRpy();
        SetField("ox", F4(p[0])); SetField("oy", F4(p[1])); SetField("oz", F4(p[2]));
        SetField("orx", F2(rpy.X / MathX.Deg)); SetField("ory", F2(rpy.Y / MathX.Deg)); SetField("orz", F2(rpy.Z / MathX.Deg));
        if (Arr(obj["scale"]) is double[] sc) { SetField("sx", F4(sc[0])); SetField("sy", F4(sc[1])); SetField("sz", F4(sc[2])); }
        SetField("name", Str(obj["name"]) ?? "");
    }

    async Task PostProps(JsonObject body)
    {
        var r = await Call("/api/object_props", body);
        if (!B(r["ok"]) && Str(r["error"]) is string e) _statusLine.Text = e;
        foreach (var f in _fields.Values) f.Tag = false;
        _sceneDirty = true;
        await PollStatus();
    }
}
