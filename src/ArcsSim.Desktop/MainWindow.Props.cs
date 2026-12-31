using System.Globalization;
using System.Text.Json.Nodes;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Input;
using Avalonia.Layout;
using Avalonia.LogicalTree;
using Avalonia.Media;
using ArcsSim.MathUtil;
using ArcsSim.Python;
using Avalonia.Threading;
using static ArcsSim.Desktop.Backend;

namespace ArcsSim.Desktop;

/// <summary>Object Properties (index.html's .props panel): IK / FK of the arm cursors and waypoints, pose / scale / camera of scene objects.</summary>
public sealed partial class MainWindow
{
    StackPanel _propsBody;
    TextBlock _propName;
    readonly Dictionary<string, TextBox> _fields = new();
    readonly Dictionary<string, TextBlock> _labels = new();
    bool _syncing;

    Control BuildProps()
    {
        _propName = new TextBlock { Text = "Nothing selected", FontSize = 11, Foreground = MutedB, Margin = new Thickness(10, 6) };
        _propsBody = new StackPanel { Margin = new Thickness(0, 0, 0, 20) };
        var sp = new StackPanel { Children = { _propName, _propsBody } };
        return Headed(PanelBar("props", "Object Properties"), new ScrollViewer { Background = BgB, Content = sp, HorizontalScrollBarVisibility = Avalonia.Controls.Primitives.ScrollBarVisibility.Disabled });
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

    Control Quad(string[] labels, string[] keys, Action commit)
    {
        var g = new Grid { ColumnDefinitions = new ColumnDefinitions("16,*,16,*,16,*,16,*"), Margin = new Thickness(10, 3) };
        for (int i = 0; i < 4; i++)
        {
            var l = T(labels[i], 12, MutedB); Grid.SetColumn(l, i * 2);
            var f = Field(keys[i], true, commit); f.Margin = new Thickness(0, 0, 3, 0); Grid.SetColumn(f, i * 2 + 1);
            g.Children.Add(l); g.Children.Add(f);
        }
        return g;
    }

    Control Switch(string off, string on, bool isOn, Action<bool> changed, string cls = "blue")
    {
        var sw = new ToggleSwitch { IsChecked = isOn, Margin = new Thickness(4, 0) };
        sw.Classes.Add(cls);
        sw.IsCheckedChanged += (_, _) => { if (!_syncing) changed(sw.IsChecked == true); };
        return new StackPanel { Orientation = Orientation.Horizontal, Children = { T(off, 12, MutedB), sw, T(on, 12, Br("#95b7e6")) } };
    }

    void RenderProps(JsonObject obj)
    {
        string kind = Str(obj?["kind"]);
        // the name sits in the Name field (or the panel's own heading): only say when nothing is selected
        _propName.Text = "Nothing selected"; _propName.IsVisible = kind == null;
        bool camera = obj?["camera"] is JsonObject;
        string key = $"{kind}|{Str(obj?["id"])}|{Str(obj?["index"])}|{Str(obj?["seg"])}|{camera}|{Str(obj?["space"])}|{_deg}|{_rotEuler}|{_rotDeg}|{_toolPick != null}|{CompSig(obj)}|{(camera && RecAtPlayhead(Str(obj?["kind"]) == "sim" ? "sim" : Str(obj?["id"]) ?? ""))}|{(obj?["camera"] is JsonObject cs ? $"{B(cs["recording"])}{B(cs["rec_on"])}" : "")}";
        if (key != _propKey)
        {
            _propKey = key;
            _fields.Clear(); _labels.Clear();
            _propsBody.Children.Clear();
            if (kind is "sim" or "waypoint" or "sample" or "real") BuildArmProps(obj, kind);
            else if (kind is "bot") BuildPoseProps(obj, false, true);
            else if (kind == "gimbal" && Str(obj["gimbal_part"]) is string gpart && obj["gimbal"] is JsonObject gp) { BuildGimbalPart(gp, Str(obj["id"]), gpart); AddComponents(obj, kind); }
            else if (kind != null) BuildPoseProps(obj, true, false);
        }
        FillProps(obj, kind);
        if (camera) { ShowCamError(Str(obj["id"]), (JsonObject)obj["camera"]); FillCamInputs(obj); }
        if (kind == "gimbal" && obj["gimbal"] is JsonObject gst) FillGimbal(gst, Str(obj["gimbal_part"]));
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
        _propsBody.Children.Add(new Border { Height = 1, Background = Br("#242424"), Margin = new Thickness(10, 12, 10, 0) });
        _propsBody.Children.Add(Sec("FK", Switch("rad", "deg", _deg, on => { _deg = on; _propKey = null; RenderProps(_status["object"] as JsonObject); })));
        for (int i = 0; i < 6; i++)
        {
            var g = new Grid { ColumnDefinitions = new ColumnDefinitions("30,*,44,70"), Margin = new Thickness(10, 3) };
            var l = T($"J{i + 1}", 12, MutedB);
            var f = Field("j" + i, editable, CommitQ); Grid.SetColumn(f, 1);
            var u = T(_deg ? "deg" : "rad", 12, MutedB); u.Margin = new Thickness(8, 0, 0, 0); Grid.SetColumn(u, 2);
            var spd = T(kind is "sim" or "real" ? "0.0 °/s" : "", 12, Br("#c0c0c0")); Grid.SetColumn(spd, 3); _labels["qd" + i] = spd;
            g.Children.Add(l); g.Children.Add(f); g.Children.Add(u); g.Children.Add(spd);
            _propsBody.Children.Add(g);
        }
        if (kind is "sim" or "waypoint") AddComponents(obj, kind);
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
        Quat RotFromFields()
        {
            if (!_rotEuler) { var w = Read("qw", "qx", "qy", "qz"); return Quat.From(w).Normalized(); }
            var r = Read("orx", "ory", "orz").Select(d => _rotDeg ? d * MathX.Deg : d).ToArray();
            return Quat.FromRpy(r[0], r[1], r[2]);
        }
        void Post(double[] p, Quat q)
        {
            var body = new JsonObject { ["id"] = id, ["pos"] = new JsonArray(p.Select(v => (JsonNode)v).ToArray()), ["wxyz"] = q.ToJson() };
            if (isBot) body["kind"] = "bot";
            _ = PostProps(body);
        }
        void CommitPose() => Post(Read("ox", "oy", "oz"), RotFromFields());
        Control Reset(string tip, Action act) { var b = Btn("↻", "tiny"); b.Width = 26; b.Padding = new Thickness(0); ToolTip.SetTip(b, tip); b.Click += (_, _) => act(); return b; }
        Control WithReset(Control row, Control reset) { var d = new DockPanel(); DockPanel.SetDock(reset, Dock.Right); reset.Margin = new Thickness(0, 0, 10, 0); d.Children.Add(reset); d.Children.Add(row); return d; }
        bool local = Str(obj["space"]) == "local";
        _propsBody.Children.Add(Sec("Pos", isObject ? Switch("Local", "Global", !local, on => _ = PostProps(new JsonObject { ["id"] = id, ["space"] = on ? "world" : "local" })) : null));
        _propsBody.Children.Add(WithReset(Triple(new[] { "x", "y", "z" }, new[] { "ox", "oy", "oz" }, true, CommitPose), Reset("Reset position to 0", () => Post(new double[3], RotFromFields()))));
        void Rerender() { _propKey = null; RenderProps(_status["object"] as JsonObject); }
        var rotTools = new StackPanel { Orientation = Orientation.Horizontal, Spacing = 10, Children = { Switch("Quat", "Euler", _rotEuler, on => { _rotEuler = on; Rerender(); }) } };
        if (_rotEuler) rotTools.Children.Add(Switch("rad", "deg", _rotDeg, on => { _rotDeg = on; Rerender(); }));
        _propsBody.Children.Add(Sec("Rot", rotTools));
        var rotRow = _rotEuler ? Triple(new[] { "rx", "ry", "rz" }, new[] { "orx", "ory", "orz" }, true, CommitPose) : Quad(new[] { "w", "x", "y", "z" }, new[] { "qw", "qx", "qy", "qz" }, CommitPose);
        _propsBody.Children.Add(WithReset(rotRow, Reset("Reset rotation to 0", () => Post(Read("ox", "oy", "oz"), Quat.Identity))));
        if (isObject)
        {
            _propsBody.Children.Add(Sec("Scale"));
            _propsBody.Children.Add(Triple(new[] { "x", "y", "z" }, new[] { "sx", "sy", "sz" }, true,
                () => _ = PostProps(new JsonObject { ["id"] = id, ["scale"] = new JsonArray(Read("sx", "sy", "sz").Select(v => (JsonNode)v).ToArray()) })));
            if (Str(obj["kind"]) == "gimbal" && obj["gimbal"] is JsonObject gim) AddGimbalSection(gim, id);
        }
        if (isBot)
        {
            _propsBody.Children.Add(new TextBlock { Text = "Robot type: " + Str(obj["robot_model"])?.Replace('_', ' ') + "  (Edit > Preferences)", FontSize = 11, Foreground = MutedB, Margin = new Thickness(10, 12, 10, 0) });
        }
        AddComponents(obj, isBot ? "bot" : Str(obj["kind"]));
    }

    void AddCameraSection(JsonObject cam, string oid)
    {
        var rm = Btn("✕", "tiny"); ToolTip.SetTip(rm, "Remove the Camera component");
        rm.Click += async (_, _) =>
        {
            if (oid == "sim") { await Locked(s => { s.EnsureBase(); s.SimCamera = null; s.Version++; s.Commit(); }); }
            else await Call("/api/object_props", new JsonObject { ["id"] = oid, ["remove_camera"] = true });
            _propKey = null; await PollStatus();
        };
        _propsBody.Children.Add(new Border { Height = 1, Background = Br("#242424"), Margin = new Thickness(10, 14, 10, 0) });
        _propsBody.Children.Add(Sec("Camera", rm));
        var master = (StackPanel)Switch("Off", "On", CamOn(cam), on => _ = TurnCamera(oid, on));
        ToolTip.SetTip(master, "Camera on / off"); master.Margin = new Thickness(10, 2); master.Children.Insert(0, new TextBlock { Text = "Enabled", FontSize = 12, Foreground = TextB, Width = 70, VerticalAlignment = VerticalAlignment.Center });
        _propsBody.Children.Add(master);
        if (oid != "sim")
        {
            AddCamDevice(cam, oid);
            if (Str(cam["type"]) is "opencv" or "cv") AddCamScript(cam, oid);
            _camErr = (oid, new TextBlock { Classes = { "noi18n" }, FontSize = 11, Foreground = Br("#de8078"), Margin = new Thickness(10, 4), TextWrapping = TextWrapping.Wrap });
            ShowCamError(oid, cam); _propsBody.Children.Add(_camErr.text);
        }
        AddCamMarker(cam, oid);
        AddCamRecord(cam, oid);
        if (B(cam["rec_on"]))
            _propsBody.Children.Add(new TextBlock { Text = Str(cam["type"]) == "sony" ? "● Recording in the camera" : "● Recording", FontSize = 11, Foreground = Br("#de8078"), Margin = new Thickness(10, 2) });
    }

    /// <summary>Script: the ones in user_files/cam_scripts, or a file; under it the fields the script asks for (its `inputs`).</summary>
    void AddCamScript(JsonObject cam, string oid)
    {
        var paths = Runtime.CamScripts.List();
        var now = B(cam["no_script"]) ? null : System.IO.Path.GetFileName((Str(cam["script"]) ?? "").Replace('\\', '/'));
        now = System.IO.Path.GetFileName(Runtime.CamScripts.Renamed(now) ?? now);
        int cur = string.IsNullOrEmpty(now) ? -1 : paths.FindIndex(p => System.IO.Path.GetFileName(p) == now);
        if (cur < 0 && !string.IsNullOrEmpty(now)) { paths.Insert(0, Str(cam["script"])); cur = 0; }
        var items = paths.Select(p => I18n.T(System.IO.Path.GetFileNameWithoutExtension(p.Replace('\\', '/')))).Append(I18n.T("Open file…")).ToList();
        var box = new ComboBox { ItemsSource = items, SelectedIndex = cur, Width = 190, PlaceholderText = I18n.T("no script") };
        ToolTip.SetTip(box, "Camera script");
        bool back = false;
        box.SelectionChanged += async (_, _) =>
        {
            int i = box.SelectedIndex;
            if (_syncing || back || i < 0 || i == cur) return;
            if (i == paths.Count) { back = true; box.SelectedIndex = cur; back = false; await PickCamScript(oid); return; }
            await Call("/api/object_props", new JsonObject { ["id"] = oid, ["camera"] = new JsonObject { ["script"] = paths[i], ["no_script"] = false, ["click"] = null } });
            _propKey = null; await PollStatus();
        };
        _camLibsBtn = MakeLibsButton();
        var row = new Border { Child = new StackPanel { Orientation = Orientation.Horizontal, Spacing = 8, Margin = new Thickness(8, 2), Children = { T("Script", 12, MutedB), box, _camLibsBtn } } };
        CamScriptDrop(row, oid); _propsBody.Children.Add(row);
        foreach (var f in ((_status["object"] as JsonObject)?["cam_inputs"] as JsonArray ?? new()).OfType<JsonObject>())
        {
            var name = Str(f["name"]); var key = "in:" + name;
            var g = new Grid { ColumnDefinitions = new ColumnDefinitions("130,*"), Margin = new Thickness(10, 3) };
            var tb = Field(key, true, () => { _fields[key].Tag = false; _ = Call("/api/cam_inputs", new JsonObject { ["id"] = oid, ["inputs"] = new JsonObject { [name] = _fields[key].Text } }); });
            Grid.SetColumn(tb, 1); SetFieldNow(tb, Str(f["text"]));
            g.Children.Add(T(I18n.T(name), 12, MutedB)); g.Children.Add(tb);
            _propsBody.Children.Add(g);
        }
    }

    /// <summary>What is typed for a script counts at once in every place it shows.</summary>
    void FillCamInputs(JsonObject obj)
    {
        foreach (var f in (obj["cam_inputs"] as JsonArray ?? new()).OfType<JsonObject>()) SetField("in:" + Str(f["name"]), Str(f["text"]) ?? "");
    }

    int _camAsked; Window _camAskWin;
    /// <summary>The pop-up of a script that asks for some of its inputs (Click track: how far the clicked object is). It doesn't
    /// block the window: the emergency stop stays in reach, and the script goes on with the old values meanwhile.</summary>
    void ShowCamAsk(JsonObject ask)
    {
        int no = ask == null ? 0 : (int)D(ask["no"]);
        if (ask == null) { if (_camAskWin != null) { var w0 = _camAskWin; _camAskWin = null; w0.Close(); } return; }
        if (no == _camAsked) return;
        _camAsked = no;
        _camAskWin?.Close();
        var oid = Str(ask["id"]);
        var body = new StackPanel { Spacing = 8, MinWidth = 260 }; var boxes = new Dictionary<string, TextBox>();
        foreach (var f in (ask["inputs"] as JsonArray ?? new()).OfType<JsonObject>())
        {
            var g = new Grid { ColumnDefinitions = new ColumnDefinitions("Auto,*") };
            var tb = boxes[Str(f["name"])] = new TextBox { Text = Str(f["text"]), Margin = new Thickness(12, 0, 0, 0), MinWidth = 120 };
            Grid.SetColumn(tb, 1); g.Children.Add(T(I18n.T(Str(f["name"])), 13, TextB)); g.Children.Add(tb); body.Children.Add(g);
        }
        if (boxes.Count == 0) return;
        var w = _camAskWin = Dialogs.Dialogs.Card(Str(ask["name"]) ?? "", body, ("Cancel", "outline", null), ("OK", "play", "ok"));
        bool sent = false;
        void Send() { if (sent) return; sent = true; _ = Call("/api/cam_inputs", new JsonObject { ["id"] = oid, ["inputs"] = new JsonObject(boxes.Select(b => KeyValuePair.Create(b.Key, (JsonNode)b.Value.Text))) }); }
        foreach (var b in boxes.Values) b.KeyDown += (_, e) => { if (e.Key == Key.Enter) { Send(); w.Close(); e.Handled = true; } else if (e.Key == Key.Escape) w.Close(); };
        w.Opened += (_, _) => { var b = boxes.Values.First(); b.Focus(); b.SelectAll(); };
        foreach (var b in w.GetLogicalDescendants().OfType<Button>().Where(b => b.Classes.Contains("play"))) b.Click += (_, _) => Send();
        w.Closed += (_, _) => { if (_camAskWin != w) return; _camAskWin = null; Dispatcher.UIThread.Post(() => { if (!sent) _ = Call("/api/cam_inputs", new JsonObject { ["id"] = oid }); }); };
        w.Show(FrontWindow);
    }

    /// <summary>The camera's error under its script: gone once it works.</summary>
    (string id, TextBlock text) _camErr;
    void ShowCamError(string id, JsonObject cam)
    {
        if (_camErr.id != id || cam == null) return;
        var e = Str(cam["type"]) is null or "sim" ? "" : I18n.T(Str(cam["error"]) ?? "");
        if (_camErr.text.Text != e) _camErr.text.Text = e;
        _camErr.text.IsVisible = e != "";
    }

    /// <summary>Marker: framing marks drawn over this camera's view in the camera pane (any camera type).</summary>
    void AddCamMarker(JsonObject cam, string oid)
    {
        var types = Controls.CameraMarkers.Types;
        int cur = Math.Max(0, Array.FindIndex(types, t => t.id == (Str(cam["marker"]) ?? "none")));
        var box = new ComboBox { ItemsSource = types.Select(t => t.label).ToList(), SelectedIndex = cur, Width = 170 };
        ToolTip.SetTip(box, "View guides");
        box.SelectionChanged += async (_, _) =>
        {
            if (_syncing || box.SelectedIndex < 0) return;
            var c = new JsonObject { ["marker"] = types[box.SelectedIndex].id };
            if (oid == "sim") await Locked(s => { s.EnsureBase(); if (s.SimCamera != null) s.SimCamera["marker"] = c["marker"]!.DeepClone(); s.Version++; s.Commit(); });
            else await Call("/api/object_props", new JsonObject { ["id"] = oid, ["camera"] = c });
            await PollStatus();
        };
        _propsBody.Children.Add(new StackPanel { Orientation = Orientation.Horizontal, Spacing = 8, Margin = new Thickness(10, 4), Children = { T("Marker", 12, MutedB), box } });
    }

    /// <summary>The camera's record row (index.html .cam-ctrl-row): ▶ / ❚❚ adds a start / stop key on its timeline row at the
    /// playhead, or with Manual on starts / stops recording by hand (a Sony camera films on its card, the others to user_files/recordings).</summary>
    void AddCamRecord(JsonObject cam, string oid)
    {
        Task Set(JsonObject c) => oid == "sim"
            ? Locked(s => { s.EnsureBase(); if (s.SimCamera != null) foreach (var kv in c) s.SimCamera[kv.Key] = kv.Value?.DeepClone(); s.Version++; s.Commit(); })
            : Call("/api/object_props", new JsonObject { ["id"] = oid, ["camera"] = c });
        bool manual = B(cam["manual"]);
        bool on = manual ? B(cam["recording"]) : RecAtPlayhead(oid);
        var rec = Btn(on ? "❚❚" : "▶", on ? "tiny real" : "tiny");
        rec.Width = 40;
        ToolTip.SetTip(rec, manual ? "Start / stop recording now (Manual)" : on ? "Stop recording at the playhead (red key)" : "Start recording at the playhead (green key)");
        rec.Click += async (_, _) =>
        {
            if (manual && !on && !CamOn(cam)) { CamOffBubble(oid == "sim" ? "Sim Arm Cursor" : Str((_status["object"] as JsonObject)?["name"]) ?? oid); return; }
            if (manual) await Set(new JsonObject { ["manual"] = true, ["recording"] = !on });
            else await Call("/api/cam_rec_key", new JsonObject { ["id"] = oid, ["t"] = _tl.Playhead, ["rec"] = !on });
            _propKey = null; await PollStatus();
        };
        var man = new CheckBox { Content = "Manual", IsChecked = manual, FontSize = 12 };
        ToolTip.SetTip(man, "Manual recording");
        man.IsCheckedChanged += async (_, _) => { if (_syncing) return; await Set(new JsonObject { ["manual"] = man.IsChecked == true, ["recording"] = false }); _propKey = null; await PollStatus(); };
        _propsBody.Children.Add(new StackPanel { Orientation = Orientation.Horizontal, Spacing = 10, Margin = new Thickness(10, 4), Children = { T("Rec", 12, MutedB), rec, man } });
    }

    /// <summary>The camera's record state at the playhead from its track's keys (cameraRecordAtPlayhead).</summary>
    bool RecAtPlayhead(string oid)
    {
        var tr = (_status["tracks"] as JsonArray ?? new()).OfType<JsonObject>().FirstOrDefault(t => Str(t["id"]) == "cam_" + oid);
        bool rec = false;
        foreach (var k in (tr?["keys"] as JsonArray ?? new()).OfType<JsonObject>().OrderBy(k => D(k["t"])))
            if (D(k["t"]) <= _tl.Playhead + 1e-6) rec = B(k["rec"]) || B(k["record"]) || B(k["v"]); else break;
        return rec;
    }

    static JsonArray _webcamNames; static bool _webcamListing;
    /// <summary>Device: Sim, or a real camera by the name Windows lists, or by its number with "Enter index…" (then the list shows
    /// the number, "index_typed" in the camera), or "Auto" (index -1, what a new camera has): the first one that works, or the
    /// script's pick; ↻ lists them again. Under it: whether an OpenCV script runs on a real camera. Stored as before: type sim / webcam / opencv, and sony on cameras that have it.</summary>
    void AddCamDevice(JsonObject cam, string oid)
    {
        var type = Str(cam["type"]) ?? "sim"; bool script = type is "opencv" or "cv";
        var names = (_webcamNames ?? new JsonArray()).Select(n => n?.ToString() ?? "").ToList();
        int now = cam["cv_index"] is JsonNode ci ? (int)D(ci) : -1;
        if (cam["cv_index"] == null && type == "webcam") now = 0;     // older saves
        now = Math.Max(-1, now);
        // what each row sets (type, index); null = the row that asks
        // from Sim, a camera goes back to its script if it had one switched on
        var live = script || type != "webcam" && B(cam["use_script"]) ? "opencv" : "webcam";
        var rows = new List<((string type, int index)? to, string text)> { ((live, -1), I18n.T("Auto")), (("sim", now), I18n.T("Sim")) };
        if (type == "sony") rows.Add((("sony", now), "Sony"));
        rows.AddRange(names.Select((n, i) => (((string, int)?)(live, i), $"{i}: {n}")));
        int cur = type == "sim" ? 1 : type == "sony" ? 2 : B(cam["index_typed"]) && now >= 0 ? -1 : rows.FindIndex(r => r.to is (string t, int i) && t != "sim" && i == now);
        if (cur < 0) { cur = rows.Count; rows.Add(((live, now), now.ToString(CultureInfo.InvariantCulture))); }
        rows.Add((null, I18n.T("Enter index…")));
        var box = new ComboBox { Classes = { "noi18n" }, ItemsSource = rows.Select(r => r.text).ToList(), SelectedIndex = cur, Width = 190 };
        ToolTip.SetTip(box, "Camera list");
        async Task Set(JsonObject c)
        {
            await Call("/api/object_props", new JsonObject { ["id"] = oid, ["camera"] = c });
            _propKey = null; await PollStatus();
        }
        bool back = false;
        box.SelectionChanged += async (_, _) =>
        {
            int i = box.SelectedIndex;
            if (_syncing || back || i < 0 || i == cur) return;
            if (rows[i].to is (string t, int index))
            {
                await Set(t == "sim" ? new JsonObject { ["type"] = t, ["use_script"] = script } : new JsonObject { ["type"] = t, ["cv_index"] = index, ["index_typed"] = false });
                return;
            }
            back = true; box.SelectedIndex = cur; back = false;
            var text = await Dialogs.Dialogs.Prompt(this, "Camera index", "Whole number, 0 = first camera", type != "sim" && now >= 0 ? now.ToString(CultureInfo.InvariantCulture) : "");
            if (text == null) return;
            if (int.TryParse(text.Trim(), NumberStyles.None, CultureInfo.InvariantCulture, out int n) && n < 1000) await Set(new JsonObject { ["type"] = live, ["cv_index"] = n, ["index_typed"] = true });
            else Toast(I18n.T("The index must be a whole number from 0"), true);
        };
        var again = Btn("↻", "tiny"); again.Width = 30; again.IsEnabled = !_webcamListing; ToolTip.SetTip(again, "List the cameras again");
        again.Click += (_, _) => { again.IsEnabled = false; ListWebcams(true); };
        _propsBody.Children.Add(new StackPanel { Orientation = Orientation.Horizontal, Spacing = 8, Margin = new Thickness(10, 4), Children = { T("Device", 12, MutedB), box, again } });
        if (type is not ("sim" or "sony"))
        {
            var use = new CheckBox { Content = "Use OpenCV script", IsChecked = script, FontSize = 12, Margin = new Thickness(8, 0) };
            use.IsCheckedChanged += async (_, _) =>
            {
                if (_syncing) return;
                bool on = use.IsChecked == true;
                await Set(new JsonObject { ["type"] = on ? "opencv" : "webcam", ["use_script"] = on });
            };
            var useRow = new Border { Child = use };
            CamScriptDrop(useRow, oid); _propsBody.Children.Add(useRow);
        }
        if (_webcamNames == null) ListWebcams(false);
    }

    void ListWebcams(bool force)
    {
        if (_webcamListing || (_webcamNames != null && !force)) return;
        _webcamListing = true;
        Task.Run(() => WebcamHost.ListDevices()).ContinueWith(t => Dispatcher.UIThread.Post(() =>
        {
            _webcamListing = false; _webcamNames = t.Status == TaskStatus.RanToCompletion ? t.Result : new JsonArray();
            _propKey = null; RenderProps(_status["object"] as JsonObject);
        }));
    }

    // ------------------------------------------------------------ gimbal (gimbal.py panels)
    bool _gimWorld;
    readonly string[] _gimDirs = { "short", "short", "short" };

    async Task<JsonObject> GimbalPost(string oid, JsonObject b)
    {
        b["id"] = oid;
        var r = await Call("/api/gimbal", b);
        if (!B(r["ok"]) && Str(r["error"]) is string e) _statusLine.Text = e;
        _sceneDirty = true; await PollStatus();
        return r;
    }

    TextBlock GLabel(string key, IBrush fg = null)
    {
        var t = new TextBlock { FontSize = 12, Foreground = fg ?? TextB, Margin = new Thickness(10, 4), TextWrapping = TextWrapping.Wrap };
        _labels[key] = t; return t;
    }

    /// <summary>The mount (the Gimbal object itself): drive, model file, recalibrate, connection.</summary>
    void AddGimbalSection(JsonObject gim, string oid)
    {
        var cfg = gim["cfg"] as JsonObject ?? new JsonObject();
        Divider();
        _propsBody.Children.Add(Sec("Gimbal", Switch("Off", "Drive", B(cfg["drive"]), on => _ = GimbalPost(oid, new JsonObject { ["cfg"] = new JsonObject { ["drive"] = on } }))));
        _propsBody.Children.Add(GLabel("gstate"));
        var models = (gim["models"] as JsonArray ?? new JsonArray()).Select(n => Str(n)).ToList();
        var cur = Str((gim["model"] as JsonObject)?["file"]) ?? "dji_rs4.json";
        if (!models.Contains(cur)) models.Insert(0, cur);
        var model = new ComboBox { ItemsSource = models, SelectedItem = cur, HorizontalAlignment = HorizontalAlignment.Stretch };
        ToolTip.SetTip(model, "Gimbal model file");
        model.SelectionChanged += (_, _) => { if (!_syncing && model.SelectedItem is string f && f != cur) _ = GimbalPost(oid, new JsonObject { ["cfg"] = new JsonObject { ["model"] = f } }); };
        _propsBody.Children.Add(Labelled("Model", model));
        if (Str((gim["model"] as JsonObject)?["error"]) is { Length: > 0 } merr) _propsBody.Children.Add(Note(merr, "#de8078"));
        var cal = Btn("Recalibrate (home pose)", "act outline"); cal.Height = 30; cal.Margin = new Thickness(10, 6); cal.HorizontalAlignment = HorizontalAlignment.Stretch;
        ToolTip.SetTip(cal, "Set gimbal zero pose");
        cal.Click += async (_, _) => await GimbalPost(oid, new JsonObject { ["action"] = "calibrate" });
        _propsBody.Children.Add(cal);
        _propsBody.Children.Add(GLabel("gcalib", MutedB));
        _propsBody.Children.Add(Sec("Connection"));
        void Cfg(string key, JsonNode v) => _ = GimbalPost(oid, new JsonObject { ["cfg"] = new JsonObject { [key] = v } });
        var script = Field("gscript", true, () => Cfg("script", _fields["gscript"].Text.Trim()));
        script.Watermark = "rs4_can.py (bundled)";
        _propsBody.Children.Add(Labelled("Script", script)); SetFieldNow(script, Str(cfg["script"]) ?? "");
        var iface = Field("giface", true, () => Cfg("interface", _fields["giface"].Text.Trim()));
        _propsBody.Children.Add(Labelled("Interface", iface)); SetFieldNow(iface, Str(cfg["interface"]) ?? "canalystii");
        var ch = Field("gchan", true, () => Cfg("channel", (int)(Parse(_fields["gchan"].Text) ?? 0)));
        _propsBody.Children.Add(Labelled("Channel", ch)); SetFieldNow(ch, Str(cfg["channel"]) ?? "0");
        var br = Field("gbit", true, () => Cfg("bitrate", (int)(Parse(_fields["gbit"].Text) ?? 1000000)));
        _propsBody.Children.Add(Labelled("Bitrate", br)); SetFieldNow(br, Str(cfg["bitrate"]) ?? "1000000");
        var mv = Field("gmoves", true, () => Cfg("move_s", Parse(_fields["gmoves"].Text) ?? 2.0));
        ToolTip.SetTip(mv, "Gimbal move time");
        _propsBody.Children.Add(Labelled("Move time (s)", mv)); SetFieldNow(mv, F2(D(cfg["move_s"])));
    }

    /// <summary>The Sim Gimbal Cursor (target, move, copy) or the Real Gimbal Cursor (angles read).</summary>
    void BuildGimbalPart(JsonObject gim, string oid, string part)
    {
        var names = (gim["joint_names"] as JsonArray)?.Select(n => Str(n)).ToArray() ?? new[] { "J1", "J2", "J3" };
        if (part == "real")
        {
            _propsBody.Children.Add(Sec("Real Gimbal Cursor"));
            _propsBody.Children.Add(GLabel("greal"));
            _propsBody.Children.Add(GLabel("grealw", MutedB));
            var use = Btn("Use as target", "act outline"); use.Height = 30; use.Margin = new Thickness(10, 6); use.HorizontalAlignment = HorizontalAlignment.Stretch;
            ToolTip.SetTip(use, "Copy to Sim gimbal");
            use.Click += async (_, _) => await GimbalPost(oid, new JsonObject { ["action"] = "use_read" });
            _propsBody.Children.Add(use);
            return;
        }
        _propsBody.Children.Add(Sec("Sim Gimbal Cursor"));
        _propsBody.Children.Add(Sec("Target (°)", Switch("Joints", "World", _gimWorld, on => { _gimWorld = on; _propKey = null; RenderProps(_status["object"] as JsonObject); })));
        void Commit()
        {
            var v = Read("g0", "g1", "g2");
            _ = GimbalPost(oid, _gimWorld ? new JsonObject { ["world_target"] = new JsonArray(v[0], v[1], v[2]) } : new JsonObject { ["target"] = new JsonArray(v[0], v[1], v[2]) });
        }
        _propsBody.Children.Add(Triple(_gimWorld ? new[] { "yaw", "pit", "roll" } : names, new[] { "g0", "g1", "g2" }, true, Commit));
        _propsBody.Children.Add(GLabel("gik", MutedB));
        var move = Btn("Move real to sim", "act real"); move.Height = 30; move.Margin = new Thickness(10, 6); move.HorizontalAlignment = HorizontalAlignment.Stretch;
        _labels["gmovebtn"] = new TextBlock(); move.Tag = "gmove";
        move.Click += async (_, _) => await GimbalPost(oid, new JsonObject { ["action"] = "move", ["direction"] = new JsonArray(_gimDirs.Select(d => (JsonNode)d).ToArray()) });
        _propsBody.Children.Add(move);
        var dirs = new StackPanel { Orientation = Orientation.Horizontal, Spacing = 4, Margin = new Thickness(10, 0, 10, 4) };
        ToolTip.SetTip(dirs, "Turn direction");
        for (int i = 0; i < 3; i++)
        {
            int k = i;
            var cb = new ComboBox { ItemsSource = new[] { "Shortest", "CW", "CCW" }, SelectedIndex = Array.IndexOf(new[] { "short", "cw", "ccw" }, _gimDirs[i]), Width = 92, FontSize = 11 };
            cb.SelectionChanged += (_, _) => _gimDirs[k] = new[] { "short", "cw", "ccw" }[Math.Max(0, cb.SelectedIndex)];
            dirs.Children.Add(T(names[i], 11, MutedB)); dirs.Children.Add(cb);
        }
        _propsBody.Children.Add(dirs);
        _propsBody.Children.Add(GLabel("gvs", MutedB));
        var use2 = Btn("Copy real pose to sim", "act outline"); use2.Height = 30; use2.Margin = new Thickness(10, 6); use2.HorizontalAlignment = HorizontalAlignment.Stretch;
        use2.Click += async (_, _) => await GimbalPost(oid, new JsonObject { ["action"] = "use_read" });
        _propsBody.Children.Add(use2);
        _propsBody.Children.Add(GLabel("gerr", Br("#de8078")));
    }

    void FillGimbal(JsonObject g, string part)
    {
        var inv = CultureInfo.InvariantCulture;
        var names = (g["joint_names"] as JsonArray)?.Select(n => Str(n)).ToArray() ?? new[] { "J1", "J2", "J3" };
        var read = Arr(g["read"]); var tgt = Arr(g["target"]) ?? new double[3];
        string Angles(double[] a) => string.Join("   ", a.Select((v, i) => $"{names[i]} {v.ToString("0.0", inv)}°"));
        void L(string k, string text) { if (_labels.TryGetValue(k, out var t)) { t.Text = text; t.IsVisible = text.Length > 0; } }
        string cmd = Str(g["cmd_err"]) ?? "";
        L("gstate", (read != null ? "Reading  " + Angles(read) : Str(g["read_err"]) ?? "Not reading")
            + (B(g["joint_drive"]) ? $"\nHandle {D(g["tilt"]):0}° from upright: J1 / J3 driven as joints, J2 held." : "") + (cmd.Length > 0 ? "\n" + cmd : ""));
        L("gcalib", Str((g["calib"] as JsonObject)?["text"]) ?? "");
        L("greal", read != null ? Angles(read) : Str(g["read_err"]) ?? "Not reading");
        L("grealw", Arr(g["world_real"]) is double[] wr ? $"World: yaw {wr[0]:0.0}°, pitch {wr[1]:0.0}°, roll {wr[2]:0.0}°" : "");
        var w = Arr(g["world"]) ?? new double[3];
        var vals = _gimWorld ? w : tgt;
        for (int i = 0; i < 3; i++) SetField("g" + i, vals[i].ToString("0.0#", inv));
        bool aiming = B((g["look"] as JsonObject)?["added"]) && B((g["look"] as JsonObject)?["on"]);
        L("gik", aiming ? "Look At is aiming the gimbal." + (Str(g["look_err"]) is { Length: > 0 } le ? " " + le : "")
            : _gimWorld && D(g["ik_err"]) is double ie && ie > 0.5 ? $"Out of reach: {ie:0.0}° off" : _gimWorld ? "" : $"World: yaw {w[0]:0.0}°, pitch {w[1]:0.0}°, roll {w[2]:0.0}°");
        L("gvs", read != null ? "Real: " + Angles(read) : "");
        L("gerr", part == "sim" ? ((Str(g["read_err"]) ?? "") + (cmd.Length > 0 ? "  " + cmd : "")).Trim() : "");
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
        if (_rotDeg) { SetField("orx", F2(rpy.X / MathX.Deg)); SetField("ory", F2(rpy.Y / MathX.Deg)); SetField("orz", F2(rpy.Z / MathX.Deg)); }
        else { SetField("orx", F4(rpy.X)); SetField("ory", F4(rpy.Y)); SetField("orz", F4(rpy.Z)); }
        SetField("qw", F4(w[0])); SetField("qx", F4(w[1])); SetField("qy", F4(w[2])); SetField("qz", F4(w[3]));
        if (Arr(obj["scale"]) is double[] sc) { SetField("sx", F4(sc[0])); SetField("sy", F4(sc[1])); SetField("sz", F4(sc[2])); }
        SetField("name", Str(obj["name"]) ?? "");
    }

    async Task PostProps(JsonObject body)
    {
        var r = await Call("/api/object_props", body);
        if (!B(r["ok"]) && Str(r["error"]) is string e) _statusLine.Text = e;
        foreach (var f in _fields.Values) f.Tag = false;
        _sceneDirty = true;
        if (r["pause_break"] != null) { await AskPauseBreak(); return; }   // a pause keyframe typed out of its stop
        await PollStatus();
    }
}
