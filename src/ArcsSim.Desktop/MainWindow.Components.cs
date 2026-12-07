using System.Text.Json.Nodes;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Layout;
using Avalonia.Media;
using ArcsSim.MathUtil;
using ArcsSim.Runtime;
using static ArcsSim.Desktop.Backend;

namespace ArcsSim.Desktop;

/// <summary>Components in Properties: Look At, Camera, Collider, Animate, and the "+" menu that adds them.
/// Which object takes which comes from the server (Sim.ComponentsFor, index.html compMenu rules).</summary>
public sealed partial class MainWindow
{
    static readonly Dictionary<string, string> CompLabels = new() { ["track"] = "Look At", ["camera"] = "Camera", ["collider"] = "Collider", ["anim"] = "Animate" };

    static bool Added(JsonNode n) => n is JsonObject o && B(o["added"]);

    /// <summary>Component state that changes the panel's layout (rebuild when it differs).</summary>
    static string CompSig(JsonObject obj)
    {
        if (obj == null) return "";
        var keys = (obj["anim"] as JsonObject)?["keys"] as JsonArray;
        return string.Join("|", obj["track"]?.ToJsonString() is string t && Added(obj["track"]) ? t : "", Added(obj["collider"]) ? obj["collider"].ToJsonString() : "",
            keys?.ToJsonString() ?? (Added(obj["anim"]) ? "anim" : ""), Added((obj["gimbal"] as JsonObject)?["look"]) ? (obj["gimbal"] as JsonObject)["look"].ToJsonString() : "",
            B(obj["collision"]), Str(obj["gimbal_part"]), (_lastObjNames ?? ""));
    }
    static string _lastObjNames;

    bool HasComp(JsonObject obj, string c, bool simGimbal) => c switch
    {
        "track" => simGimbal ? Added((obj["gimbal"] as JsonObject)?["look"]) : Added(obj["track"]),
        "camera" => obj["camera"] is JsonObject,
        "collider" => Added(obj["collider"]) || obj["collider"] is JsonObject co && co["enabled"] != null,
        "anim" => Added(obj["anim"]),
        _ => false,
    };

    void AddComponents(JsonObject obj, string kind)
    {
        var comps = (obj["components"] as JsonArray)?.Select(n => n?.ToString()).ToList() ?? new List<string>();
        if (comps.Count == 0) return;
        string id = kind is "sim" ? "sim" : kind == "bot" ? "sim_bot" : Str(obj["id"]);
        bool simGimbal = kind == "gimbal" && Str(obj["gimbal_part"]) == "sim";
        if (comps.Contains("track") && HasComp(obj, "track", simGimbal)) AddLookAtSection(obj, kind, simGimbal);
        if (comps.Contains("camera") && obj["camera"] is JsonObject cam) AddCameraSection(cam, id);
        if (comps.Contains("collider") && HasComp(obj, "collider", simGimbal)) AddColliderSection(obj, kind, simGimbal);
        if (comps.Contains("anim") && Added(obj["anim"])) AddAnimSection(obj);

        var add = Btn("+", "tiny"); add.Margin = new Thickness(0, 16, 0, 0); add.HorizontalAlignment = HorizontalAlignment.Center;
        ToolTip.SetTip(add, "Add a component");
        var menu = new ContextMenu();
        foreach (var c in comps)
        {
            bool has = HasComp(obj, c, simGimbal);
            var it = new MenuItem { Header = CompLabels.GetValueOrDefault(c, c), IsEnabled = !has };
            it.Click += async (_, _) => { await AddComponent(c, obj, kind, id, simGimbal); _propKey = null; await PollStatus(); };
            menu.Items.Add(it);
        }
        add.ContextMenu = menu;
        add.Click += (_, _) => menu.Open(add);
        _propsBody.Children.Add(add);
    }

    async Task AddComponent(string c, JsonObject obj, string kind, string id, bool simGimbal)
    {
        JsonObject r = null;
        switch (c)
        {
            case "track" when simGimbal:
                r = await Call("/api/gimbal", new JsonObject { ["id"] = id, ["look"] = new JsonObject { ["added"] = true, ["on"] = true, ["target"] = "" } }); break;
            case "track":
                var b = new JsonObject { ["added"] = true };
                if (kind == "waypoint") b["index"] = obj["index"]?.DeepClone();
                r = await Call("/api/track_object", b); break;
            case "camera":
                r = await Call("/api/add_camera_component", kind == "sim" ? new JsonObject { ["kind"] = "sim" } : new JsonObject { ["id"] = id }); break;
            case "collider":
                r = await Call("/api/collider", new JsonObject { ["id"] = id, ["kind"] = kind == "bot" ? "bot" : null, ["act"] = "add" }); break;
            case "anim":
                r = await Call("/api/anim", new JsonObject { ["id"] = id, ["action"] = "add" }); break;
        }
        if (r != null && !B(r["ok"]) && Str(r["error"]) is string e) _statusLine.Text = e;
        _sceneDirty = true;
    }

    Button RemoveBtn(string tip, Func<Task> act)
    {
        var rm = Btn("✕", "tiny"); ToolTip.SetTip(rm, tip);
        rm.Click += async (_, _) => { await act(); _propKey = null; _sceneDirty = true; await PollStatus(); };
        return rm;
    }

    void Divider() => _propsBody.Children.Add(new Border { Height = 1, Background = Br("#2a2b31"), Margin = new Thickness(10, 14, 10, 0) });

    Control Labelled(string label, Control c) => new DockPanel { Margin = new Thickness(10, 4), Children = { new TextBlock { Text = label, FontSize = 12, Foreground = MutedB, Width = 70, VerticalAlignment = VerticalAlignment.Center }, c } };

    CheckBox Check(string text, bool on, Action<bool> changed)
    {
        var cb = new CheckBox { Content = new TextBlock { Text = text, FontSize = 12, Foreground = TextB }, IsChecked = on, Margin = new Thickness(10, 2) };
        cb.IsCheckedChanged += (_, _) => { if (!_syncing) changed(cb.IsChecked == true); };
        return cb;
    }

    /// <summary>Scene objects a Look At can aim at: (id, name).</summary>
    List<(string id, string name)> TargetObjects(string self)
    {
        var objs = (_status?["scene_objects"] as JsonArray ?? new()).OfType<JsonObject>()
            .Where(o => Str(o["id"]) != self).Select(o => (Str(o["id"]), Str(o["name"]) ?? Str(o["id"]))).ToList();
        _lastObjNames = string.Join(",", objs.Select(o => o.Item1 + ":" + o.Item2));
        return objs;
    }

    /// <summary>Look At's ○ tool pick in progress: the next object clicked (3D view or list) becomes the tool.</summary>
    Func<string, Task<bool>> _toolPick;

    /// <summary>A click while ○ is waiting for a tool: true when it was taken as the tool pick.</summary>
    async Task<bool> TakeToolPick(string id)
    {
        if (_toolPick == null || string.IsNullOrEmpty(id)) return false;
        var f = _toolPick;
        if (!await f(id)) return true;
        _toolPick = null; _statusLine.Text = "";
        _propKey = null; await PollStatus();
        return true;
    }

    // ------------------------------------------------------------ Look At
    void AddLookAtSection(JsonObject obj, string kind, bool simGimbal)
    {
        string oid = Str(obj["id"]);
        var rec = simGimbal ? (obj["gimbal"] as JsonObject)?["look"] as JsonObject ?? new JsonObject() : obj["track"] as JsonObject ?? new JsonObject();
        JsonObject Base() => kind == "waypoint" ? new JsonObject { ["index"] = obj["index"]?.DeepClone() } : new JsonObject();
        async Task Post(JsonObject b)
        {
            if (simGimbal)
            {
                var look = (JsonObject)rec.DeepClone();
                foreach (var kv in b) look[kv.Key] = kv.Value?.DeepClone();
                await Call("/api/gimbal", new JsonObject { ["id"] = oid, ["look"] = look });
            }
            else
            {
                var body = Base(); foreach (var kv in b) body[kv.Key] = kv.Value?.DeepClone();
                var r = await Call("/api/track_object", body);
                if (!B(r["ok"]) && Str(r["error"]) is string e) _statusLine.Text = e;
            }
            _propKey = null; _sceneDirty = true; await PollStatus();
        }
        Divider();
        var rm = RemoveBtn("Remove the Look At component", () => Post(simGimbal ? new JsonObject { ["added"] = false, ["on"] = false } : new JsonObject { ["remove"] = true }));
        _propsBody.Children.Add(Sec("Look At", rm));
        _propsBody.Children.Add(Check("Aim at the target", B(rec["on"]), on => _ = Post(new JsonObject { ["on"] = on })));

        string tkey = simGimbal ? "target" : "name";
        var targets = simGimbal ? ((obj["gimbal"] as JsonObject)?["look_targets"] as JsonArray ?? new()).Select(n => (id: Str(n), name: Str(n))).ToList() : TargetObjects(null);
        if (!simGimbal) targets.Insert(0, (Sim.PrimaryTargetName, Sim.PrimaryTargetName));   // the camera script's moving target
        var names = new List<string> { "(none)" }; names.AddRange(targets.Select(t => t.name));
        var cur = Str(rec[tkey]) ?? "";
        int sel = targets.FindIndex(t => t.id == cur || t.name == cur);
        var combo = new ComboBox { ItemsSource = names, SelectedIndex = sel + 1, HorizontalAlignment = HorizontalAlignment.Stretch };
        combo.SelectionChanged += (_, _) =>
        {
            if (_syncing) return;
            int i = combo.SelectedIndex - 1;
            _ = Post(new JsonObject { [tkey] = i >= 0 ? targets[i].id : "" });
        };
        _propsBody.Children.Add(Labelled("Target", combo));
        if (simGimbal)
        {
            if (Str((obj["gimbal"] as JsonObject)?["look_err"]) is { Length: > 0 } le) _propsBody.Children.Add(Note(le, "#e05555"));
            _propsBody.Children.Add(Note("Turns only the model's aim joints (others held at 0) so the lens points at the target, live; it overrides the gimbal frames. During a run the real gimbal follows in short moves."));
            return;
        }
        if (B(rec["error"])) _propsBody.Children.Add(Note("The target is gone: pick another one.", "#e05555"));
        // Tool: aim from an object on the Sim Arm Cursor (its local transform fills the offsets and follows it)
        var tools = (rec["tools"] as JsonArray ?? new()).OfType<JsonObject>().Select(t => (id: Str(t["id"]), name: Str(t["name"]))).ToList();
        var toolNames = new List<string> { "(cursor)" }; toolNames.AddRange(tools.Select(t => t.name));
        var curTool = Str(rec["tool"]) ?? "";
        var toolCombo = new ComboBox { ItemsSource = toolNames, SelectedIndex = tools.FindIndex(t => t.id == curTool || t.name == curTool) + 1, HorizontalAlignment = HorizontalAlignment.Stretch, IsEnabled = tools.Count > 0 };
        ToolTip.SetTip(toolCombo, "Aim from an object on the Sim Arm Cursor (a camera aims along its view): its transform fills the offsets below and they follow it when it moves.");
        toolCombo.SelectionChanged += (_, _) =>
        {
            if (_syncing) return;
            int i = toolCombo.SelectedIndex - 1;
            _ = Post(new JsonObject { ["tool"] = i >= 0 ? tools[i].id : "" });
        };
        // ○: pick the tool by clicking it in the 3D view or the object list (index.html #trackToolPick)
        var pickBtn = Btn("○", _toolPick != null ? "tiny sim" : "tiny"); pickBtn.Width = 28; pickBtn.IsEnabled = tools.Count > 0;
        ToolTip.SetTip(pickBtn, "Select the tool from the 3D view or the object list");
        var toolIds = tools.Select(t => t.id).ToHashSet();
        pickBtn.Click += (_, _) =>
        {
            if (_toolPick != null) { _toolPick = null; _statusLine.Text = ""; }
            else
            {
                _toolPick = async tid => { if (!toolIds.Contains(tid)) { _statusLine.Text = "Pick an object on the Sim Arm Cursor"; return false; } await Post(new JsonObject { ["tool"] = tid }); return true; };
                _statusLine.Text = "Click the tool in the 3D view or the object list (Esc or ○ again to cancel)";
            }
            _propKey = null; RenderProps(_status["object"] as JsonObject);
        };
        var toolRow = new DockPanel();
        DockPanel.SetDock(pickBtn, Dock.Right); pickBtn.Margin = new Thickness(6, 0, 0, 0);
        toolRow.Children.Add(pickBtn); toolRow.Children.Add(toolCombo);
        _propsBody.Children.Add(Labelled("Tool", toolRow));
        if (Sim.IsPrimary(cur))
        {
            _propsBody.Children.Add(Check("Live: follow it as it moves", B(rec["live"]), on =>
                _ = Call("/api/track_object", new JsonObject { ["live"] = on }).ContinueWith(_ => { _propKey = null; })));
            var lv = (_status?["sim"] as JsonObject)?["live"] as JsonObject ?? (_status?["real"] as JsonObject)?["live"] as JsonObject;
            if (B(rec["live"]))
                _propsBody.Children.Add(Note(lv != null && lv["dev_deg"] != null
                    ? $"Aim turned {D(lv["dev_deg"]):F1}° from the bake, {D(lv["lag_deg"]):F1}° behind the target." + (Str(lv["err"]) is string le && le != "" ? " " + le : "")
                    : "Simulate and Run re-aim the baked path at the Primary target where it is now (Real Time Motion in Preferences). A real run streams the path from the app."));
            else if (!B(rec["valid"])) _propsBody.Children.Add(Note("No camera script is reporting a primary target right now."));
        }

        void CommitOffsets()
        {
            var r = Read("lrx", "lry", "lrz").Select(d => d * MathX.Deg).ToArray();
            var p = Read("lpx", "lpy", "lpz");
            _ = Post(new JsonObject { ["offset"] = new JsonArray(r.Select(v => (JsonNode)v).ToArray()), ["pos_offset"] = new JsonArray(p.Select(v => (JsonNode)v).ToArray()) });
        }
        _propsBody.Children.Add(Sec("Rot offset (°)"));
        _propsBody.Children.Add(Triple(new[] { "rx", "ry", "rz" }, new[] { "lrx", "lry", "lrz" }, true, CommitOffsets));
        _propsBody.Children.Add(Sec("Pos offset (m)"));
        _propsBody.Children.Add(Triple(new[] { "x", "y", "z" }, new[] { "lpx", "lpy", "lpz" }, true, CommitOffsets));
        var off = Arr(rec["offset"]) ?? new double[3]; var po = Arr(rec["pos_offset"]) ?? new double[3];
        string[] rk = { "lrx", "lry", "lrz" }, pk = { "lpx", "lpy", "lpz" };
        for (int i = 0; i < 3; i++)
        {
            SetFieldNow(_fields[rk[i]], F2((i < off.Length ? off[i] : 0) / MathX.Deg));
            SetFieldNow(_fields[pk[i]], F4(i < po.Length ? po[i] : 0));
        }
        if (kind == "waypoint") _propsBody.Children.Add(Note("The waypoint turns to face its target now and before every bake."));
    }

    Control Note(string text, string colour = null) => new TextBlock { Text = text, FontSize = 11, Foreground = colour != null ? Br(colour) : MutedB, Margin = new Thickness(10, 4), TextWrapping = TextWrapping.Wrap };

    // ------------------------------------------------------------ Collider
    /// <summary>The Collider section; a click anywhere on it shows the green outlines (colliders.begin_collider_edit).</summary>
    void AddColliderSection(JsonObject obj, string kind, bool simGimbal)
    {
        int start = _propsBody.Children.Count;
        AddColliderControls(obj, kind, simGimbal);
        var moved = _propsBody.Children.Skip(start).ToList();
        foreach (var c in moved) _propsBody.Children.Remove(c);
        var box = new StackPanel();
        foreach (var c in moved) box.Children.Add(c);
        var wrap = new Border { Background = Brushes.Transparent, Child = box };
        string id = kind == "bot" ? "sim_bot" : Str(obj["id"])?.Split('#')[0];
        wrap.AddHandler(PointerPressedEvent, (_, _) =>
        {
            _ = Call("/api/collider", new JsonObject { ["id"] = id, ["kind"] = kind == "bot" ? "bot" : null, ["act"] = "edit" }).ContinueWith(_ => _sceneDirty = true);
        }, Avalonia.Interactivity.RoutingStrategies.Tunnel);
        _propsBody.Children.Add(wrap);
    }

    void AddColliderControls(JsonObject obj, string kind, bool simGimbal)
    {
        string id = kind == "bot" ? "sim_bot" : Str(obj["id"])?.Split('#')[0];
        var rec = obj["collider"] as JsonObject ?? new JsonObject();
        async Task Post(JsonObject b)
        {
            b["id"] = id; if (kind == "bot") b["kind"] = "bot";
            var r = await Call("/api/collider", b);
            if (!B(r["ok"]) && Str(r["error"]) is string e) _statusLine.Text = e;
            _propKey = null; _sceneDirty = true; await PollStatus();
        }
        Divider();
        _propsBody.Children.Add(Sec("Collider", RemoveBtn("Remove the Collider component", () => Post(new JsonObject { ["act"] = "remove" }))));
        _propsBody.Children.Add(Check("Enabled", B(rec["enabled"]), on => _ = Post(new JsonObject { ["enabled"] = on })));
        _propsBody.Children.Add(Check("Stop simulation if collide", B(rec["stop"]), on => _ = Post(new JsonObject { ["stop"] = on })));
        if (B(obj["collision"])) _propsBody.Children.Add(Note("Touching another collider", "#e05555"));
        if (kind == "bot" || simGimbal || rec["items"] is not JsonArray items)
        {
            var m = Field("cmargin", true, () => _ = Post(new JsonObject { ["margin"] = Parse(_fields["cmargin"].Text) ?? 0 }));
            SetFieldNow(m, F4(D(rec["margin"])));
            _propsBody.Children.Add(Labelled("Margin (m)", m));
            _propsBody.Children.Add(Note(kind == "bot" ? "One hull per link of the arm, grown by the margin. Click this panel to see the outlines; checked against object colliders while Simulate runs."
                : "The gimbal's body, grown by the margin. Click this panel to see the outlines."));
            return;
        }
        if (B(rec["has_parent"]))
            _propsBody.Children.Add(Check("Ignore parent collider", B(rec["ignore_parent"]), on => _ = Post(new JsonObject { ["ignore_parent"] = on })));
        // one entry per box (colliders.py items): shape, centre, rotation (°), size or diameter
        for (int i = 0; i < items.Count; i++)
        {
            if (items[i] is not JsonObject ci) continue;
            int idx = i; string k = "c" + i;
            bool sphere = Str(ci["shape"]) == "sphere";
            var shape = new ComboBox { ItemsSource = new[] { "Cube", "Sphere" }, SelectedIndex = sphere ? 1 : 0, Width = 96 };
            shape.SelectionChanged += (_, _) => { if (!_syncing) _ = Post(new JsonObject { ["act"] = "item", ["index"] = idx, ["shape"] = shape.SelectedIndex == 1 ? "sphere" : "cube" }); };
            var del = Btn("−", "tiny"); ToolTip.SetTip(del, "Delete this collider box");
            del.Click += (_, _) => _ = Post(new JsonObject { ["act"] = "remove_item", ["index"] = idx });
            var head = new DockPanel { Margin = new Thickness(10, 10, 10, 2) };
            DockPanel.SetDock(del, Dock.Right); head.Children.Add(del);
            DockPanel.SetDock(shape, Dock.Right); shape.Margin = new Thickness(0, 0, 6, 0); head.Children.Add(shape);
            head.Children.Add(T("Collider " + (i + 1), 13, TextB, FontWeight.SemiBold));
            _propsBody.Children.Add(head);
            void CommitItem()
            {
                var e = Read(k + "rx", k + "ry", k + "rz").Select(v => v * Math.PI / 180).ToArray();
                var q = ArcsSim.MathUtil.Quat.FromRpy(e[0], e[1], e[2]);
                double[] size = sphere ? Enumerable.Repeat(Math.Max(1e-3, Math.Abs(Read(k + "d")[0])), 3).ToArray()
                    : Read(k + "sx", k + "sy", k + "sz").Select(v => Math.Max(1e-3, Math.Abs(v))).ToArray();
                _ = Post(new JsonObject
                {
                    ["act"] = "item", ["index"] = idx,
                    ["pos"] = new JsonArray(Read(k + "px", k + "py", k + "pz").Select(v => (JsonNode)v).ToArray()),
                    ["wxyz"] = new JsonArray(q.W, q.X, q.Y, q.Z),
                    ["scale"] = new JsonArray(size.Select(v => (JsonNode)v).ToArray()),
                });
            }
            _propsBody.Children.Add(Sec("Centre (m)"));
            _propsBody.Children.Add(Triple(new[] { "x", "y", "z" }, new[] { k + "px", k + "py", k + "pz" }, true, CommitItem));
            _propsBody.Children.Add(Sec("Rotation (°)"));
            _propsBody.Children.Add(Triple(new[] { "rx", "ry", "rz" }, new[] { k + "rx", k + "ry", k + "rz" }, true, CommitItem));
            var p = Arr(ci["pos"]) ?? new double[3]; var sc = Arr(ci["scale"]) ?? new[] { 0.1, 0.1, 0.1 };
            var qa = Arr(ci["wxyz"]) is { Length: 4 } qq ? qq : new[] { 1.0, 0, 0, 0 };
            var rpy = new ArcsSim.MathUtil.Quat(qa[0], qa[1], qa[2], qa[3]).ToRpy();
            if (sphere)
            {
                var d = Field(k + "d", true, CommitItem);
                _propsBody.Children.Add(Labelled("Diameter", d));
                SetFieldNow(d, F4(sc.Max()));
            }
            else
            {
                _propsBody.Children.Add(Sec("Size (m)"));
                _propsBody.Children.Add(Triple(new[] { "x", "y", "z" }, new[] { k + "sx", k + "sy", k + "sz" }, true, CommitItem));
                for (int j = 0; j < 3; j++) SetFieldNow(_fields[k + "s" + "xyz"[j]], F4(sc[j]));
            }
            var rr = new[] { rpy.X, rpy.Y, rpy.Z };
            for (int j = 0; j < 3; j++)
            {
                SetFieldNow(_fields[k + "p" + "xyz"[j]], F4(p[j]));
                SetFieldNow(_fields[k + "r" + "xyz"[j]], (rr[j] * 180 / Math.PI).ToString("0.00", System.Globalization.CultureInfo.InvariantCulture));
            }
        }
        var add = Btn("+ Add collider box", "act outline");
        add.HorizontalAlignment = HorizontalAlignment.Stretch; add.Margin = new Thickness(10, 10, 10, 2);
        add.Click += (_, _) => _ = Post(new JsonObject { ["act"] = "add_item" });
        _propsBody.Children.Add(add);
        _propsBody.Children.Add(Note("Click this panel to see the outlines in green. While Simulate runs, colliders that touch turn red."));
    }

    // ------------------------------------------------------------ Animate
    void AddAnimSection(JsonObject obj)
    {
        string id = Str(obj["id"]);
        var anim = obj["anim"] as JsonObject;
        async Task Post(JsonObject b)
        {
            b["id"] = id;
            var r = await Call("/api/anim", b);
            if (!B(r["ok"]) && Str(r["error"]) is string e) _statusLine.Text = e;
            _propKey = null; _sceneDirty = true; await PollStatus();
        }
        Divider();
        _propsBody.Children.Add(Sec("Animate", RemoveBtn("Remove the Animate component", () => Post(new JsonObject { ["action"] = "remove" }))));
        var ins = Btn("Insert key at playhead", "act outline"); ins.Height = 30; ins.Margin = new Thickness(10, 6); ins.HorizontalAlignment = HorizontalAlignment.Stretch;
        ins.Click += async (_, _) => await Post(new JsonObject { ["action"] = "insert_key" });
        _propsBody.Children.Add(ins);
        var keys = (anim?["keys"] as JsonArray ?? new()).OfType<JsonObject>().ToList();
        if (keys.Count == 0) _propsBody.Children.Add(Note("No keys yet: move the playhead, place the object, then insert a key."));
        for (int i = 0; i < keys.Count; i++)
        {
            int k = i;
            var t = Field("akt" + k, true, () => _ = Post(new JsonObject { ["action"] = "edit_key", ["index"] = k, ["t"] = Parse(_fields["akt" + k].Text) ?? 0 }));
            t.Width = 70; SetFieldNow(t, F2(D(keys[k]["t"])));
            var del = Btn("✕", "tiny"); ToolTip.SetTip(del, "Delete this key");
            del.Click += async (_, _) => await Post(new JsonObject { ["action"] = "delete_keys", ["indices"] = new JsonArray(k) });
            var go = Btn("Go", "tiny"); ToolTip.SetTip(go, "Move the playhead to this key");
            double kt = D(keys[k]["t"]);
            go.Click += async (_, _) => { await Call("/api/playhead", new JsonObject { ["t"] = kt }); _sceneDirty = true; await PollStatus(); };
            var row = new StackPanel { Orientation = Orientation.Horizontal, Spacing = 6, Margin = new Thickness(10, 2), Children = { T($"Key {k}", 12, MutedB), t, T("s", 12, MutedB), go, del } };
            _propsBody.Children.Add(row);
        }
        // speed / acceleration limits: the timeline's frames turn orange past them (animate.set_limits)
        var ms = Field("amaxv", true, () => _ = Post(new JsonObject { ["action"] = "limits", ["max_speed"] = Parse(_fields["amaxv"].Text) ?? 1.0 }));
        var ma = Field("amaxa", true, () => _ = Post(new JsonObject { ["action"] = "limits", ["max_acc"] = Parse(_fields["amaxa"].Text) ?? 2.0 }));
        SetFieldNow(ms, F2(D(anim?["max_speed"], 1.0))); SetFieldNow(ma, F2(D(anim?["max_acc"], 2.0)));
        _propsBody.Children.Add(Labelled("Max speed", new DockPanel { Children = { T(" m/s", 12, MutedB).Also(x => DockPanel.SetDock(x, Dock.Right)), ms } }));
        _propsBody.Children.Add(Labelled("Max accel", new DockPanel { Children = { T(" m/s²", 12, MutedB).Also(x => DockPanel.SetDock(x, Dock.Right)), ma } }));
        if (keys.Count > 0) _propsBody.Children.Add(Note("The object follows its keys as the playhead moves and while Simulate runs. Bake times its frames along the curve; click a key in the 3D view to move it or its purple path's handles."));
    }
}

static class Ext
{
    public static T Also<T>(this T x, Action<T> f) { f(x); return x; }
}
