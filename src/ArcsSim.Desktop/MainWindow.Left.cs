using System.Text.Json.Nodes;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Controls.Primitives;
using Avalonia.Input;
using Avalonia.Layout;
using Avalonia.Media;
using static ArcsSim.Desktop.Backend;

namespace ArcsSim.Desktop;

/// <summary>The Scene List (Objects / Waypoints / Bookmarks / Tracked Points), Move Control and Play Control.</summary>
public sealed partial class MainWindow
{
    TextBlock _docTitle;
    readonly Dictionary<string, Button> _htabs = new();
    readonly Dictionary<string, Control> _hsecs = new();
    StackPanel _objList, _wpList, _poseList, _pathList, _trackList;
    TextBlock _objCount, _wpCount, _poseCount, _pathCount, _trackCount;
    Button _moveBtn, _bakeBtn, _clearBakeBtn, _uploadBtn, _runBtn, _clearUpBtn, _realStop, _addSimBtn, _addRealBtn;
    TextBlock _bakeHint; StatusSink _statusLine;
    TextBox _repeat, _delay;
    Button _infBtn;

    Control BuildHierarchy()
    {
        _docTitle = new TextBlock { Text = "Path editor", FontSize = 12, Foreground = MutedB, TextTrimming = TextTrimming.CharacterEllipsis, VerticalAlignment = VerticalAlignment.Center, Margin = new Thickness(10, 0, 0, 0), Background = Brushes.Transparent };
        ToolTip.SetTip(_docTitle, "Double-click to rename");
        _docTitle.DoubleTapped += async (_, _) =>
        {
            var name = await Dialogs.Dialogs.Prompt(this, "Rename", "Name of this path document:", _docTitle.Text);
            if (!string.IsNullOrWhiteSpace(name)) { await Locked(s => s.Session["title"] = name.Trim()); _docTitle.Text = name.Trim(); }
        };

        var tabs = new Grid { ColumnDefinitions = new ColumnDefinitions("*,*,*,*"), Margin = new Thickness(6, 6, 6, 0) };
        int ti = 0;
        foreach (var (id, label) in new[] { ("objects", "Objects"), ("waypoints", "Waypoints"), ("saved", "Bookmarks"), ("tracked", "Tracked Points") })
        {
            var b = Btn(label, "htab");
            b.Click += (_, _) => ShowTab(id);
            // each tab tucks 6 px under its left neighbour; bottom -1 so the open tab covers the bar's line
            b.Margin = new Thickness(ti == 0 ? 0 : -6, 0, 0, -1);
            Grid.SetColumn(b, ti++);
            _htabs[id] = b; tabs.Children.Add(b);
        }
        var tabBar = new Border { Background = Br("#1a1a1a"), BorderBrush = LineB, BorderThickness = new Thickness(0, 0, 0, 1), Child = tabs };

        Control Section(string id, params Control[] parts)
        {
            var d = new DockPanel();
            foreach (var p in parts.Take(parts.Length - 1)) { DockPanel.SetDock(p, Dock.Top); d.Children.Add(p); }
            d.Children.Add(parts[^1]);
            _hsecs[id] = d; return d;
        }
        ScrollViewer List(out StackPanel sp) { sp = new StackPanel(); return new ScrollViewer { Content = sp, Background = Br("#191919") }; }

        // Objects
        _objCount = T("(0)", 12, MutedB);
        var addObj = Btn("+", "tiny");
        addObj.Click += (_, _) => AddMenu().Open(addObj);
        var objHead = Head("Objects", _objCount, EyeBtn("obj"), addObj);
        var objSec = Section("objects", objHead, List(out _objList));

        // Waypoints
        _wpCount = T("(0)", 12, MutedB);
        _addRealBtn = Btn("+", "tiny real");
        _addRealBtn.Click += async (_, _) => await AddWaypoint("real");
        _addSimBtn = Btn("+", "tiny sim"); SyncAddTips();
        _addSimBtn.Click += async (_, _) => await AddWaypoint("sim");
        var wpSec = Section("waypoints", Head("Waypoints", _wpCount, EyeBtn("wp"), _addRealBtn, _addSimBtn), List(out _wpList));

        // Bookmarks: saved points + saved paths
        _poseCount = T("(0)", 12, MutedB); _pathCount = T("(0)", 12, MutedB);
        var pReal = Btn("+", "tiny real"); ToolTip.SetTip(pReal, "Add saved point at the Real Arm Cursor");
        pReal.Click += async (_, _) => { await Call("/api/sim_poses", new JsonObject { ["act"] = "add", ["source"] = "real" }); await PollStatus(); };
        var pSim = Btn("+", "tiny sim"); ToolTip.SetTip(pSim, "Add saved point at the Sim Arm Cursor");
        pSim.Click += async (_, _) => { await Call("/api/sim_poses", new JsonObject { ["act"] = "add", ["source"] = "sim" }); await PollStatus(); };
        var pathAdd = Btn("+", "tiny"); ToolTip.SetTip(pathAdd, "Save current timeline as a path");
        pathAdd.Click += async (_, _) =>
        {
            string why = null; await Locked(s => why = s.SavePathError());   // before asking for a name
            if (why != null) { await Dialogs.Dialogs.Info(this, "Save path", why); return; }
            var name = await Dialogs.Dialogs.Prompt(this, "Save path", "Name of the saved path:", "");
            if (name == null) return;
            var r = await Call("/api/saved_paths", new JsonObject { ["act"] = "add", ["name"] = string.IsNullOrWhiteSpace(name) ? null : name });
            if (!B(r["ok"])) await Dialogs.Dialogs.Info(this, "Save path", Str(r["error"]) ?? "Could not save the path.");
            await PollStatus();
        };
        var poses = List(out _poseList); var paths = List(out _pathList);
        var bm = new Grid { RowDefinitions = new RowDefinitions("Auto,*,Auto,*") }; bm.RowDefinitions[1].MinHeight = bm.RowDefinitions[3].MinHeight = 34;
        var ph = Head("Saved Points", _poseCount, EyeBtn("pose"), pReal, pSim); var pth = Head("Saved Paths", _pathCount, pathAdd);
        Grid.SetRow(poses, 1); Grid.SetRow(pth, 2); Grid.SetRow(paths, 3);
        SplitByBar(bm, pth);
        bm.Children.Add(ph); bm.Children.Add(poses); bm.Children.Add(pth); bm.Children.Add(paths);
        _hsecs["saved"] = bm;

        // Tracked points
        _trackCount = T("(0)", 12, MutedB);
        var trSec = Section("tracked", Head("Tracked Points", _trackCount, EyeBtn("track")), List(out _trackList));

        var body = new Panel { Children = { objSec, wpSec, bm, trSec } };
        var d = new DockPanel { Background = Br("#191919") };
        DockPanel.SetDock(tabBar, Dock.Top);
        d.Children.Add(tabBar); d.Children.Add(body);
        ShowTab("objects");
        return Headed(PanelBar("lists", "Scene List", _docTitle), d);
    }

    /// <summary>The Saved Paths bar is the handle between the two lists of Bookmarks: drag it up or down.</summary>
    static void SplitByBar(Grid g, Control bar)
    {
        RowDefinition above = g.RowDefinitions[1], below = g.RowDefinitions[3];
        void Share(double part) { part = Math.Clamp(part, 0.02, 0.98); above.Height = new GridLength(part, GridUnitType.Star); below.Height = new GridLength(1 - part, GridUnitType.Star); }
        Share(Settings.Num(Settings.Load(), "bookmarks_split", 0.5));
        bar.Cursor = new Cursor(StandardCursorType.SizeNorthSouth);
        (double y, double h)? from = null;
        void End() { if (from == null) return; from = null; Settings.Save(new JsonObject { ["bookmarks_split"] = Math.Round(above.Height.Value, 3) }); }
        bar.PointerPressed += (_, e) =>
        {
            if (!e.GetCurrentPoint(bar).Properties.IsLeftButtonPressed) return;   // its + button keeps its own press
            from = (e.GetPosition(g).Y, above.ActualHeight); e.Pointer.Capture(bar); e.Handled = true;
        };
        bar.PointerMoved += (_, e) =>
        {
            double all = above.ActualHeight + below.ActualHeight;
            if (from is var (y, h) && all > 0) Share(Math.Clamp(h + e.GetPosition(g).Y - y, above.MinHeight, Math.Max(above.MinHeight, all - below.MinHeight)) / all);
        };
        bar.PointerReleased += (_, e) => { End(); e.Pointer.Capture(null); };
        bar.PointerCaptureLost += (_, _) => End();
    }

    Control Head(string title, TextBlock count, params Control[] buttons)
    {
        var btns = new StackPanel { Orientation = Orientation.Horizontal, Spacing = 4, HorizontalAlignment = HorizontalAlignment.Right };
        foreach (var b in buttons) btns.Children.Add(b);
        var dp = new DockPanel { Children = { DockRight(btns), new StackPanel { Orientation = Orientation.Horizontal, Spacing = 6, Children = { T(title, 12.5, TextB, FontWeight.SemiBold), count } } } };
        return new Border { Background = PanelB, BorderBrush = LineB, BorderThickness = new Thickness(0, 0, 0, 1), Padding = new Thickness(10, 6), Child = dp };
    }

    readonly List<(string kind, Button b)> _eyes = new();
    void SyncEyes() { foreach (var s in Sets.Append(this)) foreach (var (kind, b) in s._eyes) b.Opacity = _listVis.GetValueOrDefault(kind, true) ? 1 : 0.45; }
    Button EyeBtn(string kind)
    {
        var b = Btn("", "tiny"); b.Content = EyeIcon(12);
        ToolTip.SetTip(b, "Show / hide in the 3D view"); _eyes.Add((kind, b));
        b.Click += async (_, _) =>
        {
            bool on = !_listVis.GetValueOrDefault(kind, true);
            _listVis[kind] = on; SyncEyes();
            if (kind == "pose") await Call("/api/pose_markers", new JsonObject { ["on"] = on });
            else if (kind == "wp") await Call("/api/view_samples", new JsonObject { ["viewer"] = on });
            else await Call("/api/list_vis", new JsonObject { ["kind"] = kind, ["on"] = on });
        };
        return b;
    }

    void ShowTab(string id)
    {
        int z = _htabs.Count;
        foreach (var (k, b) in _htabs) { b.Classes.Set("on", k == id); b.ZIndex = k == id ? 100 : z--; }
        foreach (var (k, s) in _hsecs) s.IsVisible = k == id;
    }

    ContextMenu AddMenu()
    {
        var m = new ContextMenu();
        foreach (var (label, kind) in new[] { ("Empty", "empty"), ("Sphere", "sphere"), ("Cube", "cube"), ("Camera", "camera"), ("Gimbal", "gimbal"), ("Import object", "import"), ("Aubo Arm", "aubo_arm") })
        {
            var it = new MenuItem { Header = label };
            it.Click += async (_, _) => await AddObject(kind);
            m.Items.Add(it);
        }
        return m;
    }

    // ------------------------------------------------------------------ hierarchy rows
    Border Row(string label, bool selected, Action<KeyModifiers> click, int indent = 0, IBrush fg = null, Control right = null, Action rightClick = null, Action dbl = null, IBrush dot = null)
    {
        var left = new StackPanel { Orientation = Orientation.Horizontal, Spacing = 6, Margin = new Thickness(indent * 14, 0, 0, 0) };
        if (dot != null && label.StartsWith("↳ "))
        {
            // the page's order: child mark, then the cursor's colour dot, then the name
            left.Children.Add(new TextBlock { Text = "↳", FontSize = 12.5, Foreground = fg ?? Br("#b3b3b3"), VerticalAlignment = VerticalAlignment.Center });
            label = label[2..];
        }
        if (dot != null) left.Children.Add(new Border { Width = 8, Height = 8, CornerRadius = new CornerRadius(4), Background = dot, VerticalAlignment = VerticalAlignment.Center });
        var name = new TextBlock { Text = label, FontSize = 12.5, Foreground = fg ?? (selected ? Br("#dfdfdf") : Br("#b3b3b3")), TextTrimming = TextTrimming.CharacterEllipsis, VerticalAlignment = VerticalAlignment.Center };
        name.Classes.Add("noi18n"); // user names stay as typed (built-in names still translate)
        left.Children.Add(name);
        var dp = new DockPanel();
        if (right != null) { DockPanel.SetDock(right, Dock.Right); dp.Children.Add(right); }
        dp.Children.Add(left);
        var b = new Border { Padding = new Thickness(10, 6), Child = dp, Cursor = new Cursor(StandardCursorType.Hand) };
        b.PointerPressed += (_, e) =>
        {
            var pt = e.GetCurrentPoint(b);
            if (pt.Properties.IsRightButtonPressed) { rightClick?.Invoke(); return; }
            if (e.ClickCount == 2 && dbl != null) { dbl(); return; }
            click?.Invoke(e.KeyModifiers);
        };
        b.Tag = selected;
        return b;
    }

    static void Stripe(StackPanel list)
    {
        int i = 0;
        foreach (var c in list.Children.OfType<Border>())
            c.Background = c.Tag is true ? Br("#383838") : i++ % 2 == 0 ? Br("#1a1a1a") : Br("#1e1e1e");
    }

    static string Mode(KeyModifiers m) => m.HasFlag(KeyModifiers.Control) || m.HasFlag(KeyModifiers.Meta) ? "add" : m.HasFlag(KeyModifiers.Shift) ? "range" : "replace";

    /// <summary>Outline eye (almond and pupil), for the show / hide buttons.</summary>
    static Control EyeIcon(double w) => new Avalonia.Controls.Shapes.Path
    {
        Data = Geometry.Parse("M1,6 Q7,-1.5 13,6 Q7,13.5 1,6 Z M9.3,6 A2.3,2.3 0 1 1 4.7,6 A2.3,2.3 0 1 1 9.3,6 Z"),
        Stroke = Br("#c9c9c9"), StrokeThickness = 1.4, Width = w, Height = w * 0.72, Stretch = Stretch.Uniform,
        HorizontalAlignment = HorizontalAlignment.Center, VerticalAlignment = VerticalAlignment.Center,
    };

    Button RowEye(string kind, string id, bool on)
    {
        var b = new Button { Content = EyeIcon(11), FontSize = 11, Padding = new Thickness(2, 0), Background = Brushes.Transparent, Opacity = on ? 0.9 : 0.3, MinHeight = 0, Height = 18 };
        b.Click += async (_, _) => { await Call("/api/vis", new JsonObject { ["kind"] = kind, ["id"] = id, ["on"] = !on }); await PollStatus(); };
        return b;
    }

    string _hierSig;
    void RenderHierarchy(JsonObject st)
    {
        var objs = (st["scene_objects"] as JsonArray ?? new()).OfType<JsonObject>().ToList();
        var obj = st["object"] as JsonObject;
        string selKind = Str(obj?["kind"]);
        var selObjs = (st["selected_obj_ids"] as JsonArray ?? new()).Select(Str).ToHashSet();
        var selWps = (st["selected_wp_idxs"] as JsonArray ?? new()).Select(n => (int)D(n)).ToHashSet();
        if (selKind == "waypoint" && obj?["index"] != null) selWps.Add((int)D(obj["index"]));
        var selPoses = (st["selected_pose_ids"] as JsonArray ?? new()).Select(Str).ToHashSet();
        var kfs = (st["keyframes"] as JsonArray ?? new()).OfType<JsonObject>().ToList();
        var poses = (st["sim_poses"] as JsonArray ?? new()).OfType<JsonObject>().ToList();
        var paths = (st["saved_paths"] as JsonArray ?? new()).OfType<JsonObject>().ToList();
        var tracked = (st["tracked_points"] as JsonArray ?? new()).OfType<JsonObject>().ToList();
        bool connected = B((st["real"] as JsonObject)?["connected"]);
        var itemVis = st["item_vis"] as JsonObject ?? new();
        var sig = string.Join("|", selKind, string.Join(",", selObjs), string.Join(",", selWps), string.Join(",", selPoses), connected, Str(st["selected_path_id"]),
            string.Join(",", objs.Select(o => $"{o["id"]}:{o["name"]}:{o["parent_id"]}:{o["kind"]}")), string.Join(",", kfs.Select(k => $"{k["t"]}:{k["status"]}")),
            string.Join(",", poses.Select(p => $"{p["id"]}:{p["name"]}")), string.Join(",", paths.Select(p => $"{p["id"]}:{p["name"]}:{p["store"]}")), tracked.Count, itemVis.ToJsonString(),
            string.Join(",", (st["arms"] as JsonArray ?? new()).OfType<JsonObject>().Select(a => $"{a["id"]}:{a["name"]}:{a["active"]}:{a["real_connected"]}")),
            (st["real_side"] as JsonObject)?["rows"]?.ToJsonString());
        if (sig == _hierSig || _dragId != null || _pathPress != null || _posePress != null || _pointHeld) return;   // a rebuilt row would drop the held button
        _hierSig = sig;

        // ---- objects (index.html hierarchy): Aubo Arm, with its Sim / Real Arm Cursors and what rides on them,
        // then scene objects as a tree; a gimbal lists its Sim (and, while reading, Real) Gimbal Cursor
        _objList.Children.Clear(); _dropIds.Clear();
        string part = Str(obj?["gimbal_part"]);
        // every Aubo Arm (arms.py) with its cursors and what rides on them; the active arm's rows show the selection
        var armList = (st["arms"] as JsonArray ?? new()).OfType<JsonObject>().ToList();
        if (armList.Count == 0) armList.Add(new JsonObject { ["id"] = "arm0", ["name"] = "Aubo Arm", ["active"] = true, ["default"] = true, ["sim_id"] = "sim", ["bot_id"] = "sim_bot", ["real_id"] = "real", ["real_connected"] = connected });
        foreach (var arm in armList)
        {
            bool act = B(arm["active"]); string bid = Str(arm["bot_id"]) ?? "sim_bot", sid = Str(arm["sim_id"]) ?? "sim", rid = Str(arm["real_id"]) ?? "real";
            bool armUp = B(arm["real_connected"]);
            var aid = Str(arm["id"]);
            AddRow(Row(Str(arm["name"]) ?? "Aubo Arm", act && selKind == "bot", m => Select(bid, Mode(m)), rightClick: B(arm["default"]) ? null : () => ArmMenu(arm), fg: act || armList.Count == 1 ? null : Br("#b3b3b3")), bid, null);
            AddRow(Row("↳ Sim Arm Cursor", act && selKind == "sim", m => Select(sid, Mode(m)), 1, dot: Br("#5791db")), sid, null);
            AddChildren(objs, sid, 2, selObjs, itemVis, part);
            if (armUp)
            {
                AddRow(Row("↳ Real Arm Cursor", act && selKind == "real", _ => Select(rid), 1, dot: Br("#d98a45")), rid, null);
                AddChildren(objs, rid, 2, selObjs, itemVis, part);
                // real_mirror ghosts of what rides on the Sim Arm Cursor (read-only)
                foreach (var g in ((st["real_side"] as JsonObject)?["rows"] as JsonArray ?? new()).OfType<JsonObject>().Where(g => Str(g["arm"]) == aid))
                    _objList.Children.Add(Row("↳ " + Str(g["name"]) + " (ghost)", false, null, 2, fg: Br("#c89a6a")));
            }
            else _objList.Children.Add(Row("↳ Robot Not Connected", false, null, 1, fg: Br("#8a8a8a"))); // the page's stand-in for the real side
            AddChildren(objs, bid, 1, selObjs, itemVis, part);
        }
        AddChildren(objs, null, 0, selObjs, itemVis, part);
        Stripe(_objList);
        _objCount.Text = $"({objs.Count})";

        // ---- waypoints
        _wpList.Children.Clear();
        foreach (var k in kfs)
        {
            int i = (int)D(k["index"]);
            var st2 = Str(k["status"]);
            IBrush dot = st2 == "ok" ? Br("#5fb984") : st2 == "fail" ? Br("#d96e66") : st2 == "too_fast" ? Br("#f08a3a") : Br("#e2e2e2");
            var name = $"#{i}  {D(k["t"]):0.00}s";
            if (Str(k["clip_name"]) is string cn) name += "  · " + cn;
            _wpList.Children.Add(Row(name, selWps.Contains(i), m => SelectWaypoint(i, Mode(m)), dot: dot,
                rightClick: () => WaypointMenu(i)));
        }
        Stripe(_wpList);
        _wpCount.Text = $"({kfs.Count})";

        // ---- saved points / paths
        _poseList.Children.Clear(); _pointBtns.Clear();
        foreach (var p in poses)
        {
            var id = Str(p["id"]);
            bool builtin = id is "home" or "real";
            var go = PointButton(id, id != "real" || p["online"] is JsonNode on && on.GetValue<bool>());
            var pr = Row(Str(p["name"]) ?? id, selPoses.Contains(id), m => SelectPose(id, Mode(m)), fg: Br(id == "real" ? "#e0a56d" : id == "home" ? "#b3b3b3" : "#f4a0c8"), right: go,
                rightClick: builtin ? null : () => PoseMenu(p));
            AttachPoseDrag(pr, id);   // into program mode's workspace, as a pose block
            _poseList.Children.Add(pr);
        }
        Stripe(_poseList); ShowPointButtons();
        _poseCount.Text = $"({poses.Count})";
        _pathList.Children.Clear();
        foreach (var p in paths)
        {
            var id = Str(p["id"]);
            var place = Btn("↓", "tiny sim"); place.Width = 30; place.FontSize = 14; ToolTip.SetTip(place, "Place on timeline");
            place.Click += async (_, _) => await PlacePath(id);
            var prow = Row((Str(p["name"]) ?? id) + (Str(p["store"]) == "global" ? "  · global" : ""), Str(st["selected_path_id"]) == id,
                m => { _ = Call("/api/saved_paths", new JsonObject { ["act"] = "select", ["id"] = id }); }, right: place, rightClick: () => PathMenu(p));
            AttachPathPreview(prow, id, Str(p["name"]) ?? id);
            AttachPathDrag(prow, id);
            _pathList.Children.Add(prow);
        }
        Stripe(_pathList);
        _pathCount.Text = $"({paths.Count})";

        // ---- tracked points (camera scripts' targets)
        _trackList.Children.Clear();
        foreach (var t in tracked)
        {
            var pos = Arr(t["pos"]) ?? new double[3];
            _trackList.Children.Add(Row($"{(B(t["primary"]) ? "Primary target" : "Target")} · {Str(t["camera"])}  ({pos[0]:0.000}, {pos[1]:0.000}, {pos[2]:0.000})", false, null, fg: Br(B(t["primary"]) ? "#ff4d6d" : "#ff9db0")));
        }
        Stripe(_trackList);
        _trackCount.Text = $"({tracked.Count})";
    }

    readonly List<(string id, Button go, bool online)> _pointBtns = new();
    bool _pointReal, _pointHeld;   // Jog Mode is Real as the buttons show it; a button is moving the real arm

    /// <summary>A saved point's → follows Jog Mode: blue = a click puts the sim arm there, orange = the real arm moves there while it is held.</summary>
    Button PointButton(string id, bool online)
    {
        var go = Btn("→", "tiny sim"); go.Width = 30; go.FontSize = 14; bool pressedReal = false;
        go.AddHandler(PointerPressedEvent, (_, _) => pressedReal = _pointReal, Avalonia.Interactivity.RoutingStrategies.Tunnel);
        HoldButton(go, async () =>
        {
            var r = await Call("/api/point_go", new JsonObject { ["id"] = id, ["target"] = "real" });
            if (!B(r["ok"])) SetNote(Str(r["error"]) ?? "The move did not start");
        }, () => _pointReal && PadTarget == "real", held => { _pointHeld = held; if (!held) ShowPointButtons(); });
        go.Click += async (_, _) =>
        {
            if (pressedReal || _pointReal) { pressedReal = false; return; }   // the end of a hold, even if the mode changed meanwhile
            await Call("/api/point_go", new JsonObject { ["id"] = id, ["target"] = "sim" }); await PollStatus();
        };
        _pointBtns.Add((id, go, online));
        return go;
    }

    void ShowPointButtons()
    {
        if (_pointHeld) return;
        foreach (var (id, go, online) in _pointBtns)
        {
            go.Classes.Set("real", _pointReal); go.Classes.Set("sim", !_pointReal);
            go.IsEnabled = _pointReal ? id != "real" && _moveBtn?.IsEnabled == true : online;   // the real arm is at its own pose already
            ToolTip.SetTip(go, _pointReal ? "Move the real arm here (Hold)" : !online ? "Robot not connected" : id == "real" ? "Move the sim arm to the real arm's pose" : "Move the sim arm here");
        }
    }

    static readonly string[] BuiltInParents = { "sim", "sim_cursor", "real", "real_cursor", "sim_bot" };

    /// <summary>Right click on an added Aubo Arm: rename or remove it (the default arm stays).</summary>
    void ArmMenu(JsonObject arm)
    {
        var aid = Str(arm["id"]);
        Popup(_objList,
            ("Rename…", async () =>
            {
                var n = await Dialogs.Dialogs.Prompt(this, "Rename arm", "Name", Str(arm["name"]) ?? "");
                if (!string.IsNullOrWhiteSpace(n)) { await Call("/api/arm", new JsonObject { ["action"] = "rename", ["id"] = aid, ["name"] = n.Trim() }); await PollStatus(); }
            }),
            ("Remove arm", async () =>
            {
                var r = await Call("/api/arm", new JsonObject { ["action"] = "remove", ["id"] = aid });
                if (!B(r["ok"]) && Str(r["error"]) is string e) await Dialogs.Dialogs.Info(this, "Remove arm", e);
                _sceneDirty = true; await PollStatus();
            }));
    }

    void AddChildren(List<JsonObject> objs, string parent, int indent, HashSet<string> sel, JsonObject itemVis, string part)
    {
        foreach (var o in objs.Where(o =>
        {
            var p = Str(o["parent_id"]);
            if (parent == null) return string.IsNullOrEmpty(p) || (!BuiltInParents.Contains(p.Split('@')[0]) && !objs.Any(x => Str(x["id"]) == p.Split('#')[0]));
            if (parent == "sim") return p is "sim" or "sim_cursor";
            if (parent == "real") return p is "real" or "real_cursor";
            return p == parent || p?.Split('#')[0] == parent;
        }))
        {
            var id = Str(o["id"]);
            bool vis = itemVis[$"obj:{id}"] is not JsonNode v || v.GetValueKind() != System.Text.Json.JsonValueKind.False;
            bool gimbal = Str(o["kind"]) == "gimbal";
            var label = (indent > 0 ? "↳ " : "") + (Str(o["name"]) ?? id) + (o["camera"] != null && !gimbal ? "  📷" : "");
            AddRow(Row(label, sel.Contains(id) && (!gimbal || part == null), m => Select(id, Mode(m)), indent, right: RowEye("obj", id, vis),
                rightClick: () => ObjectMenu(o, objs), dbl: async () => await RenameObject(o)), id, id);
            if (gimbal)
            {
                AddRow(Row("↳ Sim Gimbal Cursor", sel.Contains(id) && part == "sim", _ => Select(id + "#sim"), indent + 1, dot: Br("#5791db")), id + "#sim", null);
                if (o["gimbal_real"] is JsonNode gr && gr.GetValueKind() == System.Text.Json.JsonValueKind.True)
                    AddRow(Row("↳ Real Gimbal Cursor", sel.Contains(id) && part == "real", _ => Select(id + "#real"), indent + 1, dot: Br("#d98a45")), id + "#real", null);
            }
            if (indent < 8) AddChildren(objs, id, indent + 1, sel, itemVis, part);
        }
    }

    // ------------------------------------------------------------------ drag a row onto another to parent it
    // (index.html setupObjDrag): onto a row = child of it, below the rows = no parent; built-ins only take drops
    readonly Dictionary<Border, (string drop, string drag)> _dropIds = new();
    string _dragId; Point _dragStart; bool _dragging; Border _dragOver;

    void AddRow(Border row, string dropId, string dragId)
    {
        _dropIds[row] = (dropId, dragId);
        _objList.Children.Add(row);
        bool noDrop = dragId == null;   // the arm's and a gimbal's own cursor: only into program mode's blocks
        if (noDrop && !IsProgObject(dropId)) return;
        row.PointerPressed += (_, e) =>
        {
            if (!e.GetCurrentPoint(row).Properties.IsLeftButtonPressed || e.ClickCount > 1 || noDrop && !_progMode) return;
            _dragId = dragId ?? dropId; _dragStart = e.GetPosition(_objList); _dragging = false;
            e.Pointer.Capture(row);
        };
        row.PointerMoved += (_, e) =>
        {
            if (_dragId == null) return;
            var p = e.GetPosition(_objList);
            if (!_dragging && Math.Abs(p.Y - _dragStart.Y) + Math.Abs(p.X - _dragStart.X) < 6) return;
            _dragging = true;
            if (ProgDragOver(dropId, row.PointToScreen(e.GetPosition(row)))) { if (_dragOver != null) { Stripe(_objList); _dragOver = null; } return; }
            if (noDrop) return;
            var over = RowAt(p);
            if (over == _dragOver) return;
            Stripe(_objList);
            _dragOver = over;
            if (over != null && _dropIds[over].drop != _dragId) over.Background = Br("#494949");
        };
        row.PointerReleased += async (_, e) =>
        {
            if (_dragId == null) return;
            e.Pointer.Capture(null);
            var id = _dragId; bool moved = _dragging;
            _dragId = null; _dragging = false; _dragOver = null; DragCursor(Cursor.Default);
            if (!moved || ProgDragDrop(dropId, row.PointToScreen(e.GetPosition(row))) || noDrop) { _hierSig = null; return; }
            var p = e.GetPosition(_objList);
            var target = RowAt(p);
            bool inList = p.X >= 0 && p.X <= _objList.Bounds.Width && p.Y >= 0;
            string pid = target != null ? _dropIds[target].drop : inList ? "" : null;
            _hierSig = null;
            if (pid != null && pid != id && pid.Split('#')[0] != id)
            {
                var r = await Call("/api/reparent", new JsonObject { ["id"] = id, ["parent_id"] = pid });
                if (!B(r["ok"])) SetNote("Can't parent there (it would loop)");
                _sceneDirty = true;
            }
            await PollStatus();
        };
    }

    Border RowAt(Point p)
    {
        foreach (var (row, _) in _dropIds)
        {
            var tl = row.TranslatePoint(new Point(0, 0), _objList);
            if (tl is Point t && new Rect(t, row.Bounds.Size).Contains(p)) return row;
        }
        return null;
    }

    async void Select(string id, string mode = "replace")
    {
        if (_toolPick != null && await TakeToolPick(id)) return;
        await Call("/api/select_object", new JsonObject { ["id"] = id, ["mode"] = mode });
        _sceneDirty = true; await PollStatus();
    }

    async void SelectWaypoint(int i, string mode)
    {
        await Call("/api/select_waypoint", new JsonObject { ["index"] = i, ["mode"] = mode });
        _sceneDirty = true; await PollStatus();
    }

    async void SelectPose(string id, string mode)
    {
        await Call("/api/select_pose", new JsonObject { ["id"] = id, ["mode"] = mode });
        _sceneDirty = true; await PollStatus();
    }

    // ------------------------------------------------------------------ context menus
    void Popup(Control at, params (string label, Action act)[] items)
    {
        var m = new ContextMenu { Placement = PlacementMode.Pointer };
        foreach (var (label, act) in items) { var it = new MenuItem { Header = label }; it.Click += (_, _) => act(); m.Items.Add(it); }
        m.Open(at);
    }

    void ObjectMenu(JsonObject o, List<JsonObject> objs)
    {
        var id = Str(o["id"]);
        var items = new List<(string, Action)>
        {
            ("Rename…", async () => await RenameObject(o)),
            (o["camera"] == null ? "Add camera" : "Remove camera", async () =>
            {
                if (o["camera"] == null) await Call("/api/add_camera_component", new JsonObject { ["id"] = id });
                else await Call("/api/object_props", new JsonObject { ["id"] = id, ["remove_camera"] = true });
                await PollStatus();
            }),
            ("Parent to Sim Arm Cursor", async () => { await Call("/api/reparent", new JsonObject { ["id"] = id, ["parent_id"] = "sim" }); await PollStatus(); }),
            ("Unparent", async () => { await Call("/api/reparent", new JsonObject { ["id"] = id, ["parent_id"] = null }); await PollStatus(); }),
        };
        foreach (var other in objs.Where(x => Str(x["id"]) != id))
        {
            var pid = Str(other["id"]);
            items.Add(("Parent to " + Str(other["name"]), async () => { await Call("/api/reparent", new JsonObject { ["id"] = id, ["parent_id"] = pid }); await PollStatus(); }));
        }
        items.Add(("Delete", async () => { await Call("/api/select_object", new JsonObject { ["id"] = id }); await Call("/api/delete_selected"); await PollStatus(); }));
        Popup(_objList, items.ToArray());
    }

    async Task RenameObject(JsonObject o)
    {
        var name = await Dialogs.Dialogs.Prompt(this, "Rename", "Object name:", Str(o["name"]));
        if (string.IsNullOrWhiteSpace(name)) return;
        await Call("/api/object_props", new JsonObject { ["id"] = Str(o["id"]), ["name"] = name.Trim() });
        await PollStatus();
    }

    void WaypointMenu(int i) => Popup(_wpList,
        ("Go to (playhead)", async () =>
        {
            var t = (_status["keyframes"] as JsonArray)?.OfType<JsonObject>().FirstOrDefault(k => (int)D(k["index"]) == i)?["t"];
            if (t != null) await Call("/api/playhead", new JsonObject { ["t"] = D(t) });
        }),
        ("Copy", async () => await Call("/api/copy", new JsonObject { ["keyframes"] = new JsonArray(i) })),
        ("Cut", async () => { await Call("/api/cut", new JsonObject { ["keyframes"] = new JsonArray(i) }); await PollStatus(); }),
        ("Delete", async () => { await Call("/api/delete_keyframes", new JsonObject { ["indices"] = new JsonArray(i) }); await PollStatus(); }));

    void PoseMenu(JsonObject p)
    {
        var id = Str(p["id"]);
        Popup(_poseList,
            ("Move real arm here (hold)…", async () => await Dialogs.Dialogs.Info(this, "Saved point", "Set Jog Mode to Real, then hold the point's → button.")),
            ("Rename…", async () =>
            {
                var n = await Dialogs.Dialogs.Prompt(this, "Rename", "Saved point name:", Str(p["name"]));
                if (!string.IsNullOrWhiteSpace(n)) { await Call("/api/sim_poses", new JsonObject { ["act"] = "rename", ["id"] = id, ["name"] = n.Trim() }); await PollStatus(); }
            }),
            ("Delete", async () =>
            {
                if (await Dialogs.Dialogs.Confirm(this, "Remove pose?", $"Remove \"{Str(p["name"])}\" from the list?"))
                { await Call("/api/sim_poses", new JsonObject { ["act"] = "delete", ["id"] = id }); await PollStatus(); }
            }));
    }

    void PathMenu(JsonObject p)
    {
        var id = Str(p["id"]);
        bool glob = Str(p["store"]) == "global";
        async Task Store(string mode) { await Call("/api/saved_paths", new JsonObject { ["act"] = "store", ["id"] = id, ["store"] = mode }); await PollStatus(); }
        var items = new List<(string, Action)>
        {
            ("Place at playhead", async () => await PlacePath(id)),
            ("Local" + (glob ? "" : " ✓"), async () => await Store("local")),
            ("Global" + (glob ? " ✓" : ""), async () => await Store("global")),
            ("Rename…", async () =>
            {
                var n = await Dialogs.Dialogs.Prompt(this, "Rename", "Saved path name:", Str(p["name"]));
                if (!string.IsNullOrWhiteSpace(n)) { await Call("/api/saved_paths", new JsonObject { ["act"] = "rename", ["id"] = id, ["name"] = n.Trim() }); await PollStatus(); }
            }),
        };
        // a Global path is shared by every file: make it Local before deleting it
        if (!glob) items.Add(("Delete", async () => { await Call("/api/saved_paths", new JsonObject { ["act"] = "delete", ["id"] = id }); await PollStatus(); }));
        Popup(_pathList, items.ToArray());
    }

    async Task PlacePath(string id, double? at = null)
    {
        if (_progMode) { SetNote("Drag the path into the blocks, or switch to the timeline"); return; }
        double t = at ?? _tl.Playhead;
        var r = await Call("/api/saved_paths", new JsonObject { ["act"] = "place", ["id"] = id, ["t"] = t });
        if (B(r["needs_confirm"]) && await Dialogs.Dialogs.Confirm(this, "Place path", "Waypoints already sit in that range. Place the path anyway?"))
            r = await Call("/api/saved_paths", new JsonObject { ["act"] = "place", ["id"] = id, ["t"] = t, ["confirm"] = true });
        _sceneDirty = true; await PollStatus();
    }

    // ------------------------------------------------------------------ saved path drag and drop onto the timeline
    /// <summary>Drag a saved path's row onto the timeline: it is placed where it is dropped (snapped to the grid).</summary>
    /// <summary>A saved path row pressed with the left button: (path id, point in the Scene List). The drag starts once the pointer moves 8 px;
    /// the panel watches the pointer (the row may be rebuilt when the press selects it).</summary>
    (string id, Point at)? _pathPress;

    void AttachPathDrag(Control row, string id)
    {
        row.AddHandler(PointerPressedEvent, (_, e) => { if (e.GetCurrentPoint(row).Properties.IsLeftButtonPressed) _pathPress = (id, e.GetPosition(_bodies["lists"])); }, Avalonia.Interactivity.RoutingStrategies.Tunnel);
    }

    void SetupPathDrop()
    {
        var tl = _tl;   // the timeline under the pointer
        void Hint(double? t) { foreach (var s in Sets) if (s._tl.DropHint != null || s._tl == tl) { s._tl.DropHint = s._tl == tl ? t : null; s._tl.InvalidateVisual(); } }
        double TimeAt(Point p) => Math.Max(0, tl.SnapTime(tl.XToTime(p.X)));
        bool Can(PixelPoint at, out Point p)
        {
            p = default;
            foreach (var s in Sets) if (Over(s._tl, at, out p)) { tl = s._tl; return !B((_status["real"] as JsonObject)?["locked"]); }
            return false;
        }
        TrackRowDrag(() => _pathPress, () => _pathPress = null, _ => { },
            (id, at) => { if (_progMode) return PathDragOver(id, at); bool ok = Can(at, out var p); Hint(ok ? TimeAt(p) : null); return ok; },
            async (id, at) => { Hint(null); if (_progMode) PathDragDrop(id, at); else if (Can(at, out var p)) await PlacePath(id, TimeAt(p)); },
            () => { Hint(null); if (_progMode) PathDragEnd(); });
        DragDrop.SetAllowDrop(_tl, true);
        _tl.AddHandler(DragDrop.DragOverEvent, (_, e) =>
        {
            bool mp3 = e.Data.Contains(DataFormats.Files) && (e.Data.GetFiles() ?? Enumerable.Empty<Avalonia.Platform.Storage.IStorageItem>()).Any(f => f.Name.EndsWith(".mp3", StringComparison.OrdinalIgnoreCase));
            if (!mp3 || B((_status["real"] as JsonObject)?["locked"])) { e.DragEffects = DragDropEffects.None; return; }
            e.DragEffects = DragDropEffects.Copy;
            _tl.DropHint = Math.Max(0, _tl.SnapTime(_tl.XToTime(e.GetPosition(_tl).X))); _tl.InvalidateVisual();
        });
        _tl.AddHandler(DragDrop.DragLeaveEvent, (_, _) => { _tl.DropHint = null; _tl.InvalidateVisual(); });
        _tl.AddHandler(DragDrop.DropEvent, async (_, e) =>
        {
            _tl.DropHint = null; _tl.InvalidateVisual();
            double t = Math.Max(0, _tl.SnapTime(_tl.XToTime(e.GetPosition(_tl).X)));
            // .mp3 files: onto the audio track under the pointer (a new one when there's none)
            var mp3s = (e.Data.GetFiles() ?? Enumerable.Empty<Avalonia.Platform.Storage.IStorageItem>()).Select(f => f.Path?.LocalPath).Where(p => p != null && p.EndsWith(".mp3", StringComparison.OrdinalIgnoreCase)).ToList();
            if (mp3s.Count > 0) { await AudioAddFiles(_tl.AudioTrackAt(e.GetPosition(_tl)), mp3s, t); return; }
        });
    }

    // ------------------------------------------------------------------ arm status row
    // Top of Move Control: the real arm's state (AUBO RobotState, read with the joints): green = OK, red = emergency
    // stop, orange = anything else (collision, protective stop, fault, powered off, booting...), grey = not connected.
    Border _armRow; TextBlock _armRowText, _armRowDetail;
    Control BuildArmStatusRow()
    {
        _armRowText = new TextBlock { FontSize = 12.5, FontWeight = FontWeight.SemiBold, Foreground = Brushes.White, VerticalAlignment = VerticalAlignment.Center };
        _armRowDetail = new TextBlock { FontSize = 11, Foreground = Br("#e6ffffff"), VerticalAlignment = VerticalAlignment.Center, TextTrimming = TextTrimming.CharacterEllipsis, TextAlignment = TextAlignment.Right, Margin = new Thickness(8, 0, 0, 0) };
        DockPanel.SetDock(_armRowText, Dock.Left);
        _armRow = new Border
        {
            Padding = new Thickness(16, 0), Height = 32, Background = Br("#505050"),
            Child = new DockPanel { Children = { _armRowText, _armRowDetail } },
        };
        SetArmRow(null, false);
        return _armRow;
    }

    /// <summary>Move Control's last section: the QR code a phone scans to connect.</summary>
    Control BuildPhoneRow()
    {
        var qr = Glyph("M0,0 H7 V7 H0 Z M1.5,1.5 V5.5 H5.5 V1.5 Z M2.7,2.7 H4.3 V4.3 H2.7 Z M11,0 H18 V7 H11 Z M12.5,1.5 V5.5 H16.5 V1.5 Z M13.7,2.7 H15.3 V4.3 H13.7 Z M0,11 H7 V18 H0 Z M1.5,12.5 V16.5 H5.5 V12.5 Z M2.7,13.7 H4.3 V15.3 H2.7 Z " +
            "M8.2,1 H9.8 V4 H8.2 Z M8.2,6 H9.8 V9.8 H6 V8.2 H8.2 Z M1,8.2 H4 V9.8 H1 Z M11,8.2 H13.5 V9.8 H11 Z M15.5,8.2 H18 V11 H15.5 Z M8.2,12 H9.8 V18 H8.2 Z M11,11 H13.5 V13.5 H11 Z M13.5,13.5 H16 V16 H13.5 Z M16,16 H18 V18 H16 Z M11,16 H13 V18 H11 Z", "#5791db", 18, 18);
        var b = Btn("", "act outline"); b.Focusable = false;
        b.Content = new StackPanel { Orientation = Orientation.Horizontal, Spacing = 10, Children = { qr, new TextBlock { Text = "Connect a phone", VerticalAlignment = VerticalAlignment.Center } } };
        b.Click += (_, _) => Dialogs.PhoneWindow.Pair(FrontWindow, () => Toast("✓ " + I18n.T("Phone connected")));
        return new StackPanel { Children = { new TextBlock { Text = "Phone Control", Classes = { "field" } }, b } };
    }

    void SetArmRow(JsonObject state, bool connected)
    {
        if (_armRow == null) return;
        var (label, detail, bg, ok) = ArcsSim.Runtime.Sim.ArmLook(state, connected); string key = Str(state?["state"]);
        _armLink = !connected ? ("Not connected", DevOff) : ok ? ("Connected", DevOn) : (label, bg == "#c0392b" ? "#de8078" : bg == "#d9822b" && key is not ("poweroff" or "poweroffing" or "disconnected" or "nocontroller" or "booting") ? "#d98a45" : DevOff);
        ShowDevices();
        _armRowText.Text = "Robot: " + label;
        if (_armRowDetail.Text != detail) { _armRowDetail.Text = detail; ToolTip.SetTip(_armRow, detail.Length > 0 ? "Robot mode · safety mode: " + detail : null); }
        bg = bg switch { "#2e8b57" => "#2f6b4a", "#c0392b" => "#b8262a", "#d9822b" => "#b3672a", _ => "#383838" };   // this window's own shades: the phone page gets ArmLook's
        if ((_armRow.Background as ISolidColorBrush)?.Color.ToString() != Color.Parse(bg).ToString()) _armRow.Background = Br(bg);
    }

    // ------------------------------------------------------------------ Move Control and Play Control
    Control BuildSidebar()
    {
        // a section of either panel, with a line under it
        Border Section(Control c) => new() { Padding = new Thickness(16, 18), BorderBrush = Br("#3a3a3a"), BorderThickness = new Thickness(0, 0, 0, 1), Child = c };

        // what moves the real arm at once
        _moveBtn = Btn("Move", "act move big"); _moveBtn.IsEnabled = false;
        ToolTip.SetTip(_moveBtn, "Move to pose (Hold)");
        HoldButton(_moveBtn, () => Call("/api/move_hold", new JsonObject { ["mode"] = "fk" }));
        // Auto level (hold): the real arm's tool straight down with J4 / J5 only (/api/level_ee, released like Move)
        var levelIcon = new Image { Source = new Avalonia.Media.Imaging.Bitmap(Avalonia.Platform.AssetLoader.Open(new Uri("avares://ArcsSimulator/Assets/auto_level_icon.png"))), Width = 20, Height = 16, Stretch = Stretch.Uniform, Opacity = 0.35 };
        _levelBtn = Btn("", "act outline big"); _levelBtn.Content = levelIcon; _levelBtn.Width = 40; _levelBtn.IsEnabled = false;
        _levelBtn.PropertyChanged += (_, e) => { if (e.Property == IsEnabledProperty) levelIcon.Opacity = _levelBtn.IsEnabled ? 1 : 0.35; };
        ToolTip.SetTip(_levelBtn, "Auto level (Hold)");
        HoldButton(_levelBtn, async () =>
        {
            var r = await Call("/api/level_ee");
            if (!B(r["ok"])) SetNote("Auto level: " + (Str(r["error"]) ?? "failed"));
            else if (!B(r["moved"])) SetNote("Auto level: already at the End Effector Level");
            else SetNote($"Auto level: tool {D(r["turn_deg"]):0.0}° to the End Effector Level (J4 {D(r["j4_deg"]):0.#}°), tip moves {D(r["shift_mm"]):0.0} mm");
        });
        var move = new StackPanel { Children = { new DockPanel { Margin = new Thickness(0, 0, 0, 6), Children = { DockRight(_levelBtn, new Thickness(8, 0, 0, 0)), _moveBtn } }, BuildSpeedSlider() } };
        move.Children.Insert(0, new TextBlock { Text = "Move Robot to Pose:", Classes = { "field" } });
        var bake = new StackPanel { Children = { new TextBlock { Text = "Bake Movement Path", Classes = { "field" } } } };
        _bakeBtn = Btn("Bake path (Ctrl+B)", "act outline");
        _bakeBtn.Click += async (_, _) => await DoBake();
        _clearBakeBtn = Btn("🗑", "act outline-orange"); _clearBakeBtn.Width = 64; ToolTip.SetTip(_clearBakeBtn, "Clear bake");
        _clearBakeBtn.Click += async (_, _) => { await Call("/api/clear_bake"); await PollStatus(); };
        bake.Children.Add(new DockPanel { Children = { DockRight(_clearBakeBtn, new Thickness(8, 0, 0, 0)), _bakeBtn } });
        _bakeHint = new TextBlock { FontSize = 11, Foreground = Br("#a8a8a8"), Margin = new Thickness(0, 6, 0, 0), TextWrapping = TextWrapping.Wrap };
        _statusLine = new StatusSink(this);   // messages drop down as bubbles at the top (MainWindow.Toasts)
        bake.Children.Add(_bakeHint);

        _simRun = MakeSimSet();
        _uploadBtn = Btn("Upload", "act real big"); _uploadBtn.Click += async (_, _) => await Upload(Preview);
        _runBtn = Btn("Move to start", "act real big");
        _runBtn.AddHandler(PointerPressedEvent, async (_, e) =>
        {
            if (!_runBtn.IsEnabled) return;
            if (_runIsRun) { await Call("/api/real/start"); await PollStatus(); return; }
            _holdingRun = true;
            await Call("/api/move_hold", new JsonObject { ["path_start"] = true, ["mode"] = "fk" });
        }, Avalonia.Interactivity.RoutingStrategies.Tunnel);
        _runBtn.AddHandler(PointerReleasedEvent, async (_, _) => { if (_holdingRun) { _holdingRun = false; await Call("/api/move_release"); } }, Avalonia.Interactivity.RoutingStrategies.Tunnel);
        _clearUpBtn = Btn("Clear", "act outline big"); ToolTip.SetTip(_clearUpBtn, "Clear the uploaded path");
        _clearUpBtn.Click += async (_, _) => { await Call("/api/real/stop"); await PollStatus(); };
        _realStop = Btn("Stop", "act stop big"); _realStop.Click += async (_, _) => { await Call("/api/halt"); await PollStatus(); };
        // Preview: Simulate / Upload play the path at the Preview speed (Robot Settings), without its pauses
        _previewChk = new CheckBox { Content = "Preview", Margin = new Thickness(0, -2) };   // takes no more height than the tabs
        // a TextBlock of its own: one line, as the CheckBox cut a wrapped tooltip to its first line
        ToolTip.SetTip(_previewChk, new TextBlock { Text = "Constant speed, no pauses", TextWrapping = TextWrapping.NoWrap });
        _playRow = new Grid { ColumnDefinitions = new ColumnDefinitions("*,8,*") };
        var play = new StackPanel { Children = { BuildPlayTabs(_previewChk, _playRow) } };

        _repeat = new TextBox { Text = "0", Width = 52, Classes = { "big" } };
        _infBtn = Btn("∞", "tiny sim"); _infBtn.Width = 28; _infBtn.Height = 28; ToolTip.SetTip(_infBtn, "Infinite");
        _infBtn.Click += (_, _) => _repeat.Text = _repeat.Text == "-1" ? "0" : "-1";
        _delay = new TextBox { Text = "0", Width = 56, Classes = { "big" } };
        Mirror(TextBox.TextProperty, s => s._repeat); Mirror(TextBox.TextProperty, s => s._delay); Mirror(ToggleButton.IsCheckedProperty, s => s._previewChk);
        _repeat.TextChanged += (_, _) => RepeatEdited();
        _delay.TextChanged += (_, _) => RepeatEdited();
        var repeat = new StackPanel
        {
            Orientation = Orientation.Horizontal, Spacing = 6,
            Children = { T("Repeat", 13, Br("#c0c0c0")), _repeat, _infBtn, new Border { Width = 18 }, T("Delay", 13, Br("#c0c0c0")), _delay, T("s", 11, Br("#9c9c9c")) },
        };
        // program mode has nothing to bake: the log takes that section's place and height
        _bakeBox = Section(bake); _playLog = new Border { Height = 130, IsVisible = false, BorderBrush = Br("#3a3a3a"), BorderThickness = new Thickness(0, 0, 0, 1), Child = BuildLog() };
        Border Last(Control c) { var b = Section(c); b.BorderThickness = default; return b; }
        _robotCells = new[] { Section(move), Section(BuildVoiceRow()), Last(BuildPhoneRow()) };   // MatchPanels spaces them
        var left = new StackPanel { Children = { BuildArmStatusRow(), _robotCells[0], _robotCells[1], _robotCells[2] } };
        _playCells = new[] { _bakeBox, Section(play), Last(repeat) };   // these too
        var right = new StackPanel { Children = { _bakeBox, _playLog, _playCells[1], _playCells[2] } };
        ScrollViewer Scroll(Control c) => new() { Background = PanelB, Content = c, HorizontalScrollBarVisibility = ScrollBarVisibility.Disabled };
        _playScroll = Scroll(right); _playScroll.SizeChanged += (_, _) => MatchPanels();
        _playPanel = Headed(PanelBar("play", "Play Control"), _playScroll);
        _robotScroll = Scroll(left); _robotScroll.SizeChanged += (_, _) => MatchPanels();
        foreach (var c in _playCells.Concat(_robotCells)) ((Control)c.Child).SizeChanged += (_, _) => MatchPanels();
        return Headed(PanelBar("robot", "Move Control"), _robotScroll);
    }
    Border _bakeBox, _playLog;
    Grid _playRow; bool _runIsRun, _holdingRun; CheckBox _previewChk;
    bool Preview => _previewChk?.IsChecked == true;

    Button _levelBtn;
    bool _moveConnected;

    /// <summary>A short message in the status line, kept for 8 s over the status polls.</summary>
    void SetNote(string text) => Toast(text);

    /// <summary>Runs start while the button is held; `when` is asked at each press, `held` told as a hold begins and ends.</summary>
    void HoldButton(Button b, Func<Task> start, Func<bool> when = null, Action<bool> held = null)
    {
        bool holding = false; Task started = Task.CompletedTask;
        // a release waits for its press to reach the arm first, so a short click can't stop before it starts
        async Task Release() { if (!holding) return; holding = false; try { await started; } catch { } await Call("/api/move_release"); held?.Invoke(false); }
        b.AddHandler(PointerPressedEvent, async (_, e) => { if (!b.IsEnabled || !e.GetCurrentPoint(b).Properties.IsLeftButtonPressed || when?.Invoke() == false) return; holding = true; held?.Invoke(true); started = start(); await started; }, Avalonia.Interactivity.RoutingStrategies.Tunnel);
        b.AddHandler(PointerReleasedEvent, async (_, _) => await Release(), Avalonia.Interactivity.RoutingStrategies.Tunnel);
        b.AddHandler(PointerCaptureLostEvent, async (_, _) => await Release());
    }

    // ------------------------------------------------------------------ Move to Pose speed (the teach pendant's speed %)
    Slider _speedSlider; TextBlock _speedPct; bool _speedSync; Avalonia.Threading.DispatcherTimer _speedSend;

    Control BuildSpeedSlider()
    {
        var blue = Br("#5791db");
        _speedSlider = new Slider { Minimum = 1, Maximum = 100, Value = 100, IsEnabled = false, Margin = new Thickness(0, -4, 0, 0) };
        foreach (var k in new[] { "SliderTrackValueFill", "SliderTrackValueFillPointerOver", "SliderTrackValueFillPressed", "SliderThumbBackground", "SliderThumbBackgroundPointerOver", "SliderThumbBackgroundPressed" })
            _speedSlider.Resources[k] = blue;
        ToolTip.SetTip(_speedSlider, "Robot speed %");
        _speedPct = new TextBlock { Text = "–", Width = 34, FontSize = 12, Foreground = blue, VerticalAlignment = VerticalAlignment.Center, TextAlignment = TextAlignment.Right };
        _speedSend = new Avalonia.Threading.DispatcherTimer { Interval = TimeSpan.FromMilliseconds(150) };
        _speedSend.Tick += async (_, _) =>
        {
            _speedSend.Stop();
            var r = await Call("/api/speed_fraction", new JsonObject { ["percent"] = Math.Round(_speedSlider.Value) });
            if (!B(r["ok"])) SetNote("Speed: " + (Str(r["error"]) ?? "not set"));
        };
        _speedSlider.PropertyChanged += (_, e) =>
        {
            if (e.Property != RangeBase.ValueProperty) return;
            _speedPct.Text = $"{Math.Round(_speedSlider.Value):0}%";
            if (_speedSync) return;
            _speedEdited = DateTime.UtcNow; _speedSend.Stop(); _speedSend.Start();
            foreach (var s in Sets) if (s != this) s.ShowSpeed(_speedSlider.Value);
        };
        return new DockPanel { Children = { DockRight(_speedPct, new Thickness(6, 0, 0, 0)), _speedSlider } };
    }

    void ShowSpeed(double pct)
    {
        _speedSync = true; try { _speedSlider.Value = pct; } finally { _speedSync = false; }
        _speedPct.Text = $"{Math.Round(pct):0}%";
    }

    /// <summary>Follow the pendant: the slider shows the controller's speed fraction unless the user just moved it.</summary>
    void SyncSpeedSlider(JsonObject real, bool connected)
    {
        if (_speedSlider == null) return;
        _speedSlider.IsEnabled = connected;
        if (_override) return;   // the speed override key is held
        if (!connected) { _speedPct.Text = "–"; return; }
        if (real["speed_fraction"] is not JsonNode fn || (DateTime.UtcNow - _speedEdited).TotalSeconds < 1.5 || _speedSend.IsEnabled) return;
        double pct = Math.Clamp(Math.Round(D(fn) * 100), 1, 100);
        _lastFraction = (float)(pct / 100);
        if (Math.Abs(_speedSlider.Value - pct) < 0.5) { _speedPct.Text = $"{pct:0}%"; return; }
        _speedSync = true; try { _speedSlider.Value = pct; } finally { _speedSync = false; }
    }

    void SetPlayRow(params Button[] buttons)
    {
        if (_playRow.Children.Count == buttons.Length && _playRow.Children.Cast<Control>().SequenceEqual(buttons)) return;
        _playRow.Children.Clear();
        _playRow.ColumnDefinitions = new ColumnDefinitions(string.Join(",8,", buttons.Select(b => b == _runBtn && buttons.Length == 2 ? "2*" : "*")));
        for (int i = 0; i < buttons.Length; i++) { Grid.SetColumn(buttons[i], i * 2); _playRow.Children.Add(buttons[i]); }
    }

    /// <summary>The + buttons of the waypoints list add pose blocks in program mode.</summary>
    void SyncAddTips()
    {
        ToolTip.SetTip(_addRealBtn, _progMode ? "Add Real pose block (E)" : "Add waypoint on real robot (E)");
        ToolTip.SetTip(_addSimBtn, _progMode ? "Add Sim pose block (R)" : "Add waypoint from the Sim Arm Cursor (R)");
    }

    void SyncPlayButtons(JsonObject st)
    {
        var sim = st["sim"] as JsonObject ?? new(); var real = st["real"] as JsonObject ?? new();
        // a program a phone started, behind the timeline: Pause and Stop are for it
        if (!_progMode && (st["program"] as JsonObject)?["run"] is JsonObject run && B(run["active"]) && !B(run["single"])) sim = new JsonObject { ["active"] = true, ["paused"] = B(run["paused"]) };
        bool simRun = B(sim["active"]), realRun = B(real["active"]), playing = simRun || realRun;
        bool uploading = B(real["uploading"]), uploaded = B(real["uploaded"]) && !uploading;
        bool atStart = B(real["at_start"]), connected = B(real["connected"]);
        bool runnable = B(st["runnable"]), simRunnable = B(st["sim_runnable"]);
        bool baking = B((st["bake"] as JsonObject)?["baking"]) || _bakeWaiting;
        if (_progMode) SetPlayRow(_panelRun.All);
        else if (realRun) SetPlayRow(_realStop);
        else if (simRun || !_playReal) SetPlayRow(_simRun.All);
        else if (uploaded) SetPlayRow(_runBtn, _clearUpBtn);
        else SetPlayRow(_uploadBtn);
        SyncSimButtons(sim, simRunnable && !playing && !baking);
        _uploadBtn.Content = uploading ? "Uploading…" : "Upload";
        _uploadBtn.IsEnabled = !uploading && !playing && runnable && !baking && connected;
        _runIsRun = atStart;
        _runBtn.Content = atStart ? "Run on robot" : "Move to start";
        _runBtn.IsEnabled = !baking && connected && (!atStart || runnable);
        ToolTip.SetTip(_runBtn, atStart ? "Run the uploaded path" : "Move to path start (Hold)");
        _bakeBtn.IsEnabled = !baking && !playing && !B(real["locked"]); _clearBakeBtn.IsEnabled = true;
        _bakeBtn.Content = baking ? "Baking…" : BakeLabel;
        _moveConnected = connected && !playing;
        SyncMoveBtn();
        SyncSpeedSlider(real, connected);
        _levelBtn.IsEnabled = connected && !playing;
        _addRealBtn.IsEnabled = connected && !playing;
        _addSimBtn.IsEnabled = !playing;
        if (!_progMode) return;
        // program mode has the program's own run buttons (SyncRunButtons); nothing to bake or upload
        _bakeBtn.IsEnabled = _clearBakeBtn.IsEnabled = false;
    }

    void UpdateBakeHint(JsonObject st)
    {
        var bk = st["bake"] as JsonObject ?? new();
        if (_bakeWaiting) return;
        _bakeHint.Text = _progMode ? "" : $"IK {D(bk["ik_pts"]):0}/{D(bk["ik_total"]):0} hops {D(bk["speed_ok"]):0}/{D(bk["speed_total"]):0}" +
            (B(bk["runnable"]) ? $" · {D(bk["path_distance"]):0.000} m" : "");
        var note = Str(st["out_of_span_note"]);
        var real = st["real"] as JsonObject ?? new();
        var phase = Str(real["phase"]);
        _statusLine.Polled(!string.IsNullOrEmpty(note) ? note : !string.IsNullOrEmpty(phase) && (B(real["uploading"]) || B(real["active"])) ? phase : "");
    }
}
