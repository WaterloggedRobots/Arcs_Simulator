using System.Globalization;
using System.Text.Json.Nodes;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Input;
using Avalonia.Media;
using Avalonia.Platform.Storage;
using ArcsSim.Desktop.Dialogs;
using static ArcsSim.Desktop.Backend;

namespace ArcsSim.Desktop;

/// <summary>Menus, keyboard shortcuts, polling and the button actions.</summary>
public sealed partial class MainWindow
{
    // =================================================================== menu bar
    Control BuildMenu()
    {
        MenuItem Item(string header, Action act, string gesture = null)
        {
            var m = new MenuItem { Header = header };
            if (gesture != null) m.InputGesture = KeyGesture.Parse(gesture);
            m.Click += (_, _) => act();
            return m;
        }
        _importMenu = Item("Import path (.json)…", async () => await FileImport());
        _exportMenu = Item("Export path (.json)", async () => await FileExport());
        _pyExportMenu = Item("Export as a Python program (.zip)…", async () => await ExportPython()); _pyExportMenu.IsVisible = false;
        var file = new MenuItem { Header = "File", Items =
        {
            Item("New", async () => await FileNew()),
            Item("Open…", async () => await FileOpen(), "Ctrl+O"),
            Item("Save", async () => await FileSave(false), "Ctrl+S"),
            Item("Save as…", async () => await FileSave(true), "Ctrl+Shift+S"),
            _importMenu, _exportMenu, _pyExportMenu,
            new Separator(),
            Item("Exit", Close),
        } };
        var edit = new MenuItem { Header = "Edit", Items =
        {
            Item("Undo", async () => await UndoRedo("/api/undo"), "Ctrl+Z"),
            Item("Redo", async () => await UndoRedo("/api/redo"), "Ctrl+Shift+Z"),
            new Separator(),
            Item("Copy", async () => await TlAction("copy", _tl.Playhead), "Ctrl+C"),
            Item("Cut", async () => await TlAction("cut", _tl.Playhead), "Ctrl+X"),
            Item("Paste", async () => await TlAction("paste", _tl.Playhead), "Ctrl+V"),
            KeyItem("delete", Item("Delete", async () => await DeleteSelection())),
            new Separator(),
            Item("Preferences", async () => { await new PreferencesWindow().ShowDialog(this); ApplyPrefs(); }),
        } };
        var add = new MenuItem { Header = "Add" };
        foreach (var (label, kind) in new[] { ("Empty object", "empty"), ("Sphere", "sphere"), ("Cube", "cube"), ("Camera", "camera"), ("Gimbal", "gimbal"), ("Import object (.stl, .fbx…)", "import"), ("Aubo Arm", "aubo_arm") })
            add.Items.Add(Item(label, async () => await AddObject(kind)));
        add.Items.Add(new Separator());
        add.Items.Add(Item("Audio Track", async () => await AudioDo(new JsonObject { ["act"] = "add_track" })));
        var view = new MenuItem { Header = "View" };
        view.Items.Add(Item("Console", () => ConsoleWindow.ShowFor(this)));
        _realRobotMenu = Item("Real Robot ✓", async () => { var r = await Call("/api/hide_robot", new JsonObject { ["hide"] = !_hideRobot }); _hideRobot = B(r["hidden"]); _realRobotMenu.Header = _hideRobot ? "Real Robot" : "Real Robot ✓"; });
        _poseMarkMenu = Item("Saved Points ✓", async () => { _poseMarks = !_poseMarks; await Call("/api/pose_markers", new JsonObject { ["on"] = _poseMarks }); _poseMarkMenu.Header = _poseMarks ? "Saved Points ✓" : "Saved Points"; });
        _tlSampMenu = Item("Timeline samples ✓", async () => { var r = await Call("/api/view_samples", new JsonObject { ["timeline"] = !_tl.ShowSamples }); _tl.ShowSamples = B(r["timeline"]); _tlSampMenu.Header = _tl.ShowSamples ? "Timeline samples ✓" : "Timeline samples"; _tl.InvalidateVisual(); });
        _viewSampMenu = Item("Viewer samples ✓", async () => { var r = await Call("/api/view_samples", new JsonObject { ["viewer"] = !_viewSamples }); _viewSamples = B(r["viewer"]); _viewSampMenu.Header = _viewSamples ? "Viewer samples ✓" : "Viewer samples"; });
        _collMenu = Item("All collision boxes", async () => { var r = await Call("/api/show_colliders", new JsonObject { ["on"] = !_allColl }); _allColl = B(r["on"]); _collMenu.Header = _allColl ? "All collision boxes ✓" : "All collision boxes"; });
        ToolTip.SetTip(_collMenu, "Show colliders");
        _fullMenu = Item("Fullscreen", ToggleFullscreen, "F11");
        view.Items.Add(_realRobotMenu); view.Items.Add(_poseMarkMenu); view.Items.Add(_tlSampMenu); view.Items.Add(_viewSampMenu); view.Items.Add(_collMenu);
        _spdMenu = Item("Speed graph ✓", ToggleSpeedGraph);
        view.Items.Add(_spdMenu); view.Items.Add(_fullMenu);
        view.Items.Add(new Separator());
        foreach (var v in new[] { "front", "back", "left", "right", "top", "iso" })
            view.Items.Add(Item("Camera: " + char.ToUpper(v[0]) + v[1..], () => { _view.Camera.SetView(v); _view.RequestNextFrameRendering(); }));
        if (Program.WebUrl != null) view.Items.Add(Item("Open the web page", () => System.Diagnostics.Process.Start(new System.Diagnostics.ProcessStartInfo(Program.WebUrl) { UseShellExecute = true })));
        _layoutMenu = new MenuItem { Header = "Layout" }; FillLayoutMenu(); _layoutMenu.SubmenuOpened += (_, _) => SyncLayoutMenu();
        // Language: the wireframe globe, always the last (rightmost) item of the bar
        var lang = new MenuItem { Header = Dialogs.LanguageWindow.Globe(16) };
        ToolTip.SetTip(lang, "Language");
        lang.Click += async (_, _) => await new Dialogs.LanguageWindow().ShowDialog(this);
        var menu = new Menu { Items = { file, edit, add, view, _layoutMenu, lang } };
        _menuBar = menu;
        menu.Classes.Add("bar");
        return new Border { Background = Br("#222222"), BorderBrush = LineB, BorderThickness = new Thickness(0, 0, 0, 1), Child = menu };
    }
    readonly Dictionary<string, MenuItem> _keyItems = new();
    MenuItem KeyItem(string id, MenuItem m) { _keyItems[id] = m; return m; }

    /// <summary>Menu shortcut texts and the Bake button follow Preferences › Keymapping.</summary>
    void RefreshKeyHints()
    {
        foreach (var (id, m) in _keyItems)
        {
            var c = Keymap.KeyBinds.GetValueOrDefault(id) ?? "";
            KeyGesture g = null;
            if (c != "" && Keymap.Parts(c).Count(k => !Keymap.IsModifier(k)) == 1)
                try { g = KeyGesture.Parse(string.Join("+", Keymap.Parts(c))); } catch { }
            m.InputGesture = g;
        }
        var bake = Keymap.Display(Keymap.KeyBinds.GetValueOrDefault("bake") ?? "");
        _bakeKey = bake == "" ? "" : $" ({bake.Replace(" + ", "+")})";
    }
    string _bakeKey = " (Ctrl+B)";
    string BakeLabel => I18n.T("Bake path") + _bakeKey;

    MenuItem _realRobotMenu, _poseMarkMenu, _tlSampMenu, _viewSampMenu, _collMenu, _fullMenu;
    MenuItem _importMenu, _exportMenu;
    bool _hideRobot, _poseMarks = true, _viewSamples = true, _allColl;
    WindowState _preFull = WindowState.Maximized;

    /// <summary>True fullscreen: covers the Windows taskbar and the title bar (F11 / View › Fullscreen, Esc leaves).</summary>
    void ToggleFullscreen()
    {
        if (WindowState == WindowState.FullScreen) WindowState = _preFull == WindowState.FullScreen ? WindowState.Maximized : _preFull;
        else { _preFull = WindowState; WindowState = WindowState.FullScreen; }
        _fullMenu.Header = WindowState == WindowState.FullScreen ? "Fullscreen ✓" : "Fullscreen";
    }

    // =================================================================== keys
    /// <summary>The fixed shortcuts (everything else is a Keymap action, MainWindow.Keys).</summary>
    void OnKey(object sender, KeyEventArgs e)
    {
        if (Capturing) return;
        if (e.Key == Key.F11) { ToggleFullscreen(); e.Handled = true; return; }
        if (e.Key == Key.Escape && WindowState == WindowState.FullScreen && _toolPick == null) { ToggleFullscreen(); e.Handled = true; return; }
        if (FrontWindow.FocusManager?.GetFocusedElement() is TextBox) return;   // typing in a field
        var ctrl = e.KeyModifiers.HasFlag(KeyModifiers.Control) || e.KeyModifiers.HasFlag(KeyModifiers.Meta);
        var shift = e.KeyModifiers.HasFlag(KeyModifiers.Shift);
        switch (e.Key)
        {
            case Key.Z when ctrl: _ = UndoRedo(shift ? "/api/redo" : "/api/undo"); break;
            case Key.Y when ctrl: _ = UndoRedo("/api/redo"); break;
            case Key.C when ctrl: _ = TlAction("copy", _tl.Playhead); break;
            case Key.X when ctrl: _ = TlAction("cut", _tl.Playhead); break;
            case Key.V when ctrl: _ = TlAction("paste", _tl.Playhead); break;
            case Key.O when ctrl: _ = FileOpen(); break;
            case Key.S when ctrl: _ = FileSave(shift); break;
            case Key.Back: _ = DeleteSelection(); break;
            case Key.Escape:
                if (_toolPick != null) { _toolPick = null; _statusLine.Text = ""; _propKey = null; RenderProps(_status["object"] as JsonObject); break; }
                _ = Call("/api/select_waypoint", new JsonObject()); break;
            default: return;
        }
        e.Handled = true;
    }

    // =================================================================== polling
    bool _statusBusy, _clockBusy;
    async Task PollStatus()
    {
        if (Copy) { await _main.PollStatus(); return; }
        if (_statusBusy) return;
        _statusBusy = true;
        try
        {
            var st = await Get("/api/status");
            if (st == null || !B(st["ok"])) return;
            foreach (var s in _sets) if (s.AnyShown) s.TakeStatus(st);
            AskAboutPhone();
        }
        catch (Exception e) { Log.Error("status", e); }
        finally { _statusBusy = false; }
    }

    void TakeStatus(JsonObject st) { _status = st; ApplyStatus(st); }

    void ApplyStatus(JsonObject st)
    {
        _syncing = true;
        try
        {
            SyncPlayArm(st);
            SyncProgram(st["program"] as JsonObject);
            RenderHierarchy(st);
            RenderProps(st["object"] as JsonObject);
            if (!Copy) ShowCamAsk(st["cam_ask"] as JsonObject);
            if (!Copy) TellCamRefused(st["cam_refused"] as JsonObject);
            if (!Copy) TellFilms(st["films"] as JsonArray);
            SyncCameraPane(st);
            SyncPlayButtons(st);
            UpdateBakeHint(st);
            var real = st["real"] as JsonObject ?? new();
            SetArmRow(real["arm_state"] as JsonObject, B(real["connected"]));
            _axesSwitch.IsChecked = Str(st["gizmo_space"]) == "world";
            var title = Str(st["doc_title"]) ?? "Path editor";
            if (_docTitle.Text != title) _docTitle.Text = title;
            Title = "AUBO ARCS Simulator · " + title;
            SyncRepeat(st["repeat"] as JsonObject);
            // timeline
            _tl.Keyframes = st["keyframes"] as JsonArray ?? new();
            _tl.Samples = st["samples"] as JsonArray ?? new();
            _tl.Spans = st["spans"] as JsonArray ?? new();
            // the other Aubo Arms come first, read-only (a click makes the arm active), then Animate and gimbal rows
            var armRows = (st["arm_rows"] as JsonArray ?? new()).OfType<JsonObject>().ToList();
            _tl.ArmLabel = armRows.Count > 1 ? Str(armRows.FirstOrDefault(a => B(a["active"]))?["name"]) ?? "Arm" : "Arm";
            _tl.Rows = armRows.Where(a => !B(a["active"])).Select(a => new JsonObject
            {
                ["kind"] = "arm", ["arm"] = Str(a["id"]), ["oid"] = "@" + Str(a["id"]), ["name"] = Str(a["name"]),
                ["anim"] = new JsonObject { ["keys"] = a["keyframes"]?.DeepClone(), ["hops"] = a["spans"]?.DeepClone() },
            }).Concat(TrackRows(st)).Concat((st["anim_tracks"] as JsonArray ?? new()).OfType<JsonObject>()).Concat((st["gimbal_tracks"] as JsonArray ?? new()).OfType<JsonObject>()).ToList();
            _tl.DevMode = B(st["dev_mode"]);
            _tl.ShowSmooth = st["smooth_blocks"] == null || B(st["smooth_blocks"]);
            if (_tl.SelRowOid != null && !_tl.Rows.Any(r => Str(r["oid"]) == _tl.SelRowOid)) { _tl.SelRowOid = null; _tl.SelRowKeys.Clear(); }
            _tl.SelectedKeys = (st["selected_wp_idxs"] as JsonArray ?? new()).Select(n => (int)D(n)).ToHashSet();
            if (Str((st["object"] as JsonObject)?["kind"]) == "waypoint" && st["selected"] != null) _tl.SelectedKeys.Add((int)D(st["selected"]));
            _tl.SelectedSample = st["selected_sample"] is JsonArray ss && ss.Count == 2 ? ((int)D(ss[0]), (int)D(ss[1])) : null;
            _tl.Locked = B(real["locked"]);
            _tl.RealOk = B(real["connected"]);
            _tl.ShowSamples = !st.ContainsKey("show_tl_samples") || B(st["show_tl_samples"]);
            _tl.InvalidateVisual(); SyncTlScroll();
            if (st["measure"] is JsonObject me)
            {
                _measure.IsVisible = true;
                _measure.Text = $"x: {D(me["x"]):0.00} m\ny: {D(me["y"]):0.00} m\nz: {D(me["z"]):0.00} m\nd: {D(me["d"]):0.00} m";
            }
            else _measure.IsVisible = false;
        }
        finally { _syncing = false; }
    }

    async Task PollClock()
    {
        if (_clockBusy) return;
        _clockBusy = true;
        try
        {
            var c = await Get("/api/clock");
            if (c == null) return;
            foreach (var s in _sets) s.TakeClock(c);
            bool playing = _playing;
            bool wasActive = B((_status["sim"] as JsonObject)?["active"]) || B((_status["real"] as JsonObject)?["active"]);
            if (wasActive != playing) await PollStatus();
        }
        catch (Exception e) { Log.Error("clock", e); }
        finally { _clockBusy = false; }
    }

    void TakeClock(JsonObject c)
    {
        var sim = c["sim"] as JsonObject ?? new(); var real = c["real"] as JsonObject ?? new();
        bool playing = B(sim["active"]) || B(real["active"]);
        _clockT = D(c["t"]);
        _linSim = D(c["lin_sim"]); _linReal = D(c["lin_real"]);
        if (playing && !_playing) _spd.Clear();
        _playing = playing;
        if (Math.Abs(_tl.Playhead - _clockT) <= 1e-6) return;
        _tl.Playhead = _clockT;
        if (playing) _tl.Follow();
        _tl.InvalidateVisual();
        UpdateReadout();
    }

    // =================================================================== timeline
    void WireTimeline()
    {
        _tl.AudioAction += async b => await AudioDo(b);
        _tl.AudioAddFile += async track => await AudioPick(track);
        _tl.PlayheadSet += t =>
        {
            _tl.Playhead = t; _tl.InvalidateVisual(); UpdateReadout();
            _ = Call("/api/playhead", new JsonObject { ["t"] = t });
        };
        // the speed graph uses the timeline's time axis, so the two playheads line up
        Controls.TimelineControl Axis() => !Copy || Shown("timeline") ? _tl : _main._tl;   // a second graph alone goes with the first timeline
        // beside the timeline instead of over or under it, the graph has the same zoom and scroll from its own left edge
        double SpdDx()
        {
            double dx = Axis().TranslatePoint(new Point(0, 0), _spd)?.X ?? 0, names = Axis().NamesW + Controls.TimelineControl.LeftPad;
            return Math.Abs(dx) < 200 && dx + names < _spd.Bounds.Width * 0.6 ? dx : 44 - names;
        }
        _spd.MapX = t => Axis().TimeToX(t) + SpdDx();
        _spd.MapT = x => Axis().XToTime(x - SpdDx());
        _spd.MapLeft = () => Axis().NamesW + Controls.TimelineControl.LeftPad + SpdDx();
        _tl.Changed += () => { foreach (var s in Sets) s._spd.InvalidateVisual(); };
        // the speed graph's playhead moves the timeline's (snapped like it)
        _spd.PlayheadSet += t =>
        {
            if (_playing) return;
            t = _tl.SnapTime(t);
            _tl.Playhead = t; _spd.Playhead = t; _tl.InvalidateVisual(); _spd.InvalidateVisual(); UpdateReadout();
            _ = Call("/api/playhead", new JsonObject { ["t"] = t });
        };
        _tl.KeySelected += async (i, mode) => { await Call("/api/select_waypoint", new JsonObject { ["index"] = i, ["mode"] = mode }); await PollStatus(); };
        _tl.SampleSelected += async (s, k) => { await Call("/api/select_sample", new JsonObject { ["seg"] = s, ["index"] = k }); await PollStatus(); };
        _tl.KeysMoved += async moves =>
        {
            var arr = new JsonArray(moves.Select(m => (JsonNode)new JsonObject { ["index"] = m.index, ["t"] = m.t }).ToArray());
            await Call("/api/keyframe_time", new JsonObject { ["moves"] = arr, ["released"] = true });
            await PollStatus();
        };
        _tl.ContextAction += async (act, t) => await TlAction(act, t);
        // Animate rows (animate.py track rows)
        async Task Anim(JsonObject b) { var r = await Call("/api/anim", b); if (!B(r["ok"]) && Str(r["error"]) is string e && e != "") _statusLine.Text = e; _sceneDirty = true; _propKey = null; await PollStatus(); }
        // speed track: arrowheads, profiles, Smooth blocks; Look At blend blocks
        _tl.SpanSpeedSet += async (oid, seg, a, d) =>
        {
            if (oid == null)
            {
                var r = await Call("/api/span_speed", new JsonObject { ["index"] = seg, ["a"] = a, ["d"] = d });
                if (!B(r["ok"])) _statusLine.Text = Str(r["error"]) ?? "";
                _sceneDirty = true; await PollStatus();
            }
            else await Anim(new JsonObject { ["id"] = oid, ["action"] = "span_speed", ["seg"] = seg, ["a"] = a, ["d"] = d });
        };
        _tl.SpanProfileSet += async (oid, seg, mode) => await Anim(new JsonObject { ["id"] = oid, ["action"] = "span_profile", ["seg"] = seg, ["profile"] = mode });
        _tl.SmoothRangeSet += async (k, range) =>
        {
            JsonObject r;
            if (range < 0.02) r = await Call("/api/smooth_key", new JsonObject { ["index"] = k, ["remove"] = true });
            else
            {
                var sm = _tl.Keyframes.OfType<JsonObject>().FirstOrDefault(x => (int)D(x["index"]) == k)?["smooth"] as JsonObject;
                double str = sm != null && D(sm["strength"]) > 0 ? D(sm["strength"]) : 1.0;
                r = await Call("/api/smooth_key", new JsonObject { ["index"] = k, ["range"] = range, ["strength"] = str, ["apply"] = true });
            }
            if (!B(r["ok"])) _statusLine.Text = Str(r["error"]) ?? "";
            _sceneDirty = true; await PollStatus();
        };
        _tl.LookBlendSet += async (seg, f0, f1) =>
        {
            var r = await Call("/api/look_blend", new JsonObject { ["seg"] = seg, ["f0"] = f0, ["f1"] = f1 });
            if (!B(r["ok"])) _statusLine.Text = Str(r["error"]) ?? "";
            _sceneDirty = true; await PollStatus();
        };
        // gimbal rows (gimbal.py frames): the same events, posted to /api/gimbal
        JsonObject GRow(string oid) => _tl.Rows.FirstOrDefault(r => Str(r["kind"]) == "gimbal" && Str(r["oid"]) == oid);
        List<JsonObject> GKeys(string oid) => ((GRow(oid)?["anim"] as JsonObject)?["keys"] as JsonArray ?? new()).OfType<JsonObject>().ToList();
        async Task Gim(JsonObject b) { var r = await Call("/api/gimbal", b); if (!B(r["ok"]) && Str(r["error"]) is string e && e != "") _statusLine.Text = e; _sceneDirty = true; _propKey = null; await PollStatus(); }
        _tl.ArmRowClicked += async aid =>
        {
            if (aid == null) return;
            await Call("/api/arm", new JsonObject { ["action"] = "activate", ["id"] = aid });
            _sceneDirty = true; _propKey = null; await PollStatus();
        };
        _tl.RecKeyClicked += async (tid, rec) =>
        {
            if (tid.StartsWith("cam_")) await Call("/api/cam_rec_key", new JsonObject { ["id"] = tid[4..], ["t"] = _tl.SnapPlayhead(), ["rec"] = rec });
            else await Call("/api/track_keys", new JsonObject { ["track"] = tid, ["act"] = "paste", ["t"] = _tl.SnapPlayhead(), ["keys"] = new JsonArray(new JsonObject { ["t"] = 0.0, ["rec"] = rec }) });
            _propKey = null; await PollStatus();
        };
        _tl.DevTrackAdd += async () =>
        {
            var name = await Dialogs.Dialogs.Prompt(this, "Add track", "Track name:", "Track");
            if (name == null) return;
            await Call("/api/dev_track", new JsonObject { ["name"] = name }); await PollStatus();
        };
        _tl.DevTrackDelete += async tid =>
        {
            if (!await Dialogs.Dialogs.Confirm(this, "Delete track?", "Delete this track and its keys?")) return;
            await Call("/api/dev_track", new JsonObject { ["act"] = "delete", ["id"] = tid }); await PollStatus();
        };
        _tl.RowPlusClicked += async (oid, src) =>
        {
            if (GRow(oid) != null) await Gim(new JsonObject { ["id"] = oid, ["action"] = "insert_frame", ["t"] = _tl.SnapPlayhead(), ["source"] = src });
            else await Anim(new JsonObject { ["id"] = oid, ["action"] = "insert_key", ["t"] = _tl.SnapPlayhead() });
        };
        _tl.RowKeySelected += async (oid, i, mode) =>
        {
            if (IsTrackRow(oid)) { _tl.InvalidateVisual(); return; }   // record keys: selected on the timeline only
            if (GRow(oid) != null) { await Call("/api/select_object", new JsonObject { ["id"] = oid + "#sim" }); _propKey = null; await PollStatus(); return; }
            await Call("/api/select_object", new JsonObject { ["id"] = oid });
            await Anim(new JsonObject { ["id"] = oid, ["action"] = "select", ["index"] = i });
        };
        _tl.RowKeysMoved += async (oid, moves) =>
        {
            if (IsTrackRow(oid))
            {
                var r = await Call("/api/track_keys", new JsonObject { ["track"] = oid, ["act"] = "move", ["moves"] = new JsonArray(moves.Select(m => (JsonNode)new JsonObject { ["index"] = m.index, ["t"] = m.t }).ToArray()) });
                if (!B(r["ok"])) _statusLine.Text = Str(r["error"]);
                _tl.SelRowKeys.Clear(); await PollStatus(); return;
            }
            if (GRow(oid) != null)
            {
                var keys = GKeys(oid);
                await Gim(new JsonObject { ["id"] = oid, ["action"] = "move_frames", ["moves"] = new JsonArray(moves.Where(m => m.index < keys.Count).Select(m => (JsonNode)new JsonObject { ["t0"] = D(keys[m.index]["t"]), ["t"] = m.t }).ToArray()) });
                _tl.SelRowKeys.Clear();
                return;
            }
            await Anim(new JsonObject { ["id"] = oid, ["action"] = "move_keys", ["moves"] = new JsonArray(moves.Select(m => (JsonNode)new JsonObject { ["index"] = m.index, ["t"] = m.t }).ToArray()) });
        };
        _tl.RowSampleMoved += async (oid, seg, k, t) => await Anim(new JsonObject { ["id"] = oid, ["action"] = "move_sample", ["seg"] = seg, ["k"] = k, ["t"] = t });
        _tl.RowAction += async (oid, act, t) =>
        {
            if (IsTrackRow(oid))
            {
                var keys = TrackKeys(oid); var sel = _tl.SelRowKeys.Where(i => i < keys.Count).OrderBy(i => i).ToList();
                switch (act)
                {
                    case "rec_on": case "rec_off":
                        await Call("/api/track_keys", new JsonObject { ["track"] = oid, ["act"] = "paste", ["t"] = _tl.SnapTime(t), ["keys"] = new JsonArray(new JsonObject { ["t"] = 0.0, ["rec"] = act == "rec_on" }) });
                        break;
                    case "copy": case "cut":
                        if (sel.Count == 0) break;
                        _recClip = (oid, sel.Select(i => (JsonObject)keys[i].DeepClone()).ToList());
                        if (act == "cut") { await Call("/api/track_keys", new JsonObject { ["track"] = oid, ["act"] = "delete", ["indices"] = new JsonArray(sel.Select(i => (JsonNode)i).ToArray()) }); _tl.SelRowKeys.Clear(); }
                        break;
                    case "paste":
                        if (_recClip.keys == null) break;
                        await Call("/api/track_keys", new JsonObject { ["track"] = oid, ["act"] = "paste", ["t"] = _tl.SnapPlayhead(), ["keys"] = new JsonArray(_recClip.keys.Select(k => (JsonNode)k.DeepClone()).ToArray()) });
                        break;
                    case "delete":
                        await Call("/api/track_keys", new JsonObject { ["track"] = oid, ["act"] = "delete", ["indices"] = new JsonArray(sel.Select(i => (JsonNode)i).ToArray()) }); _tl.SelRowKeys.Clear();
                        break;
                }
                _propKey = null; await PollStatus(); return;
            }
            if (GRow(oid) is JsonObject grow)
            {
                var keys = GKeys(oid); var sel = _tl.SelRowKeys.Where(i => i < keys.Count).OrderBy(i => i).ToList();
                switch (act)
                {
                    case "edit" when sel.Count == 1:
                        var names = (grow["joints"] as JsonArray)?.Select(n => Str(n)).ToArray() ?? new[] { "J1", "J2", "J3" };
                        if (await Dialogs.TimelineDialogs.GimbalFrame(this, oid, sel[0], keys[sel[0]], names)) { _sceneDirty = true; _propKey = null; await PollStatus(); }
                        break;
                    case "copy": case "cut":
                        if (sel.Count == 0) break;
                        double t0 = sel.Min(i => D(keys[i]["t"]));
                        _gimClip = sel.Select(i => { var k = (JsonObject)keys[i].DeepClone(); k["t"] = D(k["t"]) - t0; return k; }).ToList();
                        if (act == "cut") { await Gim(new JsonObject { ["id"] = oid, ["action"] = "delete_frame", ["ts"] = new JsonArray(sel.Select(i => (JsonNode)D(keys[i]["t"])).ToArray()) }); _tl.SelRowKeys.Clear(); }
                        break;
                    case "paste":
                        if (_gimClip == null) break;
                        double at = _tl.SnapPlayhead();
                        await Gim(new JsonObject { ["id"] = oid, ["action"] = "paste_frames", ["frames"] = new JsonArray(_gimClip.Select(k => { var c = (JsonObject)k.DeepClone(); c["t"] = D(c["t"]) + at; return (JsonNode)c; }).ToArray()) });
                        break;
                    case "delete":
                        await Gim(new JsonObject { ["id"] = oid, ["action"] = "delete_frame", ["ts"] = new JsonArray(sel.Select(i => (JsonNode)D(keys[i]["t"])).ToArray()) }); _tl.SelRowKeys.Clear();
                        break;
                    case "insert_live":
                        await Gim(new JsonObject { ["id"] = oid, ["action"] = "insert_frame", ["t"] = _tl.SnapPlayhead(), ["live"] = true });
                        break;
                }
                return;
            }
            var idx = new JsonArray(_tl.SelRowKeys.OrderBy(i => i).Select(i => (JsonNode)i).ToArray());
            switch (act)
            {
                case "insert": await Anim(new JsonObject { ["id"] = oid, ["action"] = "insert_key", ["t"] = t }); break;
                case "copy": case "cut": await Anim(new JsonObject { ["id"] = oid, ["action"] = act, ["indices"] = idx }); break;
                case "paste": await Anim(new JsonObject { ["id"] = oid, ["action"] = "paste", ["t"] = t }); break;
                case "delete": await Anim(new JsonObject { ["id"] = oid, ["action"] = "delete_keys", ["indices"] = idx }); _tl.SelRowKeys.Clear(); break;
            }
        };
        _tl.GroupSelected += async (ids, first) =>
        {
            await Call("/api/select_waypoint", new JsonObject { ["index"] = first, ["indices"] = new JsonArray(ids.Select(i => (JsonNode)i).ToArray()) });
            await PollStatus();
        };
        _tl.SampleMoved += async (seg, k, t) =>
        {
            var r = await Call("/api/sample_time", new JsonObject { ["moves"] = new JsonArray(new JsonObject { ["seg"] = seg, ["index"] = k, ["t"] = t }) });
            _sceneDirty = true; await PollStatus();
        };
        _tl.AddWaypoint += async src => await AddWaypoint(src);
        _tl.Changed += UpdateReadout;
        SetupPathDrop(); SetupPoseDrag(); SetupScriptDrop();
        // snapping (keyframes, frames, keys) goes to the grid the timeline draws at this zoom
        _tl.Changed += () => S.ViewGrid = _tl.SnapStep;
        if (!Copy) S.ViewGrid = _tl.SnapStep;
        UpdateReadout();
    }

    static bool IsTrackRow(string oid) => oid != null && (oid.StartsWith("cam_") || oid.StartsWith("dev_"));
    List<JsonObject> TrackKeys(string tid) => ((_status["tracks"] as JsonArray ?? new()).OfType<JsonObject>().FirstOrDefault(t => Str(t["id"]) == tid)?["keys"] as JsonArray ?? new())
        .OfType<JsonObject>().OrderBy(k => D(k["t"])).ToList();

    /// <summary>Timeline rows for the camera record tracks, the dev-mode tracks and the Look At track (from the status).</summary>
    static IEnumerable<JsonObject> TrackRows(JsonObject st)
    {
        foreach (var tr in (st["tracks"] as JsonArray ?? new()).OfType<JsonObject>())
        {
            var id = Str(tr["id"]) ?? "";
            if (id == "look_sim")
                yield return new JsonObject { ["kind"] = "look", ["oid"] = id, ["name"] = "Look At", ["bars"] = st["look_bars"]?.DeepClone() };
            else if (id.StartsWith("aud_"))
                yield return new JsonObject { ["kind"] = "audio", ["oid"] = id, ["name"] = Str(tr["name"]), ["clips"] = tr["clips"]?.DeepClone() };
            else if (id.StartsWith("cam_") || id.StartsWith("dev_"))
            {
                var keys = (tr["keys"] as JsonArray ?? new()).OfType<JsonObject>().OrderBy(k => D(k["t"])).Select((k, i) => (JsonNode)new JsonObject
                    { ["index"] = i, ["t"] = D(k["t"]), ["status"] = B(k["rec"]) || B(k["record"]) || B(k["v"]) ? "ok" : "fail" }).ToArray();
                yield return new JsonObject { ["kind"] = "rec", ["oid"] = id, ["name"] = Str(tr["name"]), ["dev"] = id.StartsWith("dev_"), ["anim"] = new JsonObject { ["keys"] = new JsonArray(keys) } };
            }
        }
    }

    async Task TlAction(string act, double t)
    {
        if (_progMode && (_progKeys || act == "paste"))
        {
            var c = ClickedCanvas;
            if (act == "copy") c.Copy();
            else if (act == "cut") { if (!c.Locked && c.Copy()) c.Delete(); }
            else if (act == "paste") c.Paste();
            return;
        }
        var sel = new JsonArray(_tl.SelectedKeys.OrderBy(i => i).Select(i => (JsonNode)i).ToArray());
        switch (act)
        {
            case "copy": await Call("/api/copy", new JsonObject { ["keyframes"] = sel }); break;
            case "cut": await Call("/api/cut", new JsonObject { ["keyframes"] = sel }); break;
            case "paste":
                var r = await Call("/api/paste", new JsonObject { ["t"] = t });
                if (!B(r["ok"])) _statusLine.Text = Str(r["error"]) ?? "";
                break;
            case "delete": await Call("/api/delete_keyframes", new JsonObject { ["indices"] = sel }); break;
            case "unwrap":
                if (_tl.MenuClip != null) await Call("/api/saved_paths", new JsonObject { ["act"] = "unwrap", ["clip_id"] = _tl.MenuClip });
                break;
            case "reset_curve":
                {
                    var rr = await Call("/api/reset_curve", new JsonObject { ["indices"] = sel });
                    _statusLine.Text = B(rr["ok"]) ? "Path curve reset" : "Reset Path Curve: " + Str(rr["error"]);
                    _sceneDirty = true;
                    break;
                }
            case "merge":
                if (_tl.SelectedKeys.Count > 0)
                {
                    int i0 = _tl.SelectedKeys.Min();
                    var mr = await Call("/api/merge", new JsonObject { ["i"] = i0, ["j"] = i0 + 1 });
                    _statusLine.Text = B(mr["ok"]) ? "Merged" : "Merge failed: " + Str(mr["error"]);
                    _sceneDirty = true;
                }
                break;
            case "force_fk":
                if (_tl.SelectedKeys.Count > 0)
                {
                    var fr = await Call("/api/force_fk", new JsonObject { ["index"] = _tl.SelectedKeys.Min() });
                    _statusLine.Text = (B(fr["force_fk"]) ? "Force FK on #" : "Force FK off #") + D(fr["index"]);
                }
                break;
            case "tr-custom":
                if (_tl.SelectedKeys.Count > 0 && await Dialogs.TimelineDialogs.CustomTransition(this, _tl.SelectedKeys.Min())) _sceneDirty = true;
                break;
            case "smooth-remove":
                if (_tl.SelectedKeys.Count > 0) { await Call("/api/smooth_key", new JsonObject { ["index"] = _tl.SelectedKeys.Min(), ["remove"] = true }); _sceneDirty = true; await PollStatus(); }
                break;
            case "tr-smooth":
                if (_tl.SelectedKeys.Count > 0 && await Dialogs.TimelineDialogs.Smooth(this, _tl.SelectedKeys.Min(), _tl.Snap ? _tl.SnapStep : null)) _sceneDirty = true;
                break;
            case "lin_speed":
                await LinearSpeed();
                break;
            case var tr when tr.StartsWith("tr-"):
                if (_tl.SelectedKeys.Count > 0)
                {
                    var r2 = await Call("/api/transition", new JsonObject { ["index"] = _tl.SelectedKeys.Min(), ["mode"] = tr[3..] });
                    if (!B(r2["ok"])) _statusLine.Text = Str(r2["error"]) ?? "";
                }
                break;
            case "mirror":
                var m = await Call("/api/mirror_path", new JsonObject { ["t"] = t, ["indices"] = sel });
                if (!B(m["ok"])) await Dialogs.Dialogs.Info(this, "Mirror", Str(m["error"]) ?? "Mirror failed");
                else { _tl.SelectedKeys.Clear(); _sceneDirty = true; }
                break;
        }
        await PollStatus();
    }

    /// <summary>Linear speed…: each selected span takes distance / speed seconds; later keyframes shift with it (index.html linSpeedOk).</summary>
    async Task LinearSpeed()
    {
        var v = await Dialogs.Dialogs.Prompt(this, "Linear speed", "Tool speed for the selected spans (m/s). The keyframes after them move to fit.", "0.1");
        if (v == null) return;
        if (!double.TryParse(v.Replace(',', '.'), System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out var mps) || mps <= 0)
        { _statusLine.Text = "Linear speed must be > 0"; return; }
        var kfs = _tl.Keyframes.OfType<JsonObject>().Where(k => k["t"] != null).ToDictionary(k => (int)D(k["index"]), k => (JsonObject)k.DeepClone());
        if (kfs.Count < 2) return;
        int maxI = kfs.Keys.Max();
        var ids = _tl.SelectedKeys.Select(i => i >= maxI ? Math.Max(0, maxI - 1) : i).Distinct().OrderBy(i => i).ToList();
        foreach (var i in ids)
        {
            if (!kfs.TryGetValue(i, out var a) || !kfs.TryGetValue(i + 1, out var b)) continue;
            var pa = Arr(a["pos"]) ?? new double[3]; var pb = Arr(b["pos"]) ?? new double[3];
            double dist = Math.Sqrt(Enumerable.Range(0, 3).Sum(j => (pa[j] - pb[j]) * (pa[j] - pb[j])));
            double shift = D(a["t"]) + Math.Max(0.01, dist / mps) - D(b["t"]);
            foreach (var kv in kfs) if (kv.Key > i) kv.Value["t"] = Math.Max(0, D(kv.Value["t"]) + shift);
        }
        var moves = new JsonArray(kfs.Select(kv => (JsonNode)new JsonObject { ["index"] = kv.Key, ["t"] = Math.Round(D(kv.Value["t"]) * 100) / 100 }).ToArray());
        await Call("/api/keyframe_time", new JsonObject { ["moves"] = moves, ["released"] = true });
        _statusLine.Text = $"Linear speed {mps} m/s";
    }

    /// <summary>The blocks clicked last, when there is more than one program panel.</summary>
    Controls.ProgramCanvas ClickedCanvas => (_sh.ProgAt is { } at && at.Shown("timeline") ? at : Sets.FirstOrDefault(s => s.Shown("timeline")) ?? Main)._prog.Canvas;

    async Task DeleteSelection()
    {
        if (_progMode && _progKeys) { ClickedCanvas.Delete(); return; }
        if (_tl.SelectedKeys.Count > 0 && (Sets.Any(s => s._tl.IsFocused) || Str((_status["object"] as JsonObject)?["kind"]) == "waypoint"))
            await Call("/api/delete_keyframes", new JsonObject { ["indices"] = new JsonArray(_tl.SelectedKeys.Select(i => (JsonNode)i).ToArray()) });
        else await Call("/api/delete_selected");
        _sceneDirty = true;
        await PollStatus();
    }

    async Task UndoRedo(string path) { await CommitPrograms(); await Call(path); _sceneDirty = true; await PollStatus(); }

    // =================================================================== waypoints / objects
    async Task AddWaypoint(string src)
    {
        if (_progMode) { ClickedCanvas.AddArmPose(src == "real"); return; }   // no waypoints there: a block with the pose
        var path = src == "real" ? "/api/add_waypoint_real" : "/api/add_waypoint_sim";
        var body = new JsonObject { ["t"] = _tl.Playhead, ["replace"] = false };
        if ((_status["keyframes"] as JsonArray)?.Count == 0) body["t"] = 0.0;
        var r = await Call(path, body);
        if (B(r["needs_confirm"]))
        {
            var pick = await Dialogs.Dialogs.Choose(this, "Replace waypoint?", "A waypoint already exists at this time.",
                ("Cancel", "cancel"), ("Add as stored point", "store"), ("Replace", "replace"));
            if (pick == "replace") r = await Call(path, new JsonObject { ["t"] = _tl.Playhead, ["replace"] = true });
            else if (pick == "store") await Call("/api/sim_poses", new JsonObject { ["act"] = "add", ["source"] = src });
        }
        else if (!B(r["ok"]) && Str(r["error"]) is string e) _statusLine.Text = e;
        // the next keyframe goes a second later, as in the page
        if (B(r["ok"]) && r["t"] != null) { var t = D(r["t"]) + 1.0; _tl.Playhead = t; await Call("/api/playhead", new JsonObject { ["t"] = t }); }
        _sceneDirty = true;
        await PollStatus();
    }

    // ------------------------------------------------------------------ audio tracks
    async Task AudioDo(JsonObject body)
    {
        var r = await Call("/api/audio", body);
        if (!B(r["ok"])) SetNote("Audio: " + (Str(r["error"]) ?? "failed"));
        if (Str(body["act"]) is "copy" or "cut" && B(r["ok"])) foreach (var s in Sets) s._tl.AudioClipboard = true;
        await PollStatus();
    }

    /// <summary>+ on an audio track (or its menu): pick .mp3 files, placed one after another from the playhead.</summary>
    async Task AudioPick(string track)
    {
        var files = await StorageProvider.OpenFilePickerAsync(new FilePickerOpenOptions
        {
            Title = "Add audio", AllowMultiple = true,
            FileTypeFilter = new[] { new FilePickerFileType("MP3 audio") { Patterns = new[] { "*.mp3", "*.MP3" } } },
        });
        await AudioAddFiles(track, files.Select(f => f.TryGetLocalPath()).Where(p => p != null).ToList(), _tl.Playhead);
    }

    async Task AudioAddFiles(string track, List<string> paths, double t)
    {
        foreach (var p in paths)
        {
            var r = await Call("/api/audio", new JsonObject { ["act"] = "add_clip", ["track"] = track, ["path"] = p, ["t"] = t });
            if (!B(r["ok"])) { SetNote("Audio: " + System.IO.Path.GetFileName(p) + ": " + (Str(r["error"]) ?? "failed")); continue; }
            track = Str(r["track"]) ?? track;
            // the next file goes after this one
            await PollStatus();
            var c = (_status["tracks"] as JsonArray ?? new()).OfType<JsonObject>().FirstOrDefault(x => Str(x["id"]) == track)?["clips"] as JsonArray;
            var added = c?.OfType<JsonObject>().FirstOrDefault(x => Str(x["id"]) == Str(r["clip"]));
            if (added != null) t = D(added["t"]) + D(added["len"]);
        }
        await PollStatus();
    }

    async Task AddObject(string kind)
    {
        if (kind == "import")
        {
            var files = await StorageProvider.OpenFilePickerAsync(new FilePickerOpenOptions
            {
                Title = "Import object", AllowMultiple = false,
                FileTypeFilter = new[] { new FilePickerFileType("Mesh (STL, FBX, OBJ, glTF, PLY, DAE, 3DS)") { Patterns = ArcsSim.MathUtil.MeshFile.Extensions.SelectMany(e => new[] { "*" + e, "*" + e.ToUpperInvariant() }).ToArray() } },
            });
            var p = files.FirstOrDefault()?.TryGetLocalPath();
            if (p == null) return;
            var r = await ImportMesh(p);
            if (!B(r["ok"])) await Dialogs.Dialogs.Info(this, "Import object", Str(r["error"]) ?? "Import failed");
        }
        else await Call("/api/add_object", new JsonObject { ["kind"] = kind });
        _sceneDirty = true;
        ShowTab("objects");
        await PollStatus();
    }

    static Task<JsonObject> ImportMesh(string src) => Task.Run(() =>
    {
        try { if (ArcsSim.MathUtil.MeshFile.Points(src).Count < 3) return new JsonObject { ["ok"] = false, ["error"] = "No triangles in " + System.IO.Path.GetFileName(src) }; }
        catch (Exception e) { return new JsonObject { ["ok"] = false, ["error"] = "Cannot read " + System.IO.Path.GetFileName(src) + ": " + e.Message }; }
        var dir = AppPaths.EnsureDir(AppPaths.MeshesDir);
        var name = System.IO.Path.GetFileName(src);
        var dest = System.IO.Path.Combine(dir, name);
        for (int n = 1; File.Exists(dest); n++) dest = System.IO.Path.Combine(dir, $"{System.IO.Path.GetFileNameWithoutExtension(name)}_{n}{System.IO.Path.GetExtension(name)}");
        File.Copy(src, dest);
        lock (S.Lock)
        {
            S.EnsureBase();
            var o = S.AddObject("mesh", dest, System.IO.Path.GetFileNameWithoutExtension(src));
            S.Commit();
            return new JsonObject { ["ok"] = o != null, ["id"] = o?["id"]?.DeepClone() };
        }
    });

    async Task PickCamScript(string oid)
    {
        var files = await StorageProvider.OpenFilePickerAsync(new FilePickerOpenOptions
        {
            Title = "Camera script", AllowMultiple = false,
            FileTypeFilter = new[] { new FilePickerFileType("Python script") { Patterns = new[] { "*.py" } } },
        });
        if (files.FirstOrDefault()?.TryGetLocalPath() is string src) await UseCamScript(oid, src);
    }

    /// <summary>This script file for a camera: a copy in user_files/cam_scripts, as /api/cam_script makes. A camera that ran without a script gets it switched on.</summary>
    async Task UseCamScript(string oid, string src)
    {
        var dest = System.IO.Path.Combine(AppPaths.EnsureDir(AppPaths.CamScriptsDir), System.IO.Path.GetFileName(src));
        try { if (!string.Equals(System.IO.Path.GetFullPath(src), System.IO.Path.GetFullPath(dest), StringComparison.OrdinalIgnoreCase)) await Task.Run(() => File.Copy(src, dest, true)); }
        catch (Exception e) when (e is IOException or UnauthorizedAccessException) { ToastError(e.Message); return; }
        await Call("/api/object_props", new JsonObject { ["id"] = oid, ["camera"] = new JsonObject { ["type"] = "opencv", ["use_script"] = true, ["script"] = dest, ["no_script"] = false, ["click"] = null } });
        _propKey = null;
        await PollStatus();
    }

    /// <summary>A Python script dropped on this row of a camera's properties becomes the camera's script.</summary>
    void CamScriptDrop(Border row, string oid)
    {
        bool Show(DragEventArgs e)
        {
            bool ok = DraggedScripts(e).Count > 0;
            e.Handled = true; e.DragEffects = ok ? DragDropEffects.Copy : DragDropEffects.None;
            row.BorderBrush = ok ? Brushes.White : Brushes.Transparent;
            return ok;
        }
        row.Background = row.BorderBrush = Brushes.Transparent; row.BorderThickness = new Thickness(2); row.CornerRadius = new CornerRadius(5);
        DragDrop.SetAllowDrop(row, true);
        row.AddHandler(DragDrop.DragEnterEvent, (_, e) => Show(e));   // entering one of the row's parts comes with a leave of the last one
        row.AddHandler(DragDrop.DragOverEvent, (_, e) => Show(e));
        row.AddHandler(DragDrop.DragLeaveEvent, (_, _) => row.BorderBrush = Brushes.Transparent);
        row.AddHandler(DragDrop.DropEvent, async (_, e) =>
        {
            bool ok = Show(e); row.BorderBrush = Brushes.Transparent;
            if (ok) await UseCamScript(oid, DraggedScripts(e)[0]);
        });
    }

    // =================================================================== bake / play
    async Task DoBake()
    {
        if (_bakeWaiting || _progMode) return;
        _bakeWaiting = true;
        foreach (var s in Sets) { s._bakeBtn.IsEnabled = false; s._bakeBtn.Content = "Baking…"; }
        var progress = new Avalonia.Threading.DispatcherTimer(TimeSpan.FromMilliseconds(300), Avalonia.Threading.DispatcherPriority.Background, (_, _) =>
        {
            var (done, total) = S.BakeProgress;
            foreach (var s in Sets) s._bakeHint.Text = total > 0 ? $"Baking… span {done}/{total}" : "Baking…";
        });
        progress.Start();
        try
        {
            var spacing = Settings.Num(Settings.Load(), "spacing", 0.05);
            var r = await Bake(spacing);
            if (!B(r["ok"]) && Str(r["error"]) is { Length: > 0 } e) _statusLine.Text = e;
            else _statusLine.Text = "";
        }
        finally
        {
            progress.Stop();
            _bakeWaiting = false;
            _sceneDirty = true;
            await PollStatus();
        }
    }

    int _repeatVer = -1;
    /// <summary>A file opened with its own Repeat / Delay: show them (once per file, so typing isn't overwritten).</summary>
    void SyncRepeat(JsonObject r)
    {
        if (Copy || r == null || !(D(r["version"]) is double v) || (int)v == _repeatVer) return;
        _repeatVer = (int)v;
        _repeat.Text = ((int)(D(r["loops"]))).ToString(CultureInfo.InvariantCulture);
        _delay.Text = (D(r["delay"])).ToString("0.###", CultureInfo.InvariantCulture);
    }

    /// <summary>Repeat / Delay typed in: kept for the next save.</summary>
    void RepeatEdited() { int n = Loops(); double d = Math.Max(0, Delay()); _ = Locked(s => { s.PlayLoops = n; s.PlayDelay = d; }); }

    int Loops() => int.TryParse(_repeat.Text, out var n) ? n : 0;
    double Delay() => double.TryParse(_delay.Text, NumberStyles.Float, CultureInfo.InvariantCulture, out var d) ? d : 0;

    async Task Simulate()
    {
        if (_progMode) { await RunProgram(false); return; }
        var r = await Call("/api/simulate", new JsonObject { ["loops"] = Loops(), ["delay"] = Delay(), ["preview"] = Preview });
        if (!B(r["ok"])) _statusLine.Text = "Simulate needs a baked path (Bake first).";
        await PollStatus();
    }

    async Task Upload(bool preview)
    {
        if (_progMode) { await RunProgram(true); return; }
        var r = await Call("/api/real/upload", new JsonObject { ["loops"] = Loops(), ["delay"] = Delay(), ["preview"] = preview });
        if (!B(r["ok"])) _statusLine.Text = Str(r["error"]) ?? "upload not started";
        await PollStatus();
    }

    async Task ExportSpeed()
    {
        var doc = _spd.Export();
        var r = await Call("/api/speed_export", doc);
        var ov = r["doc"]?["overspeed"];
        _statusLine.Text = B(r["ok"]) ? $"Speed export written: {Str(r["path"])} ({D(ov?["rows"]):0} overspeed hops in bake_overspeed.csv, {D(r["gimbals"]):0} gimbal tracks)" : Str(r["error"]) ?? "";
    }

    // =================================================================== files
    static readonly FilePickerFileType ArcsType = new("Arcs path") { Patterns = new[] { "*.arcspath", "*.json" } };

    async Task FileNew()
    {
        var r = await Call("/api/file/new", new JsonObject());
        if (B(r["needs_confirm"]) && await Dialogs.Dialogs.Confirm(this, "Start a new file?", "This clears waypoints, objects, and camera components in the simulator."))
            await Call("/api/file/new", new JsonObject { ["force"] = true });
        _sceneDirty = true; await PollStatus();
    }

    async Task FileOpen()
    {
        var start = await StorageProvider.TryGetFolderFromPathAsync(AppPaths.EnsureDir(AppPaths.PathsDir));
        var files = await StorageProvider.OpenFilePickerAsync(new FilePickerOpenOptions { Title = "Open", AllowMultiple = false, FileTypeFilter = new[] { ArcsType }, SuggestedStartLocation = start });
        var path = files.FirstOrDefault()?.TryGetLocalPath();
        if (path == null) return;
        var r = await Locked(s => { try { return s.LoadFromPath(path); } catch (Exception e) { return new JsonObject { ["ok"] = false, ["error"] = e.Message }; } });
        if (!B(r["ok"])) await Dialogs.Dialogs.Info(this, "Open", Str(r["error"]) ?? "Could not open the file.");
        _sceneDirty = true; await PollStatus();
    }

    async Task FileSave(bool saveAs)
    {
        await CommitPrograms();
        string path = null; string title = null;
        await Locked(s => { path = Str(s.Session["path"]); title = Str(s.Session["title"]); });
        if (saveAs || path == null)
        {
            var start = await StorageProvider.TryGetFolderFromPathAsync(AppPaths.EnsureDir(AppPaths.PathsDir));
            var f = await StorageProvider.SaveFilePickerAsync(new FilePickerSaveOptions
            {
                Title = "Save as", SuggestedFileName = (title ?? "path") + ".arcspath", DefaultExtension = "arcspath", FileTypeChoices = new[] { ArcsType }, SuggestedStartLocation = start,
            });
            path = f?.TryGetLocalPath();
            if (path == null) return;
        }
        var r = await Locked(s => { try { return s.WriteSaveFile(path, null, null, false); } catch (Exception e) { return new JsonObject { ["ok"] = false, ["error"] = e.Message }; } });
        _statusLine.Text = B(r["ok"]) ? "Saved " + System.IO.Path.GetFileName(path) : Str(r["error"]) ?? "Save failed";
        await PollStatus();
    }

    async Task FileExport()
    {
        await CommitPrograms();
        var r = await Call("/api/file/export", new JsonObject());
        if (!B(r["ok"])) { await Dialogs.Dialogs.Info(this, "Export", Str(r["error"]) ?? "Export failed"); return; }
        var f = await StorageProvider.SaveFilePickerAsync(new FilePickerSaveOptions
        {
            Title = "Export", SuggestedFileName = System.IO.Path.GetFileName(Str(r["path"]) ?? "export.json"), DefaultExtension = "json",
            FileTypeChoices = new[] { new FilePickerFileType("JSON") { Patterns = new[] { "*.json" } } },
        });
        var dest = f?.TryGetLocalPath();
        if (dest != null && Str(r["path"]) is string src && File.Exists(src)) File.Copy(src, dest, true);
        _statusLine.Text = dest != null ? "Exported " + System.IO.Path.GetFileName(dest) : "Export written: " + Str(r["path"]);
    }

    async Task OfferAutosave()
    {
        var s = await Get("/api/file/session");
        if (!B((s["autosave"] as JsonObject)?["offer"])) return;
        var a = (JsonObject)s["autosave"];
        if (await Dialogs.Dialogs.Confirm(this, "Load autosave?", B(a["never_saved"]) ? $"An autosave of \"{Str(a["title"])}\" was never saved by hand." : "An autosave is newer than the last manual save."))
        {
            await Call("/api/file/load_autosave");
            _sceneDirty = true; await PollStatus();
        }
    }
}
