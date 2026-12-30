using System.Text.Json.Nodes;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Layout;
using Avalonia.Media;
using Avalonia.Threading;
using static ArcsSim.Desktop.Backend;

namespace ArcsSim.Desktop;

/// <summary>Game controller buttons (deck_webui._on_sandbox_button and the page's pad events); the sticks jog
/// through Sim.PadStep on the reader's thread.</summary>
public partial class MainWindow
{
    readonly Dictionary<string, string> _padHolds = new();

    void StartGamepad()
    {
        Gamepad.Start(
            name => { var id = Keymap.ActionForPad(name); if (id != null) Dispatcher.UIThread.Post(() => _ = ActionDown(id, "pad")); },
            name => { var id = Keymap.ActionForPad(name); if (id != null) Dispatcher.UIThread.Post(() => _ = ActionUp(id)); },
            name => Keymap.ActionForPad(name) is "playhead_back" or "playhead_fwd" or "zoom_in" or "zoom_out");
        StartJogLoop();
    }

    // HUD row (index.html #padWrap / #padInfo): which bot the jog keys and the controller move (always shown: the keyboard jogs too)
    ToggleSwitch _padSwitch; Control _padRow; bool _padSync;

    Control BuildPadHud(Func<string, string, ToggleSwitch, string, Control> hudRow)
    {
        _padSwitch = new ToggleSwitch { Margin = new Thickness(4, 0), Classes = { "simreal" } };
        ToolTip.SetTip(_padSwitch, "Jogged arm");
        _padSwitch.IsCheckedChanged += async (_, _) =>
        {
            if (_padSync) return;
            var r = await Call("/api/controller", new JsonObject { ["target"] = _padSwitch.IsChecked == true ? "real" : "sim" });
            if (!B(r["ok"])) PadSay(Str(r["error"]));
        };
        _padRow = hudRow("Jog Mode:", "Sim", _padSwitch, "Real");
        var timer = new DispatcherTimer(TimeSpan.FromMilliseconds(400), DispatcherPriority.Background, (_, _) => SyncPadHud());
        timer.Start();
        return _padRow;
    }

    JsonObject _padDevice; string _padErr = ""; bool _padOn, _padIkFail;
    /// <summary>Controller connected / disconnected, its errors and "No IK solution" drop down as bubbles (Toast).</summary>
    void SyncPadHud()
    {
        JsonObject d = null;
        if (!TryLocked(s => d = s.PadStatus()) || d == null) return;
        var c = d["controller"] as JsonObject ?? new();
        bool on = B(c["connected"]), real = Str(d["target"]) == "real";
        _padSync = true; _padSwitch.IsChecked = real; _padSync = false;
        if (real != _pointReal && !_pointHeld) { _pointReal = real; ShowPointButtons(); }
        if (Copy) { ShowDevices(); return; }
        _padDevice = c; ShowDevices();
        if (on != _padOn)
        {
            _padOn = on;
            Toast(on ? I18n.T("Controller connected:") + " " + Str(c["name"]) + (string.IsNullOrEmpty(Str(c["type"])) ? "" : " · " + Str(c["type"])) : I18n.T("Controller disconnected"));
        }
        var err = Str(d["error"]) ?? "";
        if (err != _padErr) { _padErr = err; if (err != "") Toast(err, true); }
        bool ik = B(d["ik_fail"]);
        if (ik != _padIkFail) { _padIkFail = ik; if (ik) Toast(I18n.T("No IK solution there: move back"), true); }
    }

    void PadSay(string text) => SetNote(text);
    string PadTarget { get { lock (S.Lock) return S.PadTarget; } }

    /// <summary>Hold actions waiting for their release (id -> what the release undoes).</summary>
    readonly Dictionary<string, string> _actHolds = new();

    /// <summary>Run a Keymap action (from a key combo or a controller button). Jog actions are read by the jog loop.</summary>
    async Task ActionDown(string id, string from)
    {
        if (id.StartsWith("jog_") && id != "jog_target") return;
        if (id == "voice_talk") { await VoiceTalk(true); return; }
        var st = _status ?? new JsonObject();
        var sim = st["sim"] as JsonObject ?? new(); var real = st["real"] as JsonObject ?? new();
        bool locked = B(sim["active"]) || B(real["active"]);
        switch (id)
        {
            case "jog_target":   // Sim / Real
            {
                var r = await Call("/api/controller", new JsonObject { ["target"] = "toggle" });
                PadSay(B(r["ok"]) ? "jog moves the " + (Str(r["target"]) == "real" ? "real arm" : "Sim Arm Cursor") : Str(r["error"]));
                await PollStatus();
                return;
            }
            case "speed_override": SpeedOverride(true); return;
            case "real_to_sim":    // hold: real arm to the sim pose
            {
                if (_actHolds.ContainsKey(id)) return;
                if (!B(real["connected"])) { PadSay("Robot not connected"); return; }
                _actHolds[id] = "to_sim";
                await Call("/api/move_hold", new JsonObject { ["mode"] = "fk" });
                PadSay("moving the real arm to the sim pose (hold)");
                return;
            }
            case "add_wp":
            case "add_wp_sim":
            case "add_wp_real":
            {
                var src = id == "add_wp_sim" ? "sim" : id == "add_wp_real" ? "real" : PadTarget == "real" ? "real" : "sim";
                if (locked) { PadSay("stop Simulate / the run before adding"); return; }
                await AddWaypoint(src);
                return;
            }
            case "del_wp":
            {
                if (locked) { PadSay("stop Simulate / the run before deleting"); return; }
                var kfs = (st["keyframes"] as JsonArray ?? new()).OfType<JsonObject>().ToList();
                var idx = _tl.SelectedKeys.Count > 0 ? _tl.SelectedKeys.ToList()
                    : kfs.Where(k => Math.Abs(D(k["t"]) - _tl.Playhead) < 0.02).Select(k => (int)D(k["index"])).Take(1).ToList();
                if (idx.Count == 0) { PadSay("select a waypoint, or put the playhead on one, to delete it"); return; }
                await Call("/api/delete_keyframes", new JsonObject { ["indices"] = new JsonArray(idx.Select(i => (JsonNode)i).ToArray()) });
                _sceneDirty = true; await PollStatus();
                return;
            }
            case "delete": await DeleteSelection(); return;
            case "bake":
                if (locked) { PadSay("Bake isn't available now"); return; }
                await DoBake();
                return;
            case "simulate":
                if (B(sim["active"])) await Call("/api/sim/pause"); else await Simulate();
                return;
            case "run_cycle":
                if (_progMode)
                {
                    if (!_progRunning && _playReal && !_progAtStart)
                    {
                        if (_actHolds.ContainsKey(id)) return;
                        _actHolds[id] = "to_start";
                        await CommitPrograms();
                        var ms = await Call("/api/program", new JsonObject { ["act"] = "to_start" });
                        if (B(ms["ok"])) PadSay("moving to the start pose (hold)");
                        if (!_actHolds.ContainsKey(id)) await Call("/api/move_release");   // let go before it was sent
                        return;
                    }
                    if (!_progRunning) await RunProgram(_playReal);
                    else if (B(((st["program"] as JsonObject)?["run"] as JsonObject)?["real"])) await Call("/api/program", new JsonObject { ["act"] = "stop" });
                    else await Call("/api/sim/pause");
                    await PollStatus(); return;
                }
                if (!_playReal)
                {
                    if (B(sim["active"])) { await Call("/api/sim/pause"); await PollStatus(); return; }
                    await Simulate();
                    return;
                }
                // Real: Upload -> (hold) Move to the start -> Run; Stop while running
                if (B(real["active"])) { await Call("/api/real/stop"); await PollStatus(); return; }
                if (B(real["uploading"])) { PadSay("uploading…"); return; }
                if (!B(real["uploaded"])) { await Upload(Preview); PadSay("uploading… (press again once it's on the controller)"); return; }
                if (!B(real["at_start"]))
                {
                    if (_actHolds.ContainsKey(id)) return;
                    _actHolds[id] = "to_start";
                    await Call("/api/move_hold", new JsonObject { ["path_start"] = true, ["mode"] = "fk" });
                    PadSay("moving to the start pose (hold)");
                    return;
                }
                var rr = await Call("/api/real/start");
                if (!B(rr["ok"])) PadSay(Str(rr["error"]) ?? "Run isn't available now");
                await PollStatus();
                return;
            case "playhead_back":
            case "playhead_fwd":
            {
                double step = _tl.MarkStep, t = Math.Max(0, Math.Round(_tl.Playhead / step) * step + (id == "playhead_back" ? -step : step));
                _tl.Playhead = t; _tl.InvalidateVisual(); UpdateReadout();
                await Call("/api/playhead", new JsonObject { ["t"] = t });
                return;
            }
            case "zoom_in":
            case "zoom_out":
                _tl.ZoomAt(_tl.TimeToX(_tl.Playhead), id == "zoom_in" ? 1.25 : 0.8);
                UpdateReadout();
                return;
            case "view_front": _view.Camera.SetView("front"); _view.RequestNextFrameRendering(); return;
        }
    }

    async Task ActionUp(string id)
    {
        if (id == "speed_override") { SpeedOverride(false); return; }
        if (id == "voice_talk") { await VoiceTalk(false); return; }
        if (_actHolds.Remove(id)) await Call("/api/move_release");
    }
}
