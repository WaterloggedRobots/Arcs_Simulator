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
            (lin, rot, dt) => S.PadStep(lin, rot, dt),
            name => Dispatcher.UIThread.Post(() => _ = PadButton(name)),
            name => Dispatcher.UIThread.Post(() => _ = PadRelease(name)));
    }

    // HUD row (index.html #padWrap / #padInfo): which bot the controller moves, shown while one is connected
    ToggleSwitch _padSwitch; TextBlock _padInfo; Control _padRow; bool _padSync;

    Control BuildPadHud(Func<string, string, ToggleSwitch, string, Control> hudRow)
    {
        _padSwitch = new ToggleSwitch { Margin = new Thickness(4, 0) };
        ToolTip.SetTip(_padSwitch, "Which bot the game controller moves (Menu / Options on the controller)");
        _padSwitch.IsCheckedChanged += async (_, _) =>
        {
            if (_padSync) return;
            var r = await Call("/api/controller", new JsonObject { ["target"] = _padSwitch.IsChecked == true ? "real" : "sim" });
            if (!B(r["ok"])) PadSay(Str(r["error"]));
        };
        _padRow = hudRow("Controller", "Sim", _padSwitch, "Real");
        _padRow.IsVisible = false;
        _padInfo = new TextBlock { FontSize = 11, Foreground = Br("#9a9aa3"), IsVisible = false, MaxWidth = 230, TextWrapping = TextWrapping.Wrap };
        _padInfo.Classes.Add("noi18n");
        var timer = new DispatcherTimer(TimeSpan.FromMilliseconds(400), DispatcherPriority.Background, (_, _) => SyncPadHud());
        timer.Start();
        return new StackPanel { Spacing = 2, Children = { _padRow, _padInfo } };
    }

    string _padErr = ""; DateTime _padErrAt;
    void SyncPadHud()
    {
        JsonObject d = null;
        if (!TryLocked(s => d = s.PadStatus()) || d == null) return;
        var c = d["controller"] as JsonObject ?? new();
        bool on = B(c["connected"]), real = Str(d["target"]) == "real";
        _padRow.IsVisible = on; _padInfo.IsVisible = on;
        _padSync = true; _padSwitch.IsChecked = real; _padSync = false;
        var err = Str(d["error"]) ?? "";
        if (err != _padErr) { _padErr = err; _padErrAt = DateTime.UtcNow; }
        string line = on ? Str(c["name"]) + (string.IsNullOrEmpty(Str(c["type"])) ? "" : " · " + Str(c["type"])) : "";
        bool warn = false;
        if (err != "" && (DateTime.UtcNow - _padErrAt).TotalSeconds < 4) { line = err; warn = true; }
        else if (B(d["ik_fail"])) { line = I18n.T("No IK solution there: move back"); warn = true; }
        _padInfo.Text = line;
        _padInfo.Foreground = Br(warn ? "#e39a3c" : "#9a9aa3");
    }

    void PadSay(string text) => SetNote("Controller: " + text);
    string PadTarget { get { lock (S.Lock) return S.PadTarget; } }

    async Task PadButton(string name)
    {
        var st = _status ?? new JsonObject();
        var sim = st["sim"] as JsonObject ?? new(); var real = st["real"] as JsonObject ?? new();
        bool locked = B(sim["active"]) || B(real["active"]);
        switch (name)
        {
            case "START":   // Sim / Real
            {
                var r = await Call("/api/controller", new JsonObject { ["target"] = "toggle" });
                PadSay(B(r["ok"]) ? "sticks drive the " + (Str(r["target"]) == "real" ? "real arm" : "Sim Arm Cursor") : Str(r["error"]));
                await PollStatus();
                return;
            }
            case "BACK":    // hold: real arm to the sim pose
            {
                if (!B(real["connected"])) { PadSay("Robot not connected"); return; }
                await Call("/api/move_hold", new JsonObject { ["mode"] = "fk" });
                _padHolds[name] = "to_sim";
                PadSay("moving the real arm to the sim pose (hold View)");
                return;
            }
            case "A":
            {
                var src = PadTarget == "real" ? "real" : "sim";
                if (locked) { PadSay("stop Simulate / the run before adding"); return; }
                await AddWaypoint(src);
                return;
            }
            case "B":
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
            case "X":
                if (locked) { PadSay("Bake isn't available now"); return; }
                await DoBake();
                return;
            case "Y":
                if (PadTarget != "real")
                {
                    if (B(sim["active"])) { await Call("/api/sim/pause"); await PollStatus(); return; }
                    await Simulate();
                    return;
                }
                // Real: Upload -> (hold) Move to the start -> Run; Stop while running
                if (B(real["active"])) { await Call("/api/real/stop"); await PollStatus(); return; }
                if (B(real["uploading"])) { PadSay("uploading…"); return; }
                if (!B(real["uploaded"])) { await Upload(false); PadSay("uploading… (Y again once it's on the controller)"); return; }
                if (!B(real["at_start"]))
                {
                    await Call("/api/move_hold", new JsonObject { ["path_start"] = true, ["mode"] = "fk" });
                    _padHolds[name] = "to_start";
                    PadSay("moving to the start pose (hold Y)");
                    return;
                }
                var rr = await Call("/api/real/start");
                if (!B(rr["ok"])) PadSay(Str(rr["error"]) ?? "Run isn't available now");
                await PollStatus();
                return;
            case "DPAD_LEFT":
            case "DPAD_RIGHT":
            {
                double step = _tl.MarkStep, t = Math.Max(0, Math.Round(_tl.Playhead / step) * step + (name == "DPAD_LEFT" ? -step : step));
                _tl.Playhead = t; _tl.InvalidateVisual(); UpdateReadout();
                await Call("/api/playhead", new JsonObject { ["t"] = t });
                return;
            }
            case "DPAD_UP":
            case "DPAD_DOWN":
                _tl.ZoomAt(_tl.TimeToX(_tl.Playhead), name == "DPAD_UP" ? 1.25 : 0.8);
                UpdateReadout();
                return;
        }
    }

    async Task PadRelease(string name)
    {
        if (_padHolds.Remove(name)) await Call("/api/move_release");
    }
}
