using System.Text.Json.Nodes;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Input;
using Avalonia.Interactivity;
using Avalonia.Layout;
using Avalonia.Media;
using Avalonia.Threading;
using static ArcsSim.Desktop.Backend;

namespace ArcsSim.Desktop;

/// <summary>
/// Keyboard side of Preferences › Keymapping: key combos run Keymap actions, the 12 arm jog keys and the
/// controller's sticks / jog buttons, each only while that device's own safety button is held, drive Sim.PadStep from one jog loop (100 Hz), and the speed override
/// holds the teach pendant's speed % at its setting (the Move to Pose slider turns red) until it is let go.
/// Ctrl+C / X / V / Z / Y, Ctrl+O / S / Shift+S, F11, Backspace and Escape stay fixed (OnKey).
/// </summary>
public partial class MainWindow
{
    public static MainWindow Instance { get; private set; }

    readonly List<string> _held = new();            // key names held, in press order
    readonly HashSet<string> _keyHolds = new();     // hold actions a key combo started
    volatile double[] _keyJog = new double[6];
    volatile float _lastFraction = 1;   // the pendant's % last seen, for the sim jog while disconnected
    Border _keyOverlay;

    /// <summary>True while Preferences records a new key bind: the window then leaves keys alone.</summary>
    public static bool Capturing;

    static readonly Dictionary<string, (int axis, int sign)> JogAxes = new()
    {
        ["jog_x+"] = (0, 1), ["jog_x-"] = (0, -1), ["jog_y+"] = (1, 1), ["jog_y-"] = (1, -1), ["jog_z+"] = (2, 1), ["jog_z-"] = (2, -1),
        ["jog_roll+"] = (3, 1), ["jog_roll-"] = (3, -1), ["jog_pitch+"] = (4, 1), ["jog_pitch-"] = (4, -1), ["jog_yaw+"] = (5, 1), ["jog_yaw-"] = (5, -1),
    };

    Control WithKeyOverlay(Control layout)
    {
        _keyOverlay = KeyOverlay();
        Activated += (_, _) => MoveToasts(_overlayHost);
        return _overlayHost = new Panel { Children = { layout, ToastLayer(), _keyOverlay } };
    }

    /// <summary>The dark "Press New Key Bind Button(s)" cover (main window and Preferences, while a bind is recorded).</summary>
    public static Border KeyOverlay() => new()
    {
        Background = new SolidColorBrush(Color.Parse("#c0000000")), IsVisible = false, ZIndex = 1000,
        Child = new TextBlock { Text = "Press New Key Bind Button(s)", Foreground = Brushes.White, FontSize = 26, FontWeight = FontWeight.SemiBold, HorizontalAlignment = HorizontalAlignment.Center, VerticalAlignment = VerticalAlignment.Center },
    };

    public void ShowKeyOverlay(bool on)
    {
        if (_keyOverlay != null) _keyOverlay.IsVisible = on;
        if (on) ReleaseAllKeys();
    }

    void WireKeymap()
    {
        Instance = this;
        AddHandler(KeyDownEvent, OnKeymapDown, RoutingStrategies.Tunnel);
        AddHandler(KeyUpEvent, OnKeymapUp, RoutingStrategies.Tunnel, handledEventsToo: true);
        Deactivated += (_, _) => ReleaseAllKeys();
    }

    bool Typing => FrontWindow.FocusManager?.GetFocusedElement() is TextBox || _menuBar?.IsOpen == true;

    static string Bind(string id) => Keymap.KeyBinds.GetValueOrDefault(id) ?? "";

    /// <summary>All of the action's keys are held, and no modifier beyond them (the safety and override keys may be).</summary>
    bool Held(string id)
    {
        var parts = Keymap.Parts(Bind(id));
        if (parts.Length == 0 || !parts.All(_held.Contains)) return false;
        var allowed = new HashSet<string>(parts);
        if (id.StartsWith("jog_") || id == "speed_override")
            foreach (var extra in new[] { "jog_safety", "speed_override" }) allowed.UnionWith(Keymap.Parts(Bind(extra)));
        return !_held.Any(k => Keymap.IsModifier(k) && !allowed.Contains(k));
    }

    // Each device jogs only while its own safety button is held (or freely, when the user has taken its button away): the keyboard's
    // says nothing about the controller's, nor the other way round. A new device needs a button and a check of its own here. Only one
    // has the arm at a time: Server.JogLock.
    static bool KeySafetySet => Bind("jog_safety") != "";
    static bool PadSafetySet => !string.IsNullOrEmpty(Keymap.PadBinds.GetValueOrDefault("jog_safety"));
    /// <summary>The keyboard's safety key is held.</summary>
    bool KeyControlArmed => !Typing && Held("jog_safety");
    /// <summary>The controller / the phone is moving the arm – set by the jog loop.</summary>
    volatile bool _padJogging, _phoneJogging;
    string _jogShown;   // the jog loop's last word to the window
    static bool PadSafetyHeld => PadSafetySet && Gamepad.Held.Contains(Keymap.PadBinds["jog_safety"]);

    void UpdateKeyJog()
    {
        var v = new double[6];
        if (!Typing && (!KeySafetySet || Held("jog_safety")))
            foreach (var (id, (axis, sign)) in JogAxes)
                if (Held(id)) v[axis] += sign;
        _keyJog = Server.JogLock.Take("keyboard", KeySafetySet ? KeyControlArmed : v.Any(x => x != 0)) ? v : new double[6];
        SyncMoveBtn();
    }

    void OnKeymapDown(object sender, KeyEventArgs e)
    {
        if (Capturing) return;
        if (_dock.Dragging && e.Key == Key.Escape) { _dock.CancelDrag(); e.Handled = true; return; }
        var k = Keymap.KeyName(e.Key);
        if (k == "None") return;
        bool fresh = !_held.Contains(k);
        if (fresh) _held.Add(k);
        if (VoiceKey(e, fresh)) { e.Handled = true; return; }
        if (k != "Alt" && _held.Contains("Alt")) _altWheel = true;   // Alt used with another key (the jog safety key): its release must not open the menu bar
        UpdateKeyJog();
        if (Typing) return;
        bool jogging = _keyJog.Any(x => x != 0);
        if (!fresh) { if (jogging || _keyHolds.Count > 0 || Keymap.Actions.Any(a => Bind(a.Id) != "" && Keymap.Parts(Bind(a.Id)).Contains(k) && Held(a.Id))) e.Handled = true; return; }   // key repeat

        var combo = Keymap.Combo(_held);
        var hits = Keymap.Actions.Where(a => !a.Hold && Bind(a.Id) != "" && Bind(a.Id) == combo).ToList();
        foreach (var a in hits) _ = ActionDown(a.Id, "key");
        foreach (var a in Keymap.Actions.Where(a => a.Hold && !JogAxes.ContainsKey(a.Id) && a.Id != "jog_safety"))
            if (!_keyHolds.Contains(a.Id) && Held(a.Id)) { _keyHolds.Add(a.Id); hits.Add(a); _ = ActionDown(a.Id, "key"); }
        if (hits.Count > 0 || jogging) e.Handled = true;
    }

    void OnKeymapUp(object sender, KeyEventArgs e)
    {
        var k = Keymap.KeyName(e.Key);
        _held.Remove(k);
        foreach (var id in _keyHolds.Where(id => !Held(id)).ToList()) { _keyHolds.Remove(id); _ = ActionUp(id); }
        UpdateKeyJog();
    }

    void ReleaseAllKeys()
    {
        _held.Clear();
        foreach (var id in _keyHolds.ToList()) { _keyHolds.Remove(id); _ = ActionUp(id); }
        _keyJog = new double[6]; Server.JogLock.Take("keyboard", false);
        SyncMoveBtn();
    }

    /// <summary>One loop for every jog source (keys, sticks, controller buttons bound to jog actions, the phone's joysticks): Sim.PadStep
    /// every 10 ms while any is held, and once with nulls when all are let go.</summary>
    void StartJogLoop()
    {
        new System.Threading.Thread(() =>
        {
            if (OperatingSystem.IsWindows()) try { TimeBeginPeriod(1); } catch { }   // 1 ms sleeps for the steady 100 Hz
            var sw = System.Diagnostics.Stopwatch.StartNew();
            double last = 0, next = 0; bool moving = false;
            while (true)
            {
                double now = sw.Elapsed.TotalSeconds, dt = Math.Min(0.1, now - last);
                last = now;
                try
                {
                    var v = new double[6];
                    bool safety = PadSafetySet, may = !safety || PadSafetyHeld;
                    var k = _keyJog; var p = may ? (double[])Gamepad.Sticks.Clone() : new double[6];
                    bool pad = p.Any(x => x != 0);
                    if (may) foreach (var b in Gamepad.Held)
                        if (Keymap.ActionForPad(b) is string id && JogAxes.TryGetValue(id, out var ax)) { p[ax.axis] += ax.sign; pad = true; }
                    if (!Server.JogLock.Take("controller", safety ? may : pad)) { p = new double[6]; pad = false; }
                    var ph = Server.PhoneJog.Input(); bool phone = ph != null && ph.Any(x => x != 0);
                    for (int i = 0; i < 6; i++) v[i] = k[i] + p[i] + (ph?[i] ?? 0);
                    _padJogging = pad; _phoneJogging = phone;
                    var shown = $"{Server.JogLock.Owner} {pad} {phone} {Server.JogLock.Occupied("controller")} {Server.PhoneJog.Occupied}";
                    if (shown != _jogShown) { _jogShown = shown; Dispatcher.UIThread.Post(SyncMoveBtn); }
                    for (int i = 0; i < 6; i++) v[i] = Math.Clamp(v[i], -1, 1);
                    // full input = the Move to Pose speed: the pendant's % (kept while a jog forces 100%), or the held override
                    S.PadFraction = _override ? (float)(Keymap.SpeedOverridePct / 100.0) : (float)(S.Robot?.Fraction ?? _lastFraction);
                    if (v.Any(x => Math.Abs(x) > 0) || S.PadCoasting) { S.PadStep(v[..3], v[3..], dt); moving = true; }
                    else if (moving) { S.PadStep(null, null, 0); moving = false; }
                }
                catch (Exception e) { Log.Error("jog step", e); System.Threading.Thread.Sleep(500); }
                // 100 Hz on a steady clock: Sleep(30) ran at Windows' 15.6 ms timer steps, so the steps came unevenly against the 60 Hz redraw
                next += 0.01;
                if (sw.Elapsed.TotalSeconds - next > 0.05) next = sw.Elapsed.TotalSeconds;
                while (sw.Elapsed.TotalSeconds < next) { if (next - sw.Elapsed.TotalSeconds > 0.002) System.Threading.Thread.Sleep(1); else System.Threading.Thread.SpinWait(50); }
            }
        }) { IsBackground = true, Name = "jog" }.Start();
    }

    [System.Runtime.InteropServices.DllImport("winmm.dll", EntryPoint = "timeBeginPeriod")] static extern uint TimeBeginPeriod(uint ms);

    // ------------------------------------------------------------------ speed override (hold)
    double _overrideSaved;

    void SetSpeedColour(string colour)
    {
        var br = Br(colour);
        foreach (var k in new[] { "SliderTrackValueFill", "SliderTrackValueFillPointerOver", "SliderTrackValueFillPressed", "SliderThumbBackground", "SliderThumbBackgroundPointerOver", "SliderThumbBackgroundPressed" })
            _speedSlider.Resources[k] = br;
        _speedPct.Foreground = br;
    }

    /// <summary>Held: the pendant speed % (which also sets the jog speed) at Preferences › Robot Settings › Speed override; let go: back.</summary>
    void SpeedOverride(bool on)
    {
        if (on == _override || _speedSlider == null) return;
        _override = on;
        double pct = on ? Keymap.SpeedOverridePct : _overrideSaved;
        if (on) _overrideSaved = _speedSlider.Value;
        foreach (var s in Sets) { s._speedSend.Stop(); s.SetSpeedColour(on ? "#e04848" : "#3d7be0"); s.ShowSpeed(pct); }
        _speedEdited = DateTime.UtcNow;
        _ = Call("/api/speed_fraction", new JsonObject { ["percent"] = Math.Round(pct) });
    }
}
