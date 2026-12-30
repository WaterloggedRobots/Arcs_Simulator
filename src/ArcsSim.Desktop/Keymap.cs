using System.Text.Json.Nodes;
using Avalonia.Input;

namespace ArcsSim.Desktop;

/// <summary>
/// Preferences › Keymapping: every action that a key combo (Keyboard) or a controller button (Controller) can run.
/// Bindings are stored as overrides in settings.json "keymap": { "keyboard": { id: "Ctrl + S" }, "pad": { id: "A" } };
/// "" unbinds. A keyboard binding is one or more keys pressed together, written "{key 1} + {key 2}" with the
/// modifiers first (Ctrl, Shift, Alt, Win). Copy / Cut / Paste / Undo / Redo Open / Save / Save as and Fullscreen stay fixed (Ctrl+C / X / V / Z / Y, Ctrl+O / S / Shift+S, F11).
/// </summary>
public static class Keymap
{
    /// <summary>One bindable action. Hold: runs while held (released when any of its keys goes up).
    /// Pad: may be put on a controller button. Keys: may be put on keys.</summary>
    public sealed record Act(string Id, string Label, string Group, bool Hold, string Key, string Pad, bool Keys = true, bool PadOk = true);

    public const string Jog = "Arm jog";
    public static readonly Act[] Actions =
    {
        new("jog_x+", "Move +X", Jog, true, "Y", null),
        new("jog_x-", "Move −X", Jog, true, "H", null),
        new("jog_y+", "Move +Y", Jog, true, "G", null),
        new("jog_y-", "Move −Y", Jog, true, "J", null),
        new("jog_z+", "Move +Z", Jog, true, "T", "LB"),
        new("jog_z-", "Move −Z", Jog, true, "U", "LT"),
        new("jog_roll+", "Roll + (about X)", Jog, true, "I", "RT"),
        new("jog_roll-", "Roll − (about X)", Jog, true, "P", "RB"),
        new("jog_pitch+", "Pitch + (about Y)", Jog, true, "L", null),
        new("jog_pitch-", "Pitch − (about Y)", Jog, true, "O", null),
        new("jog_yaw+", "Yaw + (about Z)", Jog, true, "OemSemicolon", null),
        new("jog_yaw-", "Yaw − (about Z)", Jog, true, "K", null),
        new("jog_safety", "Jog safety button (hold to jog)", Jog, true, "M", "LS"),
        new("jog_target", "Switch Sim / Real bot", Jog, false, "Tab", "START"),
        new("speed_override", "Speed override (hold)", Jog, true, "", ""),

        new("add_wp", "Add waypoint from the bot being jogged", "Path", false, "", "A"),
        new("add_wp_sim", "Add waypoint from the Sim Arm Cursor", "Path", false, "R", null),
        new("add_wp_real", "Add waypoint on real robot", "Path", false, "E", null),
        new("del_wp", "Delete the selected waypoint(s), else the one on the playhead", "Path", false, "", "B"),
        new("delete", "Delete selection", "Path", false, "Delete", null),
        new("bake", "Bake", "Path", false, "Ctrl + B", "X"),
        new("simulate", "Simulate / Pause", "Path", false, "Space", null),
        new("run_cycle", "Simulate / Pause (Real: Upload, hold to move to the start, Run / Stop)", "Path", true, "", "Y"),
        new("real_to_sim", "Move the real arm to the sim pose (hold)", "Path", true, "", "BACK"),

        new("playhead_back", "Playhead back one mark", "Timeline", false, "", "DPAD_LEFT"),
        new("playhead_fwd", "Playhead on one mark", "Timeline", false, "", "DPAD_RIGHT"),
        new("zoom_in", "Zoom the timeline in", "Timeline", false, "", "DPAD_UP"),
        new("zoom_out", "Zoom the timeline out", "Timeline", false, "", "DPAD_DOWN"),

        new("view_front", "3D view: front", "View", false, "F", null),

        new("voice_talk", "Voice Control: talk (hold)", "Voice", true, "", ""),
    };
    public static readonly Dictionary<string, Act> ById = Actions.ToDictionary(a => a.Id);

    /// <summary>Controller buttons that can take an action (the sticks stay on X / Y and yaw / pitch).</summary>
    public static readonly string[] PadButtons = { "A", "B", "X", "Y", "LB", "RB", "LT", "RT", "BACK", "START", "DPAD_UP", "DPAD_DOWN", "DPAD_LEFT", "DPAD_RIGHT", "LS", "RS" };

    // ---------------------------------------------------------------- current bindings
    static volatile Dictionary<string, string> _keys = new(), _pad = new();
    static volatile Dictionary<string, string> _padToAct = new();
    public static IReadOnlyDictionary<string, string> KeyBinds => _keys;
    public static IReadOnlyDictionary<string, string> PadBinds => _pad;
    public static int SpeedOverridePct = 25;

    /// <summary>Bindings from settings.json (defaults where not overridden).</summary>
    public static void Load(JsonObject settings)
    {
        var km = settings?["keymap"] as JsonObject;
        var kb = km?["keyboard"] as JsonObject; var pd = km?["pad"] as JsonObject;
        var keys = new Dictionary<string, string>(); var pad = new Dictionary<string, string>();
        foreach (var a in Actions)
        {
            if (a.Keys) keys[a.Id] = Norm(kb?[a.Id] is JsonNode k ? k.ToString() : a.Key ?? "");
            if (a.PadOk) pad[a.Id] = pd?[a.Id] is JsonNode p ? p.ToString() : a.Pad ?? "";
        }
        // the rotations have changed places on their keys and buttons: where the user has put something else on one, that stays the only action on it
        foreach (var id in new[] { "jog_roll+", "jog_roll-", "jog_pitch+", "jog_pitch-", "jog_yaw+", "jog_yaw-" })
        {
            if (kb != null && kb[id] == null && kb.Any(x => x.Key != id && Norm(x.Value?.ToString()) == keys[id])) keys[id] = "";
            if (pd != null && pd[id] == null && pd.Any(x => x.Key != id && x.Value?.ToString() == pad[id])) pad[id] = "";
        }
        // LS came later as the controller's safety button: where the user has put something else on it, RS, else both share LS
        if (pd?["jog_safety"] == null && pad.Any(x => x.Key != "jog_safety" && x.Value == pad["jog_safety"]))
            pad["jog_safety"] = pad.ContainsValue("RS") ? "LS" : "RS";
        _keys = keys; _pad = pad;
        _padToAct = pad.Where(x => x.Value != "" && x.Key != "jog_safety").GroupBy(x => x.Value).ToDictionary(g => g.Key, g => g.First().Key);
        SpeedOverridePct = (int)Math.Clamp(Settings.Num(settings ?? new JsonObject(), "speed_override_pct", 25), 1, 100);
    }

    /// <summary>The overrides to store for these bindings (only what differs from the defaults).</summary>
    public static JsonObject ToSettings(IDictionary<string, string> keys, IDictionary<string, string> pad)
    {
        var kb = new JsonObject(); var pd = new JsonObject();
        foreach (var a in Actions)
        {
            if (a.Keys && keys.TryGetValue(a.Id, out var k) && Norm(k) != Norm(a.Key ?? "")) kb[a.Id] = Norm(k);
            if (a.PadOk && pad.TryGetValue(a.Id, out var p) && p != (a.Pad ?? "")) pd[a.Id] = p;
        }
        return new JsonObject { ["keyboard"] = kb, ["pad"] = pd };
    }

    public static string ActionForPad(string button) => _padToAct.GetValueOrDefault(button);

    // ---------------------------------------------------------------- key combos
    static readonly string[] ModOrder = { "Ctrl", "Shift", "Alt", "Win" };

    /// <summary>A key as stored in a combo: the modifiers by side-less name, everything else by its Key name.</summary>
    public static string KeyName(Key k) => k switch
    {
        Key.LeftCtrl or Key.RightCtrl => "Ctrl",
        Key.LeftShift or Key.RightShift => "Shift",
        Key.LeftAlt or Key.RightAlt => "Alt",
        Key.LWin or Key.RWin => "Win",
        _ => k.ToString(),
    };

    public static bool IsModifier(string k) => ModOrder.Contains(k);

    /// <summary>Combo text from a set of key names: modifiers first, then the rest in the order pressed.</summary>
    public static string Combo(IEnumerable<string> keys)
    {
        var list = keys.Distinct().ToList();
        return string.Join(" + ", ModOrder.Where(list.Contains).Concat(list.Where(k => !IsModifier(k))));
    }

    public static string[] Parts(string combo) => string.IsNullOrWhiteSpace(combo) ? Array.Empty<string>()
        : combo.Split('+', StringSplitOptions.TrimEntries | StringSplitOptions.RemoveEmptyEntries).Select(p => p == "" ? "+" : p).ToArray();

    public static string Norm(string combo) => Combo(Parts(combo));

    /// <summary>How a combo reads in the list ("Ctrl + Shift + S", ";" for OemSemicolon, "1" for D1).</summary>
    public static string Display(string combo) => string.IsNullOrWhiteSpace(combo) ? "" : string.Join(" + ", Parts(combo).Select(Pretty));

    static string Pretty(string k) => k switch
    {
        "OemSemicolon" => ";", "OemComma" => ",", "OemPeriod" => ".", "OemQuestion" => "/", "OemQuotes" => "'",
        "OemOpenBrackets" => "[", "OemCloseBrackets" => "]", "OemPipe" => "\\", "OemMinus" => "-", "OemPlus" => "=", "OemTilde" => "`",
        "Back" => "Backspace", "Return" => "Enter", "Next" => "Page Down", "Prior" => "Page Up", "Escape" => "Esc",
        "Up" => "↑", "Down" => "↓", "Left" => "←", "Right" => "→",
        _ when k.Length == 2 && k[0] == 'D' && char.IsDigit(k[1]) => k[1..],
        _ when k.StartsWith("NumPad") => "Num " + k[6..],
        _ => k,
    };

    /// <summary>Button names as an Xbox controller prints them.</summary>
    public static string PadLabel(string b) => b switch
    {
        "BACK" => "View", "START" => "Menu", "DPAD_UP" => "D-pad up", "DPAD_DOWN" => "D-pad down", "DPAD_LEFT" => "D-pad left", "DPAD_RIGHT" => "D-pad right",
        "LS" => "Left stick (press)", "RS" => "Right stick (press)", _ => b,
    };
}
