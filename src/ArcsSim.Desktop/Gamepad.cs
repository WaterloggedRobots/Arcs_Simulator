using System.Text.Json.Nodes;
using ArcsSim.Runtime;
using Silk.NET.SDL;

namespace ArcsSim.Desktop;

/// <summary>
/// Game controller (gamepad.py): Xbox, PlayStation 4 / 5 and most other pads, by USB or wireless, read
/// through SDL2 (Silk.NET.SDL, which ships SDL2.dll). The sticks jog (left stick up +x, left +y; right stick
/// left +roll, up +pitch); every button runs the action Preferences > Keymapping > Controller puts on it
/// (Keymap, dispatched by MainWindow.Keys).
/// The first controller found is used; a new one is picked up when it is plugged in or turned on.
/// </summary>
public static unsafe class Gamepad
{
    public const string Mapping = "left stick up +x, left +y; right stick left +roll, up +pitch; buttons as set in Preferences > Keymapping > Controller";
    const double RepeatAfterS = 0.4, RepeatEveryS = 0.1, Deadzone = 0.12, TriggerOn = 0.5, LoopS = 0.03, ScanS = 1.0;

    /// <summary>Button labels per controller family, for Preferences.</summary>
    public static readonly Dictionary<string, Dictionary<string, string>> Labels = new()
    {
        ["xbox"] = new() { ["A"] = "A", ["B"] = "B", ["X"] = "X", ["Y"] = "Y", ["BACK"] = "View (⧉)", ["START"] = "Menu (☰)", ["L1"] = "LB", ["L2"] = "LT", ["R1"] = "RB", ["R2"] = "RT" },
        ["playstation"] = new() { ["A"] = "Cross", ["B"] = "Circle", ["X"] = "Square", ["Y"] = "Triangle", ["BACK"] = "Share / Create", ["START"] = "Options", ["L1"] = "L1", ["L2"] = "L2", ["R1"] = "R1", ["R2"] = "R2" },
        ["nintendo"] = new() { ["A"] = "B", ["B"] = "A", ["X"] = "Y", ["Y"] = "X", ["BACK"] = "−", ["START"] = "+", ["L1"] = "L", ["L2"] = "ZL", ["R1"] = "R", ["R2"] = "ZR" },
        ["other"] = new() { ["A"] = "A", ["B"] = "B", ["X"] = "X", ["Y"] = "Y", ["BACK"] = "Back", ["START"] = "Start", ["L1"] = "L1", ["L2"] = "L2", ["R1"] = "R1", ["R2"] = "R2" },
    };

    static System.Threading.Thread _thread;
    static Sdl _sdl;
    static GameController* _ctrl;
    static double _lastScan = -10;
    static string _seen = "";
    static readonly HashSet<string> _logged = new();

    static void SetDevice(bool connected, string name = "", string family = "", string type = "", string error = null)
    {
        lock (Sim.I.Lock)
        {
            var d = Sim.PadDevice;
            bool was = d["connected"] is JsonNode c && (bool)c;
            d["connected"] = connected; d["name"] = name; d["family"] = family; d["type"] = type;
            if (error != null) d["error"] = error;
            var lab = new JsonObject();
            foreach (var (k, v) in Labels.GetValueOrDefault(family, Labels["other"])) lab[k] = v;
            d["labels"] = lab;
            if (connected && !was) Log.Info($"controller: connected {name} [{type}]");
            if (!connected && was) Log.Info("controller: disconnected");
        }
    }

    /// <summary>(family, type) from the USB ids (or the name, for pads that report none).</summary>
    static (string family, string type) Identify(string name, ushort vid, ushort pid)
    {
        string fam = vid switch { 0x045E => "xbox", 0x054C => "playstation", 0x057E => "nintendo", _ => "" };
        var n = (name ?? "").ToLowerInvariant();
        if (fam == "")
            fam = n.Contains("xbox") || n.Contains("xinput") || n.Contains("x-box") ? "xbox"
                : n.Contains("ps4") || n.Contains("ps5") || n.Contains("dualshock") || n.Contains("dualsense") || n.Contains("playstation") || n.Trim() == "wireless controller" ? "playstation"
                : n.Contains("nintendo") || n.Contains("switch") || n.Contains("joy-con") ? "nintendo" : "other";
        string type = fam switch
        {
            "playstation" => pid switch { 0x05C4 => "PS4 (DualShock 4)", 0x09CC => "PS4 (DualShock 4 v2)", 0x0BA0 => "PS4 (wireless adapter)", 0x0CE6 => "PS5 (DualSense)", 0x0DF2 => "PS5 (DualSense Edge)", _ => "PlayStation" },
            "xbox" => pid switch { 0x028E => "Xbox 360", 0x02D1 or 0x02DD => "Xbox One", 0x02EA => "Xbox One S", 0x02E0 or 0x02FD => "Xbox One S (Bluetooth)", 0x0B00 => "Xbox Elite 2", 0x0B12 => "Xbox Series X|S", 0x0B13 => "Xbox Series X|S (Bluetooth)", _ => "Xbox" },
            "nintendo" => "Nintendo",
            _ => "Other",
        };
        return (fam, type);
    }

    static double Axis(double x, double power = 2.0)
    {
        x = Math.Clamp(x, -1, 1);
        double a = Math.Abs(x);
        if (a < Deadzone) return 0;
        a = (a - Deadzone) / (1 - Deadzone);
        return Math.CopySign(Math.Pow(a, power), x);
    }

    /// <summary>Start the reader: button(name) on a press (and again every 0.1 s while held where repeats(name));
    /// release(name) when let go. The sticks are read from Sticks.</summary>
    public static void Start(Action<string> button, Action<string> release, Func<string, bool> repeats)
    {
        if (_thread != null) return;
        _thread = new System.Threading.Thread(() => Loop(button, release, repeats)) { IsBackground = true, Name = "controller" };
        _thread.Start();
    }

    static bool Open()
    {
        try
        {
            Environment.SetEnvironmentVariable("SDL_JOYSTICK_ALLOW_BACKGROUND_EVENTS", "1");
            _sdl = Sdl.GetApi();
            _sdl.SetHint("SDL_JOYSTICK_ALLOW_BACKGROUND_EVENTS", "1");
            // Windows: SDL's RawInput driver gave Xbox pads their triggers (matched up from XInput) but no buttons;
            // XInput / DirectInput report every button
            _sdl.SetHint("SDL_JOYSTICK_RAWINPUT", "0");
            if (_sdl.Init(Sdl.InitGamecontroller | Sdl.InitJoystick | Sdl.InitEvents) != 0)
                throw new Exception(_sdl.GetErrorS());
            lock (Sim.I.Lock) { Sim.PadDevice["started"] = true; Sim.PadDevice["backend"] = "SDL"; }
            Log.Info("controller: reading pads via SDL | " + Mapping);
            return true;
        }
        catch (Exception e)
        {
            Log.Info("controller unavailable: " + e.Message);
            lock (Sim.I.Lock) { Sim.PadDevice["started"] = false; Sim.PadDevice["error"] = "SDL: " + e.Message; }
            return false;
        }
    }

    static GameController* Find(double now)
    {
        if (now - _lastScan < ScanS) return null;
        _lastScan = now;
        int n = _sdl.NumJoysticks();
        var rows = new List<string>();
        GameController* found = null;
        for (int i = 0; i < n; i++)
        {
            bool isCtrl = _sdl.IsGameController(i) == SdlBool.True;
            rows.Add($"{_sdl.JoystickNameForIndexS(i)} [{(isCtrl ? "game controller" : "NOT a known game controller")}]");
            if (found != null || !isCtrl) continue;
            var c = _sdl.GameControllerOpen(i);
            if (c == null) { lock (Sim.I.Lock) Sim.PadDevice["error"] = "open failed: " + _sdl.GetErrorS(); continue; }
            var name = _sdl.GameControllerNameS(c) ?? "Game controller";
            var (fam, type) = Identify(name, _sdl.GameControllerGetVendor(c), _sdl.GameControllerGetProduct(c));
            SetDevice(true, name, fam, type, "");
            found = c;
        }
        var seen = rows.Count == 0 ? "nothing" : string.Join("; ", rows);
        if (seen != _seen) { _seen = seen; lock (Sim.I.Lock) Sim.PadDevice["seen"] = seen; if (rows.Count > 0) Log.Info($"controller: SDL sees {rows.Count} device(s): {seen}"); }
        return found;
    }

    static (double[] lin, double[] rot, HashSet<string> buttons)? Read(double now)
    {
        _sdl.PumpEvents();
        _sdl.GameControllerUpdate();
        if (_ctrl != null && _sdl.GameControllerGetAttached(_ctrl) != SdlBool.True)
        {
            _sdl.GameControllerClose(_ctrl); _ctrl = null;
            SetDevice(false);
        }
        if (_ctrl == null) { _ctrl = Find(now); if (_ctrl == null) return null; }
        double Ax(GameControllerAxis a) => _sdl.GameControllerGetAxis(_ctrl, a) / 32767.0;
        bool Bt(GameControllerButton b) => _sdl.GameControllerGetButton(_ctrl, b) != 0;
        double lx = Ax(GameControllerAxis.Leftx), ly = -Ax(GameControllerAxis.Lefty), rx = Ax(GameControllerAxis.Rightx), ry = -Ax(GameControllerAxis.Righty);
        var lin = new[] { Axis(ly, 1), -Axis(lx, 1), 0 };       // left stick up = +x, left = +y (linear)
        var rot = new[] { -Axis(rx), Axis(ry), 0 };             // right stick left = +roll, up = +pitch
        var bs = new HashSet<string>();
        void On(bool b, string n) { if (b) bs.Add(n); }
        On(Bt(GameControllerButton.A), "A"); On(Bt(GameControllerButton.B), "B"); On(Bt(GameControllerButton.X), "X"); On(Bt(GameControllerButton.Y), "Y");
        On(Bt(GameControllerButton.Leftshoulder), "LB"); On(Bt(GameControllerButton.Rightshoulder), "RB");
        On(Ax(GameControllerAxis.Triggerleft) >= TriggerOn, "LT"); On(Ax(GameControllerAxis.Triggerright) >= TriggerOn, "RT");
        On(Bt(GameControllerButton.Back), "BACK"); On(Bt(GameControllerButton.Start), "START");
        On(Bt(GameControllerButton.DpadLeft), "DPAD_LEFT"); On(Bt(GameControllerButton.DpadRight), "DPAD_RIGHT");
        On(Bt(GameControllerButton.DpadUp), "DPAD_UP"); On(Bt(GameControllerButton.DpadDown), "DPAD_DOWN");
        On(Bt(GameControllerButton.Leftstick), "LS"); On(Bt(GameControllerButton.Rightstick), "RS");
        return (lin, rot, bs);
    }

    /// <summary>The sticks now: x, y, 0, roll, pitch, 0 in -1..1 (zero while no controller is connected).</summary>
    public static volatile double[] Sticks = new double[6];
    /// <summary>The buttons held now (Keymap.PadButtons names).</summary>
    public static volatile string[] Held = Array.Empty<string>();

    static void Loop(Action<string> button, Action<string> release, Func<string, bool> repeats)
    {
        if (!Open()) return;
        var sw = System.Diagnostics.Stopwatch.StartNew();
        var was = new HashSet<string>(); var nextRep = new Dictionary<string, double>();
        while (true)
        {
            double now = sw.Elapsed.TotalSeconds;
            try
            {
                var pad = Read(now);
                var nowB = pad?.buttons ?? new HashSet<string>();
                Sticks = pad == null ? new double[6] : pad.Value.lin.Concat(pad.Value.rot).ToArray();
                Held = nowB.ToArray();
                foreach (var n in was.Except(nowB)) { nextRep.Remove(n); release(n); }
                foreach (var n in nowB.Except(was))
                {
                    nextRep[n] = now + RepeatAfterS; button(n);
                    if (_logged.Add(n)) Log.Info($"controller: button {n} works ({Keymap.ActionForPad(n) ?? "no action on it"})");   // first press of each, for checking a pad
                }
                foreach (var n in nowB.Intersect(was).Where(repeats))
                    if (now >= nextRep.GetValueOrDefault(n, now + 1)) { nextRep[n] = now + RepeatEveryS; button(n); }
                was = nowB;
            }
            catch (Exception e) { Log.Error("controller step", e); System.Threading.Thread.Sleep(500); }
            System.Threading.Thread.Sleep((int)(LoopS * 1000));
        }
    }
}
