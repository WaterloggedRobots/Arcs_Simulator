using System.Text.Json.Nodes;
using System.Text.RegularExpressions;

namespace ArcsSim.Blocks;

/// <summary>One thing on a row of a block: a word, an input, a menu, a typed name or the rad / deg switch.</summary>
public sealed class ProgItem
{
    /// <summary>text | slot | menu | name | units | here (the + on an empty pose) | file (a Python script to choose)</summary>
    public string Kind;
    public string Text;          // text: the word; name: what an empty field shows
    public string Key;           // slot / menu / name: the block's field
    public string Accepts;       // slot: num | bool | any | text | speed | pose | joints, or an object: cam (with a camera) | look (with Look At) | aimat (one to look at, or a pose)
    public double Def;           // slot: the typed value it starts with
    public string[] Options;     // menu
    /// <summary>Inputs you can type a number into (pose, joints and condition inputs only take blocks).</summary>
    public bool Literal => Kind == "slot" && Accepts is "num" or "any" or "text" or "speed";
    /// <summary>Takes an object dragged in from the Objects list.</summary>
    public bool TakesObject => Accepts is "cam" or "look" or "aimat";
}

/// <summary>A type of block: its shape (what it gives back), its colour and its rows.</summary>
public sealed class ProgSpec
{
    public string Type, Group, Color;
    /// <summary>hat | stmt (stack blocks), or the value the block gives: num | bool | text | pose | joints | obj | path (a saved path).</summary>
    public string Out;
    public List<List<ProgItem>> Rows;
    /// <summary>Mouths that hold other blocks: "body", and "else" for if / else.</summary>
    public string[] Bodies = Array.Empty<string>();
    /// <summary>A conversion block: always shows its result.</summary>
    public bool Result;
    /// <summary>Not in the block list (made another way, like a saved point).</summary>
    public bool Hidden;
    public string Tip;
    public IEnumerable<ProgItem> Items => Rows.SelectMany(r => r);
    public IEnumerable<ProgItem> Slots => Items.Where(i => i.Kind == "slot");
}

/// <summary>
/// The blocks of program mode. A program is JSON:
///   { "stacks": [ { "x", "y", "blocks": [ block, ... ] } ] }
///   block = { "id", "type", "in": { slot: { "v": typed number, "b": block } }, "body": [..], "else": [..], menus and names as fields }
/// A stack is a run of stack blocks, or one loose value block. Only the stack under "start" runs; "define" stacks run when called.
/// </summary>
public static class ProgBlocks
{
    public static readonly (string id, string name)[] Groups =
    {
        ("motion", "Motion"), ("speed", "Speed"), ("pose", "Poses"), ("joints", "Joints"), ("ee", "End Effector"), ("look", "Look At"), ("cam", "Cameras"), ("control", "Control"),
        ("cond", "Conditions"), ("math", "Arithmetic"), ("var", "Variables"), ("log", "Logs"), ("script", "Scripts"), ("custom", "My Blocks"),
    };

    static readonly List<ProgSpec> _all = new();
    static readonly Dictionary<string, ProgSpec> _by = new();
    public static IReadOnlyList<ProgSpec> All => _all;
    public static ProgSpec Get(string type) => type != null && _by.TryGetValue(type, out var s) ? s : null;

    // rows: words, {slot:accepts=default}, [menu:a|b], <name:empty text>, %units, %here, %file
    static readonly Regex Token = new(@"\{(\w+):(\w+)(?:=(-?[\d.]+))?\}|\[(\w+):([^\]]+)\]|<(\w+):([^>]*)>|(%units)|(%here)|(%file)");

    static ProgSpec Add(string group, string type, string result, string color, string rows, string tip, params string[] bodies)
    {
        var s = new ProgSpec { Type = type, Group = group, Out = result, Color = color, Tip = tip, Bodies = bodies, Rows = rows.Split('\n').Select(ParseRow).ToList() };
        _all.Add(s); _by[type] = s;
        return s;
    }

    static List<ProgItem> ParseRow(string row)
    {
        var o = new List<ProgItem>(); int at = 0;
        void Word(string w) { w = w.Trim(); if (w.Length > 0) o.Add(new ProgItem { Kind = "text", Text = w }); }
        foreach (Match m in Token.Matches(row))
        {
            Word(row[at..m.Index]); at = m.Index + m.Length;
            if (m.Groups[1].Success)
                o.Add(new ProgItem { Kind = "slot", Key = m.Groups[1].Value, Accepts = m.Groups[2].Value, Def = m.Groups[3].Success ? double.Parse(m.Groups[3].Value, System.Globalization.CultureInfo.InvariantCulture) : 0 });
            else if (m.Groups[4].Success) o.Add(new ProgItem { Kind = "menu", Key = m.Groups[4].Value, Options = m.Groups[5].Value.Split('|') });
            else if (m.Groups[6].Success) o.Add(new ProgItem { Kind = "name", Key = m.Groups[6].Value, Text = m.Groups[7].Value });
            else if (m.Groups[9].Success) o.Add(new ProgItem { Kind = "here", Key = "here" });
            else if (m.Groups[10].Success) o.Add(new ProgItem { Kind = "file", Key = "path", Text = "choose a script" });
            else o.Add(new ProgItem { Kind = "units", Key = "units" });
        }
        Word(row[at..]);
        return o;
    }

    static ProgBlocks()
    {
        const string j6 = "\nJ1 {j1:num} J2 {j2:num} J3 {j3:num=90}\nJ4 {j4:num} J5 {j5:num=90} J6 {j6:num}";
        Add("control", "start", "hat", "#2f9e58", "▶ start", "The program runs the blocks under Start; loose blocks are ignored").Hidden = true;

        Add("motion", "move", "stmt", "#3d6ebd", "move to {pose:pose}", "Move the tool in a straight line (moveLine) to a pose, at the set speed");
        Add("motion", "movej", "stmt", "#5a55c8", "move joints to {q:joints}", "Turn the joints to these angles (moveJoint) at the set speed: no straight line, so singularities don't matter");
        Add("motion", "move_path", "stmt", "#2d8fc9", "move path {p:path}", "Plays a saved path at its own speed; the arm goes to the path's start first, at the set speed. On the robot the path is uploaded when the program gets here");
        Add("motion", "path", "path", "#2a6f9c", "★ <label:saved path>", "A saved path from Bookmarks").Hidden = true;
        Add("motion", "delay", "stmt", "#b98a1e", "delay {t:num=1} s", "Hold the arm still for this many seconds");

        Add("speed", "set_speed", "stmt", "#16858f", "set speed to {v:speed=50} %", "Speed of every move after this block, 1 to 100 %");
        Add("speed", "set_time", "stmt", "#2a8f8a", "set move time to {t:num=2} s", "Every move after this block takes this long, until a set speed block. The speed is worked out as each move starts and never passes 100 %");

        Add("pose", "pose", "pose", "#8a4fc4", "pose %here %units\nx {x:num} y {y:num} z {z:num} m\nrx {rx:num} ry {ry:num} rz {rz:num}", "Flange position (m) and orientation in the arm's base frame; + fills an empty one with the sim arm's pose");
        Add("pose", "joint_pose", "pose", "#a24fb4", "joints to pose %units" + j6, "The pose the flange has at these joint angles").Result = true;
        Add("pose", "offset", "pose", "#7a5fd0", "offset in [frame:base|tool] frame\n{a:pose} + {b:pose}", "The second pose added to the first, along the base's axes or the first pose's own (tool) axes").Result = true;
        Add("pose", "cur", "pose", "#b0489a", "read pose", "Where the arm is when the program reaches this block");
        Add("pose", "target", "pose", "#c43f6e", "primary target", "The primary tracking target's position when the program reaches this block; the tool keeps its orientation. With no target: where the arm is, with a warning");
        Add("pose", "saved", "pose", "#c2589c", "★ <label:saved point>", "A saved point from Bookmarks").Hidden = true;

        Add("joints", "joints", "joints", "#c05a32", "joints %units" + j6, "Six joint angles");
        Add("joints", "pose_joints", "joints", "#b5652a", "pose to joints\n{p:pose}", "Joint angles that reach a pose (the solution nearest where the arm is)").Result = true;
        Add("joints", "offset_joints", "joints", "#a8553f", "offset joints\n{a:joints} + {b:joints}", "Two sets of joint angles added together").Result = true;

        Add("ee", "ee", "stmt", "#c2477f", "end effector 1: {s1:any} 2: {s2:any} 3: {s3:any} 4: {s4:any}", "Set the four end effector outputs: 0 is off, 1 is on");
        Add("ee", "ee_read", "bool", "#a93a6b", "end effector {n:num=1} is on", "True while this end effector output (1 to 4) is on");

        Add("look", "look_at", "stmt", "#3f86a8", "{who:look} looks at {at:aimat}\nin {t:num=1} s [wait:and wait|and go on]", "Turns to a new target in this time and keeps looking at it; switches Look At on if it was off. Drag in the Sim Arm Cursor or a gimbal with Look At, and an object, primary target or a pose to look at");
        Add("look", "look_off", "stmt", "#35718e", "stop {who:look} looking", "Switches Look At off: the tool stays turned as it is");
        Add("look", "obj", "obj", "#4d6472", "<label:object>", "An object from the Objects list").Hidden = true;

        Add("cam", "rec_start", "stmt", "#c23b4a", "start recording {cam:cam}", "A Sony camera records on its own card; a webcam or OpenCV camera to user_files/recordings");
        Add("cam", "rec_stop", "stmt", "#a33341", "stop recording {cam:cam}", "Recording also stops when the program ends");
        Add("cam", "cam_on", "stmt", "#4b6fa8", "enable camera {cam:cam}", "Starts a camera that is off. After the program every camera goes back to how it was set up");
        Add("cam", "cam_off", "stmt", "#4b6fa8", "disable camera {cam:cam}", "Stops the camera and its script");
        Add("cam", "cam_script", "stmt", "#5a62a0", "switch {cam:cam} to script %file", "Runs another OpenCV script on this camera until the program ends");
        Add("cam", "cam_setup", "stmt", "#46799a", "set up {cam:cam} as [kind:webcam|OpenCV script|Sony]\ndevice {n:num}", "The camera's type and device number until the program ends (-1: the script or the first Sony camera picks)");

        Add("control", "for", "stmt", "#cf7a22", "for <var:i> = {a:num} while {c:bool} step {s:num=1}", "Sets the variable, then repeats while the condition is true, adding the step after each round", "body");
        Add("control", "while", "stmt", "#c98a1c", "while {c:bool}", "Repeats while the condition is true", "body");
        Add("control", "repeat", "stmt", "#bf6a14", "repeat {n:num=3} times", "Repeats a number of times", "body");
        Add("control", "if", "stmt", "#b8860b", "if {c:bool}", "Runs its blocks when the condition is true", "body");
        Add("control", "ifelse", "stmt", "#b8860b", "if {c:bool}", "Runs the first blocks when the condition is true, the ones under else when it isn't", "body", "else");
        Add("control", "wait_until", "stmt", "#a3761a", "wait until {c:bool} timeout {t:num=10} s", "Waits for the condition. When the timeout passes first the program stops here (0 = wait for ever)");
        Add("control", "break", "stmt", "#c0483c", "break", "Leave the loop");
        Add("control", "continue", "stmt", "#c0483c", "continue", "Go on with the loop's next round");
        Add("control", "pass", "stmt", "#c0483c", "pass", "Does nothing");
        Add("control", "stop", "stmt", "#a8322a", "stop program", "Ends the program");

        Add("cond", "cmp", "bool", "#3f8f3a", "{a:any} [op:=|≠|<|>|≤|≥] {b:any}", "Compares two values");
        Add("cond", "logic", "bool", "#4f8a2c", "{a:bool} [op:and|or] {b:bool}", "Both, or at least one");
        Add("cond", "not", "bool", "#5b8f2e", "not {a:bool}", "The opposite");
        Add("cond", "true", "bool", "#3a9a52", "True", "Always true");
        Add("cond", "false", "bool", "#3a9a52", "False", "Always false");
        Add("cond", "target_seen", "bool", "#4a8f5e", "primary target seen", "True while a camera script reports a primary target");

        Add("math", "arith", "num", "#5c7f1f", "{a:num} [op:+|-|×|÷] {b:num}", "Arithmetic on two numbers");

        Add("var", "var", "num", "#c9562b", "<name:variable>", "A variable's value");
        Add("var", "number", "num", "#a8763e", "{v:num}", "A value on its own: a typed value moves into one when a block takes its place");
        Add("var", "text", "text", "#8d7a55", "{v:text}", "A text on its own");
        Add("var", "join", "text", "#7d6d4c", "join {a:text} {b:text}", "Two texts or values, one after the other");
        Add("var", "set_var", "stmt", "#c9562b", "set <name:variable> to {v:any}", "Gives a variable a value");
        Add("var", "change_var", "stmt", "#c9562b", "change <name:variable> by {v:num=1}", "Adds to a variable");

        Add("log", "print", "stmt", "#5f7480", "print {v:text}", "Writes a line in the log panel: type a text or plug in any value");
        Add("log", "warn", "stmt", "#b7791f", "warning {v:text}", "A warning in the log panel, and a bubble at the top of the window");
        Add("log", "error", "stmt", "#b23a3a", "error {v:text}", "An error in the log panel, and a bubble at the top of the window; the program stops here");

        Add("script", "run_py", "stmt", "#3572a5", "run: %file\n[wait:wait until program finishes|run independently]", "Runs a Python script with the app's own Python. Waiting, the program goes on when the script ends and stops if it fails");

        Add("custom", "define", "hat", "#6b6f9c", "define <name:my block>", "The blocks under it run wherever \"run\" has the same name");
        Add("custom", "call", "stmt", "#6b6f9c", "run <name:my block>", "Runs your block of this name");
        Add("custom", "comment", "stmt", "#8a8250", "# <text:comment>", "A note; does nothing");
    }

    /// <summary>A block of type `give` fits an input that takes `accepts`.</summary>
    public static bool Fits(string give, string accepts) => accepts switch
    {
        "num" => give == "num",
        "speed" => give == "num",
        "any" => give is "num" or "bool",
        "text" => give is "text" or "num" or "bool" or "pose" or "joints",
        "cam" or "look" => give == "obj",
        "aimat" => give is "obj" or "pose",
        _ => give == accepts,
    };

    /// <summary>A pose block nothing has been put in yet: every value 0, no blocks.</summary>
    public static bool EmptyPose(JsonObject b) => Type(b) == "pose" && Get("pose").Slots.All(s => Plugged(b, s.Key) == null && (Runtime.Sim.Num(SlotOf(b, s.Key)?["v"]) ?? 0) == 0);

    static long _seq;
    public static string NewId() => "b" + DateTimeOffset.UtcNow.ToUnixTimeMilliseconds().ToString("x") + Interlocked.Increment(ref _seq).ToString("x");

    /// <summary>A new block with its starting values.</summary>
    public static JsonObject New(string type)
    {
        var s = Get(type) ?? throw new ArgumentException("unknown block " + type);
        var b = new JsonObject { ["id"] = NewId(), ["type"] = type };
        var inp = new JsonObject();
        foreach (var i in s.Items)
            switch (i.Kind)
            {
                case "slot": inp[i.Key] = i.Literal ? new JsonObject { ["v"] = i.Accepts == "text" ? "" : i.Def } : new JsonObject(); break;
                case "file": b[i.Key] = ""; break;
                case "menu": b[i.Key] = i.Options[0]; break;
                case "units": b["units"] = "deg"; break;
                case "name": b[i.Key] = type is "for" or "var" or "set_var" or "change_var" ? "i" : type is "define" or "call" ? "my block" : ""; break;
            }
        b["in"] = inp;
        foreach (var k in s.Bodies) b[k] = new JsonArray();
        if (type == "for")
        {
            var c = New("cmp"); c["op"] = "<"; ((JsonObject)c["in"])["a"] = new JsonObject { ["v"] = 0.0, ["b"] = New("var") }; ((JsonObject)c["in"])["b"] = new JsonObject { ["v"] = 5.0 };
            ((JsonObject)inp["c"])["b"] = c;
        }
        return b;
    }

    public static JsonObject Empty() => new() { ["stacks"] = new JsonArray(new JsonObject { ["x"] = 24.0, ["y"] = 20.0, ["blocks"] = new JsonArray(New("start")) }) };

    /// <summary>Only the Start block is there.</summary>
    public static bool IsEmpty(JsonObject prog) => !Stacks(prog).SelectMany(s => List(s["blocks"])).Any(b => Type(b) != "start");

    public static IEnumerable<JsonObject> Stacks(JsonObject prog) => (prog?["stacks"] as JsonArray ?? new()).OfType<JsonObject>();
    public static IEnumerable<JsonObject> List(JsonNode list) => (list as JsonArray ?? new()).OfType<JsonObject>();
    public static string Type(JsonObject b) => b?["type"]?.ToString();
    public static string Id(JsonObject b) => b?["id"]?.ToString();
    public static JsonObject SlotOf(JsonObject b, string key) => (b["in"] as JsonObject)?[key] as JsonObject;
    public static JsonObject Plugged(JsonObject b, string key) => SlotOf(b, key)?["b"] as JsonObject;

    /// <summary>The block and everything in it.</summary>
    public static IEnumerable<JsonObject> Walk(JsonObject b)
    {
        yield return b;
        foreach (var (_, v) in (b["in"] as JsonObject ?? new()))
            if ((v as JsonObject)?["b"] is JsonObject c) foreach (var x in Walk(c)) yield return x;
        foreach (var k in new[] { "body", "else" })
            foreach (var c in List(b[k])) foreach (var x in Walk(c)) yield return x;
    }
    public static IEnumerable<JsonObject> WalkAll(JsonObject prog) => Stacks(prog).SelectMany(s => List(s["blocks"])).SelectMany(Walk);

    public static void FreshIds(JsonNode n)
    {
        foreach (var b in (n is JsonArray a ? List(a) : n is JsonObject o ? new[] { o } : Enumerable.Empty<JsonObject>()).SelectMany(Walk).ToList()) b["id"] = NewId();
    }

    /// <summary>A clean copy of a program from a file or the window: unknown blocks and misplaced values are dropped,
    /// typed numbers kept in range, ids unique, exactly one Start.</summary>
    public static JsonObject Clean(JsonObject prog)
    {
        var ids = new HashSet<string>(); var outp = new JsonArray(); bool start = false;
        foreach (var st in Stacks(prog))
        {
            var list = new JsonArray();
            foreach (var b in List(st["blocks"]))
            {
                var t = Type(b); var s = Get(t);
                if (s == null) continue;
                if (s.Out == "hat" && list.Count > 0) continue;                          // hats only start a stack
                if (t == "start") { if (start) continue; start = true; }
                bool value = s.Out is not ("hat" or "stmt");
                if (value && list.Count > 0) continue;
                if (CleanBlock(b, ids, 0) is JsonObject c) list.Add(c);
                if (value) break;
            }
            if (list.Count > 0) outp.Add(new JsonObject { ["x"] = Runtime.Sim.Num(st["x"]) ?? 24, ["y"] = Runtime.Sim.Num(st["y"]) ?? 20, ["blocks"] = list });
        }
        if (!start) outp.Insert(0, new JsonObject { ["x"] = 24.0, ["y"] = 20.0, ["blocks"] = new JsonArray(New("start")) });
        return new JsonObject { ["stacks"] = outp };
    }

    static JsonObject CleanBlock(JsonObject b, HashSet<string> ids, int depth)
    {
        // "s to speed" was a speed until 23 Dec 2026: the block that held it becomes set move time
        if (Type(b) == "set_speed" && Type(Plugged(b, "v")) == "time_speed")
            b = new JsonObject { ["id"] = Id(b), ["type"] = "set_time", ["in"] = new JsonObject { ["t"] = SlotOf(Plugged(b, "v"), "t")?.DeepClone() } };
        var s = Get(Type(b));
        if (s == null || depth > 60) return null;
        var id = Id(b);
        if (string.IsNullOrEmpty(id) || !ids.Add(id)) { id = NewId(); ids.Add(id); }
        var o = new JsonObject { ["id"] = id, ["type"] = s.Type };
        var inp = new JsonObject();
        foreach (var i in s.Items)
            switch (i.Kind)
            {
                case "slot":
                    var src = SlotOf(b, i.Key); var slot = new JsonObject();
                    if (i.Accepts == "text") slot["v"] = Text(src?["v"]);
                    else if (i.Literal) slot["v"] = ClampInput(s.Type, i.Key, Runtime.Sim.Num(src?["v"]) ?? i.Def);
                    if (src?["b"] is JsonObject pb && Get(Type(pb)) is ProgSpec ps && Fits(ps.Out, i.Accepts) && CleanBlock(pb, ids, depth + 1) is JsonObject pc) slot["b"] = pc;
                    inp[i.Key] = slot; break;
                case "menu": var v = b[i.Key]?.ToString(); o[i.Key] = i.Options.Contains(v) ? v : i.Options[0]; break;
                case "units": o["units"] = b["units"]?.ToString() == "rad" ? "rad" : "deg"; break;
                case "name" or "file": o[i.Key] = b[i.Key]?.ToString() ?? ""; break;
            }
        o["in"] = inp;
        if (s.Type == "saved") { o["ref"] = b["ref"]?.ToString(); o["q"] = b["q"] is JsonArray q ? q.DeepClone() : null; }
        if (s.Type is "obj" or "path") o["ref"] = b["ref"]?.ToString();
        foreach (var k in s.Bodies)
            o[k] = new JsonArray(List(b[k]).Where(c => Get(Type(c))?.Out == "stmt").Select(c => (JsonNode)CleanBlock(c, ids, depth + 1)).Where(c => c != null).ToArray());
        return o;
    }

    /// <summary>A typed text; numbers from older print blocks read as text.</summary>
    public static string Text(JsonNode v) => v == null ? "" : Runtime.Sim.Num(v) is double d && v.GetValueKind() == System.Text.Json.JsonValueKind.Number ? ProgVal.Num(d).ToString() : v.ToString();

    /// <summary>What an input that only takes blocks says while it is empty.</summary>
    public static string Needs(string accepts) => accepts switch
    {
        "pose" => "needs a pose block", "joints" => "needs a joints block", "path" => "needs a saved path: drag one in from Bookmarks", "bool" => "needs a condition block",
        "cam" => "needs a camera: drag in an object with a Camera component", "look" => "needs something with Look At: drag in the Sim Arm Cursor or a gimbal",
        "aimat" => "needs a target: drag in an object, primary target or a pose", _ => "needs a block",
    };

    /// <summary>Scripts are kept relative to the app folder when they are in it, so the folder can be moved.</summary>
    public static string RelPath(string p)
    {
        var r = System.IO.Path.GetRelativePath(AppPaths.Root, p);
        return System.IO.Path.IsPathRooted(r) || r.StartsWith("..") ? p : r.Replace('\\', '/');
    }
    public static string AbsPath(string p) => System.IO.Path.IsPathRooted(p) ? p : System.IO.Path.Combine(AppPaths.Root, p);

    /// <summary>Typed values kept in range: speed 1 to 100 %, end effector 0 / 1, no negative times.</summary>
    public static double ClampInput(string type, string key, double v)
    {
        if (!double.IsFinite(v)) v = 0;
        return (type, key) switch
        {
            ("set_speed", "v") => Math.Clamp(v, 1, 100),
            ("ee", _) => v != 0 ? 1 : 0,
            ("ee_read", "n") => Math.Clamp(Math.Round(v), 1, 4),
            ("delay", "t") or ("set_time", "t") or ("look_at", "t") or ("wait_until", "t") => Math.Max(0, v),
            ("cam_setup", "n") => Math.Max(-1, Math.Round(v)),
            ("repeat", "n") => Math.Max(0, Math.Round(v)),
            _ => v,
        };
    }
}
