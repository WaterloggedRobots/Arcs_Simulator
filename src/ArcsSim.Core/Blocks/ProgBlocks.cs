using System.Text.Json.Nodes;
using System.Text.RegularExpressions;

namespace ArcsSim.Blocks;

/// <summary>One thing on a row of a block: a word, an input, a menu, a typed name or the rad / deg switch.</summary>
public sealed class ProgItem
{
    /// <summary>text | slot | menu | name | units | here (the + on an empty pose)</summary>
    public string Kind;
    public string Text;          // text: the word; name: what an empty field shows
    public string Key;           // slot / menu / name: the block's field
    public string Accepts;       // slot: num | bool | any | all | speed | pose | joints
    public double Def;           // slot: the typed value it starts with
    public string[] Options;     // menu
    /// <summary>Inputs you can type a number into (pose, joints and condition inputs only take blocks).</summary>
    public bool Literal => Kind == "slot" && Accepts is "num" or "any" or "all" or "speed";
}

/// <summary>A type of block: its shape (what it gives back), its colour and its rows.</summary>
public sealed class ProgSpec
{
    public string Type, Group, Color;
    /// <summary>hat | stmt (stack blocks), or the value the block gives: num | bool | speed | pose | joints.</summary>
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
        ("motion", "Motion"), ("speed", "Speed"), ("pose", "Poses"), ("joints", "Joints"), ("ee", "End Effector"), ("control", "Control"),
        ("cond", "Conditions"), ("math", "Arithmetic"), ("var", "Variables"), ("custom", "My Blocks"),
    };

    static readonly List<ProgSpec> _all = new();
    static readonly Dictionary<string, ProgSpec> _by = new();
    public static IReadOnlyList<ProgSpec> All => _all;
    public static ProgSpec Get(string type) => type != null && _by.TryGetValue(type, out var s) ? s : null;

    // rows: words, {slot:accepts=default}, [menu:a|b], <name:empty text>, %units
    static readonly Regex Token = new(@"\{(\w+):(\w+)(?:=(-?[\d.]+))?\}|\[(\w+):([^\]]+)\]|<(\w+):([^>]*)>|(%units)|(%here)");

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
        Add("motion", "delay", "stmt", "#b98a1e", "delay {t:num=1} s", "Hold the arm still for this many seconds");

        Add("speed", "set_speed", "stmt", "#16858f", "set speed to {v:speed=50} %", "Speed of every move after this block, 1 to 100 %");
        Add("speed", "time_speed", "speed", "#2aa5a0", "{t:num=2} s to speed", "The speed that makes the next move take this many seconds").Result = true;

        Add("pose", "pose", "pose", "#8a4fc4", "pose %here %units\nx {x:num} y {y:num} z {z:num} m\nrx {rx:num} ry {ry:num} rz {rz:num}", "Flange position (m) and orientation in the arm's base frame; + fills an empty one with the sim arm's pose");
        Add("pose", "joint_pose", "pose", "#a24fb4", "joints to pose %units" + j6, "The pose the flange has at these joint angles").Result = true;
        Add("pose", "offset", "pose", "#7a5fd0", "offset in [frame:base|tool] frame\n{a:pose} + {b:pose}", "The second pose added to the first, along the base's axes or the first pose's own (tool) axes").Result = true;
        Add("pose", "cur", "pose", "#b0489a", "read pose", "Where the arm is when the program reaches this block");
        Add("pose", "target", "pose", "#c43f6e", "primary target", "The primary tracking target's position when the program reaches this block; the tool keeps its orientation");
        Add("pose", "saved", "pose", "#c2589c", "★ <label:saved point>", "A saved point from Bookmarks").Hidden = true;

        Add("joints", "joints", "joints", "#c05a32", "joints %units" + j6, "Six joint angles");
        Add("joints", "pose_joints", "joints", "#b5652a", "pose to joints\n{p:pose}", "Joint angles that reach a pose (the solution nearest where the arm is)").Result = true;
        Add("joints", "offset_joints", "joints", "#a8553f", "offset joints\n{a:joints} + {b:joints}", "Two sets of joint angles added together").Result = true;

        Add("ee", "ee", "stmt", "#c2477f", "end effector 1: {s1:any} 2: {s2:any} 3: {s3:any} 4: {s4:any}", "Set the four end effector outputs: 0 is off, 1 is on");
        Add("ee", "ee_read", "bool", "#a93a6b", "end effector {n:num=1} is on", "True while this end effector output (1 to 4) is on");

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
        Add("var", "set_var", "stmt", "#c9562b", "set <name:variable> to {v:any}", "Gives a variable a value");
        Add("var", "change_var", "stmt", "#c9562b", "change <name:variable> by {v:num=1}", "Adds to a variable");

        Add("custom", "define", "hat", "#6b6f9c", "define <name:my block>", "The blocks under it run wherever \"run\" has the same name");
        Add("custom", "call", "stmt", "#6b6f9c", "run <name:my block>", "Runs your block of this name");
        Add("custom", "print", "stmt", "#5f7480", "print {v:all}", "Shows a value on the block and in View › Console");
        Add("custom", "comment", "stmt", "#8a8250", "# <text:comment>", "A note; does nothing");
    }

    /// <summary>A block of type `give` fits an input that takes `accepts`.</summary>
    public static bool Fits(string give, string accepts) => accepts switch
    {
        "num" => give == "num",
        "speed" => give is "speed" or "num",
        "any" => give is "num" or "bool",
        "all" => give is "num" or "bool" or "pose" or "joints",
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
                case "slot": inp[i.Key] = i.Literal ? new JsonObject { ["v"] = i.Def } : new JsonObject(); break;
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
                    if (i.Literal) slot["v"] = ClampInput(s.Type, i.Key, Runtime.Sim.Num(src?["v"]) ?? i.Def);
                    if (src?["b"] is JsonObject pb && Get(Type(pb)) is ProgSpec ps && Fits(ps.Out, i.Accepts) && CleanBlock(pb, ids, depth + 1) is JsonObject pc) slot["b"] = pc;
                    inp[i.Key] = slot; break;
                case "menu": var v = b[i.Key]?.ToString(); o[i.Key] = i.Options.Contains(v) ? v : i.Options[0]; break;
                case "units": o["units"] = b["units"]?.ToString() == "rad" ? "rad" : "deg"; break;
                case "name": o[i.Key] = b[i.Key]?.ToString() ?? ""; break;
            }
        o["in"] = inp;
        if (s.Type == "saved") { o["ref"] = b["ref"]?.ToString(); o["q"] = b["q"] is JsonArray q ? q.DeepClone() : null; }
        foreach (var k in s.Bodies)
            o[k] = new JsonArray(List(b[k]).Where(c => Get(Type(c))?.Out == "stmt").Select(c => (JsonNode)CleanBlock(c, ids, depth + 1)).Where(c => c != null).ToArray());
        return o;
    }

    /// <summary>Typed values kept in range: speed 1 to 100 %, end effector 0 / 1, no negative times.</summary>
    public static double ClampInput(string type, string key, double v)
    {
        if (!double.IsFinite(v)) v = 0;
        return (type, key) switch
        {
            ("set_speed", "v") => Math.Clamp(v, 1, 100),
            ("ee", _) => v != 0 ? 1 : 0,
            ("ee_read", "n") => Math.Clamp(Math.Round(v), 1, 4),
            ("delay", "t") or ("time_speed", "t") or ("wait_until", "t") => Math.Max(0, v),
            ("repeat", "n") => Math.Max(0, Math.Round(v)),
            _ => v,
        };
    }
}
