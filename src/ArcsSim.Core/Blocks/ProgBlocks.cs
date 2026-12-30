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
    public string Accepts;       // slot: num | bool | any (every value) | onoff (0 / 1 or a condition) | text | speed | pose | joints | arg (of a Python function) | point (a pose or joints), or an object: cam (with a camera) | look (with Look At) | aimat (one to look at, or a pose)
    public double Def;           // slot: the typed value it starts with
    public string[] Options;     // menu
    /// <summary>Inputs you can type a number into (pose, joints and condition inputs only take blocks).</summary>
    public bool Literal => Kind == "slot" && Accepts is "num" or "any" or "onoff" or "text" or "speed" or "arg";
    /// <summary>What is typed in stays a text.</summary>
    public bool Texty => Accepts is "text" or "arg";
    /// <summary>Takes an object dragged in from the Objects list.</summary>
    /// <summary>The name of a variable: chosen from the ones the program has, or a new one.</summary>
    public bool Variable;
    public bool TakesObject => Accepts is "cam" or "look" or "aimat";
}

/// <summary>A type of block: its shape (what it gives back), its colour and its rows.</summary>
public sealed class ProgSpec
{
    public string Type, Group, Color;
    /// <summary>hat | stmt (stack blocks), or the value the block gives: num | bool | text | pose | joints | py (whatever a Python function returns) | var (whatever is in a variable) | none | obj | path (a saved path).</summary>
    public string Out;
    public List<List<ProgItem>> Rows;
    /// <summary>Mouths that hold other blocks: "body", "elif" and "else". The last rows stand between the mouths.</summary>
    public string[] Bodies = Array.Empty<string>();
    /// <summary>A Python function's block: an input for every argument (see <see cref="ProgBlocks.RowsOf"/>).</summary>
    public bool Py => Type is "py_func" or "py_call";
    /// <summary>What the inputs of a growing list take (a blank one follows the last filled one): a Python function's arguments, a spline's points.</summary>
    public string Grows => Py ? "arg" : Type == "move_spline" ? "point" : null;
    /// <summary>A conversion block: always shows its result.</summary>
    public bool Result;
    /// <summary>Not in the block list (made another way, like a saved point).</summary>
    public bool Hidden;
    public string Tip;
    public IEnumerable<ProgItem> Items => Rows.SelectMany(r => r);
}

/// <summary>
/// The blocks of program mode. A program is JSON:
///   { "stacks": [ { "x", "y", "blocks": [ block, ... ] } ] }
///   block = { "id", "type", "in": { slot: { "v": typed number, "b": block } }, "body": [..], "elif": [..], "else": [..], menus and names as fields }
/// A stack is a run of stack blocks, or one loose value block. Only the stack under "start" runs; "define" stacks run when called.
/// "split" and "extend" blocks share a "pair" with the head ("thread" / "ext") of the stack they lead to; <see cref="Pair"/> keeps them together.
/// </summary>
public static class ProgBlocks
{
    public static readonly (string id, string name)[] Groups =
    {
        ("motion", "Motion"), ("speed", "Speed"), ("pose", "Poses"), ("joints", "Joints"), ("ee", "End Effector"), ("look", "Look At"), ("cam", "Cameras"), ("control", "Control"),
        ("cond", "Conditions"), ("math", "Arithmetic"), ("var", "Variables"), ("log", "Logs"), ("script", "Scripts"), ("custom", "My Blocks"), ("note", "Comments"),
    };

    static readonly List<ProgSpec> _all = new();
    static readonly Dictionary<string, ProgSpec> _by = new();
    public static IReadOnlyList<ProgSpec> All => _all;
    public static ProgSpec Get(string type) => type != null && _by.TryGetValue(type, out var s) ? s : null;

    // rows: words, {slot:accepts=default}, [menu:a|b], <name:empty text>, %units, %here (an arm pose's ↻), %file, %=x (a stored value, only shown)
    static readonly Regex Token = new(@"\{(\w+):(\w+)(?:=(-?[\d.]+))?\}|\[(\w+):([^\]]+)\]|<(\w+):([^>]*)>|(%units)|(%here)|(%file)|%=(\w+)");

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
            else if (m.Groups[6].Success) o.Add(new ProgItem { Kind = "name", Key = m.Groups[6].Value, Text = m.Groups[7].Value, Variable = m.Groups[7].Value == "variable" });
            else if (m.Groups[9].Success) o.Add(new ProgItem { Kind = "here", Key = "here" });
            else if (m.Groups[10].Success) o.Add(new ProgItem { Kind = "file", Key = "path", Text = "choose a script" });
            else if (m.Groups[11].Success) o.Add(new ProgItem { Kind = "show", Key = m.Groups[11].Value });
            else o.Add(new ProgItem { Kind = "units", Key = "units" });
        }
        Word(row[at..]);
        return o;
    }

    static ProgBlocks()
    {
        const string j6 = "\nJ1 {j1:num} J2 {j2:num} J3 {j3:num=90}\nJ4 {j4:num} J5 {j5:num=90} J6 {j6:num}";
        Add("control", "start", "hat", "#2f9e58", "▶ start at {pose:pose}", "Start pose").Hidden = true;

        Add("motion", "move", "stmt", "#3d6ebd", "move to {pose:pose} [wait:and wait|and go on]", "Straight-line move");
        Add("motion", "movej", "stmt", "#5a55c8", "move joints to {q:joints} [wait:and wait|and go on]", "Joint move");
        Add("motion", "move_arc", "stmt", "#4a7bd8", "move arc via {via:pose}\nto {to:pose} [wait:and wait|and go on]", "Arc move");
        Add("motion", "move_spline", "stmt", "#3c5da6", "move spline through [wait:and wait|and go on]", "Smooth curve move");
        Add("motion", "move_path", "stmt", "#2d8fc9", "move path {p:path} [wait:and wait|and go on]", "Play a saved path");
        Add("motion", "path", "path", "#2a6f9c", "★ <label:saved path>", "A saved path from Bookmarks").Hidden = true;
        Add("motion", "interrupt", "stmt", "#c0483c", "interrupt motion", "Stop the current move");
        Add("motion", "is_moving", "bool", "#3f7fb5", "isMoving", "Arm is moving");
        Add("motion", "delay", "stmt", "#b98a1e", "delay {t:num=1} s", "Wait");

        Add("speed", "set_speed", "stmt", "#16858f", "set speed to {v:speed=50} %", "Move speed");
        Add("speed", "set_time", "stmt", "#2a8f8a", "set move time to {t:num=2} s", "Move time");

        Add("pose", "pose", "pose", "#8a4fc4", "pose %units\nx {x:num} y {y:num} z {z:num} m\nrx {rx:num} ry {ry:num} rz {rz:num}", "Typed pose");
        Add("pose", "joint_pose", "pose", "#a24fb4", "joints to pose %units" + j6, "Pose from joint angles").Result = true;
        const string kept = " %here %units\nx %=x y %=y z %=z m\nrx %=rx ry %=ry rz %=rz";
        Add("pose", "sim_pose", "pose", "#7a55cc", "Sim pose" + kept, "Stored sim arm pose");
        Add("pose", "real_pose", "pose", "#964fbe", "Real pose" + kept, "Stored real arm pose");
        Add("pose", "offset", "pose", "#7a5fd0", "offset in [frame:base|tool] frame\n{a:pose} + {b:pose}", "Offset pose").Result = true;
        Add("pose", "cur", "pose", "#b0489a", "read pose", "Current arm pose");
        Add("pose", "target", "pose", "#c43f6e", "primary target", "Tracking target's position");
        Add("pose", "saved", "pose", "#c2589c", "★ <label:saved point>", "A saved point from Bookmarks").Hidden = true;

        Add("pose", "pose_part", "num", "#9a5bb0", "[part:x|y|z|rx|ry|rz] of {p:pose}", "One value of a pose");

        Add("joints", "joints", "joints", "#c05a32", "joints %units" + j6, "Six joint angles");
        Add("joints", "pose_joints", "joints", "#b5652a", "pose to joints\n{p:pose}", "Joint angles from a pose").Result = true;
        Add("joints", "offset_joints", "joints", "#a8553f", "offset joints\n{a:joints} + {b:joints}", "Offset joint angles").Result = true;

        Add("joints", "joint_part", "num", "#b0603a", "[part:J1|J2|J3|J4|J5|J6] of {q:joints}", "One joint's angle");

        Add("ee", "ee", "stmt", "#c2477f", "end effector 1: {s1:onoff} 2: {s2:onoff} 3: {s3:onoff} 4: {s4:onoff}", "End effector outputs");
        Add("ee", "ee_read", "bool", "#a93a6b", "end effector {n:num=1} is on", "End effector output state");

        Add("look", "look_at", "stmt", "#3f86a8", "{who:look} looks at {at:aimat}\nat speed {v:speed=50} %", "Look At: on");
        Add("look", "look_off", "stmt", "#35718e", "stop {who:look} looking", "Look At: off");
        Add("look", "obj", "obj", "#4d6472", "<label:object>", "An object from the Objects list").Hidden = true;

        Add("cam", "rec_start", "stmt", "#c23b4a", "start recording {cam:cam}", "Start recording");
        Add("cam", "rec_stop", "stmt", "#a33341", "stop recording {cam:cam}", "Stop recording");
        Add("cam", "photo", "stmt", "#a8456a", "take a photo with {cam:cam}", "Take a photo");
        Add("cam", "cam_on", "stmt", "#4b6fa8", "enable camera {cam:cam}", "Turn a camera on");
        Add("cam", "cam_off", "stmt", "#4b6fa8", "disable camera {cam:cam}", "Turn a camera off");
        Add("cam", "cam_script", "stmt", "#5a62a0", "switch {cam:cam} to script %file", "Change the camera's script");
        Add("cam", "cam_setup", "stmt", "#46799a", "set up {cam:cam} as [kind:webcam|OpenCV script|Sony]\ndevice {n:num}", "Camera type and device");

        Add("control", "for", "stmt", "#cf7a22", "for <var:variable> = {a:num} while {c:bool} step {s:num=1}", "Counting loop", "body");
        Add("control", "while", "stmt", "#c98a1c", "while {c:bool}", "Conditional loop", "body");
        Add("control", "repeat", "stmt", "#bf6a14", "repeat {n:num=3} times", "Fixed number of rounds", "body");
        Add("control", "if", "stmt", "#b8860b", "if {c:bool}", "Condition", "body");
        Add("control", "ifelse", "stmt", "#b8860b", "if {c:bool}\nelse", "Condition with else", "body", "else");
        Add("control", "ifelif", "stmt", "#b8860b", "if {c:bool}\nelse if {c2:bool}\nelse", "Two conditions with else", "body", "elif", "else");
        Add("control", "try", "stmt", "#9a6a2a", "try\nif it fails", "What to do when a block can't be done", "body", "else");
        Add("control", "wait_until", "stmt", "#a3761a", "wait until {c:bool} timeout {t:num=10} s", "Wait for a condition");
        Add("control", "break", "stmt", "#c0483c", "break", "Leave the loop");
        Add("control", "continue", "stmt", "#c0483c", "continue", "Next round of the loop");
        Add("control", "pass", "stmt", "#c0483c", "pass", "Does nothing");
        Add("control", "wait_go", "stmt", "#8f6a2a", "wait for continue", "Wait for Resume");
        Add("control", "stop", "stmt", "#dc2626", "stop", "End this thread");
        Add("control", "split", "stmt", "#7d5a3a", "split into a new thread ⤳", "Start a second thread");
        Add("control", "thread", "hat", "#7d5a3a", "⤳ thread start", "").Hidden = true;
        Add("control", "extend", "stmt", "#c026d3", "continue to...", "Continue in another column");
        Add("control", "ext", "hat", "#c026d3", "continued", "").Hidden = true;

        Add("cond", "cmp", "bool", "#3f8f3a", "{a:any} [op:=|≠|<|>|≤|≥] {b:any}", "Compares two values");
        Add("cond", "logic", "bool", "#4f8a2c", "{a:bool} [op:and|or] {b:bool}", "Both, or at least one");
        Add("cond", "not", "bool", "#5b8f2e", "not {a:bool}", "The opposite");
        Add("cond", "true", "bool", "#3a9a52", "True", "Always true");
        Add("cond", "false", "bool", "#3a9a52", "False", "Always false");
        Add("cond", "cam_is", "bool", "#3f8a7a", "{cam:cam} is [state:on|sending pictures|recording]", "Camera state");
        Add("cond", "target_seen", "bool", "#4a8f5e", "primary target seen", "Target is seen");
        Add("cond", "ik", "bool", "#2f8f6a", "IK solvable from {a:pose}\nto {b:pose} [way:straight line|end pose only]", "Arm can get from one pose to another");

        Add("math", "arith", "num", "#5c7f1f", "{a:num} [op:+|-|×|÷] {b:num}", "Arithmetic on two numbers");

        Add("math", "mod", "num", "#6b8f1f", "remainder of {a:num} ÷ {b:num=2}", "Division remainder");
        Add("math", "fn", "num", "#4f7f2f", "[op:round|round down|round up|absolute|square root|sin|cos|tan] {a:num}", "Function of one number");
        Add("math", "minmax", "num", "#6a7a1a", "[op:min|max] of {a:num} and {b:num}", "Smaller or larger number");
        Add("math", "random", "num", "#7a7f2a", "random from {a:num=0} to {b:num=1}", "Random number");
        Add("math", "timer", "num", "#547a3a", "timer", "Timer in seconds");
        Add("math", "timer_reset", "stmt", "#547a3a", "reset timer", "Timer reset");

        Add("var", "var", "var", "#c9562b", "<name:variable>", "A variable's value");
        Add("var", "number", "num", "#a8763e", "{v:num}", "Number");
        Add("var", "text", "text", "#8d7a55", "{v:text}", "A text on its own");
        Add("var", "none", "none", "#7a6f66", "None", "No value");
        Add("var", "join", "text", "#7d6d4c", "join {a:text} {b:text}", "Joined text");
        Add("var", "set_var", "stmt", "#c9562b", "<name:variable> → {v:any}", "Set a variable");

        Add("log", "print", "stmt", "#5f7480", "print {v:text}", "Log message");
        Add("log", "warn", "stmt", "#b7791f", "warning {v:text}", "Log warning");
        Add("log", "error", "stmt", "#b23a3a", "error {v:text}", "Log error, stops the program");

        Add("script", "run_py", "stmt", "#3572a5", "run: %file\n[wait:wait until program finishes|run independently]", "Run a Python script");

        Add("script", "py_func", "py", "#3b6f96", "%file . <fn:function> (", "Python function's result");
        Add("script", "py_call", "stmt", "#3b6f96", "call %file . <fn:function> (", "Call a Python function");

        Add("custom", "define", "hat", "#6b6f9c", "define <name:my block>", "Your own block");
        Add("custom", "call", "stmt", "#6b6f9c", "run <name:my block>", "Run your own block");
        Add("note", "comment", "stmt", "#8a8250", "# <text:comment>", "Note");
    }

    /// <summary>A block of type `give` fits an input that takes `accepts`.</summary>
    public static bool Fits(string give, string accepts) => FitsIn(give == "var" ? "py" : give, accepts);
    static bool FitsIn(string give, string accepts) => accepts switch
    {
        "path" => give == "path",
        "cam" or "look" => give == "obj",
        "aimat" => give is "obj" or "pose" or "py",
        "any" => give is not ("obj" or "path" or "stmt" or "hat"),
        "onoff" => give is "num" or "bool" or "py",
        "text" or "arg" => give is "text" or "num" or "bool" or "pose" or "joints" or "none" or "py",
        "speed" => give is "num" or "py",
        "point" => give is "pose" or "joints" or "py",
        _ => give == accepts || give == "py",
    };

    /// <summary>Sim pose and Real pose: an arm's joints as they were when the block was added or last refreshed ("q").</summary>
    public static bool ArmPose(JsonObject b) => Type(b) is "sim_pose" or "real_pose";
    public static string NoArmPose(JsonObject b) => Type(b) == "real_pose" ? "no pose stored yet: connect the robot and press ↻" : "no pose stored yet: press ↻";
    /// <summary>A pose block nothing is in yet, or an arm pose that hasn't been read.</summary>
    public static bool Unset(JsonObject b) => ArmPose(b) ? b["q"] is not JsonArray : EmptyPose(b);
    /// <summary>A pose block nothing has been put in yet: every value 0, no blocks.</summary>
    public static bool EmptyPose(JsonObject b) => Type(b) == "pose" && SlotsOf(b).All(s => Plugged(b, s.Key) == null && (Runtime.Sim.Num(SlotOf(b, s.Key)?["v"]) ?? 0) == 0);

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
                case "slot": inp[i.Key] = i.Literal ? new JsonObject { ["v"] = i.Texty ? "" : i.Def } : new JsonObject(); break;
                case "file": b[i.Key] = ""; break;
                case "menu": b[i.Key] = i.Options[0]; break;
                case "units": b["units"] = "deg"; break;
                case "name": b[i.Key] = type is "for" or "var" or "set_var" ? "i" : type is "define" or "call" ? "my block" : ""; break;
            }
        if (s.Grows != null) inp["a0"] = Blank(s);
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

    /// <summary>Only the Start block is there, without a pose of its own.</summary>
    public static bool IsEmpty(JsonObject prog) => !Stacks(prog).SelectMany(s => List(s["blocks"])).Any(b => Type(b) != "start" || Plugged(b, "pose") is JsonObject p && !Unset(p));

    public static IEnumerable<JsonObject> Stacks(JsonObject prog) => (prog?["stacks"] as JsonArray ?? new()).OfType<JsonObject>();
    public static IEnumerable<JsonObject> List(JsonNode list) => (list as JsonArray ?? new()).OfType<JsonObject>();
    public static string Type(JsonObject b) => b?["type"]?.ToString();
    public static string Id(JsonObject b) => b?["id"]?.ToString();
    public static JsonObject SlotOf(JsonObject b, string key) => (b["in"] as JsonObject)?[key] as JsonObject;
    public static JsonObject Plugged(JsonObject b, string key) => SlotOf(b, key)?["b"] as JsonObject;

    static readonly string[] Mouths = { "body", "elif", "else" };

    /// <summary>The block and everything in it.</summary>
    public static IEnumerable<JsonObject> Walk(JsonObject b)
    {
        yield return b;
        foreach (var (_, v) in (b["in"] as JsonObject ?? new()))
            if ((v as JsonObject)?["b"] is JsonObject c) foreach (var x in Walk(c)) yield return x;
        foreach (var k in Mouths)
            foreach (var c in List(b[k])) foreach (var x in Walk(c)) yield return x;
    }
    public static IEnumerable<JsonObject> WalkAll(JsonObject prog) => Stacks(prog).SelectMany(s => List(s["blocks"])).SelectMany(Walk);

    public static void FreshIds(JsonNode n)
    {
        foreach (var b in (n is JsonArray a ? List(a) : n is JsonObject o ? new[] { o } : Enumerable.Empty<JsonObject>()).SelectMany(Walk).ToList()) { b["id"] = NewId(); b.Remove("pair"); }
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
                var t = Type(b); var s = Get(Now(t));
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
        var clean = new JsonObject { ["stacks"] = outp };
        Pair(clean);
        return clean;
    }

    /// <summary>What a block of an older version is called now (CleanBlock turns it into that).</summary>
    static string Now(string type) => type == "change_var" ? "set_var" : type;

    static JsonObject CleanBlock(JsonObject b, HashSet<string> ids, int depth)
    {
        // "s to speed" was a speed until 23 Dec 2026: the block that held it becomes set move time
        if (Type(b) == "set_speed" && Type(Plugged(b, "v")) == "time_speed")
            b = new JsonObject { ["id"] = Id(b), ["type"] = "set_time", ["in"] = new JsonObject { ["t"] = SlotOf(Plugged(b, "v"), "t")?.DeepClone() } };
        // "change i by n" was a block until 23 Dec 2026: i → i + n
        if (Type(b) == "change_var")
        {
            var sum = New("arith"); sum["in"]["a"]["b"] = New("var"); sum["in"]["a"]["b"]["name"] = b["name"]?.ToString(); sum["in"]["b"] = SlotOf(b, "v")?.DeepClone() ?? new JsonObject { ["v"] = 1.0 };
            var set = New("set_var"); set["id"] = Id(b); set["name"] = b["name"]?.ToString(); set["in"]["v"]["b"] = sum; b = set;
        }
        // the real pose was a saved point until 23 Dec 2026
        if (Type(b) == "saved" && b["ref"]?.ToString() == "real") { b = (JsonObject)b.DeepClone(); b["type"] = "real_pose"; }
        // a new start block held an unread Sim pose for a while on 23 Dec 2026: its input is empty now
        if (Type(b) == "start" && Plugged(b, "pose") is JsonObject sp && Type(sp) == "sim_pose" && Unset(sp)) { b = (JsonObject)b.DeepClone(); SlotOf(b, "pose").Remove("b"); }
        var s = Get(Type(b));
        if (s == null || depth > 60) return null;
        var id = Id(b);
        if (string.IsNullOrEmpty(id) || !ids.Add(id)) { id = NewId(); ids.Add(id); }
        var o = new JsonObject { ["id"] = id, ["type"] = s.Type };
        var inp = new JsonObject();
        foreach (var i in s.Grows != null ? RowsOf(b).SelectMany(r => r) : s.Items)
            switch (i.Kind)
            {
                case "slot":
                    var src = SlotOf(b, i.Key); var slot = new JsonObject();
                    if (i.Accepts == "arg") slot["v"] = PyArg(Text(src?["v"])); else if (i.Accepts == "text") slot["v"] = Text(src?["v"]);
                    else if (i.Literal) slot["v"] = ClampInput(s.Type, i.Key, Runtime.Sim.Num(src?["v"]) ?? i.Def);
                    if (src?["b"] is JsonObject pb && Get(Type(pb)) is ProgSpec ps && Fits(ps.Out, i.Accepts) && CleanBlock(pb, ids, depth + 1) is JsonObject pc) slot["b"] = pc;
                    inp[i.Key] = slot; break;
                case "menu": var v = b[i.Key]?.ToString(); o[i.Key] = i.Options.Contains(v) ? v : i.Options[0]; break;
                case "units": o["units"] = b["units"]?.ToString() == "rad" ? "rad" : "deg"; break;
                case "name" or "file": o[i.Key] = b[i.Key]?.ToString() ?? ""; break;
            }
        o["in"] = inp;
        if (s.Grows != null) FixArgs(o);
        if (Joins(s.Type) || s.Type is "thread" or "ext") o["pair"] = b["pair"]?.ToString();
        if (s.Type == "saved") o["ref"] = b["ref"]?.ToString();
        if (s.Type == "saved" || ArmPose(o)) o["q"] = b["q"] is JsonArray q ? q.DeepClone() : null;
        if (s.Type is "obj" or "path") o["ref"] = b["ref"]?.ToString();
        foreach (var k in s.Bodies)
            o[k] = new JsonArray(List(b[k]).Where(c => Get(Now(Type(c)))?.Out == "stmt").Select(c => (JsonNode)CleanBlock(c, ids, depth + 1)).Where(c => c != null).ToArray());
        return o;
    }

    // ------------------------------------------------------------ lists of inputs that grow
    static readonly List<ProgItem> _args = new(), _points = new(), _nums = new();
    static JsonObject Blank(ProgSpec s) => s.Py ? new JsonObject { ["v"] = "" } : new JsonObject();
    static ProgItem Point(int i) { lock (_points) { while (_points.Count <= i) { _nums.Add(new ProgItem { Kind = "text", Text = $"{_nums.Count + 1}" }); _points.Add(new ProgItem { Kind = "slot", Key = "a" + _points.Count, Accepts = "point" }); } return _points[i]; } }
    static readonly ProgItem Comma = new() { Kind = "text", Text = "," }, Close = new() { Kind = "text", Text = ")" };
    static ProgItem Arg(int i) { lock (_args) { while (_args.Count <= i) _args.Add(new ProgItem { Kind = "slot", Key = "a" + _args.Count, Accepts = "arg" }); return _args[i]; } }
    static int ArgCount(JsonObject b) { int n = 0; while (SlotOf(b, "a" + n) != null) n++; return Math.Max(1, n); }

    /// <summary>The block's rows: its type's, and an input for every argument of a Python function or point of a spline.</summary>
    public static List<List<ProgItem>> RowsOf(JsonObject b)
    {
        var s = Get(Type(b));
        if (s.Type == "move_spline") return s.Rows.Concat(Enumerable.Range(0, ArgCount(b)).Select(i => { var p = Point(i); return new List<ProgItem> { _nums[i], p }; })).ToList();
        if (!s.Py) return s.Rows;
        var o = s.Rows[0].ToList();
        for (int i = 0, n = ArgCount(b); i < n; i++) { if (i > 0) o.Add(Comma); o.Add(Arg(i)); }
        o.Add(Close);
        return new() { o };
    }
    /// <summary>The variables a program has, in the order they appear.</summary>
    public static List<string> Variables(JsonObject prog) =>
        WalkAll(prog).SelectMany(b => Get(Type(b)).Items.Where(i => i.Variable).Select(i => b[i.Key]?.ToString()?.Trim())).Where(n => !string.IsNullOrEmpty(n)).Distinct().ToList();

    public static IEnumerable<ProgItem> SlotsOf(JsonObject b) => RowsOf(b).SelectMany(r => r).Where(i => i.Kind == "slot");

    /// <summary>Filled inputs move together and one blank input follows them.</summary>
    public static void FixArgs(JsonObject b)
    {
        if (b["in"] is not JsonObject inp) return;
        var full = Enumerable.Range(0, ArgCount(b)).Select(i => SlotOf(b, "a" + i)).Where(s => s != null && (s["b"] is JsonObject || Text(s["v"]).Trim() != "")).Select(s => s.DeepClone()).ToList();
        foreach (var k in inp.Select(k => k.Key).Where(k => k[0] == 'a').ToList()) inp.Remove(k);
        full.Add(Blank(Get(Type(b))));
        for (int i = 0; i < full.Count; i++) inp["a" + i] = full[i];
    }

    static readonly Regex PyNumber = new(@"^[+-]?((\d[\d_]*)(\.\d*)?|\.\d+)([eE][+-]?\d+)?$|^0[xXbBoO][\da-fA-F_]+$");
    /// <summary>A typed argument as Python reads it: numbers, True / False / None and anything in [ ], { }, ( ) or quotes stay; the rest becomes a text in quotes.</summary>
    public static string PyArg(string t)
    {
        t = (t ?? "").Trim();
        if (t == "" || t is "True" or "False" or "None") return t;
        if (PyNumber.IsMatch(t))
        {
            // Python doesn't take 007
            var m = Regex.Match(t, @"^([+-]?)0+(\d+)$");
            return m.Success ? m.Groups[1].Value + m.Groups[2].Value : t;
        }
        if (t.Length > 1 && (t[0], t[^1]) is ('[', ']') or ('{', '}') or ('(', ')') or ('\'', '\'') or ('"', '"')) return t;
        return PyText(t);
    }
    public static string PyText(string t) => "'" + t.Replace("\\", "\\\\").Replace("'", "\\'").Replace("\n", "\\n").Replace("\r", "\\r").Replace("\t", "\\t") + "'";

    /// <summary>The functions at the top level of a script: name and arguments, private ones left out.</summary>
    public static List<(string name, string args)> PyDefs(string path)
    {
        try { return Regex.Matches(File.ReadAllText(AbsPath(path)), @"^(?:async\s+)?def\s+([A-Za-z]\w*)\s*\(([^)]*)\)", RegexOptions.Multiline).Select(m => (m.Groups[1].Value, Regex.Replace(m.Groups[2].Value, @"\s+", " ").Trim())).ToList(); }
        catch { return new(); }
    }

    // ------------------------------------------------------------ threads and columns
    /// <summary>A block that leads to a stack with a head of its own.</summary>
    public static bool Joins(string type) => type is "split" or "extend";
    /// <summary>A block nothing can stand under.</summary>
    public static bool Ends(string type) => type is "stop" or "extend";
    static string HeadOf(string type) => type == "split" ? "thread" : "ext";

    /// <summary>Every list of stack blocks: the stacks and what is in mouths.</summary>
    static IEnumerable<JsonArray> Lists(JsonObject prog) =>
        Stacks(prog).Select(s => s["blocks"] as JsonArray).Concat(WalkAll(prog).SelectMany(b => Mouths.Select(k => b[k] as JsonArray))).Where(l => l != null);

    /// <summary>Keep split / extend blocks and the heads they lead to together: a new one gets its head (place: where), a head
    /// without its block goes and leaves its blocks loose, and what stands under an extend block moves to the end of its column.</summary>
    public static void Pair(JsonObject prog, Func<JsonObject, (double x, double y)> place = null)
    {
        if (prog["stacks"] is not JsonArray stacks) return;
        var from = new Dictionary<string, JsonObject>(); var heads = new Dictionary<string, JsonArray>();
        foreach (var b in WalkAll(prog).Where(b => Joins(Type(b))).ToList())
            if (b["pair"]?.ToString() is not { Length: > 0 } p || !from.TryAdd(p, b)) { p = NewId(); b["pair"] = p; from[p] = b; }
        foreach (var st in Stacks(prog).ToList())
        {
            if (st["blocks"] is not JsonArray { Count: > 0 } l || Type(l[0] as JsonObject) is not ("thread" or "ext")) continue;
            var h = (JsonObject)l[0]; var p = h["pair"]?.ToString() ?? "";
            if (from.TryGetValue(p, out var b) && HeadOf(Type(b)) == Type(h) && heads.TryAdd(p, l)) continue;
            l.RemoveAt(0);
            if (l.Count == 0) stacks.Remove(st); else st["y"] = (Runtime.Sim.Num(st["y"]) ?? 0) + 30;
        }
        int k = 0;
        foreach (var (p, b) in from)
        {
            if (heads.ContainsKey(p)) continue;
            var h = New(HeadOf(Type(b))); h["pair"] = p; var l = new JsonArray(h);
            var (x, y) = place?.Invoke(b) ?? (420 + 300 * k++, 20);
            stacks.Add(new JsonObject { ["x"] = x, ["y"] = y, ["blocks"] = l }); heads[p] = l;
        }
        foreach (var l in Lists(prog).ToList())
        {
            int i = 0; while (i < l.Count && Type(l[i] as JsonObject) != "extend") i++;
            if (i >= l.Count - 1) continue;
            var seen = new HashSet<JsonArray> { l }; var to = l;
            while (Type(to[^1] as JsonObject) == "extend" || to == l) { to = heads[(to == l ? l[i] : to[^1])["pair"].ToString()]; if (!seen.Add(to)) { to = null; break; } }
            while (to != null && l.Count > i + 1) { var b = l[i + 1]; l.RemoveAt(i + 1); to.Add(b); }
        }
        // nothing runs after a stop block: what stood under it lies loose beside
        foreach (var st in Stacks(prog).ToList())
            foreach (var l in List(st["blocks"]).SelectMany(Walk).SelectMany(b => Mouths.Select(k => b[k] as JsonArray)).Append(st["blocks"] as JsonArray).Where(l => l != null).ToList())
            {
                int i = 0; while (i < l.Count && Type(l[i] as JsonObject) != "stop") i++;
                if (i >= l.Count - 1) continue;
                var loose = new JsonArray(); while (l.Count > i + 1) { var b = l[i + 1]; l.RemoveAt(i + 1); loose.Add(b); }
                stacks.Add(new JsonObject { ["x"] = (Runtime.Sim.Num(st["x"]) ?? 0) + 260, ["y"] = (Runtime.Sim.Num(st["y"]) ?? 0) + 60 + 40 * i, ["blocks"] = loose });
            }
    }

    /// <summary>A typed text; numbers from older print blocks read as text.</summary>
    public static string Text(JsonNode v) => v == null ? "" : Runtime.Sim.Num(v) is double d && v.GetValueKind() == System.Text.Json.JsonValueKind.Number ? ProgVal.Num(d).ToString() : v.ToString();

    /// <summary>What an input that only takes blocks says while it is empty.</summary>
    public static string Needs(string accepts) => accepts switch
    {
        "pose" => "needs a pose block", "joints" => "needs a joints block", "path" => "needs a saved path: drag one in from Bookmarks", "bool" => "needs a condition block", "point" => "needs at least two poses or joints to go through",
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
            ("set_speed" or "look_at", "v") => Math.Clamp(v, 1, 100),
            ("ee", _) => v != 0 ? 1 : 0,
            ("ee_read", "n") => Math.Clamp(Math.Round(v), 1, 4),
            ("delay", "t") or ("set_time", "t") or ("wait_until", "t") => Math.Max(0, v),
            ("cam_setup", "n") => Math.Max(-1, Math.Round(v)),
            ("repeat", "n") => Math.Max(0, Math.Round(v)),
            _ => v,
        };
    }
}
