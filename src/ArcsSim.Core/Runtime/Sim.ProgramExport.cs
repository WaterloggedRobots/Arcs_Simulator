using System.Globalization;
using System.IO.Compression;
using System.Text;
using System.Text.Json.Nodes;
using System.Text.RegularExpressions;
using ArcsSim.Blocks;
using ArcsSim.MathUtil;
using ArcsSim.Robot;

namespace ArcsSim.Runtime;

/// <summary>
/// Export of a block program as a Python program that runs without the app: a zip with main.py (backend/python/program_runtime.py
/// on top, the connection and setup in the middle, the blocks as code at the bottom), its scripts, the arm's and the objects' data,
/// the baked saved paths and the app's own Python. The code is written under Sim.Lock; the zip on a thread of its own.
/// </summary>
public sealed partial class Sim
{
    /// <summary>What goes into the zip: written texts and copied files, by their name in it.</summary>
    sealed class PyPackage
    {
        public readonly SortedDictionary<string, string> Texts = new(StringComparer.Ordinal), Files = new(StringComparer.Ordinal);
        public readonly List<string> Notes = new();
        public void Note(string t) { if (!Notes.Contains(t)) Notes.Add(t); }
    }

    static JsonObject _exportState = new() { ["busy"] = false, ["seq"] = 0 };
    static readonly object _exportLock = new();
    static JsonObject ExportState() { lock (_exportLock) return (JsonObject)_exportState.DeepClone(); }

    /// <summary>Start writing the zip (path, or user_files/exports/&lt;title&gt;_python.zip). export_state tells how far it is, then the result.</summary>
    JsonObject ExportPython(string path)
    {
        JsonObject Err(string e, string block = null)
        {
            if (block != null) { _run.ClearResults(); _run.Error = e; _run.ErrorBlock = block; Version++; }
            ProgLog("error", "export: " + e, block);
            return new JsonObject { ["ok"] = false, ["error"] = e, ["block"] = block };
        }
        if (!ProgramMode) return new JsonObject { ["ok"] = false, ["error"] = "not in program mode" };
        if (EditsLocked) return new JsonObject { ["ok"] = false, ["error"] = "stop the program first" };
        lock (_exportLock) if (Truthy(_exportState["busy"])) return new JsonObject { ["ok"] = false, ["error"] = "a program is being exported already" };
        ProgHighlight(null);
        PyPackage pk;
        try { var (main, defs, heads) = ProgParts(); ProgStartQ(SimQ); pk = new PyWriter(this, main, defs, heads, ProgStartBlock()).Write(); }
        catch (ProgError e) { return Err(e.Message, e.Block); }
        catch (Exception e) when (e is IOException or UnauthorizedAccessException or InvalidOperationException) { return Err(e.Message); }
        path ??= System.IO.Path.Combine(AppPaths.EnsureDir(AppPaths.ExportsDir), SafeName(Session["title"]?.ToString() ?? "program") + "_python.zip");
        lock (_exportLock) _exportState = new JsonObject { ["busy"] = true, ["seq"] = (int)_exportState["seq"] + 1, ["part"] = 0.0 };
        new Thread(() =>
        {
            JsonObject r;
            try
            {
                bool python = WriteZip(pk, path, u => { lock (_exportLock) _exportState["part"] = u; });
                r = new JsonObject { ["ok"] = true, ["path"] = path, ["python"] = python, ["notes"] = new JsonArray(pk.Notes.Select(n => (JsonNode)n).ToArray()) };
                foreach (var n in pk.Notes) ProgLog("warning", "export: " + n);
                ProgLog("info", "program exported to " + path);
            }
            catch (Exception e)
            {
                Log.Error("python export", e); ProgLog("error", "export: " + e.Message);
                r = new JsonObject { ["ok"] = false, ["error"] = e.Message };
            }
            lock (_exportLock) { _exportState["busy"] = false; _exportState["result"] = r; }
        }) { IsBackground = true, Name = "python-export" }.Start();
        return new JsonObject { ["ok"] = true, ["path"] = path };
    }

    /// <summary>The zip, written beside its place first so a failed export leaves nothing half done. True when the app's own Python is in it.</summary>
    static bool WriteZip(PyPackage pk, string path, Action<double> part)
    {
        var py = AppPaths.BundledPythonDir; bool own = File.Exists(System.IO.Path.Combine(py, "python.exe"));
        var files = pk.Files.Select(f => (name: f.Key, src: f.Value)).ToList();
        if (own)
        {
            // the large camera libraries only go along when something can use them
            var scripts = pk.Files.Where(f => f.Key.EndsWith(".py") && !f.Key.StartsWith("runtime/")).Select(f => File.ReadAllText(f.Value)).ToList();
            bool cams = pk.Files.ContainsKey("runtime/webcam_proc.py");
            bool Uses(string module) => cams || scripts.Any(s => s.Contains(module));
            var skip = new List<string>();
            if (!Uses("cv2")) skip.AddRange(new[] { "Lib/site-packages/cv2/", "Lib/site-packages/opencv_python" });
            if (!scripts.Any(s => s.Contains("pyorbbecsdk"))) skip.AddRange(new[] { "Lib/site-packages/pyorbbecsdk" });
            if (!scripts.Any(s => s.Contains("pyrealsense2"))) skip.AddRange(new[] { "Lib/site-packages/pyrealsense2" });
            foreach (var f in Directory.EnumerateFiles(py, "*", SearchOption.AllDirectories))
            {
                var rel = System.IO.Path.GetRelativePath(py, f).Replace('\\', '/');
                if (rel.Contains("__pycache__/") || skip.Any(s => rel.StartsWith(s, StringComparison.OrdinalIgnoreCase))) continue;
                files.Add(("python/" + rel, f));
            }
        }
        var tmp = path + ".part"; const string top = "";
        try
        {
            using (var zip = new ZipArchive(File.Create(tmp), ZipArchiveMode.Create))
            {
                foreach (var (name, text) in pk.Texts)
                {
                    using var s = zip.CreateEntry(top + name).Open();
                    s.Write(new UTF8Encoding(false).GetBytes(name.EndsWith(".bat") ? text.Replace("\n", "\r\n") : text));
                }
                double all = Math.Max(1, files.Sum(f => new FileInfo(f.src).Length)), done = 0;
                foreach (var (name, src) in files)
                {
                    zip.CreateEntryFromFile(src, top + name, CompressionLevel.Fastest);
                    done += new FileInfo(src).Length; part(done / all);
                }
            }
            File.Move(tmp, path, true);
        }
        catch { try { File.Delete(tmp); } catch { } throw; }
        return own;
    }

    /// <summary>The program's parts, checked: the blocks under Start, the user's own blocks, and the threads and columns by their pair.</summary>
    (List<JsonObject> main, Dictionary<string, List<JsonObject>> defs, Dictionary<string, List<JsonObject>> heads) ProgParts()
    {
        var stacks = ProgBlocks.Stacks(ProgDoc).Select(s => ProgBlocks.List(s["blocks"]).Select(b => (JsonObject)b.DeepClone()).ToList()).ToList();
        var begin = stacks.FirstOrDefault(s => ProgBlocks.Type(s[0]) == "start"); var main = begin?.Skip(1).ToList();
        if (main == null || main.Count == 0) throw new ProgError(null, "put blocks under Start first");
        var defs = new Dictionary<string, List<JsonObject>>();
        foreach (var s in stacks.Where(s => ProgBlocks.Type(s[0]) == "define"))
            if (!defs.TryAdd(s[0]["name"]?.ToString() ?? "", s.Skip(1).ToList())) throw new ProgError(ProgBlocks.Id(s[0]), $"\"{s[0]["name"]}\" is defined twice");
        var heads = stacks.Where(s => ProgBlocks.Type(s[0]) is "thread" or "ext").ToDictionary(s => s[0]["pair"]?.ToString() ?? "", s => s.Skip(1).ToList());
        CheckProgram(begin[0], main, defs, heads);
        return (main, defs, heads);
    }

    /// <summary>Writes the blocks as Python and collects what they need. Call under Sim.Lock.</summary>
    sealed class PyWriter
    {
        readonly Sim _s; readonly JsonObject _start; readonly List<JsonObject> _main; readonly Dictionary<string, List<JsonObject>> _defs, _heads;
        readonly PyPackage _pk = new();
        readonly HashSet<string> _taken;                                     // names main.py uses already
        readonly Dictionary<string, string> _names = new();                  // "var:i", "def:my block", "cam:<id>", "py:<path>" ... -> its Python name
        readonly List<(string name, List<JsonObject> blocks, string says)> _functions = new();
        readonly List<string> _setup = new(); readonly SortedDictionary<int, string> _cams = new();   // cameras in the order they were added to the scene
        readonly Dictionary<string, JsonObject> _objects = new(), _points = new();   // by the name main.py knows them by
        readonly Dictionary<string, string> _dirs = new();                   // a script's folder on this PC -> its folder in the zip
        bool _primary, _fractions;

        public PyWriter(Sim s, List<JsonObject> main, Dictionary<string, List<JsonObject>> defs, Dictionary<string, List<JsonObject>> heads, JsonObject start)
        {
            _s = s; _main = main; _start = start; _defs = defs; _heads = heads;
            _taken = new("False None True and as assert async await break class continue def del elif else except finally for from global if import in is lambda nonlocal not or pass raise return try while with yield abs int float str list min max round range print input len any all sum type map set dict open sorted zip next iter id vars object program problem i_".Split(' '));
            foreach (Match m in Regex.Matches(Runtime, @"^(?:(?:def|class)\s+(\w+)|(\w+)\s*=|import\s+(\w+)(?:\s+as\s+(\w+))?)", RegexOptions.Multiline))
                _taken.Add(m.Groups.Values.Skip(1).Last(g => g.Success).Value);
            foreach (var n in new[] { "robot", "ROBOT_IP", "ROBOT_PORT", "ROBOT_USER", "ROBOT_PASSWORD" }) _taken.Add(n);
        }

        static string _runtime;
        static string Runtime => _runtime ??= File.ReadAllText(System.IO.Path.Combine(AppPaths.PythonDir, "program_runtime.py")).Replace("\r\n", "\n");

        // ------------------------------------------------------------ names and numbers
        static string R(double v) => v == Math.Floor(v) && Math.Abs(v) < 1e15 ? v.ToString("0", CultureInfo.InvariantCulture) : v.ToString("R", CultureInfo.InvariantCulture).Replace("E", "e");
        static string Q(string t) => t.Contains('"') ? ProgBlocks.PyText(t) : "\"" + ProgBlocks.PyText(t)[1..^1].Replace("\\'", "'") + "\"";

        /// <summary>A Python name for something of the program's, the same one every time.</summary>
        string Name(string kind, string key, string wanted)
        {
            if (_names.TryGetValue(kind + ":" + key, out var got)) return got;
            var n = Regex.Replace((wanted ?? "").Trim(), @"[^\p{L}\p{Nd}_]+", "_").Trim('_').Normalize(NormalizationForm.FormKC);
            if (kind != "var") n = n.ToLowerInvariant();
            if (n == "") n = kind; if (char.IsDigit(n[0])) n = kind + "_" + n;
            if (_taken.Contains(n)) n += kind switch { "var" => "_value", "def" => "_block", "py" => "_script", _ => "_" + kind };
            var o = n; for (int i = 2; !_taken.Add(o); i++) o = n + "_" + i;
            return _names[kind + ":" + key] = o;
        }
        string Var(JsonObject b, string key = "name") => Name("var", b[key]?.ToString() ?? "", b[key]?.ToString());

        /// <summary>A name in quotes for an object, a point or a path; two of the same name get a number.</summary>
        readonly Dictionary<string, string> _labels = new(); readonly HashSet<string> _labelled = new();
        string Label(string kind, string key, string wanted)
        {
            if (_labels.TryGetValue(kind + ":" + key, out var got)) return got;
            var o = wanted; for (int i = 2; !_labelled.Add(kind + ":" + o.ToLowerInvariant()); i++) o = wanted + " " + i;
            return _labels[kind + ":" + key] = o;
        }

        // ------------------------------------------------------------ values
        /// <summary>What is in an input, as Python. inner: inside another sum or condition, so it may need brackets.</summary>
        string In(JsonObject b, string key, bool inner = false)
        {
            var item = ProgBlocks.SlotsOf(b).First(i => i.Key == key);
            if (ProgBlocks.Plugged(b, key) is JsonObject p)
            {
                var x = Value(p, inner);
                return item.Accepts is "num" or "speed" && Loose(p) ? $"number({x})" : x;
            }
            if (item.Accepts == "text") return Q(ProgBlocks.Text(ProgBlocks.SlotOf(b, key)?["v"]));
            return R(Num(ProgBlocks.SlotOf(b, key)?["v"]) ?? item.Def);
        }

        /// <summary>It may not be a number: a Python function's result, or a variable that is given something else somewhere.</summary>
        bool Loose(JsonObject p) => ProgBlocks.Get(ProgBlocks.Type(p)).Py || ProgBlocks.Type(p) == "var" && _loose.Contains(p["name"]?.ToString() ?? "");
        readonly HashSet<string> _loose = new();
        void FindLoose(List<JsonObject> all)
        {
            var sets = all.Where(b => ProgBlocks.Type(b) == "set_var" && ProgBlocks.Plugged(b, "v") != null).ToList(); int n;
            do
            {
                n = _loose.Count;
                foreach (var b in sets) { var p = ProgBlocks.Plugged(b, "v"); var o = ProgBlocks.Get(ProgBlocks.Type(p)).Out; if (o is not ("num" or "bool" or "var") || Loose(p)) _loose.Add(b["name"]?.ToString() ?? ""); }
            } while (_loose.Count > n);
        }

        string Six(JsonObject b, params string[] keys) => string.Join(", ", keys.Select(k => In(b, k))) + (b["units"]?.ToString() == "rad" ? ", unit=\"rad\"" : "");
        string Joints(JsonObject b) => $"joints({Six(b, "j1", "j2", "j3", "j4", "j5", "j6")})";

        string Value(JsonObject b, bool inner = false)
        {
            string Op(string x) => inner ? "(" + x + ")" : x;
            var op = b["op"]?.ToString();
            switch (ProgBlocks.Type(b))
            {
                case "true": return "True";
                case "false": return "False";
                case "target_seen": _primary = true; return "target_seen()";
                case "not": return Op("not " + In(b, "a", true));
                case "logic": return Op($"{In(b, "a", true)} {(op == "or" ? "or" : "and")} {In(b, "b", true)}");
                case "cam_is":
                {
                    var v = Camera(RefIn(b, "cam")); var st = b["state"]?.ToString();
                    if (v == null) { _pk.Note("the Sim Arm Cursor's camera is a simulated view: its state is fixed in the export"); return st == "on" ? "True" : "False"; }
                    return v + (st switch { "recording" => ".is_recording()", "sending pictures" => ".is_sending()", _ => ".is_on()" });
                }
                case "ik": return $"robot.ik_solvable({In(b, "a")}, {In(b, "b")}{(b["way"]?.ToString() == "end pose only" ? ", line=False" : "")})";
                case "is_moving": return "robot.is_moving()";
                case "timer": return "timer()";
                case "cmp":
                {
                    string x = In(b, "a", true), y = In(b, "b", true);
                    if (op is "=" or "≠") { var eq = $"same({In(b, "a")}, {In(b, "b")})"; return op == "=" ? eq : Op("not " + eq); }
                    string Num1(string k) => ProgBlocks.Plugged(b, k) is JsonObject p && Loose(p) ? $"number({In(b, k)})" : In(b, k, true);
                    x = Num1("a"); y = Num1("b");
                    if (!_fractions) return Op($"{x} {op switch { "≤" => "<=", "≥" => ">=", _ => op }} {y}");
                    // counted in fractions: 0.1 + 0.2 is 0.3
                    return op switch { "<" => $"less({x}, {y})", ">" => $"less({y}, {x})", "≤" => Op($"not less({y}, {x})"), _ => Op($"not less({x}, {y})") };
                }
                case "arith": return Op($"{In(b, "a", true)} {op switch { "×" => "*", "÷" => "/", _ => op }} {In(b, "b", true)}");
                case "mod": return Op($"{In(b, "a", true)} % {In(b, "b", true)}");
                case "fn":
                {
                    var x = In(b, "a");
                    return op switch { "round down" => $"math.floor({x})", "round up" => $"math.ceil({x})", "absolute" => $"abs({x})", "square root" => $"math.sqrt({x})", "sin" or "cos" or "tan" => $"math.{op}(math.radians({x}))", _ => $"rounded({x})" };
                }
                case "minmax": return $"{(op == "max" ? "max" : "min")}({In(b, "a")}, {In(b, "b")})";
                case "random": return $"random_number({In(b, "a")}, {In(b, "b")})";
                case "pose_part": return $"pose_value({In(b, "p")}, \"{b["part"]}\")";
                case "joint_part": return $"joint_value({In(b, "q")}, {(b["part"]?.ToString() ?? "J1")[1]})";
                case "var": return Var(b);
                case "none": return "None";
                case "number": return In(b, "v", inner);
                case "text": return In(b, "v");
                case "join": return $"join({In(b, "a")}, {In(b, "b")})";
                case "ee_read": return $"robot.output({In(b, "n")})";
                case "pose": return $"pose({Six(b, "x", "y", "z", "rx", "ry", "rz")})";
                case "joints": return Joints(b);
                case "joint_pose": return $"robot.joints_to_pose({Joints(b)})";
                case "pose_joints": return $"robot.pose_to_joints({In(b, "p")})";
                case "offset": return $"robot.offset_pose({In(b, "a")}, {In(b, "b")}, \"{(b["frame"]?.ToString() == "tool" ? "tool" : "base")}\")";
                case "offset_joints": return $"robot.offset_joints({In(b, "a")}, {In(b, "b")})";
                case "cur": return "robot.read_pose()";
                case "target": _primary = true; return "primary_target()";
                case "saved" or "sim_pose" or "real_pose": return Point(b);
                case "py_func" or "py_call": return Function(b);
            }
            throw new ProgError(ProgBlocks.Id(b), "this block can't be exported");
        }

        string Point(JsonObject b)
        {
            var rid = b["ref"]?.ToString();
            bool arm = ProgBlocks.ArmPose(b);
            var rec = _s.ListSimPoses().OfType<JsonObject>().FirstOrDefault(p => p["id"]?.ToString() == rid);
            var q = Arr(rec?["q"]) ?? Arr(b["q"]);
            if (q == null || q.Length < _s.Kin.Dof) throw new ProgError(ProgBlocks.Id(b), arm ? ProgBlocks.NoArmPose(b) : "this saved point is gone");
            var n = Label("point", rid ?? ProgBlocks.Id(b), arm ? ProgBlocks.Type(b) == "sim_pose" ? "Sim pose" : "Real pose" : (rec?["name"] ?? b["label"])?.ToString() is { Length: > 0 } l ? l : "point");
            _points[n] = new JsonObject { ["q"] = Nums(q.Take(_s.Kin.Dof)) };
            return $"point({Q(n)})";
        }

        string Function(JsonObject b)
        {
            var file = Script(ProgBlocks.AbsPath(b["path"].ToString()), "scripts");
            bool first = !_names.ContainsKey("py:" + file);
            var m = Name("py", file, System.IO.Path.GetFileNameWithoutExtension(file));
            if (first) _setup.Add($"{m} = load_script({Q(file)})");
            var args = new List<string>();
            foreach (var a in ProgBlocks.SlotsOf(b))
                if (ProgBlocks.Plugged(b, a.Key) is JsonObject p) args.Add(Value(p));
                else if (ProgBlocks.PyArg(ProgBlocks.Text(ProgBlocks.SlotOf(b, a.Key)?["v"])) is { Length: > 0 } t) args.Add(t);
            return $"{m}.{b["fn"]}({string.Join(", ", args)})";
        }

        // ------------------------------------------------------------ files
        /// <summary>Put a script in the zip with what it uses from its own folder: modules it imports and files it names. Gives its path there.</summary>
        string Script(string path, string into)
        {
            path = System.IO.Path.GetFullPath(path);
            var dir = System.IO.Path.GetDirectoryName(path);
            if (!_dirs.TryGetValue(dir, out var to))
            {
                to = into; for (int i = 2; _dirs.ContainsValue(to); i++) to = into + "_" + i;
                _dirs[dir] = to;
            }
            Take(path);
            return to + "/" + System.IO.Path.GetFileName(path);

            void Take(string f)
            {
                var name = to + "/" + System.IO.Path.GetRelativePath(dir, f).Replace('\\', '/');
                if (!_pk.Files.TryAdd(name, f) || !f.EndsWith(".py", StringComparison.OrdinalIgnoreCase)) return;
                var text = File.ReadAllText(f);
                foreach (var g in Directory.EnumerateFiles(dir))
                {
                    var n = System.IO.Path.GetFileName(g); var stem = System.IO.Path.GetFileNameWithoutExtension(g);
                    if (text.Contains(n) || n.EndsWith(".py", StringComparison.OrdinalIgnoreCase) && Imports(text, stem)) Take(g);
                }
                foreach (var d in Directory.EnumerateDirectories(dir))
                {
                    var n = System.IO.Path.GetFileName(d);
                    if (n.StartsWith('.') || n == "__pycache__" || !Imports(text, n) && !Regex.IsMatch(text, @"['""/\\]" + Regex.Escape(n) + @"['""/\\]")) continue;
                    foreach (var g in Directory.EnumerateFiles(d, "*", SearchOption.AllDirectories)) if (!g.Contains("__pycache__")) Take(g);
                }
            }
            static bool Imports(string text, string module) => Regex.IsMatch(text, @"^\s*(?:from\s+\.?" + Regex.Escape(module) + @"\b|from\s+\.\s+import\b.*\b" + Regex.Escape(module) + @"\b|import\b[^#\n]*\b" + Regex.Escape(module) + @"\b)", RegexOptions.Multiline);
        }

        // ------------------------------------------------------------ cameras and objects
        /// <summary>The camera's variable, or null for the sim arm's own view, which isn't there outside the app.</summary>
        string Camera(string r)
        {
            if (r.Split('@')[0] == "sim") return null;
            var id = r.Split('#')[0]; var key = "cam:" + id;
            if (_names.TryGetValue(key, out var got)) return got;
            var o = _s.FindObject(id); var cam = (JsonObject)o["camera"]; var kind = CamType(cam); if (kind == "cv") kind = "opencv";
            var name = Object(o); var v = Name("cam", id, o["name"]?.ToString());
            int dev = (int)(Num(cam["cv_index"]) ?? (kind == "webcam" ? 0 : -1));
            string script = kind == "opencv" ? _s.ResolveScript(cam) : "";
            if (script == null) _pk.Note($"{name}: its camera script wasn't found");
            bool on = cam["enabled"] is not JsonNode en || Truthy(en);
            _cams[_s.Objects.IndexOf(o)] = $"{v} = Camera({Q(name)}, \"{kind}\"" + (kind == "sim" ? "" : $", device={dev}") + (string.IsNullOrEmpty(script) ? "" : $", script={Q(Script(script, "cam_scripts"))}") + (on ? "" : ", enabled=False") + Inputs() + ")";
            return v;

            string Inputs()
            {
                var typed = kind == "opencv" ? (cam["inputs"] as JsonObject ?? new()).Select(k => $"{Q(k.Key)}: {ProgBlocks.PyArg(k.Value?.ToString())}").ToList() : new();
                return typed.Count == 0 ? "" : ", inputs={" + string.Join(", ", typed) + "}";
            }
        }

        /// <summary>The object's name in data/objects.json.</summary>
        string Object(JsonObject o)
        {
            var n = Label("obj", o["id"].ToString(), o["name"]?.ToString() ?? "object");
            if (_objects.ContainsKey(n)) return n;
            bool onArm = false; var up = o;
            for (int i = 0; i < 50 && up?["parent_id"]?.ToString() is { Length: > 0 } p; i++)
            {
                if (p == "sim" || p.StartsWith("sim@") || p.StartsWith("sim_cursor")) { onArm = true; break; }
                up = _s.FindObject(p.Split('#')[0]);
            }
            var w = _s.ObjWorld(o);
            _objects[n] = new JsonObject { ["on_arm"] = onArm, ["matrix"] = Matrix(onArm ? _s.SimEe.Inverse() * w : w) };
            return n;
        }

        static JsonArray Nums(IEnumerable<double> v) => new(v.Select(x => (JsonNode)Math.Round(x, 9)).ToArray());
        static JsonArray Matrix(Pose p)
        {
            var m = p.Q.ToMatrix();
            return new JsonArray(Enumerable.Range(0, 4).Select(i => (JsonNode)(i == 3 ? Nums(new double[] { 0, 0, 0, 1 }) : Nums(new[] { m[i, 0], m[i, 1], m[i, 2], i == 0 ? p.P.X : i == 1 ? p.P.Y : p.P.Z }))).ToArray());
        }

        // ------------------------------------------------------------ blocks
        /// <summary>The lines of a list of blocks. step: what the "for" loop around them adds after each round.</summary>
        void Lines(List<string> o, IEnumerable<JsonObject> list, string pad, string step)
        {
            int n0 = o.Count;
            void L(string t) => o.Add(pad + t);
            void Body(string key, JsonObject b, string st) { int n = o.Count; Lines(o, ProgBlocks.List(b[key]), pad + "    ", st); if (o.Skip(n).All(l => l.TrimStart().StartsWith('#'))) o.Add(pad + "    pass"); }
            // a loop that never waits still has to let the threads and a stop in
            void Turn(JsonObject b) { if (!ProgBlocks.List(b["body"]).Any(x => ProgBlocks.Type(x) is "delay" or "wait_until" || IsMove(ProgBlocks.Type(x)) && !GoesOn(x))) o.Add(pad + "    wait(0)"); }
            foreach (var b in list)
            {
                var id = ProgBlocks.Id(b); var type = ProgBlocks.Type(b);
                string on = GoesOn(b) ? ", wait=False" : "";
                switch (type)
                {
                    case "move": L($"robot.move({In(b, "pose")}{on})"); break;
                    case "movej": L($"robot.move_joints({In(b, "q")}{on})"); break;
                    case "move_arc": L($"robot.move_arc({In(b, "via")}, {In(b, "to")}{on})"); break;
                    case "move_spline": L($"robot.move_spline({string.Join(", ", ProgBlocks.SlotsOf(b).Where(s => ProgBlocks.Plugged(b, s.Key) != null).Select(s => In(b, s.Key)))}{on})"); break;
                    case "move_path": L($"robot.move_path({Q(Path(id, RefOf(b, "p")))}{on})"); break;
                    case "interrupt": L("robot.interrupt()"); break;
                    case "delay": L($"wait({In(b, "t")})"); break;
                    case "set_speed": L($"robot.set_speed({In(b, "v")})"); break;
                    case "set_time": L($"robot.set_move_time({In(b, "t")})"); break;
                    case "ee": L($"robot.set_outputs({In(b, "s1")}, {In(b, "s2")}, {In(b, "s3")}, {In(b, "s4")})"); break;
                    case "look_at": Look(b, L); break;
                    case "look_off":
                        if (RefIn(b, "who").Split('@')[0] == "sim") L("robot.stop_looking()"); else Gimbal(b, L);
                        break;
                    case "if": L($"if {In(b, "c")}:"); Body("body", b, step); break;
                    case "ifelse": L($"if {In(b, "c")}:"); Body("body", b, step); L("else:"); Body("else", b, step); break;
                    case "try": L("try:"); Body("body", b, step); L("except Exception as problem:"); L("    failed(problem)"); Lines(o, ProgBlocks.List(b["else"]), pad + "    ", step); break;
                    case "ifelif": L($"if {In(b, "c")}:"); Body("body", b, step); L($"elif {In(b, "c2")}:"); Body("elif", b, step); L("else:"); Body("else", b, step); break;
                    case "while": L($"while {In(b, "c")}:"); Turn(b); Body("body", b, null); break;
                    case "repeat":
                    {
                        var n = In(b, "n"); if (ProgBlocks.Plugged(b, "n") != null) n = $"rounded({n})";
                        L($"for _ in range({n}):"); Body("body", b, null); break;
                    }
                    case "for":
                    {
                        var v = Var(b, "var"); var add = $"{v} += {In(b, "s")}";
                        L($"{v} = {In(b, "a")}"); L($"while {In(b, "c")}:"); Turn(b); Body("body", b, add);
                        if (o[^1] == pad + "    pass") o.RemoveAt(o.Count - 1);
                        o.Add(pad + "    " + add); break;
                    }
                    case "break": L("break"); break;
                    case "continue": if (step != null) L(step); L("continue"); break;
                    case "pass": L("pass"); break;
                    case "wait_until": L($"wait_until(lambda: {In(b, "c")}, timeout={In(b, "t")})"); break;
                    case "wait_go": L("wait_for_continue()"); break;
                    case "stop": L("stop_here()"); break;
                    case "timer_reset": L("reset_timer()"); break;
                    case "set_var": L($"{Var(b)} = {In(b, "v")}"); break;
                    case "print": L($"log({In(b, "v")})"); break;
                    case "warn": L($"warn({In(b, "v")})"); break;
                    case "error": L($"error({In(b, "v")})"); break;
                    case "run_py": L($"run_script({Q(Script(ProgBlocks.AbsPath(b["path"].ToString()), "scripts"))}{(b["wait"]?.ToString() == "run independently" ? ", wait_for_it=False" : "")})"); break;
                    case "py_call": L(Function(b)); break;
                    case "comment": foreach (var t in (b["text"]?.ToString() ?? "").Split('\n')) L("# " + t.Trim('\r')); break;
                    case "extend":
                        o.Add(""); L("# next column"); Lines(o, _heads[b["pair"].ToString()], pad, step); break;
                    case "split": L($"start_thread({Func("thread", b["pair"].ToString(), "thread 1", _heads[b["pair"].ToString()], "Runs beside the main program.")})"); break;
                    case "call":
                    {
                        var n = b["name"]?.ToString() ?? "";
                        L($"{Func("def", n, n, _defs[n], null)}()"); break;
                    }
                    default: CameraBlock(b, type, L); break;
                }
            }
        }

        void Look(JsonObject b, Action<string> L)
        {
            if (RefIn(b, "who").Split('@')[0] != "sim") { Gimbal(b, L); return; }
            var at = ProgBlocks.Plugged(b, "at"); string to;
            if (ProgBlocks.Type(at) == "target") { _primary = true; to = "\"primary target\""; }
            else if (ProgBlocks.Type(at) == "obj") to = Q(Object(_s.FindObject(at["ref"].ToString().Split('#')[0])));
            else to = Value(at);
            L($"robot.look_at({to}, {In(b, "v")})");
        }

        void Gimbal(JsonObject b, Action<string> L)
        {
            var name = _s.ProgObjectName(RefIn(b, "who"));
            L($"# {name}: gimbals aren't part of the export, this Look At block is left out");
            _pk.Note($"gimbals aren't part of the export: the Look At blocks of {name} are left out");
        }

        void CameraBlock(JsonObject b, string type, Action<string> L)
        {
            var v = Camera(RefIn(b, "cam"));
            if (v == null)
            {
                L("# the Sim Arm Cursor's camera is a simulated view: this block is left out");
                _pk.Note("the Sim Arm Cursor's camera is a simulated view: its blocks are left out");
                return;
            }
            switch (type)
            {
                case "photo": L($"{v}.take_photo()"); break;
                case "rec_start": L($"{v}.start_recording()"); break;
                case "rec_stop": L($"{v}.stop_recording()"); break;
                case "cam_on": L($"{v}.enable()"); break;
                case "cam_off": L($"{v}.disable()"); break;
                case "cam_script": L($"{v}.use_script({Q(Script(ProgBlocks.AbsPath(b["path"].ToString()), "cam_scripts"))})"); break;
                case "cam_setup": L($"{v}.set_up(\"{b["kind"]?.ToString() switch { "Sony" => "sony", "OpenCV script" => "opencv", _ => "webcam" }}\", device={In(b, "n")})"); break;
                default: throw new ProgError(ProgBlocks.Id(b), "this block can't be exported");
            }
        }

        string Path(string block, string pid)
        {
            var rec = _s.SavedPath(pid);
            if (_labels.TryGetValue("path:" + pid, out var got)) return got;
            var n = Label("path", pid, SafeName(rec["name"]?.ToString() is { Length: > 0 } l ? l : "path"));
            PathRun p;
            try { p = _s.BakeSavedPath(rec); } catch (InvalidOperationException e) { throw new ProgError(block, e.Message); }
            if (p.TooFast != null) _pk.Note($"{p.Name} is too fast for the arm: the exported program stops there");
            var (dt, pts) = RobotArcs.BufferPoints(p.S.Select(x => x.q).ToList(), p.S.Select(x => x.t).ToList(), _s.Robot.SmoothBuffer);
            _pk.Texts[$"data/paths/{n}.json"] = "{\"dt\": " + R(dt) + ", \"too_fast\": " + (p.TooFast == null ? "null" : JsonValue.Create(p.TooFast).ToJsonString())
                + ", \"joints\": [\n" + string.Join(",\n", pts.Select(q => "[" + string.Join(", ", q.Select(x => Math.Round(x, 7).ToString(CultureInfo.InvariantCulture))) + "]")) + "\n]}\n";
            return n;
        }

        /// <summary>A function of the program's: its name; the code is written once everything that calls it is known.</summary>
        string Func(string kind, string key, string wanted, List<JsonObject> blocks, string says)
        {
            bool first = !_names.ContainsKey(kind + ":" + key);
            if (first && kind == "thread") { int i = 1; while (_taken.Contains("thread_" + i)) i++; wanted = "thread_" + i; }
            var n = Name(kind, key, wanted);
            if (first) _functions.Add((n, blocks, says));
            return n;
        }

        /// <summary>The variables a function's blocks set: Python has to be told they are the program's, not the function's own.</summary>
        IEnumerable<string> Sets(IEnumerable<JsonObject> blocks) => blocks.SelectMany(ProgBlocks.Walk).SelectMany(b => ProgBlocks.Type(b) switch
        {
            "set_var" => new[] { Var(b) }, "for" => new[] { Var(b, "var") }, "extend" => Sets(_heads[b["pair"].ToString()]), _ => Array.Empty<string>(),
        }).Distinct();

        // ------------------------------------------------------------ main.py
        public PyPackage Write()
        {
            _fractions = _main.Concat(_defs.Values.Concat(_heads.Values).SelectMany(l => l)).SelectMany(ProgBlocks.Walk)
                .Any(b => ProgBlocks.Type(b) is "for" or "set_var" or "arith" or "number" or "cmp"
                    && ProgBlocks.SlotsOf(b).Any(s => ProgBlocks.Plugged(b, s.Key) == null && Num(ProgBlocks.SlotOf(b, s.Key)?["v"]) is double v && v != Math.Floor(v)));
            FindLoose(_main.Concat(_defs.Values.Concat(_heads.Values).SelectMany(l => l)).SelectMany(ProgBlocks.Walk).ToList());
            // variables keep the names they have in the blocks, so they choose first
            foreach (var b in _main.Concat(_defs.Values.Concat(_heads.Values).SelectMany(l => l)).SelectMany(ProgBlocks.Walk))
                if (ProgBlocks.Type(b) is "set_var" or "var") Var(b); else if (ProgBlocks.Type(b) == "for") Var(b, "var");

            var code = new List<string>();
            var body = new List<string>();
            var start = _s.SimTrack;
            if (Truthy(start["added"]) && Truthy(start["on"]) && start["name"]?.ToString() is { Length: > 0 } n)
            {
                bool prim = IsPrimary(n); _primary |= prim;
                var o = prim ? null : _s.FindObject(n) ?? _s.Objects.FirstOrDefault(x => x["name"]?.ToString() == n);
                if (prim || o != null) { body.Add("    # the Sim Arm Cursor's Look At component is on"); body.Add($"    robot.look_at({(prim ? "\"primary target\"" : Q(Object(o)))}, None)"); }
            }
            body.Insert(0, $"    robot.start_at({In(_start, "pose")})");
            Lines(body, _main, "    ", null);
            for (int i = 0; i < _functions.Count; i++)   // writing one can add more
            {
                var (name, blocks, says) = _functions[i];
                var f = new List<string>(); Lines(f, blocks, "    ", null);
                code.Add($"def {name}():"); if (says != null) code.Add($"    \"\"\"{says}\"\"\"");
                if (Sets(blocks).ToList() is { Count: > 0 } g) code.Add("    global " + string.Join(", ", g));
                if (f.All(l => l.Trim() == "" || l.TrimStart().StartsWith('#')) && says == null) f.Add("    pass");
                code.AddRange(f); code.Add(""); code.Add("");
            }
            code.Add("def program():");
            if (Sets(_main).ToList() is { Count: > 0 } gm) code.Add("    global " + string.Join(", ", gm));
            code.AddRange(body);
            if (body.All(l => l.Trim() == "" || l.TrimStart().StartsWith('#'))) code.Add("    pass");
            code.Add(""); code.Add(""); code.Add("if __name__ == \"__main__\":"); code.Add("    run(program)");

            // the primary target comes from the camera scripts, in the order the app asks them
            if (_primary)
            {
                var cams = _s.Objects.Where(o => o["camera"] is JsonObject c && CamType(c) is "cv" or "opencv" && (c["enabled"] is not JsonNode en || Truthy(en))).ToList();
                foreach (var o in cams) Camera(o["id"].ToString());
                if (cams.Count == 0 && !_names.Keys.Any(k => k.StartsWith("cam:"))) _pk.Note("no camera script is on, so nothing reports a primary target");
            }

            Data(); Files();
            var bar = "# " + new string('=', 102);
            var title = _s.Session["title"]?.ToString() ?? "program";
            var top = "\"\"\"" + title.Replace("\\", " ").Replace("\"", "'") + "\n\nA block program from the ARCS Simulator, exported on " + DateTime.Now.ToString("d MMMM yyyy", CultureInfo.InvariantCulture)
                + ".\nRun it with run.bat, or: python main.py [--simulate] [--yes]\n  --simulate   without a robot: the moves are only timed\n  --yes        don't ask before the arm starts moving\nCtrl+C stops the arm at once and powers it off. It doesn't replace the red button on the teach pendant.\n\"\"\"\n";
            var mid = new List<string>
            {
                "", "", bar, "# 2. CONNECTION AND SETUP, as set in the app. In data: the arm's model and speeds (robot.json), objects, points, saved paths.", bar,
                $"ROBOT_IP = {Q(_s.Robot.Ip)}", $"ROBOT_PORT = {_s.Robot.Port}", $"ROBOT_USER = {Q(_s.Robot.User)}", $"ROBOT_PASSWORD = {Q(_s.Robot.Pwd)}", "",
                "robot = Robot(ROBOT_IP, ROBOT_PORT, ROBOT_USER, ROBOT_PASSWORD)",
            };
            if (_cams.Count + _setup.Count > 0) { mid.Add(""); mid.AddRange(_cams.Values); mid.AddRange(_setup); }
            mid.AddRange(new[] { "", "", bar, "# 3. THE PROGRAM: one line for each block.", bar });
            _pk.Texts["main.py"] = top + Runtime.TrimEnd() + "\n" + string.Join("\n", mid) + "\n" + string.Join("\n", code) + "\n";
            return _pk;
        }

        void Data()
        {
            var k = _s.Kin; var po = Arr(_s.SimTrack["pos_offset"]) ?? new double[3]; var ro = Arr(_s.SimTrack["offset"]) ?? new double[3];
            var limits = k.MovingIndex.Length;
            if (limits != 6) throw new ProgError(null, "only six-axis arms can be exported");
            string J(JsonNode n) => n.ToJsonString();
            _pk.Texts["data/robot.json"] = "{\n" + string.Join(",\n", new[]
            {
                $" \"model\": {J(JsonValue.Create(_s.ModelId ?? ""))}",
                " \"base\": " + J(Matrix(k.Base)),
                " \"chain\": [\n" + string.Join(",\n", k.Chain.Select(c => "  {\"axis\": " + (c.Moving ? J(Nums(new[] { c.Axis.X, c.Axis.Y, c.Axis.Z })) : "null") + ", \"origin\": " + J(Matrix(c.Origin)) + "}")) + "\n ]",
                " \"lower\": " + J(Nums(k.Lower)), " \"upper\": " + J(Nums(k.Upper)),
                " \"start\": " + J(Nums(_s.SimQ.Take(6))),
                " \"max_mps\": " + R(ProgMove.MaxMps),
                " \"vmax\": " + J(Nums(_s.VmaxRad)), " \"amax\": " + J(Nums(_s.AmaxRad)),
                " \"look\": {\"offset\": " + J(Nums(ro)) + ", \"position\": " + J(Nums(new[] { po[0], po[1], po[2] + _s.CursorOffset }))
                    + "}",
            }) + "\n}\n";
            string List(IEnumerable<(string name, JsonNode v)> l) => "{\n" + string.Join(",\n", l.Select(x => " " + J(JsonValue.Create(x.name)) + ": " + J(x.v))) + "\n}\n";
            if (_objects.Count > 0) _pk.Texts["data/objects.json"] = List(_objects.Select(o => (o.Key, (JsonNode)o.Value)));
            if (_points.Count > 0) _pk.Texts["data/points.json"] = List(_points.Select(o => (o.Key, (JsonNode)o.Value["q"].DeepClone())));
        }

        void Files()
        {
            void Helper(string n) => _pk.Files["runtime/" + n] = System.IO.Path.Combine(AppPaths.PythonDir, n);
            Helper("run_script.py");
            if (_names.Keys.Any(x => x.StartsWith("cam:"))) foreach (var n in new[] { "script_host.py", "webcam_proc.py", "sony_proc.py", "sony_liveview.py" }) Helper(n);
            Helper("requirements.txt");
            _pk.Texts["requirements.txt"] = "pyaubo-sdk\n-r runtime/requirements.txt\n";
            _pk.Texts["run.bat"] = """
                @echo off
                rem Runs main.py with the Python in this folder. Without one it makes an environment (.venv) with the PC's own Python.
                setlocal
                cd /d "%~dp0"
                set "PY=python\python.exe"
                if exist "%PY%" goto :libraries
                set "PY=.venv\Scripts\python.exe"
                if exist "%PY%" goto :libraries
                echo Making a Python environment, only this first time...
                py -3 -m venv .venv 2>nul || python -m venv .venv
                if not exist "%PY%" ( echo Python wasn't found: install Python 3.12 from python.org and start this again. & pause & exit /b 1 )

                :libraries
                "%PY%" -c "import numpy, pyaubo_sdk" >nul 2>nul
                if not errorlevel 1 goto :run
                echo Installing the libraries, only this first time...
                "%PY%" -m pip install --disable-pip-version-check -r requirements.txt
                if errorlevel 1 ( echo The libraries didn't install: see above. & pause & exit /b 1 )

                :run
                "%PY%" main.py %*
                pause

                """;
        }
    }
}
