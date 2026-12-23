using System.Diagnostics;
using System.Text.Json.Nodes;

namespace ArcsSim.Python;

/// <summary>A Python script started by a run block: its output goes line by line to <c>line</c>, and it ends with <see cref="Kill"/> or by itself.</summary>
public sealed class ScriptRun
{
    readonly Process _p; readonly Thread[] _read;
    public readonly string Path; public string Name => System.IO.Path.GetFileName(Path);
    volatile string _lastErr = ""; volatile bool _killed;
    public bool Killed => _killed;
    /// <summary>The last line it wrote on stderr (the exception's own line after a traceback).</summary>
    public string LastErr => _lastErr;

    static readonly HashSet<ScriptRun> _all = new();
    static ScriptRun() { AppDomain.CurrentDomain.ProcessExit += (_, _) => KillAll(); }
    public static int Running { get { lock (_all) return _all.Count; } }
    public static void KillAll() { List<ScriptRun> l; lock (_all) l = _all.ToList(); foreach (var s in l) s.Kill(); }

    public ScriptRun(string path, Action<string> line, Action<ScriptRun> ended = null, string host = null)
    {
        Path = path;
        var psi = new ProcessStartInfo(PyHost.PythonExe) { RedirectStandardInput = true, RedirectStandardOutput = true, RedirectStandardError = true, UseShellExecute = false, CreateNoWindow = true, WorkingDirectory = System.IO.Path.GetDirectoryName(path), StandardOutputEncoding = System.Text.Encoding.UTF8, StandardErrorEncoding = System.Text.Encoding.UTF8 };
        psi.ArgumentList.Add("-u"); psi.ArgumentList.Add(host ?? System.IO.Path.Combine(AppPaths.PythonDir, "run_script.py")); psi.ArgumentList.Add(path);
        psi.Environment["PYTHONIOENCODING"] = "utf-8";
        _p = Process.Start(psi) ?? throw new InvalidOperationException("python did not start");
        if (host == null) try { _p.StandardInput.Close(); } catch { }   // a host is asked things through it
        lock (_all) _all.Add(this);
        Thread Read(StreamReader r, bool err)
        {
            var t = new Thread(() => { try { string l; while ((l = r.ReadLine()) != null) { if (string.IsNullOrWhiteSpace(l)) continue; if (err) _lastErr = l.Trim(); line(l.TrimEnd()); } } catch { } }) { IsBackground = true, Name = "script-out" };
            t.Start(); return t;
        }
        _read = new[] { Read(_p.StandardOutput, false), Read(_p.StandardError, true) };
        new Thread(() =>
        {
            _p.WaitForExit(); foreach (var t in _read) t.Join(1000);
            lock (_all) _all.Remove(this);
            Code = _p.ExitCode; Done = true;
            ended?.Invoke(this);
        }) { IsBackground = true, Name = "script-wait" }.Start();
    }

    public void Write(string line) { var b = System.Text.Encoding.UTF8.GetBytes(line + "\n"); _p.StandardInput.BaseStream.Write(b); _p.StandardInput.BaseStream.Flush(); }

    public int Code { get; private set; }
    volatile bool _done;
    public bool Done { get => _done; private set => _done = value; }
    public void Kill() { _killed = true; try { if (!_p.HasExited) _p.Kill(true); } catch { } }
}

/// <summary>Installs the libraries of a requirements.txt into the app's own Python: build/python in the dist folder, a dev
/// .venv-py, or (when the app only found a Python on the PC) a .venv-py made for it here.</summary>
public static class PyLibs
{
    static readonly object _lock = new();
    static JsonObject _state = new() { ["busy"] = false, ["seq"] = 0 };
    public static JsonObject State() { lock (_lock) return (JsonObject)_state.DeepClone(); }
    static void Set(Action<JsonObject> f) { lock (_lock) f(_state); }

    public static bool HasOwnPython => PyHost.PythonExe is string p && (System.IO.Path.IsPathRooted(p) || !string.IsNullOrWhiteSpace(Environment.GetEnvironmentVariable("ARCS_PYTHON")));
    static string VenvDir => System.IO.Path.Combine(AppPaths.Root, ".venv-py");

    /// <summary>Start in the background; false when one is already going. State() has "busy", "text" and then "result".</summary>
    public static bool Start(string requirements)
    {
        lock (_lock)
        {
            if ((bool)_state["busy"]) return false;
            _state = new JsonObject { ["busy"] = true, ["seq"] = (int)_state["seq"] + 1, ["text"] = "" };
        }
        new Thread(() =>
        {
            JsonObject r;
            try { r = Install(requirements, t => Set(s => s["text"] = t)); }
            catch (Exception e) { Log.Error("python libraries", e); r = Fail(e.Message); }
            Set(s => { s["busy"] = false; s["result"] = r; });
        }) { IsBackground = true, Name = "pip" }.Start();
        return true;
    }

    static JsonObject Fail(string e) => new() { ["ok"] = false, ["error"] = e, ["items"] = new JsonArray(), ["python"] = PyHost.PythonExe };

    static (int code, List<string> lines) Run(string cwd, params string[] args)
    {
        var psi = new ProcessStartInfo(PyHost.PythonExe) { RedirectStandardOutput = true, RedirectStandardError = true, UseShellExecute = false, CreateNoWindow = true, WorkingDirectory = cwd };
        foreach (var a in args) psi.ArgumentList.Add(a);
        psi.Environment["PYTHONIOENCODING"] = "utf-8";
        using var p = Process.Start(psi) ?? throw new InvalidOperationException("python did not start");
        var lines = new List<string>();
        void Take(object _, DataReceivedEventArgs e) { if (string.IsNullOrWhiteSpace(e.Data)) return; lock (lines) lines.Add(e.Data.Trim()); Log.Info("[pip] " + e.Data.Trim()); }
        p.OutputDataReceived += Take; p.ErrorDataReceived += Take; p.BeginOutputReadLine(); p.BeginErrorReadLine();
        p.WaitForExit();
        return (p.ExitCode, lines);
    }

    static JsonObject Install(string file, Action<string> say)
    {
        if (!File.Exists(file)) return Fail("file not found");
        var dir = System.IO.Path.GetDirectoryName(System.IO.Path.GetFullPath(file));
        // lines joined over "\", comments off; option lines (an index address...) go with every library
        var wanted = new List<string>(); var opts = new List<string>(); string hold = "";
        foreach (var raw in File.ReadAllLines(file))
        {
            var l = hold + System.Text.RegularExpressions.Regex.Replace(raw.Trim('\uFEFF'), @"(^|\s)#.*$", "").Trim(); hold = "";
            if (l.EndsWith('\\')) { hold = l[..^1] + " "; continue; }
            if (l.Length == 0) continue;
            if (l.StartsWith('-') && !l.StartsWith("-r") && !l.StartsWith("--requirement") && !l.StartsWith("-e") && !l.StartsWith("--editable")) opts.AddRange(l.Split(new[] { ' ', '=' }, 2, StringSplitOptions.RemoveEmptyEntries | StringSplitOptions.TrimEntries));
            else wanted.Add(l);
        }
        if (wanted.Count == 0) return Fail("no libraries are listed in this file");
        string made = null;
        if (!HasOwnPython)
        {
            say("making a Python environment");
            var (vc, vl) = Run(AppPaths.Root, "-m", "venv", "--system-site-packages", VenvDir);
            var exe = OperatingSystem.IsWindows() ? System.IO.Path.Combine(VenvDir, "Scripts", "python.exe") : System.IO.Path.Combine(VenvDir, "bin", "python");
            if (vc != 0 || !File.Exists(exe)) return Fail("can't make a Python environment: " + (vl.LastOrDefault() ?? "python -m venv failed"));
            PyHost.PythonExe = exe; made = VenvDir;
            Log.Info("python environment made: " + VenvDir);
        }
        string[] Pip(params string[] a) => new[] { "-m", "pip", "install", "--no-input", "--disable-pip-version-check", "--no-warn-script-location" }.Concat(a).ToArray();
        var items = new JsonArray(); bool ok = true;
        void Item(string name, bool good, string note) { ok &= good; items.Add(new JsonObject { ["name"] = name, ["ok"] = good, ["note"] = note }); }
        say("installing");
        var (code, all) = Run(dir, Pip("-r", file));
        if (code == 0) foreach (var w in wanted) Item(w, true, Said(all, w));
        else
            // one of them stops all: one at a time, so the good ones go in and the bad ones are named
            for (int i = 0; i < wanted.Count; i++)
            {
                var w = wanted[i]; say($"{i + 1} / {wanted.Count}: {w}");
                var args = w.StartsWith('-') ? w.Split(new[] { ' ', '=' }, 2, StringSplitOptions.RemoveEmptyEntries | StringSplitOptions.TrimEntries) : new[] { w };
                var (c, lines) = Run(dir, Pip(opts.Concat(args).ToArray()));
                Item(w, c == 0, c == 0 ? Said(lines, w) : (lines.LastOrDefault(l => l.StartsWith("ERROR:")) ?? lines.LastOrDefault() ?? "pip failed").Replace("ERROR: ", ""));
            }
        return new JsonObject { ["ok"] = ok, ["items"] = items, ["python"] = PyHost.PythonExe, ["made"] = made };
    }

    /// <summary>What pip said of one library: installed (with its version), there already, or not for this PC.</summary>
    static string Said(List<string> lines, string req)
    {
        static string Norm(string s) => s.ToLowerInvariant().Replace('_', '-').Replace('.', '-');
        var name = Norm(System.Text.RegularExpressions.Regex.Match(req, @"^[\w.\-]+").Value);
        if (name == "" || req.StartsWith('-')) return "installed";
        if (lines.Any(l => l.StartsWith("Ignoring ") && Norm(l).StartsWith("ignoring " + name + ":"))) return "not needed on this PC";
        var got = lines.Where(l => l.StartsWith("Successfully installed")).SelectMany(l => l.Split(' ').Skip(2)).FirstOrDefault(p => p.LastIndexOf('-') is > 0 and int k && Norm(p[..k]) == name);
        return got != null ? "installed " + got[(got.LastIndexOf('-') + 1)..] : "already installed";
    }
}
