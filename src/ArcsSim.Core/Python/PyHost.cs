using System.Diagnostics;
using System.Text;
using System.Text.Json.Nodes;

namespace ArcsSim.Python;

/// <summary>
/// One Python child process speaking the bridge protocol (see
/// backend/python/script_host.py): JSON lines in on stdin, framed binary
/// messages out on stdout (type byte + uint32 BE length + payload).
/// Each host has its own reader thread, so a slow script never blocks the app;
/// the process is killed when the app exits.
/// </summary>
public sealed class PyHost : IDisposable
{
    public static string PythonExe = FindPython();
    static readonly List<PyHost> _all = new();

    readonly Process _p;
    readonly Thread _reader, _errReader;
    readonly object _inLock = new();
    public event Action<char, byte[]> Message;
    public bool Alive => !_p.HasExited;
    public string LastError { get; private set; } = "";
    public readonly string Name;
    public readonly DateTime StartedAt = DateTime.UtcNow;
    /// <summary>When the process last sent a message on stdout (null: never).</summary>
    public DateTime? LastMessageAt { get; private set; }
    readonly Queue<string> _tail = new();
    /// <summary>The last lines the process wrote (stderr and log lines), newest last.</summary>
    public string Tail(int n = 3) { lock (_tail) return string.Join("\n", _tail.Skip(Math.Max(0, _tail.Count - n))); }
    void Note(string l) { if (string.IsNullOrWhiteSpace(l)) return; lock (_tail) { _tail.Enqueue(l.Trim()); while (_tail.Count > 12) _tail.Dequeue(); } }
    public int? ExitCode { get { try { return _p.HasExited ? _p.ExitCode : null; } catch { return null; } } }

    static PyHost()
    {
        AppDomain.CurrentDomain.ProcessExit += (_, _) => { lock (_all) foreach (var h in _all.ToList()) h.Dispose(); };
    }

    static string FindPython()
    {
        var env = Environment.GetEnvironmentVariable("ARCS_PYTHON");
        if (!string.IsNullOrWhiteSpace(env)) return env;
        // The runtime build.bat puts in the app folder (build/python), a dev venv, then the launcher / PATH.
        foreach (var c in new[] {
            System.IO.Path.Combine(AppPaths.BundledPythonDir, "python.exe"),
            System.IO.Path.Combine(AppPaths.BundledPythonDir, "bin", "python3"),
            System.IO.Path.Combine(AppPaths.Root, ".venv-py", "Scripts", "python.exe"),
            System.IO.Path.Combine(AppPaths.Root, ".venv-py", "bin", "python"),
        })
            if (File.Exists(c)) return c;
        return OperatingSystem.IsWindows() ? "python" : "python3";
    }

    public PyHost(string name, string script, params string[] args)
    {
        Name = name;
        var psi = new ProcessStartInfo(PythonExe)
        {
            RedirectStandardInput = true, RedirectStandardOutput = true, RedirectStandardError = true,
            UseShellExecute = false, CreateNoWindow = true,
            WorkingDirectory = AppPaths.PythonDir,
        };
        psi.ArgumentList.Add("-u");
        psi.ArgumentList.Add(System.IO.Path.Combine(AppPaths.PythonDir, script));
        foreach (var a in args) psi.ArgumentList.Add(a);
        psi.Environment["PYTHONIOENCODING"] = "utf-8";
        _p = Process.Start(psi) ?? throw new InvalidOperationException("python did not start");
        lock (_all) _all.Add(this);
        _reader = new Thread(ReadLoop) { IsBackground = true, Name = "py-" + name };
        _reader.Start();
        _errReader = new Thread(() =>
        {
            try { string l; while ((l = _p.StandardError.ReadLine()) != null) { Note(l); Log.Info($"[{Name}] {l}"); } } catch { }
        }) { IsBackground = true, Name = "py-err-" + name };
        _errReader.Start();
    }

    void ReadLoop()
    {
        var s = _p.StandardOutput.BaseStream; var hdr = new byte[5];
        try
        {
            while (true)
            {
                if (Read(s, hdr, 5) < 5) break;
                int n = (hdr[1] << 24) | (hdr[2] << 16) | (hdr[3] << 8) | hdr[4];
                if (n < 0 || n > 256 << 20) break;
                var body = new byte[n];
                if (Read(s, body, n) < n) break;
                char kind = (char)hdr[0];
                LastMessageAt = DateTime.UtcNow;
                if (kind == 'L') { var t = Encoding.UTF8.GetString(body); Note(t); Log.Info($"[{Name}] {t}"); }
                else if (kind == 'E') { LastError = Encoding.UTF8.GetString(body); Log.Info($"[{Name}] error: {LastError}"); }
                try { Message?.Invoke(kind, body); } catch (Exception e) { Log.Error("py message", e); }
            }
        }
        catch { }
        try { _p.WaitForExit(2000); } catch { }
        _errReader?.Join(1000);
        if (string.IsNullOrEmpty(LastError)) LastError = $"script process ended (exit code {ExitCode?.ToString() ?? "?"})";
        try { Message?.Invoke('X', Array.Empty<byte>()); } catch { }
    }

    static int Read(Stream s, byte[] b, int n) { int g = 0; while (g < n) { int r = s.Read(b, g, n - g); if (r <= 0) return g; g += r; } return g; }

    public void Send(JsonNode msg)
    {
        lock (_inLock)
        {
            try { _p.StandardInput.WriteLine(msg.ToJsonString()); _p.StandardInput.Flush(); } catch { }
        }
    }

    public void Dispose()
    {
        lock (_all) _all.Remove(this);
        try { _p.StandardInput.Close(); } catch { }
        try { if (!_p.WaitForExit(500)) _p.Kill(true); } catch { }
    }

    /// <summary>Run a helper script once and return its stdout.</summary>
    public static string RunOnce(string script, string arg, int timeoutMs)
    {
        var psi = new ProcessStartInfo(PythonExe) { RedirectStandardOutput = true, UseShellExecute = false, CreateNoWindow = true };
        psi.ArgumentList.Add(System.IO.Path.Combine(AppPaths.PythonDir, script));
        psi.ArgumentList.Add(arg);
        using var p = Process.Start(psi);
        var outp = p.StandardOutput.ReadToEndAsync();
        if (!p.WaitForExit(timeoutMs)) { try { p.Kill(true); } catch { } return null; }
        return outp.Result;
    }
}

/// <summary>An OpenCV camera script running in script_host.py (camera mode).</summary>
public sealed class CameraScriptHost : IDisposable
{
    readonly PyHost _h;
    public readonly string Path;
    public readonly DateTime MTime;
    public volatile byte[] LastJpeg;
    public volatile JsonObject LastInfo;
    /// <summary>The script's own error, else why there is nothing: the process ended (with its last output), or
    /// it started but has not answered yet (what it last printed, and which Python runs it).</summary>
    public string Error
    {
        get
        {
            if (!_h.Alive)
            {
                var t = _h.Tail(4);
                return _h.LastError + (t.Length > 0 && !_h.LastError.Contains(t) ? "\n" + t : "") + "\n" + PyHost.PythonExe;
            }
            var e = LastInfo?["error"]?.ToString() ?? "";
            if (e.Length > 0 || LastJpeg != null) return e;
            double since = (DateTime.UtcNow - (_h.LastMessageAt ?? _h.StartedAt)).TotalSeconds;
            if (since < 3) return "";
            var tail = _h.Tail(6);
            return (_h.LastMessageAt == null ? $"script started {since:0} s ago, no answer yet" : $"script silent for {since:0} s")
                + (tail.Length > 0 ? "; last output:\n" + tail : " (it printed nothing)") + "\n" + PyHost.PythonExe;
        }
    }
    public bool Alive => _h.Alive;

    /// <summary>The device chosen on the Camera object: its index in Windows' camera list, -1 = not chosen.</summary>
    public readonly int Index;

    public CameraScriptHost(string oid, string path, int index = -1)
    {
        Path = path; MTime = File.GetLastWriteTimeUtc(path); Index = index;
        _h = new PyHost("cam " + oid, "script_host.py", "camera", path, index.ToString(System.Globalization.CultureInfo.InvariantCulture));
        _h.Message += (k, b) =>
        {
            if (k == 'F') LastJpeg = b;
            else if (k == 'T') { try { LastInfo = JsonNode.Parse(b) as JsonObject; } catch { } }
            else if (k == 'I')
            {
                try
                {
                    var o = JsonNode.Parse(b) as JsonObject;
                    if (o["set"] is JsonObject set) Changed.Enqueue(set);
                    Inputs = o["inputs"] as JsonArray;
                }
                catch { }
            }
            else if (k == 'A') { try { Ask = JsonNode.Parse(b) as JsonArray; } catch { } }
        };
    }

    /// <summary>The input fields the script has, [{name, text}] with their defaults; null until it is loaded.</summary>
    public volatile JsonArray Inputs;
    /// <summary>Inputs the script changed itself, {name: text}.</summary>
    public readonly System.Collections.Concurrent.ConcurrentQueue<JsonObject> Changed = new();
    /// <summary>Names of inputs the script asks for in a pop-up.</summary>
    public volatile JsonArray Ask;

    string _sentInputs; JsonObject _toldAt;
    /// <summary>What is typed in the fields, sent when it changed: {name: a Python value as text}.</summary>
    public void SendInputs(JsonObject values)
    {
        var t = values.ToJsonString();
        if (Inputs == null || t == (_sentInputs ?? "{}")) return;
        _sentInputs = t;
        _h.Send(new JsonObject { ["cmd"] = "inputs", ["values"] = values });
    }
    /// <summary>What the app knows about the robot (the script's `app`). Only after the script answered the last one, so one that
    /// hangs can't fill the pipe and hold up the app.</summary>
    public void SendApp(Func<JsonObject> app)
    {
        var got = LastInfo;
        if (Inputs == null || got == _toldAt && got != null || got == null && _toldFirst) return;
        _toldAt = got; _toldFirst = true;
        _h.Send(new JsonObject { ["cmd"] = "app", ["app"] = app() });
    }
    bool _toldFirst;

    public void Click(double u, double v) => _h.Send(new JsonObject { ["cmd"] = "click", ["u"] = u, ["v"] = v });
    public void Box(double[] b) => _h.Send(new JsonObject { ["cmd"] = "box", ["box"] = new JsonArray(b.Select(x => (JsonNode)x).ToArray()) });
    public void Dispose() { _h.Send(new JsonObject { ["cmd"] = "close" }); _h.Dispose(); }
}

/// <summary>A Sony camera's USB live view and in-camera movie recording (sony_proc.py around sony_liveview.py).</summary>
public sealed class SonyHost : IDisposable
{
    readonly PyHost _h;
    public readonly int Index;
    public volatile byte[] LastJpeg;
    public volatile string Error = "";
    public volatile JsonObject Status;
    bool? _sentRec;
    public SonyHost(int index)
    {
        Index = index;
        _h = new PyHost("sony " + index, "sony_proc.py", index.ToString());
        _h.Message += (k, b) =>
        {
            if (k == 'F') { LastJpeg = b; Error = ""; }
            else if (k == 'E') Error = Encoding.UTF8.GetString(b);
            else if (k == 'S') { try { Status = JsonNode.Parse(b) as JsonObject; } catch { } }
        };
    }
    public bool Alive => _h.Alive;
    /// <summary>Start / stop the in-camera movie recording (sent once per change).</summary>
    public void SetRecording(bool on)
    {
        if (_sentRec == on) return;
        _sentRec = on;
        _h.Send(new JsonObject { ["cmd"] = "rec", ["on"] = on });
    }
    public bool Recording => Status?["recording"] is JsonNode r && (bool)r;
    public void Dispose() { _h.Send(new JsonObject { ["cmd"] = "close" }); _h.Dispose(); }
}

/// <summary>A webcam read by webcam_proc.py (same process-per-index design as the Python app).</summary>
public sealed class WebcamHost : IDisposable
{
    readonly PyHost _h;
    public volatile byte[] LastJpeg;
    public volatile string Error = "";
    /// <summary>Frame rate cap for the camera processes (Preferences › App), read when a camera opens.</summary>
    public static double MaxFps = 30;
    public WebcamHost(int index)
    {
        _h = new PyHost("webcam " + index, "webcam_proc.py", index.ToString(), Math.Clamp(MaxFps, 1, 120).ToString(System.Globalization.CultureInfo.InvariantCulture));
        _h.Message += (k, b) =>
        {
            if (k == 'F') { LastJpeg = b; Error = ""; }
            else if (k == 'E') Error = Encoding.UTF8.GetString(b);
        };
    }
    public bool Alive => _h.Alive;
    public void Dispose() => _h.Dispose();

    public static JsonArray ListDevices()
    {
        try
        {
            var s = PyHost.RunOnce("webcam_proc.py", "--list", 15000);
            return JsonNode.Parse(s ?? "[]") as JsonArray ?? new JsonArray();
        }
        catch { return new JsonArray(); }
    }
}

/// <summary>
/// A gimbal driver script (e.g. rs4_can.py) running in script_host.py
/// (gimbal mode): module-level functions called by name, one at a time.
/// </summary>
public sealed class GimbalDriverHost : IDisposable
{
    readonly PyHost _h;
    readonly Dictionary<long, TaskCompletionSource<JsonObject>> _wait = new();
    long _id;
    HashSet<string> _has;
    public bool Alive => _h.Alive;

    public GimbalDriverHost(string oid, string path)
    {
        _h = new PyHost("gimbal " + oid, "script_host.py", "gimbal", path);
        _h.Message += (k, b) =>
        {
            if (k != 'R') return;
            JsonObject r; try { r = JsonNode.Parse(b) as JsonObject; } catch { return; }
            long id = r?["id"] is JsonNode n ? (long)n : -1;
            TaskCompletionSource<JsonObject> t;
            lock (_wait) { if (!_wait.Remove(id, out t)) return; }
            t.TrySetResult(r);
        };
    }

    public JsonNode Call(string fn, JsonArray args = null, JsonObject kwargs = null, int timeoutMs = 3000)
    {
        long id = Interlocked.Increment(ref _id);
        var t = new TaskCompletionSource<JsonObject>(TaskCreationOptions.RunContinuationsAsynchronously);
        lock (_wait) _wait[id] = t;
        _h.Send(new JsonObject { ["id"] = id, ["fn"] = fn, ["args"] = args ?? new JsonArray(), ["kwargs"] = kwargs ?? new JsonObject() });
        if (!t.Task.Wait(timeoutMs)) { lock (_wait) _wait.Remove(id); throw new TimeoutException("gimbal driver: " + fn + " timed out"); }
        var r = t.Task.Result;
        if (r["ok"] is JsonNode ok && (bool)ok) return r["result"];
        throw new InvalidOperationException(r["error"]?.ToString() ?? "driver error");
    }

    public bool Has(string fn)
    {
        if (_has == null)
        {
            try
            {
                var names = new[] { "connect", "get_angles", "get_world", "move_to", "close", "track_begin", "track_speed", "track_end", "track_j3", "track_ready", "track_stats" };
                var r = Call("__has__", new JsonArray(names.Select(n => (JsonNode)n).ToArray())) as JsonObject;
                _has = r == null ? new() : r.Where(kv => kv.Value is JsonNode v && (bool)v).Select(kv => kv.Key).ToHashSet();
            }
            catch { return false; }
        }
        return _has.Contains(fn);
    }

    public void Dispose() { try { if (Has("close")) Call("close", timeoutMs: 1500); } catch { } _h.Dispose(); }
}
