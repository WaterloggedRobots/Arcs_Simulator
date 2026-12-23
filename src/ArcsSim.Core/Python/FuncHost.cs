using System.Collections.Concurrent;
using System.Text.Json.Nodes;

namespace ArcsSim.Python;

/// <summary>A Python script kept loaded (backend/python/func_host.py) so a program can call its functions one after the other.
/// What the script prints goes to <c>line</c>; answers come on lines of their own, marked with \x01.</summary>
public sealed class FuncHost : IDisposable
{
    readonly ScriptRun _p; readonly ConcurrentDictionary<int, JsonObject> _got = new(); int _n;
    public bool Dead => _p.Done;
    public string LastErr => _p.LastErr;

    public FuncHost(string script, Action<string> line)
    {
        _p = new ScriptRun(script, l =>
        {
            if (!l.StartsWith('\x01')) { line(l); return; }
            if (JsonNode.Parse(l[1..]) is JsonObject o) _got[(int)(double)o["id"]] = o;
        }, null, System.IO.Path.Combine(AppPaths.PythonDir, "func_host.py"));
    }

    /// <summary>Ask for something; <see cref="Take"/> has the answer to this number once it is there.</summary>
    public int Send(JsonObject what)
    {
        int n = Interlocked.Increment(ref _n); what["id"] = n;
        lock (_p) _p.Write(what.ToJsonString());
        return n;
    }
    public JsonObject Take(int n) => _got.TryRemove(n, out var o) ? o : null;
    public void Dispose() => _p.Kill();
}
