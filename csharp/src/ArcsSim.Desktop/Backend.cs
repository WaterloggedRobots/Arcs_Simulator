using System.Text.Json.Nodes;
using ArcsSim.Runtime;
using ArcsSim.Server;

namespace ArcsSim.Desktop;

/// <summary>
/// The window's link to the core: the page's /api routes run in-process on a worker
/// thread (they take Sim.Lock, which the viewer loop holds during a bake, so the UI
/// thread never waits on it). Results come back on the UI thread.
/// </summary>
public static class Backend
{
    public static Sim S => Sim.I;

    public static Task<JsonObject> Call(string path, JsonObject body = null) => Task.Run(() => Routes.Call(path, body ?? new JsonObject()));
    public static Task<JsonObject> Get(string path) => Task.Run(() => Routes.Call(path, null));

    /// <summary>Run something under the state lock on a worker thread.</summary>
    public static Task<T> Locked<T>(Func<Sim, T> f) => Task.Run(() => { lock (S.Lock) return f(S); });
    public static Task Locked(Action<Sim> f) => Task.Run(() => { lock (S.Lock) f(S); });

    /// <summary>Try the lock without waiting (render-rate reads); false while something else holds it.</summary>
    public static bool TryLocked(Action<Sim> f)
    {
        if (!Monitor.TryEnter(S.Lock)) return false;
        try { f(S); return true; } finally { Monitor.Exit(S.Lock); }
    }

    /// <summary>The Bake button: queue a bake for the viewer loop and wait for it (like /api/bake).</summary>
    public static Task<JsonObject> Bake(double? spacing) => Task.Run(() =>
    {
        var req = new ServerHost.BakeRequest { Spacing = spacing };
        ServerHost.BakeRequests.Add(req);
        bool done = req.Done.Wait(TimeSpan.FromSeconds(120));
        lock (S.Lock)
        {
            var res = req.Result ?? new JsonObject();
            return new JsonObject
            {
                ["ok"] = done && res["ok"] is JsonNode ok && (bool)ok, ["baked"] = res["baked"]?.DeepClone(), ["total"] = S.Segments.Count,
                ["error"] = res["error"]?.ToString() ?? (done ? "" : "still baking"), ["pending"] = !done,
            };
        }
    });

    // ---- small JSON helpers ----
    public static double D(JsonNode n, double def = 0) { try { return n == null ? def : (double)n; } catch { return def; } }
    public static bool B(JsonNode n) { try { return n != null && (bool)n; } catch { return false; } }
    public static string Str(JsonNode n) => n?.ToString();
    public static double[] Arr(JsonNode n) => Sim.Arr(n);
}
