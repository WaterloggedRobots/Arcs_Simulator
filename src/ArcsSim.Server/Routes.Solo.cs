using System.Security.Cryptography;
using System.Text;
using System.Text.Json.Nodes;
using ArcsSim.Runtime;

namespace ArcsSim.Server;

/// <summary>What the phone app takes along for its mode without the PC (phone-app/.../Solo.java): the arm's address, limits and level, and the
/// paths, baked here, as the phone only plays them.</summary>
public static partial class Routes
{
    const string NowPath = "@timeline";
    static readonly Dictionary<string, (string sig, JsonObject path)> _solo = new();   // what was baked for a phone

    /// <summary>Changes with everything a bake depends on.</summary>
    static string SoloSig(JsonNode what) => Convert.ToHexString(SHA256.HashData(Encoding.UTF8.GetBytes(string.Join("|", what?.ToJsonString(), S.ModelId, string.Join(",", S.JointVelDeg.Concat(S.JointAccDeg)), S.SoloBakeKey()))))[..16];
    static IEnumerable<(string id, string name, JsonNode from)> SoloPaths()
    {
        if (S.Waypoints.Count > 1 && S.IsRunnable) yield return (NowPath, S.Waypoints[0].ClipName is { Length: > 0 } c && S.Waypoints.All(w => w.ClipName == c) ? c : Str(S.Session["title"]) is { Length: > 0 } t ? t : "Timeline", JsonValue.Create(string.Join(";", S.ExecSamples().Select(x => x.t.ToString("0.#####") + ":" + string.Join(",", x.q.Select(v => v.ToString("0.######")))))));
        foreach (var p in S.SavedPaths) if (p["waypoints"] is JsonArray { Count: > 1 } w) yield return (Str(p["id"]), Str(p["name"]) ?? "path", w);
    }

    static JsonObject SoloInfo()
    {
        if (!Monitor.TryEnter(S.Lock, 200)) return Say("busy");
        try
        {
            JsonArray A(IEnumerable<double> v) => new(v.Select(x => (JsonNode)x).ToArray());
            return new JsonObject
            {
                ["ok"] = true, ["ip"] = S.Robot.Ip, ["port"] = S.Robot.Port, ["model"] = S.ModelId, ["level"] = S.EeLevelJ4Deg, ["vmax"] = A(S.VmaxRad), ["amax"] = A(S.AmaxRad),
                ["paths"] = new JsonArray(SoloPaths().Select(p => (JsonNode)new JsonObject { ["id"] = p.id, ["name"] = p.name, ["sig"] = SoloSig(p.from), ["n"] = p.id == NowPath ? S.Waypoints.Count : ((JsonArray)p.from).Count, ["s"] = Math.Round(p.id == NowPath ? (S.Waypoints[^1].T ?? 0) - (S.Waypoints[0].T ?? 0) : Sim.PathTime(S.SavedPath(p.id)), 2) }).ToArray()),
            };
        }
        finally { Monitor.Exit(S.Lock); }
    }

    /// <summary>One path, baked. A bake holds everything up for a moment, so not while an arm moves or is about to.</summary>
    static JsonObject SoloPath(string id)
    {
        if (!Monitor.TryEnter(S.Lock, 200)) return Say("busy");
        try
        {
            var p = SoloPaths().FirstOrDefault(x => x.id == id); if (p.id == null) return Say("It is gone on the PC");
            var sig = SoloSig(p.from);
            if (_solo.TryGetValue(id, out var had) && had.sig == sig) return had.path.DeepClone() as JsonObject;
            if (S.EditsLocked || S.Baking || S.Holding || S.ProgramRunning || JogLock.Owner != null) return Say("busy");
            JsonObject o;
            try { o = Sim.OnTimeline(() => S.SoloPath(id == NowPath ? null : S.SavedPath(id))); } catch (InvalidOperationException e) { return new JsonObject { ["ok"] = false, ["bad"] = true, ["error"] = e.Message }; }
            o["ok"] = true; o["id"] = id; o["name"] = p.name; o["sig"] = sig;
            foreach (var gone in _solo.Keys.Except(SoloPaths().Select(x => x.id)).ToList()) _solo.Remove(gone);
            _solo[id] = (sig, o);
            return o.DeepClone() as JsonObject;
        }
        finally { Monitor.Exit(S.Lock); }
    }
}
