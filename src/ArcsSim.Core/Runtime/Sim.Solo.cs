using System.Text.Json.Nodes;

namespace ArcsSim.Runtime;

public sealed partial class Sim
{
    /// <summary>What a saved path's bake takes from the simulator besides its own waypoints: the things and tools its spans may look at, and the settings of the bake.</summary>
    public string SoloBakeKey() => string.Join("|", CursorOffset, ArmBase, DenseIk, AutoSample, string.Join(";", Objects.Select(o => o["id"] + ":" + o["pos"]?.ToJsonString() + o["wxyz"]?.ToJsonString() + o["local_pos"]?.ToJsonString() + o["local_wxyz"]?.ToJsonString())));

    /// <summary>A saved path (null: the baked timeline) for a phone to play without this program: joints over time from 0, its waypoints' times, the
    /// tool's speed to draw, and why the arm can't play it. Under Lock.</summary>
    public JsonObject SoloPath(JsonObject rec)
    {
        List<(double t, double[] q)> s; string fast; List<double> at;
        if (rec == null)
        {
            var e = ExecSamples(); if (e.Count < 2) throw new InvalidOperationException("The path has no movement");
            s = e.Select(x => (x.t - e[0].t, x.q)).ToList(); fast = IsRunnable ? null : BakeNote(); at = Waypoints.Select(w => (w.T ?? 0) - e[0].t).ToList();
        }
        else
        {
            var r = BakeSavedPath(rec); s = r.S; fast = r.TooFast;
            var w = PathPoints(rec).Select(Path.Waypoint.FromJson).ToList(); at = w.Select((x, i) => (x.T ?? i) - (w[0].T ?? 0)).ToList();
        }
        var curve = new JsonArray(); double end = s[^1].t; int k = 0; const int N = 240;
        double[] Q(double t) { while (k > 0 && s[k].t > t) k--; while (k + 2 < s.Count && s[k + 1].t < t) k++; double u = Math.Clamp((t - s[k].t) / Math.Max(1e-9, s[k + 1].t - s[k].t), 0, 1); return s[k].q.Zip(s[k + 1].q, (a, b) => a + (b - a) * u).ToArray(); }
        var p = CursorFromEe(Kin.Fk(Q(0))).P;
        for (int i = 1; i <= N; i++) { var n = CursorFromEe(Kin.Fk(Q(end * i / N))).P; curve.Add(Math.Round((n - p).Length / (end / N), 4)); p = n; }
        return new JsonObject
        {
            ["fast"] = fast ?? "", ["s"] = Math.Round(end, 3), ["n"] = at.Count, ["curve"] = curve,
            ["keys"] = new JsonArray(at.Select(t => (JsonNode)new JsonObject { ["t"] = Math.Round(t, 3) }).ToArray()),
            ["t"] = new JsonArray(s.Select(x => (JsonNode)Math.Round(x.t, 5)).ToArray()),
            ["q"] = new JsonArray(s.Select(x => (JsonNode)new JsonArray(x.q.Take(6).Select(v => (JsonNode)Math.Round(v, 7)).ToArray())).ToArray()),
        };
    }
}
