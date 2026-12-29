using System.Collections.Concurrent;
using System.Text.Json.Nodes;
using ArcsSim.Blocks;
using ArcsSim.MathUtil;
using ArcsSim.Media;

namespace ArcsSim.Runtime;

/// <summary>Scene objects in program blocks: which object fits which input, and what a run changes on cameras. A run never
/// edits the objects themselves: it keeps its changes beside them, and everything is as set up again when it ends.</summary>
public sealed partial class Sim
{
    /// <summary>The object of a dragged-in block: "sim" (this arm's cursor), an object id, or "id#sim" (a gimbal's Sim cursor).</summary>
    JsonObject ProgObject(string r) => string.IsNullOrEmpty(r) || r.Split('@')[0] == "sim" ? null : FindObject(r.Split('#')[0]);

    /// <summary>Why the object can't go in this kind of input (cam | look | aimat | anything else), or null when it can.
    /// other: what is in the block's other object input.</summary>
    public string ProgObjectCheck(string r, string accepts, string other = null)
    {
        bool sim = r?.Split('@')[0] == "sim"; var o = ProgObject(r);
        if (!sim && o == null) return "this object is gone";
        switch (accepts)
        {
            case "cam": return (sim ? SimCamera : o["camera"]) is JsonObject ? null : "this object has no Camera component: add one in Object Properties";
            case "look":
                if (sim) return r.Contains('@') && r != CId("sim") ? "the program runs on the active arm: use its Sim Arm Cursor" : Truthy(SimTrack["added"]) ? null : "this object has no Look At component: add one in Object Properties";
                if (o["gimbal"] is not JsonObject) return "only the Sim Arm Cursor and gimbals can look at things";
                return Truthy(((o["gimbal"] as JsonObject)?["look"] as JsonObject)?["added"]) ? null : "this object has no Look At component: add one in Object Properties";
            case "aimat": return other != null && other.Split('#', '@')[0] == r.Split('#', '@')[0] ? sim ? "the arm can't look at its own cursor" : "it can't look at itself" : null;
            default: return "this input doesn't take an object";
        }
    }

    string ProgObjectName(string r) => r?.Split('@')[0] == "sim" ? "Sim Arm Cursor" : ProgObject(r)?["name"]?.ToString() ?? r;

    // ------------------------------------------------------------ cameras
    /// <summary>The master switch of the Camera component ("enabled"): off, nothing runs the camera, no block and no key on the timeline.</summary>
    public static bool CamMaster(JsonObject cam) => cam?["enabled"] is not JsonNode en || Truthy(en);
    static string CamOffText(string name) => $"{name} is switched off in Object Properties: it doesn't run";

    /// <summary>The camera as it is now: its settings, with what a running program changed on top. Its master switch counts most.</summary>
    JsonObject EffCam(JsonObject o)
    {
        var cam = o?["camera"] as JsonObject; var id = o?["id"]?.ToString();
        if (cam == null || id == null || !_run.Active || !_run.Cams.TryGetValue(id, out var ch)) return cam;
        var c = (JsonObject)cam.DeepClone();
        foreach (var kv in ch) c[kv.Key] = kv.Value?.DeepClone();
        if (!CamMaster(cam)) c["enabled"] = false;
        return c;
    }

    /// <summary>Stop what a run records and say where it went.</summary>
    void StopRecorder(ProgRun run, string id, string block)
    {
        if (!run.Recorders.TryRemove(id, out var rec)) return;
        rec.Stop();
        var name = ProgObjectName(id);
        if (rec.Error != null) ProgLog("error", $"{name}: recording failed: {rec.Error}", block);
        else if (rec.Files.Count == 0) ProgLog("warning", $"{name}: no picture came from the camera, nothing was saved", block);
        else ProgLog("info", $"{name}: saved {rec.Seconds:0.0} s to {string.Join(", ", rec.Files.Select(ProgBlocks.RelPath))}", block);
    }

    // ------------------------------------------------------------ gimbals
    /// <summary>A gimbal's Look At as a running program has set it.</summary>
    public sealed class GimbalLook
    {
        public bool On; public Func<Vec3?> Pos; public double T0, Dur; public double[] From;
        /// <summary>How far the turn to the new target is (0 to 1, eased).</summary>
        public double Part() { double u = Dur <= 0 ? 1 : Math.Clamp((Now - T0) / Dur, 0, 1); return u * u * (3 - 2 * u); }
        public static double Now => _clock.Elapsed.TotalSeconds;
    }
    public GimbalLook ProgramGimbalLook(string oid) => _run.Active && _run.Gimbals.TryGetValue(oid, out var g) ? g : null;
}
