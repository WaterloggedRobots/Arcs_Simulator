using System.Text.Json.Nodes;
using ArcsSim.MathUtil;

namespace ArcsSim.Runtime;

/// <summary>
/// Video hints for saved paths (path_preview.py): when a path is stored, its baked motion is replayed on
/// the sim arm and the 3D view is recorded from the world view's camera (640 x 400) into an animated GIF
/// (320 x 200, up to 120 frames at 10 a second) in user_files/path_previews/&lt;path id&gt;.gif. The window does the rendering: it takes the
/// job with <see cref="TakePreviewJob"/> and reports back with <see cref="PreviewDone"/>.
/// </summary>
public sealed partial class Sim
{
    public const int PreviewW = 640, PreviewH = 400, PreviewStoreW = 320, PreviewStoreH = 200;
    const int PreviewMaxFrames = 120, PreviewMinFrames = 24;
    const double PreviewFramesPerS = 10.0, PreviewPlayMin = 0.04, PreviewPlayMax = 0.12;

    public static string PreviewsDir => System.IO.Path.Combine(AppPaths.UserDir, "path_previews");

    public static string PreviewFile(string pid)
    {
        var safe = new string((pid ?? "").Where(c => char.IsLetterOrDigit(c) || c is '_' or '-').ToArray());
        return System.IO.Path.Combine(PreviewsDir, safe + ".gif");
    }

    readonly Dictionary<string, (string state, string error)> _previewJobs = new();
    readonly Queue<PreviewJob> _previewQueue = new();

    public sealed class PreviewJob
    {
        public string Pid;
        public List<(double t, double[] q)> Samples;
        public double[] Times;          // frame times
        public int FrameMs;             // each frame shown this long
    }

    public JsonObject PreviewStatus(string pid)
    {
        _previewJobs.TryGetValue(pid ?? "", out var j);
        bool has = File.Exists(PreviewFile(pid));
        return new JsonObject { ["ok"] = true, ["state"] = j.state ?? (has ? "done" : "none"), ["error"] = j.error ?? "", ["has"] = has };
    }

    /// <summary>Queue the recording of saved path pid from the path as it is baked now (none when it isn't).</summary>
    public bool StartPreview(string pid)
    {
        if (!IsSimPlayable) { _previewJobs[pid] = ("failed", "the path isn't baked"); return false; }
        return StartPreview(pid, ExecSamples().Select(x => (x.t, x.q)).ToList());
    }

    /// <summary>A saved path that has no preview yet (it came with an opened file): bake it on its own and record it.</summary>
    public bool MakePreview(string pid)
    {
        if (EditsLocked || SavedPath(pid) is not JsonObject rec) return false;
        try { return StartPreview(pid, BakeSavedPath(rec).S); }
        catch (Exception e) { _previewJobs[pid] = ("failed", e.Message); return false; }
    }

    bool StartPreview(string pid, List<(double t, double[] q)> s)
    {
        if (s.Count < 2) { _previewJobs[pid] = ("failed", "the path isn't baked"); return false; }
        double tEnd = s[^1].t;
        int n = (int)Math.Min(PreviewMaxFrames, Math.Max(PreviewMinFrames, Math.Round(tEnd * PreviewFramesPerS)));
        var times = Enumerable.Range(0, n).Select(k => tEnd * k / (n - 1)).ToArray();
        double per = Math.Min(PreviewPlayMax, Math.Max(PreviewPlayMin, tEnd / n / 4.0));
        _previewJobs[pid] = ("recording", "");
        _previewQueue.Enqueue(new PreviewJob { Pid = pid, Samples = s, Times = times, FrameMs = (int)(per * 1000) });
        return true;
    }

    public PreviewJob TakePreviewJob() => _previewQueue.Count > 0 ? _previewQueue.Dequeue() : null;

    public void PreviewDone(string pid, string error)
    {
        _previewJobs[pid] = string.IsNullOrEmpty(error) ? ("done", "") : ("failed", error);
        Log.Info("path preview: " + pid + " " + (string.IsNullOrEmpty(error) ? "done" : error));
    }

    public void DeletePreview(string pid)
    {
        _previewJobs.Remove(pid ?? "");
        try { File.Delete(PreviewFile(pid)); } catch (Exception e) { Log.Info("path preview: delete failed " + e.Message); }
    }

    /// <summary>Joints at time t of [(t, q)] (linear between samples).</summary>
    public static double[] PreviewQAt(List<(double t, double[] q)> s, double t)
    {
        if (t <= s[0].t) return s[0].q;
        if (t >= s[^1].t) return s[^1].q;
        int i = s.FindIndex(x => x.t > t) - 1;
        var a = s[i]; var b = s[i + 1];
        double u = (t - a.t) / Math.Max(1e-9, b.t - a.t);
        return a.q.Zip(b.q, (x, y) => (1 - u) * x + u * y).ToArray();
    }

    /// <summary>The scene with the sim arm at joints q (the arm only; restored after).</summary>
    public JsonObject SceneFrameAt(double[] q)
    {
        var saved = SimQ;
        try { SimQ = q; return SceneFrame(); }
        finally { SimQ = saved; }
    }
}
