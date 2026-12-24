using System.Text.Json.Nodes;

namespace ArcsSim.Runtime;

/// <summary>What the program says: the panel right of the blocks. Lines come from the print, warning and error blocks,
/// from scripts, and from the program itself when something isn't right. The window also shows warnings and errors as bubbles.</summary>
public sealed partial class Sim
{
    public sealed class ProgLine { public string Kind, Text, Block, At; /* Own: the text is the user's, not the app's (never translated) */ public bool Own; public int N = 1; public long Seq; public readonly Queue<string> Before = new(); }
    readonly List<ProgLine> _progLog = new(); long _progLogSeq;

    /// <summary>kind: info | print | script | warning | error. A line that repeats the last one of its block counts up instead (Before: the times it came, for the window's "New line").
    /// Has its own lock: scripts and the camera threads call it.</summary>
    public void ProgLog(string kind, string text, string block = null, bool own = false)
    {
        text ??= "";
        lock (_progLog)
        {
            var last = _progLog.Count > 0 ? _progLog[^1] : null;
            var at = DateTime.Now.ToString("HH:mm:ss.fff"); long seq = ++_progLogSeq;
            if (last != null && last.Kind == kind && last.Text == text && last.Block == block && last.Own == own && kind != "info") { last.Before.Enqueue(last.At); if (last.Before.Count > 1000) last.Before.Dequeue(); last.N++; last.At = at; last.Seq = seq; }
            else _progLog.Add(new ProgLine { Kind = kind, Text = text, Block = block, At = at, Seq = seq, Own = own });
            if (_progLog.Count > 400) _progLog.RemoveRange(0, _progLog.Count - 400);
        }
        Log.Info($"program {kind}: {text.Replace("\n", "  ")}");
    }

    long ProgLogSeq { get { lock (_progLog) return _progLogSeq; } }

    JsonObject ProgLogJson()
    {
        lock (_progLog)
            return new JsonObject
            {
                ["ok"] = true, ["seq"] = _progLogSeq,
                ["lines"] = new JsonArray(_progLog.Select(l => (JsonNode)new JsonObject { ["kind"] = l.Kind, ["text"] = l.Text, ["block"] = l.Block, ["own"] = l.Own, ["at"] = l.At, ["n"] = l.N, ["before"] = new JsonArray(l.Before.Select(t => (JsonNode)t).ToArray()), ["seq"] = l.Seq }).ToArray()),
            };
    }

    void ProgLogClear() { lock (_progLog) { _progLog.Clear(); _progLogSeq++; } }
}
