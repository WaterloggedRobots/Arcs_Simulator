using System.Text.Json.Nodes;
using ArcsSim.MathUtil;
using ArcsSim.Path;

namespace ArcsSim.Runtime;

/// <summary>
/// Undo / redo. Every user action is one step, whatever it changed:
///   - <see cref="_base"/> is the state after the last step. <see cref="Commit"/> compares the state now with it and,
///     when they differ, pushes the base onto the undo stack and takes the new state as the base.
///   - Every POST route commits after it ran (Routes.Post / Routes.Call), so an edit that forgot to call
///     <see cref="PushHistory"/> is still undone. A gizmo drag commits at its start and on release: one step per drag.
///   - A bake commits before it starts and takes its result as the base, so baking is not an undo step.
/// The state is the waypoints (handles, times, profiles, Look At, hand-set frame times), scene objects (cameras
/// included), tracks, the arm base, the Sim Arm Cursor's Look At and Camera, the arm's collider and the saved points.
/// Baked spans are kept by their curve's signature, so undo puts back the frames each span had (and their times)
/// instead of showing the frames of the state undone.
/// </summary>
public sealed partial class Sim
{
    List<JsonObject> _undo = new(), _redo = new();
    JsonObject _base; string _baseStr;
    /// <summary>Baked spans seen, by curve signature (SegSig): undo / redo take them back.</summary>
    Dictionary<string, Segment> _segCache = new();
    Queue<string> _segCacheOrder = new();
    /// <summary>A gizmo drag is open: commits wait for its release.</summary>
    bool _dragOpen;

    /// <summary>Kept for the edits that call it before they change the state: makes sure there is a base to undo to.</summary>
    public void PushHistory()
    {
        EnsureBase();
        Version++;
    }

    public void EnsureBase() { if (_base == null) Rebase(); }

    /// <summary>The state now becomes the base, with no undo step (file load, after a bake).</summary>
    public void Rebase()
    {
        CacheSegments();
        _base = Snapshot(); _baseStr = CompareKey(_base);
    }

    /// <summary>End of a user action: one undo step if anything changed since the last one.</summary>
    public bool Commit()
    {
        if (_dragOpen) return false;
        if (_base == null) { Rebase(); return false; }
        CacheSegments();
        var now = Snapshot(); var key = CompareKey(now);
        if (key == _baseStr) return false;
        Log.Info("undo step: " + string.Join(", ", now.Where(kv => kv.Value?.ToJsonString() != _base[kv.Key]?.ToJsonString()).Select(kv => kv.Key)));
        _undo.Add(_base);
        if (_undo.Count > 100) _undo.RemoveAt(0);
        _redo.Clear();
        _base = now; _baseStr = key;
        Version++;
        try { Edited?.Invoke(); } catch { }
        return true;
    }

    /// <summary>Gizmo drag start / release (the 3D view): the drag is one step.</summary>
    public void BeginDrag() { _dragOpen = false; Commit(); _dragOpen = true; }
    public void EndDrag() { if (!_dragOpen) return; _dragOpen = false; Commit(); }

    /// <summary>Drop what changed since the last step (a cancelled drag), with no undo step.</summary>
    public void RevertToBase()
    {
        if (_base == null) return;
        _dragOpen = false;
        Restore(_base);
        _base = Snapshot(); _baseStr = CompareKey(_base);
    }

    public void ClearHistory() { _undo.Clear(); _redo.Clear(); _dragOpen = false; _base = null; Rebase(); }

    public bool CanUndo => _undo.Count > 0 || (_base != null && CompareKey(Snapshot()) != _baseStr);
    public bool CanRedo => _redo.Count > 0;

    JsonObject Snapshot()
    {
        // the camera / Look At / gimbal tracks follow their objects: sync them first, so that syncing is never a step
        SyncCameraTracks(); Gimbals.SyncTracks(this);
        return SnapshotRaw();
    }

    JsonObject SnapshotRaw() => new()
    {
        ["waypoints"] = new JsonArray(Waypoints.Select((w, i) => (JsonNode)w.ToJson(i, Waypoints.Count, null, null)).ToArray()),
        ["wp_label"] = _wpLabel,
        ["objects"] = new JsonArray(Objects.Select(o => (JsonNode)o.DeepClone()).ToArray()),
        ["tracks"] = Tracks.DeepClone(),
        ["arm_base"] = new JsonObject { ["pos"] = ArmBase.P.ToJson(), ["wxyz"] = ArmBase.Q.ToJson() },
        ["sim_track"] = SimTrack.DeepClone(), ["bot_collider"] = BotCollider?.DeepClone(),
        ["sim_camera"] = SimCamera?.DeepClone(),
        ["sim_poses"] = new JsonArray(SimPoses.Select(p => (JsonNode)p.DeepClone()).ToArray()),
        ["program"] = ProgSave(),
    };

    /// <summary>What decides whether anything changed: the snapshot without what follows by itself from the rest
    /// (joints the bake / IK fill in, objects' world poses from their parents, animated objects' poses from the playhead).</summary>
    static string CompareKey(JsonObject snap)
    {
        var c = (JsonObject)snap.DeepClone();
        foreach (var w in (c["waypoints"] as JsonArray ?? new()).OfType<JsonObject>()) { if (w["joints_set"]?.GetValue<bool>() != true) w.Remove("joints"); w.Remove("q_dirty"); }   // typed-in joints are an edit
        foreach (var o in (c["objects"] as JsonArray ?? new()).OfType<JsonObject>())
        {
            o.Remove("pos"); o.Remove("wxyz"); o.Remove("mesh_error");
            if (o["camera"] is JsonObject cam) { cam.Remove("recording"); cam.Remove("rec_on"); }   // recording by hand is no edit
            if (o["anim"] is JsonObject) { o.Remove("local_pos"); o.Remove("local_wxyz"); o.Remove("scale"); }
        }
        (c["sim_camera"] as JsonObject)?.Remove("recording");
        return c.ToJsonString();
    }

    void CacheSegments()
    {
        for (int i = 0; i < Segments.Count && i + 1 < Waypoints.Count; i++)
        {
            var s = Segments[i];
            if (s.Status != "ok" || s.Sig == null || s.Sig != SegSig(i)) continue;
            if (!_segCache.ContainsKey(s.Sig)) _segCacheOrder.Enqueue(s.Sig);
            _segCache[s.Sig] = s;
        }
        while (_segCacheOrder.Count > 600) _segCache.Remove(_segCacheOrder.Dequeue());
    }

    static Segment CloneSeg(Segment s) => new()
    {
        Status = s.Status, Timing = "uncalc", Samples = s.Samples.Select(x => x.Clone()).ToList(), Error = s.Error, Sig = s.Sig,
        LimitFail = s.LimitFail, Dense = s.Dense?.ToList(), DenseSig = s.DenseSig, DenseTried = s.DenseTried,
    };

    void Restore(JsonObject s)
    {
        Waypoints = (s["waypoints"] as JsonArray).Select(n => Waypoint.FromJson((JsonObject)n)).ToList();
        if (Num(s["wp_label"]) is double wl) _wpLabel = Math.Max(_wpLabel, (int)wl);
        var films = Objects.Where(o => ByHand(o["camera"] as JsonObject)).Select(o => o["id"]?.ToString()).ToHashSet();
        Objects = (s["objects"] as JsonArray).Select(n => (JsonObject)n.DeepClone()).ToList();
        foreach (var o in Objects) KeepRecording(new[] { o["camera"] as JsonObject }, _ => films.Contains(o["id"]?.ToString()));
        Tracks = (JsonArray)s["tracks"].DeepClone();
        var ab = s["arm_base"] as JsonObject;
        ArmBase = new Pose(Vec3.From(Arr(ab?["pos"])), Quat.From(Arr(ab?["wxyz"]))); Kin.Base = ArmBase;
        if (s["sim_track"] is JsonObject st) SimTrack = (JsonObject)st.DeepClone();
        BotCollider = s["bot_collider"]?.DeepClone() as JsonObject;
        if (s.ContainsKey("sim_camera")) SimCamera = s["sim_camera"]?.DeepClone() as JsonObject;
        KeepRecording(new[] { SimCamera }, _ => false);
        if (s["sim_poses"] is JsonArray sp) SimPoses = sp.Select(n => (JsonObject)n.DeepClone()).ToList();
        if (s["program"] is JsonObject pg && pg.ToJsonString() != ProgSave().ToJsonString()) { ProgHighlight(null); ProgLoad(pg); }
        Gimbals.AfterRestore(this);
        DeselectAll();
        // each span: the frames it had when it was baked at this shape, else unbaked (no stale frames of the undone state)
        Segments = new List<Segment>();
        for (int i = 0; i + 1 < Waypoints.Count; i++)
            Segments.Add(_segCache.TryGetValue(SegSig(i), out var seg) ? CloneSeg(seg) : new Segment());
        BakeGeneration++;
        InvalidateTiming();   // frame times from the restored keyframes, profiles and hand-set times
        UpdateLookBars();     // the Look At row follows the restored Look At records
        PendingBreak = null;
        _animT = double.NaN;  // animated objects take their pose at the playhead again
        Version++;
    }

    public bool Undo()
    {
        if (EditsLocked) return false;
        EndDrag();   // a drag still open is the step undone first
        if (_undo.Count == 0) return false;
        CacheSegments();
        _redo.Add(_base);
        Restore(_undo[^1]); _undo.RemoveAt(_undo.Count - 1);
        _base = Snapshot(); _baseStr = CompareKey(_base);
        return true;
    }

    public bool Redo()
    {
        if (_redo.Count == 0 || EditsLocked) return false;
        EndDrag();
        if (_redo.Count == 0) return false;   // the drag was a new step: the redo steps are gone
        CacheSegments();
        _undo.Add(_base);
        Restore(_redo[^1]); _redo.RemoveAt(_redo.Count - 1);
        _base = Snapshot(); _baseStr = CompareKey(_base);
        return true;
    }
}
