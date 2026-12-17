using System.Text.Json.Nodes;
using ArcsSim.MathUtil;
using ArcsSim.Path;

namespace ArcsSim.Runtime;

/// <summary>
/// Pauses: consecutive keyframes at one pose (a "pause chain"; two make a pause pair).
///   - Bezier handles: inside a chain they sit on the keyframes (the arm stands still). The chain's first keyframe
///     keeps the bend in from the keyframe before; its last keyframe has the bend out to the next. A keyframe added
///     or pasted at a keyframe's pose (a pause added mid path) takes over that part of the bend, so the path keeps
///     its shape with a stop in it; removing one of them fuses the bend back (<see cref="InsertFix"/>, <see cref="DeleteFix"/>).
///   - Reset Path Curve (keyframe menu): the spans around a keyframe (or its chain) go back to straight thirds.
///   - The timeline draws a chain as one block. Picking the block selects its first keyframe in "chain" mode: moving
///     it in 3D moves the whole chain. A keyframe picked inside the opened block moves alone; on release the window
///     asks: Break pause (keep it), Move all (the others follow, the pause stays) or Cancel (back where it was).
/// </summary>
public sealed partial class Sim
{
    /// <summary>The selected waypoint was picked as its pause chain (timeline block or 3D view): moves carry the chain.</summary>
    public bool ChainMove;
    /// <summary>A pause keyframe moved alone out of its chain: the window asks what to do ({index, a, b}).</summary>
    public JsonObject PendingBreak;
    (int a, int b)? _moveChain; bool _moveAll;

    static bool OnPoint(Vec3? h, Vec3 p) => h is not Vec3 v || (v - p).Length < 1e-6;
    static bool SamePos(Waypoint a, Waypoint b) => (a.Pos - b.Pos).Length < 1e-4;
    static Vec3 Third(Vec3 from, Vec3 to) => from + (to - from) / 3.0;

    /// <summary>Runs of 2+ consecutive keyframes at one pose (position and turn), first and last index.</summary>
    public List<(int a, int b)> PauseChains()
    {
        var o = new List<(int, int)>();
        for (int i = 0; i < Waypoints.Count;)
        {
            int j = i;
            while (j + 1 < Waypoints.Count && PosesEqual(Waypoints[j], Waypoints[j + 1])) j++;
            if (j > i) o.Add((i, j));
            i = j + 1;
        }
        return o;
    }

    public (int a, int b)? PauseChainAt(int i)
    {
        foreach (var c in PauseChains()) if (i >= c.a && i <= c.b) return c;
        return null;
    }

    /// <summary>The run of keyframes at waypoint i's position (just i when alone).</summary>
    (int a, int b) PosRun(int i)
    {
        int a = i, b = i;
        while (a > 0 && SamePos(Waypoints[a - 1], Waypoints[a])) a--;
        while (b + 1 < Waypoints.Count && SamePos(Waypoints[b], Waypoints[b + 1])) b++;
        return (a, b);
    }

    /// <summary>Waypoint k was just inserted: split the bend of the span it landed in when it makes a pause.</summary>
    void InsertFix(int k)
    {
        var w = Waypoints[k];
        var p = k > 0 ? Waypoints[k - 1] : null;
        var n = k + 1 < Waypoints.Count ? Waypoints[k + 1] : null;
        bool sp = p != null && SamePos(p, w), sn = n != null && SamePos(w, n);
        if (sp)
        {
            // joins the end of p's stop: p's way out becomes w's, p's handle goes onto p
            if (!sn) w.OutCtrl = n == null ? null : !OnPoint(p.OutCtrl, p.Pos) ? p.OutCtrl.Value - p.Pos + w.Pos : Third(w.Pos, n.Pos);
            else { w.OutCtrl = w.Pos; n.InCtrl = n.Pos; }
            p.OutCtrl = p.Pos; w.InCtrl = w.Pos;
        }
        else if (sn)
        {
            // joins the start of n's stop: n's way in becomes w's
            w.InCtrl = p == null ? null : !OnPoint(n.InCtrl, n.Pos) ? n.InCtrl.Value - n.Pos + w.Pos : w.Pos + (p.Pos - w.Pos) / 3.0;
            n.InCtrl = n.Pos; w.OutCtrl = w.Pos;
        }
        else
        {
            // an ordinary keyframe, perhaps dropped inside a stop: the spans either side get thirds instead of handles on the points
            if (p != null && OnPoint(p.OutCtrl, p.Pos)) p.OutCtrl = Third(p.Pos, w.Pos);
            if (n != null && OnPoint(n.InCtrl, n.Pos)) n.InCtrl = Third(n.Pos, w.Pos);
            if (p != null && w.InCtrl is Vec3 wi && OnPoint(wi, w.Pos)) w.InCtrl = Third(w.Pos, p.Pos);
            if (n != null && w.OutCtrl is Vec3 wo && OnPoint(wo, w.Pos)) w.OutCtrl = Third(w.Pos, n.Pos);
        }
        PlaceSegmentCtrls(k);
    }

    /// <summary>Waypoint k is about to be removed: a stop it ends or starts hands its bend back (fuse).</summary>
    void DeleteFix(int k)
    {
        var w = Waypoints[k];
        var p = k > 0 ? Waypoints[k - 1] : null;
        var n = k + 1 < Waypoints.Count ? Waypoints[k + 1] : null;
        bool sp = p != null && SamePos(p, w), sn = n != null && SamePos(w, n);
        if (sp && !sn) p.OutCtrl = n == null ? null : !OnPoint(w.OutCtrl, w.Pos) ? w.OutCtrl.Value - w.Pos + p.Pos : Third(p.Pos, n.Pos);
        else if (sn && !sp) n.InCtrl = p == null ? null : !OnPoint(w.InCtrl, w.Pos) ? w.InCtrl.Value - w.Pos + n.Pos : Third(n.Pos, p.Pos);
        else if (!sp && !sn && p != null && n != null && SamePos(p, n)) { p.OutCtrl = p.Pos; n.InCtrl = n.Pos; }   // the two either side make a stop now
    }

    /// <summary>After keyframes change order: handles on the points inside stops, thirds where a stop came apart.</summary>
    void NormalizePauseHandles()
    {
        for (int s = 0; s + 1 < Waypoints.Count; s++)
        {
            var a = Waypoints[s]; var b = Waypoints[s + 1];
            if (SamePos(a, b)) { a.OutCtrl = a.Pos; b.InCtrl = b.Pos; continue; }
            if (OnPoint(a.OutCtrl, a.Pos) && OnPoint(b.InCtrl, b.Pos)) { a.OutCtrl = Third(a.Pos, b.Pos); b.InCtrl = Third(b.Pos, a.Pos); }
        }
    }

    /// <summary>Keyframe menu "Reset Path Curve": the spans either side of each keyframe (or of its stop) bend no more:
    /// handles at thirds of the straight line to the keyframes before / after, on the points inside a stop.</summary>
    public JsonObject ResetPathCurve(IEnumerable<int> idxs)
    {
        if (EditsLocked) return new JsonObject { ["ok"] = false, ["error"] = "stop playback first" };
        var list = idxs.Where(i => i >= 0 && i < Waypoints.Count).Distinct().ToList();
        if (list.Count == 0 || Waypoints.Count < 2) return new JsonObject { ["ok"] = false, ["error"] = "no keyframe" };
        PushHistory();
        int first = int.MaxValue;
        foreach (var i in list)
        {
            var (a, b) = PosRun(i);
            for (int j = a; j < b; j++) { Waypoints[j].OutCtrl = Waypoints[j].Pos; Waypoints[j + 1].InCtrl = Waypoints[j + 1].Pos; }
            if (a > 0) { var p = Waypoints[a - 1]; var w = Waypoints[a]; p.OutCtrl = Third(p.Pos, w.Pos); w.InCtrl = Third(w.Pos, p.Pos); }
            if (b + 1 < Waypoints.Count) { var w = Waypoints[b]; var n = Waypoints[b + 1]; w.OutCtrl = Third(w.Pos, n.Pos); n.InCtrl = Third(n.Pos, w.Pos); }
            first = Math.Min(first, a);
        }
        InvalidateFrom(Math.Max(0, first - 1));
        Version++;
        return new JsonObject { ["ok"] = true, ["count"] = list.Count };
    }

    /// <summary>Move every keyframe of stop [a, b] to one pose; the stop's bends in / out ride along.</summary>
    void MoveChainTo(int a, int b, Vec3 pos, Quat wxyz, double[] q, bool jointsSet = false)
    {
        wxyz = wxyz.Normalized();
        var d = pos - Waypoints[a].Pos;
        if (Waypoints[a].InCtrl is Vec3 ic && a > 0) Waypoints[a].InCtrl = ic + d;
        if (Waypoints[b].OutCtrl is Vec3 oc && b + 1 < Waypoints.Count) Waypoints[b].OutCtrl = oc + d;
        if (q == null)
        {
            jointsSet = false;
            q = IkToPose(EeFromCursor(pos, wxyz), Waypoints[a].Q ?? SimQ);
        }
        for (int j = a; j <= b; j++)
        {
            var w = Waypoints[j];
            w.Pos = pos; w.Wxyz = wxyz;
            if (j > a) w.InCtrl = pos;
            if (j < b) w.OutCtrl = pos;
            if (q != null) { w.Q = MathX.Copy(q); w.QDirty = false; } else w.QDirty = true;
            w.JointsSet = q != null && jointsSet;
        }
        // a span out of the stop whose handles sat on its ends unfolds to thirds (as MoveWaypoint does)
        foreach (var (s0, s1) in new[] { (a - 1, a), (b, b + 1) })
        {
            if (s0 < 0 || s1 >= Waypoints.Count) continue;
            var x = Waypoints[s0]; var y = Waypoints[s1];
            if (OnPoint(x.OutCtrl, x.Pos) && OnPoint(y.InCtrl, y.Pos) && !SamePos(x, y)) { x.OutCtrl = Third(x.Pos, y.Pos); y.InCtrl = Third(y.Pos, x.Pos); }
        }
        SyncSegmentCount();
        for (int s = Math.Max(0, a - 1); s <= Math.Min(Segments.Count - 1, b); s++) Segments[s] = new Segment();
        BakeGeneration++;
        Version++;
    }

    /// <summary>The user moves waypoint i (gizmo or Properties). start: the first move of the drag. Picked as its
    /// stop (ChainMove), the whole stop moves; picked alone inside a stop, it moves alone and a break is pending.</summary>
    public void MoveWaypointUser(int i, Vec3 pos, Quat wxyz, double[] q, bool start, bool jointsSet = false)
    {
        if (i < 0 || i >= Waypoints.Count || EditsLocked) return;
        if (start)
        {
            _moveChain = PauseChainAt(i);
            _moveAll = ChainMove && _moveChain != null;
            PendingBreak = null;
        }
        if (_moveAll && _moveChain is var (a, b) && i >= a && i <= b) { MoveChainTo(a, b, pos, wxyz, q, jointsSet); return; }
        MoveWaypoint(i, pos, wxyz, q, jointsSet);
        if (_moveChain is var (ca, cb) && i >= ca && i <= cb)
            PendingBreak = new JsonObject { ["index"] = i, ["a"] = ca, ["b"] = cb };
    }

    /// <summary>End of a user move: true when the moved keyframe left its stop and the window has to ask (the move
    /// stays uncommitted until <see cref="ResolveBreak"/>); else the move becomes one undo step.</summary>
    public bool FinishUserMove()
    {
        if (PendingBreak is JsonObject pb && (int)(Num(pb["index"]) ?? -1) is int i && i >= 0 && i < Waypoints.Count)
        {
            int a = (int)(Num(pb["a"]) ?? i), b = (int)(Num(pb["b"]) ?? i);
            int other = i == a ? a + 1 : a;
            if (other <= b && other < Waypoints.Count && !PosesEqual(Waypoints[i], Waypoints[other])) { _dragOpen = true; return true; }
        }
        PendingBreak = null; _moveChain = null;
        EndDrag();
        return false;
    }

    /// <summary>The answer to a pending break: "break" keeps the move (the stop is split), "move_all" moves the rest
    /// of the stop to it (the pause stays), "cancel" puts the keyframe back. One undo step (none for cancel).</summary>
    public JsonObject ResolveBreak(string choice)
    {
        if (PendingBreak is not JsonObject pb) { _dragOpen = false; return new JsonObject { ["ok"] = false, ["error"] = "nothing pending" }; }
        int i = (int)(Num(pb["index"]) ?? -1), a = (int)(Num(pb["a"]) ?? i), b = (int)(Num(pb["b"]) ?? i);
        PendingBreak = null; _moveChain = null;
        switch (choice)
        {
            case "move_all":
            {
                var w = Waypoints[i]; var pos = w.Pos; var wxyz = w.Wxyz; var q = MathX.Copy(w.Q); bool js = w.JointsSet;
                RevertToBase();
                MoveChainTo(a, b, pos, wxyz, q, js);
                _dragOpen = false; Commit();
                break;
            }
            case "cancel": RevertToBase(); break;
            default: _dragOpen = false; Commit(); break;   // break pause
        }
        if (i >= 0 && i < Waypoints.Count) SelectWaypoint(i);
        Version++;
        return new JsonObject { ["ok"] = true, ["choice"] = choice ?? "break" };
    }
}
