using System.Text.Json.Nodes;

namespace ArcsSim.Runtime;

/// <summary>Timeline extra tracks (simulatorview.sync_camera_tracks): a cam_&lt;oid&gt; track per Camera component with
/// record keys {t, rec}, one "look_sim" Look At track while the Sim Arm Cursor has Look At (bars rebuilt on bake,
/// path_bake.update_look_bars), the gimbal tracks, and tracks added by hand in dev mode ("dev_...").</summary>
public partial class Sim
{
    public const string LookTrackId = "look_sim";
    /// <summary>Record commands go this long before their key (simulatorview.REC_LEAD_S).</summary>
    public const double RecLeadS = 0.5;

    /// <summary>Look At bars [{t0, t1, name, tool, offset, pos_offset, single}], rebuilt on bake (per arm).</summary>
    public JsonArray LookBars = new();

    static string CamTrackName(string name) => name.Trim().EndsWith(" camera", StringComparison.OrdinalIgnoreCase) ? name.Trim() : name.Trim() + " camera";

    /// <summary>Camera and Look At tracks follow their objects; other tracks are kept as they are.</summary>
    public void SyncCameraTracks()
    {
        var cams = new List<(string id, string name)>();
        if (SimCamera != null) cams.Add(("sim", "Sim Arm Cursor"));
        foreach (var o in Objects) if (o["camera"] != null) cams.Add((o["id"]?.ToString(), o["name"]?.ToString() ?? o["id"]?.ToString() ?? "object"));
        var ids = cams.ToDictionary(c => c.id, c => c.name);
        var keep = new JsonArray(); var seen = new HashSet<string>();
        foreach (var n in Tracks.ToList())
        {
            if (n is JsonObject tr && tr["id"]?.ToString() is string tid)
            {
                if (tid == LookTrackId) continue;
                if (tid.StartsWith("cam_"))
                {
                    var oid = tid[4..];
                    if (!ids.ContainsKey(oid) || !seen.Add(oid)) continue;
                    tr["name"] = CamTrackName(ids[oid]); tr["camera"] = true;
                }
            }
            keep.Add(n?.DeepClone());
        }
        foreach (var (oid, name) in cams)
            if (!seen.Contains(oid)) keep.Add(new JsonObject { ["id"] = "cam_" + oid, ["name"] = CamTrackName(name), ["camera"] = true, ["keys"] = new JsonArray() });
        if (Truthy(SimTrack["added"]) || Waypoints.Any(w => TrackOn(w.TrackObject))) keep.Add(new JsonObject { ["id"] = LookTrackId, ["name"] = "Look At", ["look"] = true, ["keys"] = new JsonArray() });
        Tracks = keep;
    }

    /// <summary>The tracks for the status, synced to the cameras and Look At first.</summary>
    JsonArray TracksForStatus() { SyncCameraTracks(); return Tracks.DeepClone().AsArray(); }

    JsonObject TrackById(string id) => Tracks.OfType<JsonObject>().FirstOrDefault(t => t["id"]?.ToString() == id);
    static bool KeyRec(JsonNode k) => Truthy(k?["rec"]) || Truthy(k?["record"]) || Truthy(k?["v"]);
    static double KeyT(JsonNode k) => Num(k?["t"]) ?? 0;

    /// <summary>Recording wanted for a camera at time t: Manual's own state, else the last record key at or before t + lead.</summary>
    public bool CameraRecordAt(string oid, double t, double lead = RecLeadS)
    {
        var cam = oid == "sim" ? SimCamera : FindObject(oid)?["camera"] as JsonObject;
        if (cam != null && Truthy(cam["manual"])) return Truthy(cam["recording"]);
        bool rec = false;
        foreach (var k in ((TrackById("cam_" + oid)?["keys"] as JsonArray) ?? new()).OrderBy(KeyT))
            if (KeyT(k) <= t + lead + 1e-9) rec = KeyRec(k); else break;
        return rec;
    }

    /// <summary>Add a start (rec) or stop key on a camera's track at t (a key already at t is replaced).</summary>
    public bool AddRecKey(string oid, double t, bool rec)
    {
        SyncCameraTracks();
        var tr = TrackById("cam_" + oid);
        if (tr == null) return false;
        PushHistory();
        var keys = tr["keys"] as JsonArray ?? new JsonArray();
        t = Math.Max(0, Math.Round(SnapT(t), 4));
        foreach (var k in keys.ToList()) if (Math.Abs(KeyT(k) - t) < 1e-6) keys.Remove(k);
        keys.Add(new JsonObject { ["t"] = t, ["rec"] = rec });
        tr["keys"] = new JsonArray(keys.OrderBy(KeyT).Select(k => k?.DeepClone()).ToArray());
        Version++;
        return true;
    }

    /// <summary>Edit the keys of a camera or dev track: move (index -> t), delete (indices), paste ({t, rec} at t0).</summary>
    public string EditTrackKeys(string tid, string act, JsonObject b)
    {
        var tr = TrackById(tid);
        if (tr == null || tr["look"] != null || tr["gimbal"] != null) return "no such track";
        var keys = (tr["keys"] as JsonArray ?? new()).Select(k => (JsonObject)k.DeepClone()).OrderBy(KeyT).ToList();
        switch (act)
        {
            case "move":
            {
                var moves = (b["moves"] as JsonArray ?? new()).OfType<JsonObject>().Select(m => ((int)(Num(m["index"]) ?? -1), Num(m["t"]) ?? 0)).Where(m => m.Item1 >= 0 && m.Item1 < keys.Count).ToList();
                var moving = moves.Select(m => m.Item1).ToHashSet();
                foreach (var (i, nt) in moves)
                {
                    double t = Math.Max(0, Math.Round(SnapT(nt), 4));
                    // stop 0.02 s short of the keys that stay
                    foreach (var (k, j) in keys.Select((k, j) => (k, j))) if (!moving.Contains(j) && Math.Abs(KeyT(k) - t) < 0.02) return "keys must be 0.02 s apart";
                    keys[i]["t"] = t;
                }
                break;
            }
            case "delete":
            {
                var del = (b["indices"] as JsonArray ?? new()).Select(n => (int)(Num(n) ?? -1)).ToHashSet();
                keys = keys.Where((_, j) => !del.Contains(j)).ToList();
                break;
            }
            case "paste":
            {
                var src = (b["keys"] as JsonArray ?? new()).OfType<JsonObject>().ToList();
                if (src.Count == 0) return "nothing to paste";
                double t0 = src.Min(KeyT), at = Num(b["t"]) ?? 0;
                foreach (var k in src)
                {
                    double t = Math.Max(0, Math.Round(at + KeyT(k) - t0, 4));
                    keys.RemoveAll(x => Math.Abs(KeyT(x) - t) < 1e-6);
                    keys.Add(new JsonObject { ["t"] = t, ["rec"] = KeyRec(k) });
                }
                break;
            }
            default: return "unknown action";
        }
        PushHistory();
        tr["keys"] = new JsonArray(keys.OrderBy(KeyT).Select(k => (JsonNode)k).ToArray());
        Version++;
        return null;
    }

    /// <summary>Dev mode: add a free track (record keys like a camera's) or delete one added that way.</summary>
    public string AddDevTrack(string name)
    {
        PushHistory();
        int n = 1; while (TrackById("dev_" + n) != null) n++;
        Tracks.Add(new JsonObject { ["id"] = "dev_" + n, ["name"] = string.IsNullOrWhiteSpace(name) ? $"Track {n}" : name.Trim(), ["dev"] = true, ["keys"] = new JsonArray() });
        Version++;
        return "dev_" + n;
    }

    public bool DeleteDevTrack(string tid)
    {
        var tr = TrackById(tid);
        if (tr == null || !Truthy(tr["dev"])) return false;
        PushHistory(); Tracks.Remove(tr); Version++;
        return true;
    }

    /// <summary>The Look At row: solid bars, one per run of time aimed at one target (with the same offsets), a thin
    /// "single" bar for a waypoint that shares its Look At with neither neighbour, and a "blend" block on spans between two
    /// targets: the bars of both targets overlap across it and the aim turns from one to the other there.</summary>
    /// <summary>A Look At target as the user sees it: the 3D object's name (records keep its id).</summary>
    string TrackLabel(string name)
    {
        if (string.IsNullOrEmpty(name)) return "";
        if (IsPrimary(name)) return "Primary target";
        return FindObject(name)?["name"]?.ToString() is string n && n != "" ? n : name;
    }

    public void UpdateLookBars()
    {
        var bars = new List<JsonObject>(); var blends = new List<JsonObject>(); var covered = new HashSet<int>();
        JsonObject Bar(double t0, double t1, JsonObject s, bool single) => new()
        {
            ["t0"] = t0, ["t1"] = t1, ["name"] = TrackLabel(s["name"]?.ToString()), ["tool"] = s["tool"]?.ToString() ?? "",
            ["offset"] = new JsonArray((Arr(s["offset"]) ?? new double[3]).Take(3).Select(v => (JsonNode)v).ToArray()),
            ["pos_offset"] = new JsonArray((Arr(s["pos_offset"]) ?? new double[3]).Take(3).Select(v => (JsonNode)v).ToArray()),
            ["single"] = single,
        };
        var recs = new List<JsonObject>();   // the record of each bar, to merge runs
        void Piece(double t0, double t1, JsonObject rec)
        {
            if (t1 - t0 < 1e-6) return;
            if (bars.Count > 0 && SameTrack(recs[^1], rec) && Math.Abs((Num(bars[^1]["t1"]) ?? 0) - t0) < 1e-6) { bars[^1]["t1"] = t1; return; }
            for (int j = bars.Count - 1; j >= 0; j--)   // an overlapping bar of the same target (after a blend) grows instead
                if (SameTrack(recs[j], rec) && (Num(bars[j]["t1"]) ?? 0) >= t0 - 1e-6) { bars[j]["t1"] = Math.Max(Num(bars[j]["t1"]) ?? 0, t1); return; }
            bars.Add(Bar(t0, t1, rec, false)); recs.Add(rec);
        }
        for (int i = 0; i + 1 < Waypoints.Count; i++)
        {
            var a = Waypoints[i].TrackObject; var b = Waypoints[i + 1].TrackObject;
            if (!TrackOn(a) || !TrackOn(b)) continue;
            if (Waypoints[i].T is not double ta || Waypoints[i + 1].T is not double tb) continue;
            covered.Add(i); covered.Add(i + 1);
            if (SameTrack(a, b)) { Piece(ta, tb, a); continue; }
            var (f0, f1) = LookBlendOf(i);
            double b0 = ta + (tb - ta) * f0, b1 = ta + (tb - ta) * f1;
            Piece(ta, Math.Max(b1, ta + 1e-5), a);
            Piece(Math.Min(b0, tb - 1e-5), tb, b);
            blends.Add(new JsonObject { ["seg"] = i, ["t0"] = b0, ["t1"] = b1, ["ta"] = ta, ["tb"] = tb, ["from"] = TrackLabel(a["name"]?.ToString()), ["to"] = TrackLabel(b["name"]?.ToString()) });
        }
        for (int i = 0; i < Waypoints.Count; i++)
            if (!covered.Contains(i) && TrackOn(Waypoints[i].TrackObject) && Waypoints[i].T is double t) bars.Add(Bar(t, t, Waypoints[i].TrackObject, true));
        LookBars = new JsonArray(bars.OrderBy(x => Num(x["t0"])).ThenBy(x => Num(x["t1"])).Concat(blends.Select(x => { x["blend"] = true; return x; })).Select(x => (JsonNode)x).ToArray());
    }
}
