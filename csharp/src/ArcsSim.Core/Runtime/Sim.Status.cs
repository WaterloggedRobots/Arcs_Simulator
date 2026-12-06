using System.Text.Json.Nodes;
using ArcsSim.MathUtil;

namespace ArcsSim.Runtime;

/// <summary>The JSON the page polls: same field names as webui.py's /api/status and /api/clock.</summary>
public sealed partial class Sim
{
    static JsonArray A(IEnumerable<double> v) => new(v.Select(x => (JsonNode)x).ToArray());

    string KeyStatus(int i)
    {
        Segment(i - 1, out var l); Segment(i, out var r);
        var segs = new[] { l, r }.Where(s => s != null).ToList();
        if (segs.Count == 0) return "unbaked";
        if (segs.Any(s => s.Status == "fail")) return "fail";
        if (segs.Any(s => s.Status != "ok")) return "unbaked";
        if (segs.Any(s => s.Timing == "too_fast")) return "too_fast";
        if (segs.Any(s => s.Timing == "uncalc")) return "uncalc";
        return "ok";
    }
    void Segment(int i, out Path.Segment s) => s = i >= 0 && i < Segments.Count ? Segments[i] : null;

    /// <summary>timeline.timeline_payload: keyframes, samples (interior frames), spans (hops).</summary>
    public JsonObject TimelinePayload()
    {
        var kfs = new JsonArray();
        for (int i = 0; i < Waypoints.Count; i++)
        {
            var w = Waypoints[i];
            kfs.Add(new JsonObject
            {
                ["index"] = i, ["track"] = "arm", ["kind"] = "key", ["t"] = w.T, ["pos"] = w.Pos.ToJson(), ["wxyz"] = w.Wxyz.ToJson(),
                ["q"] = w.Q == null ? null : A(w.Q), ["status"] = KeyStatus(i), ["mode"] = w.Mode, ["force_fk"] = w.ForceFk,
                ["smooth"] = w.Smooth?.DeepClone(), ["clip_id"] = w.ClipId, ["clip_name"] = w.ClipName, ["clip_locked"] = w.ClipLocked, ["clip_path"] = w.ClipPath,
            });
        }
        var samples = new JsonArray(); var spans = new JsonArray();
        var keyTimes = Waypoints.Where(w => w.T != null).Select(w => Math.Round(w.T.Value, 3)).ToHashSet();
        for (int i = 0; i < Segments.Count; i++)
        {
            var seg = Segments[i];
            string segUi = seg.Status != "ok" ? seg.Status : seg.Timing == "too_fast" ? "too_fast" : seg.Timing == "uncalc" ? "uncalc" : "ok";
            for (int k = 1; k < seg.Samples.Count - 1; k++)
            {
                var sm = seg.Samples[k];
                if (sm.T == null || (sm.Q == null && seg.Status != "ok")) continue;
                double t = sm.T.Value;
                if (keyTimes.Any(kt => Math.Abs(t - kt) < 0.012) || sm.U < 0.02 || sm.U > 0.98) continue;
                var hop = k - 1 < seg.Hops.Count ? seg.Hops[k - 1] : null;
                string st = segUi == "too_fast" ? (hop?.Over == true ? "too_fast" : "ok") : segUi == "pending" ? "unbaked" : segUi;
                if (i + 1 < Waypoints.Count && Waypoints[i].T is double ta && Waypoints[i + 1].T is double tb && !(ta - 1e-6 <= t && t <= tb + 1e-6)) st = "out";
                samples.Add(new JsonObject { ["seg"] = i, ["index"] = k, ["kind"] = "sample", ["t"] = t, ["status"] = st, ["speed"] = hop?.Speed, ["limit"] = hop?.Limit });
            }
            if (seg.Status == "ok")
                foreach (var h in seg.Hops) spans.Add(h.ToJson(segUi == "too_fast" ? (h.Over ? "too_fast" : "ok") : segUi));
        }
        return new JsonObject
        {
            ["keyframes"] = kfs, ["samples"] = samples, ["spans"] = spans,
            ["runnable"] = IsRunnable && !samples.Any(s => s?["status"]?.ToString() == "out"),
            ["sim_runnable"] = IsSimPlayable, ["ik_ok"] = Segments.Count > 0 && Segments.All(s => s.Status == "ok"),
            ["path_distance"] = PathDistance(), ["t_end"] = PathEnd,
        };
    }

    public JsonObject BakeStatus()
    {
        int ikPts = Segments.Sum(s => s.Samples.Count(x => x.Q != null)), ikTot = Segments.Sum(s => s.Samples.Count);
        int sOk = 0, sFail = 0, sPend = 0;
        foreach (var s in Segments)
        {
            int n = Math.Max(0, s.Samples.Count - 1);
            if (s.Status != "ok") sPend += n; else if (s.Timing == "ok") sOk += n; else if (s.Timing == "too_fast") sFail += n; else sPend += n;
        }
        return new JsonObject
        {
            ["spacing"] = Spacing, ["segments"] = Segments.Count,
            ["ok"] = Segments.Count(s => s.Status == "ok"), ["fail"] = Segments.Count(s => s.Status == "fail"), ["pending"] = Segments.Count(s => s.Status == "pending"),
            ["samples"] = TimedSamples().Count, ["ik_pts"] = ikPts, ["ik_total"] = ikTot,
            ["speed_ok"] = sOk, ["speed_fail"] = sFail, ["speed_pending"] = sPend, ["speed_total"] = sOk + sFail + sPend,
            ["hops"] = Segments.Sum(s => s.Hops.Count), ["speed_valid"] = Segments.All(s => s.Timing != "uncalc"),
            ["baking"] = Baking, ["runnable"] = IsRunnable, ["ik_ok"] = Segments.Count > 0 && Segments.All(s => s.Status == "ok"),
            ["path_distance"] = PathDistance(), ["show_viewer_samples"] = ShowViewerSamples, ["show_tl_samples"] = ShowTlSamples,
            ["dense"] = new JsonObject(), ["progress"] = new JsonObject { ["active"] = Baking, ["done"] = BakeProgress.done, ["total"] = BakeProgress.total },
        };
    }

    public JsonObject SimStatus() => new()
    {
        ["active"] = Pb.Active, ["paused"] = Pb.Paused, ["t"] = Pb.T, ["t_end"] = Pb.TEnd, ["lin_mps"] = LinSim,
        ["playhead_restore"] = Pb.Active ? Pb.PlayheadRestore : null, ["live"] = null,
    };

    public JsonObject RealStatus() => new()
    {
        ["active"] = Rp.Active, ["paused"] = Rp.Paused, ["armed"] = false, ["uploading"] = Rp.Uploading, ["uploaded"] = Rp.Uploaded,
        ["phase"] = Rp.Phase ?? "", ["t"] = Rp.T, ["t_end"] = Rp.TEnd, ["at_start"] = RealAtStart(), ["gimbal_start"] = "",
        ["locked"] = EditsLocked, ["start_q"] = FirstPathQ() is double[] q ? A(q) : null, ["speed"] = HoldMoveLimits().jvel,
        ["connected"] = RobotConnected, ["ik_pref"] = IkPref, ["ik_ok"] = true, ["live"] = null, ["mode"] = Rp.Uploaded || Rp.Active ? "buffer" : "",
        ["preview"] = Rp.Preview, ["preview_mps"] = PreviewMps,
    };

    public JsonArray ArmsListing() => new(new JsonObject
    {
        ["id"] = "a1", ["name"] = "Aubo Arm", ["active"] = true, ["model"] = ModelId, ["ip"] = Robot.Ip, ["port"] = Robot.Port,
        ["connected"] = RobotConnected, ["real_ok"] = RobotConnected,
    });

    public JsonObject Status()
    {
        var tl = TimelinePayload();
        bool hasWp = Waypoints.Count > 0;
        return new JsonObject
        {
            ["ok"] = true, ["viewer_ready"] = true, ["viser_port"] = null,
            ["waypoint_count"] = Waypoints.Count, ["selected"] = SelectedIdx,
            ["selected_sample"] = SelectedSample is (int s, int k) ? new JsonArray(s, k) : null,
            ["mode"] = "arc", ["bake"] = BakeStatus(),
            ["keyframes"] = hasWp ? tl["keyframes"]?.DeepClone() : new JsonArray(),
            ["samples"] = hasWp ? tl["samples"]?.DeepClone() : new JsonArray(),
            ["spans"] = hasWp ? tl["spans"]?.DeepClone() : new JsonArray(),
            ["runnable"] = tl["runnable"]?.DeepClone(), ["sim_runnable"] = tl["sim_runnable"]?.DeepClone(), ["gimbal_only_real"] = false,
            ["sim"] = SimStatus(), ["real"] = RealStatus(),
            ["gimbal_speed"] = new JsonObject(), ["real_side"] = new JsonObject { ["rows"] = new JsonArray() }, ["gimbal_speed_note"] = "",
            ["out_of_span_note"] = BakeNote(),
            ["arms"] = ArmsListing(), ["active_arm"] = "a1", ["arm_rows"] = new JsonArray(new JsonObject { ["id"] = "a1", ["name"] = "Aubo Arm", ["active"] = true }),
            ["object"] = SelectedProps(), ["move"] = HoldMoveStatus(), ["clipboard"] = new JsonObject { ["can_paste"] = Clipboard.Count > 0 },
            ["playhead"] = Playhead, ["scene_objects"] = SceneObjectsPayload(), ["sim_camera"] = SimCamera?.DeepClone(),
            ["look_bars"] = new JsonArray(), ["doc_title"] = Session["title"]?.DeepClone(),
            ["cam_view"] = new JsonObject { ["view"] = CamView },
            ["selected_obj_ids"] = new JsonArray(SelectedObjIds.Select(x => (JsonNode)x).ToArray()),
            ["selected_wp_idxs"] = new JsonArray(SelectedWpIdxs.Select(x => (JsonNode)x).ToArray()),
            ["selected_pose_ids"] = new JsonArray(SelectedPoseIds.Select(x => (JsonNode)x).ToArray()),
            ["measure"] = Measure(),
            ["pose_markers"] = ListSimPoses(), ["sim_poses"] = ListSimPoses(),
            ["saved_paths"] = new JsonArray(SavedPaths.Select(p => (JsonNode)p.DeepClone()).ToArray()), ["selected_path_id"] = SelectedPathId,
            ["show_pose_markers"] = ShowPoseMarkers, ["tracks"] = Tracks.DeepClone(), ["snap_to_grid"] = SnapToGrid,
            ["item_vis"] = ItemVis.DeepClone(), ["list_vis"] = ListVis.DeepClone(), ["merged_points"] = new JsonArray(),
            ["arm_wps"] = new JsonObject { ["a1"] = Waypoints.Count },
            ["tracked_points"] = TrackedPoints(), ["arm_move_pending"] = false, ["gizmo_space"] = GizmoSpace,
            ["hide_robot"] = new JsonObject { ["hide"] = HideRobot }, ["show_viewer_samples"] = ShowViewerSamples, ["show_tl_samples"] = ShowTlSamples,
            ["edition"] = "csharp",
        };
    }

    JsonNode Measure()
    {
        var pts = new List<Vec3>();
        if (SelectedObjIds.Count == 2) pts = SelectedObjIds.Select(id => ObjWorld(FindObject(id)).P).ToList();
        else if (SelectedWpIdxs.Count == 2) pts = SelectedWpIdxs.Where(i => i < Waypoints.Count).Select(i => Waypoints[i].Pos).ToList();
        if (pts.Count != 2) return null;
        return new JsonObject { ["dist"] = (pts[1] - pts[0]).Length, ["a"] = pts[0].ToJson(), ["b"] = pts[1].ToJson() };
    }

    JsonArray TrackedPoints()
    {
        var o = new JsonArray();
        foreach (var (id, (p, tg)) in CamTargets)
        {
            if (p is Vec3 pv) o.Add(new JsonObject { ["camera"] = id, ["primary"] = true, ["pos"] = pv.ToJson() });
            foreach (var t in tg) o.Add(new JsonObject { ["camera"] = id, ["primary"] = false, ["pos"] = t.ToJson() });
        }
        return o;
    }

    public JsonObject Clock() => new()
    {
        ["ok"] = true, ["t"] = PlayheadNow(), ["playhead"] = PlayheadNow(), ["lin_sim"] = LinSim, ["lin_real"] = LinReal,
        ["collision"] = new JsonObject(), ["sim"] = SimStatus(), ["real"] = RealStatus(),
    };

    // ---- clipboard (copy / cut / paste of keyframes) ----
    public List<Path.Waypoint> Clipboard = new();
    double _clipT0;
    public JsonObject Copy(IEnumerable<int> idxs, bool cut)
    {
        var sel = idxs.Where(i => i >= 0 && i < Waypoints.Count).Distinct().OrderBy(i => i).ToList();
        if (sel.Count == 0) return new JsonObject { ["ok"] = false, ["error"] = "nothing selected" };
        Clipboard = sel.Select(i => Waypoints[i].Clone()).ToList();
        _clipT0 = Clipboard[0].T ?? 0;
        if (cut) DeleteWaypoints(sel);
        return new JsonObject { ["ok"] = true, ["count"] = Clipboard.Count };
    }

    public JsonObject Paste(double t0)
    {
        if (Clipboard.Count == 0 || EditsLocked) return new JsonObject { ["ok"] = false, ["error"] = "nothing to paste" };
        double span = (Clipboard[^1].T ?? 0) - _clipT0;
        // the playhead's range taken: paste after the last key
        if (Waypoints.Any(w => w.T >= t0 - 1e-6 && w.T <= t0 + span + 1e-6)) t0 = PathEnd + 1.0;
        PushHistory();
        foreach (var c in Clipboard)
        {
            var w = c.Clone(); w.T = Math.Round((t0 + (c.T ?? 0) - _clipT0) * 100) / 100; w.ClipId = null;
            int idx = Waypoints.FindIndex(x => (x.T ?? 0) > w.T); if (idx < 0) idx = Waypoints.Count;
            Waypoints.Insert(idx, w);
        }
        for (int i = 0; i < Waypoints.Count; i++) PlaceSegmentCtrls(i);
        InvalidateFrom(0);
        return new JsonObject { ["ok"] = true, ["t"] = t0 };
    }
}
