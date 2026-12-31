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
        var chains = PauseChains();
        for (int i = 0; i < Waypoints.Count; i++)
        {
            var w = Waypoints[i];
            var ch = chains.FirstOrDefault(c => i >= c.a && i <= c.b);
            kfs.Add(new JsonObject
            {
                ["index"] = i, ["track"] = "arm", ["kind"] = "key", ["t"] = w.T, ["pos"] = w.Pos.ToJson(), ["wxyz"] = w.Wxyz.ToJson(),
                ["q"] = w.Q == null ? null : A(w.Q), ["status"] = KeyStatus(i), ["mode"] = w.Mode, ["force_fk"] = w.ForceFk,
                ["smooth"] = w.Smooth?.DeepClone(), ["transition"] = i < Waypoints.Count - 1 ? TransitionOf(i) : "auto", ["clip_id"] = w.ClipId, ["clip_name"] = w.ClipName, ["clip_locked"] = w.ClipLocked, ["clip_path"] = w.ClipPath,
                ["speed"] = i < Waypoints.Count - 1 ? ShapeJson(ShapeOf(i)) : null,
                ["pause"] = ch.b > ch.a ? ch.a : null, ["pause_end"] = ch.b > ch.a ? ch.b : null,
            });
        }
        var samples = new JsonArray(); var spans = new JsonArray();
        var keyTimes = Waypoints.Where(w => w.T != null).Select(w => Math.Round(w.T.Value, 3)).ToHashSet();
        for (int i = 0; i < Segments.Count; i++)
        {
            var seg = Segments[i];
            bool manual = TransitionOf(i) == "manual";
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
                samples.Add(new JsonObject { ["seg"] = i, ["index"] = k, ["kind"] = "sample", ["t"] = t, ["status"] = st, ["manual"] = manual, ["speed"] = hop?.Speed, ["limit"] = hop?.Limit });
            }
            if (seg.Status == "ok")
                foreach (var h in seg.Hops) spans.Add(h.ToJson(segUi == "too_fast" ? (h.Over ? "too_fast" : "ok") : segUi));
        }
        return new JsonObject
        {
            ["keyframes"] = kfs, ["samples"] = samples, ["spans"] = spans,
            ["runnable"] = IsRunnable && !samples.Any(s => s?["status"]?.ToString() == "out") && Gimbals.TracksOk(),
            ["sim_runnable"] = IsSimPlayable || SoloPlayable, ["ik_ok"] = Segments.Count > 0 && Segments.All(s => s.Status == "ok"),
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
            ["dense"] = DenseStatus(), ["progress"] = new JsonObject { ["active"] = Baking, ["done"] = BakeProgress.done, ["total"] = BakeProgress.total },
        };
    }

    public JsonObject SimStatus() => new()
    {
        ["active"] = Pb.Active, ["paused"] = Pb.Paused, ["preview"] = Pb.Preview, ["t"] = Pb.T, ["t_end"] = Pb.TEnd, ["lin_mps"] = LinSim,
        ["can_back"] = Pb.Active && Pb.PrevStop != null, ["can_step"] = Pb.Active && (Pb.NextStop != null || Pb.LoopsLeft != 0),
        ["playhead_restore"] = Pb.Active ? Pb.PlayheadRestore : null, ["live"] = LiveSimStatus(),
    };

    public JsonObject RealStatus()
    {
        if (!Rp.Active && !Rp.Uploaded && !Rp.Uploading && Gimbals.SoloRealStatus() is JsonObject solo)
        {
            solo["connected"] = RobotConnected; solo["locked"] = EditsLocked; solo["live"] = LiveStreamStatus(); solo["mode"] = "gimbal"; solo["preview"] = false;
            solo["speed_fraction"] = RobotConnected ? Robot.Fraction : null; solo["arm_state"] = ArmState?.DeepClone();
            return solo;
        }
        return RealStatusArm();
    }

    JsonObject RealStatusArm() => new()
    {
        ["active"] = Rp.Active, ["paused"] = Rp.Paused, ["armed"] = false, ["uploading"] = Rp.Uploading, ["uploaded"] = Rp.Uploaded,
        ["phase"] = Rp.Phase ?? "", ["t"] = Rp.T, ["t_end"] = Rp.TEnd, ["at_start"] = RealAtStart(), ["gimbal_start"] = Gimbals.AtInitialPose().why,
        ["locked"] = EditsLocked, ["start_q"] = FirstPathQ() is double[] q ? A(q) : null, ["speed"] = HoldMoveLimits().jvel,
        ["connected"] = RobotConnected, ["ik_pref"] = IkPref, ["ik_ok"] = true, ["live"] = LiveStreamStatus(), ["mode"] = Rp.Uploaded || Rp.Active ? (Rp.Live ? "stream" : "buffer") : "",
        ["preview"] = Rp.Preview, ["preview_mps"] = PreviewMps,
        // the pendant's speed % (0..1) and the arm's state (operational / emergency stop / collision ...), see /api/arm_state
        ["speed_fraction"] = RobotConnected ? Robot.Fraction : null, ["arm_state"] = ArmState?.DeepClone(),
    };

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
            ["runnable"] = Sim.Truthy(tl["runnable"]) || Gimbals.SoloRealPossible() || OtherArmsAny(() => Waypoints.Count >= 2 && IsSimPlayable && RobotConnected),
            ["sim_runnable"] = Sim.Truthy(tl["sim_runnable"]) || OtherArmsAny(() => Waypoints.Count >= 2 && IsSimPlayable), ["gimbal_only_real"] = Gimbals.SoloRealPossible(),
            ["sim"] = MergedSimStatus(), ["real"] = MergedRealStatus(),
            ["gimbal_speed"] = Gimbals.SpeedStatus(), ["real_side"] = new JsonObject { ["rows"] = new JsonArray(RealGhostFrame().OfType<JsonObject>().Select(g => (JsonNode)new JsonObject { ["id"] = g["id"]?.DeepClone(), ["arm"] = g["arm"]?.DeepClone(), ["name"] = g["name"]?.DeepClone() }).ToArray()) }, ["gimbal_speed_note"] = Gimbals.SpeedSummary(),
            ["out_of_span_note"] = BakeNote(),
            ["arms"] = ArmsListing(), ["active_arm"] = _activeArm, ["arm_rows"] = ArmRows(),
            ["object"] = SelectedProps(), ["cam_ask"] = CamAskStatus(), ["cam_refused"] = CamRefused is var (rn, ro) ? new JsonObject { ["name"] = rn, ["no"] = ro } : null, ["films"] = FilmNews(), ["move"] = HoldMoveStatus(), ["clipboard"] = new JsonObject { ["can_paste"] = Clipboard.Count > 0 },
            ["playhead"] = Playhead, ["scene_objects"] = SceneObjectsPayload(), ["sim_camera"] = SimCamera?.DeepClone(),
            ["look_bars"] = LookBarsNow(), ["dev_mode"] = DevMode, ["smooth_blocks"] = SmoothBlocks, ["doc_title"] = Session["title"]?.DeepClone(),
            ["repeat"] = new JsonObject { ["loops"] = PlayLoops, ["delay"] = PlayDelay, ["version"] = PlayRepeatVersion },
            ["cam_view"] = new JsonObject { ["view"] = CamView },
            ["selected_obj_ids"] = new JsonArray(SelectedObjIds.Select(x => (JsonNode)x).ToArray()),
            ["selected_wp_idxs"] = new JsonArray(SelectedWpIdxs.Select(x => (JsonNode)x).ToArray()),
            ["selected_pose_ids"] = new JsonArray(SelectedPoseIds.Select(x => (JsonNode)x).ToArray()),
            ["measure"] = Measure(),
            ["pose_markers"] = ListSimPoses(), ["sim_poses"] = ListSimPoses(),
            ["saved_paths"] = new JsonArray(SavedPaths.Select(p => (JsonNode)p.DeepClone()).ToArray()), ["selected_path_id"] = SelectedPathId,
            ["show_pose_markers"] = ShowPoseMarkers, ["tracks"] = TracksForStatus(), ["anim_tracks"] = AnimTracks(), ["gimbal_tracks"] = Gimbals.TimelineRows(), ["snap_to_grid"] = SnapToGrid,
            ["item_vis"] = ItemVis.DeepClone(), ["list_vis"] = ListVis.DeepClone(), ["merged_points"] = new JsonArray(),
            ["arm_wps"] = new JsonObject { ["a1"] = Waypoints.Count },
            ["tracked_points"] = TrackedPoints(), ["arm_move_pending"] = false, ["gizmo_space"] = GizmoSpace,
            ["hide_robot"] = new JsonObject { ["hide"] = HideRobot }, ["show_viewer_samples"] = ShowViewerSamples, ["show_tl_samples"] = ShowTlSamples,
            ["edition"] = "csharp", ["program"] = ProgStatus(),
        };
    }

    /// <summary>Position of a measured item (simulatorview._item_pos).</summary>
    Vec3? MeasurePos((string kind, string key) it)
    {
        switch (it.kind)
        {
            case "sim": return SimCursorPos;
            case "bot": return ArmBase.P;
            case "obj": return FindObject(it.key) is JsonObject o ? ObjWorld(o).P : null;
            case "wp": return int.TryParse(it.key, out var i) && i >= 0 && i < Waypoints.Count ? Waypoints[i].Pos : null;
            case "pose":
                var rec = ListSimPoses().OfType<JsonObject>().FirstOrDefault(p => p["id"]?.ToString() == it.key);
                return Arr(rec?["q"]) is double[] q && q.Length >= Kin.Dof ? CursorFromEe(Kin.Fk(q)).P : null;
        }
        return null;
    }

    /// <summary>The measure tool: two items selected (Ctrl+click, any kinds) give their offset and distance;
    /// it follows them live while they are dragged.</summary>
    JsonNode Measure()
    {
        var items = MeasurePick;
        List<Vec3> pts;
        if (items.Count == 2) pts = items.Select(MeasurePos).Where(p => p != null).Select(p => p.Value).ToList();
        else if (SelectedObjIds.Count == 2) pts = SelectedObjIds.Select(id => ObjWorld(FindObject(id)).P).ToList();
        else if (SelectedWpIdxs.Count == 2) pts = SelectedWpIdxs.Where(i => i < Waypoints.Count).Select(i => Waypoints[i].Pos).ToList();
        else pts = new();
        if (pts.Count != 2) return null;
        var d = pts[1] - pts[0];
        return new JsonObject
        {
            ["dist"] = d.Length, ["a"] = pts[0].ToJson(), ["b"] = pts[1].ToJson(),
            ["x"] = Math.Round(d.X, 2), ["y"] = Math.Round(d.Y, 2), ["z"] = Math.Round(d.Z, 2), ["d"] = Math.Round(d.Length, 2),
        };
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
        ["collision"] = new JsonObject(), ["sim"] = MergedSimStatus(), ["real"] = MergedRealStatus(),
    };

    bool OtherArmsAny(Func<bool> f) => _armList.Count > 1 && EachArm(() => _loadedArm != _activeArm && f()).Any(r => r.r);

    /// <summary>Playback status for the window: the active arm's, unless only another arm is playing.</summary>
    JsonObject MergedSimStatus()
    {
        var mine = SimStatus();
        if (_run.Active && !_run.Real) { mine["active"] = true; mine["single"] = _run.Single; mine["paused"] = _run.Paused; mine["t"] = PlayheadNow(); mine["t_end"] = PlayheadNow(); return mine; }
        if (Pb.Active || _armList.Count < 2) return mine;
        foreach (var (aid, st) in EachArm(() => Pb.Active ? SimStatus() : null)) if (st != null) return st;
        return mine;
    }

    JsonObject MergedRealStatus()
    {
        var mine = RealStatus();
        if (ProgramOnReal) { mine["active"] = true; mine["paused"] = _run.Paused; mine["t"] = PlayheadNow(); mine["t_end"] = PlayheadNow(); mine["single"] = _run.Single; mine["phase"] = _run.Single ? "moving" : "running the program"; return mine; }
        if (Rp.Active || Rp.Uploading || Rp.Uploaded || _armList.Count < 2) return mine;
        foreach (var (aid, st) in EachArm(() => Rp.Active || Rp.Uploading || Rp.Uploaded ? RealStatus() : null)) if (st != null) { st["connected"] = mine["connected"]?.DeepClone(); return st; }
        return mine;
    }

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
        if (TimelineOff) return new JsonObject { ["ok"] = false, ["error"] = NoTimeline };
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
            InsertFix(idx);   // pasted at a keyframe's pose next to it: a pause, the span's bend split around it
        }
        for (int i = 0; i < Waypoints.Count; i++) PlaceSegmentCtrls(i);
        InvalidateFrom(0);
        return new JsonObject { ["ok"] = true, ["t"] = t0 };
    }

    /// <summary>Timeline Mirror (waypoints.mirror_path): each chosen waypoint before the playhead gets a copy at
    /// 2 axis - t, so after the playhead the arm plays back the way it came. indices: 2 or more (a placed saved
    /// path whole), else all. Refused while waypoints after the playhead lie in the copy's way. One undo step.
    /// The spans are unbaked (the Python edition carries mirrored frames; here they bake again).</summary>
    public JsonObject MirrorPath(double axis, IEnumerable<int> indices)
    {
        int n = Waypoints.Count;
        if (EditsLocked) return new JsonObject { ["ok"] = false, ["error"] = "edits are locked while the robot runs" };
        if (n < 2) return new JsonObject { ["ok"] = false, ["error"] = "the arm's path needs 2 waypoints or more" };
        var pick = (indices ?? Enumerable.Empty<int>()).Where(i => i >= 0 && i < n).ToHashSet();
        if (pick.Count > 0)
        {
            var clips = pick.Select(i => Waypoints[i].ClipId).Where(c => !string.IsNullOrEmpty(c)).ToHashSet();
            for (int j = 0; j < n; j++) if (!string.IsNullOrEmpty(Waypoints[j].ClipId) && clips.Contains(Waypoints[j].ClipId)) pick.Add(j);
        }
        if (pick.Count < 2) pick = Enumerable.Range(0, n).ToHashSet();
        if (pick.Any(i => Waypoints[i].T == null)) return new JsonObject { ["ok"] = false, ["error"] = "a waypoint has no time" };
        var src = pick.Where(i => Waypoints[i].T.Value < axis - 1e-3).OrderBy(i => i).ToList();
        if (src.Count == 0) return new JsonObject { ["ok"] = false, ["error"] = "no waypoints before the playhead: put the playhead at the end of the part to mirror" };
        double end = src.Max(i => 2 * axis - Waypoints[i].T.Value);
        int after = Waypoints.Count(w => w.T is double t && t > axis + 1e-3 && t <= end + 1e-3);
        if (after > 0) return new JsonObject { ["ok"] = false, ["error"] = $"{after} waypoint(s) after the playhead (up to {end:0.00} s) are in the way: put the playhead at the path's end" };
        PushHistory();
        var rows = Waypoints.Select((w, i) => (t: w.T.Value, copy: 0, i, w)).ToList();
        foreach (var i in src)
        {
            var c = Waypoints[i].Clone();
            c.T = Math.Round((2 * axis - Waypoints[i].T.Value) * 1e6) / 1e6;
            (c.OutCtrl, c.InCtrl) = (c.InCtrl, c.OutCtrl);   // played backwards: the way in is the old way out
            c.ClipId = null; c.ClipName = null; c.ClipPath = null; c.ClipLocked = false; c.ClipHead = false;
            rows.Add((c.T.Value, 1, i, c));
        }
        Waypoints.Clear();
        Waypoints.AddRange(rows.OrderBy(r => r.t).ThenBy(r => r.copy).ThenBy(r => r.i).Select(r => r.w));
        for (int i = 0; i < Waypoints.Count; i++) PlaceSegmentCtrls(i);
        DeselectAll();
        InvalidateFrom(0);
        Log.Info($"mirrored {src.Count} waypoint(s) about {axis:0.00} s (appended)");
        return new JsonObject { ["ok"] = true, ["count"] = src.Count };
    }
}
