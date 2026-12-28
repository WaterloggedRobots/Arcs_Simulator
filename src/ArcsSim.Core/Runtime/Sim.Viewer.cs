using System.Text.Json.Nodes;
using ArcsSim.MathUtil;

namespace ArcsSim.Runtime;

/// <summary>
/// The 3D view's side of the state. Viser drew the scene from Python; in the
/// C# edition the page's 3D view (wwwroot/viewer.html, three.js) gets a scene
/// frame over a WebSocket whenever <see cref="Version"/> changes, and sends
/// picks / gizmo drags back (<see cref="ViewerInput"/>).
/// </summary>
public sealed partial class Sim
{
    static JsonArray P(Pose p) => new(p.P.X, p.P.Y, p.P.Z, p.Q.W, p.Q.X, p.Q.Y, p.Q.Z);
    int _modelVersion;
    string _modelFor;

    public static string MeshUrl(string mesh)
    {
        if (string.IsNullOrEmpty(mesh)) return null;
        const string pkg = "package://";
        if (mesh.StartsWith(pkg)) return "/robot_meshes/" + mesh[pkg.Length..];
        return "/robot_meshes/aubo_description/" + mesh.TrimStart('/');
    }

    /// <summary>The robot's links and meshes (sent once per model).</summary>
    public JsonObject RobotDescription()
    {
        if (_modelFor != Urdf.Path) { _modelFor = Urdf.Path; _modelVersion = ++_modelSeq; }   // unique across arms
        return new JsonObject
        {
            ["model"] = ModelId, ["version"] = _modelVersion,
            ["links"] = new JsonArray(Urdf.Links.Values.Select(l => (JsonNode)new JsonObject
            {
                ["name"] = l.Name,
                ["visuals"] = new JsonArray(l.Visuals.Select(v => (JsonNode)new JsonObject
                {
                    ["url"] = MeshUrl(v.Mesh), ["origin"] = P(v.Origin), ["scale"] = A(v.Scale), ["rgba"] = A(v.Rgba),
                }).ToArray()),
            }).ToArray()),
        };
    }

    static JsonObject LinkPoses(Dictionary<string, Pose> d)
    {
        var o = new JsonObject();
        foreach (var (k, v) in d) o[k] = P(v);
        return o;
    }

    string SegColor(int i)
    {
        var s = Segments.ElementAtOrDefault(i);
        if (s == null || s.Status == "pending") return "#9a9a9a";
        if (s.Status == "fail") return "#d24a4a";
        if (s.Timing == "too_fast") return "#e39a3b";
        return "#3fae6a";
    }

    // ---- Path Window (waypoints.set_path_window): hide the path within radius of the playhead, in 3D only
    public bool PathWinOn; public double PathWinR = 1.0;
    bool InPathWindow(double? t)
    {
        if (!PathWinOn || t == null || (_run.Active ? Playhead : PlayheadNow()) is not double ph) return false;
        return Math.Abs(t.Value - ph) <= PathWinR + 1e-9;
    }

    // ---- Afterburner (robot_runtime.tick_afterburner): the real tool's recent trail, in one of three strengths
    // (Preferences > Simulator): none, weak (2 s, thin) or strong (4 s, thicker and brighter; SceneBuilder has the looks)
    public string Afterburner { get; private set; } = "none";
    double BurnerSeconds => Afterburner == "strong" ? 4.0 : 2.0;
    void SetAfterburner(string v)
    {
        Afterburner = v is "weak" or "strong" ? v : "none";
        if (Afterburner == "none") _burn.Clear();
    }
    List<(double t, Vec3 p)> _burn = new();
    void AfterburnerPush(Vec3 p)
    {
        if (Afterburner == "none") return;
        double now = Now;
        _burn.Add((now, p));
        double cut = now - BurnerSeconds;
        int k = 0; while (k < _burn.Count && _burn[k].t < cut) k++;
        if (k > 0) _burn.RemoveRange(0, k);
    }
    JsonArray AfterburnerPts()
    {
        if (Afterburner == "none") return new JsonArray();
        double cut = Now - BurnerSeconds;
        return new JsonArray(_burn.Where(b => b.t >= cut).SelectMany(b => new[] { b.p.X, b.p.Y, b.p.Z }).Select(v => (JsonNode)v).ToArray());
    }

    /// <summary>The dynamic scene, built under Lock by the viewer loop.</summary>
    public JsonObject SceneFrame()
    {
        var wps = new JsonArray();
        for (int i = 0; i < Waypoints.Count; i++)
        {
            var w = Waypoints[i];
            if (InPathWindow(w.T)) continue;
            wps.Add(new JsonObject { ["i"] = i, ["p"] = P(new Pose(w.Pos, w.Wxyz)), ["sel"] = SelectedWpIdxs.Contains(i) || SelectedIdx == i && SelKind == "waypoint", ["status"] = KeyStatus(i) });
        }
        var paths = new JsonArray();
        for (int i = 0; i + 1 < Waypoints.Count; i++)
            // a span is hidden once both its ends are inside the window
            if (!(InPathWindow(Waypoints[i].T) && InPathWindow(Waypoints[i + 1].T))) paths.Add(new JsonObject { ["i"] = i, ["color"] = SegColor(i), ["pts"] = new JsonArray(CurvePoints(i, 48).SelectMany(p => new[] { p.X, p.Y, p.Z }).Select(v => (JsonNode)v).ToArray()) });
        var dots = new JsonArray();
        if (ShowViewerSamples)
            for (int i = 0; i < Segments.Count; i++)
                for (int k = 1; k < Segments[i].Samples.Count - 1; k++)
                {
                    var sm = Segments[i].Samples[k];
                    if (InPathWindow(sm.T)) continue;
                    dots.Add(new JsonArray(i, k, sm.Pos.X, sm.Pos.Y, sm.Pos.Z, SelectedSample == (i, k) ? 1 : 0));
                }
        var ctrls = new JsonArray();
        int? ci = SelectedIdx;
        if (ci is int c && (SelKind == "waypoint" || SelKind == "ctrl") && c < Waypoints.Count)
        {
            // the selected waypoint's handles plus the far handles of its two spans (both ends of each curve)
            void Add(int k, string which)
            {
                if (k < 0 || k >= Waypoints.Count) return;
                var w = Waypoints[k];
                if (which == "in" && k > 0 && w.InCtrl is Vec3 inn) ctrls.Add(new JsonObject { ["i"] = k, ["which"] = "in", ["p"] = inn.ToJson(), ["anchor"] = w.Pos.ToJson(), ["sel"] = SelectedCtrl == $"{k}:in" });
                if (which == "out" && k < Waypoints.Count - 1 && w.OutCtrl is Vec3 outc) ctrls.Add(new JsonObject { ["i"] = k, ["which"] = "out", ["p"] = outc.ToJson(), ["anchor"] = w.Pos.ToJson(), ["sel"] = SelectedCtrl == $"{k}:out" });
            }
            Add(c, "in"); Add(c, "out"); Add(c - 1, "out"); Add(c + 1, "in");
        }
        var objs = new JsonArray();
        foreach (var o in Objects)
        {
            var id = o["id"]?.ToString();
            var vis = ItemVis[$"obj:{id}"];
            if (vis is JsonNode vn && vn.GetValueKind() == System.Text.Json.JsonValueKind.False) continue;
            objs.Add(new JsonObject
            {
                ["id"] = id, ["kind"] = o["kind"]?.DeepClone(), ["name"] = o["name"]?.DeepClone(), ["p"] = P(ObjWorld(o)),
                ["scale"] = o["scale"]?.DeepClone(), ["sel"] = SelectedObjIds.Contains(id),
                ["mesh"] = o["mesh_path"] is JsonNode mp ? "/user_mesh?path=" + Uri.EscapeDataString(mp.ToString()) : null, ["mesh_path"] = o["mesh_path"]?.DeepClone(),
                ["camera"] = o["camera"] != null,
                ["gimbal_read"] = o["kind"]?.ToString() == "gimbal" && Gimbals.Reading(id) is double[] r ? A(r) : null,
                ["gimbal_scene"] = o["kind"]?.ToString() == "gimbal" ? Gimbals.SceneData(o) : null,
                ["gimbal_part_sel"] = o["kind"]?.ToString() == "gimbal" && SelectedObjId == id ? GimbalPart : null,
            });
        }
        // gizmo: what the transform handle sits on
        JsonObject gizmo = null;
        if (!EditsLocked)
        {
            if (SelKind == "sim" && SimGizmo) gizmo = new JsonObject { ["target"] = "sim", ["p"] = P(new Pose(SimCursorPos, SimCursorWxyz)) };
            else if (SelKind == "waypoint" && SelectedIdx is int wi && wi < Waypoints.Count && SelectedWpIdxs.Count <= 1)
                gizmo = new JsonObject { ["target"] = $"wp:{wi}", ["p"] = P(new Pose(Waypoints[wi].Pos, Waypoints[wi].Wxyz)) };
            else if (SelKind == "ctrl" && SelectedCtrl != null)
            {
                var parts = SelectedCtrl.Split(':'); int k = int.Parse(parts[0]);
                var pos = parts[1] == "out" ? Waypoints[k].OutCtrl : Waypoints[k].InCtrl;
                if (pos is Vec3 pv) gizmo = new JsonObject { ["target"] = "ctrl:" + SelectedCtrl, ["p"] = P(new Pose(pv, Quat.Identity)), ["translate_only"] = true };
            }
            else if (AnimSel is var (aoid, akid, akind, awhich) && AnimOf(FindObject(aoid)) is JsonObject aan && AKeys(aan).FindIndex(k => KId(k) == akid) is int ai && ai >= 0)
            {
                var af = AnimFrame(); var ak = (af?["keys"] as JsonArray)?[ai] as JsonObject;
                if (ak != null && akind == "ctrl" && ak[awhich] is JsonArray hp)
                    gizmo = new JsonObject { ["target"] = $"actrl:{aoid}:{ai}:{awhich}", ["p"] = P(new Pose(V(hp), Quat.Identity)), ["translate_only"] = true };
                else if (ak != null)
                    gizmo = new JsonObject { ["target"] = $"akey:{aoid}:{ai}", ["p"] = P(new Pose(V(ak["pos"]), Q(ak["wxyz"]))) };
            }
            else if (SelKind == "object" && SelectedObjIds.Count == 1 && FindObject(SelectedObjId) is JsonObject so && GimbalPart == null)
                gizmo = new JsonObject { ["target"] = "obj:" + SelectedObjId, ["p"] = P(ObjWorld(so)) };
            else if (SelKind == "object" && SelectedObjIds.Count == 1 && GimbalPart == "sim" && FindObject(SelectedObjId) is JsonObject go && go["kind"]?.ToString() == "gimbal"
                     && !Truthy((go["gimbal"] as JsonObject)?["look"]?["on"]) | !Truthy((go["gimbal"] as JsonObject)?["look"]?["added"]))
                gizmo = new JsonObject { ["target"] = "gtwin:" + SelectedObjId, ["p"] = P(Gimbals.TwinCameraWorld(go, "sim")), ["rotate_only"] = true, ["space"] = "local" };
            // no gizmo on the Aubo Arm base (user, 2026-12-07): dragging it moved the whole arm by accident; type its pose in Properties
            if (gizmo != null && gizmo["space"] == null) gizmo["space"] = GizmoSpace;
        }
        var realEe = RealEe;
        return new JsonObject
        {
            ["type"] = "frame", ["v"] = Version, ["model_version"] = _modelVersion,
            ["sim"] = LinkPoses(Kin.LinkPoses(SimQ)),
            ["real"] = RealQ == null || HideRobot ? null : LinkPoses(Kin.LinkPoses(RealQ)),
            ["sim_cursor"] = P(new Pose(SimCursorPos, SimCursorWxyz)), ["sim_cursor_sel"] = SelKind == "sim",
            ["real_cursor"] = realEe is Pose re ? P(CursorFromEe(re)) : null,
            ["waypoints"] = wps, ["paths"] = paths, ["dots"] = dots, ["ctrls"] = ctrls, ["objects"] = objs, ["ghosts"] = RealGhostFrame(),
            ["poses"] = ShowPoseMarkers ? new JsonArray(SimPoses.Where(p => p["pos"] != null).Select(p => (JsonNode)new JsonObject
                { ["id"] = p["id"]?.DeepClone(), ["name"] = p["name"]?.DeepClone(), ["p"] = p["pos"]?.DeepClone(), ["sel"] = SelectedPoseIds.Contains(p["id"]?.ToString()) }).ToArray()) : new JsonArray(),
            ["gizmo"] = gizmo, ["measure"] = Measure(), ["colliders"] = ColliderFrame(), ["collider_hits"] = new JsonArray(CollisionHits.Select(h => (JsonNode)h).ToArray()), ["tracked"] = TrackedPoints(),
            ["cam_view"] = new JsonObject { ["view"] = CamView, ["seq"] = CamViewSeq },
            ["base"] = P(ArmBase),
            ["afterburner"] = RealQ == null ? new JsonArray() : AfterburnerPts(),
            ["afterburner_strength"] = Afterburner,
            ["arms"] = _armList.Count > 1 ? OtherArmsFrame() : new JsonArray(), ["arm_id"] = _activeArm,
            ["anim"] = AnimFrame(),
        };
    }

    /// <summary>A pick or gizmo drag from the 3D view (runs under Lock).</summary>
    public void ViewerInput(JsonObject m)
    {
        var type = m["type"]?.ToString();
        var target = m["target"]?.ToString() ?? "";
        string mode = m["mode"]?.ToString() ?? "replace";
        if (type == "view")
        {
            // world view's orbit angles, for the page's view cube (/api/camera_state)
            CamYaw = Num(m["yaw"]) ?? CamYaw;
            CamPitch = Num(m["pitch"]) ?? CamPitch;
            return;
        }
        if (type == "pick")
        {
            if (target == "") { if (!m.ContainsKey("keep")) { DeselectAll(); AnimSel = null; } return; }
            if (!target.StartsWith("akey:") && !target.StartsWith("actrl:")) AnimSel = null;
            // another arm's cursor, base or waypoint ("sim@arm1", "bot@arm1", "wp:3@arm1"): that arm becomes active
            int at = target.IndexOf('@');
            if (at > 0 && !target.StartsWith("obj:") && ArmExists(target[(at + 1)..])) { ActivateArm(target[(at + 1)..]); target = target[..at]; }
            var parts = target.Split(':');
            switch (parts[0])
            {
                case "wp":
                {
                    // a pause in the 3D view is one point: picking it picks the stop (moves carry it all)
                    int wi = int.Parse(parts[1]);
                    SelectWaypoint(wi, ModeFrom(mode) == "replace" && PauseChainAt(wi) != null ? "chain" : mode);
                    break;
                }
                case "ctrl": SelectControl(int.Parse(parts[1]), parts[2]); break;
                case "sample": SelectSample(int.Parse(parts[1]), int.Parse(parts[2])); break;
                case "obj": SelectObject(parts[1], mode); break;
                case "sim": SelectSim(ModeFrom(mode) == "add"); break;
                case "real": SelectReal(); break;
                case "bot": SelectBot(ModeFrom(mode) == "add"); break;
                case "pose": SelectPose(parts[1], ModeFrom(mode) == "add"); break;
                case "akey": case "actrl":
                {
                    // an Animate key or handle: the object stays selected, the gizmo moves to the key / handle
                    var ao = FindObject(parts[1]); var aan = AnimOf(ao);
                    if (aan == null || !int.TryParse(parts[2], out var ki) || ki >= AKeys(aan).Count) break;
                    if (!(SelKind == "object" && SelectedObjIds.Contains(parts[1]))) SelectObject(parts[1], "replace");
                    AnimSel = (parts[1], KId(AKeys(aan)[ki]), parts[0] == "actrl" ? "ctrl" : "key", parts[0] == "actrl" ? parts[3] : null);
                    Version++;
                    break;
                }
            }
            return;
        }
        if (type == "gizmo_end")
        {
            // release: the drag becomes one undo step, unless a pause keyframe left its stop (the window asks first)
            if (target.StartsWith("wp:")) FinishUserMove(); else EndDrag();
            return;
        }
        if (type == "gizmo")
        {
            var p = Arr(m["p"]);
            if (p == null || p.Length < 7) return;
            var pos = new Vec3(p[0], p[1], p[2]); var q = new Quat(p[3], p[4], p[5], p[6]).Normalized();
            bool start = m["start"] is JsonNode s && (bool)s;
            var parts = target.Split(':');
            if (start && parts[0] is "wp" or "ctrl" or "obj" or "bot" or "akey" or "actrl" or "gtwin") BeginDrag();   // the drag is one undo step
            switch (parts[0])
            {
                case "sim": SetSimCursor(pos, q); break;
                case "wp": if (!EditsLocked) MoveWaypointUser(int.Parse(parts[1]), pos, q, null, start); break;
                case "ctrl": if (!EditsLocked) MoveControl(int.Parse(parts[1]), parts[2], pos); break;
                case "obj": MoveObjectWorld(parts[1], pos, q); break;
                case "bot": SetArmBase(pos, q); break;
                case "gtwin": if (FindObject(parts[1]) is JsonObject g) Gimbals.SolveWorld(g, q); break;   // turning the Sim gimbal's camera frame turns the gimbal (J1-J3 solved)
                case "akey": if (!EditsLocked) AnimDragKey(parts[1], int.Parse(parts[2]), pos, q); break;
                case "actrl":
                    if (!EditsLocked && AnimOf(FindObject(parts[1])) is JsonObject an2) { AnimMoveCtrl(FindObject(parts[1]), an2, int.Parse(parts[2]), parts[3], new[] { pos.X, pos.Y, pos.Z }, true); _animDirty.Add(parts[1]); Version++; }
                    break;
            }
        }
    }
}
