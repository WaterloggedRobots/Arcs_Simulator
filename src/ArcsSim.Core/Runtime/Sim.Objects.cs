using System.Text.Json.Nodes;
using ArcsSim.MathUtil;
using ArcsSim.Python;

namespace ArcsSim.Runtime;

/// <summary>Scene objects, saved points, saved paths, extra tracks and cameras (simulatorview / waypoints parts).</summary>
public sealed partial class Sim
{
    // Objects keep the Python record shape (id, kind, name, pos, wxyz, local_pos, local_wxyz,
    // parent_id, space, scale, camera, mesh_path, gimbal, ...) so files load in both apps.
    public List<JsonObject> Objects = new();
    public JsonArray Tracks = new();
    public List<JsonObject> SimPoses = new();
    public List<JsonObject> SavedPaths = new();
    public JsonObject SimCamera;        // Camera component on the Sim Arm Cursor
    public JsonObject ItemVis = new(), ListVis = new();
    int _objSeq, _poseSeq;
    public string CamView = "front";
    public double CamYaw = -32, CamPitch = 28;   // world view orbit angles (deg), reported by the 3D view
    public long CamViewSeq;             // bumped when the page asks for a preset view (F / view cube)
    public string PreviewCamId;

    static readonly string[] PrimKinds = { "empty", "sphere", "cube", "mesh", "gimbal", "cylinder" };
    public static readonly double[] CameraDefaultWxyz = Quat.FromRpy(90 * MathX.Deg, 0, -90 * MathX.Deg).ToArray();

    public JsonObject FindObject(string id) => id == null ? null : Objects.FirstOrDefault(o => o["id"]?.ToString() == id);

    static Vec3 V(JsonNode n, Vec3 def = default) => Arr(n) is double[] a && a.Length >= 3 ? new Vec3(a[0], a[1], a[2]) : def;
    static Quat Q(JsonNode n) => Arr(n) is double[] a && a.Length >= 4 ? Quat.From(a) : Quat.Identity;

    public Pose ObjWorld(JsonObject o) => new(V(o["pos"]), Q(o["wxyz"]));

    /// <summary>Children (any depth) of an object follow it now (a gimbal's target changed: its Camera turns with it).</summary>
    public void PropagateFrom(string id) => Propagate(id);

    /// <summary>A new gimbal's Camera, on its Sim gimbal at the camera frame (a Camera object looks along its -z with +y
    /// up; the gimbal's camera frame along +z with y down: 180° about x).</summary>
    public void AddGimbalCamera(JsonObject g)
    {
        var cam = AddObject("camera", null, (g["name"]?.ToString() ?? "Gimbal") + " camera");
        if (cam == null) return;
        cam["parent_id"] = g["id"] + "#sim"; cam["space"] = "local";
        cam["local_pos"] = new JsonArray(0.0, 0.0, 0.0); cam["local_wxyz"] = new JsonArray(0.0, 1.0, 0.0, 0.0);
        SetWorldFromLocal(cam);
    }

    /// <summary>A new Camera on the Sim Arm Cursor, at its origin and looking out along the tool, upright (-90, 0, 180).</summary>
    public JsonObject AddCursorCamera()
    {
        var o = AddObject("camera"); if (o == null) return null;
        o["parent_id"] = CId("sim"); o["space"] = "local";
        o["local_pos"] = new JsonArray(0.0, 0.0, 0.0); o["local_wxyz"] = Quat.FromRpy(-90 * MathX.Deg, 0, 180 * MathX.Deg).ToJson();
        SetWorldFromLocal(o); Version++;
        return o;
    }

    /// <summary>World pose of an object's parent: another object, or the Sim Arm Cursor ("sim").</summary>
    public Pose? ParentWorld(string pid)
    {
        if (string.IsNullOrEmpty(pid)) return null;
        var (ab, aid) = SplitArmId(pid);
        if (aid != null && aid != _loadedArm) { using (UsingArm(aid)) return ParentWorld(ab); }   // another arm's cursor / base
        if (aid != null) pid = ab;
        if (pid == "sim" || pid.StartsWith("sim_cursor")) return new Pose(SimCursorPos, SimCursorWxyz);
        if (pid == "real" || pid.StartsWith("real_cursor")) return RealEe is Pose re ? CursorFromEe(re) : new Pose(SimCursorPos, SimCursorWxyz);
        if (pid == "sim_bot") return ArmBase;
        var p = FindObject(pid.Split('#')[0]);
        if (p != null && p["kind"]?.ToString() == "gimbal" && pid.Contains('#')) return Gimbals.TwinCameraWorld(p, pid.Split('#')[1]);   // a gimbal's Sim / Real camera frame
        return p == null ? null : ObjWorld(p);
    }

    void SetLocalFromWorld(JsonObject o)
    {
        var w = ObjWorld(o);
        var pw = ParentWorld(o["parent_id"]?.ToString());
        var l = pw is Pose p ? p.Inverse() * w : w;
        o["local_pos"] = l.P.ToJson(); o["local_wxyz"] = l.Q.ToJson();
    }

    void SetWorldFromLocal(JsonObject o)
    {
        var l = new Pose(V(o["local_pos"] ?? o["pos"]), Q(o["local_wxyz"] ?? o["wxyz"]));
        var pw = ParentWorld(o["parent_id"]?.ToString());
        var w = pw is Pose p ? p * l : l;
        o["pos"] = w.P.ToJson(); o["wxyz"] = w.Q.ToJson();
    }

    /// <summary>Children (any depth) follow their parent's new pose.</summary>
    void Propagate(string pid, int depth = 0)
    {
        if (depth > 32) return;
        foreach (var c in Objects.Where(o => o["parent_id"]?.ToString()?.Split('#')[0] == pid).ToList())
        {
            SetWorldFromLocal(c);
            Propagate(c["id"].ToString(), depth + 1);
        }
    }

    void MoveCursorChildren()
    {
        foreach (var c in Objects.Where(o => o["parent_id"]?.ToString() is string p && SplitArmId(p) is ("sim", var aid) && aid == _loadedArm).ToList())
        {
            SetWorldFromLocal(c);
            Propagate(c["id"].ToString());
        }
    }

    public JsonObject AddObject(string kind, string meshPath = null, string name = null)
    {
        kind = (kind ?? "empty").ToLowerInvariant();
        if (kind == "import") kind = "mesh";
        bool cam = kind == "camera";
        if (cam) kind = "cube";
        if (!PrimKinds.Contains(kind)) kind = "empty";
        PushHistory();
        var oid = "o" + (++_objSeq);
        while (FindObject(oid) != null) oid = "o" + (++_objSeq);
        var names = new Dictionary<string, string> { ["empty"] = "Empty", ["sphere"] = "Sphere", ["cube"] = "Cube", ["mesh"] = "Import", ["gimbal"] = "Gimbal", ["cylinder"] = "Cylinder" };
        var label = name ?? (kind == "mesh" && meshPath != null ? System.IO.Path.GetFileNameWithoutExtension(meshPath)
            : cam ? $"Camera {_objSeq}" : $"{names[kind]} {_objSeq}");
        var wxyz = cam ? CameraDefaultWxyz : new double[] { 1, 0, 0, 0 };
        var o = new JsonObject
        {
            ["id"] = oid, ["kind"] = kind, ["name"] = label,
            ["pos"] = new JsonArray(1.0, 0.0, 0.2), ["wxyz"] = new JsonArray(wxyz.Select(v => (JsonNode)v).ToArray()),
            ["local_pos"] = new JsonArray(1.0, 0.0, 0.2), ["local_wxyz"] = new JsonArray(wxyz.Select(v => (JsonNode)v).ToArray()),
            ["parent_id"] = null, ["space"] = "world",
            ["scale"] = cam ? new JsonArray(0.5, 0.4, 0.3) : new JsonArray(1.0, 1.0, 1.0),
            ["camera"] = null, ["offset"] = null, ["collider"] = null, ["comp_order"] = new JsonArray(),
            ["mesh_path"] = meshPath, ["mesh_error"] = null,
            ["gimbal"] = kind == "gimbal" ? Gimbals.CleanGimbal(null) : null,
        };
        Objects.Add(o);
        if (cam) o["camera"] = NewCamera();
        SelectObject(oid);
        if (kind == "gimbal") { Gimbals.Ensure(this, o); Gimbals.AddGimbalCamera(this, o); SelectObject(oid); }
        Log.Info($"added object {kind} {oid}");
        return o;
    }

    static JsonObject DefaultCamera() => new() { ["type"] = "sim", ["enabled"] = true, ["fov"] = 60.0, ["vfov"] = 60.0, ["hfov"] = 90.0, ["record"] = false };

    /// <summary>What an object's camera starts with: Device "Auto", the first real camera that works (the sim arm's own stays Sim).</summary>
    static JsonObject NewCamera() { var c = DefaultCamera(); c["type"] = "webcam"; c["cv_index"] = -1; return c; }

    public JsonObject AddCameraComponent(string oid)
    {
        if (oid == "sim") { SimCamera ??= DefaultCamera(); return SimCamera; }
        var o = FindObject(oid);
        if (o == null) return null;
        PushHistory();
        o["camera"] ??= NewCamera();
        return o["camera"] as JsonObject;
    }

    public bool UpdateObject(string oid, string name, double[] pos, double[] wxyz, double[] scale, string space, JsonObject camera, bool removeCamera)
    {
        var o = FindObject(oid);
        if (o == null) return false;
        if (name != null) o["name"] = name;
        if (space != null) o["space"] = space.ToLowerInvariant().StartsWith("loc") ? "local" : "world";
        bool local = o["space"]?.ToString() == "local";
        if (pos != null && pos.Length >= 3)
        {
            if (local) { o["local_pos"] = new Vec3(pos[0], pos[1], pos[2]).ToJson(); SetWorldFromLocal(o); }
            else { o["pos"] = new Vec3(pos[0], pos[1], pos[2]).ToJson(); SetLocalFromWorld(o); }
        }
        if (wxyz != null && wxyz.Length >= 4)
        {
            var q = Quat.From(wxyz);
            if (local) { o["local_wxyz"] = q.ToJson(); SetWorldFromLocal(o); }
            else { o["wxyz"] = q.ToJson(); SetLocalFromWorld(o); }
        }
        if (scale != null && scale.Length >= 3) o["scale"] = new JsonArray(scale[0], scale[1], scale[2]);
        if (removeCamera) { o["camera"] = null; DropCamera(oid); }
        else if (camera != null)
        {
            var cam = o["camera"] as JsonObject ?? DefaultCamera();
            if (camera["script"] is JsonNode to && System.IO.Path.GetFileName(to.ToString()) != System.IO.Path.GetFileName(cam["script"]?.ToString() ?? "")) ForgetView(cam);
            foreach (var kv in camera) cam[kv.Key] = kv.Value?.DeepClone();
            o["camera"] = cam;
        }
        Propagate(oid);
        Version++;
        return true;
    }

    /// <summary>Gizmo drag of an object in the 3D view (world pose).</summary>
    public void MoveObjectWorld(string oid, Vec3 pos, Quat wxyz)
    {
        var o = FindObject(oid); if (o == null) return;
        o["pos"] = pos.ToJson(); o["wxyz"] = wxyz.Normalized().ToJson();
        SetLocalFromWorld(o); Propagate(oid); Version++;
    }

    public bool Reparent(string oid, string parentId)
    {
        var o = FindObject(oid);
        if (o == null || oid == parentId) return false;
        // no cycles
        for (var p = parentId; !string.IsNullOrEmpty(p);)
        {
            if (p == oid) return false;
            p = FindObject(p.Split('#')[0])?["parent_id"]?.ToString();
        }
        PushHistory();
        o["parent_id"] = string.IsNullOrEmpty(parentId) ? null : parentId;
        SetLocalFromWorld(o);
        Version++;
        return true;
    }

    public void DeleteObjects(List<string> ids)
    {
        PushHistory();
        foreach (var id in ids)
        {
            var o = FindObject(id); if (o == null) continue;
            foreach (var c in Objects.Where(x => x["parent_id"]?.ToString()?.Split('#')[0] == id)) { c["parent_id"] = o["parent_id"]?.DeepClone(); SetLocalFromWorld(c); }
            Objects.Remove(o);
            DropCamera(id);
            Gimbals.Drop(id);
        }
        Gimbals.SyncTracks(this);
        DeselectAll();
    }

    public JsonObject SelectedProps()
    {
        var o0 = new JsonObject { ["kind"] = null, ["name"] = "", ["index"] = null, ["ik"] = new JsonArray(0.0, 0.0, 0.0, 0.0, 0.0, 0.0), ["q"] = new JsonArray(0.0, 0.0, 0.0, 0.0, 0.0, 0.0) };
        JsonArray A(double[] v) => new(v.Select(x => (JsonNode)x).ToArray());
        if (SelKind == "bot")
            return new JsonObject { ["kind"] = "bot", ["id"] = "sim_bot", ["name"] = "Aubo Arm", ["editable"] = true, ["pos"] = ArmBase.P.ToJson(), ["wxyz"] = ArmBase.Q.ToJson(), ["robot_model"] = ModelId,
                ["collider"] = BotCollider?.DeepClone() ?? new JsonObject { ["added"] = false }, ["components"] = Comps("bot", null) };
        if (SelKind == "object" && FindObject(SelectedObjId) is JsonObject o)
        {
            bool local = o["space"]?.ToString() == "local";
            return new JsonObject
            {
                ["kind"] = o["kind"]?.DeepClone(), ["id"] = o["id"]?.DeepClone(), ["name"] = o["name"]?.DeepClone(), ["gimbal_part"] = GimbalPart,
                ["editable"] = true,
                ["pos"] = (local ? o["local_pos"] : o["pos"])?.DeepClone(), ["wxyz"] = (local ? o["local_wxyz"] : o["wxyz"])?.DeepClone(),
                ["scale"] = o["scale"]?.DeepClone(), ["parent_id"] = o["parent_id"]?.DeepClone(), ["space"] = o["space"]?.DeepClone() ?? "world",
                ["local_pos"] = o["local_pos"]?.DeepClone(), ["local_wxyz"] = o["local_wxyz"]?.DeepClone(),
                ["camera"] = o["camera"]?.DeepClone(), ["cam_inputs"] = CamInputs(o["camera"] as JsonObject), ["offset"] = new JsonObject { ["added"] = false },
                ["collider"] = ColliderView(o) ?? new JsonObject { ["added"] = false }, ["parent_offset"] = false,
                ["comp_order"] = o["comp_order"]?.DeepClone() ?? new JsonArray(),
                ["gimbal"] = o["kind"]?.ToString() == "gimbal" ? Gimbals.Status(o["id"].ToString()) : null,
                ["anim"] = o["anim"]?.DeepClone() ?? new JsonObject { ["added"] = false },
                ["components"] = Comps(o["kind"]?.ToString(), GimbalPart), ["collision"] = CollisionHits.Contains(o["id"]?.ToString() ?? ""),
            };
        }
        if (SelKind == "waypoint" && SelectedIdx is int i && i < Waypoints.Count)
        {
            var w = Waypoints[i];
            o0["kind"] = "waypoint"; o0["name"] = $"Waypoint #{i}"; o0["editable"] = true; o0["index"] = i;
            o0["ik"] = A(AuboPose(EeFromCursor(w.Pos, w.Wxyz))); o0["q"] = A(w.Q ?? SimQ);
            o0["track"] = TrackStatus(w.TrackObject);
            o0["components"] = Comps("waypoint", null);
            return o0;
        }
        if (SelKind == "sample" && SelectedSample is (int s, int k) && s < Segments.Count && k < Segments[s].Samples.Count)
        {
            var sm = Segments[s].Samples[k];
            o0["kind"] = "sample"; o0["name"] = $"Sample s{s}.{k}"; o0["editable"] = false; o0["index"] = k; o0["seg"] = s;
            o0["ik"] = A(AuboPose(EeFromCursor(sm.Pos, sm.Wxyz))); o0["q"] = A(sm.Q ?? new double[6]);
            return o0;
        }
        if (SelKind == "sim" || SelKind == null)
        {
            o0["kind"] = "sim"; o0["id"] = "sim"; o0["name"] = "Sim Arm Cursor"; o0["editable"] = true;
            o0["ik"] = A(AuboPose(EeFromCursor(SimCursorPos, SimCursorWxyz))); o0["q"] = A(SimQ);
            o0["lin_mps"] = LinSim; o0["qdot"] = A(new double[6]);
            o0["track"] = TrackStatus(SimTrack);
            o0["components"] = Comps("sim", null);
            o0["camera"] = SimCamera?.DeepClone(); o0["offset"] = new JsonObject { ["added"] = false }; o0["comp_order"] = new JsonArray();
            return o0;
        }
        // real
        o0["kind"] = "real"; o0["name"] = "Real Arm Cursor"; o0["editable"] = false;
        if (RealQ != null) { o0["q"] = A(RealQ); o0["ik"] = A(AuboPose(Kin.Fk(RealQ))); }
        o0["lin_mps"] = LinReal; o0["qdot"] = A(new double[6]);
        return o0;
    }

    static JsonArray Comps(string kind, string part) => new(ComponentsFor(kind, part).Select(c => (JsonNode)c).ToArray());

    public JsonArray SceneObjectsPayload() => new(Objects.Select(o => (JsonNode)new JsonObject
    {
        ["id"] = o["id"]?.DeepClone(), ["kind"] = o["kind"]?.DeepClone(), ["name"] = o["name"]?.DeepClone(), ["parent_id"] = o["parent_id"]?.DeepClone(),
        ["pos"] = o["pos"]?.DeepClone(), ["wxyz"] = o["wxyz"]?.DeepClone(), ["scale"] = o["scale"]?.DeepClone(),
        ["space"] = o["space"]?.DeepClone() ?? "world", ["mesh_path"] = o["mesh_path"]?.DeepClone(), ["mesh_error"] = o["mesh_error"]?.DeepClone(),
        ["camera"] = EffCam(o)?.DeepClone(), ["cam_type"] = EffCam(o)?["type"]?.ToString() ?? "sim",
        ["cam_master"] = CamMaster(o["camera"] as JsonObject), ["has_frame"] = CamFrames.ContainsKey(o["id"]?.ToString() ?? ""),
        ["cam_error"] = (o["camera"] as JsonObject)?["error"]?.DeepClone(),
        ["gimbal_real"] = o["kind"]?.ToString() == "gimbal" ? Gimbals.RealOk(o["id"].ToString()) : null,
    }).ToArray());

    // ------------------------------------------------------------ saved points
    public JsonObject AddSimPose(string name, string source)
    {
        bool real = (source ?? "sim").ToLowerInvariant().StartsWith("real");
        var q = real ? RealQ : SimQ;
        if (q == null) return null;
        var ee = Kin.Fk(q);
        var rec = new JsonObject
        {
            ["id"] = "pose_" + (++_poseSeq), ["name"] = string.IsNullOrWhiteSpace(name) ? $"saved point {SimPoses.Count + 1:000}" : name.Trim(),
            ["builtin"] = false, ["store"] = "local", ["added_at"] = DateTimeOffset.UtcNow.ToUnixTimeMilliseconds() / 1000.0,
            ["ik"] = new JsonArray(AuboPose(ee).Select(v => (JsonNode)v).ToArray()), ["q"] = new JsonArray(q.Select(v => (JsonNode)v).ToArray()),
            ["pos"] = ee.P.ToJson(), ["wxyz"] = ee.Q.ToJson(), ["robot_model"] = ModelId,
        };
        SimPoses.Add(rec); Version++;
        return rec;
    }

    public JsonArray ListSimPoses()
    {
        var home = new JsonObject { ["id"] = "home", ["name"] = "Home", ["builtin"] = true, ["store"] = "builtin",
            ["q"] = new JsonArray(HomeQDeg.Select(d => (JsonNode)(d * MathX.Deg)).ToArray()) };
        // Real pose: the real arm's current reading (no q while offline), always first like Python's
        var rq = RobotConnected ? RealQ : null;
        var real = new JsonObject { ["id"] = "real", ["name"] = "Real pose", ["builtin"] = true, ["store"] = "builtin", ["online"] = rq != null,
            ["q"] = rq != null ? new JsonArray(rq.Select(v => (JsonNode)v).ToArray()) : null };
        return new JsonArray(new[] { (JsonNode)real, home }.Concat(SimPoses.Select(p => (JsonNode)p.DeepClone())).ToArray());
    }

    public void DeleteSimPose(string id) { SimPoses.RemoveAll(p => p["id"]?.ToString() == id); Version++; }

    /// <summary>Go to a saved point: the sim arm jumps there (target sim) or the real arm moves (hold).</summary>
    public JsonObject GoToPoint(JsonObject data)
    {
        var id = data["id"]?.ToString();
        var rec = ListSimPoses().Select(n => n as JsonObject).FirstOrDefault(p => p?["id"]?.ToString() == id);
        var q = Arr(rec?["q"]);
        if (q == null) return new JsonObject { ["ok"] = false, ["error"] = id == "real" ? "robot offline" : "no such point" };
        if (id == "real" && (data["target"]?.ToString() ?? "sim") == "real") return new JsonObject { ["ok"] = true };   // already there
        if ((data["target"]?.ToString() ?? "sim") == "real") return new JsonObject { ["ok"] = StartHoldMove(q, "fk") };
        if (SimBusy) return new JsonObject { ["ok"] = false, ["error"] = "stop Simulate first" };
        SetSimQ(q);
        return new JsonObject { ["ok"] = true };
    }
}
