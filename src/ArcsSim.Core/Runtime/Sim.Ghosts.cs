using System.Text.Json.Nodes;
using ArcsSim.MathUtil;

namespace ArcsSim.Runtime;

/// <summary>real_mirror.py: what rides on an arm's Sim Arm Cursor (any depth) is shown see-through on its
/// Real Arm Cursor while the arm reads, at real * inv(sim) * object. Gimbals keep their own Real Gimbal Cursor.</summary>
public partial class Sim
{
    /// <summary>Preferences > Simulator > Ghosts on the real side (setting real_ghosts).</summary>
    public bool RealGhosts = true;

    /// <summary>True when the object's parent chain ends on the given cursor id ("sim" or "sim@arm1").</summary>
    bool RidesOn(JsonObject o, string cursorId)
    {
        var seen = new HashSet<string>();
        for (var p = o["parent_id"]?.ToString(); !string.IsNullOrEmpty(p);)
        {
            var b = p.Split('#')[0];
            if (b == cursorId) return true;
            if (!seen.Add(b)) return false;
            p = FindObject(b)?["parent_id"]?.ToString();
        }
        return false;
    }

    /// <summary>Ghosts of every arm that reads: {id, arm, kind, name, p, scale, mesh_path, camera}.</summary>
    public JsonArray RealGhostFrame()
    {
        var o = new JsonArray();
        if (!RealGhosts) return o;
        foreach (var (_, list) in EachArm(() =>
        {
            var rows = new List<JsonObject>();
            if (RealEe is not Pose re || HideRobot) return rows;
            var off = CursorFromEe(re) * new Pose(SimCursorPos, SimCursorWxyz).Inverse();
            var cur = CId("sim");
            foreach (var ob in Objects)
            {
                var id = ob["id"]?.ToString();
                if (ob["kind"]?.ToString() == "gimbal" || !RidesOn(ob, cur)) continue;
                if (ItemVis[$"obj:{id}"] is JsonNode vn && vn.GetValueKind() == System.Text.Json.JsonValueKind.False) continue;
                rows.Add(new JsonObject
                {
                    ["id"] = id, ["arm"] = _loadedArm, ["kind"] = ob["kind"]?.DeepClone(), ["name"] = ob["name"]?.DeepClone(),
                    ["p"] = P(off * ObjWorld(ob)), ["scale"] = ob["scale"]?.DeepClone(), ["mesh_path"] = ob["mesh_path"]?.DeepClone(),
                    ["camera"] = ob["camera"] != null,
                });
            }
            return rows;
        }))
            foreach (var r in list) o.Add(r);
        return o;
    }
}
