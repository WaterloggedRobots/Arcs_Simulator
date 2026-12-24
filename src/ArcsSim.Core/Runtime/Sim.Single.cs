using System.Text.Json.Nodes;
using ArcsSim.Blocks;
using ArcsSim.MathUtil;

namespace ArcsSim.Runtime;

/// <summary>Single moves (voice commands): one straight line or joint move at the Move to Pose speed %, run by the block
/// program's runner, so reach, joint limits, e-stop and arrival are checked the same way. Call under Lock. Each returns
/// null when it started, else why not; `done` is told how it ended (null = there).</summary>
public sealed partial class Sim
{
    static JsonObject Plug(string type, string key, JsonObject inner) => new() { ["id"] = "single_" + type, ["type"] = type, ["in"] = new JsonObject { [key] = new JsonObject { ["b"] = inner } } };
    static JsonObject Values(string type, string units, params (string k, double v)[] v)
    {
        var slots = new JsonObject();
        foreach (var (k, x) in v) slots[k] = new JsonObject { ["v"] = x };
        return new JsonObject { ["id"] = "single_" + type, ["type"] = type, ["units"] = units, ["in"] = slots };
    }

    double[] QOf(bool real) => real ? RobotConnected ? RealQ : null : SimQ;

    /// <summary>A step along (m) or turn about (rad) the base's axes, as the jog keys do: turns are about the tool point.</summary>
    public string SingleStep(bool real, Vec3 lin, Vec3 rot, Action<string> done)
    {
        var q = QOf(real);
        if (q == null) return "the robot isn't connected";
        var bq = ArmBase.Q; var c = CursorFromEe(Kin.Fk(q.Take(Kin.Dof).ToArray()));
        var p = AuboPose(EeFromCursor(c.P + bq.Rotate(lin), (Quat.FromRotVec(bq.Rotate(rot)) * c.Q).Normalized()));
        return RunSingle(real, Plug("move", "pose", Values("pose", "rad", ("x", p[0]), ("y", p[1]), ("z", p[2]), ("rx", p[3]), ("ry", p[4]), ("rz", p[5]))), done);
    }

    public string SingleToPoint(bool real, string id, Action<string> done) =>
        RunSingle(real, Plug("movej", "q", Plug("pose_joints", "p", new JsonObject { ["id"] = "single_saved", ["type"] = "saved", ["ref"] = id })), done);

    public string SingleLevel(bool real, Action<string> done)
    {
        if (QOf(real) is not double[] q) return "the robot isn't connected";
        if (LevelJoints(q) is not double[] to) return "can't level from here";
        double turn = Math.Abs(to[3] - q[3]) / MathX.Deg;
        if (turn > LevelWristMaxDeg) return $"levelling would turn J4 by {turn:0} deg: refused";
        return RunSingle(real, Plug("movej", "q", Values("joints", "rad", to.Take(6).Select((x, i) => ("j" + (i + 1), x)).ToArray())), done);
    }

    /// <summary>To where the uploaded or baked path begins: a run on the real arm starts from there.</summary>
    public string SingleToPathStart(bool real, Action<string> done)
    {
        if (ProgramMode)   // the program's start pose
        {
            if (QOf(real) is not double[] at) return "the robot isn't connected";
            try { return ToJoints(ProgStartQ(at)); } catch (ProgError e) { return e.Message; }
        }
        var q = Rp.Uploaded && Rp.Samples is { Count: > 0 } up ? up[0].q : IsRunnable && ExecSamples() is { Count: > 0 } s ? s[0].q : null;
        return q == null ? "bake the path first" : ToJoints(q);
        string ToJoints(double[] q) => RunSingle(real, Plug("movej", "q", Values("joints", "rad", q.Take(6).Select((x, i) => ("j" + (i + 1), x)).ToArray())), done);
    }
}
