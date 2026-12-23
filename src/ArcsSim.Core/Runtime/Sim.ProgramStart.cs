using System.Text.Json.Nodes;
using ArcsSim.Blocks;
using ArcsSim.MathUtil;

namespace ArcsSim.Runtime;

/// <summary>The start block's pose: the sim arm is put there when a program starts; the real arm has to be there before one
/// can start, moved by holding the play button (M).</summary>
public sealed partial class Sim
{
    /// <summary>A program that can't start: why, in the log and on the block.</summary>
    JsonObject ProgRefuse(string e, string block = null)
    {
        _run.ClearResults(); _run.Error = e; _run.ErrorBlock = block; Version++;
        ProgLog("error", e, block);
        return new JsonObject { ["ok"] = false, ["error"] = e, ["block"] = block };
    }

    JsonObject ProgRefuse(ProgError e)
    {
        var r = ProgRefuse(e.Message, e.Block);
        foreach (var x in e.All?.Skip(1) ?? Enumerable.Empty<ProgError>()) ProgLog("error", x.Message, x.Block);
        return r;
    }

    /// <summary>Every input of a block, and of the blocks in it, that nothing has been put in: no block where one is needed, a pose
    /// that was never set, no name, script or function chosen. A typed text may be empty, and so may the poses of an offset.</summary>
    static void EmptyInputs(JsonObject b, List<ProgError> o)
    {
        var id = ProgBlocks.Id(b); var type = ProgBlocks.Type(b); var spec = ProgBlocks.Get(type);
        void Bad(string at, string why) => o.Add(new ProgError(at, (spec.Rows[0].Find(i => i.Kind == "text")?.Text is string name ? $"empty input in \"{name}\": " : "empty input: ") + why));
        foreach (var i in spec.Items)
        {
            if (i.Kind is not ("name" or "file") || type is "comment" || !string.IsNullOrWhiteSpace(b[i.Key]?.ToString())) continue;
            if (i.Kind == "file") Bad(id, "choose a script first");
            else if (i.Variable) Bad(id, "the variable needs a name");
            else if (i.Key == "fn") Bad(id, "choose a function first");
            else if (type is "call" or "define") Bad(id, "the block needs a name");
        }
        int filled = 0;
        foreach (var s in ProgBlocks.SlotsOf(b))
        {
            if (ProgBlocks.Plugged(b, s.Key) is not JsonObject p) { if (!s.Literal && spec.Grows == null) Bad(id, ProgBlocks.Needs(s.Accepts)); continue; }
            filled++;
            if (ProgBlocks.ArmPose(p) && ProgBlocks.Unset(p)) Bad(ProgBlocks.Id(p), ProgBlocks.NoArmPose(p));
            else if (type != "offset" && ProgBlocks.EmptyPose(p)) Bad(ProgBlocks.Id(p), "every value of this pose is 0: type them in, or put another pose there");
            EmptyInputs(p, o);
        }
        if (spec.Grows == "point" && filled < 2) Bad(id, ProgBlocks.Needs("point"));
    }

    JsonObject ProgStartBlock() => ProgBlocks.Stacks(ProgDoc).Select(s => ProgBlocks.List(s["blocks"]).FirstOrDefault()).First(b => ProgBlocks.Type(b) == "start");

    /// <summary>The start pose; with its joints when it was given as joints (a saved point). ProgError when it isn't set or isn't fixed.</summary>
    ProgVal ProgStartPose()
    {
        var b = ProgStartBlock(); var id = ProgBlocks.Id(b);
        var empty = new List<ProgError>(); EmptyInputs(b, empty); if (empty.Count > 0) { empty[0].All = empty; throw empty[0]; }
        const string moving = "the start pose has to be a fixed one: a pose, joints or a saved point";
        if (ProgBlocks.Walk(b).Any(x => ProgBlocks.Type(x) is "cur" or "target")) throw new ProgError(id, moving);
        try { return new ProgEval(this, SimQ).In(b, "pose"); } catch (ProgUnknown) { throw new ProgError(id, moving); }
    }

    /// <summary>The joints at the start pose, the solution nearest to `near`.</summary>
    double[] ProgStartQ(double[] near)
    {
        var v = ProgStartPose();
        return v.Q ?? new ProgEval(this, near).Ik(v.V, near) ?? throw new ProgError(ProgBlocks.Id(ProgStartBlock()), "the arm can't reach the start pose");
    }

    /// <summary>Tight, so that letting go of M once it shows the arm has arrived doesn't leave it short of the pose.</summary>
    const double AtStartRad = 0.1 * MathX.Deg;

    /// <summary>Is the real arm at the start pose? False without a robot.</summary>
    bool ProgAtStart()
    {
        var v = ProgStartPose();
        if (!RobotConnected || RealQ is not double[] q) return false;
        if (v.Q != null) return MathX.MaxAbsDiff(q, v.Q) < AtStartRad;
        var a = Kin.Fk(q); var b = WorldFromAubo(v.V);
        return (a.P - b.P).Length < 0.001 && a.Q.AngleTo(b.Q) < AtStartRad;
    }
    bool ProgAtStartNow() { try { return ProgAtStart(); } catch (ProgError) { return false; } }

    /// <summary>Move the real arm to the start pose for as long as the button is held (/api/move_release ends it).</summary>
    JsonObject GoToProgStart()
    {
        if (!ProgramMode || EditsLocked) return new JsonObject { ["ok"] = false, ["error"] = "not now" };
        if (!RobotConnected || RealQ == null) return ProgRefuse("the robot isn't connected");
        if (ArmTrouble(ArmState) is string why) return ProgRefuse("the robot can't move: " + why);
        double[] q; try { q = ProgStartQ(RealQ); } catch (ProgError e) { return ProgRefuse(e); }
        if (_run.Error != null) { _run.ClearResults(); Version++; }
        return new JsonObject { ["ok"] = StartHoldMove(q, "fk") };
    }
}
