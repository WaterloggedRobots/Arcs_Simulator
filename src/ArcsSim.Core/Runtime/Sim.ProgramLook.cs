using System.Text.Json.Nodes;
using ArcsSim.Blocks;
using ArcsSim.MathUtil;

namespace ArcsSim.Runtime;

public sealed partial class Sim
{
    /// <summary>
    /// Look At while a program runs: the look at block turns the tool to its target on the spot, and every move to block after it
    /// arrives facing the target.
    /// </summary>
    sealed partial class Runner
    {
        /// <summary>What is looked at: the primary target, an object, or a fixed place.</summary>
        sealed record Aim(string Name, bool Primary, string Object, Vec3? Fixed);

        /// <summary>The flange's rotation that looks at `to` from flange position p, with the Look At component's tool and offsets.</summary>
        Quat AimFrom(Vec3 p, Vec3 to)
        {
            var po = Arr(_s.SimTrack["pos_offset"]) ?? new double[3];
            return _s.AimWxyz(p, to, Arr(_s.SimTrack["offset"]), new[] { po[0], po[1], po[2] + _s.CursorOffset });
        }

        const string NoPrimary = "no primary target to look at (None): check for it with an if block first, or use a try block";

        /// <summary>What every move to block turns the tool to at its end; null while Look At is off.</summary>
        volatile Aim _aim;

        /// <summary>Where a move to block really goes: with Look At on its rx, ry, rz are the ones that face
        /// the target from there. The block keeps what is typed in it.</summary>
        double[] Facing(string id, double[] to)
        {
            if (_m._aim is not Aim a) return to;
            string gone = null;
            var o = Locked(() =>
            {
                var at = a.Primary ? _s.PrimaryTargetPos() : a.Fixed ?? _s.TrackTargetPos(a.Object);
                if (at is not Vec3 t) { if (a.Primary) throw new ProgError(id, NoPrimary); gone = $"{a.Name} is gone: the block's own rx, ry, rz are used"; return to; }
                var p = _s.WorldFromAubo(to).P; var pose = new Pose(p, AimFrom(p, t));
                if (_s.Kin.IkBest(pose, _s.SimQ, 1e-4, 5e-4) == null) throw new ProgError(id, $"the arm can't reach this place while looking at {a.Name}");
                var q = _s.AuboPose(pose); string D(int i) => (Math.Round(q[i] / MathX.Deg, 1) + 0.0).ToString("0.0", System.Globalization.CultureInfo.InvariantCulture);
                _r.Results[id] = $"looks at {a.Name}: rx {D(3)}  ry {D(4)}  rz {D(5)}°"; _s.Version++;
                return q;
            });
            if (gone != null) Warn(id, gone);
            return o;
        }
    }
}
