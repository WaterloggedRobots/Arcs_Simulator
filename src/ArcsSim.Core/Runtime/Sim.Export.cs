using System.Globalization;
using System.Text;
using System.Text.Json.Nodes;
using ArcsSim.MathUtil;

namespace ArcsSim.Runtime;

/// <summary>The Speed Graph's Export (webui.api_speed_export): the bake's overspeed report, also written as
/// exports/bake_overspeed.csv (path_bake.write_overspeed_report), with the gimbals' tracks and last runs.</summary>
public partial class Sim
{
    static readonly string[] OverCols =
    {
        "seg", "hop", "t0_s", "t1_s", "dt_s", "lin_m", "set_duration_s", "min_duration_s", "dwell", "over_vel", "over_acc", "over_time",
        "fault_vel_joints", "fault_vel_rad_s", "max_vel_rad_s", "fault_acc_joints", "fault_acc_rad_s2", "max_acc_rad_s2",
        "worst_vel", "worst_acc", "speed_rad_s", "acc_rad_s2",
    };

    /// <summary>Every hop over a joint's speed or acceleration limit in the current bake: {ok, csv, rows, hops}.</summary>
    public JsonObject OverspeedReport()
    {
        var vmax = VmaxRad; var amax = AmaxRad; var ci = CultureInfo.InvariantCulture;
        string J(int j) => "J" + (j + 1);
        var rows = new JsonArray();
        for (int si = 0; si < Segments.Count; si++)
        {
            var seg = Segments[si];
            bool dwell = seg.Samples.Count >= 2 && (seg.Samples[^1].Pos - seg.Samples[0].Pos).Length < 1e-6;
            for (int k = 0; k < seg.Hops.Count; k++)
            {
                var h = seg.Hops[k];
                if (!h.Over) continue;
                var spd = h.Speeds ?? Array.Empty<double>(); var acc = h.Accs ?? Array.Empty<double>();
                var fv = Enumerable.Range(0, spd.Length).Where(j => spd[j] > vmax[Math.Min(j, vmax.Length - 1)] + 1e-9).ToList();
                var fa = Enumerable.Range(0, acc.Length).Where(j => acc[j] > amax[Math.Min(j, amax.Length - 1)] * 1.5 + 1e-9).ToList();
                // the shortest time the hop could take at the joints' speed limits
                double need = spd.Length == 0 ? h.Dt : Enumerable.Range(0, spd.Length).Max(j => double.IsFinite(spd[j]) ? spd[j] * h.Dt / vmax[Math.Min(j, vmax.Length - 1)] : double.PositiveInfinity);
                rows.Add(new JsonObject
                {
                    ["seg"] = si, ["hop"] = k, ["t0_s"] = h.T0, ["t1_s"] = h.T1, ["dt_s"] = h.Dt, ["lin_m"] = h.LinM,
                    ["set_duration_s"] = h.Dt, ["min_duration_s"] = double.IsFinite(need) ? need : null, ["dwell"] = dwell,
                    ["over_vel"] = h.OverVel, ["over_acc"] = h.OverAcc, ["over_time"] = h.OverVel && double.IsFinite(need) && need > h.Dt,
                    ["fault_vel_joints"] = string.Join(",", fv.Select(J)),
                    ["fault_vel_rad_s"] = string.Join(",", fv.Select(j => spd[j].ToString("0.0000", ci))),
                    ["max_vel_rad_s"] = string.Join(",", fv.Select(j => vmax[Math.Min(j, vmax.Length - 1)].ToString("0.0000", ci))),
                    ["fault_acc_joints"] = string.Join(",", fa.Select(J)),
                    ["fault_acc_rad_s2"] = string.Join(",", fa.Select(j => acc[j].ToString("0.0000", ci))),
                    ["max_acc_rad_s2"] = string.Join(",", fa.Select(j => amax[Math.Min(j, amax.Length - 1)].ToString("0.0000", ci))),
                    ["worst_vel"] = J(h.Joint), ["worst_acc"] = J(h.AccJoint), ["speed_rad_s"] = h.Speed, ["acc_rad_s2"] = h.Acc,
                });
            }
        }
        var csv = System.IO.Path.Combine(AppPaths.EnsureDir(AppPaths.ExportsDir), "bake_overspeed.csv");
        try
        {
            var sb = new StringBuilder(string.Join(",", OverCols)).Append('\n');
            string Cell(JsonNode n) => n == null ? "" : n.GetValueKind() == System.Text.Json.JsonValueKind.String
                ? (n.ToString() is var s && (s.Contains(',') || s.Contains('"')) ? "\"" + s.Replace("\"", "\"\"") + "\"" : n.ToString())
                : n.GetValueKind() is System.Text.Json.JsonValueKind.True ? "True" : n.GetValueKind() is System.Text.Json.JsonValueKind.False ? "False"
                : (Num(n) is double d ? d.ToString("R", ci) : n.ToJsonString());
            foreach (var r in rows.OfType<JsonObject>()) sb.Append(string.Join(",", OverCols.Select(c => Cell(r[c])))).Append('\n');
            File.WriteAllText(csv, sb.ToString());
        }
        catch (Exception e) { return new JsonObject { ["ok"] = false, ["error"] = e.Message, ["rows"] = rows.Count, ["hops"] = rows }; }
        Log.Info($"overspeed report {csv} rows {rows.Count}");
        return new JsonObject { ["ok"] = true, ["csv"] = csv, ["xlsx"] = null, ["rows"] = rows.Count, ["hops"] = rows };
    }

    /// <summary>What the arm is sent (Simulate / Upload frames): time, tool speed and joints (deg) of each point.</summary>
    JsonObject PlanExport()
    {
        try
        {
            var s = ExecSamples();
            var t = new JsonArray(); var v = new JsonArray(); var q = new JsonArray();
            for (int k = 0; k < s.Count; k++)
            {
                t.Add((JsonNode)Math.Round(s[k].t, 4));
                v.Add((JsonNode)(k == 0 ? 0 : Math.Round((s[k].pos - s[k - 1].pos).Length / Math.Max(1e-6, s[k].t - s[k - 1].t), 5)));
                q.Add((JsonNode)new JsonArray(s[k].q.Select(x => (JsonNode)Math.Round(x / MathX.Deg, 4)).ToArray()));
            }
            return new JsonObject { ["t"] = t, ["ee_v"] = v, ["q_deg"] = q };
        }
        catch (Exception e) { return new JsonObject { ["error"] = e.Message }; }
    }

    /// <summary>The joints read from the real arm during the last run (about 25 a second).</summary>
    JsonObject RealTraceExport() => new()
    {
        ["t"] = new JsonArray(RealTrace.Select(x => (JsonNode)Math.Round(x.t, 4)).ToArray()),
        ["q_deg"] = new JsonArray(RealTrace.Select(x => (JsonNode)new JsonArray(x.q.Select(v => (JsonNode)Math.Round(v / MathX.Deg, 4)).ToArray())).ToArray()),
    };

    /// <summary>The whole export document (speed_export.json).</summary>
    public JsonObject SpeedExportDoc(JsonNode sim, JsonNode real)
    {
        static JsonArray Series(JsonNode rows) => new((rows as JsonArray ?? new()).OfType<JsonObject>()
            .Where(r => Num(r["t"]) != null && Num(r["v"]) != null)
            .Select(r => (JsonNode)new JsonObject { ["t"] = Math.Round(Num(r["t"]).Value, 4), ["v"] = Math.Round(Num(r["v"]).Value, 5) }).ToArray());
        JsonArray gimbals, runs;
        try { gimbals = Gimbals.ExportTracks(); } catch (Exception e) { Log.Info("speed export gimbals failed " + e.Message); gimbals = new(); }
        try { runs = Gimbals.RunLogs(); } catch (Exception e) { Log.Info("speed export gimbal runs failed " + e.Message); runs = new(); }
        return new JsonObject
        {
            ["format"] = "speed_export", ["title"] = Session["title"]?.DeepClone(), ["units"] = new JsonObject { ["speed"] = "m/s", ["t"] = "s" },
            ["sim_ee"] = Series(sim), ["real_ee"] = Series(real), ["overspeed"] = OverspeedReport(), ["gimbals"] = gimbals, ["gimbal_runs"] = runs,
            ["bake"] = BakeStatus(),
            ["plan"] = PlanExport(), ["real_joints"] = RealTraceExport(),
            ["waypoints"] = new JsonArray(Waypoints.Select(w => (JsonNode)new JsonObject { ["t"] = w.T, ["transition"] = w.Transition ?? "auto", ["pos"] = new JsonArray(Math.Round(w.Pos.X, 4), Math.Round(w.Pos.Y, 4), Math.Round(w.Pos.Z, 4)) }).ToArray()),
            ["settings"] = new JsonObject { ["end_decel_s"] = EndDecelS, ["dense_ik"] = DenseIk, ["smooth_buffer"] = Robot.SmoothBuffer, ["spacing"] = Spacing },
            ["app"] = new JsonObject { ["edition"] = "csharp", ["live_on"] = LiveEnabled, ["last_run_live"] = Rp.Live },
        };
    }
}
