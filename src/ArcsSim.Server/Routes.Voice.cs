using System.Text.Json.Nodes;
using ArcsSim.Runtime;
using ArcsSim.Voice;
using Microsoft.AspNetCore.Builder;
using Microsoft.AspNetCore.Http;

namespace ArcsSim.Server;

/// <summary>Voice input (Core/Voice) and its commands (VoiceCommands.cs). Unlike the other routes these don't take
/// Sim.Lock here, so recognising never waits for a bake, nor a run for the recogniser.</summary>
public static partial class Routes
{
    const int MaxWavBytes = 32 << 20;   // 20 s of 192 kHz stereo floats

    /// <summary>
    /// `after` = last result id seen: every status reply lists only newer ones. act: "status" (default), "start" / "stop" / "cancel" (hold to talk on the PC's
    /// microphone; the text comes as a result), "warm" (load the model), "devices", "set" (language, mic, unit, max_move_mm, max_turn_deg),
    /// "say" (text typed instead of spoken), "confirm" / "cancel_command" (id), "table", "table_set" (commands), "table_reset", "phone", "phone_set" (on), "phone_new_key" (PhoneHost.cs).
    /// </summary>
    static JsonObject VoiceAct(JsonObject b)
    {
        long after = (long)(D(b["after"]) ?? 0);
        try
        {
            switch (Str(b["act"]) ?? "status")
            {
                case "status": { var r = VoiceHub.Status(after); r["lock"] = VoiceCommands.Lock(); return r; }
                case "start": { if (VoiceCommands.Lock() is string off) return new JsonObject { ["ok"] = false, ["error"] = off }; var r = VoiceHub.Start(); return B(r["ok"]) ? VoiceHub.Status(after) : r; }
                case "stop":
                {
                    var t = VoiceHub.Finish();
                    // refused at once (too short, not listening) is said here; otherwise the text shows up in status
                    return t.IsCompleted && !B(t.Result["ok"]) ? t.Result : VoiceHub.Status(after);
                }
                case "cancel": return VoiceHub.Finish(drop: true).Result;
                case "warm": VoiceHub.Warm(); return VoiceHub.Status(after);
                case "devices":
                {
                    if (VoiceHub.Mic == null) return new JsonObject { ["ok"] = false, ["error"] = "no microphone here: the app's window has to be open" };
                    var a = new JsonArray(); foreach (var d in VoiceHub.Mic.Devices()) a.Add(d);
                    return new JsonObject { ["ok"] = true, ["devices"] = a };
                }
                case "say":
                    if (Str(b["text"]) is not { Length: > 0 and <= 300 } text) return new JsonObject { ["ok"] = false, ["error"] = "text?" };
                    return new JsonObject { ["ok"] = true, ["command"] = VoiceCommands.Hear(text) };
                case "confirm":
                case "cancel_command":
                    if (D(b["id"]) is not double cid) return new JsonObject { ["ok"] = false, ["error"] = "id?" };   // the one that was shown, never whichever is there now
                    return new JsonObject { ["ok"] = true, ["command"] = Str(b["act"]) == "confirm" ? VoiceCommands.Confirm((long)cid) : VoiceCommands.Cancel((long)cid) };
                case "table": return VoiceTableJson();
                case "table_set":
                case "table_reset":
                {
                    List<VoiceRow> rows = null;
                    if (Str(b["act"]) == "table_set")
                    {
                        if (b["commands"] is not JsonArray a) return new JsonObject { ["ok"] = false, ["error"] = "commands?" };
                        rows = a.OfType<JsonObject>().Select(VoiceRow.FromJson).ToList();
                    }
                    return VoiceTable.Save(rows) is string bad ? new JsonObject { ["ok"] = false, ["error"] = bad } : VoiceTableJson();
                }
                case "phone": return PhoneHost.State();
                case "phone_set":
                {
                    bool on = B(b["on"]);
                    Settings.Save(new JsonObject { ["phone_on"] = on });
                    PhoneHost.Switch(on).Wait();
                    return PhoneHost.State();
                }
                case "phone_new_key": PhoneHost.NewKey(); return PhoneHost.State();
                case "set":
                {
                    var st = new JsonObject();
                    if (Str(b["language"]) is string l)
                    {
                        if (Array.IndexOf(SpeechModel.Languages, l) < 0) return new JsonObject { ["ok"] = false, ["error"] = "language: " + string.Join(", ", SpeechModel.Languages) };
                        st["voice_language"] = l;
                    }
                    if (Str(b["mic"]) is string m) st["voice_mic"] = m;
                    if (Str(b["unit"]) is "mm" or "cm" or "m") st["voice_unit"] = Str(b["unit"]);
                    if (D(b["max_move_mm"]) is double mm) st["voice_max_move_mm"] = Math.Clamp(mm, 1, 2000);
                    if (D(b["max_turn_deg"]) is double deg) st["voice_max_turn_deg"] = Math.Clamp(deg, 1, 360);
                    if (st.Count > 0) Settings.Save(st);
                    if (st["voice_language"] != null) VoiceHub.SetLanguage(Str(st["voice_language"]));
                    return VoiceHub.Status(after);
                }
                default: return new JsonObject { ["ok"] = false, ["error"] = "act?" };
            }
        }
        catch (Exception e) { Log.Error("/api/voice", e); return new JsonObject { ["ok"] = false, ["error"] = e.Message }; }
    }

    static JsonObject VoiceTableJson()
    {
        var st = Settings.Load();
        return new JsonObject
        {
            ["ok"] = true, ["edited"] = VoiceTable.Edited, ["commands"] = new JsonArray(VoiceTable.Matcher.Rows.Select(r => (JsonNode)r.ToJson()).ToArray()),
            ["actions"] = new JsonArray(VoiceTable.Actions.Select(a => (JsonNode)new JsonObject { ["id"] = a.Id, ["title"] = a.Title, ["slot"] = a.Slot == VoiceSlot.None ? null : a.Slot.ToString().ToLowerInvariant(), ["real"] = a.Real }).ToArray()),
            ["unit"] = Settings.Str(st, "voice_unit", "cm"), ["max_move_mm"] = VoiceCommands.MaxMoveMm(st), ["max_turn_deg"] = VoiceCommands.MaxTurnDeg(st),
            ["mic"] = Settings.Str(st, "voice_mic", ""), ["language"] = Settings.Str(st, "voice_language", "auto"),
        };
    }

    static void MapVoice(WebApplication app)
    {
        VoiceHub.Table = VoiceCommands.Table; VoiceHub.Command = t => VoiceCommands.Hear(t, spoken: true); VoiceHub.CommandState = VoiceCommands.State;
        VoiceHub.SetLanguage(Settings.Str(Settings.Load(), "voice_language", "auto"));
        Free["/api/voice"] = VoiceAct;
        app.MapGet("/api/voice", (HttpRequest r) => Json(VoiceAct(new JsonObject { ["after"] = double.TryParse(r.Query["after"], out var a) ? a : 0 })));
        app.MapPost("/api/voice", async (HttpRequest r) => Json(VoiceAct(await Body(r))));
        app.MapPost("/api/voice/audio", VoiceAudio);
    }

    /// <summary>A recording made elsewhere (the phone): the body is a WAV, the answer the text and the command it was.</summary>
    static async Task<IResult> VoiceAudio(HttpRequest r)
    {
        if (r.ContentLength > MaxWavBytes) return Json(new JsonObject { ["ok"] = false, ["error"] = "recording too large" }, 413);
        var ms = new MemoryStream(); var buf = new byte[1 << 16]; int n;
        while ((n = await r.Body.ReadAsync(buf)) > 0)
        {
            if (ms.Length + n > MaxWavBytes) return Json(new JsonObject { ["ok"] = false, ["error"] = "recording too large" }, 413);
            ms.Write(buf, 0, n);
        }
        try
        {
            var (x, rate) = Wav.Read(ms.GetBuffer().AsSpan(0, (int)ms.Length));
            return Json(await VoiceHub.Submit(x, rate, "remote"));
        }
        catch (InvalidDataException e) { return Json(new JsonObject { ["ok"] = false, ["error"] = e.Message }, 400); }
    }

    // ------------------------------------------------------------------ the phone's server (PhoneHost.cs): voice control only
    internal static void MapPhone(WebApplication app)
    {
        // named one by one: what the window's /api/voice can change (the table, the limits, pairing) stays on the PC
        JsonObject Act(string act, JsonObject b) => VoiceAct(new JsonObject { ["act"] = act, ["id"] = b?["id"]?.DeepClone(), ["text"] = b?["text"]?.DeepClone(), ["after"] = b?["after"]?.DeepClone() });
        app.MapGet("/api/voice", (HttpRequest r) =>
        {
            var o = Act("status", new JsonObject { ["after"] = double.TryParse(r.Query["after"], out var a) ? a : 0 });
            o["history"] = VoiceCommands.History(); PhoneRobot(o);
            return Json(o);
        });
        app.MapGet("/api/voice/common", () => Json(new JsonObject { ["ok"] = true, ["commands"] = VoiceCommands.Common(Settings.Str(Settings.Load(), "language", "en")) }));
        app.MapPost("/api/voice/audio", VoiceAudio);
        app.MapPost("/api/voice/pair", () => { PhoneHost.Joined(); return Json(new JsonObject { ["ok"] = true }); });
        app.MapPost("/api/voice/warm", () => Json(Act("warm", null)));
        app.MapPost("/api/voice/say", async (HttpRequest r) => Json(Act("say", await Body(r))));
        app.MapPost("/api/voice/confirm", async (HttpRequest r) => Json(Act("confirm", await Body(r))));
        app.MapPost("/api/voice/cancel", async (HttpRequest r) => Json(Act("cancel_command", await Body(r))));
        app.MapPost("/api/voice/stop", () => Json(new JsonObject { ["ok"] = true, ["command"] = VoiceCommands.Stop("") }));
    }

    static volatile JsonObject _phoneRobot;
    /// <summary>For the phone's drawing: where the joints are, base to flange, in metres from the arm's base.</summary>
    static JsonArray ArmPoints(double[] q)
    {
        if (q == null) return null;
        var kin = S.Kin; var at = kin.LinkPoses(q); var back = kin.Base.Q.Inverse();
        return new JsonArray(kin.Chain.Select(j => at[j.Child].P).Prepend(kin.Base.P).Select(p => back.Rotate(p - kin.Base.P))
            .Select(p => (JsonNode)new JsonArray(Math.Round(p.X, 4), Math.Round(p.Y, 4), Math.Round(p.Z, 4))).ToArray());
    }
    /// <summary>Move Control's robot status bar and the arm voice moves go to. A bake holds the lock for long: then as it was.</summary>
    static void PhoneRobot(JsonObject o)
    {
        if (Monitor.TryEnter(S.Lock, 60))
            try
            {
                var (label, detail, colour, ok) = Sim.ArmLook(S.ArmState, S.RobotConnected);
                _phoneRobot = new JsonObject { ["label"] = label, ["detail"] = detail, ["colour"] = colour, ["ok"] = ok, ["target"] = S.PadTarget, ["joints"] = ArmPoints(S.PadTarget == "real" ? S.RealQ : S.SimQ) };
            }
            finally { Monitor.Exit(S.Lock); }
        o["robot"] = _phoneRobot?.DeepClone();
    }

    /// <summary>The app's translations, for the phone page.</summary>
    internal static JsonObject PhoneWords(string lang) => I18nDict(lang)?["exact"]?.DeepClone() as JsonObject ?? new JsonObject();
}
