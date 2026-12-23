using System.Text.Json.Nodes;
using ArcsSim.Runtime;
using ArcsSim.Voice;
using Microsoft.AspNetCore.Builder;
using Microsoft.AspNetCore.Http;

namespace ArcsSim.Server;

/// <summary>Voice input (Core/Voice): text only, nothing here moves the arm. Unlike the other routes these don't take
/// Sim.Lock, so recognising never waits for a bake, nor a run for the recogniser.</summary>
public static partial class Routes
{
    const int MaxWavBytes = 32 << 20;   // 20 s of 192 kHz stereo floats

    /// <summary>
    /// `after` = last result id seen: every status reply lists only newer ones. act: "status" (default), "start" / "stop" / "cancel" (hold to talk on the PC's
    /// microphone; the text comes as a result), "warm" (load the model), "devices", "set" (language, mic).
    /// </summary>
    static JsonObject VoiceAct(JsonObject b)
    {
        long after = (long)(D(b["after"]) ?? 0);
        try
        {
            switch (Str(b["act"]) ?? "status")
            {
                case "status": return VoiceHub.Status(after);
                case "start": { var r = VoiceHub.Start(); return B(r["ok"]) ? VoiceHub.Status(after) : r; }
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
                case "set":
                {
                    var st = new JsonObject();
                    if (Str(b["language"]) is string l)
                    {
                        if (Array.IndexOf(SpeechModel.Languages, l) < 0) return new JsonObject { ["ok"] = false, ["error"] = "language: " + string.Join(", ", SpeechModel.Languages) };
                        st["voice_language"] = l;
                    }
                    if (Str(b["mic"]) is string m) st["voice_mic"] = m;
                    if (st.Count > 0) Settings.Save(st);
                    if (st["voice_language"] != null) VoiceHub.SetLanguage(Str(st["voice_language"]));
                    return VoiceHub.Status(after);
                }
                default: return new JsonObject { ["ok"] = false, ["error"] = "act?" };
            }
        }
        catch (Exception e) { Log.Error("/api/voice", e); return new JsonObject { ["ok"] = false, ["error"] = e.Message }; }
    }

    static void MapVoice(WebApplication app)
    {
        VoiceHub.SetLanguage(Settings.Str(Settings.Load(), "voice_language", "auto"));
        Free["/api/voice"] = VoiceAct;
        app.MapGet("/api/voice", (HttpRequest r) => Json(VoiceAct(new JsonObject { ["after"] = double.TryParse(r.Query["after"], out var a) ? a : 0 })));
        app.MapPost("/api/voice", async (HttpRequest r) => Json(VoiceAct(await Body(r))));
        // a recording made elsewhere (the phone): the body is a WAV, the answer the text
        app.MapPost("/api/voice/audio", async (HttpRequest r) =>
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
        });
    }
}
