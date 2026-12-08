using System.Text.Json.Nodes;
using ArcsSim.Audio;

namespace ArcsSim.Runtime;

/// <summary>
/// Audio tracks on the timeline (Add › Audio Track): kept in <see cref="Tracks"/> as
/// {id "aud_N", name, audio: true, clips: [{id, name, path, t, start, len, dur}]} so they save, load and undo with the
/// document. A clip plays its file from <c>start</c> s for <c>len</c> s, placed at timeline time <c>t</c>; dragging its
/// ends trims it (never past the file's length). Imported files are copied into user_files/audio.
/// </summary>
public partial class Sim
{
    JsonObject _audioClipboard;

    IEnumerable<JsonObject> AudioTracks() => Tracks.OfType<JsonObject>().Where(t => t["id"]?.ToString()?.StartsWith("aud_") == true);
    JsonObject AudioTrack(string id) => AudioTracks().FirstOrDefault(t => t["id"]?.ToString() == id);
    static JsonArray Clips(JsonObject tr) => tr["clips"] as JsonArray ?? (JsonArray)(tr["clips"] = new JsonArray());
    static JsonObject ClipIn(JsonObject tr, string cid) => Clips(tr).OfType<JsonObject>().FirstOrDefault(c => c["id"]?.ToString() == cid);

    JsonObject NewAudioTrack()
    {
        int n = 1;
        var names = AudioTracks().Select(t => t["name"]?.ToString()).ToHashSet();
        while (names.Contains("Audio " + n)) n++;
        var id = "aud_" + Guid.NewGuid().ToString("N")[..6];
        var tr = new JsonObject { ["id"] = id, ["name"] = "Audio " + n, ["audio"] = true, ["clips"] = new JsonArray() };
        Tracks.Add(tr);
        return tr;
    }

    /// <summary>Copy a picked / dropped file into user_files/audio (same name: kept if it's the same size).</summary>
    static string ImportAudio(string path)
    {
        Directory.CreateDirectory(AppPaths.AudioDir);
        var full = System.IO.Path.GetFullPath(path);
        if (full.StartsWith(System.IO.Path.GetFullPath(AppPaths.AudioDir), StringComparison.OrdinalIgnoreCase)) return full;
        var dst = System.IO.Path.Combine(AppPaths.AudioDir, System.IO.Path.GetFileName(full));
        if (File.Exists(dst) && new FileInfo(dst).Length != new FileInfo(full).Length)
            dst = System.IO.Path.Combine(AppPaths.AudioDir, System.IO.Path.GetFileNameWithoutExtension(full) + "_" + Guid.NewGuid().ToString("N")[..4] + System.IO.Path.GetExtension(full));
        if (!File.Exists(dst)) File.Copy(full, dst);
        return dst;
    }

    /// <summary>/api/audio: add_track, remove_track, add_clip {track?, path, t}, move_clip {track, clip, t, to_track?},
    /// trim {track, clip, start?, len}, delete {track, clip}, copy {track, clip}, paste {track?, t}, rename {track, name}.</summary>
    public JsonObject AudioAct(JsonObject b)
    {
        var act = b["act"]?.ToString() ?? "";
        JsonObject Ok(JsonObject extra = null) { Version++; var o = extra ?? new JsonObject(); o["ok"] = true; return o; }
        JsonObject Fail(string e) => new() { ["ok"] = false, ["error"] = e };
        var tr = AudioTrack(b["track"]?.ToString());
        var clip = tr != null ? ClipIn(tr, b["clip"]?.ToString()) : null;
        switch (act)
        {
            case "add_track":
                PushHistory();
                return Ok(new JsonObject { ["track"] = NewAudioTrack()["id"]?.ToString() });
            case "remove_track":
                if (tr == null) return Fail("no such track");
                PushHistory(); Tracks.Remove(tr);
                return Ok();
            case "rename":
                if (tr == null) return Fail("no such track");
                tr["name"] = b["name"]?.ToString() ?? tr["name"]?.ToString();
                return Ok();
            case "add_clip":
            {
                var path = b["path"]?.ToString();
                if (string.IsNullOrWhiteSpace(path) || !File.Exists(path)) return Fail("file not found");
                if (!path.EndsWith(".mp3", StringComparison.OrdinalIgnoreCase)) return Fail("only .mp3 files");
                string stored;
                try { stored = ImportAudio(path); } catch (Exception e) { return Fail("copy failed: " + e.Message); }
                double dur;
                try { dur = AudioFile.DurationNow(stored); } catch (Exception e) { return Fail("can't read the audio: " + e.Message); }
                if (dur <= 0) return Fail("can't read the audio: no MP3 frames");
                PushHistory();
                tr ??= AudioTracks().FirstOrDefault() ?? NewAudioTrack();
                double t = Math.Max(0, SnapT(Num(b["t"]) ?? Playhead));
                var c = new JsonObject
                {
                    ["id"] = "ac_" + Guid.NewGuid().ToString("N")[..6], ["name"] = System.IO.Path.GetFileNameWithoutExtension(path), ["path"] = stored,
                    ["t"] = t, ["start"] = 0.0, ["len"] = Math.Round(dur, 4), ["dur"] = Math.Round(dur, 4),
                };
                Clips(tr).Add(c);
                return Ok(new JsonObject { ["track"] = tr["id"]?.ToString(), ["clip"] = c["id"]?.ToString() });
            }
            case "move_clip":
            {
                if (clip == null) return Fail("no such clip");
                PushHistory();
                clip["t"] = Math.Max(0, Math.Round(Num(b["t"]) ?? Num(clip["t"]) ?? 0, 4));
                if (AudioTrack(b["to_track"]?.ToString()) is JsonObject to && to != tr) { Clips(tr).Remove(clip); Clips(to).Add(clip); }
                return Ok();
            }
            case "trim":
            {
                if (clip == null) return Fail("no such clip");
                PushHistory();
                double dur = Num(clip["dur"]) ?? 0, start = Num(clip["start"]) ?? 0, len = Num(clip["len"]) ?? dur, t = Num(clip["t"]) ?? 0;
                if (Num(b["start"]) is double ns)
                {
                    // the left end: the clip's end stays put
                    ns = Math.Clamp(ns, 0, start + len - 0.05);
                    double end = t + len;
                    t = Math.Max(0, t + (ns - start)); start = ns; len = end - t;
                }
                if (Num(b["len"]) is double nl) len = nl;
                len = Math.Clamp(len, 0.05, Math.Max(0.05, dur - start));
                clip["t"] = Math.Round(t, 4); clip["start"] = Math.Round(start, 4); clip["len"] = Math.Round(len, 4);
                return Ok();
            }
            case "delete":
                if (clip == null) return Fail("no such clip");
                PushHistory(); Clips(tr).Remove(clip);
                return Ok();
            case "copy":
            case "cut":
                if (clip == null) return Fail("no such clip");
                _audioClipboard = (JsonObject)clip.DeepClone();
                if (act == "cut") { PushHistory(); Clips(tr).Remove(clip); }
                return Ok();
            case "paste":
            {
                if (_audioClipboard == null) return Fail("nothing copied");
                PushHistory();
                tr ??= AudioTracks().FirstOrDefault() ?? NewAudioTrack();
                var c = (JsonObject)_audioClipboard.DeepClone();
                c["id"] = "ac_" + Guid.NewGuid().ToString("N")[..6];
                c["t"] = Math.Max(0, SnapT(Num(b["t"]) ?? Playhead));
                Clips(tr).Add(c);
                return Ok(new JsonObject { ["clip"] = c["id"]?.ToString() });
            }
        }
        return Fail("unknown act " + act);
    }

    public bool AudioClipboardFull => _audioClipboard != null;
}
