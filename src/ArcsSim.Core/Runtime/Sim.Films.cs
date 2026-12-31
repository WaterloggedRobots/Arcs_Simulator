using System.Collections.Concurrent;
using System.Text.Json.Nodes;
using ArcsSim.Blocks;
using ArcsSim.Media;

namespace ArcsSim.Runtime;

/// <summary>
/// Videos of webcams and OpenCV script cameras, saved to user_files/recordings: by hand (Manual and the record button) or by
/// the record keys while the real arm plays the timeline (not a Preview). A Sony camera records on its own card
/// (TickCameras), and what a program's blocks record belongs to the program (ProgRun.Recorders).
/// </summary>
public sealed partial class Sim
{
    sealed class Film { public CamRecorder Rec; public string Name; public bool Told; }
    readonly ConcurrentDictionary<string, Film> _films = new();
    volatile bool _noMoreFilms;

    /// <summary>What became of the last recordings, for a bubble: the number goes up by one each time. Phone: without the path.</summary>
    readonly List<(int no, string text, string phone, bool warn)> _filmNews = new();
    int _filmNo;
    void TellFilm(string name, string what, bool warn, string phone = null)
    {
        Log.Info($"{name}: {what}");
        lock (_filmNews)
        {
            _filmNews.Add((++_filmNo, $"{name}: {what}", $"{name}: {phone ?? what}", warn));
            if (_filmNews.Count > 8) _filmNews.RemoveAt(0);
        }
    }
    public JsonArray FilmNews(bool phone = false)
    {
        lock (_filmNews) return new(_filmNews.Select(f => (JsonNode)new JsonObject { ["no"] = f.no, ["text"] = phone ? f.phone : f.text, ["warn"] = f.warn }).ToArray());
    }

    static bool ByHand(JsonObject cam) => Truthy(cam?["manual"]) && Truthy(cam["recording"]);

    /// <summary>Start and end the recordings: at the end of every camera tick.</summary>
    void TickFilms()
    {
        var want = new HashSet<string>();
        void NoSimFilm(JsonObject own, string name)
        {
            if (!ByHand(own)) return;
            own["recording"] = false; Version++;
            TellFilm(name, "a simulated camera can't be recorded", true);
        }
        NoSimFilm(SimCamera, "Sim Arm Cursor");
        foreach (var o in Objects)
        {
            if (o["id"]?.ToString() is not string id || o["camera"] is not JsonObject own) continue;
            var cam = EffCam(o); var name = o["name"]?.ToString() ?? id;
            if (!CamMaster(own) && Truthy(own["recording"])) { own["recording"] = false; Version++; }   // switched on again it doesn't go on by itself
            var type = CamType(cam);
            if (type == "sim") NoSimFilm(own, name);
            if (type is not ("webcam" or "cv" or "opencv")) { if (type != "sony") own.Remove("rec_on"); continue; }
            _films.TryGetValue(id, out var film);
            if (film is { Told: false, Rec.Error: string why })
            {
                film.Told = true; TellFilm(name, "recording failed: " + why, true);
                if (Truthy(own["manual"])) { own["recording"] = false; Version++; }
            }
            bool on = cam["enabled"] is not JsonNode en || Truthy(en);
            // no lead here: only a Sony camera needs its command half a second early
            if (on && (Truthy(own["manual"]) ? Truthy(own["recording"]) : Rp.Active && !Rp.Preview && CameraRecordAt(id, Rp.T, 0)))
            {
                want.Add(id);
                if (film == null && !_noMoreFilms)
                    _films[id] = film = new Film { Name = name, Rec = new CamRecorder(name, () => CamFrames.TryGetValue(id, out var j) ? j : null) };
            }
            bool rolls = want.Contains(id) && film is { Rec: { Frames: > 0, Error: null } };
            if (Truthy(own["rec_on"]) != rolls) { own["rec_on"] = rolls; Version++; }
        }
        foreach (var id in _films.Keys.Where(k => !want.Contains(k)).ToList())
            if (_films.TryRemove(id, out var film)) ThreadPool.QueueUserWorkItem(_ => EndFilm(film));   // the file is closed off the lock
    }

    void EndFilm(Film film)
    {
        try
        {
            film.Rec.Stop();
            if (film.Rec.Error != null) { if (!film.Told) TellFilm(film.Name, "recording failed: " + film.Rec.Error, true); }
            else if (film.Rec.Files.Count == 0) TellFilm(film.Name, "no picture came from the camera, nothing was saved", true);
            else
            {
                var s = film.Rec.Seconds.ToString("0.0", System.Globalization.CultureInfo.InvariantCulture);
                TellFilm(film.Name, $"saved {s} s to {string.Join(", ", film.Rec.Files.Select(ProgBlocks.RelPath))}", false, $"video of {s} s saved on the PC");
            }
        }
        catch (Exception e) { Log.Error("recording", e); }
    }

    /// <summary>The app closes: every video is finished, or it couldn't be played.</summary>
    void EndFilms()
    {
        _noMoreFilms = true;
        Parallel.ForEach(_films.Keys.ToList(), id => { if (_films.TryRemove(id, out var film)) EndFilm(film); });
    }

    /// <summary>The cameras of a file or an undo step that is put in place: recording by hand goes on for those that do now, and
    /// starts for none.</summary>
    static void KeepRecording(IEnumerable<JsonObject> cams, Func<JsonObject, bool> now)
    {
        foreach (var c in cams) if (c != null && c.ContainsKey("recording")) c["recording"] = now(c);
    }
}
