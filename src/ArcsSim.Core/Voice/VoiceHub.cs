using System.Collections.Concurrent;
using System.Text.Json.Nodes;

namespace ArcsSim.Voice;

/// <summary>A microphone: mono samples at <see cref="SpeechModel.SampleRate"/> to `onSamples`, from a thread of its own.
/// The window sets one (Desktop/Microphone.cs); the server on its own has none.</summary>
public interface IMicrophone
{
    List<string> Devices();
    /// <summary>Throws when it can't open. `device` empty = the system's default.</summary>
    void Start(string device, Action<float[]> onSamples);
    /// <summary>Hands over what is still buffered, then closes. No samples come after it returns.</summary>
    void Stop();
}

/// <summary>
/// Voice input: hold to talk on the PC microphone, or a recording from elsewhere (a phone), to text.
/// The "voice" thread owns the speech model and doesn't hold Sim.Lock while recognising, so it can't hold up a run.
/// What the words do is up to <see cref="Command"/> (Server/VoiceCommands.cs).
/// </summary>
public static class VoiceHub
{
    /// <summary>Longest utterance kept: the model is made for short ones (up to 30 s).</summary>
    public const double MaxSeconds = 20;
    const double MinSeconds = 0.2;
    const int KeepResults = 20, TailMs = 250;

    sealed record Job(float[] Samples, int Rate, string Source, TaskCompletionSource<JsonObject> Done);

    static readonly object _lock = new();      // state below
    static readonly object _micLock = new();   // starting / stopping the microphone, held while SDL works
    static readonly BlockingCollection<Job> _jobs = new(16);
    static readonly List<JsonObject> _results = new();
    static Thread _thread;
    static bool _loading, _ready, _listening, _full, _hearing;
    static int _pending;
    static long _nextId = 1;
    static string _error = "", _language = "auto";
    static float _level;
    static List<float> _take;

    public static IMicrophone Mic;
    /// <summary>Does what was said and tells what came of it (kept with the result as "command"). On the "voice" thread.</summary>
    public static Func<string, JsonObject> Command;
    /// <summary>The command table and the names it can use now: what a recording is held against.</summary>
    public static Func<(VoiceMatcher table, VoiceContext names)> Table;
    /// <summary>What <see cref="Status"/> adds: the command waiting to be confirmed or under way.</summary>
    public static Func<JsonObject> CommandState;

    /// <summary>Loads the model ahead of the first word (it takes a moment). Safe to call again.</summary>
    public static void Warm()
    {
        lock (_lock)
        {
            if (_thread != null) return;
            _loading = SpeechModel.Installed;
            _thread = new Thread(Loop) { IsBackground = true, Name = "voice" };
            _thread.Start();
        }
        _jobs.TryAdd(null);
    }

    static void Loop()
    {
        SpeechModel model = null; VoiceGrammar grammar = null; string about = null; VoiceMatcher from = null;
        // built again when the table, a point or a path has changed
        void Prepare(VoiceMatcher table, VoiceContext names)
        {
            var now = string.Join('\n', names.Points.Concat(names.Paths).Select(i => i.Id + '\t' + i.Name));
            if (grammar != null && from == table && about == now) return;
            grammar = new VoiceGrammar(model, table.Rows, names); from = table; about = now;
        }
        (string text, string raw, string how) Recognise(Job job, string want)
        {
            var x = SpeechModel.Prepare(job.Samples, job.Rate);
            VoiceGuess best = null;
            // what the table has no line for, or a sentence round a command: free dictation
            var raw = model.Text(model.Listen(x, want, true)); var free = SpeechModel.Clean(raw);
            if (Table != null)
            {
                var (table, names) = Table(); Prepare(table, names);
                VoiceGuess Try(string l, double most) => grammar.Best(model.Listen(x, l, false)) is { } g && g.Loss <= most && table.Match(g.Text, names).match != null ? g : null;
                best = Try(want, VoiceGrammar.MaxLoss);
                // a short Chinese word is easily taken for another; told the language, though, it hears words in plain noise too
                if (best == null && want == "auto" && free.Any(VoiceText.IsHan)) best = new[] { "zh", "yue" }.Select(l => Try(l, VoiceGrammar.MaxLossOther)).Where(g => g != null).MinBy(g => g.Loss);
            }
            if (best != null) return (best.Text, raw, $"from the table, {best.Language}, {best.Loss:0.00}, heard \"{free}\"");
            return (free, raw, "dictated");
        }
        foreach (var job in _jobs.GetConsumingEnumerable())
        {
            JsonObject res;
            try
            {
                string want; lock (_lock) want = _language;
                if (model == null)
                {
                    lock (_lock) { _ready = false; _loading = SpeechModel.Installed; }
                    var t = System.Diagnostics.Stopwatch.StartNew();
                    model = new SpeechModel();
                    if (Table != null) { var (table, names) = Table(); Prepare(table, names); }
                    model.Listen(new float[SpeechModel.SampleRate], "auto", false);   // the first time is slow
                    Log.Info($"voice: speech model ready in {t.Elapsed.TotalSeconds:0.0} s");
                }
                lock (_lock) { _ready = true; _loading = false; _error = ""; }
                if (job == null) continue;
                var took = System.Diagnostics.Stopwatch.StartNew();
                var (text, raw, how) = Recognise(job, want);
                res = new JsonObject
                {
                    ["ok"] = true, ["text"] = text, ["raw"] = raw, ["source"] = job.Source,
                    ["audio_s"] = Math.Round(job.Samples.Length / (double)job.Rate, 2), ["took_s"] = Math.Round(took.Elapsed.TotalSeconds, 3),
                };
                Log.Info($"voice ({job.Source}): \"{text}\" ({how}, {took.ElapsedMilliseconds} ms)");
                try { res["command"] = Command?.Invoke(text); }
                catch (Exception e) { Log.Error("voice command", e); res["command"] = new JsonObject { ["state"] = "failed", ["error"] = e.Message }; }
                lock (_lock)
                {
                    res["id"] = _nextId++;
                    _results.Add(res);
                    if (_results.Count > KeepResults) _results.RemoveAt(0);
                }
            }
            catch (Exception e)
            {
                Log.Error("voice", e);
                lock (_lock) { _error = e.Message; _loading = false; }
                res = Fail(e.Message);
            }
            finally { if (job != null) lock (_lock) _pending--; }
            job?.Done?.TrySetResult((JsonObject)res.DeepClone());
        }
    }

    static JsonObject Fail(string why) => new() { ["ok"] = false, ["error"] = why };

    /// <summary>Queue a recording; the task ends with the result, or {ok: false, error}.</summary>
    public static Task<JsonObject> Submit(float[] samples, int rate, string source)
    {
        if (samples.Length < MinSeconds * rate) return Task.FromResult(Fail("too short: hold while you speak"));
        if (samples.Length > MaxSeconds * rate) return Task.FromResult(Fail($"too long: {MaxSeconds:0} s at most"));
        if (!SpeechModel.Installed) return Task.FromResult(Fail("The speech model is not installed: run build.bat while online"));
        Warm();
        var tcs = new TaskCompletionSource<JsonObject>(TaskCreationOptions.RunContinuationsAsynchronously);
        lock (_lock)
        {
            if (!_jobs.TryAdd(new Job(samples, rate, source, tcs))) return Task.FromResult(Fail("busy with earlier recordings"));
            _pending++;
        }
        return tcs.Task;
    }

    /// <summary>Start listening on the PC microphone (the button goes down).</summary>
    public static JsonObject Start()
    {
        lock (_micLock)
        {
            if (Mic == null) return Fail("no microphone here: the app's window has to be open");
            if (!SpeechModel.Installed) return Fail("The speech model is not installed: run build.bat while online");
            lock (_lock)
            {
                if (_listening) return Status();
                _take = new List<float>(SpeechModel.SampleRate * 5); _full = _hearing = false; _level = 0; _error = ""; _listening = true;
            }
            Warm();
            try { Mic.Start(Settings.Str(Settings.Load(), "voice_mic", ""), OnSamples); }
            catch (Exception e)
            {
                lock (_lock) { _listening = false; _take = null; _error = e.Message; }
                Log.Info("microphone: " + e.Message);
                return Fail(e.Message);
            }
            return Status();
        }
    }

    static void OnSamples(float[] x)
    {
        lock (_lock)
        {
            if (_take == null) return;
            _hearing = true;
            float peak = 0; foreach (var v in x) peak = Math.Max(peak, Math.Abs(v));
            _level = peak;
            int room = (int)(MaxSeconds * SpeechModel.SampleRate) - _take.Count;
            if (x.Length > room) _full = true;
            if (room > 0) _take.AddRange(x.Length <= room ? x : x[..room]);
        }
    }

    /// <summary>Stop listening (the button comes up): recognise what was said, or drop it.</summary>
    public static Task<JsonObject> Finish(bool drop = false)
    {
        float[] take; bool full;
        lock (_micLock)
        {
            lock (_lock) if (!_listening) return Task.FromResult(Fail("not listening"));
            if (!drop) Thread.Sleep(TailMs);   // people let go on the last word
            try { Mic?.Stop(); } catch (Exception e) { Log.Error("microphone", e); }
            lock (_lock) { take = _take.ToArray(); full = _full; _take = null; _listening = false; _level = 0; }
        }
        if (drop) return Task.FromResult(new JsonObject { ["ok"] = true, ["dropped"] = true });
        // half a sentence could read as another command ("back 10" of "back 100 mm"): never guess from a cut-off one
        if (full) return Task.FromResult(Fail($"too long: {MaxSeconds:0} s at most"));
        return Submit(take, SpeechModel.SampleRate, "pc");
    }

    /// <summary>The language to expect, from the next recording on.</summary>
    public static void SetLanguage(string lang)
    {
        lock (_lock)
        {
            _language = Array.IndexOf(SpeechModel.Languages, lang) >= 0 ? lang : "auto";
        }
    }

    /// <summary>For the window and /api/voice: state, input level and the results after `afterId`.</summary>
    public static JsonObject Status(long afterId = 0)
    {
        var cmd = CommandState?.Invoke();
        lock (_lock)
        {
            var rs = new JsonArray();
            foreach (var r in _results) if (r["id"].GetValue<long>() > afterId) rs.Add(r.DeepClone());
            return new JsonObject
            {
                ["ok"] = true,
                ["state"] = !SpeechModel.Installed ? "no_model" : _listening ? _hearing ? "listening" : "opening" : _loading ? "loading" : _pending > 0 ? "recognising" : _ready ? "ready" : _error != "" ? "error" : "idle",
                ["error"] = _error, ["level"] = Math.Round(_level, 3), ["language"] = _language, ["mic"] = Mic != null, ["results"] = rs, ["command"] = cmd,
            };
        }
    }
}
