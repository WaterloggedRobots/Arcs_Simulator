using System.Collections.Concurrent;

namespace ArcsSim.Audio;

/// <summary>An audio file's length and waveform (peak per 1/<see cref="PeaksPerSecond"/> s, 0..1), decoded once off
/// the UI thread (NLayer, pure managed MP3 decoding) and cached by path.</summary>
public sealed class AudioInfo
{
    public const int PeaksPerSecond = 100;
    public double Duration;
    public float[] Peaks = Array.Empty<float>();
    public float Max;   // loudest peak (the timeline scales the waveform by it)
    public string Error;
    public bool Ready;
}

public static class AudioFile
{
    static readonly ConcurrentDictionary<string, AudioInfo> _cache = new();

    /// <summary>The info for a file; starts decoding on first ask (Ready false until done), `done` runs when ready.</summary>
    public static AudioInfo Get(string path, Action done = null)
    {
        path ??= "";
        if (_cache.TryGetValue(path, out var hit)) return hit;
        var info = new AudioInfo();
        if (!_cache.TryAdd(path, info)) return _cache[path];
        ThreadPool.QueueUserWorkItem(_ =>
        {
            try { Decode(path, info); }
            catch (Exception e) { info.Error = e.Message; Log.Info("audio " + path + ": " + e.Message); }
            info.Ready = true;
            done?.Invoke();
        });
        return info;
    }

    /// <summary>The length from the MP3 frame headers (no decoding); also starts the waveform decode. Throws when unreadable.</summary>
    public static double DurationNow(string path)
    {
        if (_cache.TryGetValue(path ?? "", out var hit) && hit.Ready && hit.Error == null) return hit.Duration;
        double d;
        using (var mp = new NLayer.MpegFile(path)) d = mp.Duration.TotalSeconds;
        Get(path);
        return d;
    }

    static void Decode(string path, AudioInfo info)
    {
        if (!File.Exists(path)) throw new FileNotFoundException("not found", path);
        using var mp = new NLayer.MpegFile(path);
        int rate = mp.SampleRate, ch = Math.Max(1, mp.Channels);
        int per = Math.Max(1, rate / AudioInfo.PeaksPerSecond) * ch;   // interleaved samples per peak
        var buf = new float[per * 64];
        var peaks = new List<float>();
        float cur = 0; int n = 0;
        int got;
        while ((got = mp.ReadSamples(buf, 0, buf.Length)) > 0)
        {
            for (int i = 0; i < got; i++)
            {
                float a = Math.Abs(buf[i]);
                if (a > cur) cur = a;
                if (++n >= per) { peaks.Add(Math.Min(1, cur)); cur = 0; n = 0; }
            }
        }
        if (n > 0) peaks.Add(Math.Min(1, cur));
        info.Peaks = peaks.ToArray();
        info.Duration = mp.Duration.TotalSeconds > 0 ? mp.Duration.TotalSeconds : peaks.Count / (double)AudioInfo.PeaksPerSecond;
    }
}
