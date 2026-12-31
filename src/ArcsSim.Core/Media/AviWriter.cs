using System.Text;

namespace ArcsSim.Media;

/// <summary>A motion-JPEG .avi: the camera's JPEG frames as they came, at a fixed rate. Plays in Windows' own player and imports in editors.</summary>
public sealed class AviWriter : IDisposable
{
    readonly BinaryWriter _w; readonly int _fps; readonly List<(uint at, uint size)> _index = new();
    readonly long _riffSize, _frames1, _frames2, _biggest1, _biggest2, _moviSize, _movi;
    uint _biggest; bool _closed;
    public readonly int Width, Height;
    public int Frames => _index.Count;
    public long Bytes => _w.BaseStream.Position;

    public AviWriter(string path, int w, int h, int fps)
    {
        Width = w; Height = h; _fps = fps;
        _w = new BinaryWriter(File.Create(path));
        Tag("RIFF"); _riffSize = Hole(); Tag("AVI ");
        Tag("LIST"); long hdrl = Hole(); Tag("hdrl");
        Tag("avih"); U(56); U((uint)(1000000 / fps)); U(0); U(0); U(0x10); _frames1 = Hole(); U(0); U(1); _biggest1 = Hole(); U((uint)w); U((uint)h); for (int i = 0; i < 4; i++) U(0);
        Tag("LIST"); long strl = Hole(); Tag("strl");
        Tag("strh"); U(56); Tag("vids"); Tag("MJPG"); U(0); U(0); U(0); U(1); U((uint)fps); U(0); _frames2 = Hole(); _biggest2 = Hole(); U(0xffffffff); U(0); _w.Write((short)0); _w.Write((short)0); _w.Write((short)w); _w.Write((short)h);
        Tag("strf"); U(40); U(40); U((uint)w); U((uint)h); _w.Write((short)1); _w.Write((short)24); Tag("MJPG"); U((uint)(w * h * 3)); for (int i = 0; i < 4; i++) U(0);
        Fill(strl, (uint)(Bytes - strl - 4)); Fill(hdrl, (uint)(Bytes - hdrl - 4));
        Tag("LIST"); _moviSize = Hole(); _movi = Bytes; Tag("movi");
    }

    void Tag(string s) => _w.Write(Encoding.ASCII.GetBytes(s));
    void U(uint v) => _w.Write(v);
    long Hole() { long p = Bytes; U(0); return p; }
    void Fill(long at, uint v) { long p = Bytes; _w.BaseStream.Position = at; U(v); _w.BaseStream.Position = p; }

    public void Add(byte[] jpg)
    {
        _index.Add(((uint)(Bytes - _movi), (uint)jpg.Length)); _biggest = Math.Max(_biggest, (uint)jpg.Length);
        Tag("00dc"); U((uint)jpg.Length); _w.Write(jpg); if (jpg.Length % 2 == 1) _w.Write((byte)0);
    }

    public void Dispose()
    {
        if (_closed) return; _closed = true;
        Fill(_moviSize, (uint)(Bytes - _movi));
        Tag("idx1"); U((uint)_index.Count * 16);
        foreach (var (at, size) in _index) { Tag("00dc"); U(0x10); U(at); U(size); }
        Fill(_riffSize, (uint)(Bytes - 8)); foreach (var p in new[] { _frames1, _frames2 }) Fill(p, (uint)_index.Count); foreach (var p in new[] { _biggest1, _biggest2 }) Fill(p, _biggest);
        _w.Dispose();
    }

    /// <summary>Width and height from a JPEG's frame header.</summary>
    public static (int w, int h)? JpegSize(byte[] b)
    {
        for (int i = 2; i + 9 < b.Length && b[i] == 0xff;)
        {
            int m = b[i + 1], len = (b[i + 2] << 8) | b[i + 3];
            if (m is >= 0xc0 and <= 0xcf and not (0xc4 or 0xc8 or 0xcc)) return ((b[i + 7] << 8) | b[i + 8], (b[i + 5] << 8) | b[i + 6]);
            i += 2 + len;
        }
        return null;
    }
}

/// <summary>Records a camera's newest frames to user_files/recordings on a thread of its own, at a steady 25 frames a second.</summary>
public sealed class CamRecorder
{
    const int Fps = 25; const long MaxBytes = 1_900_000_000;   // an .avi holds 2 GB: go on in a new file
    static readonly object Naming = new();
    readonly Func<byte[]> _frame; readonly string _base; readonly Thread _t; volatile bool _stop;
    public readonly List<string> Files = new();
    public int Frames; public volatile string Error;
    public double Seconds => Frames / (double)Fps;

    public CamRecorder(string name, Func<byte[]> frame)
    {
        _frame = frame;
        foreach (var c in System.IO.Path.GetInvalidFileNameChars()) name = name.Replace(c, '_');
        _base = System.IO.Path.Combine(AppPaths.EnsureDir(AppPaths.RecordingsDir), $"{name}_{DateTime.Now:yyyyMMdd_HHmmss}");
        _t = new Thread(Loop) { IsBackground = true, Name = "camera-rec" }; _t.Start();
    }

    void Loop()
    {
        AviWriter w = null; var sw = System.Diagnostics.Stopwatch.StartNew(); double due = 0;
        try
        {
            while (!_stop)
            {
                double now = sw.Elapsed.TotalSeconds;
                if (_frame() is not byte[] jpg) { if (w == null) { due = now; Thread.Sleep(10); continue; } }
                else if (now >= due && AviWriter.JpegSize(jpg) is var (iw, ih))
                {
                    if (w == null || w.Bytes > MaxBytes || w.Width != iw || w.Height != ih)
                    {
                        w?.Dispose();
                        lock (Naming)   // two cameras of one name can start in the same second
                        {
                            string p = _base + ".avi"; for (int n = 2; File.Exists(p); n++) p = $"{_base}_{n}.avi";
                            w = new AviWriter(p, iw, ih, Fps); Files.Add(p);
                        }
                    }
                    for (; due <= now; due += 1.0 / Fps) { w.Add(jpg); Frames++; }
                }
                Thread.Sleep(5);
            }
        }
        catch (Exception e) { Error = e.Message; Log.Error("camera recording", e); }
        finally { try { w?.Dispose(); } catch (Exception e) { Error = e.Message; } }
    }

    public void Stop() { _stop = true; _t.Join(3000); }
}
