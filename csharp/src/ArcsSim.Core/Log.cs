namespace ArcsSim;

/// <summary>Console lines for the page's console panel (/api/console?after=), and stdout.</summary>
public static class Log
{
    static readonly object _lock = new();
    static readonly List<(long id, double ts, string text)> _lines = new();
    static long _next = 1;
    const int Max = 2000;

    public static void Info(string text)
    {
        var ts = DateTimeOffset.UtcNow.ToUnixTimeMilliseconds() / 1000.0;
        lock (_lock)
        {
            _lines.Add((_next++, ts, text));
            if (_lines.Count > Max) _lines.RemoveRange(0, _lines.Count - Max);
        }
        try { Console.WriteLine(text); } catch { }
    }

    public static void Error(string where, Exception e) => Info($"{where}: {e.GetType().Name}: {e.Message}");

    public static List<(long id, double ts, string text)> After(long id)
    {
        lock (_lock) return _lines.Where(l => l.id > id).ToList();
    }
}
