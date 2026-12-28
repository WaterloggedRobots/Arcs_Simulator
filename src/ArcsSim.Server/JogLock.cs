namespace ArcsSim.Server;

/// <summary>
/// Which device ("keyboard", "controller", "phone") has the arm to jog: the first one whose safety button is pressed, until it is let go.
/// Pressing another one's meanwhile does nothing, also not once the first is let go: it has to be pressed again.
/// </summary>
public static class JogLock
{
    static readonly object _lock = new();
    static readonly HashSet<string> _ignored = new();
    static volatile string _owner;

    public static string Owner => _owner;

    /// <summary>Whether the device's safety button is held (`wants`); a device without one wants the arm while it moves it. True: it has the arm.</summary>
    public static bool Take(string device, bool wants)
    {
        lock (_lock)
        {
            if (!wants) { _ignored.Remove(device); if (_owner == device) _owner = null; return false; }
            if (_owner == device) return true;
            if (_owner != null || _ignored.Contains(device)) { _ignored.Add(device); return false; }
            _owner = device; return true;
        }
    }

    /// <summary>The device's button is held, but another one has the arm.</summary>
    public static bool Occupied(string device) { lock (_lock) return _owner != null && _owner != device && _ignored.Contains(device); }
}
