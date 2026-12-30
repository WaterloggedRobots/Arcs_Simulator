using System.Collections.Concurrent;
using System.Diagnostics;

namespace ArcsSim.Server;

/// <summary>
/// Pictures of Sim cameras and of the 3D view for the phone. Real cameras and scripts give JPEGs of their own (Sim.CamFrames); a Sim camera is only drawn by the
/// window's 3D view, so while a phone looks at one, the window draws it here too (Desktop/MainWindow.PhoneView.cs).
/// </summary>
public static class PhoneView
{
    /// <summary>In place of a camera's id: the PC's 3D view.</summary>
    public const string Scene = "sim-view";
    static readonly ConcurrentDictionary<string, byte[]> _frames = new();
    static volatile string _id; static long _until;

    /// <summary>A phone looks at camera `id`: its last drawn picture, if there is one.</summary>
    internal static bool Want(string id, out byte[] jpg)
    {
        if (_id != id) { _frames.Clear(); _id = id; }
        Interlocked.Exchange(ref _until, Stopwatch.GetTimestamp() + 2 * Stopwatch.Frequency);
        return _frames.TryGetValue(id, out jpg);
    }
    /// <summary>The camera to draw now, or null.</summary>
    public static string Wanted => Stopwatch.GetTimestamp() < Interlocked.Read(ref _until) ? _id : null;
    public static void Put(string id, byte[] jpg) { if (id == _id) _frames[id] = jpg; }
}
