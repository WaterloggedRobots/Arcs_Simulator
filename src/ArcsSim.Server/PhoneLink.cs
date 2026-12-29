using System.Diagnostics;
using System.Net;
using System.Net.Sockets;
using System.Security.Cryptography;
using System.Text;
using System.Text.Json.Nodes;

namespace ArcsSim.Server;

/// <summary>
/// Which phone is connected, and how one gets in. One phone at a time has the slot, the app or the web page: the first one that asks
/// anything with the key, until nothing is heard from it for <see cref="KeepS"/> or it leaves. Another one hears "Occupied".
/// The app finds this PC by asking on the network (UDP, <see cref="FindPort"/>); a phone found that way has no key yet, so the window
/// asks "Allow?" with a code that the phone shows too. The QR code has the key in it and needs no such question.
/// </summary>
public static class PhoneLink
{
    public const int FindPort = 5444;
    const double KeepS = 8, AskS = 60, NoS = 20;
    const string Hello = "ARCS phone app, is there a PC?";

    static readonly object _lock = new();
    static string _id, _name = "", _removed; static long _at;
    static long Now => Stopwatch.GetTimestamp() * 1000 / Stopwatch.Frequency;

    // ------------------------------------------------------------------ the slot
    static bool Here => _id != null && Now - _at < KeepS * 1000;
    public static bool Connected { get { lock (_lock) return Here; } }
    public static string Name { get { lock (_lock) return Here ? _name : ""; } }
    /// <summary>Seconds since the connected phone was last heard.</summary>
    public static double Silent { get { lock (_lock) return _id == null ? double.MaxValue : (Now - _at) / 1000.0; } }

    /// <summary>A phone with the key asks something: null when it has the slot (or takes it now), else why not.</summary>
    internal static string Enter(string id, string name)
    {
        lock (_lock)
        {
            if (_id != id || !Here)
            {
                if (Here) return "Occupied: another phone is connected";
                if (_removed == id) return "Disconnected on the PC";
                _id = id; _name = name; PhoneHost.Joined();
            }
            _at = Now; if (name != "") _name = name;
            return null;
        }
    }
    /// <summary>The page or the app was opened anew: what the PC has thrown out may come back.</summary>
    internal static void Again(string id) { lock (_lock) if (_removed == id) _removed = null; }
    internal static void Leave(string id) { lock (_lock) if (_id == id) _id = null; PhoneMove.Lost(); }
    /// <summary>From the window: this phone is out until it connects again by hand.</summary>
    public static void Remove() { lock (_lock) { if (_id != null) _removed = _id; _id = null; } PhoneMove.Lost(); }
    internal static void Clear() { lock (_lock) { _id = null; _removed = null; _ask = null; } }

    // ------------------------------------------------------------------ "may this phone in?"
    sealed class Ask { public string Token, Name, Code, Ip; public long At; public bool? Yes; }
    static Ask _ask; static readonly Dictionary<string, long> _no = new();
    static bool Open => _ask is { Yes: null } a && Now - a.At < AskS * 1000;

    /// <summary>A phone without the key wants in.</summary>
    internal static JsonObject Request(string name, string ip)
    {
        static JsonObject No(string why) => new() { ["ok"] = false, ["error"] = why };
        lock (_lock)
        {
            if (Here) return No("Occupied: another phone is connected");
            if (Open && _ask.Ip != ip) return No("Another phone is asking right now");
            if (_no.TryGetValue(ip, out var t) && Now - t < NoS * 1000) return No("The PC said no");
            _ask = new Ask { Token = Convert.ToHexString(RandomNumberGenerator.GetBytes(16)), Name = Clean(name), Code = RandomNumberGenerator.GetInt32(1000, 10000).ToString(), Ip = ip, At = Now };
            return new JsonObject { ["ok"] = true, ["token"] = _ask.Token, ["code"] = _ask.Code };
        }
    }
    /// <summary>What became of it: "wait", "no", or "yes" with the key, which is given once.</summary>
    internal static JsonObject Answer(string token, string ip)
    {
        lock (_lock)
        {
            if (_ask == null || string.IsNullOrEmpty(token) || _ask.Token != token || _ask.Ip != ip) return new JsonObject { ["ok"] = true, ["state"] = "no" };
            if (_ask.Yes == true) { _ask = null; return new JsonObject { ["ok"] = true, ["state"] = "yes", ["key"] = PhoneHost.Key() }; }
            if (!Open) { _ask = null; return new JsonObject { ["ok"] = true, ["state"] = "no" }; }
            return new JsonObject { ["ok"] = true, ["state"] = "wait" };
        }
    }
    /// <summary>For the window: the phone that is asking now, or nulls.</summary>
    public static (string token, string name, string code) Asking() { lock (_lock) return Open ? (_ask.Token, _ask.Name, _ask.Code) : (null, null, null); }
    public static void Decide(string token, bool yes)
    {
        lock (_lock)
        {
            if (!Open || _ask.Token != token) return;
            _ask.Yes = yes; if (yes) return;
            foreach (var old in _no.Where(x => Now - x.Value > NoS * 1000).Select(x => x.Key).ToList()) _no.Remove(old);
            _no[_ask.Ip] = Now;
        }
    }
    internal static string Clean(string name)
    {
        var s = new string((name ?? "").Where(c => !char.IsControl(c) && char.GetUnicodeCategory(c) != System.Globalization.UnicodeCategory.Format).Take(40).ToArray()).Trim();
        return s == "" ? "Phone" : s;
    }

    // ------------------------------------------------------------------ being found
    static CancellationTokenSource _find;
    internal static void StartFind(int port, string finger)
    {
        StopFind();
        var stop = _find = new CancellationTokenSource();
        _ = Task.Run(async () =>
        {
            try
            {
                using var u = new UdpClient(AddressFamily.InterNetwork);
                u.Client.SetSocketOption(SocketOptionLevel.Socket, SocketOptionName.ReuseAddress, true);
                u.Client.Bind(new IPEndPoint(IPAddress.Any, FindPort));
                while (!stop.IsCancellationRequested)
                {
                    UdpReceiveResult r;
                    try { r = await u.ReceiveAsync(stop.Token); } catch (SocketException) { await Task.Delay(50, stop.Token); continue; }   // Windows: an earlier answer found nobody
                    if (Encoding.UTF8.GetString(r.Buffer) != Hello) continue;
                    var o = new JsonObject { ["arcs"] = 1, ["name"] = Environment.MachineName, ["port"] = port, ["busy"] = Connected, ["cert"] = finger };
                    try { await u.SendAsync(Encoding.UTF8.GetBytes(o.ToJsonString()), r.RemoteEndPoint, stop.Token); } catch (SocketException) { }
                }
            }
            catch (OperationCanceledException) { }
            catch (Exception e) { Log.Info("phones can't find this PC by themselves (the QR code still works): " + e.Message); }
        });
    }
    internal static void StopFind() { _find?.Cancel(); _find = null; }
}
