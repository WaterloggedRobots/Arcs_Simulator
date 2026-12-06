using System.Net.Sockets;
using System.Text;
using System.Text.Json;
using System.Text.Json.Nodes;

namespace ArcsSim.Robot;

/// <summary>
/// AUBO ARCS JSON-RPC client in plain C# (replaces the native pyaubo_sdk).
/// Wire format, read from pyaubo_sdk 0.24 against a capture server:
///   frame   = "SOF" 0x01 + uint32 big-endian length + body
///   request = {"id": "...", "jsonrpc": "2.0", "method": "rob1.MotionControl.moveJoint", "params": {named}}
///   login   = "__login__\n" + user + "\n" + password blob + "\n" + "0.24.0\n" (not JSON)
/// Replies come back in frames with the same header; matched by id.
/// </summary>
public sealed class ArcsRpcClient : IDisposable
{
    public const string SdkVersion = "0.24.0";
    // pyaubo_sdk's encoding of the factory password "123456" (the default on every AUBO controller).
    const string DefaultPasswordBlob = "3353545435353664345433434443435463466335333566235443434253142434333426365553";

    TcpClient _tcp;
    NetworkStream _ns;
    readonly object _sendLock = new();
    readonly Dictionary<string, TaskCompletionSource<JsonNode>> _pending = new();
    Thread _reader;
    volatile bool _connected;
    long _seq;
    public int RequestTimeoutMs = 1500;
    public bool Connected => _connected;

    public bool Connect(string ip, int port, int timeoutMs = 3000)
    {
        Disconnect();
        var tcp = new TcpClient { NoDelay = true };
        try
        {
            if (!tcp.ConnectAsync(ip, port).Wait(timeoutMs)) { tcp.Dispose(); return false; }
        }
        catch { tcp.Dispose(); return false; }
        _tcp = tcp; _ns = tcp.GetStream(); _connected = true;
        _reader = new Thread(ReadLoop) { IsBackground = true, Name = "arcs-rpc-read" };
        _reader.Start();
        return true;
    }

    public void Disconnect()
    {
        _connected = false;
        try { _tcp?.Close(); } catch { }
        _tcp = null; _ns = null;
        lock (_pending) { foreach (var p in _pending.Values) p.TrySetException(new IOException("disconnected")); _pending.Clear(); }
    }

    public void Dispose() => Disconnect();

    static byte[] Frame(byte[] body)
    {
        var o = new byte[8 + body.Length];
        o[0] = (byte)'S'; o[1] = (byte)'O'; o[2] = (byte)'F'; o[3] = 1;
        o[4] = (byte)(body.Length >> 24); o[5] = (byte)(body.Length >> 16); o[6] = (byte)(body.Length >> 8); o[7] = (byte)body.Length;
        Buffer.BlockCopy(body, 0, o, 8, body.Length);
        return o;
    }

    void Send(byte[] body)
    {
        var f = Frame(body);
        lock (_sendLock) { _ns.Write(f, 0, f.Length); }
    }

    static int ReadFull(Stream s, byte[] buf, int n)
    {
        int got = 0;
        while (got < n) { int r = s.Read(buf, got, n - got); if (r <= 0) return got; got += r; }
        return got;
    }

    void ReadLoop()
    {
        var ns = _ns; var hdr = new byte[8];
        try
        {
            while (_connected)
            {
                if (ReadFull(ns, hdr, 8) < 8) break;
                if (hdr[0] != 'S' || hdr[1] != 'O' || hdr[2] != 'F') break;
                int n = (hdr[4] << 24) | (hdr[5] << 16) | (hdr[6] << 8) | hdr[7];
                if (n < 0 || n > 64 << 20) break;
                var body = new byte[n];
                if (ReadFull(ns, body, n) < n) break;
                JsonNode msg;
                try { msg = JsonNode.Parse(body); } catch { msg = null; }
                string id = msg?["id"]?.ToString();
                TaskCompletionSource<JsonNode> tcs = null;
                lock (_pending)
                {
                    if (id != null && _pending.Remove(id, out var t)) tcs = t;
                    else if (_pending.TryGetValue("__login__", out var l)) { tcs = l; _pending.Remove("__login__"); }
                }
                tcs?.TrySetResult(msg);
            }
        }
        catch { }
        Disconnect();
    }

    public void Login(string user, string password)
    {
        var blob = password == "123456" ? DefaultPasswordBlob : PasswordBlobFromPython(password);
        var body = Encoding.UTF8.GetBytes($"__login__\n{user}\n{blob}\n{SdkVersion}\n");
        var tcs = new TaskCompletionSource<JsonNode>(TaskCreationOptions.RunContinuationsAsynchronously);
        lock (_pending) _pending["__login__"] = tcs;
        Send(body);
        tcs.Task.Wait(RequestTimeoutMs);   // the reply is not JSON-RPC shaped; any frame will do
        lock (_pending) _pending.Remove("__login__");
    }

    /// <summary>Other passwords: pyaubo_sdk's encoding is not public, so ask a Python helper if one is installed.</summary>
    static string PasswordBlobFromPython(string password)
    {
        try
        {
            var r = Python.PyHost.RunOnce("aubo_login_blob.py", password, 15000);
            if (!string.IsNullOrWhiteSpace(r)) return r.Trim();
        }
        catch { }
        return DefaultPasswordBlob;
    }

    public JsonNode Call(string method, JsonObject args = null, int? timeoutMs = null)
    {
        if (!_connected) throw new IOException("RPC not connected");
        var id = "cs" + Interlocked.Increment(ref _seq).ToString("x8");
        var req = new JsonObject { ["id"] = id, ["jsonrpc"] = "2.0", ["method"] = method };
        if (args != null) req["params"] = args;
        var tcs = new TaskCompletionSource<JsonNode>(TaskCreationOptions.RunContinuationsAsynchronously);
        lock (_pending) _pending[id] = tcs;
        Send(Encoding.UTF8.GetBytes(req.ToJsonString()));
        if (!tcs.Task.Wait(timeoutMs ?? RequestTimeoutMs))
        {
            lock (_pending) _pending.Remove(id);
            throw new TimeoutException("RPC request timeout: " + method);
        }
        var msg = tcs.Task.Result;
        if (msg?["error"] is JsonNode err) throw new InvalidOperationException(method + ": " + err.ToJsonString());
        return msg?["result"];
    }
}
