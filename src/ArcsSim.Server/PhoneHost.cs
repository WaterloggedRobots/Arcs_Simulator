using System.Collections.Concurrent;
using System.Net;
using System.Net.NetworkInformation;
using System.Net.Sockets;
using System.Security.Cryptography;
using System.Security.Cryptography.X509Certificates;
using System.Text;
using System.Text.Encodings.Web;
using System.Text.Json.Nodes;
using ArcsSim.Voice;
using Microsoft.AspNetCore.Builder;
using Microsoft.AspNetCore.Http;
using Microsoft.Extensions.Logging;

namespace ArcsSim.Server;

/// <summary>
/// The phone microphone: a second, small web server on the local network, only while it is switched on (settings "phone_on").
/// It has the phone page and voice control, nothing else of the app's API. HTTPS, because browsers give no microphone to a
/// plain http page; the certificate is the app's own, so a phone warns about it once. The QR code opens a small plain http page
/// first (phone_start.html, the only thing on that port): a scanner app's own browser refuses such a certificate without a word and
/// stays black, and that page can say what to do and hand over to the real browser. Every request but the page itself
/// needs the key that the QR code carries (backend/state/phone.json); a new key unpairs every phone.
/// </summary>
public static class PhoneHost
{
    public const int DefaultPort = 5443, StartPort = 5480;
    const int MaxBody = 8 << 20;   // 20 s of 16-bit 192 kHz sound

    static readonly SemaphoreSlim _switch = new(1, 1);
    static readonly object _lock = new();
    static readonly ConcurrentDictionary<string, DateTime> _seen = new();
    static WebApplication _app; static int _port, _startPort, _joined; static DateTime _reached; static string _error = "", _key;
    static string KeyFile => System.IO.Path.Combine(AppPaths.StateDir, "phone.json");
    static string CertFile => System.IO.Path.Combine(AppPaths.StateDir, "phone.pfx");

    // ------------------------------------------------------------------ on / off
    /// <summary>At the app's start: on again if it was left on.</summary>
    public static void Resume() { if (Settings.Load()["phone_on"] is JsonValue v && v.TryGetValue<bool>(out var on) && on) _ = Task.Run(() => Switch(true)); }

    public static async Task Switch(bool on)
    {
        await _switch.WaitAsync();
        try
        {
            if (on == (_app != null)) return;
            if (!on)
            {
                var old = _app; _app = null; _seen.Clear();
                using var t = new CancellationTokenSource(1500);
                try { await old.StopAsync(t.Token); } catch (OperationCanceledException) { }
                await old.DisposeAsync();
                Log.Info("phone microphone: off");
                return;
            }
            _error = "";
            Exception last = null;
            for (int i = 0; i < 10; i++)
            {
                var app = Build(DefaultPort + i, StartPort + i);
                try { await app.StartAsync(); _reached = default; _port = DefaultPort + i; _startPort = StartPort + i; _app = app; break; }
                catch (IOException e) { last = e; await app.DisposeAsync(); }   // the port is taken
            }
            if (_app == null) throw last;
            Log.Info($"phone microphone: on, ports {_startPort} and {_port}");
        }
        catch (Exception e) { _error = e.Message; Log.Error("phone microphone", e); }
        finally { _switch.Release(); }
    }

    /// <summary>For the window. `Url` has the key in it: it goes into the QR code, never into the log.</summary>
    public static JsonObject State()
    {
        var on = _app != null; var a = new JsonArray();
        if (on) foreach (var ip in Addresses()) a.Add(new JsonObject { ["ip"] = ip, ["address"] = $"http://{ip}:{_startPort}", ["url"] = $"http://{ip}:{_startPort}/#k={Key()}" });
        return new JsonObject
        {
            ["ok"] = true, ["on"] = on, ["error"] = _error, ["addresses"] = a, ["key"] = on ? Key() : null,
            ["phones"] = Phones, ["joined"] = _joined, ["reached"] = (DateTime.UtcNow - _reached).TotalMinutes < 2,
        };
    }
    /// <summary>How many phones have the page open.</summary>
    public static int Phones => _app == null ? 0 : _seen.Count(s => Here(s.Value));
    static bool Here(DateTime seen) => (DateTime.UtcNow - seen).TotalSeconds < 8;

    /// <summary>A phone has just connected: one that wasn't here, or one that scanned the code again (it says so).</summary>
    internal static void Joined() => Interlocked.Increment(ref _joined);

    // ------------------------------------------------------------------ key and certificate
    static string Key()
    {
        lock (_lock)
        {
            if (_key != null) return _key;
            try { if (File.Exists(KeyFile) && JsonNode.Parse(File.ReadAllText(KeyFile))?["key"]?.ToString() is { Length: >= 20 } k) return _key = k; }
            catch (Exception e) { Log.Info("phone.json: " + e.Message); }
            return NewKeyLocked();
        }
    }
    public static void NewKey() { lock (_lock) NewKeyLocked(); _seen.Clear(); }
    static string NewKeyLocked()
    {
        var k = Convert.ToBase64String(RandomNumberGenerator.GetBytes(18)).Replace('+', '-').Replace('/', '_');
        Directory.CreateDirectory(AppPaths.StateDir);
        File.WriteAllText(KeyFile, new JsonObject { ["key"] = k }.ToJsonString());
        return _key = k;
    }

    static bool Allowed(HttpRequest r)
    {
        var h = r.Headers.Authorization.ToString();
        return h.StartsWith("Bearer ", StringComparison.Ordinal) && CryptographicOperations.FixedTimeEquals(Encoding.UTF8.GetBytes(h[7..].Trim()), Encoding.UTF8.GetBytes(Key()));
    }

    /// <summary>Kept between starts, so a phone that accepted it isn't asked again.</summary>
    static X509Certificate2 Certificate()
    {
        try
        {
            if (File.Exists(CertFile))
            {
                var c = new X509Certificate2(CertFile);
                if (c.NotAfter > DateTime.Now.AddDays(14) && c.HasPrivateKey) return c;
                c.Dispose();
            }
        }
        catch (CryptographicException e) { Log.Info("phone.pfx: made again: " + e.Message); }
        using var rsa = RSA.Create(2048);
        var req = new CertificateRequest("CN=AUBO ARCS Simulator", rsa, HashAlgorithmName.SHA256, RSASignaturePadding.Pkcs1);
        var names = new SubjectAlternativeNameBuilder(); names.AddDnsName("localhost");
        foreach (var ip in Addresses()) names.AddIpAddress(IPAddress.Parse(ip));
        req.CertificateExtensions.Add(names.Build());
        req.CertificateExtensions.Add(new X509BasicConstraintsExtension(false, false, 0, true));
        req.CertificateExtensions.Add(new X509KeyUsageExtension(X509KeyUsageFlags.DigitalSignature | X509KeyUsageFlags.KeyEncipherment, true));
        req.CertificateExtensions.Add(new X509EnhancedKeyUsageExtension(new OidCollection { new("1.3.6.1.5.5.7.3.1") }, false));
        // iPhones take no server certificate that lasts longer than 825 days
        using var made = req.CreateSelfSigned(DateTimeOffset.UtcNow.AddDays(-1), DateTimeOffset.UtcNow.AddDays(800));
        Directory.CreateDirectory(AppPaths.StateDir);
        File.WriteAllBytes(CertFile, made.Export(X509ContentType.Pfx));
        return new X509Certificate2(CertFile);   // read back: Windows' TLS can't use the key as it is made
    }

    /// <summary>Virtual machines' and VPNs' adapters: a phone can't reach those.</summary>
    static readonly string[] _virtual = { "virtual", "vEthernet", "Hyper-V", "VMware", "WSL", "VPN", "TAP-", "Wintun", "WireGuard", "Tailscale", "ZeroTier" };

    /// <summary>This PC's addresses on its networks, the one with a way out (the Wi-Fi) first, virtual ones last.</summary>
    static List<string> Addresses()
    {
        var o = new List<(string ip, int rank)>();
        foreach (var n in NetworkInterface.GetAllNetworkInterfaces())
        {
            if (n.OperationalStatus != OperationalStatus.Up || n.NetworkInterfaceType is NetworkInterfaceType.Loopback or NetworkInterfaceType.Tunnel) continue;
            var p = n.GetIPProperties();
            bool notReal = _virtual.Any(v => (n.Name + " " + n.Description).Contains(v, StringComparison.OrdinalIgnoreCase));
            bool gate = p.GatewayAddresses.Any(g => g.Address.AddressFamily == AddressFamily.InterNetwork && !g.Address.Equals(IPAddress.Any));
            foreach (var a in p.UnicastAddresses)
                if (a.Address.AddressFamily == AddressFamily.InterNetwork && a.Address.ToString() is var s && !s.StartsWith("169.254."))
                    o.Add((s, (notReal ? 4 : 0) + (gate ? 0 : 2) + (n.NetworkInterfaceType == NetworkInterfaceType.Wireless80211 ? 0 : 1)));
        }
        return o.OrderBy(x => x.rank).Select(x => x.ip).Distinct().ToList();
    }

    // ------------------------------------------------------------------ the server
    static WebApplication Build(int port, int startPort)
    {
        var b = WebApplication.CreateBuilder(new WebApplicationOptions { Args = Array.Empty<string>(), ContentRootPath = AppContext.BaseDirectory });
        b.Logging.ClearProviders();
        var cert = Certificate();
        b.WebHost.ConfigureKestrel(k =>
        {
            k.AddServerHeader = false; k.Limits.MaxRequestBodySize = MaxBody; k.Limits.MaxConcurrentConnections = 40;
            k.ListenAnyIP(port, l => l.UseHttps(cert)); k.ListenAnyIP(startPort);
        });
        var app = b.Build();
        app.Use(async (cx, next) =>
        {
            var h = cx.Response.Headers;
            h.CacheControl = "no-store"; h["Referrer-Policy"] = "no-referrer"; h["X-Content-Type-Options"] = "nosniff"; h["X-Frame-Options"] = "DENY";
            if (!cx.Request.IsHttps)
            {
                if (cx.Request.Path != "/" || !HttpMethods.IsGet(cx.Request.Method)) { cx.Response.StatusCode = 404; return; }
                _reached = DateTime.UtcNow;
                await Page("phone_start.html", port).ExecuteAsync(cx);
                return;
            }
            if (cx.Request.Path.StartsWithSegments("/api"))
            {
                if (!Allowed(cx.Request)) { cx.Response.StatusCode = 401; await cx.Response.WriteAsJsonAsync(new { ok = false, error = "not paired: scan the code in the app again" }); return; }
                var who = cx.Connection.RemoteIpAddress?.ToString() ?? "?";
                if (!_seen.TryGetValue(who, out var last) || !Here(last)) Joined();
                _seen[who] = DateTime.UtcNow;
            }
            await next();
        });
        app.MapGet("/", () => Page("phone.html", port));
        Routes.MapPhone(app);
        return app;
    }

    static IResult Page(string file, int port)
    {
        var html = File.ReadAllText(System.IO.Path.Combine(ServerHost.WwwRoot, file));
        var lang = Settings.Str(Settings.Load(), "language", "en");
        return Results.Content(html.Replace("{{lang}}", HtmlEncoder.Default.Encode(lang)).Replace("{{port}}", port.ToString())
            .Replace("\"{{dict}}\"", Routes.PhoneWords(lang).ToJsonString()), "text/html; charset=utf-8");   // ToJsonString writes < as \u003C
    }
}
