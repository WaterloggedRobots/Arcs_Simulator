using System.Collections.Concurrent;
using System.Net.WebSockets;
using System.Text;
using System.Text.Json.Nodes;
using ArcsSim.Runtime;
using Microsoft.AspNetCore.Builder;
using Microsoft.AspNetCore.Hosting;
using Microsoft.AspNetCore.Http;
using Microsoft.Extensions.FileProviders;
using Microsoft.Extensions.Logging;

namespace ArcsSim.Server;

/// <summary>
/// The local web server (Flask's job in Python) plus the app's long-running
/// threads. Thread layout, same as the Python app:
///   web requests      Kestrel's thread pool; each takes Sim.Lock (arms.LOCK)
///   "viewer"          60 Hz loop: Simulate / run clocks, bake requests, 3D scene frames
///   "real-arm"        RPC link to the controller: connect, read joints, reconnect
///   "gimbal"          gimbal driver I/O at 10 Hz (started with the first gimbal)
///   "autosave"        every 60 s and ~2 s after an edit
///   Python processes  camera scripts / webcams / gimbal drivers, one reader thread each
/// </summary>
public static class ServerHost
{
    public const int DefaultPort = 5000;
    public static WebApplication App;
    public static readonly CancellationTokenSource Stop = new();
    static readonly ConcurrentDictionary<Guid, WebSocket> _sockets = new();
    public static readonly BlockingCollection<BakeRequest> BakeRequests = new();
    static readonly AutoResetEvent _autosaveSoon = new(false);
    public static string WwwRoot;

    public sealed class BakeRequest { public double? Spacing; public JsonObject Result; public readonly ManualResetEventSlim Done = new(); }

    public static WebApplication Build(string[] args, int port = DefaultPort)
    {
        Sim.I.Init();
        Sim.I.Edited += () => _autosaveSoon.Set();
        WwwRoot = FindWwwRoot();
        var builder = WebApplication.CreateBuilder(new WebApplicationOptions { Args = args, ContentRootPath = AppContext.BaseDirectory, WebRootPath = WwwRoot });
        builder.Logging.ClearProviders();
        builder.Logging.AddSimpleConsole().SetMinimumLevel(LogLevel.Warning);
        builder.WebHost.UseUrls($"http://127.0.0.1:{port}");
        var app = builder.Build();
        app.UseWebSockets();
        app.UseDefaultFiles(new DefaultFilesOptions { FileProvider = new PhysicalFileProvider(WwwRoot), DefaultFileNames = new List<string>() });
        app.UseStaticFiles(new StaticFileOptions { FileProvider = new PhysicalFileProvider(WwwRoot), ServeUnknownFileTypes = false });
        if (Directory.Exists(AppPaths.RobotDescriptionDir))
            app.UseStaticFiles(new StaticFileOptions
            {
                FileProvider = new PhysicalFileProvider(AppPaths.RobotDescriptionDir), RequestPath = "/robot_meshes", ServeUnknownFileTypes = true,
                DefaultContentType = "application/octet-stream",
            });
        Routes.Map(app);
        app.Map("/ws/scene", SceneSocket);
        App = app;
        return app;
    }

    static string FindWwwRoot()
    {
        foreach (var c in new[] { System.IO.Path.Combine(AppContext.BaseDirectory, "wwwroot"),
                                  System.IO.Path.Combine(AppPaths.Repo, "csharp", "src", "ArcsSim.Server", "wwwroot") })
            if (File.Exists(System.IO.Path.Combine(c, "index.html"))) return c;
        return System.IO.Path.Combine(AppContext.BaseDirectory, "wwwroot");
    }

    /// <summary>Start the threads and the server (non-blocking).</summary>
    public static void StartThreads()
    {
        new Thread(ViewerLoop) { IsBackground = true, Name = "viewer" }.Start();
        new Thread(() => Sim.I.RealArmLoop(Stop.Token)) { IsBackground = true, Name = "real-arm" }.Start();
        new Thread(AutosaveLoop) { IsBackground = true, Name = "autosave" }.Start();
        AppDomain.CurrentDomain.ProcessExit += (_, _) => Shutdown();
    }

    public static void Shutdown()
    {
        if (Stop.IsCancellationRequested) return;
        Stop.Cancel();
        try { lock (Sim.I.Lock) Sim.I.WriteAutosave(); } catch { }
        try { Sim.I.ShutdownCameras(); } catch { }
    }

    // ------------------------------------------------------------ viewer loop
    static void ViewerLoop()
    {
        long lastSent = -1; JsonObject robotDesc = null; int robotVer = -1;
        var sw = System.Diagnostics.Stopwatch.StartNew();
        while (!Stop.IsCancellationRequested)
        {
            var t0 = sw.Elapsed.TotalMilliseconds;
            string frame = null, desc = null;
            try
            {
                lock (Sim.I.Lock)
                {
                    while (BakeRequests.TryTake(out var req))
                    {
                        try { req.Result = Sim.I.RunBake(req.Spacing); }
                        catch (Exception e) { req.Result = new JsonObject { ["ok"] = false, ["error"] = e.Message }; Log.Error("bake", e); }
                        req.Done.Set();
                    }
                    Sim.I.Tick();
                    if (!_sockets.IsEmpty && (Sim.I.Version != lastSent || _newClient))
                    {
                        var d = Sim.I.RobotDescription();
                        if ((int)(Sim.Num(d["version"]) ?? 0) != robotVer || _newClient) { robotVer = (int)(Sim.Num(d["version"]) ?? 0); robotDesc = d; desc = new JsonObject { ["type"] = "robot", ["robot"] = d }.ToJsonString(); }
                        frame = Sim.I.SceneFrame().ToJsonString();
                        lastSent = Sim.I.Version; _newClient = false;
                    }
                }
            }
            catch (Exception e) { Log.Error("viewer loop", e); }
            if (desc != null) Broadcast(desc);
            if (frame != null) Broadcast(frame);
            var dt = sw.Elapsed.TotalMilliseconds - t0;
            Thread.Sleep((int)Math.Max(2, 16 - dt));
        }
    }

    static volatile bool _newClient;

    static void Broadcast(string msg)
    {
        var bytes = new ArraySegment<byte>(Encoding.UTF8.GetBytes(msg));
        foreach (var (id, ws) in _sockets)
        {
            if (ws.State != WebSocketState.Open) { _sockets.TryRemove(id, out _); continue; }
            try { lock (ws) ws.SendAsync(bytes, WebSocketMessageType.Text, true, CancellationToken.None).Wait(500); }
            catch { _sockets.TryRemove(id, out _); }
        }
    }

    static async Task SceneSocket(HttpContext ctx)
    {
        if (!ctx.WebSockets.IsWebSocketRequest) { ctx.Response.StatusCode = 400; return; }
        using var ws = await ctx.WebSockets.AcceptWebSocketAsync();
        var id = Guid.NewGuid();
        _sockets[id] = ws; _newClient = true;
        var buf = new byte[1 << 16];
        try
        {
            while (ws.State == WebSocketState.Open && !Stop.IsCancellationRequested)
            {
                var ms = new MemoryStream();
                WebSocketReceiveResult r;
                do { r = await ws.ReceiveAsync(buf, Stop.Token); ms.Write(buf, 0, r.Count); } while (!r.EndOfMessage);
                if (r.MessageType == WebSocketMessageType.Close) break;
                JsonObject m; try { m = JsonNode.Parse(ms.ToArray()) as JsonObject; } catch { continue; }
                if (m == null) continue;
                lock (Sim.I.Lock) Sim.I.ViewerInput(m);
            }
        }
        catch { }
        _sockets.TryRemove(id, out _);
    }

    // ------------------------------------------------------------ autosave
    static void AutosaveLoop()
    {
        var last = DateTime.UtcNow;
        while (!Stop.IsCancellationRequested)
        {
            bool soon = _autosaveSoon.WaitOne(TimeSpan.FromSeconds(60));
            if (soon) Thread.Sleep(2000);
            try { lock (Sim.I.Lock) Sim.I.WriteAutosave(); } catch (Exception e) { Log.Error("autosave", e); }
        }
    }
}
