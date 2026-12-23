using System.Net;
using System.Net.Sockets;
using Avalonia;
using ArcsSim.Runtime;
using ArcsSim.Server;

namespace ArcsSim.Desktop;

/// <summary>
/// ArcsSimulator.exe, the native edition: the same C# core and threads as the server
/// (viewer loop, real arm, autosave, Python camera / gimbal processes), with an Avalonia
/// window and an OpenGL 3D view instead of the web page. The page's /api routes are called
/// in-process (Routes.Call). <c>--web</c> also serves the web page on a local port, so a
/// browser can be used next to the window.
/// </summary>
static class Program
{
    public static string WebUrl;

    /// <summary>SDL2.dll (game controller) and Assimp64.dll (mesh import) ship in backend/native (build.bat). Loaded here
    /// by full path, Silk.NET's later load by name finds them already in the process. From source they come from bin.</summary>
    static void PreloadNatives()
    {
        try
        {
            var dir = System.IO.Path.Combine(ArcsSim.AppPaths.BackendDir, "native");
            if (!System.IO.Directory.Exists(dir)) return;
            if (OperatingSystem.IsWindows()) SetDllDirectory(dir);   // plain loads by name search there too
            foreach (var f in System.IO.Directory.GetFiles(dir, "*.dll"))
                if (!System.Runtime.InteropServices.NativeLibrary.TryLoad(f, out _)) Log.Info("could not load " + f);
        }
        catch (Exception e) { Log.Info("native libraries: " + e.Message); }
    }

    [System.Runtime.InteropServices.DllImport("kernel32.dll", CharSet = System.Runtime.InteropServices.CharSet.Unicode, EntryPoint = "SetDllDirectoryW")]
    static extern bool SetDllDirectory(string path);

    [STAThread]
    public static int Main(string[] args)
    {
        if (args.Contains("--trace")) System.Diagnostics.Trace.Listeners.Add(new System.Diagnostics.ConsoleTraceListener());
        if (AppLimits.RelaunchForMemory(args)) return 0;
        PreloadNatives();   // Preferences > App memory cap: the copy started with it runs
        var web = ServerHost.Build(args, FreePort(ServerHost.DefaultPort));   // routes, Sim.I.Init()
        try { AppLimits.Apply(ArcsSim.Settings.Load()); } catch (Exception e) { Log.Info("app limits: " + e.Message); }
        ArcsSim.Voice.VoiceHub.Mic = new Microphone();
        ServerHost.StartThreads();
        PhoneHost.Resume();
        if (args.Contains("--web"))
        {
            web.StartAsync().GetAwaiter().GetResult();
            WebUrl = web.Urls.FirstOrDefault();
            Log.Info("web page on " + WebUrl);
        }
        Log.Info("AUBO ARCS Simulator (C#, native UI)");
        try
        {
            return BuildAvaloniaApp().StartWithClassicDesktopLifetime(args);
        }
        finally
        {
            ServerHost.Shutdown();
            PhoneHost.Switch(false).Wait(2000);
            try { web.StopAsync().Wait(1500); } catch { }
        }
    }

    public static AppBuilder BuildAvaloniaApp() =>
        AppBuilder.Configure<App>()
            .UsePlatformDetect()
            .WithInterFont()
            .With(new X11PlatformOptions { RenderingMode = new[] { X11RenderingMode.Glx, X11RenderingMode.Software }, GlxRendererBlacklist = new List<string>() })
            .With(new Win32PlatformOptions { RenderingMode = new[] { Win32RenderingMode.AngleEgl, Win32RenderingMode.Wgl, Win32RenderingMode.Software } })
            .LogToTrace(Avalonia.Logging.LogEventLevel.Warning);

    static int FreePort(int preferred)
    {
        for (int p = preferred; p < preferred + 20; p++)
        {
            try { var l = new TcpListener(IPAddress.Loopback, p); l.Start(); l.Stop(); return p; } catch { }
        }
        var any = new TcpListener(IPAddress.Loopback, 0); any.Start(); int port = ((IPEndPoint)any.LocalEndpoint).Port; any.Stop();
        return port;
    }
}
