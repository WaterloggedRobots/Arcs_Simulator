using System.Diagnostics;
using System.Text.Json.Nodes;
using ArcsSim.Python;

namespace ArcsSim.Desktop;

/// <summary>
/// Preferences › App: caps on what the app may use. Frame rates (3D view and camera panes, a lower one while the
/// window is in the background), live camera frame rate, CPU cores, process priority, worker threads, and a managed
/// memory cap (applied at start: the GC's hard limit can only be set before the runtime starts, so the exe starts
/// itself again with it).
/// </summary>
public static class AppLimits
{
    public static double Fps = 60, BgFps = 10;

    static int _minWorkers = -1, _minIo, _maxWorkers, _maxIo;

    public static void Apply(JsonObject st)
    {
        Fps = Math.Clamp(Settings.Num(st, "app_fps", 60), 5, 120);
        BgFps = Math.Clamp(Settings.Num(st, "app_bg_fps", 10), 1, Fps);
        WebcamHost.MaxFps = Math.Clamp(Settings.Num(st, "app_cam_fps", 30), 1, 120);
        var p = Process.GetCurrentProcess();
        try
        {
            p.PriorityClass = Settings.Str(st, "app_priority", "normal") switch
            {
                "below_normal" => ProcessPriorityClass.BelowNormal, "low" => ProcessPriorityClass.Idle, "above_normal" => ProcessPriorityClass.AboveNormal,
                _ => ProcessPriorityClass.Normal,
            };
        }
        catch (Exception e) { Log.Info("app limits: priority " + e.Message); }
        try
        {
            if (OperatingSystem.IsWindows() || OperatingSystem.IsLinux())
            {
                int n = (int)Settings.Num(st, "app_cpu_cores", 0), all = Environment.ProcessorCount;
                long mask = n <= 0 || n >= all ? (all >= 63 ? -1L : (1L << all) - 1) : (1L << n) - 1;
                p.ProcessorAffinity = (IntPtr)mask;
            }
        }
        catch (Exception e) { Log.Info("app limits: cores " + e.Message); }
        if (_minWorkers < 0) { ThreadPool.GetMinThreads(out _minWorkers, out _minIo); ThreadPool.GetMaxThreads(out _maxWorkers, out _maxIo); }
        int mt = (int)Settings.Num(st, "app_max_threads", 0);
        // never below 8: the app's own loops, the camera / gimbal readers and the in-process routes all need some
        if (mt <= 0) ThreadPool.SetMaxThreads(_maxWorkers, _maxIo);
        else { int w = Math.Max(Math.Max(8, _minWorkers), mt); ThreadPool.SetMaxThreads(w, Math.Max(w, _minIo)); }
    }

    /// <summary>Program.Main, before anything else: with a memory cap (or low-memory mode) set and not yet in force,
    /// start the exe again with the GC settings in its environment and return true (the caller exits).</summary>
    public static bool RelaunchForMemory(string[] args)
    {
        try
        {
            if (Environment.GetEnvironmentVariable("ARCS_LIMITS_APPLIED") == "1") return false;
            var st = Settings.Load();
            double mb = Settings.Num(st, "app_mem_mb", 0);
            bool low = Settings.Bool(st, "app_low_memory", false);
            if (mb <= 0 && !low) return false;
            var exe = Environment.ProcessPath;
            if (exe == null || System.IO.Path.GetFileNameWithoutExtension(exe).Equals("dotnet", StringComparison.OrdinalIgnoreCase)) return false;
            var psi = new ProcessStartInfo(exe) { UseShellExecute = false };
            foreach (var a in args) psi.ArgumentList.Add(a);
            psi.Environment["ARCS_LIMITS_APPLIED"] = "1";
            if (mb > 0) psi.Environment["DOTNET_GCHeapHardLimit"] = ((long)(Math.Max(256, mb) * 1024 * 1024)).ToString("X");
            if (low) psi.Environment["DOTNET_GCConserveMemory"] = "7";
            Process.Start(psi);
            return true;
        }
        catch { return false; }
    }

    /// <summary>What the app uses now, for the App tab: working set, managed heap, CPU %, threads.</summary>
    static TimeSpan _lastCpu; static DateTime _lastAt;
    public static string Usage()
    {
        var p = Process.GetCurrentProcess();
        var now = DateTime.UtcNow; var cpu = p.TotalProcessorTime;
        double pct = _lastAt == default ? 0 : (cpu - _lastCpu).TotalMilliseconds / Math.Max(1, (now - _lastAt).TotalMilliseconds) / Environment.ProcessorCount * 100;
        _lastCpu = cpu; _lastAt = now;
        var gc = GC.GetGCMemoryInfo();
        string cap = gc.TotalAvailableMemoryBytes > 0 && Environment.GetEnvironmentVariable("DOTNET_GCHeapHardLimit") != null ? $" (cap {gc.TotalAvailableMemoryBytes / 1048576} MB)" : "";
        return $"Memory {p.WorkingSet64 / 1048576} MB (managed {GC.GetTotalMemory(false) / 1048576} MB{cap}) · CPU {pct:0}% of {Environment.ProcessorCount} cores · {p.Threads.Count} threads";
    }
}
