using System.Text.Json;
using System.Text.Json.Nodes;

namespace ArcsSim;

/// <summary>user_files/settings.json (shared with the Python app; same keys).</summary>
public static class Settings
{
    static readonly object _lock = new();
    public static JsonObject Defaults() => new()
    {
        ["joint_vel_deg"] = new JsonArray(223.0, 223.0, 223.0, 267.0, 267.0, 267.0),
        ["joint_acc_deg"] = new JsonArray(496.0, 496.0, 496.0, 594.0, 594.0, 594.0),
        ["spacing"] = 0.05,
        ["path_window_radius"] = 1.0,
        ["path_window_on"] = false,
        ["real_ghosts"] = true,
        ["camera_urdf"] = "",
        ["robot_model"] = "aubo_i5",
        ["dev_mode"] = false,
        // Preferences > App (ArcsSim.Desktop/AppLimits.cs); 0 = no cap
        ["app_fps"] = 60, ["app_bg_fps"] = 10, ["app_cam_fps"] = 30, ["app_cpu_cores"] = 0,
        ["app_priority"] = "normal", ["app_max_threads"] = 0, ["app_mem_mb"] = 0, ["app_low_memory"] = false,
        ["preview_mps"] = 0.1,
        ["program_max_mps"] = 0.25,   // program mode: moveLine speed at "set speed" 100 % (AUBO's own default)
        ["smooth_buffer"] = true,
        ["dense_ik"] = true,
        ["flow_timing"] = true,
        ["end_decel_s"] = 0.5,
        ["smooth_blocks"] = true,
        ["ee_level_j4_deg"] = 0.0,   // Preferences > End Effector Level: the J4 Auto level turns to (= the line angle on the page: 0 forwards, 90 up)
        ["ik_pref"] = "backup",
        ["language"] = "en",
        ["voice_language"] = "auto", ["voice_mic"] = "", ["voice_unit"] = "cm", ["voice_max_move_mm"] = 300, ["voice_max_turn_deg"] = 90, ["phone_on"] = false,   // voice input: auto / zh / en / ja / ko / yue; "" = the system's default microphone; what a distance without a unit is in; the longest step / turn a voice command makes
        ["grid_spacing"] = 0.01,
        ["burner_duration"] = 2.0,
        ["auto_sample"] = false,
        ["jog_lin_acc"] = 0.5,
        ["jog_rot_acc"] = 90.0,
        ["deck_real_jog"] = "servoJoint",
        ["live_tuning"] = LiveTuningDefaults(),
        ["robot_ip"] = "192.168.2.124",
        ["robot_port"] = 30004,
        ["robot_models"] = new JsonArray(
            new JsonObject { ["id"] = "aubo_i5", ["name"] = "aubo i5" },
            new JsonObject { ["id"] = "aubo_iS7", ["name"] = "aubo iS7" }),
    };

    // Preferences > Real Time Motion (live_aim.py TUNE_DEFAULTS / TUNE_RANGES), saved as "live_tuning"
    static readonly (string k, double def, double lo, double hi)[] LiveTune =
    {
        ("smooth_s", 0.5, 0, 5), ("deadband_mm", 5, 0, 50), ("predict_s", 0.1, 0, 0.5),
        ("aim_deadband_deg", 2, 0, 10), ("aim_response_s", 0.8, 0, 5), ("turn_dps", 20, 1, 180), ("turn_acc", 40, 1, 2000),
        ("joint_smooth_s", 0.15, 0, 1), ("joint_dps", 45, 1, 180), ("joint_acc", 180, 1, 2000),
        ("ik_every", 1, 1, 10), ("aim_hz", 10, 2, 50), ("track_smooth", 0.5, 0, 1), ("track_delay", 1, 0, 2),
        ("stream_process", 1, 0, 1), ("aim_solver", 1, 0, 1), ("aim_hold_mm", 20, 0.5, 50), ("horizon_s", 1.5, 0, 10), ("horizon_dead_deg", 2, 0, 10),
    };
    public static JsonObject LiveTuningDefaults() { var o = new JsonObject(); foreach (var t in LiveTune) o[t.k] = t.def; return o; }

    /// <summary>Known live_tuning keys of `patch` on top of `cur`, clamped to their ranges (live_aim.set_tuning).</summary>
    static JsonObject MergeTuning(JsonNode cur, JsonObject patch)
    {
        var o = LiveTuningDefaults();
        if (cur is JsonObject c) foreach (var kv in c) if (o.ContainsKey(kv.Key) && Runtime.Sim.Num(kv.Value) is double v) o[kv.Key] = v;
        foreach (var t in LiveTune)
            if (Runtime.Sim.Num(patch[t.k]) is double v) o[t.k] = t.k == "ik_every" ? Math.Round(Math.Clamp(v, t.lo, t.hi)) : Math.Clamp(v, t.lo, t.hi);
        return o;
    }

    public static JsonObject Load()
    {
        lock (_lock)
        {
            var st = Defaults();
            try
            {
                if (File.Exists(AppPaths.SettingsPath) && JsonNode.Parse(File.ReadAllText(AppPaths.SettingsPath)) is JsonObject f)
                    foreach (var kv in f) st[kv.Key] = kv.Value?.DeepClone();
            }
            catch (Exception e) { Log.Error("settings load", e); }
            return st;
        }
    }

    /// <summary>Merge `changes` into settings.json and return the whole file.</summary>
    public static JsonObject Save(JsonObject changes)
    {
        lock (_lock)
        {
            JsonObject file = null;
            try { if (File.Exists(AppPaths.SettingsPath)) file = JsonNode.Parse(File.ReadAllText(AppPaths.SettingsPath)) as JsonObject; } catch { }
            file ??= new JsonObject();
            foreach (var kv in changes)
                file[kv.Key] = kv.Key == "live_tuning" && kv.Value is JsonObject lt ? MergeTuning(file["live_tuning"], lt) : kv.Value?.DeepClone();
            AppPaths.EnsureDir(AppPaths.UserDir);
            var tmp = AppPaths.SettingsPath + ".tmp";
            File.WriteAllText(tmp, file.ToJsonString(new JsonSerializerOptions { WriteIndented = true }));
            File.Move(tmp, AppPaths.SettingsPath, true);
        }
        return Load();
    }

    public static double Num(JsonObject st, string k, double def) { try { return Runtime.Sim.Num(st[k]) ?? def; } catch { return def; } }
    public static bool Bool(JsonObject st, string k, bool def) { try { return st[k] is JsonNode n ? (bool)n : def; } catch { return def; } }
    public static string Str(JsonObject st, string k, string def) { try { return st[k]?.ToString() ?? def; } catch { return def; } }
    public static double[] Arr(JsonObject st, string k, double[] def)
    {
        try { return st[k] is JsonArray a && a.Count >= def.Length ? a.Select(x => Runtime.Sim.Num(x) ?? 0).ToArray() : def; } catch { return def; }
    }
}
