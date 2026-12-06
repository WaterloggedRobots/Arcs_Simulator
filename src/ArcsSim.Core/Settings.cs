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
        ["hold_lin_mps"] = 0.05,
        ["preview_mps"] = 0.1,
        ["smooth_buffer"] = true,
        ["dense_ik"] = true,
        ["flow_timing"] = true,
        ["end_decel_s"] = 0.5,
        ["ik_pref"] = "backup",
        ["language"] = "en",
        ["robot_ip"] = "192.168.2.124",
        ["robot_port"] = 30004,
        ["robot_models"] = new JsonArray(
            new JsonObject { ["id"] = "aubo_i5", ["name"] = "aubo i5" },
            new JsonObject { ["id"] = "aubo_iS7", ["name"] = "aubo iS7" }),
    };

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
            foreach (var kv in changes) file[kv.Key] = kv.Value?.DeepClone();
            AppPaths.EnsureDir(AppPaths.UserDir);
            var tmp = AppPaths.SettingsPath + ".tmp";
            File.WriteAllText(tmp, file.ToJsonString(new JsonSerializerOptions { WriteIndented = true }));
            File.Move(tmp, AppPaths.SettingsPath, true);
        }
        return Load();
    }

    public static double Num(JsonObject st, string k, double def) { try { return st[k] is JsonNode n ? (double)n : def; } catch { return def; } }
    public static bool Bool(JsonObject st, string k, bool def) { try { return st[k] is JsonNode n ? (bool)n : def; } catch { return def; } }
    public static string Str(JsonObject st, string k, string def) { try { return st[k]?.ToString() ?? def; } catch { return def; } }
    public static double[] Arr(JsonObject st, string k, double[] def)
    {
        try { return st[k] is JsonArray a && a.Count >= def.Length ? a.Select(x => (double)x).ToArray() : def; } catch { return def; }
    }
}
