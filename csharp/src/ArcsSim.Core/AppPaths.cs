namespace ArcsSim;

/// <summary>
/// Every file the app reads or writes resolves through here (port of
/// backend/app_paths.py). ARCS_USER_DIR / ARCS_STATE_DIR relocate the user
/// and state folders like in the Python app; ARCS_REPO_DIR points at the repo
/// (the default is found by walking up from the executable to a folder with
/// `user_files/` or `backend/`).
/// </summary>
public static class AppPaths
{
    public static readonly string Repo = FindRepo();
    public static string UserDir => Env("ARCS_USER_DIR", System.IO.Path.Combine(Repo, "user_files"));
    public static string StateDir => Env("ARCS_STATE_DIR", System.IO.Path.Combine(Repo, "backend", "state"));
    public static string SettingsPath => System.IO.Path.Combine(UserDir, "settings.json");
    public static string PathsDir => System.IO.Path.Combine(UserDir, "paths");
    public static string ExportsDir => System.IO.Path.Combine(UserDir, "exports");
    public static string MeshesDir => System.IO.Path.Combine(UserDir, "meshes");
    public static string CamScriptsDir => System.IO.Path.Combine(UserDir, "cam_scripts");
    public static string GimbalScriptsDir => System.IO.Path.Combine(UserDir, "gimbal_scripts");
    public static string GimbalModelsDir => System.IO.Path.Combine(UserDir, "gimbal_models");
    public static string AutosavePath => System.IO.Path.Combine(StateDir, "autosave.arcspath");
    /// <summary>The robot descriptions (URDF + meshes), shared with the Python app.</summary>
    public static string RobotDescriptionDir => Env("ARCS_ROBOT_DIR", First(
        System.IO.Path.Combine(AppContext.BaseDirectory, "robot"),
        System.IO.Path.Combine(Repo, "backend", "robot_sim", "aubo-i5-full-master")));
    public static string UrdfDir => System.IO.Path.Combine(RobotDescriptionDir, "aubo_description", "urdf");
    public static string I18nDir => System.IO.Path.Combine(Repo, "backend", "i18n");
    /// <summary>Python helpers of the C# edition (camera / gimbal script hosts).</summary>
    public static string PythonDir => Env("ARCS_PYTHON_DIR", First(
        System.IO.Path.Combine(AppContext.BaseDirectory, "python"),
        System.IO.Path.Combine(Repo, "csharp", "python")));

    static string Env(string k, string def) { var v = Environment.GetEnvironmentVariable(k); return string.IsNullOrWhiteSpace(v) ? def : v; }
    static string First(params string[] dirs) => dirs.FirstOrDefault(Directory.Exists) ?? dirs[0];

    static string FindRepo()
    {
        var env = Environment.GetEnvironmentVariable("ARCS_REPO_DIR");
        if (!string.IsNullOrWhiteSpace(env)) return env;
        var d = new DirectoryInfo(AppContext.BaseDirectory);
        while (d != null)
        {
            if (Directory.Exists(System.IO.Path.Combine(d.FullName, "user_files")) && Directory.Exists(System.IO.Path.Combine(d.FullName, "backend")))
                return d.FullName;
            d = d.Parent;
        }
        return AppContext.BaseDirectory;
    }

    public static string EnsureDir(string p) { Directory.CreateDirectory(p); return p; }
}
